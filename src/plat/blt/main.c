/* main.c - the cefi bootloader for the STM32F405/407: OpenBLT's protocol (src/core/ce_blt.c)
 * over USB (a virtual serial port, OpenBLT's RS232 packets) and CAN (rusEFI's ids, 500 kbit/s),
 * flash erase and programming with read-back, and a check of the application's
 * checksum before it is started. It sits in the first 32 KB of flash (sectors 0 and 1);
 * the application (build.sh BLT=1) starts at 0x08008000. Platform code (C99).
 *
 * What rusEFI's bootloader/bootloader_main.cpp does, without ChibiOS: counts watchdog and
 * software resets in the shared RAM parameters and stays if there were too many (a crashing
 * application must stay replaceable), stays if the application asked for it (shared byte
 * 0) or has no valid image, otherwise waits 200 ms for a host and then starts the
 * application. Once a host has connected it stays until PROGRAM_RESET. The LEDs blink: faster
 * once the wait is over, the red one stays on after a watchdog reset.
 *
 * Polled throughout: no interrupts are enabled, so the application's vector table can take
 * over cleanly. The board comes from src/boards/<name>/board.h as for the application (the
 * crystal, the LEDs, the CAN pins, the outputs held low). */
#include <string.h>
#include "board_cfg.h"
#include "hw.h"
#include "usb.h"
#include "shared.h"
#include "flash.h"
#include "ce_blt.h"
#include "ce_math.h"

#define RCC_AHB1RSTR REG(RCC_BASE + 0x10u)
#define RCC_AHB2RSTR REG(RCC_BASE + 0x14u)
#define RCC_APB1RSTR REG(RCC_BASE + 0x20u)
#define RCC_APB2RSTR REG(RCC_BASE + 0x24u)

#define APP_BASE   0x08008000u          /* FlashGetUserProgBaseAddress(): after the 32 KB */
#define APP_END    TUNE_ADDR_A          /* the tune's two sectors (10, 11) are not ours to erase */

static const pin outs[] = BOARD_OUTS;
static const pin safe_low[] = BOARD_SAFE_LOW;
static const pin p_drv = PIN_DRV_EN;
static const pin p_led[4] = { PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR };

static ce_blt blt;
static ce_blt_boot boot;
static ce_blt_ser ser;

/* ---- pins ---- */

static void pin_mode(pin p, uint32_t mode, uint32_t otype, uint32_t pull)
{
    uint32_t s2 = 2u * p.bit;

    if (!p.port)
        return;
    GPIO_OTYPER(p.port) = (GPIO_OTYPER(p.port) & ~(1u << p.bit)) | (otype << p.bit);
    GPIO_OSPEEDR(p.port) &= ~(3u << s2);
    GPIO_PUPDR(p.port) = (GPIO_PUPDR(p.port) & ~(3u << s2)) | (pull << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (mode << s2);
}

static void pin_write(pin p, int on)
{
    if (p.port)
        GPIO_BSRR(p.port) = on ? (1u << p.bit) : (1u << (p.bit + 16u));
}

static void out_low(pin p)
{
    pin_write(p, 0);
    pin_mode(p, 1u, 0u, 0u);
}

/* Called from reset (before RAM is set up): every output of the board low, the driver
   enable released, as the application does it. */
void hw_outputs_safe(void)
{
    unsigned i;

    RCC_AHB1ENR |= 0x1FFu;                        /* GPIOA..I */
    (void)RCC_AHB1ENR;
    if (p_drv.port) {
        GPIO_BSRR(p_drv.port) = 1u << p_drv.bit;
        pin_mode(p_drv, 1u, 1u, 0u);
    }
    for (i = 0; i < sizeof(outs) / sizeof(outs[0]); i++)
        out_low(outs[i]);
    for (i = 0; i < sizeof(safe_low) / sizeof(safe_low[0]); i++)
        out_low(safe_low[i]);
    for (i = 0; i < 4u; i++)
        out_low(p_led[i]);
}

/* From Reset_Handler: the application asked for the ST ROM bootloader (DFU). With the
   bootloader in front, that request is shared byte 3 (the application's own "noinit" word
   lives at an address that changes with every build). */
void hw_dfu_check(void)
{
    unsigned char v = 0;

    if (!ce_blt_sp_read(blt_shared, CE_BLT_SP_DFU, &v) || v != 1u)
        return;
    (void)ce_blt_sp_write(blt_shared, CE_BLT_SP_DFU, 0u);
    {
        uint32_t sp = *(volatile uint32_t *)0x1FFF0000u, pc = *(volatile uint32_t *)0x1FFF0004u;
        __asm__ volatile ("msr msp, %0\n\tbx %1" :: "r"(sp), "r"(pc));
    }
}

/* ---- time: TIM2 counts microseconds ---- */

static void timer_start(void)
{
    RCC_APB1ENR |= 1u << 0;
    (void)RCC_APB1ENR;
    TIM2_CR1 = 0;
    TIM2_PSC = 83u;                               /* 84 MHz timer clock */
    TIM2_ARR = 0xFFFFFFFFu;
    TIM2_EGR = 1u;
    TIM2_SR = 0;
    TIM2_CR1 = 1u;
}

/* A modular 32-bit millisecond clock: whole elapsed milliseconds are added to a counter
   (dividing the 32-bit microsecond count directly would jump from 4294967 to 0 after 71
   minutes). Must be called at least once per 71 minutes. */
static uint32_t ms_now(void)
{
    static uint32_t last_us, ms, rem_us;
    uint32_t now = TIM2_CNT, d = now - last_us;     /* unsigned: wraps correctly */

    last_us = now;
    rem_us += d;
    ms += rem_us / 1000u;
    rem_us %= 1000u;
    return ms;
}

/* rusEFI's CopServiceHook() (wdgResetI). Every system reset stops the IWDG, so it runs here
   only on a part whose option byte starts it in hardware (WDG_SW = 0, with a period of
   about 0.5 s); it must not fire during the 1..2 s erase of a 128 KB sector, so it is first set
   to the longest period (PR=6: /256, RLR=0xFFF: about 26 s) and then serviced by the main loop,
   flash.c and the blank checks. If it is not running, the writes stay pending until the
   firmware starts it; hw.c wdg_set() waits for IWDG_SR before it writes its own period. */
static void wdg_longest(void)
{
    IWDG_KR = 0x5555u;                            /* unlock PR and RLR */
    IWDG_PR = 6u;
    IWDG_RLR = 0xFFFu;
    IWDG_KR = 0xAAAAu;                            /* reload */
}

/* ---- CAN: polled bxCAN, 500 kbit/s, every frame accepted ---- */

#if BOARD_CAN
#if BOARD_CAN == 2
#define CAN_FB 14u
#define CAN_RCC ((1u << 25) | (1u << 26))
#define CANX   CAN2_BASE
#else
#define CAN_FB 0u
#define CAN_RCC (1u << 25)
#define CANX   CAN1_BASE
#endif

static void pin_af(pin p, uint32_t af)
{
    uint32_t s4 = 4u * (p.bit & 7u);

    if (p.bit < 8u)
        GPIO_AFRL(p.port) = (GPIO_AFRL(p.port) & ~(0xFu << s4)) | (af << s4);
    else
        GPIO_AFRH(p.port) = (GPIO_AFRH(p.port) & ~(0xFu << s4)) | (af << s4);
    GPIO_OSPEEDR(p.port) = (GPIO_OSPEEDR(p.port) & ~(3u << (2u * p.bit))) | (2u << (2u * p.bit));
    pin_mode(p, 2u, 0u, 0u);
}

static int can_ok;

static int can_init(void)
{
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX;
    uint32_t t;

    pin_af(rx, 9u);
    pin_af(tx, 9u);
    RCC_APB1ENR |= CAN_RCC;
    (void)RCC_APB1ENR;
    CAN_MCR(CANX) = 1u;                           /* INRQ, leave sleep */
    for (t = 0; !(CAN_MSR(CANX) & 1u); t++)
        if (t > 100000u)
            return 0;
    /* 42 MHz / 6 = 7 MHz, 14 quanta (1 + 11 + 2): 500 kbit/s, sample point 86 % */
    CAN_BTR(CANX) = (0u << 24) | (1u << 20) | (10u << 16) | 5u;
    CAN_MCR(CANX) = 1u | (1u << 6) | (1u << 2);   /* + ABOM, TXFP */
    CAN_FMR = (CAN_FMR & ~(0x3Fu << 8)) | (14u << 8) | 1u;
    CAN_FA1R &= ~(1u << CAN_FB);
    CAN_FS1R |= 1u << CAN_FB;
    CAN_FM1R &= ~(1u << CAN_FB);
    CAN_FFA1R &= ~(1u << CAN_FB);
    CAN_FR1(CAN_FB) = 0;
    CAN_FR2(CAN_FB) = 0;
    CAN_FA1R |= 1u << CAN_FB;
    CAN_FMR &= ~1u;
    CAN_MCR(CANX) &= ~1u;
    for (t = 0; CAN_MSR(CANX) & 1u; t++)
        if (t > 1000000u)
            return 0;                             /* no transceiver / bus stuck */
    return 1;
}

static int can_rx(ce_can_frame *f)
{
    uint32_t ri, dt, lo, hi;
    int i;

    if (!(CAN_RF0R(CANX) & 3u))
        return 0;
    ri = CAN_RI0R(CANX);
    dt = CAN_RDT0R(CANX);
    lo = CAN_RDL0R(CANX);
    hi = CAN_RDH0R(CANX);
    CAN_RF0R(CANX) = 1u << 5;                     /* RFOM0: release */
    if (ri & 2u)
        return 0;                                 /* a remote frame carries no data */
    f->ext = (int)((ri >> 2) & 1u);
    f->id = f->ext ? ri >> 3 : ri >> 21;
    f->len = (int)(dt & 0xFu) > 8 ? 8 : (int)(dt & 0xFu);
    for (i = 0; i < 4; i++) {
        f->d[i] = (unsigned char)(lo >> (8 * i));
        f->d[4 + i] = (unsigned char)(hi >> (8 * i));
    }
    return 1;
}

/* canTransmitTimeout(..., 100 ms): wait for a free mailbox for up to 100 ms */
static void can_tx(const ce_can_frame *f)
{
    uint32_t lo = 0, hi = 0, t_end = TIM2_CNT + 100000u, m;
    int i;

    for (i = 0; i < 4; i++) {
        lo |= (uint32_t)f->d[i] << (8 * i);
        hi |= (uint32_t)f->d[4 + i] << (8 * i);
    }
    for (;;) {
        uint32_t tsr = CAN_TSR(CANX);

        if (tsr & (7u << 26)) {                   /* TME0..2 */
            m = (tsr >> 24) & 3u;                 /* CODE: the next empty mailbox */
            CAN_TDTR(CANX, m) = (uint32_t)f->len & 0xFu;
            CAN_TDLR(CANX, m) = lo;
            CAN_TDHR(CANX, m) = hi;
            CAN_TIR(CANX, m) = (f->ext ? (f->id << 3) | (1u << 2) : f->id << 21) | 1u;
            return;
        }
        if ((int32_t)(TIM2_CNT - t_end) >= 0)
            return;
    }
}
#endif /* BOARD_CAN */

/* ---- flash, behind the protocol ---- */

static int hw_write(void *ctx, p_u32 addr, const unsigned char *d, p_u32 len)
{
    (void)ctx;
    return blt_flash_write(addr, d, len);
}

static int hw_erase(void *ctx, p_u32 addr, p_u32 len)
{
    (void)ctx;
    return blt_flash_erase(addr, len);
}

static int hw_is_erased(void *ctx, p_u32 addr, p_u32 len)
{
    (void)ctx;
    return blt_flash_blank(addr, len);
}

static int hw_read(void *ctx, p_u32 addr, unsigned char *dst, p_u32 len)
{
    (void)ctx;
    /* only flash: nothing else of the chip is for the host to read */
    if (addr < 0x08000000u || addr - 0x08000000u > 0x100000u || len > 0x100000u - (addr - 0x08000000u))
        return 0;
    memcpy(dst, (const void *)(uintptr_t)addr, len);
    return 1;
}

/* CpuStartUserProgram(): put the chip back as reset left it, then enter the application
   through its vector table. Only after its image has been checked. */
static void deinit_and_jump(void)
{
    uint32_t sp, pc;

    irq_disable();
    RCC_CFGR &= ~3u;                              /* SYSCLK = HSI */
    while (((RCC_CFGR >> 2) & 3u) != 0u)
        ;
    RCC_CR &= ~((1u << 24) | (1u << 16));         /* PLL and HSE off */
    RCC_PLLCFGR = 0x24003010u;                    /* reset value */
    RCC_CFGR = 0;
    FLASH_ACR = 0;
    RCC_AHB1RSTR = 0x7FFFFFFFu;                   /* every peripheral back to reset state */
    RCC_AHB2RSTR = 0xFFFFFFFFu;
    RCC_APB1RSTR = 0xFFFFFFFFu;
    RCC_APB2RSTR = 0xFFFFFFFFu;
    RCC_AHB1RSTR = 0;
    RCC_AHB2RSTR = 0;
    RCC_APB1RSTR = 0;
    RCC_APB2RSTR = 0;
    RCC_AHB1ENR = 0;
    RCC_AHB2ENR = 0;
    RCC_APB1ENR = 0;
    RCC_APB2ENR = 0;
    sp = *(volatile uint32_t *)(uintptr_t)APP_BASE;
    pc = *(volatile uint32_t *)(uintptr_t)(APP_BASE + 4u);
    SCB_VTOR = APP_BASE;
    __asm__ volatile ("dsb\n\tisb" ::: "memory");
    __asm__ volatile ("msr msp, %0\n\tbx %1" :: "r"(sp), "r"(pc));
    for (;;)
        ;
}

static void start_app(void *ctx)
{
    (void)ctx;
    if (!ce_blt_image_ok(&blt))
        return;                                   /* not a valid program: stay */
    deinit_and_jump();
}

/* ---- reset cause (stm32_reset_cause.cpp) ---- */

/* The flags stay set for the application, which reads them for its own report and clears them
   (hw_fault_init): clearing them here would hide every watchdog reset from it. They are
   cleared (clear_reset_flags) once the bootloader stays instead: left set, the next reset by
   the pin would still read as a watchdog reset and the counters would never go back to 0. */
static int reset_cause(void)
{
    uint32_t csr = RCC_CSR;
    int c = CE_BLT_RST_OTHER;

    if (csr & ((1u << 30) | (1u << 29)))
        c = CE_BLT_RST_WDG;                       /* WWDGRSTF, IWDGRSTF */
    else if (csr & (1u << 28))
        c = CE_BLT_RST_SOFT;                      /* SFTRSTF */
    return c;
}

static void clear_reset_flags(void)
{
    RCC_CSR |= 1u << 24;                          /* RMVF */
}

/* ---- the LEDs ---- */

static void blink(uint32_t ms, int wd_reset, int waited)
{
    static uint32_t next;
    static int state;
    uint32_t period = waited ? 250u : 125u;       /* rusEFI: 125 ms (dual bank), x2 when waiting is over */

    if (!ce_time_before(ms, next) || next == 0u) {
        next = ms + period;
        state = !state;
        pin_write(p_led[0], state);               /* running */
        pin_write(p_led[1], state);               /* comm: OpenBltIsBoardOk() is true */
        pin_write(p_led[2], state);               /* warning */
        pin_write(p_led[3], wd_reset ? 1 : state);   /* red: on after a watchdog reset */
    }
}

/* ---- main ---- */

static unsigned char pend[CE_BLT_PKT_MAX + 1];
static unsigned pend_n;

int main(void)
{
    ce_blt_cfg c;
    ce_blt_hw hw;
    static char station[48];
    /* rusEFI's USB boards set BOOT_BACKDOOR_ENTRY_TIMEOUT_MS to 0 (the bootloader is entered
       by request only); cefi keeps the 200 ms wait of the default (ce_blt_cfg_defaults) unless
       the board defines BOARD_BLT_WAIT_MS */
    int cause, loop, wd = 0, usb_on, can_on = 0, app_checked = 0, staying = 0;
    unsigned i;

    cause = reset_cause();
    usb_on = hw_clock_init();                     /* USB needs the crystal's exact 48 MHz */
    timer_start();
    wdg_longest();

    ce_blt_sp_init(blt_shared);
    loop = ce_blt_reset_loop(blt_shared, cause, &wd);
    boot.stay = ce_blt_boot_requested(blt_shared) || loop;

    ce_blt_cfg_defaults(&c);
    c.app_base = APP_BASE;
    c.app_end = APP_END;
    c.unit = 4u;
#ifdef BOARD_BLT_WAIT_MS
    c.timeout_ms = BOARD_BLT_WAIT_MS;
#endif
    memcpy(station, "cefi.", 5);
    for (i = 0; BOARD_NAME[i] && i < sizeof(station) - 6u; i++)
        station[5u + i] = BOARD_NAME[i];
    c.station = station;
    memset(&hw, 0, sizeof(hw));
    hw.write = hw_write;
    hw.erase = hw_erase;
    hw.is_erased = hw_is_erased;
    hw.read = hw_read;
    hw.start_app = start_app;
    ce_blt_init(&blt, &c, &hw);
    ce_blt_ser_init(&ser);

    if (usb_on)
        usb_init();
#if BOARD_CAN
    can_on = can_ok = can_init();
#endif
    (void)can_on;

    for (;;) {
        uint32_t ms = ms_now();
        const uint8_t *p;
        size_t n, used = 0;

        IWDG_KR = 0xAAAAu;
        blink(ms, wd, boot.waited);

        if (usb_on) {
            usb_poll();
            if (pend_n && usb_tx(pend, pend_n))
                pend_n = 0;
            if (!pend_n) {
                n = usb_rx_peek(&p);
                while (used < n && !pend_n) {
                    unsigned len = ce_blt_ser_byte(&ser, p[used++], ms, c.cto[CE_BLT_IF_SERIAL]);

                    if (len) {
                        unsigned char r[CE_BLT_PKT_MAX + 1];
                        unsigned rn = ce_blt_rx(&blt, CE_BLT_IF_SERIAL, ser.pkt, len, r);

                        if (rn)
                            pend_n = ce_blt_ser_frame(pend, r, rn);
                    }
                }
                usb_rx_drop(used);
                if (pend_n && usb_tx(pend, pend_n))
                    pend_n = 0;
            }
        }
#if BOARD_CAN
        if (can_ok) {
            ce_can_frame f, r;
            int k;

            for (k = 0; k < 8 && can_rx(&f); k++)
                if (ce_blt_can_rx(&blt, &f, &r))
                    can_tx(&r);
        }
#endif
        if (!app_checked && ce_blt_boot_poll(&boot, &blt.cfg, ce_blt_connected(&blt), ms) == CE_BLT_START) {
            app_checked = 1;                      /* only once: the check reads the whole image */
            start_app(0);                         /* returns if there is no valid program */
            staying = 1;
            clear_reset_flags();
        }
        if (!staying && (boot.stay || boot.was_connected)) {
            staying = 1;
            clear_reset_flags();
        }
    }
}
