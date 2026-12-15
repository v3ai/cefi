/* periph.c - the other peripherals: auxiliary-output PWM, switch inputs, knock
 * sampling (ADC3 + DMA), CAN1 or CAN2, the SD card on SPI1/2/3, an on-board
 * wideband controller's UART and BOOT0/NRST, reboot and DFU. Which ones a board has,
 * and on which pins, comes from board_cfg.h. Platform code (C99). A copy of
 * src/plat/stm32f4/periph.c for the AT32F435: knock on a DMA channel with a request id,
 * bus clocks from the clock plan (144 MHz APB), CAN and UART timing computed from them.
 *
 * Translated from rusEFI firmware/ChibiOS/os/hal/ports/STM32/LLD/ADCv2/hal_adc_lld.c (AT32 branch), stm32_dmamux.h, firmware/hw_layer/ports/at32/at32_can.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "board_cfg.h"
#include "hw.h"
#include "ce_engine.h"
#include "ce_can.h"
#ifdef CE_BLT_APP
#include "shared.h"           /* the RAM shared with the bootloader */
#endif
#include "ce_msc.h"
#include "ce_cbus.h"
#include "ce_at32.h"

extern ce_engine eng;      /* main.c */

static void pin_mode(pin p, uint32_t mode, uint32_t otype, uint32_t pull)
{
    uint32_t s2 = 2u * p.bit;
    if (!p.port)
        return;
    GPIO_OTYPER(p.port) = (GPIO_OTYPER(p.port) & ~(1u << p.bit)) | (otype << p.bit);
    GPIO_PUPDR(p.port) = (GPIO_PUPDR(p.port) & ~(3u << s2)) | (pull << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (mode << s2);
}

static void __attribute__((unused)) pin_af(pin p, uint32_t af, uint32_t speed)
{
    uint32_t s2 = 2u * p.bit, s4 = 4u * (p.bit & 7u);
    if (!p.port)
        return;
    if (p.bit < 8u)
        GPIO_AFRL(p.port) = (GPIO_AFRL(p.port) & ~(0xFu << s4)) | (af << s4);
    else
        GPIO_AFRH(p.port) = (GPIO_AFRH(p.port) & ~(0xFu << s4)) | (af << s4);
    GPIO_OSPEEDR(p.port) = (GPIO_OSPEEDR(p.port) & ~(3u << s2)) | (speed << s2);
    pin_mode(p, 2u, 0u, 0u);
}

static inline void pin_write(pin p, int on)
{
    if (p.port)
        GPIO_BSRR(p.port) = on ? (1u << p.bit) : (1u << (p.bit + 16u));
}

/* a missing pin reads as `idle` */
static int pin_read_or(pin p, int idle)
{
    return p.port ? (int)((GPIO_IDR(p.port) >> p.bit) & 1u) : idle;
}

/* ================================================================ aux PWM (TIM2 CC2) */

static ce_pwm pwm;

static void pwm_apply(uint32_t now)
{
    p_u32 next;
    p_u32 mask = ce_pwm_run(&pwm, now, &next);

    hw_aux_write(mask);                            /* to the outputs the tune assigns */
    TIM2_CCR2 = next;
    TIM2_DIER |= 1u << 2;                          /* CC2IE */
    if (!ce_time_before(TIM2_CNT, next))
        TIM2_EGR = 1u << 2;
}

/* from TIM2_IRQHandler */
void hw_pwm_irq(void)
{
    pwm_apply(TIM2_CNT);
}

void hw_aux(const p_s32 *duty10, const p_u32 *hz)
{
    uint32_t now;
    int i;

    irq_disable();
    now = TIM2_CNT;
    for (i = 0; i < CE_NAUX; i++)
        ce_pwm_set(&pwm, i, hz[i], duty10[i], now);
    pwm_apply(now);
    irq_enable();
}

/* ================================================================ inputs */

static const pin p_ac = PIN_SW_AC, p_clu = PIN_SW_CLU, p_n2o = PIN_N2O;
static const pin p_vss = PIN_VSS, p_flex = PIN_FLEX;

uint32_t hw_din(uint32_t idle)
{
    return (pin_read_or(p_ac, (idle & CE_DIN_AC) != 0u) ? CE_DIN_AC : 0u) |
           (pin_read_or(p_clu, (idle & CE_DIN_CLUTCH) != 0u) ? CE_DIN_CLUTCH : 0u) |
           (pin_read_or(p_n2o, (idle & CE_DIN_N2O) != 0u) ? CE_DIN_N2O : 0u);
}

/* ================================================================ knock (ADC3, DMA2 channel 2) */

#define KN_MAX 1600u      /* 4.67 ms at 342857 Hz, the F4's window time (1024 at 218750 Hz); longer windows are cut short */
/* sample time code 5 (92.5 cycles) + 12.5 conversion cycles = 210 half cycles on the ADC
   clock (HCLK / 8: 36 MHz): 342857 Hz (ce_at32_adc_rate, host-tested). The STM32F4 board code samples at 218750 Hz; the knock window
   code takes the rate as an argument. The sample-time table (code 5 = 92.5 cycles) is from
   Artery's reference manual, which is not in the rusEFI tree. */
static uint32_t kn_fs;
static uint16_t kn_buf[2][KN_MAX];
static volatile int kn_cur, kn_active, kn_pos;
static volatile int kn_ready[2], kn_rpos[2];
static volatile uint32_t kn_n[2];

static const pin p_knock = PIN_KNOCK;

static void knock_init(void)
{
    uint32_t ch = BOARD_KNOCK_CH;

    if (!p_knock.port)
        return;
    pin_mode(p_knock, 3u, 0u, 0u);
    RCC_APB2ENR |= 1u << 10;                       /* ADC3 */
    (void)RCC_APB2ENR;
    kn_fs = ce_at32_adc_rate(hw_sysclk_hz(), ce_at32_adc_div_code(hw_sysclk_hz(), 36000000u) & 0xFu, 210u);
    ADC3_CR1 = 0;
    ADC3_CR2 = 1u;                                 /* ADON, then wait for the analog part (RDY) */
    for (ch = 0; !(ADC3_SR & ADC_SR_RDY) && ch < 100000u; ch++)
        ;
    ch = BOARD_KNOCK_CH;
    if (ch < 10u)                                  /* 92.5 cycles */
        ADC3_SMPR2 = 5u << (3u * ch);
    else
        ADC3_SMPR1 = 5u << (3u * (ch - 10u));
    ADC3_SQR1 = 0;                                 /* one conversion */
    ADC3_SQR3 = ch;
    ADC3_CR2 = 1u;                                 /* ADON, idle */
    DMA2_MUXSEL = 1u;
    DMA_MUXC(2) = DMAMUX_ADC3;
}

/* from the output queue (TIM2 interrupt): a window opens or closes */
void hw_knock_window(int pos, int on)
{
    uint32_t t;
    int b = kn_cur;

    if (!p_knock.port)
        return;
    if (on) {
        if (kn_active || kn_ready[b])
            return;                                /* still busy with the last one */
        DMA_CCR(2) = 0;
        DMA2_IFCR = 0xFu << 4;                     /* channel 2 flags */
        DMA_CPAR(2) = ADC3_DR_ADDR;
        DMA_CMAR(2) = (uint32_t)(uintptr_t)kn_buf[b];
        DMA_CNDTR(2) = KN_MAX;
        DMA_CCR(2) = (1u << 10) | (1u << 8) | (1u << 7) | 1u;   /* 16/16 bit, MINC, EN */
        ADC3_SR = 0;
        /* ADON, CONT, DMA and DDS (bit 9): the AT32 stops DMA requests at the end of a
           sequence unless DDS is set, so a one-channel window would get one sample
           (rusEFI's ChibiOS ADCv2 hal_adc_lld.c AT32 branch: "depth > 1 -> DDS";
           unit_tests/at32_adc/adc_dma_contract.c) */
        ADC3_CR2 = 1u | (1u << 1) | (1u << 8) | (1u << 9);
        ADC3_CR2 |= 1u << 30;                      /* SWSTART */
        kn_pos = pos;
        kn_active = 1;
        return;
    }
    if (!kn_active || pos != kn_pos)
        return;
    /* stop converting with ADABRT (CR2 bit 4) as rusEFI's ADCv2 AT32 branch does
       (hal_adc_lld.c:461-467); ADON stays set, so cycling it (the race rusEFI avoids) is
       not done, then CONT and DMA are cleared */
    ADC3_CR2 |= 1u << 4;
    for (t = 0; (ADC3_CR2 & (1u << 4)) && t < 100000u; t++)
        ;
    ADC3_CR2 = 1u;
    kn_n[b] = KN_MAX - DMA_CNDTR(2);
    DMA_CCR(2) = 0;
    kn_rpos[b] = pos;
    kn_ready[b] = 1;
    kn_active = 0;
    kn_cur = b ^ 1;
}

/* main loop: hand finished windows to the core */
void hw_knock_poll(void)
{
    int b;
    for (b = 0; b < 2; b++) {
        if (kn_ready[b]) {
            __asm__ volatile ("" ::: "memory");
            ce_knock_window(&eng, kn_rpos[b], (const p_u16 *)kn_buf[b], (int)kn_n[b], kn_fs);
            kn_ready[b] = 0;
        }
    }
}

/* ================================================================ CAN, 500 kbit/s */

#if BOARD_CAN == 2
#define CAN_FB 14u                 /* CAN2's first filter bank */
#define CAN_IRQ IRQ_CAN2_RX0
#define CAN_RCC ((1u << 25) | (1u << 26))   /* CAN1 owns the filters */
#define CANX   CAN2_BASE
#else
#define CAN_FB 0u
#define CAN_IRQ IRQ_CAN1_RX0
#define CAN_RCC (1u << 25)
#define CANX   CAN1_BASE
#endif

#define CRX 32u
#define CTX 32u
static ce_can_frame crx[CRX], ctx_q[CTX];
static volatile uint32_t crx_h, crx_t;
static uint32_t ctx_h, ctx_t;
static int can_ok;

int hw_can_init(int baud, int silent)
{
#if BOARD_CAN
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX;
    uint32_t t;
    p_u32 btr;

    can_ok = 0;                               /* set again only when the controller left init mode */
    pin_af(rx, 9u, 2u);
    pin_af(tx, 9u, 2u);
    RCC_APB1ENR |= CAN_RCC;
    (void)RCC_APB1ENR;
    CAN_MCR(CANX) = 1u;                       /* INRQ, leave sleep */
    for (t = 0; !(CAN_MSR(CANX) & 1u); t++)
        if (t > 100000u)
            return 0;
    /* the bit timing of the tune's rate: rusEFI's table for the 144 MHz APB (ce_cb_btr_at32), or, on the reset
       clock (no crystal), one computed for it (no rate fits: no bus); listen-only mode (can1ListenMode) is the silent bit */
    btr = ce_cb_btr_at32(baud);
    if (hw_pclk_hz() != 144000000u && ce_at32_can_btr(hw_pclk_hz(), ce_cb_bps(baud), &btr) != 0)
        return 0;
    CAN_BTR(CANX) = btr | (silent ? (1u << 31) : 0u);
    CAN_MCR(CANX) = 1u | (1u << 6) | (1u << 2);   /* + ABOM, TXFP */
    /* one filter (bank 0 for CAN1, 14 for CAN2): accept everything into FIFO 0 */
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
            return 0;                              /* no transceiver / bus stuck */
    CAN_IER(CANX) = 1u << 1;                  /* FMPIE0 */
    nvic_enable(CAN_IRQ, 3u);
    can_ok = 1;
    return 1;
#else
    (void)baud;
    (void)silent;
    return 0;                                      /* no CAN on this board */
#endif
}

static void can_rx_isr(void)
{
    while (CAN_RF0R(CANX) & 3u) {
        uint32_t ri = CAN_RI0R(CANX), dt = CAN_RDT0R(CANX);
        uint32_t lo = CAN_RDL0R(CANX), hi = CAN_RDH0R(CANX);
        uint32_t h = crx_h, n = (h + 1u) % CRX;
        CAN_RF0R(CANX) = 1u << 5;             /* RFOM0: release */
#ifdef CE_BLT_APP
        if (ri & 2u)
            continue;                              /* a remote frame is no data (rusEFI isOpenBltCanFrame) */
#endif
        if (n == crx_t)
            continue;                              /* full: drop */
        ce_can_frame *f = &crx[h];
        f->ext = (ri >> 2) & 1u;
        f->id = f->ext ? ri >> 3 : ri >> 21;
        f->len = (int)(dt & 0xFu) > 8 ? 8 : (int)(dt & 0xFu);
        for (int i = 0; i < 4; i++) {
            f->d[i] = (unsigned char)(lo >> (8 * i));
            f->d[4 + i] = (unsigned char)(hi >> (8 * i));
        }
        crx_h = n;
    }
}

void CAN1_RX0_IRQHandler(void);
void CAN2_RX0_IRQHandler(void);
void CAN1_RX0_IRQHandler(void) { can_rx_isr(); }
void CAN2_RX0_IRQHandler(void) { can_rx_isr(); }

int hw_can_rx(ce_can_frame *f)
{
    uint32_t t = crx_t;
    if (t == crx_h)
        return 0;
    *f = crx[t];
    crx_t = (t + 1u) % CRX;
    return 1;
}

int hw_can_tx(const ce_can_frame *f)
{
    uint32_t n = (ctx_h + 1u) % CTX;
    if (!can_ok || n == ctx_t)
        return 0;
    ctx_q[ctx_h] = *f;
    ctx_h = n;
    return 1;
}

/* main loop: move queued frames into free mailboxes */
void hw_can_poll(void)
{
    while (can_ok && ctx_t != ctx_h) {
        uint32_t tsr = CAN_TSR(CANX), m;
        const ce_can_frame *f = &ctx_q[ctx_t];
        uint32_t lo = 0, hi = 0;

        if (!(tsr & (7u << 26)))
            return;                                /* all three mailboxes busy */
        m = (tsr >> 24) & 3u;                      /* CODE: the next empty one */
        for (int i = 0; i < 4; i++) {
            lo |= (uint32_t)f->d[i] << (8 * i);
            hi |= (uint32_t)f->d[4 + i] << (8 * i);
        }
        CAN_TDTR(CANX, m) = (uint32_t)f->len & 0xFu;
        CAN_TDLR(CANX, m) = lo;
        CAN_TDHR(CANX, m) = hi;
        CAN_TIR(CANX, m) = (f->ext ? (f->id << 3) | (1u << 2) : f->id << 21) | 1u;   /* TXRQ */
        ctx_t = (ctx_t + 1u) % CTX;
    }
}

/* ================================================================ SD card, SPI mode */

/* Not ported: with PCLK at 144 MHz the slowest SPI divider (/256) gives 562 kHz, above
   the 400 kHz an SD card may be clocked at during initialisation. The AT32 SPI has an
   extra master clock divider for that (not in the rusEFI tree this was written from), and
   neither AT32 board in rusEFI has an SD card. */
#if BOARD_SD_SPI
#error "SD card on the AT32F435 is not ported (SPI initialisation clock)"
#endif
#define SPIB    SPI2_BASE
#define SPI_AF  5u
#define SPI_FAST 0u

#if BOARD_SD_SPI
static const pin sd_cs = PIN_SD_CS;
static int sd_hc;              /* block addressing (SDHC/SDXC) */

/* The card is never waited for in a loop. Everything below is a state machine that is
   stepped from the 1 ms main loop: hw_sd_tick() opens a budget of SD_BUDGET_US of SPI
   work for the tick, and a step sends or reads bytes only while the budget lasts. An
   operation that is not finished keeps its place and answers "busy". The timeouts
   count real time, so they hold across ticks. */
#define SD_BUDGET_US 100u

static uint32_t sd_end;        /* the budget of this tick ends here (hw_us) */

void hw_sd_tick(void)
{
    sd_end = hw_us() + SD_BUDGET_US;
}

static int sd_time_left(void)
{
    return (int32_t)(sd_end - hw_us()) > 0;
}

static uint8_t spi(uint8_t b)
{
    uint32_t t;
    for (t = 0; !(SPI_SR(SPIB) & 2u) && t < 100000u; t++)
        ;
    SPI_DR(SPIB) = b;
    for (t = 0; !(SPI_SR(SPIB) & 1u) && t < 100000u; t++)
        ;
    return (uint8_t)SPI_DR(SPIB);
}

static void __attribute__((unused)) spi_speed(uint32_t br)
{
    SPI_CR1(SPIB) = 0;
    SPI_CR1(SPIB) = (1u << 9) | (1u << 8) | (br << 3) | (1u << 2) | (1u << 6);   /* SSM SSI BR MSTR SPE */
}

static void sd_deselect(void)
{
    pin_write(sd_cs, 1);
    (void)spi(0xFF);
}

/* ---- one command: select, wait until the card is ready, send, wait for R1 ---- */

enum { C_IDLE, C_SEL, C_WAIT, C_SEND, C_RESP };

static struct {
    uint8_t st, cmd, app, i, r;
    uint32_t arg, app_arg, t0;
} sdc;

/* start a command; 0x80 | n is an application command (CMD55 first) */
static void sdc_begin(uint8_t cmd, uint32_t arg)
{
    sdc.app = 0;
    sdc.cmd = cmd;
    sdc.arg = arg;
    if (cmd & 0x80u) {
        sdc.app = (uint8_t)(cmd & 0x7Fu);
        sdc.app_arg = arg;
        sdc.cmd = 55u;
        sdc.arg = 0;
    }
    sdc.st = C_SEL;
}

/* 1 when finished: sdc.r is R1 (0xFF: no answer) and the card is still selected; 0 while
   it goes on */
static int sdc_step(void)
{
    uint8_t frame[6];
    int n;

    for (;;) {
        switch (sdc.st) {
        case C_SEL:
            sd_deselect();
            pin_write(sd_cs, 0);
            sdc.t0 = hw_us();
            sdc.i = 0;
            sdc.st = sdc.cmd != 0u ? C_WAIT : C_SEND;
            break;
        case C_WAIT:
            /* a card that is still busy with a write is polled a few bytes a step,
               for up to 500 ms, not in a loop: at least one byte, then while the
               tick's budget lasts (at the init clock a byte takes some 50 us) */
            for (n = 0; n < 8 && sdc.st == C_WAIT; n++) {
                if (spi(0xFF) == 0xFFu)
                    sdc.st = C_SEND;
                else if (!sd_time_left())
                    break;
            }
            if (sdc.st == C_WAIT) {
                if (hw_us() - sdc.t0 <= 500000u)
                    return 0;
                sdc.r = 0xFF;
                sdc.st = C_IDLE;
                return 1;
            }
            break;
        case C_SEND:
            frame[0] = (uint8_t)(0x40u | sdc.cmd);
            frame[1] = (uint8_t)(sdc.arg >> 24);
            frame[2] = (uint8_t)(sdc.arg >> 16);
            frame[3] = (uint8_t)(sdc.arg >> 8);
            frame[4] = (uint8_t)sdc.arg;
            frame[5] = sdc.cmd == 0u ? 0x95u : (sdc.cmd == 8u ? 0x87u : 0x01u);
            while (sdc.i < 6u) {
                if (!sd_time_left())
                    return 0;
                (void)spi(frame[sdc.i++]);
            }
            sdc.i = 0;
            sdc.r = 0xFF;
            sdc.st = C_RESP;
            break;
        case C_RESP:
            while (sdc.i < 10u && (sdc.r & 0x80u)) {
                if (!sd_time_left())
                    return 0;
                sdc.r = spi(0xFF);
                sdc.i++;
            }
            if (sdc.app && sdc.r <= 1u) {          /* CMD55 accepted: now the command */
                sdc.cmd = sdc.app;
                sdc.arg = sdc.app_arg;
                sdc.app = 0;
                sdc.st = C_SEL;
                break;
            }
            sdc.app = 0;
            sdc.st = C_IDLE;
            return 1;
        default:
            return 1;
        }
    }
}

/* ---- start-up: pins, clock, reset, voltage check, ACMD41 until ready ---- */

enum { I_PINS, I_CLK, I_CMD0, I_CMD8, I_R7, I_ACMD41, I_CMD58, I_OCR, I_CMD16, I_CMD9, I_CSDTOK, I_CSD, I_DONE };

static struct {
    uint8_t st, i, v2, ocr[4], csd[16];
    uint32_t t0;
} sdi;
static p_u32 sd_nblocks;       /* capacity in 512-byte blocks from the CSD, 0 if unknown */

p_u32 hw_sd_blocks(void)
{
    return sd_nblocks;
}

/* 1: card ready, -1: no card (or not a usable one), 0: not finished; call every tick */
int hw_sd_init_step(void)
{
#if BOARD_SD_SPI
    static const pin sck = PIN_SD_SCK, miso = PIN_SD_MISO, mosi = PIN_SD_MOSI;

    for (;;) {
        switch (sdi.st) {
        case I_PINS:
            pin_mode(sd_cs, 1u, 0u, 0u);
            pin_write(sd_cs, 1);
            pin_af(sck, SPI_AF, 2u);
            pin_af(miso, SPI_AF, 2u);
            pin_af(mosi, SPI_AF, 2u);
            GPIO_PUPDR(miso.port) = (GPIO_PUPDR(miso.port) & ~(3u << (2u * miso.bit))) |
                                    (1u << (2u * miso.bit));   /* MISO pull-up */
#if BOARD_SD_SPI == 1
            RCC_APB2ENR |= 1u << 12;                       /* SPI1 */
            (void)RCC_APB2ENR;
#else
            RCC_APB1ENR |= BOARD_SD_SPI == 3 ? 1u << 15 : 1u << 14;   /* SPI3 / SPI2 */
            (void)RCC_APB1ENR;
#endif
            spi_speed(7u);                                 /* /256: 164 or 328 kHz for start-up */
            sdi.i = 0;
            sdi.st = I_CLK;
            break;
        case I_CLK:
            while (sdi.i < 10u) {                          /* 80 clocks with the card unselected */
                if (!sd_time_left())
                    return 0;
                (void)spi(0xFF);
                sdi.i++;
            }
            sdc_begin(0u, 0);
            sdi.st = I_CMD0;
            break;
        case I_CMD0:
            if (!sdc_step())
                return 0;
            if (sdc.r != 1u)
                goto fail;                                 /* no card */
            sdc_begin(8u, 0x1AAu);
            sdi.st = I_CMD8;
            break;
        case I_CMD8:
            if (!sdc_step())
                return 0;
            sdi.v2 = 0;
            sdi.i = 0;
            if (sdc.r == 1u) {
                sdi.st = I_R7;
            } else {
                sdi.t0 = hw_us();
                sdc_begin(0x80u | 41u, 0);
                sdi.st = I_ACMD41;
            }
            break;
        case I_R7:
            while (sdi.i < 4u) {
                if (!sd_time_left())
                    return 0;
                sdi.ocr[sdi.i++] = spi(0xFF);
            }
            if (sdi.ocr[2] != 1u || sdi.ocr[3] != 0xAAu)
                goto fail;
            sdi.v2 = 1;
            sdi.t0 = hw_us();
            sdc_begin(0x80u | 41u, 0x40000000u);
            sdi.st = I_ACMD41;
            break;
        case I_ACMD41:
            if (!sdc_step())
                return 0;
            if (sdc.r != 0u) {                             /* still starting up: try again */
                if (hw_us() - sdi.t0 > 1000000u)
                    goto fail;
                sdc_begin(0x80u | 41u, sdi.v2 ? 0x40000000u : 0u);
                return 0;                                  /* next tick */
            }
            sd_hc = 0;
            if (sdi.v2) {
                sdc_begin(58u, 0);
                sdi.st = I_CMD58;
            } else {
                sdc_begin(16u, 512u);
                sdi.st = I_CMD16;
            }
            break;
        case I_CMD58:
            if (!sdc_step())
                return 0;
            if (sdc.r == 0u) {
                sdi.i = 0;
                sdi.st = I_OCR;
            } else {
                sdc_begin(16u, 512u);
                sdi.st = I_CMD16;
            }
            break;
        case I_OCR:
            while (sdi.i < 4u) {
                if (!sd_time_left())
                    return 0;
                sdi.ocr[sdi.i++] = spi(0xFF);
            }
            sd_hc = (sdi.ocr[0] & 0x40u) != 0u;
            if (sd_hc) {
                sdc_begin(9u, 0);                          /* the card's size */
                sdi.st = I_CMD9;
            } else {
                sdc_begin(16u, 512u);
                sdi.st = I_CMD16;
            }
            break;
        case I_CMD16:
            if (!sdc_step())
                return 0;
            sdc_begin(9u, 0);
            sdi.st = I_CMD9;
            break;
        case I_CMD9:                                       /* CSD: R1, then a data block of 16 bytes */
            if (!sdc_step())
                return 0;
            sd_nblocks = 0u;                               /* unknown unless the read below works */
            if (sdc.r != 0u) {
                sdi.st = I_DONE;
            } else {
                sdi.t0 = hw_us();
                sdi.st = I_CSDTOK;
            }
            break;
        case I_CSDTOK:
            for (sdi.i = 0; sdi.i < 8u; sdi.i++) {
                uint8_t tok = spi(0xFF);

                if (tok == 0xFEu) {
                    sdi.i = 0;
                    sdi.st = I_CSD;
                    break;
                }
                if (tok != 0xFFu) {
                    sdi.st = I_DONE;
                    break;
                }
            }
            if (sdi.st == I_CSDTOK) {
                if (hw_us() - sdi.t0 > 200000u)
                    sdi.st = I_DONE;
                else
                    return 0;
            }
            sdi.i = 0;
            break;
        case I_CSD:                                        /* 16 bytes and the CRC */
            while (sdi.i < 18u) {
                uint8_t b;

                if (!sd_time_left())
                    return 0;
                b = spi(0xFF);
                if (sdi.i < 16u)
                    sdi.csd[sdi.i] = b;
                sdi.i++;
            }
            sd_nblocks = ce_msc_csd_blocks(sdi.csd);
            sdi.st = I_DONE;
            break;
        case I_DONE:
            sd_deselect();
            spi_speed(SPI_FAST);                           /* 21 MHz */
            return 1;
        default:
            return -1;
        }
    }
fail:
    sd_deselect();
    sdi.st = I_PINS;                                       /* a new attempt starts over */
    return -1;
#else
    return -1;                                             /* no card slot on this board */
#endif
}

/* ---- sector transfers: one request at a time, repeated until it answers ---- */

enum { R_NONE, R_RD, R_WR };
enum { T_CMD, T_TOKEN, T_DATA, T_RESP, T_BUSY };

static struct {
    uint8_t op, st;
    uint16_t i;
    uint32_t lba, t0;
    void *buf;
} sdt;

/* 1 done, -1 failed, 0 going on */
static int sdt_step(void)
{
    uint8_t tok;
    int n;

    for (;;) {
        switch (sdt.st) {
        case T_CMD:
            if (!sdc_step())
                return 0;
            if (sdc.r != 0u)
                return -1;
            sdt.i = 0;
            sdt.t0 = hw_us();
            sdt.st = sdt.op == R_RD ? T_TOKEN : T_DATA;
            break;
        case T_TOKEN:                                      /* read: wait for the data token */
            for (n = 0; n < 8; n++) {
                tok = spi(0xFF);
                if (tok == 0xFEu) {
                    sdt.i = 0;
                    sdt.st = T_DATA;
                    break;
                }
                if (tok != 0xFFu)
                    return -1;
            }
            if (sdt.st == T_TOKEN) {
                if (hw_us() - sdt.t0 > 200000u)
                    return -1;
                return 0;
            }
            break;
        case T_DATA:
            if (sdt.op == R_RD) {
                while (sdt.i < 514u) {                     /* 512 bytes and the CRC */
                    if (!sd_time_left())
                        return 0;
                    tok = spi(0xFF);
                    if (sdt.i < 512u)
                        ((uint8_t *)sdt.buf)[sdt.i] = tok;
                    sdt.i++;
                }
                return 1;
            }
            /* write: 0xFF, the token, 512 bytes, two CRC bytes */
            while (sdt.i < 516u) {
                if (!sd_time_left())
                    return 0;
                if (sdt.i == 0u)
                    (void)spi(0xFF);
                else if (sdt.i == 1u)
                    (void)spi(0xFE);
                else if (sdt.i < 514u)
                    (void)spi(((const uint8_t *)sdt.buf)[sdt.i - 2u]);
                else
                    (void)spi(0xFF);
                sdt.i++;
            }
            sdt.st = T_RESP;
            break;
        case T_RESP:
            if (!sd_time_left())
                return 0;
            if ((spi(0xFF) & 0x1Fu) != 0x05u)
                return -1;                                 /* data not accepted */
            sdt.t0 = hw_us();
            sdt.st = T_BUSY;
            break;
        case T_BUSY:                                       /* the card is programming: one poll a tick */
            if (spi(0xFF) == 0xFFu)
                return 1;
            return hw_us() - sdt.t0 > 500000u ? -1 : 0;
        default:
            return -1;
        }
    }
}

/* 0 done, 1 busy (call again with the same arguments), -1 failed */
static int sd_xfer(uint8_t op, p_u32 lba, void *buf)
{
    int r;

    if (sdt.op == R_NONE) {
        sdt.op = op;
        sdt.lba = lba;
        sdt.buf = buf;
        sdt.st = T_CMD;
        sdc_begin(op == R_RD ? 17u : 24u, sd_hc ? lba : lba * 512u);
    } else if (sdt.op != op || sdt.lba != lba || sdt.buf != buf) {
        return -1;                                         /* not the request in progress */
    }
    r = sdt_step();
    if (r == 0)
        return 1;
    sdt.op = R_NONE;
    sd_deselect();
    return r > 0 ? 0 : -1;
}

int hw_sd_read(void *ctx, p_u32 lba, unsigned char *buf)
{
    (void)ctx;
    return sd_xfer(R_RD, lba, buf);
}

int hw_sd_write(void *ctx, p_u32 lba, const unsigned char *buf)
{
    (void)ctx;
    return sd_xfer(R_WR, lba, (void *)(uintptr_t)buf);
}

#else /* no card slot on this board (a board without BOARD_SD_SPI, e.g. the Frankenso) */
void hw_sd_tick(void) { }
int hw_sd_init_step(void) { return -1; }
p_u32 hw_sd_blocks(void) { return 0u; }
int hw_sd_read(void *ctx, p_u32 lba, unsigned char *buf)
{
    (void)ctx; (void)lba; (void)buf;
    return -1;
}
int hw_sd_write(void *ctx, p_u32 lba, const unsigned char *buf)
{
    (void)ctx; (void)lba; (void)buf;
    return -1;
}
#endif /* BOARD_SD_SPI */

/* ================================================================ wideband UART + pins */

#if BOARD_HAS_WBO
static const pin wbo_boot0 = PIN_WBO_BOOT0, wbo_nrst = PIN_WBO_NRST;

void hw_wbo_uart(int on)
{
    static const pin tx = PIN_WBO_TX, rx = PIN_WBO_RX;

    if (!on) {
        USART3_CR1 = 0;
        pin_mode(tx, 0u, 0u, 0u);
        pin_mode(rx, 0u, 0u, 0u);
        return;
    }
    pin_af(tx, 7u, 1u);
    pin_af(rx, 7u, 1u);
    RCC_APB1ENR |= 1u << 18;                       /* USART3 */
    (void)RCC_APB1ENR;
    USART3_CR1 = 0;
    USART3_BRR = ce_at32_usart_div(hw_pclk_hz(), 115200u);   /* 144 MHz / 1250 = 115200 */
    USART3_CR1 = (1u << 13) | (1u << 12) | (1u << 10) | (1u << 3) | (1u << 2);  /* UE, 9 bits, even parity, TE, RE */
}

int hw_wbo_getc(void)
{
    uint32_t sr = USART3_SR;
    if (sr & (1u << 5))
        return (int)(USART3_DR & 0xFFu);
    if (sr & 0xFu)
        (void)USART3_DR;                           /* clear overrun / framing errors */
    return -1;
}

void hw_wbo_putc(int c)
{
    uint32_t t;
    for (t = 0; !(USART3_SR & (1u << 7)) && t < 100000u; t++)
        ;
    USART3_DR = (uint32_t)c & 0xFFu;
}

void hw_wbo_pins(int boot0, int nrst)
{
    pin_write(wbo_boot0, boot0);
    pin_mode(wbo_boot0, 1u, 0u, 0u);
    pin_write(wbo_nrst, nrst);                     /* open drain: 1 releases reset */
    pin_mode(wbo_nrst, 1u, 1u, 0u);
}
#else
/* no on-board wideband controller: nothing to flash */
void hw_wbo_uart(int on) { (void)on; }
int hw_wbo_getc(void) { return -1; }
void hw_wbo_putc(int c) { (void)c; }
void hw_wbo_pins(int boot0, int nrst) { (void)boot0; (void)nrst; }
#endif

/* ================================================================ reset, DFU */

__attribute__((section(".noinit"))) static volatile uint32_t dfu_magic;
#define DFU_MAGIC 0xDF00B007u

/* mode: HW_REBOOT_NORMAL, HW_REBOOT_DFU (the ST ROM bootloader), HW_REBOOT_BLT (the OpenBLT
   bootloader: needs the build behind it) */
void hw_reboot(int mode)
{
    irq_disable();
    hw_outputs_safe();
#ifdef CE_BLT_APP
    /* the bootloader owns the reset vector: it takes the request from the shared RAM parameters
       (jump_to_openblt: SharedParamsInit, byte 0 = 1; src/plat/blt/blt_shared.c). The AT32 has no
       DFU hand-over (HW_NO_DFU), so the DFU byte is never set here. */
    blt_app_request(mode == HW_REBOOT_BLT, 0u);
#else
    dfu_magic = mode == HW_REBOOT_DFU ? DFU_MAGIC : 0u;
#endif
    SCB_AIRCR = 0x05FA0004u;
    for (;;)
        ;
}

/* from Reset_Handler: no-op. A jump to the AT32F435's boot memory has not been checked
   on hardware and rusEFI does not use its DFU start-up on the AT32 (at32_common.mk has
   rusEfiStartup.S commented out), so main.c answers CE_SYS_DFU with an error and a stray
   magic value is cleared and ignored. */
void hw_dfu_check(void)
{
    dfu_magic = 0;
}

/* ================================================================ set-up */

void hw_periph_init(void)
{
    pin_mode(p_ac, 0u, 0u, 1u);                    /* inputs with pull-ups for older boards */
    pin_mode(p_clu, 0u, 0u, 1u);
    pin_mode(p_n2o, 0u, 0u, 2u);                   /* pull-down: open = not armed */
    pin_mode(p_vss, 0u, 0u, 0u);
    pin_mode(p_flex, 0u, 0u, 0u);
    ce_pwm_init(&pwm);
    knock_init();
}
