/* periph.c - the other peripherals: auxiliary-output PWM, switch inputs, knock
 * sampling (ADC3 + DMA), FDCAN1 or FDCAN2, the SD card on SPI1/2/3, an on-board
 * wideband controller's UART and BOOT0/NRST, reboot and DFU. Which ones a board has,
 * and on which pins, comes from board_cfg.h. Platform code (C99), per RM0433.
 * Structure and logic are ../stm32f4/periph.c's (the PWM, the inputs and the whole SD
 * state machine are the same code); knock, CAN, the SPI byte exchange, the USART and the
 * ROM bootloader address are the H7's. */
/* The FDCAN set-up follows ChibiOS (C) Giovanni Di Sirio, Apache License 2.0, as vendored in
 * rusEFI at 4185dc5: os/hal/ports/STM32/LLD/FDCANv2/hal_can_lld.c (message RAM layout,
 * can_lld_start, receive and transmit) and the nominal bit timing of rusEFI's
 * hw_layer/ports/stm32/stm32_can.cpp; USART and SPI v2 per RM0433. */
#include "board_cfg.h"
#include "hw.h"
#include "adc.h"
#include "board_ram.h"
#include "ce_engine.h"
#include "ce_can.h"
#ifdef CE_BLT_APP
#include "shared.h"           /* the RAM shared with the bootloader */
#endif
#include "ce_msc.h"
#include "ce_cbus.h"
#include "ce_h7.h"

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

static void pin_af(pin p, uint32_t af, uint32_t speed) __attribute__((unused));   /* a board without CAN, SD or WBO has none */
static void pin_af(pin p, uint32_t af, uint32_t speed)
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


/* ================================================================ knock (ADC3, DMA2 S1) */

#define KN_MAX 1024u
/* 16 MHz ADC clock / (64.5 sample + 6.5 SAR cycles at 12 bit). Deviation from rusEFI
   (software_knock.cpp: KNOCK_SAMPLE_RATE / (isStm32H7revisionV() ? 2 : 1)): on
   revision V silicon (DBGMCU_IDC REV_ID 0x2003) the ADC runs at half this rate, so the
   nominal rate is halved there. Beyond rusEFI, the rate is also measured per window (the
   samples taken over the microseconds the window was open): the nearer of the full and the
   half rate is taken, whatever the revision says, and then refined to the measured rate when
   that is within 25 % of it. A window too short to measure uses the revision's rate. */
#define KN_FS_NOM  225352u
#define KN_REV_V   0x2003u
static uint32_t kn_fs_nom = KN_FS_NOM;
static volatile uint32_t kn_t0[2], kn_us[2];
/* DMA targets: the non-cacheable SRAM1 window (startup.c) */
static uint16_t kn_buf[2][KN_MAX] CE_RAM_DMA __attribute__((aligned(32)));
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
    if ((DBGMCU_IDCODE >> 16) == KN_REV_V)
        kn_fs_nom = KN_FS_NOM / 2u;
    RCC_AHB4ENR |= 1u << 24;                       /* ADC3 */
    (void)RCC_AHB4ENR;
    ADC_CCR(ADC3_COMMON) = 2u << 18;               /* async clock (per_ck 64 MHz) / 4 = 16 MHz */
    if (!adc_power_up(ADC3_BASE))
        return;
    if (ch < 10u)                                  /* 64.5 cycles */
        ADC_SMPR1(ADC3_BASE) = 5u << (3u * ch);
    else
        ADC_SMPR2(ADC3_BASE) = 5u << (3u * (ch - 10u));
    ADC_PCSEL(ADC3_BASE) = 1u << ch;
    ADC_SQR1(ADC3_BASE) = ch << 6;                 /* one conversion (L = 0), SQ1 = ch */
    ADC_CFGR2(ADC3_BASE) = 0;
}

/* from the output queue (TIM2 interrupt): a window opens or closes */
void hw_knock_window(int pos, int on)
{
    int b = kn_cur;
    uint32_t t;

    if (!p_knock.port)
        return;
    if (on) {
        if (kn_active || kn_ready[b])
            return;                                /* still busy with the last one */
        DMA2_S1CR = 0;
        while (DMA2_S1CR & 1u)
            ;
        DMAMUX1_CCR(9) = DMAREQ_ADC3;              /* DMA2 stream 1 <- ADC3 */
        DMA2_LIFCR = 0x3Du << 6;                   /* stream 1 flags */
        DMA2_S1PAR = ADC_DR_ADDR(ADC3_BASE);
        DMA2_S1M0AR = (uint32_t)(uintptr_t)kn_buf[b];
        DMA2_S1NDTR = KN_MAX;
        DMA2_S1FCR = 0;
        DMA2_S1CR = (1u << 13) | (1u << 11) | (1u << 10) | 1u;   /* 16/16 bit, MINC, EN */
        ADC_ISR(ADC3_BASE) = 0x1Eu;                /* EOSMP EOC EOS OVR */
        ADC_CFGR(ADC3_BASE) = 1u | (6u << 2) | (1u << 12) | (1u << 13);   /* DMA one shot, 12 bit, OVRMOD, CONT */
        ADC_CR(ADC3_BASE) |= 1u << 2;              /* ADSTART */
        kn_pos = pos;
        kn_t0[b] = hw_us();
        kn_active = 1;
        return;
    }
    if (!kn_active || pos != kn_pos)
        return;
    ADC_CR(ADC3_BASE) |= 1u << 4;                  /* ADSTP: stop converting */
    for (t = 0; (ADC_CR(ADC3_BASE) & ((1u << 2) | (1u << 4))) && t < 100000u; t++)
        ;
    kn_us[b] = hw_us() - kn_t0[b];
    kn_n[b] = KN_MAX - DMA2_S1NDTR;
    DMA2_S1CR = 0;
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
            uint32_t fs = kn_fs_nom, n = kn_n[b], us = kn_us[b];

            if (n < KN_MAX && us >= 100u) {        /* a full buffer ended before the close: no rate */
                uint32_t m = n * 1000000u / us;    /* n < 1024: no overflow */

                fs = m > KN_FS_NOM * 3u / 4u ? KN_FS_NOM : KN_FS_NOM / 2u;
                if (m >= fs - fs / 4u && m <= fs + fs / 4u)
                    fs = m;
            }
            ce_knock_window(&eng, kn_rpos[b], (const p_u16 *)kn_buf[b], (int)n, fs);
            kn_ready[b] = 0;
        }
    }
}

/* ================================================================ FDCAN, classic CAN */

#if BOARD_CAN == 2
#define CAN_IRQ IRQ_FDCAN2_IT0
#define CANX    FDCAN2_BASE
#else
#define CAN_IRQ IRQ_FDCAN1_IT0
#define CANX    FDCAN1_BASE
#endif

#define CAN_KERNEL_HZ 80000000UL   /* PLL1_Q (clock.c) */

/* The message RAM (10 KB, shared by both controllers; cefi uses one) holds: RX FIFO 0 at
   word 0, 16 elements; the TX FIFO at word 128, 8 elements. An element is 4 words for
   8 data bytes: two header words and the data (ce_h7_fdcan_pack / _unpack). The filter
   lists are empty and the global filter sends every standard and extended data frame to
   RX FIFO 0. */
#define CAN_RX_ELEMS 16u
#define CAN_TX_ELEMS 8u
#define CAN_RX_WORD  0u
#define CAN_TX_WORD  128u

#define CRX 32u
#define CTX 32u
static ce_can_frame crx[CRX], ctx_q[CTX];
static volatile uint32_t crx_h, crx_t;
static uint32_t ctx_h, ctx_t;
static int can_ok;

static int can_wait(uint32_t mask, uint32_t want) __attribute__((unused));
static int can_wait(uint32_t mask, uint32_t want)
{
    uint32_t t;
    for (t = 0; (FDCAN_CCCR(CANX) & mask) != want; t++)
        if (t > 1000000u)
            return 0;
    return 1;
}

int hw_can_init(int baud, int silent)
{
#if BOARD_CAN
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX;
    uint32_t w;
    p_u32 nbtp, bps = ce_cb_bps(baud);

    can_ok = 0;                                    /* set again only when the controller joined the bus */
    /* the bit timing of the tune's rate, rusEFI's table (ce_h7_fdcan_nbtp); an unknown rate is 500 kbit/s,
       as rusEFI's findCanConfig() */
    if (!ce_h7_fdcan_nbtp(CAN_KERNEL_HZ, bps ? bps : 500000UL, &nbtp))
        return 0;
    pin_af(rx, 9u, 2u);
    pin_af(tx, 9u, 2u);
    RCC_APB1HENR |= 1u << 8;                       /* FDCAN (both controllers) */
    (void)RCC_APB1HENR;
    FDCAN_CCCR(CANX) &= ~(1u << 4);                /* CSR = 0: clock running */
    if (!can_wait(1u << 3, 0u))                    /* CSA = 0 */
        return 0;
    FDCAN_CCCR(CANX) |= 1u;                        /* INIT: off the bus (a restart with other settings) */
    if (!can_wait(1u, 1u))
        return 0;
    for (w = 0; w < SRAMCAN_WORDS; w++)            /* clear the message RAM (ECC) */
        REG(SRAMCAN_BASE + 4u * w) = 0;
    FDCAN_CCCR(CANX) |= 1u << 1;                   /* CCE: configuration change */
    /* Deviation from nothing: like ChibiOS's FDCANv2 and rusEFI, the clock calibration
       unit (FDCAN_CCFG) is left at its reset value (bypass, CDIV /1), so the kernel clock
       PLL1_Q = 80 MHz is the time-quantum clock. An earlier version wrote 0 there, which
       clears BCC (bypass) and could have switched to the calibration unit. */
    FDCAN_NBTP(CANX) = nbtp;                       /* 500 kbit/s: 16 quanta of 125 ns, sample point 87.5 % */
    /* listen-only mode (can1ListenMode) is bus monitoring: CCCR.MON, writable with INIT and CCE set */
    if (silent)
        FDCAN_CCCR(CANX) |= 1u << 5;
    else
        FDCAN_CCCR(CANX) &= ~(1u << 5);
    FDCAN_GFC(CANX) = 3u;                          /* RRFS, RRFE: drop remote frames; the rest to FIFO 0 */
    FDCAN_SIDFC(CANX) = 0;                         /* no filter elements */
    FDCAN_XIDFC(CANX) = 0;
    FDCAN_RXF0C(CANX) = (CAN_RX_ELEMS << 16) | (CAN_RX_WORD << 2);
    FDCAN_RXF1C(CANX) = (CAN_RX_ELEMS * 4u) << 2;  /* FIFO 1: no elements */
    FDCAN_RXBC(CANX) = (CAN_RX_ELEMS * 4u) << 2;
    FDCAN_RXESC(CANX) = 0;                         /* 8-byte data fields */
    FDCAN_TXBC(CANX) = (CAN_TX_ELEMS << 24) | (CAN_TX_WORD << 2);   /* FIFO mode, no dedicated buffers */
    FDCAN_TXESC(CANX) = 0;
    FDCAN_TXEFC(CANX) = (CAN_TX_WORD + CAN_TX_ELEMS * 4u) << 2;     /* no event FIFO */
    FDCAN_IR(CANX) = 0xFFFFFFFFu;
    FDCAN_IE(CANX) = 1u;                           /* RF0NE: a message in FIFO 0 */
    FDCAN_ILS(CANX) = 0;                           /* every source on line 0 */
    FDCAN_ILE(CANX) = 1u;                          /* EINT0 */
    FDCAN_CCCR(CANX) &= ~1u;                       /* leave initialisation: join the bus */
    if (!can_wait(1u, 0u))
        return 0;                                  /* no transceiver / bus stuck */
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
    FDCAN_IR(CANX) = 1u;                           /* RF0N: clear first, then drain */
    dsb();
    while ((FDCAN_RXF0S(CANX) & 0x7Fu) != 0u) {
        uint32_t get = (FDCAN_RXF0S(CANX) >> 8) & 0x3Fu;
        uint32_t base = SRAMCAN_BASE + 4u * (CAN_RX_WORD + 4u * get);
        uint32_t h = crx_h, n = (h + 1u) % CRX;
        p_u32 w[4];
        int i;

        for (i = 0; i < 4; i++)
            w[i] = REG(base + 4u * (uint32_t)i);
        FDCAN_RXF0A(CANX) = get;                   /* release the element */
        /* a remote frame never gets here: the global filter rejects them (GFC RRFS, RRFE), which is
           also rusEFI's isOpenBltCanFrame rule for the application behind the bootloader */
        if (n == crx_t)
            continue;                              /* full: drop */
        ce_h7_fdcan_unpack(w, &crx[h]);
        crx_h = n;
    }
    dsb();
}

void FDCAN1_IT0_IRQHandler(void);
void FDCAN2_IT0_IRQHandler(void);
void FDCAN1_IT0_IRQHandler(void) { can_rx_isr(); }
void FDCAN2_IT0_IRQHandler(void) { can_rx_isr(); }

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

/* main loop: move queued frames into the TX FIFO */
void hw_can_poll(void)
{
    if (can_ok && (FDCAN_PSR(CANX) & (1u << 7)))   /* BO: bus off, the controller stopped itself */
        FDCAN_CCCR(CANX) &= ~1u;                   /* restart: the F4 had automatic bus-off recovery */
    while (can_ok && ctx_t != ctx_h) {
        uint32_t qs = FDCAN_TXFQS(CANX), put, base;
        p_u32 w[4];
        int i;

        if (qs & (1u << 21))
            return;                                /* TFQF: the FIFO is full */
        put = (qs >> 16) & 0x1Fu;
        base = SRAMCAN_BASE + 4u * (CAN_TX_WORD + 4u * put);
        ce_h7_fdcan_pack(&ctx_q[ctx_t], w);
        for (i = 0; i < 4; i++)
            REG(base + 4u * (uint32_t)i) = w[i];
        dsb();
        FDCAN_TXBAR(CANX) = 1u << put;             /* request the transmission */
        ctx_t = (ctx_t + 1u) % CTX;
    }
}

/* ================================================================ SD card, SPI mode */

/* SPI1 on APB2, SPI2 and SPI3 on APB1; all three take their kernel clock from PLL1_Q
   (80 MHz): /4 = 20 MHz for transfers, /256 = 312.5 kHz for card start-up. */
#if BOARD_SD_SPI == 1
#define SPIB    SPI1_BASE
#define SPI_AF  5u
#elif BOARD_SD_SPI == 3
#define SPIB    SPI3_BASE
#define SPI_AF  6u
#else
#define SPIB    SPI2_BASE
#define SPI_AF  5u
#endif
#define SPI_FAST 1u                /* MBR code: /4 */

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

/* One byte, full duplex. The H7's SPI works in transactions: one frame (TSIZE = 1) is
   set up, the byte pushed into the transmit FIFO, CSTART given, and the transaction
   ends with EOT; SPE is dropped again so the next one starts clean. */
static uint8_t spi(uint8_t b)
{
    uint32_t t;
    uint8_t r = 0xFFu;

    SPI_CR2(SPIB) = 1u;                            /* TSIZE */
    SPI_CR1(SPIB) = (1u << 12) | 1u;               /* SSI, SPE */
    SPI_TXDR8(SPIB) = b;
    SPI_CR1(SPIB) |= 1u << 9;                      /* CSTART */
    for (t = 0; !(SPI_SR(SPIB) & (1u << 3)) && t < 100000u; t++)   /* EOT */
        ;
    if (SPI_SR(SPIB) & (1u << 3))
        r = SPI_RXDR8(SPIB);
    SPI_IFCR(SPIB) = 0xFF8u;                       /* EOTC, TXTFC, UDRC, OVRC, CRCEC, TIFREC, MODFC, TSERFC, SUSPC */
    SPI_CR1(SPIB) = 1u << 12;                      /* SPE off */
    return r;
}

/* br: the MBR code, 0 = /2 .. 7 = /256 */
static void spi_speed(uint32_t br) __attribute__((unused));
static void spi_speed(uint32_t br)
{
    SPI_CR1(SPIB) = 1u << 12;                      /* SSI, disabled */
    SPI_CFG1(SPIB) = (br << 28) | 7u;              /* 8-bit frames */
    SPI_CFG2(SPIB) = (1u << 31) | (1u << 26) | (1u << 22);   /* AFCNTR, SSM, MASTER; mode 0 */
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
            RCC_APB1LENR |= BOARD_SD_SPI == 3 ? 1u << 15 : 1u << 14;   /* SPI3 / SPI2 */
            (void)RCC_APB1LENR;
#endif
            spi_speed(7u);                                 /* /256: 312.5 kHz for start-up */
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
            spi_speed(SPI_FAST);                           /* 20 MHz */
            return 1;
        default:
            return -1;
        }
    }
fail:
    sd_deselect();
    sdi.st = I_PINS;                                       /* a new attempt starts over */
    return -1;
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
    RCC_APB1LENR |= 1u << 18;                      /* USART3 */
    (void)RCC_APB1LENR;
    USART3_CR1 = 0;
    USART3_BRR = 868u;                             /* 100 MHz / 868 = 115207 baud (0.007 %) */
    USART3_CR1 = (1u << 12) | (1u << 10) | (1u << 3) | (1u << 2) | 1u;   /* M0: 9 bits, PCE (even), TE, RE, UE */
}

int hw_wbo_getc(void)
{
    uint32_t isr = USART3_ISR;
    if (isr & (1u << 5))                           /* RXNE */
        return (int)(USART3_RDR & 0xFFu);
    if (isr & 0xFu) {                              /* PE, FE, NF, ORE */
        USART3_ICR = 0xFu;                         /* clear them */
    }
    return -1;
}

void hw_wbo_putc(int c)
{
    uint32_t t;
    for (t = 0; !(USART3_ISR & (1u << 7)) && t < 100000u; t++)   /* TXE */
        ;
    USART3_TDR = (uint32_t)c & 0xFFu;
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
/* the reset flags of this start (RCC_RSR): hw_dfu_check takes and clears them before .bss is set up, so they are
   kept in a no-init word that it writes on every start (and so never reads unwritten, ECC) */
__attribute__((section(".noinit.rsr"))) volatile uint32_t hw_reset_rsr;

/* mode: HW_REBOOT_NORMAL, HW_REBOOT_DFU (the ST ROM bootloader), HW_REBOOT_BLT (the OpenBLT
   bootloader: needs the build behind it) */
void hw_reboot(int mode)
{
    irq_disable();
    hw_outputs_safe();
#ifdef CE_BLT_APP
    /* the bootloader owns the reset vector: it takes both requests from the shared RAM
       parameters (jump_to_openblt: SharedParamsInit, byte 0 = 1; src/plat/blt/blt_shared.c) */
    blt_app_request(mode == HW_REBOOT_BLT, mode == HW_REBOOT_DFU);
#else
    dfu_magic = mode == HW_REBOOT_DFU ? DFU_MAGIC : 0u;
#endif
    if (mode == HW_REBOOT_DFU)   /* as rusEFI's rebootNow (stm32_common.cpp): the ROM DFU does not enumerate
                                    if the USB OTG clocks are left on over the reset */
        RCC_AHB1ENR &= ~RCC_USB_ALL_EN;              /* USB1OTGHSEN, USB2OTGFSEN (H723: USB1OTGHSEN only, as rusEFI) */
    dsb();
    SCB_AIRCR = 0x05FA0004u;
    for (;;)
        ;
}

/* The H7's RAMs carry ECC and are not initialised by hardware: after a power-on reset
   reading a word never written can raise an ECC error, so the no-init word (dfu_magic) is
   read only if the reset was not a power-on or brown-out one. The reset flags accumulate
   until cleared, so they are read and cleared on every start. */
#define RSR_RMVF (1u << 16)
#define RSR_BOR  (1u << 21)
#define RSR_POR  (1u << 23)

/* from Reset_Handler, before anything is set up (the caches are still off): jump to the
   ROM bootloader if asked. The STM32H742/743/753/750 system memory bootloader starts at
   0x1FF09800 (ST AN2606). */
void hw_dfu_check(void)
{
    uint32_t rsr = RCC_RSR;

    RCC_RSR = RSR_RMVF;
    hw_reset_rsr = rsr;                            /* for the fault record (fault.c, rusEFI readMCUResetCause) */
#ifdef CE_BLT_APP
    /* behind the bootloader the DFU request is its shared byte (hw_reboot), never this word: it is written,
       not read, so a start after an update through the bootloader cannot read a word never written */
    dfu_magic = 0;
#else
    if ((rsr & (RSR_POR | RSR_BOR)) != 0u) {       /* first start: write the word (initialises its ECC) */
        dfu_magic = 0;
        return;
    }
    if (dfu_magic != DFU_MAGIC)
        return;
    dfu_magic = 0;
    {
        uint32_t sp = *(volatile uint32_t *)0x1FF09800u, pc = *(volatile uint32_t *)0x1FF09804u;
        /* the ROM bootloader's vector table, as on the F7 (rusEFI's stm32f7/dfu_init.h): the VTOR at reset is
           BOOT_ADD0's, so without this its USB interrupts would land in cefi's table */
        SCB_VTOR = 0x1FF09800u;
        dsb();
        isb();
        __asm__ volatile ("msr msp, %0\n\tbx %1" :: "r"(sp), "r"(pc));
    }
#endif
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
