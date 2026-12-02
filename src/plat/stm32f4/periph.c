/* periph.c - the miata-ecus board's other peripherals: auxiliary-pin PWM, switch
 * inputs, knock sampling (ADC3 + DMA), CAN2, the SD card on SPI2, the wideband
 * controller's UART and BOOT0/NRST, reboot and DFU. Platform code (C99), per RM0090. */
#include "board.h"
#include "hw.h"
#include "ce_engine.h"
#include "ce_can.h"

extern ce_engine eng;      /* main.c */

static void pin_mode(pin p, uint32_t mode, uint32_t otype, uint32_t pull)
{
    uint32_t s2 = 2u * p.bit;
    GPIO_OTYPER(p.port) = (GPIO_OTYPER(p.port) & ~(1u << p.bit)) | (otype << p.bit);
    GPIO_PUPDR(p.port) = (GPIO_PUPDR(p.port) & ~(3u << s2)) | (pull << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (mode << s2);
}

static void pin_af(pin p, uint32_t af, uint32_t speed)
{
    uint32_t s2 = 2u * p.bit, s4 = 4u * (p.bit & 7u);
    if (p.bit < 8u)
        GPIO_AFRL(p.port) = (GPIO_AFRL(p.port) & ~(0xFu << s4)) | (af << s4);
    else
        GPIO_AFRH(p.port) = (GPIO_AFRH(p.port) & ~(0xFu << s4)) | (af << s4);
    GPIO_OSPEEDR(p.port) = (GPIO_OSPEEDR(p.port) & ~(3u << s2)) | (speed << s2);
    pin_mode(p, 2u, 0u, 0u);
}

static void pin_write(pin p, int on)
{
    GPIO_BSRR(p.port) = on ? (1u << p.bit) : (1u << (p.bit + 16u));
}

static int pin_read(pin p)
{
    return (int)((GPIO_IDR(p.port) >> p.bit) & 1u);
}

/* ================================================================ aux PWM (TIM2 CC2) */

static const pin aux_pins[CE_NAUX] = BOARD_AUX_OUTS;
static ce_pwm pwm;

static void pwm_apply(uint32_t now)
{
    p_u32 next;
    p_u32 mask = ce_pwm_run(&pwm, now, &next);
    int i;

    for (i = 0; i < CE_NAUX; i++)
        pin_write(aux_pins[i], (int)((mask >> i) & 1u));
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

uint32_t hw_din(void)
{
    return (pin_read(p_ac) ? CE_DIN_AC : 0u) | (pin_read(p_clu) ? CE_DIN_CLUTCH : 0u) |
           (pin_read(p_n2o) ? CE_DIN_N2O : 0u);
}

/* ================================================================ knock (ADC3, DMA2 S1) */

#define KN_MAX 1024u
#define KN_FS  218750u      /* 84 MHz / 4 / (84 + 12) cycles */
static uint16_t kn_buf[2][KN_MAX];
static volatile int kn_cur, kn_active, kn_pos;
static volatile int kn_ready[2], kn_rpos[2];
static volatile uint32_t kn_n[2];

static void knock_init(void)
{
    pin a = { GPIOA, PIN_KNOCK_ADC };
    pin_mode(a, 3u, 0u, 0u);
    RCC_APB2ENR |= 1u << 10;                       /* ADC3 */
    (void)RCC_APB2ENR;
    ADC3_CR1 = 0;
    ADC3_SMPR2 = 4u << (3u * PIN_KNOCK_ADC);       /* 84 cycles */
    ADC3_SQR1 = 0;                                 /* one conversion */
    ADC3_SQR3 = PIN_KNOCK_ADC;
    ADC3_CR2 = 1u;                                 /* ADON, idle */
}

/* from the output queue (TIM2 interrupt): a window opens or closes */
void hw_knock_window(int pos, int on)
{
    int b = kn_cur;

    if (on) {
        if (kn_active || kn_ready[b])
            return;                                /* still busy with the last one */
        DMA2_S1CR = 0;
        while (DMA2_S1CR & 1u)
            ;
        DMA2_LIFCR = 0x3Du << 6;                   /* stream 1 flags */
        DMA2_S1PAR = ADC3_DR_ADDR;
        DMA2_S1M0AR = (uint32_t)(uintptr_t)kn_buf[b];
        DMA2_S1NDTR = KN_MAX;
        DMA2_S1FCR = 0;
        DMA2_S1CR = (2u << 25) | (1u << 13) | (1u << 11) | (1u << 10) | 1u;  /* ch 2, 16/16, MINC */
        ADC3_SR = 0;
        ADC3_CR2 = 1u | (1u << 1) | (1u << 8);     /* ADON, CONT, DMA */
        ADC3_CR2 |= 1u << 30;                      /* SWSTART */
        kn_pos = pos;
        kn_active = 1;
        return;
    }
    if (!kn_active || pos != kn_pos)
        return;
    ADC3_CR2 = 1u;                                 /* stop converting */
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
            ce_knock_window(&eng, kn_rpos[b], (const p_u16 *)kn_buf[b], (int)kn_n[b], KN_FS);
            kn_ready[b] = 0;
        }
    }
}

/* ================================================================ CAN2, 500 kbit/s */

#define CRX 32u
#define CTX 32u
static ce_can_frame crx[CRX], ctx_q[CTX];
static volatile uint32_t crx_h, crx_t;
static uint32_t ctx_h, ctx_t;
static int can_ok;

int hw_can_init(void)
{
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX;
    uint32_t t;

    pin_af(rx, 9u, 2u);
    pin_af(tx, 9u, 2u);
    RCC_APB1ENR |= (1u << 25) | (1u << 26);        /* CAN1 (owns the filters) and CAN2 */
    (void)RCC_APB1ENR;
    CAN_MCR(CAN2_BASE) = 1u;                       /* INRQ, leave sleep */
    for (t = 0; !(CAN_MSR(CAN2_BASE) & 1u); t++)
        if (t > 100000u)
            return 0;
    /* 42 MHz / 6 = 7 MHz, 14 quanta (1 + 11 + 2): 500 kbit/s, sample point 86 % */
    CAN_BTR(CAN2_BASE) = (0u << 24) | (1u << 20) | (10u << 16) | 5u;
    CAN_MCR(CAN2_BASE) = 1u | (1u << 6) | (1u << 2);   /* + ABOM, TXFP */
    /* filter 14 (CAN2's first): accept everything into FIFO 0 */
    CAN_FMR = (CAN_FMR & ~(0x3Fu << 8)) | (14u << 8) | 1u;
    CAN_FA1R &= ~(1u << 14);
    CAN_FS1R |= 1u << 14;
    CAN_FM1R &= ~(1u << 14);
    CAN_FFA1R &= ~(1u << 14);
    CAN_FR1(14) = 0;
    CAN_FR2(14) = 0;
    CAN_FA1R |= 1u << 14;
    CAN_FMR &= ~1u;
    CAN_MCR(CAN2_BASE) &= ~1u;
    for (t = 0; CAN_MSR(CAN2_BASE) & 1u; t++)
        if (t > 1000000u)
            return 0;                              /* no transceiver / bus stuck */
    CAN_IER(CAN2_BASE) = 1u << 1;                  /* FMPIE0 */
    nvic_enable(IRQ_CAN2_RX0, 3u);
    can_ok = 1;
    return 1;
}

void CAN2_RX0_IRQHandler(void);
void CAN2_RX0_IRQHandler(void)
{
    while (CAN_RF0R(CAN2_BASE) & 3u) {
        uint32_t ri = CAN_RI0R(CAN2_BASE), dt = CAN_RDT0R(CAN2_BASE);
        uint32_t lo = CAN_RDL0R(CAN2_BASE), hi = CAN_RDH0R(CAN2_BASE);
        uint32_t h = crx_h, n = (h + 1u) % CRX;
        CAN_RF0R(CAN2_BASE) = 1u << 5;             /* RFOM0: release */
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

int hw_can_rx(ce_can_frame *f)
{
    uint32_t t = crx_t;
    if (t == crx_h)
        return 0;
    *f = crx[t];
    crx_t = (t + 1u) % CRX;
    return 1;
}

void hw_can_tx(const ce_can_frame *f)
{
    uint32_t n = (ctx_h + 1u) % CTX;
    if (!can_ok || n == ctx_t)
        return;
    ctx_q[ctx_h] = *f;
    ctx_h = n;
}

/* main loop: move queued frames into free mailboxes */
void hw_can_poll(void)
{
    while (can_ok && ctx_t != ctx_h) {
        uint32_t tsr = CAN_TSR(CAN2_BASE), m;
        const ce_can_frame *f = &ctx_q[ctx_t];
        uint32_t lo = 0, hi = 0;

        if (!(tsr & (7u << 26)))
            return;                                /* all three mailboxes busy */
        m = (tsr >> 24) & 3u;                      /* CODE: the next empty one */
        for (int i = 0; i < 4; i++) {
            lo |= (uint32_t)f->d[i] << (8 * i);
            hi |= (uint32_t)f->d[4 + i] << (8 * i);
        }
        CAN_TDTR(CAN2_BASE, m) = (uint32_t)f->len & 0xFu;
        CAN_TDLR(CAN2_BASE, m) = lo;
        CAN_TDHR(CAN2_BASE, m) = hi;
        CAN_TIR(CAN2_BASE, m) = (f->ext ? (f->id << 3) | (1u << 2) : f->id << 21) | 1u;   /* TXRQ */
        ctx_t = (ctx_t + 1u) % CTX;
    }
}

/* ================================================================ SD card, SPI mode */

static const pin sd_cs = PIN_SD_CS;
static int sd_hc;              /* block addressing (SDHC/SDXC) */

static uint8_t spi(uint8_t b)
{
    uint32_t t;
    for (t = 0; !(SPI2_SR & 2u) && t < 100000u; t++)
        ;
    SPI2_DR = b;
    for (t = 0; !(SPI2_SR & 1u) && t < 100000u; t++)
        ;
    return (uint8_t)SPI2_DR;
}

static void spi_speed(uint32_t br)
{
    SPI2_CR1 = 0;
    SPI2_CR1 = (1u << 9) | (1u << 8) | (br << 3) | (1u << 2) | (1u << 6);   /* SSM SSI BR MSTR SPE */
}

static void sd_deselect(void)
{
    pin_write(sd_cs, 1);
    (void)spi(0xFF);
}

static int sd_wait_ready(uint32_t us)
{
    uint32_t t0 = hw_us();
    while (spi(0xFF) != 0xFFu) {
        if (hw_us() - t0 > us)
            return 0;
        hw_wdg_feed();         /* a card may stay busy a few hundred ms; bounded here */
    }
    return 1;
}

static uint8_t sd_cmd(uint8_t cmd, uint32_t arg)
{
    uint8_t r = 0xFF, crc = cmd == 0u ? 0x95u : (cmd == 8u ? 0x87u : 0x01u);

    if (cmd & 0x80u) {                              /* ACMD: CMD55 first */
        r = sd_cmd(55u, 0);
        if (r > 1u)
            return r;
        cmd &= 0x7Fu;
    }
    sd_deselect();
    pin_write(sd_cs, 0);
    if (cmd != 0u && !sd_wait_ready(500000u))
        return 0xFF;
    (void)spi((uint8_t)(0x40u | cmd));
    (void)spi((uint8_t)(arg >> 24));
    (void)spi((uint8_t)(arg >> 16));
    (void)spi((uint8_t)(arg >> 8));
    (void)spi((uint8_t)arg);
    (void)spi(crc);
    for (int i = 0; i < 10 && ((r = spi(0xFF)) & 0x80u); i++)
        ;
    return r;
}

int hw_sd_init(void)
{
    static const pin sck = PIN_SD_SCK, miso = PIN_SD_MISO, mosi = PIN_SD_MOSI;
    uint8_t ocr[4];
    uint32_t t0;
    int v2;

    pin_mode(sd_cs, 1u, 0u, 0u);
    pin_write(sd_cs, 1);
    pin_af(sck, 5u, 2u);
    pin_af(miso, 5u, 2u);
    pin_af(mosi, 5u, 2u);
    GPIO_PUPDR(GPIOB) = (GPIO_PUPDR(GPIOB) & ~(3u << 28)) | (1u << 28);   /* MISO pull-up */
    RCC_APB1ENR |= 1u << 14;                       /* SPI2 */
    (void)RCC_APB1ENR;
    spi_speed(7u);                                 /* 42 MHz / 256 = 164 kHz for start-up */
    for (int i = 0; i < 10; i++)
        (void)spi(0xFF);
    if (sd_cmd(0u, 0) != 1u) {
        sd_deselect();
        return 0;                                  /* no card */
    }
    v2 = 0;
    if (sd_cmd(8u, 0x1AAu) == 1u) {
        for (int i = 0; i < 4; i++)
            ocr[i] = spi(0xFF);
        if (ocr[2] != 1u || ocr[3] != 0xAAu) {
            sd_deselect();
            return 0;
        }
        v2 = 1;
    }
    t0 = hw_us();
    while (sd_cmd(0x80u | 41u, v2 ? 0x40000000u : 0u) != 0u) {
        if (hw_us() - t0 > 1000000u) {
            sd_deselect();
            return 0;
        }
        hw_wdg_feed();
    }
    sd_hc = 0;
    if (v2 && sd_cmd(58u, 0) == 0u) {
        for (int i = 0; i < 4; i++)
            ocr[i] = spi(0xFF);
        sd_hc = (ocr[0] & 0x40u) != 0u;
    }
    if (!sd_hc)
        (void)sd_cmd(16u, 512u);
    sd_deselect();
    spi_speed(0u);                                 /* 42 MHz / 2 = 21 MHz */
    return 1;
}

int hw_sd_read(void *ctx, p_u32 lba, unsigned char *buf)
{
    uint32_t t0;
    uint8_t tok;
    int ok = 0;

    (void)ctx;
    if (sd_cmd(17u, sd_hc ? lba : lba * 512u) == 0u) {
        t0 = hw_us();
        while ((tok = spi(0xFF)) == 0xFFu && hw_us() - t0 < 200000u)
            ;
        if (tok == 0xFEu) {
            for (int i = 0; i < 512; i++)
                buf[i] = spi(0xFF);
            (void)spi(0xFF);                       /* CRC */
            (void)spi(0xFF);
            ok = 1;
        }
    }
    sd_deselect();
    return ok ? 0 : -1;
}

int hw_sd_write(void *ctx, p_u32 lba, const unsigned char *buf)
{
    int ok = 0;

    (void)ctx;
    if (sd_cmd(24u, sd_hc ? lba : lba * 512u) == 0u) {
        (void)spi(0xFF);
        (void)spi(0xFE);
        for (int i = 0; i < 512; i++)
            (void)spi(buf[i]);
        (void)spi(0xFF);
        (void)spi(0xFF);
        ok = (spi(0xFF) & 0x1Fu) == 0x05u && sd_wait_ready(500000u);
    }
    sd_deselect();
    return ok ? 0 : -1;
}

/* ================================================================ wideband UART + pins */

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
    USART3_BRR = (22u << 4) | 13u;                 /* 42 MHz / (16 x 22.81) = 115200 */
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

/* ================================================================ reset, DFU */

__attribute__((section(".noinit"))) static volatile uint32_t dfu_magic;
#define DFU_MAGIC 0xDF00B007u

void hw_reboot(int dfu)
{
    irq_disable();
    hw_outputs_safe();
    dfu_magic = dfu ? DFU_MAGIC : 0u;
    SCB_AIRCR = 0x05FA0004u;
    for (;;)
        ;
}

/* from Reset_Handler, before anything is set up: jump to the ROM bootloader if asked */
void hw_dfu_check(void)
{
    if (dfu_magic != DFU_MAGIC)
        return;
    dfu_magic = 0;
    {
        uint32_t sp = *(volatile uint32_t *)0x1FFF0000u, pc = *(volatile uint32_t *)0x1FFF0004u;
        __asm__ volatile ("msr msp, %0\n\tbx %1" :: "r"(sp), "r"(pc));
    }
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
