/* hw.c - STM32F405/407 hardware for the miata-ecus board. Platform code (C99).
 * Register use per ST RM0090. */
#include "board.h"
#include "hw.h"
#include "ce_engine.h"

extern ce_engine eng;      /* main.c */

static const pin engine_outs[] = BOARD_ENGINE_OUTS;   /* board outputs 1..n */
#define N_ENGINE_OUTS ((int)(sizeof(engine_outs) / sizeof(engine_outs[0])))
/* logical channel (CE_OUT_INJ/IGN) -> board output 1..n, 0 none; set from the tune */
static volatile uint8_t chan_pin[2 * CE_NCYL_MAX];
static const pin p_tach = PIN_TACH;
static const pin other_outs[] = {
    PIN_IACV, PIN_VVT, PIN_BOOST, PIN_ALT, PIN_FP, PIN_MAINRLY, PIN_AC, PIN_FAN,
    PIN_CEL, PIN_TACH, PIN_LS7, PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR
};

static const pin p_drv = PIN_DRV_EN;
static const pin p_led[4] = { PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR };
static const uint8_t adc_ch[CE_NAN] = BOARD_ADC_CH;
static volatile uint16_t adc_buf[CE_NAN];

static void pin_write(pin p, int on)
{
    GPIO_BSRR(p.port) = on ? (1u << p.bit) : (1u << (p.bit + 16u));
}

static void pin_mode(pin p, uint32_t mode, uint32_t otype, uint32_t pull)
{
    uint32_t s2 = 2u * p.bit;
    GPIO_OTYPER(p.port) = (GPIO_OTYPER(p.port) & ~(1u << p.bit)) | (otype << p.bit);
    GPIO_OSPEEDR(p.port) &= ~(3u << s2);    /* low speed: also right for PC13/PC14 */
    GPIO_PUPDR(p.port) = (GPIO_PUPDR(p.port) & ~(3u << s2)) | (pull << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (mode << s2);
}

/* Called from reset (before RAM is set up) and from the fault handler: no globals
   that need initialising. Output latch low first, then the pin becomes an output. */
void hw_outputs_safe(void)
{
    unsigned i;

    RCC_AHB1ENR |= 0x1Fu;                         /* GPIOA..E */
    (void)RCC_AHB1ENR;
    /* driver enable: open drain, released (high-Z) = shifters disabled */
    GPIO_BSRR(p_drv.port) = 1u << p_drv.bit;
    pin_mode(p_drv, 1u, 1u, 0u);
    for (i = 0; i < sizeof(engine_outs) / sizeof(engine_outs[0]); i++) {
        pin_write(engine_outs[i], 0);
        pin_mode(engine_outs[i], 1u, 0u, 0u);
    }
    for (i = 0; i < sizeof(other_outs) / sizeof(other_outs[0]); i++) {
        pin_write(other_outs[i], 0);
        pin_mode(other_outs[i], 1u, 0u, 0u);
    }
}

int hw_clock_init(void)
{
    uint32_t n;
    int hse = 1;

    RCC_APB1ENR |= 1u << 28;                       /* PWR */
    PWR_CR |= 1u << 14;                            /* VOS: scale 1 for 168 MHz */
    RCC_CR |= 1u << 16;                            /* HSEON */
    for (n = 0; !(RCC_CR & (1u << 17)); n++)       /* HSERDY: ~50 ms at 16 MHz */
        if (n > 200000u) {
            hse = 0;
            RCC_CR &= ~(1u << 16);
            break;
        }
    /* PLL: VCO = 2 MHz * 336 = 672 MHz, SYSCLK /2 = 168 MHz, USB /7 = 48 MHz */
    RCC_PLLCFGR = (RCC_PLLCFGR & 0xF0BC8000u) | (hse ? 8u : 16u) | (336u << 6) | (0u << 16) |
                  (hse ? (1u << 22) : 0u) | (7u << 24);
    FLASH_ACR = 5u | (1u << 8) | (1u << 9) | (1u << 10);   /* 5 wait states, prefetch, caches */
    RCC_CFGR = (RCC_CFGR & ~0xFCF0u) | (5u << 10) | (4u << 13); /* AHB /1, APB1 /4, APB2 /2 */
    RCC_CR |= 1u << 24;                            /* PLLON */
    for (n = 0; !(RCC_CR & (1u << 25)) && n < 1000000u; n++)
        ;
    RCC_CFGR = (RCC_CFGR & ~3u) | 2u;              /* SYSCLK = PLL */
    for (n = 0; ((RCC_CFGR >> 2) & 3u) != 2u && n < 1000000u; n++)
        ;
    /* No 32 kHz crystal on this board, and PC14 (fuel pump) is the LSE input: an LSE
       left on by older firmware owns the pin whatever its GPIO mode (RM0090), so clear it. */
    PWR_CR |= 1u << 8;                             /* DBP: backup domain write access */
    RCC_BDCR &= ~1u;                               /* LSEON = 0 */
    return hse;
}

void hw_init(void)
{
    static const pin crank = PIN_CRANK, cam = PIN_CAM;
    unsigned i;

    /* trigger inputs: plain inputs (the board conditions them) */
    pin_mode(crank, 0u, 0u, 0u);
    pin_mode(cam, 0u, 0u, 0u);

    /* TIM2: 32-bit free-running microsecond counter (APB1 timer clock 84 MHz) */
    RCC_APB1ENR |= 1u << 0;
    (void)RCC_APB1ENR;
    TIM2_CR1 = 0;
    TIM2_PSC = 83u;
    TIM2_ARR = 0xFFFFFFFFu;
    TIM2_CCMR1 = 0;                                /* CC1: output compare, frozen */
    TIM2_EGR = 1u;                                 /* load the prescaler */
    TIM2_SR = 0;
    TIM2_CR1 = 1u;

    /* ADC1: scan of the ten inputs, continuous, DMA2 stream 0 circular into adc_buf */
    for (i = 0; i < CE_NAN; i++) {
        uint32_t ch = adc_ch[i];
        pin p;
        p.port = ch <= 7u ? GPIOA : (ch <= 9u ? GPIOB : GPIOC);
        p.bit = (uint8_t)(ch <= 7u ? ch : (ch <= 9u ? ch - 8u : ch - 10u));
        pin_mode(p, 3u, 0u, 0u);                   /* analog */
    }
    RCC_AHB1ENR |= 1u << 22;                       /* DMA2 */
    RCC_APB2ENR |= 1u << 8;                        /* ADC1 */
    (void)RCC_APB2ENR;
    ADC_CCR = (ADC_CCR & ~(3u << 16)) | (1u << 16);   /* ADC clock 84 / 4 = 21 MHz */
    ADC1_CR1 = 1u << 8;                            /* SCAN */
    ADC1_SMPR1 = 0x06DB6DB6u;                      /* 144 cycles on channels 10-18 */
    ADC1_SMPR2 = 0x36DB6DB6u;                      /* ... and 0-9 */
    ADC1_SQR1 = (uint32_t)(CE_NAN - 1) << 20;
    ADC1_SQR2 = 0;
    ADC1_SQR3 = 0;
    for (i = 0; i < CE_NAN; i++) {
        if (i < 6u)
            ADC1_SQR3 |= (uint32_t)adc_ch[i] << (5u * i);
        else if (i < 12u)
            ADC1_SQR2 |= (uint32_t)adc_ch[i] << (5u * (i - 6u));
        else
            ADC1_SQR1 |= (uint32_t)adc_ch[i] << (5u * (i - 12u));
    }
    DMA2_S0CR = 0;
    while (DMA2_S0CR & 1u)
        ;
    DMA2_LIFCR = 0x3Du;
    DMA2_S0PAR = ADC1_DR_ADDR;
    DMA2_S0M0AR = (uint32_t)(uintptr_t)adc_buf;
    DMA2_S0NDTR = CE_NAN;
    DMA2_S0FCR = 0;
    DMA2_S0CR = (1u << 13) | (1u << 11) | (1u << 10) | (1u << 8) | 1u;   /* 16/16 bit, MINC, CIRC, EN */
    ADC1_CR2 = 1u | (1u << 1) | (1u << 8) | (1u << 9);   /* ADON, CONT, DMA, DDS */
    for (i = 0; i < 1000u; i++)                    /* ADC power-up, > 3 us */
        __asm__ volatile ("nop");
    ADC1_CR2 |= 1u << 30;                          /* SWSTART */
}

uint32_t hw_us(void)
{
    return TIM2_CNT;
}

void hw_adc(uint16_t *out)
{
    unsigned i;
    for (i = 0; i < CE_NAN; i++)
        out[i] = adc_buf[i];
}

/* Map injector and coil channels to board outputs (the tune's inj_pin / ign_pin;
   1-based, 0 = not connected). Call with the engine outputs off. */
void hw_map_outputs(const uint8_t *inj_pin, const uint8_t *ign_pin, int ncyl)
{
    int k;
    for (k = 0; k < CE_NCYL_MAX; k++) {
        uint8_t a = k < ncyl ? inj_pin[k] : 0u, b = k < ncyl ? ign_pin[k] : 0u;
        chan_pin[CE_OUT_INJ(k)] = a <= N_ENGINE_OUTS ? a : 0u;
        chan_pin[CE_OUT_IGN(k)] = b <= N_ENGINE_OUTS ? b : 0u;
    }
}

void hw_out(int idx, int on)
{
    if (idx >= 0 && idx < 2 * CE_NCYL_MAX) {
        unsigned p = chan_pin[idx];
        if (p != 0u)
            pin_write(engine_outs[p - 1u], on);
    } else if (idx == CE_OUT_TACH) {
        pin_write(p_tach, on);
    } else if (CE_IS_KNOCK(idx)) {
        hw_knock_window(idx - CE_OUT_KNOCK(0), on);   /* not a pin: a sampling window */
    }
}

void hw_engine_outs_off(void)
{
    int i;
    for (i = 0; i < N_ENGINE_OUTS; i++)
        pin_write(engine_outs[i], 0);
    for (i = CE_OUT_TACH; i < CE_NOUT; i++)
        hw_out(i, 0);
}

int hw_in(int ch)
{
    static const pin crank = PIN_CRANK, cam = PIN_CAM;
    pin p = ch ? cam : crank;
    return (int)((GPIO_IDR(p.port) >> p.bit) & 1u);
}

/* --- trigger and output timer interrupts: same priority, so they never preempt
   each other and the core's queue needs no lock --- */

void hw_timer_arm(void)
{
    p_u32 t;                                       /* the core's type (uint32_t is long here) */

    if (!ce_q_next(&eng.q, &t)) {
        TIM2_DIER &= ~(1u << 1);
        return;
    }
    TIM2_CCR1 = t;
    TIM2_DIER |= 1u << 1;                          /* CC1IE */
    if (!ce_time_before(TIM2_CNT, t))              /* already due: fire now */
        TIM2_EGR = 1u << 1;
}

void TIM2_IRQHandler(void);
void TIM2_IRQHandler(void)
{
    ce_act a;
    uint32_t sr = TIM2_SR;

    if (sr & (1u << 2)) {                          /* CC2: auxiliary PWM edges */
        TIM2_SR = ~(1u << 2);
        hw_pwm_irq();
    }
    if (sr & (1u << 1)) {                          /* CC1: the engine output queue */
        TIM2_SR = ~(1u << 1);
        while (ce_q_pop_due(&eng.q, TIM2_CNT, &a))
            hw_out(a.out, a.on);
        hw_timer_arm();
    }
}

void EXTI9_5_IRQHandler(void);
void EXTI9_5_IRQHandler(void)
{
    uint32_t now = TIM2_CNT;
    uint32_t pr = EXTI_PR & ((1u << 6) | (1u << 7) | (1u << 8) | (1u << 9));
    uint32_t idr;

    EXTI_PR = pr;
    if (pr & (1u << 9))                            /* vehicle speed (rising edges) */
        ce_freq_edge(&eng.vss, now);
    if (pr & (1u << 6))                            /* flex fuel sensor */
        ce_freq_edge(&eng.flex, now);
    idr = GPIO_IDR(GPIOE);
    if (pr & (1u << 8))                            /* cam first: its level qualifies crank edges */
        ce_engine_edge(&eng, 1, (int)((idr >> 8) & 1u), now);
    if (pr & (1u << 7))
        ce_engine_edge(&eng, 0, (int)((idr >> 7) & 1u), now);
    hw_timer_arm();
}

void hw_trigger_start(void)
{
    RCC_APB2ENR |= 1u << 14;                       /* SYSCFG */
    (void)RCC_APB2ENR;
    /* EXTI7 <- PE7 (EXTICR2 bits 15:12), EXTI8 <- PE8 (EXTICR3 bits 3:0); port E = 4 */
    SYSCFG_EXTICR(1) = (SYSCFG_EXTICR(1) & ~(0xFu << 12)) | (4u << 12);
    SYSCFG_EXTICR(2) = (SYSCFG_EXTICR(2) & ~0xFu) | 4u;
    EXTI_RTSR |= (1u << 7) | (1u << 8);
    EXTI_FTSR |= (1u << 7) | (1u << 8);
    EXTI_PR = (1u << 7) | (1u << 8);
    EXTI_IMR |= (1u << 7) | (1u << 8);
    /* EXTI9 <- PE9 (vehicle speed, EXTICR3 bits 7:4), EXTI6 <- PC6 (flex, EXTICR2
       bits 11:8, port C = 2): rising edges only */
    SYSCFG_EXTICR(2) = (SYSCFG_EXTICR(2) & ~(0xFu << 4)) | (4u << 4);
    SYSCFG_EXTICR(1) = (SYSCFG_EXTICR(1) & ~(0xFu << 8)) | (2u << 8);
    EXTI_RTSR |= (1u << 6) | (1u << 9);
    EXTI_FTSR &= ~((1u << 6) | (1u << 9));
    EXTI_PR = (1u << 6) | (1u << 9);
    EXTI_IMR |= (1u << 6) | (1u << 9);
    nvic_enable(IRQ_EXTI9_5, 2u);
    nvic_enable(IRQ_TIM2, 2u);
}

void hw_drivers(int on)
{
    /* open drain: writing 0 pulls the enable low = drivers on; 1 releases it */
    pin_write(p_drv, !on);
}

void hw_leds(int run, int comm, int warn, int err)
{
    pin_write(p_led[0], run);
    pin_write(p_led[1], comm);
    pin_write(p_led[2], warn);
    pin_write(p_led[3], err);
}

/* --- independent watchdog: LSI ~32 kHz --- */
static void wdg_set(uint32_t pr, uint32_t rlr)
{
    IWDG_KR = 0x5555u;
    while (IWDG_SR & 3u)
        ;
    IWDG_PR = pr;
    IWDG_RLR = rlr;
    while (IWDG_SR & 3u)
        ;
    IWDG_KR = 0xAAAAu;
}

void hw_wdg_start(void)
{
    IWDG_KR = 0xCCCCu;
    wdg_set(3u, 250u);                             /* /32 -> 1 kHz, 250 ms */
}

void hw_wdg_feed(void)
{
    IWDG_KR = 0xAAAAu;
}

/* --- tune storage: records appended in sector 11, the last valid one wins ---
   record: u32 magic, u32 length, page, u32 CRC-32 of the page */
#define TUNE_MAGIC 0x43454649u            /* "CEFI" */

static uint32_t rd32(uint32_t a) { return *(volatile const uint32_t *)(uintptr_t)a; }

static uint32_t crc_of(uint32_t addr, size_t n)
{
    return ce_crc32(0, (const unsigned char *)(uintptr_t)addr, n);
}

/* address of the first free record slot, and of the last valid record (0 if none) */
static uint32_t tune_scan(size_t n, uint32_t *last)
{
    uint32_t a = TUNE_ADDR, rec = (uint32_t)(12u + n);

    *last = 0;
    while (a + rec <= TUNE_ADDR + TUNE_SIZE) {
        if (rd32(a) == 0xFFFFFFFFu && rd32(a + 4u) == 0xFFFFFFFFu)
            break;                                 /* blank slot (a torn record is skipped) */
        if (rd32(a) == TUNE_MAGIC && rd32(a + 4u) == n && rd32(a + 8u + n) == crc_of(a + 8u, n))
            *last = a;
        a += rec;
    }
    return a;
}

int hw_tune_load(uint8_t *page, size_t n)
{
    uint32_t last;
    size_t i;

    if (n % 4u)
        return 0;
    tune_scan(n, &last);
    if (!last)
        return 0;
    for (i = 0; i < n; i++)
        page[i] = *(volatile const uint8_t *)(uintptr_t)(last + 8u + i);
    return 1;
}

/* the ART accelerator may hold stale flash contents after an erase or program */
static void flush_caches(void)
{
    uint32_t acr = FLASH_ACR;
    FLASH_ACR = acr & ~((1u << 9) | (1u << 10));          /* ICEN, DCEN off */
    FLASH_ACR = (acr & ~((1u << 9) | (1u << 10))) | (1u << 11) | (1u << 12);   /* ICRST DCRST */
    FLASH_ACR = acr & ~((1u << 9) | (1u << 10) | (1u << 11) | (1u << 12));
    FLASH_ACR = acr;                                      /* caches back on */
}

static int flash_wait(void)
{
    while (FLASH_SR & (1u << 16))
        ;
    if (FLASH_SR & 0xF2u) {                        /* PGSERR PGPERR PGAERR WRPERR OPERR */
        FLASH_SR = 0xF3u;
        return 0;
    }
    return 1;
}

static int flash_word(uint32_t a, uint32_t v)
{
    FLASH_CR = (2u << 8) | 1u;                     /* PSIZE x32, PG */
    *(volatile uint32_t *)(uintptr_t)a = v;
    return flash_wait();
}

int hw_tune_save(const uint8_t *page, size_t n)
{
    uint32_t a, last, i, w, rec = (uint32_t)(12u + n);
    int ok = 1;

    if (n % 4u)
        return 0;
    a = tune_scan(n, &last);
    FLASH_KEYR = 0x45670123u;
    FLASH_KEYR = 0xCDEF89ABu;
    FLASH_SR = 0xF3u;
    if (a + rec > TUNE_ADDR + TUNE_SIZE) {
        /* sector full: erase it (about 1-2 s with the CPU stalled; the caller only
           burns with the engine stopped). Stretch the watchdog for it. */
        wdg_set(6u, 1000u);                        /* /256 -> 125 Hz, 8 s */
        FLASH_CR = (2u << 8) | (TUNE_SECTOR << 3) | (1u << 1);   /* PSIZE x32, SNB, SER */
        FLASH_CR |= 1u << 16;                      /* STRT */
        ok = flash_wait();
        wdg_set(3u, 250u);
        a = TUNE_ADDR;
    }
    if (ok) {
        ok = flash_word(a + 4u, (uint32_t)n);
        for (i = 0; ok && i < n; i += 4u) {
            w = (uint32_t)page[i] | ((uint32_t)page[i + 1u] << 8) |
                ((uint32_t)page[i + 2u] << 16) | ((uint32_t)page[i + 3u] << 24);
            ok = flash_word(a + 8u + i, w);
        }
        if (ok)
            ok = flash_word(a + 8u + n, ce_crc32(0, page, n));
        if (ok)                                    /* magic last: a torn write stays invalid */
            ok = flash_word(a, TUNE_MAGIC);
    }
    FLASH_CR = 1u << 31;                           /* LOCK */
    flush_caches();
    if (ok) {
        tune_scan(n, &last);
        ok = last == a;                            /* read back: this record is the valid one */
    }
    return ok;
}
