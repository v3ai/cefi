/* hw.c - STM32F405/407/427/429 hardware: clock, outputs, trigger inputs, ADC, the
 * output timer, watchdog and tune storage. The board (pins, peripherals) comes from
 * board_cfg.h. Platform code (C99). Register use per ST RM0090. */
#include "board_cfg.h"
#include "hw.h"
#include "ce_engine.h"

extern ce_engine eng;      /* main.c */

static const pin outs[] = BOARD_OUTS;               /* board outputs 1..n */
#define N_OUTS ((int)(sizeof(outs) / sizeof(outs[0])))
static const pin safe_low[] = BOARD_SAFE_LOW;
static const pin p_drv = PIN_DRV_EN;
static const pin p_led[4] = { PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR };
static const pin p_crank = PIN_CRANK, p_cam = PIN_CAM, p_vss = PIN_VSS, p_flex = PIN_FLEX;
static const uint8_t adc_ch[CE_NAN] = BOARD_ADC_CH;
/* the MCU's own temperature sensor and the internal reference are scanned after the board's
   inputs (rusEFI's "aux" ADC groups, stm32_adc_v2.cpp): BOARD_ADC_MCU 0 leaves them out */
#ifndef BOARD_ADC_MCU
#define BOARD_ADC_MCU 0     /* nothing consumes them yet (no channel or DTC): off */
#endif
#define NSCAN (CE_NAN + (BOARD_ADC_MCU ? 2 : 0))
static volatile uint16_t adc_buf[NSCAN];

/* the tune's output assignment: board output 1..n, 0 = none */
static volatile uint8_t chan_out[CE_NPIN];          /* CE_OUT_INJ/IGN channels and the tach */
static volatile uint8_t aux_out[CE_NAUX];
/* EXTI line masks of the inputs (0 = not fitted or line already taken) */
static uint32_t m_crank, m_cam, m_vss, m_flex;

/* a pin with port 0 is "not fitted": every helper ignores it */
static void pin_write(pin p, int on)
{
    if (p.port)
        GPIO_BSRR(p.port) = on ? (1u << p.bit) : (1u << (p.bit + 16u));
}

static int pin_read(pin p)
{
    return p.port ? (int)((GPIO_IDR(p.port) >> p.bit) & 1u) : 0;
}

static void pin_mode(pin p, uint32_t mode, uint32_t otype, uint32_t pull)
{
    uint32_t s2 = 2u * p.bit;
    if (!p.port)
        return;
    GPIO_OTYPER(p.port) = (GPIO_OTYPER(p.port) & ~(1u << p.bit)) | (otype << p.bit);
    GPIO_OSPEEDR(p.port) &= ~(3u << s2);    /* low speed: also right for PC13/PC14 */
    GPIO_PUPDR(p.port) = (GPIO_PUPDR(p.port) & ~(3u << s2)) | (pull << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (mode << s2);
}

static void out_low(pin p)
{
    pin_write(p, 0);
    pin_mode(p, 1u, 0u, 0u);
}

/* Called from reset (before RAM is set up) and from the fault handler: only constant
   tables. Output latch low first, then the pin becomes an output. */
void hw_outputs_safe(void)
{
    unsigned i;

    RCC_AHB1ENR |= 0x1FFu;                        /* GPIOA..I */
    (void)RCC_AHB1ENR;
    /* driver enable: open drain, released (high-Z) = drivers disabled */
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

void hw_init(void)
{
    unsigned i;

    /* trigger and frequency inputs: plain inputs (the board conditions them) */
    pin_mode(p_crank, 0u, 0u, 0u);
    pin_mode(p_cam, 0u, 0u, 0u);
    pin_mode(p_vss, 0u, 0u, 0u);
    pin_mode(p_flex, 0u, 0u, 0u);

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

    /* ADC1: scan of the ten inputs, continuous, DMA2 stream 0 circular into adc_buf.
       ADC1 channels 0-7 are PA0-7, 8-9 PB0-1, 10-15 PC0-5. */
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
    ADC1_SQR1 = (uint32_t)(NSCAN - 1) << 20;
    ADC1_SQR2 = 0;
    ADC1_SQR3 = 0;
    for (i = 0; i < NSCAN; i++) {
        uint32_t ch;
        if (i < CE_NAN)
            ch = adc_ch[i];
        else if (i == CE_NAN)                      /* temperature: IN16, on the F42x/F43x IN18 */
            ch = ((REG(0xE0042000u) & 0xFFFu) == 0x419u) ? 18u : 16u;
        else
            ch = 17u;                              /* VREFINT */
        if (i < 6u)
            ADC1_SQR3 |= ch << (5u * i);
        else if (i < 12u)
            ADC1_SQR2 |= ch << (5u * (i - 6u));
        else
            ADC1_SQR1 |= ch << (5u * (i - 12u));
    }
#if BOARD_ADC_MCU
    /* Deviation from rusEFI stm32_adc_v2.cpp: its aux group always samples IN16 at 144 cycles.
       The F42x/F43x have the sensor on IN18 (RM0090) and the sensor needs at least 10 us of
       sampling, so cefi uses 480 cycles on IN16/17/18 (22.9 us at
       21 MHz); TSVREFE switches the sensor and the reference on. VBAT is not scanned: on the
       F42x/F43x it shares IN18 with the temperature sensor. */
    ADC1_SMPR1 |= (7u << 18) | (7u << 21) | (7u << 24);
    ADC_CCR |= 1u << 23;
#endif
    DMA2_S0CR = 0;
    while (DMA2_S0CR & 1u)
        ;
    DMA2_LIFCR = 0x3Du;
    DMA2_S0PAR = ADC1_DR_ADDR;
    DMA2_S0M0AR = (uint32_t)(uintptr_t)adc_buf;
    DMA2_S0NDTR = NSCAN;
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

/* the MCU's temperature sensor and reference as the latest scan has them (0 if not scanned) */
void hw_adc_mcu(uint16_t *temp, uint16_t *vref)
{
#if BOARD_ADC_MCU
    *temp = adc_buf[CE_NAN];
    *vref = adc_buf[CE_NAN + 1];
#else
    *temp = 0;
    *vref = 0;
#endif
}

/* ---- the output assignment ---- */

int hw_n_outputs(void)
{
    return N_OUTS;
}

static uint8_t valid_out(unsigned n)
{
    return n <= (unsigned)N_OUTS ? (uint8_t)n : 0u;
}

void hw_map_outputs(const struct ce_cfg *c)
{
    uint8_t aux[CE_NAUX_PINS], used[N_OUTS + 1];
    int k, n = c->cylinders;

    for (k = 0; k <= N_OUTS; k++)
        used[k] = 0;
    for (k = 0; k < CE_NCYL_MAX; k++) {
        chan_out[CE_OUT_INJ(k)] = k < n ? valid_out(c->inj_pin[k]) : 0u;
        chan_out[CE_OUT_IGN(k)] = k < n ? valid_out(c->ign_pin[k]) : 0u;
        used[chan_out[CE_OUT_INJ(k)]] = 1;
        used[chan_out[CE_OUT_IGN(k)]] = 1;
    }
    chan_out[CE_OUT_TACH] = valid_out(c->pin_tach);
    used[chan_out[CE_OUT_TACH]] = 1;
    ce_cfg_aux_pins(c, aux);
    for (k = 0; k < CE_NAUX; k++) {
        aux_out[k] = valid_out(aux[k]);
        used[aux_out[k]] = 1;
    }
    /* outputs with no job any more go low */
    for (k = 1; k <= N_OUTS; k++)
        if (!used[k])
            pin_write(outs[k - 1], 0);
}

void hw_aux_write(uint32_t mask)
{
    int i;
    for (i = 0; i < CE_NAUX; i++) {
        unsigned o = aux_out[i];
        if (o != 0u)
            pin_write(outs[o - 1u], (int)((mask >> i) & 1u));
    }
}

void hw_out(int idx, int on)
{
    if (idx >= 0 && idx < CE_NPIN) {
        unsigned o = chan_out[idx];
        if (o != 0u)
            pin_write(outs[o - 1u], on);
    } else if (CE_IS_KNOCK(idx)) {
        hw_knock_window(idx - CE_OUT_KNOCK(0), on);   /* not a pin: a sampling window */
    }
}

void hw_engine_outs_off(void)
{
    int i;
    for (i = 0; i < CE_NOUT; i++)
        hw_out(i, 0);
}

int hw_in(int ch)
{
    return pin_read(ch ? p_cam : p_crank);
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
    if (sr & (3u << 3))                            /* CC3/CC4: input capture on TIM2 (icu.c) */
        hw_icu_irq(2u);
}

/* one edge of the crank (0) or cam (1) from a timer's input capture: the level is the pin's,
   as on the EXTI path, the time is the captured one */
void hw_icu_edge(int input, uint32_t stamp)
{
    ce_engine_edge(&eng, input, pin_read(input ? p_cam : p_crank), stamp);
}

/* every EXTI interrupt: whichever input lines are pending */
static void exti_dispatch(void)
{
    uint32_t now = TIM2_CNT;
    uint32_t pr = EXTI_PR & (m_crank | m_cam | m_vss | m_flex);

    EXTI_PR = pr;
    if (pr & m_vss)                                /* vehicle speed (rising edges) */
        ce_freq_edge(&eng.vss, now);
    if (pr & m_flex)                               /* flex fuel sensor */
        ce_freq_edge(&eng.flex, now);
    if (pr & m_cam)                                /* cam first: its level qualifies crank edges */
        ce_engine_edge(&eng, 1, pin_read(p_cam), now);
    if (pr & m_crank)
        ce_engine_edge(&eng, 0, pin_read(p_crank), now);
    if (pr & (m_cam | m_crank))
        hw_timer_arm();
}

void EXTI0_IRQHandler(void);
void EXTI1_IRQHandler(void);
void EXTI2_IRQHandler(void);
void EXTI3_IRQHandler(void);
void EXTI4_IRQHandler(void);
void EXTI9_5_IRQHandler(void);
void EXTI15_10_IRQHandler(void);
void EXTI0_IRQHandler(void) { exti_dispatch(); }
void EXTI1_IRQHandler(void) { exti_dispatch(); }
void EXTI2_IRQHandler(void) { exti_dispatch(); }
void EXTI3_IRQHandler(void) { exti_dispatch(); }
void EXTI4_IRQHandler(void) { exti_dispatch(); }
void EXTI9_5_IRQHandler(void) { exti_dispatch(); }
void EXTI15_10_IRQHandler(void) { exti_dispatch(); }

/* route a pin to its EXTI line; returns the line mask, 0 if not fitted or the line is
   already taken (one port per line number) */
static uint32_t exti_route(pin p, int both_edges, uint32_t taken)
{
    uint32_t line = p.bit, m = 1u << line, irq;

    if (!p.port || (taken & m))
        return 0;
    SYSCFG_EXTICR(line / 4u) = (SYSCFG_EXTICR(line / 4u) & ~(0xFu << (4u * (line % 4u)))) |
                               (GPIO_INDEX(p.port) << (4u * (line % 4u)));
    EXTI_RTSR |= m;
    if (both_edges)
        EXTI_FTSR |= m;
    else
        EXTI_FTSR &= ~m;
    EXTI_PR = m;
    EXTI_IMR |= m;
    irq = line <= 4u ? IRQ_EXTI0 + line : (line <= 9u ? IRQ_EXTI9_5 : IRQ_EXTI15_10);
    nvic_enable(irq, 2u);
    return m;
}

void hw_trigger_start(void)
{
    uint32_t a, b, c, d;

    RCC_APB2ENR |= 1u << 14;                       /* SYSCFG */
    (void)RCC_APB2ENR;
    /* with interrupts off until the masks are set: a handler that ran before would
       leave its line pending and fire forever */
    irq_disable();
    /* crank and cam on a timer's input capture where the board asks for it (BOARD_TRIG_ICU)
       and the pin has a timer channel; the others on EXTI. Note: when only one of the two
       is on capture, an EXTI edge is stamped with 'now' in its handler and can reach the
       engine before an older capture of the other input; the order of the timestamps and
       the 'cam first' tie rule are only guaranteed when both share one timer. The same holds
       with both on capture but on different timers (e.g. PC6 on TIM3 and PE11 on TIM1_CC):
       each timer has its own interrupt and at equal priority the NVIC may serve the newer
       stamp first. */
    a = hw_icu_enable(0, p_crank.port, p_crank.bit) ? 0u : exti_route(p_crank, 1, 0);
    b = hw_icu_enable(1, p_cam.port, p_cam.bit) ? 0u : exti_route(p_cam, 1, a);
    c = exti_route(p_vss, 0, a | b);
    d = exti_route(p_flex, 0, a | b | c);
    m_crank = a;
    m_cam = b;
    m_vss = c;
    m_flex = d;
    irq_enable();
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

/* Option-byte programming has no specified duration on the F4 (the HAL waits up to 50 s). A
   watchdog reset in the middle could leave the RDP byte invalid (read as level 1, and going
   back to level 0 mass-erases the flash), so stretch the period to 8 s around it, like the
   tune sector erase does. Harmless before hw_wdg_start (the counter is not running then). */
void hw_wdg_long(int on)
{
    if (on)
        wdg_set(6u, 1000u);                        /* /256 -> 125 Hz, 8 s */
    else
        wdg_set(3u, 250u);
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
