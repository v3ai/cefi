/* hw.c - STM32F405/407/427/429 hardware: clock, outputs, trigger inputs, ADC, the
 * output timer, watchdog and tune storage. The board (pins, peripherals) comes from
 * board_cfg.h. Platform code (C99). Register use per ST RM0090. */
#include "board_cfg.h"
#include "hw.h"
#include "ce_engine.h"
#include "ce_store.h"
#include "ce_tlog.h"

extern ce_engine eng;      /* main.c */
extern ce_tlog tlog;       /* main.c: the tooth / composite logger, fed from the interrupts below */

static const pin outs[] = BOARD_OUTS;               /* board outputs 1..n */
#define N_OUTS ((int)(sizeof(outs) / sizeof(outs[0])))
static const pin safe_low[] = BOARD_SAFE_LOW;
static const pin safe_high[] = BOARD_SAFE_HIGH;
static const pin init_high[] = BOARD_INIT_HIGH;
#ifdef HW_HAVE_CHIPS
static const board_smart_out smart[] = BOARD_SMART_OUTS;
static const board_chip chip_wires[] = BOARD_CHIPS;
typedef char outs_fit_a_mask[N_OUTS <= 32 ? 1 : -1];
static uint32_t out_inv, out_spi;                   /* bit n-1: output n is on when low, has no MCU pin (a chip channel over SPI) */
#endif
static const pin p_drv = PIN_DRV_EN;
static const pin p_pwr = PIN_PWR_EN;
static const pin p_led[4] = { PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR };
static const pin p_crank = PIN_CRANK, p_cam = PIN_CAM, p_vss = PIN_VSS, p_flex = PIN_FLEX;
/* cam inputs 2-4 (rusEFI camInputs[1..3]): a board that wires them defines PIN_CAM2..4 */
static const pin p_cams[3] = { PIN_CAM2, PIN_CAM3, PIN_CAM4 };
static const uint8_t adc_ch[CE_NAN] = BOARD_ADC_CH;
/* the MCU's own temperature sensor and the internal reference are scanned after the board's inputs with
   BOARD_ADC_MCU 1 (board_cfg.h) */
#define NSCAN (CE_NAN + (BOARD_ADC_MCU ? 2 : 0))
static volatile uint16_t adc_buf[NSCAN];

/* the tune's output assignment: board output 1..n, 0 = none */
static volatile uint8_t chan_out[CE_NPIN];          /* CE_OUT_INJ/IGN channels and the tach */
static volatile uint8_t aux_out[CE_NAUX];
/* EXTI line masks of the inputs (0 = not fitted or line already taken) */
static uint32_t m_crank, m_cam, m_vss, m_flex;
static uint32_t m_cams[3];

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

/* board output n (1..) on or off, at the level its stage wants */
static void slot_write(unsigned n, int on)
{
#ifdef HW_HAVE_CHIPS
    uint32_t m = 1u << (n - 1u);

    if (out_spi & m) {
        hw_chips_out(n, on);
        return;
    }
    if (out_inv & m)
        on = !on;
#endif
    pin_write(outs[n - 1u], on);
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
    for (i = 0; i < sizeof(outs) / sizeof(outs[0]); i++) {
#ifdef HW_HAVE_CHIPS
        unsigned k;

        for (k = 0; k < sizeof(smart) / sizeof(smart[0]); k++)
            if (smart[k].slot == i + 1u && CHIP_LOW_ON(smart[k].kind))
                break;
        if (k < sizeof(smart) / sizeof(smart[0])) {    /* off is high */
            pin_write(outs[i], 1);
            pin_mode(outs[i], 1u, 0u, 0u);
            continue;
        }
#endif
        out_low(outs[i]);
    }
#ifdef HW_HAVE_CHIPS
    /* the TLE8888's ignition and injector enables are low until its driver has set it up, and after a fault */
    for (i = 0; i < sizeof(chip_wires) / sizeof(chip_wires[0]); i++)
        if (chip_wires[i].kind == CHIP_TLE8888) {
            out_low(chip_wires[i].en);
            out_low(chip_wires[i].aux1);
        }
#endif
    for (i = 0; i < sizeof(safe_low) / sizeof(safe_low[0]); i++)
        out_low(safe_low[i]);
    /* chip selects stay deselected (board_cfg.h BOARD_SAFE_HIGH) */
    for (i = 0; i < sizeof(safe_high) / sizeof(safe_high[0]); i++) {
        pin_write(safe_high[i], 1);
        pin_mode(safe_high[i], 1u, 0u, 0u);
    }
    /* board-switched pull-ups and chip enables rusEFI's default tune turns on (BOARD_INIT_HIGH) */
    for (i = 0; i < sizeof(init_high) / sizeof(init_high[0]); i++) {
        pin_write(init_high[i], 1);
        pin_mode(init_high[i], 1u, 0u, 0u);
    }
    for (i = 0; i < 4u; i++) {
        pin_write(p_led[i], BOARD_LEDS_INVERTED);   /* off */
        pin_mode(p_led[i], 1u, 0u, 0u);
    }
}

void hw_init(void)
{
    unsigned i;

#ifdef HW_HAVE_CHIPS
    for (i = 0; i < sizeof(smart) / sizeof(smart[0]); i++) {
        if (!smart[i].direct)
            out_spi |= 1u << (smart[i].slot - 1u);
        else if (CHIP_LOW_ON(smart[i].kind))
            out_inv |= 1u << (smart[i].slot - 1u);
    }
#endif
    /* board power-management enable (rusEFI enableBoardOnStartUp): on from start-up */
    if (p_pwr.port) {
        pin_write(p_pwr, 1);
        pin_mode(p_pwr, 1u, 0u, 0u);
    }
    /* trigger and frequency inputs: plain inputs (the board conditions them) */
    pin_mode(p_crank, 0u, 0u, 0u);
    pin_mode(p_cam, 0u, 0u, 0u);
    for (i = 0; i < 3u; i++)
        pin_mode(p_cams[i], 0u, 0u, 0u);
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
    /* outputs with no job any more go off */
    for (k = 1; k <= N_OUTS; k++)
        if (!used[k])
            slot_write((unsigned)k, 0);
}

#ifdef BOARD_CONTROLS
/* a board switch on a pin that is also an output slot with a job is the output's (hellen-alphax-4chan: the D2
   pull-down, OUT_IO13 = output 21), as on the F7 */
static void ctl_write(pin p, int on)
{
    unsigned i, n = 0;

    for (i = 0; i < (unsigned)N_OUTS; i++)
        if (outs[i].port == p.port && outs[i].bit == p.bit)
            n = i + 1u;
    if (n != 0u) {
        for (i = 0; i < CE_NPIN; i++)
            if (chan_out[i] == n)
                return;
        for (i = 0; i < CE_NAUX; i++)
            if (aux_out[i] == n)
                return;
    }
    pin_write(p, on);
}
#endif

void hw_board_controls(const struct ce_cfg *c)
{
#ifdef BOARD_CONTROLS
#define HW_CTL(port_, bit_, level_) do { pin p_; p_.port = (port_); p_.bit = (bit_); ctl_write(p_, (level_)); } while (0)
    BOARD_CONTROLS(c, HW_CTL);
#undef HW_CTL
#else
    (void)c;
#endif
}

void hw_aux_write(uint32_t mask)
{
    int i;
    for (i = 0; i < CE_NAUX; i++) {
        unsigned o = aux_out[i];
        if (o != 0u)
            slot_write(o, (int)((mask >> i) & 1u));
    }
}

/* MAP averaging (ce_p2_sens.c): rusEFI's fast ADC callback runs after every scan of the fast
   ADC; here the ADC1 scan DMA's transfer-complete interrupt does, once per scan of the ten
   inputs (about 13 kHz: 10 x (144 + 12) cycles at 21 MHz). It is on only while MAP averaging
   runs (hw_map_adc, from the main loop), and has the priority of the trigger and output timer
   interrupts, so none preempts another and the core needs no lock (CE_MAPAVG_LOCK stays empty). */
void hw_map_adc(int on)
{
    if (on) {
        DMA2_LIFCR = 1u << 5;                      /* CTCIF0 */
        DMA2_S0CR |= 1u << 4;                      /* TCIE */
        nvic_enable(IRQ_DMA2_S0, 2u);
    } else {
        DMA2_S0CR &= ~(1u << 4);
    }
}

void DMA2_Stream0_IRQHandler(void);
void DMA2_Stream0_IRQHandler(void)
{
    int ch;

    DMA2_LIFCR = 1u << 5;
    ch = ce_p2_sens_map_ch(&eng);
    if (ch > 0 && ch <= CE_NAN)
        ce_p2_sens_map_adc(&eng, adc_buf[ch - 1]);
}

void hw_out(int idx, int on)
{
    if (idx >= 0 && idx < CE_NPIN) {
        unsigned o = chan_out[idx];
        if (o != 0u)
            slot_write(o, on);
    } else if (CE_IS_KNOCK(idx)) {
        hw_knock_window(idx - CE_OUT_KNOCK(0), on);   /* not a pin: a sampling window */
    } else if (CE_IS_MAPW(idx)) {
        ce_p2_sens_mapw(&eng, idx - CE_OUT_MAPW(0), on, TIM2_CNT);   /* not a pin: a MAP window */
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

/* One-shot compare on TIM2 CC3 for the Lua time slice: hw_alarm(t) makes SysTick (priority
   15, the callback of hw_systick_start) run when hw_us() reaches t, so a poll ends at its
   limit and not at the next periodic SysTick (up to a tick late, ~10 ms on the HSI). The
   TIM2 interrupt only clears its flag and pends SysTick, so Lua work never delays the
   trigger or the output queue. */
#define SCB_ICSR REG(0xE000ED04u)

static uint32_t irq_save(void)
{
    uint32_t pm;

    __asm__ volatile ("mrs %0, primask\n\tcpsid i" : "=r" (pm) :: "memory");
    return pm;
}

static void irq_restore(uint32_t pm)
{
    __asm__ volatile ("msr primask, %0" :: "r" (pm) : "memory");
}

void hw_alarm(uint32_t at)
{
    /* TIM2_DIER is also read-modify-written by the priority-2 interrupts (hw_timer_arm sets
       and clears CC1IE, pwm_apply CC2IE): this thread-mode update must not be interrupted
       between its load and store, or a CC1IE set by a crank edge in between would be
       written back as 0 and the output-queue compare lost. PRIMASK is saved and restored
       (not a plain cpsie), so a caller that already has interrupts off stays safe. */
    uint32_t pm = irq_save();

    TIM2_DIER &= ~(1u << 3);
    TIM2_CCR3 = at;
    TIM2_SR = ~(1u << 3);
    TIM2_DIER |= 1u << 3;                          /* CC3IE */
    if (!ce_time_before(TIM2_CNT, at))             /* already due: fire now */
        TIM2_EGR = 1u << 3;
    irq_restore(pm);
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
    if (sr & (1u << 3)) {                          /* CC3: the Lua slice alarm (one shot) */
        TIM2_SR = ~(1u << 3);
        TIM2_DIER &= ~(1u << 3);
        SCB_ICSR = 1u << 26;                       /* PENDSTSET: ce_lua_timer_isr runs at priority 15 */
    }
    if (sr & (1u << 1)) {                          /* CC1: the engine output queue */
        TIM2_SR = ~(1u << 1);
        while (ce_q_pop_due(&eng.q, TIM2_CNT, &a)) {
            hw_out(a.out, a.on);
            ce_tlog_out(&tlog, a.out, a.on, TIM2_CNT);   /* when it changed, as rusEFI's getTimeNowNt() */
        }
        hw_timer_arm();
    }
    if (sr & (1u << 4))                            /* CC4: input capture on TIM2 (icu.c; CC1 to CC3 are used here) */
        hw_icu_irq(2u);
}

/* one edge of the crank (0) or cam (1) from a timer's input capture: the level is the pin's,
   as on the EXTI path, the time is the captured one */
void hw_icu_edge(int input, uint32_t stamp)
{
    int lv = pin_read(input ? p_cam : p_crank);

    ce_tlog_edge(&tlog, &eng.trig, input, lv, ce_engine_edge(&eng, input, lv, stamp), stamp);
}

/* every EXTI interrupt: whichever input lines are pending */
static void exti_dispatch(void)
{
    uint32_t now = TIM2_CNT;
    uint32_t pr = EXTI_PR & (m_crank | m_cam | m_vss | m_flex | m_cams[0] | m_cams[1] | m_cams[2]);
    int k;

    EXTI_PR = pr;
    if (pr & m_vss) {                              /* vehicle speed (rising edges) */
        ce_freq_edge(&eng.vss, now);
        ce_p2_sens_vss_edge(&eng, now);
    }
    if (pr & m_flex)                               /* flex fuel sensor */
        ce_freq_edge(&eng.flex, now);
    if (pr & m_cam) {                              /* cam first: its level qualifies crank edges */
        int lv = pin_read(p_cam);
        ce_tlog_edge(&tlog, &eng.trig, 1, lv, ce_engine_edge(&eng, 1, lv, now), now);
    }
    if (pr & m_crank) {
        int lv = pin_read(p_crank);
        ce_tlog_edge(&tlog, &eng.trig, 0, lv, ce_engine_edge(&eng, 0, lv, now), now);
    }
    for (k = 0; k < 3; k++)                        /* cam inputs 2-4: engine phase, VVT position */
        if (pr & m_cams[k])
            ce_engine_cam_edge(&eng, k + 1, pin_read(p_cams[k]), now);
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
    int k;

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
    d = a | b | c | d;
    for (k = 0; k < 3; k++) {                      /* cam inputs 2-4, if the board has them */
        m_cams[k] = exti_route(p_cams[k], 1, d);
        d |= m_cams[k];
    }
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
    /* rusEFI's Hellen boards drive their LEDs low = on (LED_PIN_MODE OM_INVERTED) */
    pin_write(p_led[0], BOARD_LEDS_INVERTED ? !run : run);
    pin_write(p_led[1], BOARD_LEDS_INVERTED ? !comm : comm);
    pin_write(p_led[2], BOARD_LEDS_INVERTED ? !warn : warn);
    pin_write(p_led[3], BOARD_LEDS_INVERTED ? !err : err);
}

/* --- independent watchdog: LSI ~32 kHz --- */
/* the LSI takes over a new setting within 5 of its cycles (160 us), and does not run before the watchdog
   starts (unless the RTC started it): the waits are bounded, or option bytes programmed at start-up would hang */
static void wdg_wait(void)
{
    uint32_t n;

    for (n = 0; (IWDG_SR & 3u) && n < 100000u; n++)
        ;
}

static void wdg_set(uint32_t pr, uint32_t rlr)
{
    IWDG_KR = 0x5555u;
    wdg_wait();
    IWDG_PR = pr;
    IWDG_RLR = rlr;
    wdg_wait();
    IWDG_KR = 0xAAAAu;
}

void hw_wdg_start(void)
{
    IWDG_KR = 0xCCCCu;
    wdg_set(3u, 250u);                             /* /32 -> 1 kHz, 250 ms */
}

/* Option-byte programming has no specified duration on the F4 (the HAL waits up to 50 s), and it erases
   and rewrites all of them from OPTCR, RDP included. A watchdog reset in between could leave an RDP byte
   that is neither 0xAA nor 0xCC, which the chip reads as protection level 1 (and going back to level 0
   mass-erases the flash), so the period is stretched to 8 s around it, like the tune sector erase does. */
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

/* --- tune storage: ce_store.c's record log in two sectors (A: 10, B: 11), read as memory ---
   record: u32 magic (names the page), u32 length, page, u32 CRC-32 of the page; each sector starts
   with its sequence word (ce_store.h, "two sectors, A/B") */
static const ce_store2_map tune_map = {
    { (const unsigned char *)(uintptr_t)TUNE_ADDR_A, (const unsigned char *)(uintptr_t)TUNE_ADDR_B },
    TUNE_SIZE, 4                                   /* word-programmable flash */
};

/* the newest valid record of page pg (0..2), as mapped flash (no copy; valid until the next burn),
   NULL if none */
const uint8_t *hw_tune_map(int pg, size_t *len)
{
    return ce_store2_find(&tune_map, pg, len);
}

/* where the records are, for ce_page3.h: built at boot and after every hw_tune_save */
void hw_tune_index(ce_store2_index *x)
{
    ce_store2_index_build(&tune_map, x);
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

static void tune_begin(void *ctx)
{
    (void)ctx;
    FLASH_KEYR = 0x45670123u;
    FLASH_KEYR = 0xCDEF89ABu;
    FLASH_SR = 0xF3u;
}

static void tune_end(void *ctx)
{
    (void)ctx;
    FLASH_CR = 1u << 31;                           /* LOCK */
    flush_caches();
}

/* a sector full: erase the other one (about 1-2 s with the CPU stalled; the caller only burns with
   the engine stopped). Stretch the watchdog for it. */
static int tune_erase(void *ctx, int sec)
{
    int ok;

    (void)ctx;
    wdg_set(6u, 1000u);                            /* /256 -> 125 Hz, 8 s */
    FLASH_CR = (2u << 8) | ((sec ? TUNE_SECTOR_B : TUNE_SECTOR_A) << 3) | (1u << 1);   /* PSIZE x32, SNB, SER */
    FLASH_CR |= 1u << 16;                          /* STRT */
    ok = flash_wait();
    wdg_set(3u, 250u);
    return ok;
}

static int tune_word(void *ctx, int sec, size_t off, p_u32 v)
{
    (void)ctx;
    return flash_word((sec ? TUNE_ADDR_B : TUNE_ADDR_A) + (uint32_t)off, (uint32_t)v);
}

int hw_tune_save(int id, const ce_store_src *src)
{
    ce_store2_io io;

    io.ctx = 0;
    io.begin = tune_begin;
    io.end = tune_end;
    io.erase = tune_erase;
    io.word = tune_word;
    io.fword = 0;                                  /* the F4 programs 32-bit words */
    return ce_store2_save(&tune_map, &io, id, src);
}

/* The stack guard: a 32-byte MPU region with no access at __lua_ram_end (stm32f405vg.ld), the
   bottom of the never-allocated margin that lies below the stack reserve. A stack that overruns its
   reserve (Lua's recursion is the one deep user) and then the margin touches it, and that is a
   fault instead of a silent overwrite of the Lua heap or the data. It is a late and blunt one:
   MemManage is not enabled, so the access escalates to HardFault, whose exception entry stacks
   into the same no-access region (thread code, interrupts and handlers share one stack), and the
   core locks up. Default_Handler and hw_outputs_safe never run; the outputs keep their state until
   the watchdog resets the chip (about 250 ms). A frame larger than 32 bytes could also step over
   the guard (the 4 KB margin below it is the second line). A separate handler stack (the main
   loop on PSP, MEMFAULTENA) would make the fault clean; that is for the step that sizes the
   stacks. The default memory map stays on for privileged code (PRIVDEFENA). */
extern uint32_t __lua_ram_end;

void hw_mpu_guard(void)
{
    volatile uint32_t *mpu = (volatile uint32_t *)(uintptr_t)0xE000ED90u;   /* TYPE CTRL RNR RBAR RASR */
    uint32_t a = (uint32_t)(uintptr_t)&__lua_ram_end;

    if (((mpu[0] >> 8) & 0xFFu) == 0u)             /* no MPU regions */
        return;
    mpu[1] = 0;                                     /* off while it is set up */
    mpu[2] = 7u;                                    /* region 7 */
    mpu[3] = a & ~31u;
    mpu[4] = (1u << 28) | (4u << 1) | 1u;           /* XN, AP 000 (no access), SIZE 4 = 32 B, enable */
    mpu[1] = 5u;                                    /* ENABLE | PRIVDEFENA */
    __asm__ volatile ("dsb\n\tisb" ::: "memory");
}

/* A 1 ms interrupt for the Lua time slice (ce_lua_timer_isr): SysTick at the lowest
   priority, so it never delays the trigger or the output timers. Without the crystal the
   core runs on the 16 MHz HSI and the tick is 10 times slower, which only makes the
   slice check coarser; it is only the fallback of the CC3 alarm (hw_alarm). */
#define SYST_CSR  REG(0xE000E010u)
#define SYST_RVR  REG(0xE000E014u)
#define SYST_CVR  REG(0xE000E018u)
#define SCB_SHPR3 REG(0xE000ED20u)
static void (*systick_cb)(void);

void SysTick_Handler(void);
void SysTick_Handler(void)
{
    if (systick_cb != NULL)
        systick_cb();
}

void hw_systick_start(void (*cb)(void))
{
    systick_cb = cb;
    SCB_SHPR3 |= 0xF0000000u;                      /* SysTick: priority 15 */
    SYST_RVR = 168000u - 1u;
    SYST_CVR = 0u;
    SYST_CSR = 7u;                                 /* core clock, interrupt, enable */
}
