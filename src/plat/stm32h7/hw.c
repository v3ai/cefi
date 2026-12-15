/* hw.c - STM32H743 hardware: outputs, trigger inputs, ADC, the output timer and the
 * watchdog (the tune storage is flash.c). The board (pins, peripherals) comes from
 * board_cfg.h. Platform code (C99). Register use per ST RM0433; structure and logic are
 * ../stm32f4/hw.c's, the differences being the H7's peripherals (GPIO on AHB4, EXTI and
 * SYSCFG on APB4, ADCv4 + DMAMUX, 200 MHz timer clock). */
#include "board_cfg.h"
#include "hw.h"
#include "adc.h"
#include "adc_pin.h"
#include "board_ram.h"
#include "ce_engine.h"
#include "ce_tlog.h"

extern ce_engine eng;      /* main.c */
extern ce_tlog tlog;       /* main.c: the tooth / composite logger, fed from the interrupts below */

static const pin outs[] = BOARD_OUTS;               /* board outputs 1..n */
#define N_OUTS ((int)(sizeof(outs) / sizeof(outs[0])))
static const pin safe_low[] = BOARD_SAFE_LOW;
static const pin safe_high[] = BOARD_SAFE_HIGH;   /* chip selects: released (high) from reset */
static const pin p_pwren = PIN_PWR_EN;           /* board power enable: low from reset, high in hw_init */
static const pin init_high[] = BOARD_INIT_HIGH;
static const pin p_drv = PIN_DRV_EN;
static const pin p_led[4] = { PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR };
/* BOARD_LEDS_INVERTED: the LEDs light when the pin is low (rusEFI's LED_PIN_MODE=OM_INVERTED, the
   Hellen boards); the output latch of a dark LED is then high */
#define LED_LV(on) (BOARD_LEDS_INVERTED ? ((on) ? 0 : 1) : ((on) ? 1 : 0))
static const pin p_crank = PIN_CRANK, p_cam = PIN_CAM, p_vss = PIN_VSS, p_flex = PIN_FLEX;
/* cam inputs 2-4 (rusEFI camInputs[1..3]): a board that wires them defines PIN_CAM2..4 */
static const pin p_cams[3] = { PIN_CAM2, PIN_CAM3, PIN_CAM4 };
static const uint8_t adc_ch[CE_NAN] = BOARD_ADC_CH;
/* DMA target: in SRAM1, the non-cacheable window (startup.c), 32-byte aligned */
static volatile uint16_t adc_buf[CE_NAN] CE_RAM_DMA __attribute__((aligned(32)));

/* The pin of each ADC1 input channel INP0..INP19 (adc_pin.h); the knock input (ADC3)
   is named by the board: PIN_KNOCK. */
static const pin adc1_pin[20] = H743_ADC1_PINS;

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

/* board output n (1..) on or off: every one is an MCU pin, active high (the H7 platform has no smart chips yet) */
static void slot_write(unsigned n, int on)
{
    pin_write(outs[n - 1u], on);
}

/* Called from reset (before RAM is set up) and from the fault handler: only constant
   tables. Output latch low first, then the pin becomes an output. */
void hw_outputs_safe(void)
{
    unsigned i;

    RCC_AHB4ENR |= 0x7FFu;                        /* GPIOA..K */
    (void)RCC_AHB4ENR;
    /* driver enable: open drain, released (high-Z) = drivers disabled */
    if (p_drv.port) {
        GPIO_BSRR(p_drv.port) = 1u << p_drv.bit;
        pin_mode(p_drv, 1u, 1u, 0u);
    }
    for (i = 0; i < sizeof(outs) / sizeof(outs[0]); i++)
        out_low(outs[i]);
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
    out_low(p_pwren);                             /* the board's SD card and wideband power off */
    for (i = 0; i < 4u; i++) {
        pin_write(p_led[i], LED_LV(0));
        pin_mode(p_led[i], 1u, 0u, 0u);
    }
}

void hw_init(void)
{
    unsigned i;
    uint32_t pcsel;

    /* the board's peripheral power (Hellen modules: the MM100 PWR_EN pin, rusEFI's
       setHellenMegaEnPin(true) at start-up) */
    pin_write(p_pwren, 1);

    /* trigger and frequency inputs: plain inputs (the board conditions them) */
    pin_mode(p_crank, 0u, 0u, 0u);
    pin_mode(p_cam, 0u, 0u, 0u);
    for (i = 0; i < 3u; i++)
        pin_mode(p_cams[i], 0u, 0u, 0u);
    pin_mode(p_vss, 0u, 0u, 0u);
    pin_mode(p_flex, 0u, 0u, 0u);

    /* TIM2: 32-bit free-running microsecond counter (APB1 timer clock 200 MHz) */
    RCC_APB1LENR |= 1u << 0;
    (void)RCC_APB1LENR;
    TIM2_CR1 = 0;
    TIM2_PSC = h7_tim_mhz() - 1u;                  /* 200, or what is left without PLL1 (clock.c) */
    TIM2_ARR = 0xFFFFFFFFu;
    TIM2_CCMR1 = 0;                                /* CC1: output compare, frozen */
    TIM2_EGR = 1u;                                 /* load the prescaler */
    TIM2_SR = 0;
    TIM2_CR1 = 1u;

    /* ADC1: scan of the ten inputs, continuous, DMA2 stream 0 (DMAMUX1 channel 8)
       circular into adc_buf. 12 bit like the F4, so the core's counts are the same. */
    for (i = 0; i < CE_NAN; i++)
        pin_mode(adc1_pin[adc_ch[i]], 3u, 0u, 0u); /* analog */
    RCC_AHB1ENR |= (1u << 1) | (1u << 5);          /* DMA2, ADC12 */
    (void)RCC_AHB1ENR;
    ADC_CCR(ADC12_COMMON) = 2u << 18;              /* async clock (per_ck 64 MHz) / 4 = 16 MHz */
    (void)adc_power_up(ADC1_BASE);                 /* regulator, calibration, ADEN */
    ADC_CFGR(ADC1_BASE) = 3u | (6u << 2) | (1u << 12) | (1u << 13);   /* DMNGT circular DMA, 12 bit, OVRMOD, CONT */
    ADC_CFGR2(ADC1_BASE) = 0;
    /* 64.5 cycles on every channel: 4 us at the 16 MHz ADC clock, 8 us on revision V silicon (see
       periph.c KN_FS_NOM); with the 6.5 of the conversion a scan of the ten inputs takes 44 us
       (revision V 89 us), so the MAP averaging callback (hw_map_adc) comes at 22 (11) kHz, rusEFI's
       fast ADC at 10 kHz */
    ADC_SMPR1(ADC1_BASE) = 0x2DB6DB6Du;            /* channels 0-9 */
    ADC_SMPR2(ADC1_BASE) = 0x2DB6DB6Du;            /* ... and 10-19 */
    ADC_SQR1(ADC1_BASE) = (uint32_t)(CE_NAN - 1);  /* L */
    ADC_SQR2(ADC1_BASE) = 0;
    ADC_SQR3(ADC1_BASE) = 0;
    ADC_SQR4(ADC1_BASE) = 0;
    pcsel = 0;
    for (i = 0; i < CE_NAN; i++) {
        uint32_t ch = adc_ch[i];
        pcsel |= 1u << ch;                         /* the channel's input is preselected */
        if (i < 4u)
            ADC_SQR1(ADC1_BASE) |= ch << (6u + 6u * i);
        else if (i < 9u)
            ADC_SQR2(ADC1_BASE) |= ch << (6u * (i - 4u));
        else if (i < 14u)
            ADC_SQR3(ADC1_BASE) |= ch << (6u * (i - 9u));
        else
            ADC_SQR4(ADC1_BASE) |= ch << (6u * (i - 14u));
    }
    ADC_PCSEL(ADC1_BASE) = pcsel;
    DMA2_S0CR = 0;
    while (DMA2_S0CR & 1u)
        ;
    DMAMUX1_CCR(8) = DMAREQ_ADC1;                  /* DMA2 stream 0 <- ADC1 */
    DMA2_LIFCR = 0x3Du;
    DMA2_S0PAR = ADC_DR_ADDR(ADC1_BASE);
    DMA2_S0M0AR = (uint32_t)(uintptr_t)adc_buf;
    DMA2_S0NDTR = CE_NAN;
    DMA2_S0FCR = 0;
    DMA2_S0CR = (1u << 13) | (1u << 11) | (1u << 10) | (1u << 8) | 1u;   /* 16/16 bit, MINC, CIRC, EN */
    ADC_CR(ADC1_BASE) |= 1u << 2;                  /* ADSTART */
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
   pull-down, OUT_IO13 = output 21), as on the F4 and the F7 */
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
   inputs. It is on only while MAP averaging runs (hw_map_adc, from the main loop), and has the
   priority of the trigger and output timer interrupts, so none preempts another and the core
   needs no lock (CE_MAPAVG_LOCK stays empty). */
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
    dsb();                                         /* the clear must land before the handler returns */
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
   limit and not at the next periodic SysTick. The TIM2 interrupt only clears its flag and
   pends SysTick, so Lua work never delays the trigger or the output queue. */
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
       between its load and store (see ../stm32f4/hw.c). PRIMASK is saved and restored, so a
       caller that already has interrupts off stays safe. */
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
        TIM2_SR = ~(1u << 2); dsb();
        hw_pwm_irq();
    }
    if (sr & (1u << 3)) {                          /* CC3: the Lua slice alarm (one shot) */
        TIM2_SR = ~(1u << 3); dsb();
        TIM2_DIER &= ~(1u << 3);
        SCB_ICSR = 1u << 26;                       /* PENDSTSET: ce_lua_timer_isr runs at priority 15 */
    }
    if (sr & (1u << 1)) {                          /* CC1: the engine output queue */
        TIM2_SR = ~(1u << 1); dsb();
        while (ce_q_pop_due(&eng.q, TIM2_CNT, &a)) {
            hw_out(a.out, a.on);
            ce_tlog_out(&tlog, a.out, a.on, TIM2_CNT);   /* when it changed, as rusEFI's getTimeNowNt() */
        }
        hw_timer_arm();
    }
}

/* every EXTI interrupt: whichever input lines are pending */
static void exti_dispatch(void)
{
    uint32_t now = TIM2_CNT;
    uint32_t pr = EXTI_C1PR1 & (m_crank | m_cam | m_vss | m_flex | m_cams[0] | m_cams[1] | m_cams[2]);
    int k;

    EXTI_C1PR1 = pr;
    dsb();                                         /* the clear must land before the handler returns (M7 write buffer) */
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
    EXTI_RTSR1 |= m;
    if (both_edges)
        EXTI_FTSR1 |= m;
    else
        EXTI_FTSR1 &= ~m;
    EXTI_C1PR1 = m;
    EXTI_C1IMR1 |= m;
    irq = line <= 4u ? IRQ_EXTI0 + line : (line <= 9u ? IRQ_EXTI9_5 : IRQ_EXTI15_10);
    nvic_enable(irq, 2u);
    return m;
}

void hw_trigger_start(void)
{
    uint32_t a, b, c, d;
    int k;

    RCC_APB4ENR |= 1u << 1;                        /* SYSCFG */
    (void)RCC_APB4ENR;
    /* with interrupts off until the masks are set: a handler that ran before would
       leave its line pending and fire forever */
    irq_disable();
    a = exti_route(p_crank, 1, 0);
    b = exti_route(p_cam, 1, a);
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
    pin_write(p_led[0], LED_LV(run));
    pin_write(p_led[1], LED_LV(comm));
    pin_write(p_led[2], LED_LV(warn));
    pin_write(p_led[3], LED_LV(err));
}

/* --- independent watchdog: LSI ~32 kHz --- */
static int wdg_on;                                 /* set once hw_wdg_start has run */

/* wait for the PVU/RVU bits to clear, at most 5 ms. Deviation from the F4 (and a
   defence): with the IWDG not started the LSI may be off and the update never completes,
   so the wait must not spin forever */
static void wdg_wait(void)
{
    uint32_t t0 = hw_us();

    while ((IWDG_SR & 3u) && (uint32_t)(hw_us() - t0) < 5000u)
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
    wdg_on = 1;
    wdg_set(3u, 250u);                             /* /32 -> 1 kHz, 250 ms */
}

/* the long watchdog for a flash erase that stalls the CPU (the H723: one flash bank, as on
   the F4): on = 8 s (/256, RLR 1000), off = the normal 250 ms. The F4 does the same around
   its erase (not in rusEFI, which has no such guard). Does nothing before hw_wdg_start: writing
   PR/RLR then would wait on an LSI that is not running, and no watchdog is counting. */
void hw_wdg_long(int on)
{
    if (!wdg_on)
        return;
    if (on)
        wdg_set(6u, 1000u);
    else
        wdg_set(3u, 250u);
}

void hw_wdg_feed(void)
{
    IWDG_KR = 0xAAAAu;
}

/* The stack guard: a 32-byte MPU region with no access at __stack_guard (stm32h743.ld), the bottom
   of the never-allocated margin below the stack reserve at the top of the DTCM: a stack that
   overruns its reserve (Lua's recursion is the one deep user) and then the margin faults instead of
   silently overwriting the Lua heap region below it. What the fault then does is in ../stm32f4/hw.c
   (hw_mpu_guard). Region 7, beside the DMA window of startup.c (region 0): the MPU is already on and
   stays on, as the ADC's DMA buffer is in that window. */
extern uint32_t __stack_guard;

void hw_mpu_guard(void)
{
    uint32_t a = (uint32_t)(uintptr_t)&__stack_guard;

    dsb();
    MPU_RNR = 7u;
    MPU_RASR = 0u;                                 /* off while it is set up */
    MPU_RBAR = a & ~31u;
    MPU_RASR = (1u << 28) | (4u << 1) | 1u;        /* XN, AP 000 (no access), SIZE 4 = 32 B, enable */
    dsb();
    isb();
}

/* A 1 ms interrupt for the Lua time slice (ce_lua_timer_isr): SysTick at the lowest
   priority, so it never delays the trigger or the output timers. Without PLL1 the core runs
   on the 64 MHz HSI and the tick is about 6 times slower, which only makes the slice check
   coarser; it is only the fallback of the CC3 alarm (hw_alarm). */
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
    SYST_RVR = 400000u - 1u;
    SYST_CVR = 0u;
    SYST_CSR = 7u;                                 /* core clock, interrupt, enable */
}
