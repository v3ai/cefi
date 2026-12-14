/* icu.c - crank and cam inputs on timer input capture instead of EXTI (AT32F435, the
 * same timer blocks as the STM32F4: Artery reference manual, chapter "TMR"; the STM32F4,
 * RM0090 chapter 17/18/19): the timer captures the edge in hardware, so the timestamp
 * does not carry the interrupt latency or its jitter. Which timer channel a pin has is
 * in src/core/ce_icu.c; the stamp arithmetic too. Selected per board with
 * BOARD_TRIG_ICU 1 (board_cfg.h); a pin without a free timer channel stays on EXTI.
 * Platform code (C99). */
#include "board_cfg.h"
#include "hw.h"
#include "ce_icu.h"
#include "ce_math.h"

#ifndef BOARD_TRIG_ICU
#define BOARD_TRIG_ICU 0
#endif

/* timer clocks: both APB buses have the same divider here (clock.c), so every timer runs at
   hw_tmrclk_hz() (288 MHz at the 8 MHz crystal plan) */
#define TIMCLK_APB1 hw_tmrclk_hz()
#define TIMCLK_APB2 hw_tmrclk_hz()

/* every timer with inputs except TIM6/7 (none) and TIM11 (measures the crystal, then is
   free, but kept out so that start-up code may still use it) */
#define ICU_TIMERS 0x773Eu         /* TIM1-5 are bits 1..5, TIM8-10 and 12-14 are 8..10 and 12..14 */

/* register offsets of the general-purpose and advanced timers */
#define T_CR1   0x00u
#define T_DIER  0x0Cu
#define T_SR    0x10u
#define T_EGR   0x14u
#define T_CCMR1 0x18u
#define T_CCMR2 0x1Cu
#define T_CCER  0x20u
#define T_CNT   0x24u
#define T_PSC   0x28u
#define T_ARR   0x2Cu
#define T_CCR1  0x34u

#ifndef BOARD_TRIG_ICU_FILTER
#define BOARD_TRIG_ICU_FILTER 0u   /* ICxF: 0 = none; 1..15 sample the input N times (RM0090 table) */
#endif

static ce_icu_set iset;
static uint8_t iset_ready;
static volatile uint32_t icu_lost;   /* overcaptures seen (edges lost), a diagnostic */
static struct { ce_icu_pin p; uint8_t on; } inp[2];   /* 0 crank, 1 cam */

#define TREG(base, off) REG((base) + (off))

int hw_icu_enable(int input, uint32_t pn_port, unsigned pn_bit)
{
    ce_icu_pin p;
    const ce_icu_timer *t;
    uint32_t base, ccmr, sh, ch;
    unsigned port;
    int want = BOARD_TRIG_ICU ? CE_TIN_WANT_ICU : CE_TIN_WANT_EXTI;

    if (!BOARD_TRIG_ICU || input < 0 || input > 1)   /* off: the compiler drops the rest and its state */
        return 0;
    inp[input].on = 0;
    if (!iset_ready) {
        ce_icu_set_init(&iset, ICU_TIMERS);
        iset.used[2] = 7u;          /* TIM2 channels 1 to 3: the output queue, the aux PWM, the Lua alarm */
        iset_ready = 1;
    }
    port = GPIO_INDEX(pn_port);
    if (ce_tin_choose(pn_port != 0u, want, pn_port != 0u && ce_icu_available(&iset, port, pn_bit)) !=
        CE_TIN_ICU)
        return 0;
    if (ce_icu_alloc(&iset, port, pn_bit, &p) != 0)
        return 0;
    t = ce_icu_timer_info(p.timer);
    if (!t)
        return 0;
    base = t->base;
    ch = p.chan;

    /* the pin: alternate function, no pull (the board conditions the signal) */
    GPIO_PUPDR(pn_port) &= ~(3u << (2u * pn_bit));
    if (pn_bit < 8u)
        GPIO_AFRL(pn_port) = (GPIO_AFRL(pn_port) & ~(0xFu << (4u * pn_bit))) | ((uint32_t)p.af << (4u * pn_bit));
    else
        GPIO_AFRH(pn_port) = (GPIO_AFRH(pn_port) & ~(0xFu << (4u * (pn_bit - 8u)))) |
                             ((uint32_t)p.af << (4u * (pn_bit - 8u)));
    GPIO_MODER(pn_port) = (GPIO_MODER(pn_port) & ~(3u << (2u * pn_bit))) | (2u << (2u * pn_bit));

    /* the timer: 1 us per count, free running (TIM2 already is the engine clock) */
    if (p.timer != 2u) {
        if (t->apb2)
            RCC_APB2ENR |= 1u << t->en_bit;
        else
            RCC_APB1ENR |= 1u << t->en_bit;
        (void)(t->apb2 ? RCC_APB2ENR : RCC_APB1ENR);
        if (!(TREG(base, T_CR1) & 1u)) {
            TREG(base, T_CR1) = t->bits32 ? TIM_CR1_PMEN : 0u;   /* TMR5 is 32-bit only with PMEN */
            TREG(base, T_PSC) = ce_icu_psc(t->apb2 ? TIMCLK_APB2 : TIMCLK_APB1);
            TREG(base, T_ARR) = t->bits32 ? 0xFFFFFFFFu : 0xFFFFu;
            TREG(base, T_EGR) = 1u;                 /* load the prescaler */
            TREG(base, T_SR) = 0;
            TREG(base, T_CR1) = (t->bits32 ? TIM_CR1_PMEN : 0u) | 1u;
        }
    }
    /* the channel: input on its own pin (CCxS = 01), filter, both edges (CCxP and CCxNP) */
    ccmr = ch <= 2u ? T_CCMR1 : T_CCMR2;
    sh = 8u * ((ch - 1u) & 1u);
    TREG(base, T_CCER) &= ~(0xFu << (4u * (ch - 1u)));
    TREG(base, ccmr) = (TREG(base, ccmr) & ~(0xFFu << sh)) | ((1u | (BOARD_TRIG_ICU_FILTER << 4)) << sh);
    TREG(base, T_CCER) |= (1u | 2u | 8u) << (4u * (ch - 1u));
    TREG(base, T_SR) = ~((1u << ch) | (1u << (8u + ch)));
    TREG(base, T_DIER) |= 1u << ch;
    inp[input].p = p;
    inp[input].on = 1;
    nvic_enable(t->irq, 2u);
    return 1;
}

int hw_icu_active(int input)
{
    return (input == 0 || input == 1) ? inp[input].on : 0;
}

/* a capture/compare interrupt of one timer: stamp every captured edge and hand it to
   the engine in the order the edges happened (the cam first on a tie, as the EXTI path
   does: its level qualifies the crank edge) */
void hw_icu_irq(unsigned timer)
{
    const ce_icu_timer *t = ce_icu_timer_info(timer);
    uint32_t base, now, cnt, sr, mask, ts[2], cap[2];
    int i, have[2];

    if (!t)
        return;
    base = t->base;
    mask = t->bits32 ? 0xFFFFFFFFu : 0xFFFFu;
    /* order matters: SR and every pending CCRx first, the counters after, back to back, so
       that cap <= cnt always holds (a capture between the reads would make cap newer than
       cnt and the stamp 65 ms old on a 16-bit timer). Reading CCRx clears CCxIF; only the
       overcapture flag is cleared by hand, so an edge captured after the CCR read keeps its
       interrupt flag and fires the handler again. */
    sr = REG(base + T_SR);
    for (i = 0; i < 2; i++) {
        uint32_t ch;
        have[i] = 0;
        cap[i] = 0;
        ts[i] = 0;
        if (!inp[i].on || inp[i].p.timer != timer)
            continue;
        ch = inp[i].p.chan;
        if (!((sr >> ch) & 1u))
            continue;
        cap[i] = REG(base + T_CCR1 + 4u * (ch - 1u));
        if ((sr >> (8u + ch)) & 1u) {
            REG(base + T_SR) = ~(1u << (8u + ch));   /* CCxOF: an edge was lost */
            icu_lost++;
        }
        have[i] = 1;
    }
    if (!have[0] && !have[1])
        return;
    now = REG(0x40000000u + T_CNT);                 /* TIM2: the engine clock */
    cnt = REG(base + T_CNT);
    for (i = 0; i < 2; i++)
        if (have[i])
            ts[i] = ce_icu_stamp(now, cnt, cap[i], mask);
    if (have[0] && have[1]) {
        if (ce_time_before(ts[0], ts[1])) {
            hw_icu_edge(0, ts[0]);
            hw_icu_edge(1, ts[1]);
        } else {
            hw_icu_edge(1, ts[1]);
            hw_icu_edge(0, ts[0]);
        }
    } else if (have[1]) {
        hw_icu_edge(1, ts[1]);
    } else if (have[0]) {
        hw_icu_edge(0, ts[0]);
    }
    hw_timer_arm();
}

/* the timers' interrupt vectors (startup.c has them as weak defaults); TIM2's is in hw.c,
   where the output queue shares it */
void TIM1_BRK_TIM9_IRQHandler(void);
void TIM1_UP_TIM10_IRQHandler(void);
void TIM1_TRG_COM_TIM11_IRQHandler(void);
void TIM1_CC_IRQHandler(void);
void TIM3_IRQHandler(void);
void TIM4_IRQHandler(void);
void TIM8_BRK_TIM12_IRQHandler(void);
void TIM8_UP_TIM13_IRQHandler(void);
void TIM8_TRG_COM_TIM14_IRQHandler(void);
void TIM8_CC_IRQHandler(void);
void TIM5_IRQHandler(void);
void TIM1_BRK_TIM9_IRQHandler(void) { hw_icu_irq(9u); }
void TIM1_UP_TIM10_IRQHandler(void) { hw_icu_irq(10u); }
void TIM1_TRG_COM_TIM11_IRQHandler(void) { hw_icu_irq(11u); }
void TIM1_CC_IRQHandler(void) { hw_icu_irq(1u); }
void TIM3_IRQHandler(void) { hw_icu_irq(3u); }
void TIM4_IRQHandler(void) { hw_icu_irq(4u); }
void TIM8_BRK_TIM12_IRQHandler(void) { hw_icu_irq(12u); }
void TIM8_UP_TIM13_IRQHandler(void) { hw_icu_irq(13u); }
void TIM8_TRG_COM_TIM14_IRQHandler(void) { hw_icu_irq(14u); }
void TIM8_CC_IRQHandler(void) { hw_icu_irq(8u); }
void TIM5_IRQHandler(void) { hw_icu_irq(5u); }
