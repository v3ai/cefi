/* ce_icu.h - timer input capture for the crank and cam inputs (universal C): which
 * timer channel a pin can use, how a captured count becomes the engine's microsecond
 * timestamp, and the choice between hardware capture and EXTI per input. The register
 * work is in the platform code (src/plat/stm32f4/icu.c, src/plat/at32f435/icu.c). See
 * ce_icu.c for the rusEFI files. */
#ifndef CE_ICU_H
#define CE_ICU_H

#include "port.h"

/* ---- pins to timer channels (STM32F4 / AT32F435 alternate functions) ---- */
typedef struct ce_icu_pin {
    p_u8 timer;                 /* TIMx, 1..14 (6 and 7 have no inputs) */
    p_u8 chan;                  /* 1..4 */
    p_u8 af;                    /* GPIO alternate function number: 1 TIM1-2, 2 TIM3-5, 3 TIM8-11, 9 TIM12-14 */
} ce_icu_pin;

/* Timers the platform may hand out (bit n = TIMn) and the channels already taken. */
typedef struct ce_icu_set {
    p_u16 ok_timers;
    p_u8  used[15];             /* per timer: bit c-1 = channel c is taken */
} ce_icu_set;
void ce_icu_set_init(ce_icu_set *s, unsigned ok_timers);

/* Is the pin (port 0 = A ... 8 = I, bit 0..15) on any timer channel at all, and on one
   that is allowed and free? (getIcuParams with a null result pointer.) */
p_bool ce_icu_available(const ce_icu_set *s, unsigned port, unsigned bit);
/* Claim the first allowed and free timer channel of the pin (rusEFI getIcuParams, which
   walks the alternatives the same way, in the order of its table); 0 on success, -1 if
   the pin has none. */
int  ce_icu_alloc(ce_icu_set *s, unsigned port, unsigned bit, ce_icu_pin *out);
void ce_icu_release(ce_icu_set *s, const ce_icu_pin *p);

/* ---- timers ---- */
typedef struct ce_icu_timer {
    p_u32 base;                 /* register block */
    p_u8  apb2;                 /* 1 = on APB2 (timer clock = 2 x PCLK2), else APB1 */
    p_u8  en_bit;               /* RCC APB1ENR / APB2ENR bit */
    p_u8  bits32;               /* 1 = 32-bit counter (TIM2, TIM5) */
    p_u8  irq;                  /* the interrupt the capture/compare events are on */
    p_u8  nchan;                /* capture channels the timer has */
} ce_icu_timer;
/* NULL for a timer with no input capture */
const ce_icu_timer *ce_icu_timer_info(unsigned timer);

/* ---- timestamps ---- */
/* The microsecond timestamp of a captured edge. now and cnt are the engine's clock and
   the capture timer's own counter read back to back in the interrupt; cap is the
   captured count; width_mask is 0xFFFF or 0xFFFFFFFF. Both counters tick once per
   microsecond; they need not be in phase. The edge is (cnt - cap) counts old, so the
   result is now minus that, correct as long as the interrupt is served within one
   counter period (65 ms for a 16-bit timer). */
p_u32 ce_icu_stamp(p_u32 now, p_u32 cnt, p_u32 cap, p_u32 width_mask);
/* The prescaler value that makes a timer tick once per microsecond from its clock */
p_u32 ce_icu_psc(p_u32 timer_clock_hz);

/* ---- choosing the input method (trigger_input.cpp turnOnTriggerInputPin) ---- */
#define CE_TIN_OFF  0
#define CE_TIN_EXTI 1
#define CE_TIN_ICU  2
/* what the board asks for */
#define CE_TIN_WANT_EXTI 0
#define CE_TIN_WANT_ICU  1          /* capture, EXTI if the pin cannot */
/* The method for one input: CE_TIN_OFF for no pin; ICU only if asked and icu_ok. rusEFI
   tries ADC, then EXTI and reports "Not input pin" if neither takes the pin; cefi tries
   timer capture, then EXTI (an EXTI line is always there for a GPIO). */
int ce_tin_choose(p_bool pin_valid, int want, p_bool icu_ok);

#endif
