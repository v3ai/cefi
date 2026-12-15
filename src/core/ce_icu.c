/* ce_icu.c - timer input capture helpers for the trigger inputs (universal C).
 * Translated from rusEFI firmware/hw_layer/ports/stm32/stm32_icu.cpp (the pin to timer
 * channel table, getIcuParams) and firmware/hw_layer/digital_input/trigger/
 * trigger_input.cpp (the choice of input method per pin) at 4185dc5, (C) rusEFI
 * contributors, GPL v3.
 * Changes: the table is plain data keyed by port and bit; the timer clock and
 * alternate function numbers come from the timer, not from ChibiOS macros; rusEFI
 * lists PB8 and PB9 on TIM3 channels 3 and 4, which they are not (PB8/PB9 are TIM4
 * CH3/CH4 on AF2 and TIM10/TIM11 CH1 on AF3, RM0090 table 9): the table has TIM4;
 * channels 3 and 4 are allowed (rusEFI's ChibiOS ICU driver could only use 1 and 2, the
 * register-level code here has no such limit); rusEFI at 4185dc5 has no ICU trigger
 * input (only EXTI, ADC and comparator), so the capture path itself (stamp
 * arithmetic, the register set-up in the platform code) is cefi's own. */
#include "ce_icu.h"

/* code = timer * 4 + (channel - 1); 0 = no alternative */
#define TC(t, c) ((p_u8)((t) * 4 + (c) - 1))

typedef struct {
    p_u8 port, bit;
    p_u8 alt[3];
} icu_row;

static const icu_row rows[] = {
    { 0u, 0u,  { TC(5, 1), 0, 0 } },
    { 0u, 1u,  { TC(2, 2), TC(5, 2), 0 } },
    { 0u, 2u,  { TC(2, 3), TC(5, 3), TC(9, 1) } },
    { 0u, 3u,  { TC(2, 4), TC(5, 4), TC(9, 2) } },
    { 0u, 6u,  { TC(3, 1), TC(13, 1), 0 } },
    { 0u, 7u,  { TC(3, 2), TC(14, 1), 0 } },
    { 0u, 8u,  { TC(1, 1), 0, 0 } },
    { 0u, 9u,  { TC(1, 2), 0, 0 } },
    { 0u, 10u, { TC(1, 3), 0, 0 } },
    { 0u, 11u, { TC(1, 4), 0, 0 } },
    { 0u, 15u, { TC(2, 1), 0, 0 } },
    { 1u, 0u,  { TC(3, 3), 0, 0 } },
    { 1u, 1u,  { TC(3, 4), 0, 0 } },
    { 1u, 3u,  { TC(2, 2), 0, 0 } },
    { 1u, 4u,  { TC(3, 1), 0, 0 } },
    { 1u, 5u,  { TC(3, 2), 0, 0 } },
    { 1u, 6u,  { TC(4, 1), 0, 0 } },
    { 1u, 7u,  { TC(4, 2), 0, 0 } },
    { 1u, 8u,  { TC(4, 3), TC(10, 1), 0 } },
    { 1u, 9u,  { TC(4, 4), TC(11, 1), 0 } },
    { 1u, 10u, { TC(2, 3), 0, 0 } },
    { 1u, 11u, { TC(2, 4), 0, 0 } },
    { 1u, 14u, { TC(12, 1), 0, 0 } },
    { 1u, 15u, { TC(12, 2), 0, 0 } },
    { 2u, 6u,  { TC(3, 1), TC(8, 1), 0 } },
    { 2u, 7u,  { TC(3, 2), TC(8, 2), 0 } },
    { 2u, 8u,  { TC(3, 3), TC(8, 3), 0 } },
    { 2u, 9u,  { TC(3, 4), TC(8, 4), 0 } },
    { 3u, 12u, { TC(4, 1), 0, 0 } },
    { 3u, 13u, { TC(4, 2), 0, 0 } },
    { 3u, 14u, { TC(4, 3), 0, 0 } },
    { 3u, 15u, { TC(4, 4), 0, 0 } },
    { 4u, 5u,  { TC(9, 1), 0, 0 } },
    { 4u, 6u,  { TC(9, 2), 0, 0 } },
    { 4u, 9u,  { TC(1, 1), 0, 0 } },
    { 4u, 11u, { TC(1, 2), 0, 0 } },
    { 4u, 13u, { TC(1, 3), 0, 0 } },
    { 4u, 14u, { TC(1, 4), 0, 0 } },
    { 5u, 6u,  { TC(10, 1), 0, 0 } },
    { 5u, 7u,  { TC(11, 1), 0, 0 } },
    { 5u, 8u,  { TC(13, 1), 0, 0 } },
    { 5u, 9u,  { TC(14, 1), 0, 0 } },
    { 7u, 6u,  { TC(12, 1), 0, 0 } },
    { 7u, 9u,  { TC(12, 2), 0, 0 } },
    { 7u, 10u, { TC(5, 1), 0, 0 } },
    { 7u, 11u, { TC(5, 2), 0, 0 } },
    { 7u, 12u, { TC(5, 3), 0, 0 } },
    { 8u, 0u,  { TC(5, 4), 0, 0 } },
    { 8u, 2u,  { TC(8, 4), 0, 0 } },
    { 8u, 5u,  { TC(8, 1), 0, 0 } },
    { 8u, 6u,  { TC(8, 2), 0, 0 } },
    { 8u, 7u,  { TC(8, 3), 0, 0 } }
};
#define N_ROWS ((unsigned)(sizeof(rows) / sizeof(rows[0])))

static const ce_icu_timer timers[15] = {
    { 0u, 0u, 0u, 0u, 0u, 0u },                                  /* 0 */
    { 0x40010000u, 1u, 0u,  0u, 27u, 4u },                       /* TIM1  CC */
    { 0x40000000u, 0u, 0u,  1u, 28u, 4u },                       /* TIM2 */
    { 0x40000400u, 0u, 1u,  0u, 29u, 4u },                       /* TIM3 */
    { 0x40000800u, 0u, 2u,  0u, 30u, 4u },                       /* TIM4 */
    { 0x40000C00u, 0u, 3u,  1u, 50u, 4u },                       /* TIM5 */
    { 0u, 0u, 0u, 0u, 0u, 0u },                                  /* TIM6: no inputs */
    { 0u, 0u, 0u, 0u, 0u, 0u },                                  /* TIM7: no inputs */
    { 0x40010400u, 1u, 1u,  0u, 46u, 4u },                       /* TIM8  CC */
    { 0x40014000u, 1u, 16u, 0u, 24u, 2u },                       /* TIM9  (with TIM1 BRK) */
    { 0x40014400u, 1u, 17u, 0u, 25u, 1u },                       /* TIM10 (with TIM1 UP) */
    { 0x40014800u, 1u, 18u, 0u, 26u, 1u },                       /* TIM11 (with TIM1 TRG/COM) */
    { 0x40001800u, 0u, 6u,  0u, 43u, 2u },                       /* TIM12 (with TIM8 BRK) */
    { 0x40001C00u, 0u, 7u,  0u, 44u, 1u },                       /* TIM13 (with TIM8 UP) */
    { 0x40002000u, 0u, 8u,  0u, 45u, 1u }                        /* TIM14 (with TIM8 TRG/COM) */
};

const ce_icu_timer *ce_icu_timer_info(unsigned timer)
{
    if (timer >= 15u || timers[timer].base == 0u)
        return 0;
    return &timers[timer];
}

static unsigned af_of(unsigned timer)
{
    if (timer <= 2u)
        return 1u;
    if (timer <= 5u)
        return 2u;
    if (timer <= 11u)
        return 3u;
    return 9u;
}

void ce_icu_set_init(ce_icu_set *s, unsigned ok_timers)
{
    unsigned i;

    s->ok_timers = (p_u16)(ok_timers & 0x7FFFu);
    for (i = 0; i < 15u; i++)
        s->used[i] = 0u;
}

/* index of the alternative a of row r that is allowed and free, or -1 */
static int pick(const ce_icu_set *s, const icu_row *r, unsigned start)
{
    unsigned a;

    for (a = start; a < 3u; a++) {
        unsigned code = r->alt[a], t, c;

        if (code == 0u)
            break;
        t = code / 4u;
        c = code % 4u;
        if (((unsigned)s->ok_timers >> t) & 1u && !(((unsigned)s->used[t] >> c) & 1u))
            return (int)a;
    }
    return -1;
}

static const icu_row *find_row(unsigned port, unsigned bit)
{
    unsigned i;

    for (i = 0; i < N_ROWS; i++)
        if (rows[i].port == port && rows[i].bit == bit)
            return &rows[i];
    return 0;
}

p_bool ce_icu_available(const ce_icu_set *s, unsigned port, unsigned bit)
{
    const icu_row *r = find_row(port, bit);

    return (r && pick(s, r, 0u) >= 0) ? P_TRUE : P_FALSE;
}

int ce_icu_alloc(ce_icu_set *s, unsigned port, unsigned bit, ce_icu_pin *out)
{
    const icu_row *r = find_row(port, bit);
    int a;
    unsigned code;

    if (!r)
        return -1;
    a = pick(s, r, 0u);
    if (a < 0)
        return -1;
    code = r->alt[a];
    out->timer = (p_u8)(code / 4u);
    out->chan = (p_u8)(code % 4u + 1u);
    out->af = (p_u8)af_of(code / 4u);
    s->used[code / 4u] = (p_u8)(s->used[code / 4u] | (1u << (code % 4u)));
    return 0;
}

void ce_icu_release(ce_icu_set *s, const ce_icu_pin *p)
{
    if (p->timer < 15u && p->chan >= 1u && p->chan <= 4u)
        s->used[p->timer] = (p_u8)(s->used[p->timer] & ~(1u << (p->chan - 1u)));
}

p_u32 ce_icu_stamp(p_u32 now, p_u32 cnt, p_u32 cap, p_u32 width_mask)
{
    p_u32 age = (cnt - cap) & width_mask;

    /* a capture newer than the counter read (age wraps to about the full width) is a
       capture of this very tick, not one a whole timer period ago */
    if (age > width_mask / 2u)
        age = 0u;
    return now - age;
}

p_u32 ce_icu_psc(p_u32 timer_clock_hz)
{
    p_u32 div = timer_clock_hz / 1000000u;

    return div > 0u ? div - 1u : 0u;
}

int ce_tin_choose(p_bool pin_valid, int want, p_bool icu_ok)
{
    if (!pin_valid)
        return CE_TIN_OFF;
    if (want == CE_TIN_WANT_ICU && icu_ok)
        return CE_TIN_ICU;
    return CE_TIN_EXTI;
}
