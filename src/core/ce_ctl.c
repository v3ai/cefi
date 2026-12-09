/* ce_ctl.c - PID, software PWM, frequency inputs (universal C). */
#include "ce_ctl.h"

/* ---------------------------------------------------------------- PID */

void ce_pid_reset(ce_pid *p)
{
    p->integ = 0;
    p->last_err = 0;
    p->init = 0;
}

static p_s64 clamp64(p_s64 v, p_s64 lo, p_s64 hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

p_s32 ce_pid_run(ce_pid *p, p_s32 kp, p_s32 ki, p_s32 kd, p_s32 err, p_u32 dt_ms,
                 p_s32 lo, p_s32 hi)
{
    p_s64 integ;
    p_s32 d = 0;
    p_s64 out;

    if (dt_ms == 0u)
        dt_ms = 1u;
    if (dt_ms > 1000u)
        dt_ms = 1000u;
    /* ki [0.1 %/unit/s x1000] * err * dt_ms -> output x 1e6 */
    integ = (p_s64)p->integ + clamp64((p_s64)ki * (p_s64)err, -((p_s64)1 << 50), (p_s64)1 << 50) * (p_s64)dt_ms;
    integ = clamp64(integ, (p_s64)lo * 1000000L, (p_s64)hi * 1000000L);
    p->integ = (p_s32)clamp64(integ, -2147483647L, 2147483647L);
    if (p->init)
        d = ce_muldiv(kd, (p_s32)clamp64((p_s64)err - (p_s64)p->last_err, -2147483647L, 2147483647L),
                      (p_s32)dt_ms);
    p->last_err = err;
    p->init = 1;
    /* summed in 64 bits: each term may saturate at the 32-bit limits */
    out = (p_s64)ce_muldiv(kp, err, 1000L) + (p_s64)ce_muldiv(p->integ, 1L, 1000000L) + (p_s64)d;
    return (p_s32)clamp64(out, (p_s64)lo, (p_s64)hi);
}

/* ---------------------------------------------------------------- software PWM */

void ce_pwm_init(ce_pwm *p)
{
    int i;
    for (i = 0; i < CE_PWM_N; i++) {
        p->c[i].period = 0;
        p->c[i].on = 0;
        p->c[i].t0 = 0;
        p->c[i].new_period = 0;
        p->c[i].new_on = 0;
        p->c[i].level = 0;
        p->c[i].run = 0;
    }
}

void ce_pwm_set(ce_pwm *p, int ch, p_u32 hz, p_s32 duty10, p_u32 now)
{
    ce_pwm_ch *c;
    p_u32 per, on;

    if (ch < 0 || ch >= CE_PWM_N)
        return;
    c = &p->c[ch];
    duty10 = ce_clamp(duty10, 0L, 1000L);
    if (hz == 0u || duty10 == 0 || duty10 == 1000) {
        /* static level, at once */
        c->run = 0;
        c->period = 0;
        c->new_period = 0;
        c->level = hz == 0u ? (duty10 >= 500) : (duty10 == 1000);
        return;
    }
    if (hz > 10000u)
        hz = 10000u;
    per = ce_udiv_round((p_u64)1000000UL, (p_u64)hz);
    on = ce_udiv_round((p_u64)per * (p_u64)duty10, (p_u64)1000u);
    if (!c->run) {
        c->run = 1;
        c->period = per;
        c->on = on;
        c->new_period = per;
        c->new_on = on;
        c->t0 = now;
        c->level = 1;
        return;
    }
    c->new_period = per;
    c->new_on = on;
}

p_u32 ce_pwm_run(ce_pwm *p, p_u32 now, p_u32 *next)
{
    p_u32 mask = 0, nx = now + 100000UL, edge;
    int i, have = 0;

    for (i = 0; i < CE_PWM_N; i++) {
        ce_pwm_ch *c = &p->c[i];
        if (c->run) {
            /* past the end of the period: start the next (taking new settings) */
            if (!ce_time_before(now, c->t0 + c->period)) {
                if (ce_time_since(now, c->t0) >= 2u * c->period)
                    c->t0 = now;              /* fell far behind: restart here */
                else
                    c->t0 += c->period;
                c->period = c->new_period;
                c->on = c->new_on;
            }
            c->level = ce_time_before(now, c->t0 + c->on);
            edge = c->level ? c->t0 + c->on : c->t0 + c->period;
            if (!have || ce_time_before(edge, nx)) {
                nx = edge;
                have = 1;
            }
        }
        if (c->level)
            mask |= 1UL << i;
    }
    *next = nx;
    return mask;
}

/* ---------------------------------------------------------------- frequency input */

void ce_freq_edge(ce_freq *f, p_u32 now)
{
    if (f->n > 0u)
        f->period = ce_time_since(now, f->last);
    f->last = now;
    f->n++;
}

p_u32 ce_freq_hz100(const ce_freq *f, p_u32 now, p_u32 timeout_us)
{
    p_u32 per = f->period, since;

    if (f->n < 2u || per == 0u)
        return 0;
    since = ce_time_since(now, f->last);
    if (since > timeout_us || since > 2u * per)
        return 0;
    return ce_udiv_round((p_u64)100000000UL, (p_u64)per);
}
