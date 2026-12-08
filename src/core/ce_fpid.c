/* ce_fpid.c - floating point PID (universal C).
 * Translated from rusEFI firmware/util/math/efi_pid.cpp (class Pid) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Not translated: PidCic and PidIndustrial (no user
 * yet), the console printing and the TunerStudio status posting (the fields are public).
 * Deviation: no division by zero: with dTime <= 0 the D term is 0 (rusEFI computes
 * dFactor / dTime, an infinity, but does not use it in the returned value then). */
#include "ce_fpid.h"

#define PID_MINIMAL_PERIOD_MS 5

void ce_fpid_reset(ce_fpid *p)
{
    p->d_term = 0.0f;
    p->i_term = 0.0f;
    p->output = 0.0f;
    p->input = 0.0f;
    p->target = 0.0f;
    p->prev_error = 0.0f;
    p->err_amp = 1.0f;
    p->reset_counter++;
}

void ce_fpid_init(ce_fpid *p, const ce_pidcfg *par)
{
    p->par = par;
    p->reset_counter = 0;
    p->i_term_min = -1000000.0f;
    p->i_term_max = 1000000.0f;
    p->cond_integration = P_FALSE;
    ce_fpid_reset(p);
}

/* exact float equality without ==, which -Wfloat-equal rejects */
static p_bool same(float a, float b)
{
    return (a < b || a > b) ? P_FALSE : P_TRUE;
}

p_bool ce_fpid_is_same(const ce_fpid *p, const ce_pidcfg *o)
{
    if (p->par == NULL) {
        return P_FALSE;   /* "could happen on first execution during initialization" */
    }
    return (same(p->par->p, o->p) && same(p->par->i, o->i) && same(p->par->d, o->d)
            && same((float)p->par->offset, (float)o->offset) && p->par->period_ms == o->period_ms)
               ? P_TRUE : P_FALSE;
}

static void update_i_term(ce_fpid *p, float value)
{
    float lim = (float)p->par->max_value * 100.0f;
    p->i_term += value;
    /* "If we have exceeded the ability of the controlled device to hit target, the I
     * factor will keep accumulating and approach infinity. Here we limit the I-term #353" */
    if (p->i_term > lim) {
        p->i_term = lim;
    }
    if (p->i_term > p->i_term_max) {
        p->i_term = p->i_term_max;
    }
    /* rusEFI: "kind of a hack": the lower limit is -maxValue * 100 too */
    if (p->i_term < -lim) {
        p->i_term = -lim;
    }
    if (p->i_term < p->i_term_min) {
        p->i_term = p->i_term_min;
    }
}

float ce_fpid_unclamped(ce_fpid *p, float target, float input, float dtime)
{
    return ce_fpid_unclamped_pf(p, target, input, dtime, p->par->p);
}

float ce_fpid_unclamped_pf(ce_fpid *p, float target, float input, float dtime, float pfactor)
{
    float error, p_term;

    p->target = target;
    p->input = input;
    error = (target - input) * p->err_amp;
    p_term = pfactor * error;
    update_i_term(p, p->par->i * dtime * error);
    if (dtime > 0.0f) {
        p->d_term = p->par->d / dtime * (error - p->prev_error);
    } else {
        p->d_term = 0.0f;
    }
    p->prev_error = error;
    if (dtime <= 0.0f) {
        /* rusEFI: warning "PID: unexpected dTime" */
        return p_term + (float)p->par->offset;
    }
    return p_term + p->i_term + p->d_term + (float)p->par->offset;
}

float ce_fpid_out(ce_fpid *p, float target, float input, float dtime)
{
    float prev_i, out, lo, hi;

    if (p->cond_integration) {
        update_i_term(p, 0.0f);
    }
    prev_i = p->i_term;
    out = ce_fpid_unclamped(p, target, input, dtime);
    lo = (float)p->par->min_value;
    hi = (float)p->par->max_value;

    if (p->cond_integration) {
        float delta_i = p->i_term - prev_i;
        if (delta_i > 0.0f && out > hi) {
            float excess = out - hi;
            if (delta_i < excess) {
                excess = delta_i;
            }
            p->i_term -= excess;
            out -= excess;
        } else if (delta_i < 0.0f && out < lo) {
            float excess = lo - out;
            if (-delta_i < excess) {
                excess = -delta_i;
            }
            p->i_term += excess;
            out += excess;
        }
    }
    if (out > hi) {
        out = hi;
    } else if (out < lo) {
        out = lo;
    }
    p->output = out;
    return out;
}

float ce_fpid_out_period(ce_fpid *p, float target, float input)
{
    p_s16 ms = p->par->period_ms;
    if (ms < PID_MINIMAL_PERIOD_MS) {
        ms = PID_MINIMAL_PERIOD_MS;
    }
    return ce_fpid_out(p, target, input, (float)ms * 0.001f);
}
