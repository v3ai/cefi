/* ce_ctlf.c - rusEFI's float PID and 3-D table lookup (universal C).
 * Translated from rusEFI firmware/util/math/efi_pid.cpp, firmware/util/math/efi_pid.h
 * and firmware/libfirmware/util/include/rusefi/interpolation.h (interpolate3d) at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Deviations from rusEFI: the C++ classes
 * Pid / PidCic / PidIndustrial are one struct with a kind field (the virtual calls become
 * a switch); warnings are dropped; std::min is ce_fmin; DBL_EPSILON is written as a
 * float literal (the comparison is the same for any float that matters); a dTime <= 0
 * skips the D quotient (rusEFI computes it first and then ignores it); cic_count and
 * reset_counter are unsigned (rusEFI: int, overflow is UB); PidIndustrial's division by
 * p == 0 or by td + dTime/loss == 0 falls back to the loss -> 0 limit. */
#include "ce_ctlf.h"
#include "ce_fmath.h"
#include "ce_fuel.h"      /* ce_fx_interp (interpolate2d), ce_fx_interp_clamped */

float ce_fpid_period_s(const ce_fpid_cfg *c)
{
    float ms = c->period_ms;
    if (ms < (float)CE_FPID_MIN_PERIOD_MS)       /* GET_PERIOD_LIMITED (maxI) */
        ms = (float)CE_FPID_MIN_PERIOD_MS;
    return ms * 0.001f;                           /* MS2SEC */
}

void ce_fpid_reset(ce_fpid *p)
{
    int i;
    p->d_term = 0.0f;
    p->i_term = 0.0f;
    p->output = 0.0f;
    p->input = 0.0f;
    p->target = 0.0f;
    p->prev_err = 0.0f;
    p->err_amp = 1.0f;
    p->reset_counter++;
    if (p->kind == CE_FPID_CIC) {                 /* PidCic::reset */
        p->cic_count = 0;
        for (i = 0; i < CE_FPID_CIC_SIZE; i++)
            p->cic_buf[i] = 0.0f;
        p->cic_inv = 1.0f / (float)CE_FPID_CIC_SIZE;
    }
}

void ce_fpid_init(ce_fpid *p, const ce_fpid_cfg *cfg, int kind)
{
    p->cfg = cfg;
    p->kind = kind;
    p->reset_counter = 0;
    p->i_term_min = -1000000.0f;
    p->i_term_max = 1000000.0f;
    p->cond_integration = 0;
    p->antiwindup_freq = 0.0f;
    p->deriv_filter_loss = 0.0f;
    p->cic_count = 0;
    ce_fpid_reset(p);
}

int ce_fpid_same(const ce_fpid *p, const ce_fpid_cfg *o)
{
    const ce_fpid_cfg *c = p->cfg;
    if (c == 0)
        return 0;                                 /* "first execution during initialization" */
    return !(c->p < o->p || c->p > o->p || c->i < o->i || c->i > o->i ||
             c->d < o->d || c->d > o->d || c->offset < o->offset || c->offset > o->offset ||
             c->period_ms < o->period_ms || c->period_ms > o->period_ms);
}

void ce_fpid_set_err_amp(ce_fpid *p, float coef)
{
    p->err_amp = coef;
}

static void update_i_term(ce_fpid *p, float value)
{
    const ce_fpid_cfg *c = p->cfg;
    if (p->kind == CE_FPID_CIC) {
        /* PidCic::updateITerm: cascaded integrator-comb */
        p_u32 pos, prev;
        float sum = 0.0f;
        int i;
        p->cic_count++;
        pos = (p->cic_count >> CE_FPID_CIC_SHIFT) % (p_u32)CE_FPID_CIC_SIZE;
        prev = ((p->cic_count - 1u) >> CE_FPID_CIC_SHIFT) % (p_u32)CE_FPID_CIC_SIZE;
        if (prev != pos)
            p->cic_buf[pos] = 0.0f;
        p->cic_buf[pos] += value;
        for (i = 0; i < CE_FPID_CIC_SIZE; i++)
            sum += p->cic_buf[i];
        p->i_term = sum * p->cic_inv;
        return;
    }
    p->i_term += value;
    if (p->i_term > c->max_v * 100.0f)
        p->i_term = c->max_v * 100.0f;
    if (p->i_term > p->i_term_max)
        p->i_term = p->i_term_max;
    if (p->i_term < -c->max_v * 100.0f)
        p->i_term = -c->max_v * 100.0f;
    if (p->i_term < p->i_term_min)
        p->i_term = p->i_term_min;
}

float ce_fpid_unclamped_pf(ce_fpid *p, float target, float input, float dtime, float pfactor)
{
    const ce_fpid_cfg *c = p->cfg;
    float error, p_term;
    p->target = target;
    p->input = input;
    error = (target - input) * p->err_amp;
    p_term = pfactor * error;
    update_i_term(p, c->i * dtime * error);
    if (dtime <= 0.0f) {
        p->d_term = 0.0f;
        p->prev_err = error;
        return p_term + c->offset;
    }
    p->d_term = c->d / dtime * (error - p->prev_err);
    p->prev_err = error;
    return p_term + p->i_term + p->d_term + c->offset;
}

float ce_fpid_unclamped(ce_fpid *p, float target, float input, float dtime)
{
    return ce_fpid_unclamped_pf(p, target, input, dtime, p->cfg->p);
}

static float industrial_out(ce_fpid *p, float target, float input, float dtime)
{
    const ce_fpid_cfg *c = p->cfg;
    float ad, bd, error, p_term, out, limited;

    error = (target - input) * p->err_amp;
    p_term = c->p * error;
    if (ce_fabs(p->deriv_filter_loss) > 2.220446e-16f) {
        float td = 0.0f, den = 0.0f;
        int ok = c->p < 0.0f || c->p > 0.0f;
        if (ok) {
            td = c->d / c->p;
            den = td + dtime / p->deriv_filter_loss;
            ok = den < 0.0f || den > 0.0f;
        }
        if (ok) {
            ad = td / den;
            bd = c->p * ad / p->deriv_filter_loss;
        } else {                                  /* cefi: p == 0 or den == 0: the loss -> 0 limit, no division by zero */
            ad = 0.0f;
            bd = dtime > 0.0f ? c->d / dtime : 0.0f;
        }
    } else {
        ad = 0.0f;
        bd = dtime > 0.0f ? c->d / dtime : 0.0f;   /* cefi: no division by zero */
    }
    p->d_term = p->d_term * ad + (error - p->prev_err) * bd;
    update_i_term(p, c->i * dtime * error);
    out = p_term + p->i_term + p->d_term + c->offset;
    limited = out;
    if (limited < c->min_v)
        limited = c->min_v;
    if (limited > c->max_v)
        limited = c->max_v;
    p->i_term += dtime * p->antiwindup_freq * (limited - out);
    p->prev_err = error;
    return limited;
}

float ce_fpid_out(ce_fpid *p, float target, float input, float dtime)
{
    const ce_fpid_cfg *c = p->cfg;
    float prev_i, out;

    if (p->kind == CE_FPID_CIC)
        return ce_fpid_unclamped(p, target, input, dtime);   /* PidCic::getOutput */
    if (p->kind == CE_FPID_INDUSTRIAL)
        return industrial_out(p, target, input, dtime);
    if (p->cond_integration)
        update_i_term(p, 0.0f);
    prev_i = p->i_term;
    out = ce_fpid_unclamped(p, target, input, dtime);
    if (p->cond_integration) {
        float delta = p->i_term - prev_i;
        if (delta > 0.0f && out > c->max_v) {
            float excess = ce_fmin(delta, out - c->max_v);
            p->i_term -= excess;
            out -= excess;
        } else if (delta < 0.0f && out < c->min_v) {
            float excess = ce_fmin(-delta, c->min_v - out);
            p->i_term += excess;
            out += excess;
        }
    }
    if (out > c->max_v)
        out = c->max_v;
    else if (out < c->min_v)
        out = c->min_v;
    p->output = out;
    return out;
}

float ce_fpid_out_period(ce_fpid *p, float target, float input)
{
    return ce_fpid_out(p, target, input, ce_fpid_period_s(p->cfg));
}

/* priv::getBin + interpolate3d (same as the fuel port's, public here) */
static void bin(const float *bins, int n, float v, int *idx, float *frac)
{
    int i;
    if (ce_fisnan(v) || v <= bins[0]) {
        *idx = 0;
        *frac = 0.0f;
    } else if (v >= bins[n - 1]) {
        *idx = n - 2;
        *frac = 1.0f;
    } else {
        for (i = 0; i < n - 1; i++)
            if (bins[i + 1] > v)
                break;
        *idx = i;
        *frac = (v - bins[i]) / (bins[i + 1] - bins[i]);
    }
}

float ce_f3d(const float *table, const float *row_bins, int rows, float y,
             const float *col_bins, int cols, float x)
{
    int ri, ci;
    float rf, cf, ll, ul, lr, ur, left, right;
    bin(row_bins, rows, y, &ri, &rf);
    bin(col_bins, cols, x, &ci, &cf);
    ll = table[ri * cols + ci];
    ul = table[(ri + 1) * cols + ci];
    lr = table[ri * cols + ci + 1];
    ur = table[(ri + 1) * cols + ci + 1];
    left = ul * rf + ll * (1.0f - rf);
    right = ur * rf + lr * (1.0f - rf);
    return right * cf + left * (1.0f - cf);
}

void ce_blend_zero(ce_blend_cfg *b)
{
    int i;
    for (i = 0; i < CE_BLEND_N * CE_BLEND_N; i++)
        b->table[i] = 0.0f;
    for (i = 0; i < CE_BLEND_N; i++) {
        b->load_bins[i] = (float)i;
        b->rpm_bins[i] = (float)i;
    }
    for (i = 0; i < CE_BLEND_FACTOR; i++) {
        b->blend_bins[i] = (float)i;
        b->blend_values[i] = 0.0f;
    }
    b->param_on = 0;
    b->yaxis_override = 0;
}

/* calculateBlend (controllers/math/engine_math.h, blend_table_s overload) */
void ce_blend_calc(const ce_blend_cfg *cfg, float rpm, float load, int param_ok, float param,
                   int yo_ok, float yo, ce_blend_res *out)
{
    float table_value, factor;

    out->param = 0.0f;
    out->bias = 0.0f;
    out->value = 0.0f;
    out->y_axis = 0.0f;
    if (!cfg->param_on || !param_ok)
        return;
    if (cfg->yaxis_override)
        load = yo_ok ? yo : 0.0f;                 /* value_or(0) */
    table_value = ce_f3d(cfg->table, cfg->load_bins, CE_BLEND_N, load, cfg->rpm_bins, CE_BLEND_N, rpm);
    factor = ce_fx_interp(cfg->blend_bins, cfg->blend_values, CE_BLEND_FACTOR, param);
    out->param = param;
    out->bias = factor;
    out->value = (1.0f / 100.0f) * factor * table_value;   /* BLEND_PERCENT_TO_RATIO */
    out->y_axis = load;
}

/* efiRound(value, precision) without a negative zero (fixNegativeZero) */
static float efi_round(float value, float precision)
{
    float r = (float)ce_f2i_round(value / precision) * precision;
    return r + 0.0f;                              /* -0.0f + 0.0f is +0.0f */
}

void ce_set_linear(float *a, int n, float from, float to, float precision)
{
    int i;
    for (i = 0; i < n; i++) {
        /* interpolateMsg("setLinearCurve", 0, from, n - 1, to, i); a single entry is `from` */
        float v = n > 1 ? from + (to - from) * (float)i / (float)(n - 1) : from;
        a[i] = efi_round(v, precision);
    }
}

void ce_set_rpm_bin(float *a, int n, float idle_rpm, float top_rpm)
{
    int i, step;
    if (n < 1)
        return;                                   /* rusEFI only passes n >= 2 */
    a[0] = idle_rpm - 150.0f;                     /* special handling of the first two cells */
    if (n > 2) {
        step = ce_f2i(efi_round((top_rpm - idle_rpm) / (float)(n - 2), 50.0f) - 150.0f);
        for (i = 1; i < n - 1; i++)
            a[i] = idle_rpm + (float)(step * (i - 1));
    }
    a[n - 1] = top_rpm;
}

void ce_set_rpm_table_bin(float *a, int n)
{
    ce_set_rpm_bin(a, n, 800.0f, 7000.0f);        /* DEFAULT_RPM_AXIS_HIGH_VALUE */
}
