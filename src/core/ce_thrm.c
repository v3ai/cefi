/* ce_thrm.c - throttle airflow model and modeled-flow idle (universal C).
 * Translated from rusEFI firmware/controllers/math/throttle_model.cpp/.h/.txt,
 * firmware/controllers/actuators/idle_thread.cpp (modeledFlowIdle path), firmware/util/math/
 * biquad.cpp and firmware/libfirmware/util/src/rusefi_math.cpp at 4185dc5, (C) rusEFI
 * contributors, GPL v3. Changes: C classes become structs with function pointers for the
 * two virtual methods; sqrtf is ce_fsqrt; the table settings are read in place from their
 * stored integer types (rusEFI's scaled_channel factor: raw * (div / mul)); rusEFI's
 * expected<float> is a p_bool plus an out value; the biquad's frequency check (a fatal
 * error in rusEFI) returns P_FALSE; the verboseQuad printf of Biquad::filter is dropped. */
#include "ce_thrm.h"
#include "ce_etb.h"
#include "ce_fmath.h"

#define CE_PI 3.14159265358979323846f      /* CONST_PI */

/* ------------------------------------------------------------------ helpers */

/* outcomes of the solver: rusEFI's expected<float> has only "unexpected" (max iterations),
 * but on a zero derivative it steps to inf or NaN and reports that as a converged value */
#define NEWTON_OK 0
#define NEWTON_MAXITER 1
#define NEWTON_DIVERGED 2

static int newton_status(ce_newton_fn fx, ce_newton_fn dfx, const void *ctx, float x0,
                         float delta_x, unsigned max_iter, float *out)
{
    float xcur, xnext, fv, d;

    xnext = x0;
    do {
        if (max_iter == 0u) {
            return NEWTON_MAXITER;
        }
        max_iter--;
        xcur = xnext;
        fv = fx(ctx, xcur);
        d = dfx(ctx, xcur);
        /* deviation: where the derivative is 0 (a flat part of the area table) rusEFI
         * divides by zero and gets inf or NaN as the "converged" value; a float division
         * by zero is undefined behaviour here, so this is reported as its own outcome
         * (NEWTON_DIVERGED) for the callers to treat as rusEFI treats a non-finite value */
        if (!ce_fisfinite(fv) || !ce_fisfinite(d) || ce_fabs(d) <= 0.0f) {
            return NEWTON_DIVERGED;
        }
        xnext = xcur - fv / d;
    } while (ce_fabs(xnext - xcur) > delta_x);
    if (!ce_fisfinite(xnext)) {
        return NEWTON_DIVERGED;              /* overflow of a huge step */
    }
    *out = xnext;
    return NEWTON_OK;
}

p_bool ce_newton(ce_newton_fn fx, ce_newton_fn dfx, const void *ctx, float x0, float delta_x,
                 unsigned max_iter, float *out)
{
    return newton_status(fx, dfx, ctx, x0, delta_x, max_iter, out) == NEWTON_OK ? P_TRUE
                                                                                : P_FALSE;
}

float ce_tan_taylor(float x)
{
    float x2 = x * x;
    float x3 = x2 * x;
    float x4 = x3 * x;
    float x5 = x4 * x;
    float x6 = x5 * x;
    float x8 = x6 * x2;
    float sin_val = x - (x3 / 6.0f) + (x5 / 120.0f);
    float cos_val = 1.0f - (x2 / 2.0f) + (x4 / 24.0f) - (x6 / 720.0f) + (x8 / 40320.0f);

    return sin_val / cos_val;
}

void ce_bq_reset(ce_bq *b)
{
    b->z1 = 0.0f;
    b->z2 = 0.0f;
}

void ce_bq_init(ce_bq *b)
{
    b->a0 = 1.0f;
    b->a1 = 0.0f;
    b->a2 = 0.0f;
    b->b1 = 0.0f;
    b->b2 = 0.0f;
    ce_bq_reset(b);
}

static float bq_k(float fs, float cutoff)
{
    return ce_tan_taylor(CE_PI * cutoff / fs);
}

static float bq_norm(float k, float q)
{
    return 1.0f / (1.0f + k / q + k * k);
}

static p_bool bq_check(float fs, float f, float q)
{
    /* deviation: fs > 0, f > 0 and q > 0 are also required (rusEFI accepts 0 and 0, then
     * divides 0 by 0, and divides by q = 0 in k / q) */
    return fs > 0.0f && f > 0.0f && q > 0.0f && fs >= 2.5f * f && fs <= 1000.0f * f;
}

p_bool ce_bq_bandpass(ce_bq *b, float fs, float center, float q)
{
    float k, norm;

    if (!bq_check(fs, center, q)) {
        return P_FALSE;
    }
    k = bq_k(fs, center);
    norm = bq_norm(k, q);
    b->a0 = k / q * norm;
    b->a1 = 0.0f;
    b->a2 = -b->a0;
    b->b1 = 2.0f * (k * k - 1.0f) * norm;
    b->b2 = (1.0f - k / q + k * k) * norm;
    return P_TRUE;
}

p_bool ce_bq_lowpass(ce_bq *b, float fs, float cutoff, float q)
{
    float k, norm;

    if (!bq_check(fs, cutoff, q)) {
        return P_FALSE;
    }
    k = bq_k(fs, cutoff);
    norm = bq_norm(k, q);
    b->b1 = 2.0f * (k * k - 1.0f) * norm;
    b->b2 = (1.0f - k / q + k * k) * norm;
    /* DC gain from the stored feedback coefficients (as rusEFI) */
    b->a0 = (1.0f + b->b1 + b->b2) / 4.0f;
    b->a1 = 2.0f * b->a0;
    b->a2 = b->a0;
    return P_TRUE;
}

p_bool ce_bq_highpass(ce_bq *b, float fs, float cutoff, float q)
{
    float k, norm;

    if (!bq_check(fs, cutoff, q)) {
        return P_FALSE;
    }
    k = bq_k(fs, cutoff);
    norm = bq_norm(k, q);
    b->a0 = 1.0f * norm;
    b->a1 = -2.0f * b->a0;
    b->a2 = b->a0;
    b->b1 = 2.0f * (k * k - 1.0f) * norm;
    b->b2 = (1.0f - k / q + k * k) * norm;
    return P_TRUE;
}

float ce_bq_filter(ce_bq *b, float input)
{
    float result = input * b->a0 + b->z1;

    b->z1 = input * b->a1 + b->z2 - b->b1 * result;
    b->z2 = input * b->a2 - b->b2 * result;
    return result;
}

void ce_bq_cook_steady_state(ce_bq *b, float steady_input)
{
    float y = steady_input * (b->a0 + b->a1 + b->a2) / (1.0f + b->b1 + b->b2);
    float steady_z2 = steady_input * b->a2 - y * b->b2;
    float steady_z1 = steady_z2 + steady_input * b->a1 - y * b->b1;

    b->z1 = steady_z1;
    b->z2 = steady_z2;
}

/* ------------------------------------------------------------------ throttle model */

#define PR_N 28
static const float pr_bins[PR_N] = {
    0.53125f, 0.546875f, 0.5625f, 0.578125f, 0.59375f, 0.609375f, 0.625f, 0.640625f,
    0.65625f, 0.671875f, 0.6875f, 0.703125f, 0.71875f, 0.734375f, 0.750f, 0.765625f,
    0.78125f, 0.796875f, 0.8125f, 0.828125f, 0.84375f, 0.859375f, 0.875f, 0.890625f,
    0.90625f, 0.921875f, 0.9375f, 0.953125f };
static const float pr_values[PR_N] = {
    1.0f, 0.9993f, 0.998f, 0.995f, 0.991f, 0.986f, 0.979f, 0.972f,
    0.963f, 0.953f, 0.942f, 0.930f, 0.916f, 0.901f, 0.884f, 0.866f,
    0.845f, 0.824f, 0.800f, 0.774f, 0.745f, 0.714f, 0.679f, 0.642f,
    0.600f, 0.553f, 0.449f, 0.449f };

static float pressure_ratio_flow_correction(float pr)
{
    if (pr < 0.531f) {
        return 1.0f;
    }
    if (pr > 0.95f) {
        return 0.449f;
    }
    return ce_etb_interp2d(pr, pr_bins, pr_values, PR_N);
}

static float flow_corrections(float pressure_ratio, float p_up, float iat)
{
    float pr_corr = pressure_ratio_flow_correction(pressure_ratio);
    /* deviation: an IAT at or below absolute zero gives a correction of 0 (rusEFI divides
     * by 0 or takes the root of a negative) */
    float temp_corr = (iat + CE_THR_C_K_OFFSET > 0.0f) ?
        ce_fsqrt(CE_THR_C_K_OFFSET / (iat + CE_THR_C_K_OFFSET)) : 0.0f;
    float press_corr = p_up / CE_THR_STD_ATMOSPHERE;
    float density_corr = temp_corr * press_corr;

    return pr_corr * density_corr;
}

/* rusEFI's table defaults: setLinearCurve(bins, 0, 100) (12 points, rounded to 0.01 %), the
 * values are 0 */
static const p_u16 area_bins_default[CE_THR_EST_SIZE] = {
    0, 91, 182, 273, 364, 455, 546, 636, 727, 818, 909, 1000 };
static const p_u16 area_values_default[CE_THR_EST_SIZE] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

void ce_thr_defaults(ce_thr_cfg *c)
{
    c->area_bins = area_bins_default;
    c->area_values = area_values_default;
}

/* rusEFI's interpolate2d over scaled_channel bins (priv::getBin): the input is scaled into
 * raw units (value * (mul / div)) and searched in the raw integer bins, only the two values
 * used are converted to float; no float copy of the table */
static void raw_bin(float value, const p_u16 *bins, int n, int *idx, float *frac)
{
    int i;
    float low, high;

    if (ce_fisnan(value) || value <= (float)bins[0]) {
        *idx = 0;
        *frac = 0.0f;
        return;
    }
    if (value >= (float)bins[n - 1]) {
        *idx = n - 2;
        *frac = 1.0f;
        return;
    }
    for (i = 0; i < n - 1; i++) {
        if ((float)bins[i + 1] > value) {
            break;
        }
    }
    low = (float)bins[i];
    high = (float)bins[i + 1];
    *idx = i;
    *frac = (value - low) / (high - low);
}

static float lin(float low, float high, float frac)
{
    return high * frac + low * (1.0f - frac);
}

float ce_thr_area_table(const void *ctx, float tps)
{
    const ce_thr_cfg *c = (const ce_thr_cfg *)ctx;
    int idx;
    float frac;

    /* scaled_channel<uint16_t, 10, 1> bins and values: raw * (1 / 10); tps * 10 is rusEFI's
     * scaling of the input */
    raw_bin(tps * 10.0f, c->area_bins, CE_THR_EST_SIZE, &idx, &frac);
    return lin((float)c->area_values[idx] * (1.0f / 10.0f),
               (float)c->area_values[idx + 1] * (1.0f / 10.0f), frac);
}

void ce_thr_init(ce_thr *m, const ce_thr_cfg *cfg)
{
    m->cfg = cfg;
    m->area = ce_thr_area_table;
    m->area_ctx = cfg;
    m->max_flow = NULL;
    m->max_ctx = NULL;
    m->use_wot_model = P_FALSE;
    m->crossover_angle = 0.0f;
    m->estimated_flow = 0.0f;
}

static float max_engine_flow(const ce_thr *m, float map)
{
    return m->max_flow != NULL ? m->max_flow(m->max_ctx, map) : 0.0f;
}

float ce_thr_part_flow_corr(const ce_thr *m, float tps, float flow_correction)
{
    return m->area(m->area_ctx, tps) * flow_correction;
}

float ce_thr_part_flow(const ce_thr *m, float tps, float pressure_ratio, float p_up, float iat)
{
    return ce_thr_part_flow_corr(m, tps, flow_corrections(pressure_ratio, p_up, iat));
}

/* InverseFlowSolver */
typedef struct inv {
    const ce_thr *model;
    float flow_correction;
    float target;
} inv;

static float inv_fx(const void *ctx, float x)
{
    const inv *s = (const inv *)ctx;

    /* 0 when the estimate equals the target, positive when the estimate is too large */
    return ce_thr_part_flow_corr(s->model, x, s->flow_correction) - s->target;
}

static float inv_dfx(const void *ctx, float x)
{
    /* finite difference over 0.1 degree, as rusEFI */
    return (inv_fx(ctx, x + 0.1f) - inv_fx(ctx, x - 0.1f)) / 0.2f;
}

/* *diverged is set where the solver met a zero or non-finite derivative (rusEFI then
 * returns inf or NaN, see newton_status) */
static float position_for_flow(const ce_thr *m, float flow, float pressure_ratio, float p_up,
                               float iat, p_bool *diverged)
{
    float wide_open = ce_thr_part_flow(m, 100.0f, pressure_ratio, p_up, iat);
    inv s;
    float r = 0.0f;

    *diverged = P_FALSE;
    /* more than the throttle can flow: fully open (the solver could diverge) */
    if (flow > wide_open) {
        return 100.0f;
    }
    s.model = m;
    s.flow_correction = flow_corrections(pressure_ratio, p_up, iat);
    s.target = flow;
    switch (newton_status(inv_fx, inv_dfx, &s, 50.0f, 0.1f, 20u, &r)) {
    case NEWTON_OK:
        return r;
    case NEWTON_DIVERGED:
        *diverged = P_TRUE;
        return 0.0f;
    default:
        return 0.0f;                         /* max iterations: value_or(0) as rusEFI */
    }
}

/* where the solver diverged this gives 0 (rusEFI: NaN or inf; ce_thr_estimate handles that) */
float ce_thr_position_for_flow(const ce_thr *m, float flow, float pressure_ratio, float p_up,
                               float iat)
{
    p_bool diverged;

    return position_for_flow(m, flow, pressure_ratio, p_up, iat, &diverged);
}

float ce_thr_estimate(ce_thr *m, float tip, float tps, float map, float iat)
{
    /* the flow the engine would pull at 0.95 PR */
    const float crossover_pr = 0.95f;
    float p95_flow, angle95;
    p_bool use_wot, diverged;

    /* deviation: a reading of 0 kPa or less is not a usable inlet pressure (rusEFI would
     * divide by it): no flow, the model is off */
    if (!(tip > 0.0f)) {
        m->crossover_angle = 0.0f;
        m->use_wot_model = P_FALSE;
        return 0.0f;
    }
    p95_flow = max_engine_flow(m, tip * crossover_pr);
    angle95 = position_for_flow(m, p95_flow, crossover_pr, tip, iat, &diverged);

    if (diverged) {
        /* deviation: rusEFI gets NaN or +-inf as the crossover angle here, and then
         * "tps > NaN" (or > +inf) is false: the part throttle model is used. The angle is
         * reported as 100 (no WOT region) instead of a non-finite value. (With -inf, which
         * rusEFI gets for a zero flow at tps 100 only, it would pick WOT; not copied.) */
        angle95 = 100.0f;
        use_wot = P_FALSE;
    } else {
        use_wot = tps > angle95;
    }
    m->crossover_angle = angle95;
    m->use_wot_model = use_wot;

    if (use_wot) {
        /* "WOT" model: blend from the P95 point to wide open, where the engine flows its max */
        float max_possible = max_engine_flow(m, tip);

        return ce_etb_interp_clamped(angle95, p95_flow, 100.0f, max_possible, tps);
    } else {
        float pressure_ratio = map / tip;

        return ce_thr_part_flow(m, tps, pressure_ratio, tip, iat);
    }
}

p_bool ce_thr_estimate_sensors(ce_thr *m, float map, float tps, p_bool iat_ok, float iat,
                               p_bool tip_ok, float tip, float *flow)
{
    /* deviation: tip <= 0 counts as a missing reading (see ce_thr_estimate) */
    if (!tip_ok || !iat_ok || !(tip > 0.0f)) {
        return P_FALSE;
    }
    *flow = ce_thr_estimate(m, tip, tps, map, iat);
    return P_TRUE;
}

void ce_thr_slow(ce_thr *m, float map, float tps, p_bool iat_ok, float iat, p_bool tip_ok,
                 float tip)
{
    float f = 0.0f;

    if (!ce_thr_estimate_sensors(m, map, tps, iat_ok, iat, tip_ok, tip, &f)) {
        f = 0.0f;
    }
    m->estimated_flow = f;
}

p_bool ce_thr_inlet_pressure(p_bool has_tip, p_bool tip_ok, float tip, p_bool has_baro,
                             p_bool baro_ok, float baro, float *out)
{
    if (has_tip) {
        *out = tip;
        return tip_ok;
    }
    if (has_baro) {
        *out = baro;
        return baro_ok;
    }
    *out = CE_THR_STD_ATMOSPHERE;
    return P_TRUE;
}

float ce_thr_pressure_ratio(float map, float inlet_pressure)
{
    /* deviation: no division by a pressure of 0 or less (rusEFI gets inf or NaN) */
    if (!(inlet_pressure > 0.0f)) {
        return 0.0f;
    }
    return map / inlet_pressure;
}

/* ------------------------------------------------------------------ modeled-flow idle */

static const p_u16 z16[CE_MFI_SIZE] = { 0, 0, 0, 0, 0, 0, 0, 0 };
static const p_u8 z8[CE_MFI_SIZE] = { 0, 0, 0, 0, 0, 0, 0, 0 };
static const p_s8 zs8[CE_MFI_SIZE] = { 0, 0, 0, 0, 0, 0, 0, 0 };

void ce_mfi_defaults(ce_mfi_cfg *c)
{
    c->max_airmass = 0;
    c->cylinders = 4;
    c->use_timing_pid = P_FALSE;
    c->flow_flow = z16;
    c->flow_position = z8;
    c->timing_bins = zs8;
    c->timing_values = zs8;
}

void ce_mfi_init(ce_mfi *m, const ce_mfi_cfg *cfg)
{
    m->cfg = cfg;
    ce_bq_init(&m->hpf);
    (void)ce_bq_highpass(&m->hpf, 20.0f, 1.0f, 0.54f);
    m->timing = 0.0f;
    m->target_airmass = 0;
    m->target_flow = 0.0f;
}

float ce_mfi_position(ce_mfi *m, float iac, p_bool idling, float rpm)
{
    const ce_mfi_cfg *c = m->cfg;
    float total, timing_air, idle_air, kg_per_h;

    /* idleMaximumAirmass: scaled_channel<uint8_t, 1, 2> = raw * (2 / 1) mg */
    total = 0.01f * iac * ((float)c->max_airmass * 2.0f);
    /* static_cast<uint16_t>: clamped here (an out-of-range cast is undefined) */
    m->target_airmass = (p_u16)ce_f2u(total > 65535.0f ? 65535.0f : total);

    /* extract high frequency content to be handled by timing */
    timing_air = (c->use_timing_pid && idling) ? ce_bq_filter(&m->hpf, total) : 0.0f;

    /* airmass delta -> timing */
    {
        int idx;
        float frac;

        /* int8 bins and values, searched in place (no float copy of the tables) */
        if (ce_fisnan(timing_air) || timing_air <= (float)c->timing_bins[0]) {
            idx = 0;
            frac = 0.0f;
        } else if (timing_air >= (float)c->timing_bins[CE_MFI_SIZE - 1]) {
            idx = CE_MFI_SIZE - 2;
            frac = 1.0f;
        } else {
            for (idx = 0; idx < CE_MFI_SIZE - 2; idx++) {
                if ((float)c->timing_bins[idx + 1] > timing_air) {
                    break;
                }
            }
            frac = (timing_air - (float)c->timing_bins[idx]) /
                   ((float)c->timing_bins[idx + 1] - (float)c->timing_bins[idx]);
        }
        m->timing = lin((float)c->timing_values[idx], (float)c->timing_values[idx + 1], frac);
    }

    /* the residual low frequency content goes through airflow */
    idle_air = total - timing_air;
    kg_per_h = 3.6f * 0.001f * idle_air * rpm / 60.0f * (float)c->cylinders / 2.0f;
    m->target_flow = kg_per_h;

    /* desired flow -> idle valve position; scaled_channel<uint16_t, 100, 1> bins (input
     * scaled by 100, raw search as rusEFI) and <uint8_t, 2, 1> values (raw * 1/2) */
    {
        int idx;
        float frac;

        raw_bin(kg_per_h * 100.0f, c->flow_flow, CE_MFI_SIZE, &idx, &frac);
        return lin((float)c->flow_position[idx] * (1.0f / 2.0f),
                   (float)c->flow_position[idx + 1] * (1.0f / 2.0f), frac);
    }
}

float ce_mfi_timing(const ce_mfi *m)
{
    return m->timing;
}
