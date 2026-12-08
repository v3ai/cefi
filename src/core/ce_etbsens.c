/* ce_etbsens.c - throttle and pedal position sensors (universal C).
 * Translated from rusEFI firmware/controllers/sensors/redundant_sensor.cpp,
 * redundant_ford_tps.cpp, converters/linear_func.cpp, tps_smoothing.h,
 * util/math/exp_average.h and init/sensor/init_tps.cpp at 4185dc5, (C) rusEFI
 * contributors, GPL v3. Changes: plain functions on values instead of the sensor
 * registry (see ce_etbsens.h); the ADC subscription, timeouts and low-pass filter are the
 * platform's; the firmwareError() reports of init_tps are error codes. Not translated: the
 * SENT TPS, consumeObdSensors, Lua/CAN sensors. */
#include "ce_etbsens.h"
#include "ce_fmath.h"

ce_res ce_res_val(float v)
{
    ce_res r;
    r.v = v;
    r.ok = P_TRUE;
    r.code = CE_SR_OK;
    return r;
}

ce_res ce_res_err(int code)
{
    ce_res r;
    r.v = 0.0f;
    r.ok = P_FALSE;
    r.code = code;
    return r;
}

/* ---------------------------------------------------------------- LinearFunc */

void ce_linf_init(ce_linf *f, float divide_input)
{
    f->a = 1.0f;
    f->b = 0.0f;
    f->min_out = 0.0f;
    f->max_out = 0.0f;
    f->divide = divide_input;
}

void ce_linf_configure(ce_linf *f, float in1, float out1, float in2, float out2,
                       float min_out, float max_out)
{
    f->min_out = min_out;
    f->max_out = max_out;
    in1 = in1 / f->divide;
    in2 = in2 / f->divide;
    /* INTERPOLATION_A */
    f->a = (out1 - out2) / (in1 - in2);
    f->b = out1 - f->a * in1;
}

ce_res ce_linf_convert(const ce_linf *f, float in)
{
    float result = f->a * in + f->b;

    /* "Flipped error codes in case of m_a < 0 so that they indicate whether the input
     * voltage is high/low, instead of the output high/low" */
    if (result > f->max_out) {
        return ce_res_err(f->a > 0.0f ? CE_SR_HIGH : CE_SR_LOW);
    }
    if (result < f->min_out) {
        return ce_res_err(f->a > 0.0f ? CE_SR_LOW : CE_SR_HIGH);
    }
    return ce_res_val(result);
}

/* ------------------------------------------------------------------ redundant */

ce_res ce_red_get(ce_res s1, ce_res s2, float max_diff, p_bool ignore_second)
{
    float delta;

    /* "If we're set to disable redundancy, just pass thru the first sensor" */
    if (ignore_second) {
        return s1;
    }
    /* "If either result is invalid, return invalid." */
    if (!s1.ok || !s2.ok) {
        return ce_res_err(CE_SR_INCONSISTENT);
    }
    delta = ce_fabs(s1.v - s2.v);
    if (delta > max_diff) {
        return ce_res_err(CE_SR_INCONSISTENT);
    }
    /* "Both sensors are valid, and their readings are close. All is well. Return the
     * average" */
    return ce_res_val((s1.v + s2.v) / 2.0f);
}

ce_res ce_red_ford_get(ce_res tps1, ce_res tps2, float max_diff, float secondary_max)
{
    float tps2_actual, avg_threshold;

    if (!tps1.ok || !tps2.ok) {
        return ce_res_err(CE_SR_INCONSISTENT);
    }
    /* "The 'actual' position resolved by the second throttle - this tops out at
     * m_secondaryMaximum instead of 100%" */
    tps2_actual = tps2.v * secondary_max / 100.0f;
    /* "Switch modes slightly below the maximum of the secondary, to avoid misbehavior
     * near 100%" */
    avg_threshold = secondary_max * 0.9f;

    /* Case 1: both sensors show low position, average result */
    if (tps1.v < avg_threshold && tps2_actual < avg_threshold) {
        float delta = ce_fabs(tps1.v - tps2_actual);
        if (delta > max_diff) {
            return ce_res_err(CE_SR_INCONSISTENT);
        }
        return ce_res_val((tps1.v + tps2_actual) / 2.0f);
    }
    /* Case 2: both sensors show high position, return "full scale" sensor's position */
    if (tps1.v > avg_threshold && tps2_actual > (avg_threshold - 3.0f)) {
        return tps1;
    }
    /* "Any other condition indicates an mismatch, and therefore an error" */
    return ce_res_err(CE_SR_INCONSISTENT);
}

/* ------------------------------------------------------------------- init_tps */

p_s32 ce_volts_to_adc10(float volts)
{
    return ce_f2i(volts * CE_TPS_TS_CONVERSION);
}

void ce_linunit_init(ce_linunit *u, float divide_input)
{
    ce_linf_init(&u->f, divide_input);
    u->present = P_FALSE;
    u->cal_ok = P_FALSE;
}

p_bool ce_linunit_setup(ce_linunit *u, const ce_tpscfg *cfg, int *err)
{
    float closed, open, split;

    u->present = P_FALSE;
    u->cal_ok = P_FALSE;
    *err = CE_TPSERR_NONE;
    /* "Only configure if we have a channel" */
    if (!cfg->has_channel) {
        return P_FALSE;
    }
    /* "Subscribe and register even with an unusable calibration: the raw voltage is what
     * the user needs to see in order to repair that calibration" */
    u->present = P_TRUE;

    closed = cfg->closed / u->f.divide;
    open = cfg->open / u->f.divide;
    split = ce_fabs(open - closed);
    /* "If the voltage for closed vs. open is very near, something is wrong with your
     * calibration" */
    if (split < CE_FUNC_PAIR_SPLIT) {
        *err = CE_TPSERR_SPLIT;
        return P_FALSE;
    }
    ce_linf_configure(&u->f, cfg->closed, 0.0f, cfg->open, CE_POSITION_FULLY_OPEN,
                      cfg->min, cfg->max);
    u->cal_ok = P_TRUE;
    return P_TRUE;
}

ce_res ce_linunit_get(const ce_linunit *u, ce_res volts)
{
    if (!u->present) {
        return ce_res_err(CE_SR_UNKNOWN);      /* not registered */
    }
    if (!u->cal_ok) {
        return ce_res_err(CE_SR_CONFIGURATION);
    }
    if (!volts.ok) {
        return ce_res_err(volts.code == CE_SR_OK ? CE_SR_TIMEOUT : volts.code);
    }
    return ce_linf_convert(&u->f, volts.v);
}

void ce_tpspair_init(ce_tpspair *p, float divide_input)
{
    ce_linunit_init(&p->pri, divide_input);
    ce_linunit_init(&p->sec, divide_input);
    p->configured = P_FALSE;
    p->has_second = P_FALSE;
    p->is_ford = P_FALSE;
    p->max_diff = 0.0f;
    p->secondary_max = 0.0f;
}

float ce_tpspair_setup(ce_tpspair *p, p_bool is_ford, float secondary_max,
                       const ce_tpscfg *primary, const ce_tpscfg *secondary,
                       p_bool allow_identical, float etb_split, int *err)
{
    int e2 = CE_TPSERR_NONE;
    p_bool has_first;

    p->configured = P_FALSE;
    p->has_second = P_FALSE;
    p->is_ford = is_ford;
    p->secondary_max = secondary_max;
    *err = CE_TPSERR_NONE;

    has_first = ce_linunit_setup(&p->pri, primary, err);
    if (!has_first) {
        /* "no input if we have no first channel" */
        return etb_split;
    }
    if (!allow_identical) {
        /* "Check that the primary and secondary aren't too close together - if so, the
         * user may have done an unsafe thing where they wired a single sensor to both
         * inputs. Don't do that!" */
        p_bool both = primary->has_channel && secondary->has_channel;
        p_bool close_closed = ce_fabs(primary->closed - secondary->closed) < 0.2f;
        p_bool close_open = ce_fabs(primary->open - secondary->open) < 0.2f;
        if (both && close_closed && close_open) {
            *err = CE_TPSERR_IDENTICAL;
            return etb_split;
        }
    }
    p->has_second = ce_linunit_setup(&p->sec, secondary, &e2);
    if (e2 != CE_TPSERR_NONE) {
        *err = e2;
    }
    if (etb_split <= 0.0f || etb_split > (float)CE_MAX_TPS_PPS_DISCREPANCY) {
        etb_split = (float)CE_MAX_TPS_PPS_DISCREPANCY;
    }
    p->max_diff = etb_split;
    p->configured = P_TRUE;
    return etb_split;
}

ce_res ce_tpspair_get(const ce_tpspair *p, ce_res volts_pri, ce_res volts_sec,
                      p_bool *redundant)
{
    ce_res a, b;

    *redundant = P_FALSE;
    if (!p->configured) {
        return ce_res_err(CE_SR_UNKNOWN);
    }
    a = ce_linunit_get(&p->pri, volts_pri);
    b = ce_linunit_get(&p->sec, volts_sec);
    if (p->is_ford) {
        *redundant = P_TRUE;
        return ce_red_ford_get(a, b, p->max_diff, p->secondary_max);
    }
    *redundant = p->has_second;
    return ce_red_get(a, b, p->max_diff, p->has_second ? P_FALSE : P_TRUE);
}

/* ------------------------------------------------------------------ smoothing */

void ce_expavg_reset(ce_expavg *a)
{
    a->current = 0.0f;
    a->alpha = 0.5f;
}

void ce_expavg_set_alpha(ce_expavg *a, float alpha)
{
    a->alpha = alpha;
}

float ce_expavg_average(ce_expavg *a, float v)
{
    a->current = a->alpha * v + (1.0f - a->alpha) * a->current;
    return a->current;
}

float ce_expavg_init_or_average(ce_expavg *a, float v)
{
    /* rusEFI: current == 0 (exactly); written without == for -Wfloat-equal */
    if (!(a->current < 0.0f) && !(a->current > 0.0f)) {
        a->current = v;
        return a->current;
    }
    return ce_expavg_average(a, v);
}

void ce_smartavg_reset(ce_smartavg *s)
{
    ce_expavg_reset(&s->avg);
    s->has_prev = P_FALSE;
}

float ce_smartavg_update(ce_smartavg *s, float value, float alpha, float reset_threshold,
                         float reset_time_ms, p_u32 now_us)
{
    p_bool transient, pass_through;

    transient = (s->has_prev && reset_threshold > 0.0f && reset_time_ms > 0.0f
                 && ce_fabs(value - s->last_raw) >= reset_threshold
                 && (float)(now_us - s->last_us) < reset_time_ms * 1000.0f)
                    ? P_TRUE : P_FALSE;
    /* "Zero is a valid closed-throttle sample, so do not use initOrAverage's zero
     * sentinel. Invalid live calibration should pass through until startup/burn repairs
     * it." */
    pass_through = (!ce_fisfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) ? P_TRUE : P_FALSE;
    ce_expavg_set_alpha(&s->avg, (!s->has_prev || transient || pass_through) ? 1.0f : alpha);
    s->last_raw = value;
    s->last_us = now_us;
    s->has_prev = P_TRUE;
    return ce_expavg_average(&s->avg, value);
}

ce_res ce_tps_filter(ce_smartavg *s, ce_res raw, float alpha, float reset_threshold,
                     float reset_time_ms, p_u32 now_us)
{
    if (!raw.ok) {
        ce_smartavg_reset(s);
        return raw;
    }
    if (!ce_fisfinite(raw.v)) {
        ce_smartavg_reset(s);
        return ce_res_err(CE_SR_UNKNOWN);
    }
    return ce_res_val(ce_smartavg_update(s, raw.v, alpha, reset_threshold, reset_time_ms,
                                         now_us));
}

ce_res ce_pps_filter(ce_expavg *a, ce_res raw, float alpha)
{
    if (!raw.ok) {
        return raw;
    }
    ce_expavg_set_alpha(a, alpha);
    return ce_res_val(ce_expavg_init_or_average(a, raw.v));
}

ce_res ce_driver_intent(p_bool pedal_channel_valid, ce_res pedal, ce_res tps1)
{
    return pedal_channel_valid ? pedal : tps1;
}
