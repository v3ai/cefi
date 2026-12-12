/* ce_prot.c - shared helpers of the protection / launch / trim libraries (universal C).
 * Translated from rusEFI firmware/controllers/hysteresis.{h,cpp},
 * max_limit_with_hysteresis.h, libfirmware/util/{include/rusefi/timer.h,src/timer.cpp,
 * include/rusefi/interpolation.h}, firmware/util/tinymt32.{h,c} and
 * firmware/controllers/algo/launch_control.cpp (SoftSparkLimiter) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * Deviations:
 *  - Timer: rusEFI uses 64-bit ticks and saturates the delta at 2^32 ticks; here time is
 *    32-bit microseconds that wrap after 71.6 minutes. To get the same saturation the
 *    update functions call ce_tmr_poll on each timer (at least every 35 minutes): once
 *    half the range has elapsed since the last reset the timer latches "saturated" and
 *    reads the maximum elapsed time until it is reset again.
 *  - Tables are float arrays with the size passed in (rusEFI: templates on the array).
 *  - TinyMT32: ce_tinymt.c is the one copy (the generator is seeded with zero parameters, ce_tinymt_init_rusefi, as rusEFI's file-scope one);
 *  - SoftSparkLimiter: each limiter owns its generator (rusEFI shares one static one),
 *    so the draw sequences differ from rusEFI's interleaved one; statistics are equal. */
#include "ce_prot.h"
#include "ce_fmath.h"

p_bool ce_pr_is0(float x)
{
    return (x < 0.0f || x > 0.0f || ce_fisnan(x)) ? 0 : 1;
}

float ce_pr_clampf(float lo, float v, float hi)
{
    if (v < lo) {
        v = lo;
    }
    if (v > hi) {
        v = hi;
    }
    return v;
}

/* ---- Hysteresis */
void ce_pr_hyst_reset(ce_hyst *h)
{
    h->state = 0;
}

p_bool ce_pr_hyst_b(ce_hyst *h, p_bool rising, p_bool falling)
{
    if (rising) {
        h->state = 1;
    } else if (falling) {
        h->state = 0;
    }
    return h->state;
}

p_bool ce_pr_hyst_f(ce_hyst *h, float value, float rising, float falling,
                    p_bool rising_unstrict, p_bool falling_unstrict)
{
    p_bool r, f;
    if (ce_fisnan(value) || ce_fisnan(rising) || ce_fisnan(falling)) {
        /* std::isless / islessequal are false with a NaN operand */
        r = 0;
        f = 0;
    } else {
        r = rising_unstrict ? (rising <= value) : (rising < value);
        f = falling_unstrict ? (value <= falling) : (value < falling);
    }
    return ce_pr_hyst_b(h, r, f);
}

p_bool ce_pr_maxlim(ce_hyst *h, float value, float max_limit, float hysteresis,
                    p_bool unstrict)
{
    /* rusEFI: MaxLimitWithHysteresis<RisingChecker, FallingChecker = StrictChecker>; the
       nitrous rpm limit is MaxLimitWithHysteresis<UnstrictChecker>: only the rising
       comparison is unstrict */
    return ce_pr_hyst_f(h, value, max_limit, max_limit - hysteresis, unstrict, 0);
}

/* ---- Timer */
void ce_tmr_init(ce_tmr *t)
{
    t->last = 0;
    t->set = 0;
    t->sat = 0;
}

void ce_tmr_poll(ce_tmr *t, p_u32 now_us)
{
    if (t->set && (p_u32)(now_us - t->last) >= 0x80000000u) {
        t->sat = 1;
    }
}

void ce_tmr_reset(ce_tmr *t, p_u32 now_us)
{
    t->last = now_us;
    t->set = 1;
    t->sat = 0;
}

p_bool ce_tmr_is_init(const ce_tmr *t)
{
    return !t->set;
}

p_u32 ce_tmr_elapsed_us(const ce_tmr *t, p_u32 now_us)
{
    if (!t->set || t->sat) {
        return 0xFFFFFFFFu;
    }
    return (p_u32)(now_us - t->last);
}

float ce_tmr_elapsed_s(const ce_tmr *t, p_u32 now_us)
{
    return (1.0f / 1000000.0f) * (float)ce_tmr_elapsed_us(t, now_us);
}

p_bool ce_tmr_has_us(const ce_tmr *t, p_u32 now_us, float us)
{
    if (us <= 0.0f) {
        return 1;           /* like the past has already passed */
    }
    if (!t->set) {
        return 1;
    }
    if (us >= 4294967295.0f) {
        return 0;
    }
    return ce_tmr_elapsed_us(t, now_us) > ce_f2u(us);
}

p_bool ce_tmr_has_ms(const ce_tmr *t, p_u32 now_us, float ms)
{
    return ce_tmr_has_us(t, now_us, ms * 1000.0f);
}

p_bool ce_tmr_has_s(const ce_tmr *t, p_u32 now_us, float s)
{
    return ce_tmr_has_ms(t, now_us, s * 1000.0f);
}

/* ---- default axes. Deviation: roundf is ce_f2i_round (the axes are far inside the int
   range); the interpolation is rusEFI's interpolate(): a * x + b. */
float ce_pr_efi_round(float value, float precision)
{
    float r;
    if (ce_pr_is0(precision)) {
        return value;                   /* rusEFI asserts; no division by zero here */
    }
    r = (float)ce_f2i_round(value / precision) * precision;
    return ce_pr_is0(r) ? 0.0f : r;     /* fixNegativeZero */
}

void ce_pr_linear_curve(float *a, int n, float from, float to, float precision)
{
    int i;
    float k;
    if (n < 2) {                        /* rusEFI: size >= 2; here only "from" is written */
        if (n == 1) {
            a[0] = ce_pr_efi_round(from, precision);
        }
        return;
    }
    k = (to - from) / (float)(n - 1);
    for (i = 0; i < n; i++) {
        a[i] = ce_pr_efi_round(k * (float)i + from, precision);
    }
}

void ce_pr_rpm_bin(float *a, int n)
{
    /* setRpmBin(array, n, 800, DEFAULT_RPM_AXIS_HIGH_VALUE = 7000); rusEFI casts the
       values to the element type, they are whole numbers here */
    float idle = 800.0f, top = 7000.0f;
    int i;
    float step = ce_pr_efi_round((top - idle) / (float)(n - 2), 50.0f) - 150.0f;
    a[0] = idle - 150.0f;
    for (i = 1; i < n - 1; i++) {
        a[i] = (float)ce_f2i(idle + step * (float)(i - 1));
    }
    a[n - 1] = top;
}

/* ---- interpolation */
ce_bin ce_pr_bin(float value, const float *bins, int n)
{
    ce_bin r;
    int idx;
    r.idx = 0;
    r.frac = 0.0f;
    if (ce_fisnan(value) || value <= bins[0]) {
        return r;
    }
    if (value >= bins[n - 1]) {
        r.idx = n - 2;
        r.frac = 1.0f;
        return r;
    }
    for (idx = 0; idx < n - 1; idx++) {
        if (bins[idx + 1] > value) {
            break;
        }
    }
    r.idx = idx;
    r.frac = (value - bins[idx]) / (bins[idx + 1] - bins[idx]);
    return r;
}

ce_bin ce_pr_closest_bin(float value, const float *bins, int n)
{
    ce_bin r;
    int last = n - 1;
    int idx = 0;
    float step;
    if (ce_fisnan(value)) {
        r.idx = 0;
        r.frac = -1.0f;
        return r;
    }
    if (value <= bins[0]) {
        step = bins[1] - bins[0];
        idx = 0;
    } else if (value >= bins[last]) {
        step = bins[last] - bins[last - 1];
        idx = last;
    } else {
        for (idx = 0; idx < last - 1; idx++) {
            if (bins[idx] + bins[idx + 1] >= 2.0f * value) {
                break;
            }
        }
        step = bins[idx + 1] - bins[idx];
    }
    r.idx = idx;
    if (step <= 0.0f) {
        r.frac = 1.0f;
        return r;
    }
    r.frac = (value - bins[idx]) / step;
    return r;
}

static float linterp(float low, float high, float frac)
{
    return high * frac + low * (1.0f - frac);
}

float ce_pr_interp3d(const float *table, const float *row_bins, int nrows, float y,
                     const float *col_bins, int ncols, float x)
{
    ce_bin row = ce_pr_bin(y, row_bins, nrows);
    ce_bin col = ce_pr_bin(x, col_bins, ncols);
    float lower_left  = table[row.idx * ncols + col.idx];
    float upper_left  = table[(row.idx + 1) * ncols + col.idx];
    float lower_right = table[row.idx * ncols + col.idx + 1];
    float upper_right = table[(row.idx + 1) * ncols + col.idx + 1];
    float left  = linterp(lower_left, upper_left, row.frac);
    float right = linterp(lower_right, upper_right, row.frac);
    return linterp(left, right, col.frac);
}

/* ---- SoftSparkLimiter */
void ce_spark_lim_init(ce_spark_lim *s, p_bool allow_hard_cut)
{
    s->allow_hard_cut = allow_hard_cut;
    s->was_just_skipped = 0;
    s->target_skip_ratio = 0.0f;
    ce_tinymt_init_rusefi(&s->rng, 1345135u);
}

void ce_spark_lim_update(ce_spark_lim *s, p_bool use_hard_skip_in_traction,
                         float lua_skip, float traction_skip_pct, float launch_or_shift_ratio)
{
    s->target_skip_ratio = lua_skip;
    if (use_hard_skip_in_traction) {
        if (s->allow_hard_cut) {
            s->target_skip_ratio += traction_skip_pct / 100.0f;
        }
    } else if (!s->allow_hard_cut) {
        s->target_skip_ratio += traction_skip_pct / 100.0f;
    }
    if (s->allow_hard_cut) {
        /* the launch / shift controller ratio only applies to the hard limiter */
        s->target_skip_ratio += launch_or_shift_ratio;
    }
}

p_bool ce_spark_lim_skip(ce_spark_lim *s)
{
    float random;
    if (ce_pr_is0(s->target_skip_ratio) || (!s->allow_hard_cut && s->was_just_skipped)) {
        s->was_just_skipped = 0;
        return 0;
    }
    random = ce_tinymt_float(&s->rng);
    s->was_just_skipped = random < (s->allow_hard_cut ? 1.0f : 2.0f) * s->target_skip_ratio;
    return s->was_just_skipped;
}
