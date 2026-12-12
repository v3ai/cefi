/* ce_accel.c - fuel transients and cranking (universal C).
 * Translated from rusEFI firmware/controllers/algo/accel_enrichment.{h,cpp},
 * algo/tps_accel_state.txt, algo/flex_transient.h, algo/airmass/speed_density_airmass.cpp
 * (getMap, getPredictiveMap), algo/fuel_math.cpp (getCrankingFuel3, the accel switch of
 * getInjectionMass) and algo/defaults/default_{fuel,cranking,base_engine}.cpp at 4185dc5
 * (rusefi/rusefi), (C) rusEFI contributors, GPL v3.
 * Deviations:
 *  - No engine singleton, sensor registry or Timer class: the inputs are ce_accel_in /
 *    arguments, the timers are ce_tmr (microsecond p_u32 clock, see ce_prot.h; they are
 *    polled by the calls that read them, which run at least every 50 ms).
 *  - The tune is read in place through the pointers of ce_accel_cfg / ce_crank_cfg in
 *    rusEFI's storage types; scaled_channel<uint8_t> values are converted exactly as
 *    rusEFI does (raw * (1/mul) or raw * (div/1), and a bin search in raw units for the
 *    <1,50> axes).
 *  - cyclic_buffer: the element count saturates instead of wrapping (a 32-bit count
 *    would wrap after 2.5 years at 20 Hz), and a length below 1 is made 1 (rusEFI would
 *    loop forever in get(); it never asks for it: onConfigurationChange returns first).
 *  - std::max is written out with the same NaN behaviour ((a < b) ? b : a).
 *  - rusEFI's warnings (zero multiplier / zero cranking fuel) become flags of ce_crank_out;
 *    the efiAsserts are dropped (a NaN stays a NaN).
 *  - The accel switch of getInjectionMass is ce_accel_extra_mass; the invalid mode
 *    (criticalError) is reported through *bad_mode.
 *  - Out-of-range tune values (a zero blend duration, zero bins): every division is
 *    guarded, see the comments. */
#include "ce_accel.h"
#include "ce_fmath.h"

#define AE_SLOW_S ((float)CE_AE_SLOW_PERIOD_MS / 1000.0f)
/* priv::getBin(value, scaled_channel<uint8_t, 1, 50> bins): value * (float(1) / 50) */
#define CE_AE_BIN_SCALE (1.0f / 50.0f)

/* std::max(a, b): (a < b) ? b : a */
static float smax(float a, float b)
{
    return (a < b) ? b : a;
}

/* ---------------------------------------------------------------- defaults */
/* tpsTpsTable of default_fuel.cpp (setMazdaMiataNbTpsTps): [to rows][from columns] */
static const float k_tps_tps[CE_AE_TPS_TABLE * CE_AE_TPS_TABLE] = {
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    17.0f, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    23.0f, 17.0f, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    28.0f, 23.0f, 17.0f, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    32.0f, 28.0f, 23.0f, 17.0f, 10.0f, 0.0f, 0.0f, 0.0f,
    35.0f, 32.0f, 28.0f, 23.0f, 17.0f, 10.0f, 0.0f, 0.0f,
    37.0f, 35.0f, 32.0f, 28.0f, 23.0f, 17.0f, 10.0f, 0.0f
};
/* setLinearCurve(bins, 0, 100, 10) over 8 points */
static const float k_tps_bins[CE_AE_TPS_TABLE] = {
    0.0f, 10.0f, 30.0f, 40.0f, 60.0f, 70.0f, 90.0f, 100.0f
};
/* setRpmTableBin: 650, 800.. -> raw /50 (scaled_channel<uint8_t, 1, 50>) */
static const p_u8 k_corr_bins[CE_AE_CORR_N] = { 13, 16, 75, 140 };
static const p_u8 k_corr_values[CE_AE_CORR_N] = { 50, 50, 50, 50 };       /* 1.0 */
static const p_u8 k_flex_ae[CE_FLEX_ETH_N * CE_FLEX_CLT_N] = {
    50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50,
    50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50,
    50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50,
    50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50
};
/* setLinearCurve(flexTransientCltBins, -40, 100, 1), (ethanol, 0, 100, 1) over 8 points */
static const p_s16 k_flex_clt[CE_FLEX_CLT_N] = { -40, -20, 0, 20, 40, 60, 80, 100 };
static const p_u8 k_flex_eth[CE_FLEX_ETH_N] = { 0, 14, 29, 43, 57, 71, 86, 100 };

void ce_accel_cfg_defaults(ce_accel_cfg *c)
{
    c->mode = CE_AE_MODE_MS_ADDER;
    c->lookback = 0;                    /* not set by the defaults: additive enrichment off */
    c->threshold = 40.0f;               /* default_fuel.cpp */
    c->decel_threshold = 0.0f;
    c->decel_mult = 0.0f;
    c->fraction_period = 0;
    c->fraction_divisor = 1.0f;         /* default_base_engine.cpp */
    c->cranking_rpm = 550.0f;           /* default_cranking.cpp */
    c->flex.enabled = 0;
    c->flex.clt_bins = k_flex_clt;
    c->flex.eth_bins = k_flex_eth;
    c->tps_table = k_tps_tps;
    c->tps_from_bins = k_tps_bins;
    c->tps_to_bins = k_tps_bins;
    c->corr_bins = k_corr_bins;
    c->corr_values = k_corr_values;
    c->blend_bins = k_corr_bins;
    c->blend_values = k_corr_values;    /* setLinearCurve(..., 1, 1): 1 s */
    c->flex_ae_mult = k_flex_ae;
}

/* ---------------------------------------------------------------- table helpers */
/* interpolate2d over a uint8 scaled curve: the bins are searched in raw units, the value
   scaled by (mul/div) like priv::getBin(scaled_channel); the values are raw * 0.02 */
static float interp_u8(float value, const p_u8 *bins, float bin_scale, const p_u8 *vals,
                       float val_scale)
{
    float b[CE_AE_CORR_N], low, high;
    ce_bin r;
    int i;
    for (i = 0; i < CE_AE_CORR_N; i++) {
        b[i] = (float)bins[i];
    }
    r = ce_pr_bin(value * bin_scale, b, CE_AE_CORR_N);
    low = (float)vals[r.idx] * val_scale;
    high = (float)vals[r.idx + 1] * val_scale;
    /* priv::linterp */
    return high * r.frac + low * (1.0f - r.frac);
}

/* ---------------------------------------------------------------- flex transient */
float ce_flex_transient_mult(const ce_flex_cfg *f, const p_u8 *table, p_bool flex_sensor,
                             p_bool clt_ok, float clt, p_bool eth_ok, float ethanol)
{
    float cb[CE_FLEX_CLT_N], eb[CE_FLEX_ETH_N];
    float ll, ul, lr, ur, left, right, mult;
    ce_bin row, col;
    int i;

    if (!f->enabled || !flex_sensor) {
        return 1.0f;
    }
    /* default to normal operating temperature in case of CLT sensor failure, 50 % E when
       the flex sensor failed (matches cranking) */
    if (!clt_ok) {
        clt = 90.0f;
    }
    if (!eth_ok) {
        ethanol = 50.0f;
    }
    for (i = 0; i < CE_FLEX_CLT_N; i++) {
        cb[i] = (float)f->clt_bins[i];
    }
    for (i = 0; i < CE_FLEX_ETH_N; i++) {
        eb[i] = (float)f->eth_bins[i];
    }
    /* interpolate3d(table, rowBins = ethanol, y, colBins = clt, x) */
    row = ce_pr_bin(ethanol, eb, CE_FLEX_ETH_N);
    col = ce_pr_bin(clt, cb, CE_FLEX_CLT_N);
    ll = (float)table[row.idx * CE_FLEX_CLT_N + col.idx] * CE_AE_SCALE_MULT;
    ul = (float)table[(row.idx + 1) * CE_FLEX_CLT_N + col.idx] * CE_AE_SCALE_MULT;
    lr = (float)table[row.idx * CE_FLEX_CLT_N + col.idx + 1] * CE_AE_SCALE_MULT;
    ur = (float)table[(row.idx + 1) * CE_FLEX_CLT_N + col.idx + 1] * CE_AE_SCALE_MULT;
    left = ul * row.frac + ll * (1.0f - row.frac);
    right = ur * row.frac + lr * (1.0f - row.frac);
    mult = right * col.frac + left * (1.0f - col.frac);
    /* an un-initialized (all-zero) table means "no compensation" */
    return mult > 0.01f ? mult : 1.0f;
}

/* ---------------------------------------------------------------- history buffer */
static float hist_get(const ce_accel *a, int index)
{
    while (index < 0) {
        index += a->hist_size;
    }
    while (index >= a->hist_size) {
        index -= a->hist_size;
    }
    return a->hist[index];
}

static void hist_clear(ce_accel *a)
{
    int i;
    for (i = 0; i < CE_AE_HIST_MAX; i++) {
        a->hist[i] = 0.0f;
    }
    a->hist_count = 0;
    a->hist_idx = 0;
}

static void hist_add(ce_accel *a, float v)
{
    int idx = a->hist_idx;
    a->hist[idx] = v;
    idx++;
    if (idx == a->hist_size) {
        idx = 0;
    }
    a->hist_idx = idx;
    if (a->hist_count != 0xFFFFFFFFu) {
        a->hist_count++;
    }
}

void ce_accel_set_length(ce_accel *a, int n)
{
    hist_clear(a);
    if (n < 1) {
        n = 1;
    }
    a->hist_size = n < CE_AE_HIST_MAX ? n : CE_AE_HIST_MAX;
}

/* ---------------------------------------------------------------- state */
void ce_accel_reset_fraction(ce_accel *a)
{
    a->accumulated_value = 0.0f;
    a->max_extra_per_cycle = 0.0f;
    a->max_extra_per_period = 0.0f;
    a->max_injected_per_period = 0.0f;
    a->cycle_cnt = 0;
}

void ce_accel_reset_lua(ce_accel *a)
{
    a->lua_enrichment = 0.0f;
    a->lua_accel_fuel = 0.0f;
}

void ce_accel_reset(ce_accel *a)
{
    hist_clear(a);
    a->tps_from = 0.0f;
    a->tps_to = 0.0f;
    a->delta_tps = 0.0f;
    a->is_above_accel_threshold = 0;
    a->is_below_decel_threshold = 0;
    a->event_just_occurred = 0;
    a->extra_fuel = 0.0f;
    ce_accel_reset_fraction(a);
    ce_accel_reset_lua(a);
}

void ce_accel_init(ce_accel *a)
{
    a->value_from_table = 0.0f;
    a->is_time_to_reset_accumulator = 0;
    a->is_fractional_enrichment = 0;
    a->below_epsilon = 0;
    a->too_short = 0;
    a->fractional_inj_fuel = 0.0f;
    a->flex_ae_multiplier = 1.0f;
    a->update_count = 0;
    ce_tmr_init(&a->lua_timer);
    ce_tmr_init(&a->time_since_accel);
    a->hist_size = CE_AE_HIST_MAX;
    ce_accel_reset(a);
    ce_accel_set_length(a, 4);
}

int ce_accel_configure(ce_accel *a, const ce_accel_cfg *c)
{
    int length;

    /* a transient request belongs to the tune under which it was computed */
    ce_accel_reset_lua(a);
    if (c->mode == CE_AE_MODE_LUA) {
        /* the script owns event detection; don't depend on legacy lookback settings */
        return 0;
    }
    if (c->mode == CE_AE_MODE_PREDICTIVE_MAP) {
        /* size the lookback buffer to cover the longest possible blend duration */
        float maxb = 0.0f, q, v;
        int i;
        for (i = 0; i < CE_AE_CORR_N; i++) {
            v = (float)c->blend_values[i] * CE_AE_SCALE_MULT;
            maxb = smax(maxb, v);
        }
        q = maxb / AE_SLOW_S;
        length = ce_f2i(q);                 /* ceilf */
        if ((float)length < q) {
            length++;
        }
        if (length < 2) {
            length = 2;
        }
    } else {
        length = ce_f2i(((float)c->lookback * CE_AE_SCALE_LOOKBACK) / AE_SLOW_S);
        if (length < 1) {
            return 1;
        }
    }
    ce_accel_set_length(a, length);
    return 0;
}

int ce_accel_max_delta_index(ce_accel *a)
{
    int len = a->hist_size;
    int ci, result, i;
    float maxv, v;

    if ((p_u32)len > a->hist_count) {
        len = (int)a->hist_count;
    }
    a->too_short = len < 2;
    if (a->too_short) {
        return 0;
    }
    ci = a->hist_idx - 1;
    maxv = hist_get(a, ci) - hist_get(a, ci - 1);
    result = ci;
    for (i = 1; i < len - 1; i++) {
        v = hist_get(a, ci - i) - hist_get(a, ci - i - 1);
        if (v > maxv) {
            maxv = v;
            result = ci - i;
        }
    }
    return result;
}

float ce_accel_max_delta(ce_accel *a)
{
    int index = ce_accel_max_delta_index(a);
    return hist_get(a, index) - hist_get(a, index - 1);
}

void ce_accel_on_new_value(ce_accel *a, const ce_accel_cfg *c, float tps)
{
    int mi;

    /* keep the timers inside the poll interval of ce_tmr (this runs every 50 ms); the
       callers pass the time of the same tick in ce_accel_tps_enrichment, polled there too */
    hist_add(a, tps);
    if (a->hist_count < 2u) {
        a->tps_from = tps;
        a->tps_to = tps;
        a->delta_tps = 0.0f;
        a->is_above_accel_threshold = 0;
        a->is_below_decel_threshold = 0;
        return;
    }
    mi = ce_accel_max_delta_index(a);
    a->tps_from = hist_get(a, mi - 1);
    a->tps_to = hist_get(a, mi);
    a->delta_tps = a->tps_to - a->tps_from;

    a->is_above_accel_threshold = a->delta_tps > c->threshold;
    /* an event just happened: latch the flag so it can be read once */
    if (a->is_above_accel_threshold) {
        a->event_just_occurred = 1;
    }
    a->is_below_decel_threshold = a->delta_tps < -c->decel_threshold;
}

p_bool ce_accel_event_triggered(ce_accel *a)
{
    p_bool r = a->event_just_occurred;
    a->event_just_occurred = 0;
    return r;
}

float ce_accel_time_since(const ce_accel *a, p_u32 now_us)
{
    return ce_tmr_elapsed_s(&a->time_since_accel, now_us);
}

p_bool ce_accel_is_accelerating(const ce_accel *a)
{
    return a->is_above_accel_threshold;
}

p_bool ce_accel_is_active(const ce_accel *a, float tps_enrich)
{
    /* status_loop.cpp / engine_state_machine.cpp: isAboveAccelThreshold || tpsAccelEnrich > 0 */
    return (a->is_above_accel_threshold || tps_enrich > 0.0f) ? 1 : 0;
}

/* ---------------------------------------------------------------- getTpsEnrichment */
float ce_accel_tps_enrichment(ce_accel *a, const ce_accel_cfg *c, const ce_accel_in *in)
{
    float rpm, mult, flex_mult;

    ce_tmr_poll(&a->time_since_accel, in->now_us);
    ce_tmr_poll(&a->lua_timer, in->now_us);

    /* Lua and predictive MAP replace the legacy TPS adders */
    if (c->mode == CE_AE_MODE_PREDICTIVE_MAP || c->mode == CE_AE_MODE_LUA) {
        return 0.0f;
    }
    if (c->lookback == 0u) {
        return 0.0f;                    /* disabled */
    }
    if (in->tuning_ve) {
        return 0.0f;
    }
    rpm = in->rpm;
    if (rpm < c->cranking_rpm) {
        return 0.0f;
    }

    if (a->is_above_accel_threshold) {
        a->value_from_table = ce_pr_interp3d(c->tps_table, c->tps_to_bins, CE_AE_TPS_TABLE,
                                             a->tps_to, c->tps_from_bins, CE_AE_TPS_TABLE,
                                             a->tps_from);
        a->extra_fuel = a->value_from_table;
        ce_tmr_reset(&a->time_since_accel, in->now_us);
    } else if (a->is_below_decel_threshold) {
        a->extra_fuel = a->delta_tps * c->decel_mult;
        ce_tmr_reset(&a->time_since_accel, in->now_us);
    } else {
        a->extra_fuel = 0.0f;
    }

    /* fractional enrichment: fuel portions are accumulated and split between several
       engine cycles (a crude imitation of a carburettor's accelerator pump) */
    a->is_fractional_enrichment = (c->fraction_period > 1 || c->fraction_divisor > 1.0f) ? 1 : 0;
    if (a->is_fractional_enrichment) {
        float period_f = smax((float)(c->fraction_period > 1 ? c->fraction_period : 1), 1.0f);
        float divisor = smax(c->fraction_divisor, 1.0f);
        float max_extra;

        /* if the current portion is not "strong" enough, keep up the "pump pressure"
           with the accumulated portion; use only a fixed fraction of it */
        max_extra = smax(a->extra_fuel, a->accumulated_value);
        a->fractional_inj_fuel = max_extra / divisor;

        a->max_extra_per_cycle = smax(a->extra_fuel, a->max_extra_per_cycle);
        a->max_injected_per_period = smax(a->fractional_inj_fuel, a->max_injected_per_period);

        /* evenly split it between several engine cycles */
        a->extra_fuel = a->fractional_inj_fuel / period_f;
    } else {
        ce_accel_reset_fraction(a);
    }

    mult = interp_u8(rpm, c->corr_bins, CE_AE_BIN_SCALE, c->corr_values,
                     CE_AE_SCALE_MULT);
    if (!ce_pr_is0(mult) && (mult < 0.01f || mult > 100.0f)) {
        mult = 1.0f;
    }

    /* flex fuel transient compensation (CLT x ethanol): neutral without a flex sensor;
       predictive MAP and Lua returned earlier, so this only applies to the legacy adders */
    flex_mult = ce_flex_transient_mult(&c->flex, c->flex_ae_mult, in->flex_sensor, in->clt_ok,
                                       in->clt, in->eth_ok, in->ethanol);
    a->flex_ae_multiplier = flex_mult;
    return a->extra_fuel * mult * flex_mult;
}

void ce_accel_on_engine_cycle(ce_accel *a, const ce_accel_cfg *c)
{
    /* we update values in handleFuel() directly by calling onNewValue() */
    a->update_count++;

    /* we used some extra fuel during the current cycle, so we "charge" our
       "acceleration pump" with it */
    a->accumulated_value -= a->max_extra_per_period;
    a->max_extra_per_period = smax(a->max_extra_per_cycle, a->max_extra_per_period);
    a->max_extra_per_cycle = 0.0f;
    a->accumulated_value += a->max_extra_per_period;

    /* update the accumulated value every 'Period' engine cycles */
    a->cycle_cnt--;
    a->is_time_to_reset_accumulator = a->cycle_cnt <= 0;
    if (a->is_time_to_reset_accumulator) {
        a->max_extra_per_period = 0.0f;

        /* we've injected this portion during the cycle, so we set what's left for the
           next cycle */
        a->accumulated_value -= a->max_injected_per_period;
        a->max_injected_per_period = 0.0f;

        /* it's an infinitely convergent series, so we set a limit at some point (also
           make sure that the accumulated value is positive, for safety) */
        a->below_epsilon = a->accumulated_value < 0.001f;
        if (a->below_epsilon) {
            a->accumulated_value = 0.0f;
        }

        a->cycle_cnt = (int)c->fraction_period;
    }
}

/* ---------------------------------------------------------------- Lua */
p_bool ce_accel_set_lua(ce_accel *a, float grams, p_u32 now_us)
{
    if (!ce_fisfinite(grams) || grams < 0.0f) {
        ce_accel_reset_lua(a);
        return 0;
    }
    a->lua_enrichment = grams;
    ce_tmr_reset(&a->lua_timer, now_us);
    return 1;
}

float ce_accel_lua_enrichment(ce_accel *a, const ce_accel_cfg *c, const ce_accel_in *in)
{
    ce_tmr_poll(&a->lua_timer, in->now_us);
    a->lua_accel_fuel = 0.0f;
    if (c->mode != CE_AE_MODE_LUA || ce_tmr_has_ms(&a->lua_timer, in->now_us, 200.0f) ||
        !in->running || in->rpm < c->cranking_rpm || in->dfco_cut) {
        return 0.0f;
    }
    if (in->tuning_ve) {
        return 0.0f;
    }
    a->lua_accel_fuel = a->lua_enrichment;
    if (a->lua_accel_fuel > 0.0f) {
        /* keep closed-loop fuel from undoing the script's transient correction */
        ce_tmr_reset(&a->time_since_accel, in->now_us);
    }
    return a->lua_accel_fuel;
}

/* ---------------------------------------------------------------- the accel switch */
float ce_accel_extra_mass(int mode, float injection_fuel_mass, float duration_mult,
                          float tps_enrich, float lua_enrich,
                          ce_ae_ms_fn ms_to_mass, void *ctx, p_bool *bad_mode)
{
    float per_injection = duration_mult * tps_enrich;

    *bad_mode = 0;
    switch (mode) {
    case CE_AE_MODE_PERCENT_ADDER:
        /* the value is a fraction of the injection mass */
        return injection_fuel_mass * per_injection;
    case CE_AE_MODE_MS_ADDER:
        /* for legacy reasons the TPS accel table is in milliseconds: convert BACK to mass */
        return ms_to_mass(ctx, per_injection);
    case CE_AE_MODE_PREDICTIVE_MAP:
        /* nothing here: the correction is already in the MAP the air mass came from */
        return 0.0f;
    case CE_AE_MODE_LUA:
        /* extra cycle mass to mass per injection */
        return duration_mult * lua_enrich;
    default:
        *bad_mode = 1;
        return 0.0f;
    }
}

/* ---------------------------------------------------------------- predictive MAP */
void ce_pmap_init(ce_pmap *p)
{
    p->active = 0;
    p->awaiting_release = 0;
    p->initial_predicted_map = 0.0f;
    p->tps_peak = 0.0f;
    ce_tmr_init(&p->prediction_timer);
    ce_tmr_init(&p->session_timer);
    p->event_over = 0;
    p->timer_reset_cnt = 0;
    p->is_active = 0;
    p->effective_map = 0.0f;
    p->fallback_map = 0.0f;
}

static float pmap_predictive(ce_pmap *p, ce_accel *ae, const ce_accel_cfg *c, p_u32 now_us,
                             float rpm, float tps, float map_sensor, float predicted,
                             p_bool post_state)
{
    float blend_duration, elapsed, effective;

    ce_tmr_poll(&p->prediction_timer, now_us);
    ce_tmr_poll(&p->session_timer, now_us);

    blend_duration = interp_u8(rpm, c->blend_bins, CE_AE_BIN_SCALE, c->blend_values,
                               CE_AE_SCALE_MULT);
    elapsed = ce_tmr_elapsed_s(&p->prediction_timer, now_us);

    /* [tag:predictive_map_lifetime] rising TPS may restart the blend, but the session
       timer limits the total substitution of the working MAP sensor */
    if (p->active && ce_tmr_elapsed_s(&p->session_timer, now_us) >= blend_duration) {
        p->active = 0;
        p->event_over = (p->event_over + 1u) & 0xFFFFu;     /* uint16_t channel */
    }

    /* the table output is always computed for diagnostics */
    if (post_state) {
        p->fallback_map = predicted;
    }

    /* clear the re-trigger lock once the throttle returns below the accel threshold,
       requiring a fresh pedal engagement before prediction can fire again */
    if (!ae->is_above_accel_threshold) {
        p->awaiting_release = 0;
    }

    effective = 0.0f;
    if (p->active) {
        /* drain any accel events that occurred during prediction so they cannot
           immediately re-trigger when the blend window ends */
        (void)ce_accel_event_triggered(ae);

        /* exit if TPS has dropped by more than the accel threshold below its peak
           (throttle released), or if the sensor has caught up with what the table
           predicts (no prediction benefit remaining) */
        if (tps < p->tps_peak - c->threshold || map_sensor >= predicted) {
            p->active = 0;
        } else {
            float blend_factor;

            /* track the rising TPS peak so the exit check stays anchored to the highest
               point reached during this event */
            p->tps_peak = smax(p->tps_peak, tps);

            /* if the table now predicts a higher MAP than our current base, adopt it and
               restart the blend so we don't under-fuel a still-opening throttle */
            if (predicted > p->initial_predicted_map) {
                p->initial_predicted_map = predicted;
                ce_tmr_reset(&p->prediction_timer, now_us);
                elapsed = 0.0f;
            }

            /* blend toward the current (rising) sensor value; blend_duration > 0 here:
               the session check above ends the event for a zero duration (elapsed >= 0) */
            blend_factor = elapsed / blend_duration;
            effective = p->initial_predicted_map +
                        (map_sensor - p->initial_predicted_map) * blend_factor;

            if (map_sensor >= effective) {
                p->active = 0;
            }
        }
    } else {
        if (!p->awaiting_release && ce_accel_event_triggered(ae)) {
            if (predicted > map_sensor) {
                p->active = 1;
                ce_tmr_reset(&ae->time_since_accel, now_us);
                ce_tmr_reset(&p->prediction_timer, now_us);
                ce_tmr_reset(&p->session_timer, now_us);
                p->initial_predicted_map = predicted;
                p->timer_reset_cnt = (p->timer_reset_cnt + 1u) & 0xFFFFu;
                effective = predicted;
                p->awaiting_release = 1;
                /* a new event's release threshold starts at its own TPS */
                p->tps_peak = tps;
            }
        }
    }
    p->is_active = p->active;

    if (!p->active) {
        effective = map_sensor;
    }
    if (post_state) {
        p->effective_map = effective;
    }
    return effective;
}

float ce_pmap_get_map(ce_pmap *p, ce_accel *a, const ce_accel_cfg *c, p_u32 now_us,
                      float rpm, float tps, p_bool map_ok, float map, float fallback,
                      p_bool post_state)
{
    if (map_ok && c->mode == CE_AE_MODE_PREDICTIVE_MAP) {
        return pmap_predictive(p, a, c, now_us, rpm, tps, map, fallback, post_state);
    }
    if (post_state) {
        /* value_or(logAndGetFallback(...)) evaluates its argument even with a MAP sensor */
        p->fallback_map = fallback;
    }
    return map_ok ? map : fallback;
}

/* ---------------------------------------------------------------- cranking fuel */
static const float k_cr_cycle_fuel[CE_CRANK_CYCLE_CLT_N * CE_CRANK_CURVE_N] = {
    27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f,
    27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f,
    27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f,
    27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f
};
static const p_s16 k_cr_cycle_clt[CE_CRANK_CYCLE_CLT_N] = { 0, 20, 40, 60 };
static const float k_cr_cycle_bins[CE_CRANK_CURVE_N] = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f };
static const float k_cr_clt_bins[CE_CRANK_CURVE_N] = { -20.0f, -10.0f, 5.0f, 20.0f, 35.0f, 50.0f, 65.0f, 90.0f };
static const float k_cr_clt_coef[CE_CRANK_CURVE_N] = { 2.8f, 2.2f, 1.8f, 1.55f, 1.3f, 1.1f, 1.0f, 1.0f };
static const p_u8 k_cr_flex_bins[CE_CRANK_FLEX_N] = { 0, 35, 65, 100 };
/* the coolant curve x 50 (efiRound'ed raw), the same row for every ethanol bin */
static const p_u8 k_cr_flex_table[CE_CRANK_FLEX_N * CE_CRANK_CURVE_N] = {
    140, 110, 90, 78, 65, 55, 50, 50,
    140, 110, 90, 78, 65, 55, 50, 50,
    140, 110, 90, 78, 65, 55, 50, 50,
    140, 110, 90, 78, 65, 55, 50, 50
};
/* setLinearCurve(crankingTpsBins, 0, 100, 1) over 8 points, crankingTpsCoef 1 */
static const float k_cr_tps_bins[CE_CRANK_CURVE_N] = { 0.0f, 14.0f, 29.0f, 43.0f, 57.0f, 71.0f, 86.0f, 100.0f };
static const float k_cr_tps_coef[CE_CRANK_CURVE_N] = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };

void ce_crank_cfg_defaults(ce_crank_cfg *c)
{
    c->use_running_math = 0;            /* useRunningMathForCranking: not set by rusEFI (the fixed cycle table) */
    c->flex_cranking = 0;
    c->cycle_bins = k_cr_cycle_bins;
    c->cycle_clt_bins = k_cr_cycle_clt;
    c->cycle_fuel = k_cr_cycle_fuel;
    c->clt_bins = k_cr_clt_bins;
    c->clt_coef = k_cr_clt_coef;
    c->flex_bins = k_cr_flex_bins;
    c->flex_table = k_cr_flex_table;
    c->tps_bins = k_cr_tps_bins;
    c->tps_coef = k_cr_tps_coef;
}

float ce_crank_fuel3(const ce_crank_cfg *c, ce_crank_out *out, float base_fuel,
                     p_u32 rev_counter, p_bool clt_ok, float clt,
                     p_bool flex_sensor, p_bool eth_ok, float ethanol,
                     p_bool tps_ok, float tps)
{
    float base, clt_mult, fuel, v;
    float rb[CE_CRANK_CYCLE_CLT_N];
    int i;
    p_bool warned = 0;

    out->warn_zero_mult = 0;
    out->warn_zero_fuel = 0;

    if (c->use_running_math) {
        base = base_fuel;
    } else {
        /* cranking fuel changes over time: interpolate3d(crankingCycleBaseFuel,
           crankingCycleFuelCltBins, CLT (getOrZero), crankingCycleBins, cycles) */
        for (i = 0; i < CE_CRANK_CYCLE_CLT_N; i++) {
            rb[i] = (float)c->cycle_clt_bins[i];
        }
        v = clt_ok ? clt : 0.0f;
        base = ce_pr_interp3d(c->cycle_fuel, rb, CE_CRANK_CYCLE_CLT_N, v, c->cycle_bins,
                              CE_CRANK_CURVE_N, (float)rev_counter) * 0.001f; /* mg to g */
    }
    out->base_fuel_mg = base * 1000.0f;

    /* the coolant multiplier uses 20 C when the sensor failed */
    if (!clt_ok) {
        clt = 20.0f;
    }

    if (c->flex_cranking && flex_sensor) {
        /* 2D table over (coolant, ethanol %); a failed flex sensor defaults to 50 % */
        float eb[CE_CRANK_FLEX_N], ll, ul, lr, ur, left, right;
        ce_bin row, col;
        if (!eth_ok) {
            ethanol = 50.0f;
        }
        for (i = 0; i < CE_CRANK_FLEX_N; i++) {
            eb[i] = (float)c->flex_bins[i];
        }
        row = ce_pr_bin(ethanol, eb, CE_CRANK_FLEX_N);
        col = ce_pr_bin(clt, c->clt_bins, CE_CRANK_CURVE_N);
        ll = (float)c->flex_table[row.idx * CE_CRANK_CURVE_N + col.idx] * CE_AE_SCALE_MULT;
        ul = (float)c->flex_table[(row.idx + 1) * CE_CRANK_CURVE_N + col.idx] * CE_AE_SCALE_MULT;
        lr = (float)c->flex_table[row.idx * CE_CRANK_CURVE_N + col.idx + 1] * CE_AE_SCALE_MULT;
        ur = (float)c->flex_table[(row.idx + 1) * CE_CRANK_CURVE_N + col.idx + 1] * CE_AE_SCALE_MULT;
        left = ul * row.frac + ll * (1.0f - row.frac);
        right = ur * row.frac + lr * (1.0f - row.frac);
        clt_mult = right * col.frac + left * (1.0f - col.frac);
    } else {
        ce_bin b = ce_pr_bin(clt, c->clt_bins, CE_CRANK_CURVE_N);
        clt_mult = c->clt_coef[b.idx + 1] * b.frac + c->clt_coef[b.idx] * (1.0f - b.frac);
    }

    if (clt_mult <= 0.1f) {
        out->warn_zero_mult = 1;
        warned = 1;
    }
    out->clt_coef = clt_mult;

    if (tps_ok) {
        ce_bin b = ce_pr_bin(tps, c->tps_bins, CE_CRANK_CURVE_N);
        out->tps_coef = c->tps_coef[b.idx + 1] * b.frac + c->tps_coef[b.idx] * (1.0f - b.frac);
    } else {
        out->tps_coef = 1.0f;           /* failed TPS: don't correct */
    }

    fuel = base * out->clt_coef * out->tps_coef;
    out->fuel_mg = fuel * 1000.0f;

    /* don't re-warn for zero fuel when we already warned for a more specific problem */
    if (!warned && fuel <= 0.0f) {
        out->warn_zero_fuel = 1;
    }
    return fuel;
}

void ce_accel_view(ce_accel_cfg *a, ce_crank_cfg *k, const ce_cfg *c)
{
    a->mode = (p_u8)c->accelEnrichmentMode;
    a->lookback = c->tpsAccelLookback;
    a->threshold = c->tpsAccelEnrichmentThreshold;
    a->decel_threshold = c->tpsDecelEnleanmentThreshold;
    a->decel_mult = c->tpsDecelEnleanmentMultiplier;
    a->fraction_period = c->tpsAccelFractionPeriod;
    a->fraction_divisor = c->tpsAccelFractionDivisor;
    a->cranking_rpm = (float)c->crank_rpm;
    a->flex.enabled = (p_bool)CE_B(c, flexFuelTransientComp);
    a->flex.clt_bins = c->flexTransientCltBins;
    a->flex.eth_bins = c->flexTransientEthanolBins;
    a->tps_table = c->tpsTpsAccelTable;
    a->tps_from_bins = c->tpsTpsAccelFromRpmBins;
    a->tps_to_bins = c->tpsTpsAccelToRpmBins;
    a->corr_bins = c->tpsTspCorrValuesBins;
    a->corr_values = c->tpsTspCorrValues;
    a->blend_bins = c->predictiveMapBlendDurationBins;
    a->blend_values = c->predictiveMapBlendDurationValues;
    a->flex_ae_mult = c->flexAeMult;
    k->use_running_math = (p_bool)CE_B(c, useRunningMathForCranking);
    k->flex_cranking = (p_bool)CE_B(c, flexCranking);
    k->cycle_bins = c->crankingCycleBins;
    k->cycle_clt_bins = c->crankingCycleFuelCltBins;
    k->cycle_fuel = c->crankingCycleBaseFuel;
    k->clt_bins = c->crankingFuelBins;
    k->clt_coef = c->crankingFuelCoef;
    k->flex_bins = c->crankingFuelFlexBins;
    k->flex_table = c->crankingFuelFlexTable;
    k->tps_bins = c->crankingTpsBins;
    k->tps_coef = c->crankingTpsCoef;
}
