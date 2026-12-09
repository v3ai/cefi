/* ce_sens.c - sensor framework: registry, converters, filters (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3; the file list is in
 * ce_sens.h. Deviations from rusEFI are marked "cefi:". */
#include "ce_sens.h"
#include "ce_fmath.h"
#include "ce_math.h"

static const char *const sens_names[CE_ST_COUNT] = {
    "Invalid",
    "Clt",
    "Iat",
    "Rpm",
    "Map",
    "Maf",
    "AmbientTemperature",
    "OilPressure",
    "OilTemperature",
    "FuelPressureLow",
    "FuelPressureHigh",
    "FuelPressureInjector",
    "FuelTemperature",
    "Tps1",
    "Tps1Primary",
    "Tps1Secondary",
    "Tps2",
    "Tps2Primary",
    "Tps2Secondary",
    "AcceleratorPedalUnfiltered",
    "AcceleratorPedal",
    "AcceleratorPedalPrimary",
    "AcceleratorPedalSecondary",
    "DriverThrottleIntent",
    "AuxTemp1",
    "AuxTemp2",
    "Lambda1",
    "Lambda2",
    "SmoothedLambda1",
    "SmoothedLambda2",
    "WastegatePosition",
    "IdlePosition",
    "FuelEthanolPercent",
    "BatteryVoltage",
    "BarometricPressure",
    "FuelLevel",
    "VehicleSpeed",
    "WheelSlipRatio",
    "TurbochargerSpeed",
    "MapFast",
    "MapSlow",
    "InputShaftSpeed",
    "EGT1",
    "EGT2",
    "EGT3",
    "EGT4",
    "EGT5",
    "EGT6",
    "EGT7",
    "EGT8",
    "Maf2",
    "Map2",
    "MapSlow2",
    "MapFast2",
    "CompressorDischargePressure",
    "CompressorDischargeTemperature",
    "ThrottleInletPressure",
    "DetectedGear",
    "RangeInput1",
    "RangeInput2",
    "RangeInput3",
    "RangeInput4",
    "RangeInput5",
    "RangeInput6",
    "AuxAnalog1",
    "AuxAnalog2",
    "AuxAnalog3",
    "AuxAnalog4",
    "AuxAnalog5",
    "AuxAnalog6",
    "AuxAnalog7",
    "AuxAnalog8",
    "LuaGauge1",
    "LuaGauge2",
    "LuaGauge3",
    "LuaGauge4",
    "LuaGauge5",
    "LuaGauge6",
    "LuaGauge7",
    "LuaGauge8",
    "IgnKeyVoltage",
    "DashOverrideRpm",
    "DashOverrideVehicleSpeed",
    "DashOverrideClt",
    "DashOverrideBatteryVoltage",
    "AcPressure",
    "AuxLinear1",
    "AuxLinear2",
    "AuxLinear3",
    "AuxLinear4",
    "AuxSpeed1",
    "AuxSpeed2",
    "OutputShaftSpeed",
    "Tps1Unfiltered",
    "Tps2Unfiltered",
};


/* ================================================================ results */

ce_sres ce_sres_val(float v)
{
    ce_sres r;
    r.ok = 1;
    r.code = 0;
    r.v = v;
    return r;
}

ce_sres ce_sres_bad(int code)
{
    ce_sres r;
    r.ok = 0;
    r.code = (p_u8)code;
    r.v = 0.0f;
    return r;
}

float ce_sres_or(ce_sres r, float fallback)
{
    return r.ok ? r.v : fallback;
}

/* ================================================================ type names */

const char *ce_sens_type_name(int type)
{
    if (type < 0 || type >= CE_ST_COUNT)
        return "";
    return sens_names[type];
}

static int lower(int c)
{
    return (c >= 'A' && c <= 'Z') ? c - 'A' + 'a' : c;
}

int ce_sens_find_type(const char *name)
{
    int i;

    for (i = 0; i < CE_ST_COUNT; i++) {
        const char *a = sens_names[i];
        const char *b = name;
        while (*a != '\0' && *b != '\0' && lower((unsigned char)*a) == lower((unsigned char)*b)) {
            a++;
            b++;
        }
        if (*a == '\0' && *b == '\0')
            return i;
    }
    return CE_ST_Invalid;
}

/* ================================================================ filters */

/* tanf_taylor (rusEFI libfirmware rusefi_math.cpp): tan on [0, pi/2 - 0.01) */
static float tan_taylor(float x)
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

void ce_biquad_reset(ce_biquad *q)
{
    q->z1 = 0.0f;
    q->z2 = 0.0f;
}

void ce_biquad_init(ce_biquad *q)
{
    q->a0 = 1.0f;
    q->a1 = q->a2 = q->b1 = q->b2 = 0.0f;
    ce_biquad_reset(q);
}

int ce_biquad_lowpass(ce_biquad *q, float sampling_hz, float cutoff_hz)
{
    const float Q = 0.54f;           /* rusEFI's default: no overshoot */
    float K, norm;

    /* checkFrequencies */
    if (!(sampling_hz >= 2.5f * cutoff_hz && sampling_hz <= 1000.0f * cutoff_hz))
        return -1;
    K = tan_taylor(3.14159265358979323846f * cutoff_hz / sampling_hz);
    norm = 1.0f / (1.0f + K / Q + K * K);
    q->b1 = 2.0f * (K * K - 1.0f) * norm;
    q->b2 = (1.0f - K / Q + K * K) * norm;
    /* normalise the DC gain with the feedback coefficients actually stored */
    q->a0 = (1.0f + q->b1 + q->b2) / 4.0f;
    q->a1 = 2.0f * q->a0;
    q->a2 = q->a0;
    return 0;
}

float ce_biquad_filter(ce_biquad *q, float in)
{
    float result = in * q->a0 + q->z1;

    q->z1 = in * q->a1 + q->z2 - q->b1 * result;
    q->z2 = in * q->a2 - q->b2 * result;
    return result;
}

void ce_expavg_init(ce_expavg *e)
{
    e->current = 0.0f;
    e->alpha = 0.5f;
}

void ce_expavg_alpha(ce_expavg *e, float a)
{
    e->alpha = a;
}

float ce_expavg_avg(ce_expavg *e, float v)
{
    e->current = e->alpha * v + (1.0f - e->alpha) * e->current;
    return e->current;
}

float ce_expavg_init_or_avg(ce_expavg *e, float v)
{
    /* rusEFI: "current == 0" is the not-yet-initialised marker */
    if (!(e->current > 0.0f) && !(e->current < 0.0f)) {
        e->current = v;
        return v;
    }
    return ce_expavg_avg(e, v);
}

void ce_smartavg_reset(ce_smartavg *s)
{
    ce_expavg_init(&s->avg);
    s->has_prev = 0;
    s->last_raw = 0.0f;
    s->last_us = 0;
}

float ce_smartavg_update(ce_smartavg *s, float v, float alpha, float reset_thr, float reset_ms,
                         p_u32 now_us)
{
    int transient, pass;

    transient = s->has_prev && reset_thr > 0.0f && reset_ms > 0.0f
                && ce_fabs(v - s->last_raw) >= reset_thr
                && (float)ce_time_since(now_us, s->last_us) < reset_ms * 1000.0f;
    /* zero is a valid closed-throttle sample, so no initOrAverage sentinel here */
    pass = !ce_fisfinite(alpha) || alpha <= 0.0f || alpha > 1.0f;
    ce_expavg_alpha(&s->avg, (!s->has_prev || transient || pass) ? 1.0f : alpha);
    s->last_raw = v;
    s->last_us = now_us;
    s->has_prev = 1;
    return ce_expavg_avg(&s->avg, v);
}

/* ================================================================ converters */

ce_sres ce_conv_run(ce_conv *c, float in)
{
    return c->fn(c, in);
}

/* ---- LinearFunc */
static ce_sres lin_convert(ce_conv *b, float in)
{
    ce_cv_lin *c = (ce_cv_lin *)b;
    float result = c->a * in + c->b;

    /* flipped codes when a < 0, so they say whether the input voltage is high or low */
    if (result > c->max_out)
        return ce_sres_bad(c->a > 0.0f ? CE_SC_HIGH : CE_SC_LOW);
    if (result < c->min_out)
        return ce_sres_bad(c->a > 0.0f ? CE_SC_LOW : CE_SC_HIGH);
    /* cefi: a NaN result (NaN input) is an invalid reading; rusEFI returns it as valid */
    if (ce_fisnan(result))
        return ce_sres_bad(CE_SC_UNKNOWN);
    return ce_sres_val(result);
}

void ce_cv_lin_init(ce_cv_lin *c, float divide_input)
{
    c->base.fn = lin_convert;
    c->base.now_us = 0;
    c->a = 1.0f;
    c->b = 0.0f;
    c->min_out = 0.0f;
    c->max_out = 0.0f;
    c->div_in = divide_input;
}

void ce_cv_lin_cfg(ce_cv_lin *c, float in1, float out1, float in2, float out2, float min_out,
                   float max_out)
{
    c->min_out = min_out;
    c->max_out = max_out;
    in1 = in1 / c->div_in;
    in2 = in2 / c->div_in;
    if (!(in1 > in2) && !(in1 < in2)) {
        /* cefi: rusEFI divides by zero (INTERPOLATION_A); a flat line at out1 instead */
        c->a = 0.0f;
        c->b = out1;
        return;
    }
    c->a = (out1 - out2) / (in1 - in2);           /* INTERPOLATION_A */
    c->b = out1 - c->a * in1;
}

/* ---- ResistanceFunc */
static ce_sres res_convert(ce_conv *b, float raw)
{
    ce_cv_res *c = (ce_cv_res *)b;
    float resistance;

    /* very low voltage: a dead short */
    if (raw < 0.05f) {
        c->last_res = 0.0f;
        return ce_sres_bad(CE_SC_LOW);
    }
    /* above 98% of the supply: open circuit */
    if (raw > c->supply * 0.98f) {
        c->last_res = 0.0f;
        return ce_sres_bad(CE_SC_HIGH);
    }
    if (c->pulldown)
        raw = c->supply - raw;        /* fixed resistor is the pulldown: invert */
    resistance = c->pullup / (c->supply / raw - 1.0f);
    c->last_res = resistance;         /* kept for the thermistor calibration gauge */
    return ce_sres_val(resistance);
}

void ce_cv_res_init(ce_cv_res *c)
{
    c->base.fn = res_convert;
    c->base.now_us = 0;
    c->supply = 5.0f;
    c->pullup = 1000.0f;
    c->last_res = 0.0f;
    c->pulldown = 0;
}

void ce_cv_res_cfg(ce_cv_res *c, float supply_v, float pullup_ohm, int is_pulldown)
{
    c->pullup = pullup_ohm;
    c->supply = supply_v;
    c->pulldown = (p_u8)(is_pulldown ? 1 : 0);
}

/* ---- ThermistorFunc */
#define CLT_UPPER_VALIDATION_LIMIT 250.0f
#define KELV 273.15f

static ce_sres therm_convert(ce_conv *b, float ohms)
{
    ce_cv_therm *c = (ce_cv_therm *)b;
    float lnr, lnr3, recip, kelvin, celsius;

    /* the resistance was validated before; only non-negative is left to check */
    if (ohms <= 0.0f)
        return ce_sres_bad(CE_SC_LOW);
    lnr = ce_flog(ohms);
    lnr3 = lnr * lnr * lnr;
    recip = c->a + c->b * lnr + c->c * lnr3;
    if (ce_fisnan(recip))
        return ce_sres_bad(CE_SC_UNKNOWN);
    /* cefi: rusEFI divides by recip even when it is 0 (infinite kelvin: too hot) */
    if (!(recip > 0.0f))
        return ce_sres_bad(recip < 0.0f ? CE_SC_LOW : CE_SC_HIGH);
    kelvin = 1.0f / recip;
    celsius = kelvin - KELV;
    /* please do not run an engine colder than -50 C; the top limit is for oil sensors
       on air cooled engines */
    if (celsius < -50.0f)
        return ce_sres_bad(CE_SC_LOW);
    if (celsius > CLT_UPPER_VALIDATION_LIMIT)
        return ce_sres_bad(CE_SC_HIGH);
    return ce_sres_val(celsius);
}

void ce_cv_therm_init(ce_cv_therm *c)
{
    c->base.fn = therm_convert;
    c->base.now_us = 0;
    c->a = c->b = c->c = 0.0f;
}

int ce_cv_therm_cfg(ce_cv_therm *c, const ce_therm_cfg *cfg)
{
    float l1, l2, l3, y1, y2, y3, u2, u3, r10, r90;
    ce_sres t;

    if (!(cfg->res_ohm[0] > 0.0f) || !(cfg->res_ohm[1] > 0.0f) || !(cfg->res_ohm[2] > 0.0f)
        || !(cfg->temp_c[0] + KELV > 0.0f) || !(cfg->temp_c[1] + KELV > 0.0f)
        || !(cfg->temp_c[2] + KELV > 0.0f))
        return 3;
    /* https://en.wikipedia.org/wiki/Steinhart-Hart_equation */
    l1 = ce_flog(cfg->res_ohm[0]);
    l2 = ce_flog(cfg->res_ohm[1]);
    l3 = ce_flog(cfg->res_ohm[2]);
    y1 = 1.0f / (cfg->temp_c[0] + KELV);
    y2 = 1.0f / (cfg->temp_c[1] + KELV);
    y3 = 1.0f / (cfg->temp_c[2] + KELV);
    /* cefi: rusEFI would divide by zero for equal resistances or l1+l2+l3 = 0 */
    if ((!(l2 > l1) && !(l2 < l1)) || (!(l3 > l1) && !(l3 < l1)) || (!(l3 > l2) && !(l3 < l2))
        || (!(l1 + l2 + l3 > 0.0f) && !(l1 + l2 + l3 < 0.0f)))
        return 3;
    u2 = (y2 - y1) / (l2 - l1);
    u3 = (y3 - y1) / (l3 - l1);
    c->c = ((u3 - u2) / (l3 - l2)) / (l1 + l2 + l3);
    c->b = u2 - c->c * (l1 * l1 + l1 * l2 + l2 * l2);
    c->a = y1 - (c->b + l1 * l1 * c->c) * l1;

    r10 = cfg->res_ohm[0] + 0.1f * (cfg->res_ohm[1] - cfg->res_ohm[0]);
    t = therm_convert(&c->base, r10);
    /* cefi: an unconvertible point fails the test; rusEFI compares the union's garbage */
    if (!t.ok || t.v < cfg->temp_c[0])
        return 1;
    r90 = cfg->res_ohm[1] + 0.9f * (cfg->res_ohm[2] - cfg->res_ohm[1]);
    t = therm_convert(&c->base, r90);
    if (!t.ok || t.v > cfg->temp_c[2])
        return 2;
    return 0;
}

/* ---- TableFunc */
static float table_interp(const float *bins, const float *vals, int n, float x)
{
    int idx;
    float frac;

    /* rusEFI interpolate2d / priv::getBin / priv::linterp */
    if (ce_fisnan(x) || x <= bins[0]) {
        idx = 0;
        frac = 0.0f;
    } else if (x >= bins[n - 1]) {
        idx = n - 2;
        frac = 1.0f;
    } else {
        for (idx = 0; idx < n - 1; idx++)
            if (bins[idx + 1] > x)
                break;
        frac = (x - bins[idx]) / (bins[idx + 1] - bins[idx]);
    }
    return vals[idx + 1] * frac + vals[idx] * (1.0f - frac);
}

static ce_sres table_convert(ce_conv *b, float in)
{
    ce_cv_table *c = (ce_cv_table *)b;

    if (c->n < 2)
        return ce_sres_bad(CE_SC_CONFIG);
    return ce_sres_val(table_interp(c->bins, c->vals, c->n, in) * c->scale);
}

void ce_cv_table_init(ce_cv_table *c, const float *bins, const float *vals, int n, float scale)
{
    c->base.fn = table_convert;
    c->base.now_us = 0;
    c->bins = bins;
    c->vals = vals;
    c->n = n;
    c->scale = scale;
}

/* ---- IdentityFunction */
static ce_sres ident_convert(ce_conv *b, float in)
{
    (void)b;
    return ce_sres_val(in);
}

void ce_cv_ident_init(ce_cv_ident *c)
{
    c->base.fn = ident_convert;
    c->base.now_us = 0;
}

/* ---- FuncChain */
static ce_sres chain_convert(ce_conv *b, float in)
{
    ce_cv_chain *c = (ce_cv_chain *)b;
    ce_sres r = ce_sres_val(in);
    int i;

    for (i = 0; i < c->n; i++) {
        c->stage[i]->now_us = c->base.now_us;
        r = c->stage[i]->fn(c->stage[i], r.v);
        if (!r.ok)
            return r;
    }
    return r;
}

void ce_cv_chain_init(ce_cv_chain *c)
{
    c->base.fn = chain_convert;
    c->base.now_us = 0;
    c->n = 0;
    c->stage[0] = c->stage[1] = c->stage[2] = c->stage[3] = 0;
}

int ce_cv_chain_add(ce_cv_chain *c, ce_conv *stage)
{
    if (c->n >= 4)
        return -1;
    c->stage[c->n] = stage;
    c->n++;
    return 0;
}

void ce_cv_thermistor_init(ce_cv_thermistor *c)
{
    ce_cv_res_init(&c->res);
    ce_cv_therm_init(&c->th);
    ce_cv_chain_init(&c->chain);
    (void)ce_cv_chain_add(&c->chain, &c->res.base);
    (void)ce_cv_chain_add(&c->chain, &c->th.base);
}

/* ---- VehicleSpeedConverter */
static ce_sres vss_convert(ce_conv *b, float frequency)
{
    ce_cv_vss *c = (ce_cv_vss *)b;
    float rev_per_km = c->rev_per_km * c->gear_ratio;
    float pulse_per_km = rev_per_km * c->tooth_count;
    float km_per_pulse;

    if (!(pulse_per_km > 0.0f) && !(pulse_per_km < 0.0f))
        return ce_sres_val(0.0f);                  /* avoid div by 0 */
    km_per_pulse = 1.0f / pulse_per_km;
    /*  1 pulse/s * 3600 s/h * 1 km/pulse = km/h */
    return ce_sres_val(frequency * 3600.0f * km_per_pulse);
}

void ce_cv_vss_init(ce_cv_vss *c)
{
    c->base.fn = vss_convert;
    c->base.now_us = 0;
    c->rev_per_km = 1000.0f;          /* rusEFI defaults */
    c->gear_ratio = 3.73f;
    c->tooth_count = 21.0f;
}

/* ---- TurbochargerSpeedConverter */
static ce_sres turbo_convert(ce_conv *b, float frequency)
{
    ce_cv_turbo *c = (ce_cv_turbo *)b;
    float hz = frequency * c->multiplier;

    return ce_sres_val(hz * 60.0f);
}

void ce_cv_turbo_init(ce_cv_turbo *c)
{
    c->base.fn = turbo_convert;
    c->base.now_us = 0;
    c->multiplier = 1.0f;
}

/* ---- Input/OutputShaftSpeedConverter */
static ce_sres inshaft_convert(ce_conv *b, float frequency)
{
    ce_cv_shaft *c = (ce_cv_shaft *)b;

    /* cefi: rusEFI divides by the tooth count unchecked */
    if (!(c->teeth > 0.0f))
        return ce_sres_bad(CE_SC_CONFIG);
    return ce_sres_val(frequency * 60.0f / c->teeth);
}

static ce_sres outshaft_convert(ce_conv *b, float frequency)
{
    ce_cv_shaft *c = (ce_cv_shaft *)b;

    if (!(c->teeth > 0.0f) || !ce_fisfinite(frequency) || frequency < 0.0f)
        return ce_sres_bad(CE_SC_CONFIG);
    return ce_sres_val(frequency * 60.0f / c->teeth);
}

void ce_cv_inshaft_init(ce_cv_shaft *c)
{
    c->base.fn = inshaft_convert;
    c->base.now_us = 0;
    c->teeth = 1.0f;
}

void ce_cv_outshaft_init(ce_cv_shaft *c)
{
    c->base.fn = outshaft_convert;
    c->base.now_us = 0;
    c->teeth = 1.0f;                  /* outputShaftSpeedSensorTeeth default */
}

/* ---- FlexConverter */
static ce_sres flex_convert(ce_conv *b, float frequency)
{
    ce_cv_flex *c = (ce_cv_flex *)b;
    float pct;

    /* the sensor reports 50..150 Hz; far outside that is a fault (200 Hz+ is
       methanol contamination) */
    if (frequency < 45.0f)
        return ce_sres_bad(CE_SC_LOW);
    if (frequency > 155.0f)
        return ce_sres_bad(CE_SC_HIGH);
    pct = ce_fclamp(frequency - 50.0f, 0.0f, 100.0f);
    return ce_sres_val(ce_biquad_filter(&c->q, pct));
}

void ce_cv_flex_init(ce_cv_flex *c)
{
    c->base.fn = flex_convert;
    c->base.now_us = 0;
    ce_biquad_init(&c->q);
    /* the update rate is 50-150 Hz: this filters at 0.5-1.5 Hz (-3 dB) */
    (void)ce_biquad_lowpass(&c->q, 100.0f, 1.0f);
}

/* ---- FuelLevelFunc */
#define FUEL_LEVEL_DEFAULT_ALPHA 0.001f
#define FUEL_LEVEL_DEFAULT_PERIOD_S 0.1f

static ce_sres fuel_convert(ce_conv *b, float v)
{
    ce_cv_fuel *c = (ce_cv_fuel *)b;
    const ce_fuel_level_cfg *g = c->cfg;
    float alpha, period, filtered;

    if (ce_fisnan(v)) {
        /* rusEFI: criticalError("temp error FuelLevelFunc NaN input") */
        c->has_value = 0;
        return ce_sres_bad(CE_SC_UNKNOWN);
    }
    if (v < g->low_v) {
        c->has_value = 0;
        return ce_sres_bad(CE_SC_LOW);
    }
    if (g->high_v < v) {
        c->has_value = 0;
        return ce_sres_bad(CE_SC_HIGH);
    }
    /* filterFuelValue */
    if (c->has_value) {
        period = ce_fmax(g->update_period_s, FUEL_LEVEL_DEFAULT_PERIOD_S);
        /* Timer::hasElapsedSec: strictly longer than the period */
        if (ce_time_since(c->base.now_us, c->timer_us) > ce_f2u(period * 1000.0f * 1000.0f)) {
            alpha = g->alpha > 0.0f ? g->alpha : FUEL_LEVEL_DEFAULT_ALPHA;
            c->filtered = c->filtered + alpha * (v - c->filtered);
            c->timer_us = c->base.now_us;
        }
    } else {
        c->filtered = v;
        c->has_value = 1;
        c->timer_us = c->base.now_us;
    }
    filtered = c->filtered;
    return ce_sres_val(table_interp(g->bins, g->vals, 8, filtered));
}

void ce_cv_fuel_init(ce_cv_fuel *c, const ce_fuel_level_cfg *cfg)
{
    c->base.fn = fuel_convert;
    c->base.now_us = 0;
    c->cfg = cfg;
    c->filtered = 0.0f;
    c->timer_us = 0;
    c->has_value = 0;
}

/* ================================================================ sensors */

static void sens_clear(ce_sens *s, int type, int kind)
{
    s->type = (p_u8)type;
    s->kind = (p_u8)kind;
    s->has = 1;
    s->redundant = 0;
    s->result = ce_sres_bad(CE_SC_UNKNOWN);
    s->timeout_us = 0;
    s->last_us = 0;
    s->raw = 0.0f;
    s->conv = 0;
    s->src1 = s->src2 = 0;
    s->ignore_second = 0;
    s->max_diff = 0.0f;
    s->sec_max = 0.0f;
    s->pfn = 0;
    s->pctx = 0;
}

void ce_sens_init_stored(ce_sens *s, int type, p_u32 timeout_us)
{
    sens_clear(s, type, CE_SK_STORED);
    s->timeout_us = timeout_us;
}

void ce_sens_init_func(ce_sens *s, int type, p_u32 timeout_us, ce_conv *conv)
{
    sens_clear(s, type, CE_SK_FUNC);
    s->timeout_us = timeout_us;
    s->conv = conv;
}

void ce_sens_init_proxy(ce_sens *s, int type, int proxied, ce_proxy_fn fn, void *ctx)
{
    sens_clear(s, type, CE_SK_PROXY);
    s->src1 = (p_u8)proxied;
    s->pfn = fn;
    s->pctx = ctx;
}

void ce_sens_init_fallback(ce_sens *s, int type, int primary, int fallback)
{
    sens_clear(s, type, CE_SK_FALLBACK);
    s->src1 = (p_u8)primary;
    s->src2 = (p_u8)fallback;
}

void ce_sens_init_redundant(ce_sens *s, int type, int first, int second)
{
    sens_clear(s, type, CE_SK_REDUNDANT);
    s->src1 = (p_u8)first;
    s->src2 = (p_u8)second;
}

void ce_sens_init_ford(ce_sens *s, int type, int first, int second)
{
    sens_clear(s, type, CE_SK_FORD);
    s->src1 = (p_u8)first;
    s->src2 = (p_u8)second;
}

void ce_sens_set_conv(ce_sens *s, ce_conv *conv)
{
    s->conv = conv;
}

void ce_sens_redundant_cfg(ce_sens *s, float max_diff, int ignore_second)
{
    s->max_diff = max_diff;
    s->ignore_second = (p_u8)(ignore_second ? 1 : 0);
}

void ce_sens_ford_cfg(ce_sens *s, float max_diff, float secondary_max)
{
    s->max_diff = max_diff;
    s->sec_max = secondary_max;
}

void ce_sens_set_valid(ce_sens *s, float v, p_u32 now_us)
{
    s->result = ce_sres_val(v);
    s->last_us = now_us;
}

void ce_sens_invalidate(ce_sens *s, int code)
{
    s->result = ce_sres_bad(code);
}

void ce_sens_set_timeout_ms(ce_sens *s, p_u32 ms)
{
    s->timeout_us = ms * 1000u;
}

void ce_sens_post_raw(ce_sens *s, float raw, p_u32 now_us)
{
    ce_sres r;

    /* no function: this sensor isn't valid */
    if (!s->conv) {
        ce_sens_invalidate(s, CE_SC_CONFIG);
        return;
    }
    s->raw = raw;
    s->conv->now_us = now_us;
    r = s->conv->fn(s->conv, raw);
    if (r.ok)
        ce_sens_set_valid(s, r.v, now_us);
    else
        ce_sens_invalidate(s, r.code);
}

/* ================================================================ registry */

static void entry_clear(ce_sentry *e)
{
    e->s = 0;
    e->mock = 0.0f;
    e->use_mock = 0;
    e->mock_valid = 0;
    e->mock_redundant = 0;
}

void ce_sreg_init(ce_sreg *r)
{
    int i;

    for (i = 0; i < CE_ST_COUNT; i++)
        entry_clear(&r->e[i]);
    r->now_us = 0;
    r->inhibit_timeouts = 0;
    r->errors = 0;
    r->last_error = 0;
}

void ce_sreg_reset(ce_sreg *r)
{
    int i;

    for (i = 0; i < CE_ST_COUNT; i++) {
        r->e[i].s = 0;
        r->e[i].use_mock = 0;
        r->e[i].mock = 0.0f;
    }
}

void ce_sreg_inhibit_timeouts(ce_sreg *r, int inhibit)
{
    r->inhibit_timeouts = (p_u8)(inhibit ? 1 : 0);
}

/* cefi: a last_us that is ahead of the registry clock (posted from an interrupt after the
   caller sampled the clock) is fresh, not 2^32 us old: only an age in (timeout, 2^31) counts. */
static int stored_timed_out(const ce_sreg *r, const ce_sens *s)
{
    p_u32 d;

    if (s->timeout_us == 0 || r->inhibit_timeouts)
        return 0;
    d = ce_time_since(r->now_us, s->last_us);
    return d > s->timeout_us && d < 0x80000000u;
}

void ce_sreg_time(ce_sreg *r, p_u32 now_us)
{
    int i;
    ce_sens *s;

    r->now_us = now_us;
    /* cefi: latch timeouts here so that a value does not turn valid again when the 32-bit
       microsecond clock wraps; the result is what Sensor::get() returns anyway */
    for (i = 0; i < CE_ST_COUNT; i++) {
        s = r->e[i].s;
        if (s && (s->kind == CE_SK_STORED || s->kind == CE_SK_FUNC) && s->result.ok
            && stored_timed_out(r, s)) {
            /* an interrupt may have posted since the check: re-check, and never overwrite a
               fresher post (single-word reads; ce_sreg_time is the only writer of the latch) */
            if (stored_timed_out(r, s)) {
                /* cefi: not the whole struct, so v is never rewritten (an interrupt's post
                   between two stores would leave "valid, value 0"); the code first, then
                   ok, as rusEFI sets the value before the valid flag */
                s->result.code = CE_SC_TIMEOUT;
                s->result.ok = 0;
            }
        }
    }
}

int ce_sens_register(ce_sreg *r, ce_sens *s)
{
    ce_sentry *e;

    if (s->type >= CE_ST_COUNT)
        return 0;
    e = &r->e[s->type];
    if (e->s && e->s != s) {
        r->errors++;
        r->last_error = "Duplicate registration for sensor";   /* firmwareError CUSTOM_OBD_26 */
        return 0;
    }
    e->s = s;
    return 1;
}

void ce_sens_unregister(ce_sreg *r, ce_sens *s)
{
    if (s->type >= CE_ST_COUNT)
        return;
    if (r->e[s->type].s != s)
        return;
    r->e[s->type].s = 0;
}

#define CE_EVAL_DEPTH 8

static ce_sres sens_get(const ce_sreg *r, int type, int depth);

static int sens_has(const ce_sreg *r, const ce_sens *s, int depth)
{
    if (s->kind == CE_SK_PROXY) {
        const ce_sentry *e;
        if (depth >= CE_EVAL_DEPTH || s->src1 >= CE_ST_COUNT)
            return 0;
        e = &r->e[s->src1];
        return e->use_mock || (e->s && sens_has(r, e->s, depth + 1));
    }
    return s->has;
}

static int sens_redundant(const ce_sreg *r, const ce_sens *s, int depth)
{
    switch (s->kind) {
    case CE_SK_STORED:
    case CE_SK_FUNC:
        return s->redundant;
    case CE_SK_PROXY:
        if (depth >= CE_EVAL_DEPTH || s->src1 >= CE_ST_COUNT || !r->e[s->src1].s)
            return 0;
        return sens_redundant(r, r->e[s->src1].s, depth + 1);
    case CE_SK_REDUNDANT:
        return !s->ignore_second;
    case CE_SK_FORD:
        return 1;
    default:
        return 0;
    }
}

static ce_sres sens_eval(const ce_sreg *r, const ce_sens *s, int depth)
{
    ce_sres a, b;
    float delta, t2, thr;

    switch (s->kind) {
    case CE_SK_STORED:
    case CE_SK_FUNC:
        if (r->inhibit_timeouts || !s->result.ok)
            return s->result;
        if (stored_timed_out(r, s))
            return ce_sres_bad(CE_SC_TIMEOUT);
        return s->result;
    case CE_SK_PROXY:
        a = sens_get(r, s->src1, depth + 1);
        return s->pfn ? s->pfn(s->pctx, a) : a;
    case CE_SK_FALLBACK:
        a = sens_get(r, s->src1, depth + 1);
        if (a.ok)
            return a;
        return sens_get(r, s->src2, depth + 1);
    case CE_SK_REDUNDANT:
        a = sens_get(r, s->src1, depth + 1);
        /* set to disable redundancy: pass the first sensor through */
        if (s->ignore_second)
            return a;
        b = sens_get(r, s->src2, depth + 1);
        if (!a.ok || !b.ok)
            return ce_sres_bad(CE_SC_INCONSISTENT);
        delta = ce_fabs(a.v - b.v);
        if (delta > s->max_diff)
            return ce_sres_bad(CE_SC_INCONSISTENT);
        return ce_sres_val((a.v + b.v) / 2.0f);
    case CE_SK_FORD:
        /* sensor 1 is plain linear, sensor 2 is compressed into 0 .. sec_max % */
        a = sens_get(r, s->src1, depth + 1);
        b = sens_get(r, s->src2, depth + 1);
        if (!a.ok || !b.ok)
            return ce_sres_bad(CE_SC_INCONSISTENT);
        t2 = b.v * s->sec_max / 100.0f;          /* the position the second one resolves */
        thr = s->sec_max * 0.9f;                 /* switch modes a bit below its maximum */
        if (a.v < thr && t2 < thr) {
            delta = ce_fabs(a.v - t2);
            if (delta > s->max_diff)
                return ce_sres_bad(CE_SC_INCONSISTENT);
            return ce_sres_val((a.v + t2) / 2.0f);
        }
        if (a.v > thr && t2 > (thr - 3.0f))
            return a;                            /* both high: the full scale sensor */
        return ce_sres_bad(CE_SC_INCONSISTENT);
    default:
        return ce_sres_bad(CE_SC_CONFIG);
    }
}

static ce_sres sens_get(const ce_sreg *r, int type, int depth)
{
    const ce_sentry *e;

    if (type < 0 || type >= CE_ST_COUNT || depth > CE_EVAL_DEPTH)
        return ce_sres_bad(CE_SC_CONFIG);
    e = &r->e[type];
    if (e->use_mock) {
        if (!e->mock_valid)
            return ce_sres_bad(CE_SC_UNKNOWN);
        return ce_sres_val(e->mock);
    }
    if (e->s) {
        if (!sens_has(r, e->s, depth))
            return ce_sres_bad(CE_SC_CONFIG);
        return sens_eval(r, e->s, depth);
    }
    return ce_sres_bad(CE_SC_CONFIG);
}

ce_sres ce_sensor_get(const ce_sreg *r, int type)
{
    return sens_get(r, type, 0);
}

float ce_sensor_or(const ce_sreg *r, int type, float fallback)
{
    return ce_sres_or(ce_sensor_get(r, type), fallback);
}

float ce_sensor_or_zero(const ce_sreg *r, int type)
{
    return ce_sensor_or(r, type, 0.0f);
}

float ce_sensor_or_default(const ce_sreg *r, int type, float low, float dflt, float high)
{
    ce_sres a = ce_sensor_get(r, type);

    if (a.ok)
        return a.v;
    if (a.code == CE_SC_HIGH)
        return high;
    if (a.code == CE_SC_LOW)
        return low;
    return dflt;
}

float ce_sensor_raw(const ce_sreg *r, int type)
{
    if (type < 0 || type >= CE_ST_COUNT || !r->e[type].s)
        return 0.0f;
    /* only functional sensors have a raw value (hasRaw) */
    return r->e[type].s->kind == CE_SK_FUNC ? r->e[type].s->raw : 0.0f;
}

int ce_sensor_redundant(const ce_sreg *r, int type)
{
    const ce_sentry *e;

    if (type < 0 || type >= CE_ST_COUNT)
        return 0;
    e = &r->e[type];
    if (e->s)
        return sens_redundant(r, e->s, 0);
    if (e->use_mock)
        return e->mock_redundant;
    return 0;
}

int ce_sensor_has(const ce_sreg *r, int type)
{
    const ce_sentry *e;

    if (type < 0 || type >= CE_ST_COUNT)
        return 0;
    e = &r->e[type];
    return e->use_mock || (e->s && sens_has(r, e->s, 0));
}

const ce_sens *ce_sensor_of_type(const ce_sreg *r, int type)
{
    if (type < 0 || type >= CE_ST_COUNT)
        return 0;
    return r->e[type].s;
}

void ce_sensor_mock(ce_sreg *r, int type, float value, int mock_redundant)
{
    ce_sentry *e;

    if (type < 0 || type >= CE_ST_COUNT)
        return;
    e = &r->e[type];
    e->mock = value;
    e->use_mock = 1;
    e->mock_valid = 1;
    e->mock_redundant = (p_u8)(mock_redundant ? 1 : 0);
}

void ce_sensor_mock_invalid(ce_sreg *r, int type)
{
    if (type < 0 || type >= CE_ST_COUNT)
        return;
    r->e[type].use_mock = 1;
    r->e[type].mock_valid = 0;
}

void ce_sensor_mock_reset(ce_sreg *r, int type)
{
    if (type < 0 || type >= CE_ST_COUNT)
        return;
    r->e[type].use_mock = 0;
    r->e[type].mock = 0.0f;
}

void ce_sensor_mock_reset_all(ce_sreg *r)
{
    int i;

    for (i = 0; i < CE_ST_COUNT; i++)
        ce_sensor_mock_reset(r, i);
}

/* ================================================================ digital sensors */

/* Timer::getElapsedSecondsAndReset, in microseconds p_u32; "never reset" is the far past */
static float elapsed_s_and_reset(p_u32 *last, int have, p_u32 now)
{
    p_u32 us = have ? ce_time_since(now, *last) : 0xFFFFFFFFu;

    *last = now;
    return (1.0f / 1000000.0f) * (float)us;
}

void ce_freqsens_init(ce_freqsens *f, int type, p_u32 timeout_us)
{
    ce_sens_init_func(&f->s, type, timeout_us, 0);
    ce_biquad_init(&f->q);
    f->last_edge_us = 0;
    f->use_biquad = 1;
    f->active = 0;
    f->events = 0;
    f->has_edge = 0;
}

int ce_freqsens_start(ce_freqsens *f, ce_sreg *r, ce_conv *conv, float filter_param)
{
    /* 0.5 or more makes the filter unstable: clamp far under it */
    if (filter_param > 0.35f)
        filter_param = 0.35f;
    /* under 0.001 the coefficients lose too much to float rounding, and an unconfigured
       (zero) parameter would wedge the output at zero */
    if (filter_param < 0.001f)
        filter_param = 0.001f;
    ce_biquad_init(&f->q);
    (void)ce_biquad_lowpass(&f->q, 1.0f, filter_param);
    ce_sens_set_conv(&f->s, conv);
    if (!ce_sens_register(r, &f->s))
        return -1;
    f->active = 1;
    return 0;
}

void ce_freqsens_stop(ce_freqsens *f)
{
    f->active = 0;
}

void ce_freqsens_edge(ce_freqsens *f, p_u32 now_us)
{
    float elapsed, frequency;
    int first = !f->has_edge;

    f->has_edge = 1;   /* cefi: a flag, not events == 0, which would wrap after 2^32 edges */
    f->events++;
    elapsed = elapsed_s_and_reset(&f->last_edge_us, !first, now_us);
    /* cefi: two edges in the same microsecond would divide by zero */
    if (!(elapsed > 0.0f))
        return;
    frequency = 1.0f / elapsed;
    if (f->use_biquad)
        frequency = ce_biquad_filter(&f->q, frequency);
    ce_sens_post_raw(&f->s, frequency, now_us);
}

void ce_flexsens_init(ce_flexsens *f, p_u32 timeout_us)
{
    ce_cv_flex_init(&f->conv);
    ce_sens_init_func(&f->ethanol, CE_ST_FuelEthanolPercent, timeout_us, &f->conv.base);
    ce_sens_init_stored(&f->fuel_temp, CE_ST_FuelTemperature, timeout_us);
    ce_biquad_init(&f->temp_filter);
    /* 0.01 means a bandwidth of ~1 Hz with a ~100 Hz sensor */
    (void)ce_biquad_lowpass(&f->temp_filter, 1.0f, 0.01f);
    f->freq_us = 0;
    f->pulse_us = 0;
    f->got_rising = 0;
    f->low_cb = 0;
    f->cb = 0;
    f->frequency = 0.0f;
    f->pulse_width_us = 0.0f;
    f->warn_low = 0;
    f->warn_high = 0;
}

void ce_flexsens_register(ce_flexsens *f, ce_sreg *r, int with_temp_sensor)
{
    (void)ce_sens_register(r, &f->ethanol);
    if (with_temp_sensor)
        (void)ce_sens_register(r, &f->fuel_temp);
}

void ce_flexsens_unregister(ce_flexsens *f, ce_sreg *r)
{
    ce_sens_unregister(r, &f->ethanol);
    ce_sens_unregister(r, &f->fuel_temp);
}

void ce_flexsens_callback(ce_flexsens *f, p_u32 now_us, int value)
{
    float elapsed, temp_c;

    f->cb++;
    if (value) {
        if (f->got_rising) {
            elapsed = elapsed_s_and_reset(&f->freq_us, 1, now_us);
            /* cefi: guard the division */
            if (elapsed > 0.0f) {
                f->frequency = 1.0f / elapsed;
                ce_sens_post_raw(&f->ethanol, f->frequency, now_us);
            }
        } else {
            f->freq_us = now_us;
        }
        /* start timing the pulse width on the rising edge */
        f->pulse_us = now_us;
        f->got_rising = 1;
    } else {
        f->low_cb++;
        if (f->got_rising) {
            /* end of the pulse */
            f->pulse_width_us = (float)ce_time_since(now_us, f->pulse_us);
            if (f->pulse_width_us < 900.0f) {
                ce_sens_invalidate(&f->fuel_temp, CE_SC_LOW);
                f->warn_low++;
            } else if (f->pulse_width_us > 5100.0f) {
                ce_sens_invalidate(&f->fuel_temp, CE_SC_HIGH);
                f->warn_high++;
            } else {
                /* -40 C = 1000 us, 125 C = 5000 us (interpolateClamped) */
                float a = (-40.0f - 125.0f) / (1000.0f - 5000.0f);
                float b = -40.0f - a * 1000.0f;
                float pw = f->pulse_width_us;

                temp_c = pw <= 1000.0f ? -40.0f : (pw >= 5000.0f ? 125.0f : a * pw + b);
                temp_c = ce_biquad_filter(&f->temp_filter, temp_c);
                ce_sens_set_valid(&f->fuel_temp, temp_c, now_us);
            }
        }
    }
}
