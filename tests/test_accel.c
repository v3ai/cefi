/* test_accel.c - fuel transients and cranking (ce_accel.c), checked with rusEFI's own unit
 * tests (rusefi/rusefi 4185dc5, unit_tests/tests/...) translated with their expected values:
 *   test_accel_enrichment.cpp   fuel.testTpsAccelEnrichmentMath, testTpsAccelEnrichmentScheduling
 *                               (the detector, the table lookup and the cycle counter; the trigger
 *                               simulation and the periodic callbacks are the engine's),
 *                               testAccelEnrichmentFractionalTps, testTpsAccelEnrichment,
 *                               tpsAccelFlexFuelCompensation, StoppedTpsResetDoesNotInvent...,
 *                               PreviousTpsAccelerationCleared... (the 1.20 ratio; the phase
 *                               resync is the engine's), LuaAccelEnrichment.* (the request
 *                               and its timeout, validation, suppression, reset and the mass
 *                               per injection mode; the injection pipeline, the STFT hold-off
 *                               object and the TunerStudio write are the caller's)
 *   ignition_injection/test_fuel_math.cpp  AirmassModes.PredictiveMap* (5 tests),
 *                               FuelMath.crankingFlexFallbackToCurve, crankingFlex2dTable,
 *                               getCycleFuelMassTest (the cranking multipliers)
 *   ignition_injection/test_fuel_map.cpp   misc.testFuelMap (getCrankingFuel3 values)
 *   ignition_injection/test_burst_knock.cpp BurstKnock.UsesRealAccelEnrichmentThresholdAndHistory
 *                               (the detector half: the hook burst knock reads)
 * Not translated: tests that need the engine singleton, trigger simulation or Lua VM
 * (tunerstudio PredictiveMapIgnoresStaleAdderState / the state exposure, the wall-wetting flex
 * test (wall wetting is not part of this library)).
 * Tolerances are rusEFI's (EPS4D = 1e-4; ASSERT_FLOAT_EQ = 4 ULP; ElementsAre = exact). The
 * results' bits go into the digest. */
#include <string.h>
#include "t.h"
#include "ce_accel.h"
#include "ce_cfg.h"
#include "ce_fuelout.h"
#include "ce_fmath.h"

#define BITS_OK (sizeof(float) == 4 && sizeof(p_u32) == 4)

static void mix_f(float f)
{
    p_u32 u = 0;
    if (BITS_OK) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static p_u32 biased_bits(float f)
{
    p_u32 u = 0;
    memcpy(&u, &f, 4);
    return (u & 0x80000000u) ? (0u - u) : (u | 0x80000000u);
}

static void ulp(float got, float want, p_u32 max, const char *what, int line)
{
    p_bool ok = 0;
    mix_f(got);
    if (BITS_OK && !ce_fisnan(got) && !ce_fisnan(want)) {
        p_u32 a = biased_bits(got), b = biased_bits(want);
        p_u32 d = (a >= b) ? (a - b) : (b - a);
        ok = (d <= max);
    }
    t_check(ok, what, __FILE__, line);
}

/* a NaN or an infinity from its IEEE 754 bits */
static float bits_f(p_u32 u)
{
    float f = 0.0f;
    if (BITS_OK) {
        memcpy(&f, &u, 4);
    }
    return f;
}

static void fnear(float got, float want, float tol, const char *what, int line)
{
    mix_f(got);
    t_check(ce_fabs(got - want) <= tol, what, __FILE__, line);
}

#define FEQ(g, w) ulp((g), (w), 4u, #g, __LINE__)
#define EXACT(g, w) ulp((g), (w), 0u, #g, __LINE__)
#define FNEAR(g, w, tol) fnear((g), (w), (tol), #g, __LINE__)
#define EPS4D 1e-4f
#define TRUE_(c) t_check((c) ? 1 : 0, #c, __FILE__, __LINE__)
#define FALSE_(c) t_check((c) ? 0 : 1, "!(" #c ")", __FILE__, __LINE__)

/* setTable / setLinearCurve helpers for the tests' own tables */
static void fill(float *a, int n, float v)
{
    int i;
    for (i = 0; i < n; i++) {
        a[i] = v;
    }
}

static ce_accel_in mk_in(p_u32 now, float rpm)
{
    ce_accel_in in;
    in.now_us = now;
    in.rpm = rpm;
    in.running = 1;
    in.dfco_cut = 0;
    in.tuning_ve = 0;
    in.flex_sensor = 0;
    in.eth_ok = 0;
    in.ethanol = 0.0f;
    in.clt_ok = 0;
    in.clt = 0.0f;
    return in;
}

/* ================================================================ detector */
static void detector_tests(void)
{
    ce_accel a;
    ce_accel_cfg c;
    ce_accel_in in;
    float tbl[64];
    float e[4];
    int i;

    ce_accel_cfg_defaults(&c);

    /* fuel.testTpsAccelEnrichmentMath */
    ce_accel_init(&a);
    ce_accel_set_length(&a, 4);
    ce_accel_on_new_value(&a, &c, 0.0f);
    FEQ(ce_accel_max_delta(&a), 0.0f);
    ce_accel_on_new_value(&a, &c, 10.0f);
    FEQ(ce_accel_max_delta(&a), 10.0f);
    ce_accel_on_new_value(&a, &c, 30.0f);
    FEQ(ce_accel_max_delta(&a), 20.0f);
    ce_accel_on_new_value(&a, &c, 0.0f);
    FEQ(ce_accel_max_delta(&a), 20.0f);
    ce_accel_on_new_value(&a, &c, 0.0f);
    FEQ(ce_accel_max_delta(&a), 20.0f);
    ce_accel_on_new_value(&a, &c, 0.0f);
    FEQ(ce_accel_max_delta(&a), 0.0f);
    ce_accel_on_new_value(&a, &c, 0.0f);
    FEQ(ce_accel_max_delta(&a), 0.0f);

    /* fuel.testTpsAccelEnrichmentScheduling (the engine part: rpm 1200, TPS 0 -> 7 -> 70) */
    ce_accel_init(&a);
    c.threshold = 5.0f;
    c.lookback = 40;                          /* tpsAccelLookback = 2 s */
    TRUE_(ce_accel_configure(&a, &c) == 0);
    EQ(a.hist_size, 40);
    ce_accel_on_new_value(&a, &c, 0.0f);
    ce_accel_on_new_value(&a, &c, 7.0f);
    ce_accel_on_engine_cycle(&a, &c);
    EQ(a.update_count, 1);
    in = mk_in(1000u, 1200.0f);
    for (i = 0; i < 20; i++) {
        /* it does not matter how many times we ask: the state does not change */
        FNEAR(ce_accel_tps_enrichment(&a, &c, &in), 7.0f, EPS4D);
    }
    /* the detector saw tps 0 -> 7 (> 5): the 'accelerating' hook */
    TRUE_(ce_accel_is_accelerating(&a));
    TRUE_(ce_accel_is_active(&a, 7.0f));
    ce_accel_on_engine_cycle(&a, &c);
    EQ(a.update_count, 2);

    /* fuel.testAccelEnrichmentFractionalTps: constant table 1.0, rpm 600, length 2 */
    fill(tbl, 64, 1.0f);
    c.tps_table = tbl;
    c.lookback = 40;
    c.threshold = 5.0f;
    ce_accel_init(&a);
    ce_accel_set_length(&a, 2);
    in = mk_in(2000u, 600.0f);

#define FRACTION_RUN(per, div) \
    c.fraction_period = (p_s16)(per); \
    c.fraction_divisor = (float)(div); \
    ce_accel_reset(&a); \
    ce_accel_on_new_value(&a, &c, 0.0f); \
    for (i = 0; i < 4; i++) { \
        ce_accel_on_new_value(&a, &c, 10.0f); \
        ce_accel_on_engine_cycle(&a, &c); \
        e[i] = ce_accel_tps_enrichment(&a, &c, &in); \
    }

    FRACTION_RUN(1, 1)
    EXACT(e[0], 1.0f); EXACT(e[1], 0.0f); EXACT(e[2], 0.0f); EXACT(e[3], 0.0f);
    FRACTION_RUN(1, 2)
    EXACT(e[0], 0.5f); EXACT(e[1], 0.25f); EXACT(e[2], 0.125f); EXACT(e[3], 0.0625f);
    FRACTION_RUN(3, 1)
    FEQ(e[0], 1.0f / 3.0f); FEQ(e[1], 1.0f / 3.0f); FEQ(e[2], 1.0f / 3.0f); EXACT(e[3], 0.0f);
    FRACTION_RUN(2, 2)
    EXACT(e[0], 0.25f); EXACT(e[1], 0.25f); EXACT(e[2], 0.125f); EXACT(e[3], 0.125f);
#undef FRACTION_RUN

    /* fuel.testTpsAccelEnrichment: predictive MAP mode adds nothing (and Lua too) */
    ce_accel_cfg_defaults(&c);
    c.lookback = 40;
    c.mode = CE_AE_MODE_PREDICTIVE_MAP;
    ce_accel_init(&a);
    a.is_above_accel_threshold = 1;
    in = mk_in(3000u, 1200.0f);
    EXACT(ce_accel_tps_enrichment(&a, &c, &in), 0.0f);
    c.mode = CE_AE_MODE_LUA;
    EXACT(ce_accel_tps_enrichment(&a, &c, &in), 0.0f);

    /* the other early-outs: lookback 0, cranking rpm, tuning detector */
    c.mode = CE_AE_MODE_MS_ADDER;
    c.threshold = 5.0f;
    ce_accel_init(&a);
    ce_accel_set_length(&a, 2);
    ce_accel_on_new_value(&a, &c, 0.0f);
    ce_accel_on_new_value(&a, &c, 20.0f);
    c.lookback = 0;
    EXACT(ce_accel_tps_enrichment(&a, &c, &in), 0.0f);
    c.lookback = 40;
    in = mk_in(3000u, 549.0f);
    EXACT(ce_accel_tps_enrichment(&a, &c, &in), 0.0f);
    in = mk_in(3000u, 1200.0f);
    in.tuning_ve = 1;
    EXACT(ce_accel_tps_enrichment(&a, &c, &in), 0.0f);
    in.tuning_ve = 0;
    TRUE_(ce_accel_tps_enrichment(&a, &c, &in) > 0.0f);

    /* decel: delta * multiplier, then the rpm correction */
    ce_accel_init(&a);
    ce_accel_set_length(&a, 2);
    c.decel_threshold = 5.0f;
    c.decel_mult = 0.5f;
    ce_accel_on_new_value(&a, &c, 50.0f);
    ce_accel_on_new_value(&a, &c, 30.0f);
    TRUE_(a.is_below_decel_threshold);
    FALSE_(a.is_above_accel_threshold);
    FEQ(ce_accel_tps_enrichment(&a, &c, &in), -10.0f);

    /* BurstKnock.UsesRealAccelEnrichmentThresholdAndHistory: the detector half */
    ce_accel_cfg_defaults(&c);
    c.lookback = 4;                           /* 0.2 s */
    c.threshold = 5.0f;
    ce_accel_init(&a);
    TRUE_(ce_accel_configure(&a, &c) == 0);
    EQ(a.hist_size, 4);
    for (i = 0; i < 4; i++) {
        ce_accel_on_new_value(&a, &c, 0.0f);
    }
    ce_accel_on_new_value(&a, &c, 5.0f);
    FALSE_(ce_accel_is_accelerating(&a));     /* the threshold is strictly greater than */
    ce_accel_on_new_value(&a, &c, 25.0f);
    TRUE_(ce_accel_is_accelerating(&a));
    FEQ(a.delta_tps, 20.0f);
    for (i = 0; i < 4; i++) {
        ce_accel_on_new_value(&a, &c, 25.0f);
    }
    FALSE_(ce_accel_is_accelerating(&a));     /* the jump aged out of the shared buffer */

    /* isAccelEventTriggered fires once per event */
    ce_accel_init(&a);
    ce_accel_set_length(&a, 2);
    c.threshold = 5.0f;
    ce_accel_on_new_value(&a, &c, 0.0f);
    ce_accel_on_new_value(&a, &c, 10.0f);
    TRUE_(ce_accel_event_triggered(&a));
    FALSE_(ce_accel_event_triggered(&a));

    /* fuel.StoppedTpsResetDoesNotInventAccelerationFromHeldThrottle: resetAE then a held
       throttle every slow tick never reads as an event */
    ce_accel_cfg_defaults(&c);
    c.lookback = 20;
    c.threshold = 5.0f;
    ce_accel_init(&a);
    TRUE_(ce_accel_configure(&a, &c) == 0);
    for (i = 0; i < 20; i++) {
        ce_accel_reset(&a);
        ce_accel_on_new_value(&a, &c, 20.0f);
    }
    FALSE_(a.is_above_accel_threshold);
    in = mk_in(5000u, 1200.0f);
    FNEAR(ce_accel_tps_enrichment(&a, &c, &in), 0.0f, 0.00001f);

    /* configure: a lookback shorter than one slow period keeps the old size */
    ce_accel_init(&a);
    c.lookback = 0;
    EQ(ce_accel_configure(&a, &c), 1);
    EQ(a.hist_size, 4);
    c.lookback = 100;                         /* 5 s: 100 samples */
    EQ(ce_accel_configure(&a, &c), 0);
    EQ(a.hist_size, 100);
    c.mode = CE_AE_MODE_PREDICTIVE_MAP;       /* longest blend: 1 s -> 20 samples */
    EQ(ce_accel_configure(&a, &c), 0);
    EQ(a.hist_size, 20);
    c.mode = CE_AE_MODE_LUA;
    ce_accel_set_length(&a, 7);
    EQ(ce_accel_configure(&a, &c), 0);
    EQ(a.hist_size, 7);
}

/* ================================================================ flex */
static void flex_tests(void)
{
    ce_accel a;
    ce_accel_cfg c;
    ce_accel_in in;
    p_u8 t2[64], tz[64];
    float tbl[64];
    int i;

    /* fuel.tpsAccelFlexFuelCompensation */
    ce_accel_cfg_defaults(&c);
    c.threshold = 5.0f;
    c.lookback = 40;
    c.fraction_period = 1;
    c.fraction_divisor = 1.0f;
    fill(tbl, 64, 1.0f);
    c.tps_table = tbl;
    for (i = 0; i < 64; i++) {
        t2[i] = 100;                          /* 2.0 */
        tz[i] = 0;
    }
    c.flex_ae_mult = t2;
    c.flex.enabled = 1;
    ce_accel_init(&a);
    ce_accel_set_length(&a, 2);

    in = mk_in(1000u, 600.0f);
    in.clt_ok = 1;
    in.clt = 20.0f;
    /* no flex sensor -> neutral */
    ce_accel_reset(&a);
    ce_accel_on_new_value(&a, &c, 0.0f);
    ce_accel_on_new_value(&a, &c, 10.0f);
    FNEAR(ce_accel_tps_enrichment(&a, &c, &in), 1.0f, EPS4D);
    FEQ(a.flex_ae_multiplier, 1.0f);
    /* E100 with compensation enabled -> doubles */
    in.flex_sensor = 1;
    in.eth_ok = 1;
    in.ethanol = 100.0f;
    ce_accel_reset(&a);
    ce_accel_on_new_value(&a, &c, 0.0f);
    ce_accel_on_new_value(&a, &c, 10.0f);
    FNEAR(ce_accel_tps_enrichment(&a, &c, &in), 2.0f, EPS4D);
    FEQ(a.flex_ae_multiplier, 2.0f);
    /* disabled -> neutral even with a flex sensor */
    c.flex.enabled = 0;
    ce_accel_reset(&a);
    ce_accel_on_new_value(&a, &c, 0.0f);
    ce_accel_on_new_value(&a, &c, 10.0f);
    FNEAR(ce_accel_tps_enrichment(&a, &c, &in), 1.0f, EPS4D);
    /* an all-zero table is neutral; a failed sensor reads 50 % E / 90 C */
    c.flex.enabled = 1;
    FEQ(ce_flex_transient_mult(&c.flex, tz, 1, 1, 20.0f, 1, 50.0f), 1.0f);
    FEQ(ce_flex_transient_mult(&c.flex, t2, 1, 0, 0.0f, 0, 0.0f), 2.0f);
    /* interpolation between rows and columns: ethanol rows 0/14, coolant columns -40/-20 */
    for (i = 0; i < 64; i++) {
        t2[i] = (p_u8)(50 + (i / 8) * 10 + (i % 8));      /* 1.0 + 0.2 * row + 0.02 * col */
    }
    FNEAR(ce_flex_transient_mult(&c.flex, t2, 1, 1, -30.0f, 1, 7.0f), 1.0f + 0.1f + 0.01f, EPS4D);
}

/* ================================================================ Lua and the accel switch */
static float ms_mass(void *ctx, float ms)
{
    return ms * *(const float *)ctx;
}

static void lua_tests(void)
{
    ce_accel a;
    ce_accel_cfg c;
    ce_accel_in in;
    p_u32 t = 3000000u;
    p_bool bad = 0;
    float k = 0.5f;

    ce_accel_cfg_defaults(&c);
    c.mode = CE_AE_MODE_LUA;
    ce_accel_init(&a);

    /* publish: held, not consumed on read */
    in = mk_in(t, 1200.0f);
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);          /* nothing published yet */
    TRUE_(ce_accel_set_lua(&a, 0.004f, t));
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.004f);
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.004f);
    FEQ(a.lua_accel_fuel, 0.004f);
    FEQ(ce_accel_time_since(&a, t), 0.0f);

    /* TimeoutRefreshAndClosedLoopHoldoff: valid for 200 ms */
    t += 199000u;
    in = mk_in(t, 1200.0f);
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.004f);
    FEQ(ce_accel_time_since(&a, t), 0.0f);
    t += 2000u;
    in = mk_in(t, 1200.0f);
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);
    FEQ(a.lua_accel_fuel, 0.0f);
    FNEAR(ce_accel_time_since(&a, t), 0.002f, 1e-6f);
    TRUE_(ce_accel_set_lua(&a, 0.004f, t));
    TRUE_(ce_accel_lua_enrichment(&a, &c, &in) > 0.0f);
    TRUE_(ce_accel_set_lua(&a, 0.0f, t));
    t += 10000u;
    in = mk_in(t, 1200.0f);
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);
    FNEAR(ce_accel_time_since(&a, t), 0.01f, 1e-6f);

    /* RejectsInvalidMass: negative, NaN, infinities reset the request */
    {
        float bad_vals[4];
        int i;
        bad_vals[0] = -0.001f;
        bad_vals[1] = bits_f(0x7fc00000u);                             /* NaN */
        bad_vals[2] = bits_f(0x7f800000u);                             /* +inf */
        bad_vals[3] = bits_f(0xff800000u);                             /* -inf */
        for (i = 0; i < 4; i++) {
            TRUE_(ce_accel_set_lua(&a, 0.004f, t));
            FALSE_(ce_accel_set_lua(&a, bad_vals[i], t));
            FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);
        }
    }

    /* SuppressedWhenStoppedCrankingOrDfco, TuningDetectorSuspendsCorrection */
    TRUE_(ce_accel_set_lua(&a, 0.004f, t));
    in = mk_in(t, 200.0f);
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);          /* cranking */
    in = mk_in(t, 0.0f);
    in.running = 0;
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);          /* stopped */
    in = mk_in(t, 2000.0f);
    in.dfco_cut = 1;
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);
    FEQ(a.lua_accel_fuel, 0.0f);
    in.dfco_cut = 0;
    in.tuning_ve = 1;
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);
    in.tuning_ve = 0;
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.004f);

    /* only the Lua mode consumes it */
    c.mode = CE_AE_MODE_MS_ADDER;
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);
    c.mode = CE_AE_MODE_LUA;

    /* ResetAndModeChangesClearRequest: reset, stop, configure */
    TRUE_(ce_accel_set_lua(&a, 0.004f, t));
    ce_accel_reset_lua(&a);
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);
    TRUE_(ce_accel_set_lua(&a, 0.004f, t));
    ce_accel_reset(&a);                                        /* onEngineStop */
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);
    TRUE_(ce_accel_set_lua(&a, 0.004f, t));
    EQ(ce_accel_configure(&a, &c), 0);
    FEQ(ce_accel_lua_enrichment(&a, &c, &in), 0.0f);

    /* ScalesCycleMassOnceForEachInjectionMode: base + 0.004 * multiplier */
    {
        static const float mult[4] = { 1.0f, 0.5f, 0.25f, 1.0f };
        int i;
        for (i = 0; i < 4; i++) {
            float extra = ce_accel_extra_mass(CE_AE_MODE_LUA, 1.0f, mult[i], 0.0f, 0.004f, ms_mass,
                                              &k, &bad);
            FEQ(extra, 0.004f * mult[i]);
            FALSE_(bad);
        }
    }
    /* percent adder: PreviousTpsAccelerationCleared...: a 0.20 fraction gives 1.20 */
    FNEAR(1.0f + ce_accel_extra_mass(CE_AE_MODE_PERCENT_ADDER, 1.0f, 1.0f, 0.20f, 0.0f, ms_mass,
                                     &k, &bad), 1.20f, 0.00001f);
    /* ms adder converts a duration to mass; the per-injection duration multiplier applies */
    FEQ(ce_accel_extra_mass(CE_AE_MODE_MS_ADDER, 1.0f, 0.5f, 2.0f, 0.0f, ms_mass, &k, &bad), 0.5f);
    /* predictive MAP: nothing here; an unknown mode is an error with no fuel */
    FEQ(ce_accel_extra_mass(CE_AE_MODE_PREDICTIVE_MAP, 1.0f, 1.0f, 5.0f, 5.0f, ms_mass, &k, &bad), 0.0f);
    FALSE_(bad);
    FEQ(ce_accel_extra_mass(9, 1.0f, 1.0f, 5.0f, 5.0f, ms_mass, &k, &bad), 0.0f);
    TRUE_(bad);
}

/* ================================================================ predictive MAP */
static p_u32 g_now;

static void adv_ms(p_u32 ms)
{
    g_now += ms * 1000u;
}

/* the mapFallback mock of each rusEFI test: (rpm 1500, tps) -> kPa */
static float fb_a(float tps)
{
    return tps > 29.5f ? 85.0f : 0.0f;                       /* getValue(1500, 30) = 85 */
}
static float fb_b(float tps)
{
    if (tps > 49.5f) {
        return 105.0f;
    }
    if (tps > 39.5f) {
        return 95.0f;
    }
    return 85.0f;
}
static float fb_c(float tps)
{
    if (tps > 79.5f) {
        return 100.0f;
    }
    if (tps > 29.5f) {
        return 70.0f;
    }
    if (tps > 19.5f) {
        return 60.0f;
    }
    return 40.0f;
}

static void pmap_cfg(ce_accel_cfg *c)
{
    static p_u8 dur[CE_AE_CORR_N];
    int i;
    ce_accel_cfg_defaults(c);
    c->mode = CE_AE_MODE_PREDICTIVE_MAP;
    for (i = 0; i < CE_AE_CORR_N; i++) {
        dur[i] = 25;                                         /* 0.5 s */
    }
    c->blend_values = dur;
}

static void pmap_tests(void)
{
    ce_accel a;
    ce_accel_cfg c;
    ce_pmap p;

    /* AirmassModes.PredictiveMapCalculation */
    pmap_cfg(&c);
    ce_accel_init(&a);
    ce_pmap_init(&p);
    g_now = 10000000u;
    /* without an acceleration event: the sensor */
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 0), 65.0f);
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 1), 85.0f);
    FEQ(p.fallback_map, 85.0f);
    FEQ(p.effective_map, 85.0f);
    /* still predicted until the blend starts */
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 0), 85.0f);
    adv_ms(125);
    FNEAR(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 0), 80.0f, EPS4D);
    adv_ms(125);
    FNEAR(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 0), 75.0f, EPS4D);
    adv_ms(125);
    FNEAR(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 0), 70.0f, EPS4D);
    adv_ms(125);
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 0), 65.0f);
    /* cancellation: the sensor passes the prediction */
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 0), 85.0f);
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 90.0f, fb_a(30.0f), 0), 90.0f);
    /* failed MAP sensor: the fallback table */
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 0, 0.0f, fb_a(30.0f), 0), 85.0f);
    /* without the predictive mode the event is ignored */
    c.mode = CE_AE_MODE_MS_ADDER;
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 0), 65.0f);

    /* AirmassModes.PredictiveMapBlendTowardRisingSensor */
    pmap_cfg(&c);
    ce_accel_init(&a);
    ce_pmap_init(&p);
    g_now = 20000000u;
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_a(30.0f), 0), 85.0f);
    adv_ms(250);
    /* 85 + (75 - 85) * 0.5 = 80 (blending to the stale 65 would give 75) */
    FNEAR(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 75.0f, fb_a(30.0f), 0), 80.0f, EPS4D);
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 90.0f, fb_a(30.0f), 0), 90.0f);

    /* AirmassModes.PredictiveMapRetriggersRespectSessionDuration */
    pmap_cfg(&c);
    c.threshold = 5.0f;
    ce_accel_init(&a);
    ce_pmap_init(&p);
    g_now = 30000000u;
    a.is_above_accel_threshold = 1;
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 65.0f, fb_b(30.0f), 1), 85.0f);
    TRUE_(p.is_active);
    adv_ms(200);
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 40.0f, 1, 65.0f, fb_b(40.0f), 1), 95.0f);
    adv_ms(200);
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 50.0f, 1, 65.0f, fb_b(50.0f), 1), 105.0f);
    adv_ms(99);
    FNEAR(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 50.0f, 1, 65.0f, fb_b(50.0f), 1), 97.08f, EPS4D);
    TRUE_(p.is_active);
    adv_ms(1);
    /* the session ends at 500 ms, despite the last blend restart at 400 ms */
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 50.0f, 1, 65.0f, fb_b(50.0f), 1), 65.0f);
    FALSE_(p.is_active);
    EQ(p.event_over, 1);
    EQ(p.timer_reset_cnt, 1);
    /* pending acceleration cannot immediately restart a capped event */
    a.event_just_occurred = 1;
    adv_ms(100);
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 50.0f, 1, 65.0f, fb_b(50.0f), 1), 65.0f);
    EQ(p.event_over, 1);
    EQ(p.timer_reset_cnt, 1);
    /* clearing the detector threshold permits a new event with its own timer */
    a.event_just_occurred = 0;
    a.is_above_accel_threshold = 0;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 50.0f, 1, 65.0f, fb_b(50.0f), 1), 65.0f);
    a.is_above_accel_threshold = 1;
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 50.0f, 1, 65.0f, fb_b(50.0f), 1), 105.0f);
    adv_ms(250);
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 50.0f, 1, 65.0f, fb_b(50.0f), 1), 85.0f);
    TRUE_(p.is_active);
    EQ(p.timer_reset_cnt, 2);

    /* AirmassModes.PredictiveMapSmallerEventHasItsOwnTpsPeak */
    pmap_cfg(&c);
    c.threshold = 5.0f;
    ce_accel_init(&a);
    ce_pmap_init(&p);
    g_now = 40000000u;
    a.is_above_accel_threshold = 1;
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 80.0f, 1, 40.0f, fb_c(80.0f), 1), 100.0f);
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 80.0f, 1, 40.0f, fb_c(80.0f), 1), 100.0f);
    adv_ms(100);
    a.is_above_accel_threshold = 0;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 0.0f, 1, 40.0f, fb_c(0.0f), 1), 40.0f);
    FALSE_(p.is_active);
    adv_ms(500);
    a.is_above_accel_threshold = 1;
    a.event_just_occurred = 1;
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 40.0f, fb_c(30.0f), 1), 70.0f);
    TRUE_(p.is_active);
    /* the new event keeps its 30 % peak instead of inheriting the old 80 % one */
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 40.0f, fb_c(30.0f), 1), 70.0f);
    TRUE_(p.is_active);
    adv_ms(250);
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 30.0f, 1, 40.0f, fb_c(30.0f), 1), 55.0f);
    /* a real throttle release still cancels prediction before MAP catches up */
    FEQ(ce_pmap_get_map(&p, &a, &c, g_now, 1500.0f, 20.0f, 1, 40.0f, fb_c(20.0f), 1), 40.0f);
    FALSE_(p.is_active);
}

/* ================================================================ cranking */
static void crank_tests(void)
{
    ce_crank_cfg c;
    ce_crank_out o;
    float cyc[32], coef[8], tps[8];
    p_u8 flex[32];
    static const p_u8 eth[4] = { 0, 35, 65, 100 };
    int i, j;

    ce_crank_cfg_defaults(&c);

    /* default_cranking.cpp: the tune of an untouched engine */
    FNEAR(ce_crank_fuel3(&c, &o, 0.0f, 0u, 1, 90.0f, 0, 0, 0.0f, 0, 0.0f), 0.027f, 1e-7f);
    FEQ(o.base_fuel_mg, 27.0f);
    FEQ(o.clt_coef, 1.0f);

    /* setTestFuelCrankingTable(4000): flat 4000 mg, column 0 doubled, column 1 x1.3 */
    for (j = 0; j < 4; j++) {
        for (i = 0; i < 8; i++) {
            cyc[j * 8 + i] = 4000.0f;
        }
        cyc[j * 8] = 4000.0f * 2.0f;
        cyc[j * 8 + 1] = 4000.0f * 1.3f;
    }
    c.cycle_fuel = cyc;

    /* misc.testFuelMap: a failed coolant sensor reads 0 C in the table and 20 C for the multiplier */
    FNEAR(ce_crank_fuel3(&c, &o, 2.0f, 0u, 0, 0.0f, 0, 0, 0.0f, 0, 0.0f), 12.4f, EPS4D);
    FNEAR(ce_crank_fuel3(&c, &o, 2.0f, 4u, 1, 0.0f, 0, 0, 0.0f, 0, 0.0f), 7.7333f, EPS4D);
    FNEAR(ce_crank_fuel3(&c, &o, 2.0f, 15u, 1, 8.0f, 0, 0, 0.0f, 0, 0.0f), 7.0f, 1e-4f * 4.0f);
    FNEAR(ce_crank_fuel3(&c, &o, 2.0f, 0u, 1, 70.0f, 0, 0, 0.0f, 0, 0.0f), 8.0f, 1e-4f * 4.0f);
    FNEAR(ce_crank_fuel3(&c, &o, 2.0f, 50u, 1, 70.0f, 0, 0, 0.0f, 0, 0.0f), 4.0f, 1e-4f * 4.0f);

    /* FuelMath.getCycleFuelMassTest: crankingTpsCoef 1..8, table 6000 mg, TPS 35 */
    for (i = 0; i < 8; i++) {
        tps[i] = (float)(i + 1);
    }
    c.tps_coef = tps;
    for (j = 0; j < 4; j++) {
        for (i = 0; i < 8; i++) {
            cyc[j * 8 + i] = 6000.0f;
        }
        cyc[j * 8] = 12000.0f;
        cyc[j * 8 + 1] = 6000.0f * 1.3f;
    }
    /* running math as the base: the passed base mass */
    c.use_running_math = 1;
    FNEAR(ce_crank_fuel3(&c, &o, 0.171f / (1.0f * 3.428f), 5u, 1, 90.0f, 0, 0, 0.0f, 1, 35.0f),
          0.171f, 0.001f);
    c.use_running_math = 0;
    FNEAR(ce_crank_fuel3(&c, &o, 0.05f, 5u, 1, 90.0f, 0, 0, 0.0f, 1, 35.0f), 20.571f, 0.001f);
    FNEAR(o.clt_coef, 1.0f, 0.001f);
    FNEAR(o.tps_coef, 3.428f, 0.001f);
    FNEAR(ce_crank_fuel3(&c, &o, 0.05f, 15u, 1, 90.0f, 0, 0, 0.0f, 1, 35.0f), 20.571f, 0.001f);
    /* a failed TPS does not correct */
    FNEAR(ce_crank_fuel3(&c, &o, 0.05f, 25u, 1, 90.0f, 0, 0, 0.0f, 0, 0.0f), 6.0f, 0.001f);
    FNEAR(o.tps_coef, 1.0f, 0.001f);

    /* FuelMath.crankingFlexFallbackToCurve: the base passes straight through */
    ce_crank_cfg_defaults(&c);
    c.use_running_math = 1;
    for (i = 0; i < 8; i++) {
        coef[i] = 2.0f;
    }
    c.clt_coef = coef;
    c.flex_cranking = 0;
    FNEAR(ce_crank_fuel3(&c, &o, 1.0f, 0u, 1, 20.0f, 1, 1, 85.0f, 0, 0.0f), 2.0f, EPS4D);
    c.flex_cranking = 1;
    FNEAR(ce_crank_fuel3(&c, &o, 1.0f, 0u, 1, 20.0f, 0, 0, 0.0f, 0, 0.0f), 2.0f, EPS4D);

    /* FuelMath.crankingFlex2dTable */
    {
        static const float row[4] = { 2.0f, 2.5f, 3.5f, 5.0f };
        for (j = 0; j < 4; j++) {
            for (i = 0; i < 8; i++) {
                flex[j * 8 + i] = (p_u8)(row[j] / 0.02f + 0.5f);
            }
        }
    }
    c.flex_bins = eth;
    c.flex_table = flex;
    FNEAR(ce_crank_fuel3(&c, &o, 1.0f, 0u, 1, 20.0f, 1, 1, 0.0f, 0, 0.0f), 2.0f, EPS4D);
    FNEAR(ce_crank_fuel3(&c, &o, 1.0f, 0u, 1, 20.0f, 1, 1, 35.0f, 0, 0.0f), 2.5f, EPS4D);
    FNEAR(ce_crank_fuel3(&c, &o, 1.0f, 0u, 1, 20.0f, 1, 1, 100.0f, 0, 0.0f), 5.0f, EPS4D);
    FNEAR(ce_crank_fuel3(&c, &o, 1.0f, 0u, 1, 20.0f, 1, 1, 50.0f, 0, 0.0f), 3.0f, EPS4D);
    /* a failed flex sensor reads 50 % E */
    FNEAR(ce_crank_fuel3(&c, &o, 1.0f, 0u, 1, 20.0f, 1, 0, 0.0f, 0, 0.0f), 3.0f, EPS4D);

    /* warnings */
    for (i = 0; i < 8; i++) {
        coef[i] = 0.0f;
    }
    c.flex_cranking = 0;
    (void)ce_crank_fuel3(&c, &o, 1.0f, 0u, 1, 20.0f, 0, 0, 0.0f, 0, 0.0f);
    TRUE_(o.warn_zero_mult);
    FALSE_(o.warn_zero_fuel);               /* already warned for the more specific problem */
    for (i = 0; i < 8; i++) {
        coef[i] = 1.0f;
    }
    (void)ce_crank_fuel3(&c, &o, 0.0f, 0u, 1, 20.0f, 0, 0, 0.0f, 0, 0.0f);
    FALSE_(o.warn_zero_mult);
    TRUE_(o.warn_zero_fuel);
}

/* ================================================================ defaults */
static void default_tests(void)
{
    ce_accel_cfg c;
    ce_crank_cfg k;
    float b[8];
    int i;

    ce_accel_cfg_defaults(&c);
    EQ(c.mode, CE_AE_MODE_MS_ADDER);
    EQ(c.lookback, 0);
    FEQ(c.threshold, 40.0f);
    FEQ(c.fraction_divisor, 1.0f);
    EQ(c.fraction_period, 0);
    FEQ(c.cranking_rpm, 550.0f);
    /* setLinearCurve(0, 100, 10) */
    ce_pr_linear_curve(b, 8, 0.0f, 100.0f, 10.0f);
    for (i = 0; i < 8; i++) {
        EXACT(c.tps_from_bins[i], b[i]);
        EXACT(c.tps_to_bins[i], b[i]);
    }
    /* the Mazda NB table: the 100 % row 37 35 32 28 23 17 10 0 */
    FEQ(c.tps_table[7 * 8], 37.0f);
    FEQ(c.tps_table[7 * 8 + 6], 10.0f);
    FEQ(c.tps_table[2 * 8 + 1], 10.0f);
    /* setRpmTableBin on a <1,50> channel, setLinearCurve(1, 1) on a <50,1> one */
    ce_pr_rpm_bin(b, 4);
    for (i = 0; i < 4; i++) {
        EQ(c.corr_bins[i], (int)ce_f2i_round(b[i] / 50.0f));
        EQ(c.blend_bins[i], c.corr_bins[i]);
        EQ(c.corr_values[i], 50);
        EQ(c.blend_values[i], 50);
    }
    ce_pr_linear_curve(b, 8, -40.0f, 100.0f, 1.0f);
    for (i = 0; i < 8; i++) {
        EQ(c.flex.clt_bins[i], (int)b[i]);
    }
    ce_pr_linear_curve(b, 8, 0.0f, 100.0f, 1.0f);
    for (i = 0; i < 8; i++) {
        EQ(c.flex.eth_bins[i], (int)b[i]);
    }
    for (i = 0; i < 64; i++) {
        EQ(c.flex_ae_mult[i], 50);
    }
    TRUE_(c.flex.enabled == 0);

    ce_crank_cfg_defaults(&k);
    ce_pr_linear_curve(b, 4, 0.0f, 60.0f, 1.0f);
    for (i = 0; i < 4; i++) {
        EQ(k.cycle_clt_bins[i], (int)b[i]);
    }
    for (i = 0; i < 8; i++) {
        FEQ(k.cycle_bins[i], (float)(i + 1));
    }
    for (i = 0; i < 32; i++) {
        FEQ(k.cycle_fuel[i], 27.0f);
    }
    ce_pr_linear_curve(b, 8, 0.0f, 100.0f, 1.0f);
    for (i = 0; i < 8; i++) {
        EXACT(k.tps_bins[i], b[i]);
        FEQ(k.tps_coef[i], 1.0f);
    }
    /* the coolant curve scaled x 50 and rounded */
    for (i = 0; i < 8; i++) {
        int j;
        for (j = 0; j < 4; j++) {
            EQ(k.flex_table[j * 8 + i], (int)ce_f2i_round(k.clt_coef[i] * 50.0f));
        }
    }
}

/* the tune's settings (step 8): the factory tune's accel area is the library's defaults, as the storage holds them, and the views of
   the tune give the library the same numbers (the detector's table, the cranking fuel) */
static void tune_tests(void)
{
    static ce_cfg tune;
    ce_accel_cfg lib, tv;
    ce_crank_cfg klib, ktv;
    ce_accel al, at;
    ce_crank_out o1, o2;
    int i;
    float f1, f2;

    ce_cfg_defaults(&tune);
    ce_accel_cfg_defaults(&lib);
    ce_crank_cfg_defaults(&klib);
    ce_accel_view(&tv, &ktv, &tune);
    EQ(tv.mode, lib.mode);
    EQ(tv.lookback, lib.lookback);
    FEQ(tv.threshold, lib.threshold);
    FEQ(tv.decel_threshold, lib.decel_threshold);
    FEQ(tv.decel_mult, lib.decel_mult);
    EQ(tv.fraction_period, lib.fraction_period);
    FEQ(tv.fraction_divisor, lib.fraction_divisor);
    /* cranking.rpm is page 1's crank_rpm (cefi's own default, not rusEFI's 550): the library's value follows it */
    FEQ(tv.cranking_rpm, (float)tune.crank_rpm);
    lib.cranking_rpm = tv.cranking_rpm;
    for (i = 0; i < CE_AE_TPS_TABLE * CE_AE_TPS_TABLE; i++)
        FEQ(tv.tps_table[i], lib.tps_table[i]);
    for (i = 0; i < CE_AE_TPS_TABLE; i++) {
        FEQ(tv.tps_from_bins[i], lib.tps_from_bins[i]);
        FEQ(tv.tps_to_bins[i], lib.tps_to_bins[i]);
        EQ(tv.flex.clt_bins[i], lib.flex.clt_bins[i]);
        EQ(tv.flex.eth_bins[i], lib.flex.eth_bins[i]);
    }
    for (i = 0; i < CE_AE_CORR_N; i++) {
        EQ(tv.corr_bins[i], lib.corr_bins[i]);
        EQ(tv.corr_values[i], lib.corr_values[i]);
        EQ(tv.blend_bins[i], lib.blend_bins[i]);
        EQ(tv.blend_values[i], lib.blend_values[i]);
    }
    for (i = 0; i < 64; i++)
        EQ(tv.flex_ae_mult[i], lib.flex_ae_mult[i]);
    EQ(ktv.use_running_math, klib.use_running_math);
    EQ(ktv.flex_cranking, klib.flex_cranking);
    for (i = 0; i < CE_CRANK_CURVE_N; i++) {
        FEQ(ktv.cycle_bins[i], klib.cycle_bins[i]);
        FEQ(ktv.clt_bins[i], klib.clt_bins[i]);
        FEQ(ktv.clt_coef[i], klib.clt_coef[i]);
        FEQ(ktv.tps_bins[i], klib.tps_bins[i]);
        FEQ(ktv.tps_coef[i], klib.tps_coef[i]);
    }
    for (i = 0; i < CE_CRANK_CYCLE_CLT_N; i++) {
        EQ(ktv.cycle_clt_bins[i], klib.cycle_clt_bins[i]);
        EQ(ktv.flex_bins[i], klib.flex_bins[i]);
    }
    for (i = 0; i < CE_CRANK_CYCLE_CLT_N * CE_CRANK_CURVE_N; i++) {
        FEQ(ktv.cycle_fuel[i], klib.cycle_fuel[i]);
        EQ(ktv.flex_table[i], klib.flex_table[i]);
    }
    /* the same cranking fuel from both, over cycles and temperatures */
    for (i = 0; i < 12; i++) {
        f1 = ce_crank_fuel3(&klib, &o1, 10.0f, (p_u32)i, 1, (float)(i * 12 - 20), 0, 0, 0.0f, 1, (float)(i * 8));
        f2 = ce_crank_fuel3(&ktv, &o2, 10.0f, (p_u32)i, 1, (float)(i * 12 - 20), 0, 0, 0.0f, 1, (float)(i * 8));
        FEQ(f1, f2);
    }
    /* the same enrichment from both detectors on a throttle ramp */
    ce_accel_init(&al);
    ce_accel_init(&at);
    {
        ce_accel_in in;

        memset(&in, 0, sizeof(in));
        in.running = 1;
        in.rpm = 3000.0f;
        lib.lookback = 4;
        tune.tpsAccelLookback = 4;
        ce_accel_view(&tv, &ktv, &tune);
        (void)ce_accel_configure(&al, &lib);
        (void)ce_accel_configure(&at, &tv);
        for (i = 0; i < 40; i++) {
            float tps = (float)(i < 10 ? 0 : (i - 10) * 3);

            ce_accel_on_new_value(&al, &lib, tps);
            ce_accel_on_new_value(&at, &tv, tps);
            in.now_us = (p_u32)(i * 50000);
            FEQ(ce_accel_tps_enrichment(&al, &lib, &in), ce_accel_tps_enrichment(&at, &tv, &in));
        }
    }
}

void test_accel(void)
{
    detector_tests();
    flex_tests();
    lua_tests();
    pmap_tests();
    crank_tests();
    default_tests();
    tune_tests();
}
