/* test_prot.c - the protection, launch, traction, nitrous, antilag, DFCO and LTFT
 * libraries translated from rusEFI (ce_prot.c, ce_limp.c, ce_launch.c, ce_dfco.c,
 * ce_ltft.c), checked with rusEFI's own unit tests (rusefi/rusefi 4185dc5,
 * unit_tests/tests/...) translated with their expected values:
 *   test_limp.cpp                    limp.* (the lambda monitor, the trigger-mode
 *                                    phase rule and the engine's fuel math are not
 *                                    ported: their inputs are the caller's)
 *   launch/test_spark_skip_ratio.cpp, test_ignition_angle_advance.cpp,
 *   test_rpm_condition.cpp, test_retard_threshold_rpm.cpp   (launch_suites)
 *   nitrous_control/test_nitrous_ignition_retard.cpp, shift_torque_reduction/
 *   test_shift_torque_reduction_angle_advance.cpp   (launch_suites)
 *   ignition_injection/test_fuelCut.cpp fuelCut.coasting   (coasting_tests)
 *   test_launch.cpp                  LaunchControl.* (TpsCondition, VSSCondition,
 *                                    InvalidVehicleSpeed..., RPMCondition,
 *                                    SwitchInputCondition, CombinedCondition,
 *                                    CompleteRun, hardSkip)
 *   launch/test_launch_rpm_threshold.cpp   launchRpmThreshold.*
 *   launch/test_launch_target_skip_ratio.cpp  TractionSparkSkip.* and the
 *                                    LaunchTargetSkipRatioTest ratios
 *   nitrous_control/ (all)          arming, rpm / speed / tps / clt / map / afr
 *                                    conditions, fuel adder
 *   shift_torque_reduction/ (most)   time condition, flat shift condition, spark skip
 *                                    ratio, invalid axis payload
 *   actuators/test_antilag.cpp       Actuators.AntiLag*, timeouts
 *   ignition_injection/test_fuelCut.cpp  StateAwareDfco.* (the parts that do not need
 *                                    the engine state machine itself)
 *   controllers/test_long_term_fuel_trim.cpp  LTFT.testLearning, pausedDuringTwoStepLaunch,
 *                                    testSlowCallbackLoadError
 * Tolerances are rusEFI's; ASSERT_FLOAT_EQ is a 4-ULP comparison. The
 * results' bits go into the digest. */
#include <string.h>
#include "t.h"
#include "ce_limp.h"
#include "ce_launch.h"
#include "ce_dfco.h"
#include "ce_ltft.h"
#include "ce_fmath.h"
#include "fx_prot.h"

#define BITS_OK (sizeof(float) == 4 && sizeof(p_u32) == 4)

static void mix_f(float f)
{
    p_u32 u = 0;
    if (BITS_OK) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static void fnear(float got, float want, float tol, const char *what, int line)
{
    mix_f(got);
    t_check(ce_fabs(got - want) <= tol, what, __FILE__, line);
}

/* gtest's sign-magnitude to biased conversion of a float's bits */
static p_u32 biased_bits(float f)
{
    p_u32 u = 0;
    memcpy(&u, &f, 4);
    return (u & 0x80000000u) ? (0u - u) : (u | 0x80000000u);
}

/* ASSERT_FLOAT_EQ: within 4 ULPs (NaN never equal) */
static void feq(float got, float want, const char *what, int line)
{
    p_bool ok = 0;
    mix_f(got);
    if (BITS_OK && !ce_fisnan(got) && !ce_fisnan(want)) {
        p_u32 a = biased_bits(got), b = biased_bits(want);
        p_u32 d = (a >= b) ? (a - b) : (b - a);
        ok = (d <= 4u);
    }
    t_check(ok, what, __FILE__, line);
}

#define FNEAR(g, w, tol) fnear((g), (w), (tol), #g, __LINE__)
#define FEQ(g, w) feq((g), (w), #g, __LINE__)
#define TRUE_(c) t_check((c) ? 1 : 0, #c, __FILE__, __LINE__)
#define FALSE_(c) t_check((c) ? 0 : 1, "!(" #c ")", __FILE__, __LINE__)

/* ================================================================================ limp */
typedef struct lm {
    ce_limp_cfg c;
    ce_limp l;
    ce_limp_in in;
} lm;

static void lm_init(lm *m)
{
    ce_limp_cfg_defaults(&m->c);
    ce_limp_init(&m->l);
    memset(&m->in, 0, sizeof(m->in));
    m->in.ignition_on = 1;
    m->in.phase_synced = 1;
    m->in.intent = 0.0f;
}

static void lm_up(lm *m, float rpm, p_u32 now)
{
    m->in.rpm = rpm;
    m->in.now_us = now;
    ce_limp_update(&m->l, &m->c, &m->in);
}

static int inj_reason(const lm *m)
{
    int r;
    (void)ce_limp_allow_injection(&m->l, &r);
    return r;
}

static int ign_reason(const lm *m)
{
    int r;
    (void)ce_limp_allow_ignition(&m->l, &r);
    return r;
}

#define INJ(m) ce_limp_allow_injection(&(m)->l, 0)
#define IGN(m) ce_limp_allow_ignition(&(m)->l, 0)

/* getInjectorDutyCycle for IM_SEQUENTIAL (one injection per cycle per injector) */
static float duty(float rpm, float dur_ms)
{
    return 100.0f * dur_ms / (120000.0f / rpm);
}

static void limp_basic(void)
{
    lm m;
    /* testFatalError */
    lm_init(&m);
    TRUE_(ce_limp_allow_etb(&m.l, 0));
    TRUE_(IGN(&m));
    TRUE_(INJ(&m));
    TRUE_(ce_limp_allow_trigger(&m.l));
    ce_limp_fatal_error(&m.l);
    FALSE_(ce_limp_allow_etb(&m.l, 0));
    FALSE_(IGN(&m));
    FALSE_(INJ(&m));
    FALSE_(ce_limp_allow_trigger(&m.l));
    EQ(inj_reason(&m), CE_CLR_FATAL);

    /* revLimit */
    lm_init(&m);
    m.c.rpm_hard_limit = 2500.0f;
    lm_up(&m, 2000.0f, 0);
    TRUE_(IGN(&m));
    TRUE_(INJ(&m));
    lm_up(&m, 3000.0f, 0);
    FALSE_(IGN(&m));
    FALSE_(INJ(&m));
    EQ(inj_reason(&m), CE_CLR_HARD_LIMIT);
    lm_up(&m, 2000.0f, 0);
    TRUE_(IGN(&m));
    TRUE_(INJ(&m));

    /* revLimitCltBased */
    lm_init(&m);
    m.c.rpm_hard_limit = 2500.0f;
    m.c.use_clt_rpm_limit = 1;
    m.c.clt_limit_bins[0] = 10.0f; m.c.clt_limit_bins[1] = 20.0f;
    m.c.clt_limit_bins[2] = 30.0f; m.c.clt_limit_bins[3] = 40.0f;
    m.c.clt_limit_rpm[0] = 1000.0f; m.c.clt_limit_rpm[1] = 2000.0f;
    m.c.clt_limit_rpm[2] = 3000.0f; m.c.clt_limit_rpm[3] = 4000.0f;
    m.in.clt_valid = 1;
    m.in.clt = 10.0f;
    lm_up(&m, 900.0f, 0);
    TRUE_(IGN(&m)); TRUE_(INJ(&m));
    lm_up(&m, 1100.0f, 0);
    FALSE_(IGN(&m)); FALSE_(INJ(&m));
    lm_up(&m, 900.0f, 0);
    TRUE_(IGN(&m)); TRUE_(INJ(&m));
    m.in.clt = 35.0f;
    lm_up(&m, 3400.0f, 0);
    TRUE_(IGN(&m)); TRUE_(INJ(&m));
    lm_up(&m, 3600.0f, 0);
    FALSE_(IGN(&m)); FALSE_(INJ(&m));
    lm_up(&m, 3400.0f, 0);
    TRUE_(IGN(&m)); TRUE_(INJ(&m));

    /* revHardLimitHyst */
    lm_init(&m);
    m.c.rpm_hard_limit = 2500.0f;
    m.c.rpm_hard_limit_hyst = 200.0f;
    lm_up(&m, 2500.0f, 0);
    TRUE_(IGN(&m)); TRUE_(INJ(&m));
    lm_up(&m, 2501.0f, 0);
    FALSE_(IGN(&m)); FALSE_(INJ(&m));
    lm_up(&m, 2300.0f, 0);
    FALSE_(IGN(&m)); FALSE_(INJ(&m));
    lm_up(&m, 2299.0f, 0);
    TRUE_(IGN(&m)); TRUE_(INJ(&m));

    /* revSoftLimit: the limiter's timing retard and fuel correction (the engine's
       fuel and ignition sums are not part of the library) */
    lm_init(&m);
    m.c.rpm_hard_limit = 2500.0f;
    m.c.rpm_hard_limit_hyst = 200.0f;
    m.c.soft_limit_retard = 10.0f;
    m.c.soft_limit_fuel_added = 20.0f;
    lm_up(&m, 2300.0f, 0);
    FEQ(ce_limp_timing_retard(&m.l, &m.c), 0.0f);
    FEQ(ce_limp_fuel_correction(&m.l, &m.c), 1.0f);
    lm_up(&m, 2500.0f, 0);
    FEQ(ce_limp_timing_retard(&m.l, &m.c), 10.0f);
    FEQ(ce_limp_fuel_correction(&m.l, &m.c), 1.2f);
    lm_up(&m, 2400.0f, 0);
    FEQ(ce_limp_timing_retard(&m.l, &m.c), 5.0f);
    FEQ(ce_limp_fuel_correction(&m.l, &m.c), 1.1f);
    /* cut flags off: no soft limit effects (getLimitingTimingRetard / FuelCorrection) */
    m.c.cut_spark_on_hard_limit = 0;
    m.c.cut_fuel_on_hard_limit = 0;
    FEQ(ce_limp_timing_retard(&m.l, &m.c), 0.0f);
    FEQ(ce_limp_fuel_correction(&m.l, &m.c), 1.0f);
}

static void limp_boost(void)
{
    lm m;
    /* boostCut */
    lm_init(&m);
    m.c.boost_cut_pressure = 100.0f;
    m.c.boost_cut_hyst = 20.0f;
    m.in.map_valid = 1;
    m.in.map = 80.0f;
    lm_up(&m, 1000.0f, 0);
    TRUE_(INJ(&m));
    m.in.map = 105.0f;
    lm_up(&m, 1000.0f, 0);
    FALSE_(INJ(&m));
    m.in.map = 95.0f;
    lm_up(&m, 1000.0f, 0);
    FALSE_(INJ(&m));
    m.in.map = 79.0f;
    lm_up(&m, 1000.0f, 0);
    TRUE_(INJ(&m));
    /* threshold of 0 means never boost cut */
    m.c.boost_cut_pressure = 0.0f;
    m.in.map = 500.0f;
    lm_up(&m, 1000.0f, 0);
    TRUE_(INJ(&m));

    /* BoostFuelCutRemainsActiveWhenMapSensorFails */
    lm_init(&m);
    m.c.boost_cut_pressure = 180.0f;
    m.c.boost_cut_hyst = 20.0f;
    m.in.map_valid = 1;
    m.in.map = 200.0f;
    lm_up(&m, 2000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_BOOST_CUT);
    m.in.map_valid = 0;
    lm_up(&m, 2000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_BOOST_CUT);
    m.in.map_valid = 1;
    m.in.map = 150.0f;
    lm_up(&m, 2000.0f, 0);
    TRUE_(INJ(&m));

    /* boostCutUint8Overflow */
    lm_init(&m);
    m.c.boost_cut_pressure = 1500.0f;
    m.c.boost_cut_hyst = 20.0f;
    m.in.map_valid = 1;
    m.in.map = 80.0f;
    lm_up(&m, 1000.0f, 0);
    TRUE_(INJ(&m));
    m.in.map = 1600.0f;
    lm_up(&m, 1000.0f, 0);
    FALSE_(INJ(&m));
    m.in.map = 1495.0f;
    lm_up(&m, 1000.0f, 0);
    FALSE_(INJ(&m));
    m.in.map = 79.0f;
    lm_up(&m, 1000.0f, 0);
    TRUE_(INJ(&m));
}

/* the engine started at start_us: secs_since_start for the update at now */
static void oil_up(lm *m, float rpm, p_u32 start_us, p_u32 now)
{
    m->in.running = rpm > 0.0f;
    m->in.secs_since_start = (float)(now - start_us) / 1000000.0f;
    lm_up(m, rpm, now);
}

static void limp_oil(void)
{
    lm m;
    p_u32 now;
    int i;

    /* zeroLowOilDelayDoesNotCutWithHealthyPressure */
    lm_init(&m);
    m.c.min_oil_after_start = 0.0f;
    m.c.enable_oil_protect = 1;
    m.c.min_oil_timeout = 0.0f;
    for (i = 0; i < CE_LIMP_OILMIN_N; i++) { m.c.min_oil_values[i] = 100.0f; }
    for (i = 0; i < CE_LIMP_OILMAX_N; i++) { m.c.max_oil_values[i] = 0.0f; }
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 200.0f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    m.c.min_oil_timeout = 0.1f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    m.c.min_oil_timeout = 0.0f;
    m.in.oil = 50.0f;
    oil_up(&m, 1000.0f, 0, 0);
    EQ(inj_reason(&m), CE_CLR_OIL_PRESSURE);

    /* zeroHighOilDelayDoesNotCutWithHealthyPressure */
    lm_init(&m);
    m.c.min_oil_after_start = 0.0f;
    m.c.enable_oil_protect = 0;
    m.c.max_oil_timeout = 0.0f;
    for (i = 0; i < CE_LIMP_OILMAX_N; i++) { m.c.max_oil_values[i] = 500.0f; }
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 200.0f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    m.c.max_oil_timeout = 0.1f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    m.c.max_oil_timeout = 0.0f;
    m.in.oil = 600.0f;
    oil_up(&m, 1000.0f, 0, 0);
    EQ(inj_reason(&m), CE_CLR_OIL_PRESSURE);

    /* zeroInjectorDutyDelayDoesNotCutBelowBothLimits */
    lm_init(&m);
    m.c.inj_duty_instant = 95.0f;
    m.c.inj_duty_sustained = 85.0f;
    m.c.inj_duty_sustained_timeout = 0.0f;
    FNEAR(duty(3000.0f, 12.0f), 30.0f, 0.01f);
    m.in.inj_duty = duty(3000.0f, 12.0f);
    lm_up(&m, 3000.0f, 0);
    TRUE_(INJ(&m));
    FNEAR(duty(3000.0f, 36.0f), 90.0f, 0.01f);
    m.in.inj_duty = duty(3000.0f, 36.0f);
    lm_up(&m, 3000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_INJ_DUTY);

    /* oilPressureStartupFailureCase */
    lm_init(&m);
    m.c.min_oil_after_start = 200.0f;
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 50.0f;
    now = 1000000u;             /* engine start */
    oil_up(&m, 1000.0f, now, now);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 1000000u, now + 4500000u);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 1000000u, now + 5500000u);
    FALSE_(INJ(&m));
    m.in.oil = 250.0f;
    oil_up(&m, 1000.0f, 1000000u, now + 5500000u);
    FALSE_(INJ(&m));

    /* oilPressureStartupEnableProtect (the after-start cut does not need the setting) */
    lm_init(&m);
    m.c.min_oil_after_start = 200.0f;
    m.c.enable_oil_protect = 0;
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 50.0f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 5500000u);
    FALSE_(INJ(&m));

    /* oilPressureStartupSuccessCase */
    lm_init(&m);
    m.c.enable_oil_protect = 1;
    m.c.min_oil_after_start = 200.0f;
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 50.0f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 4500000u);
    TRUE_(INJ(&m));
    m.in.oil = 250.0f;
    oil_up(&m, 1000.0f, 0, 4500000u);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 5500000u);
    TRUE_(INJ(&m));
    m.in.oil = 10.0f;
    /* the table values are 0 here: running protection has nothing to compare */
    oil_up(&m, 1000.0f, 0, 15500000u);
    TRUE_(INJ(&m));

    /* oilPressureRunning */
    lm_init(&m);
    m.c.enable_oil_protect = 1;
    m.c.min_oil_timeout = 1.0f;
    for (i = 0; i < CE_LIMP_OILMIN_N; i++) { m.c.min_oil_values[i] = 100.0f; }
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 110.0f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    now = 60000000u;
    oil_up(&m, 1000.0f, 0, now);
    TRUE_(INJ(&m));
    m.in.oil = 90.0f;
    now += 900000u;
    oil_up(&m, 1000.0f, 0, now);
    TRUE_(INJ(&m));
    now += 1000000u;
    oil_up(&m, 1000.0f, 0, now);
    FALSE_(INJ(&m));
    m.in.oil = 110.0f;
    oil_up(&m, 1000.0f, 0, now);
    TRUE_(INJ(&m));

    /* oilPressureRunningCheckDuringAfterStartWindow (#9879) */
    lm_init(&m);
    m.c.min_oil_after_start = 50.0f;
    m.c.enable_oil_protect = 1;
    m.c.min_oil_timeout = 1.0f;
    for (i = 0; i < CE_LIMP_OILMIN_N; i++) { m.c.min_oil_values[i] = 75.0f; }
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 60.0f;
    oil_up(&m, 0.0f, 0, 0);
    TRUE_(INJ(&m));
    now = 0;
    oil_up(&m, 1000.0f, now, now);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 900000u);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 2000000u);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 4900000u);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 5800000u);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 6100000u);
    FALSE_(INJ(&m));
    EQ(inj_reason(&m), CE_CLR_OIL_PRESSURE);

    /* oilPressureMaxLimit */
    lm_init(&m);
    m.c.max_oil_values[0] = 200.0f; m.c.max_oil_values[1] = 200.0f;
    m.c.max_oil_values[2] = 800.0f; m.c.max_oil_values[3] = 800.0f;
    m.c.max_oil_bins[0] = 700.0f; m.c.max_oil_bins[1] = 800.0f;
    m.c.max_oil_bins[2] = 3800.0f; m.c.max_oil_bins[3] = 7000.0f;
    m.c.max_oil_timeout = 1.0f;
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 300.0f;
    oil_up(&m, 4000.0f, 0, 0);
    TRUE_(INJ(&m));
    now = 5000000u;
    oil_up(&m, 4000.0f, 0, now);
    TRUE_(INJ(&m));
    now += 900000u;
    oil_up(&m, 800.0f, 0, now);
    TRUE_(INJ(&m));
    now += 1000000u;
    oil_up(&m, 800.0f, 0, now);
    FALSE_(INJ(&m));
    m.in.oil = 110.0f;
    oil_up(&m, 800.0f, 0, now);
    TRUE_(INJ(&m));

    /* highOilPressureTimeoutAlreadyExpiredAtEngineStart */
    lm_init(&m);
    m.c.max_oil_timeout = 1.0f;
    for (i = 0; i < CE_LIMP_OILMAX_N; i++) { m.c.max_oil_values[i] = 500.0f; }
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 0.0f;
    oil_up(&m, 0.0f, 0, 0);
    now = 10000000u;
    oil_up(&m, 0.0f, 0, now);
    m.in.oil = 600.0f;
    oil_up(&m, 1000.0f, now, now);
    TRUE_(INJ(&m));
    m.in.oil = 400.0f;
    oil_up(&m, 1000.0f, now, now);
    TRUE_(INJ(&m));
    m.in.oil = 600.0f;
    now += 900000u;
    oil_up(&m, 1000.0f, now - 900000u, now);
    TRUE_(INJ(&m));
    now += 200000u;
    oil_up(&m, 1000.0f, now - 1100000u, now);
    EQ(inj_reason(&m), CE_CLR_OIL_PRESSURE);

    /* highOilPressureTimeoutStartsAtFirstRunningSample */
    lm_init(&m);
    m.c.max_oil_timeout = 1.0f;
    for (i = 0; i < CE_LIMP_OILMAX_N; i++) { m.c.max_oil_values[i] = 500.0f; }
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 600.0f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 900000u);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 1100000u);
    EQ(inj_reason(&m), CE_CLR_OIL_PRESSURE);

    /* failedOilPressureSensorDoesNotCutFuelAfterStart */
    lm_init(&m);
    m.c.min_oil_after_start = 100.0f;
    m.in.oil_present = 1; m.in.oil_valid = 0;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 6000000u);
    TRUE_(INJ(&m));
    m.in.oil_valid = 1; m.in.oil = 50.0f;
    oil_up(&m, 1000.0f, 0, 6000000u);
    TRUE_(INJ(&m));

    /* oilPressureSensorFailingDuringAfterStartWindowDoesNotCutFuel */
    lm_init(&m);
    m.c.min_oil_after_start = 100.0f;
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 50.0f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    m.in.oil_valid = 0;
    oil_up(&m, 1000.0f, 0, 3000000u);
    oil_up(&m, 1000.0f, 0, 6000000u);
    TRUE_(INJ(&m));

    /* noOilPressureAfterStartCutStaysUntilEngineStops */
    lm_init(&m);
    m.c.min_oil_after_start = 100.0f;
    m.in.oil_present = 1; m.in.oil_valid = 1; m.in.oil = 50.0f;
    oil_up(&m, 1000.0f, 0, 0);
    TRUE_(INJ(&m));
    oil_up(&m, 1000.0f, 0, 6000000u);
    EQ(inj_reason(&m), CE_CLR_OIL_PRESSURE);
    m.in.oil = 200.0f;
    oil_up(&m, 1000.0f, 0, 6000000u);
    EQ(inj_reason(&m), CE_CLR_OIL_PRESSURE);
    m.in.oil_valid = 0;
    oil_up(&m, 1000.0f, 0, 6000000u);
    EQ(inj_reason(&m), CE_CLR_OIL_PRESSURE);
    oil_up(&m, 0.0f, 0, 6000000u);
    TRUE_(inj_reason(&m) != CE_CLR_OIL_PRESSURE);
}

static void limp_misc(void)
{
    lm m;
    p_u32 now;
    int i;

    /* gdiFuelCut */
    lm_init(&m);
    m.c.gdi_t_hold_tot = 3.0f;
    m.in.is_gdi = 1;
    m.in.inj_duration_ms = 1.8f;
    lm_up(&m, 1000.0f, 0);
    TRUE_(INJ(&m));
    m.in.inj_duration_ms = 3.1f;
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_GDI_LIMITS);

    /* noFiringUntilCamSyncOnSymmetricalCrank */
    lm_init(&m);
    m.in.phase_synced = 0;
    m.in.phase_sync_required = 1;
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_ENGINE_PHASE);
    EQ(ign_reason(&m), CE_CLR_ENGINE_PHASE);
    m.in.phase_synced = 1;
    lm_up(&m, 1000.0f, 0);
    TRUE_(INJ(&m));
    TRUE_(IGN(&m));

    /* settings, ignition switch, stop request (fuel only), flood clear, kick start, Lua */
    lm_init(&m);
    m.c.is_injection_enabled = 0;
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_SETTINGS);
    TRUE_(IGN(&m));
    lm_init(&m);
    m.in.ignition_on = 0;
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_IGNITION_OFF);
    EQ(ign_reason(&m), CE_CLR_IGNITION_OFF);
    lm_init(&m);
    m.in.engine_stop = 1;
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_STOP_REQUESTED);
    TRUE_(IGN(&m));
    lm_init(&m);
    m.c.cylinder_cleanup = 1;
    m.in.intent = 95.0f;
    lm_up(&m, 0.0f, 0);
    EQ(inj_reason(&m), CE_CLR_FLOOD_CLEAR);
    m.in.running = 1;
    lm_up(&m, 900.0f, 0);
    TRUE_(INJ(&m));
    lm_init(&m);
    m.c.kick_start_cranking = 1;
    lm_up(&m, 700.0f, 0);
    EQ(ign_reason(&m), CE_CLR_KICK_START);
    TRUE_(INJ(&m));
    lm_up(&m, 900.0f, 0);
    TRUE_(IGN(&m));
    lm_init(&m);
    m.in.lua_ign_cut = 1;
    m.in.lua_fuel_cut = 1;
    m.in.immobilizer_block = 1;
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_LUA);
    EQ(ign_reason(&m), CE_CLR_LUA);
    m.in.lua_ign_cut = 0;
    m.in.lua_fuel_cut = 0;
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_IMMOBILIZER);
    lm_init(&m);
    m.in.launch_fuel_cut = 1;
    m.in.launch_spark_cut = 1;
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_LAUNCH_CUT);
    EQ(ign_reason(&m), CE_CLR_LAUNCH_CUT);

    /* the ETB jam: fault rev limit of 1500 rpm, the jam latches */
    lm_init(&m);
    ce_limp_report_etb_jammed(&m.l);
    lm_up(&m, 2000.0f, 0);
    FALSE_(ce_limp_allow_etb(&m.l, 0));
    EQ(inj_reason(&m), CE_CLR_ETB_JAM_REVLIM);
    lm_up(&m, 1000.0f, 0);
    TRUE_(INJ(&m));
    /* a later, worse fault lowers the limit; a better one does not raise it */
    ce_limp_fatal_error(&m.l);
    EQ(inj_reason(&m), CE_CLR_FATAL);

    /* time since the last cut */
    lm_init(&m);
    lm_up(&m, 9000.0f, 1000000u);       /* over 7000: cut */
    FNEAR(ce_limp_time_since_cut(&m.l, 3000000u), 2.0f, 1e-4f);

    /* the cut warnings: boostCutWarning / checkCutWarningInterval */
    lm_init(&m);
    m.c.boost_cut_pressure = 100.0f;
    m.in.map_valid = 1;
    m.in.map = 110.0f;
    now = 5000000u;
    lm_up(&m, 1000.0f, now);
    EQ(inj_reason(&m), CE_CLR_BOOST_CUT);
    EQ(m.l.warn, CE_LIMPW_BOOST);
    {
        p_u32 first = now;
        now += 1u;
        lm_up(&m, 2000.0f, now);
        EQ(m.l.warn, 0u);
        now += 29999998u;
        lm_up(&m, 2000.0f, now);
        EQ(m.l.warn, 0u);
        now += 1u;                      /* the boundary is inclusive */
        lm_up(&m, 2000.0f, now);
        EQ(m.l.warn, CE_LIMPW_BOOST);
        EQ(now - first, 30000000u);
        now += 1u;
        lm_up(&m, 2000.0f, now);
        EQ(m.l.warn, 0u);
        now += 60000000u;
        lm_up(&m, 2000.0f, now);
        EQ(m.l.warn, CE_LIMPW_BOOST);
    }

    /* lambdaCutWarning, injectorDutyCutWarning, etbCutWarning */
    lm_init(&m);
    m.in.lambda_cut = 1;
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_LAMBDA);
    EQ(m.l.warn, CE_LIMPW_LEAN);
    lm_init(&m);
    m.c.inj_duty_instant = 90.0f;
    m.in.inj_duty = duty(1000.0f, 120.0f);
    lm_up(&m, 1000.0f, 0);
    EQ(inj_reason(&m), CE_CLR_INJ_DUTY);
    EQ(m.l.warn, CE_LIMPW_INJ_DUTY);
    lm_init(&m);
    ce_limp_report_etb_jammed(&m.l);
    lm_up(&m, 2000.0f, 0);
    EQ(m.l.warn, CE_LIMPW_ETB_JAM);

    /* cutWarningsShareTimer: one interval for all the cuts */
    lm_init(&m);
    m.c.boost_cut_pressure = 100.0f;
    m.c.boost_cut_hyst = 10.0f;
    m.in.map_valid = 1;
    m.in.map = 80.0f;
    now = 1000u;
    lm_up(&m, 1000.0f, now);
    TRUE_(INJ(&m));
    EQ(m.l.warn, 0u);
    m.in.map = 110.0f;
    lm_up(&m, 1000.0f, now);
    EQ(m.l.warn, CE_LIMPW_BOOST);
    now += 1000000u;                    /* recovery and a different cut: no new report */
    m.in.map = 80.0f;
    m.c.inj_duty_instant = 90.0f;
    m.in.inj_duty = duty(1000.0f, 120.0f);
    lm_up(&m, 1000.0f, now);
    EQ(inj_reason(&m), CE_CLR_INJ_DUTY);
    EQ(m.l.warn, 0u);
    now += 1000000u;
    m.in.inj_duty = 0.0f;
    m.in.lambda_cut = 1;
    lm_up(&m, 1000.0f, now);
    EQ(inj_reason(&m), CE_CLR_LAMBDA);
    EQ(m.l.warn, 0u);
    now += 1000000u;
    m.in.lambda_cut = 0;
    ce_limp_report_etb_jammed(&m.l);
    lm_up(&m, 2000.0f, now);
    EQ(inj_reason(&m), CE_CLR_ETB_JAM_REVLIM);
    EQ(m.l.warn, 0u);
    /* simultaneous faults: the latched jam is reported when eligible */
    m.in.map = 110.0f;
    m.in.inj_duty = duty(1000.0f, 120.0f);
    m.in.lambda_cut = 1;
    now += 26999999u;
    lm_up(&m, 2000.0f, now);
    EQ(m.l.warn, 0u);
    now += 1u;
    lm_up(&m, 2000.0f, now);
    EQ(m.l.warn, CE_LIMPW_ETB_JAM);     /* only the jam, the others share the timer */

    /* recoveredCutDoesNotReportAgain */
    lm_init(&m);
    m.c.boost_cut_pressure = 100.0f;
    m.c.boost_cut_hyst = 10.0f;
    m.in.map_valid = 1;
    m.in.map = 110.0f;
    now = 1000u;
    lm_up(&m, 1000.0f, now);
    EQ(m.l.warn, CE_LIMPW_BOOST);
    m.in.map = 80.0f;
    now += 30000000u;
    lm_up(&m, 1000.0f, now);
    TRUE_(INJ(&m));
    EQ(m.l.warn, 0u);
    m.in.map = 110.0f;
    lm_up(&m, 1000.0f, now);            /* the healthy update did not use the interval */
    EQ(inj_reason(&m), CE_CLR_BOOST_CUT);
    EQ(m.l.warn, CE_LIMPW_BOOST);

    /* defaults: rusEFI's setRpmTableBin for the oil pressure bins */
    ce_limp_cfg_defaults(&m.c);
    FEQ(m.c.max_oil_bins[0], 650.0f);
    FEQ(m.c.max_oil_bins[3], 7000.0f);
    for (i = 0; i < CE_LIMP_OILMIN_N; i++) {
        mix_f(m.c.min_oil_bins[i]);
    }
}

/* ================================================================================ launch */
typedef struct la {
    ce_launch_cfg c;
    ce_launch l;
    ce_launch_in in;
} la;

static void la_init(la *a)
{
    ce_launch_cfg_defaults(&a->c);
    ce_launch_init(&a->l);
    memset(&a->in, 0, sizeof(a->in));
}

static void launch_tests(void)
{
    la a;
    ce_spark_lim hard, soft;
    int i, skipped, prev, bad;

    /* TpsCondition */
    la_init(&a);
    a.c.tps_threshold = 10.0f;
    a.in.tps_valid = 0;
    FALSE_(ce_launch_inside_tps(&a.c, &a.in));
    a.in.tps_valid = 1; a.in.tps = 5.0f;
    FALSE_(ce_launch_inside_tps(&a.c, &a.in));
    a.in.tps = 20.0f;
    TRUE_(ce_launch_inside_tps(&a.c, &a.in));

    /* VSSCondition, ZeroVSSCondition, VSSConditionWithSwitch */
    la_init(&a);
    a.c.activation_mode = CE_LAUNCH_ALWAYS;
    a.c.speed_threshold = 30.0f;
    a.in.speed_valid = 1; a.in.speed = 10.0f;
    TRUE_(ce_launch_inside_speed(&a.c, &a.in));
    a.in.speed = 40.0f;
    FALSE_(ce_launch_inside_speed(&a.c, &a.in));
    a.c.speed_threshold = 0.0f;
    a.in.speed = 10.0f;
    TRUE_(ce_launch_inside_speed(&a.c, &a.in));

    /* RPMCondition (defaults: window 500) */
    la_init(&a);
    a.c.rpm = 3000;
    EQ(a.c.rpm_window, 500);
    EQ(ce_launch_rpm_condition(&a.c, 2499.0f), CE_LC_NOT_MET);
    EQ(ce_launch_rpm_condition(&a.c, 2500.0f), CE_LC_PRE_LAUNCH);
    EQ(ce_launch_rpm_condition(&a.c, 2900.0f), CE_LC_PRE_LAUNCH);
    EQ(ce_launch_rpm_condition(&a.c, 2999.0f), CE_LC_PRE_LAUNCH);
    EQ(ce_launch_rpm_condition(&a.c, 3000.0f), CE_LC_LAUNCH);
    EQ(ce_launch_rpm_condition(&a.c, 3100.0f), CE_LC_LAUNCH);

    /* SwitchInputCondition (the pin polarity is the caller's) */
    la_init(&a);
    a.c.activation_mode = CE_LAUNCH_ALWAYS;
    TRUE_(ce_launch_inside_switch(&a.c, &a.in));
    a.c.activation_mode = CE_LAUNCH_SWITCH;
    a.in.switch_pin = 1;
    TRUE_(ce_launch_inside_switch(&a.c, &a.in));
    a.in.switch_pin = 0;
    FALSE_(ce_launch_inside_switch(&a.c, &a.in));
    a.c.activation_mode = CE_LAUNCH_CLUTCH;
    a.in.clutch_down = 1;
    TRUE_(ce_launch_inside_switch(&a.c, &a.in));
    a.in.clutch_down = 0;
    FALSE_(ce_launch_inside_switch(&a.c, &a.in));
    a.c.activation_mode = CE_LAUNCH_BRAKE;
    a.in.brake = 1;
    TRUE_(ce_launch_inside_switch(&a.c, &a.in));
    a.c.activation_mode = CE_LAUNCH_LUA;
    a.in.lua = 1;
    TRUE_(ce_launch_inside_switch(&a.c, &a.in));
    a.in.lua = 0;
    FALSE_(ce_launch_inside_switch(&a.c, &a.in));

    /* CombinedCondition */
    la_init(&a);
    a.c.activation_mode = CE_LAUNCH_ALWAYS;
    a.c.rpm = 3000;
    a.c.tps_threshold = 10.0f;
    a.in.tps_valid = 1; a.in.tps = 20.0f;
    a.in.speed_valid = 1; a.in.speed = 10.0f;
    EQ(ce_launch_condition(&a.l, &a.c, &a.in, 1200.0f), CE_LC_NOT_MET);
    EQ(ce_launch_condition(&a.l, &a.c, &a.in, 3200.0f), CE_LC_LAUNCH);
    a.in.speed = 40.0f;
    EQ(ce_launch_condition(&a.l, &a.c, &a.in, 3200.0f), CE_LC_NOT_MET);

    /* InvalidVehicleSpeedDoesNotEnableLaunchSparkCut */
    la_init(&a);
    a.c.enabled = 1;
    a.c.activation_mode = CE_LAUNCH_ALWAYS;
    a.c.speed_threshold = 30.0f;
    a.c.tps_threshold = 20.0f;
    a.c.rpm = 3000;
    a.c.spark_cut_enable = 1;
    a.in.tps_valid = 1; a.in.tps = 50.0f;
    a.in.rpm = 3500.0f;
    a.in.speed_valid = 1; a.in.speed = 40.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    FALSE_(a.l.is_launch);
    FEQ(a.l.spark_skip_ratio, 0.0f);
    a.in.speed_valid = 0;
    ce_launch_update(&a.l, &a.c, &a.in);
    FALSE_(a.l.is_launch);
    FEQ(a.l.spark_skip_ratio, 0.0f);

    /* CompleteRun (setDefaultLaunchParameters) */
    la_init(&a);
    a.c.rpm = 4000;
    a.c.rpm_window = 500;
    a.c.spark_cut_enable = 1;
    a.c.fuel_cut_enable = 0;
    a.c.speed_threshold = 10.0f;
    a.c.fuel_adder_pct = 10.0f;
    a.c.smooth_retard = 1;
    a.c.activation_mode = CE_LAUNCH_ALWAYS;
    a.c.speed_threshold = 30.0f;
    a.c.rpm = 3000;
    a.c.tps_threshold = 10.0f;
    a.c.enabled = 1;
    a.in.tps_valid = 1; a.in.tps = 20.0f;
    a.in.speed_valid = 1; a.in.speed = 10.0f;
    a.in.rpm = 1200.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    FALSE_(ce_launch_spark_retard(&a.l, &a.c, a.in.rpm));
    FALSE_(ce_launch_fuel_retard(&a.l, &a.c, a.in.rpm));
    a.in.rpm = 3510.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    ce_launch_update(&a.l, &a.c, &a.in);
    TRUE_(ce_launch_spark_retard(&a.l, &a.c, a.in.rpm));
    FALSE_(ce_launch_fuel_retard(&a.l, &a.c, a.in.rpm));
    FEQ(ce_launch_fuel_coefficient(&a.l, &a.c), 1.1f);
    FEQ(a.l.spark_skip_ratio, 1.0f);
    a.in.speed = 40.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    FALSE_(ce_launch_spark_retard(&a.l, &a.c, a.in.rpm));
    FALSE_(ce_launch_fuel_retard(&a.l, &a.c, a.in.rpm));

    /* the pre-launch spark skip ramp: initial 20 % at the window start, 80 % at the
       corrections end (the formula of calculateSparkSkipRatio) */
    la_init(&a);
    a.c.enabled = 1;
    a.c.activation_mode = CE_LAUNCH_ALWAYS;
    a.c.speed_threshold = 0.0f;
    a.c.tps_threshold = 0.0f;
    a.c.rpm = 4000;
    a.c.rpm_window = 500;
    a.c.corrections_end_rpm = 100;
    a.c.initial_cut_pct = 20.0f;
    a.c.final_cut_pct = 80.0f;
    a.c.spark_cut_enable = 1;
    a.in.tps_valid = 1; a.in.tps = 5.0f;
    a.in.rpm = 3500.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    TRUE_(a.l.is_pre_launch);
    FEQ(a.l.spark_skip_ratio, 0.2f);
    a.in.rpm = 3700.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    FEQ(a.l.spark_skip_ratio, 0.5f);
    a.in.rpm = 3900.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    FEQ(a.l.spark_skip_ratio, 0.8f);
    a.in.rpm = 4000.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    FEQ(a.l.spark_skip_ratio, 1.0f);
    /* launch timing: absolute value, smoothly ramped in the pre-launch window */
    {
        float adv = 0.0f;
        a.c.enable_retard = 1;
        a.c.timing_retard = 10.0f;
        a.c.smooth_retard = 1;
        a.in.rpm = 3700.0f;
        ce_launch_update(&a.l, &a.c, &a.in);
        TRUE_(ce_launch_timing(&a.l, &a.c, a.in.rpm, 30.0f, &adv));
        FEQ(adv, 20.0f);
        a.in.rpm = 4000.0f;
        ce_launch_update(&a.l, &a.c, &a.in);
        TRUE_(ce_launch_timing(&a.l, &a.c, a.in.rpm, 30.0f, &adv));
        FEQ(adv, 10.0f);
        a.in.rpm = 1000.0f;
        ce_launch_update(&a.l, &a.c, &a.in);
        FALSE_(ce_launch_timing(&a.l, &a.c, a.in.rpm, 30.0f, &adv));
    }

    /* launchRpmThreshold.* (LUA activation) */
    la_init(&a);
    a.c.enabled = 1; a.c.activation_mode = CE_LAUNCH_LUA; a.c.rpm = 4000;
    a.c.rpm_window = 0; a.c.speed_threshold = 0.0f; a.c.tps_threshold = 0.0f;
    a.c.rpm_threshold = 2000.0f;
    a.in.tps_valid = 1; a.in.tps = 5.0f;
    a.in.rpm = 1500.0f; a.in.lua = 1;                   /* standingLaunchLatches */
    ce_launch_update(&a.l, &a.c, &a.in);
    TRUE_(a.l.is_launch_latched);
    a.in.rpm = 4000.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    TRUE_(a.l.is_launch_latched);
    TRUE_(a.l.is_launch);
    la_init(&a);                                        /* highRpmBlipDoesNotArm */
    a.c.enabled = 1; a.c.activation_mode = CE_LAUNCH_LUA; a.c.rpm = 4000;
    a.c.rpm_window = 0; a.c.speed_threshold = 0.0f; a.c.tps_threshold = 0.0f;
    a.c.rpm_threshold = 2000.0f;
    a.in.tps_valid = 1; a.in.tps = 5.0f;
    a.in.rpm = 6000.0f; a.in.lua = 0;
    ce_launch_update(&a.l, &a.c, &a.in);
    a.in.lua = 1;
    ce_launch_update(&a.l, &a.c, &a.in);
    FALSE_(a.l.is_launch_latched);
    FALSE_(a.l.is_launch);
    la_init(&a);                                        /* zeroThresholdIsLegacy */
    a.c.enabled = 1; a.c.activation_mode = CE_LAUNCH_LUA; a.c.rpm = 4000;
    a.c.rpm_window = 0; a.c.speed_threshold = 0.0f; a.c.tps_threshold = 0.0f;
    a.c.rpm_threshold = 0.0f;
    a.in.tps_valid = 1; a.in.tps = 5.0f;
    a.in.rpm = 6000.0f; a.in.lua = 1;
    ce_launch_update(&a.l, &a.c, &a.in);
    TRUE_(a.l.is_launch_latched);
    TRUE_(a.l.is_launch);
    /* the shared clutch latch suppresses the flat shift (latchedLaunchSuppressesFlatShift,
       blipAboveThresholdAllowsFlatShift) */
    {
        ce_trq_cfg tc;
        ce_trq t;
        ce_trq_in ti;
        int pass;
        for (pass = 0; pass < 2; pass++) {
            la_init(&a);
            ce_trq_cfg_defaults(&tc);
            ce_trq_init(&t);
            memset(&ti, 0, sizeof(ti));
            a.c.enabled = 1; a.c.activation_mode = CE_LAUNCH_CLUTCH; a.c.rpm = 4000;
            a.c.rpm_window = 0; a.c.speed_threshold = 0.0f; a.c.tps_threshold = 0.0f;
            a.c.rpm_threshold = 2000.0f;
            tc.enabled = 1; tc.mode = CE_TRQ_CLUTCH_DOWN; tc.arming_rpm = 3800.0f;
            tc.arming_app = 0.0f; tc.limit_time = 0; tc.activation_temp = 60.0f;
            a.c.trq = &tc;
            a.in.tps_valid = 1; a.in.tps = 5.0f;
            ti.app_valid = 1; ti.app = 5.0f; ti.clt = 90.0f;
            if (pass == 0) {
                a.in.rpm = 1500.0f; a.in.clutch_down = 1;
                ti.rpm = 1500.0f; ti.lua_state[CE_TRQ_CLUTCH_DOWN] = 1;
                ce_launch_update(&a.l, &a.c, &a.in);
                ti.launch_owns_trigger = ce_launch_owns_shared_trigger(&a.l, &a.c);
                ce_trq_update(&t, &tc, &ti, 0, 0.0f, 0);
                TRUE_(a.l.is_launch_latched);
                a.in.rpm = 4000.0f; ti.rpm = 4000.0f;
                ce_launch_update(&a.l, &a.c, &a.in);
                ti.launch_owns_trigger = ce_launch_owns_shared_trigger(&a.l, &a.c);
                ce_trq_update(&t, &tc, &ti, 0, 0.0f, 0);
                TRUE_(a.l.is_launch);
                FALSE_(t.flat_shift);
            } else {
                a.in.rpm = 6000.0f; a.in.clutch_down = 0;
                ti.rpm = 6000.0f; ti.lua_state[CE_TRQ_CLUTCH_DOWN] = 0;
                ce_launch_update(&a.l, &a.c, &a.in);
                ti.launch_owns_trigger = ce_launch_owns_shared_trigger(&a.l, &a.c);
                ce_trq_update(&t, &tc, &ti, 0, 0.0f, 0);
                a.in.clutch_down = 1; ti.lua_state[CE_TRQ_CLUTCH_DOWN] = 1;
                ce_launch_update(&a.l, &a.c, &a.in);
                ti.launch_owns_trigger = ce_launch_owns_shared_trigger(&a.l, &a.c);
                ce_trq_update(&t, &tc, &ti, 0, 0.0f, 0);
                FALSE_(a.l.is_launch_latched);
                TRUE_(t.flat_shift);
            }
        }
    }

    /* hardSkip */
    ce_spark_lim_init(&hard, 1);
    FALSE_(ce_spark_lim_skip(&hard));
    ce_spark_lim_update(&hard, 0, 1.0f, 0.0f, 0.0f);
    TRUE_(ce_spark_lim_skip(&hard));
    ce_spark_lim_update(&hard, 0, 0.5f, 0.0f, 0.0f);
    skipped = 0;
    for (i = 0; i < 1000; i++) {
        if (ce_spark_lim_skip(&hard)) {
            skipped++;
        }
    }
    TRUE_(skipped > 400 && skipped < 600);
    EQ(skipped, skipped);               /* the count goes in the digest below */
    t_mix_u32((p_u32)skipped);

    /* TractionSparkSkip.OnePercent / TenPercent, hard and soft */
    ce_spark_lim_init(&hard, 1);
    ce_spark_lim_update(&hard, 1, 0.0f, 1.0f, 0.0f);
    FEQ(hard.target_skip_ratio, 0.01f);
    skipped = 0;
    for (i = 0; i < 100; i++) { skipped += ce_spark_lim_skip(&hard) ? 1 : 0; }
    TRUE_(skipped < 10);
    ce_spark_lim_init(&soft, 0);
    ce_spark_lim_update(&soft, 0, 0.0f, 1.0f, 0.0f);
    FEQ(soft.target_skip_ratio, 0.01f);
    skipped = 0;
    for (i = 0; i < 100; i++) { skipped += ce_spark_lim_skip(&soft) ? 1 : 0; }
    TRUE_(skipped < 10);
    ce_spark_lim_init(&hard, 1);
    ce_spark_lim_update(&hard, 1, 0.0f, 10.0f, 0.0f);
    ce_spark_lim_init(&soft, 0);
    ce_spark_lim_update(&soft, 1, 0.0f, 10.0f, 0.0f);
    FEQ(hard.target_skip_ratio, 0.1f);
    FEQ(soft.target_skip_ratio, 0.0f);
    skipped = 0;
    for (i = 0; i < 10000; i++) { skipped += ce_spark_lim_skip(&hard) ? 1 : 0; }
    TRUE_(skipped > 800 && skipped < 1200);
    t_mix_u32((p_u32)skipped);
    ce_spark_lim_init(&soft, 0);
    ce_spark_lim_update(&soft, 0, 0.0f, 10.0f, 0.0f);
    ce_spark_lim_init(&hard, 1);
    ce_spark_lim_update(&hard, 0, 0.0f, 10.0f, 0.0f);
    FEQ(soft.target_skip_ratio, 0.1f);
    FEQ(hard.target_skip_ratio, 0.0f);
    skipped = 0; prev = 0; bad = 0;
    for (i = 0; i < 10000; i++) {
        int s = ce_spark_lim_skip(&soft) ? 1 : 0;
        if (s && prev) {
            bad++;
        }
        skipped += s;
        prev = s;
    }
    EQ(bad, 0);                         /* soft limiting prevents adjacent skips */
    TRUE_(skipped > 1400 && skipped < 1900);
    t_mix_u32((p_u32)skipped);

    /* LaunchTargetSkipRatioTest: 17 % traction, lua 239 soft / 174 hard */
    ce_spark_lim_init(&soft, 0);
    ce_spark_lim_init(&hard, 1);
    ce_spark_lim_update(&soft, 0, 239.0f, 17.0f, 0.0f);
    ce_spark_lim_update(&hard, 0, 174.0f, 17.0f, 0.0f);
    FEQ(soft.target_skip_ratio, 239.0f + 17.0f / 100.0f);
    FEQ(hard.target_skip_ratio, 174.0f);
    ce_spark_lim_update(&soft, 1, 239.0f, 17.0f, 0.0f);
    ce_spark_lim_update(&hard, 1, 174.0f, 17.0f, 0.0f);
    FEQ(soft.target_skip_ratio, 239.0f);
    FEQ(hard.target_skip_ratio, 174.0f + 17.0f / 100.0f);
    /* the launch ratio only reaches the hard limiter */
    ce_spark_lim_update(&soft, 0, 0.0f, 0.0f, 0.4f);
    ce_spark_lim_update(&hard, 0, 0.0f, 0.0f, 0.4f);
    FEQ(soft.target_skip_ratio, 0.0f);
    FEQ(hard.target_skip_ratio, 0.4f);
}

/* ============================================================================== traction */
static void traction_tests(void)
{
    ce_tc_cfg c;
    int i;
    ce_tc_cfg_defaults(&c);
    for (i = 0; i < CE_TC_SLIP_N; i++) { c.slip_bins[i] = (float)i * 2.0f; }
    for (i = 0; i < CE_TC_SPEED_N; i++) { c.speed_bins[i] = (float)i * 20.0f; }
    for (i = 0; i < CE_TC_SLIP_N * CE_TC_SPEED_N; i++) {
        c.ign_skip[i] = 10.0f;
        c.timing_drop[i] = -(float)(i % CE_TC_SLIP_N);
        c.etb_drop[i] = -(float)(i / CE_TC_SLIP_N) * 5.0f;
    }
    /* TractionSparkSkip: a flat table gives the table value (slip 5, speed 50) */
    FEQ(ce_tc_ign_skip(&c, 5.0f, 50.0f), 10.0f);
    /* rows are speeds, columns slips: slip 5 is between column 2 and 3 (bins 4, 6) */
    FEQ(ce_tc_timing_drop(&c, 5.0f, 50.0f), -2.5f);
    /* speed 50 is between rows 2 and 3 (bins 40, 60): -10 and -15 */
    FEQ(ce_tc_etb_drop(&c, 5.0f, 50.0f), -12.5f);
    /* clamped outside the axes */
    FEQ(ce_tc_etb_drop(&c, 100.0f, 500.0f), -25.0f);
    FEQ(ce_tc_timing_drop(&c, -1.0f, 0.0f), 0.0f);
}

/* ============================================================================== torque */
static void trq_setup(ce_trq_cfg *c, p_bool limit, float time_ms)
{
    int i;
    ce_trq_cfg_defaults(c);
    c->enabled = 1;
    c->mode = CE_TRQ_BUTTON;
    c->limit_time = limit;
    for (i = 0; i < CE_TRQ_X * CE_TRQ_Y; i++) {
        c->time_table[i] = time_ms;
    }
}

static void trq_up(ce_trq *t, const ce_trq_cfg *c, ce_trq_in *in, p_u32 now, p_bool pin,
                   p_bool x_valid)
{
    in->now_us = now;
    in->pin_valid[CE_TRQ_BUTTON] = 1;
    in->pin_state[CE_TRQ_BUTTON] = pin;
    in->clt = 90.0f;
    ce_trq_update(t, c, in, x_valid, 0.0f, 0);
}

static void shift_tests(void)
{
    ce_trq_cfg c;
    ce_trq t;
    ce_trq_in in;
    p_u32 now;
    int pass;

    /* ShiftTorqueReductionTimeConditionTest.checkExpiration */
    trq_setup(&c, 1, 239.17f);
    ce_trq_init(&t);
    memset(&in, 0, sizeof(in));
    now = 1000u;
    trq_up(&t, &c, &in, now, 0, 1);
    FALSE_(t.trigger_pin_state); FALSE_(t.time_cond);
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.trigger_pin_state); TRUE_(t.time_cond);
    now += 239170u;
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.trigger_pin_state); TRUE_(t.time_cond);
    now += 1u;
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.trigger_pin_state); FALSE_(t.time_cond);

    /* checkDeactivation */
    ce_trq_init(&t);
    now = 1000u;
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.time_cond);
    now += 119585u;
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.time_cond);
    trq_up(&t, &c, &in, now, 0, 1);
    FALSE_(t.trigger_pin_state); FALSE_(t.time_cond);

    /* checkReactivation */
    ce_trq_init(&t);
    now = 1000u;
    trq_up(&t, &c, &in, now, 1, 1);
    now += 79723u;
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.time_cond);
    trq_up(&t, &c, &in, now, 0, 1);
    FALSE_(t.time_cond);
    now += 79723u;
    trq_up(&t, &c, &in, now, 0, 1);
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.time_cond);
    now += 239170u;
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.time_cond);
    now += 1u;
    trq_up(&t, &c, &in, now, 1, 1);
    FALSE_(t.time_cond);

    /* checkTimeConditionIsNeverSatisfiedWithZeroTorqueReductionTime */
    trq_setup(&c, 1, 0.0f);
    ce_trq_init(&t);
    now = 1000u;
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.trigger_pin_state); FALSE_(t.time_cond);
    now += 79723u;
    trq_up(&t, &c, &in, now, 1, 1);
    FALSE_(t.time_cond);

    /* checkDeactivationWithoutLimitedTorqueReductionTime */
    trq_setup(&c, 0, 239.17f);
    ce_trq_init(&t);
    now = 1000u;
    trq_up(&t, &c, &in, now, 0, 1);
    FALSE_(t.trigger_pin_state); FALSE_(t.time_cond);
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.time_cond);
    now += 239171u;
    trq_up(&t, &c, &in, now, 1, 1);
    TRUE_(t.time_cond);
    trq_up(&t, &c, &in, now, 0, 1);
    FALSE_(t.time_cond);

    /* checkLuaExpiration / checkLuaDeactivation: no physical pin, the Lua state */
    trq_setup(&c, 1, 239.17f);
    ce_trq_init(&t);
    now = 1000u;
    in.pin_valid[CE_TRQ_BUTTON] = 0;
    in.lua_state[CE_TRQ_BUTTON] = 1;
    in.now_us = now; in.clt = 90.0f;
    ce_trq_update(&t, &c, &in, 1, 0.0f, 0);
    TRUE_(t.trigger_pin_state); TRUE_(t.time_cond);
    in.now_us = now + 239170u;
    ce_trq_update(&t, &c, &in, 1, 0.0f, 0);
    TRUE_(t.time_cond);
    in.now_us = now + 239171u;
    ce_trq_update(&t, &c, &in, 1, 0.0f, 0);
    FALSE_(t.time_cond);
    in.lua_state[CE_TRQ_BUTTON] = 0;
    ce_trq_update(&t, &c, &in, 1, 0.0f, 0);
    FALSE_(t.trigger_pin_state);

    /* the activation temperature: below it the pin is not read, unless active */
    trq_setup(&c, 0, 0.0f);
    c.activation_temp = 60.0f;
    ce_trq_init(&t);
    memset(&in, 0, sizeof(in));
    in.pin_valid[CE_TRQ_BUTTON] = 1; in.pin_state[CE_TRQ_BUTTON] = 1;
    in.clt = 50.0f; in.now_us = 1000u;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    TRUE_(t.below_temp); FALSE_(t.trigger_pin_state);
    in.clt = 70.0f;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    TRUE_(t.trigger_pin_state);
    in.clt = 50.0f;                     /* already active: stays */
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    TRUE_(t.trigger_pin_state);

    /* inverted switch (clutch up), launch button */
    trq_setup(&c, 0, 0.0f);
    c.mode = CE_TRQ_CLUTCH_UP;
    ce_trq_init(&t);
    memset(&in, 0, sizeof(in));
    in.pin_valid[CE_TRQ_CLUTCH_UP] = 1; in.pin_state[CE_TRQ_CLUTCH_UP] = 0;
    in.clt = 90.0f;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    TRUE_(t.trigger_pin_state);
    in.pin_state[CE_TRQ_CLUTCH_UP] = 1;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    FALSE_(t.trigger_pin_state);
    in.pin_valid[CE_TRQ_CLUTCH_UP] = 0; in.lua_state[CE_TRQ_CLUTCH_UP] = 1;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    TRUE_(t.trigger_pin_state);         /* a Lua state is not inverted */
    c.mode = CE_TRQ_LAUNCH;
    in.pin_valid[CE_TRQ_LAUNCH] = 0; in.lua_state[CE_TRQ_LAUNCH] = 1;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    FALSE_(t.trigger_pin_state);        /* launch button has no Lua state */

    /* flat shift condition: rpm and app arming */
    trq_setup(&c, 0, 0.0f);
    /* rusEFI stores torqueReductionArmingRpm as uint16 and torqueReductionArmingApp as int: the port's 678.9 and 12.3 are
       679 and 13 in the tune (the same comparisons below: 678 and 12 stay under, 700 and 13 are over) */
    c.arming_rpm = 679.0f;
    c.arming_app = 13.0f;
    ce_trq_init(&t);
    memset(&in, 0, sizeof(in));
    in.pin_valid[CE_TRQ_BUTTON] = 1; in.pin_state[CE_TRQ_BUTTON] = 1; in.clt = 90.0f;
    in.rpm = 700.0f; in.app_valid = 1; in.app = 13.0f; in.now_us = 1000u;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    TRUE_(t.flat_shift);
    in.rpm = 678.0f;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    FALSE_(t.flat_shift);
    in.rpm = 700.0f; in.app = 12.0f;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    FALSE_(t.flat_shift);
    in.app = 13.0f; in.app_valid = 0;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    FALSE_(t.flat_shift);
    in.app_valid = 1;
    in.launch_owns_trigger = 1;
    ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
    FALSE_(t.flat_shift);

    /* ShiftTorqueReductionSparkSkipRatioTest: 17 % cut with the flat shift on */
    for (pass = 0; pass < 2; pass++) {
        int i;
        ce_spark_lim hard;
        for (i = 0; i < CE_TRQ_X * CE_TRQ_Y; i++) { c.cut_table[i] = 17.0f; }
        in.launch_owns_trigger = 0;
        t.flat_shift = (p_bool)pass;
        ce_spark_lim_init(&hard, 1);
        ce_spark_lim_update(&hard, 0, 4.56f, 0.0f, ce_trq_spark_skip_ratio(&t, &c, 1, 0.0f, 1));
        FEQ(hard.target_skip_ratio, pass ? 4.56f + 0.17f : 4.56f);
    }
    /* InvalidFlatShiftAxisPayloadCannotChangeSparkCutOrTiming: no valid axis, no effect */
    {
        int g, x;
        ce_trq_cfg_defaults(&c);
        c.enabled = 1;
        for (g = 0; g < CE_TRQ_Y; g++) {
            c.cut_gear_bins[g] = (float)g;
            c.retard_gear_bins[g] = (float)g;
            for (x = 0; x < CE_TRQ_X; x++) {
                c.cut_x_bins[x] = (float)x * 20.0f;
                c.retard_x_bins[x] = (float)x * 20.0f;
                c.cut_table[g * CE_TRQ_X + x] = c.cut_x_bins[x];
                c.retard_table[g * CE_TRQ_X + x] = 20.0f - c.retard_x_bins[x] * 0.3f;
            }
        }
        t.flat_shift = 1;
        FEQ(ce_trq_spark_skip_ratio(&t, &c, 0, 100.0f, 2), 0.0f);
        FEQ(ce_trq_ignition_retard(&c, 0, 100.0f, 2), 0.0f);
        /* a valid axis: gear 1, x = 40: cut 40 %, retard 20 - 12 = 8 deg */
        FEQ(ce_trq_spark_skip_ratio(&t, &c, 1, 40.0f, 1), 0.4f);
        FEQ(ce_trq_ignition_retard(&c, 1, 40.0f, 1), 8.0f);
        /* the time axis: invalid with a limited time -> no time condition */
        c.limit_time = 1;
        c.mode = CE_TRQ_BUTTON;
        ce_trq_init(&t);
        memset(&in, 0, sizeof(in));
        for (g = 0; g < CE_TRQ_X * CE_TRQ_Y; g++) { c.time_table[g] = 1000.0f; }
        in.lua_state[CE_TRQ_BUTTON] = 1; in.clt = 90.0f; in.now_us = 5000u;
        ce_trq_update(&t, &c, &in, 1, 0.0f, 0);
        TRUE_(t.time_cond);
        ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
        FALSE_(t.time_cond);
        c.limit_time = 0;
        ce_trq_update(&t, &c, &in, 0, 0.0f, 0);
        TRUE_(t.time_cond);
    }
}

/* ============================================================================== nitrous */
typedef struct nz {
    ce_nos_cfg c;
    ce_nos n;
    ce_nos_in in;
} nz;

static void nz_init(nz *z)
{
    ce_nos_cfg_defaults(&z->c);
    ce_nos_init(&z->n);
    memset(&z->in, 0, sizeof(z->in));
    z->in.allow_injection = 1;
}

static int nz_rpm(nz *z, float rpm)
{
    z->in.rpm_valid = 1;
    z->in.rpm = rpm;
    ce_nos_slow(&z->n, &z->c, &z->in);
    return z->n.rpm_cond;
}

static void nitrous_tests(void)
{
    nz z;
    int i;
    /* the rpm condition: test values 239 / 932 / window 17 and the defaults */
    static const float def_rpm[10] = { 0.0f, 3999.999f, 4000.0f, 6999.999f, 7000.0f,
                                       6500.0f, 6499.999f, 6500.0f, 6999.999f, 7000.0f };
    static const int def_want[10] = { 0, 0, 1, 1, 0, 0, 1, 1, 1, 0 };

    nz_init(&z);                        /* checkDefault: disabled -> never */
    for (i = 0; i < 10; i++) {
        EQ(nz_rpm(&z, def_rpm[i]), 0);
    }
    nz_init(&z);                        /* checkDefaultWithEnabledNitrousControl */
    z.c.enabled = 1;
    for (i = 0; i < 10; i++) {
        EQ(nz_rpm(&z, def_rpm[i]), def_want[i]);
    }
    nz_init(&z);                        /* checkActivationAndDeactivation */
    z.c.enabled = 1;
    z.c.activation_rpm = 239.0f;
    z.c.deactivation_rpm = 932.0f;
    z.c.deactivation_rpm_window = 17.0f;
    EQ(nz_rpm(&z, 0.0f), 0);
    EQ(nz_rpm(&z, 239.0f - 1e-5f), 0);
    EQ(nz_rpm(&z, 239.0f), 1);
    EQ(nz_rpm(&z, 932.0f - 1e-4f), 1);
    EQ(nz_rpm(&z, 932.0f), 0);
    EQ(nz_rpm(&z, 915.0f), 0);          /* still in the window */
    EQ(nz_rpm(&z, 915.0f - 1e-4f), 1);
    EQ(nz_rpm(&z, 915.0f), 1);          /* back to the window */
    EQ(nz_rpm(&z, 932.0f - 1e-4f), 1);
    EQ(nz_rpm(&z, 932.0f), 0);
    z.in.rpm_valid = 0;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.rpm_cond, 0);

    /* NitrousArmingTest: switch input (the inverted pin mode is the caller's) */
    nz_init(&z);
    z.c.enabled = 1;
    z.c.arming_method = CE_NOS_SWITCH;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 0);
    z.in.arming_pin = 1;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 1);
    z.in.arming_pin = 0;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 0);
    nz_init(&z);                        /* disabled: never armed (the module does nothing) */
    z.in.arming_pin = 1;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 0);
    EQ(z.n.is_nitrous, 0);
    /* Lua gauge lower / upper bound, value 239.17 */
    nz_init(&z);
    z.c.enabled = 1;
    z.c.arming_method = CE_NOS_LUA;
    z.c.lua_gauge_arming_value = 239.17f;
    z.c.lua_gauge_meaning = CE_NOS_LOWER;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 0);                   /* the gauge is invalid */
    z.in.gauge_valid = 1;
    z.in.gauge = 239.17f - 1e-5f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 0);
    z.in.gauge = 239.17f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 1);
    z.in.gauge = 239.17f + 1e-3f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 1);
    z.c.lua_gauge_meaning = CE_NOS_UPPER;
    z.in.gauge = 239.17f - 1e-3f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 1);
    z.in.gauge = 239.17f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 1);
    z.in.gauge = 239.17f + 1e-3f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    EQ(z.n.armed, 0);

    /* the other conditions and the whole thing (NitrousTestBase values) */
    nz_init(&z);
    z.c.enabled = 1;
    z.c.min_speed = 10.0f;
    z.c.min_tps = 50.0f;
    z.c.min_clt = 70.0f;
    z.c.max_map = 200.0f;
    z.c.max_afr = 12.0f;
    z.c.activation_rpm = 3000.0f;
    z.c.deactivation_rpm = 6000.0f;
    z.c.deactivation_rpm_window = 100.0f;
    z.c.fuel_adder_pct = 7.0f;
    z.in.arming_pin = 1;
    z.in.speed_valid = 1; z.in.speed = 10.0f;
    z.in.tps_valid = 1; z.in.tps = 50.0f;
    z.in.clt_valid = 1; z.in.clt = 70.0f;
    z.in.map_valid = 1; z.in.map = 200.0f;
    z.in.lambda_valid = 1; z.in.lambda = 12.0f / CE_STOICH_RATIO;
    z.in.rpm_valid = 1; z.in.rpm = 3000.0f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    TRUE_(z.n.speed_cond); TRUE_(z.n.tps_cond); TRUE_(z.n.clt_cond);
    TRUE_(z.n.map_cond); TRUE_(z.n.afr_cond); TRUE_(z.n.rpm_cond);
    TRUE_(z.n.is_nitrous);
    FEQ(ce_nos_fuel_coefficient(&z.n, &z.c), 1.07f);
    z.in.speed = 9.9f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    FALSE_(z.n.speed_cond); FALSE_(z.n.is_nitrous);
    z.in.speed = 10.0f; z.in.speed_valid = 0;
    ce_nos_slow(&z.n, &z.c, &z.in);
    FALSE_(z.n.speed_cond);
    z.in.speed_valid = 1;
    z.in.tps = 49.9f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    FALSE_(z.n.tps_cond);
    z.in.tps = 50.0f;
    z.in.clt = 69.9f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    FALSE_(z.n.clt_cond);
    z.in.clt = 70.0f;
    z.in.map = 200.1f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    FALSE_(z.n.map_cond);
    z.in.map = 200.0f;
    z.in.lambda = 12.1f / CE_STOICH_RATIO;
    ce_nos_slow(&z.n, &z.c, &z.in);
    FALSE_(z.n.afr_cond);
    z.in.lambda_valid = 0;
    ce_nos_slow(&z.n, &z.c, &z.in);
    FALSE_(z.n.afr_cond);
    z.in.lambda_valid = 1; z.in.lambda = 0.8f;
    ce_nos_slow(&z.n, &z.c, &z.in);
    TRUE_(z.n.is_nitrous);
    /* injection cut removes nitrous at once (onFastCallback) and in the slow update */
    z.in.allow_injection = 0;
    ce_nos_fast(&z.n, &z.c, &z.in);
    FALSE_(z.n.is_nitrous);
    FEQ(ce_nos_fuel_coefficient(&z.n, &z.c), 1.0f);
    z.in.allow_injection = 1;
    ce_nos_slow(&z.n, &z.c, &z.in);
    TRUE_(z.n.is_nitrous);
    /* zero thresholds disable the conditions */
    z.c.min_speed = 0.0f; z.c.min_tps = 0.0f; z.c.min_clt = 0.0f; z.c.max_map = 0.0f;
    z.c.max_afr = 0.0f;
    z.in.speed_valid = 0; z.in.tps_valid = 0; z.in.clt_valid = 0; z.in.map_valid = 0;
    z.in.lambda_valid = 0;
    ce_nos_slow(&z.n, &z.c, &z.in);
    TRUE_(z.n.is_nitrous);
}

/* ============================================================================== antilag */
static void antilag_tests(void)
{
    ce_als_cfg c;
    ce_als a;
    ce_als_in in;
    int i;
    p_u32 now;

    /* Actuators.AntiLag */
    ce_als_cfg_defaults(&c);
    ce_als_init(&a);
    memset(&in, 0, sizeof(in));
    c.enabled = 1;
    c.max_duration = 0.0f;
    for (i = 0; i < CE_ALS_N * CE_ALS_N; i++) { c.fuel_table[i] = 50.0f; }
    in.clt = 70.0f; in.rpm = 1000.0f; in.intent_valid = 1; in.intent = 1.0f;
    c.activation_mode = CE_ALS_SWITCH;
    ce_als_update(&a, &c, &in);         /* the physical switch is off */
    EQ(a.switch_cond, 0);
    FEQ(a.fuel_correction, 0.0f);
    c.activation_mode = CE_ALS_ALWAYS;
    ce_als_update(&a, &c, &in);
    EQ(a.switch_cond, 1);
    FNEAR(a.fuel_correction, 50.0f, 1e-4f);
    EQ(a.min_rpm_cond, 1); EQ(a.max_rpm_cond, 1); EQ(a.min_clt_cond, 1);
    EQ(a.max_clt_cond, 1); EQ(a.max_tps_cond, 1);
    EQ(a.is_antilag, 1);
    /* the timing correction table is only used while active */
    for (i = 0; i < CE_ALS_N * CE_ALS_N; i++) { c.ign_table[i] = -12.0f; }
    ce_als_update(&a, &c, &in);
    FNEAR(a.timing_correction, -12.0f, 1e-4f);
    /* an invalid mode: no antilag */
    c.activation_mode = 3;              /* antiLagActivationMode is two bits: 3 is rusEFI's INVALID (the port used 7) */
    ce_als_update(&a, &c, &in);
    EQ(a.invalid_mode, 1);
    EQ(a.is_antilag, 0);

    /* AntilagStopsAfterConfiguredTimeout */
    ce_als_cfg_defaults(&c);
    ce_als_init(&a);
    c.enabled = 1; c.activation_mode = CE_ALS_ALWAYS;
    c.min_rpm = 400; c.max_rpm = 3200; c.min_clt = 0; c.max_clt = 105; c.max_tps = 5;
    c.max_duration = 1.0f;
    for (i = 0; i < CE_ALS_N * CE_ALS_N; i++) { c.fuel_table[i] = 50.0f; }
    memset(&in, 0, sizeof(in));
    in.clt = 70.0f; in.intent_valid = 1; in.intent = 1.0f;
    now = 1000000u;
    in.now_us = now; in.rpm = 4000.0f;
    ce_als_update(&a, &c, &in);
    FALSE_(a.is_antilag);
    in.rpm = 1000.0f;
    ce_als_update(&a, &c, &in);
    TRUE_(a.is_antilag);
    TRUE_(ce_als_inside_timer(&a, &c, in.now_us));
    in.now_us = now + 1100000u;
    ce_als_update(&a, &c, &in);
    FALSE_(ce_als_inside_timer(&a, &c, in.now_us));
    FALSE_(a.timer_cond);
    FALSE_(a.is_antilag);
    FEQ(a.fuel_correction, 0.0f);
    in.rpm = 4000.0f;
    ce_als_update(&a, &c, &in);
    in.rpm = 1000.0f;
    ce_als_update(&a, &c, &in);
    TRUE_(a.is_antilag);

    /* AntilagTimeoutStartsWhenAntilagIsRequested (#10701) */
    ce_als_cfg_defaults(&c);
    ce_als_init(&a);
    c.enabled = 1; c.activation_mode = CE_ALS_LUA;
    c.min_rpm = 400; c.max_rpm = 7000; c.min_clt = 0; c.max_clt = 105; c.max_tps = 5;
    c.max_duration = 3.0f;
    memset(&in, 0, sizeof(in));
    in.clt = 70.0f; in.rpm = 3000.0f; in.intent_valid = 1; in.intent = 1.0f;
    now = 60000000u;
    in.now_us = now; in.lua = 0;
    ce_als_update(&a, &c, &in);
    FALSE_(a.is_antilag);
    in.lua = 1;
    ce_als_update(&a, &c, &in);
    TRUE_(a.is_antilag); TRUE_(a.timer_cond);
    in.now_us = now + 2900000u;
    ce_als_update(&a, &c, &in);
    TRUE_(a.is_antilag);
    in.now_us = now + 3100000u;
    ce_als_update(&a, &c, &in);
    FALSE_(a.is_antilag); FALSE_(a.timer_cond);

    /* AntilagTimeoutRearmsAfterRequestIsReleased */
    in.lua = 0;
    in.now_us += 1000u;
    ce_als_update(&a, &c, &in);
    FALSE_(a.is_antilag);
    in.lua = 1;
    in.now_us += 1000u;
    ce_als_update(&a, &c, &in);
    TRUE_(a.is_antilag);
    in.now_us += 2900000u;
    ce_als_update(&a, &c, &in);
    TRUE_(a.is_antilag);
    in.now_us += 200000u;
    ce_als_update(&a, &c, &in);
    FALSE_(a.is_antilag);
    /* disabled antilag */
    c.enabled = 0;
    ce_als_update(&a, &c, &in);
    FALSE_(a.is_antilag);
    FEQ(a.fuel_correction, 0.0f);
}

/* ================================================================================ DFCO */
typedef struct df {
    ce_dfco_cfg c;
    ce_dfco d;
    ce_dfco_in in;
} df;

static void df_setup(df *f)
{
    ce_dfco_cfg_defaults(&f->c);
    ce_dfco_init(&f->d);
    memset(&f->in, 0, sizeof(f->in));
    f->c.enabled = 1;
    f->c.rpm_low = 1300.0f; f->c.rpm_high = 1500.0f;
    f->c.vss_low = 0.0f; f->c.vss_high = 0.0f;
    f->c.tps = 2.0f; f->c.clt = 30.0f; f->c.map = 100.0f; f->c.delay = 0.0f;
    f->in.tps_valid = 1; f->in.tps = 0.0f;
    f->in.clt_valid = 1; f->in.clt = 90.0f;
    f->in.has_map = 1; f->in.map_valid = 1; f->in.map = 30.0f;
    f->in.rpm = 3000.0f;
    f->in.now_us = 1000u;
}

static p_bool df_up(df *f)
{
    ce_dfco_update(&f->d, &f->c, &f->in);
    return ce_dfco_cut_fuel(&f->d, &f->c, f->in.now_us);
}

static void dfco_tests(void)
{
    df f;
    int i, mode;
    static const float gears[5] = { 0.0f, -1.0f, 1.0f, 5.0f, 0.0f };

    /* DefaultsAndGearValidity */
    df_setup(&f);
    EQ(f.c.mode, CE_DFCO_OVERRUN);
    FALSE_(f.c.requires_gear);
    f.in.gear = 0.0f;
    TRUE_(df_up(&f));
    f.c.requires_gear = 1;
    FALSE_(df_up(&f));
    for (i = 0; i < 5; i++) {
        f.in.gear = gears[i];
        EQ(df_up(&f) ? 1 : 0, gears[i] > 0.0f ? 1 : 0);
    }
    f.in.gear = 0.0f;                   /* invalid gear reads 0 */
    FALSE_(df_up(&f));
    f.c.requires_gear = 0;
    TRUE_(df_up(&f));

    /* ModeSelectionAndDisabledStateMachine */
    df_setup(&f);
    for (mode = 0; mode < 3; mode++) {
        int overrun, decel;
        f.c.mode = mode;
        for (overrun = 0; overrun < 2; overrun++) {
            f.in.tps = overrun ? 0.0f : 50.0f;
            for (decel = 0; decel < 2; decel++) {
                p_bool want;
                f.in.sm_decelerating = decel;
                f.in.sm_enabled = 1;
                want = (overrun && mode != CE_DFCO_DECEL) || (decel && mode != CE_DFCO_OVERRUN);
                EQ(df_up(&f) ? 1 : 0, want ? 1 : 0);
                f.in.sm_enabled = 0;
                EQ(df_up(&f) ? 1 : 0, (overrun && mode != CE_DFCO_DECEL) ? 1 : 0);
            }
        }
    }
    f.c.mode = 3;
    FALSE_(df_up(&f));

    /* CommonGuardsAndMapHysteresisInEveryMode */
    df_setup(&f);
    f.in.sm_enabled = 1;
    f.in.sm_decelerating = 1;
    for (mode = 0; mode < 3; mode++) {
        f.c.mode = mode;
        f.in.map = 30.0f;
        TRUE_(df_up(&f));
        f.c.enabled = 0;
        FALSE_(df_up(&f));
        f.c.enabled = 1;
        f.in.lua_disable = 1;
        FALSE_(df_up(&f));
        f.in.lua_disable = 0;
        f.in.clt_valid = 0;
        FALSE_(df_up(&f));
        f.in.clt_valid = 1; f.in.clt = 30.0f;
        FALSE_(df_up(&f));
        f.in.clt = 90.0f;
        TRUE_(df_up(&f));
        f.in.map_valid = 0;
        FALSE_(df_up(&f));
        f.in.map_valid = 1; f.in.map = 102.0f;
        FALSE_(df_up(&f));
        f.in.map = 100.0f;
        FALSE_(df_up(&f));
        f.in.map = 98.0f;
        TRUE_(df_up(&f));
        f.in.map = 100.0f;
        TRUE_(df_up(&f));
        f.in.has_map = 0;               /* MAP is optional */
        TRUE_(df_up(&f));
        f.in.has_map = 1;
        f.in.tuning_ve_now = 1;
        FALSE_(df_up(&f));
        f.in.tuning_ve_now = 0;
        TRUE_(df_up(&f));
    }

    /* DecelUsesClassificationAndAbsentSpeedFallback (the state machine's flags are
       inputs here: the classification itself is not ported) */
    df_setup(&f);
    f.c.mode = CE_DFCO_DECEL;
    f.c.sm_decel_rate = 500.0f;
    f.c.rpm_low = 4500.0f; f.c.rpm_high = 5000.0f;
    f.c.vss_low = 80.0f; f.c.vss_high = 100.0f;
    f.c.requires_gear = 1;
    f.in.tps = 50.0f;
    f.in.gear = 0.0f;
    f.in.vss = 40.0f; f.in.has_vss = 1;
    f.in.sm_enabled = 1;
    f.in.sm_decelerating = 1;
    TRUE_(df_up(&f));
    f.in.sm_decelerating = 0;
    FALSE_(df_up(&f));                  /* valid speed: no rate fallback */
    f.in.sm_last_rpm_rate = -510.0f;
    FALSE_(df_up(&f));                  /* a failed configured VSS is not an absent VSS */
    f.in.has_vss = 0;
    TRUE_(df_up(&f));                   /* the raw rpm rate fallback */
    f.c.sm_decel_rate = 0.0f;
    FALSE_(df_up(&f));
    f.c.sm_decel_rate = 500.0f;
    f.in.sm_last_rpm_rate = -500.0f;
    FALSE_(df_up(&f));                  /* strictly faster than the threshold */
    f.in.sm_last_rpm_rate = -1000.0f;
    TRUE_(df_up(&f));
    f.in.sm_enabled = 0;
    FALSE_(df_up(&f));

    /* BothShiftDirectionsSuppressCutAndRestartDelay: delay 0.5 s */
    df_setup(&f);
    f.c.delay = 0.5f;
    f.in.sm_enabled = 1;
    f.in.now_us = 1000000u;
    (void)df_up(&f);
    f.in.now_us += 600000u;
    TRUE_(df_up(&f));
    f.in.sm_upshifting = 1;             /* the clutch is down */
    FALSE_(df_up(&f));
    f.in.now_us += 600000u;
    FALSE_(df_up(&f));
    f.in.sm_upshifting = 0;             /* released: the entry delay restarts */
    f.in.now_us += 100000u;             /* rusEFI's sampleDfcoRpm() advances 100 ms */
    FALSE_(df_up(&f));
    f.in.now_us += 300000u;
    FALSE_(df_up(&f));
    f.in.now_us += 200000u;
    TRUE_(df_up(&f));

    /* FuelCutGuardsDoNotChangePhysicalOverrun: disabled -> no cut */
    df_setup(&f);
    f.c.enabled = 0;
    FALSE_(df_up(&f));

    /* timing retard: dfcoRetardDeg 12 with a 2 s ramp-in (getTimingRetard) */
    df_setup(&f);
    f.c.retard_deg = 12.0f;
    f.c.retard_ramp_in = 2.0f;
    f.in.now_us = 1000000u;
    TRUE_(df_up(&f));
    FEQ(ce_dfco_timing_retard(&f.d, &f.c, f.in.now_us), 12.0f);
    f.in.tps = 50.0f;
    f.in.now_us = 3000000u;
    FALSE_(df_up(&f));                  /* the cut ended 2 s ago */
    f.in.now_us = 1000000u + 1000000u;
    FEQ(ce_dfco_timing_retard(&f.d, &f.c, f.in.now_us), 6.0f);
    FEQ(ce_dfco_timing_retard(&f.d, &f.c, 1000000u + 5000000u), 0.0f);
    f.c.retard_deg = 90.0f;
    f.in.tps = 0.0f;
    (void)df_up(&f);
    FEQ(ce_dfco_timing_retard(&f.d, &f.c, f.in.now_us), 30.0f);     /* clamped */
}

/* ================================================================================ LTFT */
static float g_load_bins[CE_LTFT_LOAD];
static float g_rpm_bins[CE_LTFT_RPM];

static void ltft_bins(void)
{
    int i;
    for (i = 0; i < CE_LTFT_LOAD; i++) { g_load_bins[i] = 20.0f + (float)i * 10.0f; }
    for (i = 0; i < CE_LTFT_RPM; i++) { g_rpm_bins[i] = 650.0f + (float)i * 450.0f; }
}

static void ltft_setup(ce_ltft_cfg *c, p_bool en, p_bool corr)
{
    int r;
    ce_ltft_cfg_defaults(c);
    c->enabled = en;
    c->correction_enabled = corr;
    c->deadband = 0.5f;
    c->max_add = 15.0f;
    c->max_remove = 5.0f;
    for (r = 0; r < CE_LTFT_REGIONS; r++) {
        c->time_constant[r] = 30.0f;
    }
}

static void ltft_iter(ce_ltft *l, ce_ltft_state *s, const ce_ltft_cfg *c, const ce_cl_result *in,
                      float rpm, float load, int seconds, p_bool stft, p_bool launch)
{
    /* ITERATE_TIME: seconds * 1000 / FAST_CALLBACK_PERIOD_MS (5 ms) steps */
    int n = seconds * 1000 / 5;
    int i;
    for (i = 0; i < n; i++) {
        ce_ltft_learn(l, s, c, in, rpm, load, g_load_bins, g_rpm_bins, 5.0f * 0.001f, stft,
                      launch);
    }
}

static void ltft_tests(void)
{
    static ce_ltft_state st;
    ce_ltft l;
    ce_ltft_cfg c;
    ce_cl_result in, r;
    float rpm, load;

    ltft_bins();
    /* LTFT.testLearning */
    ce_ltft_init(&l, &st);
    ltft_setup(&c, 0, 0);
    rpm = g_rpm_bins[0];
    load = g_load_bins[0];
    in.region = CE_FT_IDLE;
    in.banks[0] = 1.5f; in.banks[1] = 1.5f;
    ltft_iter(&l, &st, &c, &in, rpm, load, 100, 1, 0);
    r = ce_ltft_get_trims(&l, &st, &c, rpm, load, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 1.0f); FEQ(r.banks[1], 1.0f);
    c.enabled = 1;
    c.correction_enabled = 1;
    ltft_iter(&l, &st, &c, &in, rpm, load, 100, 1, 0);
    r = ce_ltft_get_trims(&l, &st, &c, rpm, load, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 1.15f); FEQ(r.banks[1], 1.15f);     /* hit the maxAdd limit */
    r = ce_ltft_get_trims(&l, &st, &c, 5000.0f, 50.0f, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 1.0f); FEQ(r.banks[1], 1.0f);       /* other cells are not affected */
    in.banks[0] = 0.5f; in.banks[1] = 0.5f;
    ltft_iter(&l, &st, &c, &in, rpm, load, 100, 1, 0);
    r = ce_ltft_get_trims(&l, &st, &c, rpm, load, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 0.95f); FEQ(r.banks[1], 0.95f);     /* hit the maxRemove limit */
    r = ce_ltft_get_trims(&l, &st, &c, 5000.0f, 50.0f, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 1.0f);
    t_mix_u32((p_u32)l.cnt_hit);
    FEQ(l.accumulated[0], l.accumulated[1]);
    mix_f(l.accumulated[0]);

    /* a far-outside point does not learn and counts a miss */
    ce_ltft_init(&l, &st);
    ltft_iter(&l, &st, &c, &in, 20000.0f, 500.0f, 1, 1, 0);
    FALSE_(l.learning);
    TRUE_(l.cnt_miss > 0);
    /* within the deadband no learning */
    in.banks[0] = 1.004f; in.banks[1] = 1.004f;
    ltft_iter(&l, &st, &c, &in, rpm, load, 1, 1, 0);
    FALSE_(l.learning);
    TRUE_(l.cnt_deadband > 0);
    /* the short-term trim off: no learning */
    in.banks[0] = 1.5f; in.banks[1] = 1.5f;
    ltft_iter(&l, &st, &c, &in, rpm, load, 1, 0, 0);
    FALSE_(l.learning);

    /* LTFT.pausedDuringTwoStepLaunch */
    ce_ltft_init(&l, &st);
    ltft_setup(&c, 1, 1);
    in.region = CE_FT_IDLE;
    in.banks[0] = 1.5f; in.banks[1] = 1.5f;
    ltft_iter(&l, &st, &c, &in, rpm, load, 100, 1, 1);
    FALSE_(l.learning);
    r = ce_ltft_get_trims(&l, &st, &c, rpm, load, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 1.0f); FEQ(r.banks[1], 1.0f);
    ltft_iter(&l, &st, &c, &in, rpm, load, 100, 1, 0);
    TRUE_(l.learning);
    r = ce_ltft_get_trims(&l, &st, &c, rpm, load, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 1.15f); FEQ(r.banks[1], 1.15f);

    /* saving every CE_LTFT_SAVE_AFTER_HITS hits */
    TRUE_(l.cnt_hit >= (unsigned long)CE_LTFT_SAVE_AFTER_HITS);
    ce_ltft_stored(&l);
    FALSE_(l.save_requested);

    /* apply to the VE table: x(1 + trim) and the trims are cleared */
    {
        static float ve[CE_LTFT_LOAD * CE_LTFT_RPM];
        int i;
        for (i = 0; i < CE_LTFT_LOAD * CE_LTFT_RPM; i++) { ve[i] = 80.0f; }
        ce_ltft_apply_to_ve(&l, &st, ve);
        FEQ(ve[0], 92.0f);
        FEQ(ve[1], 80.0f);
        TRUE_(ce_ltft_ve_updated(&l));
        FALSE_(ce_ltft_ve_updated(&l));
        r = ce_ltft_get_trims(&l, &st, &c, rpm, load, g_load_bins, g_rpm_bins);
        FEQ(r.banks[0], 1.0f);
    }

    /* LTFT.testSlowCallbackLoadError */
    ce_ltft_init(&l, &st);
    ce_ltft_load_begin(&l);
    ce_ltft_slow(&l, &st, 1.0f);
    TRUE_(l.load_pending);
    FALSE_(l.load_error);
    ce_ltft_slow(&l, &st, 8.0f);
    FALSE_(l.load_pending);
    TRUE_(l.load_error);
}

/* ===================================================== launch/ directory suites of rusEFI */
#define EPS5D 1e-5f
#define EPS2D 1e-2f

/* launch_test_base: the launch configuration of the suites. satisfy = the activation
   switch (always active), speed and tps conditions are met (tps threshold 0, tps 1.7) */
static void lb_setup(la *a, p_bool enabled, p_bool cut, p_bool satisfy, int rpm, int window,
                     int end_rpm)
{
    la_init(a);
    a->c.enabled = enabled;
    a->c.rpm = rpm;
    a->c.rpm_window = window;
    a->c.corrections_end_rpm = end_rpm;
    a->c.spark_cut_enable = cut;
    if (satisfy) {
        a->c.activation_mode = CE_LAUNCH_ALWAYS;
        a->c.speed_threshold = 0.0f;
        a->c.tps_threshold = 0.0f;
        a->in.tps_valid = 1;
        a->in.tps = 1.7f;
    } else {
        a->c.activation_mode = CE_LAUNCH_SWITCH;    /* the switch pin is off */
    }
}

/* test_spark_skip_ratio.cpp: SparkSkipRatioTest */
static void ss_run(p_bool enabled, p_bool cut, p_bool satisfy, const float *want_ratio,
                   const int *want_cond)
{
    /* TEST_LAUNCH_RPM 3850, window 1850, end 850: spark skip window 2000..3000 */
    static const int rpms[7] = { 1999, 2000, 2500, 3000, 3001, 3849, 3850 };
    la a;
    ce_spark_lim hard;
    int i;
    lb_setup(&a, enabled, cut, satisfy, 3850, 1850, 850);
    a.c.initial_cut_pct = 13.0f;
    a.c.final_cut_pct = 42.0f;
    ce_spark_lim_init(&hard, 1);
    for (i = 0; i < 7; i++) {
        a.in.rpm = (float)rpms[i];
        ce_launch_update(&a.l, &a.c, &a.in);
        /* hardSparkLimiter.getTargetSkipRatio(): the launch ratio feeds the hard limiter */
        ce_spark_lim_update(&hard, 0, 0.0f, 0.0f, a.l.spark_skip_ratio);
        EQ(a.l.is_pre_launch, want_cond[i] == CE_LC_PRE_LAUNCH);
        EQ(a.l.is_launch, want_cond[i] == CE_LC_LAUNCH);
        FNEAR(hard.target_skip_ratio, want_ratio[i], EPS5D);
    }
}

/* IgnitionAngleAdvanceTest: the launch part of getAdvance on the test table (the table
   advance at each rpm is the input). kind 0: the table, 1: hard retard, 2: smooth retard */
static void ia_run(p_bool enabled, p_bool retard, p_bool smooth, p_bool satisfy, int kind)
{
    static const int rpms[16] = { 650, 800, 1100, 1400, 1700, 2000, 2300, 2600, 2900, 3200,
                                  3500, 3800, 4100, 4400, 4700, 7000 };
    static const float adv[16] = { 15.3f, 15.4f, 15.5f, 15.6f, 15.7f, 15.8f, 15.9f, 16.0f,
                                   16.1f, 16.2f, 16.3f, 16.4f, 16.5f, 16.6f, 16.7f, 16.8f };
    la a;
    int i;
    for (i = 0; i < 16; i++) {
        float out = 0.0f, want = adv[i];
        lb_setup(&a, enabled, 1, satisfy, 3800, 1800, 900);
        a.c.enable_retard = retard;
        a.c.timing_retard = 17.0f;
        a.c.smooth_retard = smooth;
        a.in.rpm = (float)rpms[i];
        ce_launch_update(&a.l, &a.c, &a.in);
        if (!ce_launch_timing(&a.l, &a.c, a.in.rpm, adv[i], &out)) {
            out = adv[i];
        }
        if (kind == 1 && rpms[i] >= 2000) {
            want = 17.0f;               /* without smooth: the whole window */
        } else if (kind == 2) {
            if (rpms[i] == 2300 || rpms[i] == 2600) {
                /* window start 2000, end 2900, window 900 */
                want = adv[i] + ((float)rpms[i] - 2000.0f) * (17.0f - adv[i]) / 900.0f;
                FNEAR(out, want, EPS2D);
                continue;
            }
            if (rpms[i] >= 2900) {
                want = 17.0f;
            }
        }
        FNEAR(out, want, EPS5D);
    }
}

/* test_rpm_condition.cpp */
static void rc_up(la *a, int rpm)
{
    a->in.rpm = (float)rpm;
    ce_launch_update(&a->l, &a->c, &a->in);
}

static void rc_chk(const la *a, p_bool launch, p_bool pre)
{
    EQ(a->l.rpm_launch_condition, launch);
    EQ(a->l.rpm_pre_launch_condition, pre);
}

static void launch_suites(void)
{
    static const int cond_raising[7] = { CE_LC_NOT_MET, CE_LC_PRE_LAUNCH, CE_LC_PRE_LAUNCH,
                                         CE_LC_PRE_LAUNCH, CE_LC_PRE_LAUNCH, CE_LC_PRE_LAUNCH,
                                         CE_LC_LAUNCH };
    static const float ratio_raising[7] = { 0.0f, 0.13f, (0.13f + 0.42f) / 2.0f, 0.42f, 0.42f,
                                            0.42f, 1.0f };
    /* no spark cut: the pre-launch ratio stays 0, at the launch rpm it is still 0 */
    static const float ratio_zero[7] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    static const int cond_none[7] = { CE_LC_NOT_MET, CE_LC_NOT_MET, CE_LC_NOT_MET,
                                      CE_LC_NOT_MET, CE_LC_NOT_MET, CE_LC_NOT_MET,
                                      CE_LC_NOT_MET };
    la a;
    ce_spark_lim hard;
    int i, k;

    /* SparkSkipRatioTest */
    ss_run(1, 1, 1, ratio_raising, cond_raising);       /* raisingRpmToLaunchCondition */
    ss_run(1, 1, 0, ratio_zero, cond_none);             /* ...WithoutLaunchCondition */
    ss_run(1, 0, 1, ratio_zero, cond_raising);          /* ...WithDisabledIgnitionCut */
    ss_run(0, 1, 1, ratio_zero, cond_none);             /* ...WithDisabledLaunchControl */
    ss_run(0, 1, 0, ratio_zero, cond_none);
    ss_run(0, 0, 1, ratio_zero, cond_none);
    ss_run(0, 0, 0, ratio_zero, cond_none);
    ss_run(1, 0, 0, ratio_zero, cond_none);
    /* ECU-016: disabling an active launch clears its hard spark cut */
    lb_setup(&a, 1, 1, 1, 3000, 500, 0);
    a.in.rpm = 3100.0f; a.in.tps = 80.0f;
    a.c.tps_threshold = 50.0f;
    ce_launch_update(&a.l, &a.c, &a.in);
    TRUE_(ce_launch_or_pre(&a.l, &a.c));
    ce_spark_lim_init(&hard, 1);
    ce_spark_lim_update(&hard, 0, 0.0f, 0.0f, a.l.spark_skip_ratio);
    FEQ(hard.target_skip_ratio, 1.0f);
    a.c.enabled = 0;
    a.in.rpm = 1000.0f; a.in.tps = 0.0f;
    for (i = 0; i < 10; i++) {
        ce_launch_update(&a.l, &a.c, &a.in);
    }
    FALSE_(ce_launch_or_pre(&a.l, &a.c));
    FALSE_(a.l.is_launch); FALSE_(a.l.is_pre_launch); FALSE_(a.l.is_launch_latched);
    FEQ(a.l.spark_skip_ratio, 0.0f);
    ce_spark_lim_update(&hard, 0, 0.0f, 0.0f, a.l.spark_skip_ratio);
    FEQ(hard.target_skip_ratio, 0.0f);
    for (i = 0; i < 10; i++) { FALSE_(ce_spark_lim_skip(&hard)); }

    /* IgnitionAngleAdvanceTest */
    ia_run(0, 0, 0, 1, 0);      /* disabled launch, no retard */
    ia_run(1, 1, 0, 1, 1);      /* enabled, retard, not smooth */
    ia_run(1, 1, 1, 1, 2);      /* enabled, retard, smooth */
    ia_run(0, 1, 0, 1, 0);      /* #6571: disabled launch with retard */
    ia_run(0, 1, 1, 1, 0);
    ia_run(0, 0, 0, 0, 0);      /* conditions not satisfied */
    ia_run(1, 1, 0, 0, 0);
    ia_run(1, 1, 1, 0, 0);
    ia_run(0, 1, 0, 0, 0);
    ia_run(0, 1, 1, 0, 0);

    /* rpmCondition: launch 2390, window 170 (pre-launch 2220) */
    lb_setup(&a, 1, 1, 0, 2390, 170, 0);
    EQ(a.c.rpm - a.c.rpm_window, 2220);
    rc_chk(&a, 0, 0);                   /* the defaults */
    rc_up(&a, 2219); rc_chk(&a, 0, 0);  /* increasingRpm */
    rc_up(&a, 2220); rc_chk(&a, 0, 1);
    rc_up(&a, 2389); rc_chk(&a, 0, 1);
    rc_up(&a, 2390); rc_chk(&a, 1, 0);
    rc_up(&a, 2389); rc_chk(&a, 0, 1);  /* decreasingRpm */
    rc_up(&a, 2220); rc_chk(&a, 0, 1);
    rc_up(&a, 2219); rc_chk(&a, 0, 0);
    rc_up(&a, 2390); rc_chk(&a, 1, 0);  /* rpmOscillation */
    rc_up(&a, 2389); rc_chk(&a, 0, 1);
    rc_up(&a, 2391); rc_chk(&a, 1, 0);
    rc_up(&a, 2220); rc_chk(&a, 0, 1);
    rc_up(&a, 2392); rc_chk(&a, 1, 0);
    rc_up(&a, 2219); rc_chk(&a, 0, 0);
    rc_up(&a, 2220); rc_chk(&a, 0, 1);
    rc_up(&a, 2389); rc_chk(&a, 0, 1);
    rc_up(&a, 2390); rc_chk(&a, 1, 0);

    /* test_retard_threshold_rpm.cpp: launch 2500, window 1000, spark cut on, always active */
    for (k = 0; k < 2; k++) {
        lb_setup(&a, 1, 1, 1, 2500, 1000, 0);
        a.c.enable_retard = (p_bool)k;
        a.in.rpm = 2500.0f;
        ce_launch_update(&a.l, &a.c, &a.in);
        FEQ(a.l.retard_threshold_rpm, (float)a.c.rpm);
        TRUE_(a.l.is_launch);
        FALSE_(ce_launch_spark_retard(&a.l, &a.c, a.in.rpm));
        a.in.rpm = 2501.0f;
        ce_launch_update(&a.l, &a.c, &a.in);
        FEQ(a.l.retard_threshold_rpm, (float)a.c.rpm);
        TRUE_(a.l.is_launch);
        TRUE_(ce_launch_spark_retard(&a.l, &a.c, a.in.rpm));
    }

    /* NitrousIgnitionRetardTest: base advance 10.5, retard default 0 / zero / 1.78 */
    {
        static const float retards[3] = { 0.0f, 0.0f, 1.78f };
        nz z;
        for (k = 0; k < 3; k++) {
            float base = 10.5f;
            nz_init(&z);
            z.c.enabled = 1;
            z.c.ignition_retard = retards[k];
            ce_nos_slow(&z.n, &z.c, &z.in);
            FNEAR(base - ce_nos_ignition_retard(&z.n, &z.c), 10.5f, EPS5D);
            /* all conditions satisfied (within the defaults' limits) */
            z.in.arming_pin = 1;
            z.in.speed_valid = 1; z.in.speed = 0.0f;
            z.in.tps_valid = 1; z.in.tps = 100.0f;
            z.in.clt_valid = 1; z.in.clt = 90.0f;
            z.in.map_valid = 1; z.in.map = 50.0f;
            z.in.lambda_valid = 1; z.in.lambda = 0.8f;
            z.in.rpm_valid = 1; z.in.rpm = 5000.0f;
            ce_nos_slow(&z.n, &z.c, &z.in);
            TRUE_(z.n.is_nitrous);
            FNEAR(base - ce_nos_ignition_retard(&z.n, &z.c), 10.5f - retards[k], EPS5D);
            z.in.arming_pin = 0;
            ce_nos_slow(&z.n, &z.c, &z.in);
            FALSE_(z.n.is_nitrous);
            FNEAR(base - ce_nos_ignition_retard(&z.n, &z.c), 10.5f, EPS5D);
        }
    }

    /* ShiftTorqueReductionAngleAdvanceTest: table 17.4, torque reduction retard 23 */
    {
        ce_trq_cfg c;
        ce_trq t;
        ce_trq_in in;
        int j;
        float out2;
        trq_setup(&c, 0, 0.0f);
        c.arming_app = 25.0f;
        for (j = 0; j < CE_TRQ_X * CE_TRQ_Y; j++) { c.retard_table[j] = 23.0f; }
        ce_trq_init(&t);
        memset(&in, 0, sizeof(in));
        in.app_valid = 1; in.app = 0.0f;
        trq_up(&t, &c, &in, 1000u, 0, 1);
        out2 = 17.4f;
        FALSE_(ce_trq_timing(&t, &c, 1, 0.0f, 0, &out2));
        FNEAR(out2, 17.4f, EPS5D);                              /* initial state */
        in.app = 25.0f;
        trq_up(&t, &c, &in, 2000u, 1, 1);
        TRUE_(t.flat_shift);
        TRUE_(ce_trq_timing(&t, &c, 1, 0.0f, 0, &out2));
        FNEAR(out2, 23.0f, EPS5D);                              /* flat shift satisfied */
        trq_up(&t, &c, &in, 3000u, 0, 1);
        FALSE_(t.flat_shift);
        out2 = 17.4f;
        FALSE_(ce_trq_timing(&t, &c, 1, 0.0f, 0, &out2));
        FNEAR(out2, 17.4f, EPS5D);
    }
}

/* ===================================================================== fuelCut.coasting */
static void coasting_tests(void)
{
    df f;
    df_setup(&f);
    f.in.map = 0.0f;
    f.in.clt = 31.0f;
    f.in.tps = 60.0f;
    f.in.rpm = 1501.0f;
    FALSE_(df_up(&f));                          /* throttle open */
    f.in.tps = 0.0f;
    TRUE_(df_up(&f));                           /* released: cut */
    f.in.clt = 29.0f;
    FALSE_(df_up(&f));                          /* cold */
    f.in.clt = 31.0f;
    f.in.rpm = 1400.0f;
    FALSE_(df_up(&f));                          /* between low and high: nothing changes */
    f.in.rpm = 1299.0f;
    FALSE_(df_up(&f));                          /* below low: idling */
    f.in.rpm = 1499.0f;
    FALSE_(df_up(&f));                          /* below high: still disabled */
    f.in.rpm = 1501.0f;
    TRUE_(df_up(&f));                           /* active again */
    f.c.vss_high = 50.0f; f.c.vss_low = 40.0f;
    f.in.has_vss = 1;
    f.in.vss = 55.0f; TRUE_(df_up(&f));
    f.in.vss = 45.0f; TRUE_(df_up(&f));
    f.in.vss = 35.0f; FALSE_(df_up(&f));
    f.in.vss = 45.0f; FALSE_(df_up(&f));
    f.in.vss = 55.0f; TRUE_(df_up(&f));
}

/* ========================================================== defaults against rusEFI's */
static void defaults_tests(void)
{
    static const float als_load[4] = { 2.0f, 5.0f, 7.0f, 10.0f };
    static const float als_rpm[4] = { 650.0f, 800.0f, 3750.0f, 7000.0f };
    static const float tc_slip[6] = { 0.9f, 0.95f, 1.0f, 1.1f, 1.15f, 1.2f };
    static const float tc_speed[6] = { 10.0f, 30.0f, 55.0f, 75.0f, 100.0f, 120.0f };
    ce_als_cfg ac;
    ce_tc_cfg tc;
    ce_trq_cfg qc;
    ce_ltft_cfg lc;
    int i;
    ce_als_cfg_defaults(&ac);
    for (i = 0; i < 4; i++) {
        FEQ(ac.fuel_load_bins[i], als_load[i]);
        FEQ(ac.ign_load_bins[i], als_load[i]);
        FEQ(ac.fuel_rpm_bins[i], als_rpm[i]);
        FEQ(ac.ign_rpm_bins[i], als_rpm[i]);
    }
    ce_tc_cfg_defaults(&tc);
    for (i = 0; i < 6; i++) {
        FEQ(tc.slip_bins[i], tc_slip[i]);
        FEQ(tc.speed_bins[i], tc_speed[i]);
    }
    ce_trq_cfg_defaults(&qc);
    for (i = 0; i < CE_TRQ_Y; i++) {
        FEQ(qc.cut_gear_bins[i], 0.0f); FEQ(qc.time_gear_bins[i], 0.0f);
        FEQ(qc.retard_gear_bins[i], 0.0f);
    }
    for (i = 0; i < CE_TRQ_X; i++) {
        FEQ(qc.cut_x_bins[i], 0.0f); FEQ(qc.time_x_bins[i], 0.0f);
        FEQ(qc.retard_x_bins[i], 0.0f);
    }
    ce_ltft_cfg_defaults(&lc);
    /* default_base_engine.cpp:354 then default_fuel.cpp setDefaultLtftSettings */
    TRUE_(lc.enabled);
    FALSE_(lc.correction_enabled);
    FEQ(lc.deadband, 0.5f);
    FEQ(lc.max_add, 12.5f); FEQ(lc.max_remove, 12.5f);
    FEQ(lc.time_constant[CE_FT_IDLE], 3000.0f);
    FEQ(lc.time_constant[CE_FT_OVERRUN], 1500.0f);
    FEQ(lc.time_constant[CE_FT_POWER], 30.0f);
    FEQ(lc.time_constant[CE_FT_CRUISE], 300.0f);
    /* limp: default_base_engine.cpp, default_fuel.cpp, engine_configuration.cpp,
       boost_control.cpp */
    {
        ce_limp_cfg lmc;
        static const float clt_bins[4] = { -20.0f, 0.0f, 40.0f, 80.0f };
        ce_limp_cfg_defaults(&lmc);
        TRUE_(lmc.is_injection_enabled); TRUE_(lmc.is_ignition_enabled);
        FALSE_(lmc.use_clt_rpm_limit);
        FEQ(lmc.rpm_hard_limit, 7000.0f); FEQ(lmc.rpm_hard_limit_hyst, 50.0f);
        TRUE_(lmc.cut_fuel_on_hard_limit); TRUE_(lmc.cut_spark_on_hard_limit);
        FEQ(lmc.soft_limit_retard, 4.0f); FEQ(lmc.soft_limit_fuel_added, 0.0f);
        for (i = 0; i < CE_LIMP_CLT_N; i++) {
            FEQ(lmc.clt_limit_bins[i], clt_bins[i]); FEQ(lmc.clt_limit_rpm[i], 0.0f);
        }
        FEQ(lmc.boost_cut_pressure, 300.0f); FEQ(lmc.boost_cut_hyst, 20.0f);
        FEQ(lmc.min_oil_after_start, 0.0f); FALSE_(lmc.enable_oil_protect);
        FEQ(lmc.min_oil_timeout, 0.5f); FEQ(lmc.max_oil_timeout, 0.0f);
        {
            float b[CE_LIMP_OILMIN_N];
            ce_pr_rpm_bin(b, CE_LIMP_OILMIN_N);
            for (i = 0; i < CE_LIMP_OILMIN_N; i++) {
                FEQ(lmc.min_oil_bins[i], b[i]); FEQ(lmc.min_oil_values[i], 0.0f);
            }
            ce_pr_rpm_bin(b, CE_LIMP_OILMAX_N);
            for (i = 0; i < CE_LIMP_OILMAX_N; i++) {
                FEQ(lmc.max_oil_bins[i], b[i]); FEQ(lmc.max_oil_values[i], 0.0f);
            }
        }
        FEQ(lmc.inj_duty_instant, 110.0f); FEQ(lmc.inj_duty_sustained, 96.0f);
        FEQ(lmc.inj_duty_sustained_timeout, 0.5f);
        TRUE_(lmc.cylinder_cleanup); FALSE_(lmc.kick_start_cranking);
        FEQ(lmc.gdi_t_hold_tot, 10000.0f);
    }
    /* launch: engine_configuration.cpp:505-511, MIN_launchTpsThreshold = 3 */
    {
        ce_launch_cfg lc2;
        ce_launch_cfg_defaults(&lc2);
        FALSE_(lc2.enabled); EQ(lc2.activation_mode, CE_LAUNCH_SWITCH);
        FEQ(lc2.speed_threshold, 30.0f); FEQ(lc2.tps_threshold, 3.0f);
        EQ(lc2.rpm, 3000); EQ(lc2.rpm_window, 500);
        FEQ(lc2.rpm_threshold, 0.0f); EQ(lc2.corrections_end_rpm, 0);
        FEQ(lc2.initial_cut_pct, 0.0f); FEQ(lc2.final_cut_pct, 0.0f);
        FALSE_(lc2.spark_cut_enable); FALSE_(lc2.fuel_cut_enable);
        FEQ(lc2.fuel_adder_pct, 0.0f); FALSE_(lc2.enable_retard);
        FEQ(lc2.timing_retard, 0.0f); FALSE_(lc2.smooth_retard);
        TRUE_(lc2.trq == 0);
    }
    /* nitrous: engine_configuration_defaults.h NITROUS_* */
    {
        ce_nos_cfg nc;
        ce_nos_cfg_defaults(&nc);
        FALSE_(nc.enabled); EQ(nc.arming_method, CE_NOS_SWITCH);
        EQ(nc.lua_gauge_meaning, CE_NOS_LOWER); FEQ(nc.lua_gauge_arming_value, 0.0f);
        FEQ(nc.min_speed, 0.0f); FEQ(nc.min_tps, 80.0f); FEQ(nc.min_clt, 60.0f);
        FEQ(nc.max_map, 0.0f); FEQ(nc.max_afr, 14.0f);
        FEQ(nc.activation_rpm, 4000.0f); FEQ(nc.deactivation_rpm, 7000.0f);
        FEQ(nc.deactivation_rpm_window, 500.0f);
        FEQ(nc.fuel_adder_pct, 0.0f); FEQ(nc.ignition_retard, 0.0f);
    }
    /* DFCO: default_fuel.cpp setDefaultFuelCutParameters; the rest is not set (zero) */
    {
        ce_dfco_cfg dc;
        ce_dfco_cfg_defaults(&dc);
        FALSE_(dc.enabled); FALSE_(dc.requires_gear);
        FEQ(dc.clt, 60.0f); FEQ(dc.map, 30.0f); FEQ(dc.tps, 2.0f);
        FEQ(dc.rpm_high, 1500.0f); FEQ(dc.rpm_low, 1300.0f);
        FEQ(dc.vss_high, 0.0f); FEQ(dc.vss_low, 0.0f); FEQ(dc.delay, 0.0f);
        FEQ(dc.retard_deg, 0.0f); FEQ(dc.retard_ramp_in, 0.0f);
        FEQ(dc.sm_decel_rate, 0.0f);
    }
    /* setLinearCurve / efiRound / setRpmTableBin themselves */
    {
        float a[4];
        ce_pr_linear_curve(a, 4, 0.0f, 3.0f, 0.01f);
        FEQ(a[1], 1.0f); FEQ(a[3], 3.0f);
        ce_pr_linear_curve(a, 4, 3.0f, 0.0f, 1.0f);
        FEQ(a[1], 2.0f);
        TRUE_(ce_pr_is0(ce_pr_efi_round(-0.001f, 0.01f)));
        ce_pr_rpm_bin(a, 4);
        FEQ(a[0], 650.0f); FEQ(a[1], 800.0f); FEQ(a[2], 3750.0f); FEQ(a[3], 7000.0f);
    }
}

/* ======================================================== timers past the clock's wrap */
static void wrap_tests(void)
{
    /* the update functions run every 1000 s (limit: 35 min) over 4296 s: the 32-bit
       microsecond clock wraps at 4294.97 s; the timers must saturate as rusEFI's do */
    static const p_u32 STEP = 1000000000u;
    p_u32 now;
    int i;

    /* (a) ALS always on, requested continuously at idle: max duration 3 s is over */
    {
        ce_als_cfg c;
        ce_als a;
        ce_als_in in;
        ce_als_cfg_defaults(&c);
        c.enabled = 1;
        c.activation_mode = CE_ALS_ALWAYS;
        ce_als_init(&a);
        memset(&in, 0, sizeof(in));
        in.rpm = 900.0f; in.clt = 90.0f; in.intent_valid = 1; in.intent = 0.0f;
        now = 1000000u;
        in.now_us = now;
        ce_als_update(&a, &c, &in);
        TRUE_(a.is_antilag);
        now += 5000000u;
        in.now_us = now;
        ce_als_update(&a, &c, &in);
        FALSE_(a.is_antilag);
        for (i = 0; i < 6; i++) {
            now += STEP;
            in.now_us = now;
            ce_als_update(&a, &c, &in);
            FALSE_(a.is_antilag);
        }
    }

    /* (b) DFCO: retard ramp long over, throttle open since the last cut */
    {
        df f;
        df_setup(&f);
        f.c.retard_deg = 20.0f;
        f.c.retard_ramp_in = 1.0f;
        f.in.now_us = 1000000u;
        TRUE_(df_up(&f));
        f.in.tps = 50.0f;
        f.in.now_us = 2000000u;
        FALSE_(df_up(&f));
        now = 2000000u;
        for (i = 0; i < 6; i++) {
            now += STEP;
            f.in.now_us = now;
            FALSE_(df_up(&f));
            FEQ(ce_dfco_timing_retard(&f.d, &f.c, now), 0.0f);
        }
    }

    /* (c) torque reduction: the trigger held past the limited time does not re-arm */
    {
        ce_trq_cfg c;
        ce_trq t;
        ce_trq_in in;
        trq_setup(&c, 1, 1000.0f);
        ce_trq_init(&t);
        memset(&in, 0, sizeof(in));
        now = 1000u;
        trq_up(&t, &c, &in, now, 1, 1);
        TRUE_(t.time_cond);
        now += 2000000u;
        trq_up(&t, &c, &in, now, 1, 1);
        FALSE_(t.time_cond);
        for (i = 0; i < 6; i++) {
            now += STEP;
            trq_up(&t, &c, &in, now, 1, 1);
            TRUE_(t.trigger_pin_state);
            FALSE_(t.time_cond);
        }
    }

    /* (d) limp: time since the last cut, and the 30 s warning limiter */
    {
        lm m;
        lm_init(&m);
        m.c.boost_cut_pressure = 100.0f;
        m.c.boost_cut_hyst = 10.0f;
        m.in.map_valid = 1;
        m.in.map = 110.0f;
        now = 1000u;
        lm_up(&m, 1000.0f, now);
        EQ(m.l.warn, CE_LIMPW_BOOST);
        m.in.map = 80.0f;
        now += 1000000u;
        lm_up(&m, 1000.0f, now);
        TRUE_(INJ(&m));
        for (i = 0; i < 4; i++) {
            now += STEP;
            lm_up(&m, 1000.0f, now);
        }
        TRUE_(ce_limp_time_since_cut(&m.l, now) > 3000.0f);
        now += STEP;
        lm_up(&m, 1000.0f, now);
        TRUE_(ce_limp_time_since_cut(&m.l, now) > 3000.0f);   /* not "just cut" after the wrap */
        m.in.map = 110.0f;
        lm_up(&m, 1000.0f, now);
        EQ(m.l.warn, CE_LIMPW_BOOST);           /* the last warning is long ago */
    }

    /* the ETB override: allowElectronicThrottle() || etbIgnoreJamProtection */
    {
        lm m;
        lm_init(&m);
        ce_limp_report_etb_jammed(&m.l);
        lm_up(&m, 2000.0f, 0u);
        FALSE_(ce_limp_allow_etb(&m.l, 0));
        TRUE_(ce_limp_allow_etb(&m.l, 1));
    }
}

/* ============================================================ non-saturating LTFT cases */
static void ltft_ref_tests(void)
{
    /* numbers of rusEFI's own LongTermFuelTrim::learn/getTrims (copied verbatim and built
       with libfirmware's interpolation.h; 30 s time constant, deadband 0.5, +-25 %):
       region idle, banks 1.1 / 0.9 at rpm 900, load 34 for 150 s; then region cruise
       (time constant 100), banks 0.96 / 1.04 at rpm 1300, load 41 for 15 s */
    static ce_ltft_state st;
    ce_ltft l;
    ce_ltft_cfg c;
    ce_cl_result in, r;
    static const float pts[7][2] = { { 1100.0f, 30.0f }, { 900.0f, 34.0f }, { 1500.0f, 45.0f },
                                     { 650.0f, 20.0f }, { 1000.0f, 32.0f }, { 1400.0f, 25.0f },
                                     { 2000.0f, 60.0f } };
    static const float want1[7][2] = {
        { 1.05378866f, 0.946211338f }, { 1.01792955f, 0.982070446f }, { 1.0f, 1.0f },
        { 1.0f, 1.0f }, { 1.03346848f, 0.966531515f }, { 1.00896478f, 0.991035223f },
        { 1.0f, 1.0f } };
    static const float want2[7][2] = {
        { 1.05378866f, 0.946211338f }, { 1.01746762f, 0.982532382f },
        { 0.999884546f, 1.00011551f }, { 1.0f, 1.0f }, { 1.03314519f, 0.96685487f },
        { 1.00896478f, 0.991035223f }, { 1.0f, 1.0f } };
    int i;
    ltft_bins();
    ce_ltft_init(&l, &st);
    ltft_setup(&c, 1, 1);
    c.deadband = 0.5f;
    c.max_add = 25.0f;
    c.max_remove = 25.0f;
    in.region = CE_FT_IDLE;
    in.banks[0] = 1.1f; in.banks[1] = 0.9f;
    ltft_iter(&l, &st, &c, &in, 900.0f, 34.0f, 150, 1, 0);
    FEQ(l.accumulated[0], 0.0537886322f);
    FEQ(l.accumulated[1], -0.0537886322f);
    for (i = 0; i < 7; i++) {
        r = ce_ltft_get_trims(&l, &st, &c, pts[i][0], pts[i][1], g_load_bins, g_rpm_bins);
        FEQ(r.banks[0], want1[i][0]);
        FEQ(r.banks[1], want1[i][1]);
    }
    c.time_constant[CE_FT_CRUISE] = 100.0f;
    in.region = CE_FT_CRUISE;
    in.banks[0] = 0.96f; in.banks[1] = 1.04f;
    ltft_iter(&l, &st, &c, &in, 1300.0f, 41.0f, 15, 1, 0);
    FEQ(l.accumulated[0], 0.0517100468f);
    FEQ(l.accumulated[1], -0.051710058f);
    for (i = 0; i < 7; i++) {
        r = ce_ltft_get_trims(&l, &st, &c, pts[i][0], pts[i][1], g_load_bins, g_rpm_bins);
        FEQ(r.banks[0], want2[i][0]);
        FEQ(r.banks[1], want2[i][1]);
    }
    /* the load handshake: nothing learns or corrects while the load is pending */
    ce_ltft_load_begin(&l);
    TRUE_(l.load_pending);
    ltft_iter(&l, &st, &c, &in, 900.0f, 34.0f, 1, 1, 0);
    FALSE_(l.learning);
    r = ce_ltft_get_trims(&l, &st, &c, 1100.0f, 30.0f, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 1.0f);
    ce_ltft_loaded(&l, &st, 1);
    FALSE_(l.load_pending);
    r = ce_ltft_get_trims(&l, &st, &c, 1100.0f, 30.0f, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 1.05378866f);               /* a good load keeps the trims */
    ce_ltft_load_begin(&l);
    ce_ltft_loaded(&l, &st, 0);
    r = ce_ltft_get_trims(&l, &st, &c, 1100.0f, 30.0f, g_load_bins, g_rpm_bins);
    FEQ(r.banks[0], 1.0f);                      /* a failed load resets them */
}


/* TunerStudio's page 0x0200 and the record CEF5 (step 8): the trims as F32 on the wire, whole and partial writes, refusals, the
   record round trip and the streaming source */
static void ltft_page_tests(void)
{
    static ce_ltft_state a, b;
    unsigned char buf[CE_LTFT_PAGE_SIZE], w[8];
    ce_ltft_src src;
    size_t i;
    p_u32 u;

    EQ(CE_LTFT_PAGE_SIZE, 2048);
    ce_ltft_state_reset(&a);
    ce_ltft_page_read(&a, 0, buf, sizeof(buf));
    for (i = 0; i < sizeof(buf); i++)
        EQ(buf[i], 0);
    /* a whole element: bank 2, load 3, rpm 5 = element 256 + 3 * 16 + 5 = 309, 0.125 = 0x3E000000 */
    u = 0x3E000000UL;
    w[0] = (unsigned char)(u & 0xFFu); w[1] = (unsigned char)((u >> 8) & 0xFFu);
    w[2] = (unsigned char)((u >> 16) & 0xFFu); w[3] = (unsigned char)(u >> 24);
    EQ(ce_ltft_page_write(&a, 309u * 4u, w, 4), 1);
    FEQ(a.trims[1][3][5], 0.125f);
    EQ(ce_ltft_page_write(&a, 309u * 4u, w, 4), 0);              /* the same value: no change */
    /* the same element in two halves, the low half first: 0.125 -> 0.0625 = 0x3D800000 */
    u = 0x3D800000UL;
    w[0] = (unsigned char)(u & 0xFFu); w[1] = (unsigned char)((u >> 8) & 0xFFu);
    w[2] = (unsigned char)((u >> 16) & 0xFFu); w[3] = (unsigned char)(u >> 24);
    (void)ce_ltft_page_write(&a, 309u * 4u + 2u, w + 2, 2);        /* 0x3D80 0000: the high half only: 0.0625 with the low bytes 0 */
    FEQ(a.trims[1][3][5], 0.0625f);
    (void)ce_ltft_page_write(&a, 309u * 4u, w, 2);
    FEQ(a.trims[1][3][5], 0.0625f);
    /* a value outside 35 percent, a NaN and an infinity are not taken */
    u = 0x3F000000UL;                                              /* 0.5 */
    w[0] = (unsigned char)(u & 0xFFu); w[1] = (unsigned char)((u >> 8) & 0xFFu);
    w[2] = (unsigned char)((u >> 16) & 0xFFu); w[3] = (unsigned char)(u >> 24);
    EQ(ce_ltft_page_write(&a, 0, w, 4), CE_LTFT_W_REFUSED);                       /* refused: the caller answers with an error */
    FEQ(a.trims[0][0][0], 0.0f);
    w[0] = 0; w[1] = 0; w[2] = 0xC0; w[3] = 0x7F;                  /* NaN */
    EQ(ce_ltft_page_write(&a, 4, w, 4), CE_LTFT_W_REFUSED);
    w[0] = 0; w[1] = 0; w[2] = 0x80; w[3] = 0x7F;                  /* +Inf */
    EQ(ce_ltft_page_write(&a, 8, w, 4), CE_LTFT_W_REFUSED);
    FEQ(a.trims[0][0][1], 0.0f);
    /* an element split by a chunk boundary: the first half alone makes a value the page refuses (0x3EB3FFFF is above 0.35), so it
       is held; the second half completes 0x3EB33333 (0.35, the limit), which is taken. The element held 0x3E99FFFF (0.3). */
    u = 0x3E99FFFFUL;
    w[0] = (unsigned char)(u & 0xFFu); w[1] = (unsigned char)((u >> 8) & 0xFFu);
    w[2] = (unsigned char)((u >> 16) & 0xFFu); w[3] = (unsigned char)(u >> 24);
    EQ(ce_ltft_page_write(&a, 20u * 4u, w, 4), 1);
    u = 0x3EB33333UL;
    w[0] = (unsigned char)(u & 0xFFu); w[1] = (unsigned char)((u >> 8) & 0xFFu);
    w[2] = (unsigned char)((u >> 16) & 0xFFu); w[3] = (unsigned char)(u >> 24);
    EQ(ce_ltft_page_write(&a, 20u * 4u + 2u, w + 2, 2), 0);        /* held, the element keeps its value */
    CHECK(a.trims[0][1][4] < 0.31f);
    EQ(ce_ltft_page_write(&a, 20u * 4u, w, 2), 1);
    FEQ(a.trims[0][1][4], 0.35f);
    /* a split element that never forms a value: refused when its last byte is written, and nothing is held afterwards */
    w[0] = 0; w[1] = 0; w[2] = 0x80; w[3] = 0x7F;                  /* +Inf in two halves */
    EQ(ce_ltft_page_write(&a, 24u * 4u + 2u, w + 2, 2), 0);        /* 0x7F80 with the old low bytes 0 is +Inf: held */
    EQ(ce_ltft_page_write(&a, 24u * 4u, w, 2), CE_LTFT_W_REFUSED);
    FEQ(a.trims[0][1][8], 0.0f);
    EQ(a.hold_mask, 0);
    /* a mixed chunk: element 30 valid (0.125), element 31 NaN: the valid one is taken and reported as changed, the NaN refused */
    w[0] = 0; w[1] = 0; w[2] = 0; w[3] = 0x3E;                     /* 0x3E000000 = 0.125 */
    w[4] = 0; w[5] = 0; w[6] = 0xC0; w[7] = 0x7F;                  /* NaN */
    EQ(ce_ltft_page_write(&a, 30u * 4u, w, 8), CE_LTFT_W_CHANGED | CE_LTFT_W_REFUSED);
    FEQ(a.trims[0][1][14], 0.125f);
    FEQ(a.trims[0][1][15], 0.0f);
    /* past the page: ignored */
    EQ(ce_ltft_page_write(&a, (size_t)CE_LTFT_PAGE_SIZE, w, 4), 0);
    /* the record and its source */
    ce_ltft_src_init(&src, &a);
    EQ(src.src.len(src.src.ctx, CE_PG_LTFT), CE_LTFT_PAGE_SIZE);
    src.src.read(src.src.ctx, CE_PG_LTFT, 0, buf, sizeof(buf));
    EQ(ce_ltft_load_record(&b, buf, sizeof(buf)), 1);
    FEQ(b.trims[1][3][5], 0.0625f);
    EQ(ce_ltft_load_record(&b, buf, 4), 1);                         /* a trimmed record: the rest is zero */
    FEQ(b.trims[1][3][5], 0.0f);
    EQ(ce_ltft_load_record(&b, (const unsigned char *)0, 0), 1);
    buf[3] = 0x7F; buf[2] = 0x80; buf[1] = 0; buf[0] = 0;          /* an infinity in the record: refused, trims reset */
    EQ(ce_ltft_load_record(&b, buf, sizeof(buf)), 0);
    FEQ(b.trims[0][0][0], 0.0f);
    EQ(ce_ltft_load_record(&b, buf, sizeof(buf) + 4u), 0);          /* too long */
}

void test_prot(void)
{
    fx_inexact_begin();
    ltft_page_tests();
    limp_basic();
    limp_boost();
    limp_oil();
    limp_misc();
    launch_tests();
    traction_tests();
    shift_tests();
    nitrous_tests();
    antilag_tests();
    dfco_tests();
    ltft_tests();
    launch_suites();
    coasting_tests();
    defaults_tests();
    wrap_tests();
    ltft_ref_tests();
    /* The inputs the tune's storage or limits change (the old float struct is written into the tune, tests/fx_prot.c): the
       fields the rusEFI tests of this file write with a value that is not the one the library then reads. The list is exact. */
    {
        static const char *const lim[] = {
            "minimumOilPressureBins",     /* 650 rpm: U08 in steps of 100 rpm, read back as 700 (rusEFI's storage) */
            "maximumOilPressureBins",     /* the same */
            "minimumOilPressureValues",   /* 75 kPa: U08 in steps of 10 kPa, read back as 80 */
            "boostCutPressure",           /* limit 650 kPa (rusEFI's .ini): boostCutUint8Overflow's 1500 kPa runs at 650 kPa; the pressure is above a byte's 255 either way */
            "dfcoRetardDeg"               /* limit 30 degrees: the 90 of the old test runs at 30 */
        };
        (void)fx_inexact_check("test_prot: inexact fixture inputs", lim, (int)(sizeof(lim) / sizeof(lim[0])));
    }

}
