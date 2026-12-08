/* test_etb.c - the electronic throttle library: ETB controller (ce_etb), DC motor and
 * TLE9201 (ce_dcm), position sensors (ce_etbsens), float PID (ce_fpid).
 * Translated from rusEFI unit_tests/tests/actuators/test_etb.cpp, test_etb_integrated.cpp,
 * test_dc_motor.cpp, test_dc_hardware_pool.cpp (TooHighEtbFrequencyIsFatal),
 * unit_tests/tests/sensor/redundant.cpp and unit_tests/tests/test_pid.cpp (Pid) at
 * 4185dc5, (C) rusEFI contributors, GPL v3. The expected values are rusEFI's; every test
 * keeps rusEFI's name in a comment. Where rusEFI mocks an object (StrictMock<MockMotor>,
 * MockVp3d) the test uses the real ce_dcm or a small function and checks the same
 * calls through the motor's state. Not translated: EtbLifetime (C++ static object
 * lifetime), sentTps* (SENT input), the HbridgeGpio* pool tests (GPIO chip driver). The TPS
 * smoothing / init_tps / linear function tests are in their own section below (it names
 * the few cases left out: SENT, OBD and external-provider registry checks).
 * Tests after "own tests" are not rusEFI's (autotune, auto calibration, bench test,
 * limp state, init_tps checks, defaults, TLE9201 protocol). */
#include <string.h>
#include "t.h"
#include "ce_etb.h"
#include "ce_fmath.h"

/* ---------------------------------------------------------------- float checks */

static void mix_f(float f)
{
    p_u32 u = 0;
    if (sizeof(float) == 4) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static void fnear(float got, float want, float eps, const char *what, int line)
{
    float d = got - want;
    mix_f(got);
    if (d < 0.0f) {
        d = -d;
    }
    if (ce_fisnan(got) || !(d <= eps)) {
        t_check(0, what, __FILE__, line);
    } else {
        t_check(1, what, __FILE__, line);
    }
}

/* EXPECT_FLOAT_EQ: equal within 4 ULP (gtest's FloatingPoint::AlmostEquals), NaN never equal */
static p_u32 ulp_biased(float f)
{
    p_u32 u = 0;
    if (sizeof(float) == 4) {
        memcpy(&u, &f, 4);
    }
    return (u & 0x80000000u) != 0u ? (~u + 1u) : (u | 0x80000000u);
}

static void fulp(float got, float want, const char *what, int line)
{
    p_u32 a, b, d;
    mix_f(got);
    if (ce_fisnan(got) || ce_fisnan(want)) {
        t_check(0, what, __FILE__, line);
        return;
    }
    a = ulp_biased(got);
    b = ulp_biased(want);
    d = a > b ? a - b : b - a;
    t_check(d <= 4u, what, __FILE__, line);
}

/* EXPECT_NEAR(want, got, eps) */
#define FN(got, want, eps) fnear((got), (want), (eps), #got " ~ " #want, __LINE__)
#define FEQ(got, want) fulp((got), (want), #got " == " #want, __LINE__)

/* ---------------------------------------------------------------- fixtures */

static ce_etb_cfg C;
static ce_etb_senscfg SC;
static ce_etb_limp L;
static ce_etb_env env;

static ce_res bad(void)
{
    return ce_res_err(CE_SR_UNKNOWN);
}

/* a fresh test engine: no sensors, default tune, time 0 */
static void fresh(void)
{
    int i;
    memset(&env, 0, sizeof(env));
    env.board_adjust = NULL;
    env.ts = NULL;
    for (i = 0; i < CE_POS_COUNT; i++) {
        env.pos[i].val = bad();
    }
    env.pedal.val = bad();
    env.driver_intent = bad();
    ce_etb_defaults(&C);
    ce_etb_senscfg_defaults(&SC);
    ce_etb_limp_init(&L);
}

/* Sensor::setMockValue(type, value, mockRedundant) */
static void set_pos(int slot, float v, p_bool redundant)
{
    env.pos[slot].val = ce_res_val(v);
    env.pos[slot].present = P_TRUE;
    env.pos[slot].redundant = redundant;
}

static void set_pedal(float v, p_bool redundant)
{
    env.pedal.val = ce_res_val(v);
    env.pedal.present = P_TRUE;
    env.pedal.redundant = redundant;
}

/* Sensor::resetMockValue(AcceleratorPedal) */
static void reset_pedal(void)
{
    env.pedal.val = bad();
    env.pedal.present = P_FALSE;
    env.pedal.redundant = P_FALSE;
}

static float pass_fn(const void *ctx, float rpm, float y)   /* mock pedal map: pedal -> target */
{
    (void)ctx;
    (void)rpm;
    return y;
}

static float c80_fn(const void *ctx, float rpm, float y)    /* mock pedal map: always 80 % */
{
    (void)ctx;
    (void)rpm;
    (void)y;
    return 80.0f;
}

static float c50_fn(const void *ctx, float rpm, float y)
{
    (void)ctx;
    (void)rpm;
    (void)y;
    return 50.0f;
}

static ce_etb E;
static ce_dcm M;

/* an etb of slot `index` (0: EtbController1, 1: EtbController2) */
static void mk(int index)
{
    ce_etb_create(&E, index, &C, &L);
}

static void mk_motor(void)
{
    ce_dcm_init(&M);
    /* a configured bridge (an unconfigured one stays disabled, see TwoPinDcMotor::set) */
    ce_dcm_configure(&M, P_TRUE, P_TRUE, P_TRUE, P_FALSE);
}

static float sp(void)                 /* getSetpoint().value_or(-1) */
{
    float v;
    if (!ce_etb_setpoint(&E, &env, &v)) {
        return -1.0f;
    }
    return v;
}

/* ---------------------------------------------------------------- initialization */

/* TEST(etb, initializationNoPedal) */
static void t_init_no_pedal(void)
{
    ce_etbs s;
    fresh();
    ce_etbs_create(&s, &C, &SC);
    /* no throttles can be initialized (no sensors), no pedal: no error */
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_OK);
    CHECK(!s.limp.fatal);
    EQ(s.e[0].function, CE_DC_THROTTLE1);   /* init(DC_Throttle1) was called and failed */
    EQ(s.e[1].function, CE_DC_THROTTLE2);
    EQ(s.e[0].etbErrorCode, CE_ETBST_TPS_ERROR);
}

/* TEST(etb, initializationMissingThrottle) */
static void t_init_missing_throttle(void)
{
    ce_etbs s;
    fresh();
    C.funcs[0] = CE_DC_NONE;
    C.funcs[1] = CE_DC_NONE;
    ce_etbs_create(&s, &C, &SC);
    /* "Must have a sensor configured before init" */
    set_pedal(0.0f, P_TRUE);
    env.pedal_primary_present = P_TRUE;
    /* a pedal is configured but no throttles: criticalError */
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_ERR_NO_ETB);
    CHECK(s.limp.fatal);
    EQ(s.e[0].function, CE_DC_NONE);          /* init() was not called */
}

/* TEST(etb, initializationSingleThrottle) */
static void t_init_single(void)
{
    ce_etbs s;
    fresh();
    C.funcs[0] = CE_DC_THROTTLE1;
    C.funcs[1] = CE_DC_NONE;
    ce_etbs_create(&s, &C, &SC);
    set_pedal(0.0f, P_TRUE);
    env.pedal_primary_present = P_TRUE;
    set_pos(CE_POS_TPS1, 25.0f, P_TRUE);
    EQ(ce_etbs_init(&s, &env, P_FALSE), CE_ETB_OK);
    EQ(s.e[0].function, CE_DC_THROTTLE1);
    CHECK(s.e[0].pid.par == &C.etb);
    CHECK(s.e[0].pedal_fn != NULL);
    EQ(s.e[0].state, CE_ETBS_SUCCESSFUL_INIT);
    EQ(s.e[1].function, CE_DC_NONE);         /* init(DC_None) never called */
}

/* TEST(etb, initializationSingleThrottleInSecondSlot) */
static void t_init_second_slot(void)
{
    ce_etbs s;
    fresh();
    C.funcs[0] = CE_DC_NONE;
    C.funcs[1] = CE_DC_THROTTLE1;
    ce_etbs_create(&s, &C, &SC);
    set_pedal(0.0f, P_TRUE);
    env.pedal_primary_present = P_TRUE;
    set_pos(CE_POS_TPS1, 25.0f, P_TRUE);
    EQ(ce_etbs_init(&s, &env, P_FALSE), CE_ETB_OK);
    EQ(s.e[0].function, CE_DC_NONE);
    EQ(s.e[1].function, CE_DC_THROTTLE1);
    CHECK(s.e[1].pid.par == &C.etb);
    CHECK(s.e[1].pedal_fn != NULL);
}

/* TEST(etb, initializationDualThrottle) */
static void t_init_dual(void)
{
    ce_etbs s;
    fresh();
    ce_etbs_create(&s, &C, &SC);
    set_pedal(0.0f, P_TRUE);
    env.pedal_primary_present = P_TRUE;
    set_pos(CE_POS_TPS1, 25.0f, P_TRUE);
    set_pos(CE_POS_TPS2, 25.0f, P_TRUE);
    EQ(ce_etbs_init(&s, &env, P_FALSE), CE_ETB_OK);
    EQ(s.e[0].function, CE_DC_THROTTLE1);
    EQ(s.e[1].function, CE_DC_THROTTLE2);
    CHECK(s.e[0].pid.par == &C.etb);
    CHECK(s.e[1].pid.par == &C.etb);
    CHECK(ce_etb_is_etb_mode(&s.e[0]) && ce_etb_is_etb_mode(&s.e[1]));
}

/* TEST(etb, initializationWastegate) */
static void t_init_wastegate(void)
{
    ce_etbs s;
    fresh();
    C.funcs[0] = CE_DC_WASTEGATE;
    C.funcs[1] = CE_DC_NONE;
    ce_etbs_create(&s, &C, &SC);
    EQ(ce_etbs_init(&s, &env, P_FALSE), CE_ETB_OK);
    EQ(s.e[0].function, CE_DC_WASTEGATE);
    CHECK(s.e[0].pid.par == &C.ewg);
    CHECK(!ce_etb_is_etb_mode(&s.e[0]));
    EQ(s.e[1].function, CE_DC_NONE);
}

/* TEST(etb, initializationNoFunction) */
static void t_init_no_function(void)
{
    fresh();
    mk(0);
    mk_motor();
    /* "When init called with DC_None, should ignore the provided params and return false" */
    CHECK(!ce_etb_init(&E, &env, CE_DC_NONE, &M, NULL, NULL, NULL));
    /* "This should no-op, it shouldn't call motor.set(float duty)" */
    ce_etb_set_output(&E, &env, P_TRUE, 0.5f);
    FEQ(ce_dcm_get(&M), 0.0f);
    EQ(E.state, CE_ETBS_NO_MOTOR);
}

/* TEST(etb, initializationNotRedundantTps) */
static void t_init_not_redundant_tps(void)
{
    fresh();
    mk(0);
    set_pedal(0.0f, P_TRUE);
    set_pos(CE_POS_TPS1, 0.0f, P_FALSE);
    CHECK(!ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, NULL, NULL));
    EQ(E.etbErrorCode, CE_ETBST_REDUNDANCY);
}

/* TEST(etb, initializationNotRedundantPedal) */
static void t_init_not_redundant_pedal(void)
{
    fresh();
    mk(0);
    set_pedal(0.0f, P_FALSE);
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    /* "we require redundancy at runtime, not at initialization time" */
    CHECK(ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, NULL, NULL));
}

/* TEST(etb, initializationNoSensor) */
static void t_init_no_sensor(void)
{
    fresh();
    mk(0);
    set_pedal(0.0f, P_TRUE);
    CHECK(!ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, NULL, NULL));
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    CHECK(ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, NULL, NULL));
}

/* TEST(etb, initializationNoThrottles) */
static void t_init_no_throttles(void)
{
    ce_etbs s;
    fresh();
    ce_etbs_create(&s, &C, &SC);
    /* no pedal - don't init ETBs; not redundant TPS (aka cable throttle) */
    reset_pedal();
    set_pos(CE_POS_TPS1, 0.0f, P_FALSE);
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_OK);
    CHECK(!s.limp.fatal);
}

/* TEST(etb, idlePlumbing) */
static void t_idle_plumbing(void)
{
    ce_etbs s;
    fresh();
    ce_etbs_create(&s, &C, &SC);
    ce_etbs_set_idle(&s, 33.0f);
    FEQ(s.e[0].idle_position, 33.0f);
    FEQ(s.e[1].idle_position, 33.0f);
}

/* ---------------------------------------------------------------- setpoint */

/* TEST(etb, testSetpointOnlyPedal) */
static void t_setpoint_only_pedal(void)
{
    float v;
    fresh();
    mk(0);
    /* "Uninitialized ETB must return unexpected (and not deference a null pointer)" */
    CHECK(!ce_etb_setpoint(&E, &env, &v));

    /* "Must have TPS & PPS initialized for ETB setup" */
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    CHECK(ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, pass_fn, NULL));

    /* "Check endpoints and midpoint" */
    set_pedal(0.0f, P_TRUE);
    FN(sp(), 1.0f, 0.0f);
    set_pedal(50.0f, P_TRUE);
    FN(sp(), 50.0f, 0.0f);
    set_pedal(100.0f, P_TRUE);
    FN(sp(), 100.0f, 0.0f);

    /* "Test some floating point pedal/output values" */
    set_pedal(50.8302f, P_TRUE);
    FN(sp(), 50.8302f, 1e-4f);
    set_pedal(51.6605f, P_TRUE);
    FN(sp(), 51.6605f, 1e-4f);

    /* "Valid but out of range - should clamp to [0, 100]" */
    set_pedal(-5.0f, P_TRUE);
    FN(sp(), 1.0f, 0.0f);
    set_pedal(105.0f, P_TRUE);
    FN(sp(), 100.0f, 0.0f);

    /* "Test invalid pedal position - should give 0 position" */
    reset_pedal();
    FN(sp(), 1.0f, 0.0f);

    /* "Check that adjustable clamping works correctly" */
    set_pedal(0.0f, P_TRUE);
    FN(sp(), 1.0f, 0.0f);

    C.max_position = 90;
    set_pedal(85.0f, P_TRUE);
    FN(sp(), 85.0f, 0.0f);
    set_pedal(90.0f, P_TRUE);
    FN(sp(), 90.0f, 0.0f);
    set_pedal(95.0f, P_TRUE);
    FN(sp(), 90.0f, 0.0f);
}

static float g_trim_rpm, g_trim_target;
static int g_trim_calls;

static float trim4_fn(const void *ctx, float rpm, float target)
{
    (void)ctx;
    g_trim_rpm = rpm;
    g_trim_target = target;
    g_trim_calls++;
    return 4.0f;
}

/* TEST(etb, setpointSecondThrottleTrim) */
static void t_setpoint_second_trim(void)
{
    fresh();
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    mk(1);
    /* "Should get called with the un-adjusted setpoint" */
    ce_etb_set_trim_map(&E, trim4_fn, NULL);
    g_trim_calls = 0;
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, pass_fn, NULL);
    set_pedal(47.0f, P_TRUE);
    FN(sp(), 51.0f, 0.0f);
    EQ(g_trim_calls, 1);
    FN(g_trim_rpm, 0.0f, 0.0f);
    FN(g_trim_target, 47.0f, 0.0f);
}

/* TEST(etb, setpointIdle) */
static void t_setpoint_idle(void)
{
    fresh();
    /* "Use ETB for idle, but don't give it any range (yet)" */
    C.idle_range = 0.0f;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, pass_fn, NULL);

    /* "No idle range, should just pass pedal" */
    set_pedal(0.0f, P_TRUE);
    FN(sp(), 1.0f, 0.0f);
    set_pedal(50.0f, P_TRUE);
    FN(sp(), 50.0f, 0.0f);

    /* "Idle should now have 10% range" */
    C.idle_range = 10.0f;

    /* "50% idle position should increase setpoint by 5% when closed, and 0% when open" */
    ce_etb_set_idle_position(&E, 50.0f);
    set_pedal(0.0f, P_TRUE);
    FEQ(sp(), 5.0f);
    set_pedal(50.0f, P_TRUE);
    FEQ(sp(), 52.5f);
    set_pedal(100.0f, P_TRUE);
    FEQ(sp(), 100.0f);

    /* "100% setpoint should increase by 10% closed, scaled 0% at wot" */
    ce_etb_set_idle_position(&E, 100.0f);
    set_pedal(0.0f, P_TRUE);
    FEQ(sp(), 10.0f);
    set_pedal(50.0f, P_TRUE);
    FEQ(sp(), 55.0f);
    set_pedal(100.0f, P_TRUE);
    FEQ(sp(), 100.0f);

    /* "125% setpoint should clamp to 10% increase" */
    ce_etb_set_idle_position(&E, 125.0f);
    set_pedal(0.0f, P_TRUE);
    FEQ(sp(), 10.0f);
    set_pedal(50.0f, P_TRUE);
    FEQ(sp(), 55.0f);
}

/* TEST(etb, setpointRevLimit) */
static void t_setpoint_rev_limit(void)
{
    fresh();
    /* "Configure 5000 limit start, with 750 rpm taper" */
    C.rev_limit_start = 5000;
    C.rev_limit_range = 750;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, c80_fn, NULL);

    env.rpm = 1000.0f;                 /* "Below threshold, should return unadjusted" */
    FN(sp(), 80.0f, 1e-4f);
    env.rpm = 5000.0f;                 /* "At threshold" */
    FN(sp(), 80.0f, 1e-4f);
    env.rpm = 5375.0f;                 /* "Middle of range, should return half" */
    FN(sp(), 40.0f, 1e-4f);
    env.rpm = 5750.0f;                 /* "At limit+range, should return 0" (min position 1) */
    FN(sp(), 1.0f, 1e-4f);
    env.rpm = 6000.0f;                 /* "Above limit+range" */
    FN(sp(), 1.0f, 1e-4f);
}

/* TEST(etb, revLimitIndicatorClearsAfterLimiterDisabled) */
static void t_rev_limit_indicator(void)
{
    fresh();
    C.rev_limit_start = 5000;
    C.rev_limit_range = 750;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, c80_fn, NULL);

    env.rpm = 1000.0f;
    FN(sp(), 80.0f, 1e-4f);
    CHECK(!E.etbRevLimitActive);

    /* "limiter pulls the throttle back" */
    env.rpm = 5375.0f;
    FN(sp(), 40.0f, 1e-4f);
    CHECK(E.etbRevLimitActive);

    /* "limiter turned off in the tune: the throttle is no longer limited..." */
    C.rev_limit_start = 0;
    FN(sp(), 80.0f, 1e-4f);
    /* "...and the indicator agrees" */
    CHECK(!E.etbRevLimitActive);
}

/* TEST(etb, setpointNoPedalMap) */
static void t_setpoint_no_pedal_map(void)
{
    float v;
    fresh();
    mk(0);
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    /* "Don't pass a pedal map" */
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, NULL, NULL);
    CHECK(!ce_etb_setpoint(&E, &env, &v));
    EQ(E.state, CE_ETBS_NO_PEDAL);
}

/* TEST(etb, setpointIdleValveController) */
static void t_setpoint_idle_valve(void)
{
    fresh();
    mk(0);
    ce_etb_init(&E, &env, CE_DC_IDLE, NULL, NULL, NULL, NULL);
    ce_etb_set_idle_position(&E, 0.0f);
    FEQ(sp(), 0.0f);
    ce_etb_set_idle_position(&E, 50.0f);
    FEQ(sp(), 50.0f);
    ce_etb_set_idle_position(&E, 100.0f);
    FEQ(sp(), 100.0f);
    /* "Out of range should be clamped" */
    ce_etb_set_idle_position(&E, -10.0f);
    FEQ(sp(), 0.0f);
    ce_etb_set_idle_position(&E, 110.0f);
    FEQ(sp(), 100.0f);
}

/* TEST(etb, setpointWastegateController) */
static void t_setpoint_wastegate(void)
{
    fresh();
    mk(0);
    ce_etb_init(&E, &env, CE_DC_WASTEGATE, NULL, NULL, NULL, NULL);
    ce_etb_set_wastegate_position(&E, 0.0f);
    FEQ(sp(), 0.0f);
    ce_etb_set_wastegate_position(&E, 50.0f);
    FEQ(sp(), 50.0f);
    ce_etb_set_wastegate_position(&E, 100.0f);
    FEQ(sp(), 100.0f);
    ce_etb_set_wastegate_position(&E, -10.0f);
    FEQ(sp(), 0.0f);
    ce_etb_set_wastegate_position(&E, 110.0f);
    FEQ(sp(), 100.0f);
}

/* TEST(etb, setpointLuaAdder) */
static void t_setpoint_lua(void)
{
    const p_u32 start = 1000000u;
    fresh();
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, c50_fn, NULL);

    /* "No adjustment, should be unadjusted" */
    ce_etb_set_lua_adjustment(&E, &env, 0.0f);
    FN(sp(), 50.0f, 0.0f);
    /* "Normal adjustments should do as expected" */
    ce_etb_set_lua_adjustment(&E, &env, 10.0f);
    FN(sp(), 60.0f, 0.0f);
    ce_etb_set_lua_adjustment(&E, &env, -10.0f);
    FN(sp(), 40.0f, 0.0f);
    /* "Crazy adjustments don't cause unreasonable target" */
    ce_etb_set_lua_adjustment(&E, &env, 1000.0f);
    FN(sp(), 100.0f, 0.0f);
    ce_etb_set_lua_adjustment(&E, &env, -1000.0f);
    FN(sp(), 1.0f, 0.0f);

    env.now_us = start;
    /* "Adjustment works immediately after setting" */
    ce_etb_set_lua_adjustment(&E, &env, 10.0f);
    FN(sp(), 60.0f, 0.0f);
    /* "Adjustment works 0.19 second after setting" */
    env.now_us = start + 190000u;
    FN(sp(), 60.0f, 0.0f);
    /* "Adjustment resets to 0 after 0.21 second" */
    env.now_us = start + 210000u;
    FN(sp(), 50.0f, 0.0f);
}

/* TEST(etb, etbTpsSensor) */
static void t_tps_sensor(void)
{
    float v;
    fresh();
    /* "Throw some distinct values on the TPS sensors so we can identify that we're
     * getting the correct one" */
    set_pos(CE_POS_TPS1, 25.0f, P_TRUE);
    set_pos(CE_POS_TPS2, 75.0f, P_TRUE);
    set_pos(CE_POS_WASTEGATE, 33.0f, P_FALSE);
    set_pos(CE_POS_IDLE, 66.0f, P_FALSE);
    set_pedal(0.0f, P_TRUE);

    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, NULL, NULL);
    CHECK(ce_etb_observe(&E, &env, &v));
    FN(v, 25.0f, 0.0f);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE2, NULL, NULL, NULL, NULL);
    CHECK(ce_etb_observe(&E, &env, &v));
    FN(v, 75.0f, 0.0f);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_WASTEGATE, NULL, NULL, NULL, NULL);
    CHECK(ce_etb_observe(&E, &env, &v));
    FN(v, 33.0f, 0.0f);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_IDLE, NULL, NULL, NULL, NULL);
    CHECK(ce_etb_observe(&E, &env, &v));
    FN(v, 66.0f, 0.0f);
}

/* ---------------------------------------------------------------- set output */

static void out_fixture(int function)
{
    fresh();
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    mk(0);
    mk_motor();
    CHECK(ce_etb_init(&E, &env, function, &M, NULL, NULL, NULL));
}

/* TEST(etb, setOutputInvalid) */
static void t_out_invalid(void)
{
    out_fixture(CE_DC_THROTTLE1);
    /* "Should be disabled in case of unexpected" */
    ce_etb_set_output(&E, &env, P_FALSE, 0.0f);
    CHECK(ce_dcm_disable_pin(&M));
    CHECK(M.msg != NULL);
}

/* TEST(etb, setOutputValid), setOutputValid2 */
static void t_out_valid(void)
{
    out_fixture(CE_DC_THROTTLE1);
    ce_etb_set_output(&E, &env, P_TRUE, 25.0f);       /* "enabled and value set" */
    CHECK(!ce_dcm_disable_pin(&M));
    FEQ(ce_dcm_get(&M), 0.25f);
    ce_etb_set_output(&E, &env, P_TRUE, -25.0f);
    CHECK(!ce_dcm_disable_pin(&M));
    FEQ(ce_dcm_get(&M), -0.25f);
}

/* TEST(etb, setOutputOutOfRangeHigh), setOutputOutOfRangeLow */
static void t_out_range(void)
{
    out_fixture(CE_DC_THROTTLE1);
    ce_etb_set_output(&E, &env, P_TRUE, 110.0f);      /* "Off scale - should get clamped to 90%" */
    CHECK(!ce_dcm_disable_pin(&M));
    FEQ(ce_dcm_get(&M), 0.90f);
    ce_etb_set_output(&E, &env, P_TRUE, -110.0f);
    FEQ(ce_dcm_get(&M), -0.90f);
}

/* TEST(etb, setOutputPauseControl) */
static void t_out_pause(void)
{
    out_fixture(CE_DC_THROTTLE1);
    C.pause = P_TRUE;                                 /* "Pause control - should get no output" */
    ce_etb_set_output(&E, &env, P_TRUE, 25.0f);
    CHECK(ce_dcm_disable_pin(&M));
    FEQ(ce_dcm_get(&M), 0.0f);                        /* set() was not called with a duty */
}

/* TEST(etb, setOutputLimpHome) */
static void t_out_limp(void)
{
    out_fixture(CE_DC_THROTTLE1);
    ce_etb_limp_fatal(&L);                            /* "Trip a fatal error" */
    ce_etb_set_output(&E, &env, P_TRUE, 25.0f);       /* "Should be disabled when in ETB limp mode" */
    CHECK(ce_dcm_disable_pin(&M));
    FEQ(ce_dcm_get(&M), 0.0f);
}

/* TEST(etb, dutyChannelReportsZeroWhileMotorDisabled) */
static void t_duty_channel(void)
{
    out_fixture(CE_DC_THROTTLE1);
    /* paused: the motor is disabled and never given a duty */
    C.pause = P_TRUE;
    ce_etb_set_output(&E, &env, P_TRUE, 25.0f);
    EQ(E.state, CE_ETBS_PAUSED);
    FEQ(E.duty_pct, 0.0f);
    /* control resumes: the driven duty is reported */
    C.pause = P_FALSE;
    ce_etb_set_output(&E, &env, P_TRUE, 25.0f);
    FEQ(ce_dcm_get(&M), 0.25f);
    FEQ(E.duty_pct, 25.0f);
    /* no valid output */
    ce_etb_set_output(&E, &env, P_FALSE, 0.0f);
    FEQ(E.duty_pct, 0.0f);
    /* same in limp mode */
    C.pause = P_FALSE;
    ce_etb_limp_fatal(&L);
    ce_etb_set_output(&E, &env, P_TRUE, 40.0f);
    EQ(E.state, CE_ETBS_LIMP_PROHIBITED);
    FEQ(E.duty_pct, 0.0f);
}

/* TEST(etb, closedLoopPid) */
static void t_closed_loop_pid(void)
{
    ce_pidcfg pid;
    fresh();
    memset(&pid, 0, sizeof(pid));
    pid.p = 5.0f;
    pid.max_value = 75;
    pid.min_value = -60;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, &pid, NULL, NULL);
    env.auto_tune = P_FALSE;                          /* "Disable autotune for now" */

    /* "Setpoint greater than actual, should be positive output" */
    FEQ(ce_etb_closed_loop(&E, &env, 50.0f, 40.0f), 50.0f);
    /* "Likewise but negative" */
    FEQ(ce_etb_closed_loop(&E, &env, 50.0f, 52.0f), -10.0f);
    /* "Test PID limiting" */
    FEQ(ce_etb_closed_loop(&E, &env, 50.0f, 70.0f), -60.0f);
    FEQ(ce_etb_closed_loop(&E, &env, 50.0f, 30.0f), 75.0f);
}

/* TEST(etb, jamDetection) */
static void t_jam_detection(void)
{
    fresh();
    env.ign_on = P_TRUE;                              /* "This only works when the ignition is on!" */
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    /* "Limit of 5%, 1 second" */
    C.jam_threshold = 5;
    C.jam_timeout = 50;                               /* x0.02 s */
    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, NULL, NULL);

    env.now_us = 0;
    /* "Reset timer while under error limit" */
    ce_etb_check_jam(&E, &env, 10.0f, 14.0f);
    FN(E.jamTimer, 0.0f, 0.0f);
    CHECK(!E.jamDetected);

    ce_etb_check_jam(&E, &env, 10.0f, 16.0f);         /* "Start a jam" */

    /* "Just under time limit, no jam yet" */
    env.now_us = 900000u;
    ce_etb_check_jam(&E, &env, 10.0f, 16.0f);
    FN(E.jamTimer, 0.9f, 1e-3f);
    CHECK(!E.jamDetected);

    /* "Above the time limit, jam detected!" */
    env.now_us = 1100000u;
    ce_etb_check_jam(&E, &env, 10.0f, 16.0f);
    CHECK(E.jamDetected);
    /* and the limp manager cut the ETB and set the 1500 rpm limit */
    CHECK(!L.allow_etb);
    EQ(L.fault_rev_limit, 1500);
}

/* TEST(etb, dcWastegateDisabledWithInvalidOutput) */
static void t_dc_wastegate_invalid(void)
{
    out_fixture(CE_DC_WASTEGATE);
    ce_etb_set_output(&E, &env, P_FALSE, 0.0f);
    CHECK(ce_dcm_disable_pin(&M));
    EQ(E.state, CE_ETBS_NO_OUTPUT);

    /* "a valid output is driven again, even with throttle control paused and limp active" */
    C.pause = P_TRUE;
    ce_etb_limp_fatal(&L);
    ce_etb_set_output(&E, &env, P_TRUE, 25.0f);
    CHECK(!ce_dcm_disable_pin(&M));
    FEQ(ce_dcm_get(&M), 0.25f);
    EQ(E.state, CE_ETBS_NOT_ETB);

    ce_etb_set_output(&E, &env, P_FALSE, 0.0f);       /* UnexpectedCode::Timeout */
    CHECK(ce_dcm_disable_pin(&M));
    EQ(E.state, CE_ETBS_NO_OUTPUT);
}

/* TEST(etb, jamTimerRestartsAfterThrottleWasNotCommanded) */
static void t_jam_timer_restarts(void)
{
    int ms;
    fresh();
    env.ign_on = P_TRUE;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    C.jam_threshold = 5;
    C.jam_timeout = 50;                               /* 1 s */
    mk(0);
    mk_motor();
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, &M, NULL, NULL, NULL);

    env.now_us = 0;
    /* "commanded and on target" */
    ce_etb_check_jam(&E, &env, 10.0f, 10.0f);
    CHECK(!E.jamDetected);

    /* "ten seconds paused: the plate rests at its default position, away from the
     * target, while the control loop keeps running" */
    C.pause = P_TRUE;
    for (ms = 0; ms <= 10000; ms += 10) {
        env.now_us = (p_u32)ms * 1000u;
        ce_etb_check_jam(&E, &env, 10.0f, 16.0f);
        ce_etb_set_output(&E, &env, P_TRUE, 25.0f);
    }
    CHECK(!E.jamDetected);
    EQ(E.state, CE_ETBS_PAUSED);
    FN(E.jamTimer, 0.0f, 0.0f);

    /* "control resumes: the first sample with an error is not a jam" */
    C.pause = P_FALSE;
    ce_etb_check_jam(&E, &env, 10.0f, 16.0f);
    CHECK(!E.jamDetected);

    env.now_us = 10900000u;                           /* "0.9 second with the error, not yet" */
    ce_etb_check_jam(&E, &env, 10.0f, 16.0f);
    CHECK(!E.jamDetected);

    env.now_us = 11100000u;                           /* "the error lasted for the timeout: jammed" */
    ce_etb_check_jam(&E, &env, 10.0f, 16.0f);
    CHECK(E.jamDetected);

    /* "the limp manager now keeps the throttle disabled; the indicator stays on" */
    ce_etb_set_output(&E, &env, P_TRUE, 25.0f);
    EQ(E.state, CE_ETBS_LIMP_PROHIBITED);
    ce_etb_check_jam(&E, &env, 10.0f, 16.0f);
    CHECK(E.jamDetected);
}

/* setLinearCurve(array, from, to, precision): interpolateMsg then efiRound */
static float lin_val(int i, int n, float from, float to, float prec)
{
    float a = (from - to) / (0.0f - (float)(n - 1));
    float b = from - a * 0.0f;
    return (float)ce_f2i_round((a * (float)i + b) / prec) * prec;
}

/* TEST(etb, openLoopThrottle) */
static void t_open_loop_throttle(void)
{
    int i;
    out_fixture(CE_DC_THROTTLE1);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, NULL, NULL);
    /* "Map [0, 100] -> [-50, 50]" */
    for (i = 0; i < CE_ETB_BIAS_LEN; i++) {
        C.bias_bins[i] = lin_val(i, CE_ETB_BIAS_LEN, 0.0f, 100.0f, 0.01f);
        C.bias_values[i] = lin_val(i, CE_ETB_BIAS_LEN, -50.0f, 50.0f, 0.01f);
    }
    FN(ce_etb_open_loop(&E, 0.0f), -50.0f, 1e-4f);
    FN(ce_etb_open_loop(&E, 25.0f), -25.0f, 1e-4f);
    FN(ce_etb_open_loop(&E, 50.0f), 0.0f, 1e-4f);
    FN(ce_etb_open_loop(&E, 75.0f), 25.0f, 1e-4f);
    FN(ce_etb_open_loop(&E, 100.0f), 50.0f, 1e-4f);
}

/* TEST(etb, openLoopDCWastegate): the curve is int8 bins and int16 x0.01 values, so the
 * quantisation gives rusEFI's -24.48 and 0.47 */
static void t_open_loop_wastegate(void)
{
    int i;
    out_fixture(CE_DC_THROTTLE1);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_WASTEGATE, NULL, NULL, NULL, NULL);
    for (i = 0; i < CE_ETB_BIAS_LEN; i++) {
        C.wg_bias_bins[i] = (p_s8)ce_f2i(lin_val(i, CE_ETB_BIAS_LEN, 0.0f, 100.0f, 0.01f));
        C.wg_bias_values[i] = (p_s16)ce_f2i_round(
            lin_val(i, CE_ETB_BIAS_LEN, -50.0f, 50.0f, 0.01f) * 100.0f);
    }
    FN(ce_etb_open_loop(&E, 0.0f), -50.0f, 0.01f);
    /* EXPECT_NEAR(..., EPS2D) compares in double; a float -24.48f is 1e-7 off its double */
    FN(ce_etb_open_loop(&E, 25.0f), -24.48f, 0.01001f);
    FN(ce_etb_open_loop(&E, 50.0f), 0.47f, 0.01001f);
    FN(ce_etb_open_loop(&E, 75.0f), 25.51f, 0.01001f);
    FN(ce_etb_open_loop(&E, 100.0f), 50.0f, 0.01f);
}

/* TEST(etb, openLoopNonThrottle) */
static void t_open_loop_non_throttle(void)
{
    int i;
    fresh();
    mk(0);
    ce_etb_init(&E, &env, CE_DC_IDLE, NULL, NULL, NULL, NULL);
    for (i = 0; i < CE_ETB_BIAS_LEN; i++) {
        C.bias_bins[i] = lin_val(i, CE_ETB_BIAS_LEN, 0.0f, 100.0f, 0.01f);
        C.bias_values[i] = lin_val(i, CE_ETB_BIAS_LEN, -50.0f, 50.0f, 0.01f);
    }
    /* "Should all return 0, as non-throttles don't use open loop table" */
    FN(ce_etb_open_loop(&E, 0.0f), 0.0f, 0.0f);
    FN(ce_etb_open_loop(&E, 25.0f), 0.0f, 0.0f);
    FN(ce_etb_open_loop(&E, 50.0f), 0.0f, 0.0f);
    FN(ce_etb_open_loop(&E, 75.0f), 0.0f, 0.0f);
    FN(ce_etb_open_loop(&E, 100.0f), 0.0f, 0.0f);
}

/* TEST(etb, tractionControlEtbDrop) */
static void t_traction_control(void)
{
    int r, k;
    fresh();
    for (r = 0; r < CE_TC_SPEED_SIZE; r++) {
        for (k = 0; k < CE_TC_SLIP_SIZE; k++) {
            C.tc_drop[r][k] = -10;                     /* setTable(..., -10) */
        }
    }
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    mk(0);
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, NULL, NULL, pass_fn, NULL);

    set_pedal(47.0f, P_TRUE);
    FN(sp(), 37.0f, 0.0f);

    /* "test correct X/Y on table" */
    env.vehicle_speed = 40.0f;
    env.wheel_slip = 0.9f;
    C.tc_drop[0][0] = -15;
    C.tc_drop[0][1] = -15;
    C.tc_drop[CE_TC_SPEED_SIZE - 2][CE_TC_SLIP_SIZE - 2] = 15;
    C.tc_drop[CE_TC_SPEED_SIZE - 1][CE_TC_SLIP_SIZE - 1] = 15;

    /* "we expect here that the first values are 37, and the last on the rigth side of
     * the table are 62" */
    FN(sp(), 37.0f, 0.0f);
    env.vehicle_speed = 120.0f;
    env.wheel_slip = 1.2f;
    FN(sp(), 62.0f, 0.0f);
}

/* ---------------------------------------------------------------- integrated */

/* The sensors of test_etb_integrated.cpp, from ADC volts through initTps */
static ce_etb_sensors X;
static ce_etb_chan CH;
static ce_etb_adc ADC;

static void integ_sensors(float tps_pct, float pedal_pct)
{
    /* TPS 1: closed 0.5 V (100 counts), open 4.5 V (900); secondary the other way round */
    ADC.tps1_1 = ce_res_val(0.5f + 4.0f * tps_pct / 100.0f);
    ADC.tps1_2 = ce_res_val(4.5f - 4.0f * tps_pct / 100.0f);
    /* pedal: 0 V up, 5 V wot; secondary 5 V up, 0 V wot */
    ADC.pedal1 = ce_res_val(5.0f * pedal_pct / 100.0f);
    ADC.pedal2 = ce_res_val(5.0f - 5.0f * pedal_pct / 100.0f);
}

static void integ_setup(void)
{
    fresh();
    SC.tps1_min = 100;
    SC.tps1_max = 900;
    SC.tps1_sec_min = 900;
    SC.tps1_sec_max = 100;
    memset(&CH, 0, sizeof(CH));
    CH.tps1_1 = CH.tps1_2 = CH.pedal1 = CH.pedal2 = P_TRUE;
    memset(&ADC, 0, sizeof(ADC));
    ce_etb_sensors_init(&X, &SC, &CH);
    integ_sensors(25.0f, 0.0f);
}

static void integ_read(void)
{
    ce_etb_sensors_read(&X, &SC, &ADC, &env);
}

/* TEST(etb, integrated) */
static void t_integrated(void)
{
    ce_etbs s;
    ce_dcm *unused;
    integ_setup();
    ce_etbs_create(&s, &C, &SC);
    integ_read();
    CHECK(env.pos[CE_POS_TPS1].redundant);
    CHECK(env.pedal.redundant);
    FN(env.pos[CE_POS_TPS1].val.v, 25.0f, 1e-3f);
    EQ(s.e[0].reset_count + s.e[1].reset_count, 0);
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_OK);
    EQ(s.e[0].reset_count + s.e[1].reset_count, 1);   /* only throttle 1 has a sensor */
    EQ(ce_etbs_init(&s, &env, P_FALSE), CE_ETB_OK);
    EQ(s.e[0].reset_count + s.e[1].reset_count, 1);
    ce_etbs_set_idle(&s, 0.0f);
    unused = &s.m[0];
    (void)unused;

    /* pedal primary and secondary at 40 % */
    integ_sensors(25.0f, 40.0f);
    integ_read();
    FN(env.pedal.val.v, 40.0f, 1e-3f);
    ce_etb_update(&s.e[0], &env);
    FN(s.e[0].m_adjustedTarget, 40.0f, 1e-3f);

    set_pedal(10.0f, P_TRUE);
    ce_etb_update(&s.e[0], &env);
}

/* TEST(etb, failedPedalDisarmsAntilagAndClosesEtbTarget) */
static void t_failed_pedal_antilag(void)
{
    ce_pidcfg *pid;
    fresh();
    C.als_etb_add = 20;
    C.idle_range = 0.0f;
    C.min_position = 10;
    C.max_position = 100;
    env.rpm = 2000.0f;
    set_pos(CE_POS_TPS1, 10.0f, P_TRUE);
    set_pedal(20.0f, P_TRUE);
    env.driver_intent = ce_res_val(20.0f);
    mk(0);
    mk_motor();
    pid = &C.etb;
    CHECK(ce_etb_init(&E, &env, CE_DC_THROTTLE1, &M, pid, pass_fn, NULL));
    env.antilag_condition = P_FALSE;
    FN(sp(), 20.0f, 0.01f);

    env.sensors_should_work = P_TRUE;                 /* six seconds after ignition on */

    set_pedal(0.0f, P_TRUE);
    env.driver_intent = ce_res_val(0.0f);
    env.antilag_condition = P_TRUE;
    FN(sp(), 20.0f, 0.01f);

    env.driver_intent = bad();
    /* "A failed intent reading must not keep the previous anti-lag target." */
    FN(sp(), 1.0f, 0.01f);

    env.driver_intent = ce_res_val(0.0f);
    env.pedal.val = bad();
    /* "ETB must use its fault fallback even before anti-lag updates its state." */
    FN(sp(), 1.0f, 0.01f);
    env.driver_intent = bad();
    env.antilag_condition = P_FALSE;
    FN(sp(), 1.0f, 0.01f);
    ce_etb_update(&E, &env);
    CHECK(!ce_dcm_disable_pin(&M));
    CHECK(ce_dcm_get(&M) < 0.0f);
}

/* TEST(etb, intermittentTps) */
static void t_intermittent_tps(void)
{
    ce_etbs s;
    int i, bad_count = 0;
    fresh();
    ce_etbs_create(&s, &C, &SC);
    set_pos(CE_POS_TPS1, 25.0f, P_TRUE);
    set_pedal(10.0f, P_TRUE);
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_OK);
    env.sensors_should_work = P_TRUE;

    ce_etb_update(&s.e[0], &env);
    EQ(s.e[0].etbTpsErrorCounter, 0);
    EQ(s.e[0].etbErrorCode, 0);

    /* "Do some bad/good/bad/good cycles, make sure count keeps up" */
    for (i = 0; i < 50; i++) {
        env.pos[CE_POS_TPS1].val = bad();
        ce_etb_update(&s.e[0], &env);
        bad_count++;
        EQ(s.e[0].etbTpsErrorCounter, bad_count);
        EQ(s.e[0].etbErrorCode, CE_ETBST_TPS_ERROR);
        env.pos[CE_POS_TPS1].val = ce_res_val(20.0f);
        ce_etb_update(&s.e[0], &env);
    }
    /* "51st bad TPS should set etbErrorCode" */
    env.pos[CE_POS_TPS1].val = bad();
    ce_etb_update(&s.e[0], &env);
    CHECK(s.e[0].etbErrorCode != 0);
    EQ(s.e[0].etbErrorCode, CE_ETBST_INTERMITTENT_TPS);
    CHECK(ce_dcm_disable_pin(&s.m[0]));
}

/* TEST(etb, intermittentPps) */
static void t_intermittent_pps(void)
{
    ce_etbs s;
    int i, bad_count = 0;
    fresh();
    ce_etbs_create(&s, &C, &SC);
    set_pos(CE_POS_TPS1, 25.0f, P_TRUE);
    set_pedal(10.0f, P_TRUE);
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_OK);
    env.sensors_should_work = P_TRUE;

    ce_etb_update(&s.e[0], &env);
    EQ(s.e[0].etbPpsErrorCounter, 0);
    EQ(s.e[0].etbErrorCode, 0);

    for (i = 0; i < 50; i++) {
        env.pedal.val = bad();
        ce_etb_update(&s.e[0], &env);
        bad_count++;
        EQ(s.e[0].etbPpsErrorCounter, bad_count);
        EQ(s.e[0].etbErrorCode, 0);
        env.pedal.val = ce_res_val(20.0f);
        ce_etb_update(&s.e[0], &env);
    }
    /* "51st bad TPS should set etbErrorCode" */
    env.pedal.val = bad();
    ce_etb_update(&s.e[0], &env);
    CHECK(s.e[0].etbErrorCode != 0);
    EQ(s.e[0].etbErrorCode, CE_ETBST_INTERMITTENT_PPS);
}

/* ---------------------------------------------------------------- DC motor */

static ce_dcm DM;

/* TEST(DcMotor, Disable) */
static void t_dcm_disable(void)
{
    ce_dcm_init(&DM);
    EQ(DM.disable_writes, 2);       /* "once for initial disable, once for set(0)" */
    CHECK(DM.disable_level);
}

/* TEST(DcMotor, Disable2) */
static void t_dcm_disable2(void)
{
    ce_dcm_init(&DM);
    ce_dcm_disable(&DM, NULL);
    EQ(DM.disable_writes, 4);
}

/* TEST(DcMotor, Enable) */
static void t_dcm_enable(void)
{
    ce_dcm_init(&DM);
    EQ(DM.disable_writes, 2);       /* "Construction disables" */
    ce_dcm_enable(&DM);             /* "Then enable" */
    EQ(DM.disable_writes, 3);
    CHECK(!DM.disable_level);
    CHECK(DM.msg == NULL);
}

/* TEST(DcMotor, SetUnconfigured) */
static void t_dcm_unconfigured(void)
{
    ce_dcm_init(&DM);
    FEQ(ce_dcm_get(&DM), 0.0f);
    ce_dcm_set(&DM, 0.5f);
    EQ(DM.disable_writes, 3);
    /* "Readback should work even without configuration" */
    FEQ(ce_dcm_get(&DM), 0.5f);
}

static void dcm_pwm_mode(int type)
{
    ce_dcm_init(&DM);
    ce_dcm_set_type(&DM, type);
    ce_dcm_configure(&DM, P_TRUE, P_TRUE, P_TRUE, P_FALSE);
}

/* TEST(DcMotor, PwmEnablePinModePositive), PwmEnablePinModeNegative */
static void t_dcm_enable_pin_mode(void)
{
    dcm_pwm_mode(CE_DCM_PWM_ENABLE_PIN);
    ce_dcm_set(&DM, 0.5f);
    FN(DM.duty[0], 0.5f, 0.0f);
    FN(DM.duty[1], 1.0f, 0.0f);
    FN(DM.duty[2], 0.0f, 0.0f);
    dcm_pwm_mode(CE_DCM_PWM_ENABLE_PIN);
    ce_dcm_set(&DM, -0.5f);
    FN(DM.duty[0], 0.5f, 0.0f);
    FN(DM.duty[1], 0.0f, 0.0f);
    FN(DM.duty[2], 1.0f, 0.0f);
}

/* TEST(DcMotor, PwmDirectionPinsModePositive), PwmDirectionPinsModeNegative */
static void t_dcm_direction_pins_mode(void)
{
    dcm_pwm_mode(CE_DCM_PWM_DIRECTION_PINS);
    ce_dcm_set(&DM, 0.5f);
    FN(DM.duty[0], 1.0f, 0.0f);
    FN(DM.duty[1], 0.5f, 0.0f);
    FN(DM.duty[2], 0.0f, 0.0f);
    dcm_pwm_mode(CE_DCM_PWM_DIRECTION_PINS);
    ce_dcm_set(&DM, -0.5f);
    FN(DM.duty[0], 1.0f, 0.0f);
    FN(DM.duty[1], 0.0f, 0.0f);
    FN(DM.duty[2], 0.5f, 0.0f);
}

/* TEST(DcHardwarePool, TooHighEtbFrequencyIsFatal) */
static void t_dcm_frequency(void)
{
    ce_dcm_init(&DM);
    EQ(ce_dcm_start(&DM, P_FALSE, P_FALSE, CE_ETB_HW_MAX_HZ + 1), -1);
    CHECK(ce_dcm_disable_pin(&DM));
    ce_dcm_init(&DM);
    EQ(ce_dcm_start(&DM, P_FALSE, P_FALSE, 50), 0);   /* "Clamp to >100hz" */
    EQ(DM.hz, 100);
    /* DcHardware::isStarted: a second start is swallowed (the test resets the latch,
     * as rusEFI's resetDcHardwareForUnitTest does) */
    EQ(ce_dcm_start(&DM, P_TRUE, P_FALSE, CE_ETB_HW_MAX_HZ), 0);
    EQ(DM.hz, 100);
    ce_dcm_reset_for_test(&DM);
    EQ(ce_dcm_start(&DM, P_TRUE, P_FALSE, CE_ETB_HW_MAX_HZ), 0);
    EQ(DM.hz, CE_ETB_HW_MAX_HZ);
}

/* the isStarted latch: a failed first start also latches; a later bad frequency is ignored */
static void t_dcm_latch(void)
{
    ce_dcm_init(&DM);
    EQ(ce_dcm_start(&DM, P_FALSE, P_FALSE, CE_ETB_HW_MAX_HZ + 1), -1);
    EQ(ce_dcm_start(&DM, P_FALSE, P_FALSE, 500), 0);
    EQ(DM.hz, 0);
    CHECK(ce_dcm_disable_pin(&DM));
}

/* ---------------------------------------------------------------- redundant sensors */

/* TEST_F(SensorRedundant, ...): configure(5.0f, false) */
static void t_redundant(void)
{
    ce_res r;
    ce_res none = bad();

    r = ce_red_get(none, none, 5.0f, P_FALSE);
    CHECK(!r.ok);
    r = ce_red_get(ce_res_val(24.0f), none, 5.0f, P_FALSE);       /* SetOnlyOneSensor */
    CHECK(!r.ok);
    r = ce_red_get(ce_res_val(24.0f), ce_res_val(26.0f), 5.0f, P_FALSE);   /* SetTwoSensors */
    CHECK(r.ok);
    FEQ(r.v, 25.0f);
    r = ce_red_get(ce_res_val(10.0f), ce_res_val(10.0f), 5.0f, P_FALSE);   /* DifferenceNone */
    CHECK(r.ok);
    FEQ(r.v, 10.0f);
    r = ce_red_get(ce_res_val(7.501f), ce_res_val(12.499f), 5.0f, P_FALSE);  /* NearLimit */
    CHECK(r.ok);
    FEQ(r.v, 10.0f);
    r = ce_red_get(ce_res_val(7.499f), ce_res_val(12.501f), 5.0f, P_FALSE);  /* OverLimit */
    CHECK(!r.ok);
    EQ(r.code, CE_SR_INCONSISTENT);
    r = ce_red_get(ce_res_val(12.501f), ce_res_val(7.499f), 5.0f, P_FALSE);  /* Swapped */
    CHECK(!r.ok);
}

/* TEST_F(SensorRedundantIgnoreSecond, ...): configure(5.0f, true) */
static void t_redundant_ignore_second(void)
{
    ce_res r;
    ce_res none = bad();

    r = ce_red_get(none, none, 5.0f, P_TRUE);
    CHECK(!r.ok);
    r = ce_red_get(ce_res_val(44.0f), none, 5.0f, P_TRUE);        /* OnlyFirst */
    CHECK(r.ok);
    FEQ(r.v, 44.0f);
    r = ce_red_get(none, ce_res_val(66.0f), 5.0f, P_TRUE);        /* OnlySecond */
    CHECK(!r.ok);
    r = ce_red_get(ce_res_val(74.0f), ce_res_val(76.0f), 5.0f, P_TRUE);   /* SetBoth */
    CHECK(r.ok);
    FEQ(r.v, 74.0f);
}

/* TEST_F(SensorFordRedundantTps, ...): configure(5.0f, 50) */
static void t_redundant_ford(void)
{
    ce_res r;
    ce_res none = bad();

    r = ce_red_ford_get(none, none, 5.0f, 50.0f);
    CHECK(!r.ok);
    r = ce_red_ford_get(ce_res_val(24.0f), none, 5.0f, 50.0f);    /* SetOnlyOneSensor */
    CHECK(!r.ok);
    r = ce_red_ford_get(ce_res_val(12.0f), ce_res_val(28.0f), 5.0f, 50.0f);  /* SetTwoSensors */
    CHECK(r.ok);
    FEQ(r.v, 13.0f);
    r = ce_red_ford_get(ce_res_val(10.0f), ce_res_val(20.0f), 5.0f, 50.0f);  /* DifferenceNone */
    CHECK(r.ok);
    FEQ(r.v, 10.0f);
    r = ce_red_ford_get(ce_res_val(7.501f), ce_res_val(2.0f * 12.499f), 5.0f, 50.0f);
    CHECK(r.ok);
    FEQ(r.v, 10.0f);
    r = ce_red_ford_get(ce_res_val(7.499f), ce_res_val(2.0f * 12.501f), 5.0f, 50.0f);
    CHECK(!r.ok);
    r = ce_red_ford_get(ce_res_val(12.501f), ce_res_val(2.0f * 7.499f), 5.0f, 50.0f);
    CHECK(!r.ok);
    r = ce_red_ford_get(ce_res_val(75.0f), ce_res_val(100.0f), 5.0f, 50.0f);   /* HighRange */
    CHECK(r.ok);
    FEQ(r.v, 75.0f);
}

/* ---------------------------------------------------------------- PID */

/* TEST(util, pidScheduledPLeavesCalibrationAndOtherTermsIntact) */
static void t_pid_scheduled_p(void)
{
    ce_pidcfg par;
    ce_fpid pid;

    memset(&par, 0, sizeof(par));
    par.p = 99.0f;
    par.i = 2.0f;
    par.d = 0.1f;
    par.offset = 5;
    par.min_value = -100;
    par.max_value = 100;
    ce_fpid_init(&pid, &par);
    /* "Error 2: P=6, I=0.4, D=2, offset=5." */
    FN(ce_fpid_unclamped_pf(&pid, 12.0f, 10.0f, 0.1f, 3.0f), 13.4f, 0.0001f);
    FEQ(par.p, 99.0f);
    /* "A different scheduled P keeps accumulated I and the previous error for D." */
    FN(ce_fpid_unclamped_pf(&pid, 12.0f, 10.0f, 0.1f, 4.0f), 13.8f, 0.0001f);
    ce_fpid_reset(&pid);
    /* "The ordinary entry point continues to use the calibrated P factor." */
    FN(ce_fpid_unclamped(&pid, 12.0f, 10.0f, 0.1f), 205.4f, 0.0001f);
}

/* TEST(util, pid) */
static void t_pid(void)
{
    ce_pidcfg s;
    ce_fpid pid;

    s.p = 50.0f; s.i = 0.5f; s.d = 0.0f; s.offset = 0;
    s.min_value = 10; s.max_value = 90; s.period_ms = 1;
    ce_fpid_init(&pid, &s);

    FEQ(ce_fpid_out(&pid, 14.0f, 12.0f, 0.1f), 90.0f);
    FEQ(ce_fpid_out(&pid, 14.0f, 16.0f, 0.1f), 10.0f);
    FEQ(ce_fpid_out(&pid, 14.0f, 16.0f, 1.0f), 10.0f);

    /* updateFactors(29, 0, 0) */
    s.p = 29.0f; s.i = 0.0f; s.d = 0.0f;
    ce_fpid_reset(&pid);
    FEQ(ce_fpid_out(&pid, 14.0f, 16.0f, 1.0f), 10.0f);
    FEQ(ce_fpid_out(&pid, 14.0f, 16.0f, 1.0f), 10.0f);
    FEQ(ce_fpid_out(&pid, 14.0f, 16.0f, 1.0f), 10.0f);

    s.p = 1.0f; s.i = 0.0f; s.d = 0.0f; s.offset = 0;
    s.min_value = 0; s.max_value = 100; s.period_ms = 1;
    ce_fpid_reset(&pid);

    FEQ(ce_fpid_out_period(&pid, 50.0f, 0.0f), 50.0f);
    FEQ(pid.i_term, 0.0f);
    FEQ(ce_fpid_out_period(&pid, 50.0f, 70.0f), 0.0f);
    FEQ(pid.i_term, 0.0f);
    FEQ(ce_fpid_out_period(&pid, 50.0f, 70.0f), 0.0f);
    FEQ(pid.i_term, 0.0f);
    FEQ(ce_fpid_out_period(&pid, 50.0f, 50.0f), 0.0f);
    FEQ(pid.i_term, 0.0f);
}

/* TEST(util, parallelPidLimits) */
static void t_pid_limits(void)
{
    ce_pidcfg s;
    ce_fpid pid;

    s.p = 0.0f; s.i = 50.0f; s.d = 0.0f; s.offset = 0;
    s.min_value = 10; s.max_value = 40; s.period_ms = 1;
    ce_fpid_init(&pid, &s);
    pid.i_term_max = 45.0f;
    FEQ(ce_fpid_out_period(&pid, 50.0f, 0.0f), 12.5f);
    FEQ(pid.i_term, 12.5f);
    FEQ(ce_fpid_out_period(&pid, 50.0f, 0.0f), 25.0f);
    FEQ(ce_fpid_out_period(&pid, 50.0f, 0.0f), 37.5f);
    FEQ(pid.i_term, 37.5f);
    FEQ(ce_fpid_out_period(&pid, 50.0f, 0.0f), 40.0f);
    FEQ(pid.i_term, 45.0f);
}

/* TEST(util, pidConditionalIntegrationOptIn) */
static void t_pid_cond_optin(void)
{
    ce_pidcfg par;
    ce_fpid legacy, limited;
    int i;

    memset(&par, 0, sizeof(par));
    par.p = 1.2f;
    par.i = 1.4f;
    par.min_value = -15;
    par.max_value = 15;
    ce_fpid_init(&legacy, &par);
    ce_fpid_init(&limited, &par);
    limited.cond_integration = P_TRUE;
    for (i = 0; i < 100; i++) {
        FEQ(ce_fpid_out(&legacy, 120.0f, 96.0f, 0.05f), 15.0f);
        FEQ(ce_fpid_out(&limited, 120.0f, 96.0f, 0.05f), 15.0f);
    }
    CHECK(legacy.i_term > 150.0f);
    FN(limited.i_term, 0.0f, 0.0001f);
    CHECK(ce_fpid_out(&limited, 120.0f, 125.0f, 0.05f) < 0.0f);
    FEQ(ce_fpid_out(&legacy, 120.0f, 125.0f, 0.05f), 15.0f);

    ce_fpid_reset(&limited);
    for (i = 0; i < 100; i++) {
        FEQ(ce_fpid_out(&limited, 96.0f, 120.0f, 0.05f), -15.0f);
    }
    FN(limited.i_term, 0.0f, 0.0001f);
    CHECK(ce_fpid_out(&limited, 120.0f, 115.0f, 0.05f) > 0.0f);
}

/* TEST(util, pidConditionalIntegrationTracksPdOffsetAndPartialStep) */
static void t_pid_cond_pd(void)
{
    int k;
    static const float signs[2] = { -1.0f, 1.0f };

    for (k = 0; k < 2; k++) {
        float sign = signs[k];
        ce_pidcfg par;
        ce_fpid pid;

        memset(&par, 0, sizeof(par));
        par.p = 1.0f;
        par.i = 2.0f;
        par.d = 0.5f;
        par.offset = (p_s16)sign;
        par.min_value = -10;
        par.max_value = 10;
        ce_fpid_init(&pid, &par);
        pid.cond_integration = P_TRUE;
        FEQ(ce_fpid_out(&pid, sign * 2.0f, 0.0f, 0.5f), sign * 7.0f);
        FEQ(pid.i_term, sign * 2.0f);
        FEQ(ce_fpid_out(&pid, sign * 2.0f, 0.0f, 0.5f), sign * 7.0f);
        FEQ(pid.i_term, sign * 4.0f);
        /* "Candidate I=7 would produce output=12. Admit only I=5 so that P=3, D=1 and
         * offset=1 still produce exactly the output limit." */
        FEQ(ce_fpid_out(&pid, sign * 3.0f, 0.0f, 0.5f), sign * 10.0f);
        FEQ(pid.i_term, sign * 5.0f);
        FEQ(pid.d_term, sign);
        FEQ(pid.prev_error, sign * 3.0f);
        FEQ(pid.output, sign * 10.0f);
        FEQ(pid.target, sign * 3.0f);
        FEQ(pid.input, 0.0f);
    }
}

/* TEST(util, pidConditionalIntegrationUnwindsWhileStillSaturated), ...ReachesLimitWithIntegralOnly,
 * ...RespectsChangedIntegralBounds */
static void t_pid_cond_more(void)
{
    ce_pidcfg par;
    ce_fpid pid;

    memset(&par, 0, sizeof(par));
    par.i = 1.0f;
    par.min_value = -10;
    par.max_value = 10;
    ce_fpid_init(&pid, &par);
    pid.cond_integration = P_TRUE;
    pid.i_term = 20.0f;      /* "Integral could predate opt-in or a change to output limits." */
    FEQ(ce_fpid_out(&pid, 0.0f, 2.0f, 0.5f), 10.0f);
    FEQ(pid.i_term, 19.0f);
    pid.i_term = -20.0f;
    FEQ(ce_fpid_out(&pid, 2.0f, 0.0f, 0.5f), -10.0f);
    FEQ(pid.i_term, -19.0f);

    ce_fpid_init(&pid, &par);
    pid.cond_integration = P_TRUE;
    FEQ(ce_fpid_out(&pid, 12.0f, 0.0f, 1.0f), 10.0f);
    FEQ(pid.i_term, 10.0f);
    FEQ(ce_fpid_out(&pid, 12.0f, 0.0f, 1.0f), 10.0f);
    FEQ(pid.i_term, 10.0f);
    ce_fpid_reset(&pid);
    FEQ(ce_fpid_out(&pid, 0.0f, 12.0f, 1.0f), -10.0f);
    FEQ(pid.i_term, -10.0f);

    par.p = 2.0f;
    ce_fpid_init(&pid, &par);
    pid.cond_integration = P_TRUE;
    pid.i_term = -20.0f;
    pid.i_term_min = -2.0f;
    pid.i_term_max = 2.0f;
    FEQ(ce_fpid_out(&pid, 20.0f, 0.0f, 1.0f), 10.0f);
    FEQ(pid.i_term, -2.0f);
    pid.i_term = 20.0f;
    FEQ(ce_fpid_out(&pid, 0.0f, 20.0f, 1.0f), -10.0f);
    FEQ(pid.i_term, 2.0f);
    /* "Inside output limits the ordinary integral bounds still apply." */
    par.p = 0.0f;
    ce_fpid_reset(&pid);
    FEQ(ce_fpid_out(&pid, 5.0f, 0.0f, 1.0f), 2.0f);
    FEQ(pid.i_term, 2.0f);
}

/* ---------------------------------------------------------------- own tests */

/* the ETB defaults are rusEFI's (setDefaultEtbParameters, setDefaultEtbBiasCurve and
 * the base engine defaults), including the byte-rounded tables */
static void t_defaults(void)
{
    static const p_u8 pedal_bins[8] = { 0, 14, 29, 43, 57, 71, 86, 100 };
    static const p_u8 rpm_bins[8] = { 7, 8, 17, 26, 35, 44, 53, 70 };
    int i;

    ce_etb_defaults(&C);
    for (i = 0; i < 8; i++) {
        EQ(C.pedal_bins[i], pedal_bins[i]);
        EQ(C.pedal_rpm_bins[i], rpm_bins[i]);
        EQ(C.pedal_table[i][3], pedal_bins[i]);
    }
    EQ(C.funcs[0], CE_DC_THROTTLE1);
    EQ(C.funcs[1], CE_DC_THROTTLE2);
    EQ(C.freq, 800);
    FN(C.etb.p, 1.0f, 0.0f);
    FN(C.etb.i, 10.0f, 0.0f);
    FN(C.etb.d, 0.05f, 0.0f);
    EQ(C.etb.min_value, -100);
    EQ(C.etb.max_value, 100);
    EQ(C.iterm_min, -30);
    EQ(C.iterm_max, 30);
    EQ(C.jam_threshold, 10);
    EQ(C.min_position, 10);
    EQ(C.max_position, 100);
    EQ(C.rev_limit_range, 250);
    FN(C.idle_range, 15.0f, 0.0f);
    FN(C.bias_values[0], -20.0f, 0.0f);
    FN(C.bias_values[7], 25.0f, 0.0f);
    EQ(C.wg_bias_values[1], -1800);
    EQ(C.tc_slip_bins[0], 90);
    EQ(C.tc_slip_bins[5], 120);
    EQ(C.tc_speed_bins[0], 10);
    EQ(C.tc_speed_bins[5], 120);
    EQ(C.t2_rpm_bins[0], 7);
    EQ(C.t2_rpm_bins[5], 70);
    /* the default pedal map is identity: pedal 40 % at any rpm */
    FN(ce_etb_pedal_table(&C, 3000.0f, 40.0f), 40.0f, 1e-3f);
    FN(ce_etb_pedal_table(&C, 0.0f, 100.0f), 100.0f, 0.0f);
    FN(ce_etb_trim_table(&C, 3000.0f, 40.0f), 0.0f, 0.0f);
}

/* the throttle 2 trim map: Map3D<int8_t> with x0.1 values, rpm bins x100 */
static void t_trim_table(void)
{
    int r, k;
    ce_etb_defaults(&C);
    for (r = 0; r < CE_ETB2_TRIM_SIZE; r++) {
        for (k = 0; k < CE_ETB2_TRIM_RPM_SIZE; k++) {
            C.t2_trim[r][k] = (p_s8)(r * 10 + k);       /* x0.1 % */
        }
    }
    /* exactly on the bins: tps bins 0,20,40,60,80,100; rpm bins 700,800,2200,3600,5000,7000 */
    FN(ce_etb_trim_table(&C, 800.0f, 20.0f), 1.0f * 10.0f * 0.1f + 0.1f, 1e-4f);
    FN(ce_etb_trim_table(&C, 7000.0f, 100.0f), 5.5f, 1e-4f);
    /* off scale low/high clamps */
    FN(ce_etb_trim_table(&C, 0.0f, 0.0f), 0.0f, 1e-6f);
    FN(ce_etb_trim_table(&C, 99999.0f, 500.0f), 5.5f, 1e-4f);
    /* half way between two rpm bins of the first row */
    FN(ce_etb_trim_table(&C, 1500.0f, 0.0f), 0.1f + 0.1f * 0.5f, 1e-4f);
}

/* autotune: relay bang-bang output around the 50 % target, published through TS */
static float g_ts_val[16];
static int g_ts_sets;

static void ts_set_fn(void *ctx, int mode, float v)
{
    (void)ctx;
    if (mode >= 0 && mode < 16) {
        g_ts_val[mode] = v;
    }
    g_ts_sets++;
}

static p_bool ts_idle_fn(void *ctx)
{
    (void)ctx;
    return P_TRUE;
}

static void t_autotune(void)
{
    ce_etb_ts ts;
    ce_etb e;
    int i;
    float pos = 40.0f, out = 0.0f;

    fresh();
    ts.ctx = NULL;
    ts.set = ts_set_fn;
    ts.idle = ts_idle_fn;
    env.ts = &ts;
    env.auto_tune = P_TRUE;
    env.rpm = 0.0f;
    set_pos(CE_POS_TPS1, pos, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    ce_etb_create(&e, 0, &C, &L);
    mk_motor();
    CHECK(ce_etb_init(&e, &env, CE_DC_THROTTLE1, &M, &C.etb, ce_etb_pedal_table, &C));
    memset(g_ts_val, 0, sizeof(g_ts_val));
    g_ts_sets = 0;
    /* the plant: position integrates the duty; 500 Hz */
    for (i = 0; i < 6000; i++) {
        env.now_us = (p_u32)i * 2000u;
        env.pos[CE_POS_TPS1].val = ce_res_val(pos);
        ce_etb_update(&e, &env);
        CHECK(e.is_autotune);
        out = e.duty_pct;
        pos += (out - e.etbFeedForward) * 0.05f;       /* the bias holds the plate against the spring */
        if (pos < 0.0f) {
            pos = 0.0f;
        }
        if (pos > 100.0f) {
            pos = 100.0f;
        }
    }
    FN(e.m_adjustedTarget, 0.0f, 0.0f);          /* autotune does not use the pedal chain */
    CHECK(g_ts_sets > 0);
    CHECK(g_ts_val[CE_TSCAL_ETB_KP] > 0.0f);
    CHECK(g_ts_val[CE_TSCAL_ETB_KI] > 0.0f);
    CHECK(g_ts_val[CE_TSCAL_ETB_KD] > 0.0f);
    /* bang-bang: the commanded duty is +-20 % (plus the open loop bias) */
    CHECK(ce_fabs(e.etbFeedForward) < 100.0f);
    t_mix_u32((p_u32)ce_f2i(g_ts_val[CE_TSCAL_ETB_KP] * 1000.0f));
    t_mix_u32((p_u32)ce_f2i(g_ts_val[CE_TSCAL_ETB_KI] * 1000.0f));
    t_mix_u32((p_u32)ce_f2i(g_ts_val[CE_TSCAL_ETB_KD] * 1000.0f));
    /* only on the first throttle, and only with the engine stopped */
    env.rpm = 800.0f;
    ce_etb_update(&e, &env);
    CHECK(!e.is_autotune);
}

/* auto calibration (EtbImpl::doAutocal) into the sensor settings, and the failure case */
static float g_open_v, g_closed_v;

static void t_autocal(void)
{
    ce_etb e;
    int i;
    p_u32 t = 0;

    fresh();
    env.rpm = 0.0f;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    ce_etb_create(&e, 0, &C, &L);
    e.sens = &SC;
    mk_motor();
    CHECK(ce_etb_init(&e, &env, CE_DC_THROTTLE1, &M, &C.etb, pass_fn, NULL));
    g_open_v = 4.5f;
    g_closed_v = 0.5f;
    ce_etb_autocal(&e, P_FALSE);
    EQ(e.ac_phase, CE_AC_START);
    for (i = 0; i < 2600; i++) {
        t = (p_u32)i * 1000u;
        env.now_us = t;
        /* the throttle follows the motor direction instantly */
        env.pos[CE_POS_TPS1].raw_pri = ce_dcm_get(&M) > 0.0f ? g_open_v : g_closed_v;
        env.pos[CE_POS_TPS1].raw_sec = ce_dcm_get(&M) > 0.0f ? 0.5f : 4.5f;
        ce_etb_update(&e, &env);
        EQ(e.etbErrorCode, CE_ETBST_AUTOCALIBRATE);
        if (e.ac_phase == CE_AC_STOPPED) {
            break;
        }
    }
    EQ(e.ac_phase, CE_AC_STOPPED);
    CHECK(i > 1900 && i < 2100);                    /* 1 s open + 1 s close */
    EQ(SC.tps1_min, 100);                           /* 0.5 V in 5 mV counts */
    EQ(SC.tps1_max, 900);
    EQ(SC.tps1_sec_min, 900);
    EQ(SC.tps1_sec_max, 100);
    CHECK(ce_dcm_disable_pin(&M));
    CHECK(!L.fatal);

    /* no movement: "Auto calibrate failed, check your wiring!" */
    g_open_v = g_closed_v = 2.0f;
    ce_etb_autocal(&e, P_FALSE);
    e.ac_tmr.set = P_FALSE;
    for (i = 0; i < 2600; i++) {
        env.now_us = t + 10000u + (p_u32)i * 1000u;
        env.pos[CE_POS_TPS1].raw_pri = 2.0f;
        env.pos[CE_POS_TPS1].raw_sec = 2.0f;
        ce_etb_update(&e, &env);
        if (e.ac_phase == CE_AC_STOPPED) {
            break;
        }
    }
    EQ(e.fw_error, CE_ETB_ERR_AUTOCAL);
    CHECK(L.fatal);
    CHECK(!L.allow_etb);

    /* not while the engine runs */
    fresh();
    env.rpm = 900.0f;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    ce_etb_create(&e, 0, &C, &L);
    mk_motor();
    ce_etb_init(&e, &env, CE_DC_THROTTLE1, &M, &C.etb, pass_fn, NULL);
    ce_etb_autocal(&e, P_FALSE);
    EQ(e.ac_phase, CE_AC_START);
    ce_etb_update(&e, &env);              /* "ERROR: Not while RPM": stopped at once */
    EQ(e.ac_phase, CE_AC_STOPPED);
    CHECK(ce_dcm_disable_pin(&M));
}

/* auto calibration reporting through the TunerStudio channel */
static int g_tx_modes[16];
static int g_tx_n;
static int g_tx_busy;

static void tx_set(void *ctx, int mode, float v)
{
    (void)ctx;
    (void)v;
    if (mode != CE_TSCAL_NONE && g_tx_n < 16) {
        g_tx_modes[g_tx_n++] = mode;
        g_tx_busy = 1;
    }
}

static p_bool tx_idle(void *ctx)
{
    (void)ctx;
    if (g_tx_busy) {
        g_tx_busy = 0;      /* the channel is idle again at the next look */
        return P_FALSE;
    }
    return P_TRUE;
}

static void t_autocal_ts(void)
{
    ce_etb_ts ts;
    ce_etb e;
    int i;

    fresh();
    ts.ctx = NULL;
    ts.set = tx_set;
    ts.idle = tx_idle;
    env.ts = &ts;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    ce_etb_create(&e, 0, &C, &L);
    mk_motor();
    ce_etb_init(&e, &env, CE_DC_THROTTLE1, &M, &C.etb, pass_fn, NULL);
    g_tx_n = 0;
    g_tx_busy = 0;
    ce_etb_autocal(&e, P_TRUE);
    for (i = 0; i < 4000; i++) {
        env.now_us = (p_u32)i * 1000u;
        env.pos[CE_POS_TPS1].raw_pri = ce_dcm_get(&M) > 0.0f ? 4.5f : 0.5f;
        env.pos[CE_POS_TPS1].raw_sec = ce_dcm_get(&M) > 0.0f ? 0.5f : 4.5f;
        ce_etb_update(&e, &env);
        if (e.ac_phase == CE_AC_STOPPED) {
            break;
        }
    }
    EQ(e.ac_phase, CE_AC_STOPPED);
    EQ(g_tx_n, 4);
    EQ(g_tx_modes[0], CE_TSCAL_TPS1_MAX);
    EQ(g_tx_modes[1], CE_TSCAL_TPS1_MIN);
    EQ(g_tx_modes[2], CE_TSCAL_TPS1_SEC_MAX);
    EQ(g_tx_modes[3], CE_TSCAL_TPS1_SEC_MIN);
}

/* bench test: 50 % for 300 ms, throttles only */
static void t_bench(void)
{
    ce_etbs s;
    int i;

    fresh();
    set_pos(CE_POS_TPS1, 10.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    ce_etbs_create(&s, &C, &SC);
    env.pedal_primary_present = P_TRUE;
    ce_etbs_init(&s, &env, P_TRUE);
    ce_etbs_bench(&s, &env, 5);                       /* invalid index: nothing */
    CHECK(!s.e[0].bench_active);
    ce_etbs_bench(&s, &env, 1);                       /* no motor/sensor on slot 1: not started */
    env.now_us = 1000u;
    ce_etbs_bench(&s, &env, 0);
    CHECK(s.e[0].bench_active);
    CHECK(!ce_dcm_disable_pin(&s.m[0]));
    FEQ(ce_dcm_get(&s.m[0]), 0.5f);
    for (i = 0; i < 200; i++) {
        env.now_us = 1000u + (p_u32)i * 2000u;
        ce_etbs_update(&s, &env);
        if (!s.e[0].bench_active) {
            break;
        }
    }
    CHECK(!s.e[0].bench_active);
    CHECK(i >= 150 && i <= 152);                     /* 300 ms at 2 ms */
    CHECK(ce_dcm_disable_pin(&s.m[0]));
}

/* limp: a jam is latched, closes the throttle (motor off) and limits to 1500 rpm */
static void t_limp(void)
{
    ce_etb_limp l;
    ce_etb_limp_init(&l);
    CHECK(ce_etb_limp_allow(&l, P_FALSE));
    ce_etb_limp_jammed(&l);
    CHECK(!ce_etb_limp_allow(&l, P_FALSE));
    CHECK(ce_etb_limp_allow(&l, P_TRUE));             /* etbIgnoreJamProtection */
    EQ(l.etb_reason, CE_LIMP_ETB_PROBLEM);
    EQ(l.fault_rev_limit, 1500);
    ce_etb_limp_fatal(&l);
    EQ(l.fault_rev_limit, 0);
    EQ(l.etb_reason, CE_LIMP_ETB_PROBLEM);            /* the first reason stays */
    CHECK(l.fatal);

    /* ETB in the loop: after a jam the motor is off and stays off */
    fresh();
    env.ign_on = P_TRUE;
    env.sensors_should_work = P_TRUE;
    env.rpm = 1000.0f;
    env.engine_moved_recently = P_TRUE;
    C.jam_threshold = 5;
    C.jam_timeout = 50;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(80.0f, P_TRUE);
    mk(0);
    mk_motor();
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, &M, &C.etb, ce_etb_pedal_table, &C);
    env.now_us = 0;
    /* a timer never reset counts as elapsed (as rusEFI's): the loop resets it while the
     * throttle is not commanded; here the first cycle starts on target */
    ce_etb_check_jam(&E, &env, 0.0f, 0.0f);
    ce_etb_update(&E, &env);
    CHECK(!ce_dcm_disable_pin(&M));
    env.now_us = 1100000u;
    ce_etb_update(&E, &env);                           /* the plate never moves: jam */
    env.now_us = 1102000u;
    ce_etb_update(&E, &env);
    CHECK(E.jamDetected);
    EQ(E.etbErrorCode, CE_ETBST_JAM_DETECTED);
    CHECK(ce_dcm_disable_pin(&M));
    FEQ(ce_dcm_get(&M), 0.0f);
    FEQ(E.duty_pct, 0.0f);
    /* a restart does not help: still latched */
    ce_etb_reset(&E);
    env.now_us = 1104000u;
    ce_etb_update(&E, &env);
    CHECK(ce_dcm_disable_pin(&M));
}

/* a live config change after a jam must not release the bridge (the spring returns the
 * plate), and a live frequency change is ignored, as rusEFI's DcHardware::isStarted */
static void t_config_after_jam(void)
{
    ce_etbs s;
    ce_etb_cfg prev;
    fresh();
    env.ign_on = P_TRUE;
    env.sensors_should_work = P_TRUE;
    env.rpm = 1000.0f;
    env.engine_moved_recently = P_TRUE;
    env.pedal_primary_present = P_TRUE;
    C.jam_threshold = 5;
    C.jam_timeout = 50;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(80.0f, P_TRUE);
    ce_etbs_create(&s, &C, &SC);
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_OK);
    env.now_us = 0;
    ce_etb_check_jam(&s.e[0], &env, 0.0f, 0.0f);
    ce_etbs_update(&s, &env);
    env.now_us = 1100000u;
    ce_etbs_update(&s, &env);
    env.now_us = 1102000u;
    ce_etbs_update(&s, &env);
    CHECK(s.e[0].jamDetected);
    CHECK(ce_dcm_disable_pin(&s.m[0]));
    /* a tune burn: config changed with the same functions */
    prev = C;
    C.etb.p = 2.0f;
    C.freq = 5000;
    ce_etbs_config_changed(&s, &env, &prev);
    CHECK(ce_dcm_disable_pin(&s.m[0]));               /* still disabled, not released */
    CHECK(!s.limp.fatal);                             /* the live frequency is ignored */
    CHECK(s.limp.fault_rev_limit != 0);
    /* but a too high frequency at the first start is fatal */
    fresh();
    C.freq = 5000;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    env.pedal_primary_present = P_TRUE;
    ce_etbs_create(&s, &C, &SC);
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_ERR_FREQ);
    CHECK(s.limp.fatal);
    EQ(s.limp.fault_rev_limit, 0);
}

/* engine stopped, Lua disable, redundancy and the other reasons the motor goes off */
static void t_status_reasons(void)
{
    fresh();
    env.sensors_should_work = P_TRUE;
    env.engine_moved_recently = P_TRUE;
    set_pos(CE_POS_TPS1, 10.0f, P_TRUE);
    set_pedal(30.0f, P_TRUE);
    mk(0);
    mk_motor();
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, &M, &C.etb, ce_etb_pedal_table, &C);
    env.now_us = 2000u;
    ce_etb_update(&E, &env);
    EQ(E.etbErrorCode, CE_ETBST_NONE);
    CHECK(!ce_dcm_disable_pin(&M));
    EQ(E.state, CE_ETBS_ACTIVE);

    C.disable_when_stopped = P_TRUE;
    env.engine_moved_recently = P_FALSE;
    env.now_us = 4000u;
    ce_etb_update(&E, &env);
    EQ(E.etbErrorCode, CE_ETBST_ENGINE_STOPPED);
    CHECK(ce_dcm_disable_pin(&M));
    C.disable_when_stopped = P_FALSE;

    env.lua_disable_etb = P_TRUE;
    ce_etb_update(&E, &env);
    EQ(E.etbErrorCode, CE_ETBST_LUA);
    CHECK(ce_dcm_disable_pin(&M));
    env.lua_disable_etb = P_FALSE;

    /* pedal not redundant: no throttle control unless the board allows it */
    env.pedal.redundant = P_FALSE;
    ce_etb_update(&E, &env);
    EQ(E.etbErrorCode, CE_ETBST_REDUNDANCY);
    CHECK(ce_dcm_disable_pin(&M));
    env.board_allows_no_pps = P_TRUE;
    ce_etb_update(&E, &env);
    EQ(E.etbErrorCode, CE_ETBST_NONE);
    CHECK(!ce_dcm_disable_pin(&M));
    env.pedal.redundant = P_TRUE;

    /* TPS lost: output cannot be computed, motor off, TPS error code */
    env.pos[CE_POS_TPS1].val = bad();
    ce_etb_update(&E, &env);
    EQ(E.etbErrorCode, CE_ETBST_TPS_ERROR);
    CHECK(ce_dcm_disable_pin(&M));
    EQ(E.state, CE_ETBS_NO_OUTPUT);
    FEQ(E.duty_pct, 0.0f);
}

/* the blink codes */
static void t_blink(void)
{
    ce_etbs s;
    fresh();
    ce_etbs_create(&s, &C, &SC);
    set_pedal(0.0f, P_TRUE);
    s.e[0].etbErrorCode = (p_s8)CE_ETBST_TPS_ERROR;
    s.e[1].etbErrorCode = 0;
    ce_etbs_blink(&s, &env, P_FALSE, P_FALSE);
    EQ(s.e[0].etbErrorCodeBlinker, CE_ETBST_TPS_ERROR);
    EQ(s.e[1].etbErrorCodeBlinker, 0);
    ce_etbs_blink(&s, &env, P_TRUE, P_FALSE);
    EQ(s.e[0].etbErrorCodeBlinker, 0);
    ce_etbs_blink(&s, &env, P_FALSE, P_TRUE);         /* autotune running */
    EQ(s.e[0].etbErrorCodeBlinker, CE_ETBST_AUTOTUNE);
    EQ(s.e[1].etbErrorCodeBlinker, 0);
    EQ(ce_etbs_state(&s, 0), CE_ETBST_TPS_ERROR);
    EQ(ce_etbs_state(&s, 7), CE_ETBST_NOT_CONFIGURED);
}

/* config change: a changed PID resets it; a changed function does not touch anything */
static void t_config_change(void)
{
    ce_etbs s;
    ce_etb_cfg prev;
    fresh();
    ce_etbs_create(&s, &C, &SC);
    set_pedal(0.0f, P_TRUE);
    env.pedal_primary_present = P_TRUE;
    set_pos(CE_POS_TPS1, 25.0f, P_TRUE);
    ce_etbs_init(&s, &env, P_TRUE);
    prev = C;
    C.etb.p = 2.0f;
    ce_etbs_config_changed(&s, &env, &prev);
    CHECK(s.e[0].should_reset_pid);
    s.e[0].should_reset_pid = P_FALSE;
    prev = C;
    prev.funcs[1] = CE_DC_NONE;
    C.etb.p = 3.0f;
    ce_etbs_config_changed(&s, &env, &prev);
    CHECK(!s.e[0].should_reset_pid);
    /* pickEtbOrStepper */
    C.use_hbridges_for_stepper = P_TRUE;
    CHECK(!ce_etbs_pick_etb_or_stepper(&s));
    C.funcs[0] = CE_DC_NONE;
    C.funcs[1] = CE_DC_NONE;
    CHECK(ce_etbs_pick_etb_or_stepper(&s));
}

/* init_tps: calibration checks, split, identical sensors, linear function */
static void t_tps_init(void)
{
    ce_etb_sensors x;
    ce_etb_chan ch;
    ce_etb_senscfg sc;
    ce_etb_env en;
    ce_etb_adc adc;
    ce_linf f;
    ce_res r;

    memset(&ch, 0, sizeof(ch));
    memset(&adc, 0, sizeof(adc));
    memset(&en, 0, sizeof(en));
    en.board_adjust = NULL;
    en.ts = NULL;

    /* LinearFunc: a falling calibration swaps the error codes */
    ce_linf_init(&f, 1.0f);
    ce_linf_configure(&f, 4.0f, 0.0f, 1.0f, 100.0f, -10.0f, 110.0f);
    r = ce_linf_convert(&f, 2.5f);
    CHECK(r.ok);
    FN(r.v, 50.0f, 1e-4f);
    r = ce_linf_convert(&f, 0.0f);
    CHECK(!r.ok);
    EQ(r.code, CE_SR_LOW);                            /* the input is too low... */
    r = ce_linf_convert(&f, 5.0f);
    EQ(r.code, CE_SR_HIGH);                           /* ...or too high, not the output */

    /* a usable TPS pair */
    ce_etb_senscfg_defaults(&sc);
    sc.tps1_min = 100;
    sc.tps1_max = 900;
    sc.tps1_sec_min = 900;
    sc.tps1_sec_max = 100;
    ch.tps1_1 = ch.tps1_2 = P_TRUE;
    ce_etb_sensors_init(&x, &sc, &ch);
    EQ(x.err[0], CE_TPSERR_NONE);
    CHECK(x.tps1.configured);
    CHECK(x.tps1.has_second);
    FN(x.tps1.max_diff, 5.0f, 0.0f);
    CHECK(!x.tps2.configured);

    /* open and closed too close together: the sensor is not usable */
    sc.tps1_max = 102;
    ce_etb_sensors_init(&x, &sc, &ch);
    EQ(x.err[0], CE_TPSERR_SPLIT);
    CHECK(!x.tps1.configured);

    /* one sensor wired to both inputs */
    sc.tps1_max = 900;
    sc.tps1_sec_min = 100;
    sc.tps1_sec_max = 900;
    ce_etb_sensors_init(&x, &sc, &ch);
    EQ(x.err[0], CE_TPSERR_IDENTICAL);
    CHECK(!x.tps1.configured);

    /* etbSplit out of range becomes the default */
    sc.tps1_sec_min = 900;
    sc.tps1_sec_max = 100;
    sc.etb_split = 0;
    ce_etb_sensors_init(&x, &sc, &ch);
    FN(x.tps1.max_diff, 5.0f, 0.0f);
    sc.etb_split = 30;
    ce_etb_sensors_init(&x, &sc, &ch);
    FN(x.tps1.max_diff, 3.0f, 1e-6f);

    /* the pair: both channels agree -> redundant average; disagree -> error */
    sc.etb_split = 50;
    ce_etb_sensors_init(&x, &sc, &ch);
    adc.tps1_1 = ce_res_val(2.5f);                   /* 50 % */
    adc.tps1_2 = ce_res_val(2.5f);
    en.now_us = 1000u;
    ce_etb_sensors_read(&x, &sc, &adc, &en);
    CHECK(en.pos[CE_POS_TPS1].val.ok);
    CHECK(en.pos[CE_POS_TPS1].redundant);
    FN(en.pos[CE_POS_TPS1].val.v, 50.0f, 1e-3f);
    adc.tps1_2 = ce_res_val(3.5f);                   /* 25 % apart */
    ce_etb_sensors_read(&x, &sc, &adc, &en);
    CHECK(!en.pos[CE_POS_TPS1].val.ok);
    adc.tps1_2 = ce_res_err(CE_SR_TIMEOUT);
    ce_etb_sensors_read(&x, &sc, &adc, &en);
    CHECK(!en.pos[CE_POS_TPS1].val.ok);
    /* out of the error window (-10 .. 110 %): the sensor is in error */
    adc.tps1_1 = ce_res_val(0.0f);
    adc.tps1_2 = ce_res_val(5.0f);
    ce_etb_sensors_read(&x, &sc, &adc, &en);
    CHECK(!en.pos[CE_POS_TPS1].val.ok);
    /* no pedal channel: driver intent is TPS 1 */
    adc.tps1_1 = ce_res_val(2.5f);
    adc.tps1_2 = ce_res_val(2.5f);
    ce_etb_sensors_read(&x, &sc, &adc, &en);
    FN(en.driver_intent.v, 50.0f, 1e-3f);

    /* a single sensor (no secondary): not redundant, the primary passes through */
    ch.tps1_2 = P_FALSE;
    ce_etb_sensors_init(&x, &sc, &ch);
    ce_etb_sensors_read(&x, &sc, &adc, &en);
    CHECK(en.pos[CE_POS_TPS1].val.ok);
    CHECK(!en.pos[CE_POS_TPS1].redundant);

    EQ(ce_volts_to_adc10(0.25f), 50);                /* convertVoltageTo10bitADC(0.250) */
    EQ(ce_volts_to_adc10(4.538f), 907);
}

/* TPS smoothing (tps_smoothing.h) and the pedal filter */
static void t_smoothing(void)
{
    ce_smartavg a;
    ce_expavg p;
    float v;
    ce_res r;

    ce_smartavg_reset(&a);
    /* first sample passes through */
    v = ce_smartavg_update(&a, 20.0f, 0.5f, 10.0f, 50.0f, 1000u);
    FN(v, 20.0f, 0.0f);
    /* a small change is smoothed */
    v = ce_smartavg_update(&a, 24.0f, 0.5f, 10.0f, 50.0f, 3000u);
    FN(v, 22.0f, 1e-5f);
    /* a big change within 50 ms resets the filter */
    v = ce_smartavg_update(&a, 60.0f, 0.5f, 10.0f, 50.0f, 5000u);
    FN(v, 60.0f, 0.0f);
    /* a big change after 50 ms is smoothed */
    v = ce_smartavg_update(&a, 100.0f, 0.5f, 10.0f, 50.0f, 105000u);
    FN(v, 80.0f, 1e-4f);
    /* invalid alpha passes through; a failed reading resets */
    v = ce_smartavg_update(&a, 10.0f, 0.0f, 10.0f, 50.0f, 106000u);
    FN(v, 10.0f, 0.0f);
    r = ce_tps_filter(&a, ce_res_err(CE_SR_TIMEOUT), 0.5f, 10.0f, 50.0f, 107000u);
    CHECK(!r.ok);
    CHECK(!a.has_prev);

    ce_expavg_reset(&p);
    r = ce_pps_filter(&p, ce_res_val(30.0f), 0.5f);   /* initOrAverage: first value as is */
    FN(r.v, 30.0f, 0.0f);
    r = ce_pps_filter(&p, ce_res_val(50.0f), 0.5f);
    FN(r.v, 40.0f, 1e-5f);
}

/* ---------------------------------------------------------------- TPS smoothing, init_tps */
/* Translated from rusEFI unit_tests/tests/sensor/test_tps_smoothing.cpp (TpsSmoothing.*),
 * test_sensor_init.cpp (SensorInit.Tps, TpsValuesTooClose, TpsRawVoltageAvailableWith
 * InvalidCalibration, Pedal, DriverIntentNoPedal, DriverIntentWithPedal, FordTps) and
 * lin_func.cpp (LinearFuncTest.*). Not translated: TpsSmoothing.SentHasOneResolvedProvider
 * (SENT), ObdProviderIsNotReplaced (OBD), the registry halves of
 * UnconfiguredTpsLeavesResolvedSlotAvailable and PreRegisteredRawProviderCanUseFilter
 * (external sensor providers), SensorInit.OilPressure/Clt/AnalogDividerOverrideLifecycle
 * (not ETB sensors).
 * rusEFI's tests inject a position with Sensor::setMockValue(Tps1Primary, 20); cefi's
 * ce_etb_sensors_read takes ADC volts, so the tests feed the volts of that position:
 * tpsMin 200 / tpsMax 800 are 1 V / 4 V, so a position p is 1 + 0.03 p V, and positions
 * compare with a 1e-3 tolerance (the volts-to-position conversion adds float rounding).
 * Each ce_etb_sensors_read advances both TPS filters once, where rusEFI advances one
 * filter per Sensor::get(Tps1/Tps2): the call sequences are arranged accordingly. */

static float mk_special(p_u32 bits)
{
    float f = 0.0f;
    if (sizeof(float) == 4) {
        memcpy(&f, &bits, 4);
    }
    return f;
}
#define F_NAN mk_special(0x7FC00000u)
#define F_INF mk_special(0x7F800000u)

static ce_etb_sensors TX;
static ce_etb_senscfg TS;
static ce_etb_chan TC;
static ce_etb_adc TA;
static ce_etb_env TE;
static p_u32 t_now_us;

static ce_res tv(float pct)           /* volts of a position of the 200..800 calibration */
{
    return ce_res_val(1.0f + 0.03f * pct);
}

static ce_res tv_sec(float pct)       /* the falling secondary (800..200): 4 V - 0.03 p */
{
    return ce_res_val(4.0f - 0.03f * pct);
}

static void ts_clear(void)
{
    int i;
    memset(&TX, 0, sizeof(TX));
    memset(&TC, 0, sizeof(TC));
    memset(&TA, 0, sizeof(TA));
    memset(&TE, 0, sizeof(TE));
    TE.board_adjust = NULL;
    TE.ts = NULL;
    for (i = 0; i < CE_POS_COUNT; i++) {
        TE.pos[i].val = bad();
    }
    TE.pedal.val = bad();
    TE.driver_intent = bad();
    TA.tps1_1 = TA.tps1_2 = TA.tps2_1 = TA.tps2_2 = bad();
    TA.pedal1 = TA.pedal2 = TA.wastegate = TA.idle = bad();
    ce_etb_senscfg_defaults(&TS);
    t_now_us = 0;
}

/* configureAnalogTps() */
static void ts_analog(void)
{
    ts_clear();
    TC.tps1_1 = P_TRUE;
    TC.tps2_1 = P_TRUE;
    TS.tps1_min = 200;
    TS.tps1_max = 800;
    TS.tps2_min = 200;
    TS.tps2_max = 800;
    TS.tps_alpha = 1.0f;
    TS.tps_reset_threshold = 0.0f;
    TS.tps_reset_time_ms = 0.0f;
}

static p_bool ts_init(void)
{
    return ce_etb_sensors_init(&TX, &TS, &TC);
}

static void ts_read(void)
{
    TE.now_us = t_now_us;
    ce_etb_sensors_read(&TX, &TS, &TA, &TE);
}

static void ts_read2(ce_res v1, ce_res v2)
{
    TA.tps1_1 = v1;
    TA.tps2_1 = v2;
    ts_read();
}

/* seedTps(value): a deterministic starting point, then alpha 0.5 */
static void ts_seed(float v)
{
    TS.tps_alpha = 1.0f;
    ts_read2(tv(v), tv(v));
    FN(TE.pos[CE_POS_TPS1].val.v, v, 1e-3f);
    TS.tps_alpha = 0.5f;
}

/* TEST(TpsSmoothing, InitialZeroIsARealSample) */
static void t_ts_initial_zero(void)
{
    ce_smartavg f;
    ce_smartavg_reset(&f);
    FEQ(ce_smartavg_update(&f, 0.0f, 0.5f, 0.0f, 0.0f, 0u), 0.0f);
    /* "A closed-throttle sample participates in the next exponential average." */
    FEQ(ce_smartavg_update(&f, 20.0f, 0.5f, 0.0f, 0.0f, 0u), 10.0f);
}

/* TEST(TpsSmoothing, InvalidReadingClearsHistory) */
static void t_ts_invalid_clears(void)
{
    ts_analog();
    CHECK(!ts_init());
    ts_seed(20.0f);
    ts_read2(bad(), bad());
    CHECK(!TE.pos[CE_POS_TPS1].val.ok);
    ts_read2(tv(80.0f), tv(80.0f));
    /* "Seed recovery from the new valid input, not from before the fault." */
    FN(TE.pos[CE_POS_TPS1].val.v, 80.0f, 1e-3f);
}

/* TEST(TpsSmoothing, ReinitializationClearsHistory) */
static void t_ts_reinit(void)
{
    ts_analog();
    CHECK(!ts_init());
    ts_seed(20.0f);
    ts_read2(tv(40.0f), tv(40.0f));
    FN(TE.pos[CE_POS_TPS1].val.v, 30.0f, 1e-3f);
    CHECK(!ts_init());                                /* deinitTps(); initTps() */
    ts_read2(tv(80.0f), tv(80.0f));
    FN(TE.pos[CE_POS_TPS1].val.v, 80.0f, 1e-3f);      /* "a fresh filter" */
}

/* TEST(TpsSmoothing, NonfiniteAlphaIsRepaired) */
static void t_ts_nonfinite_alpha(void)
{
    ts_clear();
    TS.tps_alpha = F_NAN;
    CHECK(ce_etb_senscfg_fix(&TS));
    FEQ(TS.tps_alpha, 1.0f);
}

/* TEST(TpsSmoothing, UnconfiguredTpsLeavesResolvedSlotAvailable): the part without an
 * external provider; with no channel nothing is registered */
static void t_ts_unconfigured(void)
{
    ts_clear();
    CHECK(!ts_init());
    ts_read();
    CHECK(!TE.pos[CE_POS_TPS1].present);
    CHECK(!TE.pos[CE_POS_TPS2].present);
    CHECK(!TE.pos[CE_POS_TPS1].val.ok);
}

/* TEST(TpsSmoothing, NonfiniteReadingDoesNotPoisonRecovery) */
static void t_ts_nonfinite_reading(void)
{
    ts_analog();
    CHECK(!ts_init());
    ts_seed(20.0f);
    ts_read2(ce_res_val(F_NAN), tv(20.0f));
    CHECK(!TE.pos[CE_POS_TPS1].val.ok);
    ts_read2(tv(80.0f), tv(20.0f));
    FN(TE.pos[CE_POS_TPS1].val.v, 80.0f, 1e-3f);
}

/* TEST(TpsSmoothing, Defaults) */
static void t_ts_defaults(void)
{
    ts_clear();
    FEQ(TS.tps_alpha, 1.0f);
    FEQ(TS.tps_reset_threshold, 0.0f);
    FEQ(TS.tps_reset_time_ms, 0.0f);
}

/* TEST(TpsSmoothing, CalibrationRepairPreservesDisabledReset) */
static void t_ts_repair(void)
{
    float alphas[5];
    float invalid[3];
    int i;

    alphas[0] = 0.0f; alphas[1] = -1.0f; alphas[2] = 1.1f; alphas[3] = F_INF; alphas[4] = F_NAN;
    invalid[0] = -1.0f; invalid[1] = F_NAN; invalid[2] = F_INF;
    ts_clear();
    for (i = 0; i < 5; i++) {
        TS.tps_alpha = alphas[i];
        CHECK(ce_etb_senscfg_fix(&TS));
        FEQ(TS.tps_alpha, 1.0f);
    }
    TS.tps_alpha = 0.25f;
    (void)ce_etb_senscfg_fix(&TS);
    FEQ(TS.tps_alpha, 0.25f);
    FEQ(TS.tps_reset_threshold, 0.0f);
    FEQ(TS.tps_reset_time_ms, 0.0f);
    for (i = 0; i < 3; i++) {
        TS.tps_reset_threshold = invalid[i];
        TS.tps_reset_time_ms = invalid[i];
        CHECK(ce_etb_senscfg_fix(&TS));
        FEQ(TS.tps_reset_threshold, 10.0f);
        FEQ(TS.tps_reset_time_ms, 50.0f);
    }
}

/* TEST(TpsSmoothing, TransientResetThresholdAndTimeBoundaries) */
static void t_ts_boundaries(void)
{
    ce_smartavg f;
    p_u32 t = 0;
    ce_smartavg_reset(&f);
    FEQ(ce_smartavg_update(&f, 20.0f, 0.5f, 10.0f, 50.0f, t), 20.0f);
    t += 49000u;                                      /* moveTimeForwardMs(49) */
    /* "Equality meets the threshold, while the elapsed-time check is strict." */
    FEQ(ce_smartavg_update(&f, 30.0f, 0.5f, 10.0f, 50.0f, t), 30.0f);
    t += 50000u;
    FEQ(ce_smartavg_update(&f, 40.0f, 0.5f, 10.0f, 50.0f, t), 35.0f);
    t += 1000u;
    FEQ(ce_smartavg_update(&f, 20.0f, 0.5f, 10.0f, 50.0f, t), 20.0f);
    t += 1000u;
    FEQ(ce_smartavg_update(&f, 29.0f, 0.5f, 10.0f, 50.0f, t), 24.5f);
}

/* TEST(TpsSmoothing, BothResetSettingsMustBePositive) */
static void t_ts_both_positive(void)
{
    float thr[2];
    float tm[2];
    int i;
    thr[0] = 0.0f; tm[0] = 50.0f;
    thr[1] = 10.0f; tm[1] = 0.0f;
    for (i = 0; i < 2; i++) {
        ce_smartavg f;
        ce_smartavg_reset(&f);
        FEQ(ce_smartavg_update(&f, 20.0f, 0.5f, thr[i], tm[i], 0u), 20.0f);
        FEQ(ce_smartavg_update(&f, 80.0f, 0.5f, thr[i], tm[i], 1000u), 50.0f);
    }
}

/* TEST(TpsSmoothing, InvalidAlphaPassesThroughUntilBurn) */
static void t_ts_invalid_alpha(void)
{
    float alphas[5];
    int i;
    alphas[0] = 0.0f; alphas[1] = -1.0f; alphas[2] = 1.1f; alphas[3] = F_INF; alphas[4] = F_NAN;
    for (i = 0; i < 5; i++) {
        ce_smartavg f;
        ce_smartavg_reset(&f);
        FEQ(ce_smartavg_update(&f, 20.0f, alphas[i], 0.0f, 0.0f, 0u), 20.0f);
        FEQ(ce_smartavg_update(&f, 80.0f, alphas[i], 0.0f, 0.0f, 0u), 80.0f);
    }
}

/* TEST(TpsSmoothing, IndependentFiltersAndDriverIntent) */
static void t_ts_independent(void)
{
    ce_res u1, u2;
    p_bool red;
    ts_analog();
    TC.pedal1 = P_FALSE;                              /* throttlePedalPositionAdcChannel NONE */
    TS.tps_alpha = 0.5f;
    CHECK(!ts_init());
    ts_read2(tv(10.0f), tv(60.0f));
    FN(TE.pos[CE_POS_TPS1].val.v, 10.0f, 1e-3f);
    FN(TE.pos[CE_POS_TPS2].val.v, 60.0f, 1e-3f);
    TA.tps1_1 = tv(30.0f);
    TA.tps2_1 = tv(80.0f);
    u1 = ce_tpspair_get(&TX.tps1, TA.tps1_1, TA.tps1_2, &red);   /* Tps1Unfiltered */
    u2 = ce_tpspair_get(&TX.tps2, TA.tps2_1, TA.tps2_2, &red);
    FN(u1.v, 30.0f, 1e-3f);
    FN(u2.v, 80.0f, 1e-3f);
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 20.0f, 1e-3f);
    FN(TE.pos[CE_POS_TPS2].val.v, 70.0f, 1e-3f);
    /* "Match the fork/PPS convention: each resolved read advances the EMA." (one more
     * read advances both filters here) */
    ts_read();
    FN(TE.driver_intent.v, 25.0f, 1e-3f);
    CHECK(!TE.pos[CE_POS_TPS1].redundant);
}

/* TEST(TpsSmoothing, DisagreementIsCheckedBeforeFiltering) */
static void t_ts_disagreement(void)
{
    ce_res u;
    p_bool red;
    ts_analog();
    TC.tps1_2 = P_TRUE;
    TS.tps1_sec_min = 800;
    TS.tps1_sec_max = 200;
    TS.etb_split = (p_u8)(CE_MAX_TPS_PPS_DISCREPANCY * 10);   /* x0.1 % */
    TS.tps_alpha = 0.1f;
    CHECK(!ts_init());
    ts_read();
    CHECK(TE.pos[CE_POS_TPS1].redundant);
    TA.tps1_1 = tv(20.0f);
    /* the secondary exactly etbSplit above the primary: mock values are exact positions in
     * rusEFI, volts are not (20 % is 19.999996 here), so take the volts of the largest
     * secondary position that does not exceed the split */
    TA.tps1_2 = tv_sec(20.0f + (float)CE_MAX_TPS_PPS_DISCREPANCY);
    while (ce_linunit_get(&TX.tps1.sec, TA.tps1_2).v - ce_linunit_get(&TX.tps1.pri, TA.tps1_1).v
           > (float)CE_MAX_TPS_PPS_DISCREPANCY) {
        TA.tps1_2.v += 1e-6f;                         /* falling secondary: more volts, less % */
    }
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 20.0f + (float)CE_MAX_TPS_PPS_DISCREPANCY / 2.0f, 1e-3f);
    TA.tps1_2 = tv_sec(20.5f + (float)CE_MAX_TPS_PPS_DISCREPANCY);
    u = ce_tpspair_get(&TX.tps1, TA.tps1_1, TA.tps1_2, &red);
    EQ(u.code, CE_SR_INCONSISTENT);                   /* Tps1Unfiltered */
    ts_read();
    EQ(TE.pos[CE_POS_TPS1].val.code, CE_SR_INCONSISTENT);
    TA.tps1_1 = tv(80.0f);
    TA.tps1_2 = tv_sec(80.0f);
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 80.0f, 1e-3f);
}

/* TEST(TpsSmoothing, FordRedundancyIsPreserved) */
static void t_ts_ford(void)
{
    ce_res u;
    p_bool red;
    ts_analog();
    TC.tps1_2 = P_TRUE;
    TS.tps1_sec_min = 800;
    TS.tps1_sec_max = 200;
    TS.ford_tps = P_TRUE;
    TS.tps_sec_max = 100;                             /* tpsSecondaryMaximum 50 %: stored x0.5 */
    TS.tps_alpha = 0.5f;
    CHECK(!ts_init());
    ts_read();
    CHECK(TE.pos[CE_POS_TPS1].redundant);
    TA.tps1_1 = tv(20.0f);
    TA.tps1_2 = tv_sec(40.0f);
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 20.0f, 1e-3f);
    TA.tps1_1 = tv(30.0f);
    TA.tps1_2 = tv_sec(60.0f);
    u = ce_tpspair_get(&TX.tps1, TA.tps1_1, TA.tps1_2, &red);
    FN(u.v, 30.0f, 1e-3f);
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 25.0f, 1e-3f);
}

/* TEST(TpsSmoothing, CalibrationInvalidityAndTimeoutPropagate) */
static void t_ts_cal_timeout(void)
{
    ce_res u;
    p_bool red;
    ts_analog();
    TS.tps_alpha = 0.5f;
    CHECK(!ts_init());
    TA.tps1_1 = ce_res_val(1.0f);
    TA.tps2_1 = ce_res_val(1.0f);
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 0.0f, 1e-6f);
    TA.tps1_1 = ce_res_val(1.6f);
    u = ce_tpspair_get(&TX.tps1, TA.tps1_1, TA.tps1_2, &red);
    FN(u.v, 20.0f, 1e-3f);
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 10.0f, 1e-3f);
    FEQ(TE.pos[CE_POS_TPS1].raw_pri, 1.6f);
    TA.tps1_1 = ce_res_val(-1.0f);
    ts_read();
    CHECK(!TE.pos[CE_POS_TPS1].val.ok);
    TA.tps1_1 = ce_res_val(2.5f);
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 50.0f, 1e-3f);
    /* moveTimeForwardMs(11): the sample is older than the 10 ms timeout; here the ADC layer
     * reports the stale sample as a timeout result */
    TA.tps1_1 = ce_res_err(CE_SR_TIMEOUT);
    ts_read();
    EQ(TE.pos[CE_POS_TPS1].val.code, CE_SR_TIMEOUT);
    TA.tps1_1 = ce_res_val(4.0f);
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 100.0f, 1e-3f);
}

/* TEST(TpsSmoothing, PreRegisteredRawProviderCanUseFilter): the filter part (the raw
 * provider is registered by the caller in cefi: ce_tps_filter takes its value) */
static void t_ts_raw_provider(void)
{
    ce_smartavg f;
    ce_res r;
    ce_smartavg_reset(&f);
    r = ce_tps_filter(&f, ce_res_val(40.0f), 1.0f, 0.0f, 0.0f, 0u);
    FEQ(r.v, 40.0f);
    r = ce_tps_filter(&f, ce_res_val(60.0f), 0.5f, 0.0f, 0.0f, 0u);
    FEQ(r.v, 50.0f);
}

/* TEST(TpsSmoothing, FaultAndRecoveryOnlyResetTheAffectedThrottle) */
static void t_ts_fault_recovery(void)
{
    ts_analog();
    TS.tps_alpha = 0.5f;
    CHECK(!ts_init());
    ts_read2(tv(20.0f), tv(60.0f));
    FN(TE.pos[CE_POS_TPS1].val.v, 20.0f, 1e-3f);
    FN(TE.pos[CE_POS_TPS2].val.v, 60.0f, 1e-3f);

    ts_read2(bad(), tv(80.0f));
    CHECK(!TE.pos[CE_POS_TPS1].val.ok);
    FN(TE.pos[CE_POS_TPS2].val.v, 70.0f, 1e-3f);
    ts_read2(tv(80.0f), tv(80.0f));
    FN(TE.pos[CE_POS_TPS1].val.v, 80.0f, 1e-3f);
    FN(TE.pos[CE_POS_TPS2].val.v, 75.0f, 1e-3f);

    ts_read2(tv(60.0f), ce_res_val(F_INF));
    CHECK(!TE.pos[CE_POS_TPS2].val.ok);
    FN(TE.pos[CE_POS_TPS1].val.v, 70.0f, 1e-3f);
    /* rusEFI reads only Tps2 here; this read advances throttle 1 too, not checked */
    ts_read2(tv(60.0f), tv(20.0f));
    FN(TE.pos[CE_POS_TPS2].val.v, 20.0f, 1e-3f);
}

/* TEST(SensorInit, Tps) */
static void t_si_tps(void)
{
    ts_clear();
    TC.tps1_1 = P_TRUE;
    TS.tps1_min = 200;                                /* 1 volt */
    TS.tps1_max = 800;                                /* 4 volts */
    CHECK(!ts_init());
    CHECK(TX.tps1.configured);
    TA.tps1_1 = ce_res_val(1.0f); ts_read();
    CHECK(TE.pos[CE_POS_TPS1].val.ok);
    FN(TE.pos[CE_POS_TPS1].val.v, 0.0f, 0.01f);       /* closed throttle */
    TA.tps1_1 = ce_res_val(2.5f); ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 50.0f, 0.01f);      /* half throttle */
    TA.tps1_1 = ce_res_val(4.0f); ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 100.0f, 0.01f);     /* full throttle */
    TA.tps1_1 = ce_res_val(0.0f); ts_read();
    CHECK(!TE.pos[CE_POS_TPS1].val.ok);               /* out of range */
    TA.tps1_1 = ce_res_val(5.0f); ts_read();
    CHECK(!TE.pos[CE_POS_TPS1].val.ok);
    TA.tps1_1 = ce_res_val(2.5f); ts_read();          /* the passthru (redundant sensor) */
    FN(TE.pos[CE_POS_TPS1].val.v, 50.0f, 0.01f);
}

/* TEST(SensorInit, TpsValuesTooClose): initTps's firmwareError is the return value */
static void t_si_too_close(void)
{
    ts_clear();
    TC.tps1_1 = P_TRUE;
    TS.tps1_min = 200; TS.tps1_max = 298;             /* "Should fail, 0.49 volts apart" */
    CHECK(ts_init());
    TS.tps1_min = 298; TS.tps1_max = 200;             /* "-0.49 volts apart" */
    CHECK(ts_init());
    TS.tps1_min = 200; TS.tps1_max = 302;             /* "Should succeed, 0.51 volts apart" */
    CHECK(!ts_init());
    TS.tps1_min = 302; TS.tps1_max = 200;             /* "-0.51 volts apart" */
    CHECK(!ts_init());
    /* "With no pin, it should be ok that they are the same" (a bogus pin index is the
     * same in cefi: a channel is assigned or not) */
    TC.tps1_1 = P_FALSE;
    TS.tps1_min = 200; TS.tps1_max = 200;
    CHECK(!ts_init());
    /* "de-init and re-init should also work without error" */
    CHECK(!ts_init());
}

/* TEST(SensorInit, TpsRawVoltageAvailableWithInvalidCalibration) */
static void t_si_raw_voltage(void)
{
    ts_clear();
    TC.tps1_1 = P_TRUE;
    TA.tps1_1 = ce_res_val(2.5f);
    /* control: a usable calibration shows the raw voltage */
    TS.tps1_min = 200; TS.tps1_max = 800;
    CHECK(!ts_init());
    ts_read();
    FN(TE.pos[CE_POS_TPS1].raw_pri, 2.5f, 0.01f);
    /* 0.49 volts apart: rejected */
    TS.tps1_min = 200; TS.tps1_max = 298;
    CHECK(ts_init());
    ts_read();
    FN(TE.pos[CE_POS_TPS1].raw_pri, 2.5f, 0.01f);
    CHECK(!TE.pos[CE_POS_TPS1].present);              /* !Sensor::hasSensor(Tps1) */
    CHECK(!TE.pos[CE_POS_TPS1].val.ok);
    /* repairing the calibration brings the position back */
    TS.tps1_min = 200; TS.tps1_max = 800;
    CHECK(!ts_init());
    ts_read();
    FN(TE.pos[CE_POS_TPS1].val.v, 50.0f, 0.5f);
}

/* TEST(SensorInit, Pedal) */
static void t_si_pedal(void)
{
    ts_clear();
    TC.pedal1 = P_TRUE;
    TS.pedal_up_v = 1.0f;
    TS.pedal_wot_v = 4.0f;
    CHECK(!ts_init());
    CHECK(TX.pedal.configured);
    TA.pedal1 = ce_res_val(1.0f); ts_read();
    FN(TE.pedal.val.v, 0.0f, 0.01f);
    TA.pedal1 = ce_res_val(2.5f); ts_read();
    FN(TE.pedal.val.v, 50.0f, 0.01f);
    TA.pedal1 = ce_res_val(4.0f); ts_read();
    FN(TE.pedal.val.v, 100.0f, 0.01f);
    TA.pedal1 = ce_res_val(0.0f); ts_read();
    CHECK(!TE.pedal.val.ok);
    TA.pedal1 = ce_res_val(5.0f); ts_read();
    CHECK(!TE.pedal.val.ok);
    TA.pedal1 = ce_res_val(2.5f); ts_read();
    FN(TE.pedal.val.v, 50.0f, 0.01f);
}

/* TEST(SensorInit, DriverIntentNoPedal) */
static void t_si_intent_no_pedal(void)
{
    ts_analog();
    TC.pedal1 = P_FALSE;
    CHECK(!ts_init());
    TA.tps1_1 = tv(25.0f);
    TA.pedal1 = ce_res_val(0.75f * 5.0f);             /* the pedal at 75 %: not proxied */
    ts_read();
    CHECK(TE.pos[CE_POS_TPS1].present);
    CHECK(TE.driver_intent.ok);
    FN(TE.driver_intent.v, 25.0f, 1e-3f);             /* "Should get the TPS" */
}

/* TEST(SensorInit, DriverIntentWithPedal) */
static void t_si_intent_pedal(void)
{
    ts_analog();
    TC.pedal1 = P_TRUE;
    CHECK(!ts_init());
    TA.tps1_1 = tv(25.0f);
    TA.pedal1 = ce_res_val(0.75f * 5.0f);             /* default calibration 0 V .. 5 V */
    ts_read();
    CHECK(TE.driver_intent.ok);
    FN(TE.driver_intent.v, 75.0f, 1e-3f);             /* "Should get the pedal" */
}

/* TEST(SensorInit, FordTps) */
static void t_si_ford(void)
{
    ts_clear();
    TC.pedal1 = TC.pedal2 = P_TRUE;
    TC.tps1_1 = TC.tps1_2 = P_TRUE;
    TS.ford_tps = P_TRUE;
    TS.ford_pps = P_TRUE;
    TS.tps1_min = 200;                                /* 1.00 volt */
    TS.tps1_max = 302;                                /* 1.51 volts */
    CHECK(!ts_init());                                /* "Should succeed, 0.51 volts apart" */
    CHECK(!ts_init());                                /* re-init */
}

/* TEST_F(LinearFuncTest, TestInRange / TestOutOfRange): maps (1, 4) -> (100, -100) */
static void lf_point(const ce_linf *f, float in, float out)
{
    ce_res r = ce_linf_convert(f, in);
    CHECK(r.ok);
    FN(r.v, out, 1e-4f);
}

static void t_linear_func(void)
{
    ce_linf f;
    ce_linf_init(&f, 1.0f);
    ce_linf_configure(&f, 1.0f, 100.0f, 4.0f, -100.0f, -110.0f, 110.0f);
    lf_point(&f, 2.5f, 0.0f);
    lf_point(&f, 1.0f, 100.0f);
    lf_point(&f, 4.0f, -100.0f);
    CHECK(!ce_linf_convert(&f, 0.5f).ok);
    CHECK(!ce_linf_convert(&f, 4.5f).ok);
}

/* a cable throttle car: no pedal pair configured, ProxySensor::hasSensor() is false and
 * blinkEtbErrorCodes returns early, the blinkers stay as they were */
static void t_blink_no_pedal(void)
{
    ce_etbs s;
    fresh();
    ce_etbs_create(&s, &C, &SC);
    s.e[0].etbErrorCode = (p_s8)CE_ETBST_TPS_ERROR;
    s.e[0].etbErrorCodeBlinker = 0;
    ts_clear();
    CHECK(!ts_init());
    ts_read();
    CHECK(!TE.pedal.present);                         /* from ce_etb_sensors_read */
    env.pedal.present = TE.pedal.present;
    ce_etbs_blink(&s, &env, P_FALSE, P_FALSE);
    EQ(s.e[0].etbErrorCodeBlinker, 0);
    /* with a pedal pair it blinks */
    TC.pedal1 = P_TRUE;
    CHECK(!ts_init());
    ts_read();
    CHECK(TE.pedal.present);
    env.pedal.present = TE.pedal.present;
    ce_etbs_blink(&s, &env, P_FALSE, P_FALSE);
    EQ(s.e[0].etbErrorCodeBlinker, CE_ETBST_TPS_ERROR);
}

/* the first closed-loop cycle after init: an unset timer saturates at 2^32 / 168 MHz = 25.6 s,
 * not 4295 s */
static void t_first_dt(void)
{
    fresh();
    env.ign_on = P_TRUE;
    env.sensors_should_work = P_TRUE;
    env.rpm = 1000.0f;
    env.engine_moved_recently = P_TRUE;
    set_pos(CE_POS_TPS1, 10.0f, P_TRUE);
    set_pedal(50.0f, P_TRUE);
    mk(0);
    mk_motor();
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, &M, &C.etb, ce_etb_pedal_table, &C);
    env.now_us = 5000000u;
    ce_etb_update(&E, &env);
    FN(E.m_lastPidDtMs, 25565.281f, 0.01f);
    env.now_us = 5002000u;
    ce_etb_update(&E, &env);
    FN(E.m_lastPidDtMs, 2.0f, 1e-3f);
}

/* TLE9201 H-bridge diagnosis over a fake SPI */
static p_u8 g_tle_diag, g_tle_rev;
static p_u16 g_tle_last_tx;
static int g_tle_fail;
static int g_tle_n;

static int tle_xfer(void *ctx, p_u16 tx, p_u16 *rx)
{
    (void)ctx;
    g_tle_n++;
    if (g_tle_fail) {
        return -1;
    }
    /* the reply to a read arrives in the next exchange, as in the real chip */
    if (rx != NULL) {
        if (tx == CE_TLE9201_REG_RD_DIA) {
            *rx = g_tle_diag;
        } else if (tx == CE_TLE9201_REG_RD_REV) {
            *rx = g_tle_rev;
        } else {
            *rx = 0;
        }
    }
    g_tle_last_tx = tx;
    return 0;
}

static void t_tle9201(void)
{
    ce_tle9201 t;
    p_u32 ev;
    p_u8 v = 0;

    ce_tle9201_init(&t, tle_xfer, NULL);
    g_tle_diag = 0xFF;                                /* all fine: outputs enabled, no failure */
    g_tle_rev = 0x25;
    g_tle_fail = 0;
    g_tle_n = 0;
    EQ(ce_tle9201_read_reg(&t, CE_TLE9201_REG_RD_REV, &v), 0);
    EQ(v, 0x25);
    EQ(g_tle_n, 2);

    ev = ce_tle9201_poll(&t);
    CHECK((ev & CE_TLE_EV_REV_OK) != 0);
    CHECK((ev & CE_TLE_EV_DIAG_NEW) != 0);
    EQ(t.diag_ok_counter, 1);
    CHECK(strcmp(ce_tle9201_out_text(t.diag), "No failure") == 0);
    ev = ce_tle9201_poll(&t);                         /* nothing changed */
    EQ(ev, 0);

    g_tle_diag = (p_u8)(CE_TLE9201_DIAG_EN | CE_TLE9201_DIAG_OT | 0x0Eu);   /* over current, short to GND at OUT1 */
    ev = ce_tle9201_poll(&t);
    CHECK((ev & CE_TLE_EV_DIAG_NEW) != 0);
    EQ(t.diag_ok_counter, 1);
    CHECK((t.diag & CE_TLE9201_DIAG_CL) == 0);
    CHECK(strcmp(ce_tle9201_out_text(t.diag), "Short to GND at OUT1") == 0);

    g_tle_rev = 0x55;
    ev = ce_tle9201_poll(&t);
    CHECK((ev & CE_TLE_EV_REV_BAD) != 0);

    g_tle_fail = 1;
    ev = ce_tle9201_poll(&t);
    CHECK((ev & CE_TLE_EV_SPI_FAIL) != 0);
    ev = ce_tle9201_poll(&t);                         /* reported once */
    CHECK((ev & CE_TLE_EV_SPI_FAIL) == 0);
    g_tle_fail = 0;
    EQ(ce_tle9201_reset_diag(&t), 0);
    EQ(g_tle_last_tx, CE_TLE9201_REG_RES_DIA);
}

/* the motor outputs into the software PWM */
static void t_dcm_pwm(void)
{
    ce_pwm pwm;
    ce_dcm m;
    p_u32 levels, next;

    ce_pwm_init(&pwm);
    ce_dcm_init(&m);
    CHECK(ce_dcm_start(&m, P_TRUE, P_FALSE, 800) == 0);   /* two wire: PWM on the direction pins */
    ce_dcm_enable(&m);
    ce_dcm_set(&m, 0.5f);
    FN(ce_dcm_out(&m, 0), 1.0f, 0.0f);                 /* enable: plain pin, on */
    FN(ce_dcm_out(&m, 1), 0.5f, 0.0f);
    FN(ce_dcm_out(&m, 2), 0.0f, 0.0f);
    ce_dcm_apply_pwm(&m, &pwm, 0, 1, 2, 0);
    levels = ce_pwm_run(&pwm, 0, &next);
    CHECK((levels & 1u) != 0);                         /* enable on */
    CHECK((levels & 4u) == 0);                         /* direction 2 off */

    /* reverse: PWM moves to direction 2; battery voltage compensation boosts the duty */
    ce_dcm_set_batt(&m, 7.0f, P_TRUE);
    ce_dcm_set(&m, -0.25f);
    FN(ce_dcm_out(&m, 1), 0.0f, 0.0f);
    FN(ce_dcm_out(&m, 2), 0.5f, 1e-6f);                /* 0.25 * 14 / 7 */
    ce_dcm_set_batt(&m, 0.0f, P_TRUE);                 /* a zero reading must not blow up */
    ce_dcm_set(&m, -0.25f);
    FN(ce_dcm_out(&m, 2), 0.25f, 1e-6f);

    /* inverted bridge (TLE9201 two wire mode): the idle pins are high */
    ce_dcm_init(&m);
    ce_dcm_start(&m, P_FALSE, P_TRUE, 800);
    ce_dcm_set(&m, 0.4f);
    FN(ce_dcm_out(&m, 0), 0.4f, 1e-6f);                /* PWM on the enable pin */
    FN(ce_dcm_out(&m, 1), 0.0f, 0.0f);                 /* dir 1: 1 - 1 */
    FN(ce_dcm_out(&m, 2), 1.0f, 0.0f);                 /* reciprocal */

    /* below 1 % the bridge is off; NaN and out of range are made safe */
    ce_dcm_set(&m, 0.005f);
    FN(ce_dcm_out(&m, 0), 0.0f, 0.0f);
    ce_dcm_set(&m, 5.0f);
    FN(ce_dcm_out(&m, 0), 1.0f, 0.0f);
    ce_dcm_set(&m, ce_fsqrt(-1.0f) + 1.0f);            /* ce_fsqrt(-1) is 0: a normal 1.0 */
    FN(ce_dcm_get(&m), 1.0f, 0.0f);
}

void test_etb(void)
{
    /* rusEFI: test_etb.cpp */
    t_init_no_pedal();
    t_init_missing_throttle();
    t_init_single();
    t_init_second_slot();
    t_init_dual();
    t_init_wastegate();
    t_init_no_function();
    t_init_not_redundant_tps();
    t_init_not_redundant_pedal();
    t_init_no_sensor();
    t_init_no_throttles();
    t_idle_plumbing();
    t_setpoint_only_pedal();
    t_setpoint_second_trim();
    t_setpoint_idle();
    t_setpoint_rev_limit();
    t_rev_limit_indicator();
    t_setpoint_no_pedal_map();
    t_setpoint_idle_valve();
    t_setpoint_wastegate();
    t_setpoint_lua();
    t_tps_sensor();
    t_out_invalid();
    t_out_valid();
    t_out_range();
    t_out_pause();
    t_out_limp();
    t_duty_channel();
    t_closed_loop_pid();
    t_jam_detection();
    t_dc_wastegate_invalid();
    t_jam_timer_restarts();
    t_open_loop_throttle();
    t_open_loop_wastegate();
    t_open_loop_non_throttle();
    t_traction_control();
    /* rusEFI: test_etb_integrated.cpp */
    t_integrated();
    t_failed_pedal_antilag();
    t_intermittent_tps();
    t_intermittent_pps();
    /* rusEFI: test_dc_motor.cpp, test_dc_hardware_pool.cpp */
    t_dcm_disable();
    t_dcm_disable2();
    t_dcm_enable();
    t_dcm_unconfigured();
    t_dcm_enable_pin_mode();
    t_dcm_direction_pins_mode();
    t_dcm_frequency();
    /* rusEFI: sensor/redundant.cpp */
    t_redundant();
    t_redundant_ignore_second();
    t_redundant_ford();
    /* rusEFI: test_pid.cpp */
    t_pid_scheduled_p();
    t_pid();
    t_pid_limits();
    t_pid_cond_optin();
    t_pid_cond_pd();
    t_pid_cond_more();
    /* own tests */
    t_defaults();
    t_trim_table();
    t_autotune();
    t_autocal();
    t_autocal_ts();
    t_bench();
    t_limp();
    t_first_dt();
    t_blink_no_pedal();
    t_config_after_jam();
    t_dcm_latch();
    t_status_reasons();
    t_blink();
    t_config_change();
    t_tps_init();
    t_smoothing();
    t_ts_initial_zero();
    t_ts_invalid_clears();
    t_ts_reinit();
    t_ts_nonfinite_alpha();
    t_ts_unconfigured();
    t_ts_nonfinite_reading();
    t_ts_defaults();
    t_ts_repair();
    t_ts_boundaries();
    t_ts_both_positive();
    t_ts_invalid_alpha();
    t_ts_independent();
    t_ts_disagreement();
    t_ts_ford();
    t_ts_cal_timeout();
    t_ts_raw_provider();
    t_ts_fault_recovery();
    t_si_tps();
    t_si_too_close();
    t_si_raw_voltage();
    t_si_pedal();
    t_si_intent_no_pedal();
    t_si_intent_pedal();
    t_si_ford();
    t_linear_func();
    t_tle9201();
    t_dcm_pwm();
}
