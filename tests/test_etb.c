/* test_etb.c - the electronic throttle library: ETB controller (ce_etb), DC motor and
 * TLE9201 (ce_dcm), the float PID (ce_fpid), and the ETB's reading of the sensor registry (ce_etb_env_read).
 * Translated from rusEFI unit_tests/tests/actuators/test_etb.cpp, test_etb_integrated.cpp,
 * test_dc_motor.cpp, test_dc_hardware_pool.cpp (TooHighEtbFrequencyIsFatal) and
 * at 4185dc5, (C) rusEFI contributors, GPL v3. The expected values are
 * rusEFI's; every test keeps rusEFI's name in a comment. Where rusEFI mocks an object (StrictMock<MockMotor>,
 * MockVp3d) the test uses the real ce_dcm or a small function and checks the same
 * calls through the motor's state. Not translated: EtbLifetime (C++ static object
 * lifetime), sentTps* (SENT input), the HbridgeGpio* pool tests (GPIO chip driver). The TPS smoothing, init_tps,
 * redundant sensor and linear function tests (rusEFI's tps_smoothing, sensor_init, redundant, lin_func) belong to the
 * sensor registry that makes those sensors: tests/test_sens.c.
 * The library reads the one tune (ce_cfg) in place. The ported tests keep the old settings structs of port-etb
 * (tests/fx_etb.h): a test fills them in rusEFI's own numbers, fx_etb_sync writes them into a tune before every library
 * call (macros below), and the auto calibration's limits are read back. tests/fx_etb.c holds the old defaults, which
 * t_defaults compares with the tune's.
 * Tests after "own tests" are not rusEFI's (autotune, auto calibration, bench test,
 * limp state, defaults, TLE9201 protocol). */
#include <string.h>
#include "t.h"
#include "ce_etb.h"
#include "ce_fmath.h"
#include "ce_tune.h"
#include "ce_cfg2.h"
#include "fx_etb.h"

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
static ce_limp L;                   /* the engine's limp manager */
#define FATAL_OF(l) (!(l)->allow_trig.value)   /* a fatal error clears every permission */
static ce_etb_env env;

/* the sensor result is the registry's (ce_sens.h) */
#define ce_res ce_sres
#define ce_res_val ce_sres_val
#define ce_res_err ce_sres_bad
#define CE_SR_UNKNOWN CE_SC_UNKNOWN

static ce_sres bad(void)
{
    return ce_sres_bad(CE_SC_UNKNOWN);
}

/* ---------------------------------------------------------------- the library on the one tune */

static ce_cfg T;                      /* the tune the library reads: the factory tune with the fixture written over it */
static ce_tune TU;
static int t_ready;

static void fx_sync(void)
{
    if (!t_ready) {
        ce_cfg_defaults(&T);
        ce_tune_init(&TU, &T);
        t_ready = 1;
    }
    fx_etb_sync(&T, &C, &SC);
}

static void fx_back(void)
{
    fx_etb_back(&T, &SC);
}

static void w_etb_update(ce_etb *e, const ce_etb_env *v)
{
    fx_sync();
    ce_etb_update(e, v);
    fx_back();
}

static void w_etbs_update(ce_etbs *s, const ce_etb_env *v)
{
    fx_sync();
    ce_etbs_update(s, v);
    fx_back();
}

#define ce_etb_update w_etb_update
#define ce_etbs_update w_etbs_update
#define ce_etb_create(e, i, c, l) (fx_sync(), (void)(c), ce_etb_create((e), (i), &T, &TU, (l)))
#define ce_etbs_create(s, c, sc) (fx_sync(), (void)(c), (void)(sc), ce_etbs_create((s), &T, &TU, &L))
#define ce_etb_init(e, v, f, m, pid, fn, ctx) (fx_sync(), (void)(pid), ce_etb_init((e), (v), (f), (m), (fn), (ctx)))
#define ce_etbs_init(s, v, st) (fx_sync(), ce_etbs_init((s), (v), (st)))
#define ce_etbs_config_changed(s, v) (fx_sync(), ce_etbs_config_changed((s), (v)))
#define ce_etbs_pick_etb_or_stepper(s) (fx_sync(), ce_etbs_pick_etb_or_stepper(s))
#define ce_etb_setpoint(e, v, o) (fx_sync(), ce_etb_setpoint((e), (v), (o)))
#define ce_etb_open_loop(e, t) (fx_sync(), ce_etb_open_loop((e), (t)))
#define ce_etb_closed_loop(e, v, t, o) (fx_sync(), ce_etb_closed_loop((e), (v), (t), (o)))
#define ce_etb_check_jam(e, v, sp_, o) (fx_sync(), ce_etb_check_jam((e), (v), (sp_), (o)))
#define ce_etb_set_output(e, v, ok, val) (fx_sync(), ce_etb_set_output((e), (v), (ok), (val)))
#define ce_etb_pedal_table(c, r, p) (fx_sync(), ce_etb_pedal_table((c), (r), (p)))
#define ce_etb_trim_table(c, r, p) (fx_sync(), ce_etb_trim_table((c), (r), (p)))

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
    fx_etb_defaults(&C);
    fx_etb_senscfg_defaults(&SC);
    ce_limp_init(&L);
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
    CHECK(!FATAL_OF(s.limp));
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
    CHECK(FATAL_OF(s.limp));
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
    CHECK(s.e[0].pid.cfg == &s.e[0].view);
    FN(s.e[0].view.p, C.etb.p, 0.0f);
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
    CHECK(s.e[1].pid.cfg == &s.e[1].view);
    FN(s.e[1].view.p, C.etb.p, 0.0f);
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
    CHECK(s.e[0].pid.cfg == &s.e[0].view);
    FN(s.e[0].view.p, C.etb.p, 0.0f);
    CHECK(s.e[1].pid.cfg == &s.e[1].view);
    FN(s.e[1].view.p, C.etb.p, 0.0f);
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
    CHECK(s.e[0].pid.cfg == &s.e[0].view);
    C.ewg.p = 7.0f;                           /* the wastegate's own PID: etbWastegatePid */
    ce_etbs_init(&s, &env, P_FALSE);
    FN(s.e[0].view.p, 7.0f, 0.0f);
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
    CHECK(!FATAL_OF(s.limp));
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
    ce_limp_fatal_error(&L);                            /* "Trip a fatal error" */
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
    ce_limp_fatal_error(&L);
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
    C.etb = pid;                                      /* the throttle's PID settings are the tune's etb_* */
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
    CHECK(!L.allow_etb.value);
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
    ce_limp_fatal_error(&L);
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

/* The sensors of test_etb_integrated.cpp: rusEFI mocks them in the registry (Sensor::setMockValue), and the controllers
 * read them from there; ce_etb_env_read fills the environment */
static ce_sreg REG;

static void integ_setup(void)
{
    fresh();
    ce_sreg_init(&REG);
    ce_sensor_mock(&REG, CE_ST_Tps1, 25.0f, 1);
    ce_sensor_mock(&REG, CE_ST_AcceleratorPedal, 0.0f, 1);
    ce_sensor_mock(&REG, CE_ST_AcceleratorPedalPrimary, 0.0f, 1);
    ce_sensor_mock(&REG, CE_ST_DriverThrottleIntent, 0.0f, 0);
}

static void integ_read(void)
{
    ce_etb_env_read(&env, &REG);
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
    CHECK(!env.pos[CE_POS_TPS2].present);
    FN(env.pos[CE_POS_TPS1].val.v, 25.0f, 1e-3f);
    EQ(s.e[0].reset_count + s.e[1].reset_count, 0);
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_OK);
    EQ(s.e[0].reset_count + s.e[1].reset_count, 1);   /* only throttle 1 has a sensor */
    EQ(ce_etbs_init(&s, &env, P_FALSE), CE_ETB_OK);
    EQ(s.e[0].reset_count + s.e[1].reset_count, 1);
    ce_etbs_set_idle(&s, 0.0f);
    unused = &s.m[0];
    (void)unused;

    /* the pedal at 40 % */
    ce_sensor_mock(&REG, CE_ST_AcceleratorPedal, 40.0f, 1);
    integ_read();
    FN(env.pedal.val.v, 40.0f, 1e-3f);
    ce_etb_update(&s.e[0], &env);
    FN(s.e[0].m_adjustedTarget, 40.0f, 1e-3f);

    set_pedal(10.0f, P_TRUE);
    ce_etb_update(&s.e[0], &env);

    /* the position sensors without a mock: the registry has none, the slot is absent */
    ce_sreg_reset(&REG);
    integ_read();
    CHECK(!env.pos[CE_POS_TPS1].present);
    CHECK(!env.pos[CE_POS_TPS1].val.ok);
    CHECK(!env.pedal.present);
    CHECK(!env.pedal_primary_present);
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

/* ---------------------------------------------------------------- own tests */

/* the ETB defaults are rusEFI's (setDefaultEtbParameters, setDefaultEtbBiasCurve and
 * the base engine defaults), including the byte-rounded tables */
static void t_defaults(void)
{
    static const p_u8 pedal_bins[8] = { 0, 14, 29, 43, 57, 71, 86, 100 };
    static const p_u8 rpm_bins[8] = { 7, 8, 17, 26, 35, 44, 53, 70 };
    static ce_cfg D, F;
    static unsigned char pd[CE_PAGE2_SIZE], pf[CE_PAGE2_SIZE];
    int i, j, diff = 0;

    ce_cfg_defaults(&D);
    for (i = 0; i < 8; i++) {
        EQ(D.pedalToTpsPedalBins[i], pedal_bins[i]);
        EQ(D.pedalToTpsRpmBins[i], rpm_bins[i]);
        EQ(D.pedalToTpsTable[i * 8 + 3], pedal_bins[i]);
    }
    EQ(D.etbFunctions1, CE_DC_THROTTLE1);
    EQ(D.etbFunctions2, CE_DC_THROTTLE2);
    EQ(D.etbFreq, 800);
    FN(D.etb_pFactor, 1.0f, 0.0f);
    FN(D.etb_iFactor, 10.0f, 0.0f);
    FN(D.etb_dFactor, 0.05f, 0.0f);
    EQ(D.etb_minValue, -100);
    EQ(D.etb_maxValue, 100);
    EQ(D.etb_iTermMin, -30);
    EQ(D.etb_iTermMax, 30);
    EQ(D.etbJamDetectThreshold, 10);
    EQ(D.etbMinimumPosition, 10);
    EQ(D.etbMaximumPosition, 100);
    EQ(D.etbRevLimitRange, 250);
    FN(D.etbIdleThrottleRange, 15.0f, 0.0f);
    FN(D.etbBiasValues[0], -20.0f, 0.0f);
    FN(D.etbBiasValues[7], 25.0f, 0.0f);
    EQ(D.dcWastegateBiasValues[1], -1800);
    EQ(D.tractionControlSlipBins[0], 90);
    EQ(D.tractionControlSlipBins[5], 120);
    EQ(D.tractionControlSpeedBins[0], 10);
    EQ(D.tractionControlSpeedBins[5], 120);
    /* rusEFI leaves the throttle 2 trim axes at zero */
    EQ(D.throttle2TrimRpmBins[0], 0);
    EQ(D.throttle2TrimRpmBins[5], 0);
    /* the default pedal map is identity: pedal 40 % at any rpm */
    FN(ce_etb_pedal_table(&D, 3000.0f, 40.0f), 40.0f, 1e-3f);
    FN(ce_etb_pedal_table(&D, 0.0f, 100.0f), 100.0f, 0.0f);
    FN(ce_etb_trim_table(&D, 3000.0f, 40.0f), 0.0f, 0.0f);

    /* the tune's defaults are port-etb's, byte for byte, over the etb area */
    ce_cfg_defaults(&F);
    fx_etb_defaults(&C);
    fx_etb_senscfg_defaults(&SC);
    fx_etb_sync(&F, &C, &SC);
    memset(pd, 0, sizeof(pd));
    memset(pf, 0, sizeof(pf));
    ce_cfg2_encode(&D, pd);
    ce_cfg2_encode(&F, pf);
    for (j = 0; j < CE_P2_NAREAS; j++) {
        if (strcmp(ce_p2_areas[j].id, "etb") != 0)
            continue;
        for (i = ce_p2_areas[j].off; i < ce_p2_areas[j].off + ce_p2_areas[j].size; i++)
            if (pd[i] != pf[i]) {
                diff++;
                printf("default differs: etb byte %d: tune %d, fixture %d\n", i, pd[i], pf[i]);
            }
    }
    EQ(diff, 0);
}

/* the throttle 2 trim map: Map3D<int8_t> with x0.1 values, rpm bins x100 */
static void t_trim_table(void)
{
    static const p_u8 rpm_x100[CE_ETB2_TRIM_RPM_SIZE] = { 7, 8, 22, 36, 50, 70 };
    int r, k;
    fx_etb_defaults(&C);
    /* rusEFI's defaults leave the axes at zero: the test sets its own */
    for (r = 0; r < CE_ETB2_TRIM_SIZE; r++) {
        C.t2_tps_bins[r] = (p_u8)(r * 20);
        for (k = 0; k < CE_ETB2_TRIM_RPM_SIZE; k++) {
            C.t2_trim[r][k] = (p_s8)(r * 10 + k);       /* x0.1 % */
        }
    }
    for (k = 0; k < CE_ETB2_TRIM_RPM_SIZE; k++) {
        C.t2_rpm_bins[k] = rpm_x100[k];
    }
    /* exactly on the bins: tps bins 0,20,40,60,80,100; rpm bins 700,800,2200,3600,5000,7000 */
    FN(ce_etb_trim_table(&T, 800.0f, 20.0f), 1.0f * 10.0f * 0.1f + 0.1f, 1e-4f);
    FN(ce_etb_trim_table(&T, 7000.0f, 100.0f), 5.5f, 1e-4f);
    /* off scale low/high clamps */
    FN(ce_etb_trim_table(&T, 0.0f, 0.0f), 0.0f, 1e-6f);
    FN(ce_etb_trim_table(&T, 99999.0f, 500.0f), 5.5f, 1e-4f);
    /* half way between two rpm bins of the first row */
    FN(ce_etb_trim_table(&T, 1500.0f, 0.0f), 0.1f + 0.1f * 0.5f, 1e-4f);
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
    CHECK(ce_etb_init(&e, &env, CE_DC_THROTTLE1, &M, &C.etb, ce_etb_pedal_table, &T));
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
    CHECK(!FATAL_OF(&L));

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
    CHECK(FATAL_OF(&L));
    CHECK(!L.allow_etb.value);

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
    ce_limp l;
    ce_limp_init(&l);
    CHECK(ce_limp_allow_etb(&l, P_FALSE));
    ce_limp_report_etb_jammed(&l);
    CHECK(!ce_limp_allow_etb(&l, P_FALSE));
    CHECK(ce_limp_allow_etb(&l, P_TRUE));             /* etbIgnoreJamProtection */
    EQ(l.allow_etb.reason, CE_CLR_ETB_PROBLEM);
    EQ(l.fault_rev_limit, 1500);
    ce_limp_fatal_error(&l);
    EQ(l.fault_rev_limit, 0);
    EQ(l.allow_etb.reason, CE_CLR_ETB_PROBLEM);       /* the first reason stays */
    CHECK(FATAL_OF(&l));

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
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, &M, &C.etb, ce_etb_pedal_table, &T);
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
    C.etb.p = 2.0f;
    C.freq = 5000;
    ce_etbs_config_changed(&s, &env);
    CHECK(ce_dcm_disable_pin(&s.m[0]));               /* still disabled, not released */
    CHECK(!FATAL_OF(s.limp));                             /* the live frequency is ignored */
    CHECK(s.limp->fault_rev_limit != 0);
    /* but a too high frequency at the first start is fatal */
    fresh();
    C.freq = 5000;
    set_pos(CE_POS_TPS1, 0.0f, P_TRUE);
    set_pedal(0.0f, P_TRUE);
    env.pedal_primary_present = P_TRUE;
    ce_etbs_create(&s, &C, &SC);
    EQ(ce_etbs_init(&s, &env, P_TRUE), CE_ETB_ERR_FREQ);
    CHECK(FATAL_OF(s.limp));
    EQ(s.limp->fault_rev_limit, 0);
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
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, &M, &C.etb, ce_etb_pedal_table, &T);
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
    fresh();
    ce_etbs_create(&s, &C, &SC);
    set_pedal(0.0f, P_TRUE);
    env.pedal_primary_present = P_TRUE;
    set_pos(CE_POS_TPS1, 25.0f, P_TRUE);
    ce_etbs_init(&s, &env, P_TRUE);
    C.etb.p = 2.0f;
    ce_etbs_config_changed(&s, &env);
    CHECK(s.e[0].should_reset_pid);
    s.e[0].should_reset_pid = P_FALSE;
    /* the functions differ from the ones the controllers were initialized with: nothing is done */
    C.funcs[1] = CE_DC_NONE;
    C.etb.p = 3.0f;
    ce_etbs_config_changed(&s, &env);
    CHECK(!s.e[0].should_reset_pid);
    C.funcs[1] = CE_DC_THROTTLE2;
    /* pickEtbOrStepper */
    C.use_hbridges_for_stepper = P_TRUE;
    CHECK(!ce_etbs_pick_etb_or_stepper(&s));
    C.funcs[0] = CE_DC_NONE;
    C.funcs[1] = CE_DC_NONE;
    CHECK(ce_etbs_pick_etb_or_stepper(&s));
}

static void t_blink_no_pedal(void)
{
    ce_etbs s;
    fresh();
    ce_sreg_init(&REG);
    ce_etbs_create(&s, &C, &SC);
    s.e[0].etbErrorCode = (p_s8)CE_ETBST_TPS_ERROR;
    s.e[0].etbErrorCodeBlinker = 0;
    ce_etb_env_read(&env, &REG);
    CHECK(!env.pedal.present);                        /* a cable throttle: no pedal pair */
    ce_etbs_blink(&s, &env, P_FALSE, P_FALSE);
    EQ(s.e[0].etbErrorCodeBlinker, 0);
    /* with a pedal it blinks */
    ce_sensor_mock(&REG, CE_ST_AcceleratorPedal, 0.0f, 1);
    ce_etb_env_read(&env, &REG);
    CHECK(env.pedal.present);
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
    ce_etb_init(&E, &env, CE_DC_THROTTLE1, &M, &C.etb, ce_etb_pedal_table, &T);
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
    /* rusEFI: test_pid.cpp is in test_fpid.c, the float PID test */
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
    t_tle9201();
    t_dcm_pwm();
}
