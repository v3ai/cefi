/* test_sens.c - the sensor framework, converters and presets (ce_sens, ce_sensp).
 * Translated from rusEFI's unit tests at 4185dc5 (unit_tests/tests/sensor): lin_func,
 * resist_func, therm_func, table_func, func_chain, basic_sensor, func_sensor, redundant,
 * sensor_reader, mock_sensor, test_fuel_level_func, test_flex_sensor, test_frequency_sensor,
 * test_vehicle_speed_converter, test_turbocharger_speed_converter, test_baro_from_map,
 * test_sensor_checker, test_sensor_init, test_tps_smoothing; the expected numbers are
 * rusEFI's (and were confirmed by running rusEFI's own tests). Results go into the digest. */
#include <string.h>
#include "t.h"
#include "ce_fmath.h"
#include "ce_sensp.h"

/* EXPECT_EQ on floats: exact, no tolerance */
#define XEQ(got, want) t_check(!((got) < (want)) && !((got) > (want)), #got, __FILE__, __LINE__)

static int tnear(float got, float want, float tol)
{
    return ce_fabs(got - want) <= tol;
}

/* |got - want| <= tol, for floats */
#define NF(got, want, tol) t_check(tnear((got), (want), (tol)), #got, __FILE__, __LINE__)
/* EXPECT_FLOAT_EQ: within 4 ulp, approximated by a relative 1e-6 */
#define FEQ(got, want) t_check(tnear((got), (want), 1e-6f * ce_fabs(want) + 1e-30f), #got, __FILE__, __LINE__)

#define EPS2D 0.01f
#define EPS4D 0.0001f
#define EPS5D 0.00001f

static void mix_f(float f)
{
    p_u32 u = 0;

    if (sizeof(float) == 4 && sizeof(p_u32) == 4) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static float from_bits(p_u32 u)
{
    float f = 0.0f;

    if (sizeof(float) == 4 && sizeof(p_u32) == 4)
        memcpy(&f, &u, 4);
    return f;
}

#define T0 1000000u
#define MAX_TPS_PPS_DISCREPANCY 5.0f      /* rusEFI's constant, as in ce_sensp.c */

static ce_sreg R;
static ce_sensors S;
static ce_scfg C;

/* the "mock sensor" of rusEFI's tests: a stored sensor set by hand */
static void mock_set(ce_sens *s, float v)
{
    ce_sens_set_valid(s, v, R.now_us);
}

/* the test helpers: EXPECT_POINT_VALID / INVALID on a functional sensor */
static void post(ce_sens *s, float raw)
{
    ce_sens_post_raw(s, raw, S.reg.now_us);
}

#define POINT_VALID(s, raw, want) \
    do { \
        ce_sres r_; \
        post((s), (raw)); \
        r_ = ce_sensor_get(&S.reg, (s)->type); \
        t_check(r_.ok, #s " valid", __FILE__, __LINE__); \
        NF(r_.v, (want), EPS2D); \
        mix_f(r_.v); \
    } while (0)

#define POINT_INVALID(s, raw) \
    do { \
        post((s), (raw)); \
        t_check(!ce_sensor_get(&S.reg, (s)->type).ok, #s " invalid", __FILE__, __LINE__); \
    } while (0)

static void fresh(void)
{
    memset(&S, 0, sizeof S);
    ce_sensors_init(&S);
    ce_scfg_defaults(&C);
    ce_sensors_time(&S, T0);
}

static ce_sens *sens_of(int type)
{
    return (ce_sens *)ce_sensor_of_type(&S.reg, type);
}

/* ------------------------------------------------------------------ lin_func.cpp */
static void t_lin(void)
{
    ce_cv_lin f;
    ce_sres r;
    float in[3];
    float want[3];
    int i;

    in[0] = 2.5f; in[1] = 1.0f; in[2] = 4.0f;
    want[0] = 0.0f; want[1] = 100.0f; want[2] = -100.0f;
    /* maps (1, 4) -> (100, -100) */
    ce_cv_lin_init(&f, 1.0f);
    ce_cv_lin_cfg(&f, 1.0f, 100.0f, 4.0f, -100.0f, -110.0f, 110.0f);
    for (i = 0; i < 3; i++) {
        r = ce_conv_run(&f.base, in[i]);
        CHECK(r.ok);
        NF(r.v, want[i], EPS4D);
        mix_f(r.v);
    }
    r = ce_conv_run(&f.base, 0.5f);
    CHECK(!r.ok);
    EQ(r.code, CE_SC_LOW);          /* a falling line: the input is low, the output high */
    r = ce_conv_run(&f.base, 4.5f);
    CHECK(!r.ok);
    EQ(r.code, CE_SC_HIGH);
    /* a rising line: codes follow the output */
    ce_cv_lin_cfg(&f, 1.0f, 0.0f, 4.0f, 100.0f, 0.0f, 100.0f);
    EQ(ce_conv_run(&f.base, 0.5f).code, CE_SC_LOW);
    EQ(ce_conv_run(&f.base, 4.5f).code, CE_SC_HIGH);
    /* cefi: equal input points are a flat line, not a division by zero */
    ce_cv_lin_cfg(&f, 2.0f, 7.0f, 2.0f, 9.0f, 0.0f, 100.0f);
    FEQ(ce_conv_run(&f.base, 3.0f).v, 7.0f);
    /* divideInput: calibration points are divided */
    ce_cv_lin_init(&f, 200.0f);
    ce_cv_lin_cfg(&f, 200.0f, 0.0f, 800.0f, 100.0f, -10.0f, 110.0f);
    NF(ce_conv_run(&f.base, 2.5f).v, 50.0f, EPS4D);
}

/* ------------------------------------------------------------------ resist_func.cpp */
static void t_resist(void)
{
    ce_cv_res f;
    ce_sres r;

    ce_cv_res_init(&f);
    ce_cv_res_cfg(&f, 5.0f, 10000.0f, 0);
    CHECK(ce_conv_run(&f.base, 2.5f).ok);
    CHECK(ce_conv_run(&f.base, 0.051f).ok);
    CHECK(!ce_conv_run(&f.base, 0.049f).ok);
    CHECK(ce_conv_run(&f.base, 0.97f * 5.0f).ok);
    CHECK(!ce_conv_run(&f.base, 0.99f * 5.0f).ok);

    /* in range: 1 V -> 2500 ohm low side ... */
    r = ce_conv_run(&f.base, 1.0f); CHECK(r.ok); FEQ(r.v, 2500.0f); mix_f(r.v);
    r = ce_conv_run(&f.base, 2.0f); CHECK(r.ok); FEQ(r.v, 20000.0f / 3.0f); mix_f(r.v);
    r = ce_conv_run(&f.base, 3.0f); CHECK(r.ok); FEQ(r.v, 15000.0f);
    r = ce_conv_run(&f.base, 4.0f); CHECK(r.ok); FEQ(r.v, 40000.0f);

    /* last resistance cache */
    ce_cv_res_init(&f);
    ce_cv_res_cfg(&f, 5.0f, 10000.0f, 0);
    FEQ(f.last_res + 1.0f, 1.0f);
    CHECK(ce_conv_run(&f.base, 1.0f).ok);
    FEQ(f.last_res, 2500.0f);
    CHECK(!ce_conv_run(&f.base, 0.01f).ok);
    FEQ(f.last_res + 1.0f, 1.0f);
    CHECK(ce_conv_run(&f.base, 3.0f).ok);
    FEQ(f.last_res, 15000.0f);
    CHECK(!ce_conv_run(&f.base, 4.99f).ok);
    FEQ(f.last_res + 1.0f, 1.0f);

    /* pulldown mode */
    ce_cv_res_cfg(&f, 5.0f, 10000.0f, 1);
    r = ce_conv_run(&f.base, 4.0f); CHECK(r.ok); FEQ(r.v, 2500.0f);
    r = ce_conv_run(&f.base, 3.0f); CHECK(r.ok); FEQ(r.v, 20000.0f / 3.0f);
    r = ce_conv_run(&f.base, 2.0f); CHECK(r.ok); FEQ(r.v, 15000.0f);
    r = ce_conv_run(&f.base, 1.0f); CHECK(r.ok); FEQ(r.v, 40000.0f);
}

/* ------------------------------------------------------------------ therm_func.cpp */
static void therm_pts(ce_therm_cfg *c, float t1, float t2, float t3, float r1, float r2, float r3)
{
    c->temp_c[0] = t1; c->temp_c[1] = t2; c->temp_c[2] = t3;
    c->res_ohm[0] = r1; c->res_ohm[1] = r2; c->res_ohm[2] = r3;
    c->bias_ohm = 0.0f;
}

static void t_therm(void)
{
    ce_cv_therm tf;
    ce_therm_cfg tc;
    ce_sres t;

    ce_cv_therm_init(&tf);
    /* Thermistor1 */
    therm_pts(&tc, 32.0f, 75.0f, 120.0f, 9500.0f, 2100.0f, 1000.0f);
    EQ(ce_cv_therm_cfg(&tf, &tc), 0);
    t = ce_conv_run(&tf.base, 2100.0f);
    CHECK(t.ok);
    NF(75.0f, t.v, EPS2D);
    NF(-0.003f, tf.a, EPS4D);
    NF(0.001f, tf.b, EPS4D);
    NF(0.0f, tf.c, EPS5D);
    mix_f(t.v); mix_f(tf.a); mix_f(tf.b); mix_f(tf.c);

    /* ThermistorNeon: 2003 Neon sensor */
    therm_pts(&tc, 0.0f, 30.0f, 100.0f, 32500.0f, 7550.0f, 700.0f);
    EQ(ce_cv_therm_cfg(&tf, &tc), 0);
    t = ce_conv_run(&tf.base, 38000.0f);
    CHECK(t.ok);
    NF(-2.7983f, t.v, EPS4D);
    NF(0.0009f, tf.a, EPS4D);
    NF(0.0003f, tf.b, EPS4D);
    NF(0.0f, tf.c, EPS4D);
    mix_f(t.v); mix_f(tf.a); mix_f(tf.b); mix_f(tf.c);

    /* PtcAirCooledMotorcycle: data from the chipdip PTC datasheet */
    therm_pts(&tc, 0.0f, 100.0f, 200.0f, 486.0f, 975.0f, 1679.0f);
    EQ(ce_cv_therm_cfg(&tf, &tc), 0);
    /* calibrated points should be almost perfect */
    NF(ce_sres_or(ce_conv_run(&tf.base, 486.0f), 0.0f), 0.0f, 0.1f);
    NF(ce_sres_or(ce_conv_run(&tf.base, 975.0f), 0.0f), 100.0f, 0.1f);
    NF(ce_sres_or(ce_conv_run(&tf.base, 1679.0f), 0.0f), 200.0f, 0.1f);
    /* other points should be pretty good */
    NF(ce_sres_or(ce_conv_run(&tf.base, 414.0f), 0.0f), -20.0f, 2.0f);
    NF(ce_sres_or(ce_conv_run(&tf.base, 704.0f), 0.0f), 50.0f, 2.0f);
    NF(ce_sres_or(ce_conv_run(&tf.base, 1300.0f), 0.0f), 150.0f, 2.0f);
    NF(ce_sres_or(ce_conv_run(&tf.base, 1846.0f), 0.0f), 220.0f, 2.0f);
    mix_f(ce_sres_or(ce_conv_run(&tf.base, 704.0f), 0.0f));

    /* limits: non-positive resistance is low; the result is bounded -50 .. 250 */
    EQ(ce_conv_run(&tf.base, 0.0f).code, CE_SC_LOW);
    EQ(ce_conv_run(&tf.base, 1.0e9f).code, CE_SC_LOW);
    /* unusable points (cefi: rusEFI divides by zero) */
    therm_pts(&tc, 0.0f, 30.0f, 100.0f, 1000.0f, 1000.0f, 700.0f);
    EQ(ce_cv_therm_cfg(&tf, &tc), 3);
}

/* the Thermistor.Option tests: a configured aux sensor through the whole start-up */
static void t_therm_options(void)
{
    ce_cv_therm *th;

    /* Option1 */
    fresh();
    C.aux_temp1.ch = 12;                 /* arbitrary */
    ce_therm_set_at(&C.aux_temp1.c, -13.9f, 73300.0f, 23.7f, 10630.0f, 60.0f, 2280.0f);
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_AuxTemp1) != 0);
    th = &S.aux1.th.th;
    NF(ce_conv_run(&th->base, 2280.0f).v, 60.0f, EPS2D);
    NF(ce_conv_run(&th->base, 3413.0f).v, 49.83f, EPS2D);
    mix_f(ce_conv_run(&th->base, 3413.0f).v);
    EQ(S.config_errors, 0);

    /* Option2: fails rusEFI's 10% self test: a fatal error, no sensor */
    fresh();
    C.aux_temp1.ch = 12;
    ce_therm_set_at(&C.aux_temp1.c, -13.9f, 73300.0f, 23.5f, 53100.0f, 60.0f, 2280.0f);
    ce_sensors_start(&S, &C);
    CHECK(S.config_errors > 0);
    CHECK(sens_of(CE_ST_AuxTemp1) == 0);

    /* Option3 */
    fresh();
    C.aux_temp1.ch = 12;
    ce_therm_set_at(&C.aux_temp1.c, -13.9f, 73300.0f, 45.0f, 3810.0f, 90.0f, 952.0f);
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_AuxTemp1) != 0);
    th = &S.aux1.th.th;
    NF(ce_conv_run(&th->base, 2280.0f).v, 59.9064f, EPS2D);
    NF(ce_conv_run(&th->base, 3413.0f).v, 48.043f, EPS2D);
    NF(ce_conv_run(&th->base, 53100.0f).v, -9.17f, EPS2D);
    mix_f(ce_conv_run(&th->base, 53100.0f).v);
}

/* ------------------------------------------------------------------ table_func.cpp */
static void t_table(void)
{
    static const float in[2] = {0.0f, 10.0f};
    static const float out[2] = {30.0f, 40.0f};
    static const float in3[3] = {0.0f, 1.0f, 2.0f};
    static const float out3[3] = {70.0f, 60.0f, 50.0f};
    ce_cv_table f;

    ce_cv_table_init(&f, in, out, 2, 1.0f);
    FEQ(ce_sres_or(ce_conv_run(&f.base, -10.0f), 0.0f), 30.0f);
    FEQ(ce_sres_or(ce_conv_run(&f.base, 0.0f), 0.0f), 30.0f);
    FEQ(ce_sres_or(ce_conv_run(&f.base, 5.0f), 0.0f), 35.0f);
    FEQ(ce_sres_or(ce_conv_run(&f.base, 10.0f), 0.0f), 40.0f);
    FEQ(ce_sres_or(ce_conv_run(&f.base, 20.0f), 0.0f), 40.0f);
    /* scaled: output units are 1/100 */
    ce_cv_table_init(&f, in3, out3, 3, 0.01f);
    FEQ(ce_sres_or(ce_conv_run(&f.base, 0.5f), 0.0f), 0.65f);
    FEQ(ce_sres_or(ce_conv_run(&f.base, 1.5f), 0.0f), 0.55f);
    mix_f(ce_sres_or(ce_conv_run(&f.base, 1.5f), 0.0f));
}

/* ------------------------------------------------------------------ func_chain.cpp */
static ce_sres add_one(ce_conv *c, float x) { (void)c; return ce_sres_val(x + 1.0f); }
static ce_sres sub_one(ce_conv *c, float x) { (void)c; return ce_sres_val(x - 1.0f); }
static ce_sres doubler(ce_conv *c, float x) { (void)c; return ce_sres_val(x * 2.0f); }

static void t_chain(void)
{
    ce_conv a, d, s;
    ce_cv_chain fc;

    a.fn = add_one; a.now_us = 0;
    d.fn = doubler; d.now_us = 0;
    s.fn = sub_one; s.now_us = 0;

    ce_cv_chain_init(&fc);
    (void)ce_cv_chain_add(&fc, &a);                 /* TestSingle */
    FEQ(ce_conv_run(&fc.base, 5.0f).v, 6.0f);
    FEQ(ce_conv_run(&fc.base, 10.0f).v, 11.0f);
    (void)ce_cv_chain_add(&fc, &d);                 /* TestDouble: (x + 1) * 2 */
    FEQ(ce_conv_run(&fc.base, 5.0f).v, 12.0f);
    FEQ(ce_conv_run(&fc.base, 10.0f).v, 22.0f);
    (void)ce_cv_chain_add(&fc, &s);                 /* TestTriple: ((x + 1) * 2) - 1 */
    FEQ(ce_conv_run(&fc.base, 5.0f).v, 11.0f);
    FEQ(ce_conv_run(&fc.base, 10.0f).v, 21.0f);
    EQ(ce_cv_chain_add(&fc, &s), 0);
    EQ(ce_cv_chain_add(&fc, &s), -1);               /* full */
}

/* ------------------------------------------------------------------ basic_sensor.cpp */
static void t_basic(void)
{
    ce_sens dut, dut2, other;
    ce_sres r;

    ce_sreg_init(&R);
    ce_sens_init_stored(&dut, CE_ST_Tps1, 0);
    /* Registry: not found until registered */
    CHECK(ce_sensor_of_type(&R, CE_ST_Tps1) == 0);
    EQ(ce_sens_register(&R, &dut), 1);
    CHECK(ce_sensor_of_type(&R, CE_ST_Tps1) == &dut);
    ce_sreg_reset(&R);
    CHECK(ce_sensor_of_type(&R, CE_ST_Tps1) == 0);

    /* DoubleRegister: the second one is a fatal error and does not take the slot */
    EQ(ce_sens_register(&R, &dut), 1);
    ce_sens_init_stored(&dut2, CE_ST_Tps1, 0);
    EQ(ce_sens_register(&R, &dut2), 0);
    EQ(R.errors, 1);
    CHECK(ce_sensor_of_type(&R, CE_ST_Tps1) == &dut);
    /* DoubleRegisterSameSensor: fine */
    EQ(ce_sens_register(&R, &dut), 1);
    EQ(R.errors, 1);

    /* SensorNotInitialized */
    ce_sreg_reset(&R);
    CHECK(!ce_sensor_get(&R, CE_ST_Clt).ok);
    EQ(ce_sensor_get(&R, CE_ST_Clt).code, CE_SC_CONFIG);

    /* DoubleUnRegister (with a mock value, which stays) */
    ce_sens_register(&R, &dut);
    ce_sensor_mock(&R, CE_ST_Tps1, 25.0f, 0);
    CHECK(ce_sensor_get(&R, CE_ST_Tps1).ok);
    ce_sens_unregister(&R, &dut);
    CHECK(ce_sensor_get(&R, CE_ST_Tps1).ok);
    ce_sens_unregister(&R, &dut);
    CHECK(ce_sensor_get(&R, CE_ST_Tps1).ok);

    /* UnregisterOnlyRemovesOwnSensor: issue 9822 */
    ce_sreg_reset(&R);
    ce_sens_init_stored(&other, CE_ST_AcceleratorPedalUnfiltered, 0);
    ce_sens_init_stored(&dut2, CE_ST_AcceleratorPedalUnfiltered, 0);
    EQ(ce_sens_register(&R, &other), 1);
    ce_sens_unregister(&R, &dut2);                  /* never registered */
    CHECK(ce_sensor_of_type(&R, CE_ST_AcceleratorPedalUnfiltered) == &other);
    ce_sens_unregister(&R, &other);
    CHECK(ce_sensor_of_type(&R, CE_ST_AcceleratorPedalUnfiltered) == 0);

    /* SensorInitialized */
    ce_sens_init_stored(&dut, CE_ST_Clt, 0);
    EQ(ce_sens_register(&R, &dut), 1);
    CHECK(!ce_sensor_get(&R, CE_ST_Clt).ok);
    mock_set(&dut, 75.0f);
    r = ce_sensor_get(&R, CE_ST_Clt);
    CHECK(r.ok);
    FEQ(r.v, 75.0f);

    /* HasSensor, HasSensorMock */
    ce_sreg_reset(&R);
    CHECK(!ce_sensor_has(&R, CE_ST_Clt));
    ce_sens_register(&R, &dut);
    CHECK(ce_sensor_has(&R, CE_ST_Clt));
    dut.has = 0;                                    /* setHasSensor(false) */
    CHECK(!ce_sensor_has(&R, CE_ST_Clt));
    EQ(ce_sensor_get(&R, CE_ST_Clt).code, CE_SC_CONFIG);
    ce_sreg_reset(&R);
    CHECK(!ce_sensor_has(&R, CE_ST_Clt));
    ce_sensor_mock(&R, CE_ST_Clt, 25.0f, 0);
    CHECK(ce_sensor_has(&R, CE_ST_Clt));

    /* FindByName */
    EQ(ce_sens_find_type("Clt"), CE_ST_Clt);
    EQ(ce_sens_find_type("cLT"), CE_ST_Clt);
    EQ(ce_sens_find_type("Tps2Unfiltered"), CE_ST_Tps2Unfiltered);
    EQ(ce_sens_find_type("nonsense"), CE_ST_Invalid);
    CHECK(strcmp(ce_sens_type_name(CE_ST_AuxLinear3), "AuxLinear3") == 0);
    CHECK(strcmp(ce_sens_type_name(CE_ST_Rpm), "Rpm") == 0);
    EQ(ce_sens_find_type(ce_sens_type_name(CE_ST_COUNT - 1)), CE_ST_COUNT - 1);
    EQ(CE_ST_Tps1, 13);                             /* rusEFI numbering: Clt is 1, Tps1 13 */
    EQ(CE_ST_Clt, 1);
}

/* ------------------------------------------------------------------ func_sensor.cpp */
static ce_sres doubler_pos(ce_conv *c, float in)
{
    (void)c;
    if (in <= 0.0f)
        return ce_sres_bad(CE_SC_UNKNOWN);
    return ce_sres_val(in * 2.0f);
}

static void t_func(void)
{
    ce_sens dut;
    ce_conv fn;
    ce_sres s;

    fn.fn = doubler_pos;
    fn.now_us = 0;
    ce_sreg_init(&R);
    ce_sreg_time(&R, T0);
    ce_sens_init_func(&dut, CE_ST_Clt, 50000u, &fn);
    EQ(ce_sens_register(&R, &dut), 1);
    CHECK(!ce_sensor_get(&R, CE_ST_Clt).ok);        /* not set yet */
    ce_sens_post_raw(&dut, 25.0f, R.now_us);
    s = ce_sensor_get(&R, CE_ST_Clt);
    CHECK(s.ok);
    FEQ(s.v, 50.0f);
    FEQ(ce_sensor_raw(&R, CE_ST_Clt), 25.0f);

    /* TestInvalid */
    ce_sreg_reset(&R);
    ce_sens_init_func(&dut, CE_ST_Clt, 50000u, &fn);
    ce_sens_register(&R, &dut);
    ce_sens_post_raw(&dut, -25.0f, 0);
    CHECK(!ce_sensor_get(&R, CE_ST_Clt).ok);
    FEQ(ce_sensor_raw(&R, CE_ST_Clt), -25.0f);      /* the raw value works with an invalid sensor */

    /* a functional sensor without a function is a configuration error */
    ce_sens_init_func(&dut, CE_ST_Clt, 50000u, 0);
    ce_sens_post_raw(&dut, 1.0f, 0);
    EQ(dut.result.code, CE_SC_CONFIG);

    /* timeout and the 32-bit clock wrap: a stale value does not come back */
    ce_sreg_reset(&R);
    ce_sens_init_func(&dut, CE_ST_Clt, 50000u, &fn);
    ce_sens_register(&R, &dut);
    ce_sreg_time(&R, 4000000000u);
    ce_sens_post_raw(&dut, 25.0f, R.now_us);
    CHECK(ce_sensor_get(&R, CE_ST_Clt).ok);
    ce_sreg_time(&R, 4000000000u + 49999u);
    CHECK(ce_sensor_get(&R, CE_ST_Clt).ok);
    ce_sreg_time(&R, 4000000000u + 50001u);
    EQ(ce_sensor_get(&R, CE_ST_Clt).code, CE_SC_TIMEOUT);
    ce_sreg_time(&R, 4000000000u + 50001u + 2000000000u);   /* wrapped past the old stamp */
    EQ(ce_sensor_get(&R, CE_ST_Clt).code, CE_SC_TIMEOUT);
    ce_sreg_inhibit_timeouts(&R, 1);                /* Sensor::inhibitTimeouts */
    ce_sens_set_valid(&dut, 7.0f, 0);
    CHECK(ce_sensor_get(&R, CE_ST_Clt).ok);
    ce_sreg_inhibit_timeouts(&R, 0);

    /* a post stamped ahead of the registry clock (an interrupt with a fresh timestamp) is
       fresh, not 2^32 us old */
    ce_sreg_reset(&R);
    ce_sens_init_func(&dut, CE_ST_Clt, 50000u, &fn);
    ce_sens_register(&R, &dut);
    ce_sreg_time(&R, 1000000u);
    ce_sens_post_raw(&dut, 25.0f, 1000000u + 1000u);
    CHECK(ce_sensor_get(&R, CE_ST_Clt).ok);
    ce_sens_post_raw(&dut, 26.0f, 1000000u + 10u);
    CHECK(ce_sensor_get(&R, CE_ST_Clt).ok);
    /* the latch does not touch a sensor that was posted after the clock sample */
    ce_sens_post_raw(&dut, 27.0f, 1000000u + 5u);
    ce_sreg_time(&R, 1000000u);
    CHECK(ce_sensor_get(&R, CE_ST_Clt).ok);
    ce_sreg_time(&R, 1000000u + 20u);
    CHECK(ce_sensor_get(&R, CE_ST_Clt).ok);
    /* ... but a real timeout still latches, and a later post revives it */
    ce_sreg_time(&R, 1000000u + 60000u);
    EQ(ce_sensor_get(&R, CE_ST_Clt).code, CE_SC_TIMEOUT);
    ce_sens_post_raw(&dut, 28.0f, 1000000u + 60001u);
    CHECK(ce_sensor_get(&R, CE_ST_Clt).ok);
}

/* ------------------------------------------------------------------ redundant.cpp */
static ce_sens m1, m2, rdut;

static void red_setup(int ford, float max_diff, float arg)
{
    ce_sreg_init(&R);
    ce_sens_init_stored(&m1, CE_ST_Tps1Primary, 0);
    ce_sens_init_stored(&m2, CE_ST_Tps1Secondary, 0);
    if (ford) {
        ce_sens_init_ford(&rdut, CE_ST_Tps1, CE_ST_Tps1Primary, CE_ST_Tps1Secondary);
        ce_sens_ford_cfg(&rdut, max_diff, arg);
    } else {
        ce_sens_init_redundant(&rdut, CE_ST_Tps1, CE_ST_Tps1Primary, CE_ST_Tps1Secondary);
        ce_sens_redundant_cfg(&rdut, max_diff, arg > 0.5f);
    }
    EQ(ce_sens_register(&R, &rdut), 1);
    EQ(ce_sens_register(&R, &m1), 1);
    EQ(ce_sens_register(&R, &m2), 1);
}

#define RGET() ce_sensor_get(&R, CE_ST_Tps1)

static void t_redundant(void)
{
    ce_sres r;

    /* SensorRedundant */
    red_setup(0, 5.0f, 0.0f);
    CHECK(ce_sensor_redundant(&R, CE_ST_Tps1));
    CHECK(!RGET().ok);
    mock_set(&m1, 24.0f);                           /* only one set: still invalid */
    CHECK(!RGET().ok);
    EQ(RGET().code, CE_SC_INCONSISTENT);
    mock_set(&m2, 26.0f);
    r = RGET(); CHECK(r.ok); FEQ(r.v, 25.0f);
    mock_set(&m1, 10.0f); mock_set(&m2, 10.0f);
    r = RGET(); CHECK(r.ok); FEQ(r.v, 10.0f);
    mock_set(&m1, 7.501f); mock_set(&m2, 12.499f);  /* DifferenceNearLimit */
    r = RGET(); CHECK(r.ok); FEQ(r.v, 10.0f);
    mix_f(r.v);
    mock_set(&m1, 7.499f); mock_set(&m2, 12.501f);  /* DifferenceOverLimit */
    CHECK(!RGET().ok);
    mock_set(&m1, 12.501f); mock_set(&m2, 7.499f);  /* swapped */
    CHECK(!RGET().ok);

    /* SensorRedundantIgnoreSecond */
    red_setup(0, 5.0f, 1.0f);
    CHECK(!ce_sensor_redundant(&R, CE_ST_Tps1));
    CHECK(!RGET().ok);
    mock_set(&m1, 44.0f);
    r = RGET(); CHECK(r.ok); FEQ(r.v, 44.0f);
    red_setup(0, 5.0f, 1.0f);
    mock_set(&m2, 66.0f);                           /* OnlySecond: the second is ignored */
    CHECK(!RGET().ok);
    mock_set(&m1, 74.0f); mock_set(&m2, 76.0f);
    r = RGET(); CHECK(r.ok); FEQ(r.v, 74.0f);

    /* SensorFordRedundantTps: secondary maximum 50 */
    red_setup(1, 5.0f, 50.0f);
    CHECK(!RGET().ok);
    mock_set(&m1, 24.0f);
    CHECK(!RGET().ok);
    mock_set(&m1, 12.0f); mock_set(&m2, 28.0f);     /* SetTwoSensors */
    r = RGET(); CHECK(r.ok); FEQ(r.v, 13.0f);
    CHECK(ce_sensor_redundant(&R, CE_ST_Tps1));
    mock_set(&m1, 10.0f); mock_set(&m2, 20.0f);     /* DifferenceNone */
    r = RGET(); CHECK(r.ok); FEQ(r.v, 10.0f);
    mock_set(&m1, 7.501f); mock_set(&m2, 2.0f * 12.499f);
    r = RGET(); CHECK(r.ok); FEQ(r.v, 10.0f);
    mock_set(&m1, 7.499f); mock_set(&m2, 2.0f * 12.501f);
    CHECK(!RGET().ok);
    mock_set(&m1, 12.501f); mock_set(&m2, 2.0f * 7.499f);
    CHECK(!RGET().ok);
    mock_set(&m1, 75.0f); mock_set(&m2, 100.0f);    /* HighRange */
    r = RGET(); CHECK(r.ok); FEQ(r.v, 75.0f);
    mix_f(r.v);
}

/* ------------------------------------------------------------------ sensor_reader.cpp, mock_sensor.cpp */
static void t_reader_mock(void)
{
    ce_sens dut;
    ce_sres r;

    /* SensorBasicReader.FallbackValue: getOrDefault == getOr with the reader's fallback */
    ce_sreg_init(&R);
    ce_sens_init_stored(&dut, CE_ST_Tps1, 0);
    CHECK(!ce_sensor_get(&R, CE_ST_Tps1).ok);
    EQ(ce_sens_register(&R, &dut), 1);
    CHECK(!ce_sensor_get(&R, CE_ST_Tps1).ok);
    FEQ(ce_sensor_or(&R, CE_ST_Tps1, 123.0f), 123.0f);
    mock_set(&dut, 63.0f);
    FEQ(ce_sensor_or(&R, CE_ST_Tps1, 123.0f), 63.0f);
    r = ce_sensor_get(&R, CE_ST_Tps1); CHECK(r.ok); FEQ(r.v, 63.0f);

    /* getOrDefault: low / high by the error code */
    ce_sens_invalidate(&dut, CE_SC_HIGH);
    FEQ(ce_sensor_or_default(&R, CE_ST_Tps1, -1.0f, 0.0f, 9.0f), 9.0f);
    ce_sens_invalidate(&dut, CE_SC_LOW);
    FEQ(ce_sensor_or_default(&R, CE_ST_Tps1, -1.0f, 0.0f, 9.0f), -1.0f);
    ce_sens_invalidate(&dut, CE_SC_TIMEOUT);
    FEQ(ce_sensor_or_default(&R, CE_ST_Tps1, -1.0f, 0.5f, 9.0f), 0.5f);
    FEQ(ce_sensor_or_zero(&R, CE_ST_Tps1), 0.0f);

    /* SensorMocking: MockSensor, ResetOne, ResetAll, ResetWithResetRegistry */
    ce_sreg_init(&R);
    ce_sens_init_stored(&dut, CE_ST_Clt, 0);
    ce_sens_register(&R, &dut);
    mock_set(&dut, 25.0f);
    FEQ(ce_sensor_get(&R, CE_ST_Clt).v, 25.0f);
    ce_sensor_mock(&R, CE_ST_Clt, 37.0f, 0);
    FEQ(ce_sensor_get(&R, CE_ST_Clt).v, 37.0f);
    ce_sensor_mock_reset(&R, CE_ST_Clt);
    FEQ(ce_sensor_get(&R, CE_ST_Clt).v, 25.0f);
    ce_sensor_mock(&R, CE_ST_Clt, 33.0f, 0);
    ce_sensor_mock_reset_all(&R);
    FEQ(ce_sensor_get(&R, CE_ST_Clt).v, 25.0f);
    ce_sensor_mock(&R, CE_ST_Clt, 33.0f, 0);
    ce_sreg_reset(&R);
    CHECK(!ce_sensor_get(&R, CE_ST_Clt).ok);
    /* an invalid mock, and a mocked redundancy flag */
    ce_sensor_mock_invalid(&R, CE_ST_Clt);
    CHECK(ce_sensor_has(&R, CE_ST_Clt));
    CHECK(!ce_sensor_get(&R, CE_ST_Clt).ok);
    ce_sensor_mock(&R, CE_ST_Clt, 1.0f, 1);
    CHECK(ce_sensor_redundant(&R, CE_ST_Clt));

    /* fallback and proxy semantics */
    {
        ce_sens a, b, fb, px;

        ce_sreg_init(&R);
        ce_sens_init_stored(&a, CE_ST_MapFast, 0);
        ce_sens_init_stored(&b, CE_ST_MapSlow, 0);
        ce_sens_init_fallback(&fb, CE_ST_Map, CE_ST_MapFast, CE_ST_MapSlow);
        ce_sens_init_proxy(&px, CE_ST_DriverThrottleIntent, CE_ST_Map, 0, 0);
        ce_sens_register(&R, &a); ce_sens_register(&R, &b);
        ce_sens_register(&R, &fb); ce_sens_register(&R, &px);
        mock_set(&b, 75.0f);
        FEQ(ce_sensor_get(&R, CE_ST_Map).v, 75.0f);
        mock_set(&a, 25.0f);
        FEQ(ce_sensor_get(&R, CE_ST_Map).v, 25.0f);
        FEQ(ce_sensor_get(&R, CE_ST_DriverThrottleIntent).v, 25.0f);
        /* a proxy cycle must not hang: depth limited */
        ce_sens_init_proxy(&px, CE_ST_Map, CE_ST_Map, 0, 0);
        ce_sreg_reset(&R);
        ce_sens_register(&R, &px);
        CHECK(!ce_sensor_get(&R, CE_ST_Map).ok);
    }
}

/* ------------------------------------------------------------------ test_fuel_level_func.cpp */
static void t_fuel_level(void)
{
    ce_fuel_level_cfg cfg;
    ce_cv_fuel f;
    ce_sres r;
    int i;
    p_u32 now = 5000000u;
    float next_bin = 0.0f;
    const p_u32 period_us = (p_u32)(0.932f * 1000000.0f);
    const float in0 = 51.932f;
    const float f0 = in0;
    const float in1 = 1.932f;
    const float f1 = f0 + (in1 - f0) * 0.17f;
    const float f2 = f1 + (in1 - f1) * 0.17f;
    int step;
    float inputs[3];
    float expected[3];

    cfg.alpha = 0.17f;
    cfg.update_period_s = 0.932f;
    cfg.low_v = 0.01f;
    cfg.high_v = 100.0f;
    for (i = 0; i < 5; i++) {
        next_bin += 0.1f;
        cfg.bins[i] = next_bin;
    }
    cfg.bins[5] = f2;
    cfg.bins[6] = f1;
    cfg.bins[7] = f0;
    for (i = 0; i < 8; i++)
        cfg.vals[i] = 12.0f;
    cfg.vals[5] = 67.0f;
    cfg.vals[6] = 78.0f;
    cfg.vals[7] = 89.0f;
    ce_cv_fuel_init(&f, &cfg);

    inputs[0] = in0; inputs[1] = in1; inputs[2] = in1;
    expected[0] = 89.0f; expected[1] = 78.0f; expected[2] = 67.0f;
    /* checkConversion */
    for (step = 0; step < 3; step++) {
        f.base.now_us = now;
        r = ce_conv_run(&f.base, inputs[step]);
        CHECK(r.ok);
        XEQ(r.v, expected[step]);
        mix_f(r.v);
        /* checkThatNewValueIsIgnoredDuringUpdatePeriod */
        now += 1u;
        f.base.now_us = now;
        r = ce_conv_run(&f.base, 99.9f);
        CHECK(r.ok); XEQ(r.v, expected[step]);
        now += period_us - 1u;
        f.base.now_us = now;
        r = ce_conv_run(&f.base, 11.1f);
        CHECK(r.ok); XEQ(r.v, expected[step]);
        now += 1u;
    }

    /* checkThresholds */
    ce_cv_fuel_init(&f, &cfg);
    r = ce_conv_run(&f.base, 0.01f); CHECK(r.ok); XEQ(r.v, 12.0f);
    r = ce_conv_run(&f.base, 0.01f - EPS5D); CHECK(!r.ok); EQ(r.code, CE_SC_LOW);
    r = ce_conv_run(&f.base, in0); CHECK(r.ok); XEQ(r.v, 89.0f);
    r = ce_conv_run(&f.base, 100.0f + EPS5D); CHECK(!r.ok); EQ(r.code, CE_SC_HIGH);
    r = ce_conv_run(&f.base, 100.0f); CHECK(r.ok); XEQ(r.v, 89.0f);
    r = ce_conv_run(&f.base, from_bits(0x7FC00000UL)); CHECK(!r.ok);     /* NaN */
}

/* ------------------------------------------------------------------ test_flex_sensor.cpp, test_frequency_sensor.cpp */
static void t_flex_freq(void)
{
    ce_flexsens fx;
    ce_freqsens fq;
    ce_cv_ident id;
    ce_sres r;
    int i;
    p_u32 now;

    /* lowPinStart / highPinStart: no warnings */
    ce_sreg_init(&R);
    ce_flexsens_init(&fx, 1000000u);
    ce_flexsens_register(&fx, &R, 1);
    ce_flexsens_callback(&fx, 500000u, 1);
    EQ(fx.warn_low + fx.warn_high, 0);
    ce_sreg_init(&R);
    ce_flexsens_init(&fx, 1000000u);
    ce_flexsens_register(&fx, &R, 1);
    ce_flexsens_callback(&fx, 500000u, 0);
    EQ(fx.warn_low + fx.warn_high, 0);

    /* converter: 100 Hz = 50% ethanol, 2576 us = 25 C */
    ce_sreg_init(&R);
    ce_flexsens_init(&fx, 1000000u);
    ce_flexsens_register(&fx, &R, 1);
    now = 100000u;
    for (i = 0; i < 1000; i++) {
        ce_flexsens_callback(&fx, now, 1);
        now += 2576u;
        ce_flexsens_callback(&fx, now, 0);
        now += 10000u - 2576u;
        ce_sreg_time(&R, now);
    }
    NF(ce_sensor_or_zero(&R, CE_ST_FuelEthanolPercent), 50.0f, 0.1f);
    NF(ce_sensor_or_zero(&R, CE_ST_FuelTemperature), 25.0f, 0.1f);
    mix_f(ce_sensor_or_zero(&R, CE_ST_FuelEthanolPercent));
    mix_f(ce_sensor_or_zero(&R, CE_ST_FuelTemperature));
    /* pulse limits: too short / too long are Low / High */
    now += 1000u;
    ce_flexsens_callback(&fx, now, 1);
    ce_flexsens_callback(&fx, now + 500u, 0);
    EQ(fx.fuel_temp.result.code, CE_SC_LOW);
    ce_flexsens_callback(&fx, now + 20000u, 1);
    ce_flexsens_callback(&fx, now + 26000u, 0);
    EQ(fx.fuel_temp.result.code, CE_SC_HIGH);
    EQ(fx.warn_low, 1);
    EQ(fx.warn_high, 1);
    /* the frequency converter's limits */
    r = ce_conv_run(&fx.conv.base, 40.0f); EQ(r.code, CE_SC_LOW);
    r = ce_conv_run(&fx.conv.base, 160.0f); EQ(r.code, CE_SC_HIGH);

    /* FrequencySensorTest.testValidWithPwm: a 10 Hz signal through the identity converter */
    ce_sreg_init(&R);
    ce_cv_ident_init(&id);
    ce_freqsens_init(&fq, CE_ST_FuelEthanolPercent, 50000u);
    EQ(ce_freqsens_start(&fq, &R, &id.base, 0.1f), 0);
    CHECK(!ce_sensor_get(&R, CE_ST_FuelEthanolPercent).ok);
    now = 2000000u;
    for (i = 0; i < 1000; i++) {
        now += 100000u;
        ce_sreg_time(&R, now);
        ce_freqsens_edge(&fq, now);
    }
    r = ce_sensor_get(&R, CE_ST_FuelEthanolPercent);
    CHECK(r.ok);
    NF(r.v, 10.0f, 1e-3f);
    mix_f(r.v);
    /* the 50 ms timeout */
    ce_sreg_time(&R, now + 60000u);
    EQ(ce_sensor_get(&R, CE_ST_FuelEthanolPercent).code, CE_SC_TIMEOUT);

    /* testZeroFilterParameter: clamped, so the edges still give a frequency */
    ce_sreg_init(&R);
    ce_freqsens_init(&fq, CE_ST_FuelEthanolPercent, 50000u);
    EQ(ce_freqsens_start(&fq, &R, &id.base, 0.0f), 0);
    now = 2000000u;
    for (i = 0; i < 10000; i++) {
        now += 100000u;
        ce_sreg_time(&R, now);
        ce_freqsens_edge(&fq, now);
    }
    r = ce_sensor_get(&R, CE_ST_FuelEthanolPercent);
    CHECK(r.ok);
    NF(r.v, 10.0f, 0.01f);
    mix_f(r.v);
}

/* ------------------------------------------------------------------ speed converters */
static float vss_for(float rev_per_km, float axle, float teeth, float hz)
{
    ce_cv_vss c;

    ce_cv_vss_init(&c);
    c.rev_per_km = rev_per_km;
    c.gear_ratio = axle;
    c.tooth_count = teeth;
    return ce_sres_or(ce_conv_run(&c.base, hz), -1.0f);
}

static void turbo_case(float speed, float coef)
{
    ce_cv_turbo c;
    ce_sres r;

    ce_cv_turbo_init(&c);
    c.multiplier = coef;
    r = ce_conv_run(&c.base, (speed / coef) / 60.0f);
    CHECK(r.ok);
    NF(speed, r.v, 0.01f);
}

static void t_speed(void)
{
    ce_cv_turbo tc;
    ce_cv_shaft sh;
    ce_sres r;

    /* VehicleSpeed.FakeCases (EXPECT_NEAR_M3: 1e-3) */
    NF(vss_for(500.0f, 5.0f, 10.0f, 0.0f), 0.0f, 1e-3f);
    NF(vss_for(500.0f, 5.0f, 10.0f, 1000.0f), 144.0f, 1e-3f);
    NF(vss_for(1000.0f, 5.0f, 10.0f, 1000.0f), 72.0f, 1e-3f);
    NF(vss_for(500.0f, 10.0f, 10.0f, 1000.0f), 72.0f, 1e-3f);
    NF(vss_for(500.0f, 5.0f, 20.0f, 1000.0f), 72.0f, 1e-3f);
    /* RealCases */
    NF(vss_for(521.0f, 3.73f, 17.0f, 1000.0f), 108.970f, 1e-3f);
    NF(vss_for(544.0f, 4.3f, 21.0f, 1000.0f), 73.285f, 1e-3f);
    NF(vss_for(391.0f, 1.0f, 48.0f, 1000.0f), 191.816f, 1e-3f);
    mix_f(vss_for(521.0f, 3.73f, 17.0f, 1000.0f));
    mix_f(vss_for(544.0f, 4.3f, 21.0f, 1000.0f));
    mix_f(vss_for(391.0f, 1.0f, 48.0f, 1000.0f));
    /* zero teeth: 0, not a division by zero */
    NF(vss_for(500.0f, 5.0f, 0.0f, 1000.0f), 0.0f, 1e-3f);

    /* TurbochargerSpeedConverterTest */
    turbo_case(0.0f, 0.5f);
    turbo_case(0.5f, 0.5f);
    turbo_case(10.0f, 0.5f);
    turbo_case(0.0f, 10.0f);
    turbo_case(0.5f, 10.0f);
    turbo_case(10.0f, 10.0f);
    ce_cv_turbo_init(&tc);
    tc.multiplier = 0.0f;                           /* zeroCoefReturnsZeroSpeedOnAnyInput */
    r = ce_conv_run(&tc.base, 0.5f); CHECK(r.ok); NF(r.v, 0.0f, 1e-6f);
    r = ce_conv_run(&tc.base, 10.0f); CHECK(r.ok); NF(r.v, 0.0f, 1e-6f);

    /* input / output shaft speed */
    ce_cv_inshaft_init(&sh);
    sh.teeth = 4.0f;
    NF(ce_conv_run(&sh.base, 100.0f).v, 1500.0f, 1e-3f);
    sh.teeth = 0.0f;
    EQ(ce_conv_run(&sh.base, 100.0f).code, CE_SC_CONFIG);
    ce_cv_outshaft_init(&sh);
    sh.teeth = 4.0f;
    NF(ce_conv_run(&sh.base, 100.0f).v, 1500.0f, 1e-3f);
    EQ(ce_conv_run(&sh.base, -1.0f).code, CE_SC_CONFIG);
    EQ(ce_conv_run(&sh.base, from_bits(0x7F800000UL)).code, CE_SC_CONFIG);
}

/* ------------------------------------------------------------------ filters */
static void t_filters(void)
{
    ce_biquad q;
    ce_smartavg f;
    float y = 0.0f;
    int i;

    /* a low-pass has unity DC gain and settles */
    ce_biquad_init(&q);
    EQ(ce_biquad_lowpass(&q, 500.0f, 10.0f), 0);
    for (i = 0; i < 2000; i++)
        y = ce_biquad_filter(&q, 3.0f);
    NF(y, 3.0f, 1e-4f);
    mix_f(y);
    /* unusable ratios are refused and leave the filter alone */
    EQ(ce_biquad_lowpass(&q, 1.0f, 1.0f), -1);
    EQ(ce_biquad_lowpass(&q, 5000.0f, 1.0f), -1);

    /* TpsSmoothing.InitialZeroIsARealSample */
    ce_smartavg_reset(&f);
    FEQ(ce_smartavg_update(&f, 0.0f, 0.5f, 0.0f, 0.0f, 0u) + 1.0f, 1.0f);
    FEQ(ce_smartavg_update(&f, 20.0f, 0.5f, 0.0f, 0.0f, 0u), 10.0f);
    /* a transient jumps straight to the new value */
    ce_smartavg_reset(&f);
    (void)ce_smartavg_update(&f, 10.0f, 0.5f, 5.0f, 50.0f, 1000u);
    FEQ(ce_smartavg_update(&f, 40.0f, 0.5f, 5.0f, 50.0f, 11000u), 40.0f);     /* 10 ms apart */
    FEQ(ce_smartavg_update(&f, 20.0f, 0.5f, 5.0f, 50.0f, 211000u), 30.0f);    /* 200 ms apart */
    /* a nonsense alpha passes the value through */
    ce_smartavg_reset(&f);
    (void)ce_smartavg_update(&f, 10.0f, 0.0f, 0.0f, 0.0f, 0u);
    FEQ(ce_smartavg_update(&f, 20.0f, 0.0f, 0.0f, 0.0f, 0u), 20.0f);
}

/* ------------------------------------------------------------------ MAP presets */
static void t_map_presets(void)
{
    /* every type, at both calibration points, through the real converter: v1/kpa1/v2/kpa2
       typed again here from rusEFI's init_map.cpp */
    static const float tab[CE_MT_COUNT][4] = {
        {0.0f, 0.0f, 0.0f, 0.0f},                        /* custom: checked below */
        {0.0f, -6.64f, 5.0f, 182.78f},                   /* MT_DENSO183 */
        {0.204f, 20.0f, 4.896f, 250.0f},                 /* MT_MPX4250 */
        {0.5f, 91.422f, 3.0f, 0.0f},                     /* MT_HONDA3BAR */
        {0.4f, 15.34f, 4.5f, 100.0f},                    /* MT_DODGE_NEON_2003 */
        {0.0f, 0.0f, 5.0f, 200.0f},                      /* MT_SUBY_DENSO */
        {0.631f, 40.0f, 4.914f, 304.0f},                 /* MT_GM_3_BAR */
        {0.306f, 20.0f, 4.897f, 105.0f},                 /* MT_MPX4100 */
        {1.7f, 33.32f, 3.7f, 100.0f},                    /* MT_TOYOTA_89420_02010 */
        {0.204f, 20.0f, 4.896f, 250.0f},                 /* MT_MPX4250A */
        {0.4f, 20.0f, 4.65f, 250.0f},                    /* MT_BOSCH_2_5 */
        {0.0f, 2.5f, 5.0f, 117.0f},                      /* MT_MAZDA_1_BAR */
        {0.0f, 8.8f, 5.0f, 208.0f},                      /* MT_GM_2_BAR */
        {0.0f, 10.0f, 5.0f, 105.0f},                     /* MT_GM_1_BAR */
        {0.2f, 20.0f, 4.8f, 400.0f},                     /* MT_MPXH6400 */
        {1.0f, 60.0f, 4.5f, 270.0f},                     /* MT_MPXH6300 */
        {0.39f, 11.0f, 4.65f, 310.0f}                    /* MT_BOSCH_3_BAR */
    };
    int t;
    ce_map_cfg m;
    float v[2], kpa[2];

    for (t = 1; t < CE_MT_COUNT; t++) {
        fresh();
        C.map.type = (p_u8)t;
        C.map.ch = 4;
        C.map_err_low = -100.0f;                       /* wide: Honda's 3 V point is 0 kPa */
        C.map_err_high = 1000.0f;
        ce_sensors_start(&S, &C);
        EQ(S.config_errors, 0);
        POINT_VALID(&S.map_slow, tab[t][0], tab[t][1]);
        POINT_VALID(&S.map_slow, tab[t][2], tab[t][3]);
        /* the combined sensor follows the slow one while fast is not available */
        NF(ce_sensor_or_zero(&S.reg, CE_ST_Map), tab[t][3], EPS2D);
    }
    /* custom: both calibration points from the config, the voltage range is shared */
    m.type = CE_MT_CUSTOM; m.ch = 1; m.low_kpa = 10.0f; m.high_kpa = 200.0f;
    EQ(ce_map_preset(&m, 0.5f, 4.5f, v, kpa), 0);
    FEQ(v[0], 0.5f); FEQ(kpa[0], 10.0f); FEQ(v[1], 4.5f); FEQ(kpa[1], 200.0f);
    /* an unknown type is an error and all zero */
    m.type = 77;
    EQ(ce_map_preset(&m, 0.0f, 5.0f, v, kpa), -1);
    FEQ(kpa[1] + 1.0f, 1.0f);
    /* the MPX4250A endpoints and mid point, TestMapMpx4250Calibration (issue 3329) */
    fresh();
    C.map.type = CE_MT_MPX4250A; C.map.ch = 4; C.map_err_low = 5.0f; C.map_err_high = 300.0f;
    ce_sensors_start(&S, &C);
    ce_sensors_map_fast_invalidate(&S, 0);
    POINT_VALID(&S.map_slow, 0.204f, 20.0f);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_Map), 20.0f, EPS2D);
    ce_sensors_map_fast(&S, 0, 0.204f, S.reg.now_us);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_MapFast), 20.0f, EPS2D);
    POINT_VALID(&S.map_slow, 2.55f, 135.0f);
    ce_sensors_map_fast(&S, 0, 2.55f, S.reg.now_us);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_Map), 135.0f, EPS2D);
    POINT_VALID(&S.map_slow, 4.896f, 250.0f);
    ce_sensors_map_fast(&S, 0, 4.896f, S.reg.now_us);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_MapFast), 250.0f, EPS2D);
    mix_f(ce_sensor_or_zero(&S.reg, CE_ST_MapFast));
    /* the 200 ms fast timeout falls back to slow */
    post(&S.map_slow, 2.55f);
    ce_sensors_time(&S, S.reg.now_us + 100000u);
    post(&S.map_slow, 2.55f);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_Map), 250.0f, EPS2D);
    ce_sensors_time(&S, S.reg.now_us + 150000u);
    post(&S.map_slow, 2.55f);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_Map), 135.0f, EPS2D);
    /* TestMap: fast preferred, slow when fast fails */
    fresh();
    C.map.ch = 4;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_Map) != 0);
    ce_sensor_mock(&S.reg, CE_ST_MapFast, 25.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_MapSlow, 75.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Map), 25.0f);
    ce_sensor_mock_reset(&S.reg, CE_ST_MapFast);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Map), 75.0f);
    /* customBaroSensorUsesBaroCalibration */
    fresh();
    C.map_low_v = 0.0f; C.map_high_v = 5.0f;
    C.map.ch = 4; C.map.type = CE_MT_CUSTOM; C.map.low_kpa = 0.0f; C.map.high_kpa = 300.0f;
    C.baro.ch = 5; C.baro.type = CE_MT_CUSTOM; C.baro.low_kpa = 0.0f; C.baro.high_kpa = 150.0f;
    ce_sensors_start(&S, &C);
    POINT_VALID(&S.baro, 2.5f, 75.0f);
    POINT_VALID(&S.map_slow, 2.5f, 150.0f);
}

/* ------------------------------------------------------------------ baro from map, checker */
static void t_baro_checker(void)
{
    ce_sres r;
    ce_schk k;
    ce_sfault flt[8];
    int n;

    /* latchesFirstValidMapSample */
    fresh();
    C.use_fixed_baro_from_map = 1;
    ce_sensors_start(&S, &C);
    ce_sensors_baro_init(&S, T0);
    ce_sensor_mock_reset(&S.reg, CE_ST_BarometricPressure);
    ce_sensor_mock_invalid(&S.reg, CE_ST_MapSlow);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_BarometricPressure));
    ce_sensors_baro_update(&S, T0);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_BarometricPressure));
    ce_sensor_mock(&S.reg, CE_ST_MapSlow, 95.0f, 0);
    ce_sensors_baro_update(&S, T0);
    CHECK(ce_sensor_has(&S.reg, CE_ST_BarometricPressure));
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_BarometricPressure), 95.0f);
    ce_sensor_mock(&S.reg, CE_ST_MapSlow, 30.0f, 0);       /* latched once */
    ce_sensors_baro_update(&S, T0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_BarometricPressure), 95.0f);

    /* disabledDoesNotTouchBaro */
    fresh();
    ce_sensors_start(&S, &C);
    ce_sensors_baro_init(&S, T0);
    ce_sensor_mock(&S.reg, CE_ST_MapSlow, 95.0f, 0);
    ce_sensors_baro_update(&S, T0);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_BarometricPressure));

    /* implausibleReadingIsRejected, and no retry */
    fresh();
    C.use_fixed_baro_from_map = 1;
    ce_sensors_start(&S, &C);
    ce_sensors_baro_init(&S, T0);
    ce_sensor_mock(&S.reg, CE_ST_MapSlow, 40.0f, 0);
    ce_sensors_baro_update(&S, T0);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_BarometricPressure));
    ce_sensor_mock(&S.reg, CE_ST_MapSlow, 95.0f, 0);
    ce_sensors_baro_update(&S, T0);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_BarometricPressure));

    /* doesNotGrabWhileEngineTurns */
    fresh();
    C.use_fixed_baro_from_map = 1;
    ce_sensors_start(&S, &C);
    ce_sensors_baro_init(&S, T0);
    ce_sensor_mock(&S.reg, CE_ST_Rpm, 300.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_MapSlow, 95.0f, 0);
    ce_sensors_baro_update(&S, T0);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_BarometricPressure));

    /* givesUpAfterTimeout */
    fresh();
    C.use_fixed_baro_from_map = 1;
    ce_sensors_start(&S, &C);
    ce_sensors_baro_init(&S, T0);
    ce_sensors_baro_update(&S, T0);
    ce_sensors_baro_update(&S, T0 + 10000000u);
    ce_sensor_mock(&S.reg, CE_ST_MapSlow, 95.0f, 0);
    ce_sensors_baro_update(&S, T0 + 10000000u);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_BarometricPressure));

    /* SensorChecker.waitsAfterIgnitionOn */
    ce_schk_init(&k);
    ce_schk_ignition(&k, 0, T0);
    n = ce_schk_slow(&k, &S, T0 + 10000000u, flt, 8);
    CHECK(!ce_schk_should_work(&k));
    ce_schk_ignition(&k, 1, T0 + 10000000u);
    n = ce_schk_slow(&k, &S, T0 + 10000000u, flt, 8);
    CHECK(!ce_schk_should_work(&k));
    n = ce_schk_slow(&k, &S, T0 + 14900000u, flt, 8);
    CHECK(!ce_schk_should_work(&k));
    n = ce_schk_slow(&k, &S, T0 + 15100000u, flt, 8);
    CHECK(ce_schk_should_work(&k));
    EQ(n, 0);
    /* after a burn the 5 s wait applies again */
    ce_schk_burn(&k, T0 + 16000000u);
    (void)ce_schk_slow(&k, &S, T0 + 17000000u, flt, 8);
    CHECK(!ce_schk_should_work(&k));
    (void)ce_schk_slow(&k, &S, T0 + 21100000u, flt, 8);
    CHECK(ce_schk_should_work(&k));
    /* faults: a present, invalid CLT and a timed out MAP */
    fresh();
    C.clt.ch = 6;
    C.map.ch = 4;
    ce_sensors_start(&S, &C);
    ce_sensor_mock_invalid(&S.reg, CE_ST_Map);          /* mock: no code (Unknown) */
    post(&S.clt.s, 0.0f);                               /* a dead short: Low */
    n = ce_schk_slow(&k, &S, T0 + 21100000u, flt, 8);
    EQ(n, 1);
    EQ(flt[0].type, CE_ST_Clt);
    EQ(flt[0].code, CE_SC_LOW);
    EQ(flt[0].obd, 117);
    EQ(ce_sens_obd_code(CE_ST_Tps1Secondary, CE_SC_HIGH), 223);
    EQ(ce_sens_obd_code(CE_ST_Map, CE_SC_TIMEOUT), 106);
    EQ(ce_sens_obd_code(CE_ST_AcceleratorPedal, CE_SC_INCONSISTENT), 2137);
    EQ(ce_sens_obd_code(CE_ST_Rpm, CE_SC_LOW), 0);
    r = ce_sensor_get(&S.reg, CE_ST_Clt);
    CHECK(!r.ok);
}

/* ------------------------------------------------------------------ test_sensor_init.cpp (TPS, pedal, pressures, thermistors) */
static void tps_cfg(void)
{
    C.tps1p.ch = 1;
    C.tps1p.closed = 200.0f;
    C.tps1p.open = 800.0f;
    C.tps1s.ch = 0;
}

static void t_init_tps(void)
{
    /* Tps */
    fresh();
    tps_cfg();
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_Tps1Primary) != 0);
    POINT_VALID(&S.tps1p.s, 1.0f, 0.0f);
    POINT_VALID(&S.tps1p.s, 2.5f, 50.0f);
    POINT_VALID(&S.tps1p.s, 4.0f, 100.0f);
    POINT_INVALID(&S.tps1p.s, 0.0f);
    POINT_INVALID(&S.tps1p.s, 5.0f);
    POINT_VALID(&S.tps1p.s, 2.5f, 50.0f);
    NF(ce_sensor_or(&S.reg, CE_ST_Tps1, -1.0f), 50.0f, EPS2D);
    CHECK(!ce_sensor_redundant(&S.reg, CE_ST_Tps1));

    /* TpsValuesTooClose */
    fresh();
    tps_cfg();
    C.tps1p.closed = 200.0f; C.tps1p.open = 298.0f;         /* 0.49 V apart */
    ce_sensors_start(&S, &C);
    CHECK(S.config_errors > 0);
    ce_sensors_stop(&S);
    C.tps1p.closed = 298.0f; C.tps1p.open = 200.0f;         /* -0.49 V */
    ce_sensors_start(&S, &C);
    CHECK(S.config_errors > 0);
    ce_sensors_stop(&S);
    C.tps1p.closed = 200.0f; C.tps1p.open = 302.0f;         /* 0.51 V */
    ce_sensors_start(&S, &C);
    EQ(S.config_errors, 0);
    ce_sensors_stop(&S);
    C.tps1p.closed = 302.0f; C.tps1p.open = 200.0f;
    ce_sensors_start(&S, &C);
    EQ(S.config_errors, 0);
    ce_sensors_stop(&S);
    C.tps1p.ch = 0;                                         /* no pin: the same values are fine */
    C.tps1p.closed = 200.0f; C.tps1p.open = 200.0f;
    ce_sensors_start(&S, &C);
    EQ(S.config_errors, 0);
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);                               /* stop and start again */
    EQ(S.config_errors, 0);

    /* TpsRawVoltageAvailableWithInvalidCalibration */
    fresh();
    tps_cfg();
    C.adc_divider = 1.0f;
    ce_sensors_start(&S, &C);
    ce_sensors_adc(&S, CE_ST_Tps1Primary, 2.5f, S.reg.now_us);
    NF(ce_sensor_raw(&S.reg, CE_ST_Tps1Primary), 2.5f, EPS2D);
    ce_sensors_stop(&S);
    ce_sreg_reset(&S.reg);
    C.tps1p.closed = 200.0f; C.tps1p.open = 298.0f;
    ce_sensors_start(&S, &C);
    CHECK(S.config_errors > 0);
    ce_sensors_adc(&S, CE_ST_Tps1Primary, 2.5f, S.reg.now_us);
    CHECK(sens_of(CE_ST_Tps1Primary) != 0);
    NF(ce_sensor_raw(&S.reg, CE_ST_Tps1Primary), 2.5f, EPS2D);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1));
    CHECK(!ce_sensor_get(&S.reg, CE_ST_Tps1).ok);
    ce_sensors_stop(&S);                                    /* repairing the calibration */
    C.tps1p.closed = 200.0f; C.tps1p.open = 800.0f;
    ce_sensors_start(&S, &C);
    EQ(S.config_errors, 0);
    ce_sensors_adc(&S, CE_ST_Tps1Primary, 2.5f, S.reg.now_us);
    NF(ce_sensor_or(&S.reg, CE_ST_Tps1, -1.0f), 50.0f, 0.5f);

    /* Pedal */
    fresh();
    C.pedp.ch = 1; C.pedp.closed = 1.0f; C.pedp.open = 4.0f;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_AcceleratorPedalPrimary) != 0);
    POINT_VALID(&S.pedp.s, 1.0f, 0.0f);
    POINT_VALID(&S.pedp.s, 2.5f, 50.0f);
    POINT_VALID(&S.pedp.s, 4.0f, 100.0f);
    POINT_INVALID(&S.pedp.s, 0.0f);
    POINT_INVALID(&S.pedp.s, 5.0f);
    POINT_VALID(&S.pedp.s, 2.5f, 50.0f);
    NF(ce_sensor_or(&S.reg, CE_ST_AcceleratorPedal, -1.0f), 50.0f, EPS2D);

    /* DriverIntentNoPedal / DriverIntentWithPedal */
    fresh();
    tps_cfg();
    C.pedp.ch = 0;
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_DriverThrottleIntent));
    ce_sensor_mock(&S.reg, CE_ST_Tps1, 25.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_AcceleratorPedal, 75.0f, 0);
    FEQ(ce_sensor_get(&S.reg, CE_ST_DriverThrottleIntent).v, 25.0f);
    fresh();
    tps_cfg();
    C.pedp.ch = 2; C.pedp.closed = 1.0f; C.pedp.open = 4.0f;
    ce_sensors_start(&S, &C);
    ce_sensor_mock(&S.reg, CE_ST_Tps1, 25.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_AcceleratorPedal, 75.0f, 0);
    FEQ(ce_sensor_get(&S.reg, CE_ST_DriverThrottleIntent).v, 75.0f);

    /* FordTps: pedal and TPS, both Ford style; stop and start again */
    fresh();
    C.pedp.ch = 1; C.pedp.closed = 1.0f; C.pedp.open = 4.0f;
    C.peds.ch = 2; C.peds.closed = 0.5f; C.peds.open = 4.5f;
    C.tps1p.ch = 3; C.tps1p.closed = 200.0f; C.tps1p.open = 302.0f;
    C.tps1s.ch = 4; C.tps1s.closed = 100.0f; C.tps1s.open = 500.0f;
    C.use_ford_tps = 1; C.use_ford_pps = 1;
    ce_sensors_start(&S, &C);
    EQ(S.config_errors, 0);
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_Tps1Unfiltered));
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_AcceleratorPedalUnfiltered));
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    EQ(S.config_errors, 0);

    /* a redundant pair that is one sensor on two inputs is refused */
    fresh();
    C.tps1p.ch = 3; C.tps1p.closed = 200.0f; C.tps1p.open = 800.0f;
    C.tps1s.ch = 4; C.tps1s.closed = 200.0f; C.tps1s.open = 800.0f;
    ce_sensors_start(&S, &C);
    CHECK(S.config_errors > 0);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1Unfiltered));
    /* and a normal pair is redundant, averaged, and flags a disagreement */
    fresh();
    C.tps1p.ch = 3; C.tps1p.closed = 200.0f; C.tps1p.open = 800.0f;
    C.tps1s.ch = 4; C.tps1s.closed = 1000.0f; C.tps1s.open = 0.0f;
    ce_sensors_start(&S, &C);
    EQ(S.config_errors, 0);
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_Tps1));
    POINT_VALID(&S.tps1p.s, 2.5f, 50.0f);
    POINT_VALID(&S.tps1s.s, 2.5f, 50.0f);
    NF(ce_sensor_or(&S.reg, CE_ST_Tps1, -1.0f), 50.0f, EPS2D);
    post(&S.tps1s.s, 3.0f);
    EQ(ce_sensor_get(&S.reg, CE_ST_Tps1).code, CE_SC_INCONSISTENT);
    EQ(ce_sensor_get(&S.reg, CE_ST_Tps1Unfiltered).code, CE_SC_INCONSISTENT);
}

static void t_init_misc(void)
{
    /* OilPressure */
    fresh();
    C.oil_pressure.ch = 1;
    C.oil_pressure.v1 = 1.0f; C.oil_pressure.v2 = 4.0f;
    C.oil_pressure.val1 = 0.0f; C.oil_pressure.val2 = 1000.0f;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_OilPressure) != 0);
    POINT_VALID(&S.oil_s, 1.0f, 0.0f);
    POINT_VALID(&S.oil_s, 2.5f, 500.0f);
    POINT_VALID(&S.oil_s, 4.0f, 1000.0f);
    POINT_INVALID(&S.oil_s, 0.0f);
    POINT_INVALID(&S.oil_s, 5.0f);
    /* a backwards sensor is limited to the larger value; injector pressure follows low/high */
    fresh();
    C.fuel_low.ch = 2; C.fuel_low.v1 = 0.5f; C.fuel_low.val1 = 400.0f; C.fuel_low.v2 = 4.5f; C.fuel_low.val2 = 0.0f;
    C.aux_linear[2].ch = 5; C.aux_linear[2].v1 = 0.0f; C.aux_linear[2].val1 = 0.0f;
    C.aux_linear[2].v2 = 5.0f; C.aux_linear[2].val2 = 50.0f;
    ce_sensors_start(&S, &C);
    POINT_VALID(&S.fuel_low_s, 0.5f, 400.0f);
    POINT_VALID(&S.fuel_low_s, 4.5f, 0.0f);
    POINT_INVALID(&S.fuel_low_s, 0.0f);
    POINT_VALID(&S.aux_lin_s[2], 2.5f, 25.0f);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_FuelPressureInjector), 0.0f, EPS2D);
    FEQ(ce_sensor_or(&S.reg, CE_ST_AuxLinear3, 0.0f), 25.0f);

    /* Clt: 2003 neon sensor */
    fresh();
    therm_pts(&C.clt.c, 0.0f, 30.0f, 100.0f, 32500.0f, 7550.0f, 700.0f);
    C.clt.c.bias_ohm = 2700.0f;
    C.clt.ch = 6;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_Clt) != 0);
    POINT_VALID(&S.clt.s, 4.61648f, 0.0f);
    POINT_VALID(&S.clt.s, 3.6829f, 30.0f);
    POINT_VALID(&S.clt.s, 1.0294f, 100.0f);
    POINT_INVALID(&S.clt.s, 0.0f);
    POINT_INVALID(&S.clt.s, 5.0f);

    /* BufferedThreeVoltThermistor: a 3.3 V pull-up */
    fresh();
    therm_pts(&C.clt.c, 0.0f, 30.0f, 100.0f, 32500.0f, 7550.0f, 700.0f);
    C.clt.c.bias_ohm = 2150.0f;
    C.clt.ch = 6;
    C.clt.supply_v = 3.3f;
    ce_sensors_start(&S, &C);
    {
        ce_cv_res *res = &S.clt.th.res;
        ce_sres r = ce_conv_run(&res->base, 1.65f);
        static const float rr[3] = {32500.0f, 7550.0f, 700.0f};
        static const float tt[3] = {0.0f, 30.0f, 100.0f};
        int i;

        CHECK(r.ok);
        NF(r.v, 2150.0f, 0.01f);
        EQ(ce_conv_run(&res->base, 3.3f).code, CE_SC_HIGH);
        EQ(ce_conv_run(&res->base, 0.0f).code, CE_SC_LOW);
        FEQ(res->last_res + 1.0f, 1.0f);
        for (i = 0; i < 3; i++) {
            float volts = 3.3f * rr[i] / (2150.0f + rr[i]);

            r = ce_conv_run(&S.clt.th.chain.base, volts);
            CHECK(r.ok);
            NF(r.v, tt[i], 0.01f);
        }
    }
}

static void t_init_misc2(void)
{
    /* ThermistorSupplyIsPerChannel */
    int k;
    float sup;
    ce_sens *s;

    fresh();
    therm_pts(&C.iat.c, 0.0f, 30.0f, 100.0f, 32500.0f, 7550.0f, 700.0f);
    C.iat.c.bias_ohm = 2150.0f; C.iat.ch = 7;
    C.aux_temp1 = C.iat; C.aux_temp1.ch = 6; C.aux_temp1.supply_v = 3.3f;
    ce_sensors_start(&S, &C);
    for (k = 0; k < 2; k++) {
        s = k == 0 ? &S.iat.s : &S.aux1.s;
        sup = k == 0 ? 5.0f : 3.3f;
        POINT_VALID(s, sup * 7550.0f / (2150.0f + 7550.0f), 30.0f);
        POINT_INVALID(s, sup);
    }
    /* ThreeVoltPulldownThermistor */
    fresh();
    therm_pts(&C.clt.c, 0.0f, 30.0f, 100.0f, 32500.0f, 7550.0f, 700.0f);
    C.clt.c.bias_ohm = 2150.0f; C.clt.ch = 6; C.clt.supply_v = 3.3f; C.clt_pulldown = 1;
    ce_sensors_start(&S, &C);
    POINT_VALID(&S.clt.s, 3.3f * 2150.0f / (2150.0f + 7550.0f), 30.0f);
    /* LinearTemperatureIgnoresThermistorSupply: the resistance fields are volts */
    fresh();
    therm_pts(&C.clt.c, 0.0f, 100.0f, 200.0f, 0.5f, 2.5f, 4.5f);
    C.clt.c.bias_ohm = 2150.0f; C.clt.ch = 6; C.clt.supply_v = 3.3f; C.clt_linear = 1;
    ce_sensors_start(&S, &C);
    POINT_VALID(&S.clt.s, 1.5f, 50.0f);

    /* auxTemp2KeepsOilTemperatureCalibration: 2.7k pull-up, 5 V: 2100 ohm reads 2.1875 V */
    {
        float volts = 5.0f * 2100.0f / (2100.0f + 2700.0f);

        fresh();
        therm_pts(&C.oil_temp.c, 0.0f, 30.0f, 100.0f, 9500.0f, 2100.0f, 180.0f);
        C.oil_temp.c.bias_ohm = 2700.0f; C.oil_temp.ch = 6;
        therm_pts(&C.aux_temp2.c, 0.0f, 30.0f, 100.0f, 95000.0f, 21000.0f, 1800.0f);
        C.aux_temp2.c.bias_ohm = 2700.0f; C.aux_temp2.ch = 7;
        ce_sensors_start(&S, &C);
        post(&S.aux2.s, volts);
        post(&S.oil_t.s, volts);
        CHECK(ce_sensor_or(&S.reg, CE_ST_AuxTemp2, -1.0f) > 90.0f);
        NF(ce_sensor_or(&S.reg, CE_ST_OilTemperature, -1.0f), 30.0f, 0.1f);
        mix_f(ce_sensor_or(&S.reg, CE_ST_AuxTemp2, -1.0f));
        NF(ce_sensors_therm_resistance(&S, CE_ST_AuxTemp2), 2100.0f, 1.0f);
    }

    /* Lambda: both analog inputs register, CAN leaves them to the provider */
    fresh();
    C.afr.ch = 1; C.afr.ch2 = 2;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_Lambda1) != 0);
    CHECK(sens_of(CE_ST_Lambda2) != 0);
    CHECK(sens_of(CE_ST_SmoothedLambda1) != 0);
    fresh();
    C.afr.ch = 1; C.can_wideband = 1;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_Lambda1) == 0);
    CHECK(sens_of(CE_ST_SmoothedLambda1) != 0);
}

static void t_ego(void)
{
    ce_afr_cfg a;
    static const float tab[6][4] = {
        {0.0f, 9.0f, 5.0f, 19.0f},
        {0.0f, 7.35f, 5.0f, 22.39f},
        {0.0f, 9.996f, 5.0f, 19.992f},
        {0.0f, 0.0f, 0.0f, 0.0f},
        {0.0f, 10.0f, 5.0f, 20.0f},
        {0.5f, 8.5f, 4.5f, 18.0f}
    };
    int t;
    float afr;

    for (t = 0; t < 7; t++) {
        if (t == 3 || t == 5)
            continue;
        a.v1 = a.afr1 = a.v2 = a.afr2 = -1.0f;
        EQ(ce_ego_preset(&a, t), 0);
        if (t == 6) {                                  /* AEM */
            FEQ(a.v1, tab[5][0]); FEQ(a.afr1, tab[5][1]); FEQ(a.v2, tab[5][2]); FEQ(a.afr2, tab[5][3]);
        } else {
            FEQ(a.v1 + 1.0f, tab[t][0] + 1.0f); FEQ(a.afr1, tab[t][1]); FEQ(a.v2, tab[t][2]);
            FEQ(a.afr2, tab[t][3]);
        }
    }
    EQ(ce_ego_preset(&a, 3), -1);                      /* no such type */
    EQ(ce_ego_preset(&a, 99), -1);
    /* the default (14Point7 Free) through the whole path: 2.5 V (divider 2: 1.25 V at the MCU) */
    fresh();
    C.afr.ch = 1;
    C.afr_alpha = 1.0f;
    ce_sensors_start(&S, &C);
    afr = ce_sensors_afr(&S, 1, 1.25f, S.reg.now_us);
    NF(afr, 14.994f, 1e-3f);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_Lambda1), 14.994f / 14.7f, 1e-4f);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_SmoothedLambda1), 14.994f / 14.7f, 1e-4f);
    mix_f(afr);
    C.ego_shift = 1.0f;
    afr = ce_sensors_afr(&S, 1, 1.25f, S.reg.now_us);
    NF(afr, 15.994f, 1e-3f);
    FEQ(ce_sensors_afr(&S, 2, 1.0f, S.reg.now_us) + 1.0f, 1.0f);     /* channel 2 unused */
}

/* ------------------------------------------------------------------ test_tps_smoothing.cpp */
static void smooth_cfg(void)
{
    C.tps1p.ch = 1; C.tps1p.closed = 200.0f; C.tps1p.open = 800.0f;
    C.tps2p.ch = 3; C.tps2p.closed = 200.0f; C.tps2p.open = 800.0f;
    C.tps_alpha = 1.0f; C.tps_reset_thr = 0.0f; C.tps_reset_ms = 0.0f;
}

static void seed_tps(float v)
{
    C.tps_alpha = 1.0f;
    ce_sensor_mock(&S.reg, CE_ST_Tps1Unfiltered, v, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), v);
    C.tps_alpha = 0.5f;
}

static void t_tps_smoothing(void)
{
    ce_sens ext;
    float inf = from_bits(0x7F800000UL);
    float nan = from_bits(0x7FC00000UL);

    /* InvalidReadingClearsHistory */
    fresh(); smooth_cfg();
    ce_sensors_start(&S, &C);
    seed_tps(20.0f);
    ce_sensor_mock_invalid(&S.reg, CE_ST_Tps1Unfiltered);
    CHECK(!ce_sensor_get(&S.reg, CE_ST_Tps1).ok);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Unfiltered, 80.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 80.0f);

    /* ReinitializationClearsHistory */
    fresh(); smooth_cfg();
    ce_sensors_start(&S, &C);
    seed_tps(20.0f);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Unfiltered, 40.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 30.0f);
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Unfiltered, 80.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 80.0f);

    /* NonfiniteAlphaIsRepaired: a NaN alpha passes values through */
    fresh(); smooth_cfg();
    ce_sensors_start(&S, &C);
    C.tps_alpha = nan;
    ce_sensor_mock(&S.reg, CE_ST_Tps1Unfiltered, 20.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 20.0f);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Unfiltered, 60.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 60.0f);

    /* UnconfiguredTpsLeavesResolvedSlotAvailable */
    fresh();
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_Tps1) == 0);
    CHECK(sens_of(CE_ST_Tps2) == 0);
    ce_sens_init_stored(&ext, CE_ST_Tps1, 300000u);
    EQ(ce_sens_register(&S.reg, &ext), 1);
    ce_sens_set_valid(&ext, 42.0f, S.reg.now_us);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 42.0f);
    ce_sens_unregister(&S.reg, &ext);

    /* NonfiniteReadingDoesNotPoisonRecovery */
    fresh(); smooth_cfg();
    ce_sensors_start(&S, &C);
    seed_tps(20.0f);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Unfiltered, nan, 0);
    CHECK(!ce_sensor_get(&S.reg, CE_ST_Tps1).ok);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Unfiltered, 80.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 80.0f);

    /* CalibrationInvalidityAndTimeoutPropagate */
    fresh(); smooth_cfg();
    C.tps_alpha = 0.5f;
    ce_sensors_start(&S, &C);
    post(&S.tps1p.s, 1.0f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1) + 1.0f, 1.0f);
    post(&S.tps1p.s, 1.6f);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_Tps1Unfiltered), 20.0f, 0.001f);
    NF(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 10.0f, 0.001f);
    FEQ(ce_sensor_raw(&S.reg, CE_ST_Tps1Primary), 1.6f);
    post(&S.tps1p.s, -1.0f);
    CHECK(!ce_sensor_get(&S.reg, CE_ST_Tps1).ok);
    post(&S.tps1p.s, 2.5f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 50.0f);
    ce_sensors_time(&S, S.reg.now_us + 11000u);
    EQ(ce_sensor_get(&S.reg, CE_ST_Tps1).code, CE_SC_TIMEOUT);
    post(&S.tps1p.s, 4.0f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 100.0f);

    /* PreRegisteredRawProviderCanUseFilter */
    fresh(); smooth_cfg();
    C.tps1p.ch = 0;
    ce_sens_init_stored(&ext, CE_ST_Tps1Unfiltered, 300000u);
    EQ(ce_sens_register(&S.reg, &ext), 1);
    ce_sensors_start(&S, &C);
    ce_sens_set_valid(&ext, 40.0f, S.reg.now_us);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 40.0f);
    C.tps_alpha = 0.5f;
    ce_sens_set_valid(&ext, 60.0f, S.reg.now_us);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 50.0f);
    ce_sensors_stop(&S);
    CHECK(sens_of(CE_ST_Tps1Unfiltered) == &ext);
    CHECK(sens_of(CE_ST_Tps1) == 0);

    /* FaultAndRecoveryOnlyResetTheAffectedThrottle */
    fresh(); smooth_cfg();
    C.tps_alpha = 0.5f;
    ce_sensors_start(&S, &C);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Primary, 20.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_Tps2Primary, 60.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 20.0f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps2), 60.0f);
    ce_sensor_mock_invalid(&S.reg, CE_ST_Tps1Primary);
    ce_sensor_mock(&S.reg, CE_ST_Tps2Primary, 80.0f, 0);
    CHECK(!ce_sensor_get(&S.reg, CE_ST_Tps1).ok);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps2), 70.0f);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Primary, 80.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 80.0f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps2), 75.0f);
    ce_sensor_mock(&S.reg, CE_ST_Tps2Primary, inf, 0);
    CHECK(!ce_sensor_get(&S.reg, CE_ST_Tps2).ok);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Primary, 60.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 70.0f);
    ce_sensor_mock(&S.reg, CE_ST_Tps2Primary, 20.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps2), 20.0f);
    mix_f(ce_sensor_or_zero(&S.reg, CE_ST_Tps1));

    /* the pedal filter: an exponential average, first sample passes */
    fresh();
    C.pedp.ch = 1; C.pedp.closed = 1.0f; C.pedp.open = 4.0f;
    C.pps_alpha = 0.5f;
    ce_sensors_start(&S, &C);
    ce_sensor_mock(&S.reg, CE_ST_AcceleratorPedalPrimary, 40.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_AcceleratorPedal), 40.0f);
    ce_sensor_mock(&S.reg, CE_ST_AcceleratorPedalPrimary, 80.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_AcceleratorPedal), 60.0f);
}


/* the rest of TpsSmoothing (tests/sensor/test_tps_smoothing.cpp); the tune-burn repair of
   rusEFI's applyDefaultsOrFixAfterBurn has no equivalent here (the filter itself passes a
   bad alpha through, checked below), so only the defaults are compared */
static void t_tps_smoothing2(void)
{
    ce_smartavg f;
    ce_scfg d;
    static const p_u32 bad_bits[5] = {0x00000000UL, 0xBF800000UL, 0x3F8CCCCDUL, 0x7F800000UL, 0x7FC00000UL};
    int i, k;
    float a;
    float rs[2][2];

    /* Defaults */
    ce_scfg_defaults(&d);
    FEQ(d.tps_alpha, 1.0f);
    FEQ(d.tps_reset_thr + 1.0f, 1.0f);
    FEQ(d.tps_reset_ms + 1.0f, 1.0f);

    /* TransientResetThresholdAndTimeBoundaries (times in us) */
    ce_smartavg_reset(&f);
    FEQ(ce_smartavg_update(&f, 20.0f, 0.5f, 10.0f, 50.0f, 0u), 20.0f);
    /* equality meets the threshold, while the elapsed-time check is strict */
    FEQ(ce_smartavg_update(&f, 30.0f, 0.5f, 10.0f, 50.0f, 49000u), 30.0f);
    FEQ(ce_smartavg_update(&f, 40.0f, 0.5f, 10.0f, 50.0f, 99000u), 35.0f);
    FEQ(ce_smartavg_update(&f, 20.0f, 0.5f, 10.0f, 50.0f, 100000u), 20.0f);
    a = ce_smartavg_update(&f, 29.0f, 0.5f, 10.0f, 50.0f, 101000u);
    FEQ(a, 24.5f);
    mix_f(a);

    /* BothResetSettingsMustBePositive */
    rs[0][0] = 0.0f; rs[0][1] = 50.0f; rs[1][0] = 10.0f; rs[1][1] = 0.0f;
    for (k = 0; k < 2; k++) {
        ce_smartavg_reset(&f);
        FEQ(ce_smartavg_update(&f, 20.0f, 0.5f, rs[k][0], rs[k][1], 0u), 20.0f);
        FEQ(ce_smartavg_update(&f, 80.0f, 0.5f, rs[k][0], rs[k][1], 1000u), 50.0f);
    }

    /* InvalidAlphaPassesThroughUntilBurn: 0, -1, 1.1, inf, nan */
    for (i = 0; i < 5; i++) {
        a = from_bits(bad_bits[i]);
        ce_smartavg_reset(&f);
        FEQ(ce_smartavg_update(&f, 20.0f, a, 0.0f, 0.0f, 0u), 20.0f);
        FEQ(ce_smartavg_update(&f, 80.0f, a, 0.0f, 0.0f, 0u), 80.0f);
    }

    /* IndependentFiltersAndDriverIntent */
    fresh(); smooth_cfg();
    C.pedp.ch = 0;
    C.tps_alpha = 0.5f;
    ce_sensors_start(&S, &C);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Primary, 10.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_Tps2Primary, 60.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 10.0f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps2), 60.0f);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Primary, 30.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_Tps2Primary, 80.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1Unfiltered), 30.0f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps2Unfiltered), 80.0f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 20.0f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps2), 70.0f);
    /* DriverThrottleIntent proxies Tps1 (no pedal); each resolved read advances the EMA:
       0.5*30 + 0.5*20 = 25 */
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_DriverThrottleIntent), 25.0f);
    CHECK(!ce_sensor_redundant(&S.reg, CE_ST_Tps1));

    /* SentHasOneResolvedProvider: the SENT throttle replaces the analog pair, filtered like it */
    fresh(); smooth_cfg();
    C.sent_tps = 1;
    C.tps_alpha = 0.5f;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_Tps1Unfiltered) == &S.sent_tps);
    CHECK(sens_of(CE_ST_Tps1Primary) == 0);
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_Tps1));
    ce_sensors_sent_tps(&S, 20.0f, S.reg.now_us);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 20.0f);
    ce_sensors_sent_tps(&S, 40.0f, S.reg.now_us);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 30.0f);
    ce_sensors_time(&S, S.reg.now_us + 201000u);
    EQ(ce_sensor_get(&S.reg, CE_ST_Tps1).code, CE_SC_TIMEOUT);
    ce_sensors_stop(&S);
    CHECK(sens_of(CE_ST_Tps1Unfiltered) == 0);
    C.sent_tps = 0;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_Tps1Unfiltered) != &S.sent_tps);
    ce_sensors_sent_tps(&S, 60.0f, S.reg.now_us);       /* not selected: no effect */
    CHECK(!ce_sensor_get(&S.reg, CE_ST_Tps1).ok);

    /* DisagreementIsCheckedBeforeFiltering */
    fresh(); smooth_cfg();
    C.tps1s.ch = 2; C.tps1s.closed = 800.0f; C.tps1s.open = 200.0f;
    C.etb_split = MAX_TPS_PPS_DISCREPANCY;
    C.tps_alpha = 0.1f;
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_Tps1));
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_Tps1Unfiltered));
    ce_sensor_mock(&S.reg, CE_ST_Tps1Primary, 20.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Secondary, 20.0f + MAX_TPS_PPS_DISCREPANCY, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 20.0f + MAX_TPS_PPS_DISCREPANCY / 2.0f);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Secondary, 20.5f + MAX_TPS_PPS_DISCREPANCY, 0);
    EQ(ce_sensor_get(&S.reg, CE_ST_Tps1Unfiltered).code, CE_SC_INCONSISTENT);
    EQ(ce_sensor_get(&S.reg, CE_ST_Tps1).code, CE_SC_INCONSISTENT);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Primary, 80.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Secondary, 80.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 80.0f);

    /* FordRedundancyIsPreserved */
    fresh(); smooth_cfg();
    C.tps1s.ch = 2; C.tps1s.closed = 800.0f; C.tps1s.open = 200.0f;
    C.use_ford_tps = 1;
    C.tps_sec_max = 50.0f;
    C.tps_alpha = 0.5f;
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_Tps1));
    ce_sensor_mock(&S.reg, CE_ST_Tps1Primary, 20.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Secondary, 40.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 20.0f);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Primary, 30.0f, 0);
    ce_sensor_mock(&S.reg, CE_ST_Tps1Secondary, 60.0f, 0);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1Unfiltered), 30.0f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_Tps1), 25.0f);
}

/* ------------------------------------------------------------------ test_sensor_init.cpp: MapSensorReconfiguration */
static float adc_v[16];

static float adc_read(int ch, void *ctx)
{
    (void)ctx;
    return adc_v[ch & 15];
}

/* SLOW_ADC_RATE samples/10: 100 ms of ADC updates through the subscription walk */
static void map_update_adc(void)
{
    int i, n = (int)(C.adc_rate_hz / 10.0f);
    p_u32 step = (p_u32)(1000000.0f / C.adc_rate_hz);

    for (i = 0; i < n; i++) {
        p_u32 t = S.reg.now_us + step;

        ce_sensors_time(&S, t);
        ce_sensors_adc_update(&S, adc_read, 0, t);
    }
}

static void map_expect(float kpa)
{
    int i;
    static const int ty[2] = {CE_ST_MapSlow, CE_ST_Map};

    for (i = 0; i < 2; i++) {
        ce_sres r = ce_sensor_get(&S.reg, ty[i]);

        CHECK(r.ok);
        NF(r.v, kpa, EPS2D);
        mix_f(r.v);
    }
}

static void map_burn(void)
{
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
}

static void map_setup(void)
{
    int i;

    for (i = 0; i < 16; i++)
        adc_v[i] = 0.0f;
    fresh();
    C.map.ch = 4; C.map.type = CE_MT_CUSTOM;
    C.map_low_v = 0.0f; C.map_high_v = 5.0f;
    C.map.low_kpa = 0.0f; C.map.high_kpa = 200.0f;
    C.map_err_low = 5.0f; C.map_err_high = 400.0f;
    C.adc_divider = 2.0f;
    ce_sensors_start(&S, &C);
    ce_sensors_map_fast_invalidate(&S, 0);
    adc_v[4] = 0.5f;                                  /* 1 V at the connector = 40 kPa */
    ce_sensors_adc_update(&S, adc_read, 0, S.reg.now_us);
    map_expect(40.0f);
}

static void t_map_reconfig(void)
{
    int burn;

    /* UnrelatedBurnKeepsReadingsFresh */
    map_setup();
    for (burn = 0; burn < 3; burn++) {
        map_burn();
        ce_sensors_time(&S, S.reg.now_us + 60000u);   /* expire the pre-burn value */
        CHECK(!ce_sensor_get(&S.reg, CE_ST_Map).ok);
        adc_v[4] = 1.0f + 0.25f * (float)burn;
        map_update_adc();
        map_expect(80.0f + 20.0f * (float)burn);
    }

    /* ChangedChannelResubscribesMap */
    map_setup();
    adc_v[4] = 0.75f;
    adc_v[5] = 1.5f;
    C.map.ch = 5;
    ce_sensors_stop(&S);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_MapSlow));
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_MapSlow));
    map_update_adc();
    map_expect(120.0f);
    C.map.ch = 0;                                     /* disable, then restore */
    map_burn();
    map_update_adc();
    CHECK(!ce_sensor_has(&S.reg, CE_ST_MapSlow));
    CHECK(!ce_sensor_get(&S.reg, CE_ST_Map).ok);
    C.map.ch = 4;
    map_burn();
    map_update_adc();
    map_expect(60.0f);

    /* CalibrationBurnUpdatesConversion */
    map_setup();
    C.map.high_kpa = 300.0f;
    map_burn();
    map_update_adc();
    map_expect(60.0f);          /* same 1 V input, new 0..300 kPa calibration */
}

/* review fixes: a cutoff the ADC rate cannot support is a configuration error; the
   frequency sensor's first-edge flag survives a wrapped event counter; edge entry points
   are safe before start */
static void t_review(void)
{
    ce_sres r;
    p_u32 t;

    fresh();
    tps_cfg();
    C.adc_rate_hz = 100.0f;                  /* the 200 Hz TPS cutoff needs at least 500 Hz */
    ce_sensors_start(&S, &C);
    CHECK(S.config_errors > 0);

    memset(&S, 0, sizeof S);                 /* before ce_sensors_start(): no crash */
    ce_sensors_init(&S);
    ce_sensors_flex_edge(&S, 1000u, 1);
    EQ(ce_sensors_afr(&S, 1, 1.0f, 1000u) < 0.5f, 1);

    fresh();
    C.vss_enabled = 1;
    ce_sensors_start(&S, &C);
    /* the wrapped event counter is not taken as the first edge */
    t = S.reg.now_us;
    ce_freqsens_edge(&S.vss, t + 1000u);
    S.vss.events = 0xFFFFFFFFu;
    ce_freqsens_edge(&S.vss, t + 2000u);
    EQ((int)S.vss.events, 0);
    CHECK(S.vss.has_edge);
    /* the edge after the wrap (events == 0 again) is a period of 1 ms, not a first edge */
    ce_freqsens_edge(&S.vss, t + 3000u);
    r = ce_sensor_get(&S.reg, CE_ST_VehicleSpeed);
    mix_f(r.ok ? r.v : -1.0f);
    {
        ce_sres r2;

        fresh();
        C.vss_enabled = 1;
        ce_sensors_start(&S, &C);
        t = S.reg.now_us;
        ce_freqsens_edge(&S.vss, t + 1000u);
        ce_freqsens_edge(&S.vss, t + 2000u);
        ce_freqsens_edge(&S.vss, t + 3000u);
        r2 = ce_sensor_get(&S.reg, CE_ST_VehicleSpeed);
        EQ(r.ok, r2.ok);
        if (r.ok && r2.ok)
            FEQ(r.v, r2.v);
    }
}

/* ------------------------------------------------------------------ the rest of the setup */
static void t_setup(void)
{
    ce_therm_cfg c;
    ce_cv_therm th;
    ce_sres r;

    /* thermistor preset helpers (thermistors.cpp) */
    ce_cv_therm_init(&th);
    ce_therm_common_ntc(&c, 2700.0f);
    FEQ(c.bias_ohm, 2700.0f);
    EQ(ce_cv_therm_cfg(&th, &c), 0);
    r = ce_conv_run(&th.base, 2100.0f);
    CHECK(r.ok); NF(r.v, 23.8889f, 0.01f); mix_f(r.v);
    ce_therm_gm_clt(&c);
    EQ(ce_cv_therm_cfg(&th, &c), 0);
    r = ce_conv_run(&th.base, 1459.0f);
    CHECK(r.ok); NF(r.v, 40.0f, 0.01f); mix_f(r.v);
    ce_therm_dodge(&c, 1000.0f);
    EQ(ce_cv_therm_cfg(&th, &c), 0);
    r = ce_conv_run(&th.base, 7550.0f);
    CHECK(r.ok); NF(r.v, 30.0f, 0.01f);
    FEQ(c.bias_ohm, 1000.0f);

    /* default config: nothing registered but the always-on sensors */
    fresh();
    ce_sensors_start(&S, &C);
    EQ(S.config_errors, 0);
    CHECK(sens_of(CE_ST_Clt) == 0);
    CHECK(sens_of(CE_ST_Map) == 0);
    CHECK(sens_of(CE_ST_DriverThrottleIntent) != 0);
    CHECK(sens_of(CE_ST_LuaGauge1) != 0);
    CHECK(sens_of(CE_ST_SmoothedLambda1) != 0);
    CHECK(sens_of(CE_ST_FuelPressureInjector) != 0);
    ce_sensors_stop(&S);
    CHECK(sens_of(CE_ST_LuaGauge1) == 0);

    /* the ADC subscription: divider, first-sample preload, low-pass */
    fresh();
    C.clt.ch = 6;
    therm_pts(&C.clt.c, 0.0f, 30.0f, 100.0f, 32500.0f, 7550.0f, 700.0f);
    C.clt.c.bias_ohm = 2700.0f;
    C.adc_divider = 2.0f;
    ce_sensors_start(&S, &C);
    ce_sensors_adc(&S, CE_ST_Clt, 1.84145f, S.reg.now_us);       /* 3.6829 V at the sensor */
    NF(ce_sensors_adc_volts(&S, CE_ST_Clt), 3.6829f, 1e-4f);
    NF(ce_sensor_or(&S.reg, CE_ST_Clt, -1.0f), 30.0f, EPS2D);    /* preloaded: no ramp-up */
    mix_f(ce_sensor_or(&S.reg, CE_ST_Clt, -1.0f));
    ce_sensors_adc(&S, CE_ST_Clt, 0.5f, S.reg.now_us);           /* a step is smoothed (2 Hz) */
    CHECK(ce_sensor_or(&S.reg, CE_ST_Clt, -1.0f) < 31.0f);
    ce_sensors_adc(&S, CE_ST_Tps1, 0.5f, S.reg.now_us);          /* no subscription: ignored */
    /* a reconfiguration keeps the subscription's filter state */
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(S.subs[0].type == CE_ST_Clt || S.subs[1].type == CE_ST_Clt);
    EQ(S.config_errors, 0);

    /* fuelLevelInputChangeAppliesOnBurn */
    fresh();
    C.fuel_level_ch = 6;
    C.fuel_level.bins[7] = 5.0f;
    C.fuel_level.vals[7] = 100.0f;
    C.adc_divider = 1.0f;
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_FuelLevel));
    ce_sensors_adc(&S, CE_ST_FuelLevel, 1.0f, S.reg.now_us);
    NF(ce_sensor_raw(&S.reg, CE_ST_FuelLevel), 1.0f, 0.01f);
    ce_sensors_stop(&S);
    C.fuel_level_ch = 7;
    ce_sensors_start(&S, &C);
    ce_sensors_adc(&S, CE_ST_FuelLevel, 3.0f, S.reg.now_us);
    NF(ce_sensor_raw(&S.reg, CE_ST_FuelLevel), 3.0f, 0.01f);
    ce_sensors_stop(&S);
    C.fuel_level_ch = 0;
    ce_sensors_start(&S, &C);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_FuelLevel));

    /* digital inputs wired through the setup */
    fresh();
    C.vss_enabled = 1; C.vss_filter_recip = 3;
    C.rev_per_km = 500.0f; C.vss_gear_ratio = 5.0f; C.vss_tooth_count = 10;
    C.flex_enabled = 1;
    C.aux_analog[0] = 9;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_VehicleSpeed) != 0);
    CHECK(sens_of(CE_ST_FuelEthanolPercent) != 0);
    CHECK(sens_of(CE_ST_FuelTemperature) != 0);
    CHECK(sens_of(CE_ST_AuxAnalog1) != 0);
    CHECK(sens_of(CE_ST_AuxAnalog2) == 0);
    EQ(S.vss.active, 1);
    {
        int i;
        p_u32 now = 3000000u;

        /* 1000 Hz: 144 km/h */
        for (i = 0; i < 400; i++) {
            now += 1000u;
            ce_sensors_time(&S, now);
            ce_sensors_vss_edge(&S, now);
        }
        NF(ce_sensor_or_zero(&S.reg, CE_ST_VehicleSpeed), 144.0f, 0.5f);
        mix_f(ce_sensor_or_zero(&S.reg, CE_ST_VehicleSpeed));
    }
    post(&S.aux_analog[0], 2.5f);
    FEQ(ce_sensor_or_zero(&S.reg, CE_ST_AuxAnalog1), 2.5f);
    /* an analog fuel temperature sensor takes the slot from the flex sensor's */
    ce_sensors_stop(&S);
    C.fuel_temp.ch = 5;
    therm_pts(&C.fuel_temp.c, 0.0f, 30.0f, 100.0f, 32500.0f, 7550.0f, 700.0f);
    C.fuel_temp.c.bias_ohm = 2700.0f;
    ce_sensors_start(&S, &C);
    CHECK(sens_of(CE_ST_FuelTemperature) == &S.fuel_t.s);
    EQ(S.config_errors, 0);
}

void test_sens(void)
{
    t_lin();
    t_resist();
    t_therm();
    t_therm_options();
    t_table();
    t_chain();
    t_basic();
    t_func();
    t_redundant();
    t_reader_mock();
    t_fuel_level();
    t_flex_freq();
    t_speed();
    t_filters();
    t_map_presets();
    t_baro_checker();
    t_init_tps();
    t_init_misc();
    t_init_misc2();
    t_ego();
    t_tps_smoothing();
    t_tps_smoothing2();
    t_map_reconfig();
    t_review();
    t_setup();
}
