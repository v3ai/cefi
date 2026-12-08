/* test_boostx.c - rusEFI's boost controller (ce_boostx) against the values of rusEFI's
 * unit_tests/tests/actuators/test_boost.cpp at 4185dc5 (Setpoint, ObservePlant, OpenLoop,
 * TestClosedLoop, TestClosedLoopUint8Overflow, SetOutputPWM/ETB), then the parts those
 * tests do not reach (blends, gear adder, CLT/IAT corrections and adders, the gates). The
 * open-loop y-axis channel switch (BoostOpenLoopYAxis) is the caller's, not the library's. */
#include "t.h"
#include "ce_boostx.h"

static ce_bx_cfg C;
static ce_bx B;

/* the tests' mock tables pass the load (TPS) axis through */
static void identity_tables(ce_bx_cfg *c)
{
    int i, j;
    ce_bx_defaults(c);
    for (i = 0; i < CE_BX_N; i++) {
        c->open_load_bins[i] = (float)i * 15.0f;
        c->closed_load_bins[i] = (float)i * 15.0f;
        for (j = 0; j < CE_BX_N; j++) {
            c->open_tbl[i * CE_BX_N + j] = c->open_load_bins[i];
            c->closed_tbl[i * CE_BX_N + j] = c->closed_load_bins[i];
        }
    }
}

static void in_clear(ce_bx_in *in)
{
    int i;
    in->rpm = 0.0f;
    in->tps1 = 0.0f;
    in->intent_ok = in->ol_ok = in->map_ok = in->clt_ok = in->iat_ok = 0;
    in->intent = in->ol_axis = in->map = in->clt = in->iat = in->gear = 0.0f;
    for (i = 0; i < CE_BX_BLENDS; i++) {
        in->ol_param_ok[i] = in->ol_yo_ok[i] = in->cl_param_ok[i] = in->cl_yo_ok[i] = 0;
        in->ol_param[i] = in->ol_yo[i] = in->cl_param[i] = in->cl_yo[i] = 0.0f;
    }
}

static void rusefi_tests(void)
{
    ce_bx_in in;
    float v;

    /* Setpoint */
    identity_tables(&C);
    C.closed_loop = 1;
    ce_bx_init(&B, &C);
    in_clear(&in);
    CHECK(!ce_bx_setpoint(&B, &in, &v));              /* TPS invalid: unexpected */
    in.intent_ok = 1;
    in.intent = 35.0f;
    CHECK(ce_bx_setpoint(&B, &in, &v));
    FLT_EQ(v, 35.0f);
    C.closed_loop = 0;                                /* open loop: setpoint 0 */
    CHECK(ce_bx_setpoint(&B, &in, &v));
    FLT_EQ(v, 0.0f);

    /* ObservePlant */
    C.closed_loop = 1;
    in_clear(&in);
    CHECK(!ce_bx_observe(&B, &in, &v));
    in.map_ok = 1;
    in.map = 150.0f;
    CHECK(ce_bx_observe(&B, &in, &v));
    FLT_EQ(v, 150.0f);
    C.closed_loop = 0;                                /* open loop only: works without a MAP */
    in_clear(&in);
    CHECK(ce_bx_observe(&B, &in, &v));
    FLT_EQ(v, 0.0f);

    /* OpenLoop: the mock map returns the TPS */
    in_clear(&in);
    CHECK(!ce_bx_open_loop(&B, &in, &v));
    in.ol_ok = 1;
    in.ol_axis = 47.0f;
    CHECK(ce_bx_open_loop(&B, &in, &v));
    FLT_EQ(v, 47.0f);
}

static void closed_loop_tests(void)
{
    ce_bx_in in;
    float v;

    /* TestClosedLoop */
    ce_bx_defaults(&C);
    C.pid.p = 1.0f; C.pid.i = 0.0f; C.pid.d = 0.0f; C.pid.offset = 0.0f; C.pid.period_ms = 5.0f;
    C.pid.min_v = -100.0f; C.pid.max_v = 100.0f;
    ce_bx_init(&B, &C);
    C.closed_loop = 1;
    C.min_cl_map = 75.0f;
    in_clear(&in);
    in.rpm = 0.0f;
    CHECK(ce_bx_closed_loop(&B, &in, 150.0f, 100.0f, &v));
    FLT_EQ(v, 0.0f);                                  /* rpm 0: disabled */
    CHECK(ce_bx_closed_loop(&B, &in, 150.0f, 50.0f, &v));
    FLT_EQ(v, 0.0f);
    in.rpm = 1000.0f;
    CHECK(ce_bx_closed_loop(&B, &in, 150.0f, 100.0f, &v));
    FLT_EQ(v, 50.0f);                                 /* below target: positive */
    CHECK(ce_bx_closed_loop(&B, &in, 150.0f, 50.0f, &v));
    FLT_EQ(v, 0.0f);                                  /* MAP below the threshold */
    CHECK(ce_bx_closed_loop(&B, &in, 150.0f, 175.0f, &v));
    FLT_EQ(v, -25.0f);
    C.closed_loop = 0;
    CHECK(ce_bx_closed_loop(&B, &in, 150.0f, 175.0f, &v));
    FLT_EQ(v, 0.0f);

    /* TestClosedLoopUint8Overflow */
    C.cl_wrap = 1;                                    /* rusEFI's int8 channel behaviour */
    C.closed_loop = 1;
    C.min_cl_map = 260.0f;
    in.rpm = 0.0f;
    CHECK(ce_bx_closed_loop(&B, &in, 350.0f, 100.0f, &v));
    FLT_EQ(v, 0.0f);
    CHECK(ce_bx_closed_loop(&B, &in, 350.0f, 50.0f, &v));   /* rusEFI's second rpm 0 check */
    FLT_EQ(v, 0.0f);
    in.rpm = 1000.0f;
    CHECK(ce_bx_closed_loop(&B, &in, 650.0f, 575.0f, &v));
    /* 75 % does not fit rusEFI's int8 / 0.5 channel boostControllerClosedLoopPart: it
       wraps and reads back as -53 (the test is named after it) */
    FLT_EQ(v, -53.0f);
    C.cl_wrap = 0;                                    /* cefi option: saturate instead */
    CHECK(ce_bx_closed_loop(&B, &in, 650.0f, 575.0f, &v));
    FLT_EQ(v, 63.5f);
    C.cl_wrap = 1;
    C.closed_loop = 0;
    CHECK(ce_bx_closed_loop(&B, &in, 350.0f, 375.0f, &v));
    FLT_EQ(v, 0.0f);
}

/* SetOutputPWM / SetOutputETB: the duty is what the caller sends to the solenoid or the
   wastegate DC motor; 25 % in -> 25 % out; disabled -> 0; invalid -> the safe duty */
static void output_tests(void)
{
    ce_bx_defaults(&C);
    C.enabled = 1;
    C.safe_duty = 12.0f;
    ce_bx_init(&B, &C);
    FLT_EQ(ce_bx_set_output(&B, 1, 25.0f), 25.0f);
    FLT_EQ(ce_bx_set_output(&B, 1, 250.0f), 100.0f);  /* clamped (#6339) */
    FLT_EQ(ce_bx_set_output(&B, 1, -5.0f), 0.0f);
    FLT_EQ(ce_bx_set_output(&B, 0, 99.0f), 12.0f);
    C.enabled = 0;
    FLT_EQ(ce_bx_set_output(&B, 1, 25.0f), 0.0f);
}

static void extras(void)
{
    ce_bx_in in;
    float v;
    int i;

    identity_tables(&C);
    ce_bx_init(&B, &C);
    in_clear(&in);
    in.ol_ok = 1;
    in.ol_axis = 30.0f;
    in.rpm = 3000.0f;

    /* CLT and IAT multipliers on the open loop duty */
    C.clt_corr[0] = C.clt_corr[1] = C.clt_corr[2] = C.clt_corr[3] = C.clt_corr[4] = 2.0f;
    C.iat_corr[0] = C.iat_corr[1] = C.iat_corr[2] = C.iat_corr[3] = C.iat_corr[4] = 0.5f;
    in.clt_ok = 1;
    in.clt = 80.0f;
    CHECK(ce_bx_open_loop(&B, &in, &v));
    FLT_EQ(v, 60.0f);                                 /* 30 * 2 */
    in.iat_ok = 1;
    in.iat = 30.0f;
    CHECK(ce_bx_open_loop(&B, &in, &v));
    FLT_EQ(v, 30.0f);                                 /* 30 * 2 * 0.5 */

    /* Lua open loop adder and the gear adder (index gear + 1) */
    B.lua_open_add = 4.0f;
    C.gear_adder[3] = 6.0f;
    in.gear = 2.0f;
    CHECK(ce_bx_open_loop(&B, &in, &v));
    FLT_EQ(v, 40.0f);
    in.gear = 20.0f;                                  /* out of range: clamped, not a crash */
    CHECK(ce_bx_open_loop(&B, &in, &v));

    /* an open loop blend: parameter 50 -> 50 % of the table value 20 = 10 */
    ce_blend_zero(&C.open_blend[0]);
    C.open_blend[0].param_on = 1;
    for (i = 0; i < CE_BLEND_N * CE_BLEND_N; i++)
        C.open_blend[0].table[i] = 20.0f;
    for (i = 0; i < CE_BLEND_FACTOR; i++) {
        C.open_blend[0].blend_bins[i] = (float)i * 10.0f;
        C.open_blend[0].blend_values[i] = (float)i * 10.0f;
    }
    in.ol_param_ok[0] = 1;
    in.ol_param[0] = 50.0f;
    in.gear = 0.0f;
    B.lua_open_add = 0.0f;
    C.clt_corr[0] = C.clt_corr[1] = C.clt_corr[2] = C.clt_corr[3] = C.clt_corr[4] = 1.0f;
    C.iat_corr[0] = C.iat_corr[1] = C.iat_corr[2] = C.iat_corr[3] = C.iat_corr[4] = 1.0f;
    CHECK(ce_bx_open_loop(&B, &in, &v));
    FLT_EQ(v, 40.0f);                                 /* 30 + 10 */

    /* closed loop target: Lua multiplier and adder, CLT adder, IAT adder */
    C.closed_loop = 1;
    in.intent_ok = 1;
    in.intent = 45.0f;
    B.lua_target_mult = 2.0f;
    B.lua_target_add = 3.0f;
    for (i = 0; i < CE_BX_CURVE; i++) {
        C.clt_add[i] = 5.0f;
        C.iat_add[i] = 1.0f;
    }
    CHECK(ce_bx_setpoint(&B, &in, &v));
    FLT_EQ(v, 45.0f * 2.0f + 3.0f + 5.0f + 1.0f);
    in.iat_ok = 0;
    CHECK(ce_bx_setpoint(&B, &in, &v));
    FLT_EQ(v, 45.0f * 2.0f + 3.0f + 5.0f);
    in.clt_ok = 0;
    in.iat_ok = 1;
    CHECK(ce_bx_setpoint(&B, &in, &v));
    FLT_EQ(v, 45.0f * 2.0f + 3.0f + 1.0f);
    ce_bx_reset_lua(&B);
    FLT_EQ(B.lua_target_mult, 1.0f);
}

/* onFastCallback: the minimum rpm/TPS/MAP gates give the safe duty, else open + closed loop */
static void fast_tests(void)
{
    ce_bx_in in;
    float d;

    identity_tables(&C);
    C.enabled = 1;
    C.closed_loop = 0;
    C.safe_duty = 7.0f;
    C.min_rpm = 2000.0f;
    C.min_tps = 30.0f;
    C.min_map = 110.0f;
    ce_bx_init(&B, &C);
    in_clear(&in);
    in.rpm = 3000.0f; in.tps1 = 50.0f; in.map_ok = 1; in.map = 150.0f;
    in.ol_ok = 1; in.ol_axis = 50.0f;
    d = ce_bx_fast(&B, &in);
    FLT_EQ(d, 50.0f);
    CHECK(B.is_boost_controlled);
    in.rpm = 1000.0f;
    d = ce_bx_fast(&B, &in);
    FLT_EQ(d, 7.0f);                                  /* rpm too low: the safe duty */
    CHECK(B.rpm_too_low);
    in.rpm = 3000.0f;
    in.tps1 = 10.0f;
    FLT_EQ(ce_bx_fast(&B, &in), 7.0f);
    CHECK(B.tps_too_low);
    in.tps1 = 50.0f;
    in.map = 100.0f;
    FLT_EQ(ce_bx_fast(&B, &in), 7.0f);
    CHECK(B.map_too_low);
    in.map = 150.0f;
    in.ol_ok = 0;                                     /* invalid axis: unexpected -> safe duty */
    FLT_EQ(ce_bx_fast(&B, &in), 7.0f);
    /* closed loop: P only, error 20 kPa */
    C.closed_loop = 1;
    C.cl_wrap = 0;                                    /* -80 would wrap in rusEFI's int8 channel */
    C.pid.p = 1.0f; C.pid.i = 0.0f; C.pid.d = 0.0f;
    C.pid.min_v = -100.0f; C.pid.max_v = 100.0f;
    C.min_cl_map = 100.0f;
    in.ol_ok = 1; in.ol_axis = 20.0f;
    in.intent_ok = 1; in.intent = 45.0f;             /* target 45 */
    in.map = 125.0f;                                  /* actual 125 > target 45: -80 */
    FLT_EQ(ce_bx_fast(&B, &in), 0.0f);                /* 20 - 80 = -60 -> clamped to 0 */
    in.map = 112.0f;
    FLT_EQ(ce_bx_fast(&B, &in), 0.0f);                /* 20 + (45 - 112) = -47 -> 0 */
}

void test_boostx(void)
{
    rusefi_tests();
    closed_loop_tests();
    output_tests();
    extras();
    fast_tests();
}
