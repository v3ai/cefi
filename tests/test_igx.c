/* test_igx.c - rusEFI's ignition logic (ce_igx) against the values of rusEFI's
 * unit_tests/tests/ignition_injection/test_ignition_state.cpp, test_multispark.cpp
 * (the count tests), controllers/algo/rotational_idle/test_rotational_idle.cpp and
 * test_ignition_scheduling.cpp (CylinderTimingTrim) at 4185dc5; then the parts those
 * tests do not reach (corrections, launch retard, wrapping, latency, trailing spark).
 * The spark scheduling tests (restrikes on the coil pins) belong to the scheduler. */
#include <string.h>
#include "t.h"
#include "ce_igx.h"
#include "fx_ignidle.h"

static ce_igx_cfg C;
static ce_igx G;

static void whole_table(float v)
{
    int i;
    for (i = 0; i < CE_IGX_N * CE_IGX_N; i++)
        C.table[i] = v;
}

static void fresh(void)
{
    ce_igx_defaults(&C);
    whole_table(10.0f);
    fxw_igx_init(&G, &C);
}

static void in_clear(fx_igx_in *in)
{
    int i;
    in->rpm = 4500.0f;
    in->load = 50.0f;
    in->cranking = 0;
    in->min_cranking_rpm = 0.0f;
    in->clt_ok = 1; in->clt = 35.0f;
    in->iat_ok = 0; in->iat = 0.0f;
    in->battery_v = 12.0f;
    in->tps_ok = 0; in->tps = 0.0f;
    in->idle_idling_or_taper = in->idle_coasting_adv = 0;
    in->timing_pid_corr = 0.0f;
    in->dfco_retard = in->burst_knock_retard = in->rolling_launch_retard = 0.0f;
    in->vvl_modifier = 0.0f;
    in->vss = 50.0f; in->wheel_slip = 0.0f;
    in->t2_pin_active = 0; in->t2_param_ok = 0; in->t2_param = 0.0f;
    for (i = 0; i < CE_IGX_BLENDS; i++) {
        in->blend_param_ok[i] = in->blend_yo_ok[i] = 0;
        in->blend_param[i] = in->blend_yo[i] = 0.0f;
    }
    in->als_cond = 0; in->throttle_intent = 0.0f;
    in->pre_launch = in->launch_cond = 0;
    in->flat_shift = 0; in->flat_shift_retard = 0.0f;
    in->nitrous_cond = 0;
    in->lua_mult = 1.0f; in->lua_add = 0.0f;
    in->one_degree_us = 0.0f;
    in->engine_cycle = 720.0f;
}

static void running_advance(void)
{
    fx_igx_in in;
    float v;
    int i;

    /* getRunningAdvanceSimple */
    fresh();
    in_clear(&in);
    in.load = 0.0f;
    in.load = 50.0f;
    {
        /* an invalid (NaN) load returns no advance (where float and p_u32 are both 4 bytes) */
        p_u32 nan_bits = 0x7FC00000UL;
        float nan_f = 0.0f;
        if (sizeof(float) == 4 && sizeof(p_u32) == 4) {
            memcpy(&nan_f, &nan_bits, 4);
            in.load = nan_f;
            CHECK(!fxw_igx_running_advance(&G, &in, &v));
            FLT_EQ(fxw_igx_get_advance(&G, &in), 0.0f);          /* getAdvance: 0 for a NaN load */
        }
        in.load = 50.0f;
    }
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f, 0.01f);

    /* getRunningAdvanceIdleTable */
    fresh();
    in_clear(&in);
    in.rpm = 900.0f;
    in.load = 30.0f;
    C.use_separate_idle = 1;
    C.idle_tps_threshold = 2.0f;
    for (i = 0; i < CE_IGX_IDLE_N; i++)
        C.idle_adv[i] = 5.0f;
    in.idle_idling_or_taper = 1;
    in.tps_ok = 0;                                    /* no TPS === running advance */
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f, 0.01f);
    in.tps_ok = 1;
    in.tps = 0.001f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 5.0f, 0.01f);
    in.tps = 1.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 5.0f, 0.01f);
    in.tps = 1.5f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 7.5f, 0.01f);
    in.tps = 2.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f, 0.01f);
    /* tsAdvanceIndicators */
    in.tps = 0.001f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 5.0f, 0.01f);
    EQ(G.rpm_dot, -1);
    FLT_EQ(G.load_dot, -1.0f);
    EQ(G.rpm_idle_dot, 900);
    in.idle_idling_or_taper = 0;
    in.tps = 2.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f, 0.01f);
    EQ(G.rpm_dot, 900);
    FLT_EQ(G.load_dot, 30.0f);
    EQ(G.rpm_idle_dot, -1);
    /* coasting uses the idle table too (useIdleAdvanceWhileCoasting) */
    in.idle_coasting_adv = 1;
    in.tps = 0.001f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 5.0f, 0.01f);

    /* getRunningAdvanceTractionDrop: -15 at the first cells, +15 at the last two */
    fresh();
    in_clear(&in);
    C.torque_reduction_enabled = 1;
    for (i = 0; i < CE_IGX_TC_N * CE_IGX_TC_N; i++)
        C.tc_timing[i] = 0.0f;
    C.tc_timing[0] = -15.0f;
    C.tc_timing[1] = -15.0f;
    C.tc_timing[(CE_IGX_TC_N - 2) * CE_IGX_TC_N + (CE_IGX_TC_N - 2)] = 15.0f;
    C.tc_timing[(CE_IGX_TC_N - 1) * CE_IGX_TC_N + (CE_IGX_TC_N - 1)] = 15.0f;
    C.tc_speed_bins[0] = 10.0f; C.tc_speed_bins[1] = 20.0f; C.tc_speed_bins[2] = 40.0f;
    C.tc_speed_bins[3] = 60.0f; C.tc_speed_bins[4] = 90.0f; C.tc_speed_bins[5] = 120.0f;
    C.tc_slip_bins[0] = 0.0f; C.tc_slip_bins[1] = 0.2f; C.tc_slip_bins[2] = 0.4f;
    C.tc_slip_bins[3] = 0.6f; C.tc_slip_bins[4] = 0.9f; C.tc_slip_bins[5] = 1.2f;
    in.vss = 10.0f;
    in.wheel_slip = 0.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, -5.0f, 0.01f);
    in.vss = 120.0f;
    in.wheel_slip = 1.2f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 25.0f, 0.01f);

    /* getRunningAdvanceTractionSparkSkip */
    fresh();
    in_clear(&in);
    for (i = 0; i < CE_IGX_TC_N * CE_IGX_TC_N; i++)
        C.tc_skip[i] = 5.0f;
    C.tc_skip[0] = 0.0f;
    C.tc_skip[1] = 0.0f;
    C.tc_skip[(CE_IGX_TC_N - 2) * CE_IGX_TC_N + (CE_IGX_TC_N - 2)] = 50.0f;
    C.tc_skip[(CE_IGX_TC_N - 1) * CE_IGX_TC_N + (CE_IGX_TC_N - 1)] = 50.0f;
    for (i = 0; i < CE_IGX_TC_N; i++) {
        C.tc_speed_bins[i] = 10.0f + (float)i * 22.0f;
        C.tc_slip_bins[i] = (float)i * 0.24f;
    }
    in.vss = 10.0f;
    in.wheel_slip = 0.0f;
    (void)fxw_igx_running_advance(&G, &in, &v);
    FLT_NEAR(G.traction_skip, 0.0f, 0.01f);
    in.vss = 120.0f;
    in.wheel_slip = 1.2f;
    (void)fxw_igx_running_advance(&G, &in, &v);
    FLT_NEAR(G.traction_skip, 50.0f, 0.01f);
}

static void second_table(void)
{
    fx_igx_in in;
    float v;
    int i;

    /* secondIgnitionTablePin */
    fresh();
    in_clear(&in);
    for (i = 0; i < CE_IGX_N * CE_IGX_N; i++)
        C.t2_table[i] = 30.0f;
    in.vss = 0.0f;
    in.t2_pin_active = 1;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 30.0f, 0.01f);
    CHECK(G.second_table_active);
    in.t2_pin_active = 0;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f, 0.01f);
    CHECK(!G.second_table_active);

    /* secondIgnitionTableBlend: TPS controls the blend 0..100 % */
    C.t2_blend_on = 1;
    for (i = 0; i < CE_BLEND_FACTOR; i++) {
        C.t2_blend_bins[i] = (float)i * 100.0f / 7.0f;    /* setLinearCurve(0, 100, 1) rounded */
        C.t2_blend_values[i] = (float)i * 100.0f / 7.0f;
    }
    in.t2_param_ok = 1;
    in.t2_param = 0.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f, 0.01f);
    in.t2_param = 50.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 20.0f, 0.01f);
    in.t2_param = 100.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 30.0f, 0.01f);
    /* the pin takes priority over the blend */
    in.t2_param = 0.0f;
    in.t2_pin_active = 1;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 30.0f, 0.01f);
    /* a failed blend input leaves the primary value, and the second table is not active (port-fuel2 info.active) */
    in.t2_pin_active = 0;
    in.t2_param = 100.0f;
    in.t2_param_ok = 0;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f, 0.01f);
    CHECK(!G.second_table_active);
}

static void cranking(void)
{
    fx_igx_in in;
    float v;

    /* testCrankingAdvance: at the minimum cranking rpm the cranking angle (6) is used */
    fresh();
    in_clear(&in);
    in.rpm = 100.0f;
    in.load = 10.0f;
    in.vss = 0.0f;
    in.min_cranking_rpm = 100.0f;
    in.cranking = 1;
    CHECK(fxw_igx_cranking_advance(&G, &in, &v));
    FLT_NEAR(v, 6.0f, 0.01f);
    in.min_cranking_rpm = 110.0f;
    in.rpm = 110.0f;
    CHECK(fxw_igx_cranking_advance(&G, &in, &v));
    FLT_NEAR(v, 6.0f, 0.01f);
    /* halfway to the cranking rpm (550): halfway to the running angle 10 */
    in.min_cranking_rpm = 100.0f;
    in.rpm = 325.0f;
    CHECK(fxw_igx_cranking_advance(&G, &in, &v));
    FLT_NEAR(v, 8.0f, 0.01f);
    /* the cranking table */
    C.use_separate_cranking = 1;
    C.crank_bins[0] = 0.0f; C.crank_bins[1] = 200.0f; C.crank_bins[2] = 400.0f; C.crank_bins[3] = 600.0f;
    C.crank_adv[0] = 5.0f; C.crank_adv[1] = 7.0f; C.crank_adv[2] = 9.0f; C.crank_adv[3] = 11.0f;
    in.rpm = 300.0f;
    CHECK(fxw_igx_cranking_advance(&G, &in, &v));
    FLT_NEAR(v, 8.0f, 0.01f);
}

static void dwell(void)
{
    fx_igx_in in;
    int i;

    /* getSparkDwellTableAndVoltageCorrection */
    fresh();
    in_clear(&in);
    for (i = 0; i < CE_IGX_DWELL_N; i++) {
        C.dwell_rpm_bins[i] = 1000.0f * (float)i;
        C.dwell_values[i] = 2.0f + (float)i;
        C.dwell_volt_bins[i] = 8.0f + (float)i;
        C.dwell_volt_values[i] = 0.8f + 0.1f * (float)i;
    }
    in.rpm = 3000.0f;
    in.battery_v = 11.0f;
    fxw_igx_update_dwell(&G, &in, 0);
    FLT_NEAR(G.spark_dwell, 5.5f, 0.01f);
    for (i = 0; i < CE_IGX_DWELL_N; i++)
        C.dwell_volt_values[i] = 0.0f;               /* all zero: no correction (1x) */
    fxw_igx_update_dwell(&G, &in, 0);
    FLT_NEAR(G.spark_dwell, 5.0f, 0.01f);
    /* duty mode: 50 % of the interval between sparks; 3000 rpm = 40 ms per cycle,
       wasted spark = 2 sparks -> 20 ms, 50 % = 10 ms; the battery is ignored */
    C.sparks_per_cycle = 2.0f;
    C.dwell_duty_mode = 1;
    C.dwell_duty_percent = 50.0f;
    fxw_igx_update_dwell(&G, &in, 0);
    FLT_NEAR(G.spark_dwell, 10.0f, 0.01f);
    in.battery_v = 8.0f;
    fxw_igx_update_dwell(&G, &in, 0);
    FLT_NEAR(G.spark_dwell, 10.0f, 0.01f);
    /* cranking dwell wins over everything; the angle is dwell / (ms per degree) */
    C.dwell_cranking_ms = 6.0f;
    fxw_igx_update_dwell(&G, &in, 1);
    FLT_NEAR(G.spark_dwell, 6.0f, 0.01f);
    FLT_NEAR(G.dwell_angle, 6.0f / (1000.0f * 60.0f / 360.0f / 3000.0f), 0.01f);
    /* invalid: a zero dwell */
    C.dwell_duty_mode = 0;
    for (i = 0; i < CE_IGX_DWELL_N; i++)
        C.dwell_values[i] = 0.0f;
    fxw_igx_update_dwell(&G, &in, 0);
    FLT_EQ(G.spark_dwell, 0.0f);
}

static void multispark(void)
{
    ce_igx_defaults(&C);
    fxw_igx_init(&G, &C);
    /* DefaultConfiguration */
    EQ(fxw_igx_multispark_count(&G, 0.0f), 0);
    EQ(fxw_igx_multispark_count(&G, 100.0f), 0);
    EQ(fxw_igx_multispark_count(&G, 1000.0f), 0);
    EQ(fxw_igx_multispark_count(&G, 5000.0f), 0);
    EQ(fxw_igx_multispark_count(&G, 50000.0f), 0);
    /* multisparkCfg(): 45 degrees, 10 extra, 3 ms period (2 ms dwell + 1 ms spark) */
    C.multispark_enable = 1;
    C.multispark_max_angle = 45.0f;
    C.multispark_max_extra = 5.0f;       /* rusEFI's test uses 10; multisparkMaxExtraSparkCount is limited to 1..5 (the tune keeps every field in its limits) */
    C.multispark_dwell_ms = 2.0f;
    C.multispark_duration_ms = 1.0f;
    /* EnabledNoMaxRpm */
    C.multispark_max_rpm = 12500.0f;
    EQ(fxw_igx_multispark_count(&G, 0.0f), 0);
    EQ(fxw_igx_multispark_count(&G, 150.0f), 5);
    EQ(fxw_igx_multispark_count(&G, 250.0f), 5);
    EQ(fxw_igx_multispark_count(&G, 550.0f), 4);
    EQ(fxw_igx_multispark_count(&G, 800.0f), 3);
    EQ(fxw_igx_multispark_count(&G, 900.0f), 2);
    EQ(fxw_igx_multispark_count(&G, 1500.0f), 1);
    EQ(fxw_igx_multispark_count(&G, 2499.0f), 1);
    EQ(fxw_igx_multispark_count(&G, 2501.0f), 0);
    EQ(fxw_igx_multispark_count(&G, 5000.0f), 0);
    EQ(fxw_igx_multispark_count(&G, 50000.0f), 0);
    /* RpmLimit */
    C.multispark_max_rpm = 800.0f;
    EQ(fxw_igx_multispark_count(&G, 795.0f), 3);
    EQ(fxw_igx_multispark_count(&G, 805.0f), 0);
    FLT_EQ(G.ms_delay_us, 1000.0f);
    FLT_EQ(G.ms_dwell_us, 2000.0f);
    /* the IntegratedCoilRestrikes numbers: 60 deg at 600 rpm fits 11 restrikes of 1.5 ms,
       capped at 3 */
    C.multispark_max_angle = 60.0f;
    C.multispark_max_rpm = 3000.0f;
    C.multispark_duration_ms = 0.5f;
    C.multispark_dwell_ms = 1.0f;
    C.multispark_max_extra = 3.0f;
    EQ(fxw_igx_multispark_count(&G, 600.0f), 3);
}

static void rotational_idle(void)
{
    ce_ri_cfg *r;
    int i;

    /* disabledFeature */
    fresh();
    r = &C.rot_idle;
    r->enabled = 0;
    r->max_tps = 5.0f;
    r->auto_engage_clt = 80.0f;
    CHECK(!fxw_ri_engage(&G, 90.0f, 0.0f));

    /* autoEngageByClt */
    r->enabled = 1;
    r->auto_engage_clt_enable = 1;
    CHECK(!fxw_ri_engage(&G, 70.0f, 0.0f));
    CHECK(fxw_ri_engage(&G, 85.0f, 0.0f));
    r->auto_engage_clt_enable = 0;

    /* autoEngageByTps */
    r->auto_engage = 1;
    CHECK(!fxw_ri_engage(&G, 0.0f, 10.0f));
    CHECK(fxw_ri_engage(&G, 0.0f, 3.0f));
    CHECK(fxw_ri_engage(&G, 0.0f, 5.0f));

    /* shouldSkipSpark */
    fresh();
    r = &C.rot_idle;
    r->enabled = 0;
    CHECK(!fxw_ri_skip_spark(&G, 0.0f, 3.0f));
    fresh();
    r = &C.rot_idle;
    r->enabled = 1; r->auto_engage = 1; r->max_tps = 5.0f;
    r->cut_mode = CE_RI_SPARK;
    CHECK(!fxw_ri_skip_spark(&G, 0.0f, 3.0f));         /* acc_max = 0: always fire */
    fresh();
    r = &C.rot_idle;
    r->enabled = 1; r->auto_engage = 1; r->max_tps = 5.0f;
    r->acc_max[0] = 2; r->acc_adder[0] = 1;
    r->cut_mode = CE_RI_FUEL;
    CHECK(!fxw_ri_skip_spark(&G, 0.0f, 3.0f));         /* fuel mode never skips spark */
    CHECK(!fxw_ri_skip_spark(&G, 0.0f, 3.0f));
    fresh();
    r = &C.rot_idle;
    r->enabled = 1; r->auto_engage = 1; r->max_tps = 5.0f;
    r->cut_mode = CE_RI_SPARK;
    r->acc_max[0] = 2; r->acc_adder[0] = 1; r->acc_offset[0] = 0;
    CHECK(fxw_ri_skip_spark(&G, 0.0f, 3.0f));          /* counter 1: skip */
    CHECK(!fxw_ri_skip_spark(&G, 0.0f, 3.0f));
    CHECK(fxw_ri_skip_spark(&G, 0.0f, 3.0f));
    CHECK(!fxw_ri_skip_spark(&G, 0.0f, 3.0f));
    fresh();
    r = &C.rot_idle;
    r->enabled = 1; r->auto_engage = 1; r->max_tps = 5.0f;
    r->cut_mode = CE_RI_BOTH;
    r->acc_max[0] = 2; r->acc_adder[0] = 1;
    CHECK(fxw_ri_skip_spark(&G, 0.0f, 3.0f));
    CHECK(!fxw_ri_skip_spark(&G, 0.0f, 3.0f));
    fresh();                                          /* adder = 0: never skips */
    r = &C.rot_idle;
    r->enabled = 1; r->auto_engage = 1; r->max_tps = 5.0f;
    r->cut_mode = CE_RI_SPARK;
    r->acc_max[0] = 2; r->acc_adder[0] = 0;
    for (i = 0; i < 3; i++)
        CHECK(!fxw_ri_skip_spark(&G, 0.0f, 3.0f));

    /* diagnosticFlags */
    fresh();
    r = &C.rot_idle;
    r->enabled = 1;
    CHECK(!fxw_ri_engage(&G, 0.0f, 0.0f));
    CHECK(!G.ri_tps_too_high);
    CHECK(!G.ri_too_low_clt);
    r->auto_engage_clt_enable = 1;
    r->auto_engage_clt = 80.0f;
    CHECK(!fxw_ri_engage(&G, 60.0f, 0.0f));
    CHECK(G.ri_too_low_clt);
    CHECK(!G.ri_tps_too_high);
    CHECK(fxw_ri_engage(&G, 90.0f, 0.0f));
    CHECK(!G.ri_too_low_clt);
    r->auto_engage_clt_enable = 0;
    r->auto_engage = 1;
    r->max_tps = 5.0f;
    CHECK(!fxw_ri_engage(&G, 90.0f, 20.0f));
    CHECK(!G.ri_too_low_clt);
    CHECK(G.ri_tps_too_high);
    CHECK(fxw_ri_engage(&G, 90.0f, 3.0f));
    CHECK(!G.ri_tps_too_high);

    /* shouldSkipFuel: the counter advances even when not engaged */
    fresh();
    r = &C.rot_idle;
    r->enabled = 1; r->auto_engage = 1; r->max_tps = 5.0f;
    r->cut_mode = CE_RI_SPARK;
    r->acc_max[0] = 2; r->acc_adder[0] = 1;
    CHECK(!fxw_ri_skip_fuel(&G, 0.0f, 3.0f));          /* spark mode never skips fuel */
    CHECK(!fxw_ri_skip_fuel(&G, 0.0f, 3.0f));
    fresh();
    r = &C.rot_idle;
    r->enabled = 1; r->auto_engage = 1; r->max_tps = 5.0f;
    r->cut_mode = CE_RI_FUEL;
    r->acc_max[0] = 2; r->acc_adder[0] = 1;
    CHECK(fxw_ri_skip_fuel(&G, 0.0f, 3.0f));
    CHECK(!fxw_ri_skip_fuel(&G, 0.0f, 3.0f));
    CHECK(fxw_ri_skip_fuel(&G, 0.0f, 3.0f));
    CHECK(!fxw_ri_skip_fuel(&G, 0.0f, 3.0f));
    fresh();
    r = &C.rot_idle;
    r->enabled = 1; r->auto_engage = 1; r->max_tps = 5.0f;
    r->cut_mode = CE_RI_FUEL;
    r->acc_max[0] = 2; r->acc_adder[0] = 1;
    CHECK(!fxw_ri_skip_fuel(&G, 0.0f, 50.0f));         /* counter 1 consumed, not engaged */
    CHECK(!fxw_ri_skip_fuel(&G, 0.0f, 50.0f));
    CHECK(fxw_ri_skip_fuel(&G, 0.0f, 3.0f));           /* counter 3: skip */
    CHECK(!fxw_ri_skip_fuel(&G, 0.0f, 3.0f));
    r->enabled = 0;
    CHECK(!fxw_ri_skip_fuel(&G, 0.0f, 3.0f));

    /* multipleAccumulators */
    fresh();
    r = &C.rot_idle;
    r->enabled = 1; r->auto_engage = 1; r->max_tps = 5.0f;
    r->cut_mode = CE_RI_SPARK;
    r->acc_max[0] = 2; r->acc_adder[0] = 1; r->acc_offset[0] = 0;
    r->acc_max[1] = 3; r->acc_adder[1] = 1; r->acc_offset[1] = 0;
    CHECK(fxw_ri_skip_spark(&G, 0.0f, 3.0f));          /* counter 1: acc 0 skips */
    CHECK(fxw_ri_skip_spark(&G, 0.0f, 3.0f));          /* 2: acc 1 skips */
    CHECK(fxw_ri_skip_spark(&G, 0.0f, 3.0f));          /* 3: acc 0 skips */
    CHECK(!fxw_ri_skip_spark(&G, 0.0f, 3.0f));         /* 4: both fire */
    CHECK(fxw_ri_skip_spark(&G, 0.0f, 3.0f));          /* 5: both skip */
}

static void extras(void)
{
    fx_igx_in in;
    float v;
    int i, j;

    /* CylinderTimingTrim (rusEFI: base timing 15, trims -4, -2, 2, 4 -> 11, 13, 17, 19) */
    fresh();
    whole_table(15.0f);
    in_clear(&in);
    in.rpm = 3000.0f;
    in.load = 60.0f;
    for (i = 0; i < CE_IGX_TRIM_N * CE_IGX_TRIM_N; i++) {
        C.trim[0][i] = -4.0f;
        C.trim[1][i] = -2.0f;
        C.trim[2][i] = 2.0f;
        C.trim[3][i] = 4.0f;
    }
    {
        float base = fxw_igx_get_advance(&G, &in);   /* the engine's advance before the per-cylinder trim */
        FLT_NEAR(base, 15.0f, 0.0001f);
        FLT_NEAR(base + fxw_igx_cyl_trim(&G, 0, in.rpm, in.load), 11.0f, 0.0001f);
        FLT_NEAR(base + fxw_igx_cyl_trim(&G, 1, in.rpm, in.load), 13.0f, 0.0001f);
        FLT_NEAR(base + fxw_igx_cyl_trim(&G, 2, in.rpm, in.load), 17.0f, 0.0001f);
        FLT_NEAR(base + fxw_igx_cyl_trim(&G, 3, in.rpm, in.load), 19.0f, 0.0001f);
    }
    FLT_EQ(fxw_igx_cyl_trim(&G, 12, 3000.0f, 60.0f), 0.0f);      /* out of range: no trim */

    /* corrections: IAT (load x IAT), CLT (load x CLT), idle timing PID, retards */
    fresh();
    in_clear(&in);
    for (i = 0; i < CE_IGX_IAT_L * CE_IGX_IAT_T; i++)
        C.iat_table[i] = 2.0f;
    for (i = 0; i < CE_IGX_CLT_L * CE_IGX_CLT_T; i++)
        C.clt_table[i] = -1.0f;
    in.iat_ok = 1;
    in.iat = 25.0f;
    in.timing_pid_corr = 0.5f;
    in.dfco_retard = 1.0f;
    in.burst_knock_retard = 0.25f;
    in.rolling_launch_retard = 0.25f;
    FLT_NEAR(fxw_igx_get_advance(&G, &in), 10.0f + 2.0f - 1.0f + 0.5f - 1.0f - 0.25f - 0.25f, 0.0001f);
    FLT_EQ(G.iat_corr, 2.0f);
    FLT_EQ(G.clt_corr, -1.0f);
    in.iat_ok = 0;                                    /* a failed IAT: no correction */
    in.clt_ok = 0;
    FLT_NEAR(fxw_igx_get_advance(&G, &in), 10.0f + 0.5f - 1.0f - 0.25f - 0.25f, 0.0001f);
    /* cranking: no corrections unless enabled */
    in.cranking = 1;
    in.iat_ok = 1;
    in.min_cranking_rpm = 4500.0f;
    FLT_NEAR(fxw_igx_get_advance(&G, &in), 6.0f, 0.0001f);
    C.corrections_for_cranking = 1;
    FLT_NEAR(fxw_igx_get_advance(&G, &in), 6.0f + 2.0f + 0.5f - 1.0f - 0.25f - 0.25f, 0.0001f);
    /* fixed timing: no corrections, cranking or not */
    C.fixed_timing_mode = 1;
    C.fixed_timing = 12.0f;
    FLT_EQ(fxw_igx_get_advance(&G, &in), 12.0f);
    C.fixed_timing_mode = 0;

    /* the Lua multiplier and adder, and the wrap into [0, 720) */
    fresh();
    in_clear(&in);
    in.lua_mult = 2.0f;
    in.lua_add = 3.0f;
    FLT_NEAR(fxw_igx_wrapped_advance(&G, &in), 23.0f, 0.0001f);
    in.lua_mult = 1.0f;
    in.lua_add = 0.0f;
    whole_table(-20.0f);
    FLT_NEAR(fxw_igx_wrapped_advance(&G, &in), 700.0f, 0.0001f);
    whole_table(10.0f);                  /* the main table is -20 .. 60: a value past the cycle comes from Lua's adder */
    in.lua_add = 720.0f;
    FLT_NEAR(fxw_igx_wrapped_advance(&G, &in), 10.0f, 0.0001f);
    in.lua_add = 0.0f;

    /* launch: smooth retard between (launchRpm - window) and (launchRpm - end rpm) */
    fresh();
    in_clear(&in);
    C.launch_enabled = 1;
    C.launch_retard_enabled = 1;
    C.launch_smooth_retard = 1;
    C.launch_timing_retard = -5.0f;
    C.launch_rpm = 4000.0f;
    C.launch_rpm_window = 500.0f;
    C.launch_corrections_end_rpm = 200.0f;
    in.pre_launch = 1;
    in.rpm = 3400.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f, 0.0001f);                      /* below the window: the table */
    in.rpm = 3650.0f;                                 /* half of 3500..3800 */
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 2.5f, 0.0001f);
    in.rpm = 3900.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, -5.0f, 0.0001f);
    in.pre_launch = 0;
    in.launch_cond = 1;
    in.rpm = 1000.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, -5.0f, 0.0001f);
    in.launch_cond = 0;
    C.torque_reduction_enabled = 1;
    in.flat_shift = 1;
    in.flat_shift_retard = -3.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, -3.0f, 0.0001f);
    in.flat_shift = 0;
    C.nitrous_enabled = 1;
    C.nitrous_retard = 4.0f;
    in.nitrous_cond = 1;
    in.vvl_modifier = 1.5f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f - 4.0f + 1.5f, 0.0001f);

    /* ignition blends: 50 % of a table of 8 adds 4 (blend factor 50 %, table 8) */
    fresh();
    in_clear(&in);
    ce_blend_zero(&C.blends[1]);
    C.blends[1].param_on = 1;
    for (i = 0; i < CE_BLEND_N * CE_BLEND_N; i++)
        C.blends[1].table[i] = 8.0f;
    for (j = 0; j < CE_BLEND_FACTOR; j++) {
        C.blends[1].blend_bins[j] = (float)j * 10.0f;
        C.blends[1].blend_values[j] = (float)j * 10.0f;
    }
    in.blend_param_ok[1] = 1;
    in.blend_param[1] = 50.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 14.0f, 0.0001f);
    FLT_EQ(G.blend_bias[1], 50.0f);
    FLT_EQ(G.blend_out[1], 4.0f);

    /* two ignition blends add (the port-fuel2 ce_ign_blends case, 20 + 10 + 2.5 = 32.5 at 2500 rpm / 50: the same
       additions, 10 + 10 + 2.5 here over the primary table's 10) */
    fresh();
    in_clear(&in);
    in.rpm = 2500.0f;
    for (i = 0; i < 2; i++) {
        ce_blend_zero(&C.blends[i]);
        C.blends[i].param_on = 1;
        for (j = 0; j < CE_BLEND_N * CE_BLEND_N; j++)
            C.blends[i].table[j] = i == 0 ? 10.0f : 5.0f;
        for (j = 0; j < CE_BLEND_FACTOR; j++) {
            C.blends[i].blend_bins[j] = (float)j * 100.0f / (float)(CE_BLEND_FACTOR - 1);
            C.blends[i].blend_values[j] = (float)j * 100.0f / (float)(CE_BLEND_FACTOR - 1);
        }
        in.blend_param_ok[i] = 1;
    }
    in.blend_param[0] = 100.0f;
    in.blend_param[1] = 50.0f;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 10.0f + 10.0f + 2.5f, 0.001f);
    FLT_NEAR(G.blend_out[0] + G.blend_out[1], 12.5f, 0.001f);

    /* antilag timing correction */
    fresh();
    in_clear(&in);
    for (i = 0; i < CE_IGX_ALS_N * CE_IGX_ALS_N; i++)
        C.als_table[i] = -6.0f;
    in.als_cond = 1;
    CHECK(fxw_igx_running_advance(&G, &in, &v));
    FLT_NEAR(v, 4.0f, 0.0001f);

    /* spark hardware latency (us -> degrees) and the trailing spark table */
    fresh();
    C.hw_latency_us = 100.0f;
    FLT_NEAR(fxw_igx_hw_latency_angle(&G, 50.0f), 2.0f, 0.0001f);
    FLT_EQ(fxw_igx_hw_latency_angle(&G, 0.0f), 0.0f);
    for (i = 0; i < CE_IGX_TRAIL_N * CE_IGX_TRAIL_N; i++)
        C.trail_table[i] = 7.0f;
    FLT_NEAR(fxw_igx_trailing_angle(&G, 3000.0f, 50.0f, 1), 7.0f, 0.0001f);
    FLT_EQ(fxw_igx_trailing_angle(&G, 3000.0f, 50.0f, 0), 10.0f);
}

/* test_ignition_scheduling.cpp ignition.negativeAdvance (4185dc5): fixed mode, fixedTiming -13,
   rpm 0, load 50: cranking advance DEFAULT_CRANKING_ANGLE 6, corrections 0, wrapped 707 */
static void negative_advance(void)
{
    fx_igx_in in;
    float v;

    ce_igx_defaults(&C);
    FLT_EQ(C.fixed_timing, 0.0f);                 /* rusEFI never sets fixedTiming: TDC */
    C.fixed_timing_mode = 1;
    C.fixed_timing = -10.0f;             /* rusEFI's test uses -13; fixed_adv (page 1, the fixedTiming of the port) is -10 .. 40 */
    fxw_igx_init(&G, &C);
    in_clear(&in);
    in.rpm = 0.0f;
    in.load = 50.0f;
    in.min_cranking_rpm = 0.0f;
    in.cranking = 1;
    CHECK(fxw_igx_cranking_advance(&G, &in, &v));
    FLT_NEAR(v, 6.0f, 0.0001f);
    in.cranking = 0;
    FLT_EQ(fxw_igx_advance_corrections(&G, &in), 0.0f);
    FLT_NEAR(fxw_igx_get_advance(&G, &in), -10.0f, 0.0001f);
    FLT_NEAR(fxw_igx_wrapped_advance(&G, &in), 710.0f, 0.0001f);
}

/* defaults review fixes: axes as rusEFI's setLinearCurve / setRpmTableBin, and the default
   timing table in rusEFI's interpolateMsg a*x+b form (cells printed from the same
   arithmetic as buildTimingMap(35); the first row's rpm 2000 cell is 29.9, not 29.8) */
static void defaults_check(void)
{
    static const float slip[CE_IGX_TC_N] = { 0.9f, 0.95f, 1.0f, 1.1f, 1.15f, 1.2f };
    static const float speed[CE_IGX_TC_N] = { 10.0f, 30.0f, 55.0f, 75.0f, 100.0f, 120.0f };
    int i;
    ce_igx_defaults(&C);
    for (i = 0; i < CE_IGX_TC_N; i++) {
        FLT_NEAR(C.tc_slip_bins[i], slip[i], 0.0001f);
        FLT_EQ(C.tc_speed_bins[i], speed[i]);
    }
    FLT_EQ(C.als_load_bins[0], 2.0f);
    FLT_EQ(C.als_load_bins[3], 10.0f);
    FLT_EQ(C.als_rpm_bins[3], 7000.0f);
    FLT_EQ(C.rpm_bins[5], 2000.0f);
    FLT_EQ(C.table[0 * CE_IGX_N + 5], 29.9f);
}

void test_igx(void)
{
    negative_advance();
    defaults_check();
    running_advance();
    second_table();
    cranking();
    dwell();
    multispark();
    rotational_idle();
    extras();
}
