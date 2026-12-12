/* test_idlex.c - rusEFI's idle controller (ce_idlex) against the values of rusEFI's
 * unit_tests/tests/test_idle_controller.cpp at 4185dc5 (group idle_v2). Tests that mock
 * IdleController's own methods (StrictMock) are run through the real methods with the
 * tune set so they return the mocked numbers; the fan-control test (unassignedFan...) is
 * the caller's (the relays arrive as flags). */
#include "t.h"
#include "ce_idlex.h"
#include "fx_ignidle.h"

static ce_ix_cfg C;
static ce_ix X;

static void fresh(void)
{
    ce_ix_defaults(&C);
    fxw_ix_init(&X, &C);
}

static void set_all(float *a, int n, float v)
{
    int i;
    for (i = 0; i < n; i++)
        a[i] = v;
}

static ce_ix_target tgt(float t, float entry, float exit_rpm)
{
    ce_ix_target r;
    r.closed_loop = t;
    r.entry_rpm = entry;
    r.exit_rpm = exit_rpm;
    return r;
}

static void pid_set(ce_fpid_cfg *p, float pf, float i, float d, float period, float mn, float mx)
{
    p->p = pf; p->i = i; p->d = d; p->offset = 0.0f; p->period_ms = period; p->min_v = mn; p->max_v = mx;
}

static void timing_pid(void)
{
    fresh();
    C.use_timing_pid = 1;
    C.timing_pid.p = 0.1f;
    C.timing_pid.min_v = -10.0f;
    C.timing_pid.max_v = 10.0f;
    C.timing_soft_entry = 0.0f;
    fxw_ix_init(&X, &C);
    FLT_EQ(fxw_ix_timing_adjust(&X, 1050.0f, 1000.0f, CE_IX_CRANKING), 0.0f);
    FLT_EQ(fxw_ix_timing_adjust(&X, 1050.0f, 1000.0f, CE_IX_COASTING), 0.0f);
    FLT_EQ(fxw_ix_timing_adjust(&X, 1050.0f, 1000.0f, CE_IX_RUNNING), 0.0f);
    FLT_EQ(fxw_ix_timing_adjust(&X, 1050.0f, 1000.0f, CE_IX_IDLING), -5.0f);
    C.use_timing_pid = 0;
    FLT_EQ(fxw_ix_timing_adjust(&X, 1050.0f, 1000.0f, CE_IX_IDLING), 0.0f);
    C.use_timing_pid = 1;
    FLT_EQ(fxw_ix_timing_adjust(&X, 950.0f, 1000.0f, CE_IX_IDLING), 5.0f);
    FLT_EQ(fxw_ix_timing_adjust(&X, 975.0f, 1000.0f, CE_IX_IDLING), 2.5f);
    FLT_EQ(fxw_ix_timing_adjust(&X, 1000.0f, 1000.0f, CE_IX_IDLING), 0.0f);
    FLT_EQ(fxw_ix_timing_adjust(&X, 1025.0f, 1000.0f, CE_IX_IDLING), -2.5f);
    FLT_EQ(fxw_ix_timing_adjust(&X, 1050.0f, 1000.0f, CE_IX_IDLING), -5.0f);
}

static void target_rpm(void)
{
    ce_ix_target t;
    int i;
    fresh();
    for (i = 0; i < CE_IX_CLT; i++) {
        C.clt_idle_rpm_bins[i] = (float)i * 10.0f;
        C.clt_idle_rpm[i] = (float)i * 100.0f;
    }
    C.rpm_upper_limit = 50.0f;
    t = fxw_ix_get_target(&X, 10.0f);
    FLT_EQ(t.closed_loop, 100.0f); FLT_EQ(t.entry_rpm, 150.0f); FLT_EQ(t.exit_rpm, 175.0f);
    t = fxw_ix_get_target(&X, 50.0f);
    FLT_EQ(t.closed_loop, 500.0f); FLT_EQ(t.entry_rpm, 550.0f); FLT_EQ(t.exit_rpm, 575.0f);
    C.rpm_upper_limit = 73.0f;
    t = fxw_ix_get_target(&X, 10.0f);
    FLT_EQ(t.closed_loop, 100.0f); FLT_EQ(t.entry_rpm, 173.0f); FLT_EQ(t.exit_rpm, 209.5f);
    t = fxw_ix_get_target(&X, 50.0f);
    FLT_EQ(t.closed_loop, 500.0f); FLT_EQ(t.entry_rpm, 573.0f); FLT_EQ(t.exit_rpm, 609.5f);
    /* the A/C target replaces the CLT one when higher */
    C.ac_idle_rpm_target = 900.0f;
    X.env.ac_button = 1;
    t = fxw_ix_get_target(&X, 50.0f);
    FLT_EQ(t.closed_loop, 900.0f);
    EQ(X.target_rpm_ac, 900);
    EQ(X.target_rpm_by_clt, 500);
}

static void determine_phase(void)
{
    ce_ix_target ti = tgt(9999.0f, 1100.0f, 1100.0f);   /* the closed loop target is ignored */
    fresh();
    C.tps_threshold = 5.0f;
    C.max_vss = 10.0f;
    X.env.running = 0;
    EQ(fxw_ix_phase(&X, 0.0f, ti, 0, 0.0f, 0.0f, 10.0f), CE_IX_CRANKING);
    X.env.running = 1;
    EQ(fxw_ix_phase(&X, 1000.0f, ti, 0, 0.0f, 0.0f, 10.0f), CE_IX_RUNNING);      /* TPS invalid */
    EQ(fxw_ix_phase(&X, 1000.0f, ti, 1, 0.0f, 0.0f, 10.0f), CE_IX_IDLING);
    EQ(fxw_ix_phase(&X, 1000.0f, ti, 1, 0.0f, 25.0f, 10.0f), CE_IX_RUNNING);     /* too fast */
    EQ(fxw_ix_phase(&X, 1000.0f, ti, 1, 0.0f, 0.0f, 0.5f), CE_IX_TAPER_PH);
    EQ(fxw_ix_phase(&X, 1000.0f, ti, 1, 10.0f, 0.0f, 10.0f), CE_IX_RUNNING);     /* TPS above */
    EQ(fxw_ix_phase(&X, 1099.0f, ti, 1, 0.0f, 0.0f, 10.0f), CE_IX_IDLING);
    EQ(fxw_ix_phase(&X, 1101.0f, ti, 1, 10.0f, 0.0f, 10.0f), CE_IX_RUNNING);
    EQ(fxw_ix_phase(&X, 1101.0f, ti, 1, 0.0f, 0.0f, 10.0f), CE_IX_COASTING);
    EQ(fxw_ix_phase(&X, 5000.0f, ti, 1, 0.0f, 0.0f, 10.0f), CE_IX_COASTING);
}

static void clutch(void)
{
    static const float rpms[4] = { 2500.0f, 1700.0f, 1700.0f, 1500.0f };
    ce_ix_target target;
    int i, phase;
    float v;

    /* clutchDisengagedAllowsHighRpmIdleCorrection */
    fresh();
    X.env.clutch_down = 1;
    X.env.running = 1;
    set_all(C.clt_idle_rpm, CE_IX_CLT, 1060.0f);
    C.rpm_upper_limit = 350.0f;
    C.tps_threshold = 2.0f;
    C.max_vss = 10.0f;
    C.return_target_ramp = 0;
    C.dead_zone = 50.0f;
    pid_set(&C.rpm_pid, 0.005f, 0.0f, 0.0f, 0.0f, -20.0f, 100.0f);
    C.use_timing_pid = 1;
    C.timing_soft_entry = 0.0f;
    pid_set(&C.timing_pid, 0.005f, 0.0f, 0.0f, 0.0f, -6.0f, 6.0f);
    fxw_ix_init(&X, &C);
    X.env.clutch_down = 1;
    X.env.running = 1;
    target = fxw_ix_get_target(&X, 80.0f);
    FLT_EQ(target.closed_loop, 1060.0f); FLT_EQ(target.entry_rpm, 1410.0f); FLT_EQ(target.exit_rpm, 1585.0f);
    X.env.now_us = 1000000u;
    for (i = 0; i < 4; i++) {
        phase = fxw_ix_phase(&X, rpms[i], target, 1, 0.0f, 0.0f, 1.0f);
        EQ(phase, CE_IX_IDLING);
        CHECK(fxw_ix_closed_loop(&X, phase, 0.0f, rpms[i], target.closed_loop, 0.0f) < 0.0f);
        CHECK(fxw_ix_timing_adjust(&X, rpms[i], target.closed_loop, phase) < 0.0f);
        X.env.now_us += 1000000u;
    }
    X.env.clutch_down = 0;
    phase = fxw_ix_phase(&X, 1500.0f, target, 1, 0.0f, 0.0f, 1.0f);
    EQ(phase, CE_IX_COASTING);
    FLT_EQ(fxw_ix_closed_loop(&X, phase, 0.0f, 1500.0f, target.closed_loop, 0.0f), 0.0f);
    FLT_EQ(fxw_ix_timing_adjust(&X, 1500.0f, target.closed_loop, phase), 0.0f);
    phase = fxw_ix_phase(&X, 1409.0f, target, 1, 0.0f, 0.0f, 1.0f);
    EQ(phase, CE_IX_IDLING);
    (void)fxw_ix_closed_loop(&X, phase, 0.0f, 1409.0f, target.closed_loop, 0.0f);
    (void)fxw_ix_closed_loop(&X, phase, 0.0f, 1409.0f, target.closed_loop, 0.0f);
    X.env.now_us += 1000000u;
    v = fxw_ix_closed_loop(&X, phase, 0.0f, 1409.0f, target.closed_loop, 0.0f);
    CHECK(v < 0.0f);
    CHECK(fxw_ix_timing_adjust(&X, 1409.0f, target.closed_loop, phase) < 0.0f);

    /* clutchDisengagedPhaseGuards */
    fresh();
    C.tps_threshold = 2.0f;
    C.max_vss = 10.0f;
    X.env.clutch_down = 1;
    target = tgt(1060.0f, 1410.0f, 1585.0f);
    X.env.running = 0;
    EQ(fxw_ix_phase(&X, 0.0f, target, 1, 0.0f, 25.0f, 1.0f), CE_IX_CRANKING);
    X.env.running = 1;
    EQ(fxw_ix_phase(&X, 2500.0f, target, 0, 0.0f, 25.0f, 1.0f), CE_IX_RUNNING);
    EQ(fxw_ix_phase(&X, 2500.0f, target, 1, 3.0f, 25.0f, 1.0f), CE_IX_RUNNING);
    EQ(fxw_ix_phase(&X, 2500.0f, target, 1, 0.0f, 25.0f, 0.5f), CE_IX_TAPER_PH);
    EQ(fxw_ix_phase(&X, 2500.0f, target, 1, 0.0f, 25.0f, 1.0f), CE_IX_IDLING);
    X.env.clutch_down = 0;
    EQ(fxw_ix_phase(&X, 2500.0f, target, 1, 0.0f, 25.0f, 1.0f), CE_IX_COASTING);
    EQ(fxw_ix_phase(&X, 1409.0f, target, 1, 0.0f, 25.0f, 1.0f), CE_IX_RUNNING);
    X.env.clutch_down = 1;
    EQ(fxw_ix_phase(&X, 1409.0f, target, 1, 0.0f, 25.0f, 1.0f), CE_IX_IDLING);
    X.env.clutch_down = 0;
    EQ(fxw_ix_phase(&X, 1409.0f, target, 1, 0.0f, 0.0f, 1.0f), CE_IX_IDLING);
}

static void open_loop(void)
{
    int i;

    /* crankingOpenLoop */
    fresh();
    for (i = 0; i < CE_IX_CRANK; i++) {
        C.crank_bins[i] = (float)i * 10.0f;
        C.crank_corr[i] = 50.0f * (float)i * 0.1f;
    }
    FLT_EQ(fxw_ix_cranking_open_loop(&X, 10.0f), 5.0f);
    FLT_EQ(fxw_ix_cranking_open_loop(&X, 50.0f), 25.0f);

    /* runningOpenLoopBasic */
    fresh();
    for (i = 0; i < CE_IX_CORR_CLT; i++) {
        C.corr_clt_bins[i] = (float)i * 10.0f;
        C.corr_table[i] = 50.0f * ((float)i * 0.1f);
        C.corr_table[CE_IX_CORR_CLT + i] = 50.0f * ((float)i * 0.1f);
    }
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 10.0f, 1, 0.0f), 5.0f);
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 50.0f, 1, 0.0f), 25.0f);

    /* runningFanAcBump */
    fresh();
    C.ac_extra_offset = 9.0f;
    C.fan1_extra = 7.0f;
    C.fan2_extra = 3.0f;
    set_all(C.corr_table, CE_IX_CORR_RPM * CE_IX_CORR_CLT, 50.0f);
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 10.0f, 1, 0.0f), 50.0f);
    X.env.ac_button = 1;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_IDLING, 0.0f, 10.0f, 1, 0.0f), 59.0f);
    X.env.ac_button = 0;
    X.env.fan1_on = 1;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_IDLING, 0.0f, 10.0f, 1, 0.0f), 57.0f);
    X.env.fan1_on = 0;
    X.env.fan2_on = 1;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_IDLING, 0.0f, 10.0f, 1, 0.0f), 53.0f);
    X.env.ac_button = 1;
    X.env.fan1_on = 1;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_IDLING, 0.0f, 10.0f, 1, 0.0f), 50.0f + 9.0f + 7.0f + 3.0f);

    /* idleAdderShouldNotAffectNonIdleAreas (#6977) */
    fresh();
    C.ac_extra_offset = 9.0f;
    set_all(C.corr_table, CE_IX_CORR_RPM * CE_IX_CORR_CLT, 50.0f);
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 10.0f, 1, 0.0f), 50.0f);
    X.env.ac_button = 1;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 10.0f, 1, 0.0f), 50.0f);
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_IDLING, 0.0f, 10.0f, 1, 0.0f), 59.0f);

    /* parkNeutralOffset */
    fresh();
    set_all(C.corr_table, CE_IX_CORR_RPM * CE_IX_CORR_CLT, 50.0f);
    set_all(C.crank_corr, CE_IX_CRANK, 30.0f);
    X.park_neutral = 1;
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_IDLING, 800.0f, 80.0f, 1, 0.0f, 1.0f), 50.0f);
    C.park_neutral_offset = -12.5f;
    X.park_neutral = 0;
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_IDLING, 800.0f, 80.0f, 1, 0.0f, 1.0f), 50.0f);
    X.park_neutral = 1;
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_IDLING, 800.0f, 80.0f, 1, 0.0f, 1.0f), 37.5f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_CRANKING, 200.0f, 80.0f, 1, 0.0f, 0.0f), 30.0f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_TAPER_PH, 800.0f, 80.0f, 1, 0.0f, 0.5f), 33.75f);
    C.park_neutral_offset = 7.5f;
    X.lua_add = 2.0f;
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_IDLING, 800.0f, 80.0f, 1, 0.0f, 1.0f), 59.5f);
    C.park_neutral_offset = -100.0f;
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_IDLING, 800.0f, 80.0f, 1, 0.0f, 1.0f), 0.0f);
    C.park_neutral_offset = 100.0f;
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_IDLING, 800.0f, 80.0f, 1, 0.0f, 1.0f), 100.0f);
    X.park_neutral = 0;
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_IDLING, 800.0f, 80.0f, 1, 0.0f, 1.0f), 52.0f);
    X.park_neutral = 1;
    ce_ix_reset_lua(&X);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_IDLING, 800.0f, 80.0f, 1, 0.0f, 1.0f), 50.0f);

    /* runningOpenLoopTpsTaper */
    fresh();
    set_all(C.corr_table, CE_IX_CORR_RPM * CE_IX_CORR_CLT, 0.0f);
    C.iac_by_tps_taper = 50.0f;
    C.tps_threshold = 10.0f;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 0.0f, 1, 0.0f), 0.0f);
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 0.0f, 1, 5.0f), 25.0f);
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 0.0f, 1, 10.0f), 50.0f);
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 0.0f, 1, -5.0f), 0.0f);
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_CRANKING, 0.0f, 0.0f, 1, 20.0f), 50.0f);

    /* runningOpenLoopTpsTaperWithDashpot */
    fresh();
    set_all(C.corr_table, CE_IX_CORR_RPM * CE_IX_CORR_CLT, 0.0f);
    C.iac_by_tps_taper = 50.0f;
    C.tps_threshold = 10.0f;
    C.hold_time = 10.0f;
    C.decay_time = 10.0f;
    X.env.now_us = 5000000u;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_RUNNING, 0.0f, 0.0f, 1, 100.0f), 50.0f);
    X.env.now_us += 10000000u;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_IDLING, 0.0f, 0.0f, 1, 0.0f), 50.0f);
    X.env.now_us += 5000000u;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_IDLING, 0.0f, 0.0f, 1, 0.0f), 25.0f);
    X.env.now_us += 5000000u;
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_IDLING, 0.0f, 0.0f, 1, 0.0f), 0.0f);
    FLT_EQ(fxw_ix_running_open_loop(&X, CE_IX_IDLING, 0.0f, 0.0f, 1, 10.0f), 50.0f);

    /* testOpenLoopCranking: the cranking value, the running one ignored */
    fresh();
    set_all(C.crank_corr, CE_IX_CRANK, 44.0f);
    set_all(C.corr_table, CE_IX_CORR_RPM * CE_IX_CORR_CLT, 12.0f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_CRANKING, 0.0f, 30.0f, 1, 0.0f, 0.0f), 44.0f);

    /* openLoopRunningTaper: cranking 75, running 25 */
    fresh();
    set_all(C.crank_corr, CE_IX_CRANK, 75.0f);
    set_all(C.corr_table, CE_IX_CORR_RPM * CE_IX_CORR_CLT, 25.0f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_RUNNING, 0.0f, 30.0f, 1, 0.0f, 0.0f), 75.0f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_TAPER_PH, 0.0f, 30.0f, 1, 0.0f, 0.0f), 75.0f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_RUNNING, 0.0f, 30.0f, 1, 0.0f, 0.5f), 50.0f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_TAPER_PH, 0.0f, 30.0f, 1, 0.0f, 0.5f), 50.0f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_RUNNING, 0.0f, 30.0f, 1, 0.0f, 1.0f), 25.0f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_TAPER_PH, 0.0f, 30.0f, 1, 0.0f, 2.0f), 25.0f);

    /* getCrankingTaperFraction */
    fresh();
    set_all(C.taper_duration, CE_IX_TAPER, 500.0f);
    X.env.revs_since_start = 0.0f;
    FLT_EQ(fxw_ix_taper_fraction(&X, 50.0f), 0.0f);
    X.env.revs_since_start = 250.0f;
    FLT_EQ(fxw_ix_taper_fraction(&X, 50.0f), 0.5f);
    X.env.revs_since_start = 500.0f;
    FLT_EQ(fxw_ix_taper_fraction(&X, 50.0f), 1.0f);
    X.env.revs_since_start = 1000.0f;
    FLT_EQ(fxw_ix_taper_fraction(&X, 50.0f), 2.0f);

    /* openLoopCoastingTable */
    fresh();
    C.use_table_for_coasting = 1;
    for (i = 0; i < CE_IX_CLT; i++) {
        C.coast_bins[i] = 100.0f * (float)i;
        C.coast_vals[i] = 5.0f * (float)i;
    }
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_COASTING, 800.0f, 0.0f, 1, 0.0f, 2.0f), 40.0f);
    FLT_EQ(fxw_ix_open_loop(&X, CE_IX_COASTING, 1500.0f, 0.0f, 1, 0.0f, 2.0f), 75.0f);
}

static void closed_loop(void)
{
    /* closedLoopBasic */
    fresh();
    pid_set(&C.rpm_pid, 0.5f, 0.0f, 0.0f, 0.0f, -50.0f, 50.0f);
    C.dead_zone = 0.0f;
    (void)fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 900.0f, 900.0f, 0.0f);
    X.env.now_us = 5000000u;
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 950.0f, 900.0f, 0.0f), -25.0f);
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 850.0f, 900.0f, 0.0f), 25.0f);

    /* closedLoopDeadzone */
    fresh();
    pid_set(&C.rpm_pid, 0.5f, 0.0f, 0.0f, 0.0f, -50.0f, 50.0f);
    C.dead_zone = 25.0f;
    (void)fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 900.0f, 900.0f, 0.0f);
    X.env.now_us = 5000000u;
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 950.0f, 900.0f, 0.0f), -25.0f);
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 900.0f, 900.0f, 0.0f), -25.0f);

    /* deadzoneReturnsStaleCorrectionAndPidState: rusEFI pins the stale value */
    fresh();
    pid_set(&C.rpm_pid, 0.01f, 0.0f, 0.0f, 0.0f, -50.0f, 50.0f);
    C.dead_zone = 50.0f;
    C.use_cic = 0;
    C.use_mult_table = 0;
    C.extra_for_low_rpm = 0.0f;
    C.antiwindup_freq = 0.0f;
    C.deriv_filter_loss = 0.0f;
    C.tps_threshold = 2.0f;
    fxw_ix_init(&X, &C);
    (void)fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 940.0f, 1000.0f, 0.0f);
    X.env.now_us = 1000000u;
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 940.0f, 1000.0f, 0.0f), 0.6f);
    CHECK(!X.in_dead_zone);
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 1020.0f, 1000.0f, 0.0f), 0.6f);
    CHECK(X.in_dead_zone);
    CHECK(X.is_closed_loop);
    EQ(X.idle_state, CE_IX_ST_RPM_DEAD_ZONE);
    FLT_EQ(X.pid.prev_err, 60.0f);
    FLT_EQ(X.pid.prev_err * C.rpm_pid.p, 0.6f);
    FLT_EQ(X.pid.i_term, 0.0f);
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 1050.0f, 1000.0f, 0.0f), 0.6f);
    CHECK(X.in_dead_zone);
    FLT_EQ(X.pid.prev_err, 60.0f);
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 1060.0f, 1000.0f, 0.0f), -0.6f);
    CHECK(!X.in_dead_zone);
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 980.0f, 1000.0f, 0.0f), -0.6f);
    CHECK(X.in_dead_zone);
    EQ(X.idle_state, CE_IX_ST_RPM_DEAD_ZONE);
    FLT_EQ(X.pid.prev_err, -60.0f);
    FLT_EQ(X.pid.prev_err * C.rpm_pid.p, -0.6f);

    /* RunningToIdleTransition */
    fresh();
    pid_set(&C.rpm_pid, 0.0040f, 0.0040f, 0.0001f, 0.0f, -50.0f, 50.0f);
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_RUNNING, 0.0f, 950.0f, 1100.0f, 0.0f), 0.0f);
    FLT_EQ(X.pid.d_term, 0.0f);
    FLT_EQ(X.pid.i_term, 0.0f);
    FLT_EQ(X.pid.prev_err * C.rpm_pid.p, 0.0f);
    (void)fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 950.0f, 1100.0f, 0.0f);
    X.env.now_us = 5000000u;
    FLT_NEAR(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 950.0f, 1100.0f, 0.0f), 3.603f, 0.01f);
    FLT_NEAR(X.pid.d_term, 3.0f, 0.01f);
    FLT_NEAR(X.pid.i_term, 0.0f, 0.01f);
    FLT_NEAR(X.pid.prev_err * C.rpm_pid.p, 0.6f, 0.01f);
    FLT_NEAR(fxw_ix_closed_loop(&X, CE_IX_IDLING, 0.0f, 950.0f, 1120.0f, 0.0f), 1.086f, 0.01f);
    FLT_NEAR(X.pid.d_term, 0.4f, 0.01f);
    FLT_NEAR(X.pid.i_term, 0.01f, 0.01f);
    FLT_NEAR(X.pid.prev_err * C.rpm_pid.p, 0.68f, 0.01f);
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_RUNNING, 0.0f, 950.0f, 1100.0f, 0.0f), 0.0f);
    FLT_EQ(fxw_ix_closed_loop(&X, CE_IX_RUNNING, 0.0f, 400.0f, 1100.0f, 0.0f), 0.0f);
    FLT_NEAR(X.pid.d_term, 0.0f, 0.01f);
    FLT_NEAR(X.pid.i_term, 0.0f, 0.01f);
    FLT_NEAR(X.pid.prev_err * C.rpm_pid.p, 0.0f, 0.01f);
}

/* the whole pipeline (IntegrationClamping through getIdlePosition) and the return ramp */
static void pipeline(void)
{
    float pos;
    int i;

    /* IntegrationClamping: open 75 (cranking taper 0.5 of 75/75) + closed 75 -> clamped to 100 */
    fresh();
    X.env.running = 1;
    set_all(C.clt_idle_rpm, CE_IX_CLT, 1000.0f);
    set_all(C.crank_corr, CE_IX_CRANK, 75.0f);
    set_all(C.corr_table, CE_IX_CORR_RPM * CE_IX_CORR_CLT, 75.0f);
    set_all(C.taper_duration, CE_IX_TAPER, 2.0f);
    C.iac_by_tps_taper = 0.0f;                       /* rusEFI's test mocks the open loop part, so the
                                                        default dashpot (2 %) is not in its numbers */
    X.env.revs_since_start = 1.0f;                   /* taper 0.5: still the taper phase... */
    pid_set(&C.rpm_pid, 1.0f, 0.0f, 0.0f, 0.0f, -100.0f, 100.0f);
    pos = fxw_ix_position(&X, 950.0f, 37.0f, 1, 1.0f, 15.0f, 0.0f);
    FLT_EQ(pos, 75.0f);                              /* taper phase: no closed loop yet */
    EQ(X.last_phase, CE_IX_TAPER_PH);
    X.env.revs_since_start = 100.0f;
    X.env.now_us = 10000000u;
    C.max_vss = 0.0f;
    C.dead_zone = 0.0f;
    C.tps_threshold = 2.0f;                          /* the 37.5 below is 1 - 0.5 / 2; rusEFI's default is 5 */
    pos = fxw_ix_position(&X, 950.0f, 37.0f, 1, 0.5f, 15.0f, 0.0f);
    EQ(X.last_phase, CE_IX_IDLING);
    FLT_EQ(pos, 75.0f);                              /* the PID restarts damped */
    X.env.now_us += 2000000u;
    pos = fxw_ix_position(&X, 950.0f, 37.0f, 1, 0.5f, 15.0f, 0.0f);
    FLT_EQ(X.closed_loop_out, 37.5f);                /* P 1.0 * 50 rpm * (1 - 0.5/2) */
    FLT_EQ(pos, 100.0f);                             /* 75 + 37.5 = 112.5, clamped */
    C.idle_mode = CE_IX_MODE_MANUAL;
    pos = fxw_ix_position(&X, 950.0f, 37.0f, 1, 0.5f, 15.0f, 0.0f);
    FLT_EQ(pos, 75.0f);                              /* manual: no closed loop */
    EQ(X.is_closed_loop, 0);

    /* idleReturnRampStartsAtActualRpm */
    fresh();
    X.env.running = 1;
    set_all(C.clt_idle_rpm, CE_IX_CLT, 1000.0f);
    C.rpm_upper_limit = 300.0f;
    C.tps_threshold = 2.0f;
    C.return_target_ramp = 1;
    C.return_target_ramp_duration = 3.0f;
    fxw_ix_init(&X, &C);
    X.env.running = 1;
    set_all(C.taper_duration, CE_IX_TAPER, 10.0f);
    for (i = 0; i < 20; i++)
        X.env.revs_since_start += 1.0f;
    X.env.now_us = 10000000u;
    (void)fxw_ix_position(&X, 1050.0f, 80.0f, 1, 30.0f, 0.0f, 0.0f);
    CHECK(!X.is_idling);
    (void)fxw_ix_position(&X, 1050.0f, 80.0f, 1, 0.0f, 0.0f, 0.0f);
    CHECK(fxw_ix_is_idling_or_taper(&X));
    CHECK(X.is_idling);
    {
        ce_ix_target t = fxw_ix_get_target(&X, 80.0f);
        FLT_NEAR(t.closed_loop, 1050.0f, 1.0f);
        FLT_NEAR(t.entry_rpm, 1300.0f, 1.0f);
        FLT_NEAR(t.exit_rpm, 1450.0f, 1.0f);
        X.env.now_us += 1500000u;
        (void)fxw_ix_position(&X, 1040.0f, 80.0f, 1, 0.0f, 0.0f, 0.0f);
        t = fxw_ix_get_target(&X, 80.0f);
        FLT_NEAR(t.closed_loop, 1025.0f, 1.0f);
        X.env.now_us += 1500000u;
        (void)fxw_ix_position(&X, 1010.0f, 80.0f, 1, 0.0f, 0.0f, 0.0f);
        t = fxw_ix_get_target(&X, 80.0f);
        FLT_NEAR(t.closed_loop, 1000.0f, 1.0f);
        (void)fxw_ix_position(&X, 950.0f, 80.0f, 1, 30.0f, 0.0f, 0.0f);
        CHECK(!X.is_idling);
        (void)fxw_ix_position(&X, 950.0f, 80.0f, 1, 0.0f, 0.0f, 0.0f);
        CHECK(X.is_idling);
        t = fxw_ix_get_target(&X, 80.0f);
        FLT_NEAR(t.closed_loop, 1000.0f, 1.0f);
        (void)fxw_ix_position(&X, 1290.0f, 80.0f, 1, 30.0f, 0.0f, 0.0f);
        CHECK(!X.is_idling);
        (void)fxw_ix_position(&X, 1290.0f, 80.0f, 1, 0.0f, 0.0f, 0.0f);
        CHECK(X.is_idling);
        t = fxw_ix_get_target(&X, 80.0f);
        FLT_NEAR(t.closed_loop, 1290.0f, 1.0f);
    }
}

/* review fix: the unconditional rusEFI defaults (engine_configuration.cpp
   setDefaultEngineConfiguration, default_base_engine.cpp setDefaultBaseEngine) */
static void defaults_check(void)
{
    ce_ix_defaults(&C);
    FLT_EQ(C.ac_idle_rpm_target, 900.0f);
    FLT_EQ(C.ac_extra_offset, 15.0f);
    FLT_EQ(C.fan1_extra, 2.0f);
    FLT_EQ(C.fan2_extra, 2.0f);
    FLT_EQ(C.iac_by_tps_taper, 2.0f);
}

void test_idlex(void)
{
    defaults_check();
    timing_pid();
    target_rpm();
    determine_phase();
    clutch();
    open_loop();
    closed_loop();
    pipeline();
}
