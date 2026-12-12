/* fx_ignidle.c - the old float defaults of the ignidle libraries (the fixture of the ported tests), see fx_ignidle.h. */
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_tune.h"
#include "p_util.h"
#include "fx_ignidle.h"
#include "ce_fmath.h"
#include "ce_thelp.h"
#include "ce_fuel.h"

static float initial_advance(float rpm, float map, float advance_max)
{
    float adv, r;
    if (map > 100.0f)
        map = 100.0f;
    if (rpm >= 3000.0f)
        adv = advance_max;
    else if (rpm < 600.0f)
        adv = 10.0f;
    else
        adv = ce_fx_interp_line(600.0f, 10.0f, 3000.0f, advance_max, rpm);   /* rusEFI interpolateMsg: a*x+b form */
    if (rpm >= 3000.0f)
        adv = adv + 0.1f * (100.0f - map);
    else
        adv = adv + 0.1f * (100.0f - map) * rpm / 3000.0f;
    r = (float)ce_f2i_round(adv / 0.1f) * 0.1f;
    return r + 0.0f;
}

void ce_igx_defaults(ce_igx_cfg *c)
{
    int i, j, k;
    c->fixed_timing_mode = 0;
    /* rusEFI never sets fixedTiming (cleared config = 0); setDefaultIgnition's fixedModeTiming = 50
       is a dead field that nothing reads, so it is not the default here */
    c->fixed_timing = 0.0f;
    /* setDefaultIgnition: load axis 20..120 (precision 3), rpm axis setTimingRpmBin(800, 7000),
       main table buildTimingMap(35) (rusEFI's default algorithm is speed density) */
    ce_set_linear(c->load_bins, CE_IGX_N, 20.0f, 120.0f, 3.0f);
    ce_set_rpm_bin(c->rpm_bins, CE_IGX_N, 800.0f, 7000.0f);
    for (i = 0; i < CE_IGX_N; i++) {
        c->t2_load_bins[i] = (float)i * 10.0f;    /* second table: not set by rusEFI's defaults */
        c->t2_rpm_bins[i] = (float)i * 500.0f;
        for (j = 0; j < CE_IGX_N; j++) {
            c->table[i * CE_IGX_N + j] = initial_advance(c->rpm_bins[j], c->load_bins[i], 35.0f);
            c->t2_table[i * CE_IGX_N + j] = 0.0f;
        }
    }
    c->t2_blend_on = 0;
    for (i = 0; i < CE_BLEND_FACTOR; i++) {
        c->t2_blend_bins[i] = (float)i * 10.0f;
        c->t2_blend_values[i] = 0.0f;
    }
    for (i = 0; i < CE_IGX_BLENDS; i++) {
        ce_blend_zero(&c->blends[i]);             /* tables 0, blend off; axes as setDefaultIgnition */
        ce_set_linear(c->blends[i].load_bins, CE_BLEND_N, 0.0f, 100.0f, 10.0f);
        ce_set_linear(c->blends[i].rpm_bins, CE_BLEND_N, 0.0f, 7000.0f, 0.01f);
        ce_set_linear(c->blends[i].blend_bins, CE_BLEND_FACTOR, 0.0f, 100.0f, 0.01f);
        ce_set_linear(c->blends[i].blend_values, CE_BLEND_FACTOR, 0.0f, 100.0f, 0.01f);
    }
    c->use_separate_cranking = 0;
    for (i = 0; i < CE_IGX_CRANK_N; i++) {
        static const float crank_bins[CE_IGX_CRANK_N] = { 0.0f, 200.0f, 400.0f, 1000.0f };
        c->crank_bins[i] = crank_bins[i];         /* setDefaultCranking advanceBins */
        c->crank_adv[i] = 0.0f;
    }
    c->cranking_rpm = 550.0f;
    c->cranking_angle = 6.0f;
    c->corrections_for_cranking = 0;
    c->use_separate_idle = 0;
    for (i = 0; i < CE_IGX_IDLE_N; i++) {
        c->idle_bins[i] = (float)i * 200.0f;
        c->idle_adv[i] = 0.0f;
    }
    c->idle_tps_threshold = 5.0f;                  /* idlePidDeactivationTpsThreshold = 5 */
    /* setDefaultIatTimingCorrection: load 0..140, temp -40,0,10..60; the IAT table is always on
       in rusEFI (no enable bit): -1, -2, -3 degrees at 40, 50, 60 C (last load row tapers
       out: 0, -1, -2). Nothing changes until the library is wired to the engine. */
    ce_set_linear(c->iat_load_bins, CE_IGX_IAT_L, 0.0f, 140.0f, 1.0f);
    for (j = 0; j < CE_IGX_IAT_T; j++) {
        static const float iat_t[CE_IGX_IAT_T] = { -40.0f, 0.0f, 10.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f };
        static const float iat_row[CE_IGX_IAT_T] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f, -2.0f, -3.0f };
        static const float iat_last[CE_IGX_IAT_T] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f, -2.0f };
        c->iat_temp_bins[j] = iat_t[j];
        for (i = 0; i < CE_IGX_IAT_L; i++)
            c->iat_table[i * CE_IGX_IAT_T + j] = i < CE_IGX_IAT_L - 1 ? iat_row[j] : iat_last[j];
    }
    /* setDefaultCltTimingCorrection: load 0..140, temp -20..60, all zero */
    ce_set_linear(c->clt_load_bins, CE_IGX_CLT_L, 0.0f, 140.0f, 1.0f);
    ce_set_linear(c->clt_temp_bins, CE_IGX_CLT_T, -20.0f, 60.0f, 1.0f);
    for (i = 0; i < CE_IGX_CLT_L * CE_IGX_CLT_T; i++)
        c->clt_table[i] = 0.0f;
    for (k = 0; k < CE_IGX_CYL; k++)
        for (i = 0; i < CE_IGX_TRIM_N * CE_IGX_TRIM_N; i++)
            c->trim[k][i] = 0.0f;
    for (i = 0; i < CE_IGX_TRIM_N; i++) {       /* IGN_TRIM_SIZE == 4 axes */
        static const float trim_rpm[CE_IGX_TRIM_N] = { 1000.0f, 3000.0f, 5000.0f, 7000.0f };
        static const float trim_load[CE_IGX_TRIM_N] = { 20.0f, 50.0f, 80.0f, 100.0f };
        c->trim_load_bins[i] = trim_load[i];
        c->trim_rpm_bins[i] = trim_rpm[i];
    }
    /* setDefaultTrailingSparkTable: load 20..100, setRpmTableBin, rows {7, 9, 10, 12} */
    ce_set_linear(c->trail_load_bins, CE_IGX_TRAIL_N, 20.0f, 100.0f, 1.0f);
    ce_set_rpm_table_bin(c->trail_rpm_bins, CE_IGX_TRAIL_N);
    for (i = 0; i < CE_IGX_TRAIL_N; i++) {
        static const float trail_row[CE_IGX_TRAIL_N] = { 7.0f, 9.0f, 10.0f, 12.0f };
        for (j = 0; j < CE_IGX_TRAIL_N; j++)
            c->trail_table[i * CE_IGX_TRAIL_N + j] = trail_row[j];
    }
    c->hw_latency_us = 0.0f;
    /* default_base_engine.cpp: setLinearCurve(tractionControlSlipBins, 0.9, 1.2, 0.05) and
       (tractionControlSpeedBins, 10, 120, 5); alsIgnRetardLoadBins setLinearCurve(2, 10, 1),
       alsIgnRetardrpmBins setRpmTableBin */
    ce_set_linear(c->tc_slip_bins, CE_IGX_TC_N, 0.9f, 1.2f, 0.05f);
    ce_set_linear(c->tc_speed_bins, CE_IGX_TC_N, 10.0f, 120.0f, 5.0f);
    ce_set_linear(c->als_load_bins, CE_IGX_ALS_N, 2.0f, 10.0f, 1.0f);
    ce_set_rpm_table_bin(c->als_rpm_bins, CE_IGX_ALS_N);
    for (i = 0; i < CE_IGX_TC_N; i++) {
        for (j = 0; j < CE_IGX_TC_N; j++)
            c->tc_timing[i * CE_IGX_TC_N + j] = c->tc_skip[i * CE_IGX_TC_N + j] = 0.0f;
    }
    for (i = 0; i < CE_IGX_ALS_N; i++) {
        for (j = 0; j < CE_IGX_ALS_N; j++)
            c->als_table[i * CE_IGX_ALS_N + j] = 0.0f;
    }
    c->launch_enabled = c->launch_retard_enabled = c->launch_smooth_retard = 0;
    c->launch_timing_retard = 0.0f;
    c->launch_rpm = 3000.0f;                     /* default_base_engine.cpp (protfuel: the factory tune has them) */
    c->launch_rpm_window = 500.0f;
    c->launch_corrections_end_rpm = 0.0f;
    c->torque_reduction_enabled = c->nitrous_enabled = 0;
    c->nitrous_retard = 0.0f;
    for (i = 0; i < CE_IGX_DWELL_N; i++) {
        c->dwell_rpm_bins[i] = (float)i * 1000.0f;
        c->dwell_values[i] = 4.0f;
    }
    ce_set_linear(c->dwell_volt_bins, CE_IGX_DWELL_N, 8.0f, 15.0f, 0.1f);   /* setDefaultIgnition */
    ce_set_linear(c->dwell_volt_values, CE_IGX_DWELL_N, 1.0f, 1.0f, 1.0f);
    c->dwell_cranking_ms = 6.0f;
    c->dwell_duty_mode = 0;
    c->dwell_duty_percent = 50.0f;
    c->sparks_per_cycle = 1.0f;
    c->two_stroke = 0;
    c->multispark_enable = 0;                     /* off, as rusEFI (enableMultispark false) */
    c->multispark_max_rpm = 1500.0f;              /* setDefaultMultisparkParameters */
    c->multispark_max_angle = 30.0f;
    c->multispark_max_extra = 2.0f;
    c->multispark_duration_ms = 1.0f;
    c->multispark_dwell_ms = 2.0f;
    c->rot_idle.enabled = 0;
    c->rot_idle.cut_mode = CE_RI_SPARK;
    c->rot_idle.auto_engage = 0;
    c->rot_idle.auto_engage_clt_enable = 0;
    c->rot_idle.max_tps = 0.0f;
    c->rot_idle.auto_engage_clt = 0.0f;
    for (i = 0; i < CE_IGX_RI_ACC; i++)
        c->rot_idle.acc_adder[i] = c->rot_idle.acc_max[i] = c->rot_idle.acc_offset[i] = 0;
}

void ce_ix_defaults(ce_ix_cfg *c)
{
    int i, j;
    c->idle_mode = CE_IX_MODE_AUTO;               /* deviation: rusEFI's default is IM_MANUAL; the library is
                                                     only used when wired, and closed loop is its point */
    c->ac_idle_rpm_target = 900.0f;               /* engine_configuration.cpp setDefaultEngineConfiguration: acIdleRpmTarget = 900 */
    c->rpm_upper_limit = 300.0f;                  /* setDefaultIdleParameters */
    c->return_target_ramp = 0;
    c->return_target_ramp_duration = 3.0f;
    {   /* setDefaultIdleSpeedTarget (CLT_CURVE_SIZE == 16) */
        static const float clt_bins[CE_IX_CLT] = { -30.0f, -20.0f, -10.0f, 0.0f, 10.0f, 20.0f, 30.0f,
            40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 100.0f, 110.0f, 120.0f };
        static const float clt_rpm[CE_IX_CLT] = { 1350.0f, 1350.0f, 1300.0f, 1200.0f, 1150.0f, 1100.0f,
            1050.0f, 1000.0f, 1000.0f, 950.0f, 950.0f, 930.0f, 900.0f, 900.0f, 1000.0f, 1100.0f };
        for (i = 0; i < CE_IX_CLT; i++) {
            c->clt_idle_rpm_bins[i] = clt_bins[i];
            c->clt_idle_rpm[i] = clt_rpm[i];
            c->coast_vals[i] = 0.0f;
        }
    }
    ce_set_linear(c->coast_bins, CE_IX_CLT, 0.0f, 8000.0f, 1.0f);   /* iacCoastingRpmBins */
    /* setDefaultCranking: cltCrankingCorr 50 % over CLT_CURVE_RANGE_FROM (-40) .. 100;
       afterCrankingIACtaperDuration 200 over the same range ("should be 100 once tune is better") */
    ce_set_linear(c->crank_bins, CE_IX_CRANK, -40.0f, 100.0f, 1.0f);
    ce_set_linear(c->taper_bins, CE_IX_TAPER, -40.0f, 100.0f, 1.0f);
    for (i = 0; i < CE_IX_CRANK; i++)
        c->crank_corr[i] = 50.0f;
    for (i = 0; i < CE_IX_TAPER; i++)
        c->taper_duration[i] = 200.0f;
    /* setDefaultIdleOpenLoopParameters: rpmIdleCorrBins = setRpmTableBin (a 2-entry axis is
       {650, 7000}), cltIdleCorrBins -40 .. 140 (precision 10), every row 75 -> 50 (precision 5) */
    ce_set_rpm_table_bin(c->corr_rpm_bins, CE_IX_CORR_RPM);
    ce_set_linear(c->corr_clt_bins, CE_IX_CORR_CLT, -40.0f, 140.0f, 10.0f);
    for (i = 0; i < CE_IX_CORR_RPM; i++)
        ce_set_linear(&c->corr_table[i * CE_IX_CORR_CLT], CE_IX_CORR_CLT, 75.0f, 50.0f, 5.0f);
    c->ac_extra_offset = 15.0f;                   /* acIdleExtraOffset = 15 (setDefaultEngineConfiguration) */
    c->fan1_extra = c->fan2_extra = 2.0f;         /* fan1ExtraIdle = fan2ExtraIdle = 2 (default_base_engine.cpp setDefaultBaseEngine) */
    c->park_neutral_offset = 0.0f;
    c->als_idle_add = 0.0f;
    c->iac_by_tps_taper = 2.0f;                   /* iacByTpsTaper = 2 (default_base_engine.cpp) */
    c->tps_threshold = 5.0f;                      /* idlePidDeactivationTpsThreshold = 5 */
    c->hold_time = c->decay_time = 0.0f;
    c->air_by_rpm_taper = 0.0f;
    c->use_table_for_coasting = 0;
    c->max_vss = 0.0f;
    c->taper_tables = 0;
    c->advance_while_coasting = 0;
    c->dead_zone = 50.0f;
    c->extra_for_low_rpm = 0.0f;
    c->use_cic = 0;
    c->antiwindup_freq = 0.0f;
    c->deriv_filter_loss = 0.0f;
    c->rpm_pid.p = 0.05f;                         /* setDefaultEngineConfiguration (it overrides */
    c->rpm_pid.i = 0.002f;                        /* setDefaultIdleParameters' 0.01 / 0.05) */
    c->rpm_pid.d = 0.0f;
    c->rpm_pid.offset = 0.0f;
    c->rpm_pid.period_ms = 0.0f;
    c->rpm_pid.min_v = -20.0f;
    c->rpm_pid.max_v = 20.0f;
    c->iterm_min = -20.0f;
    c->iterm_max = 20.0f;
    c->use_mult_table = 0;
    for (i = 0; i < CE_IX_MULT; i++) {
        c->mult_load_bins[i] = (float)(i * 10);
        c->mult_rpm_bins[i] = (float)(i * 500);
        for (j = 0; j < CE_IX_MULT; j++)
            c->mult_table[i * CE_IX_MULT + j] = 1.0f;
    }
    c->use_timing_pid = 0;
    c->timing_pid = c->rpm_pid;
    c->timing_pid.p = 0.1f;                       /* 10 degrees per 100 rpm */
    c->timing_pid.i = 0.0f;
    c->timing_pid.d = 0.0f;
    c->timing_pid.min_v = -10.0f;
    c->timing_pid.max_v = 10.0f;
    c->timing_soft_entry = 0.0f;
    c->fast_dt = 0.005f;
}

void ce_bx_defaults(ce_bx_cfg *c)
{
    int i, j;
    static const float rpm_bins[CE_BX_N] = { 650.0f, 800.0f, 1700.0f, 2600.0f, 3500.0f, 4400.0f,
                                             5300.0f, 7000.0f };   /* setRpmTableBin: 800..7000 */
    static const float load_bins[CE_BX_N] = { 0.0f, 14.0f, 29.0f, 43.0f, 57.0f, 71.0f, 86.0f,
                                              100.0f };            /* setLinearCurve(0, 100, 1) */
    c->closed_loop = 0;
    c->enabled = 0;
    c->pin_ok = 0;
    c->safe_duty = 0.0f;
    c->min_cl_map = 0.0f;
    for (i = 0; i < CE_BX_N; i++) {
        c->rpm_bins[i] = rpm_bins[i];
        c->open_load_bins[i] = load_bins[i];
        c->closed_load_bins[i] = load_bins[i];
        for (j = 0; j < CE_BX_N; j++) {
            c->open_tbl[i * CE_BX_N + j] = 0.0f;
            /* closed loop table: every column of a row = that row's load bin. The tune stores
               boostTableClosedLoop as uint8 with scale 2, so it reads back rounded to a
               multiple of 2 (0, 14, 30, 44, 58, 72, 86, 100) */
            c->closed_tbl[i * CE_BX_N + j] = (float)(ce_f2i_round(load_bins[i] * 0.5f) * 2);
        }
    }
    for (i = 0; i < CE_BX_CURVE; i++) {
        c->clt_corr_bins[i] = c->iat_corr_bins[i] = c->clt_add_bins[i] = c->iat_add_bins[i] =
            20.0f + (float)i * 20.0f;             /* initBoostTemperatureCurve: 20, 40 .. 100 */
        c->clt_corr[i] = c->iat_corr[i] = 1.0f;   /* neutral: multiplier 1, adder 0 */
        c->clt_add[i] = c->iat_add[i] = 0.0f;
    }
    for (i = 0; i < CE_BX_BLENDS; i++) {
        ce_blend_zero(&c->open_blend[i]);         /* blendParameter = GPPWM_Zero: off */
        ce_blend_zero(&c->closed_blend[i]);
    }
    for (i = 0; i < CE_BX_GEARS; i++)
        c->gear_adder[i] = 0.0f;
    c->pid.p = 0.5f;                              /* setDefaultBoostParameters */
    c->pid.i = 0.3f;
    c->pid.d = 0.0f;
    c->pid.offset = 0.0f;
    c->pid.max_v = 20.0f;
    c->pid.min_v = -20.0f;
    c->pid.period_ms = 0.0f;
    c->min_rpm = 2000.0f;                         /* BoostController::setDefaultConfiguration */
    c->min_tps = 30.0f;
    c->min_map = 110.0f;
    c->fast_dt = 0.005f;
    c->cl_wrap = 0;                               /* cefi: saturate; rusEFI's int8 wrap (+75 % reads -53 %)
                                                   is cl_wrap = 1, used by the equivalence test */
}

void ce_vx_defaults(ce_vx_cfg *c)
{
    int i, k, j;
    c->min_rpm = 600.0f;                          /* vvtControlMinRpm = 600 */
    c->min_clt = 0.0f;
    c->activation_delay_ms = 6000.0f;             /* vvtActivationDelayMs = 6000 */
    c->invert_intake = c->invert_exhaust = 0;
    c->advanced = 0;
    /* applyDefaultsOrFixAfterBurn: both limits zero restore -1000 / 1000 */
    c->itermin_intake = c->itermin_exhaust = -1000.0f;
    c->itermax_intake = c->itermax_exhaust = 1000.0f;
    for (k = 0; k < 2; k++) {
        /* auxPid[0]: "totally random values" in rusEFI; auxPid[1]: only the limits */
        c->pid[k].p = k == 0 ? 2.0f : 0.0f;
        c->pid[k].i = k == 0 ? 0.005f : 0.0f;
        c->pid[k].d = 0.0f;
        c->pid[k].offset = k == 0 ? 33.0f : 0.0f;
        c->pid[k].period_ms = 0.0f;
        c->pid[k].min_v = 10.0f;
        c->pid[k].max_v = 90.0f;
        ce_set_linear(c->tbl_load[k], CE_VX_TBL, 20.0f, 120.0f, 10.0f);   /* vvtTableNLoadBins */
        ce_set_rpm_table_bin(c->tbl_rpm[k], CE_VX_TBL);                   /* vvtTableNRpmBins */
        for (i = 0; i < CE_VX_TBL; i++) {
            for (j = 0; j < CE_VX_TBL; j++)
                c->tbl[k][i * CE_VX_TBL + j] = 0.0f;
        }
        for (i = 0; i < CE_VX_DIST; i++) {       /* setLinearCurve(-40, 40, 1): -40, -30 .. 40 */
            c->adv_dist_bins[k][i] = -40.0f + (float)i * 10.0f;
            c->adv_pfactor[k][i] = 0.0f;
        }
        for (i = 0; i < CE_VX_OILP; i++) {       /* setLinearCurve(0, 1000, 1): 0, 200 .. 1000 */
            c->adv_oil_bins[k][i] = (float)i * 200.0f;
            c->adv_duty[k][i] = 0.0f;
        }
    }
}

void ce_vl_defaults(ce_vl_cfg *c)
{
    c->enabled = 0;
    c->fuel_adder_percent = 0.0f;
    c->ignition_retard = 0.0f;
    c->minimum_tps = c->minimum_clt = c->maximum_map = c->maximum_afr = 0.0f;
    c->activation_rpm = c->deactivation_rpm = c->deactivation_rpm_window = 0.0f;
}

void ce_blend_zero(ce_blend_cfg *b)
{
    int i;
    for (i = 0; i < CE_BLEND_N * CE_BLEND_N; i++)
        b->table[i] = 0.0f;
    for (i = 0; i < CE_BLEND_N; i++) {
        b->load_bins[i] = (float)i;
        b->rpm_bins[i] = (float)i;
    }
    for (i = 0; i < CE_BLEND_FACTOR; i++) {
        b->blend_bins[i] = (float)i;
        b->blend_values[i] = 0.0f;
    }
    b->param_on = 0;
    b->yaxis_override = 0;
}

/* ---------------------------------------------------------------- the old structs into the tune */

int fx_inexact;
int fx_verbose;

/* the names of the fields written inexactly (rounded to the storage or kept in the limits) since fx_inexact_begin(): each
   ported test lists the ones it expects (fx_inexact_check), so a changed input of a rusEFI test cannot pass unnoticed */
#define FX_NAMES 512
static char fx_names[FX_NAMES][48];
static int fx_nnames;

static void fx_note(const char *name)
{
    int i;

    for (i = 0; i < fx_nnames; i++)
        if (strcmp(fx_names[i], name) == 0)
            return;
    if (fx_nnames < FX_NAMES && strlen(name) < sizeof(fx_names[0])) {
        strcpy(fx_names[fx_nnames++], name);
    } else {
        t_check(0, "fx_note: too many inexact fields", __FILE__, __LINE__);
    }
}

void fx_inexact_begin(void)
{
    fx_nnames = 0;
}

/* The fields written inexactly since fx_inexact_begin() must be exactly the n names of `allowed` (each a field written with a
   value the storage rounds or the limits change: the input is not the one rusEFI's test used, the tests say why). Prints the
   difference; returns the number of names missing from or extra to the list. */
int fx_inexact_check(const char *what, const char *const *allowed, int n)
{
    int i, j, bad = 0;

    for (i = 0; i < fx_nnames; i++) {
        for (j = 0; j < n; j++)
            if (strcmp(allowed[j], fx_names[i]) == 0)
                break;
        if (j == n) {
            printf("  %s: inexact input not in the list: %s\n", what, fx_names[i]);
            bad++;
        }
    }
    for (j = 0; j < n; j++) {
        for (i = 0; i < fx_nnames; i++)
            if (strcmp(allowed[j], fx_names[i]) == 0)
                break;
        if (i == fx_nnames) {
            printf("  %s: listed inexact input no longer happens: %s\n", what, allowed[j]);
            bad++;
        }
    }
    t_check(bad == 0, what, __FILE__, __LINE__);
    return bad;
}

/* element k of the field `name`, value v in user units, rounded to the storage type as rusEFI stores it and kept in the
   limits; a value that was changed counts in fx_inexact */
/* ce_tune_find is a linear search over every field: the names of a sync are looked up through a small hash table of
   field numbers (the name is checked against the field table) */
#define FXH 2048
static struct { p_u32 h; int fi; } fxh[FXH];

static int find(const char *name)
{
    p_u32 h = 2166136261UL;
    const char *q;
    int n;

    for (q = name; *q != '\0'; q++)
        h = (h ^ (p_u32)(unsigned char)*q) * 16777619UL;
    h |= 1u;                              /* 0 marks a free slot */
    for (n = 0; n < FXH; n++) {
        unsigned slot = (unsigned)((h + (p_u32)n) % FXH);

        if (fxh[slot].h == 0u) {
            fxh[slot].h = h;
            fxh[slot].fi = ce_tune_find(name);
            return fxh[slot].fi;
        }
        if (fxh[slot].h == h && fxh[slot].fi >= 0 && strcmp(ce_cfg_fields[fxh[slot].fi].name, name) == 0)
            return fxh[slot].fi;
    }
    return ce_tune_find(name);
}

void fx_put(ce_cfg *c, const char *name, int k, float v)
{
    int fi = find(name);
    const ce_field *f;
    ce_range r;
    unsigned char e[4];

    if (fi < 0) {
        printf("fx: no field %s\n", name);
        t_check(0, name, __FILE__, __LINE__);
        return;
    }
    f = &ce_cfg_fields[fi];
    ce_field_range(f, &r);
    if (f->ty == CE_T_BIT) {
        ce_cfg_bit_set(c, f->member, (v < 0.0f || v > 0.0f) ? 1 : 0);
        return;
    }
    if (f->ty == CE_T_F32) {
        if (r.on && (v < r.flo || v > r.fhi)) {
            if (fx_verbose)
                printf("/* limited %s[%d] %g */\n", name, k, (double)v);
            fx_note(name);
            v = v < r.flo ? r.flo : r.fhi;
            fx_inexact++;
        }
        p_store_u32le(e, ce_f32_to_bits(v));
    } else {
        float step = (float)r.sm, x;
        p_s32 raw, lo = -2147483647L - 1L, hi = 2147483647L;
        int i;

        for (i = 0; i < r.dd; i++)
            step /= 10.0f;
        x = v / step - (float)CE_FIELD_TRANSLATE(f->name);   /* the ini translate (cylinderBankSelect) */
        raw = ce_f2i_round(x);
        if (f->ty == CE_T_U08) { lo = 0; hi = 255; }
        else if (f->ty == CE_T_S08) { lo = -128; hi = 127; }
        else if (f->ty == CE_T_U16) { lo = 0; hi = 65535L; }
        else if (f->ty == CE_T_S16) { lo = -32768L; hi = 32767L; }
        else if (f->ty == CE_T_U32) { lo = 0; hi = 2147483647L; }
        if (raw < lo) raw = lo;
        if (raw > hi) raw = hi;
        while (ce_range_outside(&r, raw))
            raw += (p_s64)raw * r.sm < r.lm ? 1 : -1;
        if (ce_fabs((float)raw - x) > 0.001f + ce_fabs(x) * 1.0e-6f) {
            fx_inexact++;
            fx_note(name);
            if (fx_verbose)
                printf("/* inexact %s[%d] %g -> %ld */\n", name, k, (double)v, (long)raw);
        }
        ce_field_raw_bytes(f, raw, e);
    }
    ce_field_dec(c, f, k, e);
}

#define S(name, v) fx_put(c, name, 0, (float)(v))
#define A(name, arr, n) do { for (k = 0; k < (n); k++) fx_put(c, name, k, (arr)[k]); } while (0)

/* the channels the adapters give the blends and the second table: the wrappers' callbacks read them back */
#define CH_T2        1
#define CH_BLEND(i)  (2 + (i))        /* the parameter of blend i of a library: 2 .. 5 */
#define CH_YO(i)     (6 + (i))        /* its y axis override: 6 .. 9 */

static void sync_blend(ce_cfg *c, const char *base, const ce_blend_cfg *b, int ch, int yo)
{
    char nm[64];
    int k;

    sprintf(nm, "%s_table", base);
    A(nm, b->table, CE_BLEND_N * CE_BLEND_N);
    sprintf(nm, "%s_loadBins", base);
    A(nm, b->load_bins, CE_BLEND_N);
    sprintf(nm, "%s_rpmBins", base);
    A(nm, b->rpm_bins, CE_BLEND_N);
    sprintf(nm, "%s_blendParameter", base);
    S(nm, b->param_on ? ch : 0);
    sprintf(nm, "%s_yAxisOverride", base);
    S(nm, b->yaxis_override ? yo : 0);
    sprintf(nm, "%s_blendBins", base);
    A(nm, b->blend_bins, CE_BLEND_FACTOR);
    sprintf(nm, "%s_blendValues", base);
    A(nm, b->blend_values, CE_BLEND_FACTOR);
}

static void sync_pid(ce_cfg *c, const char *base, const ce_fpid_cfg *p)
{
    char nm[64];

    sprintf(nm, "%s_pFactor", base); S(nm, p->p);
    sprintf(nm, "%s_iFactor", base); S(nm, p->i);
    sprintf(nm, "%s_dFactor", base); S(nm, p->d);
    sprintf(nm, "%s_offset", base); S(nm, p->offset);
    sprintf(nm, "%s_periodMs", base); S(nm, p->period_ms);
    sprintf(nm, "%s_minValue", base); S(nm, p->min_v);
    sprintf(nm, "%s_maxValue", base); S(nm, p->max_v);
}

void fx_igx_sync(ce_cfg *c, const ce_igx_cfg *x)
{
    char nm[64];
    int k, i;

    S("timing_mode", x->fixed_timing_mode);
    S("fixed_adv", x->fixed_timing);
    A("ign", x->table, CE_IGX_N * CE_IGX_N);
    A("ign_map", x->load_bins, CE_IGX_N);
    A("ign_rpm", x->rpm_bins, CE_IGX_N);
    A("secondIgnitionTable", x->t2_table, CE_IGX_N * CE_IGX_N);
    A("secondIgnitionLoadBins", x->t2_load_bins, CE_IGX_N);
    A("secondIgnitionRpmBins", x->t2_rpm_bins, CE_IGX_N);
    S("secondIgnitionBlendParameter", x->t2_blend_on ? CH_T2 : 0);
    A("secondIgnitionBlendBins", x->t2_blend_bins, CE_BLEND_FACTOR);
    A("secondIgnitionBlendValues", x->t2_blend_values, CE_BLEND_FACTOR);
    for (i = 0; i < CE_IGX_BLENDS; i++) {
        sprintf(nm, "ignBlends%d", i + 1);
        sync_blend(c, nm, &x->blends[i], CH_BLEND(i), CH_YO(i));
    }
    S("useSeparateAdvanceForCranking", x->use_separate_cranking);
    A("crankingAdvanceBins", x->crank_bins, CE_IGX_CRANK_N);
    A("crankingAdvance", x->crank_adv, CE_IGX_CRANK_N);
    S("crank_rpm", x->cranking_rpm);
    S("crank_advance", x->cranking_angle);
    S("useAdvanceCorrectionsForCranking", x->corrections_for_cranking);
    S("useSeparateAdvanceForIdle", x->use_separate_idle);
    A("idleAdvanceBins", x->idle_bins, CE_IGX_IDLE_N);
    A("idleAdvance", x->idle_adv, CE_IGX_IDLE_N);
    S("idlePidDeactivationTpsThreshold", x->idle_tps_threshold);
    A("ignitionIatCorrTable", x->iat_table, CE_IGX_IAT_L * CE_IGX_IAT_T);
    A("ignitionIatCorrLoadBins", x->iat_load_bins, CE_IGX_IAT_L);
    A("ignitionIatCorrTempBins", x->iat_temp_bins, CE_IGX_IAT_T);
    A("ignitionCltCorrTable", x->clt_table, CE_IGX_CLT_L * CE_IGX_CLT_T);
    A("ignitionCltCorrLoadBins", x->clt_load_bins, CE_IGX_CLT_L);
    A("ignitionCltCorrTempBins", x->clt_temp_bins, CE_IGX_CLT_T);
    for (i = 0; i < CE_IGX_CYL; i++) {
        sprintf(nm, "ignTrims%d_table", i + 1);
        A(nm, x->trim[i], CE_IGX_TRIM_N * CE_IGX_TRIM_N);
    }
    A("ignTrimLoadBins", x->trim_load_bins, CE_IGX_TRIM_N);
    A("ignTrimRpmBins", x->trim_rpm_bins, CE_IGX_TRIM_N);
    A("trailingSparkTable", x->trail_table, CE_IGX_TRAIL_N * CE_IGX_TRAIL_N);
    A("trailingSparkLoadBins", x->trail_load_bins, CE_IGX_TRAIL_N);
    A("trailingSparkRpmBins", x->trail_rpm_bins, CE_IGX_TRAIL_N);
    S("sparkHardwareLatencyCorrection", x->hw_latency_us);
    A("tractionControlTimingDrop", x->tc_timing, CE_IGX_TC_N * CE_IGX_TC_N);
    A("tractionControlIgnitionSkip", x->tc_skip, CE_IGX_TC_N * CE_IGX_TC_N);
    A("tractionControlSlipBins", x->tc_slip_bins, CE_IGX_TC_N);
    A("tractionControlSpeedBins", x->tc_speed_bins, CE_IGX_TC_N);
    A("ALSTimingRetardTable", x->als_table, CE_IGX_ALS_N * CE_IGX_ALS_N);
    A("alsIgnRetardLoadBins", x->als_load_bins, CE_IGX_ALS_N);
    A("alsIgnRetardrpmBins", x->als_rpm_bins, CE_IGX_ALS_N);
    S("launchControlEnabled", x->launch_enabled);
    S("enableLaunchRetard", x->launch_retard_enabled);
    S("launchSmoothRetard", x->launch_smooth_retard);
    S("launchTimingRetard", x->launch_timing_retard);
    S("launchRpm", x->launch_rpm);
    S("launchRpmWindow", x->launch_rpm_window);
    S("launchCorrectionsEndRpm", x->launch_corrections_end_rpm);
    S("torqueReductionEnabled", x->torque_reduction_enabled);
    S("nitrousControlEnabled", x->nitrous_enabled);
    S("nitrousIgnitionRetard", x->nitrous_retard);
    A("sparkDwellRpmBins", x->dwell_rpm_bins, CE_IGX_DWELL_N);
    A("sparkDwellValues", x->dwell_values, CE_IGX_DWELL_N);
    A("dwellVoltageCorrVoltBins", x->dwell_volt_bins, CE_IGX_DWELL_N);
    A("dwellVoltageCorrValues", x->dwell_volt_values, CE_IGX_DWELL_N);
    S("crank_dwell", x->dwell_cranking_ms);
    S("dwellDutyModeEnabled", x->dwell_duty_mode);
    S("dwellDutyPercent", x->dwell_duty_percent);
    S("twoStroke", x->two_stroke);
    S("multisparkEnable", x->multispark_enable);
    S("multisparkMaxRpm", x->multispark_max_rpm);
    S("multisparkMaxSparkingAngle", x->multispark_max_angle);
    S("multisparkMaxExtraSparkCount", x->multispark_max_extra);
    S("multisparkSparkDuration", x->multispark_duration_ms);
    S("multisparkDwell", x->multispark_dwell_ms);
    S("rotationalIdleController_enabled", x->rot_idle.enabled);
    S("rotationalIdleController_cut_mode", x->rot_idle.cut_mode);
    S("rotationalIdleController_auto_engage", x->rot_idle.auto_engage);
    S("rotationalIdleController_auto_engage_clt_enable", x->rot_idle.auto_engage_clt_enable);
    S("rotationalIdleController_max_tps", x->rot_idle.max_tps);
    S("rotationalIdleController_auto_engage_clt", x->rot_idle.auto_engage_clt);
    for (i = 0; i < CE_IGX_RI_ACC; i++) {
        sprintf(nm, "rotationalIdleController_accumulators%d_acc_adder", i + 1); S(nm, x->rot_idle.acc_adder[i]);
        sprintf(nm, "rotationalIdleController_accumulators%d_acc_max", i + 1); S(nm, x->rot_idle.acc_max[i]);
        sprintf(nm, "rotationalIdleController_accumulators%d_acc_offset", i + 1); S(nm, x->rot_idle.acc_offset[i]);
    }
}

void fx_ix_sync(ce_cfg *c, const ce_ix_cfg *x)
{
    int k;

    S("idleMode", x->idle_mode == CE_IX_MODE_MANUAL);
    A("cltIdleRpmBins", x->clt_idle_rpm_bins, CE_IX_CLT);
    A("cltIdleRpm", x->clt_idle_rpm, CE_IX_CLT);
    S("acIdleRpmTarget", x->ac_idle_rpm_target);
    S("idlePidRpmUpperLimit", x->rpm_upper_limit);
    S("idleReturnTargetRamp", x->return_target_ramp);
    S("idleReturnTargetRampDuration", x->return_target_ramp_duration);
    A("cltCrankingCorrBins", x->crank_bins, CE_IX_CRANK);
    A("cltCrankingCorr", x->crank_corr, CE_IX_CRANK);
    A("afterCrankingIACtaperDurationBins", x->taper_bins, CE_IX_TAPER);
    A("afterCrankingIACtaperDuration", x->taper_duration, CE_IX_TAPER);
    A("rpmIdleCorrBins", x->corr_rpm_bins, CE_IX_CORR_RPM);
    A("cltIdleCorrBins", x->corr_clt_bins, CE_IX_CORR_CLT);
    A("cltIdleCorrTable", x->corr_table, CE_IX_CORR_RPM * CE_IX_CORR_CLT);
    S("acIdleExtraOffset", x->ac_extra_offset);
    S("fan1ExtraIdle", x->fan1_extra);
    S("fan2ExtraIdle", x->fan2_extra);
    S("idleParkNeutralOffset", x->park_neutral_offset);
    S("ALSIdleAdd", x->als_idle_add);
    S("iacByTpsTaper", x->iac_by_tps_taper);
    S("idlePidDeactivationTpsThreshold", x->tps_threshold);
    S("iacByTpsHoldTime", x->hold_time);
    S("iacByTpsDecayTime", x->decay_time);
    S("airByRpmTaper", x->air_by_rpm_taper);
    S("useIacTableForCoasting", x->use_table_for_coasting);
    A("iacCoastingRpmBins", x->coast_bins, CE_IX_CLT);
    A("iacCoasting", x->coast_vals, CE_IX_CLT);
    S("maxIdleVss", x->max_vss);
    S("useSeparateIdleTablesForCrankingTaper", x->taper_tables);
    S("useIdleAdvanceWhileCoasting", x->advance_while_coasting);
    S("idlePidRpmDeadZone", x->dead_zone);
    S("pidExtraForLowRpm", x->extra_for_low_rpm);
    S("useCicPidForIdle", x->use_cic);
    S("idle_antiwindupFreq", x->antiwindup_freq);
    S("idle_derivativeFilterLoss", x->deriv_filter_loss);
    sync_pid(c, "idleRpmPid", &x->rpm_pid);
    S("idlerpmpid_iTermMin", x->iterm_min);
    S("idlerpmpid_iTermMax", x->iterm_max);
    S("useIacPidMultTable", x->use_mult_table);
    A("iacPidMultTable", x->mult_table, CE_IX_MULT * CE_IX_MULT);
    A("iacPidMultLoadBins", x->mult_load_bins, CE_IX_MULT);
    A("iacPidMultRpmBins", x->mult_rpm_bins, CE_IX_MULT);
    S("useIdleTimingPidControl", x->use_timing_pid);
    sync_pid(c, "idleTimingPid", &x->timing_pid);
    S("idleTimingSoftEntryTime", x->timing_soft_entry);
}

void fx_bx_sync(ce_cfg *c, const ce_bx_cfg *x)
{
    char nm[64];
    int k, i;

    S("boostType", x->closed_loop);
    S("isBoostControlEnabled", x->enabled);
    S("boostControlSafeDutyCycle", x->safe_duty);
    S("boostControlMinRpm", x->min_rpm);
    S("boostControlMinTps", x->min_tps);
    S("boostControlMinMap", x->min_map);
    S("minimumBoostClosedLoopMap", x->min_cl_map);
    A("boostRpmBins", x->rpm_bins, CE_BX_N);
    A("boostOpenLoopLoadBins", x->open_load_bins, CE_BX_N);
    A("boostClosedLoopLoadBins", x->closed_load_bins, CE_BX_N);
    A("boostTableOpenLoop", x->open_tbl, CE_BX_N * CE_BX_N);
    A("boostTableClosedLoop", x->closed_tbl, CE_BX_N * CE_BX_N);
    A("cltBoostCorrBins", x->clt_corr_bins, CE_BX_CURVE);
    A("cltBoostCorr", x->clt_corr, CE_BX_CURVE);
    A("iatBoostCorrBins", x->iat_corr_bins, CE_BX_CURVE);
    A("iatBoostCorr", x->iat_corr, CE_BX_CURVE);
    A("cltBoostAdderBins", x->clt_add_bins, CE_BX_CURVE);
    A("cltBoostAdder", x->clt_add, CE_BX_CURVE);
    A("iatBoostAdderBins", x->iat_add_bins, CE_BX_CURVE);
    A("iatBoostAdder", x->iat_add, CE_BX_CURVE);
    for (i = 0; i < CE_BX_BLENDS; i++) {
        sprintf(nm, "boostOpenLoopBlends%d", i + 1);
        sync_blend(c, nm, &x->open_blend[i], CH_BLEND(i), CH_YO(i));
        sprintf(nm, "boostClosedLoopBlends%d", i + 1);
        sync_blend(c, nm, &x->closed_blend[i], CH_BLEND(2 + i), CH_YO(2 + i));
    }
    A("gearBasedOpenLoopBoostAdder", x->gear_adder, CE_BX_GEARS);
    sync_pid(c, "boostPid", &x->pid);
}

void fx_vx_sync(ce_cfg *c, const ce_vx_cfg *x)
{
    int k;

    S("vvtControlMinRpm", x->min_rpm);
    S("vvtControlMinClt", x->min_clt);
    S("vvtActivationDelayMs", x->activation_delay_ms);
    S("invertVvtControlIntake", x->invert_intake);
    S("invertVvtControlExhaust", x->invert_exhaust);
    S("vvtAdvancedModeEnabled", x->advanced);
    S("vvtIntake_iTermMin", x->itermin_intake);
    S("vvtIntake_iTermMax", x->itermax_intake);
    S("vvtExhaust_iTermMin", x->itermin_exhaust);
    S("vvtExhaust_iTermMax", x->itermax_exhaust);
    sync_pid(c, "auxPid1", &x->pid[0]);
    sync_pid(c, "auxPid2", &x->pid[1]);
    A("vvtTable1", x->tbl[0], CE_VX_TBL * CE_VX_TBL);
    A("vvtTable1LoadBins", x->tbl_load[0], CE_VX_TBL);
    A("vvtTable1RpmBins", x->tbl_rpm[0], CE_VX_TBL);
    A("vvtTable2", x->tbl[1], CE_VX_TBL * CE_VX_TBL);
    A("vvtTable2LoadBins", x->tbl_load[1], CE_VX_TBL);
    A("vvtTable2RpmBins", x->tbl_rpm[1], CE_VX_TBL);
    A("vvtAdvDistanceBinsIntake", x->adv_dist_bins[0], CE_VX_DIST);
    A("vvtAdvPFactorIntake", x->adv_pfactor[0], CE_VX_DIST);
    A("vvtAdvDistanceBinsExhaust", x->adv_dist_bins[1], CE_VX_DIST);
    A("vvtAdvPFactorExhaust", x->adv_pfactor[1], CE_VX_DIST);
    A("vvtAdvOilPressureBinsIntake", x->adv_oil_bins[0], CE_VX_OILP);
    A("vvtAdvDutyIntake", x->adv_duty[0], CE_VX_OILP);
    A("vvtAdvOilPressureBinsExhaust", x->adv_oil_bins[1], CE_VX_OILP);
    A("vvtAdvDutyExhaust", x->adv_duty[1], CE_VX_OILP);
}

void fx_vl_sync(ce_cfg *c, const ce_vl_cfg *x)
{
    S("vvlControlEnabled", x->enabled);
    S("vvlController_fuelAdderPercent", x->fuel_adder_percent);
    S("vvlController_ignitionRetard", x->ignition_retard);
    S("vvlController_minimumTps", x->minimum_tps);
    S("vvlController_minimumClt", x->minimum_clt);
    S("vvlController_maximumMap", x->maximum_map);
    S("vvlController_maximumAfr", x->maximum_afr);
    S("vvlController_activationRpm", x->activation_rpm);
    S("vvlController_deactivationRpm", x->deactivation_rpm);
    S("vvlController_deactivationRpmWindow", x->deactivation_rpm_window);
}

/* ---------------------------------------------------------------- the wrappers: the old calls on the tune */

static ce_cfg TC;                    /* the tune the wrappers run on */
static const ce_igx_cfg *b_igx;
static const ce_ix_cfg *b_ix;
static const ce_bx_cfg *b_bx;
static const ce_vx_cfg *b_vx;
static const ce_vl_cfg *b_vl;
static ce_igx_cfg l_igx;
static ce_ix_cfg l_ix;
static ce_bx_cfg l_bx;
static ce_vx_cfg l_vx;
static ce_vl_cfg l_vl;
static int have_defaults;

ce_cfg *fx_tune(void)
{
    if (!have_defaults) {
        ce_cfg_defaults(&TC);
        have_defaults = 1;
    }
    return &TC;
}

/* the tune of a library follows its struct: written again only when the struct changed since the last call */
#define BIND(lib, T, sync) \
static void lib##_sync_if(void) \
{ \
    ce_cfg *c = fx_tune(); \
    if (b_##lib != 0 && memcmp(b_##lib, &l_##lib, sizeof(T)) != 0) { \
        sync(c, b_##lib); \
        l_##lib = *b_##lib; \
    } \
}
BIND(igx, ce_igx_cfg, fx_igx_sync)
BIND(ix, ce_ix_cfg, fx_ix_sync)
BIND(bx, ce_bx_cfg, fx_bx_sync)
BIND(vx, ce_vx_cfg, fx_vx_sync)
BIND(vl, ce_vl_cfg, fx_vl_sync)

/* ---- ignition */

static p_bool rd_igx(void *ctx, int ch, float *out)
{
    const fx_igx_in *in = (const fx_igx_in *)ctx;

    if (ch == CH_T2) {
        *out = in->t2_param;
        return in->t2_param_ok ? P_TRUE : P_FALSE;
    }
    if (ch >= CH_BLEND(0) && ch <= CH_BLEND(3)) {
        *out = in->blend_param[ch - CH_BLEND(0)];
        return in->blend_param_ok[ch - CH_BLEND(0)] ? P_TRUE : P_FALSE;
    }
    if (ch >= CH_YO(0) && ch <= CH_YO(3)) {
        *out = in->blend_yo[ch - CH_YO(0)];
        return in->blend_yo_ok[ch - CH_YO(0)] ? P_TRUE : P_FALSE;
    }
    return P_FALSE;
}

static void conv_igx(ce_igx_in *o, const fx_igx_in *i)
{
    o->rpm = i->rpm; o->load = i->load; o->cranking = i->cranking; o->min_cranking_rpm = i->min_cranking_rpm;
    o->clt_ok = i->clt_ok; o->clt = i->clt; o->iat_ok = i->iat_ok; o->iat = i->iat; o->battery_v = i->battery_v;
    o->tps_ok = i->tps_ok; o->tps = i->tps;
    o->idle_idling_or_taper = i->idle_idling_or_taper; o->idle_coasting_adv = i->idle_coasting_adv;
    o->timing_pid_corr = i->timing_pid_corr; o->dfco_retard = i->dfco_retard;
    o->burst_knock_retard = i->burst_knock_retard; o->rolling_launch_retard = i->rolling_launch_retard;
    o->vvl_modifier = i->vvl_modifier; o->vss = i->vss; o->wheel_slip = i->wheel_slip;
    o->t2_pin_active = i->t2_pin_active;
    o->rd = rd_igx; o->rd_ctx = (void *)i;
    o->sparks_per_cycle = b_igx != 0 ? b_igx->sparks_per_cycle : 1.0f;
    o->als_cond = i->als_cond; o->throttle_intent = i->throttle_intent;
    o->pre_launch = i->pre_launch; o->launch_cond = i->launch_cond;
    o->flat_shift = i->flat_shift; o->flat_shift_retard = i->flat_shift_retard;
    o->nitrous_cond = i->nitrous_cond; o->lua_mult = i->lua_mult; o->lua_add = i->lua_add;
    o->one_degree_us = i->one_degree_us; o->engine_cycle = i->engine_cycle;
}

void fxw_igx_init(ce_igx *g, const ce_igx_cfg *cfg)
{
    b_igx = cfg;
    memset(&l_igx, 0xA5, sizeof(l_igx));
    ce_igx_init(g);
}
#define IGX_IN(call) \
    ce_igx_in n; \
    igx_sync_if(); \
    conv_igx(&n, in); \
    return call
int fxw_igx_running_advance(ce_igx *g, const fx_igx_in *in, float *out) { IGX_IN(ce_igx_running_advance(g, &TC, &n, out)); }
int fxw_igx_cranking_advance(ce_igx *g, const fx_igx_in *in, float *out) { IGX_IN(ce_igx_cranking_advance(g, &TC, &n, out)); }
float fxw_igx_clt_correction(const ce_igx *g, const fx_igx_in *in)
{
    ce_igx_in n;
    (void)g;
    igx_sync_if();
    conv_igx(&n, in);
    return ce_igx_clt_correction(&TC, &n);
}
float fxw_igx_advance_corrections(ce_igx *g, const fx_igx_in *in) { IGX_IN(ce_igx_advance_corrections(g, &TC, &n)); }
float fxw_igx_get_advance(ce_igx *g, const fx_igx_in *in) { IGX_IN(ce_igx_get_advance(g, &TC, &n)); }
float fxw_igx_wrapped_advance(ce_igx *g, const fx_igx_in *in) { IGX_IN(ce_igx_wrapped_advance(g, &TC, &n)); }
float fxw_igx_cyl_trim(const ce_igx *g, int cyl, float rpm, float load) { (void)g; igx_sync_if(); return ce_igx_cyl_trim(&TC, cyl, rpm, load); }
float fxw_igx_trailing_angle(const ce_igx *g, float rpm, float load, int ok) { (void)g; igx_sync_if(); return ce_igx_trailing_angle(&TC, rpm, load, ok); }
float fxw_igx_hw_latency_angle(const ce_igx *g, float one_degree_us) { (void)g; igx_sync_if(); return ce_igx_hw_latency_angle(&TC, one_degree_us); }
float fxw_igx_spark_dwell(ce_igx *g, const fx_igx_in *in, int cranking) { IGX_IN(ce_igx_spark_dwell(g, &TC, &n, cranking)); }
void fxw_igx_update_dwell(ce_igx *g, const fx_igx_in *in, int cranking)
{
    ce_igx_in n;
    igx_sync_if();
    conv_igx(&n, in);
    ce_igx_update_dwell(g, &TC, &n, cranking);
}
int fxw_igx_multispark_count(ce_igx *g, float rpm) { igx_sync_if(); return ce_igx_multispark_count(g, &TC, rpm); }
int fxw_ri_engage(ce_igx *g, float clt, float ti) { igx_sync_if(); return ce_ri_engage(g, &TC, clt, ti); }
int fxw_ri_skip_spark(ce_igx *g, float clt, float ti) { igx_sync_if(); return ce_ri_skip_spark(g, &TC, clt, ti); }
int fxw_ri_skip_fuel(ce_igx *g, float clt, float ti) { igx_sync_if(); return ce_ri_skip_fuel(g, &TC, clt, ti); }

/* ---- idle */

void fxw_ix_init(ce_ix *x, const ce_ix_cfg *cfg)
{
    b_ix = cfg;
    memset(&l_ix, 0xA5, sizeof(l_ix));
    ix_sync_if();
    ce_ix_init(x, &TC);
}
void fxw_ix_config_changed(ce_ix *x, const ce_fpid_cfg *previous) { ix_sync_if(); ce_ix_config_changed(x, &TC, previous); }
ce_ix_target fxw_ix_get_target(ce_ix *x, float clt) { ix_sync_if(); return ce_ix_get_target(x, &TC, clt); }
int fxw_ix_phase(ce_ix *x, float rpm, ce_ix_target t, int tps_ok, float tps, float vss, float taper)
{
    ix_sync_if();
    return ce_ix_phase(x, &TC, rpm, t, tps_ok, tps, vss, taper);
}
float fxw_ix_taper_fraction(const ce_ix *x, float clt) { ix_sync_if(); return ce_ix_taper_fraction(x, &TC, clt); }
float fxw_ix_cranking_open_loop(const ce_ix *x, float clt) { (void)x; ix_sync_if(); return ce_ix_cranking_open_loop(&TC, clt); }
float fxw_ix_running_open_loop(ce_ix *x, int phase, float rpm, float clt, int tps_ok, float tps)
{
    ix_sync_if();
    return ce_ix_running_open_loop(x, &TC, phase, rpm, clt, tps_ok, tps);
}
float fxw_ix_open_loop(ce_ix *x, int phase, float rpm, float clt, int tps_ok, float tps, float taper)
{
    ix_sync_if();
    return ce_ix_open_loop(x, &TC, phase, rpm, clt, tps_ok, tps, taper);
}
float fxw_ix_closed_loop(ce_ix *x, int phase, float tps, float rpm, float target, float load)
{
    ix_sync_if();
    return ce_ix_closed_loop(x, &TC, phase, tps, rpm, target, load);
}
float fxw_ix_timing_adjust(ce_ix *x, float rpm, float target_rpm, int phase)
{
    ix_sync_if();
    return ce_ix_timing_adjust(x, &TC, rpm, target_rpm, phase);
}
float fxw_ix_timing_adjust_cached(ce_ix *x, float rpm) { ix_sync_if(); return ce_ix_timing_adjust_cached(x, &TC, rpm); }
int fxw_ix_is_idling_or_taper(const ce_ix *x) { ix_sync_if(); return ce_ix_is_idling_or_taper(x, &TC); }
int fxw_ix_is_coasting_advance(const ce_ix *x) { ix_sync_if(); return ce_ix_is_coasting_advance(x, &TC); }
float fxw_ix_position(ce_ix *x, float rpm, float clt, int tps_ok, float tps, float vss, float load)
{
    ix_sync_if();
    return ce_ix_position(x, &TC, rpm, clt, tps_ok, tps, vss, load);
}

/* ---- boost */

static p_bool rd_bx(void *ctx, int ch, float *out)
{
    const fx_bx_in *in = (const fx_bx_in *)ctx;
    int i;

    for (i = 0; i < CE_BX_BLENDS; i++) {
        if (ch == CH_BLEND(i)) { *out = in->ol_param[i]; return in->ol_param_ok[i] ? P_TRUE : P_FALSE; }
        if (ch == CH_YO(i)) { *out = in->ol_yo[i]; return in->ol_yo_ok[i] ? P_TRUE : P_FALSE; }
        if (ch == CH_BLEND(2 + i)) { *out = in->cl_param[i]; return in->cl_param_ok[i] ? P_TRUE : P_FALSE; }
        if (ch == CH_YO(2 + i)) { *out = in->cl_yo[i]; return in->cl_yo_ok[i] ? P_TRUE : P_FALSE; }
    }
    return P_FALSE;
}

static void conv_bx(ce_bx_in *o, const fx_bx_in *i)
{
    o->rpm = i->rpm; o->tps1 = i->tps1; o->intent_ok = i->intent_ok; o->intent = i->intent;
    o->ol_ok = i->ol_ok; o->ol_axis = i->ol_axis; o->map_ok = i->map_ok; o->map = i->map;
    o->clt_ok = i->clt_ok; o->clt = i->clt; o->iat_ok = i->iat_ok; o->iat = i->iat; o->gear = i->gear;
    o->rd = rd_bx; o->rd_ctx = (void *)i;
    o->pin_ok = b_bx != 0 ? b_bx->pin_ok : 0;
}
void fxw_bx_init(ce_bx *b, const ce_bx_cfg *cfg)
{
    b_bx = cfg;
    memset(&l_bx, 0xA5, sizeof(l_bx));
    bx_sync_if();
    ce_bx_init(b, &TC);
}
void fxw_bx_config_changed(ce_bx *b, const ce_fpid_cfg *previous) { bx_sync_if(); ce_bx_config_changed(b, &TC, previous); }
int fxw_bx_observe(ce_bx *b, const fx_bx_in *in, float *out) { ce_bx_in n; bx_sync_if(); conv_bx(&n, in); return ce_bx_observe(b, &TC, &n, out); }
int fxw_bx_setpoint(ce_bx *b, const fx_bx_in *in, float *out) { ce_bx_in n; bx_sync_if(); conv_bx(&n, in); return ce_bx_setpoint(b, &TC, &n, out); }
int fxw_bx_open_loop(ce_bx *b, const fx_bx_in *in, float *out) { ce_bx_in n; bx_sync_if(); conv_bx(&n, in); return ce_bx_open_loop(b, &TC, &n, out); }
int fxw_bx_closed_loop(ce_bx *b, const fx_bx_in *in, float target, float map, float *out)
{
    ce_bx_in n;
    bx_sync_if();
    conv_bx(&n, in);
    return ce_bx_closed_loop(b, &TC, &n, target, map, out);
}
float fxw_bx_set_output(ce_bx *b, int valid, float out) { bx_sync_if(); return ce_bx_set_output(b, &TC, valid, out); }
float fxw_bx_fast(ce_bx *b, const fx_bx_in *in) { ce_bx_in n; bx_sync_if(); conv_bx(&n, in); return ce_bx_fast(b, &TC, &n); }

/* ---- VVT and VVL */

void fxw_vx_init(ce_vx *v, const ce_vx_cfg *cfg, int index)
{
    b_vx = cfg;
    memset(&l_vx, 0xA5, sizeof(l_vx));
    vx_sync_if();
    ce_vx_init(v, &TC, index);
}
void fxw_vx_config_changed(ce_vx *v, const ce_vx_cfg *previous)
{
    static ce_cfg scratch;
    ce_vx_snap s;

    vx_sync_if();
    if (previous == 0) {
        ce_vx_config_changed(v, &TC, 0);
        return;
    }
    ce_cfg_defaults(&scratch);
    fx_vx_sync(&scratch, previous);
    ce_vx_snapshot(&s, &scratch);
    ce_vx_config_changed(v, &TC, &s);
}
void fxw_vx_fast_gates(ce_vx *v, const ce_vx_in *in) { vx_sync_if(); ce_vx_fast_gates(v, &TC, in); }
int fxw_vx_setpoint(ce_vx *v, const ce_vx_in *in, float *out) { vx_sync_if(); return ce_vx_setpoint(v, &TC, in, out); }
float fxw_vx_closed_loop(ce_vx *v, const ce_vx_in *in, float target, float obs)
{
    vx_sync_if();
    return ce_vx_closed_loop(v, &TC, in, target, obs);
}
float fxw_vx_fast(ce_vx *v, const ce_vx_in *in) { vx_sync_if(); return ce_vx_fast(v, &TC, in); }

void fxw_vl_init(ce_vl *v, const ce_vl_cfg *cfg)
{
    b_vl = cfg;
    memset(&l_vl, 0xA5, sizeof(l_vl));
    ce_vl_init(v);
}
void fxw_vl_slow(ce_vl *v, const ce_vl_in *in) { vl_sync_if(); ce_vl_slow(v, &TC, in); }
float fxw_vl_fuel_coefficient(const ce_vl *v) { vl_sync_if(); return ce_vl_fuel_coefficient(v, &TC); }
float fxw_vl_timing_modifier(const ce_vl *v) { vl_sync_if(); return ce_vl_timing_modifier(v, &TC); }
