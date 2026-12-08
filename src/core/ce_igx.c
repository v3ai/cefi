/* ce_igx.c - rusEFI's ignition advance, dwell and multispark logic (universal C).
 * Translated from rusEFI firmware/controllers/algo/ignition/ignition_state.cpp,
 * ignition_state.txt and firmware/controllers/engine_cycle/rotational_idle.cpp /
 * rotational_idle.txt at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations from rusEFI: sensors and the other controllers' states are the ce_igx_in
 * fields (the callers read them and run IdleController, launch and so on); an advance that
 * rusEFI returns as NaN (NaN load) is a 0 return with no value, because C89 has no
 * portable NaN; wrapAngle() is bounded (a huge angle becomes 0 where rusEFI raises a
 * firmware error); multispark delay/dwell stay in microseconds (rusEFI converts them to
 * timer ticks); a multispark cycle time of zero or less gives the maximum count (rusEFI
 * divides by zero); the Map3D providers are the config arrays; a one degree time of zero or less gives a zero latency angle (rusEFI: only NaN is
 * filtered, so +inf for a non-zero latency); the board override hook
 * custom_board_getCylinderIgnitionTrim is not translated; warnings/asserts are dropped. */
#include "ce_igx.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

/* default_ignition.cpp getAdvanceForRpm / getInitialAdvance (round to 0.1) */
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
    c->launch_rpm = 0.0f;
    c->launch_rpm_window = 0.0f;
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

void ce_igx_init(ce_igx *g, const ce_igx_cfg *cfg)
{
    int i;
    g->cfg = cfg;
    g->traction_drop = g->traction_skip = 0.0f;
    g->iat_corr = g->clt_corr = g->pid_corr = g->dfco_retard = 0.0f;
    g->base_dwell = g->dwell_volt_corr = g->spark_dwell = g->dwell_angle = 0.0f;
    g->second_table_active = 0;
    g->second_blend_param = g->second_blend_bias = 0.0f;
    for (i = 0; i < CE_IGX_BLENDS; i++)
        g->blend_param[i] = g->blend_bias[i] = g->blend_out[i] = g->blend_y[i] = 0.0f;
    g->rpm_dot = g->rpm_idle_dot = -1;
    g->load_dot = -1.0f;
    g->ms_delay_us = g->ms_dwell_us = g->ms_dwell_ms = 0.0f;
    g->ms_count = 0;
    g->ri_spark_counter = g->ri_fuel_counter = 1u;   /* rusEFI starts them at 1 */
    g->ri_engaged = g->ri_too_slow = g->ri_too_fast = g->ri_too_low_clt = g->ri_too_hot = 0;
    g->ri_tps_too_high = 0;
}

int ce_igx_running_advance(ce_igx *g, const ce_igx_in *in, float *out)
{
    const ce_igx_cfg *c = g->cfg;
    float rpm = in->rpm, load = in->load, adv;
    int i;

    if (ce_fisnan(load))
        return 0;                                   /* "NaN engine load" */
    adv = ce_f3d(c->table, c->load_bins, CE_IGX_N, load, c->rpm_bins, CE_IGX_N, rpm);

    /* second ignition table: the pin is a hard switch, else the blend */
    g->second_table_active = 0;
    if (in->t2_pin_active) {
        adv = ce_f3d(c->t2_table, c->t2_load_bins, CE_IGX_N, load, c->t2_rpm_bins, CE_IGX_N, rpm);
        g->second_table_active = 1;
    } else {
        float param = 0.0f, bias = 0.0f, value = 0.0f;
        if (c->t2_blend_on && in->t2_param_ok) {   /* calculateBlend, flat overload: raw table value */
            value = ce_f3d(c->t2_table, c->t2_load_bins, CE_IGX_N, load, c->t2_rpm_bins, CE_IGX_N, rpm);
            bias = ce_fx_interp(c->t2_blend_bins, c->t2_blend_values, CE_BLEND_FACTOR, in->t2_param);
            param = in->t2_param;
        }
        if (bias > 0.0f) {
            adv = ce_fx_interp_clamped(0.0f, adv, 100.0f, value, bias);
            g->second_table_active = 1;
        }
        g->second_blend_param = param;
        g->second_blend_bias = bias;
    }

    /* traction control timing drop and spark skip (tables [speed][slip]) */
    g->traction_drop = ce_f3d(c->tc_timing, c->tc_speed_bins, CE_IGX_TC_N, in->vss, c->tc_slip_bins,
                              CE_IGX_TC_N, in->wheel_slip);
    g->traction_skip = ce_f3d(c->tc_skip, c->tc_speed_bins, CE_IGX_TC_N, in->vss, c->tc_slip_bins,
                              CE_IGX_TC_N, in->wheel_slip);
    adv += g->traction_drop;

    if (in->als_cond)                               /* antilag timing correction */
        adv += ce_f3d(c->als_table, c->als_load_bins, CE_IGX_ALS_N, in->throttle_intent, c->als_rpm_bins,
                      CE_IGX_ALS_N, rpm);

    /* ignition blends */
    for (i = 0; i < CE_IGX_BLENDS; i++) {
        ce_blend_res r;
        ce_blend_calc(&c->blends[i], rpm, load, in->blend_param_ok[i], in->blend_param[i],
                      in->blend_yo_ok[i], in->blend_yo[i], &r);
        g->blend_param[i] = r.param;
        g->blend_bias[i] = r.bias;
        g->blend_out[i] = r.value;
        g->blend_y[i] = r.y_axis;
        adv += r.value;
    }

    /* the separate idle table, blended to the running one by TPS */
    if (c->use_separate_idle && (in->idle_idling_or_taper || in->idle_coasting_adv)) {
        float idle_adv = ce_fx_interp(c->idle_bins, c->idle_adv, CE_IGX_IDLE_N, rpm);
        if (in->tps_ok) {
            float thr = c->idle_tps_threshold;
            adv = ce_fx_interp_clamped(thr / 2.0f, idle_adv, thr, adv, in->tps);
        }
    }
    /* table dots for the tuner (#8198) */
    if (c->use_separate_idle && in->idle_idling_or_taper) {
        g->rpm_idle_dot = ce_f2i(rpm);
        g->rpm_dot = -1;
        g->load_dot = -1.0f;
    } else {
        g->rpm_idle_dot = -1;
        g->rpm_dot = ce_f2i(rpm);
        g->load_dot = load;
    }

    if (c->launch_enabled && c->launch_retard_enabled) {
        float launch_angle = c->launch_timing_retard;
        if (in->pre_launch) {
            float start = c->launch_rpm - c->launch_rpm_window;
            float end = c->launch_rpm - c->launch_corrections_end_rpm;
            if (start <= rpm) {
                if (c->launch_smooth_retard && rpm <= end)
                    *out = ce_fx_interp_clamped(start, adv, end, launch_angle, rpm);
                else
                    *out = launch_angle;
                return 1;
            }
        } else if (in->launch_cond) {
            *out = launch_angle;
            return 1;
        }
    }
    if (c->torque_reduction_enabled && in->flat_shift) {
        *out = in->flat_shift_retard;
        return 1;
    }
    if (c->nitrous_enabled && in->nitrous_cond)
        adv -= c->nitrous_retard;
    adv += in->vvl_modifier;
    *out = adv;
    return 1;
}

int ce_igx_cranking_advance(ce_igx *g, const ce_igx_in *in, float *out)
{
    const ce_igx_cfg *c = g->cfg;
    ce_igx_in at_cranking;
    float to_running;

    if (c->use_separate_cranking) {
        *out = ce_fx_interp(c->crank_bins, c->crank_adv, CE_IGX_CRANK_N, in->rpm);
        return 1;
    }
    /* interpolate the cranking angle to the running one at cranking.rpm, for a faster start */
    at_cranking = *in;
    at_cranking.rpm = c->cranking_rpm;
    if (!ce_igx_running_advance(g, &at_cranking, &to_running))
        return 0;
    *out = ce_fx_interp_clamped(in->min_cranking_rpm, c->cranking_angle, c->cranking_rpm, to_running,
                                in->rpm);
    return 1;
}

float ce_igx_clt_correction(const ce_igx *g, const ce_igx_in *in)
{
    const ce_igx_cfg *c = g->cfg;
    if (!in->clt_ok)
        return 0.0f;
    return ce_f3d(c->clt_table, c->clt_load_bins, CE_IGX_CLT_L, in->load, c->clt_temp_bins, CE_IGX_CLT_T,
                  in->clt);
}

float ce_igx_advance_corrections(ce_igx *g, const ce_igx_in *in)
{
    const ce_igx_cfg *c = g->cfg;

    g->clt_corr = ce_igx_clt_correction(g, in);   /* updateAdvanceCorrections() */
    if (!in->iat_ok)
        g->iat_corr = 0.0f;
    else
        g->iat_corr = ce_f3d(c->iat_table, c->iat_load_bins, CE_IGX_IAT_L, in->load, c->iat_temp_bins,
                             CE_IGX_IAT_T, in->iat);
    g->pid_corr = in->timing_pid_corr;
    g->dfco_retard = in->dfco_retard;
    return g->iat_corr + g->clt_corr + g->pid_corr - g->dfco_retard - in->burst_knock_retard -
           in->rolling_launch_retard;
}

float ce_igx_get_advance(ce_igx *g, const ce_igx_in *in)
{
    const ce_igx_cfg *c = g->cfg;
    float angle, corr;

    if (ce_fisnan(in->load))
        return 0.0f;
    if (c->fixed_timing_mode)
        return c->fixed_timing;                     /* no corrections */
    if (in->cranking) {
        if (!ce_igx_cranking_advance(g, in, &angle))
            return 0.0f;
    } else {
        if (!ce_igx_running_advance(g, in, &angle))
            return 0.0f;
    }
    if (!in->cranking || c->corrections_for_cranking) {
        corr = ce_igx_advance_corrections(g, in);
        if (!ce_fisnan(corr))
            angle += corr;
    }
    return angle;
}

float ce_igx_wrapped_advance(ce_igx *g, const ce_igx_in *in)
{
    float a = ce_igx_get_advance(g, in) * in->lua_mult + in->lua_add;
    float cycle = in->engine_cycle;
    int n = 0;
    /* wrapAngle() */
    if (ce_fisnan(a) || !ce_fisfinite(a) || !(cycle > 0.0f))
        return 0.0f;
    while (a < 0.0f && n < 1000) {
        a += cycle;
        n++;
    }
    while (a >= cycle && n < 1000) {
        a -= cycle;
        n++;
    }
    if (n >= 1000)
        return 0.0f;
    return a;
}

float ce_igx_cyl_trim(const ce_igx *g, int cyl, float rpm, float load)
{
    const ce_igx_cfg *c = g->cfg;
    if (cyl < 0 || cyl >= CE_IGX_CYL)
        return 0.0f;
    return ce_f3d(c->trim[cyl], c->trim_load_bins, CE_IGX_TRIM_N, load, c->trim_rpm_bins, CE_IGX_TRIM_N, rpm);
}

float ce_igx_trailing_angle(const ce_igx *g, float rpm, float load, int load_ok)
{
    const ce_igx_cfg *c = g->cfg;
    if (!load_ok)
        return 10.0f;                               /* rusEFI's default for a NaN load */
    return ce_f3d(c->trail_table, c->trail_load_bins, CE_IGX_TRAIL_N, load, c->trail_rpm_bins,
                  CE_IGX_TRAIL_N, rpm);
}

float ce_igx_hw_latency_angle(const ce_igx *g, float one_degree_us)
{
    float corr;
    if (!(one_degree_us > 0.0f))
        return 0.0f;                                /* rusEFI only filters NaN (0 us per degree with a latency gives +inf there); here <= 0 gives 0 */
    corr = g->cfg->hw_latency_us / one_degree_us;
    if (ce_fisnan(corr) || !ce_fisfinite(corr))
        return 0.0f;
    return corr;
}

float ce_igx_spark_dwell(ce_igx *g, const ce_igx_in *in, int cranking)
{
    const ce_igx_cfg *c = g->cfg;
    float rpm = in->rpm, ms;

    if (cranking) {
        ms = c->dwell_cranking_ms;
    } else if (c->dwell_duty_mode) {
        float interval;
        /* duty mode: dwell = duty% x (engine cycle / sparks per cycle) */
        if (ce_fisnan(rpm) || !(rpm > 0.0f) || !(c->sparks_per_cycle > 0.0f))
            return 0.0f;
        interval = 360.0f * (1000.0f * 60.0f / 360.0f / rpm) * (c->two_stroke ? 1.0f : 2.0f) /
                   c->sparks_per_cycle;
        g->base_dwell = c->dwell_duty_percent / 100.0f * interval;
        g->dwell_volt_corr = 1.0f;
        ms = g->base_dwell;
    } else {
        if (ce_fisnan(rpm))
            return 0.0f;
        g->base_dwell = ce_fx_interp(c->dwell_rpm_bins, c->dwell_values, CE_IGX_DWELL_N, rpm);
        g->dwell_volt_corr = ce_fx_interp(c->dwell_volt_bins, c->dwell_volt_values, CE_IGX_DWELL_N,
                                          in->battery_v);
        if (g->dwell_volt_corr < 0.1f)              /* for compat (table full of zeroes) */
            g->dwell_volt_corr = 1.0f;
        ms = g->base_dwell * g->dwell_volt_corr;
    }
    if (ce_fisnan(ms) || ms <= 0.0f)
        return 0.0f;                                /* e.g. during an engine configuration reset */
    return ms;
}

void ce_igx_update_dwell(ce_igx *g, const ce_igx_in *in, int cranking)
{
    g->spark_dwell = ce_igx_spark_dwell(g, in, cranking);
    if (ce_fisnan(in->rpm) || !(in->rpm > 0.0f))
        g->dwell_angle = 0.0f;                      /* rusEFI: NaN for a NaN rpm */
    else
        g->dwell_angle = g->spark_dwell / (1000.0f * 60.0f / 360.0f / in->rpm);
}

int ce_igx_multispark_count(ce_igx *g, float rpm)
{
    const ce_igx_cfg *c = g->cfg;
    float delay, dwell, per_deg, avail, one, fit;
    p_u32 floored, max_extra;

    if (!(c->multispark_enable && rpm <= c->multispark_max_rpm && c->multispark_max_extra > 0.0f))
        return 0;
    if (!(rpm > 0.0f) && !(rpm < 0.0f))
        return 0;                                   /* zero rpm: the engine speed is not known yet */
    delay = 1000.0f * c->multispark_duration_ms;
    dwell = 1000.0f * c->multispark_dwell_ms;
    g->ms_delay_us = delay;
    g->ms_dwell_us = dwell;
    g->ms_dwell_ms = c->multispark_dwell_ms;
    per_deg = (60e6f / 360.0f) / rpm;               /* us per degree */
    avail = per_deg * c->multispark_max_angle;      /* time for the extra sparks */
    one = delay + dwell;                            /* one spark */
    max_extra = ce_f2u(c->multispark_max_extra);
    if (!(one > 0.0f))
        return (int)max_extra;
    fit = avail / one;
    floored = ce_f2u(fit);                          /* floor: undershoot, not overshoot */
    return (int)(floored < max_extra ? floored : max_extra);
}

/* ---- rotational idle ---- */

int ce_ri_engage(ce_igx *g, float clt, float throttle_intent)
{
    const ce_ri_cfg *r = &g->cfg->rot_idle;
    g->ri_engaged = 0;
    g->ri_too_slow = g->ri_too_fast = g->ri_too_low_clt = g->ri_too_hot = g->ri_tps_too_high = 0;
    if (!r->enabled)
        return 0;
    /* TODO in rusEFI: deadbands on these */
    if (r->auto_engage_clt_enable) {
        if (clt > r->auto_engage_clt) {
            g->ri_engaged = 1;
            return 1;
        }
        g->ri_too_low_clt = 1;
    }
    if (r->auto_engage) {
        if (throttle_intent <= r->max_tps) {
            g->ri_engaged = 1;
            return 1;
        }
        g->ri_tps_too_high = 1;
    }
    return 0;
}

static int calc_skip(p_u32 counter, int max, int adder)
{
    if (max == 0)
        return 0;
    return (int)(counter % (p_u32)max) + adder >= max;
}

static int pattern_skip(const ce_ri_cfg *r, p_u32 counter)
{
    int i, result = 0;
    for (i = 0; i < CE_IGX_RI_ACC; i++)
        if (calc_skip(counter + (p_u32)r->acc_offset[i], r->acc_max[i], r->acc_adder[i]))
            result = 1;
    return result;
}

int ce_ri_skip_spark(ce_igx *g, float clt, float throttle_intent)
{
    const ce_ri_cfg *r = &g->cfg->rot_idle;
    p_u32 counter = g->ri_spark_counter++;
    if (r->cut_mode == CE_RI_FUEL)
        return 0;
    if (!ce_ri_engage(g, clt, throttle_intent))
        return 0;
    return pattern_skip(r, counter);
}

int ce_ri_skip_fuel(ce_igx *g, float clt, float throttle_intent)
{
    const ce_ri_cfg *r = &g->cfg->rot_idle;
    p_u32 counter = g->ri_fuel_counter++;
    if (r->cut_mode == CE_RI_SPARK)
        return 0;
    if (!ce_ri_engage(g, clt, throttle_intent))
        return 0;
    return pattern_skip(r, counter);
}
