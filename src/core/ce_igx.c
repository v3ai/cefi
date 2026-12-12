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
 * divides by zero); the Map3D providers are the tune's arrays (ce_tab, in place); a one degree time of zero or less
 * gives a zero latency angle (rusEFI: only NaN is filtered, so +inf for a non-zero latency); the board override hook
 * custom_board_getCylinderIgnitionTrim is not translated; warnings/asserts are dropped; the fixed timing mode, the
 * cranking angle, rpm and dwell are page 1's fields (timing_mode, fixed_adv, crank_advance, crank_rpm, crank_dwell),
 * whose ranges are narrower than rusEFI's (-10..40 deg, 100..1000 rpm). */
#include "ce_igx.h"
#include "ce_fmath.h"
#include "ce_fuel.h"
#include "ce_tab.h"

/* the page-1 main table: ign [load][rpm] x0.1 deg; ign_map is the load axis (kPa x0.1: counts per unit 10) */
static float main_table(const ce_cfg *c, float load, float rpm)
{
    return ce_tab2_s16_s16_s16(c->ign, 0.1f, c->ign_rpm, 1.0f, CE_IGX_N, c->ign_map, 10.0f, CE_IGX_N, rpm, load);
}

static float second_table(const ce_cfg *c, float load, float rpm)
{
    return ce_tab2_s16_u16_u16(c->secondIgnitionTable, 0.1f, c->secondIgnitionRpmBins, 1.0f, CE_IGX_N,
                               c->secondIgnitionLoadBins, 1.0f, CE_IGX_N, rpm, load);
}

void ce_igx_init(ce_igx *g)
{
    int i;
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

int ce_igx_running_advance(ce_igx *g, const ce_cfg *c, const ce_igx_in *in, float *out)
{
    float rpm = in->rpm, load = in->load, adv;
    int i;

    if (ce_fisnan(load))
        return 0;                                   /* "NaN engine load" */
    adv = main_table(c, load, rpm);

    /* second ignition table: the pin is a hard switch, else the blend */
    g->second_table_active = 0;
    if (in->t2_pin_active) {
        adv = second_table(c, load, rpm);
        g->second_table_active = 1;
    } else {
        float param = 0.0f, bias = 0.0f, value = 0.0f;
        int ch = (int)c->secondIgnitionBlendParameter;
        if (ch != CE_GPPWM_ZERO && in->rd != 0 && in->rd(in->rd_ctx, ch, &param)) {
            /* calculateBlend, flat overload: raw table value */
            value = second_table(c, load, rpm);
            bias = ce_curve_s16_u08(c->secondIgnitionBlendBins, 10.0f, c->secondIgnitionBlendValues, 0.5f,
                                    CE_BLEND_FACTOR_N, param);
        } else {
            param = 0.0f;
        }
        if (bias > 0.0f) {
            adv = ce_fx_interp_clamped(0.0f, adv, 100.0f, value, bias);
            g->second_table_active = 1;
        }
        g->second_blend_param = param;
        g->second_blend_bias = bias;
    }

    /* traction control timing drop and spark skip (tables [speed][slip]) */
    g->traction_drop = ce_tab2_s08_u16_u08(c->tractionControlTimingDrop, 1.0f, c->tractionControlSlipBins,
                                           CE_BM_tractionControlSlipBins, CE_IGX_TC_N, c->tractionControlSpeedBins,
                                           1.0f, CE_IGX_TC_N, in->wheel_slip, in->vss);
    g->traction_skip = ce_tab2_s08_u16_u08(c->tractionControlIgnitionSkip, 1.0f, c->tractionControlSlipBins,
                                           CE_BM_tractionControlSlipBins, CE_IGX_TC_N, c->tractionControlSpeedBins,
                                           1.0f, CE_IGX_TC_N, in->wheel_slip, in->vss);
    adv += g->traction_drop;

    if (in->als_cond)                               /* antilag timing correction */
        adv += ce_tab2_s16_u16_u16(c->ALSTimingRetardTable, CE_S_ALSTimingRetardTable, c->alsIgnRetardrpmBins, 1.0f,
                                   CE_IGX_ALS_N, c->alsIgnRetardLoadBins, 1.0f, CE_IGX_ALS_N, rpm, in->throttle_intent);

    /* ignition blends */
    for (i = 0; i < CE_IGX_BLENDS; i++) {
        ce_blend_result r = ce_blend_calc(c, CE_BLEND_IGN(i), rpm, load, in->rd, in->rd_ctx);

        g->blend_param[i] = r.parameter;
        g->blend_bias[i] = r.bias;
        g->blend_out[i] = r.value;
        g->blend_y[i] = r.y_axis;
        adv += r.value;
    }

    /* the separate idle table, blended to the running one by TPS */
    if (CE_B(c, useSeparateAdvanceForIdle) && (in->idle_idling_or_taper || in->idle_coasting_adv)) {
        float idle_adv = ce_curve_u08_f32(c->idleAdvanceBins, CE_BM_idleAdvanceBins, c->idleAdvance, 1.0f,
                                          CE_IGX_IDLE_N, rpm);
        if (in->tps_ok) {
            float thr = (float)c->idlePidDeactivationTpsThreshold;
            adv = ce_fx_interp_clamped(thr / 2.0f, idle_adv, thr, adv, in->tps);
        }
    }
    /* table dots for the tuner (#8198) */
    if (CE_B(c, useSeparateAdvanceForIdle) && in->idle_idling_or_taper) {
        g->rpm_idle_dot = ce_f2i(rpm);
        g->rpm_dot = -1;
        g->load_dot = -1.0f;
    } else {
        g->rpm_idle_dot = -1;
        g->rpm_dot = ce_f2i(rpm);
        g->load_dot = load;
    }

    if (CE_B(c, launchControlEnabled) && CE_B(c, enableLaunchRetard)) {
        float launch_angle = c->launchTimingRetard;
        if (in->pre_launch) {
            float start = (float)c->launchRpm - (float)c->launchRpmWindow;
            float end = (float)c->launchRpm - (float)c->launchCorrectionsEndRpm;
            if (start <= rpm) {
                if (CE_B(c, launchSmoothRetard) && rpm <= end)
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
    if (CE_B(c, torqueReductionEnabled) && in->flat_shift) {
        *out = in->flat_shift_retard;
        return 1;
    }
    if (CE_B(c, nitrousControlEnabled) && in->nitrous_cond)
        adv -= c->nitrousIgnitionRetard;
    adv += in->vvl_modifier;
    *out = adv;
    return 1;
}

int ce_igx_cranking_advance(ce_igx *g, const ce_cfg *c, const ce_igx_in *in, float *out)
{
    ce_igx_in at_cranking;
    float to_running, cranking_rpm = (float)c->crank_rpm, cranking_angle = (float)c->crank_advance * 0.1f;

    if (CE_B(c, useSeparateAdvanceForCranking)) {
        *out = ce_curve_u16_s16(c->crankingAdvanceBins, 1.0f, c->crankingAdvance, CE_S_crankingAdvance,
                                CE_IGX_CRANK_N, in->rpm);
        return 1;
    }
    /* interpolate the cranking angle to the running one at cranking.rpm, for a faster start */
    at_cranking = *in;
    at_cranking.rpm = cranking_rpm;
    if (!ce_igx_running_advance(g, c, &at_cranking, &to_running))
        return 0;
    *out = ce_fx_interp_clamped(in->min_cranking_rpm, cranking_angle, cranking_rpm, to_running, in->rpm);
    return 1;
}

float ce_igx_clt_correction(const ce_cfg *c, const ce_igx_in *in)
{
    if (!in->clt_ok)
        return 0.0f;
    return ce_tab2_s16_s16_u08(c->ignitionCltCorrTable, CE_S_ignitionCltCorrTable, c->ignitionCltCorrTempBins, 1.0f,
                               CE_IGX_CLT_T, c->ignitionCltCorrLoadBins, CE_BM_ignitionCltCorrLoadBins, CE_IGX_CLT_L,
                               in->clt, in->load);
}

float ce_igx_advance_corrections(ce_igx *g, const ce_cfg *c, const ce_igx_in *in)
{
    g->clt_corr = ce_igx_clt_correction(c, in);   /* updateAdvanceCorrections() */
    if (!in->iat_ok)
        g->iat_corr = 0.0f;
    else
        g->iat_corr = ce_tab2_s16_s08_u08(c->ignitionIatCorrTable, CE_S_ignitionIatCorrTable, c->ignitionIatCorrTempBins,
                                          1.0f, CE_IGX_IAT_T, c->ignitionIatCorrLoadBins, CE_BM_ignitionIatCorrLoadBins,
                                          CE_IGX_IAT_L, in->iat, in->load);
    g->pid_corr = in->timing_pid_corr;
    g->dfco_retard = in->dfco_retard;
    return g->iat_corr + g->clt_corr + g->pid_corr - g->dfco_retard - in->burst_knock_retard -
           in->rolling_launch_retard;
}

float ce_igx_get_advance(ce_igx *g, const ce_cfg *c, const ce_igx_in *in)
{
    float angle, corr;

    if (ce_fisnan(in->load))
        return 0.0f;
    if (c->timing_mode == 1)                        /* TM_FIXED */
        return (float)c->fixed_adv * 0.1f;          /* no corrections */
    if (in->cranking) {
        if (!ce_igx_cranking_advance(g, c, in, &angle))
            return 0.0f;
    } else {
        if (!ce_igx_running_advance(g, c, in, &angle))
            return 0.0f;
    }
    if (!in->cranking || CE_B(c, useAdvanceCorrectionsForCranking)) {
        corr = ce_igx_advance_corrections(g, c, in);
        if (!ce_fisnan(corr))
            angle += corr;
    }
    return angle;
}

float ce_igx_wrapped_advance(ce_igx *g, const ce_cfg *c, const ce_igx_in *in)
{
    float a = ce_igx_get_advance(g, c, in) * in->lua_mult + in->lua_add;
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

/* ignTrims[cyl].table: the 12 tables are 12 fields */
static const ce_t_S08 *trim_table(const ce_cfg *c, int cyl)
{
    switch (cyl) {
    case 0: return c->ignTrims1_table;
    case 1: return c->ignTrims2_table;
    case 2: return c->ignTrims3_table;
    case 3: return c->ignTrims4_table;
    case 4: return c->ignTrims5_table;
    case 5: return c->ignTrims6_table;
    case 6: return c->ignTrims7_table;
    case 7: return c->ignTrims8_table;
    case 8: return c->ignTrims9_table;
    case 9: return c->ignTrims10_table;
    case 10: return c->ignTrims11_table;
    default: return c->ignTrims12_table;
    }
}

float ce_igx_cyl_trim(const ce_cfg *c, int cyl, float rpm, float load)
{
    if (cyl < 0 || cyl >= CE_IGX_CYL)
        return 0.0f;
    return ce_tab2_s08_u16_u16(trim_table(c, cyl), CE_S_ignTrims1_table, c->ignTrimRpmBins, 1.0f, CE_IGX_TRIM_N,
                               c->ignTrimLoadBins, 1.0f, CE_IGX_TRIM_N, rpm, load);
}

float ce_igx_trailing_angle(const ce_cfg *c, float rpm, float load, int load_ok)
{
    if (!load_ok)
        return 10.0f;                               /* rusEFI's default for a NaN load */
    return ce_tab2_s08_u08_u08(c->trailingSparkTable, CE_S_trailingSparkTable, c->trailingSparkRpmBins,
                               CE_BM_trailingSparkRpmBins, CE_IGX_TRAIL_N, c->trailingSparkLoadBins,
                               CE_BM_trailingSparkLoadBins, CE_IGX_TRAIL_N, rpm, load);
}

float ce_igx_hw_latency_angle(const ce_cfg *c, float one_degree_us)
{
    float corr;
    if (!(one_degree_us > 0.0f))
        return 0.0f;                                /* rusEFI only filters NaN (0 us per degree with a latency gives +inf there); here <= 0 gives 0 */
    corr = (float)c->sparkHardwareLatencyCorrection / one_degree_us;
    if (ce_fisnan(corr) || !ce_fisfinite(corr))
        return 0.0f;
    return corr;
}

float ce_igx_spark_dwell(ce_igx *g, const ce_cfg *c, const ce_igx_in *in, int cranking)
{
    float rpm = in->rpm, ms;

    if (cranking) {
        ms = (float)c->crank_dwell * 0.001f;        /* ignitionDwellForCrankingMs: page 1's crank_dwell (us) */
    } else if (CE_B(c, dwellDutyModeEnabled)) {
        float interval;
        /* duty mode: dwell = duty% x (engine cycle / sparks per cycle) */
        if (ce_fisnan(rpm) || !(rpm > 0.0f) || !(in->sparks_per_cycle > 0.0f))
            return 0.0f;
        interval = 360.0f * (1000.0f * 60.0f / 360.0f / rpm) * (CE_B(c, twoStroke) ? 1.0f : 2.0f) /
                   in->sparks_per_cycle;
        g->base_dwell = (float)c->dwellDutyPercent / 100.0f * interval;
        g->dwell_volt_corr = 1.0f;
        ms = g->base_dwell;
    } else {
        if (ce_fisnan(rpm))
            return 0.0f;
        g->base_dwell = ce_curve_u16_u16(c->sparkDwellRpmBins, 1.0f, c->sparkDwellValues, CE_S_sparkDwellValues,
                                         CE_IGX_DWELL_N, rpm);
        g->dwell_volt_corr = ce_curve_u08_u08(c->dwellVoltageCorrVoltBins, CE_BM_dwellVoltageCorrVoltBins,
                                              c->dwellVoltageCorrValues, CE_S_dwellVoltageCorrValues, CE_IGX_DWELL_N,
                                              in->battery_v);
        if (g->dwell_volt_corr < 0.1f)              /* for compat (table full of zeroes) */
            g->dwell_volt_corr = 1.0f;
        ms = g->base_dwell * g->dwell_volt_corr;
    }
    if (ce_fisnan(ms) || ms <= 0.0f)
        return 0.0f;                                /* e.g. during an engine configuration reset */
    return ms;
}

void ce_igx_update_dwell(ce_igx *g, const ce_cfg *c, const ce_igx_in *in, int cranking)
{
    g->spark_dwell = ce_igx_spark_dwell(g, c, in, cranking);
    if (ce_fisnan(in->rpm) || !(in->rpm > 0.0f))
        g->dwell_angle = 0.0f;                      /* rusEFI: NaN for a NaN rpm */
    else
        g->dwell_angle = g->spark_dwell / (1000.0f * 60.0f / 360.0f / in->rpm);
}

int ce_igx_multispark_count(ce_igx *g, const ce_cfg *c, float rpm)
{
    float delay, dwell, per_deg, avail, one, fit;
    float max_rpm = CE_F_multisparkMaxRpm(c), max_extra_f = (float)c->multisparkMaxExtraSparkCount;
    p_u32 floored, max_extra;

    if (!(CE_B(c, multisparkEnable) && rpm <= max_rpm && max_extra_f > 0.0f))
        return 0;
    if (!(rpm > 0.0f) && !(rpm < 0.0f))
        return 0;                                   /* zero rpm: the engine speed is not known yet */
    delay = 1000.0f * CE_F_multisparkSparkDuration(c);
    dwell = 1000.0f * CE_F_multisparkDwell(c);
    g->ms_delay_us = delay;
    g->ms_dwell_us = dwell;
    g->ms_dwell_ms = CE_F_multisparkDwell(c);
    per_deg = (60e6f / 360.0f) / rpm;               /* us per degree */
    avail = per_deg * (float)c->multisparkMaxSparkingAngle;   /* time for the extra sparks */
    one = delay + dwell;                            /* one spark */
    max_extra = ce_f2u(max_extra_f);
    if (!(one > 0.0f))
        return (int)max_extra;
    fit = avail / one;
    floored = ce_f2u(fit);                          /* floor: undershoot, not overshoot */
    return (int)(floored < max_extra ? floored : max_extra);
}

/* ---- rotational idle ---- */

int ce_ri_engage(ce_igx *g, const ce_cfg *c, float clt, float throttle_intent)
{
    g->ri_engaged = 0;
    g->ri_too_slow = g->ri_too_fast = g->ri_too_low_clt = g->ri_too_hot = g->ri_tps_too_high = 0;
    if (!CE_B(c, rotationalIdleController_enabled))
        return 0;
    /* TODO in rusEFI: deadbands on these */
    if (CE_B(c, rotationalIdleController_auto_engage_clt_enable)) {
        if (clt > (float)c->rotationalIdleController_auto_engage_clt) {
            g->ri_engaged = 1;
            return 1;
        }
        g->ri_too_low_clt = 1;
    }
    if (CE_B(c, rotationalIdleController_auto_engage)) {
        if (throttle_intent <= (float)c->rotationalIdleController_max_tps) {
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

static int pattern_skip(const ce_cfg *c, p_u32 counter)
{
    int result = 0;

    if (calc_skip(counter + (p_u32)c->rotationalIdleController_accumulators1_acc_offset,
                  (int)c->rotationalIdleController_accumulators1_acc_max,
                  (int)c->rotationalIdleController_accumulators1_acc_adder))
        result = 1;
    if (calc_skip(counter + (p_u32)c->rotationalIdleController_accumulators2_acc_offset,
                  (int)c->rotationalIdleController_accumulators2_acc_max,
                  (int)c->rotationalIdleController_accumulators2_acc_adder))
        result = 1;
    if (calc_skip(counter + (p_u32)c->rotationalIdleController_accumulators3_acc_offset,
                  (int)c->rotationalIdleController_accumulators3_acc_max,
                  (int)c->rotationalIdleController_accumulators3_acc_adder))
        result = 1;
    return result;
}

int ce_ri_skip_spark(ce_igx *g, const ce_cfg *c, float clt, float throttle_intent)
{
    p_u32 counter = g->ri_spark_counter++;
    if (c->rotationalIdleController_cut_mode == CE_RI_FUEL)
        return 0;
    if (!ce_ri_engage(g, c, clt, throttle_intent))
        return 0;
    return pattern_skip(c, counter);
}

int ce_ri_skip_fuel(ce_igx *g, const ce_cfg *c, float clt, float throttle_intent)
{
    p_u32 counter = g->ri_fuel_counter++;
    if (c->rotationalIdleController_cut_mode == CE_RI_SPARK)
        return 0;
    if (!ce_ri_engage(g, c, clt, throttle_intent))
        return 0;
    return pattern_skip(c, counter);
}
