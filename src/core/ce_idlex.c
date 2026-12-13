/* ce_idlex.c - rusEFI's idle controller (universal C).
 * Translated from rusEFI firmware/controllers/actuators/idle_thread.cpp, idle_thread.h and
 * idle_state.txt at 4185dc5, (C) rusEFI contributors, GPL v3. Deviations from rusEFI:
 * the class and its Mockable interface are a struct and functions; sensors, the engine
 * state (ce_ix_env) and time (p_u64 microseconds) are arguments; the fan relays arrive as
 * "pin valid and on" flags; the modeled-flow idle is ce_mfi (ce_thrm.h); LTIT, the
 * hardware CI shortcut and the stepper/DC output (applyIACposition) are not translated;
 * TunerStudio output channels are the ce_ix fields; the PID kind is selected at
 * init(): rusEFI re-selects it per call from useCicPidForIdle, here a change of that
 * setting needs a new ce_ix_init(). The settings are the tune's (ce_p2_idle.h), read in place; the two PIDs read
 * views of idleRpmPid and idleTimingPid that are rebuilt from the tune on every call that runs them. */
#include "ce_idlex.h"
#include "ce_fmath.h"
#include "ce_fuel.h"
#include "ce_tab.h"

#define US_F 1000000.0f

static float clamp_percent(float v)
{
    return ce_fclamp(v, 0.0f, 100.0f);
}

/* rusEFI interpolateClamped. Deviation: a NaN x (rpm, tps or a time from the caller) would
   reach (y1-y2)/(x1-x2), which is 0/0 when x1 == x2 (rusEFI always passes x1 == x2 for
   airByRpmTaper, and tps_threshold 0 does it for the TPS tapers): a float division by
   zero. cefi returns y1 for a NaN x (rusEFI: NaN), i.e. "no taper". */
static float iclamp(float x1, float y1, float x2, float y2, float x)
{
    if (ce_fisnan(x))
        return y1;
    return ce_fx_interp_clamped(x1, y1, x2, y2, x);
}

/* x == 0 for a float, without -Wfloat-equal */
static int is_zero(float x)
{
    return !(x < 0.0f || x > 0.0f);
}

/* idlePidDeactivationTpsThreshold (also read by ce_igx: one field) */
static float tps_threshold(const ce_cfg *c)
{
    return (float)c->idlePidDeactivationTpsThreshold;
}

static void views(ce_ix *x, const ce_cfg *c)
{
    CE_FPID_VIEW(&x->pid_cfg, c, idleRpmPid);
    CE_FPID_VIEW(&x->timing_cfg, c, idleTimingPid);
}

void ce_ix_init(ce_ix *x, const ce_cfg *c)
{
    x->env.now_us = 0;
    x->env.running = 0;
    x->env.revs_since_start = 0.0f;
    x->env.secs_since_cranking = 0.0f;
    x->env.ac_button = 0;
    x->env.ac_secs_since_change = 1000.0f;
    x->env.fan1_on = x->env.fan2_on = 0;
    x->env.clutch_down = 0;
    x->env.antilag = 0;
    x->park_neutral = 0;
    x->last_phase = CE_IX_CRANKING;
    x->restore_after_reset_us = 0;
    x->last_time_running_us = 0;
    x->time_in_idle_us = 0;
    x->time_in_idle_set = 0;
    x->crank_taper_end_time = 0.0f;
    x->timing_soft_entry_end_time = 0.0f;
    x->return_ramp_start_fraction = 1.0f;
    x->last_auto_position = 0.0f;
    x->last_target_rpm = 0;
    x->lua_add = 0.0f;
    x->idle_state = CE_IX_ST_INIT;
    x->base_position = x->iac_by_tps_taper = x->iac_by_rpm_taper = 0.0f;
    x->closed_loop_out = x->current_position = 0.0f;
    x->might_reset_pid = x->should_reset_pid = x->was_reset_pid = 0;
    x->is_cranking = x->is_iac_table_for_coasting = x->need_reset = x->in_dead_zone = 0;
    x->bad_tps = x->looks_like_running = x->looks_like_coasting = x->looks_like_crank_to_idle = 0;
    x->is_idle_coasting = x->is_closed_loop = x->is_idling = 0;
    x->target_rpm_by_clt = x->target_rpm_ac = 0;
    x->idle_target = x->idle_entry = x->idle_exit = 0;
    views(x, c);
    ce_fpid_init(&x->pid, &x->pid_cfg, CE_B(c, useCicPidForIdle) ? CE_FPID_CIC : CE_FPID_INDUSTRIAL);
    ce_fpid_init(&x->timing_pid, &x->timing_cfg, CE_FPID_PARALLEL);
    ce_mfi_init(&x->mfi, c);
}

void ce_ix_config_changed(ce_ix *x, const ce_cfg *c, const ce_fpid_cfg *previous_pid)
{
    views(x, c);
    x->should_reset_pid = previous_pid == 0 || !ce_fpid_same(&x->pid, previous_pid);
}

/* the idle part of Engine::resetLua() */
void ce_ix_reset_lua(ce_ix *x)
{
    x->lua_add = 0.0f;
    x->park_neutral = 0;
}

void ce_ix_engine_stop(ce_ix *x)
{
    ce_fpid_reset(&x->pid);
}

ce_ix_target ce_ix_get_target(ce_ix *x, const ce_cfg *c, float clt)
{
    ce_ix_target t;
    float target, upper, entry, exit_rpm;

    x->target_rpm_by_clt = ce_f2i(ce_curve_s16_u08(c->cltIdleRpmBins, 1.0f, c->cltIdleRpm, CE_S_cltIdleRpm,
                                                   CE_IX_CLT, clt));
    x->target_rpm_ac = x->env.ac_button ? ce_f2i((float)c->acIdleRpmTarget) : 0;
    /* the target is the higher of the two (rusEFI: "running as RPM target, not as a bump") */
    target = (float)(x->target_rpm_by_clt < x->target_rpm_ac ? x->target_rpm_ac : x->target_rpm_by_clt);
    upper = (float)c->idlePidRpmUpperLimit;
    entry = target + upper;
    exit_rpm = target + 1.5f * upper;              /* higher exit than entry: hysteresis */
    if (CE_B(c, idleReturnTargetRamp)) {
        /* a Timer that was never reset is "far in the past" */
        float since = x->time_in_idle_set ? (float)(x->env.now_us - x->time_in_idle_us) / US_F : 1e9f;
        target += x->return_ramp_start_fraction *
                  iclamp(0.0f, upper, CE_F_idleReturnTargetRampDuration(c), 0.0f, since);
    }
    x->idle_target = ce_f2i(target);               /* uint16_t casts */
    x->idle_entry = ce_f2i(entry);
    x->idle_exit = ce_f2i(exit_rpm);
    t.closed_loop = target;
    t.entry_rpm = entry;
    t.exit_rpm = exit_rpm;
    return t;
}

int ce_ix_phase(ce_ix *x, const ce_cfg *c, float rpm, ce_ix_target t, int tps_ok, float tps, float vss, float taper)
{
    int clutch;
    float max_vss = (float)c->maxIdleVss;

    if (!x->env.running)
        return CE_IX_CRANKING;
    x->bad_tps = !tps_ok;
    if (x->bad_tps)
        return CE_IX_RUNNING;                      /* a failed TPS: assume running */
    if (tps > tps_threshold(c))
        return CE_IX_RUNNING;
    clutch = x->env.clutch_down;
    if (rpm > t.exit_rpm)
        x->looks_like_coasting = 1;
    else if (rpm < t.entry_rpm)
        x->looks_like_coasting = 0;
    x->looks_like_crank_to_idle = taper < 1.0f;
    if (x->looks_like_coasting && !x->looks_like_crank_to_idle && !clutch)
        return CE_IX_COASTING;
    x->looks_like_running = !clutch && (max_vss > 0.0f || max_vss < 0.0f) && vss > max_vss;
    if (x->looks_like_running)
        return CE_IX_RUNNING;
    if (x->looks_like_crank_to_idle)
        return CE_IX_TAPER_PH;
    /* soft entry into closed loop */
    if (is_zero(x->crank_taper_end_time)) {
        x->crank_taper_end_time = x->env.secs_since_cranking;
        x->timing_soft_entry_end_time = x->crank_taper_end_time + c->idleTimingSoftEntryTime;
    }
    return CE_IX_IDLING;
}

float ce_ix_taper_fraction(const ce_ix *x, const ce_cfg *c, float clt)
{
    float d = ce_curve_f32_u16(c->afterCrankingIACtaperDurationBins, 1.0f, c->afterCrankingIACtaperDuration, 1.0f,
                               CE_IX_TAPER, clt);
    /* cefi: d == 0 would be a division by zero (infinity in rusEFI, NaN for 0/0: both
       come out as NaN (0/0) or an infinite fraction (the latter is "complete");
       cefi picks "complete" for both) */
    if (!(d < 0.0f || d > 0.0f))
        return 1000000.0f;
    return x->env.revs_since_start / d;
}

float ce_ix_cranking_open_loop(const ce_cfg *c, float clt)
{
    return ce_curve_f32_f32(c->cltCrankingCorrBins, 1.0f, c->cltCrankingCorr, 1.0f, CE_IX_CRANK, clt);
}

float ce_ix_running_open_loop(ce_ix *x, const ce_cfg *c, int phase, float rpm, float clt, int tps_ok, float tps)
{
    float running, tps_taper, since, after_hold, thr = tps_threshold(c);
    float upper = (float)c->idlePidRpmUpperLimit;
    p_u64 now = x->env.now_us;

    /* cltIdleCorrTable [rpm][clt]: rows follow the target rpm (rpmIdleCorrBins x100), columns the coolant */
    running = ce_tab2_f32_f32_u08(c->cltIdleCorrTable, 1.0f, c->cltIdleCorrBins, 1.0f, CE_IX_CORR_CLT,
                                  c->rpmIdleCorrBins, CE_BM_rpmIdleCorrBins, CE_IX_CORR_RPM, clt,
                                  (float)x->last_target_rpm);
    if (x->env.ac_button && (phase == CE_IX_IDLING || phase == CE_IX_TAPER_PH))
        running += (float)c->acIdleExtraOffset;
    if (x->env.fan1_on)
        running += (float)c->fan1ExtraIdle;
    if (x->env.fan2_on)
        running += (float)c->fan2ExtraIdle;
    running += x->lua_add;
    running += x->park_neutral ? c->idleParkNeutralOffset : 0.0f;
    if (x->env.antilag)
        running += (float)c->ALSIdleAdd;
    /* 'dashpot' (hold + decay) for coasting -> idle */
    tps_taper = tps_ok ? tps : 0.0f;
    if (phase == CE_IX_RUNNING)
        x->last_time_running_us = now;
    if (tps_taper <= thr) {
        /* imitate a slow pedal release (time + 1 us: never zero) */
        since = (float)(now - x->last_time_running_us + 1u) / US_F;
        after_hold = since - CE_F_iacByTpsHoldTime(c);
        tps_taper = iclamp(0.0f, thr, CE_F_iacByTpsDecayTime(c), tps_taper, after_hold);
    }
    x->iac_by_tps_taper = iclamp(0.0f, 0.0f, thr, (float)c->iacByTpsTaper, tps_taper);
    running += x->iac_by_tps_taper;
    x->iac_by_rpm_taper = iclamp(upper, 0.0f, upper, c->airByRpmTaper, rpm);
    running += x->iac_by_rpm_taper;
    return clamp_percent(running);
}

float ce_ix_open_loop(ce_ix *x, const ce_cfg *c, int phase, float rpm, float clt, int tps_ok, float tps, float taper)
{
    float cranking = ce_ix_cranking_open_loop(c, clt);
    float running;

    x->is_cranking = phase == CE_IX_CRANKING;
    x->is_idle_coasting = phase == CE_IX_COASTING || (phase == CE_IX_RUNNING && CE_B(c, modeledFlowIdle));
    if (x->is_cranking)
        return cranking;
    x->is_iac_table_for_coasting = CE_B(c, useIacTableForCoasting) && x->is_idle_coasting;
    if (x->is_iac_table_for_coasting) {
        float pos = ce_curve_u08_u08(c->iacCoastingRpmBins, CE_BM_iacCoastingRpmBins, c->iacCoasting, CE_S_iacCoasting,
                                     CE_IX_CLT, rpm);
        if (x->env.ac_button)
            pos += (float)c->acIdleExtraOffset;
        return clamp_percent(pos);
    }
    running = ce_ix_running_open_loop(x, c, phase, rpm, clt, tps_ok, tps);
    return iclamp(0.0f, cranking, 1.0f, running, taper);
}

float ce_ix_timing_adjust(ce_ix *x, const ce_cfg *c, float rpm, float target_rpm, int phase)
{
    if (!CE_B(c, useIdleTimingPidControl))
        return 0.0f;
    views(x, c);
    if (phase != CE_IX_IDLING) {
        ce_fpid_reset(&x->timing_pid);
        return 0.0f;
    }
    if (c->idleTimingSoftEntryTime > 0.0f)
        ce_fpid_set_err_amp(&x->timing_pid,
            iclamp(x->crank_taper_end_time, 0.0f, x->timing_soft_entry_end_time, 1.0f,
                                 x->env.secs_since_cranking));
    if (CE_B(c, modeledFlowIdle))
        return ce_mfi_timing(&x->mfi);
    return ce_fpid_out(&x->timing_pid, target_rpm, rpm, CE_IX_FAST_DT);
}

float ce_ix_timing_adjust_cached(ce_ix *x, const ce_cfg *c, float rpm)
{
    return ce_ix_timing_adjust(x, c, rpm, (float)x->last_target_rpm, x->last_phase);
}

int ce_ix_is_idling_or_taper(const ce_ix *x, const ce_cfg *c)
{
    return x->last_phase == CE_IX_IDLING || (CE_B(c, useSeparateIdleTablesForCrankingTaper) && x->last_phase == CE_IX_TAPER_PH);
}

int ce_ix_is_coasting_advance(const ce_ix *x, const ce_cfg *c)
{
    return x->last_phase == CE_IX_COASTING && CE_B(c, useIdleAdvanceWhileCoasting);
}

float ce_ix_closed_loop(ce_ix *x, const ce_cfg *c, int phase, float tps, float rpm, float target, float load)
{
    float err_amp, v, since;
    p_u64 now = x->env.now_us;

    views(x, c);
    if (x->should_reset_pid && !x->was_reset_pid) {
        /* reset only if the I term is not positive (a positive one keeps the rpm from dropping) */
        x->need_reset = x->pid.i_term <= 0.0f || x->should_reset_pid;
        if (x->need_reset)
            ce_fpid_reset(&x->pid);
        x->should_reset_pid = 0;
        x->was_reset_pid = 1;
    }
    x->pid.antiwindup_freq = c->idle_antiwindupFreq;
    x->pid.deriv_filter_loss = c->idle_derivativeFilterLoss;
    x->is_closed_loop = phase == CE_IX_IDLING;
    if (!x->is_closed_loop) {
        /* do not keep old I and D terms while the PID does not work */
        x->should_reset_pid = 1;
        x->idle_state = CE_IX_ST_TPS_THRESHOLD;
        x->last_auto_position = 0.0f;
        return 0.0f;
    }
    {
        int acs = x->env.ac_secs_since_change < 0.5f;
        float d = rpm - target;
        x->in_dead_zone = !acs && ce_fabs(d) <= (float)c->idlePidRpmDeadZone;
    }
    if (x->in_dead_zone) {
        x->idle_state = CE_IX_ST_RPM_DEAD_ZONE;
        return x->last_auto_position;
    }
    err_amp = 1.0f;
    if (rpm < target)
        err_amp += (float)c->pidExtraForLowRpm / 100.0f;  /* PERCENT_MULT */
    if (x->was_reset_pid) {
        x->restore_after_reset_us = now;
        x->was_reset_pid = 0;
    }
    since = (float)(now - x->restore_after_reset_us);
    err_amp = iclamp(0.0f, 0.0f, 1000000.0f, err_amp, since);   /* MS2US(1000) */
    ce_fpid_set_err_amp(&x->pid, err_amp);
    v = ce_fpid_out(&x->pid, target, rpm, CE_IX_FAST_DT);
    x->idle_state = CE_IX_ST_PID_VALUE;
    x->might_reset_pid = 1;
    if (CE_B(c, useIacPidMultTable)) {
        /* iacPidMultTable [load][rpm] */
        float mult = ce_tab2_u08_u08_u08(c->iacPidMultTable, CE_S_iacPidMultTable, c->iacPidMultRpmBins,
                                         CE_BM_iacPidMultRpmBins, CE_IX_MULT, c->iacPidMultLoadBins, 1.0f, CE_IX_MULT,
                                         rpm, load);
        v = iclamp(0.0f, 0.0f, 1.0f, v, mult);
    }
    /* PID deactivation threshold as a smooth taper for TPS transients */
    v = iclamp(0.0f, v, tps_threshold(c), 0.0f, tps);
    x->last_auto_position = v;
    return v;
}

float ce_ix_position(ce_ix *x, const ce_cfg *c, float rpm, float clt, int tps_ok, float tps, float vss, float load)
{
    ce_ix_target t;
    float taper, pos, upper;
    int phase;
    int modeled = CE_B(c, modeledFlowIdle);

    views(x, c);
    x->pid.i_term_min = (float)c->idlerpmpid_iTermMin;
    x->pid.i_term_max = (float)c->idlerpmpid_iTermMax;
    t = ce_ix_get_target(x, c, clt);
    x->last_target_rpm = ce_f2i(t.closed_loop);
    /* modeled flow does no taper of the open loop */
    taper = modeled ? 1.0f : ce_ix_taper_fraction(x, c, clt);
    phase = ce_ix_phase(x, c, rpm, t, tps_ok, tps, vss, taper);
    x->is_idling = phase == CE_IX_IDLING || phase == CE_IX_TAPER_PH;
    if (phase != x->last_phase && phase == CE_IX_IDLING) {
        /* just entered idle: start the target ramp from where the engine is now */
        float normal;
        upper = (float)c->idlePidRpmUpperLimit;
        normal = t.entry_rpm - upper;
        x->return_ramp_start_fraction = upper > 0.0f ? ce_fclamp((rpm - normal) / upper, 0.0f, 1.0f) : 0.0f;
        x->time_in_idle_us = x->env.now_us;
        x->time_in_idle_set = 1;
        if (CE_B(c, idleReturnTargetRamp)) {
            t = ce_ix_get_target(x, c, clt);
            x->last_target_rpm = ce_f2i(t.closed_loop);
        }
    }
    x->last_phase = phase;
    pos = ce_ix_open_loop(x, c, phase, rpm, clt, tps_ok, tps, taper);
    x->base_position = pos;
    /* modeled flow forces closed loop (IM_AUTO); idleMode bit: 0 = IM_AUTO (open + closed loop), 1 = IM_MANUAL */
    if (tps_ok && (modeled || !CE_B(c, idleMode))) {
        float cl;

        if (modeled && phase != CE_IX_IDLING)
            ce_fpid_reset(&x->pid);
        cl = ce_ix_closed_loop(x, c, phase, tps, rpm, t.closed_loop, load);
        x->closed_loop_out = cl;
        pos += cl;
    } else {
        x->is_closed_loop = 0;
    }
    pos = clamp_percent(pos);
    if (modeled && phase != CE_IX_CRANKING)
        pos = ce_mfi_position(&x->mfi, pos, phase == CE_IX_IDLING, rpm);   /* airmass -> timing and valve position */
    x->current_position = pos;
    return pos;
}
