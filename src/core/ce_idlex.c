/* ce_idlex.c - rusEFI's idle controller (universal C).
 * Translated from rusEFI firmware/controllers/actuators/idle_thread.cpp, idle_thread.h and
 * idle_state.txt at 4185dc5, (C) rusEFI contributors, GPL v3. Deviations from rusEFI:
 * the class and its Mockable interface are a struct and functions; sensors, the engine
 * state (ce_ix_env) and time (p_u64 microseconds) are arguments; the fan relays arrive as
 * "pin valid and on" flags; modeled-flow idle (needs rusEFI's Biquad), LTIT, the
 * hardware CI shortcut and the stepper/DC output (applyIACposition) are not translated;
 * TunerStudio output channels are the ce_ix fields; the PID kind is selected at
 * init(): rusEFI re-selects it per call from useCicPidForIdle, here a change of that
 * setting needs a new ce_ix_init(). */
#include "ce_idlex.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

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

void ce_ix_init(ce_ix *x, const ce_ix_cfg *cfg)
{
    x->cfg = cfg;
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
    ce_fpid_init(&x->pid, &cfg->rpm_pid, cfg->use_cic ? CE_FPID_CIC : CE_FPID_INDUSTRIAL);
    ce_fpid_init(&x->timing_pid, &cfg->timing_pid, CE_FPID_PARALLEL);
}

void ce_ix_config_changed(ce_ix *x, const ce_fpid_cfg *previous_pid)
{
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

ce_ix_target ce_ix_get_target(ce_ix *x, float clt)
{
    const ce_ix_cfg *c = x->cfg;
    ce_ix_target t;
    float target, upper, entry, exit_rpm;

    x->target_rpm_by_clt = ce_f2i(ce_fx_interp(c->clt_idle_rpm_bins, c->clt_idle_rpm, CE_IX_CLT, clt));
    x->target_rpm_ac = x->env.ac_button ? ce_f2i(c->ac_idle_rpm_target) : 0;
    /* the target is the higher of the two (rusEFI: "running as RPM target, not as a bump") */
    target = (float)(x->target_rpm_by_clt < x->target_rpm_ac ? x->target_rpm_ac : x->target_rpm_by_clt);
    upper = c->rpm_upper_limit;
    entry = target + upper;
    exit_rpm = target + 1.5f * upper;              /* higher exit than entry: hysteresis */
    if (c->return_target_ramp) {
        /* a Timer that was never reset is "far in the past" */
        float since = x->time_in_idle_set ? (float)(x->env.now_us - x->time_in_idle_us) / US_F : 1e9f;
        target += x->return_ramp_start_fraction *
                  iclamp(0.0f, upper, c->return_target_ramp_duration, 0.0f, since);
    }
    x->idle_target = ce_f2i(target);               /* uint16_t casts */
    x->idle_entry = ce_f2i(entry);
    x->idle_exit = ce_f2i(exit_rpm);
    t.closed_loop = target;
    t.entry_rpm = entry;
    t.exit_rpm = exit_rpm;
    return t;
}

int ce_ix_phase(ce_ix *x, float rpm, ce_ix_target t, int tps_ok, float tps, float vss, float taper)
{
    const ce_ix_cfg *c = x->cfg;
    int clutch;

    if (!x->env.running)
        return CE_IX_CRANKING;
    x->bad_tps = !tps_ok;
    if (x->bad_tps)
        return CE_IX_RUNNING;                      /* a failed TPS: assume running */
    if (tps > c->tps_threshold)
        return CE_IX_RUNNING;
    clutch = x->env.clutch_down;
    if (rpm > t.exit_rpm)
        x->looks_like_coasting = 1;
    else if (rpm < t.entry_rpm)
        x->looks_like_coasting = 0;
    x->looks_like_crank_to_idle = taper < 1.0f;
    if (x->looks_like_coasting && !x->looks_like_crank_to_idle && !clutch)
        return CE_IX_COASTING;
    x->looks_like_running = !clutch && (c->max_vss > 0.0f || c->max_vss < 0.0f) && vss > c->max_vss;
    if (x->looks_like_running)
        return CE_IX_RUNNING;
    if (x->looks_like_crank_to_idle)
        return CE_IX_TAPER_PH;
    /* soft entry into closed loop */
    if (is_zero(x->crank_taper_end_time)) {
        x->crank_taper_end_time = x->env.secs_since_cranking;
        x->timing_soft_entry_end_time = x->crank_taper_end_time + c->timing_soft_entry;
    }
    return CE_IX_IDLING;
}

float ce_ix_taper_fraction(const ce_ix *x, float clt)
{
    float d = ce_fx_interp(x->cfg->taper_bins, x->cfg->taper_duration, CE_IX_TAPER, clt);
    /* cefi: d == 0 would be a division by zero (infinity in rusEFI, NaN for 0/0: both
       come out as NaN (0/0) or an infinite fraction (the latter is "complete");
       cefi picks "complete" for both) */
    if (!(d < 0.0f || d > 0.0f))
        return 1000000.0f;
    return x->env.revs_since_start / d;
}

float ce_ix_cranking_open_loop(const ce_ix *x, float clt)
{
    return ce_fx_interp(x->cfg->crank_bins, x->cfg->crank_corr, CE_IX_CRANK, clt);
}

float ce_ix_running_open_loop(ce_ix *x, int phase, float rpm, float clt, int tps_ok, float tps)
{
    const ce_ix_cfg *c = x->cfg;
    float running, tps_taper, since, after_hold;
    p_u64 now = x->env.now_us;

    running = ce_f3d(c->corr_table, c->corr_rpm_bins, CE_IX_CORR_RPM, (float)x->last_target_rpm,
                     c->corr_clt_bins, CE_IX_CORR_CLT, clt);
    if (x->env.ac_button && (phase == CE_IX_IDLING || phase == CE_IX_TAPER_PH))
        running += c->ac_extra_offset;
    if (x->env.fan1_on)
        running += c->fan1_extra;
    if (x->env.fan2_on)
        running += c->fan2_extra;
    running += x->lua_add;
    running += x->park_neutral ? c->park_neutral_offset : 0.0f;
    if (x->env.antilag)
        running += c->als_idle_add;
    /* 'dashpot' (hold + decay) for coasting -> idle */
    tps_taper = tps_ok ? tps : 0.0f;
    if (phase == CE_IX_RUNNING)
        x->last_time_running_us = now;
    if (tps_taper <= c->tps_threshold) {
        /* imitate a slow pedal release (time + 1 us: never zero) */
        since = (float)(now - x->last_time_running_us + 1u) / US_F;
        after_hold = since - c->hold_time;
        tps_taper = iclamp(0.0f, c->tps_threshold, c->decay_time, tps_taper, after_hold);
    }
    x->iac_by_tps_taper = iclamp(0.0f, 0.0f, c->tps_threshold, c->iac_by_tps_taper, tps_taper);
    running += x->iac_by_tps_taper;
    x->iac_by_rpm_taper = iclamp(c->rpm_upper_limit, 0.0f, c->rpm_upper_limit,
                                               c->air_by_rpm_taper, rpm);
    running += x->iac_by_rpm_taper;
    return clamp_percent(running);
}

float ce_ix_open_loop(ce_ix *x, int phase, float rpm, float clt, int tps_ok, float tps, float taper)
{
    const ce_ix_cfg *c = x->cfg;
    float cranking = ce_ix_cranking_open_loop(x, clt);
    float running;

    x->is_cranking = phase == CE_IX_CRANKING;
    x->is_idle_coasting = phase == CE_IX_COASTING;
    if (x->is_cranking)
        return cranking;
    x->is_iac_table_for_coasting = c->use_table_for_coasting && x->is_idle_coasting;
    if (x->is_iac_table_for_coasting) {
        float pos = ce_fx_interp(c->coast_bins, c->coast_vals, CE_IX_CLT, rpm);
        if (x->env.ac_button)
            pos += c->ac_extra_offset;
        return clamp_percent(pos);
    }
    running = ce_ix_running_open_loop(x, phase, rpm, clt, tps_ok, tps);
    return iclamp(0.0f, cranking, 1.0f, running, taper);
}

float ce_ix_timing_adjust(ce_ix *x, float rpm, float target_rpm, int phase)
{
    const ce_ix_cfg *c = x->cfg;

    if (!c->use_timing_pid)
        return 0.0f;
    if (phase != CE_IX_IDLING) {
        ce_fpid_reset(&x->timing_pid);
        return 0.0f;
    }
    if (c->timing_soft_entry > 0.0f)
        ce_fpid_set_err_amp(&x->timing_pid,
            iclamp(x->crank_taper_end_time, 0.0f, x->timing_soft_entry_end_time, 1.0f,
                                 x->env.secs_since_cranking));
    return ce_fpid_out(&x->timing_pid, target_rpm, rpm, c->fast_dt);
}

float ce_ix_timing_adjust_cached(ce_ix *x, float rpm)
{
    return ce_ix_timing_adjust(x, rpm, (float)x->last_target_rpm, x->last_phase);
}

int ce_ix_is_idling_or_taper(const ce_ix *x)
{
    return x->last_phase == CE_IX_IDLING || (x->cfg->taper_tables && x->last_phase == CE_IX_TAPER_PH);
}

int ce_ix_is_coasting_advance(const ce_ix *x)
{
    return x->last_phase == CE_IX_COASTING && x->cfg->advance_while_coasting;
}

float ce_ix_closed_loop(ce_ix *x, int phase, float tps, float rpm, float target, float load)
{
    const ce_ix_cfg *c = x->cfg;
    float err_amp, v, since;
    p_u64 now = x->env.now_us;

    if (x->should_reset_pid && !x->was_reset_pid) {
        /* reset only if the I term is not positive (a positive one keeps the rpm from dropping) */
        x->need_reset = x->pid.i_term <= 0.0f || x->should_reset_pid;
        if (x->need_reset)
            ce_fpid_reset(&x->pid);
        x->should_reset_pid = 0;
        x->was_reset_pid = 1;
    }
    x->pid.antiwindup_freq = c->antiwindup_freq;
    x->pid.deriv_filter_loss = c->deriv_filter_loss;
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
        x->in_dead_zone = !acs && ce_fabs(d) <= c->dead_zone;
    }
    if (x->in_dead_zone) {
        x->idle_state = CE_IX_ST_RPM_DEAD_ZONE;
        return x->last_auto_position;
    }
    err_amp = 1.0f;
    if (rpm < target)
        err_amp += c->extra_for_low_rpm / 100.0f;  /* PERCENT_MULT */
    if (x->was_reset_pid) {
        x->restore_after_reset_us = now;
        x->was_reset_pid = 0;
    }
    since = (float)(now - x->restore_after_reset_us);
    err_amp = iclamp(0.0f, 0.0f, 1000000.0f, err_amp, since);   /* MS2US(1000) */
    ce_fpid_set_err_amp(&x->pid, err_amp);
    v = ce_fpid_out(&x->pid, target, rpm, c->fast_dt);
    x->idle_state = CE_IX_ST_PID_VALUE;
    x->might_reset_pid = 1;
    if (c->use_mult_table) {
        float mult = ce_f3d(c->mult_table, c->mult_load_bins, CE_IX_MULT, load, c->mult_rpm_bins,
                            CE_IX_MULT, rpm);
        v = iclamp(0.0f, 0.0f, 1.0f, v, mult);
    }
    /* PID deactivation threshold as a smooth taper for TPS transients */
    v = iclamp(0.0f, v, c->tps_threshold, 0.0f, tps);
    x->last_auto_position = v;
    return v;
}

float ce_ix_position(ce_ix *x, float rpm, float clt, int tps_ok, float tps, float vss, float load)
{
    const ce_ix_cfg *c = x->cfg;
    ce_ix_target t;
    float taper, pos, upper;
    int phase;

    x->pid.i_term_min = c->iterm_min;
    x->pid.i_term_max = c->iterm_max;
    t = ce_ix_get_target(x, clt);
    x->last_target_rpm = ce_f2i(t.closed_loop);
    taper = ce_ix_taper_fraction(x, clt);
    phase = ce_ix_phase(x, rpm, t, tps_ok, tps, vss, taper);
    x->is_idling = phase == CE_IX_IDLING || phase == CE_IX_TAPER_PH;
    if (phase != x->last_phase && phase == CE_IX_IDLING) {
        /* just entered idle: start the target ramp from where the engine is now */
        float normal;
        upper = c->rpm_upper_limit;
        normal = t.entry_rpm - upper;
        x->return_ramp_start_fraction = upper > 0.0f ? ce_fclamp((rpm - normal) / upper, 0.0f, 1.0f) : 0.0f;
        x->time_in_idle_us = x->env.now_us;
        x->time_in_idle_set = 1;
        if (c->return_target_ramp) {
            t = ce_ix_get_target(x, clt);
            x->last_target_rpm = ce_f2i(t.closed_loop);
        }
    }
    x->last_phase = phase;
    pos = ce_ix_open_loop(x, phase, rpm, clt, tps_ok, tps, taper);
    x->base_position = pos;
    if (tps_ok && c->idle_mode == CE_IX_MODE_AUTO) {
        float cl = ce_ix_closed_loop(x, phase, tps, rpm, t.closed_loop, load);
        x->closed_loop_out = cl;
        pos += cl;
    } else {
        x->is_closed_loop = 0;
    }
    pos = clamp_percent(pos);
    x->current_position = pos;
    return pos;
}
