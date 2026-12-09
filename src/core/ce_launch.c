/* ce_launch.c - launch control, shift torque reduction, nitrous control, antilag and
 * traction control table lookups (universal C).
 * Translated from rusEFI firmware/controllers/algo/launch_control.{h,cpp},
 * shift_torque_reduction_controller.{h,cpp}, nitrous_controller.{h,cpp},
 * antilag_system.{h,cpp}, fuel_math.cpp (getFuelALSCorrection) and
 * ignition/ignition_state.cpp (launch timing, ALS and traction lookups) at 4185dc5
 * (rusefi/rusefi), (C) rusEFI contributors, GPL v3.
 * Deviations from rusEFI:
 *  - No engine singleton and no pins: settings are in config structs, sensor values and
 *    switch states come in the *_in structs (the caller applies pin modes, Lua states and
 *    the gppwm channel reads), time is p_u32 microseconds (ce_prot.h).
 *  - Tables are float arrays (rusEFI: scaled integer storage), table axes are passed
 *    as float bins; gear numbers are ints.
 *  - Traction control: rusEFI stores tractionControlSlipBins as uint16 (autoscale 0.01)
 *    and Map3D multiplies the slip by 100 before the bin search; here the bins are floats
 *    (0.95f, ...) and the slip is compared as is, so at a bin edge the fraction can differ
 *    from rusEFI by one float ULP, and the defaults are not quantised to 0.01.
 *  - Launch: the shift torque reduction settings are read through cfg->trq (the real
 *    ce_trq_cfg), not copied.
 *  - Launch: the isSwitchActivated / isClutchActivated / isBrakePedalActivated /
 *    isValidInputPin telemetry bits are not kept.
 *  - Antilag: an invalid activation mode sets invalid_mode instead of criticalError();
 *    the timing correction is zero while antilag is off (rusEFI keeps the last value,
 *    which is only used while it is on).
 *  - Nitrous: the relay pin and the Lua gauge selection are the caller's; is_nitrous is
 *    the relay state. */
#include "ce_launch.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

/* ====================================================================== launch control */
void ce_launch_cfg_defaults(ce_launch_cfg *c)
{
    c->enabled = 0;
    c->activation_mode = CE_LAUNCH_SWITCH;
    c->speed_threshold = 30.0f;     /* engine_configuration.cpp */
    c->tps_threshold = 3.0f;        /* MIN_launchTpsThreshold */
    c->rpm = 3000;
    c->rpm_window = 500;
    c->rpm_threshold = 0.0f;
    c->corrections_end_rpm = 0;
    c->initial_cut_pct = 0.0f;
    c->final_cut_pct = 0.0f;
    c->spark_cut_enable = 0;
    c->fuel_cut_enable = 0;
    c->fuel_adder_pct = 0.0f;
    c->enable_retard = 0;
    c->timing_retard = 0.0f;
    c->smooth_retard = 0;
    c->trq = 0;
}

void ce_launch_init(ce_launch *l)
{
    l->is_pre_launch = 0;
    l->is_launch = 0;
    l->is_launch_latched = 0;
    l->activate_switch_condition = 0;
    l->rpm_launch_condition = 0;
    l->rpm_pre_launch_condition = 0;
    l->speed_condition = 0;
    l->tps_condition = 0;
    l->retard_threshold_rpm = 0.0f;
    l->spark_skip_ratio = 0.0f;
}

/* we can have the active condition from the switch or the clutch; with VSS-based
   launch it is always true */
p_bool ce_launch_inside_switch(const ce_launch_cfg *c, const ce_launch_in *in)
{
    switch (c->activation_mode) {
    case CE_LAUNCH_SWITCH:
        return in->switch_pin;
    case CE_LAUNCH_CLUTCH:
        return in->clutch_down;
    case CE_LAUNCH_BRAKE:
        return in->brake;
    case CE_LAUNCH_LUA:
        return in->lua;
    default:
        return 1;               /* ALWAYS_ACTIVE_LAUNCH */
    }
}

/* true when the vehicle speed ALLOWS launch control */
p_bool ce_launch_inside_speed(const ce_launch_cfg *c, const ce_launch_in *in)
{
    if (ce_pr_is0(c->speed_threshold)) {
        return 1;               /* speed does not matter */
    }
    return in->speed_valid && c->speed_threshold > in->speed;
}

/* false if the TPS is invalid or not above the preset threshold */
p_bool ce_launch_inside_tps(const ce_launch_cfg *c, const ce_launch_in *in)
{
    if (!in->tps_valid) {
        return 0;
    }
    return c->tps_threshold < in->tps;
}

int ce_launch_rpm_condition(const ce_launch_cfg *c, float rpm)
{
    int pre_launch_rpm;
    if (c->activation_mode == CE_LAUNCH_SWITCH && c->trq != 0 &&
        c->trq->mode == CE_TRQ_LAUNCH && c->trq->enabled && c->trq->arming_rpm <= rpm) {
        /* Shift Torque Reduction shares the launch button (rusEFI #5608) */
        return CE_LC_NOT_MET;
    }
    pre_launch_rpm = c->rpm - c->rpm_window;
    if (rpm < (float)pre_launch_rpm) {
        return CE_LC_NOT_MET;
    } else if ((float)c->rpm <= rpm) {
        return CE_LC_LAUNCH;
    }
    return CE_LC_PRE_LAUNCH;
}

int ce_launch_condition(ce_launch *l, const ce_launch_cfg *c, const ce_launch_in *in,
                        float rpm)
{
    int current = ce_launch_rpm_condition(c, rpm);
    p_bool raw = ce_launch_inside_switch(c, in);

    if (c->rpm_threshold > 0.0f) {
        if (!raw) {
            l->is_launch_latched = 0;
        } else if (!l->activate_switch_condition) {
            l->is_launch_latched = (rpm <= c->rpm_threshold);
        }
    } else {
        l->is_launch_latched = raw;
    }
    l->activate_switch_condition = raw;

    l->rpm_launch_condition = (current == CE_LC_LAUNCH);
    l->rpm_pre_launch_condition = (current == CE_LC_PRE_LAUNCH);
    l->speed_condition = ce_launch_inside_speed(c, in);
    l->tps_condition = ce_launch_inside_tps(c, in);

    if (l->speed_condition && l->is_launch_latched && l->tps_condition) {
        return current;
    }
    return CE_LC_NOT_MET;
}

p_bool ce_launch_owns_shared_trigger(const ce_launch *l, const ce_launch_cfg *c)
{
    /* SWITCH_INPUT_LAUNCH + LAUNCH_BUTTON has its own rpm guard and is excluded */
    p_bool same = c->activation_mode == CE_LAUNCH_CLUTCH && c->trq != 0 &&
                c->trq->mode == CE_TRQ_CLUTCH_DOWN;
    return same && c->enabled && c->rpm_threshold > 0.0f && l->is_launch_latched;
}

float ce_launch_fuel_coefficient(const ce_launch *l, const ce_launch_cfg *c)
{
    return 1.0f + (l->is_launch && c->enabled ? c->fuel_adder_pct / 100.0f : 0.0f);
}

static float spark_skip_ratio(const ce_launch *l, const ce_launch_cfg *c, float rpm)
{
    float result = 0.0f;
    if (c->enabled && c->spark_cut_enable) {
        if (l->is_launch) {
            result = 1.0f;
        } else if (l->is_pre_launch) {
            int start = c->rpm - c->rpm_window;
            if ((float)start <= rpm) {
                float initial = c->initial_cut_pct / 100.0f;
                int end = c->rpm - c->corrections_end_rpm;
                float final_ratio = c->final_cut_pct / 100.0f;
                result = ce_fx_interp_clamped((float)start, initial, (float)end, final_ratio,
                                              rpm);
            }
        }
    }
    return result;
}

void ce_launch_update(ce_launch *l, const ce_launch_cfg *c, const ce_launch_in *in)
{
    float rpm = in->rpm;
    int cond;
    if (!c->enabled) {
        l->is_launch = 0;
        l->is_pre_launch = 0;
        l->is_launch_latched = 0;
        l->activate_switch_condition = 0;
        l->spark_skip_ratio = 0.0f;
        return;
    }
    cond = ce_launch_condition(l, c, in, rpm);
    l->is_launch = (cond == CE_LC_LAUNCH);
    l->is_pre_launch = (cond == CE_LC_PRE_LAUNCH);
    /* and still recalculate in case the user changed the values */
    l->retard_threshold_rpm = (float)c->rpm;
    l->spark_skip_ratio = spark_skip_ratio(l, c, rpm);
}

static p_bool retard_condition(const ce_launch *l, const ce_launch_cfg *c, float rpm)
{
    return l->is_launch && c->enabled && (l->retard_threshold_rpm < rpm);
}

p_bool ce_launch_spark_retard(const ce_launch *l, const ce_launch_cfg *c, float rpm)
{
    return retard_condition(l, c, rpm) && c->spark_cut_enable;
}

p_bool ce_launch_fuel_retard(const ce_launch *l, const ce_launch_cfg *c, float rpm)
{
    return retard_condition(l, c, rpm) && c->fuel_cut_enable;
}

p_bool ce_launch_or_pre(const ce_launch *l, const ce_launch_cfg *c)
{
    return c->enabled && (l->is_launch || l->is_pre_launch);
}

p_bool ce_launch_timing(const ce_launch *l, const ce_launch_cfg *c, float rpm, float advance,
                        float *out)
{
    if (c->enabled && c->enable_retard) {
        float launch_angle = c->timing_retard;
        if (l->is_pre_launch) {
            int start = c->rpm - c->rpm_window;
            int end = c->rpm - c->corrections_end_rpm;
            if ((float)start <= rpm) {
                if (c->smooth_retard && rpm <= (float)end) {
                    /* rusEFI #5611 */
                    *out = ce_fx_interp_clamped((float)start, advance, (float)end,
                                                launch_angle, rpm);
                } else {
                    *out = launch_angle;
                }
                return 1;
            }
        } else if (l->is_launch) {
            *out = launch_angle;
            return 1;
        }
    }
    return 0;
}

/* ================================================================ shift torque reduction */
void ce_trq_cfg_defaults(ce_trq_cfg *c)
{
    int i;
    c->enabled = 0;
    c->mode = CE_TRQ_BUTTON;
    c->activation_temp = 60.0f;     /* default_base_engine.cpp */
    c->arming_rpm = 0.0f;
    c->arming_app = 0.0f;
    c->limit_time = 0;
    for (i = 0; i < CE_TRQ_Y; i++) {
        /* rusEFI sets no default for the gear and X bins: they stay at zero */
        c->cut_gear_bins[i] = 0.0f;
        c->time_gear_bins[i] = 0.0f;
        c->retard_gear_bins[i] = 0.0f;
    }
    for (i = 0; i < CE_TRQ_X; i++) {
        c->cut_x_bins[i] = 0.0f;
        c->time_x_bins[i] = 0.0f;
        c->retard_x_bins[i] = 0.0f;
    }
    for (i = 0; i < CE_TRQ_X * CE_TRQ_Y; i++) {
        c->cut_table[i] = 0.0f;
        c->time_table[i] = 0.0f;
        c->retard_table[i] = 0.0f;
    }
}

void ce_trq_init(ce_trq *t)
{
    t->trigger_pin_valid = 0;
    t->trigger_pin_state = 0;
    t->below_temp = 0;
    t->time_cond = 0;
    t->rpm_cond = 0;
    t->app_cond = 0;
    t->flat_shift = 0;
    ce_tmr_init(&t->pin_timer);
}

static void trq_update_trigger(ce_trq *t, const ce_trq_cfg *c, const ce_trq_in *in)
{
    int m = c->mode;
    p_bool invert, prev;
    if (m < 0 || m > 3) {
        return;                 /* we shouldn't be here */
    }
    if (!t->trigger_pin_state) {
        /* below the activation temperature the pin is not even read, unless already active */
        t->below_temp = (!ce_pr_is0(c->activation_temp)) && in->clt < c->activation_temp;
        if (t->below_temp) {
            return;
        }
    }
    invert = (m == CE_TRQ_CLUTCH_UP);
    prev = t->trigger_pin_state;
    t->trigger_pin_valid = in->pin_valid[m];
    if (t->trigger_pin_valid) {
        t->trigger_pin_state = (in->pin_state[m] != invert);
    } else {
        t->trigger_pin_state = (m == CE_TRQ_LAUNCH) ? 0 : in->lua_state[m];
    }
    if (!prev && t->trigger_pin_state) {
        ce_tmr_reset(&t->pin_timer, in->now_us);
    }
}

void ce_trq_update(ce_trq *t, const ce_trq_cfg *c, const ce_trq_in *in,
                   p_bool time_x_valid, float time_x, int gear)
{
    ce_tmr_poll(&t->pin_timer, in->now_us);     /* saturate (ce_prot.h) */
    if (!c->enabled) {
        return;
    }
    trq_update_trigger(t, c, in);

    /* time condition */
    if (!time_x_valid) {
        t->time_cond = t->trigger_pin_state && !c->limit_time;
    } else {
        float time_ms = ce_pr_interp3d(c->time_table, c->time_gear_bins, CE_TRQ_Y, (float)gear,
                                       c->time_x_bins, CE_TRQ_X, time_x);
        t->time_cond = t->trigger_pin_state
            ? (!c->limit_time ||
               (0.0f < time_ms && !ce_tmr_has_ms(&t->pin_timer, in->now_us, time_ms)))
            : 0;
    }

    t->rpm_cond = (c->arming_rpm <= in->rpm);
    t->app_cond = in->app_valid ? (c->arming_app <= in->app) : 0;
    t->flat_shift = t->trigger_pin_state && t->time_cond && t->rpm_cond && t->app_cond &&
                    !in->launch_owns_trigger;
}

float ce_trq_spark_skip_ratio(const ce_trq *t, const ce_trq_cfg *c, p_bool x_valid, float x,
                              int gear)
{
    float result = 0.0f;
    if (c->enabled && t->flat_shift && x_valid) {
        result = ce_pr_interp3d(c->cut_table, c->cut_gear_bins, CE_TRQ_Y, (float)gear,
                                c->cut_x_bins, CE_TRQ_X, x) / 100.0f;
    }
    return result;
}

float ce_trq_ignition_retard(const ce_trq_cfg *c, p_bool x_valid, float x, int gear)
{
    if (!x_valid) {
        return 0.0f;
    }
    return ce_pr_interp3d(c->retard_table, c->retard_gear_bins, CE_TRQ_Y, (float)gear,
                          c->retard_x_bins, CE_TRQ_X, x);
}

p_bool ce_trq_timing(const ce_trq *t, const ce_trq_cfg *c, p_bool x_valid, float x, int gear,
                     float *out)
{
    if (c->enabled && t->flat_shift) {
        *out = ce_trq_ignition_retard(c, x_valid, x, gear);
        return 1;
    }
    return 0;
}

/* ==================================================================== nitrous control */
void ce_nos_cfg_defaults(ce_nos_cfg *c)
{
    c->enabled = 0;
    c->arming_method = CE_NOS_SWITCH;
    c->lua_gauge_meaning = CE_NOS_LOWER;
    c->lua_gauge_arming_value = 0.0f;
    c->min_speed = 0.0f;
    c->min_tps = 80.0f;
    c->min_clt = 60.0f;
    c->max_map = 0.0f;
    c->max_afr = 14.0f;
    c->activation_rpm = 4000.0f;
    c->deactivation_rpm = 7000.0f;
    c->deactivation_rpm_window = 500.0f;
    c->fuel_adder_pct = 0.0f;
    c->ignition_retard = 0.0f;
}

void ce_nos_init(ce_nos *n)
{
    n->armed = 0;
    n->speed_cond = 0;
    n->tps_cond = 0;
    n->clt_cond = 0;
    n->map_cond = 0;
    n->afr_cond = 0;
    n->rpm_cond = 0;
    n->is_nitrous = 0;
    ce_pr_hyst_reset(&n->rpm_hyst);
}

void ce_nos_fast(ce_nos *n, const ce_nos_cfg *c, const ce_nos_in *in)
{
    /* limp runs earlier in the fast callback: remove nitrous as soon as injection is cut */
    if (!c->enabled || !in->allow_injection) {
        n->is_nitrous = 0;
    }
}

void ce_nos_slow(ce_nos *n, const ce_nos_cfg *c, const ce_nos_in *in)
{
    if (!c->enabled) {
        n->is_nitrous = 0;
        return;
    }
    /* arming */
    switch (c->arming_method) {
    case CE_NOS_SWITCH:
        n->armed = in->arming_pin;
        break;
    case CE_NOS_LUA:
        n->armed = 0;
        if (in->gauge_valid) {
            if (c->lua_gauge_meaning == CE_NOS_LOWER) {
                n->armed = (c->lua_gauge_arming_value <= in->gauge);
            } else if (c->lua_gauge_meaning == CE_NOS_UPPER) {
                n->armed = (in->gauge <= c->lua_gauge_arming_value);
            }
        }
        break;
    default:
        n->armed = 0;
        break;
    }

    if (!ce_pr_is0(c->min_speed)) {
        n->speed_cond = in->speed_valid && (c->min_speed <= in->speed);
    } else {
        n->speed_cond = 1;
    }
    if (!ce_pr_is0(c->min_tps)) {
        n->tps_cond = in->tps_valid && (c->min_tps <= in->tps);
    } else {
        n->tps_cond = 1;
    }
    if (!ce_pr_is0(c->min_clt)) {
        n->clt_cond = in->clt_valid && (c->min_clt <= in->clt);
    } else {
        n->clt_cond = 1;
    }
    if (!ce_pr_is0(c->max_map)) {
        n->map_cond = in->map_valid && (in->map <= c->max_map);
    } else {
        n->map_cond = 1;
    }
    if (!ce_pr_is0(c->max_afr)) {
        if (in->lambda_valid) {
            float afr = in->lambda * CE_STOICH_RATIO;
            n->afr_cond = (afr <= c->max_afr);
        } else {
            n->afr_cond = 0;
        }
    } else {
        n->afr_cond = 1;
    }
    if (in->rpm_valid) {
        if (ce_pr_maxlim(&n->rpm_hyst, in->rpm, c->deactivation_rpm,
                         c->deactivation_rpm_window, 1)) {
            n->rpm_cond = 0;
        } else {
            n->rpm_cond = (c->activation_rpm <= in->rpm);
        }
    } else {
        n->rpm_cond = 0;
    }

    n->is_nitrous = n->armed && n->speed_cond && n->tps_cond && n->clt_cond &&
                    n->map_cond && n->afr_cond && n->rpm_cond && in->allow_injection;
}

float ce_nos_fuel_coefficient(const ce_nos *n, const ce_nos_cfg *c)
{
    float result = 1.0f;
    if (c->enabled && n->is_nitrous) {
        result += c->fuel_adder_pct / 100.0f;
    }
    return result;
}

float ce_nos_ignition_retard(const ce_nos *n, const ce_nos_cfg *c)
{
    return (c->enabled && n->is_nitrous) ? c->ignition_retard : 0.0f;
}

/* ============================================================================ antilag */
void ce_als_cfg_defaults(ce_als_cfg *c)
{
    int i;
    c->enabled = 0;
    c->activation_mode = CE_ALS_SWITCH;
    c->min_rpm = 400;
    c->max_rpm = 3200;
    c->min_clt = 0;
    c->max_clt = 105;
    c->max_tps = 5;
    c->max_duration = 3.0f;
    /* engine_configuration.cpp: setLinearCurve(..LoadBins, 2, 10, 1), setRpmTableBin */
    ce_pr_linear_curve(c->fuel_load_bins, CE_ALS_N, 2.0f, 10.0f, 1.0f);
    ce_pr_rpm_bin(c->fuel_rpm_bins, CE_ALS_N);
    ce_pr_linear_curve(c->ign_load_bins, CE_ALS_N, 2.0f, 10.0f, 1.0f);
    ce_pr_rpm_bin(c->ign_rpm_bins, CE_ALS_N);
    for (i = 0; i < CE_ALS_N * CE_ALS_N; i++) {
        c->fuel_table[i] = 0.0f;
        c->ign_table[i] = 0.0f;
    }
}

void ce_als_init(ce_als *a)
{
    a->is_antilag = 0;
    a->min_rpm_cond = 0;
    a->max_rpm_cond = 0;
    a->min_clt_cond = 0;
    a->max_clt_cond = 0;
    a->max_tps_cond = 0;
    a->switch_cond = 0;
    a->timer_cond = 0;
    a->invalid_mode = 0;
    a->was_requested = 0;
    a->fuel_correction = 0.0f;
    a->timing_correction = 0.0f;
    ce_tmr_init(&a->timer);
}

p_bool ce_als_inside_timer(const ce_als *a, const ce_als_cfg *c, p_u32 now_us)
{
    /* a zero timeout leaves antilag duration unrestricted */
    if (c->max_duration <= 0.0f) {
        return 1;
    }
    return ce_tmr_elapsed_s(&a->timer, now_us) < c->max_duration;
}

float ce_als_fuel_correction(const ce_als *a, const ce_als_cfg *c, float intent, float rpm)
{
    if (a->is_antilag) {
        return ce_pr_interp3d(c->fuel_table, c->fuel_load_bins, CE_ALS_N, intent,
                              c->fuel_rpm_bins, CE_ALS_N, rpm);
    }
    return 0.0f;
}

void ce_als_update(ce_als *a, const ce_als_cfg *c, const ce_als_in *in)
{
    float rpm = in->rpm;
    float intent = in->intent_valid ? in->intent : 0.0f;
    ce_tmr_poll(&a->timer, in->now_us);         /* saturate (ce_prot.h) */
    if (c->enabled) {
        p_bool requested;
        a->min_rpm_cond = (float)c->min_rpm < rpm;
        a->max_rpm_cond = (float)c->max_rpm > rpm;
        a->min_clt_cond = c->min_clt < ce_f2i(in->clt);
        a->max_clt_cond = c->max_clt > ce_f2i(in->clt);
        a->max_tps_cond = in->intent_valid && c->max_tps > ce_f2i(in->intent);
        a->invalid_mode = 0;
        switch (c->activation_mode) {
        case CE_ALS_SWITCH:
            a->switch_cond = in->switch_pin;
            break;
        case CE_ALS_LUA:
            a->switch_cond = in->lua;
            break;
        case CE_ALS_ALWAYS:
            a->switch_cond = 1;
            break;
        default:
            a->invalid_mode = 1;
            a->switch_cond = 0;
            break;
        }
        requested = a->min_rpm_cond && a->max_rpm_cond && a->min_clt_cond &&
                    a->max_clt_cond && a->max_tps_cond && a->switch_cond;
        /* "ALS timeout" limits one activation: it counts from the moment all the other
           conditions become true, and re-arms once any of them drops out (#10701) */
        if (requested && !a->was_requested) {
            ce_tmr_reset(&a->timer, in->now_us);
        }
        a->was_requested = requested;
        /* not requested means not timed out */
        a->timer_cond = !requested || ce_als_inside_timer(a, c, in->now_us);
        a->is_antilag = requested && a->timer_cond;
    } else {
        a->is_antilag = 0;
        a->was_requested = 0;
    }
    a->fuel_correction = ce_als_fuel_correction(a, c, intent, rpm);
    a->timing_correction = a->is_antilag
        ? ce_pr_interp3d(c->ign_table, c->ign_load_bins, CE_ALS_N, intent,
                         c->ign_rpm_bins, CE_ALS_N, rpm)
        : 0.0f;
}

/* ============================================================== traction control tables */
void ce_tc_cfg_defaults(ce_tc_cfg *c)
{
    int i;
    /* default_base_engine.cpp: setLinearCurve(slip 0.9..1.2 step .05, speed 10..120 by 5) */
    ce_pr_linear_curve(c->slip_bins, CE_TC_SLIP_N, 0.9f, 1.2f, 0.05f);
    ce_pr_linear_curve(c->speed_bins, CE_TC_SPEED_N, 10.0f, 120.0f, 5.0f);
    for (i = 0; i < CE_TC_SPEED_N * CE_TC_SLIP_N; i++) {
        c->etb_drop[i] = 0.0f;
        c->timing_drop[i] = 0.0f;
        c->ign_skip[i] = 0.0f;
    }
}

static float tc_lookup(const ce_tc_cfg *c, const float *t, float slip, float speed)
{
    return ce_pr_interp3d(t, c->speed_bins, CE_TC_SPEED_N, speed, c->slip_bins, CE_TC_SLIP_N,
                          slip);
}

float ce_tc_etb_drop(const ce_tc_cfg *c, float slip, float speed)
{
    return tc_lookup(c, c->etb_drop, slip, speed);
}

float ce_tc_timing_drop(const ce_tc_cfg *c, float slip, float speed)
{
    return tc_lookup(c, c->timing_drop, slip, speed);
}

float ce_tc_ign_skip(const ce_tc_cfg *c, float slip, float speed)
{
    return tc_lookup(c, c->ign_skip, slip, speed);
}
