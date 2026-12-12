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
 *  - Traction control: the slip bins are the tune's uint16 x0.01 and the slip is multiplied by 100 before the bin search, as rusEFI's Map3D
 *    does (the earlier float-bin deviation is gone).
 *  - Launch: the shift torque reduction settings are the tune's own (torqueReductionEnabled, ...Mode, ...ArmingRpm).
 *  - Launch: the isSwitchActivated / isClutchActivated / isBrakePedalActivated /
 *    isValidInputPin telemetry bits are not kept.
 *  - Antilag: an invalid activation mode sets invalid_mode instead of criticalError();
 *    the timing correction is zero while antilag is off (rusEFI keeps the last value,
 *    which is only used while it is on).
 *  - Nitrous: the relay pin and the Lua gauge selection are the caller's; is_nitrous is
 *    the relay state. */
#include "ce_launch.h"
#include "ce_tab.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

/* ====================================================================== launch control */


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
p_bool ce_launch_inside_switch(const ce_cfg *c, const ce_launch_in *in)
{
    switch (((int)c->launchActivationMode)) {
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
p_bool ce_launch_inside_speed(const ce_cfg *c, const ce_launch_in *in)
{
    if (ce_pr_is0(((float)c->launchSpeedThreshold))) {
        return 1;               /* speed does not matter */
    }
    return in->speed_valid && ((float)c->launchSpeedThreshold) > in->speed;
}

/* false if the TPS is invalid or not above the preset threshold */
p_bool ce_launch_inside_tps(const ce_cfg *c, const ce_launch_in *in)
{
    if (!in->tps_valid) {
        return 0;
    }
    return ((float)c->launchTpsThreshold) < in->tps;
}

int ce_launch_rpm_condition(const ce_cfg *c, float rpm)
{
    int pre_launch_rpm;
    if (((int)c->launchActivationMode) == CE_LAUNCH_SWITCH && ((int)c->torqueReductionActivationMode) == CE_TRQ_LAUNCH && ((p_bool)CE_B(c, torqueReductionEnabled)) && ((float)c->torqueReductionArmingRpm) <= rpm) {
        /* Shift Torque Reduction shares the launch button (rusEFI #5608) */
        return CE_LC_NOT_MET;
    }
    pre_launch_rpm = ((int)c->launchRpm) - ((int)c->launchRpmWindow);
    if (rpm < (float)pre_launch_rpm) {
        return CE_LC_NOT_MET;
    } else if ((float)((int)c->launchRpm) <= rpm) {
        return CE_LC_LAUNCH;
    }
    return CE_LC_PRE_LAUNCH;
}

int ce_launch_condition(ce_launch *l, const ce_cfg *c, const ce_launch_in *in,
                        float rpm)
{
    int current = ce_launch_rpm_condition(c, rpm);
    p_bool raw = ce_launch_inside_switch(c, in);

    if (((float)c->launchRpmThreshold) > 0.0f) {
        if (!raw) {
            l->is_launch_latched = 0;
        } else if (!l->activate_switch_condition) {
            l->is_launch_latched = (rpm <= ((float)c->launchRpmThreshold));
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

p_bool ce_launch_owns_shared_trigger(const ce_launch *l, const ce_cfg *c)
{
    /* SWITCH_INPUT_LAUNCH + LAUNCH_BUTTON has its own rpm guard and is excluded */
    p_bool same = ((int)c->launchActivationMode) == CE_LAUNCH_CLUTCH && ((int)c->torqueReductionActivationMode) == CE_TRQ_CLUTCH_DOWN;
    return same && ((p_bool)CE_B(c, launchControlEnabled)) && ((float)c->launchRpmThreshold) > 0.0f && l->is_launch_latched;
}

float ce_launch_fuel_coefficient(const ce_launch *l, const ce_cfg *c)
{
    return 1.0f + (l->is_launch && ((p_bool)CE_B(c, launchControlEnabled)) ? ((float)c->launchFuelAdderPercent) / 100.0f : 0.0f);
}

static float spark_skip_ratio(const ce_launch *l, const ce_cfg *c, float rpm)
{
    float result = 0.0f;
    if (((p_bool)CE_B(c, launchControlEnabled)) && ((p_bool)CE_B(c, launchSparkCutEnable))) {
        if (l->is_launch) {
            result = 1.0f;
        } else if (l->is_pre_launch) {
            int start = ((int)c->launchRpm) - ((int)c->launchRpmWindow);
            if ((float)start <= rpm) {
                float initial = ((float)c->initialIgnitionCutPercent) / 100.0f;
                int end = ((int)c->launchRpm) - ((int)c->launchCorrectionsEndRpm);
                float final_ratio = ((float)c->finalIgnitionCutPercentBeforeLaunch) / 100.0f;
                result = ce_fx_interp_clamped((float)start, initial, (float)end, final_ratio,
                                              rpm);
            }
        }
    }
    return result;
}

void ce_launch_update(ce_launch *l, const ce_cfg *c, const ce_launch_in *in)
{
    float rpm = in->rpm;
    int cond;
    if (!((p_bool)CE_B(c, launchControlEnabled))) {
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
    l->retard_threshold_rpm = (float)((int)c->launchRpm);
    l->spark_skip_ratio = spark_skip_ratio(l, c, rpm);
}

static p_bool retard_condition(const ce_launch *l, const ce_cfg *c, float rpm)
{
    return l->is_launch && ((p_bool)CE_B(c, launchControlEnabled)) && (l->retard_threshold_rpm < rpm);
}

p_bool ce_launch_spark_retard(const ce_launch *l, const ce_cfg *c, float rpm)
{
    return retard_condition(l, c, rpm) && ((p_bool)CE_B(c, launchSparkCutEnable));
}

p_bool ce_launch_fuel_retard(const ce_launch *l, const ce_cfg *c, float rpm)
{
    return retard_condition(l, c, rpm) && ((p_bool)CE_B(c, launchFuelCutEnable));
}

p_bool ce_launch_or_pre(const ce_launch *l, const ce_cfg *c)
{
    return ((p_bool)CE_B(c, launchControlEnabled)) && (l->is_launch || l->is_pre_launch);
}

p_bool ce_launch_timing(const ce_launch *l, const ce_cfg *c, float rpm, float advance,
                        float *out)
{
    if (((p_bool)CE_B(c, launchControlEnabled)) && ((p_bool)CE_B(c, enableLaunchRetard))) {
        float launch_angle = c->launchTimingRetard;
        if (l->is_pre_launch) {
            int start = ((int)c->launchRpm) - ((int)c->launchRpmWindow);
            int end = ((int)c->launchRpm) - ((int)c->launchCorrectionsEndRpm);
            if ((float)start <= rpm) {
                if (((p_bool)CE_B(c, launchSmoothRetard)) && rpm <= (float)end) {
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

static void trq_update_trigger(ce_trq *t, const ce_cfg *c, const ce_trq_in *in)
{
    int m = ((int)c->torqueReductionActivationMode);
    p_bool invert, prev;
    if (m < 0 || m > 3) {
        return;                 /* we shouldn't be here */
    }
    if (!t->trigger_pin_state) {
        /* below the activation temperature the pin is not even read, unless already active */
        t->below_temp = (!ce_pr_is0(((float)c->torqueReductionActivationTemperature))) && in->clt < ((float)c->torqueReductionActivationTemperature);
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

void ce_trq_update(ce_trq *t, const ce_cfg *c, const ce_trq_in *in,
                   p_bool time_x_valid, float time_x, int gear)
{
    ce_tmr_poll(&t->pin_timer, in->now_us);     /* saturate (ce_prot.h) */
    if (!((p_bool)CE_B(c, torqueReductionEnabled))) {
        return;
    }
    trq_update_trigger(t, c, in);

    /* time condition */
    if (!time_x_valid) {
        t->time_cond = t->trigger_pin_state && !((p_bool)CE_B(c, limitTorqueReductionTime));
    } else {
        float time_ms = ce_tab2_f32_s16_s08(c->torqueReductionTimeTable, 1.0f, c->torqueReductionTimeXBins, 1.0f, CE_TRQ_X,
                                            c->torqueReductionTimeGearBins, 1.0f, CE_TRQ_Y, time_x, (float)gear);
        t->time_cond = t->trigger_pin_state
            ? (!((p_bool)CE_B(c, limitTorqueReductionTime)) ||
               (0.0f < time_ms && !ce_tmr_has_ms(&t->pin_timer, in->now_us, time_ms)))
            : 0;
    }

    t->rpm_cond = (((float)c->torqueReductionArmingRpm) <= in->rpm);
    t->app_cond = in->app_valid ? (((float)c->torqueReductionArmingApp) <= in->app) : 0;
    t->flat_shift = t->trigger_pin_state && t->time_cond && t->rpm_cond && t->app_cond &&
                    !in->launch_owns_trigger;
}

float ce_trq_spark_skip_ratio(const ce_trq *t, const ce_cfg *c, p_bool x_valid, float x,
                              int gear)
{
    float result = 0.0f;
    if (((p_bool)CE_B(c, torqueReductionEnabled)) && t->flat_shift && x_valid) {
        result = ce_tab2_s08_s16_s08(c->torqueReductionIgnitionCutTable, 1.0f, c->torqueReductionCutXBins, 1.0f, CE_TRQ_X,
                                     c->torqueReductionCutGearBins, 1.0f, CE_TRQ_Y, x, (float)gear) / 100.0f;
    }
    return result;
}

float ce_trq_ignition_retard(const ce_cfg *c, p_bool x_valid, float x, int gear)
{
    if (!x_valid) {
        return 0.0f;
    }
    return ce_tab2_f32_s16_s08(c->torqueReductionIgnitionRetardTable, 1.0f, c->torqueReductionIgnitionRetardXBins, 1.0f,
                               CE_TRQ_X, c->torqueReductionIgnitionRetardGearBins, 1.0f, CE_TRQ_Y, x, (float)gear);
}

p_bool ce_trq_timing(const ce_trq *t, const ce_cfg *c, p_bool x_valid, float x, int gear,
                     float *out)
{
    if (((p_bool)CE_B(c, torqueReductionEnabled)) && t->flat_shift) {
        *out = ce_trq_ignition_retard(c, x_valid, x, gear);
        return 1;
    }
    return 0;
}

/* ==================================================================== nitrous control */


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

void ce_nos_fast(ce_nos *n, const ce_cfg *c, const ce_nos_in *in)
{
    /* limp runs earlier in the fast callback: remove nitrous as soon as injection is cut */
    if (!((p_bool)CE_B(c, nitrousControlEnabled)) || !in->allow_injection) {
        n->is_nitrous = 0;
    }
}

void ce_nos_slow(ce_nos *n, const ce_cfg *c, const ce_nos_in *in)
{
    if (!((p_bool)CE_B(c, nitrousControlEnabled))) {
        n->is_nitrous = 0;
        return;
    }
    /* arming */
    switch (((int)CE_B(c, nitrousControlArmingMethod))) {
    case CE_NOS_SWITCH:
        n->armed = in->arming_pin;
        break;
    case CE_NOS_LUA:
        n->armed = 0;
        if (in->gauge_valid) {
            if (((int)CE_B(c, nitrousLuaGaugeMeaning)) == CE_NOS_LOWER) {
                n->armed = (c->nitrousLuaGaugeArmingValue <= in->gauge);
            } else if (((int)CE_B(c, nitrousLuaGaugeMeaning)) == CE_NOS_UPPER) {
                n->armed = (in->gauge <= c->nitrousLuaGaugeArmingValue);
            }
        }
        break;
    default:
        n->armed = 0;
        break;
    }

    if (!ce_pr_is0(((float)c->nitrousMinimumVehicleSpeed))) {
        n->speed_cond = in->speed_valid && (((float)c->nitrousMinimumVehicleSpeed) <= in->speed);
    } else {
        n->speed_cond = 1;
    }
    if (!ce_pr_is0(((float)c->nitrousMinimumTps))) {
        n->tps_cond = in->tps_valid && (((float)c->nitrousMinimumTps) <= in->tps);
    } else {
        n->tps_cond = 1;
    }
    if (!ce_pr_is0(((float)c->nitrousMinimumClt))) {
        n->clt_cond = in->clt_valid && (((float)c->nitrousMinimumClt) <= in->clt);
    } else {
        n->clt_cond = 1;
    }
    if (!ce_pr_is0(((float)c->nitrousMaximumMap))) {
        n->map_cond = in->map_valid && (in->map <= ((float)c->nitrousMaximumMap));
    } else {
        n->map_cond = 1;
    }
    if (!ce_pr_is0(CE_F_nitrousMaximumAfr(c))) {
        if (in->lambda_valid) {
            float afr = in->lambda * CE_STOICH_RATIO;
            n->afr_cond = (afr <= CE_F_nitrousMaximumAfr(c));
        } else {
            n->afr_cond = 0;
        }
    } else {
        n->afr_cond = 1;
    }
    if (in->rpm_valid) {
        if (ce_pr_maxlim(&n->rpm_hyst, in->rpm, ((float)c->nitrousDeactivationRpm),
                         ((float)c->nitrousDeactivationRpmWindow), 1)) {
            n->rpm_cond = 0;
        } else {
            n->rpm_cond = (((float)c->nitrousActivationRpm) <= in->rpm);
        }
    } else {
        n->rpm_cond = 0;
    }

    n->is_nitrous = n->armed && n->speed_cond && n->tps_cond && n->clt_cond &&
                    n->map_cond && n->afr_cond && n->rpm_cond && in->allow_injection;
}

float ce_nos_fuel_coefficient(const ce_nos *n, const ce_cfg *c)
{
    float result = 1.0f;
    if (((p_bool)CE_B(c, nitrousControlEnabled)) && n->is_nitrous) {
        result += ((float)c->nitrousFuelAdderPercent) / 100.0f;
    }
    return result;
}

float ce_nos_ignition_retard(const ce_nos *n, const ce_cfg *c)
{
    return (((p_bool)CE_B(c, nitrousControlEnabled)) && n->is_nitrous) ? c->nitrousIgnitionRetard : 0.0f;
}

/* ============================================================================ antilag */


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

p_bool ce_als_inside_timer(const ce_als *a, const ce_cfg *c, p_u32 now_us)
{
    /* a zero timeout leaves antilag duration unrestricted */
    if (((float)c->ALSMaxDuration) <= 0.0f) {
        return 1;
    }
    return ce_tmr_elapsed_s(&a->timer, now_us) < ((float)c->ALSMaxDuration);
}

float ce_als_fuel_correction(const ce_als *a, const ce_cfg *c, float intent, float rpm)
{
    if (a->is_antilag) {
        return ce_tab2_s16_u16_u16(c->ALSFuelAdjustment, CE_S_ALSFuelAdjustment, c->alsFuelAdjustmentrpmBins, 1.0f, CE_ALS_N,
                                   c->alsFuelAdjustmentLoadBins, 1.0f, CE_ALS_N, rpm, intent);
    }
    return 0.0f;
}

void ce_als_update(ce_als *a, const ce_cfg *c, const ce_als_in *in)
{
    float rpm = in->rpm;
    float intent = in->intent_valid ? in->intent : 0.0f;
    ce_tmr_poll(&a->timer, in->now_us);         /* saturate (ce_prot.h) */
    if (((p_bool)CE_B(c, antiLagEnabled))) {
        p_bool requested;
        a->min_rpm_cond = (float)((int)c->ALSMinRPM) < rpm;
        a->max_rpm_cond = (float)((int)c->ALSMaxRPM) > rpm;
        a->min_clt_cond = ((int)c->ALSMinCLT) < ce_f2i(in->clt);
        a->max_clt_cond = ((int)c->ALSMaxCLT) > ce_f2i(in->clt);
        a->max_tps_cond = in->intent_valid && ((int)c->ALSMaxTPS) > ce_f2i(in->intent);
        a->invalid_mode = 0;
        switch (((int)c->antiLagActivationMode)) {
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
        ? ce_tab2_s16_u16_u16(c->ALSTimingRetardTable, CE_S_ALSTimingRetardTable, c->alsIgnRetardrpmBins, 1.0f,
                              CE_ALS_N, c->alsIgnRetardLoadBins, 1.0f, CE_ALS_N, rpm, intent)
        : 0.0f;
}

/* ============================================================== traction control tables */


static float tc_lookup(const ce_cfg *c, const p_s8 *t, float slip, float speed)
{
    return ce_tab2_s08_u16_u08(t, 1.0f, c->tractionControlSlipBins, CE_BM_tractionControlSlipBins, CE_TC_SLIP_N,
                               c->tractionControlSpeedBins, 1.0f, CE_TC_SPEED_N, slip, speed);
}

float ce_tc_etb_drop(const ce_cfg *c, float slip, float speed)
{
    return tc_lookup(c, c->tractionControlEtbDrop, slip, speed);
}

float ce_tc_timing_drop(const ce_cfg *c, float slip, float speed)
{
    return tc_lookup(c, c->tractionControlTimingDrop, slip, speed);
}

float ce_tc_ign_skip(const ce_cfg *c, float slip, float speed)
{
    return tc_lookup(c, c->tractionControlIgnitionSkip, slip, speed);
}
