/* ce_act_fan.c - radiator fans 1/2 and A/C compressor control (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/modules/fan_control/fan_control.cpp, fan_control.h,
 *       fan_control_engineConfiguration.txt                      FanController
 *   firmware/controllers/actuators/ac_control.cpp, ac_control.h  AcController
 *   firmware/controllers/algo/engine_configuration_defaults.h    A/C defaults
 *
 * The settings are the tune's (cea_fan_view, cea_ac_view in ce_act_view.c); the defaults are rusEFI's, in ce_p2_act_defaults.
 *
 * Deviations from rusEFI: the module does not own pins or PWM hardware (the platform
 * applies `pin` / `pwm_applied`, so updatePwmHardware() has no counterpart); the relay
 * mode keeps its own last logic state where rusEFI reads the pin back; the soft-start
 * step assumes the 20 Hz slow callback, as rusEFI does. */
#include "ce_act.h"
#include "ce_fmath.h"
#include "ce_tab.h"

/* ---- A/C control */
void cea_ac_init(cea_ac *a)
{
    a->rpm_db.last = 0;
    a->clt_db.last = 0;
    a->tps_db.last = 0;
    a->minp_db.last = 0;
    a->maxp_h.on = 0;
    cea_timer_init(&a->no_ac);
    a->enabled = 0;
    a->compressor = 0;
    a->engine_too_slow = a->engine_too_fast = a->no_clt = a->engine_too_hot = 0;
    a->tps_too_high = a->pressure_too_low = a->pressure_too_high = 0;
}

/* AcController::getAcState */
static int ac_state(cea_ac *a, const cea_ac_cfg *c, const cea_ac_in *in)
{
    float max_rpm, max_clt, max_tps;

    a->engine_too_slow = in->rpm < 500.0f;
    if (a->engine_too_slow)
        return 0;

    max_rpm = CEA_SC(c->max_ac_rpm_div50, 1, 50);
    a->engine_too_fast = c->max_ac_rpm_div50 != 0 && cea_db_gt(&a->rpm_db, 200.0f, in->rpm, max_rpm);
    if (a->engine_too_fast)
        return 0;

    a->no_clt = !in->clt.ok;
    if (a->no_clt)
        return 0;

    max_clt = (float)c->max_ac_clt;
    a->engine_too_hot = c->max_ac_clt != 0 && cea_db_gt(&a->clt_db, 5.0f, in->clt.v, max_clt);
    if (a->engine_too_hot)
        return 0;

    max_tps = (float)c->max_ac_tps;
    a->tps_too_high = c->max_ac_tps != 0 && cea_db_gt(&a->tps_db, 5.0f, in->tps, max_tps);
    if (a->tps_too_high)
        return 0;

    if (in->ac_pressure.ok) {
        a->pressure_too_low = cea_db_lt(&a->minp_db, (float)CEA_AC_PRESSURE_DEADBAND, in->ac_pressure.v,
                                        (float)c->min_ac_pressure);
        if (a->pressure_too_low)
            return 0;
        a->pressure_too_high = cea_maxlim(&a->maxp_h, in->ac_pressure.v, (float)c->max_ac_pressure,
                                          CEA_SC(c->pressure_hyst_x2, 2, 1));
        if (a->pressure_too_high)
            return 0;
    } else if (in->pressure_sensor_configured) {
        return 0;                       /* a configured sensor failed: limits cannot be checked */
    }

    if (in->disabled_by_lua)
        return 0;
    return in->ac_button ? 1 : 0;
}

void cea_ac_slow(cea_ac *a, const cea_ac_cfg *c, const cea_ac_in *in, p_u32 now_ms)
{
    int enabled = ac_state(a, c, in);
    float delay;

    a->enabled = enabled;
    if (!enabled)
        cea_timer_reset(&a->no_ac, now_ms);
    delay = CEA_SC(c->ac_delay_x10, 10, 1);
    if (c->ac_delay_x10 == 0)
        a->compressor = enabled;
    else
        a->compressor = enabled && cea_timer_elapsed_sec(&a->no_ac, now_ms, delay);
}

/* ---- fans */
void cea_fan_init(cea_fan *f)
{
    f->pin = 0;
    f->disabled_by_speed = f->cranking = f->not_running = f->disabled_while_stopped = 0;
    f->broken_clt = f->enabled_for_ac = f->enabled_for_ac_pressure = f->hot = f->cold = 0;
    f->state = f->pwm_active = 0;
    f->status = CEA_FS_NONE;
    f->speed_target = f->speed_applied = f->pwm_applied = 0.0f;
    f->current_demand = 0.0f;
}

/* the curve temperature -> demand %, as computeCurvePwm (interpolate2d on int16 bins, in place) */
static float curve_pwm(const cea_fan_cfg *c, float temp)
{
    return ce_curve_s16_u08(c->temp_bins, 1.0f, c->pwm_values, 1.0f, CEA_FAN_CURVE, temp);
}

static float ac_pressure_demand(const cea_fan_cfg *c, const cea_fan_in *in)
{
    float on = (float)c->ac_pressure_on, off = (float)c->ac_pressure_off;

    if (!in->ac_pressure.ok || on <= off)
        return 0.0f;
    return cea_clampf(0.0f, 100.0f * (in->ac_pressure.v - off) / (on - off), 100.0f);
}

/* enabledForAcByPressure */
static int ac_by_pressure(cea_fan *f, const cea_fan_cfg *c, const cea_fan_in *in, int last_state)
{
    float p;

    if (!in->ac_pressure.ok) {
        f->enabled_for_ac_pressure = 0;
        return 0;
    }
    p = in->ac_pressure.v;
    if (p >= (float)c->ac_pressure_on)
        f->enabled_for_ac_pressure = 1;
    else if (p < (float)c->ac_pressure_off)
        f->enabled_for_ac_pressure = 0;
    else
        f->enabled_for_ac_pressure = last_state;
    return f->enabled_for_ac_pressure;
}

/* updateConditions: refreshed every call, also while inhibited */
static void update_conditions(cea_fan *f, const cea_fan_cfg *c, const cea_fan_in *in)
{
    int at_speed = c->disable_at_speed;

    f->cranking = in->cranking;
    f->not_running = !in->running;

    if (at_speed > 0 && in->vss.ok) {
        if (in->vss.v > (float)at_speed)
            f->disabled_by_speed = 1;
        else if (in->vss.v < (float)(at_speed - (int)c->disable_at_speed_hyst))
            f->disabled_by_speed = 0;
        /* else: in the hysteresis band, keep the previous state */
    } else {
        f->disabled_by_speed = 0;
    }
    f->disabled_while_stopped = f->not_running && c->disable_when_stopped;

    f->broken_clt = !in->clt.ok;
    f->enabled_for_ac = c->ac_mode == CEA_FAN_AC_RELAY && in->ac_active;
    f->hot = (in->clt.ok ? in->clt.v : 0.0f) > (float)c->on_temp;
    f->cold = (in->clt.ok ? in->clt.v : 0.0f) < (float)c->off_temp;
    f->enabled_for_ac_pressure = c->ac_mode == CEA_FAN_AC_PRESSURE &&
        (c->pwm_enabled ? ac_pressure_demand(c, in) > 0.0f : ac_by_pressure(f, c, in, f->pin));
}

static int hard_inhibited(cea_fan *f, const cea_fan_in *in)
{
    if (f->cranking) {
        f->status = CEA_FS_CRANKING;
        return 1;
    } else if (f->disabled_while_stopped) {
        f->status = CEA_FS_ENGINE_STOPPED;
        return 1;
    } else if (f->disabled_by_speed) {
        f->status = CEA_FS_TOO_FAST;
        return 1;
    } else if (in->board_disable) {
        f->status = CEA_FS_BOARD_STATUS;
        return 1;
    }
    return 0;
}

/* FanController::getState */
static int get_state(cea_fan *f, const cea_fan_in *in, int last_state)
{
    if (in->board_enable) {
        f->status = CEA_FS_BOARD_FORCED_ON;
        return 1;
    }
    if (hard_inhibited(f, in))
        return 0;
    if (f->broken_clt) {
        f->status = CEA_FS_CLT_BROKEN;      /* a broken CLT turns the fan on */
        return 1;
    } else if (f->enabled_for_ac_pressure) {
        f->status = CEA_FS_AC_PRESSURE;
        return 1;
    } else if (f->enabled_for_ac) {
        f->status = CEA_FS_AC;
        return 1;
    } else if (f->hot) {
        f->status = CEA_FS_HOT;
        return 1;
    } else if (f->cold) {
        f->status = CEA_FS_COLD;
        return 0;
    }
    f->status = CEA_FS_PREVIOUS;            /* no condition met: keep the previous state */
    return last_state;
}

static void slow_pwm(cea_fan *f, const cea_fan_cfg *c, const cea_fan_in *in)
{
    float raw, soft, max_step, min_pwm, max_pwm;

    /* the curve is the only source of the PWM speed; its ends double as "off" and "full" */
    if (in->board_enable) {
        f->status = CEA_FS_BOARD_FORCED_ON;
        raw = curve_pwm(c, 1000.0f);
    } else if (hard_inhibited(f, in)) {
        raw = curve_pwm(c, -1000.0f);
    } else if (!in->clt.ok) {
        f->status = CEA_FS_CLT_BROKEN;      /* fail safe: the curve's full speed */
        raw = curve_pwm(c, 1000.0f);
    } else {
        raw = curve_pwm(c, in->clt.v);
        f->status = CEA_FS_PREVIOUS;
        if (c->ac_mode == CEA_FAN_AC_RELAY && in->ac_active) {
            f->status = CEA_FS_AC;
            raw = curve_pwm(c, 1000.0f);
        } else if (c->ac_mode == CEA_FAN_AC_PRESSURE) {
            /* pressure can only push the fan faster than the curve wants, never slower */
            float demand = ac_pressure_demand(c, in);

            if (demand > raw)
                f->status = CEA_FS_AC_PRESSURE;
            raw = cea_maxf(raw, demand);
        }
    }
    raw = cea_clampf(0.0f, raw, 100.0f);
    f->speed_target = raw;
    f->state = raw > 0.0f;

    /* soft start limits the upward slew in demand space; not on a broken sensor */
    soft = c->soft_start_sec;
    if (in->clt.ok && soft > 0.0f && raw > f->current_demand) {
        max_step = 100.0f / (soft * 20.0f);
        f->current_demand = cea_minf(raw, f->current_demand + max_step);
    } else {
        f->current_demand = raw;
    }
    f->speed_applied = f->current_demand;

    /* min may exceed max: inverted drive hardware */
    min_pwm = (float)c->min_pwm;
    max_pwm = (float)c->max_pwm;
    f->pwm_applied = min_pwm + (f->current_demand / 100.0f) * (max_pwm - min_pwm);
}

void cea_fan_slow(cea_fan *f, const cea_fan_cfg *c, const cea_fan_in *in)
{
    int result;

    if (in->bench) {
        f->status = CEA_FS_BENCH;           /* do not mess with bench testing */
        return;
    }
    update_conditions(f, c, in);
    f->pwm_active = c->pwm_enabled;
    if (c->pwm_enabled) {
        slow_pwm(f, c, in);
        return;
    }
    result = get_state(f, in, f->pin);
    f->state = result;
    f->pin = result;
}
