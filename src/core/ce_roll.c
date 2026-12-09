/* ce_roll.c - rolling launch control (universal C).
 * Translated from rusEFI firmware/controllers/modules/rolling_launch/rolling_launch.cpp
 * and algo/engine2.cpp (updateSparkSkip) at 4185dc5 (rusefi/rusefi), (C) rusEFI
 * contributors, GPL v3.
 * Deviations:
 *  - No engine singleton or sensors: rpm, vehicle speed and the activation pin are
 *    arguments (the pin is read and inverted by the caller); the clock is now_us.
 *  - The Timer is ce_tmr; ce_roll_slow polls it so a 71 minute wrap cannot make a
 *    finished ramp look new (the ramp ends after ramp_out_s anyway).
 *  - The Lua binding (setRollingLaunchTrigger) is the lua_state flag. */
#include "ce_roll.h"
#include "ce_fuel.h"
#include "ce_fmath.h"

void ce_roll_cfg_defaults(ce_roll_cfg *c)
{
    c->enabled = 0;
    c->rpm_window = 500.0f;
    c->min_arm_rpm = 2500.0f;
    c->max_rpm = 7000.0f;
    c->min_vss = 10.0f;
    c->timing_retard = 10.0f;
    c->fuel_adder_pct = 5.0f;
    c->ramp_out_s = 1.0f;
}

void ce_roll_reset(ce_roll *r)
{
    r->armed = 0;
    r->active = 0;
    r->switch_state = 0;
    r->ramp_active = 0;
    r->spark_skip_ratio = 0.0f;
    r->timing_retard_out = 0.0f;
    r->ramp_elapsed = 0.0f;
    r->captured_rpm = 0.0f;
    r->target_rpm = 0.0f;
    r->prev_armed = 0;
    r->ramp_start_retard = 0.0f;
}

void ce_roll_init(ce_roll *r)
{
    r->lua_state = 0;
    ce_tmr_init(&r->ramp_timer);
    ce_roll_reset(r);
}

void ce_roll_engine_stop(ce_roll *r)
{
    ce_roll_reset(r);
}

void ce_roll_config_change(ce_roll *r)
{
    /* a burn may change the window or the pin: re-arm with the new settings */
    ce_roll_reset(r);
}

void ce_roll_lua_reset(ce_roll *r)
{
    r->lua_state = 0;
}

void ce_roll_slow(ce_roll *r, const ce_roll_cfg *c, p_u32 now_us, p_bool rpm_valid, float rpm,
                  p_bool vss_valid, float vss, p_bool switch_pin)
{
    p_bool armed;

    ce_tmr_poll(&r->ramp_timer, now_us);
    if (!c->enabled) {
        ce_roll_reset(r);
        return;
    }
    if (!rpm_valid) {
        rpm = 0.0f;                 /* value_or(0) */
    }
    if (!vss_valid) {
        vss = 0.0f;
    }

    /* activation is the hardware switch or the Lua trigger */
    r->switch_state = switch_pin;
    r->active = r->switch_state || r->lua_state;

    /* arm only while moving (min VSS) and above the minimum engagement RPM: the VSS gate
       is what makes this "rolling" rather than a standstill 2-step */
    armed = r->active
        && rpm_valid && vss_valid
        && ce_fisfinite(rpm) && ce_fisfinite(vss)
        && rpm > 0.0f
        && rpm >= c->min_arm_rpm
        && vss >= c->min_vss;

    /* rising edge: snapshot the operating point and set the hold target, clamped */
    if (armed && !r->prev_armed) {
        float target = rpm + c->rpm_window;
        r->captured_rpm = rpm;
        if (target > c->max_rpm) {
            target = c->max_rpm;
        }
        r->target_rpm = target;
    }

    if (armed) {
        r->ramp_active = 0;
        r->ramp_elapsed = 0.0f;

        /* the soft spark cut ramps in across [captured, target]; a collapsed window cuts
           at the capped target even if the capture was above it */
        if (r->target_rpm > r->captured_rpm) {
            r->spark_skip_ratio = ce_fx_interp_clamped(r->captured_rpm, 0.0f, r->target_rpm, 1.0f, rpm);
        } else {
            r->spark_skip_ratio = (rpm >= r->target_rpm) ? 1.0f : 0.0f;
        }
        r->timing_retard_out = c->timing_retard;
        r->ramp_start_retard = r->timing_retard_out;
    } else {
        r->spark_skip_ratio = 0.0f;

        /* falling edge: start the flat timing ramp-out */
        if (r->prev_armed) {
            ce_tmr_reset(&r->ramp_timer, now_us);
            r->ramp_active = 1;
        }

        if (r->ramp_active) {
            float elapsed = ce_tmr_elapsed_s(&r->ramp_timer, now_us);
            r->ramp_elapsed = elapsed;
            if (elapsed >= c->ramp_out_s) {
                r->ramp_active = 0;
                r->timing_retard_out = 0.0f;
            } else {
                r->timing_retard_out = ce_fx_interp_clamped(0.0f, r->ramp_start_retard,
                                                            c->ramp_out_s, 0.0f, elapsed);
            }
        } else {
            r->timing_retard_out = 0.0f;
        }
    }

    r->armed = armed;
    r->prev_armed = armed;
}

float ce_roll_spark_skip(const ce_roll *r)
{
    return r->spark_skip_ratio;
}

float ce_roll_fuel_coef(const ce_roll *r, const ce_roll_cfg *c)
{
    if (!r->armed) {
        return 1.0f;
    }
    return 1.0f + c->fuel_adder_pct / 100.0f;
}

float ce_roll_timing_retard(const ce_roll *r)
{
    return r->timing_retard_out;
}

void ce_spark_skip_update(ce_spark_lim *soft, ce_spark_lim *hard, p_bool use_hard_skip_in_traction,
                          float lua_soft, float lua_hard, float traction_skip_pct,
                          float launch_ratio, float shift_ratio, float rolling_ratio)
{
    ce_spark_lim_update(soft, use_hard_skip_in_traction, lua_soft, traction_skip_pct, 0.0f);
    ce_spark_lim_update(hard, use_hard_skip_in_traction, lua_hard, traction_skip_pct,
                        launch_ratio + shift_ratio + rolling_ratio);
}
