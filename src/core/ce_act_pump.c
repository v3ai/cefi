/* ce_act_pump.c - low pressure fuel pump and alternator control (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/modules/fuel_pump/fuel_pump.cpp, fuel_pump.h,
 *       fuel_pump_engineConfiguration.txt, fuel_pump_tables.txt, fuel_pump_control.txt
 *   firmware/controllers/actuators/alternator_controller.cpp, alternator_controller.h
 *   firmware/controllers/algo/defaults/default_base_engine.cpp (alternator defaults)
 *   firmware/libfirmware/.../closed_loop_controller.h (ClosedLoopController::update)
 *
 * Deviations from rusEFI: no PWM or pin objects here (the platform drives relay1/relay2
 * and applies `duty`; stopHardware's cancelling of the PWM event is the platform's);
 * fuelPumpDuty and fuelPressureTarget are rounded to 0.1 like rusEFI's scaled channels;
 * the interpolation tables are read from the integer settings on every call into
 * stack arrays of 16 floats at most. */
#include "ce_act.h"
#include "ce_fmath.h"

/* ---- fuel pump */
void cea_fp_defaults(cea_fp_cfg *c)
{
    /* setLinearCurve over 4 points, truncated: 0..8000 -> 0 2666 5333 8000; 0..300 ->
       0 100 200 300; 0..700 -> 0 233 466 700 */
    static const p_u16 rpm[CEA_FP_TBL] = { 0, 2666, 5333, 8000 };
    static const p_u16 load[CEA_FP_TBL] = { 0, 100, 200, 300 };
    static const p_u16 fpb[CEA_FP_TBL] = { 0, 233, 466, 700 };
    int i, j;

    c->mode = CEA_FP_SINGLE;
    c->prime_duration_s = 4;            /* startUpFuelPumpDuration */
    c->sec_rpm = 3000;
    c->sec_load = 100;
    c->sec_tps = 50;
    c->sec_rpm_hyst = 500;
    c->sec_load_hyst = 10;
    c->sec_tps_hyst = 10;
    c->pwm_frequency = 100;
    c->min_duty = 0;
    c->max_duty = 100;
    c->pid.p_factor = 0.1f;
    c->pid.i_factor = 0.0f;
    c->pid.d_factor = 0.0f;
    c->pid.offset = 0;
    c->pid.min_value = -50;
    c->pid.max_value = 50;
    c->pid.period_ms = 5;               /* FAST_CALLBACK_PERIOD_MS */
    c->iterm_min = -30;
    c->iterm_max = 30;
    c->aggressive_relief = 0;
    c->relief_max_mass = 10;
    c->relief_engage = 50;
    c->relief_recover = 20;
    for (i = 0; i < CEA_FP_TBL; i++) {
        c->target_rpm_bins[i] = rpm[i];
        c->target_load_bins[i] = load[i];
        c->duty_rpm_bins[i] = rpm[i];
        c->duty_fp_bins[i] = fpb[i];
        for (j = 0; j < CEA_FP_TBL; j++) {
            c->target_table[i][j] = 3500;   /* 350.0 kPa */
            c->duty_table[i][j] = 500;      /* 50.0 % */
        }
    }
}

void cea_fp_init(cea_fp *f)
{
    cea_timer_init(&f->ign_on);
    cea_pid_init(&f->pid);
    f->ignition_on = f->is_prime = f->engine_turned_recently = f->pump_on = 0;
    f->secondary_on = f->pid_active = f->relief_active = 0;
    f->relay1 = f->relay2 = 0;
    f->duty = f->duty_cmd = 0.0f;
    f->pressure_target = 0.0f;
    f->hw_init = 0;
    f->mode = CEA_FP_SINGLE;
}

void cea_fp_reset_feedback(cea_fp *f)
{
    cea_pid_reset(&f->pid);
    f->pid_active = 0;
    f->relief_active = 0;
}

void cea_fp_stop(cea_fp *f)
{
    if (!f->hw_init)
        return;
    f->relay1 = 0;
    f->relay2 = 0;
    f->hw_init = 0;
    f->secondary_on = 0;
    f->duty = f->duty_cmd = 0.0f;
    f->pressure_target = 0.0f;
    cea_fp_reset_feedback(f);
}

void cea_fp_start(cea_fp *f, const cea_fp_cfg *c)
{
    cea_fp_stop(f);
    cea_pid_init(&f->pid);
    cea_fp_reset_feedback(f);
    f->mode = c->mode;
    f->hw_init = 1;
    f->secondary_on = 0;
    f->relay1 = 0;
    f->relay2 = 0;
}

void cea_fp_ignition(cea_fp *f, int on, p_u32 now_ms)
{
    f->ignition_on = on;
    if (on)
        cea_timer_reset(&f->ign_on, now_ms);
}

static int finite(float x)
{
    return ce_fisfinite(x);
}

static void update_dual(cea_fp *f, const cea_fp_cfg *c, const cea_fp_in *in)
{
    float rpm, tps, load;

    if (f->mode != CEA_FP_DUAL || !f->pump_on) {
        f->secondary_on = 0;
        f->relay2 = 0;
        return;
    }
    rpm = in->rpm_s.v;
    tps = in->tps.v;
    load = in->load;
    if (!in->rpm_s.ok || !in->tps.ok || !finite(rpm) || !finite(tps) || !finite(load)) {
        f->secondary_on = 0;
    } else if (!f->secondary_on) {
        f->secondary_on = rpm > (float)c->sec_rpm && load > (float)c->sec_load && tps > (float)c->sec_tps;
    } else if (rpm < (float)((int)c->sec_rpm - (int)c->sec_rpm_hyst) ||
               load < (float)((int)c->sec_load - (int)c->sec_load_hyst) ||
               tps < (float)((int)c->sec_tps - (int)c->sec_tps_hyst)) {
        f->secondary_on = 0;
    }
    f->relay2 = f->secondary_on;
}

void cea_fp_slow(cea_fp *f, const cea_fp_cfg *c, const cea_fp_in *in, p_u32 now_ms)
{
    /* time since ignition on: a timer never reset is "long ago" */
    int since_ok = f->ign_on.set;
    float since = (float)(now_ms - f->ign_on.t0) * 0.001f;

    f->is_prime = since_ok && since >= 0.0f && since < (float)c->prime_duration_s;
    f->engine_turned_recently = in->engine_moved_recently;
    f->pump_on = (f->is_prime || f->engine_turned_recently) && !in->firmware_error;

    if (!f->hw_init || in->bench)
        return;
    if (f->mode == CEA_FP_SINGLE || f->mode == CEA_FP_DUAL)
        f->relay1 = f->pump_on;
    update_dual(f, c, in);
}

/* the scaled_channel<uint16_t, 10, 1> rounding of fuelPumpDuty / fuelPressureTarget */
static float scaled10(float v)
{
    p_s32 raw = ce_f2i_round(v * 10.0f);

    if (raw < 0)
        raw = 0;
    if (raw > 65535)
        raw = 65535;
    return CEA_SC(raw, 10, 1);
}

/* getSetpoint: 1 and *out when there is one */
static int fp_setpoint(cea_fp *f, const cea_fp_cfg *c, const cea_fp_in *in, float *out)
{
    float yb[CEA_FP_TBL], xb[CEA_FP_TBL], tab[CEA_FP_TBL * CEA_FP_TBL], target;
    int i, j;

    f->pressure_target = 0.0f;
    if (!f->pump_on || in->firmware_error) {
        cea_fp_reset_feedback(f);
        return 0;
    }
    if (!finite(in->rpm) || !finite(in->load)) {
        cea_fp_reset_feedback(f);
        return 0;
    }
    for (i = 0; i < CEA_FP_TBL; i++) {
        yb[i] = (float)c->target_load_bins[i];
        xb[i] = (float)c->target_rpm_bins[i];
        for (j = 0; j < CEA_FP_TBL; j++)
            tab[i * CEA_FP_TBL + j] = CEA_SC(c->target_table[i][j], 10, 1);
    }
    target = cea_interp3d(tab, yb, CEA_FP_TBL, in->load, xb, CEA_FP_TBL, in->rpm);
    if (!finite(target)) {
        cea_fp_reset_feedback(f);
        return 0;
    }
    target = cea_clampf(0.0f, target, 1275.0f);
    f->pressure_target = scaled10(target);
    *out = target;
    return 1;
}

/* getOpenLoop: 1 and *out when valid */
static int fp_open_loop(const cea_fp_cfg *c, const cea_fp_in *in, float target, float *out)
{
    float yb[CEA_FP_TBL], xb[CEA_FP_TBL], tab[CEA_FP_TBL * CEA_FP_TBL];
    int i, j;

    if (!finite(in->rpm) || !finite(target))
        return 0;
    for (i = 0; i < CEA_FP_TBL; i++) {
        yb[i] = (float)c->duty_fp_bins[i];
        xb[i] = (float)c->duty_rpm_bins[i];
        for (j = 0; j < CEA_FP_TBL; j++)
            tab[i * CEA_FP_TBL + j] = CEA_SC(c->duty_table[i][j], 10, 1);
    }
    *out = cea_interp3d(tab, yb, CEA_FP_TBL, target, xb, CEA_FP_TBL, in->rpm);
    return 1;
}

/* getClosedLoop: 0 when the relief holds the output at minimum */
static int fp_closed_loop(cea_fp *f, const cea_fp_cfg *c, const cea_fp_in *in, float target,
                          float pressure, float dt_s, float *out)
{
    int eligible = c->aggressive_relief && in->fuel_mass_mg < (float)c->relief_max_mass;

    if (!eligible)
        f->relief_active = 0;
    else if (pressure > target + (float)c->relief_engage)
        f->relief_active = 1;
    else if (pressure <= target + (float)c->relief_recover)
        f->relief_active = 0;
    if (f->relief_active)
        return 0;
    f->pid_active = 1;
    f->pid.iterm_min = (float)c->iterm_min;
    f->pid.iterm_max = (float)c->iterm_max;
    *out = cea_pid_output(&f->pid, &c->pid, target, pressure, dt_s);
    return 1;
}

static void fp_set_output(cea_fp *f, const cea_fp_cfg *c, const cea_fp_in *in, int has, float out)
{
    float duty = 0.0f;
    int limits_ok = c->min_duty <= c->max_duty && c->max_duty <= 100;

    if (!f->pump_on || in->firmware_error || !limits_ok) {
        cea_fp_reset_feedback(f);
    } else if (f->is_prime) {
        duty = (float)c->max_duty;
        cea_fp_reset_feedback(f);
    } else if (has && finite(out)) {
        duty = cea_clampf((float)c->min_duty, out, (float)c->max_duty);
    } else {
        duty = (float)c->min_duty;
        cea_pid_reset(&f->pid);
        f->pid_active = 0;
    }
    f->duty_cmd = duty;                 /* rusEFI drives the PWM with the unrounded duty */
    f->duty = scaled10(duty);
}

void cea_fp_fast(cea_fp *f, const cea_fp_cfg *c, const cea_fp_in *in, float dt_s)
{
    float target = 0.0f, open = 0.0f, closed = 0.0f;
    int has;

    if (!f->hw_init || f->mode != CEA_FP_PWM)
        return;
    if (in->bench) {
        cea_fp_reset_feedback(f);
        return;
    }
    f->pid_active = 0;
    has = 0;
    if (!(in->pressure.ok && finite(in->pressure.v))) {
        /* no plant observation: base duty only */
        cea_fp_reset_feedback(f);
        has = fp_setpoint(f, c, in, &target);
        if (has)
            has = fp_open_loop(c, in, target, &open);
        fp_set_output(f, c, in, has, open);
    } else {
        /* ClosedLoopController::update: setpoint, open loop, closed loop, sum */
        has = fp_setpoint(f, c, in, &target);
        if (has)
            has = fp_open_loop(c, in, target, &open);
        if (has)
            has = fp_closed_loop(f, c, in, target, in->pressure.v, dt_s, &closed);
        fp_set_output(f, c, in, has, open + closed);
    }
}

/* ---- alternator */
void cea_alt_defaults(cea_alt_cfg *c)
{
    int i, j;

    c->enabled = 0;
    c->pid.p_factor = 30.0f;
    c->pid.i_factor = 0.0f;
    c->pid.d_factor = 0.0f;
    c->pid.offset = 0;
    c->pid.period_ms = 100;
    c->pid.min_value = 0;
    c->pid.max_value = 90;
    c->iterm_min = -1000;
    c->iterm_max = 1000;
    c->pwm_frequency = 300;             /* DEFAULT_SOLENOID_FREQUENCY */
    c->cranking_rpm = 550;              /* cefi: rusEFI's cranking.rpm default for a base engine */
    c->ac_adder = 0;
    for (i = 0; i < CEA_ALT_TBL; i++) {
        c->target_load_bins[i] = 0;                    /* rusEFI's bins are all zero */
        c->target_rpm_bins[i] = 0;
        for (j = 0; j < CEA_ALT_TBL; j++)
            c->target_table[i][j] = 140;               /* setTable(..., 14) V */
    }
}

void cea_alt_preset_bins(cea_alt_cfg *c)
{
    int i;

    for (i = 0; i < CEA_ALT_TBL; i++) {
        c->target_load_bins[i] = (p_u16)(i * 100);
        c->target_rpm_bins[i] = (p_u16)(i * 2000);
    }
}

void cea_alt_config_changed(cea_alt *a)
{
    cea_pid_reset(&a->pid);
}

void cea_alt_init(cea_alt *a)
{
    cea_pid_init(&a->pid);
    a->setpoint = 0.0f;
    a->has_setpoint = 0;
    a->duty = 0.0f;
}

int cea_alt_setpoint(const cea_alt_cfg *c, const cea_alt_in *in, float *out)
{
    float yb[CEA_ALT_TBL], xb[CEA_ALT_TBL], tab[CEA_ALT_TBL * CEA_ALT_TBL];
    int i, j;

    if (!c->enabled || !(in->rpm > (float)c->cranking_rpm))
        return 0;
    for (i = 0; i < CEA_ALT_TBL; i++) {
        yb[i] = (float)c->target_load_bins[i];
        xb[i] = (float)c->target_rpm_bins[i];
        for (j = 0; j < CEA_ALT_TBL; j++)
            tab[i * CEA_ALT_TBL + j] = CEA_SC(c->target_table[i][j], 10, 1);
    }
    *out = cea_interp3d(tab, yb, CEA_ALT_TBL, in->load, xb, CEA_ALT_TBL, in->rpm);
    return 1;
}

float cea_alt_open_loop(const cea_alt_cfg *c, const cea_alt_in *in)
{
    /* see the "idle air bump for AC" comment in rusEFI */
    return in->ac_button ? (float)c->ac_adder : 0.0f;
}

float cea_alt_closed_loop(cea_alt *a, const cea_alt_cfg *c, const cea_alt_in *in, float target,
                          float obs)
{
    a->pid.iterm_min = (float)c->iterm_min;
    a->pid.iterm_max = (float)c->iterm_max;
    return cea_pid_output(&a->pid, &c->pid, target, obs, in->dt_s);
}

void cea_alt_fast(cea_alt *a, const cea_alt_cfg *c, const cea_alt_in *in)
{
    float sp, out;
    int ok = cea_alt_setpoint(c, in, &sp);

    a->has_setpoint = ok;
    if (ok) {
        a->setpoint = sp;
        if (in->vbatt.ok) {
            out = cea_alt_open_loop(c, in) + cea_alt_closed_loop(a, c, in, sp, in->vbatt.v);
            a->duty = out;
            return;
        }
    }
    /* shut the output off if not needed */
    cea_pid_reset(&a->pid);
    a->duty = 0.0f;
}
