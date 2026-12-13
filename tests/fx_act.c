/* fx_act.c - the old settings of the actuator libraries (the fixture of the ported tests), see fx_act.h. */
#include <string.h>
#include "t.h"
#include "fx_act.h"
#include "ce_fmath.h"

/* ---- port-actuators' defaults (ce_act_fan.c, ce_act_pump.c, ce_act_out.c, ce_act_misc.c) */

void cea_ac_defaults(cea_ac_cfg *c)
{
    c->max_ac_rpm_div50 = 100;          /* maxAcRpm 5000 */
    c->max_ac_tps = 75;
    c->max_ac_clt = 100;
    c->min_ac_pressure = 100;           /* engine_configuration_defaults::MIN_AC_PRESSURE */
    c->max_ac_pressure = 300;
    c->pressure_hyst_x2 = 20;           /* AC_PRESSURE_ENABLE_HYST 10 kPa, in 0.5 kPa */
    c->ac_delay_x10 = 5;                /* AC_DELAY 0.5 s */
    c->ac_relay_alt_duty_adder = 0;
}

void fx_fan_defaults(fx_fan_cfg *c, int which)
{
    /* setLinearCurve(bins, 80, 110) / (85, 115) and (values, 0, 100) over 8 points, rounded to
       0.01 and truncated to the integer type, as rusEFI's setLinearCurve does */
    static const p_s16 bins1[CEA_FAN_CURVE] = { 80, 84, 88, 92, 97, 101, 105, 110 };
    static const p_s16 bins2[CEA_FAN_CURVE] = { 85, 89, 93, 97, 102, 106, 110, 115 };
    static const p_u8 vals[CEA_FAN_CURVE] = { 0, 14, 28, 42, 57, 71, 85, 100 };
    int i;

    c->on_temp = which ? 95 : 92;
    c->off_temp = which ? 91 : 88;
    c->disable_at_speed = 0;
    c->disable_at_speed_hyst = 5;
    c->disable_when_stopped = 0;
    c->pwm_enabled = 0;
    c->pwm_frequency = 250;
    for (i = 0; i < CEA_FAN_CURVE; i++) {
        c->temp_bins[i] = which ? bins2[i] : bins1[i];
        c->pwm_values[i] = vals[i];
    }
    c->min_pwm = 0;
    c->max_pwm = 100;
    c->soft_start_sec = 2.0f;
    c->ac_mode = CEA_FAN_AC_DISABLED;
    c->ac_pressure_on = which ? 1800 : 1400;
    c->ac_pressure_off = which ? 1400 : 1100;
}

void fx_fp_defaults(fx_fp_cfg *c)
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

void fx_alt_defaults(fx_alt_cfg *c)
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

void fx_alt_preset_bins(fx_alt_cfg *c)
{
    int i;

    for (i = 0; i < CEA_ALT_TBL; i++) {
        c->target_load_bins[i] = (p_u16)(i * 100);
        c->target_rpm_bins[i] = (p_u16)(i * 2000);
    }
}

void cea_tach_defaults(cea_tach_cfg *c)
{
    c->pulse_per_rev_x1000 = 1000;      /* tachPulsePerRev 1 */
    c->pulse_duration_ms = 0.5f;
    c->duration_as_duty = 1;
}

void cea_speedo_defaults(cea_speedo_cfg *c)
{
    c->pulse_per_km = 2485;             /* GM GMT800 */
    c->bench_freq_hz = 100;
}

void cea_cel_defaults(cea_cel_cfg *c)
{
    c->battery_min_x10 = 60;            /* 6.0 V */
    c->battery_max_x10 = 180;           /* 18.0 V */
    c->map_min_x50 = 10;                /* 0.2 V */
    c->map_max_x50 = 240;               /* 4.8 V */
    c->iat_min_x50 = 10;
    c->iat_max_x50 = 240;
    c->tps_min_x50 = 10;
    c->tps_max_x50 = 240;
}

void cea_acr_defaults(cea_acr_cfg *c)
{
    c->revolutions = 5;                 /* acrRevolutions */
    c->disable_phase = 0;               /* acrDisablePhase: rusEFI sets none */
    c->pin1_assigned = 0;
    c->pin2_assigned = 0;
}

void fx_ltit_defaults(fx_ltit_cfg *c)
{
    /* cltIdleCorrBins: setLinearCurve(-40, 140, 10): -40 -10 10 40 60 90 110 140 */
    static const float bins[CEA_LTIT_N] = { -40.0f, -10.0f, 10.0f, 40.0f, 60.0f, 90.0f, 110.0f, 140.0f };
    int i;

    /* rusEFI sets no LTIT default: every field is 0 (a zero EMA alpha learns nothing, a zero
       table is "no valid data" and starts from 100 %) */
    c->enabled = 0;
    c->ema_alpha = 0;
    c->stable_rpm = 0;
    c->stable_time = 0;
    c->correction_rate = 0;
    c->ign_on_delay = 0;
    c->ign_off_save_delay = 0;
    c->clamp_min = 0.0f;
    c->clamp_max = 0.0f;
    c->integrator_threshold = 0.0f;
    for (i = 0; i < CEA_LTIT_N; i++) {
        c->clt_bins[i] = bins[i];
        c->table[i] = 0;
    }
}

void cea_bench_defaults(cea_bench_cfg *c)
{
    c->on_time_x100 = 400;              /* benchTestOnTime 4 ms */
    c->off_time_x10 = 5000;             /* benchTestOffTime 500 ms */
    c->count = 3;
    c->cylinders = 4;
    c->tcu_solenoids = 6;
    c->lua_outputs = 8;
    c->speedo_freq = 100;
}

/* rusEFI's defaults as constant tables (the config only holds pointers) */
static const float vvt_def_dist[CEA_VVT_ADV_DIST] = {   /* setLinearCurve(-40, 40, 1) */
    -40.0f, -30.0f, -20.0f, -10.0f, 0.0f, 10.0f, 20.0f, 30.0f, 40.0f };
static const float vvt_def_zero_d[CEA_VVT_ADV_DIST] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                                         0.0f, 0.0f };
static const float vvt_def_oil[CEA_VVT_ADV_OILP] = {    /* setLinearCurve(0, 1000, 1) */
    0.0f, 200.0f, 400.0f, 600.0f, 800.0f, 1000.0f };
static const float vvt_def_zero_o[CEA_VVT_ADV_OILP] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

void fx_vvt_adv_defaults(fx_vvt_adv_cfg *c)
{
    c->enabled = 0;
    c->dist_bins = vvt_def_dist;
    c->pfactor = vvt_def_zero_d;
    c->oil_bins = vvt_def_oil;
    c->duty = vvt_def_zero_o;
    c->iterm_min = -1000;
    c->iterm_max = 1000;
}


/* ---- the old settings into a tune */
static ce_cfg fx_t;

ce_cfg *fx_act_tune(void)
{
    return &fx_t;
}

static void fpid_view(ce_fpid_cfg *v, const fx_pid_cfg *p)
{
    v->p = p->p_factor;
    v->i = p->i_factor;
    v->d = p->d_factor;
    v->offset = (float)p->offset;
    v->period_ms = (float)p->period_ms;
    v->min_v = (float)p->min_value;
    v->max_v = (float)p->max_value;
}

void fx_fan_sync(ce_cfg *t, const fx_fan_cfg *c, int which)
{
    int i;

    if (which) {
        t->fan2OnTemperature = c->on_temp;
        t->fan2OffTemperature = c->off_temp;
        t->disableFan2AtSpeed = c->disable_at_speed;
        t->disableFan2AtSpeedHysteresis = c->disable_at_speed_hyst;
        CE_SETB(t, disableFan2WhenStopped, c->disable_when_stopped);
        CE_SETB(t, fan2PwmEnabled, c->pwm_enabled);
        t->fan2PwmFrequency = c->pwm_frequency;
        for (i = 0; i < CEA_FAN_CURVE; i++) {
            t->fan2TempBins[i] = c->temp_bins[i];
            t->fan2PwmValues[i] = c->pwm_values[i];
        }
        t->fan2MinPwm = c->min_pwm;
        t->fan2MaxPwm = c->max_pwm;
        t->fan2SoftStartSec = c->soft_start_sec;
        t->fan2AcMode = c->ac_mode;
        t->fan2AcPressureOn = c->ac_pressure_on;
        t->fan2AcPressureOff = c->ac_pressure_off;
    } else {
        t->fanOnTemperature = c->on_temp;
        t->fanOffTemperature = c->off_temp;
        t->disableFan1AtSpeed = c->disable_at_speed;
        t->disableFan1AtSpeedHysteresis = c->disable_at_speed_hyst;
        CE_SETB(t, disableFan1WhenStopped, c->disable_when_stopped);
        CE_SETB(t, fan1PwmEnabled, c->pwm_enabled);
        t->fan1PwmFrequency = c->pwm_frequency;
        for (i = 0; i < CEA_FAN_CURVE; i++) {
            t->fan1TempBins[i] = c->temp_bins[i];
            t->fan1PwmValues[i] = c->pwm_values[i];
        }
        t->fan1MinPwm = c->min_pwm;
        t->fan1MaxPwm = c->max_pwm;
        t->fan1SoftStartSec = c->soft_start_sec;
        t->fan1AcMode = c->ac_mode;
        t->fan1AcPressureOn = c->ac_pressure_on;
        t->fan1AcPressureOff = c->ac_pressure_off;
    }
}

void fx_fp_sync(ce_cfg *t, const fx_fp_cfg *c)
{
    int i, j;

    t->fuelPumpMode = c->mode;
    t->startUpFuelPumpDuration = c->prime_duration_s;
    t->secondaryFpActivationRpm = c->sec_rpm;
    t->secondaryFpActivationLoad = c->sec_load;
    t->secondaryFpActivationTps = c->sec_tps;
    t->secondaryFpTpsHysteresis = c->sec_tps_hyst;
    t->secondaryFpRpmHysteresis = c->sec_rpm_hyst;
    t->secondaryFpLoadHysteresis = c->sec_load_hyst;
    t->fuelPumpPwmFrequency = c->pwm_frequency;
    t->fuelPumpMinDuty = c->min_duty;
    t->fuelPumpMaxDuty = c->max_duty;
    t->fuelPumpControl_pFactor = c->pid.p_factor;
    t->fuelPumpControl_iFactor = c->pid.i_factor;
    t->fuelPumpControl_dFactor = c->pid.d_factor;
    t->fuelPumpControl_offset = c->pid.offset;
    t->fuelPumpControl_periodMs = c->pid.period_ms;
    t->fuelPumpControl_minValue = c->pid.min_value;
    t->fuelPumpControl_maxValue = c->pid.max_value;
    t->fuelPump_iTermMin = c->iterm_min;
    t->fuelPump_iTermMax = c->iterm_max;
    CE_SETB(t, fuelPumpAggressiveRelief, c->aggressive_relief);
    t->fuelPumpReliefMaxInjectedMass = c->relief_max_mass;
    t->fuelPumpReliefEngageOverpressure = c->relief_engage;
    t->fuelPumpReliefRecoverOverpressure = c->relief_recover;
    for (i = 0; i < CEA_FP_TBL; i++) {
        t->fuelPressureTargetLoadBins[i] = c->target_load_bins[i];
        t->fuelPressureTargetRpmBins[i] = c->target_rpm_bins[i];
        t->fuelPumpBaseDutyFpBins[i] = c->duty_fp_bins[i];
        t->fuelPumpBaseDutyRpmBins[i] = c->duty_rpm_bins[i];
        for (j = 0; j < CEA_FP_TBL; j++) {
            t->fuelPressureTargetTable[i * CEA_FP_TBL + j] = c->target_table[i][j];
            t->fuelPumpBaseDutyTable[i * CEA_FP_TBL + j] = c->duty_table[i][j];
        }
    }
}

void fx_alt_sync(ce_cfg *t, const fx_alt_cfg *c)
{
    int i, j;

    CE_SETB(t, isAlternatorControlEnabled, c->enabled);
    t->alternatorControl_pFactor = c->pid.p_factor;
    t->alternatorControl_iFactor = c->pid.i_factor;
    t->alternatorControl_dFactor = c->pid.d_factor;
    t->alternatorControl_offset = c->pid.offset;
    t->alternatorControl_periodMs = c->pid.period_ms;
    t->alternatorControl_minValue = c->pid.min_value;
    t->alternatorControl_maxValue = c->pid.max_value;
    t->alternator_iTermMin = c->iterm_min;
    t->alternator_iTermMax = c->iterm_max;
    t->alternatorPwmFrequency = (p_u32)c->pwm_frequency;
    t->crank_rpm = (p_u16)c->cranking_rpm;
    t->acRelayAlternatorDutyAdder = c->ac_adder;
    for (i = 0; i < CEA_ALT_TBL; i++) {
        t->alternatorVoltageTargetLoadBins[i] = c->target_load_bins[i];
        t->alternatorVoltageTargetRpmBins[i] = c->target_rpm_bins[i];
        for (j = 0; j < CEA_ALT_TBL; j++)
            t->alternatorVoltageTargetTable[i * CEA_ALT_TBL + j] = c->target_table[i][j];
    }
}

void fx_ltit_sync(ce_cfg *t, const fx_ltit_cfg *c)
{
    int i;

    CE_SETB(t, ltitEnabled, c->enabled);
    t->ltitEmaAlpha = c->ema_alpha;
    t->ltitStableRpmThreshold = c->stable_rpm;
    t->ltitStableTime = c->stable_time;
    t->ltitCorrectionRate = c->correction_rate;
    t->ltitIgnitionOnDelay = c->ign_on_delay;
    t->ltitIgnitionOffSaveDelay = c->ign_off_save_delay;
    t->ltitClampMin = c->clamp_min;
    t->ltitClampMax = c->clamp_max;
    t->ltitIntegratorThreshold = c->integrator_threshold;
    for (i = 0; i < CEA_LTIT_N; i++) {
        t->cltIdleCorrBins[i] = c->clt_bins[i];
        t->ltitTable[i] = c->table[i];
    }
}

void fx_vvt_adv_sync(ce_cfg *t, const fx_vvt_adv_cfg *c)
{
    int i;

    CE_SETB(t, vvtAdvancedModeEnabled, c->enabled);
    for (i = 0; i < CEA_VVT_ADV_DIST; i++) {
        t->vvtAdvDistanceBinsIntake[i] = c->dist_bins[i];
        t->vvtAdvPFactorIntake[i] = c->pfactor[i];
    }
    for (i = 0; i < CEA_VVT_ADV_OILP; i++) {
        t->vvtAdvOilPressureBinsIntake[i] = c->oil_bins[i];
        t->vvtAdvDutyIntake[i] = c->duty[i];
    }
    t->vvtIntake_iTermMin = c->iterm_min;
    t->vvtIntake_iTermMax = c->iterm_max;
}

/* ---- the library calls through the tune */
void fx_fan_slow(cea_fan *f, const fx_fan_cfg *c, const cea_fan_in *in)
{
    cea_fan_cfg v;

    fx_fan_sync(&fx_t, c, 0);
    cea_fan_view(&v, &fx_t, 0);
    cea_fan_slow(f, &v, in);
}

void fx_fp_start(cea_fp *f, const fx_fp_cfg *c)
{
    cea_fp_cfg v;

    fx_fp_sync(&fx_t, c);
    cea_fp_view(&v, &fx_t);
    cea_fp_start(f, &v);
}

void fx_fp_slow(cea_fp *f, const fx_fp_cfg *c, const cea_fp_in *in, p_u32 now_ms)
{
    cea_fp_cfg v;

    fx_fp_sync(&fx_t, c);
    cea_fp_view(&v, &fx_t);
    cea_fp_slow(f, &v, in, now_ms);
}

void fx_fp_fast(cea_fp *f, const fx_fp_cfg *c, const cea_fp_in *in, float dt_s)
{
    cea_fp_cfg v;

    fx_fp_sync(&fx_t, c);
    cea_fp_view(&v, &fx_t);
    cea_fp_fast(f, &v, in, dt_s);
}

int fx_alt_setpoint(const fx_alt_cfg *c, const cea_alt_in *in, float *out)
{
    cea_alt_cfg v;

    fx_alt_sync(&fx_t, c);
    cea_alt_view(&v, &fx_t);
    return cea_alt_setpoint(&v, in, out);
}

float fx_alt_open_loop(const fx_alt_cfg *c, const cea_alt_in *in)
{
    cea_alt_cfg v;

    fx_alt_sync(&fx_t, c);
    cea_alt_view(&v, &fx_t);
    return cea_alt_open_loop(&v, in);
}

float fx_alt_closed_loop(cea_alt *a, const fx_alt_cfg *c, const cea_alt_in *in, float target, float obs)
{
    cea_alt_cfg v;

    fx_alt_sync(&fx_t, c);
    cea_alt_view(&v, &fx_t);
    return cea_alt_closed_loop(a, &v, in, target, obs);
}

void fx_alt_fast(cea_alt *a, const fx_alt_cfg *c, const cea_alt_in *in)
{
    cea_alt_cfg v;

    fx_alt_sync(&fx_t, c);
    cea_alt_view(&v, &fx_t);
    cea_alt_fast(a, &v, in);
}

int fx_ltit_has_valid_data(const fx_ltit_cfg *c)
{
    cea_ltit_cfg v;

    fx_ltit_sync(&fx_t, c);
    cea_ltit_view(&v, &fx_t);
    return cea_ltit_has_valid_data(&v);
}

void fx_ltit_load(cea_ltit *l, const fx_ltit_cfg *c)
{
    cea_ltit_cfg v;

    fx_ltit_sync(&fx_t, c);
    cea_ltit_view(&v, &fx_t);
    cea_ltit_load(l, &v);
}

float fx_ltit_factor(const cea_ltit *l, const fx_ltit_cfg *c, float clt)
{
    cea_ltit_cfg v;

    fx_ltit_sync(&fx_t, c);
    cea_ltit_view(&v, &fx_t);
    return cea_ltit_factor(l, &v, clt);
}

int fx_ltit_valid_conditions(const cea_ltit *l, const fx_ltit_cfg *c, float idle_integral, p_u32 now_ms)
{
    cea_ltit_cfg v;

    fx_ltit_sync(&fx_t, c);
    cea_ltit_view(&v, &fx_t);
    return cea_ltit_valid_conditions(l, &v, idle_integral, now_ms);
}

void fx_ltit_update(cea_ltit *l, const fx_ltit_cfg *c, float rpm, int idling, int closed_loop, float clt,
                    float target_rpm, float idle_integral, p_u32 now_ms)
{
    cea_ltit_cfg v;

    fx_ltit_sync(&fx_t, c);
    cea_ltit_view(&v, &fx_t);
    cea_ltit_update(l, &v, rpm, idling, closed_loop, clt, target_rpm, idle_integral, now_ms);
}

int fx_ltit_check_save(cea_ltit *l, const fx_ltit_cfg *c, p_u16 *out, p_u32 now_ms)
{
    cea_ltit_cfg v;

    fx_ltit_sync(&fx_t, c);
    cea_ltit_view(&v, &fx_t);
    return cea_ltit_check_save(l, &v, out, now_ms);
}

void fx_ltit_smooth(cea_ltit *l, const fx_ltit_cfg *c, float intensity)
{
    cea_ltit_cfg v;

    fx_ltit_sync(&fx_t, c);
    cea_ltit_view(&v, &fx_t);
    cea_ltit_smooth(l, &v, intensity);
}

int fx_vvt_adv_allow(cea_vvt_adv *v, const fx_vvt_adv_cfg *a, int inverted, float target)
{
    cea_vvt_adv_cfg w;

    fx_vvt_adv_sync(&fx_t, a);
    cea_vvt_adv_view(&w, &fx_t, 0);
    return cea_vvt_adv_allow(v, &w, inverted, target);
}

float fx_vvt_adv_closed_loop(cea_vvt_adv *v, const fx_vvt_adv_cfg *a, const fx_pid_cfg *pid, int inverted,
                             float target, float observation, float oil_pressure)
{
    cea_vvt_adv_cfg w;
    ce_fpid_cfg pv;

    fx_vvt_adv_sync(&fx_t, a);
    cea_vvt_adv_view(&w, &fx_t, 0);
    fpid_view(&pv, pid);
    return cea_vvt_adv_closed_loop(v, &w, &pv, inverted, target, observation, oil_pressure);
}
