/* ce_act_view.c - the actuator libraries' views of the tune (universal C).
 * A view (cea_*_cfg, ce_act.h) holds a module's scalars as the stored integers and every table as a pointer to the
 * tune's own array, so nothing of the tune is copied (docs/TUNE_LAYOUT.md, "How libraries get configuration"). The
 * fields are rusEFI's, in the areas act (ce_p2_act.h), sens (cel_*), sys (bench*), idle2 (ltit*), vvt (acr*, the
 * advanced mode's curves) and lua (scriptCurve1/2); a view is cheap (at most 100 bytes of stack) and is rebuilt by the
 * caller before the call, from the tune it was handed (the live tune, so an edit takes effect at the next call, as in
 * rusEFI). (C) rusEFI contributors, GPL v3. */
#include "ce_act.h"
#include "ce_cfg.h"

void cea_ac_view(cea_ac_cfg *v, const ce_cfg *c)
{
    v->max_ac_rpm_div50 = c->maxAcRpm;
    v->max_ac_tps = c->maxAcTps;
    v->max_ac_clt = c->maxAcClt;
    v->min_ac_pressure = c->minAcPressure;
    v->max_ac_pressure = c->maxAcPressure;
    v->pressure_hyst_x2 = c->acPressureEnableHyst;
    v->ac_delay_x10 = c->acDelay;
    v->ac_relay_alt_duty_adder = c->acRelayAlternatorDutyAdder;
}

void cea_fan_view(cea_fan_cfg *v, const ce_cfg *c, int which)
{
    if (which) {
        v->on_temp = c->fan2OnTemperature;
        v->off_temp = c->fan2OffTemperature;
        v->disable_at_speed = c->disableFan2AtSpeed;
        v->disable_at_speed_hyst = c->disableFan2AtSpeedHysteresis;
        v->disable_when_stopped = (p_u8)CE_B(c, disableFan2WhenStopped);
        v->pwm_enabled = (p_u8)CE_B(c, fan2PwmEnabled);
        v->pwm_frequency = c->fan2PwmFrequency;
        v->temp_bins = c->fan2TempBins;
        v->pwm_values = c->fan2PwmValues;
        v->min_pwm = c->fan2MinPwm;
        v->max_pwm = c->fan2MaxPwm;
        v->soft_start_sec = c->fan2SoftStartSec;
        v->ac_mode = c->fan2AcMode;
        v->ac_pressure_on = c->fan2AcPressureOn;
        v->ac_pressure_off = c->fan2AcPressureOff;
    } else {
        v->on_temp = c->fanOnTemperature;
        v->off_temp = c->fanOffTemperature;
        v->disable_at_speed = c->disableFan1AtSpeed;
        v->disable_at_speed_hyst = c->disableFan1AtSpeedHysteresis;
        v->disable_when_stopped = (p_u8)CE_B(c, disableFan1WhenStopped);
        v->pwm_enabled = (p_u8)CE_B(c, fan1PwmEnabled);
        v->pwm_frequency = c->fan1PwmFrequency;
        v->temp_bins = c->fan1TempBins;
        v->pwm_values = c->fan1PwmValues;
        v->min_pwm = c->fan1MinPwm;
        v->max_pwm = c->fan1MaxPwm;
        v->soft_start_sec = c->fan1SoftStartSec;
        v->ac_mode = c->fan1AcMode;
        v->ac_pressure_on = c->fan1AcPressureOn;
        v->ac_pressure_off = c->fan1AcPressureOff;
    }
}

void cea_fp_view(cea_fp_cfg *v, const ce_cfg *c)
{
    v->mode = c->fuelPumpMode;
    v->prime_duration_s = c->startUpFuelPumpDuration;
    v->sec_rpm = c->secondaryFpActivationRpm;
    v->sec_load = c->secondaryFpActivationLoad;
    v->sec_tps = c->secondaryFpActivationTps;
    v->sec_tps_hyst = c->secondaryFpTpsHysteresis;
    v->sec_rpm_hyst = c->secondaryFpRpmHysteresis;
    v->sec_load_hyst = c->secondaryFpLoadHysteresis;
    v->pwm_frequency = c->fuelPumpPwmFrequency;
    v->min_duty = c->fuelPumpMinDuty;
    v->max_duty = c->fuelPumpMaxDuty;
    CE_FPID_VIEW(&v->pid, c, fuelPumpControl);
    v->iterm_min = c->fuelPump_iTermMin;
    v->iterm_max = c->fuelPump_iTermMax;
    v->aggressive_relief = (p_u8)CE_B(c, fuelPumpAggressiveRelief);
    v->relief_max_mass = c->fuelPumpReliefMaxInjectedMass;
    v->relief_engage = c->fuelPumpReliefEngageOverpressure;
    v->relief_recover = c->fuelPumpReliefRecoverOverpressure;
    v->target_table = c->fuelPressureTargetTable;
    v->target_load_bins = c->fuelPressureTargetLoadBins;
    v->target_rpm_bins = c->fuelPressureTargetRpmBins;
    v->duty_table = c->fuelPumpBaseDutyTable;
    v->duty_fp_bins = c->fuelPumpBaseDutyFpBins;
    v->duty_rpm_bins = c->fuelPumpBaseDutyRpmBins;
}

void cea_alt_view(cea_alt_cfg *v, const ce_cfg *c)
{
    v->enabled = (p_u8)CE_B(c, isAlternatorControlEnabled);
    CE_FPID_VIEW(&v->pid, c, alternatorControl);
    v->iterm_min = c->alternator_iTermMin;
    v->iterm_max = c->alternator_iTermMax;
    v->pwm_frequency = (p_s32)c->alternatorPwmFrequency;
    v->cranking_rpm = (p_s16)c->crank_rpm;      /* cranking.rpm: the page-1 field */
    v->ac_adder = c->acRelayAlternatorDutyAdder;
    v->target_table = c->alternatorVoltageTargetTable;
    v->target_load_bins = c->alternatorVoltageTargetLoadBins;
    v->target_rpm_bins = c->alternatorVoltageTargetRpmBins;
}

void cea_tach_view(cea_tach_cfg *v, const ce_cfg *c)
{
    v->pulse_per_rev_x1000 = c->tachPulsePerRev;
    v->pulse_duration_ms = c->tachPulseDuractionMs;
    v->duration_as_duty = (p_u8)CE_B(c, tachPulseDurationAsDutyCycle);
}

void cea_speedo_view(cea_speedo_cfg *v, const ce_cfg *c)
{
    v->pulse_per_km = c->speedometerPulsePerKm;
    v->bench_freq_hz = c->speedometerBenchTestFrequency;
}

void cea_aux_view(cea_aux_cfg *v, const ce_cfg *c)
{
    v->start_bins = c->scriptCurve1Bins;
    v->start_vals = c->scriptCurve1;
    v->end_bins = c->scriptCurve2Bins;
    v->end_vals = c->scriptCurve2;
}

void cea_cel_view(cea_cel_cfg *v, const ce_cfg *c)
{
    v->battery_min_x10 = c->cel_battery_min_v;
    v->battery_max_x10 = c->cel_battery_max_v;
    v->map_min_x50 = c->cel_map_min_v;
    v->map_max_x50 = c->cel_map_max_v;
    v->iat_min_x50 = c->cel_iat_min_v;
    v->iat_max_x50 = c->cel_iat_max_v;
    v->tps_min_x50 = c->cel_tps_min_v;
    v->tps_max_x50 = c->cel_tps_max_v;
}

void cea_gp_view(cea_gp_cfg *v, const ce_cfg *c, int k)
{
#define GP_VIEW(n) \
    v->pin_assigned = c->gppwm##n##_pin != 0u; \
    v->duty_if_error = c->gppwm##n##_dutyIfError; \
    v->pwm_frequency = c->gppwm##n##_pwmFrequency; \
    v->on_above_duty = c->gppwm##n##_onAboveDuty; \
    v->off_below_duty = c->gppwm##n##_offBelowDuty; \
    v->load_axis = c->gppwm##n##_loadAxis; \
    v->rpm_axis = c->gppwm##n##_rpmAxis; \
    v->load_bins = c->gppwm##n##_loadBins; \
    v->rpm_bins = c->gppwm##n##_rpmBins; \
    v->table = c->gppwm##n##_table
    switch (k) {
    case 0: GP_VIEW(1); break;
    case 1: GP_VIEW(2); break;
    case 2: GP_VIEW(3); break;
    default: GP_VIEW(4); break;
    }
#undef GP_VIEW
}

void cea_ltit_view(cea_ltit_cfg *v, const ce_cfg *c)
{
    v->enabled = (p_u8)CE_B(c, ltitEnabled);
    v->ema_alpha = c->ltitEmaAlpha;
    v->stable_rpm = c->ltitStableRpmThreshold;
    v->stable_time = c->ltitStableTime;
    v->correction_rate = c->ltitCorrectionRate;
    v->ign_on_delay = c->ltitIgnitionOnDelay;
    v->ign_off_save_delay = c->ltitIgnitionOffSaveDelay;
    v->clamp_min = c->ltitClampMin;
    v->clamp_max = c->ltitClampMax;
    v->integrator_threshold = c->ltitIntegratorThreshold;
    v->clt_bins = c->cltIdleCorrBins;
    v->table = c->ltitTable;
}

void cea_vvt_adv_view(cea_vvt_adv_cfg *v, const ce_cfg *c, int which)
{
    v->enabled = (p_u8)CE_B(c, vvtAdvancedModeEnabled);
    if (which) {
        v->dist_bins = c->vvtAdvDistanceBinsExhaust;
        v->pfactor = c->vvtAdvPFactorExhaust;
        v->oil_bins = c->vvtAdvOilPressureBinsExhaust;
        v->duty = c->vvtAdvDutyExhaust;
        v->iterm_min = c->vvtExhaust_iTermMin;
        v->iterm_max = c->vvtExhaust_iTermMax;
    } else {
        v->dist_bins = c->vvtAdvDistanceBinsIntake;
        v->pfactor = c->vvtAdvPFactorIntake;
        v->oil_bins = c->vvtAdvOilPressureBinsIntake;
        v->duty = c->vvtAdvDutyIntake;
        v->iterm_min = c->vvtIntake_iTermMin;
        v->iterm_max = c->vvtIntake_iTermMax;
    }
}

void cea_acr_view(cea_acr_cfg *v, const ce_cfg *c)
{
    v->revolutions = c->acrRevolutions;
    v->disable_phase = c->acrDisablePhase;
    v->pin1_assigned = c->acrPin != 0u;
    v->pin2_assigned = c->acrPin2 != 0u;
}

void cea_bench_view(cea_bench_cfg *v, const ce_cfg *c)
{
    v->on_time_x100 = c->benchTestOnTime;
    v->off_time_x10 = c->benchTestOffTime;
    v->count = c->benchTestCount;
    v->cylinders = c->cylinders;
    v->tcu_solenoids = 6;               /* TCU_SOLENOID_COUNT */
    v->lua_outputs = 8;                 /* LUA_PWM_COUNT */
    v->speedo_freq = c->speedometerBenchTestFrequency;
}

void cea_rt_init(cea_rt *r)
{
    cea_ac_init(&r->ac);
    cea_fp_init(&r->fp);
    cea_alt_init(&r->alt);
    cea_tach_init(&r->tach, 0);
    cea_speedo_init(&r->speedo, 0);
    cea_aux_init(&r->aux);
    cea_cel_init(&r->cel);
    cea_errset_clear(&r->errs);
    cea_mil_init(&r->mil);
    cea_gp_init(&r->gp);
    cea_ltit_init(&r->ltit);
    cea_vvt_adv_init(&r->vvt[0]);
    cea_vvt_adv_init(&r->vvt[1]);
    cea_acr_init(&r->acr);
    cea_bench_init(&r->bench);
}
