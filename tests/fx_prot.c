/* fx_prot.c - the old float settings structs of the prot libraries: their defaults, their write into the tune and the
 * wrappers of the library calls (see fx_prot.h). Test code only. */
#define FX_NO_REDIRECT
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "fx_ignidle.h"
#include "fx_prot_types.h"
#include "fx_prot.h"
#include "ce_limp.h"
#include "ce_launch.h"
#include "ce_dfco.h"
#include "ce_ltft.h"
#include "ce_prot.h"

void ce_limp_cfg_defaults(ce_limp_cfg *c)
{
    int i;
    c->is_injection_enabled = 1;
    c->is_ignition_enabled = 1;
    c->use_clt_rpm_limit = 0;
    c->rpm_hard_limit = 7000.0f;
    c->rpm_hard_limit_hyst = 50.0f;
    c->cut_fuel_on_hard_limit = 1;
    c->cut_spark_on_hard_limit = 1;
    c->soft_limit_retard = 4.0f;
    c->soft_limit_fuel_added = 0.0f;
    c->clt_limit_bins[0] = -20.0f;
    c->clt_limit_bins[1] = 0.0f;
    c->clt_limit_bins[2] = 40.0f;
    c->clt_limit_bins[3] = 80.0f;
    for (i = 0; i < CE_LIMP_CLT_N; i++) {
        c->clt_limit_rpm[i] = 0.0f;
    }
    c->boost_cut_pressure = 300.0f;   /* BoostController::setDefaultConfiguration */
    c->boost_cut_hyst = 20.0f;
    c->min_oil_after_start = 0.0f;
    c->enable_oil_protect = 0;
    c->min_oil_timeout = 0.5f;      /* default_base_engine.cpp:611 */
    c->max_oil_timeout = 0.0f;
    ce_pr_rpm_bin(c->min_oil_bins, CE_LIMP_OILMIN_N);    /* setRpmTableBin */
    ce_pr_rpm_bin(c->max_oil_bins, CE_LIMP_OILMAX_N);
    for (i = 0; i < CE_LIMP_OILMIN_N; i++) {
        c->min_oil_values[i] = 0.0f;
    }
    for (i = 0; i < CE_LIMP_OILMAX_N; i++) {
        c->max_oil_values[i] = 0.0f;
    }
    c->inj_duty_instant = 110.0f;
    c->inj_duty_sustained = 96.0f;
    c->inj_duty_sustained_timeout = 0.5f;
    c->cylinder_cleanup = 1;        /* engine_configuration.cpp: isCylinderCleanupEnabled */
    c->kick_start_cranking = 0;
    c->gdi_t_hold_tot = 10000.0f;     /* mc33_t_hold_tot: rusEFI's setBoschHDEV_5_injectors value, the gdi area's default since step 9a (0 before) */
}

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

void ce_dfco_cfg_defaults(ce_dfco_cfg *c)
{
    /* default_fuel.cpp */
    c->enabled = 0;
    c->mode = CE_DFCO_OVERRUN;
    c->requires_gear = 0;
    c->clt = 60.0f;
    c->map = 30.0f;
    c->tps = 2.0f;
    c->rpm_high = 1500.0f;
    c->rpm_low = 1300.0f;
    c->vss_high = 0.0f;
    c->vss_low = 0.0f;
    c->delay = 0.0f;
    c->retard_deg = 0.0f;
    c->retard_ramp_in = 0.0f;
    c->sm_decel_rate = 0.0f;
}

void ce_ltft_cfg_defaults(ce_ltft_cfg *c)
{
    /* default_base_engine.cpp sets enabled = correctionEnabled = true, then
       setDefaultLtftSettings (default_fuel.cpp, run later) turns correction off */
    c->enabled = 1;
    c->correction_enabled = 0;
    c->deadband = 0.5f;
    c->max_add = 12.5f;
    c->max_remove = 12.5f;
    c->time_constant[CE_FT_IDLE] = 3000.0f;
    c->time_constant[CE_FT_OVERRUN] = 1500.0f;
    c->time_constant[CE_FT_POWER] = 30.0f;
    c->time_constant[CE_FT_CRUISE] = 300.0f;
}

void fx_ce_limp_cfg_sync(ce_cfg *c, const ce_limp_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "isInjectionEnabled", 0, (float)x->is_injection_enabled);
    fx_put(c, "isIgnitionEnabled", 0, (float)x->is_ignition_enabled);
    fx_put(c, "useCltBasedRpmLimit", 0, (float)x->use_clt_rpm_limit);
    fx_put(c, "rpmHardLimit", 0, (float)x->rpm_hard_limit);
    fx_put(c, "rpmHardLimitHyst", 0, (float)x->rpm_hard_limit_hyst);
    fx_put(c, "cutFuelOnHardLimit", 0, (float)x->cut_fuel_on_hard_limit);
    fx_put(c, "cutSparkOnHardLimit", 0, (float)x->cut_spark_on_hard_limit);
    fx_put(c, "rpmSoftLimitTimingRetard", 0, (float)x->soft_limit_retard);
    fx_put(c, "rpmSoftLimitFuelAdded", 0, (float)x->soft_limit_fuel_added);
    for (k = 0; k < (int)(sizeof x->clt_limit_bins / sizeof x->clt_limit_bins[0]); k++)
        fx_put(c, "cltRevLimitRpmBins", k, (float)x->clt_limit_bins[k]);
    for (k = 0; k < (int)(sizeof x->clt_limit_rpm / sizeof x->clt_limit_rpm[0]); k++)
        fx_put(c, "cltRevLimitRpm", k, (float)x->clt_limit_rpm[k]);
    fx_put(c, "boostCutPressure", 0, (float)x->boost_cut_pressure);
    fx_put(c, "boostCutPressureHyst", 0, (float)x->boost_cut_hyst);
    fx_put(c, "minOilPressureAfterStart", 0, (float)x->min_oil_after_start);
    fx_put(c, "enableOilPressureProtect", 0, (float)x->enable_oil_protect);
    fx_put(c, "minimumOilPressureTimeout", 0, (float)x->min_oil_timeout);
    fx_put(c, "maxOilPressureTimeout", 0, (float)x->max_oil_timeout);
    for (k = 0; k < (int)(sizeof x->min_oil_bins / sizeof x->min_oil_bins[0]); k++)
        fx_put(c, "minimumOilPressureBins", k, (float)x->min_oil_bins[k]);
    for (k = 0; k < (int)(sizeof x->min_oil_values / sizeof x->min_oil_values[0]); k++)
        fx_put(c, "minimumOilPressureValues", k, (float)x->min_oil_values[k]);
    for (k = 0; k < (int)(sizeof x->max_oil_bins / sizeof x->max_oil_bins[0]); k++)
        fx_put(c, "maximumOilPressureBins", k, (float)x->max_oil_bins[k]);
    for (k = 0; k < (int)(sizeof x->max_oil_values / sizeof x->max_oil_values[0]); k++)
        fx_put(c, "maximumOilPressureValues", k, (float)x->max_oil_values[k]);
    fx_put(c, "maxInjectorDutyInstant", 0, (float)x->inj_duty_instant);
    fx_put(c, "maxInjectorDutySustained", 0, (float)x->inj_duty_sustained);
    fx_put(c, "maxInjectorDutySustainedTimeout", 0, (float)x->inj_duty_sustained_timeout);
    fx_put(c, "isCylinderCleanupEnabled", 0, (float)x->cylinder_cleanup);
    fx_put(c, "kickStartCranking", 0, (float)x->kick_start_cranking);
    fx_put(c, "mc33_t_hold_tot", 0, (float)x->gdi_t_hold_tot);
}

void fx_ce_launch_cfg_sync(ce_cfg *c, const ce_launch_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "launchControlEnabled", 0, (float)x->enabled);
    fx_put(c, "launchActivationMode", 0, (float)x->activation_mode);
    fx_put(c, "launchSpeedThreshold", 0, (float)x->speed_threshold);
    fx_put(c, "launchTpsThreshold", 0, (float)x->tps_threshold);
    fx_put(c, "launchRpm", 0, (float)x->rpm);
    fx_put(c, "launchRpmWindow", 0, (float)x->rpm_window);
    fx_put(c, "launchRpmThreshold", 0, (float)x->rpm_threshold);
    fx_put(c, "launchCorrectionsEndRpm", 0, (float)x->corrections_end_rpm);
    fx_put(c, "initialIgnitionCutPercent", 0, (float)x->initial_cut_pct);
    fx_put(c, "finalIgnitionCutPercentBeforeLaunch", 0, (float)x->final_cut_pct);
    fx_put(c, "launchSparkCutEnable", 0, (float)x->spark_cut_enable);
    fx_put(c, "launchFuelCutEnable", 0, (float)x->fuel_cut_enable);
    fx_put(c, "launchFuelAdderPercent", 0, (float)x->fuel_adder_pct);
    fx_put(c, "enableLaunchRetard", 0, (float)x->enable_retard);
    fx_put(c, "launchTimingRetard", 0, (float)x->timing_retard);
    fx_put(c, "launchSmoothRetard", 0, (float)x->smooth_retard);
    if (x->trq != 0)
        fx_ce_trq_cfg_sync(c, x->trq);
    else
        fx_put(c, "torqueReductionEnabled", 0, 0.0f);
}

void fx_ce_trq_cfg_sync(ce_cfg *c, const ce_trq_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "torqueReductionEnabled", 0, (float)x->enabled);
    fx_put(c, "torqueReductionActivationMode", 0, (float)x->mode);
    fx_put(c, "torqueReductionActivationTemperature", 0, (float)x->activation_temp);
    fx_put(c, "torqueReductionArmingRpm", 0, (float)x->arming_rpm);
    fx_put(c, "torqueReductionArmingApp", 0, (float)x->arming_app);
    fx_put(c, "limitTorqueReductionTime", 0, (float)x->limit_time);
    for (k = 0; k < (int)(sizeof x->cut_gear_bins / sizeof x->cut_gear_bins[0]); k++)
        fx_put(c, "torqueReductionCutGearBins", k, (float)x->cut_gear_bins[k]);
    for (k = 0; k < (int)(sizeof x->cut_x_bins / sizeof x->cut_x_bins[0]); k++)
        fx_put(c, "torqueReductionCutXBins", k, (float)x->cut_x_bins[k]);
    for (k = 0; k < (int)(sizeof x->cut_table / sizeof x->cut_table[0]); k++)
        fx_put(c, "torqueReductionIgnitionCutTable", k, (float)x->cut_table[k]);
    for (k = 0; k < (int)(sizeof x->time_gear_bins / sizeof x->time_gear_bins[0]); k++)
        fx_put(c, "torqueReductionTimeGearBins", k, (float)x->time_gear_bins[k]);
    for (k = 0; k < (int)(sizeof x->time_x_bins / sizeof x->time_x_bins[0]); k++)
        fx_put(c, "torqueReductionTimeXBins", k, (float)x->time_x_bins[k]);
    for (k = 0; k < (int)(sizeof x->time_table / sizeof x->time_table[0]); k++)
        fx_put(c, "torqueReductionTimeTable", k, (float)x->time_table[k]);
    for (k = 0; k < (int)(sizeof x->retard_gear_bins / sizeof x->retard_gear_bins[0]); k++)
        fx_put(c, "torqueReductionIgnitionRetardGearBins", k, (float)x->retard_gear_bins[k]);
    for (k = 0; k < (int)(sizeof x->retard_x_bins / sizeof x->retard_x_bins[0]); k++)
        fx_put(c, "torqueReductionIgnitionRetardXBins", k, (float)x->retard_x_bins[k]);
    for (k = 0; k < (int)(sizeof x->retard_table / sizeof x->retard_table[0]); k++)
        fx_put(c, "torqueReductionIgnitionRetardTable", k, (float)x->retard_table[k]);
}

void fx_ce_nos_cfg_sync(ce_cfg *c, const ce_nos_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "nitrousControlEnabled", 0, (float)x->enabled);
    fx_put(c, "nitrousControlArmingMethod", 0, (float)x->arming_method);
    fx_put(c, "nitrousLuaGaugeMeaning", 0, (float)x->lua_gauge_meaning);
    fx_put(c, "nitrousLuaGaugeArmingValue", 0, (float)x->lua_gauge_arming_value);
    fx_put(c, "nitrousMinimumVehicleSpeed", 0, (float)x->min_speed);
    fx_put(c, "nitrousMinimumTps", 0, (float)x->min_tps);
    fx_put(c, "nitrousMinimumClt", 0, (float)x->min_clt);
    fx_put(c, "nitrousMaximumMap", 0, (float)x->max_map);
    fx_put(c, "nitrousMaximumAfr", 0, (float)x->max_afr);
    fx_put(c, "nitrousActivationRpm", 0, (float)x->activation_rpm);
    fx_put(c, "nitrousDeactivationRpm", 0, (float)x->deactivation_rpm);
    fx_put(c, "nitrousDeactivationRpmWindow", 0, (float)x->deactivation_rpm_window);
    fx_put(c, "nitrousFuelAdderPercent", 0, (float)x->fuel_adder_pct);
    fx_put(c, "nitrousIgnitionRetard", 0, (float)x->ignition_retard);
}

void fx_ce_als_cfg_sync(ce_cfg *c, const ce_als_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "antiLagEnabled", 0, (float)x->enabled);
    fx_put(c, "antiLagActivationMode", 0, (float)x->activation_mode);
    fx_put(c, "ALSMinRPM", 0, (float)x->min_rpm);
    fx_put(c, "ALSMaxRPM", 0, (float)x->max_rpm);
    fx_put(c, "ALSMinCLT", 0, (float)x->min_clt);
    fx_put(c, "ALSMaxCLT", 0, (float)x->max_clt);
    fx_put(c, "ALSMaxTPS", 0, (float)x->max_tps);
    fx_put(c, "ALSMaxDuration", 0, (float)x->max_duration);
    for (k = 0; k < (int)(sizeof x->fuel_load_bins / sizeof x->fuel_load_bins[0]); k++)
        fx_put(c, "alsFuelAdjustmentLoadBins", k, (float)x->fuel_load_bins[k]);
    for (k = 0; k < (int)(sizeof x->fuel_rpm_bins / sizeof x->fuel_rpm_bins[0]); k++)
        fx_put(c, "alsFuelAdjustmentrpmBins", k, (float)x->fuel_rpm_bins[k]);
    for (k = 0; k < (int)(sizeof x->fuel_table / sizeof x->fuel_table[0]); k++)
        fx_put(c, "ALSFuelAdjustment", k, (float)x->fuel_table[k]);
    for (k = 0; k < (int)(sizeof x->ign_load_bins / sizeof x->ign_load_bins[0]); k++)
        fx_put(c, "alsIgnRetardLoadBins", k, (float)x->ign_load_bins[k]);
    for (k = 0; k < (int)(sizeof x->ign_rpm_bins / sizeof x->ign_rpm_bins[0]); k++)
        fx_put(c, "alsIgnRetardrpmBins", k, (float)x->ign_rpm_bins[k]);
    for (k = 0; k < (int)(sizeof x->ign_table / sizeof x->ign_table[0]); k++)
        fx_put(c, "ALSTimingRetardTable", k, (float)x->ign_table[k]);
}

void fx_ce_tc_cfg_sync(ce_cfg *c, const ce_tc_cfg *x)
{
    int k;

    (void)k;
    for (k = 0; k < (int)(sizeof x->slip_bins / sizeof x->slip_bins[0]); k++)
        fx_put(c, "tractionControlSlipBins", k, (float)x->slip_bins[k]);
    for (k = 0; k < (int)(sizeof x->speed_bins / sizeof x->speed_bins[0]); k++)
        fx_put(c, "tractionControlSpeedBins", k, (float)x->speed_bins[k]);
    for (k = 0; k < (int)(sizeof x->etb_drop / sizeof x->etb_drop[0]); k++)
        fx_put(c, "tractionControlEtbDrop", k, (float)x->etb_drop[k]);
    for (k = 0; k < (int)(sizeof x->timing_drop / sizeof x->timing_drop[0]); k++)
        fx_put(c, "tractionControlTimingDrop", k, (float)x->timing_drop[k]);
    for (k = 0; k < (int)(sizeof x->ign_skip / sizeof x->ign_skip[0]); k++)
        fx_put(c, "tractionControlIgnitionSkip", k, (float)x->ign_skip[k]);
}

void fx_ce_dfco_cfg_sync(ce_cfg *c, const ce_dfco_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "coastingFuelCutEnabled", 0, (float)x->enabled);
    fx_put(c, "dfcoFuelCutMode", 0, (float)x->mode);
    fx_put(c, "coastingFuelCutRequiresGear", 0, (float)x->requires_gear);
    fx_put(c, "coastingFuelCutClt", 0, (float)x->clt);
    fx_put(c, "coastingFuelCutMap", 0, (float)x->map);
    fx_put(c, "coastingFuelCutTps", 0, (float)x->tps);
    fx_put(c, "coastingFuelCutRpmHigh", 0, (float)x->rpm_high);
    fx_put(c, "coastingFuelCutRpmLow", 0, (float)x->rpm_low);
    fx_put(c, "coastingFuelCutVssHigh", 0, (float)x->vss_high);
    fx_put(c, "coastingFuelCutVssLow", 0, (float)x->vss_low);
    fx_put(c, "dfcoDelay", 0, (float)x->delay);
    fx_put(c, "dfcoRetardDeg", 0, (float)x->retard_deg);
    fx_put(c, "dfcoRetardRampInTime", 0, (float)x->retard_ramp_in);
    fx_put(c, "smDecelRateThreshold", 0, (float)x->sm_decel_rate);
}

void fx_ce_ltft_cfg_sync(ce_cfg *c, const ce_ltft_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "ltft_enabled", 0, (float)x->enabled);
    fx_put(c, "ltft_correctionEnabled", 0, (float)x->correction_enabled);
    fx_put(c, "ltft_deadband", 0, (float)x->deadband);
    fx_put(c, "ltft_maxAdd", 0, (float)x->max_add);
    fx_put(c, "ltft_maxRemove", 0, (float)x->max_remove);
    fx_put(c, "ltft_timeConstant1", 0, (float)x->time_constant[0]);
    fx_put(c, "ltft_timeConstant2", 0, (float)x->time_constant[1]);
    fx_put(c, "ltft_timeConstant3", 0, (float)x->time_constant[2]);
    fx_put(c, "ltft_timeConstant4", 0, (float)x->time_constant[3]);
}

static ce_limp_cfg last_ce_limp_cfg;
static int have_ce_limp_cfg;
static void sync_ce_limp_cfg(const ce_limp_cfg *x)
{
    if (!have_ce_limp_cfg || memcmp(x, &last_ce_limp_cfg, sizeof *x) != 0) {
        fx_ce_limp_cfg_sync(fx_tune(), x);
        last_ce_limp_cfg = *x;
        have_ce_limp_cfg = 1;
    }
}

static ce_launch_cfg last_ce_launch_cfg;
static int have_ce_launch_cfg;
static void sync_ce_launch_cfg(const ce_launch_cfg *x)
{
    if (!have_ce_launch_cfg || memcmp(x, &last_ce_launch_cfg, sizeof *x) != 0) {
        fx_ce_launch_cfg_sync(fx_tune(), x);
        last_ce_launch_cfg = *x;
        have_ce_launch_cfg = 1;
    }
}

static ce_trq_cfg last_ce_trq_cfg;
static int have_ce_trq_cfg;
static void sync_ce_trq_cfg(const ce_trq_cfg *x)
{
    if (!have_ce_trq_cfg || memcmp(x, &last_ce_trq_cfg, sizeof *x) != 0) {
        fx_ce_trq_cfg_sync(fx_tune(), x);
        last_ce_trq_cfg = *x;
        have_ce_trq_cfg = 1;
    }
}

static ce_nos_cfg last_ce_nos_cfg;
static int have_ce_nos_cfg;
static void sync_ce_nos_cfg(const ce_nos_cfg *x)
{
    if (!have_ce_nos_cfg || memcmp(x, &last_ce_nos_cfg, sizeof *x) != 0) {
        fx_ce_nos_cfg_sync(fx_tune(), x);
        last_ce_nos_cfg = *x;
        have_ce_nos_cfg = 1;
    }
}

static ce_als_cfg last_ce_als_cfg;
static int have_ce_als_cfg;
static void sync_ce_als_cfg(const ce_als_cfg *x)
{
    if (!have_ce_als_cfg || memcmp(x, &last_ce_als_cfg, sizeof *x) != 0) {
        fx_ce_als_cfg_sync(fx_tune(), x);
        last_ce_als_cfg = *x;
        have_ce_als_cfg = 1;
    }
}

static ce_tc_cfg last_ce_tc_cfg;
static int have_ce_tc_cfg;
static void sync_ce_tc_cfg(const ce_tc_cfg *x)
{
    if (!have_ce_tc_cfg || memcmp(x, &last_ce_tc_cfg, sizeof *x) != 0) {
        fx_ce_tc_cfg_sync(fx_tune(), x);
        last_ce_tc_cfg = *x;
        have_ce_tc_cfg = 1;
    }
}

static ce_dfco_cfg last_ce_dfco_cfg;
static int have_ce_dfco_cfg;
static void sync_ce_dfco_cfg(const ce_dfco_cfg *x)
{
    if (!have_ce_dfco_cfg || memcmp(x, &last_ce_dfco_cfg, sizeof *x) != 0) {
        fx_ce_dfco_cfg_sync(fx_tune(), x);
        last_ce_dfco_cfg = *x;
        have_ce_dfco_cfg = 1;
    }
}

static ce_ltft_cfg last_ce_ltft_cfg;
static int have_ce_ltft_cfg;
static void sync_ce_ltft_cfg(const ce_ltft_cfg *x)
{
    if (!have_ce_ltft_cfg || memcmp(x, &last_ce_ltft_cfg, sizeof *x) != 0) {
        fx_ce_ltft_cfg_sync(fx_tune(), x);
        last_ce_ltft_cfg = *x;
        have_ce_ltft_cfg = 1;
    }
}

void fxw_ce_limp_update(ce_limp *l, const ce_limp_cfg *c, const ce_limp_in *in)
{
    sync_ce_limp_cfg(c);
    ce_limp_update(l, fx_tune(), in);
}

void fxw_ce_limp_update_rev_limit(ce_limp *l, const ce_limp_cfg *c, p_bool clt_valid, float clt, float rpm)
{
    sync_ce_limp_cfg(c);
    ce_limp_update_rev_limit(l, fx_tune(), clt_valid, clt, rpm);
}

float fxw_ce_limp_timing_retard(const ce_limp *l, const ce_limp_cfg *c)
{
    sync_ce_limp_cfg(c);
    return ce_limp_timing_retard(l, fx_tune());
}

float fxw_ce_limp_fuel_correction(const ce_limp *l, const ce_limp_cfg *c)
{
    sync_ce_limp_cfg(c);
    return ce_limp_fuel_correction(l, fx_tune());
}

p_bool fxw_ce_launch_inside_switch(const ce_launch_cfg *c, const ce_launch_in *in)
{
    sync_ce_launch_cfg(c);
    return ce_launch_inside_switch(fx_tune(), in);
}

p_bool fxw_ce_launch_inside_speed(const ce_launch_cfg *c, const ce_launch_in *in)
{
    sync_ce_launch_cfg(c);
    return ce_launch_inside_speed(fx_tune(), in);
}

p_bool fxw_ce_launch_inside_tps(const ce_launch_cfg *c, const ce_launch_in *in)
{
    sync_ce_launch_cfg(c);
    return ce_launch_inside_tps(fx_tune(), in);
}

int fxw_ce_launch_rpm_condition(const ce_launch_cfg *c, float rpm)
{
    sync_ce_launch_cfg(c);
    return ce_launch_rpm_condition(fx_tune(), rpm);
}

int fxw_ce_launch_condition(ce_launch *l, const ce_launch_cfg *c, const ce_launch_in *in, float rpm)
{
    sync_ce_launch_cfg(c);
    return ce_launch_condition(l, fx_tune(), in, rpm);
}

void fxw_ce_launch_update(ce_launch *l, const ce_launch_cfg *c, const ce_launch_in *in)
{
    sync_ce_launch_cfg(c);
    ce_launch_update(l, fx_tune(), in);
}

float fxw_ce_launch_fuel_coefficient(const ce_launch *l, const ce_launch_cfg *c)
{
    sync_ce_launch_cfg(c);
    return ce_launch_fuel_coefficient(l, fx_tune());
}

p_bool fxw_ce_launch_spark_retard(const ce_launch *l, const ce_launch_cfg *c, float rpm)
{
    sync_ce_launch_cfg(c);
    return ce_launch_spark_retard(l, fx_tune(), rpm);
}

p_bool fxw_ce_launch_fuel_retard(const ce_launch *l, const ce_launch_cfg *c, float rpm)
{
    sync_ce_launch_cfg(c);
    return ce_launch_fuel_retard(l, fx_tune(), rpm);
}

p_bool fxw_ce_launch_timing(const ce_launch *l, const ce_launch_cfg *c, float rpm, float advance, float *out)
{
    sync_ce_launch_cfg(c);
    return ce_launch_timing(l, fx_tune(), rpm, advance, out);
}

p_bool fxw_ce_launch_or_pre(const ce_launch *l, const ce_launch_cfg *c)
{
    sync_ce_launch_cfg(c);
    return ce_launch_or_pre(l, fx_tune());
}

p_bool fxw_ce_launch_owns_shared_trigger(const ce_launch *l, const ce_launch_cfg *c)
{
    sync_ce_launch_cfg(c);
    return ce_launch_owns_shared_trigger(l, fx_tune());
}

void fxw_ce_trq_update(ce_trq *t, const ce_trq_cfg *c, const ce_trq_in *in, p_bool time_x_valid, float time_x, int gear)
{
    sync_ce_trq_cfg(c);
    ce_trq_update(t, fx_tune(), in, time_x_valid, time_x, gear);
}

float fxw_ce_trq_spark_skip_ratio(const ce_trq *t, const ce_trq_cfg *c, p_bool x_valid, float x, int gear)
{
    sync_ce_trq_cfg(c);
    return ce_trq_spark_skip_ratio(t, fx_tune(), x_valid, x, gear);
}

float fxw_ce_trq_ignition_retard(const ce_trq_cfg *c, p_bool x_valid, float x, int gear)
{
    sync_ce_trq_cfg(c);
    return ce_trq_ignition_retard(fx_tune(), x_valid, x, gear);
}

p_bool fxw_ce_trq_timing(const ce_trq *t, const ce_trq_cfg *c, p_bool x_valid, float x, int gear, float *out)
{
    sync_ce_trq_cfg(c);
    return ce_trq_timing(t, fx_tune(), x_valid, x, gear, out);
}

void fxw_ce_nos_fast(ce_nos *n, const ce_nos_cfg *c, const ce_nos_in *in)
{
    sync_ce_nos_cfg(c);
    ce_nos_fast(n, fx_tune(), in);
}

void fxw_ce_nos_slow(ce_nos *n, const ce_nos_cfg *c, const ce_nos_in *in)
{
    sync_ce_nos_cfg(c);
    ce_nos_slow(n, fx_tune(), in);
}

float fxw_ce_nos_fuel_coefficient(const ce_nos *n, const ce_nos_cfg *c)
{
    sync_ce_nos_cfg(c);
    return ce_nos_fuel_coefficient(n, fx_tune());
}

float fxw_ce_nos_ignition_retard(const ce_nos *n, const ce_nos_cfg *c)
{
    sync_ce_nos_cfg(c);
    return ce_nos_ignition_retard(n, fx_tune());
}

p_bool fxw_ce_als_inside_timer(const ce_als *a, const ce_als_cfg *c, p_u32 now_us)
{
    sync_ce_als_cfg(c);
    return ce_als_inside_timer(a, fx_tune(), now_us);
}

void fxw_ce_als_update(ce_als *a, const ce_als_cfg *c, const ce_als_in *in)
{
    sync_ce_als_cfg(c);
    ce_als_update(a, fx_tune(), in);
}

float fxw_ce_als_fuel_correction(const ce_als *a, const ce_als_cfg *c, float intent, float rpm)
{
    sync_ce_als_cfg(c);
    return ce_als_fuel_correction(a, fx_tune(), intent, rpm);
}

float fxw_ce_tc_etb_drop(const ce_tc_cfg *c, float slip, float speed)
{
    sync_ce_tc_cfg(c);
    return ce_tc_etb_drop(fx_tune(), slip, speed);
}

float fxw_ce_tc_timing_drop(const ce_tc_cfg *c, float slip, float speed)
{
    sync_ce_tc_cfg(c);
    return ce_tc_timing_drop(fx_tune(), slip, speed);
}

float fxw_ce_tc_ign_skip(const ce_tc_cfg *c, float slip, float speed)
{
    sync_ce_tc_cfg(c);
    return ce_tc_ign_skip(fx_tune(), slip, speed);
}

void fxw_ce_dfco_update(ce_dfco *d, const ce_dfco_cfg *c, const ce_dfco_in *in)
{
    sync_ce_dfco_cfg(c);
    ce_dfco_update(d, fx_tune(), in);
}

p_bool fxw_ce_dfco_cut_fuel(const ce_dfco *d, const ce_dfco_cfg *c, p_u32 now_us)
{
    sync_ce_dfco_cfg(c);
    return ce_dfco_cut_fuel(d, fx_tune(), now_us);
}

float fxw_ce_dfco_timing_retard(const ce_dfco *d, const ce_dfco_cfg *c, p_u32 now_us)
{
    sync_ce_dfco_cfg(c);
    return ce_dfco_timing_retard(d, fx_tune(), now_us);
}

void fxw_ce_ltft_learn(ce_ltft *l, ce_ltft_state *s, const ce_ltft_cfg *c, const ce_cl_result *in, float rpm, float load, const float *load_bins, const float *rpm_bins, float dt_s, p_bool stft_enabled, p_bool launch_active)
{
    sync_ce_ltft_cfg(c);
    ce_ltft_learn(l, s, fx_tune(), in, rpm, load, load_bins, rpm_bins, dt_s, stft_enabled, launch_active);
}

ce_cl_result fxw_ce_ltft_get_trims(ce_ltft *l, const ce_ltft_state *s, const ce_ltft_cfg *c, float rpm, float load, const float *load_bins, const float *rpm_bins)
{
    sync_ce_ltft_cfg(c);
    return ce_ltft_get_trims(l, s, fx_tune(), rpm, load, load_bins, rpm_bins);
}

