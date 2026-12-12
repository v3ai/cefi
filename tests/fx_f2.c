/* fx_f2.c - the old float settings structs of the f2 libraries: their defaults, their write into the tune and the
 * wrappers of the library calls (see fx_f2.h). Test code only. */
#define FX_NO_REDIRECT
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "fx_ignidle.h"
#include "fx_f2_types.h"
#include "ce_inj.h"
#include "ce_stft.h"
#include "ce_roll.h"
#include "fx_f2.h"

void ce_stage_cfg_defaults(ce_stage_cfg *c)
{
    int i, j;
    c->enabled = 0;
    for (i = 0; i < CE_INJ_STAGE_N; i++) {
        for (j = 0; j < CE_INJ_STAGE_N; j++) {
            c->table[i][j] = 0.0f;
        }
    }
    ce_pr_linear_curve(c->load_bins, CE_INJ_STAGE_N, 0.0f, 100.0f, 10.0f);   /* setLinearCurve(.., 0, 100, 10) */
    ce_pr_rpm_bin(c->rpm_bins, CE_INJ_STAGE_N);
}

void ce_injph_cfg_defaults(ce_injph_cfg *c)
{
    int i, j;
    c->timing_mode = CE_INJ_TIMING_END;
    for (i = 0; i < CE_INJ_PHASE_N; i++) {
        for (j = 0; j < CE_INJ_PHASE_N; j++) {
            c->phase[i][j] = -400.0f;       /* PORT_INJECTION_OFFSET */
        }
    }
    /* setFuelTablesLoadBin(10, 160): the load axis; setRpmTableBin */
    ce_pr_linear_curve(c->load_bins, CE_INJ_PHASE_N, 10.0f, 160.0f, 1.0f);
    ce_pr_rpm_bin(c->rpm_bins, CE_INJ_PHASE_N);
}

void ce_stft_cfg_defaults(ce_stft_cfg *c)
{
    int i;
    c->enabled = 0;                     /* default to disabled */
    c->ignore_error_magnitude = 0;      /* proportional mode (wideband sensors) */
    c->use_state_machine = 0;
    c->state_based = 0;
    c->no_trim_after_dfco_s = 5.0f;     /* also used in the lambda monitor */
    c->no_trim_after_accel_s = 0.0f;
    c->startup_delay = 60.0f;           /* some O2 sensors are slow to warm up */
    c->min_afr = 12.0f;
    c->max_afr = 17.0f;
    c->min_clt = 60.0f;
    c->deadband = 0.5f;
    c->max_idle_rpm = 1000.0f;
    c->max_overrun_load = 35.0f;
    c->min_power_load = 85.0f;
    for (i = 0; i < CE_STFT_CELLS; i++) {
        c->cell[i].time_constant = 30.0f;
        c->cell[i].max_add = 5.0f;
        c->cell[i].max_remove = 5.0f;
    }
    for (i = 0; i < CE_STFT_MAX_CYL; i++) {
        c->bank_select[i] = 0;
    }
}

void ce_lmon_cfg_defaults(ce_lmon_cfg *c)
{
    int i, j;
    c->enabled = 0;
    c->min_load = 60.0f;
    c->min_rpm = 2500.0f;
    c->min_tps = 50.0f;
    c->timeout_s = 0.5f;
    c->restore_load = 30.0f;
    c->restore_rpm = 2000.0f;
    c->restore_tps = 20.0f;
    c->no_trim_after_dfco_s = 5.0f;
    for (i = 0; i < CE_LMON_LOAD_N; i++) {
        for (j = 0; j < CE_LMON_RPM_N; j++) {
            c->dev_table[i][j] = 0.0f;
        }
    }
    /* cefi deviation: rusEFI never sets lambdaMaxDeviationLoadBins / RpmBins (they stay
       0); cefi gives them a rising axis so that a table filled in later interpolates */
    for (i = 0; i < CE_LMON_LOAD_N; i++) {
        c->dev_load_bins[i] = 20.0f + 20.0f * (float)i;
    }
    for (j = 0; j < CE_LMON_RPM_N; j++) {
        c->dev_rpm_bins[j] = 1000.0f * (float)(j + 1);
    }
}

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

void fx_ce_stage_cfg_sync(ce_cfg *c, const ce_stage_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "enableStagedInjection", 0, (float)x->enabled);
    for (k = 0; k < (int)(sizeof x->table / sizeof(float)); k++)
        fx_put(c, "injectorStagingTable", k, ((const float *)x->table)[k]);
    for (k = 0; k < (int)(sizeof x->load_bins / sizeof x->load_bins[0]); k++)
        fx_put(c, "injectorStagingLoadBins", k, (float)x->load_bins[k]);
    for (k = 0; k < (int)(sizeof x->rpm_bins / sizeof x->rpm_bins[0]); k++)
        fx_put(c, "injectorStagingRpmBins", k, (float)x->rpm_bins[k]);
}

void fx_ce_injph_cfg_sync(ce_cfg *c, const ce_injph_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "injectionTimingMode", 0, (float)x->timing_mode);
    for (k = 0; k < (int)(sizeof x->phase / sizeof(float)); k++)
        fx_put(c, "injectionPhase", k, ((const float *)x->phase)[k]);
    for (k = 0; k < (int)(sizeof x->load_bins / sizeof x->load_bins[0]); k++)
        fx_put(c, "injPhaseLoadBins", k, (float)x->load_bins[k]);
    for (k = 0; k < (int)(sizeof x->rpm_bins / sizeof x->rpm_bins[0]); k++)
        fx_put(c, "injPhaseRpmBins", k, (float)x->rpm_bins[k]);
}

void fx_ce_stft_cfg_sync(ce_cfg *c, const ce_stft_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "fuelClosedLoopCorrectionEnabled", 0, (float)x->enabled);
    fx_put(c, "stftIgnoreErrorMagnitude", 0, (float)x->ignore_error_magnitude);
    fx_put(c, "useEngineStateMachine", 0, (float)x->use_state_machine);
    fx_put(c, "stateBasedStft", 0, (float)x->state_based);
    fx_put(c, "noFuelTrimAfterDfcoTime", 0, (float)x->no_trim_after_dfco_s);
    fx_put(c, "noFuelTrimAfterAccelTime", 0, (float)x->no_trim_after_accel_s);
    fx_put(c, "stft_maxIdleRegionRpm", 0, (float)x->max_idle_rpm);
    fx_put(c, "stft_maxOverrunLoad", 0, (float)x->max_overrun_load);
    fx_put(c, "stft_minPowerLoad", 0, (float)x->min_power_load);
    fx_put(c, "stft_deadband", 0, (float)x->deadband);
    fx_put(c, "stft_minClt", 0, (float)x->min_clt);
    fx_put(c, "stft_minAfr", 0, (float)x->min_afr);
    fx_put(c, "stft_maxAfr", 0, (float)x->max_afr);
    fx_put(c, "stft_startupDelay", 0, (float)x->startup_delay);
    for (k = 0; k < CE_STFT_CELLS; k++) {
        char nm[48];

        sprintf(nm, "stft_cellCfgs%d_maxAdd", k + 1);
        fx_put(c, nm, 0, x->cell[k].max_add);
        sprintf(nm, "stft_cellCfgs%d_maxRemove", k + 1);
        fx_put(c, nm, 0, x->cell[k].max_remove);
        sprintf(nm, "stft_cellCfgs%d_timeConstant", k + 1);
        fx_put(c, nm, 0, x->cell[k].time_constant);
    }
    for (k = 0; k < CE_STFT_MAX_CYL; k++) {
        char nm[32];

        sprintf(nm, "cylinderBankSelect%d", k + 1);
        fx_put(c, nm, 0, (float)x->bank_select[k] + 1.0f);
    }
}

void fx_ce_lmon_cfg_sync(ce_cfg *c, const ce_lmon_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "lambdaProtectionEnable", 0, (float)x->enabled);
    fx_put(c, "lambdaProtectionMinRpm", 0, (float)x->min_rpm);
    fx_put(c, "lambdaProtectionMinLoad", 0, (float)x->min_load);
    fx_put(c, "lambdaProtectionMinTps", 0, (float)x->min_tps);
    fx_put(c, "lambdaProtectionTimeout", 0, (float)x->timeout_s);
    fx_put(c, "lambdaProtectionRestoreRpm", 0, (float)x->restore_rpm);
    fx_put(c, "lambdaProtectionRestoreLoad", 0, (float)x->restore_load);
    fx_put(c, "lambdaProtectionRestoreTps", 0, (float)x->restore_tps);
    fx_put(c, "noFuelTrimAfterDfcoTime", 0, (float)x->no_trim_after_dfco_s);
    for (k = 0; k < (int)(sizeof x->dev_table / sizeof(float)); k++)
        fx_put(c, "lambdaMaxDeviationTable", k, ((const float *)x->dev_table)[k]);
    for (k = 0; k < (int)(sizeof x->dev_load_bins / sizeof x->dev_load_bins[0]); k++)
        fx_put(c, "lambdaMaxDeviationLoadBins", k, (float)x->dev_load_bins[k]);
    for (k = 0; k < (int)(sizeof x->dev_rpm_bins / sizeof x->dev_rpm_bins[0]); k++)
        fx_put(c, "lambdaMaxDeviationRpmBins", k, (float)x->dev_rpm_bins[k]);
}

void fx_ce_roll_cfg_sync(ce_cfg *c, const ce_roll_cfg *x)
{
    int k;

    (void)k;
    fx_put(c, "rollingLaunchEnabled", 0, (float)x->enabled);
    fx_put(c, "rollingLaunchRpmWindow", 0, (float)x->rpm_window);
    fx_put(c, "rollingLaunchMinArmRpm", 0, (float)x->min_arm_rpm);
    fx_put(c, "rollingLaunchMaxRpm", 0, (float)x->max_rpm);
    fx_put(c, "rollingLaunchMinVss", 0, (float)x->min_vss);
    fx_put(c, "rollingLaunchTimingRetard", 0, (float)x->timing_retard);
    fx_put(c, "rollingLaunchFuelAdderPercent", 0, (float)x->fuel_adder_pct);
    fx_put(c, "rollingLaunchRampOutTime", 0, (float)x->ramp_out_s);
}

static ce_stage_cfg last_ce_stage_cfg;
static int have_ce_stage_cfg;
static void sync_ce_stage_cfg(const ce_stage_cfg *x)
{
    if (!have_ce_stage_cfg || memcmp(x, &last_ce_stage_cfg, sizeof *x) != 0) {
        fx_ce_stage_cfg_sync(fx_tune(), x);
        last_ce_stage_cfg = *x;
        have_ce_stage_cfg = 1;
    }
}

static ce_injph_cfg last_ce_injph_cfg;
static int have_ce_injph_cfg;
static void sync_ce_injph_cfg(const ce_injph_cfg *x)
{
    if (!have_ce_injph_cfg || memcmp(x, &last_ce_injph_cfg, sizeof *x) != 0) {
        fx_ce_injph_cfg_sync(fx_tune(), x);
        last_ce_injph_cfg = *x;
        have_ce_injph_cfg = 1;
    }
}

static ce_stft_cfg last_ce_stft_cfg;
static int have_ce_stft_cfg;
static void sync_ce_stft_cfg(const ce_stft_cfg *x)
{
    if (!have_ce_stft_cfg || memcmp(x, &last_ce_stft_cfg, sizeof *x) != 0) {
        fx_ce_stft_cfg_sync(fx_tune(), x);
        last_ce_stft_cfg = *x;
        have_ce_stft_cfg = 1;
    }
}

static ce_lmon_cfg last_ce_lmon_cfg;
static int have_ce_lmon_cfg;
static void sync_ce_lmon_cfg(const ce_lmon_cfg *x)
{
    if (!have_ce_lmon_cfg || memcmp(x, &last_ce_lmon_cfg, sizeof *x) != 0) {
        fx_ce_lmon_cfg_sync(fx_tune(), x);
        last_ce_lmon_cfg = *x;
        have_ce_lmon_cfg = 1;
    }
}

static ce_roll_cfg last_ce_roll_cfg;
static int have_ce_roll_cfg;
static void sync_ce_roll_cfg(const ce_roll_cfg *x)
{
    if (!have_ce_roll_cfg || memcmp(x, &last_ce_roll_cfg, sizeof *x) != 0) {
        fx_ce_roll_cfg_sync(fx_tune(), x);
        last_ce_roll_cfg = *x;
        have_ce_roll_cfg = 1;
    }
}

float fxw_ce_stage_fraction(ce_stage *s, const ce_stage_cfg *c, float rpm, float load)
{
    sync_ce_stage_cfg(c);
    return ce_stage_fraction(s, fx_tune(), rpm, load);
}

void fxw_ce_stage_split(ce_stage *s, const ce_stage_cfg *c, const ce_inj_model *primary, const ce_inj_cfg *pcfg, const ce_inj_model *secondary, const ce_inj_cfg *scfg, float rpm, float load, float mass_g, float *dur1_ms, float *dur2_ms)
{
    sync_ce_stage_cfg(c);
    ce_stage_split(s, fx_tune(), primary, pcfg, secondary, scfg, rpm, load, mass_g, dur1_ms, dur2_ms);
}

float fxw_ce_injph_offset(const ce_injph_cfg *c, float rpm, float load, float cycle)
{
    sync_ce_injph_cfg(c);
    return ce_injph_offset(fx_tune(), rpm, load, cycle);
}

int fxw_ce_stft_bin(ce_stft *s, const ce_stft_cfg *c, const ce_stft_in *in, float rpm, float load)
{
    sync_ce_stft_cfg(c);
    return ce_stft_bin(s, fx_tune(), in, rpm, load);
}

int fxw_ce_stft_correction_state(const ce_stft_cfg *c, const ce_stft_in *in)
{
    sync_ce_stft_cfg(c);
    return ce_stft_correction_state(fx_tune(), in);
}

int fxw_ce_stft_learning_state(const ce_stft_cfg *c, const ce_stft_in *in, int bank)
{
    sync_ce_stft_cfg(c);
    return ce_stft_learning_state(fx_tune(), in, bank);
}

ce_cl_result fxw_ce_stft_correct(ce_stft *s, const ce_stft_cfg *c, const ce_stft_in *in)
{
    sync_ce_stft_cfg(c);
    return ce_stft_correct(s, fx_tune(), in);
}

float fxw_ce_stft_cyl_trim(const ce_stft_cfg *c, int cylinder, const ce_cl_result *stft, const ce_cl_result *ltft)
{
    sync_ce_stft_cfg(c);
    return ce_stft_cyl_trim(fx_tune(), cylinder, stft, ltft);
}

float fxw_ce_lmon_max_allowed(const ce_lmon_cfg *c, const ce_lmon_in *in)
{
    sync_ce_lmon_cfg(c);
    return ce_lmon_max_allowed(fx_tune(), in);
}

p_bool fxw_ce_lmon_is_good(const ce_lmon_cfg *c, const ce_lmon_in *in)
{
    sync_ce_lmon_cfg(c);
    return ce_lmon_is_good(fx_tune(), in);
}

p_bool fxw_ce_lmon_restore_ok(const ce_lmon_cfg *c, const ce_lmon_in *in)
{
    sync_ce_lmon_cfg(c);
    return ce_lmon_restore_ok(fx_tune(), in);
}

void fxw_ce_lmon_update(ce_lmon *m, const ce_lmon_cfg *c, const ce_lmon_in *in)
{
    sync_ce_lmon_cfg(c);
    ce_lmon_update(m, fx_tune(), in);
}

void fxw_ce_roll_slow(ce_roll *r, const ce_roll_cfg *c, p_u32 now_us, p_bool rpm_valid, float rpm, p_bool vss_valid, float vss, p_bool switch_pin)
{
    sync_ce_roll_cfg(c);
    ce_roll_slow(r, fx_tune(), now_us, rpm_valid, rpm, vss_valid, vss, switch_pin);
}

float fxw_ce_roll_fuel_coef(const ce_roll *r, const ce_roll_cfg *c)
{
    sync_ce_roll_cfg(c);
    return ce_roll_fuel_coef(r, fx_tune());
}


/* cylinder 3 with a raw cylinderBankSelect3 the tune's limits (0..1) refuse, as a damaged tune would hold it */
float fx_stft_cyl3_trim_raw(const ce_stft_cfg *c, unsigned char raw, const ce_cl_result *stft, const ce_cl_result *ltft)
{
    sync_ce_stft_cfg(c);
    fx_tune()->cylinderBankSelect3 = raw;
    return ce_stft_cyl_trim(fx_tune(), 2, stft, ltft);
}
