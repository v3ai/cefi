/* ce_stft.c - short-term fuel trim regions and cells, bank map, lambda monitor
 * (universal C).
 * Translated from rusEFI firmware/controllers/math/closed_loop_fuel.cpp,
 * closed_loop_fuel_cell.cpp, util/math/deadband.h, math/lambda_monitor.cpp,
 * algo/engine2.cpp and algo/defaults/default_fuel.cpp at 4185dc5 (rusefi/rusefi),
 * (C) rusEFI contributors, GPL v3.
 * Deviations:
 *  - No engine singleton or sensors: every live value is in ce_stft_in / ce_lmon_in; the
 *    "time since" values are seconds the caller takes from its DFCO / limp / accel
 *    timers (large when never).
 *  - The integrator step is a parameter (rusEFI: FAST_CALLBACK_PERIOD_MS * 0.001f).
 *  - Settings are float in their final units; rusEFI's scaled integers quantise them
 *    (for example maxAdd in 0.1 %).
 *  - checkIfTuningVeNow (isTuningVeNow, the TunerStudio VE write detector) is an input
 *    flag. The 20 s tuning timeout is the caller's.
 *  - The Lambda sensor of bank 1 is the second sensor's reading; a bank without a valid
 *    sensor has no error and pauses its own learning (AFR out of range), as rusEFI.
 *  - The lambda monitor reads the "good" and "restore" decisions through functions of the
 *    inputs; ce_lmon_update_with() is rusEFI's mocked update (test_lambda_monitor). */
#include "ce_stft.h"
#include "ce_tab.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

#define PERCENT_DIV 0.01f

/* ================================================================== cell */

void ce_stft_cell_reset(ce_stft_cell *c)
{
    c->adjustment = 0.0f;
}

void ce_stft_cell_update(ce_stft_cell *c, float error, float deadband, p_bool ignore_magnitude,
                         float min_adj, float max_adj, float gain, float dt_s)
{
    float adjust;
    /* within the deadband: no adjustment */
    if (ce_fabs(error) < deadband) {
        return;
    }
    /* fixed magnitude: constant adjustment rate mode */
    if (ignore_magnitude) {
        error = (error > 0.0f) ? 0.1f : -0.1f;
    }
    adjust = gain * error * dt_s + c->adjustment;
    c->adjustment = ce_pr_clampf(min_adj, adjust, max_adj);
}

float ce_stft_cell_adjustment(const ce_stft_cell *c)
{
    return 1.0f + c->adjustment;
}

/* stft.cellCfgs[cell]: rusEFI's .ini lists the four elements as stft_cellCfgs1..4_*; a cell out of range reads the last */
static float cell_max_add(const ce_cfg *c, int cell)
{
    switch (cell) {
    case 0: return CE_F_stft_cellCfgs1_maxAdd(c);
    case 1: return CE_F_stft_cellCfgs2_maxAdd(c);
    case 2: return CE_F_stft_cellCfgs3_maxAdd(c);
    default: return CE_F_stft_cellCfgs4_maxAdd(c);
    }
}

static float cell_max_remove(const ce_cfg *c, int cell)
{
    switch (cell) {
    case 0: return CE_F_stft_cellCfgs1_maxRemove(c);
    case 1: return CE_F_stft_cellCfgs2_maxRemove(c);
    case 2: return CE_F_stft_cellCfgs3_maxRemove(c);
    default: return CE_F_stft_cellCfgs4_maxRemove(c);
    }
}

static float cell_time_constant(const ce_cfg *c, int cell)
{
    switch (cell) {
    case 0: return CE_F_stft_cellCfgs1_timeConstant(c);
    case 1: return CE_F_stft_cellCfgs2_timeConstant(c);
    case 2: return CE_F_stft_cellCfgs3_timeConstant(c);
    default: return CE_F_stft_cellCfgs4_timeConstant(c);
    }
}

float ce_stft_cell_max(const ce_cfg *c, int cell)
{
    float raw = 0.01f * cell_max_add(c, cell);
    /* no less than 0, no more than the maximum adjustment */
    return ce_pr_clampf(0.0f, raw, CE_STFT_MAX_ADJ);
}

float ce_stft_cell_min(const ce_cfg *c, int cell)
{
    float raw = -0.01f * cell_max_remove(c, cell);
    return ce_pr_clampf(-CE_STFT_MAX_ADJ, raw, 0.0f);
}

float ce_stft_cell_gain(const ce_cfg *c, int cell)
{
    /* clamp to reasonable limits: 100 ms to 100 s */
    float tc = ce_pr_clampf(0.1f, cell_time_constant(c, cell), 100.0f);
    return 1.0f / tc;
}

/* ================================================================== deadband */

p_bool ce_deadband_gt(ce_deadband *d, float band, float lhs, float rhs)
{
    /* within the deadband, be "sticky" with the previous value */
    float abs_error = ce_fabs(lhs - rhs);
    if (abs_error > band) {
        d->last = lhs > rhs;
    }
    return d->last;
}

p_bool ce_deadband_lt(ce_deadband *d, float band, float lhs, float rhs)
{
    return ce_deadband_gt(d, band, rhs, lhs);
}

/* ================================================================== stft */



void ce_stft_init(ce_stft *s)
{
    int b, i;
    for (b = 0; b < CE_STFT_BANKS; b++) {
        for (i = 0; i < CE_STFT_CELLS; i++) {
            ce_stft_cell_reset(&s->cells[b][i]);
        }
        s->learning_state[b] = CE_STFT_ENABLED;
        s->input_error[b] = 0.0f;
    }
    s->idle_db.last = 0;
    s->overrun_db.last = 0;
    s->load_db.last = 0;
    s->correction_bin = CE_FT_IDLE;
    s->learning_bin = CE_FT_IDLE;
    s->correction_state = CE_STFT_ENABLED;
}

int ce_stft_region_for_sm(int state)
{
    switch (state) {
    case CE_SM_IDLE:
    case CE_SM_AFTERSTART:
    case CE_SM_COASTING:
        return CE_FT_IDLE;
    case CE_SM_OVERRUN:
        return CE_FT_OVERRUN;
    case CE_SM_WOT:
        return CE_FT_POWER;
    default:
        /* all the others use the cruise cell; the learning gates still decide */
        return CE_FT_CRUISE;
    }
}

int ce_stft_bin(ce_stft *s, const ce_cfg *c, const ce_stft_in *in, float rpm, float load)
{
    if (((p_bool)CE_B(c, useEngineStateMachine)) && ((p_bool)CE_B(c, stateBasedStft))) {
        return ce_stft_region_for_sm(in->sm_state);
    }
    /* low RPM: idle (Deadband<25>) */
    if (ce_deadband_lt(&s->idle_db, 25.0f, rpm, CE_F_stft_maxIdleRegionRpm(c))) {
        return CE_FT_IDLE;
    }
    /* low load: overrun (Deadband<2>) */
    if (ce_deadband_lt(&s->overrun_db, 2.0f, load, ((float)c->stft_maxOverrunLoad))) {
        return CE_FT_OVERRUN;
    }
    /* high load: power (Deadband<2>) */
    if (ce_deadband_gt(&s->load_db, 2.0f, load, ((float)c->stft_minPowerLoad))) {
        return CE_FT_POWER;
    }
    return CE_FT_CRUISE;
}

int ce_stft_correction_state(const ce_cfg *c, const ce_stft_in *in)
{
    if (!((p_bool)CE_B(c, fuelClosedLoopCorrectionEnabled))) {
        return CE_STFT_DIS_SETTINGS;
    }
    if (in->tuning_ve_now) {
        return CE_STFT_DIS_TUNING;
    }
    if (!in->running) {
        return CE_STFT_DIS_RPM;
    }
    /* startup delay: allow the O2 sensor to warm up */
    if (((float)c->stft_startupDelay) > in->secs_since_cranking) {
        return CE_STFT_DIS_CRANKING_DELAY;
    }
    /* hot enough, and the CLT has not failed */
    if (!in->clt_valid || in->clt < ((float)c->stft_minClt)) {
        return CE_STFT_DIS_CLT;
    }
    return CE_STFT_ENABLED;
}

int ce_stft_learning_state(const ce_cfg *c, const ce_stft_in *in, int bank)
{
    /* rusEFI maps an unknown bank to SensorType::Invalid, which reads as 0: AFR out of range */
    float lambda = (bank >= 0 && bank < CE_STFT_BANKS && in->lambda_valid[bank])
                       ? in->lambda[bank] : 0.0f;
    float afr = lambda * CE_STOICH_RATIO;

    /* pause (but do not reset) when the AFR is off scale */
    if (ce_pr_is0(afr) || afr < CE_F_stft_minAfr(c) || afr > CE_F_stft_maxAfr(c)) {
        return CE_STFT_DIS_AFR_RANGE;
    }
    /* two-step launch: spark skip, launch cut and enrichment make feedback meaningless */
    if (in->launch_active) {
        return CE_STFT_DIS_LAUNCH;
    }
    if (in->secs_since_dfco < CE_F_noFuelTrimAfterDfcoTime(c)) {
        return CE_STFT_DIS_DFCO;
    }
    if (in->secs_since_accel < CE_F_noFuelTrimAfterAccelTime(c)) {
        return CE_STFT_DIS_TPS_ACCEL;
    }
    /* some other cut was active recently (2 s, not configurable) */
    if (in->secs_since_cut < 2.0f) {
        return CE_STFT_DIS_FUEL_CUT;
    }
    return CE_STFT_ENABLED;
}

ce_cl_result ce_stft_correct(ce_stft *s, const ce_cfg *c, const ce_stft_in *in)
{
    ce_cl_result r;
    int b;

    r.region = CE_FT_IDLE;
    for (b = 0; b < CE_STFT_BANKS; b++) {
        r.banks[b] = 1.0f;
    }
    s->correction_state = ce_stft_correction_state(c, in);
    if (s->correction_state != CE_STFT_ENABLED) {
        /* learning is prohibited too */
        for (b = 0; b < CE_STFT_BANKS; b++) {
            s->learning_state[b] = s->correction_state;
        }
        return r;
    }

    r.region = ce_stft_bin(s, c, in, in->rpm, in->load);
    s->correction_bin = r.region;

    for (b = 0; b < CE_STFT_BANKS; b++) {
        ce_stft_cell *cell = &s->cells[b][s->correction_bin];

        s->learning_state[b] = ce_stft_learning_state(c, in, b);
        if (s->learning_state[b] == CE_STFT_ENABLED) {
            /* getLambdaError: a failed sensor means no error */
            float err = in->lambda_valid[b] ? (in->lambda[b] - in->target_lambda) : 0.0f;
            s->input_error[b] = err;
            ce_stft_cell_update(cell, err, PERCENT_DIV * CE_F_stft_deadband(c), ((p_bool)CE_B(c, stftIgnoreErrorMagnitude)),
                                ce_stft_cell_min(c, s->correction_bin), ce_stft_cell_max(c, s->correction_bin),
                                ce_stft_cell_gain(c, s->correction_bin),
                                in->dt_s);
            s->learning_bin = s->correction_bin;
        }
        r.banks[b] = ce_stft_cell_adjustment(cell);
    }
    return r;
}

/* cylinderBankSelect[cylinder]: rusEFI shows the bank 1 or 2 (ini translate 1); the tune stores it 0 or 1, the library's bank */
static int bank_select(const ce_cfg *c, int cyl)
{
    const ce_t_U08 *p[CE_STFT_MAX_CYL];

    p[0] = &c->cylinderBankSelect1; p[1] = &c->cylinderBankSelect2; p[2] = &c->cylinderBankSelect3;
    p[3] = &c->cylinderBankSelect4; p[4] = &c->cylinderBankSelect5; p[5] = &c->cylinderBankSelect6;
    p[6] = &c->cylinderBankSelect7; p[7] = &c->cylinderBankSelect8; p[8] = &c->cylinderBankSelect9;
    p[9] = &c->cylinderBankSelect10; p[10] = &c->cylinderBankSelect11; p[11] = &c->cylinderBankSelect12;
    return (int)*p[cyl];
}

float ce_stft_cyl_trim(const ce_cfg *c, int cylinder, const ce_cl_result *stft,
                       const ce_cl_result *ltft)
{
    int bank;
    float t;
    if (cylinder < 0 || cylinder >= CE_STFT_MAX_CYL) {
        return 1.0f;
    }
    bank = bank_select(c, cylinder);
    if (bank < 0 || bank >= CE_STFT_BANKS) {
        return 1.0f;                /* rusEFI: CUSTOM_OBD_BAD_BANK_INDEX */
    }
    t = stft->banks[bank];
    if (ltft) {
        t *= ltft->banks[bank];
    }
    return t * 1.0f;
}

/* ================================================================== lambda monitor */



void ce_lmon_init(ce_lmon *m)
{
    m->cut = 0;
    m->currently_good = 0;
    m->time_since_good = 0.0f;
    ce_tmr_init(&m->since_good);
}

float ce_lmon_max_allowed(const ce_cfg *c, const ce_lmon_in *in)
{
    return in->target_lambda + ce_tab2_u08_u16_u16(c->lambdaMaxDeviationTable, CE_S_lambdaMaxDeviationTable, c->lambdaMaxDeviationRpmBins,
                                                   1.0f, CE_LMON_RPM_N, c->lambdaMaxDeviationLoadBins, 1.0f,
                                                   CE_LMON_LOAD_N, in->rpm, in->load);
}

p_bool ce_lmon_is_good(const ce_cfg *c, const ce_lmon_in *in)
{
    /* lambda is always good if disabled, below the minimum rpm / load / tps */
    if (!((p_bool)CE_B(c, lambdaProtectionEnable))) {
        return 1;
    }
    if (in->rpm < CE_F_lambdaProtectionMinRpm(c)) {
        return 1;
    }
    if (in->load < CE_F_lambdaProtectionMinLoad(c)) {
        return 1;
    }
    if (in->tps <= ((float)c->lambdaProtectionMinTps)) {
        return 1;
    }
    /* pause checking after DFCO, or some other cut (2 s) */
    if (in->secs_since_dfco < CE_F_noFuelTrimAfterDfcoTime(c)) {
        return 1;
    }
    if (in->secs_since_cut < 2.0f) {
        return 1;
    }
    /* TODO in rusEFI: multiple banks */
    if (in->lambda_valid) {
        if (in->lambda < ce_lmon_max_allowed(c, in)) {
            return 1;
        }
    } else {
        return 1;                   /* a broken sensor does not imply bad lambda */
    }
    return 0;
}

p_bool ce_lmon_restore_ok(const ce_cfg *c, const ce_lmon_in *in)
{
    if (!((p_bool)CE_B(c, lambdaProtectionEnable))) {
        return 1;
    }
    if (in->rpm > CE_F_lambdaProtectionRestoreRpm(c)) {
        return 0;
    }
    if (in->load > CE_F_lambdaProtectionRestoreLoad(c)) {
        return 0;
    }
    if (in->tps > ((float)c->lambdaProtectionRestoreTps)) {
        return 0;
    }
    return 1;
}

void ce_lmon_update_with(ce_lmon *m, p_u32 now_us, float timeout_s, p_bool good, p_bool restore_ok)
{
    ce_tmr_poll(&m->since_good, now_us);
    m->currently_good = good;
    if (good) {
        ce_tmr_reset(&m->since_good, now_us);
    }
    m->time_since_good = ce_tmr_elapsed_s(&m->since_good, now_us);

    if (!good && ce_tmr_has_s(&m->since_good, now_us, timeout_s)) {
        m->cut = 1;                 /* bad for long enough: cut */
    }
    if (m->cut && restore_ok) {
        /* back to normal: cancel the cut and force a reset */
        m->cut = 0;
        ce_tmr_reset(&m->since_good, now_us);
    }
}

void ce_lmon_update(ce_lmon *m, const ce_cfg *c, const ce_lmon_in *in)
{
    ce_lmon_update_with(m, in->now_us, CE_F_lambdaProtectionTimeout(c), ce_lmon_is_good(c, in), ce_lmon_restore_ok(c, in));
}

p_bool ce_lmon_is_cut(const ce_lmon *m)
{
    return m->cut;
}
