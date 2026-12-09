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

float ce_stft_cell_max(const ce_stft_cell_cfg *c)
{
    float raw = 0.01f * c->max_add;
    /* no less than 0, no more than the maximum adjustment */
    return ce_pr_clampf(0.0f, raw, CE_STFT_MAX_ADJ);
}

float ce_stft_cell_min(const ce_stft_cell_cfg *c)
{
    float raw = -0.01f * c->max_remove;
    return ce_pr_clampf(-CE_STFT_MAX_ADJ, raw, 0.0f);
}

float ce_stft_cell_gain(const ce_stft_cell_cfg *c)
{
    /* clamp to reasonable limits: 100 ms to 100 s */
    float tc = ce_pr_clampf(0.1f, c->time_constant, 100.0f);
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

int ce_stft_bin(ce_stft *s, const ce_stft_cfg *c, const ce_stft_in *in, float rpm, float load)
{
    if (c->use_state_machine && c->state_based) {
        return ce_stft_region_for_sm(in->sm_state);
    }
    /* low RPM: idle (Deadband<25>) */
    if (ce_deadband_lt(&s->idle_db, 25.0f, rpm, c->max_idle_rpm)) {
        return CE_FT_IDLE;
    }
    /* low load: overrun (Deadband<2>) */
    if (ce_deadband_lt(&s->overrun_db, 2.0f, load, c->max_overrun_load)) {
        return CE_FT_OVERRUN;
    }
    /* high load: power (Deadband<2>) */
    if (ce_deadband_gt(&s->load_db, 2.0f, load, c->min_power_load)) {
        return CE_FT_POWER;
    }
    return CE_FT_CRUISE;
}

int ce_stft_correction_state(const ce_stft_cfg *c, const ce_stft_in *in)
{
    if (!c->enabled) {
        return CE_STFT_DIS_SETTINGS;
    }
    if (in->tuning_ve_now) {
        return CE_STFT_DIS_TUNING;
    }
    if (!in->running) {
        return CE_STFT_DIS_RPM;
    }
    /* startup delay: allow the O2 sensor to warm up */
    if (c->startup_delay > in->secs_since_cranking) {
        return CE_STFT_DIS_CRANKING_DELAY;
    }
    /* hot enough, and the CLT has not failed */
    if (!in->clt_valid || in->clt < c->min_clt) {
        return CE_STFT_DIS_CLT;
    }
    return CE_STFT_ENABLED;
}

int ce_stft_learning_state(const ce_stft_cfg *c, const ce_stft_in *in, int bank)
{
    /* rusEFI maps an unknown bank to SensorType::Invalid, which reads as 0: AFR out of range */
    float lambda = (bank >= 0 && bank < CE_STFT_BANKS && in->lambda_valid[bank])
                       ? in->lambda[bank] : 0.0f;
    float afr = lambda * CE_STOICH_RATIO;

    /* pause (but do not reset) when the AFR is off scale */
    if (ce_pr_is0(afr) || afr < c->min_afr || afr > c->max_afr) {
        return CE_STFT_DIS_AFR_RANGE;
    }
    /* two-step launch: spark skip, launch cut and enrichment make feedback meaningless */
    if (in->launch_active) {
        return CE_STFT_DIS_LAUNCH;
    }
    if (in->secs_since_dfco < c->no_trim_after_dfco_s) {
        return CE_STFT_DIS_DFCO;
    }
    if (in->secs_since_accel < c->no_trim_after_accel_s) {
        return CE_STFT_DIS_TPS_ACCEL;
    }
    /* some other cut was active recently (2 s, not configurable) */
    if (in->secs_since_cut < 2.0f) {
        return CE_STFT_DIS_FUEL_CUT;
    }
    return CE_STFT_ENABLED;
}

ce_cl_result ce_stft_correct(ce_stft *s, const ce_stft_cfg *c, const ce_stft_in *in)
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
        const ce_stft_cell_cfg *cc = &c->cell[s->correction_bin];

        s->learning_state[b] = ce_stft_learning_state(c, in, b);
        if (s->learning_state[b] == CE_STFT_ENABLED) {
            /* getLambdaError: a failed sensor means no error */
            float err = in->lambda_valid[b] ? (in->lambda[b] - in->target_lambda) : 0.0f;
            s->input_error[b] = err;
            ce_stft_cell_update(cell, err, PERCENT_DIV * c->deadband, c->ignore_error_magnitude,
                                ce_stft_cell_min(cc), ce_stft_cell_max(cc), ce_stft_cell_gain(cc),
                                in->dt_s);
            s->learning_bin = s->correction_bin;
        }
        r.banks[b] = ce_stft_cell_adjustment(cell);
    }
    return r;
}

float ce_stft_cyl_trim(const ce_stft_cfg *c, int cylinder, const ce_cl_result *stft,
                       const ce_cl_result *ltft)
{
    int bank;
    float t;
    if (cylinder < 0 || cylinder >= CE_STFT_MAX_CYL) {
        return 1.0f;
    }
    bank = (int)c->bank_select[cylinder];
    if (bank >= CE_STFT_BANKS) {
        return 1.0f;                /* rusEFI: CUSTOM_OBD_BAD_BANK_INDEX */
    }
    t = stft->banks[bank];
    if (ltft) {
        t *= ltft->banks[bank];
    }
    return t * 1.0f;
}

/* ================================================================== lambda monitor */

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

void ce_lmon_init(ce_lmon *m)
{
    m->cut = 0;
    m->currently_good = 0;
    m->time_since_good = 0.0f;
    ce_tmr_init(&m->since_good);
}

float ce_lmon_max_allowed(const ce_lmon_cfg *c, const ce_lmon_in *in)
{
    return in->target_lambda + ce_pr_interp3d(&c->dev_table[0][0], c->dev_load_bins, CE_LMON_LOAD_N,
                                              in->load, c->dev_rpm_bins, CE_LMON_RPM_N, in->rpm);
}

p_bool ce_lmon_is_good(const ce_lmon_cfg *c, const ce_lmon_in *in)
{
    /* lambda is always good if disabled, below the minimum rpm / load / tps */
    if (!c->enabled) {
        return 1;
    }
    if (in->rpm < c->min_rpm) {
        return 1;
    }
    if (in->load < c->min_load) {
        return 1;
    }
    if (in->tps <= c->min_tps) {
        return 1;
    }
    /* pause checking after DFCO, or some other cut (2 s) */
    if (in->secs_since_dfco < c->no_trim_after_dfco_s) {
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

p_bool ce_lmon_restore_ok(const ce_lmon_cfg *c, const ce_lmon_in *in)
{
    if (!c->enabled) {
        return 1;
    }
    if (in->rpm > c->restore_rpm) {
        return 0;
    }
    if (in->load > c->restore_load) {
        return 0;
    }
    if (in->tps > c->restore_tps) {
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

void ce_lmon_update(ce_lmon *m, const ce_lmon_cfg *c, const ce_lmon_in *in)
{
    ce_lmon_update_with(m, in->now_us, c->timeout_s, ce_lmon_is_good(c, in), ce_lmon_restore_ok(c, in));
}

p_bool ce_lmon_is_cut(const ce_lmon *m)
{
    return m->cut;
}
