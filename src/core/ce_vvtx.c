/* ce_vvtx.c - rusEFI's VVT controller (universal C).
 * Translated from rusEFI firmware/controllers/actuators/vvt.cpp, vvt.h,
 * vvt_advanced_engineConfiguration.txt, vvt_advanced_tables.txt and the VVT defaults of
 * controllers/algo/defaults/default_base_engine.cpp at 4185dc5, (C) rusEFI contributors,
 * GPL v3. Deviations from rusEFI: the ClosedLoopController template and expected<> are
 * plain functions (1 = value, 0 = unexpected); PWM and pin start/stop (startVvtControlPins)
 * are the caller's: the duty comes back in percent; the C++ Hysteresis class is one int;
 * the tables are the config arrays instead of Map3D providers; outputChannels
 * vvtStatus/vvtTargets are the ce_vx fields. */
#include "ce_vvtx.h"
#include "ce_fmath.h"
#include "ce_fuel.h"
#include "ce_ctlf.h"

void ce_vx_defaults(ce_vx_cfg *c)
{
    int i, k, j;
    c->min_rpm = 600.0f;                          /* vvtControlMinRpm = 600 */
    c->min_clt = 0.0f;
    c->activation_delay_ms = 6000.0f;             /* vvtActivationDelayMs = 6000 */
    c->invert_intake = c->invert_exhaust = 0;
    c->advanced = 0;
    /* applyDefaultsOrFixAfterBurn: both limits zero restore -1000 / 1000 */
    c->itermin_intake = c->itermin_exhaust = -1000.0f;
    c->itermax_intake = c->itermax_exhaust = 1000.0f;
    for (k = 0; k < 2; k++) {
        /* auxPid[0]: "totally random values" in rusEFI; auxPid[1]: only the limits */
        c->pid[k].p = k == 0 ? 2.0f : 0.0f;
        c->pid[k].i = k == 0 ? 0.005f : 0.0f;
        c->pid[k].d = 0.0f;
        c->pid[k].offset = k == 0 ? 33.0f : 0.0f;
        c->pid[k].period_ms = 0.0f;
        c->pid[k].min_v = 10.0f;
        c->pid[k].max_v = 90.0f;
        ce_set_linear(c->tbl_load[k], CE_VX_TBL, 20.0f, 120.0f, 10.0f);   /* vvtTableNLoadBins */
        ce_set_rpm_table_bin(c->tbl_rpm[k], CE_VX_TBL);                   /* vvtTableNRpmBins */
        for (i = 0; i < CE_VX_TBL; i++) {
            for (j = 0; j < CE_VX_TBL; j++)
                c->tbl[k][i * CE_VX_TBL + j] = 0.0f;
        }
        for (i = 0; i < CE_VX_DIST; i++) {       /* setLinearCurve(-40, 40, 1): -40, -30 .. 40 */
            c->adv_dist_bins[k][i] = -40.0f + (float)i * 10.0f;
            c->adv_pfactor[k][i] = 0.0f;
        }
        for (i = 0; i < CE_VX_OILP; i++) {       /* setLinearCurve(0, 1000, 1): 0, 200 .. 1000 */
            c->adv_oil_bins[k][i] = (float)i * 200.0f;
            c->adv_duty[k][i] = 0.0f;
        }
    }
}

void ce_vx_init(ce_vx *v, const ce_vx_cfg *cfg, int index)
{
    v->cfg = cfg;
    v->index = index;
    v->bank = index / 2;                          /* BANK_BY_INDEX */
    v->cam = index % 2;                           /* CAM_BY_INDEX */
    ce_fpid_init(&v->pid, &cfg->pid[v->cam], CE_FPID_PARALLEL);
    v->hyst = 0;
    v->rpm_ok = v->clt_ok = v->running_long_enough = 0;
    v->target = v->output = v->distance = 0.0f;
    v->status_p_term = v->status_output = 0.0f;
    v->initialised = 1;
}

void ce_vx_config_changed(ce_vx *v, const ce_vx_cfg *previous)
{
    const ce_vx_cfg *c = v->cfg;
    int reset = previous == 0 || !ce_fpid_same(&v->pid, &previous->pid[v->cam]) || c->advanced ||
                previous->advanced != c->advanced ||
                previous->itermin_intake < c->itermin_intake || previous->itermin_intake > c->itermin_intake ||
                previous->itermax_intake < c->itermax_intake || previous->itermax_intake > c->itermax_intake ||
                previous->itermin_exhaust < c->itermin_exhaust || previous->itermin_exhaust > c->itermin_exhaust ||
                previous->itermax_exhaust < c->itermax_exhaust || previous->itermax_exhaust > c->itermax_exhaust;
    if (reset) {
        ce_fpid_reset(&v->pid);
        v->hyst = 0;
        v->distance = 0.0f;
    }
}

static int invert(const ce_vx *v)                 /* shouldInvertVvt */
{
    return v->cam == 0 ? v->cfg->invert_intake : v->cfg->invert_exhaust;
}

void ce_vx_fast_gates(ce_vx *v, const ce_vx_in *in)
{
    v->rpm_ok = in->rpm > v->cfg->min_rpm;
    v->clt_ok = in->clt > v->cfg->min_clt;
    v->running_long_enough = in->secs_since_start > v->cfg->activation_delay_ms * 0.001f;
}

int ce_vx_observe(ce_vx *v, const ce_vx_in *in, float *out)
{
    (void)v;
    if (!in->plant_ok)
        return 0;
    *out = in->plant;
    return 1;
}

int ce_vx_setpoint(ce_vx *v, const ce_vx_in *in, float *out)
{
    const ce_vx_cfg *c = v->cfg;
    int t = v->cam;                               /* the table of this cam type (table 1 / 2) */
    float target;
    int allow = 1;

    if (!(v->running_long_enough && v->clt_ok && v->rpm_ok))
        return 0;
    target = ce_f3d(c->tbl[t], c->tbl_load[t], CE_VX_TBL, in->load, c->tbl_rpm[t], CE_VX_TBL, in->rpm);
    /* near the rest position control is off, with hysteresis */
    if (!c->advanced) {
        int rising, falling;
        if (invert(v)) {
            rising = target < -3.0f;
            falling = target > -1.0f;
        } else {
            rising = target > 3.0f;
            falling = target < 1.0f;
        }
        if (rising)
            v->hyst = 1;
        else if (falling)
            v->hyst = 0;
        allow = v->hyst;
    }
    if (!allow)
        return 0;
    v->target = target;
    *out = target;
    return 1;
}

float ce_vx_open_loop(float target)
{
    (void)target;                                 /* "could we do VVT open loop?" */
    return 0.0f;
}

float ce_vx_closed_loop(ce_vx *v, const ce_vx_in *in, float target, float observation)
{
    const ce_vx_cfg *c = v->cfg;
    int inv = invert(v);
    int k = v->cam;
    float lo = k == 0 ? c->itermin_intake : c->itermin_exhaust;
    float hi = k == 0 ? c->itermax_intake : c->itermax_exhaust;
    float ret;

    ce_fpid_set_err_amp(&v->pid, inv ? -1.0f : 1.0f);
    v->pid.i_term_min = lo;
    v->pid.i_term_max = hi;
    if (c->advanced) {
        float distance = (target - observation) * (inv ? -1.0f : 1.0f);
        float ff, pf, dt, trim, out;
        v->distance = distance;
        ff = ce_fx_interp(c->adv_oil_bins[k], c->adv_duty[k], CE_VX_OILP, in->oil_pressure);
        pf = ce_fx_interp(c->adv_dist_bins[k], c->adv_pfactor[k], CE_VX_DIST, distance);
        dt = ce_fpid_period_s(&c->pid[k]);
        trim = ce_fpid_unclamped_pf(&v->pid, target, observation, dt, pf) - c->pid[k].offset;
        out = ce_fclamp(ff + trim, c->pid[k].min_v, c->pid[k].max_v);
        v->pid.output = out;
        v->status_output = out;
        v->status_p_term = pf * v->pid.prev_err;
        return out;
    }
    v->distance = 0.0f;
    ret = ce_fpid_out_period(&v->pid, target, observation);
    v->status_output = v->pid.output;
    v->status_p_term = c->pid[k].p * v->pid.prev_err;
    return ret;
}

float ce_vx_set_output(ce_vx *v, int valid, float out)
{
    v->output = valid ? out : 0.0f;
    if (!valid)
        ce_fpid_reset(&v->pid);                   /* avoid accumulating iTerm while not running */
    return v->output;
}

float ce_vx_fast(ce_vx *v, const ce_vx_in *in)
{
    float target, plant, cl;

    if (!v->initialised)
        return 0.0f;
    ce_vx_fast_gates(v, in);
    if (!ce_vx_setpoint(v, in, &target) || !ce_vx_observe(v, in, &plant))
        return ce_vx_set_output(v, 0, 0.0f);
    cl = ce_vx_closed_loop(v, in, target, plant);
    return ce_vx_set_output(v, 1, ce_vx_open_loop(target) + cl);
}

/* ---- VVL controller ----
 * Translated from rusEFI firmware/controllers/modules/vvl_controller/vvl_controller.cpp,
 * vvl_controller.h and vvl_controller_state.txt at 4185dc5. STOICH_RATIO 14.7. The rpm
 * hysteresis is MaxLimitWithHysteresis<UnstrictChecker>: exceeded when limit <= rpm,
 * released when rpm < limit - window. */
static int is_zero(float x)
{
    return !(x < 0.0f || x > 0.0f);
}

void ce_vl_defaults(ce_vl_cfg *c)
{
    c->enabled = 0;
    c->fuel_adder_percent = 0.0f;
    c->ignition_retard = 0.0f;
    c->minimum_tps = c->minimum_clt = c->maximum_map = c->maximum_afr = 0.0f;
    c->activation_rpm = c->deactivation_rpm = c->deactivation_rpm_window = 0.0f;
}

void ce_vl_init(ce_vl *v, const ce_vl_cfg *cfg)
{
    v->cfg = cfg;
    v->tps_cond = v->clt_cond = v->map_cond = v->afr_cond = v->rpm_cond = v->cond = 0;
    v->rpm_exceeded = 0;
    v->relay = 0;
}

void ce_vl_slow(ce_vl *v, const ce_vl_in *in)
{
    const ce_vl_cfg *c = v->cfg;

    if (c->enabled) {
        v->tps_cond = is_zero(c->minimum_tps) ? 1 : (in->tps_ok && c->minimum_tps <= in->tps);
        v->clt_cond = is_zero(c->minimum_clt) ? 1 : (in->clt_ok && c->minimum_clt <= in->clt);
        v->map_cond = is_zero(c->maximum_map) ? 1 : (in->map_ok && in->map <= c->maximum_map);
        if (is_zero(c->maximum_afr))
            v->afr_cond = 1;
        else
            v->afr_cond = in->lambda_ok && in->lambda * 14.7f <= c->maximum_afr;
        if (in->rpm_ok) {
            float limit = c->deactivation_rpm;
            if (limit <= in->rpm)
                v->rpm_exceeded = 1;
            else if (in->rpm < limit - c->deactivation_rpm_window)
                v->rpm_exceeded = 0;
            v->rpm_cond = v->rpm_exceeded ? 0 : (c->activation_rpm <= in->rpm);
        } else {
            v->rpm_cond = 0;
        }
        v->cond = v->tps_cond && v->clt_cond && v->map_cond && v->afr_cond && v->rpm_cond;
    } else {
        v->cond = 0;
    }
    v->relay = v->cond;
}

float ce_vl_fuel_coefficient(const ce_vl *v)
{
    float r = 1.0f;
    if (v->cfg->enabled && v->cond)
        r += v->cfg->fuel_adder_percent / 100.0f;
    return r;
}

float ce_vl_timing_modifier(const ce_vl *v)
{
    if (v->cfg->enabled && v->cond)
        return -v->cfg->ignition_retard;          /* the minus: removes timing */
    return 0.0f;
}
