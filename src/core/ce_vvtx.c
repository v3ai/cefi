/* ce_vvtx.c - rusEFI's VVT controller (universal C).
 * Translated from rusEFI firmware/controllers/actuators/vvt.cpp, vvt.h,
 * vvt_advanced_engineConfiguration.txt, vvt_advanced_tables.txt and the VVT defaults of
 * controllers/algo/defaults/default_base_engine.cpp at 4185dc5, (C) rusEFI contributors,
 * GPL v3. Deviations from rusEFI: the ClosedLoopController template and expected<> are
 * plain functions (1 = value, 0 = unexpected); PWM and pin start/stop (startVvtControlPins)
 * are the caller's: the duty comes back in percent; the C++ Hysteresis class is one int;
 * the tables are the tune's arrays (ce_tab, in place) instead of Map3D providers; outputChannels
 * vvtStatus/vvtTargets are the ce_vx fields. The PID reads a view of auxPid1 / auxPid2 rebuilt from the tune on
 * every call that runs it. */
#include "ce_vvtx.h"
#include "ce_fmath.h"
#include "ce_fuel.h"
#include "ce_tab.h"

/* auxPid[cam in bank]: the two pid_s of the tune */
static void pid_view(ce_fpid_cfg *v, const ce_cfg *c, int cam)
{
    if (cam == 0)
        CE_FPID_VIEW(v, c, auxPid1);
    else
        CE_FPID_VIEW(v, c, auxPid2);
}

void ce_vx_snapshot(ce_vx_snap *s, const ce_cfg *c)
{
    pid_view(&s->pid[0], c, 0);
    pid_view(&s->pid[1], c, 1);
    s->advanced = CE_B(c, vvtAdvancedModeEnabled);
    s->itermin_intake = (float)c->vvtIntake_iTermMin;
    s->itermax_intake = (float)c->vvtIntake_iTermMax;
    s->itermin_exhaust = (float)c->vvtExhaust_iTermMin;
    s->itermax_exhaust = (float)c->vvtExhaust_iTermMax;
}

void ce_vx_init(ce_vx *v, const ce_cfg *c, int index)
{
    v->index = index;
    v->bank = index / 2;                          /* BANK_BY_INDEX */
    v->cam = index % 2;                           /* CAM_BY_INDEX */
    pid_view(&v->pid_cfg, c, v->cam);
    ce_fpid_init(&v->pid, &v->pid_cfg, CE_FPID_PARALLEL);
    v->hyst = 0;
    v->rpm_ok = v->clt_ok = v->running_long_enough = 0;
    v->target = v->output = v->distance = 0.0f;
    v->status_p_term = v->status_output = 0.0f;
    v->initialised = 1;
}

void ce_vx_config_changed(ce_vx *v, const ce_cfg *c, const ce_vx_snap *previous)
{
    int adv = CE_B(c, vvtAdvancedModeEnabled);
    int reset;

    pid_view(&v->pid_cfg, c, v->cam);
    reset = previous == 0 || !ce_fpid_same(&v->pid, &previous->pid[v->cam]) || adv ||
            previous->advanced != adv ||
            previous->itermin_intake < (float)c->vvtIntake_iTermMin || previous->itermin_intake > (float)c->vvtIntake_iTermMin ||
            previous->itermax_intake < (float)c->vvtIntake_iTermMax || previous->itermax_intake > (float)c->vvtIntake_iTermMax ||
            previous->itermin_exhaust < (float)c->vvtExhaust_iTermMin || previous->itermin_exhaust > (float)c->vvtExhaust_iTermMin ||
            previous->itermax_exhaust < (float)c->vvtExhaust_iTermMax || previous->itermax_exhaust > (float)c->vvtExhaust_iTermMax;
    if (reset) {
        ce_fpid_reset(&v->pid);
        v->hyst = 0;
        v->distance = 0.0f;
    }
}

static int invert(const ce_vx *v, const ce_cfg *c)                 /* shouldInvertVvt */
{
    return v->cam == 0 ? CE_B(c, invertVvtControlIntake) : CE_B(c, invertVvtControlExhaust);
}

void ce_vx_fast_gates(ce_vx *v, const ce_cfg *c, const ce_vx_in *in)
{
    v->rpm_ok = in->rpm > (float)c->vvtControlMinRpm;
    v->clt_ok = in->clt > (float)c->vvtControlMinClt;
    v->running_long_enough = in->secs_since_start > (float)c->vvtActivationDelayMs * 0.001f;
}

int ce_vx_observe(ce_vx *v, const ce_vx_in *in, float *out)
{
    (void)v;
    if (!in->plant_ok)
        return 0;
    *out = in->plant;
    return 1;
}

/* vvtTable1/2 [load][rpm] */
static float vvt_table(const ce_cfg *c, int t, float load, float rpm)
{
    if (t == 0)
        return ce_tab2_s08_u16_u16(c->vvtTable1, 1.0f, c->vvtTable1RpmBins, 1.0f, CE_VX_TBL, c->vvtTable1LoadBins, 1.0f,
                                   CE_VX_TBL, rpm, load);
    return ce_tab2_s08_u16_u16(c->vvtTable2, 1.0f, c->vvtTable2RpmBins, 1.0f, CE_VX_TBL, c->vvtTable2LoadBins, 1.0f,
                               CE_VX_TBL, rpm, load);
}

int ce_vx_setpoint(ce_vx *v, const ce_cfg *c, const ce_vx_in *in, float *out)
{
    float target;
    int allow = 1;

    if (!(v->running_long_enough && v->clt_ok && v->rpm_ok))
        return 0;
    target = vvt_table(c, v->cam, in->load, in->rpm);      /* the table of this cam type (table 1 / 2) */
    /* near the rest position control is off, with hysteresis */
    if (!CE_B(c, vvtAdvancedModeEnabled)) {
        int rising, falling;
        if (invert(v, c)) {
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

float ce_vx_closed_loop(ce_vx *v, const ce_cfg *c, const ce_vx_in *in, float target, float observation)
{
    int inv = invert(v, c);
    int k = v->cam;
    float lo = k == 0 ? (float)c->vvtIntake_iTermMin : (float)c->vvtExhaust_iTermMin;
    float hi = k == 0 ? (float)c->vvtIntake_iTermMax : (float)c->vvtExhaust_iTermMax;
    float ret;

    pid_view(&v->pid_cfg, c, k);
    ce_fpid_set_err_amp(&v->pid, inv ? -1.0f : 1.0f);
    v->pid.i_term_min = lo;
    v->pid.i_term_max = hi;
    if (CE_B(c, vvtAdvancedModeEnabled)) {
        float distance = (target - observation) * (inv ? -1.0f : 1.0f);
        float ff, pf, dt, trim, out;
        v->distance = distance;
        if (k == 0) {
            ff = ce_curve_f32_f32(c->vvtAdvOilPressureBinsIntake, 1.0f, c->vvtAdvDutyIntake, 1.0f, CE_VX_OILP,
                                  in->oil_pressure);
            pf = ce_curve_f32_f32(c->vvtAdvDistanceBinsIntake, 1.0f, c->vvtAdvPFactorIntake, 1.0f, CE_VX_DIST,
                                  distance);
        } else {
            ff = ce_curve_f32_f32(c->vvtAdvOilPressureBinsExhaust, 1.0f, c->vvtAdvDutyExhaust, 1.0f, CE_VX_OILP,
                                  in->oil_pressure);
            pf = ce_curve_f32_f32(c->vvtAdvDistanceBinsExhaust, 1.0f, c->vvtAdvPFactorExhaust, 1.0f, CE_VX_DIST,
                                  distance);
        }
        dt = ce_fpid_period_s(&v->pid_cfg);
        trim = ce_fpid_unclamped_pf(&v->pid, target, observation, dt, pf) - v->pid_cfg.offset;
        out = ce_fclamp(ff + trim, v->pid_cfg.min_v, v->pid_cfg.max_v);
        v->pid.output = out;
        v->status_output = out;
        v->status_p_term = pf * v->pid.prev_err;
        return out;
    }
    v->distance = 0.0f;
    ret = ce_fpid_out_period(&v->pid, target, observation);
    v->status_output = v->pid.output;
    v->status_p_term = v->pid_cfg.p * v->pid.prev_err;
    return ret;
}

float ce_vx_set_output(ce_vx *v, int valid, float out)
{
    v->output = valid ? out : 0.0f;
    if (!valid)
        ce_fpid_reset(&v->pid);                   /* avoid accumulating iTerm while not running */
    return v->output;
}

float ce_vx_fast(ce_vx *v, const ce_cfg *c, const ce_vx_in *in)
{
    float target, plant, cl;

    if (!v->initialised)
        return 0.0f;
    ce_vx_fast_gates(v, c, in);
    if (!ce_vx_setpoint(v, c, in, &target) || !ce_vx_observe(v, in, &plant))
        return ce_vx_set_output(v, 0, 0.0f);
    cl = ce_vx_closed_loop(v, c, in, target, plant);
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

void ce_vl_init(ce_vl *v)
{
    v->tps_cond = v->clt_cond = v->map_cond = v->afr_cond = v->rpm_cond = v->cond = 0;
    v->rpm_exceeded = 0;
    v->relay = 0;
}

void ce_vl_slow(ce_vl *v, const ce_cfg *c, const ce_vl_in *in)
{
    float min_tps = (float)c->vvlController_minimumTps, min_clt = (float)c->vvlController_minimumClt;
    float max_map = (float)c->vvlController_maximumMap, max_afr = CE_F_vvlController_maximumAfr(c);

    if (CE_B(c, vvlControlEnabled)) {
        v->tps_cond = is_zero(min_tps) ? 1 : (in->tps_ok && min_tps <= in->tps);
        v->clt_cond = is_zero(min_clt) ? 1 : (in->clt_ok && min_clt <= in->clt);
        v->map_cond = is_zero(max_map) ? 1 : (in->map_ok && in->map <= max_map);
        if (is_zero(max_afr))
            v->afr_cond = 1;
        else
            v->afr_cond = in->lambda_ok && in->lambda * 14.7f <= max_afr;
        if (in->rpm_ok) {
            float limit = (float)c->vvlController_deactivationRpm;
            if (limit <= in->rpm)
                v->rpm_exceeded = 1;
            else if (in->rpm < limit - (float)c->vvlController_deactivationRpmWindow)
                v->rpm_exceeded = 0;
            v->rpm_cond = v->rpm_exceeded ? 0 : ((float)c->vvlController_activationRpm <= in->rpm);
        } else {
            v->rpm_cond = 0;
        }
        v->cond = v->tps_cond && v->clt_cond && v->map_cond && v->afr_cond && v->rpm_cond;
    } else {
        v->cond = 0;
    }
    v->relay = v->cond;
}

float ce_vl_fuel_coefficient(const ce_vl *v, const ce_cfg *c)
{
    float r = 1.0f;
    if (CE_B(c, vvlControlEnabled) && v->cond)
        r += (float)c->vvlController_fuelAdderPercent / 100.0f;
    return r;
}

float ce_vl_timing_modifier(const ce_vl *v, const ce_cfg *c)
{
    if (CE_B(c, vvlControlEnabled) && v->cond)
        return -c->vvlController_ignitionRetard;  /* the minus: removes timing */
    return 0.0f;
}
