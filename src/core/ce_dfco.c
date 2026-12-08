/* ce_dfco.c - deceleration fuel cut-off (universal C).
 * Translated from rusEFI firmware/controllers/algo/fuel/dfco.{h,cpp} at 4185dc5
 * (rusefi/rusefi), (C) rusEFI contributors, GPL v3.
 * Deviations: no engine singleton (settings and inputs are structs, the engine state
 * machine's flags come in ce_dfco_in); time is p_u32 microseconds (ce_prot.h);
 * the invalid mode value 3 behaves as in rusEFI (no cut). */
#include "ce_dfco.h"
#include "ce_fuel.h"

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

void ce_dfco_init(ce_dfco *d)
{
    d->is_dfco = 0;
    ce_pr_hyst_reset(&d->map_hyst);
    ce_tmr_init(&d->since_cut);
    ce_tmr_init(&d->since_no_cut);
}

static p_bool common_guards(ce_dfco *d, const ce_dfco_cfg *c, const ce_dfco_in *in)
{
    if (!c->enabled) {
        return 0;
    }
    if (in->tuning_ve_now) {
        return 0;
    }
    if (in->lua_disable) {
        return 0;
    }
    if (!in->clt_valid || in->clt <= c->clt) {
        return 0;
    }
    /* the MAP sensor is optional, only inhibit if it is present but broken */
    if (in->has_map) {
        if (!in->map_valid ||
            ce_pr_hyst_f(&d->map_hyst, in->map, c->map + 1.0f, c->map - 1.0f, 0, 0)) {
            return 0;
        }
    }
    return 1;
}

static p_bool overrun_active(const ce_dfco *d, const ce_dfco_cfg *c, const ce_dfco_in *in)
{
    p_bool tps_activate, rpm_activate, rpm_deactivate, vss_activate, vss_deactivate;
    if (!in->tps_valid) {
        return 0;
    }
    if (c->requires_gear && in->gear <= 0.0f) {
        return 0;
    }
    tps_activate = in->tps < c->tps;
    rpm_activate = in->rpm > c->rpm_high;
    rpm_deactivate = in->rpm < c->rpm_low;
    /* greater than or equal so that it works if both are set to 0 */
    vss_activate = in->vss >= c->vss_high;
    vss_deactivate = in->vss < c->vss_low;

    if (tps_activate && rpm_activate && vss_activate) {
        return 1;
    }
    if (!tps_activate || rpm_deactivate || vss_deactivate) {
        return 0;
    }
    /* no conditions hit, no change to the state (hysteresis) */
    return d->is_dfco;
}

static p_bool get_state(ce_dfco *d, const ce_dfco_cfg *c, const ce_dfco_in *in)
{
    p_bool wants_overrun, wants_decel;
    if (!common_guards(d, c, in)) {
        return 0;
    }
    wants_overrun = c->mode == CE_DFCO_OVERRUN || c->mode == CE_DFCO_BOTH;
    wants_decel = c->mode == CE_DFCO_DECEL || c->mode == CE_DFCO_BOTH;
    if (wants_overrun && overrun_active(d, c, in)) {
        return 1;
    }
    /* [state_aware_dfco] decel uses the state machine classification, independent of
       the overrun gates. Only an absent VSS permits the rpm rate fallback; a configured
       but failed sensor must not silently change the detection strategy. */
    if (wants_decel && in->sm_enabled) {
        if (in->sm_decelerating) {
            return 1;
        }
        if (!in->has_vss) {
            return c->sm_decel_rate > 0.0f && in->sm_last_rpm_rate < -c->sm_decel_rate;
        }
    }
    return 0;
}

void ce_dfco_update(ce_dfco *d, const ce_dfco_cfg *c, const ce_dfco_in *in)
{
    p_bool new_state;
    /* saturate the timers (ce_prot.h): this update must run at least every 35 minutes */
    ce_tmr_poll(&d->since_cut, in->now_us);
    ce_tmr_poll(&d->since_no_cut, in->now_us);
    new_state = get_state(d, c, in);
    /* shift assistance needs fuel; a suppressed cut also restarts the entry delay */
    if (in->sm_enabled && (in->sm_upshifting || in->sm_downshifting)) {
        new_state = 0;
    }
    if (new_state) {
        ce_tmr_reset(&d->since_cut, in->now_us);
    } else {
        ce_tmr_reset(&d->since_no_cut, in->now_us);
    }
    d->is_dfco = new_state;
}

p_bool ce_dfco_cut_fuel(const ce_dfco *d, const ce_dfco_cfg *c, p_u32 now_us)
{
    /* 0 delay means cut immediately */
    p_bool has_been_delay = ce_pr_is0(c->delay) || ce_tmr_has_s(&d->since_no_cut, now_us, c->delay);
    return d->is_dfco && has_been_delay;
}

float ce_dfco_time_since_cut(const ce_dfco *d, p_u32 now_us)
{
    return ce_tmr_elapsed_s(&d->since_cut, now_us);
}

float ce_dfco_timing_retard(const ce_dfco *d, const ce_dfco_cfg *c, p_u32 now_us)
{
    float cut_timing = ce_pr_clampf(0.0f, c->retard_deg, 30.0f);
    if (d->is_dfco) {
        /* while cut, always retard */
        return cut_timing;
    } else {
        float since = ce_tmr_elapsed_s(&d->since_cut, now_us);
        float ramp = c->retard_ramp_in;
        if (since > ramp) {
            return 0.0f;        /* normal operation */
        }
        return ce_fx_interp_clamped(0.0f, cut_timing, ramp, 0.0f, since);
    }
}
