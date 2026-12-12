/* ce_fuelout.c - the libraries' states for the output channels, see ce_fuelout.h. */
#include <string.h>
#include "ce_fuelout.h"
#include "ce_cfg.h"

#define FL(cond, bit) ((cond) ? (bit) : 0u)

void ce_fuelout_publish_prot(ce_fuelout *o, const ce_limp *limp, const ce_launch *launch, const ce_trq *trq,
                             const ce_nos *nos, const ce_als *als, const ce_dfco *dfco, const ce_cfg *c, p_u32 now_us)
{
    if (limp != 0) {
        int why = 0;

        (void)ce_limp_allow_injection(limp, &why);
        o->fuel_cut_reason = why;
        why = 0;
        (void)ce_limp_allow_ignition(limp, &why);
        o->ign_cut_reason = why;
        o->limp_warn = limp->warn;
        o->rev_limit = limp->rev_limit;
        o->timing_retard = c != 0 ? ce_limp_timing_retard(limp, c) : 0.0f;
        o->fuel_correction = c != 0 ? ce_limp_fuel_correction(limp, c) : 0.0f;
        o->time_since_cut = ce_limp_time_since_cut(limp, now_us);
    }
    if (launch != 0) {
        o->launch_flags = FL(launch->is_pre_launch, CE_LCF_PRE_LAUNCH) | FL(launch->is_launch, CE_LCF_LAUNCH) |
                          FL(launch->is_launch_latched, CE_LCF_LATCHED) |
                          FL(launch->activate_switch_condition, CE_LCF_SWITCH) |
                          FL(launch->rpm_launch_condition, CE_LCF_RPM) |
                          FL(launch->rpm_pre_launch_condition, CE_LCF_PRE_RPM) |
                          FL(launch->speed_condition, CE_LCF_SPEED) | FL(launch->tps_condition, CE_LCF_TPS);
        o->launch_skip_ratio = launch->spark_skip_ratio;
        o->retard_threshold_rpm = launch->retard_threshold_rpm;
    }
    if (trq != 0) {
        o->trq_flags = FL(trq->trigger_pin_valid, CE_TQF_PIN_VALID) | FL(trq->trigger_pin_state, CE_TQF_PIN_STATE) |
                       FL(trq->below_temp, CE_TQF_BELOW_TEMP) | FL(trq->time_cond, CE_TQF_TIME) |
                       FL(trq->rpm_cond, CE_TQF_RPM) | FL(trq->app_cond, CE_TQF_APP) |
                       FL(trq->flat_shift, CE_TQF_FLAT_SHIFT);
    }
    if (nos != 0) {
        o->nos_flags = FL(nos->armed, CE_NOF_ARMED) | FL(nos->speed_cond, CE_NOF_SPEED) | FL(nos->tps_cond, CE_NOF_TPS) |
                       FL(nos->clt_cond, CE_NOF_CLT) | FL(nos->map_cond, CE_NOF_MAP) | FL(nos->afr_cond, CE_NOF_AFR) |
                       FL(nos->rpm_cond, CE_NOF_RPM) | FL(nos->is_nitrous, CE_NOF_NITROUS);
    }
    if (als != 0) {
        o->als_flags = FL(als->is_antilag, CE_ALF_ANTILAG) | FL(als->min_rpm_cond, CE_ALF_MIN_RPM) |
                       FL(als->max_rpm_cond, CE_ALF_MAX_RPM) | FL(als->min_clt_cond, CE_ALF_MIN_CLT) |
                       FL(als->max_clt_cond, CE_ALF_MAX_CLT) | FL(als->max_tps_cond, CE_ALF_MAX_TPS) |
                       FL(als->switch_cond, CE_ALF_SWITCH) | FL(als->timer_cond, CE_ALF_TIMER);
        o->als_fuel_correction = als->fuel_correction;
        o->als_timing_correction = als->timing_correction;
    }
    if (dfco != 0) {
        o->dfco_active = dfco->is_dfco ? 1 : 0;
        o->dfco_retard = c != 0 ? ce_dfco_timing_retard(dfco, c, now_us) : 0.0f;
    }
}

void ce_fuelout_publish_fuel2(ce_fuelout *o, const ce_stft *stft, const ce_lmon *lmon, const ce_roll *roll,
                              const ce_ltft *ltft, const ce_stage *stage, const ce_injev *ev, float stage2_ms,
                              float stage2_duty)
{
    int i, bin;

    if (stft != 0) {
        bin = stft->correction_bin;
        if (bin < 0 || bin >= CE_STFT_CELLS)
            bin = 0;
        o->stft_bin = stft->correction_bin;
        o->stft_learning_bin = stft->learning_bin;
        o->stft_correction_state = stft->correction_state;
        for (i = 0; i < 2; i++) {
            o->stft_learning_state[i] = stft->learning_state[i];
            o->stft_error[i] = stft->input_error[i];
            o->stft_correction[i] = ce_stft_cell_adjustment(&stft->cells[i][bin]);
        }
    }
    if (lmon != 0) {
        o->lambda_cut = lmon->cut ? 1 : 0;
        o->lambda_good = lmon->currently_good ? 1 : 0;
        o->lambda_time_since_good = lmon->time_since_good;
    }
    if (roll != 0) {
        o->roll_flags = FL(roll->armed, 1u) | FL(roll->active, 2u) | FL(roll->ramp_active, 4u);
        o->roll_skip_ratio = roll->spark_skip_ratio;
        o->roll_retard = roll->timing_retard_out;
        o->roll_captured_rpm = roll->captured_rpm;
        o->roll_target_rpm = roll->target_rpm;
    }
    if (ltft != 0) {
        o->ltft_flags = FL(ltft->learning, CE_LTF_LEARNING) | FL(ltft->correcting, CE_LTF_CORRECTING);
        for (i = 0; i < CE_LTFT_BANKS; i++)
            o->ltft_correction[i] = ltft->correction[i];
    }
    if (stage != 0)
        o->stage2_fraction = stage->fraction;
    o->stage2_duration_ms = stage2_ms;
    o->stage2_duty = stage2_duty;
    if (ev != 0)
        o->injection_offset = ev->cyl_angle;
}

void ce_fuelout_publish_accel(ce_fuelout *o, const ce_accel *a, const ce_pmap *p)
{
    if (a != 0) {
        o->ae_flags = FL(a->is_above_accel_threshold, 1u) | FL(a->is_below_decel_threshold, 2u) |
                      FL(a->is_time_to_reset_accumulator, 4u) | FL(a->is_fractional_enrichment, 8u) |
                      FL(a->below_epsilon, 16u) | FL(a->too_short, 32u);
        o->ae_from = a->tps_from;
        o->ae_to = a->tps_to;
        o->ae_delta_tps = a->delta_tps;
        o->ae_extra_fuel = a->extra_fuel;
        o->ae_value_from_table = a->value_from_table;
        o->ae_accumulated = a->accumulated_value;
        o->ae_max_per_cycle = a->max_extra_per_cycle;
        o->ae_flex_mult = a->flex_ae_multiplier;
        o->ae_cycle_cnt = a->cycle_cnt;
        o->ae_lua_fuel = a->lua_accel_fuel;
        o->ae_fractional_fuel = a->fractional_inj_fuel;
    }
    if (p != 0) {
        o->map_prediction_active = p->is_active ? 1 : 0;
        if (p->is_active)
            o->ae_flags |= 64u;
        if (p->event_over != 0u)
            o->ae_flags |= 128u;
        o->map_effective = p->effective_map;
        o->map_fallback = p->fallback_map;
        o->pred_timer_resets = p->timer_reset_cnt;
    }
}
