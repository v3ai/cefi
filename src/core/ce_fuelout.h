/* ce_fuelout.h - what the protection, launch, fuel trim, fuel and transient libraries publish for the output channels
 * (universal C): rusEFI's limp_manager, launch_control_state_s, shift_torque_reduction_state_s, nitrous_control_state_s,
 * antilag_system_state_s, dfco, long_term_fuel_trim_state_s, short_term_fuel_trim_state_s, lambda_monitor_s,
 * rolling_launch_state_s, injection and tps_accel_state_s values, in real units. The platform (or the engine, once the
 * libraries are wired) fills one with ce_fuelout_publish* from the libraries' states and points ce_engine.fo at it; with
 * no pointer the channels read zero. The channels are in the prot, fuel2 and accel areas (ce_p2_prot.h, ce_p2_fuel2.h,
 * ce_p2_accel.h). */
#ifndef CE_FUELOUT_H
#define CE_FUELOUT_H

#include "ce_limp.h"
#include "ce_launch.h"
#include "ce_dfco.h"
#include "ce_ltft.h"
#include "ce_stft.h"
#include "ce_roll.h"
#include "ce_inj.h"
#include "ce_accel.h"

P_BEGIN_DECLS

/* launchFlags */
#define CE_LCF_PRE_LAUNCH    0x0001u
#define CE_LCF_LAUNCH        0x0002u
#define CE_LCF_LATCHED       0x0004u
#define CE_LCF_SWITCH        0x0008u
#define CE_LCF_RPM           0x0010u
#define CE_LCF_PRE_RPM       0x0020u
#define CE_LCF_SPEED         0x0040u
#define CE_LCF_TPS           0x0080u
/* trqFlags */
#define CE_TQF_PIN_VALID     0x01u
#define CE_TQF_PIN_STATE     0x02u
#define CE_TQF_BELOW_TEMP    0x04u
#define CE_TQF_TIME          0x08u
#define CE_TQF_RPM           0x10u
#define CE_TQF_APP           0x20u
#define CE_TQF_FLAT_SHIFT    0x40u
/* nosFlags */
#define CE_NOF_ARMED         0x01u
#define CE_NOF_SPEED         0x02u
#define CE_NOF_TPS           0x04u
#define CE_NOF_CLT           0x08u
#define CE_NOF_MAP           0x10u
#define CE_NOF_AFR           0x20u
#define CE_NOF_RPM           0x40u
#define CE_NOF_NITROUS       0x80u
/* alsFlags */
#define CE_ALF_ANTILAG       0x01u
#define CE_ALF_MIN_RPM       0x02u
#define CE_ALF_MAX_RPM       0x04u
#define CE_ALF_MIN_CLT       0x08u
#define CE_ALF_MAX_CLT       0x10u
#define CE_ALF_MAX_TPS       0x20u
#define CE_ALF_SWITCH        0x40u
#define CE_ALF_TIMER         0x80u
/* ltftFlags */
#define CE_LTF_LEARNING      0x01u
#define CE_LTF_CORRECTING    0x02u

typedef struct ce_fuelout {
    /* limp_manager */
    int   fuel_cut_reason, ign_cut_reason;       /* CE_CLR_* */
    unsigned limp_warn;                          /* CE_LIMPW_* */
    float rev_limit, timing_retard, fuel_correction, time_since_cut;
    /* launch, torque reduction, nitrous, antilag, DFCO */
    unsigned launch_flags, trq_flags, nos_flags, als_flags;
    float launch_skip_ratio, retard_threshold_rpm;
    float als_fuel_correction, als_timing_correction;
    int   dfco_active;
    float dfco_retard;                           /* degrees of DFCO timing retard now */
    /* long-term trim (long_term_fuel_trim_state_s) */
    unsigned ltft_flags;
    float ltft_correction[CE_LTFT_BANKS];        /* the bank's trim now, a ratio */
    /* short-term trim, lambda monitor, rolling launch, staging, injection angle (fuel2) */
    int   stft_bin, stft_learning_bin, stft_correction_state, stft_learning_state[2];
    float stft_error[2], stft_correction[2];
    int   lambda_cut, lambda_good;
    float lambda_time_since_good;
    unsigned roll_flags;
    float roll_skip_ratio, roll_retard, roll_captured_rpm, roll_target_rpm;
    float stage2_fraction, stage2_duration_ms, stage2_duty, injection_offset;
    /* tps accel and predictive MAP (transient) */
    float ae_extra_fuel, ae_delta_tps, ae_from, ae_to, ae_value_from_table;
    unsigned ae_flags;
    float ae_accumulated, ae_max_per_cycle, ae_flex_mult, ae_lua_fuel, ae_fractional_fuel;
    int   ae_cycle_cnt;
    float map_effective, map_fallback;
    int   map_prediction_active;
    unsigned pred_timer_resets;
} ce_fuelout;

/* the protection and launch libraries' states (any pointer may be NULL: its channels stay zero) */
void ce_fuelout_publish_prot(ce_fuelout *o, const ce_limp *limp, const ce_launch *launch, const ce_trq *trq,
                             const ce_nos *nos, const ce_als *als, const ce_dfco *dfco, const ce_cfg *c, p_u32 now_us);

/* the trim, lambda monitor, rolling launch, staging and injection angle states (fuel2) */
void ce_fuelout_publish_fuel2(ce_fuelout *o, const ce_stft *stft, const ce_lmon *lmon, const ce_roll *roll,
                              const ce_ltft *ltft, const ce_stage *stage, const ce_injev *ev, float stage2_ms,
                              float stage2_duty);

/* the TPS accel detector and the predictive MAP (transient) */
void ce_fuelout_publish_accel(ce_fuelout *o, const ce_accel *a, const ce_pmap *p);

P_END_DECLS

#endif
