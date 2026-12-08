/* ce_idlex.h - rusEFI's idle controller as a library (universal C).
 * Translated from rusEFI at 4185dc5 (files named below), (C) rusEFI contributors, GPL v3.
 * Translated from rusEFI firmware/controllers/actuators/idle_thread.cpp, idle_thread.h and
 * idle_state.txt at 4185dc5: target rpm vs CLT with A/C bump and the return ramp, the
 * phases (cranking, crank-to-idle taper, idling, coasting, running) with entry/exit
 * hysteresis and the clutch-down rule, open loop (cranking position, CLT x rpm table,
 * A/C, fans, Lua, park/neutral, iacByTpsTaper hold+decay dashpot, airByRpmTaper, coasting
 * table), the closed-loop rpm PID (industrial or CIC) with dead zone, low-rpm boost,
 * damped restart, PID multiplier table and TPS taper, and the idle timing PID with soft
 * entry. Not translated: modeled-flow idle, LTIT, and the stepper/DC hardware drivers.
 * Settings come from a ce_ix_cfg (ce_ix_defaults() = rusEFI's setDefaultEngineConfiguration idle
 * values, setDefaultIdleParameters, setDefaultIdleSpeedTarget, setDefaultCranking's IAC curves and
 * setDefaultIdleOpenLoopParameters; idle_mode stays AUTO, see the .c), the engine's state from ce_ix_env,
 * the measurements as arguments; cefi's own idle (ce_aux.c) is unchanged. */
#ifndef CE_IDLEX_H
#define CE_IDLEX_H

#include "ce_ctlf.h"

P_BEGIN_DECLS

#define CE_IX_CLT      16            /* CLT_CURVE_SIZE */
#define CE_IX_CRANK    8             /* CLT_CRANKING_CURVE_SIZE */
#define CE_IX_TAPER    6             /* CLT_CRANKING_TAPER_CURVE_SIZE */
#define CE_IX_CORR_CLT 8             /* CLT_IDLE_TABLE_CLT_SIZE */
#define CE_IX_CORR_RPM 2             /* CLT_IDLE_TABLE_RPM_SIZE */
#define CE_IX_MULT     8             /* IAC_PID_MULT_SIZE */

/* idle_mode_e */
#define CE_IX_MODE_AUTO 0            /* IM_AUTO: open + closed loop */
#define CE_IX_MODE_MANUAL 1          /* IM_MANUAL: open loop */

/* IIdleController::Phase (rusEFI order) */
#define CE_IX_CRANKING   0
#define CE_IX_IDLING     1
#define CE_IX_COASTING   2
#define CE_IX_TAPER_PH   3           /* CrankToIdleTaper */
#define CE_IX_RUNNING    4

/* idle_state_e */
#define CE_IX_ST_INIT 0
#define CE_IX_ST_TPS_THRESHOLD 1
#define CE_IX_ST_RPM_DEAD_ZONE 2
#define CE_IX_ST_PID_VALUE 3

typedef struct ce_ix_cfg {
    int idle_mode;                               /* idleMode */
    float clt_idle_rpm_bins[CE_IX_CLT], clt_idle_rpm[CE_IX_CLT];     /* cltIdleRpmBins / cltIdleRpm */
    float ac_idle_rpm_target;                    /* acIdleRpmTarget */
    float rpm_upper_limit;                       /* idlePidRpmUpperLimit */
    int return_target_ramp;                      /* idleReturnTargetRamp */
    float return_target_ramp_duration;           /* idleReturnTargetRampDuration, s */
    float crank_bins[CE_IX_CRANK], crank_corr[CE_IX_CRANK];          /* cltCrankingCorrBins / Corr */
    float taper_bins[CE_IX_TAPER], taper_duration[CE_IX_TAPER];      /* afterCrankingIACtaperDuration(Bins), cycles */
    float corr_rpm_bins[CE_IX_CORR_RPM];         /* rpmIdleCorrBins */
    float corr_clt_bins[CE_IX_CORR_CLT];         /* cltIdleCorrBins */
    float corr_table[CE_IX_CORR_RPM * CE_IX_CORR_CLT];   /* cltIdleCorrTable [rpm][clt], % */
    float ac_extra_offset;                       /* acIdleExtraOffset */
    float fan1_extra, fan2_extra;                /* fan1ExtraIdle / fan2ExtraIdle */
    float park_neutral_offset;                   /* idleParkNeutralOffset */
    float als_idle_add;                          /* ALSIdleAdd (antilag) */
    float iac_by_tps_taper;                      /* iacByTpsTaper */
    float tps_threshold;                         /* idlePidDeactivationTpsThreshold */
    float hold_time, decay_time;                 /* iacByTpsHoldTime / iacByTpsDecayTime, s */
    float air_by_rpm_taper;                      /* airByRpmTaper */
    int use_table_for_coasting;                  /* useIacTableForCoasting */
    float coast_bins[CE_IX_CLT], coast_vals[CE_IX_CLT];   /* iacCoastingRpmBins / iacCoasting */
    float max_vss;                               /* maxIdleVss */
    int taper_tables;                            /* useSeparateIdleTablesForCrankingTaper */
    int advance_while_coasting;                  /* useIdleAdvanceWhileCoasting */
    float dead_zone;                             /* idlePidRpmDeadZone */
    float extra_for_low_rpm;                     /* pidExtraForLowRpm, percent */
    int use_cic;                                 /* useCicPidForIdle */
    float antiwindup_freq, deriv_filter_loss;    /* idle_antiwindupFreq / idle_derivativeFilterLoss */
    ce_fpid_cfg rpm_pid;                         /* idleRpmPid */
    float iterm_min, iterm_max;                  /* idlerpmpid_iTermMin / Max */
    int use_mult_table;                          /* useIacPidMultTable */
    float mult_table[CE_IX_MULT * CE_IX_MULT];   /* iacPidMultTable [load][rpm] */
    float mult_load_bins[CE_IX_MULT], mult_rpm_bins[CE_IX_MULT];
    int use_timing_pid;                          /* useIdleTimingPidControl */
    ce_fpid_cfg timing_pid;                      /* idleTimingPid */
    float timing_soft_entry;                     /* idleTimingSoftEntryTime, s */
    float fast_dt;                               /* FAST_CALLBACK_PERIOD_MS / 1000 */
} ce_ix_cfg;

/* the engine state the controller reads besides the sensors */
typedef struct ce_ix_env {
    p_u64 now_us;                    /* getTimeNowUs() */
    int running;                     /* rpmCalculator.isRunning() */
    float revs_since_start;          /* getRevolutionCounterSinceStart() */
    float secs_since_cranking;       /* fuelComputer.running.timeSinceCrankingInSecs */
    int ac_button;                   /* AcController acButtonState */
    float ac_secs_since_change;      /* AcController timeSinceStateChange, s */
    int fan1_on, fan2_on;            /* the fan relays: pin valid and on */
    int clutch_down;                 /* getClutchDownState() */
    int antilag;                     /* antilagController.isAntilagCondition */
} ce_ix_env;

typedef struct ce_ix_target { float closed_loop, entry_rpm, exit_rpm; } ce_ix_target;

typedef struct ce_ix {
    const ce_ix_cfg *cfg;
    ce_ix_env env;
    ce_fpid pid, timing_pid;
    int park_neutral;
    int last_phase;
    p_u64 restore_after_reset_us, last_time_running_us, time_in_idle_us;
    int time_in_idle_set;            /* m_timeInIdlePhase was reset at least once */
    float crank_taper_end_time, timing_soft_entry_end_time;
    float return_ramp_start_fraction, last_auto_position;
    int last_target_rpm;
    float lua_add;
    /* idle_state_s */
    int idle_state;
    float base_position, iac_by_tps_taper, iac_by_rpm_taper, closed_loop_out, current_position;
    int might_reset_pid, should_reset_pid, was_reset_pid;
    int is_cranking, is_iac_table_for_coasting, need_reset, in_dead_zone, bad_tps, looks_like_running;
    int looks_like_coasting, looks_like_crank_to_idle, is_idle_coasting, is_closed_loop, is_idling;
    int target_rpm_by_clt, target_rpm_ac;
    int idle_target, idle_entry, idle_exit;
} ce_ix;

void ce_ix_defaults(ce_ix_cfg *c);
/* init() */
void ce_ix_init(ce_ix *x, const ce_ix_cfg *cfg);
/* onConfigurationChange(): previous idleRpmPid (0 = none) */
void ce_ix_config_changed(ce_ix *x, const ce_fpid_cfg *previous_pid);
void ce_ix_engine_stop(ce_ix *x);
void ce_ix_reset_lua(ce_ix *x);                  /* luaAdd = 0, park/neutral off */

ce_ix_target ce_ix_get_target(ce_ix *x, float clt);
/* tps_ok/tps: Sensor::get(DriverThrottleIntent) */
int   ce_ix_phase(ce_ix *x, float rpm, ce_ix_target t, int tps_ok, float tps, float vss, float taper);
float ce_ix_taper_fraction(const ce_ix *x, float clt);
float ce_ix_cranking_open_loop(const ce_ix *x, float clt);
float ce_ix_running_open_loop(ce_ix *x, int phase, float rpm, float clt, int tps_ok, float tps);
float ce_ix_open_loop(ce_ix *x, int phase, float rpm, float clt, int tps_ok, float tps, float taper);
float ce_ix_closed_loop(ce_ix *x, int phase, float tps, float rpm, float target, float load);
/* getIdleTimingAdjustment(rpm, targetRpm, phase) and the cached form */
float ce_ix_timing_adjust(ce_ix *x, float rpm, float target_rpm, int phase);
float ce_ix_timing_adjust_cached(ce_ix *x, float rpm);
int   ce_ix_is_idling_or_taper(const ce_ix *x);
int   ce_ix_is_coasting_advance(const ce_ix *x);
/* getIdlePosition(rpm): the whole pipeline, % (0..100) */
float ce_ix_position(ce_ix *x, float rpm, float clt, int tps_ok, float tps, float vss, float load);

P_END_DECLS

#endif
