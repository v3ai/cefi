/* ce_stft.h - short-term fuel trim with the operating regions (idle, overrun, power,
 * cruise), one cell per region and per bank, the cylinder to bank map, and the lambda
 * monitor (universal C).
 * Translated from rusEFI firmware/controllers/math/closed_loop_fuel.{h,cpp},
 * closed_loop_fuel_cell.{h,cpp}, short_term_fuel_trim_state.txt, util/math/deadband.h,
 * algo/engine2.cpp (the bank trim per cylinder), math/lambda_monitor.{h,cpp} and
 * algo/defaults/default_fuel.cpp (setDefaultStftSettings, setDefaultLambdaProtection) at
 * 4185dc5 (rusefi/rusefi), (C) rusEFI contributors, GPL v3. See ce_stft.c for the
 * deviations.
 *
 * A library: settings in ce_stft_cfg / ce_lmon_cfg (rusEFI's defaults in the *_defaults
 * functions), live values in ce_stft_in / ce_lmon_in. The result type is ce_cl_result of
 * ce_ltft.h, so the long-term trim learns from it. Not wired into ce_engine (cefi's own
 * single-bank trim keeps running). */
#ifndef CE_STFT_H
#define CE_STFT_H

#include "ce_ltft.h"

P_BEGIN_DECLS

#define CE_STFT_BANKS   2       /* FT_BANK_COUNT */
#define CE_STFT_CELLS   4       /* STFT_CELL_COUNT */
#define CE_STFT_MAX_CYL 12      /* MAX_CYLINDER_COUNT */
#define CE_STFT_MAX_ADJ 0.25f   /* MAX_ADJ: +-25 % */
#define CE_STOICH_RATIO 14.7f   /* STOICH_RATIO */

/* stft_state_e */
#define CE_STFT_ENABLED             0
#define CE_STFT_DIS_SETTINGS        1
#define CE_STFT_DIS_TUNING          2
#define CE_STFT_DIS_RPM             3
#define CE_STFT_DIS_CRANKING_DELAY  4
#define CE_STFT_DIS_CLT             5
#define CE_STFT_DIS_AFR_RANGE       6   /* stftDisabledAfrOurOfRange (learning only) */
#define CE_STFT_DIS_DFCO            7
#define CE_STFT_DIS_TPS_ACCEL       8
#define CE_STFT_DIS_FUEL_CUT        9
#define CE_STFT_DIS_LAUNCH          10

/* EngineStateMachineState */
#define CE_SM_OFF           0
#define CE_SM_CRANKING      1
#define CE_SM_AFTERSTART    2
#define CE_SM_IDLE          3
#define CE_SM_COASTING      4
#define CE_SM_TRANSIENT     5
#define CE_SM_WOT           6
#define CE_SM_CRUISING      7
#define CE_SM_OVERRUN       8
#define CE_SM_LAUNCH        9
#define CE_SM_UPSHIFTING    10
#define CE_SM_DOWNSHIFTING  11
#define CE_SM_ACCELERATING  14
#define CE_SM_DECELERATING  15

/* ---- the integrator of one cell (ClosedLoopFuelCellBase) */
typedef struct ce_stft_cell {
    float adjustment;           /* m_adjustment: 0 = none, 0.1 = add 10 % fuel */
} ce_stft_cell;

void  ce_stft_cell_reset(ce_stft_cell *c);
/* update(): error = getLambdaError(); min_adj / max_adj / gain as getMinAdjustment /
   getMaxAdjustment / getIntegratorGain; dt_s = integrator_dt (the fast callback period,
   5 ms in rusEFI). deadband is a lambda ratio (PERCENT_DIV * stft.deadband). */
void  ce_stft_cell_update(ce_stft_cell *c, float error, float deadband, p_bool ignore_magnitude,
                          float min_adj, float max_adj, float gain, float dt_s);
float ce_stft_cell_adjustment(const ce_stft_cell *c);       /* 1 + m_adjustment */

/* ---- settings */
typedef struct ce_stft_cell_cfg {
    float max_add;              /* maxAdd, % */
    float max_remove;           /* maxRemove, % */
    float time_constant;        /* timeConstant, s */
} ce_stft_cell_cfg;

typedef struct ce_stft_cfg {
    p_bool enabled;             /* fuelClosedLoopCorrectionEnabled */
    p_bool ignore_error_magnitude;  /* stftIgnoreErrorMagnitude */
    p_bool use_state_machine;   /* useEngineStateMachine */
    p_bool state_based;         /* stateBasedStft */
    float  no_trim_after_dfco_s;    /* noFuelTrimAfterDfcoTime, s */
    float  no_trim_after_accel_s;   /* noFuelTrimAfterAccelTime, s */
    float  max_idle_rpm;        /* stft.maxIdleRegionRpm */
    float  max_overrun_load;    /* stft.maxOverrunLoad */
    float  min_power_load;      /* stft.minPowerLoad */
    float  deadband;            /* stft.deadband, % */
    float  min_clt;             /* stft.minClt, degC */
    float  min_afr, max_afr;    /* stft.minAfr / maxAfr */
    float  startup_delay;       /* stft.startupDelay, s */
    ce_stft_cell_cfg cell[CE_STFT_CELLS];   /* stft.cellCfgs: idle, overrun, power, cruise */
    unsigned char bank_select[CE_STFT_MAX_CYL]; /* cylinderBankSelect, 0-based bank of each cylinder */
} ce_stft_cfg;

/* setDefaultStftSettings: off, proportional, 60 s delay, AFR 12..17, CLT >= 60,
   0.5 % deadband, regions 1000 rpm / 35 / 85, every cell +-5 % with a 30 s time constant;
   cylinderBankSelect all bank 0 */
void ce_stft_cfg_defaults(ce_stft_cfg *c);

/* Deadband<N> */
typedef struct ce_deadband {
    p_bool last;                /* m_lastState */
} ce_deadband;
p_bool ce_deadband_gt(ce_deadband *d, float band, float lhs, float rhs);
p_bool ce_deadband_lt(ce_deadband *d, float band, float lhs, float rhs);

/* ---- live inputs of one step */
typedef struct ce_stft_in {
    float  rpm, load;           /* getCorrection(rpm, fuelLoad) */
    p_bool tuning_ve_now;       /* checkIfTuningVeNow() */
    p_bool running;             /* rpmCalculator.isRunning() */
    float  secs_since_cranking; /* fuelComputer.running.timeSinceCrankingInSecs */
    p_bool clt_valid; float clt;
    p_bool lambda_valid[CE_STFT_BANKS];     /* Lambda1, Lambda2 sensors */
    float  lambda[CE_STFT_BANKS];
    float  target_lambda;       /* fuelComputer.targetLambda */
    p_bool launch_active;       /* launchController.isLaunchOrPreLaunchCondition() */
    float  secs_since_dfco;     /* DfcoController::getTimeSinceCut (large when never) */
    float  secs_since_accel;    /* TpsAccelEnrichment::getTimeSinceAcell */
    float  secs_since_cut;      /* LimpManager::getTimeSinceAnyCut */
    int    sm_state;            /* getCurrentState() (CE_SM_*) */
    float  dt_s;                /* integrator_dt, FAST_CALLBACK_PERIOD_MS * 0.001 */
} ce_stft_in;

/* ShortTermFuelTrim: also short_term_fuel_trim_state_s */
typedef struct ce_stft {
    ce_stft_cell cells[CE_STFT_BANKS][CE_STFT_CELLS];
    ce_deadband idle_db, overrun_db, load_db;
    int    correction_bin;      /* stftCorrectionBinIdx */
    int    learning_bin;        /* stftLearningBinIdx */
    int    correction_state;    /* stftCorrectionState */
    int    learning_state[CE_STFT_BANKS];       /* stftLearningState */
    float  input_error[CE_STFT_BANKS];          /* stftInputError */
} ce_stft;

void ce_stft_init(ce_stft *s);
/* regionForSmState */
int  ce_stft_region_for_sm(int sm_state);
/* computeStftBin: ft_region_e of the operating point (the state machine decides when
   enabled and state_based) */
int  ce_stft_bin(ce_stft *s, const ce_stft_cfg *c, const ce_stft_in *in, float rpm, float load);
/* getCorrectionState / getLearningState (bank = lambda sensor index) */
int  ce_stft_correction_state(const ce_stft_cfg *c, const ce_stft_in *in);
int  ce_stft_learning_state(const ce_stft_cfg *c, const ce_stft_in *in, int bank);
/* getCorrection: one fast-callback step. Banks keep their learned trim and report 1.0
   when correction is disabled. */
ce_cl_result ce_stft_correct(ce_stft *s, const ce_stft_cfg *c, const ce_stft_in *in);
/* the cell limits (ClosedLoopFuelCellImpl::getMaxAdjustment ...) */
float ce_stft_cell_max(const ce_stft_cell_cfg *c);
float ce_stft_cell_min(const ce_stft_cell_cfg *c);
float ce_stft_cell_gain(const ce_stft_cell_cfg *c);
/* the per-cylinder bank trim of periodicFastCallback: the cylinder's bank multiplier of
   the short-term result, times the long-term one when ltft is not null; 1.0 for a bank
   out of range (rusEFI asserts) */
float ce_stft_cyl_trim(const ce_stft_cfg *c, int cylinder, const ce_cl_result *stft,
                       const ce_cl_result *ltft);

/* ---- lambda monitor (lambda_monitor.cpp): a limp reason when lambda stays lean */
#define CE_LMON_LOAD_N 4        /* LAM_SIZE */
#define CE_LMON_RPM_N  4        /* LAM_RPM_SIZE */

typedef struct ce_lmon_cfg {
    p_bool enabled;             /* lambdaProtectionEnable */
    float  min_rpm;             /* lambdaProtectionMinRpm */
    float  min_load;            /* lambdaProtectionMinLoad */
    float  min_tps;             /* lambdaProtectionMinTps */
    float  timeout_s;           /* lambdaProtectionTimeout */
    float  restore_rpm, restore_load, restore_tps;  /* lambdaProtectionRestore* */
    float  no_trim_after_dfco_s;    /* noFuelTrimAfterDfcoTime */
    float  dev_table[CE_LMON_LOAD_N][CE_LMON_RPM_N];    /* lambdaMaxDeviationTable, lambda [load][rpm] */
    float  dev_load_bins[CE_LMON_LOAD_N];   /* lambdaMaxDeviationLoadBins */
    float  dev_rpm_bins[CE_LMON_RPM_N];     /* lambdaMaxDeviationRpmBins */
} ce_lmon_cfg;

/* setDefaultLambdaProtection: off, 2500 rpm / 60 load / 50 % tps, 0.5 s, restore below
   2000 rpm / 30 load / 20 % tps, DFCO pause 5 s; the deviation table all 0 (rusEFI sets
   none) over the default axes */
void ce_lmon_cfg_defaults(ce_lmon_cfg *c);

typedef struct ce_lmon_in {
    p_u32  now_us;
    float  rpm, load;
    float  tps;                 /* Sensor::getOrZero(Tps1) */
    p_bool lambda_valid; float lambda;      /* Lambda1 */
    float  target_lambda;       /* fuelComputer.targetLambda */
    float  secs_since_dfco;     /* DfcoController::getTimeSinceCut */
    float  secs_since_cut;      /* LimpManager::getTimeSinceAnyCut */
} ce_lmon_in;

typedef struct ce_lmon {
    p_bool cut;                 /* lambdaMonitorCut */
    p_bool currently_good;      /* lambdaCurrentlyGood */
    float  time_since_good;     /* lambdaTimeSinceGood, s */
    ce_tmr since_good;          /* m_timeSinceGoodLambda */
} ce_lmon;

void   ce_lmon_init(ce_lmon *m);
/* getMaxAllowedLambda: target + deviation table */
float  ce_lmon_max_allowed(const ce_lmon_cfg *c, const ce_lmon_in *in);
/* isCurrentlyGood / restoreConditionsMet */
p_bool ce_lmon_is_good(const ce_lmon_cfg *c, const ce_lmon_in *in);
p_bool ce_lmon_restore_ok(const ce_lmon_cfg *c, const ce_lmon_in *in);
/* update(): with the real checks */
void   ce_lmon_update(ce_lmon *m, const ce_lmon_cfg *c, const ce_lmon_in *in);
/* update() with the two decisions given (the unit test's mock; also for callers with
   their own plausibility rules) */
void   ce_lmon_update_with(ce_lmon *m, p_u32 now_us, float timeout_s, p_bool good, p_bool restore_ok);
p_bool ce_lmon_is_cut(const ce_lmon *m);

P_END_DECLS
#endif
