/* fx_f2_types.h - the old float settings structs of the f2 libraries (fixture of the ported tests), see fx_f2.h */
#ifndef FX_F2_TYPES_H
#define FX_F2_TYPES_H

#include "ce_inj.h"
#include "ce_stft.h"
#include "ce_roll.h"

/* staging: injectorStagingTable (%) over load x rpm, and the enable bit */
typedef struct ce_stage_cfg {
    p_bool enabled;             /* enableStagedInjection */
    float  table[CE_INJ_STAGE_N][CE_INJ_STAGE_N];   /* injectorStagingTable, % [load][rpm] */
    float  load_bins[CE_INJ_STAGE_N];               /* injectorStagingLoadBins */
    float  rpm_bins[CE_INJ_STAGE_N];                /* injectorStagingRpmBins */
} ce_stage_cfg;

/* injection phase: the table and the timing mode */
typedef struct ce_injph_cfg {
    int   timing_mode;          /* injectionTimingMode (CE_INJ_TIMING_*) */
    float phase[CE_INJ_PHASE_N][CE_INJ_PHASE_N];    /* injectionPhase, deg [load][rpm] */
    float load_bins[CE_INJ_PHASE_N];                /* injPhaseLoadBins */
    float rpm_bins[CE_INJ_PHASE_N];                 /* injPhaseRpmBins */
} ce_injph_cfg;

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

/* LAM_RPM_SIZE */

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

typedef struct ce_roll_cfg {
    p_bool enabled;             /* rollingLaunchEnabled */
    float  rpm_window;          /* rollingLaunchRpmWindow, rpm */
    float  min_arm_rpm;         /* rollingLaunchMinArmRpm, rpm */
    float  max_rpm;             /* rollingLaunchMaxRpm, rpm */
    float  min_vss;             /* rollingLaunchMinVss, km/h */
    float  timing_retard;       /* rollingLaunchTimingRetard, deg */
    float  fuel_adder_pct;      /* rollingLaunchFuelAdderPercent, % */
    float  ramp_out_s;          /* rollingLaunchRampOutTime, s */
    /* rollingLaunchActivatePin / ...PinMode: the caller reads the pin */
} ce_roll_cfg;

void ce_stage_cfg_defaults(ce_stage_cfg *c);
void ce_injph_cfg_defaults(ce_injph_cfg *c);
void ce_stft_cfg_defaults(ce_stft_cfg *c);
void ce_lmon_cfg_defaults(ce_lmon_cfg *c);
void ce_roll_cfg_defaults(ce_roll_cfg *c);
void fx_ce_stage_cfg_sync(ce_cfg *c, const ce_stage_cfg *x);
void fx_ce_injph_cfg_sync(ce_cfg *c, const ce_injph_cfg *x);
void fx_ce_stft_cfg_sync(ce_cfg *c, const ce_stft_cfg *x);
void fx_ce_lmon_cfg_sync(ce_cfg *c, const ce_lmon_cfg *x);
void fx_ce_roll_cfg_sync(ce_cfg *c, const ce_roll_cfg *x);

#endif
