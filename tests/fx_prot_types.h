/* fx_prot_types.h - the old float settings structs of the prot libraries (fixture of the ported tests), see fx_prot.h */
#ifndef FX_PROT_TYPES_H
#define FX_PROT_TYPES_H

#include "ce_limp.h"
#include "ce_launch.h"
#include "ce_dfco.h"
#include "ce_ltft.h"
#include "ce_prot.h"

struct ce_trq_cfg;
/* Settings; the member comments give rusEFI's field names. */
typedef struct ce_limp_cfg {
    p_bool is_injection_enabled;    /* isInjectionEnabled */
    p_bool is_ignition_enabled;     /* isIgnitionEnabled */
    p_bool use_clt_rpm_limit;       /* useCltBasedRpmLimit */
    float  rpm_hard_limit;          /* rpmHardLimit, rpm */
    float  rpm_hard_limit_hyst;     /* rpmHardLimitHyst, rpm */
    p_bool cut_fuel_on_hard_limit;  /* cutFuelOnHardLimit */
    p_bool cut_spark_on_hard_limit; /* cutSparkOnHardLimit */
    float  soft_limit_retard;       /* rpmSoftLimitTimingRetard, deg */
    float  soft_limit_fuel_added;   /* rpmSoftLimitFuelAdded, % */
    float  clt_limit_bins[CE_LIMP_CLT_N];   /* cltRevLimitRpmBins, degC */
    float  clt_limit_rpm[CE_LIMP_CLT_N];    /* cltRevLimitRpm, rpm */
    float  boost_cut_pressure;      /* boostCutPressure, kPa; 0 = off */
    float  boost_cut_hyst;          /* boostCutPressureHyst, kPa */
    float  min_oil_after_start;     /* minOilPressureAfterStart, kPa; 0 = off */
    p_bool enable_oil_protect;      /* enableOilPressureProtect */
    float  min_oil_timeout;         /* minimumOilPressureTimeout, s */
    float  max_oil_timeout;         /* maxOilPressureTimeout, s */
    float  min_oil_bins[CE_LIMP_OILMIN_N];  /* minimumOilPressureBins, rpm */
    float  min_oil_values[CE_LIMP_OILMIN_N];/* minimumOilPressureValues, kPa */
    float  max_oil_bins[CE_LIMP_OILMAX_N];  /* maximumOilPressureBins, rpm */
    float  max_oil_values[CE_LIMP_OILMAX_N];/* maximumOilPressureValues, kPa; 0 = off */
    float  inj_duty_instant;        /* maxInjectorDutyInstant, % */
    float  inj_duty_sustained;      /* maxInjectorDutySustained, % */
    float  inj_duty_sustained_timeout; /* maxInjectorDutySustainedTimeout, s */
    p_bool cylinder_cleanup;        /* isCylinderCleanupEnabled */
    p_bool kick_start_cranking;     /* kickStartCranking */
    float  gdi_t_hold_tot;          /* mc33_t_hold_tot, ms (GDI only) */
} ce_limp_cfg;

typedef struct ce_launch_cfg {
    p_bool enabled;                 /* launchControlEnabled */
    int    activation_mode;         /* launchActivationMode */
    float  speed_threshold;         /* launchSpeedThreshold, 0 = ignore speed */
    float  tps_threshold;           /* launchTpsThreshold, % */
    int    rpm;                     /* launchRpm */
    int    rpm_window;              /* launchRpmWindow */
    float  rpm_threshold;           /* launchRpmThreshold, 0 = legacy (no latch rule) */
    int    corrections_end_rpm;     /* launchCorrectionsEndRpm */
    float  initial_cut_pct;         /* initialIgnitionCutPercent */
    float  final_cut_pct;           /* finalIgnitionCutPercentBeforeLaunch */
    p_bool spark_cut_enable;        /* launchSparkCutEnable */
    p_bool fuel_cut_enable;         /* launchFuelCutEnable */
    float  fuel_adder_pct;          /* launchFuelAdderPercent */
    p_bool enable_retard;           /* enableLaunchRetard */
    float  timing_retard;           /* launchTimingRetard, absolute deg */
    p_bool smooth_retard;           /* launchSmoothRetard */
    /* the shift torque reduction settings the launch controller looks at (enabled, mode,
       arming rpm): points at the one real config, NULL = torque reduction off */
    const struct ce_trq_cfg *trq;
} ce_launch_cfg;

/* TORQUE_TABLE_Y_SIZE (gears) */

typedef struct ce_trq_cfg {
    p_bool enabled;                 /* torqueReductionEnabled */
    int    mode;                    /* torqueReductionActivationMode */
    float  activation_temp;         /* torqueReductionActivationTemperature, degC, 0 = off */
    float  arming_rpm;              /* torqueReductionArmingRpm */
    float  arming_app;              /* torqueReductionArmingApp, % */
    p_bool limit_time;              /* limitTorqueReductionTime */
    float  cut_gear_bins[CE_TRQ_Y];             /* torqueReductionCutGearBins */
    float  cut_x_bins[CE_TRQ_X];                /* torqueReductionCutXBins */
    float  cut_table[CE_TRQ_Y * CE_TRQ_X];      /* torqueReductionIgnitionCutTable, % */
    float  time_gear_bins[CE_TRQ_Y];            /* torqueReductionTimeGearBins */
    float  time_x_bins[CE_TRQ_X];               /* torqueReductionTimeXBins */
    float  time_table[CE_TRQ_Y * CE_TRQ_X];     /* torqueReductionTimeTable, ms */
    float  retard_gear_bins[CE_TRQ_Y];          /* torqueReductionIgnitionRetardGearBins */
    float  retard_x_bins[CE_TRQ_X];             /* torqueReductionIgnitionRetardXBins */
    float  retard_table[CE_TRQ_Y * CE_TRQ_X];   /* torqueReductionIgnitionRetardTable, deg */
} ce_trq_cfg;

/* LUA_GAUGE_UPPER_BOUND */

typedef struct ce_nos_cfg {
    p_bool enabled;                 /* nitrousControlEnabled */
    int    arming_method;           /* nitrousControlArmingMethod */
    int    lua_gauge_meaning;       /* nitrousLuaGaugeMeaning */
    float  lua_gauge_arming_value;  /* nitrousLuaGaugeArmingValue */
    float  min_speed;               /* nitrousMinimumVehicleSpeed, 0 = off */
    float  min_tps;                 /* nitrousMinimumTps, 0 = off */
    float  min_clt;                 /* nitrousMinimumClt, 0 = off */
    float  max_map;                 /* nitrousMaximumMap, 0 = off */
    float  max_afr;                 /* nitrousMaximumAfr, 0 = off */
    float  activation_rpm;          /* nitrousActivationRpm */
    float  deactivation_rpm;        /* nitrousDeactivationRpm */
    float  deactivation_rpm_window; /* nitrousDeactivationRpmWindow */
    float  fuel_adder_pct;          /* nitrousFuelAdderPercent */
    float  ignition_retard;         /* nitrousIgnitionRetard, deg */
} ce_nos_cfg;

/* ALS_SIZE / ALS_RPM_SIZE */

typedef struct ce_als_cfg {
    p_bool enabled;                 /* antiLagEnabled */
    int    activation_mode;         /* antiLagActivationMode */
    int    min_rpm, max_rpm;        /* ALSMinRPM, ALSMaxRPM */
    int    min_clt, max_clt;        /* ALSMinCLT, ALSMaxCLT, degC */
    int    max_tps;                 /* ALSMaxTPS, % */
    float  max_duration;            /* ALSMaxDuration, s; <= 0 = unlimited */
    float  fuel_load_bins[CE_ALS_N];    /* alsFuelAdjustmentLoadBins (TPS) */
    float  fuel_rpm_bins[CE_ALS_N];     /* alsFuelAdjustmentrpmBins */
    float  fuel_table[CE_ALS_N * CE_ALS_N];   /* ALSFuelAdjustment, % */
    float  ign_load_bins[CE_ALS_N];     /* alsIgnRetardLoadBins */
    float  ign_rpm_bins[CE_ALS_N];      /* alsIgnRetardrpmBins */
    float  ign_table[CE_ALS_N * CE_ALS_N];    /* ALSTimingRetardTable, deg */
} ce_als_cfg;

/* TRACTION_CONTROL_ETB_DROP_SPEED_SIZE */

typedef struct ce_tc_cfg {
    float slip_bins[CE_TC_SLIP_N];      /* tractionControlSlipBins, ratio */
    float speed_bins[CE_TC_SPEED_N];    /* tractionControlSpeedBins, speed */
    float etb_drop[CE_TC_SPEED_N * CE_TC_SLIP_N];       /* tractionControlEtbDrop, % */
    float timing_drop[CE_TC_SPEED_N * CE_TC_SLIP_N];    /* tractionControlTimingDrop, deg */
    float ign_skip[CE_TC_SPEED_N * CE_TC_SLIP_N];       /* tractionControlIgnitionSkip, % */
} ce_tc_cfg;

typedef struct ce_dfco_cfg {
    p_bool enabled;             /* coastingFuelCutEnabled */
    int    mode;                /* dfcoFuelCutMode */
    p_bool requires_gear;       /* coastingFuelCutRequiresGear */
    float  clt;                 /* coastingFuelCutClt, degC: no DFCO at or below */
    float  map;                 /* coastingFuelCutMap, kPa: no DFCO above (+-1 hysteresis) */
    float  tps;                 /* coastingFuelCutTps, %: DFCO below */
    float  rpm_high, rpm_low;   /* coastingFuelCutRpmHigh / Low */
    float  vss_high, vss_low;   /* coastingFuelCutVssHigh / Low */
    float  delay;               /* dfcoDelay, s; 0 = cut immediately */
    float  retard_deg;          /* dfcoRetardDeg, 0..30 */
    float  retard_ramp_in;      /* dfcoRetardRampInTime, s */
    float  sm_decel_rate;       /* smDecelRateThreshold, rpm/s; 0 = no rate fallback */
} ce_dfco_cfg;

typedef struct ce_ltft_cfg {
    p_bool enabled;             /* ltft.enabled: gather */
    p_bool correction_enabled;  /* ltft.correctionEnabled: apply */
    float  deadband;            /* ltft.deadband, % */
    float  max_add;             /* ltft.maxAdd, % */
    float  max_remove;          /* ltft.maxRemove, % */
    float  time_constant[CE_LTFT_REGIONS];  /* ltft.timeConstant, s */
} ce_ltft_cfg;

void ce_limp_cfg_defaults(ce_limp_cfg *c);
void ce_launch_cfg_defaults(ce_launch_cfg *c);
void ce_trq_cfg_defaults(ce_trq_cfg *c);
void ce_nos_cfg_defaults(ce_nos_cfg *c);
void ce_als_cfg_defaults(ce_als_cfg *c);
void ce_tc_cfg_defaults(ce_tc_cfg *c);
void ce_dfco_cfg_defaults(ce_dfco_cfg *c);
void ce_ltft_cfg_defaults(ce_ltft_cfg *c);
void fx_ce_limp_cfg_sync(ce_cfg *c, const ce_limp_cfg *x);
void fx_ce_launch_cfg_sync(ce_cfg *c, const ce_launch_cfg *x);
void fx_ce_trq_cfg_sync(ce_cfg *c, const ce_trq_cfg *x);
void fx_ce_nos_cfg_sync(ce_cfg *c, const ce_nos_cfg *x);
void fx_ce_als_cfg_sync(ce_cfg *c, const ce_als_cfg *x);
void fx_ce_tc_cfg_sync(ce_cfg *c, const ce_tc_cfg *x);
void fx_ce_dfco_cfg_sync(ce_cfg *c, const ce_dfco_cfg *x);
void fx_ce_ltft_cfg_sync(ce_cfg *c, const ce_ltft_cfg *x);

#endif
