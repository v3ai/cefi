/* ce_launch.h - launch control, shift torque reduction (flat shift), nitrous control,
 * antilag (ALS) and the traction control table lookups, translated from rusEFI
 * (universal C).
 * Translated from rusEFI firmware/controllers/algo/launch_control.{h,cpp},
 * shift_torque_reduction_controller.{h,cpp}, nitrous_controller.{h,cpp},
 * antilag_system.{h,cpp}, the ALS part of fuel_math.cpp (getFuelALSCorrection) and
 * ignition/ignition_state.cpp (ALS and traction lookups) at 4185dc5 (rusefi/rusefi),
 * (C) rusEFI contributors, GPL v3. See ce_launch.c for the deviations.
 *
 * Libraries: settings in config structs (rusEFI's defaults in the *_cfg_defaults
 * functions, field names in the comments), live values in *_in structs; no engine
 * wiring. The tune fields they need are listed in the port report. */
#ifndef CE_LAUNCH_H
#define CE_LAUNCH_H

#include "ce_prot.h"

P_BEGIN_DECLS

#define CE_STOICH_RATIO 14.7f           /* rusEFI STOICH_RATIO */

/* ====================================================================== launch control */
/* launchActivationMode_e */
#define CE_LAUNCH_SWITCH   0    /* SWITCH_INPUT_LAUNCH ("Launch Button") */
#define CE_LAUNCH_CLUTCH   1    /* CLUTCH_INPUT_LAUNCH */
#define CE_LAUNCH_ALWAYS   2    /* ALWAYS_ACTIVE_LAUNCH ("Speed Based") */
#define CE_LAUNCH_BRAKE    3    /* STOP_INPUT_LAUNCH */
#define CE_LAUNCH_LUA      4    /* LUA_LAUNCH */
/* torqueReductionActivationMode_e */
#define CE_TRQ_BUTTON      0    /* TORQUE_REDUCTION_BUTTON */
#define CE_TRQ_LAUNCH      1    /* LAUNCH_BUTTON */
#define CE_TRQ_CLUTCH_DOWN 2    /* TORQUE_REDUCTION_CLUTCH_DOWN_SWITCH */
#define CE_TRQ_CLUTCH_UP   3    /* TORQUE_REDUCTION_CLUTCH_UP_SWITCH */
/* LaunchCondition */
#define CE_LC_PRE_LAUNCH   0
#define CE_LC_LAUNCH       1
#define CE_LC_NOT_MET      2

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
    /* torque reduction settings the launch controller looks at */
    p_bool tr_enabled;              /* torqueReductionEnabled */
    int    tr_mode;                 /* torqueReductionActivationMode */
    float  tr_arming_rpm;           /* torqueReductionArmingRpm */
} ce_launch_cfg;

typedef struct ce_launch_in {
    float  rpm;
    p_bool switch_pin;              /* launchActivatePin state (pin mode applied) */
    p_bool clutch_down;             /* getClutchDownState() */
    p_bool brake;                   /* getBrakePedalState() */
    p_bool lua;                     /* luaLaunchState */
    p_bool speed_valid; float speed;/* VehicleSpeed */
    p_bool tps_valid;   float tps;  /* DriverThrottleIntent */
} ce_launch_in;

typedef struct ce_launch {
    p_bool is_pre_launch, is_launch;            /* isPreLaunchCondition / isLaunchCondition */
    p_bool is_launch_latched;
    p_bool activate_switch_condition;
    p_bool rpm_launch_condition, rpm_pre_launch_condition;
    p_bool speed_condition, tps_condition;
    float  retard_threshold_rpm;
    float  spark_skip_ratio;
} ce_launch;

void  ce_launch_cfg_defaults(ce_launch_cfg *c);
void  ce_launch_init(ce_launch *l);
p_bool ce_launch_inside_switch(const ce_launch_cfg *c, const ce_launch_in *in);
p_bool ce_launch_inside_speed(const ce_launch_cfg *c, const ce_launch_in *in);
p_bool ce_launch_inside_tps(const ce_launch_cfg *c, const ce_launch_in *in);
int   ce_launch_rpm_condition(const ce_launch_cfg *c, float rpm);
int   ce_launch_condition(ce_launch *l, const ce_launch_cfg *c, const ce_launch_in *in,
                          float rpm);
/* LaunchControlBase::update */
void  ce_launch_update(ce_launch *l, const ce_launch_cfg *c, const ce_launch_in *in);
float ce_launch_fuel_coefficient(const ce_launch *l, const ce_launch_cfg *c);
p_bool ce_launch_spark_retard(const ce_launch *l, const ce_launch_cfg *c, float rpm);
p_bool ce_launch_fuel_retard(const ce_launch *l, const ce_launch_cfg *c, float rpm);
/* The launch part of IgnitionState::getAdvance: absolute launch timing (smooth ramp
   from the table advance during the pre-launch window). Returns 1 and the advance in
   *out when launch overrides the timing, 0 when the caller keeps its own. */
p_bool ce_launch_timing(const ce_launch *l, const ce_launch_cfg *c, float rpm, float advance,
                        float *out);
p_bool ce_launch_or_pre(const ce_launch *l, const ce_launch_cfg *c);
p_bool ce_launch_owns_shared_trigger(const ce_launch *l, const ce_launch_cfg *c);

/* ================================================================ shift torque reduction */
#define CE_TRQ_X 6              /* TORQUE_TABLE_X_SIZE */
#define CE_TRQ_Y 2              /* TORQUE_TABLE_Y_SIZE (gears) */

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

typedef struct ce_trq_in {
    p_u32  now_us;
    float  rpm;
    float  clt;                     /* Sensor::getOrZero(Clt) */
    p_bool app_valid; float app;    /* DriverThrottleIntent */
    /* the four trigger sources; rusEFI reads the pin (pin mode applied) when it is
       configured, else uses the Lua state (launch button: false) */
    p_bool pin_valid[4];            /* indexed by the CE_TRQ_* mode */
    p_bool pin_state[4];
    p_bool lua_state[4];            /* torqueReductionState, -, clutchDownState, clutchUpState */
    p_bool launch_owns_trigger;     /* launchController.ownsSharedTrigger() */
} ce_trq_in;

typedef struct ce_trq {
    p_bool trigger_pin_valid;       /* isTorqueReductionTriggerPinValid */
    p_bool trigger_pin_state;       /* torqueReductionTriggerPinState */
    p_bool below_temp;              /* isBelowTemperatureThreshold */
    p_bool time_cond, rpm_cond, app_cond;
    p_bool flat_shift;              /* isFlatShiftConditionSatisfied */
    ce_tmr pin_timer;
} ce_trq;

void  ce_trq_cfg_defaults(ce_trq_cfg *c);
void  ce_trq_init(ce_trq *t);
/* ShiftTorqueReductionController::update. x_valid/x: the readGppwmChannel() of
   torqueReductionTimeXaxis for the time condition. */
void  ce_trq_update(ce_trq *t, const ce_trq_cfg *c, const ce_trq_in *in,
                    p_bool time_x_valid, float time_x, int gear);
/* getSparkSkipRatio (ratio 0..1) and getTorqueReductionIgnitionRetard (deg);
   x_valid/x = readGppwmChannel of the respective X axis */
float ce_trq_spark_skip_ratio(const ce_trq *t, const ce_trq_cfg *c, p_bool x_valid, float x,
                              int gear);
float ce_trq_ignition_retard(const ce_trq_cfg *c, p_bool x_valid, float x, int gear);
/* The torque reduction part of IgnitionState::getAdvance: while the flat shift
   condition holds the advance is the table's absolute retard. Returns 1 and the angle in
   *out when it overrides the timing, 0 when the caller keeps its own. */
p_bool ce_trq_timing(const ce_trq *t, const ce_trq_cfg *c, p_bool x_valid, float x, int gear,
                     float *out);

/* ==================================================================== nitrous control */
#define CE_NOS_SWITCH  0        /* DIGITAL_SWITCH_INPUT */
#define CE_NOS_LUA     1        /* LUA_GAUGE */
#define CE_NOS_LOWER   0        /* LUA_GAUGE_LOWER_BOUND */
#define CE_NOS_UPPER   1        /* LUA_GAUGE_UPPER_BOUND */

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

typedef struct ce_nos_in {
    p_bool arming_pin;              /* nitrousControlTriggerPin state (pin mode applied) */
    p_bool gauge_valid; float gauge;/* the selected Lua gauge */
    p_bool speed_valid; float speed;
    p_bool tps_valid;   float tps;
    p_bool clt_valid;   float clt;
    p_bool map_valid;   float map;
    p_bool lambda_valid; float lambda;
    p_bool rpm_valid;   float rpm;
    p_bool allow_injection;         /* limpManager.allowInjection() */
} ce_nos_in;

typedef struct ce_nos {
    p_bool armed, speed_cond, tps_cond, clt_cond, map_cond, afr_cond, rpm_cond;
    p_bool is_nitrous;              /* isNitrousCondition (the relay) */
    ce_hyst rpm_hyst;
} ce_nos;

void  ce_nos_cfg_defaults(ce_nos_cfg *c);
void  ce_nos_init(ce_nos *n);
/* onFastCallback: nitrous goes off as soon as injection is cut */
void  ce_nos_fast(ce_nos *n, const ce_nos_cfg *c, const ce_nos_in *in);
/* onSlowCallback: arming and the conditions */
void  ce_nos_slow(ce_nos *n, const ce_nos_cfg *c, const ce_nos_in *in);
float ce_nos_fuel_coefficient(const ce_nos *n, const ce_nos_cfg *c);
/* The nitrous part of IgnitionState::getAdvance: degrees to subtract from the advance
   (nitrousIgnitionRetard while the nitrous condition holds, else 0). */
float ce_nos_ignition_retard(const ce_nos *n, const ce_nos_cfg *c);

/* ============================================================================ antilag */
#define CE_ALS_SWITCH  0        /* SWITCH_INPUT_ANTILAG */
#define CE_ALS_ALWAYS  1        /* ALWAYS_ON_ANTILAG */
#define CE_ALS_LUA     2        /* LUA_ANTILAG */
#define CE_ALS_N       4        /* ALS_SIZE / ALS_RPM_SIZE */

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

typedef struct ce_als_in {
    p_u32  now_us;
    float  rpm;
    float  clt;                     /* getOrZero(Clt) */
    p_bool intent_valid; float intent;      /* DriverThrottleIntent */
    p_bool switch_pin;              /* ALSActivatePin state */
    p_bool lua;                     /* luaAntilagState */
} ce_als_in;

typedef struct ce_als {
    p_bool is_antilag;              /* isAntilagCondition */
    p_bool min_rpm_cond, max_rpm_cond, min_clt_cond, max_clt_cond, max_tps_cond;
    p_bool switch_cond, timer_cond;
    p_bool invalid_mode;            /* rusEFI: criticalError() */
    p_bool was_requested;
    float  fuel_correction;         /* fuelALSCorrection, % */
    float  timing_correction;       /* timingALSCorrection, deg (added to the advance) */
    ce_tmr timer;                   /* ALStimer */
} ce_als;

void  ce_als_cfg_defaults(ce_als_cfg *c);
void  ce_als_init(ce_als *a);
p_bool ce_als_inside_timer(const ce_als *a, const ce_als_cfg *c, p_u32 now_us);
/* AntilagSystemBase::update plus getFuelALSCorrection and the timing correction of
   IgnitionState (the latter is only computed while antilag is active, as in rusEFI) */
void  ce_als_update(ce_als *a, const ce_als_cfg *c, const ce_als_in *in);
/* getFuelALSCorrection(rpm): fuel adder, % (0 when antilag is off) */
float ce_als_fuel_correction(const ce_als *a, const ce_als_cfg *c, float intent, float rpm);

/* ============================================================== traction control tables */
#define CE_TC_SLIP_N  6         /* TRACTION_CONTROL_ETB_DROP_SLIP_SIZE */
#define CE_TC_SPEED_N 6         /* TRACTION_CONTROL_ETB_DROP_SPEED_SIZE */

typedef struct ce_tc_cfg {
    float slip_bins[CE_TC_SLIP_N];      /* tractionControlSlipBins, ratio */
    float speed_bins[CE_TC_SPEED_N];    /* tractionControlSpeedBins, speed */
    float etb_drop[CE_TC_SPEED_N * CE_TC_SLIP_N];       /* tractionControlEtbDrop, % */
    float timing_drop[CE_TC_SPEED_N * CE_TC_SLIP_N];    /* tractionControlTimingDrop, deg */
    float ign_skip[CE_TC_SPEED_N * CE_TC_SLIP_N];       /* tractionControlIgnitionSkip, % */
} ce_tc_cfg;

void  ce_tc_cfg_defaults(ce_tc_cfg *c);
/* the three tables, rows by vehicle speed, columns by wheel slip (rusEFI Map3D getValue(
   wheelSlip, vehicleSpeed)) */
float ce_tc_etb_drop(const ce_tc_cfg *c, float slip, float speed);
float ce_tc_timing_drop(const ce_tc_cfg *c, float slip, float speed);
float ce_tc_ign_skip(const ce_tc_cfg *c, float slip, float speed);

P_END_DECLS
#endif
