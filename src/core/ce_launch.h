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
#include "ce_cfg.h"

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

void  ce_launch_init(ce_launch *l);
p_bool ce_launch_inside_switch(const ce_cfg *c, const ce_launch_in *in);
p_bool ce_launch_inside_speed(const ce_cfg *c, const ce_launch_in *in);
p_bool ce_launch_inside_tps(const ce_cfg *c, const ce_launch_in *in);
int   ce_launch_rpm_condition(const ce_cfg *c, float rpm);
int   ce_launch_condition(ce_launch *l, const ce_cfg *c, const ce_launch_in *in,
                          float rpm);
/* LaunchControlBase::update */
void  ce_launch_update(ce_launch *l, const ce_cfg *c, const ce_launch_in *in);
float ce_launch_fuel_coefficient(const ce_launch *l, const ce_cfg *c);
p_bool ce_launch_spark_retard(const ce_launch *l, const ce_cfg *c, float rpm);
p_bool ce_launch_fuel_retard(const ce_launch *l, const ce_cfg *c, float rpm);
/* The launch part of IgnitionState::getAdvance: absolute launch timing (smooth ramp
   from the table advance during the pre-launch window). Returns 1 and the advance in
   *out when launch overrides the timing, 0 when the caller keeps its own. */
p_bool ce_launch_timing(const ce_launch *l, const ce_cfg *c, float rpm, float advance,
                        float *out);
p_bool ce_launch_or_pre(const ce_launch *l, const ce_cfg *c);
p_bool ce_launch_owns_shared_trigger(const ce_launch *l, const ce_cfg *c);

/* ================================================================ shift torque reduction */
#define CE_TRQ_X 6              /* TORQUE_TABLE_X_SIZE */
#define CE_TRQ_Y 2              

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

void  ce_trq_init(ce_trq *t);
/* ShiftTorqueReductionController::update. x_valid/x: the readGppwmChannel() of
   torqueReductionTimeXaxis for the time condition. */
void  ce_trq_update(ce_trq *t, const ce_cfg *c, const ce_trq_in *in,
                    p_bool time_x_valid, float time_x, int gear);
/* getSparkSkipRatio (ratio 0..1) and getTorqueReductionIgnitionRetard (deg);
   x_valid/x = readGppwmChannel of the respective X axis */
float ce_trq_spark_skip_ratio(const ce_trq *t, const ce_cfg *c, p_bool x_valid, float x,
                              int gear);
float ce_trq_ignition_retard(const ce_cfg *c, p_bool x_valid, float x, int gear);
/* The torque reduction part of IgnitionState::getAdvance: while the flat shift
   condition holds the advance is the table's absolute retard. Returns 1 and the angle in
   *out when it overrides the timing, 0 when the caller keeps its own. */
p_bool ce_trq_timing(const ce_trq *t, const ce_cfg *c, p_bool x_valid, float x, int gear,
                     float *out);

/* ==================================================================== nitrous control */
#define CE_NOS_SWITCH  0        /* DIGITAL_SWITCH_INPUT */
#define CE_NOS_LUA     1        /* LUA_GAUGE */
#define CE_NOS_LOWER   0        /* LUA_GAUGE_LOWER_BOUND */
#define CE_NOS_UPPER   1        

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

void  ce_nos_init(ce_nos *n);
/* onFastCallback: nitrous goes off as soon as injection is cut */
void  ce_nos_fast(ce_nos *n, const ce_cfg *c, const ce_nos_in *in);
/* onSlowCallback: arming and the conditions */
void  ce_nos_slow(ce_nos *n, const ce_cfg *c, const ce_nos_in *in);
float ce_nos_fuel_coefficient(const ce_nos *n, const ce_cfg *c);
/* The nitrous part of IgnitionState::getAdvance: degrees to subtract from the advance
   (nitrousIgnitionRetard while the nitrous condition holds, else 0). */
float ce_nos_ignition_retard(const ce_nos *n, const ce_cfg *c);

/* ============================================================================ antilag */
#define CE_ALS_SWITCH  0        /* SWITCH_INPUT_ANTILAG */
#define CE_ALS_ALWAYS  1        /* ALWAYS_ON_ANTILAG */
#define CE_ALS_LUA     2        /* LUA_ANTILAG */
#define CE_ALS_N       4        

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

void  ce_als_init(ce_als *a);
p_bool ce_als_inside_timer(const ce_als *a, const ce_cfg *c, p_u32 now_us);
/* AntilagSystemBase::update plus getFuelALSCorrection and the timing correction of
   IgnitionState (the latter is only computed while antilag is active, as in rusEFI) */
void  ce_als_update(ce_als *a, const ce_cfg *c, const ce_als_in *in);
/* getFuelALSCorrection(rpm): fuel adder, % (0 when antilag is off) */
float ce_als_fuel_correction(const ce_als *a, const ce_cfg *c, float intent, float rpm);

/* ============================================================== traction control tables */
#define CE_TC_SLIP_N  6         /* TRACTION_CONTROL_ETB_DROP_SLIP_SIZE */
#define CE_TC_SPEED_N 6         

/* the three tables, rows by vehicle speed, columns by wheel slip (rusEFI Map3D getValue(
   wheelSlip, vehicleSpeed)) */
float ce_tc_etb_drop(const ce_cfg *c, float slip, float speed);
float ce_tc_timing_drop(const ce_cfg *c, float slip, float speed);
float ce_tc_ign_skip(const ce_cfg *c, float slip, float speed);

P_END_DECLS
#endif
