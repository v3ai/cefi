/* ce_etb.h - electronic throttle body control (universal C library).
 * Translated from rusEFI firmware/controllers/actuators/electronic_throttle.cpp/.h,
 * electronic_throttle_impl.h, electronic_throttle.txt, dc_motors.cpp/.h and the ETB parts
 * of controllers/limp_manager.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * A library on the one tune: the controller reads rusEFI's own fields (ce_p2_etb.h: etbFunctions1/2, the PID etb_*, the
 * bias, pedal, trim and traction tables, ...; the sensor calibration is the sens area's) in place on every call, and
 * writes the tune only through ce_tune_set (the auto calibration). The sensors and the engine state come in through
 * ce_etb_env: ce_etb_env_read fills the sensor part from the registry (ce_sens.h), the one place the throttle and pedal
 * sensors are made (ce_sensp.c); this library has no sensor code of its own. The libraries' output channels are
 * written by ce_p2_etb_och from the ce_etbs the platform points the engine at (ce_engine.etb).
 *
 * Use:
 *   ce_etbs s;  ce_etbs_create(&s, &cfg, &tune, &limp);
 *   ce_etbs_init(&s, &env, P_TRUE);
 *   every 2 ms (500 Hz, ETB_LOOP_FREQUENCY): fill env (ce_etb_env_read), ce_etbs_update(&s, &env);
 *   then drive the H-bridge pins from ce_dcm_out()/ce_dcm_disable_pin() of s.m[i]
 *   (ce_dcm.h).
 * Threading: everything here is single-context. The setters (ce_etb_set_idle_position,
 * ce_etb_set_wastegate_position, ce_etb_set_lua_adjustment and the ce_etbs_set_*
 * wrappers) write multi-field state (a value and its timer) that ce_etbs_update reads, so
 * call them from the ETB task itself, or with the task's interrupt masked; a torn update
 * could apply a stale adjustment for one cycle. Config changes (ce_etbs_config_changed)
 * likewise must not run concurrently with ce_etbs_update.
 * ce_dcm_start is once-only (rusEFI's DcHardware::isStarted): pin roles, motor type and
 * frequency changes need a restart. A bad TPS calibration
 * (the sensor layer reports it, ce_sensors_start) is fatal in rusEFI: call ce_limp_fatal_error().
 * Safety: the motor is disabled (the throttle returns to its spring position) whenever
 * the output is not valid, the limp state forbids it, control is paused, a sensor is
 * implausible, or a jam was detected; a disabled motor has 0 duty. */
#ifndef CE_ETB_H
#define CE_ETB_H

#include "ce_cfg.h"
#include "ce_dcm.h"
#include "ce_fpid.h"
#include "ce_limp.h"
#include "ce_sens.h"
#include "ce_tune.h"

P_BEGIN_DECLS

#define CE_ETB_COUNT 2
#define CE_ETB_LOOP_HZ 500                   /* ETB_LOOP_FREQUENCY */
#define CE_ETB_DEFAULT_PWM_HZ 800            /* DEFAULT_ETB_PWM_FREQUENCY */
#define CE_ETB_INTERMITTENT_LIMIT 50         /* ETB_INTERMITTENT_LIMIT */
#define CE_ETB_BIAS_LEN 8                    /* ETB_BIAS_CURVE_LENGTH */
#define CE_PEDAL_SIZE 8                      /* PEDAL_TO_TPS_SIZE (rows) */
#define CE_PEDAL_RPM_SIZE 8                  /* PEDAL_TO_TPS_RPM_SIZE (columns) */
#define CE_ETB2_TRIM_SIZE 6                  /* ETB2_TRIM_SIZE (rows, throttle position) */
#define CE_ETB2_TRIM_RPM_SIZE 6              /* ETB2_TRIM_RPM_SIZE (columns) */
#define CE_TC_SLIP_SIZE 6                    /* TRACTION_CONTROL_ETB_DROP_SLIP_SIZE */
#define CE_TC_SPEED_SIZE 6                   /* TRACTION_CONTROL_ETB_DROP_SPEED_SIZE */

/* dc_function_e */
#define CE_DC_NONE      0
#define CE_DC_THROTTLE1 1
#define CE_DC_THROTTLE2 2
#define CE_DC_IDLE      3
#define CE_DC_WASTEGATE 4
#define CE_DC_GPIO      5

/* EtbStatus (etbErrorCode) */
#define CE_ETBST_NONE           0
#define CE_ETBST_ENGINE_STOPPED 1
#define CE_ETBST_TPS_ERROR      2
#define CE_ETBST_PPS_ERROR      3
#define CE_ETBST_INTERMITTENT_TPS 4
#define CE_ETBST_AUTOTUNE       5
#define CE_ETBST_LUA            6
#define CE_ETBST_AUTOCALIBRATE  7
#define CE_ETBST_NOT_CONFIGURED 8
#define CE_ETBST_REDUNDANCY     9
#define CE_ETBST_INTERMITTENT_PPS 10
#define CE_ETBST_JAM_DETECTED   11

/* EtbState (state) */
#define CE_ETBS_UNINITIALIZED   0
#define CE_ETBS_AUTOTUNE        1
#define CE_ETBS_NO_MOTOR        2
#define CE_ETBS_NOT_ETB         3
#define CE_ETBS_LIMP_PROHIBITED 4
#define CE_ETBS_PAUSED          5
#define CE_ETBS_NO_OUTPUT       6
#define CE_ETBS_ACTIVE          7
#define CE_ETBS_NO_PEDAL        8
#define CE_ETBS_FAIL_FAST       9
#define CE_ETBS_IN_INIT         10
#define CE_ETBS_SUCCESSFUL_INIT 11

/* TsCalMode */
#define CE_TSCAL_NONE            0
#define CE_TSCAL_TPS1_MAX        1
#define CE_TSCAL_TPS1_MIN        2
#define CE_TSCAL_ETB_KP          3
#define CE_TSCAL_ETB_KI          4
#define CE_TSCAL_ETB_KD          5
#define CE_TSCAL_TPS1_SEC_MAX    6
#define CE_TSCAL_TPS1_SEC_MIN    7
#define CE_TSCAL_TPS2_MAX        8
#define CE_TSCAL_TPS2_MIN        9
#define CE_TSCAL_TPS2_SEC_MAX    10
#define CE_TSCAL_TPS2_SEC_MIN    11
#define CE_TSCAL_PEDAL_MIN       12
#define CE_TSCAL_PEDAL_MAX       13
#define CE_TSCAL_EWG_POS_MAX     14
#define CE_TSCAL_EWG_POS_MIN     15

/* position sensor slots of ce_etb_env.pos[] (functionToPositionSensor) */
#define CE_POS_TPS1      0
#define CE_POS_TPS2      1
#define CE_POS_IDLE      2
#define CE_POS_WASTEGATE 3
#define CE_POS_COUNT     4

/* errors (return codes, rusEFI's firmwareError / criticalError) */
#define CE_ETB_OK            0
#define CE_ETB_ERR_NO_ETB    1   /* a pedal sensor, but no electronic throttle configured */
#define CE_ETB_ERR_FREQ      2   /* ETB PWM frequency too high */
#define CE_ETB_ERR_AUTOCAL   3   /* auto calibrate failed, check your wiring */

/* ------------------------------------------------------------------ tune */

/* The ETB part of rusEFI's setDefaultEtbParameters and setDefaultEtbBiasCurve, in the tune (ce_p2_etb_defaults calls it) */
void ce_etb_defaults(ce_cfg *c);
/* board / vendor presets (electronic_throttle.cpp); they write the fields directly: they run on a tune that is not live
   (a board's factory setup, a preset), as ce_presets.c does */
void ce_etb_set_bosch_vag(ce_cfg *c);              /* setBoschVAGETB */
void ce_etb_set_bosch_vnh2sp30(ce_cfg *c);         /* setBoschVNH2SP30Curve */
void ce_etb_set_hitachi(ce_cfg *c);                /* setHitachiEtbCalibration */
void ce_etb_set_toyota_pedal(ce_cfg *c);           /* setToyota89281_33010_... */

/* ------------------------------------------------------------------ limp */

/* The ETB part of rusEFI's LimpManager is the engine's one limp manager (ce_limp.h): a jammed throttle is
   ce_limp_report_etb_jammed (1500 rpm fault limit, the throttle disabled), a fatal error ce_limp_fatal_error (every
   permission cleared, 0 rpm), and the throttle is allowed by ce_limp_allow_etb. The reasons are rusEFI's ClearReason
   (CE_CLR_ETB_PROBLEM, CE_CLR_ETB_JAM_REVLIM, CE_CLR_FATAL, CE_CLR_FATAL_REVLIM). */

/* ------------------------------------------------------------------ inputs */

typedef struct ce_etb_pos {
    ce_sres val;           /* Sensor::get(): the resolved position, % */
    p_bool present;        /* Sensor::hasSensor() */
    p_bool redundant;      /* Sensor::isRedundant() */
    float raw_pri, raw_sec;/* Sensor::getRaw() of the primary / secondary channel, volts */
} ce_etb_pos;

/* The TunerStudio calibration channel (tunerstudio_calibration_channel.cpp), optional */
typedef struct ce_etb_ts {
    void *ctx;
    void (*set)(void *ctx, int mode, float value);   /* tsCalibrationSetData */
    p_bool (*idle)(void *ctx);                       /* tsCalibrationIsIdle */
} ce_etb_ts;

/* what the controllers need from the rest of the engine, set every cycle */
typedef struct ce_etb_env {
    p_u32 now_us;
    float rpm;                      /* Sensor::getOrZero(Rpm) */
    ce_etb_pos pos[CE_POS_COUNT];   /* CE_POS_* */
    ce_etb_pos pedal;               /* AcceleratorPedal (after filtering) */
    p_bool pedal_primary_present;   /* hasSensor(AcceleratorPedalPrimary) */
    ce_sres driver_intent;          /* DriverThrottleIntent */
    float vehicle_speed, wheel_slip;/* getOrZero() of VehicleSpeed, WheelSlipRatio */
    float batt_v; p_bool batt_ok;   /* BatteryVoltage */
    p_bool sensors_should_work;     /* SensorChecker::analogSensorsShouldWork() */
    p_bool engine_moved_recently;   /* triggerCentral.engineMovedRecently() */
    p_bool ign_on;                  /* IgnitionController::getIgnState() */
    p_bool lua_disable_etb;         /* engineState.lua.luaDisableEtb */
    p_bool auto_tune;               /* engine->etbAutoTune */
    p_bool ignore_jam_protection;   /* engine->etbIgnoreJamProtection */
    p_bool antilag_condition;       /* antilagController.isAntilagCondition */
    p_bool board_allows_no_pps;     /* isBoardAllowingLackOfPps() */
    float (*board_adjust)(float);   /* boardAdjustEtbTarget; NULL = unchanged */
    const ce_etb_ts *ts;            /* NULL = no TunerStudio */
} ce_etb_env;

/* ------------------------------------------------------------------ controller */

/* Pedal -> target (ValueProvider3D::getValue(rpm, pedal)) and the second throttle's trim */
typedef float (*ce_etb_map_fn)(const void *ctx, float rpm, float y);

typedef struct ce_etb_tmr {   /* rusEFI Timer; unset = "far in the past" */
    p_u32 last;
    p_bool set;
} ce_etb_tmr;

/* accumulated error beyond a threshold (ErrorAccumulator) */
typedef struct ce_erracc {
    float ignore, dt, integral;
} ce_erracc;

/* autocalibration / bench test phases (ACPhase) */
#define CE_AC_STOPPED 0
#define CE_AC_START   1
#define CE_AC_OPEN    2
#define CE_AC_CLOSE   3
#define CE_AC_TX_PRI_MAX 4
#define CE_AC_TX_PRI_MIN 5
#define CE_AC_TX_SEC_MAX 6
#define CE_AC_TX_SEC_MIN 7

typedef struct ce_etb {
    /* ---- electronic_throttle_s: the live data (output channels) ---- */
    float etbCurrentTarget;        /* pedal based target, after the board adjust */
    float boardEtbAdjustment;
    float targetWithIdlePosition;
    float luaAdjustment;
    float trim;
    float adjustedEtbTarget;       /* target with adjustments */
    float m_adjustedTarget;        /* final target */
    float m_wastegatePosition;
    float m_lastPidDtMs;
    float etbFeedForward;          /* open loop part */
    float integralError;
    p_bool etbRevLimitActive;
    p_bool jamDetected;
    p_bool validPlantPosition;
    p_u16 etbTpsErrorCounter;
    p_u16 etbPpsErrorCounter;
    p_s8 etbErrorCode;             /* CE_ETBST_* */
    p_s8 etbErrorCodeBlinker;
    p_s8 tcEtbDrop;
    float jamTimer;                /* s */
    p_u8 state;                    /* CE_ETBS_* */
    float duty_pct;                /* what etb1DutyCycle shows: 0 when the motor is off */

    /* ---- state ---- */
    const ce_cfg *cfg;             /* the tune, read in place */
    ce_tune *tune;                 /* the auto calibration writes the new limits through it (ce_tune_set), may be NULL */
    ce_fpid_cfg view;              /* the PID's settings as the PID reads them: the etb_* or etbWastegatePid_* members, refreshed every cycle */
    ce_limp *limp;                 /* the engine's limp manager */
    ce_dcm *motor;
    int function;                  /* CE_DC_* */
    int pos_slot;                  /* CE_POS_*, -1 = none */
    ce_fpid pid;
    p_bool should_reset_pid;
    ce_erracc target_err;
    ce_etb_tmr jam_tmr;
    ce_etb_map_fn pedal_fn;  const void *pedal_ctx;   /* NULL fn: no pedal map */
    ce_etb_map_fn trim_fn;   const void *trim_ctx;    /* NULL fn: no trim */
    float idle_position;
    p_bool is_autotune;
    p_bool last_is_positive;
    ce_etb_tmr cycle_tmr;
    float min_cycle_tps, max_cycle_tps;
    float auto_a, auto_tu;
    p_u8 autotune_counter, autotune_param;
    ce_etb_tmr lua_tmr;
    p_bool had_tps_error, had_pps_error;
    p_u32 reset_count;             /* rusEFI ebtResetCounter (unit tests) */
    /* EtbImpl */
    int ac_phase;
    ce_etb_tmr ac_tmr;
    p_bool ac_to_ts;
    p_bool bench_active;
    ce_etb_tmr bench_tmr;
    float prim_max, sec_max, prim_min, sec_min;
    int fw_error;                  /* CE_ETB_ERR_*: a firmwareError() was raised */
} ce_etb;

/* Controller for throttle slot index (0 or 1): function and trim table come from
 * ce_etb_set_pedal_map / ce_etb_set_trim_map. The default for slot 1 is the throttle 2
 * trim table of the tune (EtbController2), for slot 0 none (EtbController1). */
void   ce_etb_create(ce_etb *e, int index, const ce_cfg *cfg, ce_tune *tune, ce_limp *limp);
void   ce_etb_set_pedal_map(ce_etb *e, ce_etb_map_fn fn, const void *ctx);
void   ce_etb_set_trim_map(ce_etb *e, ce_etb_map_fn fn, const void *ctx);
/* the tune's tables as map functions (ctx = the ce_cfg), read in place */
float  ce_etb_pedal_table(const void *cfg, float rpm, float pedal);
float  ce_etb_trim_table(const void *cfg, float rpm, float target);

/* EtbController::init. Returns P_TRUE when the throttle was initialized. */
p_bool ce_etb_init(ce_etb *e, const ce_etb_env *env, int function, ce_dcm *motor,
                   ce_etb_map_fn pedal_fn, const void *pedal_ctx);
void   ce_etb_reset(ce_etb *e);                        /* reset(reason) */
void   ce_etb_set_idle_position(ce_etb *e, float pos);
void   ce_etb_set_wastegate_position(ce_etb *e, float pos);
void   ce_etb_set_lua_adjustment(ce_etb *e, const ce_etb_env *env, float adj);
float  ce_etb_get_lua_adjustment(const ce_etb *e, p_u32 now_us);
p_bool ce_etb_is_etb_mode(const ce_etb *e);

/* the ClosedLoopController steps and their parts, public like in rusEFI (tests) */
p_bool ce_etb_observe(ce_etb *e, const ce_etb_env *env, float *out);
p_bool ce_etb_setpoint(ce_etb *e, const ce_etb_env *env, float *out);
float  ce_etb_open_loop(ce_etb *e, float target);
float  ce_etb_closed_loop(ce_etb *e, const ce_etb_env *env, float target, float obs);
void   ce_etb_check_jam(ce_etb *e, const ce_etb_env *env, float setpoint, float obs);
void   ce_etb_set_output(ce_etb *e, const ce_etb_env *env, p_bool valid, float value);
/* EtbImpl::update at ETB_LOOP_FREQUENCY: bench test, auto calibration, or control */
void   ce_etb_update(ce_etb *e, const ce_etb_env *env);
void   ce_etb_bench_start(ce_etb *e, const ce_etb_env *env);   /* startBenchTest */
void   ce_etb_autocal(ce_etb *e, p_bool report_to_ts);        /* autoCalibrateTps */
float  ce_etb_sanitized_pedal(const ce_etb_env *env);          /* getSanitizedPedal */

/* ------------------------------------------------------------------ the pair */

typedef struct ce_etbs {
    ce_etb e[CE_ETB_COUNT];
    ce_dcm m[CE_ETB_COUNT];
    ce_limp *limp;
    const ce_cfg *cfg;
    ce_tune *tune;
    p_u8 funcs[CE_ETB_COUNT];      /* the etbFunctions the controllers were initialized with (config_changed compares) */
} ce_etbs;

/* initElectronicThrottle + doInitElectronicThrottle(startup): returns CE_ETB_OK or a
 * CE_ETB_ERR_* (after which the limp state is fatal, like rusEFI's criticalError). */
void   ce_etbs_create(ce_etbs *s, const ce_cfg *cfg, ce_tune *tune, ce_limp *limp);
int    ce_etbs_init(ce_etbs *s, const ce_etb_env *env, p_bool startup);
/* the DcThread: update every controller */
void   ce_etbs_update(ce_etbs *s, const ce_etb_env *env);
/* onConfigurationChangeElectronicThrottleCallback */
void   ce_etbs_config_changed(ce_etbs *s, const ce_etb_env *env);
void   ce_etbs_set_idle(ce_etbs *s, float pos);                  /* setEtbIdlePosition */
void   ce_etbs_set_wastegate(ce_etbs *s, float pos);             /* setEtbWastegatePosition */
void   ce_etbs_set_lua(ce_etbs *s, const ce_etb_env *env, float adj);     /* setEtbLuaAdjustment */
void   ce_etbs_set_ewg_lua(ce_etbs *s, const ce_etb_env *env, float adj); /* setEwgLuaAdjustment */
void   ce_etbs_autocal(ce_etbs *s, int function, p_bool report_to_ts);    /* etbAutocal */
void   ce_etbs_bench(ce_etbs *s, const ce_etb_env *env, int index);       /* etbBenchTestStart */
int    ce_etbs_state(const ce_etbs *s, int index);                /* etbGetState */
void   ce_etbs_blink(ce_etbs *s, const ce_etb_env *env, p_bool blink_phase, p_bool auto_tune);
p_bool ce_etbs_pick_etb_or_stepper(const ce_etbs *s);

/* ------------------------------------------------------------------ sensors */

/* The sensor part of the environment from the registry (ce_sens.h): pos[] (Tps1, Tps2, IdlePosition, WastegatePosition),
   pedal (AcceleratorPedal, its presence and redundancy), pedal_primary_present, driver_intent, the raw volts of the
   primary and secondary channels of each position (the auto calibration), vehicle_speed, wheel_slip and the battery. The
   rest of the environment is the caller's. rusEFI's initTps (the calibration checks, the smoothing, the Ford and the
   redundant pairs) is ce_sensors_start (ce_sensp.c), which registers the sensors this reads. */
void ce_etb_env_read(ce_etb_env *env, const ce_sreg *r);

/* ------------------------------------------------------------------ math helpers */
/* rusEFI interpolate2d (float bins and values: the throttle model's constant tables) and interpolateClamped */
float ce_etb_interp2d(float x, const float *bins, const float *values, int n);
float ce_etb_interp_clamped(float x1, float y1, float x2, float y2, float x);

P_END_DECLS

#endif
