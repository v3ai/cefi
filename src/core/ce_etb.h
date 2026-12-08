/* ce_etb.h - electronic throttle body control (universal C library).
 * Translated from rusEFI firmware/controllers/actuators/electronic_throttle.cpp/.h,
 * electronic_throttle_impl.h, electronic_throttle.txt, dc_motors.cpp/.h and the ETB parts
 * of controllers/limp_manager.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * A library: its settings are the C structs ce_etb_cfg (controller, tables) and
 * ce_etb_senscfg (sensor calibration) with rusEFI's defaults in ce_etb_defaults() and
 * ce_etb_senscfg_defaults(); the sensors and the engine state come in through ce_etb_env.
 * Nothing here is wired into the engine yet and no tune field exists for it: see the
 * porting report for the fields it needs.
 *
 * Use:
 *   ce_etbs s;  ce_etb_defaults(&cfg);  ce_etb_senscfg_defaults(&sc);
 *   ce_etbs_init(&s, &cfg, &sc, &env, P_TRUE);
 *   every 2 ms (500 Hz, ETB_LOOP_FREQUENCY): fill env, ce_etbs_update(&s, &env);
 *   then drive the H-bridge pins from ce_dcm_out()/ce_dcm_disable_pin() of s.m[i]
 *   (ce_dcm.h).
 * Threading: everything here is single-context. The setters (ce_etb_set_idle_position,
 * ce_etb_set_wastegate_position, ce_etb_set_lua_adjustment and the ce_etbs_set_*
 * wrappers) write multi-field state (a value and its timer) that ce_etbs_update reads, so
 * call them from the ETB task itself, or with the task's interrupt masked; a torn update
 * could apply a stale adjustment for one cycle. Config changes (ce_etbs_config_changed)
 * and ce_etb_sensors_init likewise must not run concurrently with ce_etbs_update.
 * ce_dcm_start is once-only (rusEFI's DcHardware::isStarted): pin roles, motor type and
 * frequency changes need a restart. A ce_etb_sensors_init that returns P_TRUE (bad TPS
 * calibration) must be treated as fatal: call ce_etb_limp_fatal().
 * Safety: the motor is disabled (the throttle returns to its spring position) whenever
 * the output is not valid, the limp state forbids it, control is paused, a sensor is
 * implausible, or a jam was detected; a disabled motor has 0 duty. */
#ifndef CE_ETB_H
#define CE_ETB_H

#include "ce_dcm.h"
#include "ce_etbsens.h"
#include "ce_fpid.h"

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

/* Everything the controller reads from the tune (engineConfiguration / config). The
 * storage types are rusEFI's; `x0.1` etc. is its autoscale (stored value times the
 * factor is the value). */
typedef struct ce_etb_cfg {
    p_u8  funcs[CE_ETB_COUNT];        /* etbFunctions: CE_DC_* */
    ce_pidcfg etb;                    /* etb (pid_s) */
    ce_pidcfg ewg;                    /* etbWastegatePid */
    p_s16 iterm_min, iterm_max;       /* etb_iTermMin, etb_iTermMax */
    float idle_range;                 /* etbIdleThrottleRange, % */
    p_u16 rev_limit_start;            /* etbRevLimitStart, rpm, 0 = off */
    p_u16 rev_limit_range;            /* etbRevLimitRange, rpm */
    p_u8  min_position;               /* etbMinimumPosition, x0.1 % */
    p_u8  max_position;               /* etbMaximumPosition, % */
    p_u8  jam_threshold;              /* etbJamDetectThreshold, %, 0 = off */
    p_u8  jam_timeout;                /* etbJamTimeout, x0.02 s, 0 = off */
    p_bool disable_when_stopped;      /* disableEtbWhenEngineStopped */
    p_bool pause;                     /* pauseEtbControl */
    p_s32 als_etb_add;                /* ALSEtbAdd, % */
    p_s16 freq;                       /* etbFreq, Hz */
    p_bool two_wires;                 /* etb_use_two_wires */
    p_bool dc_inverted;               /* stepperDcInvertedPins */
    p_bool use_hbridges_for_stepper;  /* useHbridgesToDriveIdleStepper */
    float bias_bins[CE_ETB_BIAS_LEN];     /* etbBiasBins, % */
    float bias_values[CE_ETB_BIAS_LEN];   /* etbBiasValues, % duty */
    p_s8  wg_bias_bins[CE_ETB_BIAS_LEN];  /* dcWastegateBiasBins, % */
    p_s16 wg_bias_values[CE_ETB_BIAS_LEN];/* dcWastegateBiasValues, x0.01 % duty */
    p_u8  pedal_table[CE_PEDAL_SIZE][CE_PEDAL_RPM_SIZE]; /* pedalToTpsTable [pedal][rpm], % */
    p_u8  pedal_bins[CE_PEDAL_SIZE];      /* pedalToTpsPedalBins, % */
    p_u8  pedal_rpm_bins[CE_PEDAL_RPM_SIZE]; /* pedalToTpsRpmBins, x100 rpm */
    p_s8  t2_trim[CE_ETB2_TRIM_SIZE][CE_ETB2_TRIM_RPM_SIZE]; /* throttle2TrimTable, x0.1 % */
    p_u8  t2_tps_bins[CE_ETB2_TRIM_SIZE]; /* throttle2TrimTpsBins, % */
    p_u8  t2_rpm_bins[CE_ETB2_TRIM_RPM_SIZE]; /* throttle2TrimRpmBins, x100 rpm */
    p_s8  tc_drop[CE_TC_SPEED_SIZE][CE_TC_SLIP_SIZE]; /* tractionControlEtbDrop [speed][slip], % */
    p_u16 tc_slip_bins[CE_TC_SLIP_SIZE];  /* tractionControlSlipBins, x0.01 */
    p_u8  tc_speed_bins[CE_TC_SPEED_SIZE];/* tractionControlSpeedBins */
} ce_etb_cfg;

/* The position sensors' calibration (init_tps.cpp's inputs). */
typedef struct ce_etb_senscfg {
    p_s16 tps1_min, tps1_max;             /* tpsMin, tpsMax: closed/open, 5 mV counts */
    p_s16 tps1_sec_min, tps1_sec_max;     /* tps1SecondaryMin/Max */
    p_s16 tps2_min, tps2_max;             /* tps2Min/Max */
    p_s16 tps2_sec_min, tps2_sec_max;     /* tps2SecondaryMin/Max */
    float pedal_up_v, pedal_wot_v;        /* throttlePedalUpVoltage, throttlePedalWOTVoltage */
    float pedal_sec_up_v, pedal_sec_wot_v;/* throttlePedalSecondaryUpVoltage/WOTVoltage */
    float wg_closed_v, wg_open_v;         /* wastegatePositionClosedVoltage/OpenedVoltage */
    p_u16 idle_min_mv, idle_max_mv;       /* idlePositionMin, idlePositionMax */
    p_s16 err_too_low, err_too_high;      /* tpsErrorDetectionTooLow/High, % */
    p_u8  etb_split;                      /* etbSplit, x0.1 % */
    p_u8  tps_sec_max;                    /* tpsSecondaryMaximum, x0.5 % (Ford) */
    p_u8  pps_sec_max;                    /* ppsSecondaryMaximum, x0.5 % (Ford) */
    p_bool ford_tps, ford_pps;            /* useFordRedundantTps/Pps */
    p_bool allow_identical_pps;           /* allowIdenticalPps */
    float tps_alpha;                      /* tpsExpAverageAlpha */
    float tps_reset_threshold;            /* tpsExpAverageResetThreshold, % */
    float tps_reset_time_ms;              /* tpsExpAverageResetTimeMs */
    float pps_alpha;                      /* ppsExpAverageAlpha, % in the tune (x100) */
} ce_etb_senscfg;

/* setDefaultEtbParameters + setDefaultEtbBiasCurve + the ETB parts of the base defaults */
void ce_etb_defaults(ce_etb_cfg *c);
void ce_etb_senscfg_defaults(ce_etb_senscfg *s);
/* the ETB sensor part of applyDefaultsOrFixAfterBurn: repairs an invalid smoothing alpha
 * (to 1) and reset threshold / time (to 10 / 50); returns P_TRUE when it changed anything */
p_bool ce_etb_senscfg_fix(ce_etb_senscfg *s);
/* board / vendor presets (electronic_throttle.cpp) */
void ce_etb_set_bosch_vag(ce_etb_cfg *c, ce_etb_senscfg *s);       /* setBoschVAGETB */
void ce_etb_set_bosch_vnh2sp30(ce_etb_cfg *c);                     /* setBoschVNH2SP30Curve */
void ce_etb_set_hitachi(ce_etb_cfg *c, ce_etb_senscfg *s);         /* setHitachiEtbCalibration */
void ce_etb_set_toyota_pedal(ce_etb_senscfg *s);                   /* setToyota89281_33010_... */

/* tps_limit_t of the tune from volts for the auto calibration */
/* use ce_volts_to_adc10 (ce_etbsens.h) */

/* ------------------------------------------------------------------ limp */

/* The ETB part of LimpManager: Clearable m_allowEtb and the fault rev limit. Latched
 * until reboot, exactly like rusEFI. */
#define CE_LIMP_NONE        0
#define CE_LIMP_ETB_PROBLEM 1    /* ClearReason::EtbProblem */
#define CE_LIMP_FATAL       2    /* ClearReason::Fatal */
#define CE_LIMP_JAM_REVLIM  3    /* ClearReason::EtbJammedRevLimit */
#define CE_LIMP_FATAL_REVLIM 4   /* ClearReason::FatalErrorRevLimit */

typedef struct ce_etb_limp {
    p_bool allow_etb;
    int etb_reason;               /* why allow_etb was cleared */
    p_s32 fault_rev_limit;        /* rpm; the engine's limp manager must apply it */
    int rev_limit_reason;
    p_bool fatal;                 /* fatalError(): the engine's own cuts must follow */
} ce_etb_limp;

void   ce_etb_limp_init(ce_etb_limp *l);
void   ce_etb_limp_jammed(ce_etb_limp *l);   /* reportEtbJammed: 1500 rpm limit */
void   ce_etb_limp_fatal(ce_etb_limp *l);    /* fatalError: 0 rpm limit */
p_bool ce_etb_limp_allow(const ce_etb_limp *l, p_bool ignore_jam_protection);

/* ------------------------------------------------------------------ inputs */

typedef struct ce_etb_pos {
    ce_res val;            /* Sensor::get(): the resolved position, % */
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
    ce_res driver_intent;           /* DriverThrottleIntent */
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
    const ce_etb_cfg *cfg;
    ce_etb_senscfg *sens;          /* auto calibration writes the new limits here, may be NULL */
    ce_etb_limp *limp;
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
void   ce_etb_create(ce_etb *e, int index, const ce_etb_cfg *cfg, ce_etb_limp *limp);
void   ce_etb_set_pedal_map(ce_etb *e, ce_etb_map_fn fn, const void *ctx);
void   ce_etb_set_trim_map(ce_etb *e, ce_etb_map_fn fn, const void *ctx);
/* the tune's tables as map functions (ctx = the ce_etb_cfg) */
float  ce_etb_pedal_table(const void *cfg, float rpm, float pedal);
float  ce_etb_trim_table(const void *cfg, float rpm, float target);

/* EtbController::init. Returns P_TRUE when the throttle was initialized. */
p_bool ce_etb_init(ce_etb *e, const ce_etb_env *env, int function, ce_dcm *motor,
                   const ce_pidcfg *pid, ce_etb_map_fn pedal_fn, const void *pedal_ctx);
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
    ce_etb_limp limp;
    const ce_etb_cfg *cfg;
    ce_etb_senscfg *sens;
} ce_etbs;

/* initElectronicThrottle + doInitElectronicThrottle(startup): returns CE_ETB_OK or a
 * CE_ETB_ERR_* (after which the limp state is fatal, like rusEFI's criticalError). */
void   ce_etbs_create(ce_etbs *s, const ce_etb_cfg *cfg, ce_etb_senscfg *sens);
int    ce_etbs_init(ce_etbs *s, const ce_etb_env *env, p_bool startup);
/* the DcThread: update every controller */
void   ce_etbs_update(ce_etbs *s, const ce_etb_env *env);
/* onConfigurationChangeElectronicThrottleCallback */
void   ce_etbs_config_changed(ce_etbs *s, const ce_etb_env *env, const ce_etb_cfg *prev);
void   ce_etbs_set_idle(ce_etbs *s, float pos);                  /* setEtbIdlePosition */
void   ce_etbs_set_wastegate(ce_etbs *s, float pos);             /* setEtbWastegatePosition */
void   ce_etbs_set_lua(ce_etbs *s, const ce_etb_env *env, float adj);     /* setEtbLuaAdjustment */
void   ce_etbs_set_ewg_lua(ce_etbs *s, const ce_etb_env *env, float adj); /* setEwgLuaAdjustment */
void   ce_etbs_autocal(ce_etbs *s, int function, p_bool report_to_ts);    /* etbAutocal */
void   ce_etbs_bench(ce_etbs *s, const ce_etb_env *env, int index);       /* etbBenchTestStart */
int    ce_etbs_state(const ce_etbs *s, int index);                /* etbGetState */
void   ce_etbs_blink(ce_etbs *s, const ce_etb_env *env, p_bool blink_phase, p_bool auto_tune);
p_bool ce_etbs_pick_etb_or_stepper(const ce_etbs *s);

/* ------------------------------------------------------------------ sensors (initTps) */

/* which analog inputs are assigned (isAdcChannelValid of tps1_1AdcChannel, ...) */
typedef struct ce_etb_chan {
    p_bool tps1_1, tps1_2, tps2_1, tps2_2, pedal1, pedal2, wastegate, idle;
} ce_etb_chan;

/* ADC volts of those inputs this cycle (ok = fresh) */
typedef struct ce_etb_adc {
    ce_res tps1_1, tps1_2, tps2_1, tps2_2, pedal1, pedal2, wastegate, idle;
} ce_etb_adc;

typedef struct ce_etb_sensors {
    ce_tpspair tps1, tps2, pedal;
    ce_linunit wastegate, idle;
    ce_smartavg tps1_avg, tps2_avg;
    ce_expavg pps_avg;
    p_bool pedal_has_channel;
    int err[5];                 /* CE_TPSERR_* of tps1, tps2, pedal, wastegate, idle */
} ce_etb_sensors;

/* initTps: errors (a bad calibration, one sensor on both inputs) are in err[] and leave
 * that sensor unconfigured. In rusEFI these are firmwareError(), which makes the limp
 * manager fatal (no ETB, 0 rpm limit): returns P_TRUE when any err[] is set, and the
 * engine MUST then call ce_etb_limp_fatal(). */
p_bool ce_etb_sensors_init(ce_etb_sensors *x, const ce_etb_senscfg *sc, const ce_etb_chan *ch);
/* resolve, filter and fill env->pos[], env->pedal, env->driver_intent (and the raw volts) */
void ce_etb_sensors_read(ce_etb_sensors *x, const ce_etb_senscfg *sc, const ce_etb_adc *adc,
                         ce_etb_env *env);

/* ------------------------------------------------------------------ math helpers */
/* rusEFI interpolate2d / interpolate3d / interpolateClamped on float arrays */
float ce_etb_interp2d(float x, const float *bins, const float *values, int n);
float ce_etb_interp3d(const float *table, int rows, int cols, const float *row_bins,
                      float y, const float *col_bins, float x);
float ce_etb_interp_clamped(float x1, float y1, float x2, float y2, float x);

P_END_DECLS

#endif
