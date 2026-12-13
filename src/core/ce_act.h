/* ce_act.h - actuator and output libraries translated from rusEFI (universal C).
 *
 * One library per rusEFI module. Each is a state struct plus a small view of the module's
 * settings in the tune (cea_*_cfg): the scalars as the stored integers, every table as a
 * pointer to the tune's own array in its stored type (read in place with ce_tab, never
 * copied), a PID as the seven pid_s members (CE_FPID_VIEW). A view is built from the tune
 * by cea_*_view (ce_act_view.c) in the field names, storage types and limits of
 * ce_p2_act.h and the other areas that hold the module's fields, and is rebuilt by the
 * caller before the call; the defaults are rusEFI's, written to the tune by the areas'
 * defaults (ce_p2_act.c). Inputs are handed in as a plain struct (a value and a "valid"
 * flag where rusEFI has a Sensor result), outputs are fields of the state struct; nothing
 * here touches hardware.
 *
 * Time is in milliseconds (the caller's 1 kHz clock, wrap-safe); rusEFI uses
 * nanosecond ticks (deviation: a timer that is not reset for 2^32 ms = 49.7 days can wrap
 * and look "not elapsed" again; see cea_timer_elapsed_ms). The reference is rusefi/rusefi 4185dc5. Single-precision float
 * only, rusEFI's operation order, so rusEFI's unit tests give the same numbers.
 */
#ifndef CE_ACT_H
#define CE_ACT_H

#include "port.h"
#include "ce_fpid.h"

P_BEGIN_DECLS

struct ce_cfg;

/* ================================================================ base helpers */

/* scaled_channel<T, mul, div> read as float: raw * (float(div) / mul), rusEFI's rounding */
#define CEA_SC(raw, mul, div) ((float)(raw) * ((float)(div) / (float)(mul)))

/* rusEFI maxF / minF / clampF(min, value, max), with their NaN behaviour (a > b ? a : b) */
float cea_maxf(float a, float b);
float cea_minf(float a, float b);
float cea_clampf(float lo, float x, float hi);

/* rusEFI Timer: a new one has "elapsed" for any reasonable time */
typedef struct cea_timer {
    p_u32 t0;
    int set;
} cea_timer;
void cea_timer_init(cea_timer *t);
void cea_timer_reset(cea_timer *t, p_u32 now_ms);
/* Timer::hasElapsedMs: strictly more than `ms` since the reset (ms <= 0: true) */
int  cea_timer_elapsed_ms(const cea_timer *t, p_u32 now_ms, float ms);
int  cea_timer_elapsed_sec(const cea_timer *t, p_u32 now_ms, float sec);

/* rusEFI Hysteresis / MaxLimitWithHysteresis */
typedef struct cea_hyst {
    int on;
} cea_hyst;
int cea_hyst_test(cea_hyst *h, int rising_cond, int falling_cond);
/* value above `rising` -> on, below `falling` -> off, else keep (strict compares) */
int cea_hyst_value(cea_hyst *h, float value, float rising, float falling);
/* MaxLimitWithHysteresis::checkIfLimitIsExceeded */
int cea_maxlim(cea_hyst *h, float value, float max_limit, float hysteresis);

/* rusEFI Deadband<width>: gt() is sticky inside the band */
typedef struct cea_deadband {
    int last;
} cea_deadband;
int cea_db_gt(cea_deadband *d, float width, float lhs, float rhs);
int cea_db_lt(cea_deadband *d, float width, float lhs, float rhs);

/* a Sensor result: value, and 1 when valid */
typedef struct cea_val {
    float v;
    int ok;
} cea_val;

/* interpolate2d / interpolate3d are ce_tab (ce_tab.h): the tune's tables are read in place. The PID is ce_fpid
   (ce_fpid.h), whose settings are the seven pid_s members of the tune (CE_FPID_VIEW). */

/* ---- output pins (efi_gpio.cpp): modes and named outputs */
#define CEA_OM_DEFAULT          0
#define CEA_OM_INVERTED         1
#define CEA_OM_OPENDRAIN        2
#define CEA_OM_OPENDRAIN_INVERTED 3
/* getElectricalValue(logic, mode): the level to put on the pad (1 = high). For an
   open-drain pin the platform makes "high" a released (input) pin. */
int cea_pin_electrical(int logic, int mode);
/* 1 when the mode needs the pad driven open-drain */
int cea_pin_is_opendrain(int mode);
/* an output with its logic state and the pad level it implies */
typedef struct cea_outpin {
    p_u8 mode;          /* pin_output_mode_e */
    p_u8 logic;         /* what the code wants (currentLogicValue) */
    p_u8 pad;           /* what the pad gets */
    p_u8 toggles;       /* pinToggleCounter, wraps */
} cea_outpin;
/* OutputPin::setValue; `locked` is "the bench test or hardware QC owns this pin"; `force`
   (isForce) ignores it. Returns the pad level. */
int cea_outpin_set(cea_outpin *o, int logic, int force, int locked);
/* brain_pin_diag_e bits (hw_layer/drivers/gpio/gpio_ext.h) and their text (pinDiag2string) */
#define CEA_DIAG_OK           0
#define CEA_DIAG_OPEN_LOAD    0x01
#define CEA_DIAG_SHORT_TO_GND 0x02
#define CEA_DIAG_SHORT_TO_BAT 0x04
#define CEA_DIAG_OVERLOAD     0x08
#define CEA_DIAG_OVERTEMP     0x10
#define CEA_DIAG_DRIVER_OFF   0x20
#define CEA_DIAG_UNKNOWN      0x80
/* writes the text into buf (size n, at least 1) and returns the length, no overflow */
unsigned cea_pin_diag_text(char *buf, unsigned n, unsigned diag);

/* ================================================================ A/C control */
typedef struct cea_ac_cfg {
    p_u8 max_ac_rpm_div50;      /* maxAcRpm, autoscale 50 rpm: 0 = no check */
    p_u8 max_ac_tps;            /* %, 0 = no check */
    p_s16 max_ac_clt;           /* C, 0 = no check */
    p_u16 min_ac_pressure;      /* kPa */
    p_u16 max_ac_pressure;      /* kPa */
    p_u8 pressure_hyst_x2;      /* acPressureEnableHyst, autoscale 0.5 kPa */
    p_u8 ac_delay_x10;          /* acDelay, autoscale 0.1 s */
    p_u8 ac_relay_alt_duty_adder; /* acRelayAlternatorDutyAdder, % */
} cea_ac_cfg;
void cea_ac_view(cea_ac_cfg *v, const struct ce_cfg *c);

typedef struct cea_ac_in {
    float rpm;
    cea_val clt;
    float tps;                  /* getOrZero */
    cea_val ac_pressure;
    int pressure_sensor_configured;  /* isAdcChannelValid(acPressure.hwChannel) */
    int ac_button;              /* acButtonState */
    int disabled_by_lua;
} cea_ac_in;

typedef struct cea_ac {
    cea_deadband rpm_db, clt_db, tps_db, minp_db;
    cea_hyst maxp_h;
    cea_timer no_ac;
    int enabled;                /* m_acEnabled */
    int compressor;             /* acCompressorState: the relay */
    int engine_too_slow, engine_too_fast, no_clt, engine_too_hot, tps_too_high,
        pressure_too_low, pressure_too_high;
} cea_ac;
#define CEA_AC_PRESSURE_DEADBAND 5
void cea_ac_init(cea_ac *a);
void cea_ac_slow(cea_ac *a, const cea_ac_cfg *c, const cea_ac_in *in, p_u32 now_ms);

/* ================================================================ radiator fans */
#define CEA_FAN_AC_DISABLED 0
#define CEA_FAN_AC_RELAY    1
#define CEA_FAN_AC_PRESSURE 2
#define CEA_FAN_CURVE 8         /* FAN_PWM_CURVE_SIZE */

/* RadiatorFanState */
#define CEA_FS_NONE 0
#define CEA_FS_CRANKING 1
#define CEA_FS_ENGINE_STOPPED 2
#define CEA_FS_TOO_FAST 3
#define CEA_FS_BOARD_STATUS 4
#define CEA_FS_CLT_BROKEN 5
#define CEA_FS_AC 6
#define CEA_FS_HOT 7
#define CEA_FS_COLD 8
#define CEA_FS_PREVIOUS 9
#define CEA_FS_BENCH 10
#define CEA_FS_BOARD_FORCED_ON 11
#define CEA_FS_AC_PRESSURE 12

/* one fan's settings: rusEFI fan_control_engineConfiguration.txt, fan 1 names */
typedef struct cea_fan_cfg {
    p_s16 on_temp, off_temp;            /* fanOnTemperature, fanOffTemperature, C */
    p_s8 disable_at_speed;              /* disableFan1AtSpeed, km/h, 0 = off */
    p_s8 disable_at_speed_hyst;         /* disableFan1AtSpeedHysteresis */
    p_u8 disable_when_stopped;          /* bit */
    p_u8 pwm_enabled;                   /* bit fan1PwmEnabled */
    p_u16 pwm_frequency;                /* Hz */
    const p_s16 *temp_bins;             /* fan1TempBins [CEA_FAN_CURVE], C: the tune's array */
    const p_u8 *pwm_values;             /* fan1PwmValues [CEA_FAN_CURVE], %: the tune's array */
    p_u8 min_pwm, max_pwm;              /* %, min may exceed max (inverted drive) */
    float soft_start_sec;               /* 0..30 */
    p_u8 ac_mode;                       /* fan_ac_mode_e */
    p_u16 ac_pressure_on, ac_pressure_off;   /* kPa */
} cea_fan_cfg;
void cea_fan_view(cea_fan_cfg *v, const struct ce_cfg *c, int which);   /* which 0 = fan 1, 1 = fan 2 */

typedef struct cea_fan_in {
    int cranking, running;              /* rpmCalculator.isCranking / isRunning */
    cea_val vss;                        /* km/h */
    cea_val clt;
    int ac_active;                      /* AcController::isAcEnabled */
    cea_val ac_pressure;
    int bench;                          /* isRunningBenchTest */
    int board_disable, board_enable;    /* fansDisabledByBoardStatus / fansEnabledByBoardStatus */
} cea_fan_in;

typedef struct cea_fan {
    int pin;                            /* relay logic state (relay mode) */
    int disabled_by_speed, cranking, not_running, disabled_while_stopped, broken_clt,
        enabled_for_ac, enabled_for_ac_pressure, hot, cold, state, pwm_active;
    p_u8 status;                        /* radiatorFanStatus */
    float speed_target, speed_applied, pwm_applied;
    float current_demand;               /* m_currentDemand */
} cea_fan;
void cea_fan_init(cea_fan *f);
void cea_fan_slow(cea_fan *f, const cea_fan_cfg *c, const cea_fan_in *in);

/* ================================================================ fuel pump */
#define CEA_FP_SINGLE 0
#define CEA_FP_DUAL   1
#define CEA_FP_PWM    2
#define CEA_FP_TBL    4         /* FP_PRESSURE_TABLE_SIZE = FP_DUTY_TABLE_SIZE = 4 */

typedef struct cea_fp_cfg {
    p_u8 mode;                          /* fuelPumpMode */
    p_s16 prime_duration_s;             /* startUpFuelPumpDuration, s */
    p_u16 sec_rpm, sec_load;            /* secondaryFpActivationRpm / Load */
    p_u8 sec_tps;                       /* secondaryFpActivationTps */
    p_u8 sec_tps_hyst;
    p_u16 sec_rpm_hyst, sec_load_hyst;
    p_u16 pwm_frequency;                /* Hz */
    p_u8 min_duty, max_duty;            /* % */
    ce_fpid_cfg pid;                    /* fuelPumpControl (the pid_s members) */
    p_s16 iterm_min, iterm_max;         /* fuelPump_iTermMin / Max */
    p_u8 aggressive_relief;
    p_u16 relief_max_mass, relief_engage, relief_recover;
    /* the tune's arrays (ce_tab: x CE_S_fuelPressureTargetTable and CE_S_fuelPumpBaseDutyTable) */
    const p_u16 *target_table;          /* fuelPressureTargetTable x0.1 kPa, [load][rpm] */
    const p_u16 *target_load_bins, *target_rpm_bins;
    const p_u16 *duty_table;            /* fuelPumpBaseDutyTable x0.1 %, [pressure][rpm] */
    const p_u16 *duty_fp_bins, *duty_rpm_bins;
} cea_fp_cfg;
void cea_fp_view(cea_fp_cfg *v, const struct ce_cfg *c);

typedef struct cea_fp_in {
    float rpm;                          /* getOrZero */
    cea_val rpm_s;                      /* Sensor::get(Rpm) */
    cea_val tps;
    float load;                         /* fuelingLoad */
    cea_val pressure;                   /* FuelPressureLow */
    float fuel_mass_mg;                 /* running.fuel, injected mass per cycle */
    int engine_moved_recently;
    int firmware_error;
    int bench;
} cea_fp_in;

typedef struct cea_fp {
    cea_timer ign_on;
    ce_fpid pid;
    int ignition_on, is_prime, engine_turned_recently, pump_on, secondary_on, pid_active,
        relief_active;
    int relay1, relay2;                 /* output logic states */
    float duty;                         /* fuelPumpDuty output channel, %, rounded to 0.1 as in rusEFI */
    float duty_cmd;                     /* % the platform applies to the pump PWM: rusEFI's unrounded duty */
    float pressure_target;              /* kPa */
    int hw_init;                        /* m_hardwareInitialized */
    p_u8 mode;                          /* m_mode: fuelPumpMode latched at start */
} cea_fp;
void cea_fp_init(cea_fp *f);
/* initHardware(): latch the mode, outputs off. Call again after a burn that changes the
   mode, pins or frequency (isHardwareConfigurationChanged), else cea_fp_reset_feedback. */
void cea_fp_start(cea_fp *f, const cea_fp_cfg *c);
void cea_fp_stop(cea_fp *f);
void cea_fp_reset_feedback(cea_fp *f);
void cea_fp_ignition(cea_fp *f, int on, p_u32 now_ms);
void cea_fp_slow(cea_fp *f, const cea_fp_cfg *c, const cea_fp_in *in, p_u32 now_ms);
void cea_fp_fast(cea_fp *f, const cea_fp_cfg *c, const cea_fp_in *in, float dt_s);

/* ================================================================ alternator */
#define CEA_ALT_TBL 4
typedef struct cea_alt_cfg {
    p_u8 enabled;                       /* isAlternatorControlEnabled */
    ce_fpid_cfg pid;                    /* alternatorControl (the pid_s members) */
    p_s16 iterm_min, iterm_max;         /* alternator_iTermMin / Max */
    p_s32 pwm_frequency;                /* alternatorPwmFrequency (int in rusEFI), Hz */
    p_s16 cranking_rpm;                 /* cranking.rpm (int16_t in rusEFI) */
    p_u8 ac_adder;                      /* acRelayAlternatorDutyAdder, % */
    const p_s16 *target_table;          /* alternatorVoltageTargetTable, x0.1 V, [load][rpm]: the tune's array */
    const p_u16 *target_load_bins, *target_rpm_bins;
} cea_alt_cfg;
void cea_alt_view(cea_alt_cfg *v, const struct ce_cfg *c);

typedef struct cea_alt_in {
    float rpm, load;
    cea_val vbatt;
    int ac_button;
    float dt_s;                         /* FAST_CALLBACK_PERIOD_MS / 1000 */
} cea_alt_in;

typedef struct cea_alt {
    ce_fpid pid;
    float setpoint;                     /* last target, V; valid when has_setpoint */
    int has_setpoint;
    float duty;                         /* % to the pin PWM */
} cea_alt;
void cea_alt_init(cea_alt *a);
/* onConfigurationChange: call after a burn that changed the alternatorControl PID settings
   (rusEFI compares the old and new pid_s and resets the PID when they differ; cefi has no
   copy of the old settings, so the caller decides, e.g. by comparing the tune bytes) */
void cea_alt_config_changed(cea_alt *a);
/* one fast-callback step (ClosedLoopController::update) */
void cea_alt_fast(cea_alt *a, const cea_alt_cfg *c, const cea_alt_in *in);
/* the pieces, for tests: getSetpoint (1 when there is one), getOpenLoop, getClosedLoop */
int   cea_alt_setpoint(const cea_alt_cfg *c, const cea_alt_in *in, float *out);
float cea_alt_open_loop(const cea_alt_cfg *c, const cea_alt_in *in);
float cea_alt_closed_loop(cea_alt *a, const cea_alt_cfg *c, const cea_alt_in *in, float target,
                          float obs);

/* ================================================================ tach and speedometer */
typedef struct cea_tach_cfg {
    p_u16 pulse_per_rev_x1000;          /* tachPulsePerRev, autoscale 0.001 */
    float pulse_duration_ms;            /* tachPulseDuractionMs: ms or duty per the next bit */
    p_u8 duration_as_duty;              /* tachPulseDurationAsDutyCycle */
} cea_tach_cfg;
void cea_tach_view(cea_tach_cfg *v, const struct ce_cfg *c);
typedef struct cea_tach {
    int has_init;
    float freq_hz;                      /* tachFreq */
    float duty;                         /* as rusEFI passes to setSimplePwmDutyCycle */
    int paused;                         /* tachFreq below 1 Hz (rusEFI sets NAN) */
    int error;                          /* rusEFI firmwareError(6709) */
} cea_tach;
void cea_tach_init(cea_tach *t, int pin_configured);
void cea_tach_fast(cea_tach *t, const cea_tach_cfg *c, float rpm);

typedef struct cea_speedo_cfg {
    p_u16 pulse_per_km;                 /* speedometerPulsePerKm */
    p_u16 bench_freq_hz;                /* speedometerBenchTestFrequency */
} cea_speedo_cfg;
void cea_speedo_view(cea_speedo_cfg *v, const struct ce_cfg *c);
#define CEA_SPEEDO_BENCH_MS 3000.0f
typedef struct cea_speedo {
    int has_init;
    int bench_active;
    float bench_freq;                   /* 0 = paused */
    cea_timer bench_timer;
    float freq_hz;                      /* what setFrequency() got, 0 = paused (NAN) */
} cea_speedo;
void cea_speedo_init(cea_speedo *s, int pin_configured);
/* startSpeedoBenchTest; returns 0 when the pin is not configured */
int  cea_speedo_bench(cea_speedo *s, float freq_hz, p_u32 now_ms);
void cea_speedo_update(cea_speedo *s, const cea_speedo_cfg *c, float kph, p_u32 now_ms);

/* ================================================================ aux valves */
#define CEA_AUX_CURVE 16
typedef struct cea_aux_cfg {
    /* pointers into the tune (rusEFI's float scriptCurve1Bins/scriptCurve1 and
       scriptCurve2Bins/scriptCurve2, [CEA_AUX_CURVE] each): read in place, no copies */
    const float *start_bins, *start_vals;
    const float *end_bins, *end_vals;
} cea_aux_cfg;
typedef struct cea_aux {
    float start, end;                   /* auxValveStart / End, deg */
    int error;                          /* CUSTOM_AUX_OUT_OF_ORDER */
} cea_aux;
void cea_aux_view(cea_aux_cfg *v, const struct ce_cfg *c);
void cea_aux_init(cea_aux *a);
/* recalculateAuxValveTiming; an invalid tps leaves the timing unchanged */
void cea_aux_recalc(cea_aux *a, const cea_aux_cfg *c, cea_val tps);
/* the angle offset of valve v, phase p: phase * 360 + valve * 180 */
float cea_aux_extra(int valve, int phase);
/* the open event angle (extra + start) and the close event angle (extra + end), unwrapped */
float cea_aux_open_angle(const cea_aux *a, int valve, int phase);
float cea_aux_close_angle(const cea_aux *a, int valve, int phase);

/* ================================================================ check engine and MIL */
/* OBD codes the CEL uses */
#define CEA_OBD_NONE 0
#define CEA_OBD_MAP_LOW 107
#define CEA_OBD_MAP_HIGH 108
#define CEA_OBD_IAT_LOW 112
#define CEA_OBD_IAT_HIGH 113
#define CEA_OBD_TPS1_PRIMARY_LOW 122
#define CEA_OBD_TPS1_PRIMARY_HIGH 123
#define CEA_OBD_SYSTEM_VOLTAGE_LOW 562
#define CEA_OBD_SYSTEM_VOLTAGE_MALFUNCTION 560

typedef struct cea_cel_cfg {
    p_u8 battery_min_x10, battery_max_x10;      /* cel_battery_min_v / max, autoscale 0.1 V */
    p_u8 map_min_x50, map_max_x50;              /* cel_map_min_v / max, autoscale 0.02 V */
    p_u8 iat_min_x50, iat_max_x50;
    p_u8 tps_min_x50, tps_max_x50;
} cea_cel_cfg;
void cea_cel_view(cea_cel_cfg *v, const struct ce_cfg *c);
#define CEA_ERR_MAX 16
typedef struct cea_errset {
    p_u16 codes[CEA_ERR_MAX];
    int count;
} cea_errset;
void cea_errset_clear(cea_errset *e);
void cea_errset_add(cea_errset *e, unsigned code);       /* addError: no duplicates, in order */
void cea_errset_remove(cea_errset *e, unsigned code);
typedef struct cea_cel_range {
    unsigned active, pending;
    cea_timer pending_timer;
} cea_cel_range;
typedef struct cea_cel {
    cea_cel_range battery, map, iat, tps;
} cea_cel;
typedef struct cea_cel_in {
    int analog_should_work;
    cea_val battery;
    int map_raw_ok, iat_raw_ok, tps_raw_ok;
    float map_v, iat_v, tps_v;
} cea_cel_in;
void cea_cel_init(cea_cel *c);
void cea_cel_slow(cea_cel *c, const cea_cel_cfg *cfg, const cea_cel_in *in, cea_errset *errs,
                  p_u32 now_ms);

/* MalfunctionIndicator: blinks the OBD codes */
#define CEA_MIL_IDLE 0
#define CEA_MIL_PRELUDE 1
#define CEA_MIL_CODE_GAP 2
#define CEA_MIL_PULSE 3
#define CEA_MIL_GAP 4
#define CEA_MIL_CODE_GAP_LAST 5
typedef struct cea_mil {
    int phase;
    cea_timer timer;
    unsigned active_obd;                /* m_activeObdCode */
    unsigned active_code;               /* the number blinked */
    unsigned divisor;
    int digit_place, pulses_left;
    int ignition_on, was_bench;
    int lamp;                           /* the pin: 1 = on */
    int diagnostic;                     /* lamp state is part of a blink code */
    int translator;                     /* board code translator installed: no "+1" per digit */
} cea_mil;
void cea_mil_init(cea_mil *m);
void cea_mil_ignition(cea_mil *m, int on);
/* bench_active: the CEL pin is the bench-test output (then the pin is the bench's);
   bench_pin: its state; engine_stopped: rpmCalculator.isStopped */
void cea_mil_slow(cea_mil *m, const cea_errset *errs, int engine_stopped, int bench_active,
                  int bench_pin, p_u32 now_ms);

/* ================================================================ GPPWM */
#define CEA_GP_CHANNELS 4
#define CEA_GP_N 8                      /* GPPWM_RPM_COUNT = GPPWM_LOAD_COUNT */
#define CEA_GP_AXES 36
/* gppwm_channel_e */
#define CEA_GP_ZERO 0
#define CEA_GP_TPS 1
#define CEA_GP_MAP 2
#define CEA_GP_CLT 3
#define CEA_GP_IAT 4
#define CEA_GP_FUEL_LOAD 5
#define CEA_GP_IGN_LOAD 6
#define CEA_GP_AUX_TEMP1 7
#define CEA_GP_AUX_TEMP2 8
#define CEA_GP_ACCEL_PEDAL 9
#define CEA_GP_VBATT 10
#define CEA_GP_VVT_1I 11
#define CEA_GP_VVT_1E 12
#define CEA_GP_VVT_2I 13
#define CEA_GP_VVT_2E 14
#define CEA_GP_ETHANOL 15
#define CEA_GP_AUX_LIN1 16
#define CEA_GP_AUX_LIN2 17
#define CEA_GP_OUT1 18
#define CEA_GP_OUT2 19
#define CEA_GP_OUT3 20
#define CEA_GP_OUT4 21
#define CEA_GP_LUA1 22
#define CEA_GP_LUA2 23
#define CEA_GP_RPM 24
#define CEA_GP_GEAR 25
#define CEA_GP_BARO 26
#define CEA_GP_EGT1 27
#define CEA_GP_EGT2 28
#define CEA_GP_AUX_LIN3 29
#define CEA_GP_AUX_LIN4 30
#define CEA_GP_VSS 31
#define CEA_GP_OIL_PRESSURE 32
#define CEA_GP_OIL_TEMP 33
#define CEA_GP_FUEL_PRESSURE 34
#define CEA_GP_THROTTLE_RATIO 35

/* gppwm_channel (rusEFI integration/rusefi_config.txt). The tables are pointers into
   the tune: loadBins int16 x0.5, rpmBins int16 x1, table uint8 x0.5 (row = load). */
typedef struct cea_gp_cfg {
    p_u8 pin_assigned;                  /* pin != Unassigned */
    p_u8 duty_if_error;                 /* % */
    p_u16 pwm_frequency;                /* Hz, 0 = on/off mode */
    p_u8 on_above_duty, off_below_duty; /* % */
    p_u8 load_axis, rpm_axis;           /* gppwm_channel_e */
    const p_s16 *load_bins;             /* [8], x0.5 */
    const p_s16 *rpm_bins;              /* [8] */
    const p_u8 *table;                  /* [8][8], x0.5 */
} cea_gp_cfg;

typedef struct cea_gp_ch {
    int state;                          /* on/off hysteresis state */
    float result, x, y;                 /* GppwmResult */
    int pin;                            /* on/off mode pin level */
    float pwm_duty;                     /* 0..1 given to setSimplePwmDutyCycle */
} cea_gp_ch;
typedef struct cea_gp {
    cea_gp_ch ch[CEA_GP_CHANNELS];
    float out[CEA_GP_CHANNELS];         /* gppwmOutput */
} cea_gp;
void cea_gp_view(cea_gp_cfg *v, const struct ce_cfg *c, int k);   /* gppwm[k], k = 0..3 */
void cea_gp_init(cea_gp *g);
/* readGppwmChannel: axis values are in `axes[CEA_GP_AXES]`; Zero and GPPWM Output 1..4
   are supplied here */
cea_val cea_gp_read(const cea_gp *g, const cea_val *axes, int axis);
/* GppwmChannel::setOutput (PWM mode when pwm_frequency > 0). Returns the actual output. */
float cea_gp_set_output(cea_gp_ch *ch, const cea_gp_cfg *c, float result);
/* GppwmChannel::getOutput: result, x, y into *r (ch untouched) */
void cea_gp_get_output(const cea_gp *g, const cea_gp_cfg *c, const cea_val *axes,
                       cea_val board_override, cea_gp_ch *r);
/* GppwmChannel::update for channel `idx`; board_override is boardOverrideGppwm */
void cea_gp_update_channel(cea_gp *g, int idx, const cea_gp_cfg *c, const cea_val *axes,
                           cea_val board_override);
/* updateGppwm: all four channels (a channel without a pin is skipped, as in initGpPwm) */
void cea_gp_update(cea_gp *g, const cea_gp_cfg c[CEA_GP_CHANNELS], const cea_val *axes);

/* ================================================================ long term idle trim */
#define CEA_LTIT_N 8                    /* CLT_IDLE_TABLE_CLT_SIZE */
typedef struct cea_ltit_cfg {
    p_u8 enabled;
    p_u8 ema_alpha;                     /* ltitEmaAlpha 0..255 */
    p_u8 stable_rpm;                    /* ltitStableRpmThreshold */
    p_u8 stable_time;                   /* ltitStableTime, s */
    p_u8 correction_rate;               /* ltitCorrectionRate, %/s */
    p_u8 ign_on_delay;                  /* ltitIgnitionOnDelay, s */
    p_u8 ign_off_save_delay;            /* ltitIgnitionOffSaveDelay, s */
    float clamp_min, clamp_max;         /* ltitClampMin / Max, % */
    float integrator_threshold;         /* ltitIntegratorThreshold, % */
    const float *clt_bins;              /* cltIdleCorrBins, C (float in rusEFI): the tune's array */
    const p_u16 *table;                 /* ltitTable, x0.1 %: the tune's array */
} cea_ltit_cfg;
void cea_ltit_view(cea_ltit_cfg *v, const struct ce_cfg *c);
typedef struct cea_ltit {
    float helper[CEA_LTIT_N];           /* ltitTableHelper, % (float copy: 32 B) */
    int initialized, updated, stable_idle, pending_save, ign_state;
    cea_timer update_timer, stable_timer, off_timer;
} cea_ltit;
void  cea_ltit_init(cea_ltit *l);
int   cea_ltit_has_valid_data(const cea_ltit_cfg *c);
/* isValidConditionsForLearning */
int   cea_ltit_valid_conditions(const cea_ltit *l, const cea_ltit_cfg *c, float idle_integral,
                                p_u32 now_ms);
void  cea_ltit_load(cea_ltit *l, const cea_ltit_cfg *c);
/* getLtitFactor: multiplier (1.0 = none) */
float cea_ltit_factor(const cea_ltit *l, const cea_ltit_cfg *c, float clt);
/* idling: IdleController phase is Idling; closed_loop: isIdleClosedLoop; target_rpm: the
   closed-loop target for this CLT */
void  cea_ltit_update(cea_ltit *l, const cea_ltit_cfg *c, float rpm, int idling,
                      int closed_loop, float clt, float target_rpm, float idle_integral,
                      p_u32 now_ms);
void  cea_ltit_ignition(cea_ltit *l, int on, p_u32 now_ms);
/* checkIfShouldSave: returns 1 once, when the table is to be written to the tune;
   out[CEA_LTIT_N] gets the table, x0.1 % */
int   cea_ltit_check_save(cea_ltit *l, const cea_ltit_cfg *c, p_u16 *out, p_u32 now_ms);
void  cea_ltit_smooth(cea_ltit *l, const cea_ltit_cfg *c, float intensity);

/* ================================================================ VVT advanced mode */
#define CEA_VVT_ADV_DIST 9              /* VVT_ADV_DISTANCE_SIZE */
#define CEA_VVT_ADV_OILP 6              /* VVT_ADV_OILP_SIZE */
/* one cam type's curves (intake or exhaust) */
typedef struct cea_vvt_adv_cfg {
    p_u8 enabled;                       /* vvtAdvancedModeEnabled */
    /* pointers into the tune (all float in rusEFI: vvtAdvDistanceBins, vvtAdvPFactor*,
       vvtAdvOilPressureBins, vvtAdvDuty*): read in place (ce_tab). */
    const float *dist_bins, *pfactor;
    const float *oil_bins, *duty;
    p_s16 iterm_min, iterm_max;         /* vvtIntake_iTermMin ... */
} cea_vvt_adv_cfg;
typedef struct cea_vvt_adv {
    ce_fpid pid;
    cea_hyst target_hyst;
    float distance, target, output;
} cea_vvt_adv;
/* the view of one cam type's settings (which 0 = intake, 1 = exhaust): the curves are the tune's arrays; rusEFI's defaults (mode
   off, the distance axis -40..40, oil pressure 0..1000, zero curves, integral limits -1000 / 1000) are written by ce_p2_vvt_defaults */
void  cea_vvt_adv_view(cea_vvt_adv_cfg *v, const struct ce_cfg *c, int which);
void  cea_vvt_adv_init(cea_vvt_adv *v);
/* onConfigurationChange: forget the integral, the gate and the distance */
void  cea_vvt_adv_reset(cea_vvt_adv *v);
/* VvtController::getSetpoint's hysteresis gate (target near the rest position):
   returns 1 when control is allowed */
int   cea_vvt_adv_allow(cea_vvt_adv *v, const cea_vvt_adv_cfg *a, int inverted, float target);
/* VvtController::getClosedLoop, both modes; pid is auxPid[cam] */
float cea_vvt_adv_closed_loop(cea_vvt_adv *v, const cea_vvt_adv_cfg *a, const ce_fpid_cfg *pid,
                              int inverted, float target, float observation, float oil_pressure);

/* ================================================================ Harley ACR */
typedef struct cea_acr_cfg {
    p_u8 revolutions;                   /* acrRevolutions */
    p_u16 disable_phase;                /* acrDisablePhase, deg */
    p_u8 pin1_assigned, pin2_assigned;
} cea_acr_cfg;
void cea_acr_view(cea_acr_cfg *v, const struct ce_cfg *c);
typedef struct cea_acr_in {
    int engine_moved_recently;
    int phase_ok;                       /* getCurrentEnginePhase() valid */
    float phase;                        /* deg */
    int sync_counter;                   /* triggerState.getSynchronizationCounter() */
    int hold;                           /* custom_board_holdAcr */
    int board_state_set, board_state;   /* custom_board_getAcrState */
    int outputs_set, out1, out2;        /* custom_board_getAcrOutputs */
} cea_acr_in;
typedef struct cea_acr {
    int active;                         /* engineState.acrActive */
    int moved_recently;                 /* acrEngineMovedRecently */
    int pin1, pin2;
} cea_acr;
void cea_acr_init(cea_acr *a);
/* getAcrState */
int  cea_acr_state(const cea_acr_cfg *c, const cea_acr_in *in);
/* HarleyAcr::onSlowCallback */
void cea_acr_slow(cea_acr *a, const cea_acr_cfg *c, const cea_acr_in *in);

/* ================================================================ bench test */
/* bench_mode_e (BENCH_* from the TS menu) */
#define CEA_BENCH_MAIN_RELAY 0
#define CEA_BENCH_FUEL_PUMP 1
#define CEA_BENCH_STARTER_ENABLE 2
#define CEA_BENCH_STARTER_DISABLE 3
#define CEA_BENCH_FAN 4
#define CEA_BENCH_FAN2 5
#define CEA_BENCH_AC 6
#define CEA_BENCH_MIL 7
#define CEA_BENCH_IDLE 8
#define CEA_BENCH_HPFP 9
#define CEA_BENCH_GPPWM1 10
#define CEA_BENCH_GPPWM2 11
#define CEA_BENCH_GPPWM3 12
#define CEA_BENCH_GPPWM4 13
#define CEA_BENCH_IDLE2 14
#define CEA_BENCH_CANCEL 15
#define CEA_BENCH_VVT0 16
#define CEA_BENCH_VVT1 17
#define CEA_BENCH_VVT2 18
#define CEA_BENCH_VVT3 19
#define CEA_BENCH_AUX0 20
#define CEA_BENCH_AUX7 27
#define CEA_BENCH_HD_ACR 28
#define CEA_BENCH_HD_ACR2 29
#define CEA_BENCH_LTFT_RESET 30
#define CEA_BENCH_LTFT_APPLY 31
#define CEA_BENCH_LTFT_POKE 32
#define CEA_BENCH_LUA1 33
#define CEA_BENCH_LUA10 42
#define CEA_BENCH_BOOST 43
#define CEA_BENCH_SPEEDO 44
/* ts_command_e */
#define CEA_TS_UNUSED_0 0
#define CEA_TS_CLEAR_WARNINGS 17
#define CEA_TS_IGNITION 18
#define CEA_TS_INJECTOR 19
#define CEA_TS_X14 20
#define CEA_TS_WIDEBAND 21
#define CEA_TS_BENCH 22
#define CEA_TS_SOLENOID 25
#define CEA_TS_BOARD_ACTION 29
#define CEA_TS_SET_ENGINE_TYPE 30
#define CEA_TS_SET_DEFAULT_ENGINE 31
#define CEA_TS_LUA_OUTPUT 32
#define CEA_TS_WIDEBAND_SET_IDX_BY_ID 33
#define CEA_TS_WIDEBAND_PING_BY_ID 34
#define CEA_TS_WIDEBAND_FLASH_BY_ID 35
#define CEA_TS_STOP_ENGINE 36
#define CEA_TS_WIDEBAND_SET_SENS_BY_ID 37
#define CEA_TS_WIDEBAND_FLASH_BY_ID_FILE 38
#define CEA_TS_WIDEBAND_RESTART 39
#define CEA_TS_JUMP_DFU 0xBA            /* JUMP_DFU_COMMAND */
#define CEA_TS_REBOOT 0xBB              /* REBOOT_COMMAND */
/* what a request drives (the pin the bench thread toggles) */
#define CEA_BP_NONE 0
#define CEA_BP_INJECTOR 1       /* index = 1-based */
#define CEA_BP_COIL 2
#define CEA_BP_SOLENOID 3       /* TCU solenoid */
#define CEA_BP_LUA_OUT 4
#define CEA_BP_FAN 5
#define CEA_BP_FAN2 6
#define CEA_BP_MIL 7
#define CEA_BP_STARTER 8
#define CEA_BP_STARTER_DISABLE 9
#define CEA_BP_IDLE2 10
#define CEA_BP_FUEL_PUMP 11
#define CEA_BP_AC 12
#define CEA_BP_MAIN_RELAY 13
#define CEA_BP_HPFP 14
#define CEA_BP_BOOST 15
#define CEA_BP_VVT 16           /* index = 0-based cam */
#define CEA_BP_ACR 17           /* index 0 / 1 */
/* bench durations, ms (rusEFI generated header) */
#define CEA_BENCH_AC_MS 800.0f
#define CEA_BENCH_FAN_MS 2000.0f
#define CEA_BENCH_FUEL_PUMP_MS 3000.0f
#define CEA_BENCH_MAIN_RELAY_MS 1000.0f
#define CEA_BENCH_STARTER_MS 4000.0f
#define CEA_BENCH_VVT_MS 300.0f

typedef struct cea_bench_cfg {
    p_u16 on_time_x100;                 /* benchTestOnTime, autoscale 0.01 ms */
    p_u16 off_time_x10;                 /* benchTestOffTime, autoscale 0.1 ms */
    p_u32 count;                        /* benchTestCount */
    p_u8 cylinders;                     /* cylindersCount */
    p_u8 tcu_solenoids;                 /* TCU_SOLENOID_COUNT (6) */
    p_u8 lua_outputs;                   /* LUA_PWM_COUNT (8) */
    p_u16 speedo_freq;                  /* speedometerBenchTestFrequency */
} cea_bench_cfg;
void cea_bench_view(cea_bench_cfg *v, const struct ce_cfg *c);

typedef struct cea_bench_req {
    int pending;
    int pin;                            /* CEA_BP_* */
    int index;
    float on_ms, off_ms;
    p_u32 count;
    int swap;                           /* swapOnOff: main relay */
} cea_bench_req;

typedef struct cea_bench {
    cea_bench_req req;                  /* queued; cea_bench_take clears pending */
    int cancel;                         /* BENCH_CANCEL seen: isRunningBench = false */
    int lua_counters[10];
    unsigned warnings;                  /* "unexpected ..." warnings */
    int clear_warnings;                 /* TS_CLEAR_WARNINGS seen */
    int ltft_cmd;                       /* last CEA_BENCH_LTFT_* requested, 0 = none */
    int idle_bench;                     /* BENCH_IDLE requested */
    float speedo_bench_hz;              /* BENCH_SPEEDO requested (the configured frequency); -1 = none */
    unsigned x14_cmd;                   /* last TS_X14 index (the caller dispatches it) */
    int x14_pending;
    /* wideband requests (rusEFI: setWidebandOffset, setWidebandSensorType, pingWideband,
       requestWidebandUpdate, restartWideband; the CAN wideband code is the caller's). The
       caller takes it and clears wb_pending. wb_subsystem is the CEA_TS_WIDEBAND* command,
       wb_hw_index the target (0xff = broadcast; rusEFI maps index >> 8 >= 8 to 0xff, except
       for ping, which passes index >> 8 as is), wb_value the new CAN index / sensor type
       (low byte of the index; TS_WIDEBAND passes the low byte of the whole index), wb_file
       set for FLASH_BY_ID_FILE */
    int wb_pending;
    unsigned wb_subsystem, wb_hw_index, wb_value;
    int wb_file;
    /* JUMP_DFU_COMMAND and REBOOT_COMMAND: the platform jumps to the bootloader or resets
       (rusEFI does that under EFI_PROD_CODE only); the caller clears the flag when it acts */
    int dfu_pending, reboot_pending;
    unsigned board_action, set_engine_type;
    int stop_engine, set_default_engine;
    int dash_alive;                     /* DASH_ALIVE frames seen */
} cea_bench;
void cea_bench_init(cea_bench *b);
/* handleBenchCategory */
void cea_bench_category(cea_bench *b, const cea_bench_cfg *c, unsigned index);
/* executeTSCommand; engine_running = !rpmCalculator.isStopped */
void cea_bench_ts(cea_bench *b, const cea_bench_cfg *c, unsigned subsystem, unsigned index,
                  int engine_running);
/* takePendingBenchRequest: copies the request and clears pending; returns 1 when there was one */
int  cea_bench_take(cea_bench *b, cea_bench_req *out);
/* processCanEcuControl: bench_test_packet_ids_e 0x770000 + n */
#define CEA_CAN_BENCH_BASE 0x770000UL
#define CEA_CAN_BENCH_HEADER 0x66
#define CEA_CAN_USER_CONTROL_ID (CEA_CAN_BENCH_BASE + 0x0CUL)
#define CEA_CAN_DASH_ALIVE_ID (CEA_CAN_BENCH_BASE + 0x0FUL)
/* returns 1 when the frame was a bench user-control frame and was executed */
int  cea_bench_can(cea_bench *b, const cea_bench_cfg *c, p_u32 eid, const unsigned char data[8],
                   int engine_running);

/* ================================================================ run-time state of the actuator libraries */
/* Everything but the fans (which the engine runs itself, ce_engine.fanrt), in one object the platform instantiates and points
   ce_engine.act at (the channels, ce_p2_act_och). The RAM: docs/TUNE_LAYOUT.md, the actuators row. */
typedef struct cea_rt {
    cea_ac ac;
    cea_fp fp;
    cea_alt alt;
    cea_tach tach;
    cea_speedo speedo;
    cea_aux aux;
    cea_cel cel;
    cea_errset errs;
    cea_mil mil;
    cea_gp gp;
    cea_ltit ltit;
    cea_vvt_adv vvt[2];                 /* intake, exhaust */
    cea_acr acr;
    cea_bench bench;
} cea_rt;
void cea_rt_init(cea_rt *r);

P_END_DECLS

#endif /* CE_ACT_H */
