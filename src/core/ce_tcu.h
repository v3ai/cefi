/* ce_tcu.h - transmission control: gear controllers, transmission controllers, range
 * selector inputs, button shift and the shaft speed sensors (universal C).
 * Translated from rusEFI firmware/controllers/tcu/{tcu,simple_tcu,tc_4,tc_4l6x,
 * gear_controller,gc_generic,gc_auto,buttonshift}.{h,cpp} and tcu_controller.txt,
 * hw_layer/debounce.{h,cpp}, init/sensor/{init_range,init_input_shaft_speed_sensor,
 * init_output_shaft_speed_sensor}.cpp, controllers/sensors/frequency_sensor.cpp,
 * controllers/sensors/converters/{resistance_func,input_shaft_speed_converter,
 * output_shaft_speed_converter}.{h,cpp}, util/math/biquad.cpp,
 * libfirmware/util/{src/rusefi_math.cpp (tanf_taylor),include/rusefi/interpolation.h,
 * src/timer.cpp} and config/engines/... configureTcu4R70W (tc_4.cpp) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Library, not wired to the engine: it takes its settings from a ce_tcu_cfg, which
 * reads the tune's tables in place (pointers, no copies; the layout of the tune is
 * not the library's business: ce_tcu_bind() builds a cfg over the flat ce_tcu_tune
 * struct that holds rusEFI's defaults and that the tests use, and a tune page would
 * fill the pointers itself). Inputs come in a ce_tcu_in, outputs go out in a ce_tcu:
 * the platform maps ce_tcu.sol[] / tcc_onoff / the three PWM duties to pins.
 * Call ce_tcu_update() at 20 Hz, every 50 ms (rusEFI: doPeriodicSlowCallback at
 * SLOW_CALLBACK_RATE = 20 Hz, main_loop.h; the gear controllers are polled there). The rate
 * matters: the automatic and generic controllers step one gear per update, so 20 Hz makes
 * 1->4 take 150 ms and holds the intermediate solenoid/pressure patterns for 50 ms each; a
 * faster call (cefi deviation, not recommended) cascades through them in a few ms. The
 * ISS/OSS edge handling is interrupt driven at any update rate.
 *
 * Gears are rusEFI's gear_e: -1 reverse, 0 neutral, 1..8. Time is p_u32 microseconds.
 * Speeds are km/h (the tune stores them in km/h; the TunerStudio mph display is a
 * view). */
#ifndef CE_TCU_H
#define CE_TCU_H

#include "port.h"

P_BEGIN_DECLS

#define CE_TCU_SOLENOIDS    6      /* TCU_SOLENOID_COUNT */
#define CE_TCU_GEARS        10     /* TCU_GEAR_COUNT: reverse, neutral, 1..8 */
#define CE_TCU_WIDTH        8      /* TCU_TABLE_WIDTH */
#define CE_TCU_RANGE_INPUTS 6      /* RANGE_INPUT_COUNT */
#define CE_TCU_RANGES       11     /* TCU_RANGE_COUNT */

/* gear_e */
#define CE_GEAR_REVERSE (-1)
#define CE_GEAR_NEUTRAL 0
#define CE_GEAR_1 1
#define CE_GEAR_2 2
#define CE_GEAR_3 3
#define CE_GEAR_4 4

/* GearControllerMode */
#define CE_TCU_GC_NONE     0
#define CE_TCU_GC_BUTTON   1
#define CE_TCU_GC_AUTO     2
#define CE_TCU_GC_GENERIC  3
/* TransmissionControllerMode */
#define CE_TCU_TC_NONE     0
#define CE_TCU_TC_SIMPLE   1
#define CE_TCU_TC_GENERIC4 2
#define CE_TCU_TC_GM4L6X   3

/* SelectedGear (the range selector); also the 1-based index of the range's state table */
#define CE_SG_INVALID      0
#define CE_SG_MANUAL_PLUS  1
#define CE_SG_MANUAL_MINUS 2
#define CE_SG_PARK         3
#define CE_SG_REVERSE      4
#define CE_SG_NEUTRAL      5
#define CE_SG_DRIVE        6
#define CE_SG_MANUAL       7
#define CE_SG_MANUAL3      8
#define CE_SG_MANUAL2      9
#define CE_SG_MANUAL1      10
#define CE_SG_LOW          11

/* pin_input_mode_e: PI_PULLUP means the switch pulls the pin low */
#define CE_TCU_PI_PULLUP   1

/* Indexes into ce_tcu_cfg.pc_vals (the line pressure tables) */
#define CE_PC_R   0
#define CE_PC_N   1
#define CE_PC_1   2
#define CE_PC_2   3
#define CE_PC_3   4
#define CE_PC_4   5
#define CE_PC_12  6
#define CE_PC_23  7
#define CE_PC_34  8
#define CE_PC_21  9
#define CE_PC_32  10
#define CE_PC_43  11
/* Indexes into ce_tcu_cfg.shift_speed */
#define CE_SS_12  0
#define CE_SS_23  1
#define CE_SS_34  2
#define CE_SS_21  3
#define CE_SS_32  4
#define CE_SS_43  5

/* ------------------------------------------------------------------ settings */

/* The settings the library reads. Scalars are by value (a handful of bytes, refreshed
   from the tune when it changes); tables are read in place. In rusEFI's names in the
   comments. A pin of 0 is unassigned. */
typedef struct ce_tcu_cfg {
    p_u8  enabled;                 /* tcuEnabled */
    p_u8  gear_mode;               /* gearControllerMode */
    p_u8  trans_mode;              /* transmissionControllerMode */
    p_u8  up_pin, up_mode;         /* tcuUpshiftButtonPin, ...Mode */
    p_u8  down_pin, down_mode;     /* tcuDownshiftButtonPin, ...Mode */
    p_u8  range_pin[CE_TCU_RANGE_INPUTS];   /* tcu_rangeInput */
    p_u8  range_mode[CE_TCU_RANGE_INPUTS];  /* tcu_rangeInputMode */
    p_u8  range_adc[CE_TCU_RANGE_INPUTS];   /* tcu_rangeAnalogInput, 0 = none */
    float range_bias_ohm;          /* tcu_rangeSensorBiasResistor */
    p_u8  range_pulldown;          /* tcu_rangeSensorPulldown */
    p_u8  iss_teeth, iss_filter;   /* tcuInputSpeedSensorTeeth, issFilterReciprocal */
    p_u8  oss_teeth, oss_filter;   /* outputShaftSpeedSensorTeeth, ossFilterReciprocal */
    float shift_time_ms;           /* tcu_shiftTime */
    const p_u8 *sol_table;         /* tcuSolenoidTable [CE_TCU_SOLENOIDS][CE_TCU_GEARS] */
    const p_u8 *pc_bins;           /* tcu_pcAirmassBins [8], stored value x 5 */
    const p_u8 *pc_vals[12];       /* tcu_pcValsR .. tcu_pcVals43 [8], CE_PC_* */
    const p_u8 *tcc_tps_bins;      /* tcu_tccTpsBins [8] */
    const p_u8 *tcc_lock;          /* tcu_tccLockSpeed [8] */
    const p_u8 *tcc_unlock;        /* tcu_tccUnlockSpeed [8] */
    const p_u8 *s32_bins;          /* tcu_32SpeedBins [8] */
    const p_u8 *s32_vals;          /* tcu_32Vals [8] */
    const p_u8 *shift_tps_bins;    /* tcu_shiftTpsBins [8] */
    const p_u8 *shift_speed[6];    /* tcu_shiftSpeed12 .. 43 [8], CE_SS_* */
    const float *range[CE_TCU_RANGES + 1];  /* tcu_rangePlus .. tcu_rangeLow
        [CE_TCU_RANGE_INPUTS], at index CE_SG_* (1..11; [0] unused) */
} ce_tcu_cfg;

/* Flat storage of the same settings, in rusEFI's names: rusEFI's defaults
   (ce_tcu_defaults), its 4R70W preset (ce_tcu_defaults_4r70w) and the tests use it. */
typedef struct ce_tcu_tune {
    p_u8  enabled, gear_mode, trans_mode;
    p_u8  solenoid[CE_TCU_SOLENOIDS];           /* tcu_solenoid */
    p_u8  solenoid_mode[CE_TCU_SOLENOIDS];      /* tcu_solenoid_mode */
    p_u8  tcc_onoff_pin, tcc_onoff_mode;        /* tcu_tcc_onoff_solenoid, _mode */
    p_u8  tcc_pwm_pin, tcc_pwm_mode;            /* tcu_tcc_pwm_solenoid, _mode */
    p_u16 tcc_pwm_freq;                         /* tcu_tcc_pwm_solenoid_freq */
    p_u8  pc_pin, pc_mode;                      /* tcu_pc_solenoid_pin, _mode */
    p_u16 pc_freq;                              /* tcu_pc_solenoid_freq */
    p_u8  s32_pin, s32_mode;                    /* tcu_32_solenoid_pin, _mode */
    p_u16 s32_freq;                             /* tcu_32_solenoid_freq */
    p_u8  up_pin, up_mode, down_pin, down_mode;
    p_u8  range_pin[CE_TCU_RANGE_INPUTS];
    p_u8  range_mode[CE_TCU_RANGE_INPUTS];
    p_u8  range_adc[CE_TCU_RANGE_INPUTS];
    float range_bias_ohm;
    p_u8  range_pulldown;
    p_u8  iss_pin, iss_teeth, iss_filter;
    p_u8  oss_pin, oss_teeth, oss_filter;
    float shift_time_ms;
    p_u8  sol_table[CE_TCU_SOLENOIDS * CE_TCU_GEARS];
    p_u8  pc_bins[CE_TCU_WIDTH];
    p_u8  pc_vals[12][CE_TCU_WIDTH];
    p_u8  tcc_tps_bins[8], tcc_lock[8], tcc_unlock[8];
    p_u8  s32_bins[8], s32_vals[8];
    p_u8  shift_tps_bins[CE_TCU_WIDTH];
    p_u8  shift_speed[6][CE_TCU_WIDTH];
    float range[CE_TCU_RANGES + 1][CE_TCU_RANGE_INPUTS];   /* [0] unused */
} ce_tcu_tune;

/* rusEFI's defaults (everything off or zero, the shaft sensors' filters and teeth as
   default_base_engine.cpp sets them) */
void ce_tcu_defaults(ce_tcu_tune *t);
/* configureTcu4R70W() on top of the defaults. rusEFI's pins are the Proteus's; here
   they are placeholder ids 1.. (a board maps its own). */
void ce_tcu_defaults_4r70w(ce_tcu_tune *t);
/* point a cfg at a tune (scalars copied, tables not) */
void ce_tcu_bind(ce_tcu_cfg *c, const ce_tcu_tune *t);

/* ------------------------------------------------------------------ run time */

typedef struct ce_tcu_timer {          /* rusEFI Timer: new = long ago */
    p_u32 last;
    int set;
} ce_tcu_timer;

typedef struct ce_tcu_deb {            /* ButtonDebounce */
    ce_tcu_timer last;
    int stored;
} ce_tcu_deb;

typedef struct ce_tcu_in {
    p_u32 now_us;
    int   up_raw, down_raw;                  /* button pin levels (1 = high) */
    int   range_raw[CE_TCU_RANGE_INPUTS];    /* digital range pin levels */
    float range_ohms[CE_TCU_RANGE_INPUTS];   /* analog range sensors (ce_tcu_range_ohms),
                                                0 when not valid (Sensor::getOrZero) */
    int   vss_ok;      float vss;            /* vehicle speed, km/h */
    int   tps_ok;      float tps;            /* DriverThrottleIntent, % */
    int   iss_ok;      float iss_rpm;        /* InputShaftSpeed */
    int   rpm_ok;      float rpm;            /* engine speed */
    int   detected_ok; float detected_gear;  /* DetectedGear */
    float airflow;                           /* engineState.airflowEstimate, kg/h */
} ce_tcu_in;

typedef struct ce_tcu {
    /* gear controller */
    int gc_mode;                   /* the controller running: CE_TCU_GC_*, -1 = none yet */
    int desired;                   /* desiredGear */
    int last_range;                /* GenericGearController::lastRange */
    ce_tcu_timer range_timer;      /* GenericGearController::shiftTimer */
    ce_tcu_deb up, down;
    /* transmission controller */
    int tc_mode;                   /* the controller running, -1 = none yet */
    int current_gear;
    ce_tcu_timer shift_timer;      /* m_shiftTimer */
    int shift_timing;              /* m_shiftTime */
    int shift_timing_gear;
    int shifting_from;
    /* outputs */
    int  sol[CE_TCU_SOLENOIDS];    /* shift solenoid levels */
    int  tcc_onoff;                /* tcuTccOnoffSolenoid level */
    float pc_duty;                 /* line pressure PWM duty, 0..1 */
    float tcc_pwm_duty;            /* TCC PWM duty (rusEFI never sets it: always 0) */
    float s32_duty;                /* 3-2 shift solenoid PWM duty, clamped to 0..1 */
    p_u8  pins_dirty;              /* a controller was (re)started: the platform
                                      re-reads the pin settings, then clears it */
    /* tcu_controller_s and the output channel tcuDesiredGear */
    int   gauge_gear;              /* tcuCurrentGear */
    float tc_ratio;                /* tcRatio (the channel stores it x 100, U16) */
    float last_shift_time;         /* lastShiftTime, s */
    int   pressure_duty;           /* pressureControlDuty, % */
    int   tc_duty;                 /* torqueConverterDuty, % */
    int   is_shifting;             /* isShifting */
    int   desired_gear;            /* tcuDesiredGear */
    int   dbg[5];                  /* DBG_TCU debugIntField1..5 */
} ce_tcu;

void ce_tcu_init(ce_tcu *t);
/* One pass of the controllers (rusEFI: once per 20 Hz slow callback, only while
   tcuEnabled and a gear controller mode is set). */
void ce_tcu_update(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in);

/* Range sensor: volts from the pin to ohms through the bias resistor (ResistanceFunc,
   5 V supply). Returns 0 and *ohms = 0 for a short (under 0.05 V) or open circuit
   (over 98 % of 5 V); the platform feeds in.range_ohms with *ohms.
   Integration (rusEFI init_range): `volts` is the sensor voltage, i.e. the pin voltage
   scaled by the board's analog divider; rusEFI subscribes the ADC channel with a 10 Hz
   low-pass filter and the sensor has a 50 ms timeout (no fresh sample: invalid, so
   in.range_ohms must be reported invalid and the selector keeps its last range). */
int ce_tcu_range_ohms(const ce_tcu_cfg *c, float volts, float *ohms);

/* ------------------------------------------------------------------ shaft speed */

/* InputShaftSpeed / OutputShaftSpeed: FrequencySensor (edge to frequency, a low-pass
   biquad) and the converter to rpm. Call ce_tcu_shaft_edge() from the pin interrupt. */
typedef struct ce_tcu_shaft {
    float a0, a1, a2, b1, b2, z1, z2;
    float rpm;
    float teeth;
    p_u32 last_edge, stamp;
    p_u32 edges;                   /* FrequencySensor::eventCounter (issEdgeCounter) */
    int   has_edge, has_value;
} ce_tcu_shaft;

/* filter_reciprocal as the tune stores it (below 3 or above 200 gives 3). Rewrites the
   state the edge handler updates: call it with the edge interrupt disabled. */
void ce_tcu_shaft_config(ce_tcu_shaft *s, p_u8 teeth, p_u8 filter_reciprocal);
void ce_tcu_shaft_edge(ce_tcu_shaft *s, p_u32 now_us);
/* 1 and *rpm if an edge came within the last 500 ms and the teeth count is set */
int ce_tcu_shaft_rpm(const ce_tcu_shaft *s, p_u32 now_us, float *rpm);

/* Main loop, with the edge interrupt disabled (irq_disable): drops the old value after
   500 ms without an edge so that the 32-bit clock wrap cannot make it valid again. */
void ce_tcu_shaft_age(ce_tcu_shaft *s, p_u32 now_us);

P_END_DECLS

#endif /* CE_TCU_H */
