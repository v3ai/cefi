/* ce_sens.h - sensor framework: the sensor registry, converters and filters (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/sensors/core/sensor.{h,cpp}, stored_value_sensor.h,
 *   functional_sensor*.{h,cpp,hpp}, fallback_sensor.h, proxy_sensor.h,
 *   controllers/sensors/redundant_sensor.{h,cpp}, redundant_ford_tps.{h,cpp},
 *   sensor_type.h, converters/{linear,resistance,thermistor,identity,table}_func.*,
 *   func_chain.h, fuel_level_func.*, vehicle_speed_converter.h,
 *   turbocharger_speed_converter.h, input/output_shaft_speed_converter.h,
 *   flex_sensor.*, frequency_sensor.*, tps_smoothing.h, util/math/{biquad,exp_average}.*,
 *   libfirmware/util/src/rusefi_math.cpp (tanf_taylor).
 * The C++ classes become structs with function pointers; "inheritance" is a base struct
 * as the first member. Everything lives in caller-supplied storage (no heap, no globals):
 * one ce_sreg is the registry rusEFI keeps in a static array. Deviations from rusEFI
 * are marked "cefi:" in ce_sens.c.
 *
 * Time is p_u32 microseconds (the caller's clock), not rusEFI's 64-bit ticks. The caller
 * calls ce_sreg_time() every loop, which also latches timeouts, so a stale sensor does
 * not look valid again when the 32-bit clock wraps.
 *
 * Interrupt context: ce_sens_set_valid/ce_sens_post_raw, ce_freqsens_edge and
 * ce_flexsens_callback are meant to be called from edge/ADC interrupts with their own
 * timestamps; a timestamp ahead of the registry clock counts as fresh. Readers of plain
 * stored sensors (ce_sensor_get) may run anywhere, but a reader can see a torn {ok, v}
 * pair unless the platform copies the 8-byte result atomically. Readers of the filtered
 * proxies (Tps1, Tps2, AcceleratorPedal, DriverThrottleIntent) advance the smoothing
 * state on every resolved read, as rusEFI does, so call them from one context only.
 * ce_sreg_time (the latch) belongs to the main loop. A post landing inside its scan can
 * at worst be shown as Timeout until the next post (the latch writes the code and then
 * the ok flag, never the value). A value whose age reaches 2^31 us (35.8 min) without
 * ce_sreg_time having run in between reads as fresh again: call it every loop. */
#ifndef CE_SENS_H
#define CE_SENS_H

#include "port.h"

P_BEGIN_DECLS

/* ---------------------------------------------------------------- result */
/* rusEFI expected<float> and UnexpectedCode */
#define CE_SC_UNKNOWN       0
#define CE_SC_TIMEOUT       1    /* too much time has passed */
#define CE_SC_HIGH          2    /* the decoded value was impossibly high */
#define CE_SC_LOW           3    /* ... or low */
#define CE_SC_INCONSISTENT  4    /* several sources disagree */
#define CE_SC_CONFIG        5    /* unavailable due to configuration */

typedef struct {
    p_u8 ok;       /* rusEFI Valid */
    p_u8 code;     /* CE_SC_*, when not ok */
    float v;       /* rusEFI Value, when ok */
} ce_sres;

ce_sres ce_sres_val(float v);
ce_sres ce_sres_bad(int code);
float ce_sres_or(ce_sres r, float fallback);          /* value_or */

/* ---------------------------------------------------------------- sensor types */
/* rusEFI SensorType, same order (the numbers are the Lua/log indices) */
enum {
    CE_ST_Invalid,
    CE_ST_Clt,
    CE_ST_Iat,
    CE_ST_Rpm,
    CE_ST_Map,
    CE_ST_Maf,
    CE_ST_AmbientTemperature,
    CE_ST_OilPressure,
    CE_ST_OilTemperature,
    CE_ST_FuelPressureLow,
    CE_ST_FuelPressureHigh,
    CE_ST_FuelPressureInjector,
    CE_ST_FuelTemperature,
    CE_ST_Tps1,
    CE_ST_Tps1Primary,
    CE_ST_Tps1Secondary,
    CE_ST_Tps2,
    CE_ST_Tps2Primary,
    CE_ST_Tps2Secondary,
    CE_ST_AcceleratorPedalUnfiltered,
    CE_ST_AcceleratorPedal,
    CE_ST_AcceleratorPedalPrimary,
    CE_ST_AcceleratorPedalSecondary,
    CE_ST_DriverThrottleIntent,
    CE_ST_AuxTemp1,
    CE_ST_AuxTemp2,
    CE_ST_Lambda1,
    CE_ST_Lambda2,
    CE_ST_SmoothedLambda1,
    CE_ST_SmoothedLambda2,
    CE_ST_WastegatePosition,
    CE_ST_IdlePosition,
    CE_ST_FuelEthanolPercent,
    CE_ST_BatteryVoltage,
    CE_ST_BarometricPressure,
    CE_ST_FuelLevel,
    CE_ST_VehicleSpeed,
    CE_ST_WheelSlipRatio,
    CE_ST_TurbochargerSpeed,
    CE_ST_MapFast,
    CE_ST_MapSlow,
    CE_ST_InputShaftSpeed,
    CE_ST_EGT1,
    CE_ST_EGT2,
    CE_ST_EGT3,
    CE_ST_EGT4,
    CE_ST_EGT5,
    CE_ST_EGT6,
    CE_ST_EGT7,
    CE_ST_EGT8,
    CE_ST_Maf2,
    CE_ST_Map2,
    CE_ST_MapSlow2,
    CE_ST_MapFast2,
    CE_ST_CompressorDischargePressure,
    CE_ST_CompressorDischargeTemperature,
    CE_ST_ThrottleInletPressure,
    CE_ST_DetectedGear,
    CE_ST_RangeInput1,
    CE_ST_RangeInput2,
    CE_ST_RangeInput3,
    CE_ST_RangeInput4,
    CE_ST_RangeInput5,
    CE_ST_RangeInput6,
    CE_ST_AuxAnalog1,
    CE_ST_AuxAnalog2,
    CE_ST_AuxAnalog3,
    CE_ST_AuxAnalog4,
    CE_ST_AuxAnalog5,
    CE_ST_AuxAnalog6,
    CE_ST_AuxAnalog7,
    CE_ST_AuxAnalog8,
    CE_ST_LuaGauge1,
    CE_ST_LuaGauge2,
    CE_ST_LuaGauge3,
    CE_ST_LuaGauge4,
    CE_ST_LuaGauge5,
    CE_ST_LuaGauge6,
    CE_ST_LuaGauge7,
    CE_ST_LuaGauge8,
    CE_ST_IgnKeyVoltage,
    CE_ST_DashOverrideRpm,
    CE_ST_DashOverrideVehicleSpeed,
    CE_ST_DashOverrideClt,
    CE_ST_DashOverrideBatteryVoltage,
    CE_ST_AcPressure,
    CE_ST_AuxLinear1,
    CE_ST_AuxLinear2,
    CE_ST_AuxLinear3,
    CE_ST_AuxLinear4,
    CE_ST_AuxSpeed1,
    CE_ST_AuxSpeed2,
    CE_ST_OutputShaftSpeed,
    CE_ST_Tps1Unfiltered,
    CE_ST_Tps2Unfiltered,
    CE_ST_COUNT              /* PlaceholderLast */
};

const char *ce_sens_type_name(int type);
/* findSensorTypeByName: case-insensitive, CE_ST_Invalid when not found */
int ce_sens_find_type(const char *name);

/* ---------------------------------------------------------------- filters */
/* rusEFI Biquad */
typedef struct {
    float a0, a1, a2, b1, b2, z1, z2;
} ce_biquad;

void  ce_biquad_init(ce_biquad *q);                          /* pass-through */
void  ce_biquad_reset(ce_biquad *q);
/* configureLowpass with Q = 0.54 (rusEFI's default); 0 on success, -1 when the frequencies
   are not usable (rusEFI: criticalError; the filter is left unchanged) */
int   ce_biquad_lowpass(ce_biquad *q, float sampling_hz, float cutoff_hz);
float ce_biquad_filter(ce_biquad *q, float in);

/* rusEFI ExpAverage */
typedef struct {
    float current, alpha;
} ce_expavg;

void  ce_expavg_init(ce_expavg *e);                          /* reset() */
void  ce_expavg_alpha(ce_expavg *e, float a);                /* setSmoothingFactor */
float ce_expavg_init_or_avg(ce_expavg *e, float v);          /* initOrAverage */
float ce_expavg_avg(ce_expavg *e, float v);

/* rusEFI SmartExpAverage (tps_smoothing.h): exp. average that jumps on a fast transient */
typedef struct {
    ce_expavg avg;
    float last_raw;
    p_u32 last_us;
    p_u8 has_prev;
} ce_smartavg;

void  ce_smartavg_reset(ce_smartavg *s);
float ce_smartavg_update(ce_smartavg *s, float v, float alpha, float reset_thr, float reset_ms,
                         p_u32 now_us);

/* ---------------------------------------------------------------- converters */
struct ce_conv;
typedef ce_sres (*ce_conv_fn)(struct ce_conv *c, float in);

/* rusEFI SensorConverter. now_us is the time of the sample (set by the functional sensor
   before convert, for the converters that keep time: fuel level). */
typedef struct ce_conv {
    ce_conv_fn fn;
    p_u32 now_us;
} ce_conv;

ce_sres ce_conv_run(ce_conv *c, float in);

/* LinearFunc */
typedef struct {
    ce_conv base;
    float a, b, min_out, max_out, div_in;
} ce_cv_lin;

void ce_cv_lin_init(ce_cv_lin *c, float divide_input);      /* divide_input 1 for none */
void ce_cv_lin_cfg(ce_cv_lin *c, float in1, float out1, float in2, float out2, float min_out,
                   float max_out);

/* ResistanceFunc */
typedef struct {
    ce_conv base;
    float supply, pullup, last_res;
    p_u8 pulldown;
} ce_cv_res;

void ce_cv_res_init(ce_cv_res *c);
void ce_cv_res_cfg(ce_cv_res *c, float supply_v, float pullup_ohm, int is_pulldown);

/* thermistor_conf_s: three (temp, resistance) points and the bias resistor */
typedef struct {
    float temp_c[3];
    float res_ohm[3];
    float bias_ohm;
} ce_therm_cfg;

/* ThermistorFunc (Steinhart-Hart from three points) */
typedef struct {
    ce_conv base;
    float a, b, c;
} ce_cv_therm;

void ce_cv_therm_init(ce_cv_therm *c);
/* 0 on success; 3 when the points are unusable (equal resistances, 0 K); 1 / 2 when rusEFI's 10% / 90% self test fails ("Bad thermistor
   configuration at the left / right": criticalError); the coefficients are set anyway */
int  ce_cv_therm_cfg(ce_cv_therm *c, const ce_therm_cfg *cfg);

/* TableFunc: piecewise linear on float bins/values (clamped at the ends), values times scale */
typedef struct {
    ce_conv base;
    const float *bins, *vals;
    int n;
    float scale;
} ce_cv_table;

void ce_cv_table_init(ce_cv_table *c, const float *bins, const float *vals, int n, float scale);

/* IdentityFunction */
typedef struct {
    ce_conv base;
} ce_cv_ident;

void ce_cv_ident_init(ce_cv_ident *c);

/* FuncChain: up to 4 converters, each fed the previous one's result; the first failure ends it */
typedef struct {
    ce_conv base;
    ce_conv *stage[4];
    int n;
} ce_cv_chain;

void ce_cv_chain_init(ce_cv_chain *c);
int  ce_cv_chain_add(ce_cv_chain *c, ce_conv *stage);       /* 0 on success, -1 when full */

/* rusEFI thermistor_t = FuncChain<ResistanceFunc, ThermistorFunc> */
typedef struct {
    ce_cv_chain chain;
    ce_cv_res res;
    ce_cv_therm th;
} ce_cv_thermistor;

void ce_cv_thermistor_init(ce_cv_thermistor *c);

/* VehicleSpeedConverter: pulses/s to km/h */
typedef struct {
    ce_conv base;
    float rev_per_km, gear_ratio, tooth_count;
} ce_cv_vss;

void ce_cv_vss_init(ce_cv_vss *c);

/* TurbochargerSpeedConverter: Hz to rpm */
typedef struct {
    ce_conv base;
    float multiplier;
} ce_cv_turbo;

void ce_cv_turbo_init(ce_cv_turbo *c);

/* InputShaftSpeedConverter and OutputShaftSpeedConverter: Hz to rpm (zero teeth is
   CE_SC_CONFIG in both; rusEFI's input shaft converter divides by it) */
typedef struct {
    ce_conv base;
    float teeth;
} ce_cv_shaft;

void ce_cv_inshaft_init(ce_cv_shaft *c);
void ce_cv_outshaft_init(ce_cv_shaft *c);

/* FlexConverter: ethanol percent from the 50..150 Hz signal, low-passed */
typedef struct {
    ce_conv base;
    ce_biquad q;
} ce_cv_flex;

void ce_cv_flex_init(ce_cv_flex *c);

/* FuelLevelFunc. cfg is read on every conversion, as rusEFI reads engineConfiguration. */
typedef struct {
    float alpha;               /* fuelLevelAveragingAlpha; 0 or less: default 0.001 */
    float update_period_s;     /* fuelLevelUpdatePeriodSec, at least the default 0.1 */
    float low_v, high_v;       /* fuelLevelLow/HighThresholdVoltage */
    float bins[8];             /* fuelLevelBins, volts */
    float vals[8];             /* fuelLevelValues, percent */
} ce_fuel_level_cfg;

typedef struct {
    ce_conv base;
    const ce_fuel_level_cfg *cfg;
    float filtered;
    p_u32 timer_us;
    p_u8 has_value;
} ce_cv_fuel;

void ce_cv_fuel_init(ce_cv_fuel *c, const ce_fuel_level_cfg *cfg);

/* ---------------------------------------------------------------- sensors */
#define CE_SK_STORED     0     /* StoredValueSensor */
#define CE_SK_FUNC       1     /* FunctionalSensor: raw value through a converter */
#define CE_SK_PROXY      2     /* ProxySensor */
#define CE_SK_FALLBACK   3     /* FallbackSensor */
#define CE_SK_REDUNDANT  4     /* RedundantSensor */
#define CE_SK_FORD       5     /* RedundantFordTps */

typedef ce_sres (*ce_proxy_fn)(void *ctx, ce_sres in);

typedef struct ce_sens {
    p_u8 type;                 /* CE_ST_* */
    p_u8 kind;                 /* CE_SK_* */
    p_u8 has;                  /* rusEFI MockSensor::setHasSensor(): 1 */
    p_u8 redundant;            /* stored sensors: isRedundant() (rusEFI SentTps) */
    /* stored / functional */
    ce_sres result;
    p_u32 timeout_us;          /* 0: the value lasts forever */
    p_u32 last_us;
    float raw;
    ce_conv *conv;             /* functional: setFunction(); NULL: CE_SC_CONFIG */
    /* proxy, fallback, redundant */
    p_u8 src1, src2;           /* proxied / primary+fallback / first+second type */
    p_u8 ignore_second;        /* redundant: disable redundancy */
    float max_diff;            /* redundant, Ford: allowed difference */
    float sec_max;             /* Ford: where the secondary reaches 100% (secondaryMaximum) */
    ce_proxy_fn pfn;           /* proxy: result converter, NULL for pass-through */
    void *pctx;
} ce_sens;

typedef struct {
    ce_sens *s;
    float mock;
    p_u8 use_mock, mock_valid, mock_redundant;
} ce_sentry;

/* the registry (s_sensorRegistry plus the static state of Sensor) */
typedef struct {
    ce_sentry e[CE_ST_COUNT];
    p_u32 now_us;
    p_u8 inhibit_timeouts;     /* Sensor::inhibitTimeouts */
    int errors;                /* firmwareError() count: duplicate registration */
    const char *last_error;
} ce_sreg;

void ce_sreg_init(ce_sreg *r);                 /* empty registry, no mocks */
void ce_sreg_reset(ce_sreg *r);                /* Sensor::resetRegistry (mocks too, as rusEFI) */
/* the clock: call every loop. Latches timed-out stored values. */
void ce_sreg_time(ce_sreg *r, p_u32 now_us);
void ce_sreg_inhibit_timeouts(ce_sreg *r, int inhibit);

void ce_sens_init_stored(ce_sens *s, int type, p_u32 timeout_us);
void ce_sens_init_func(ce_sens *s, int type, p_u32 timeout_us, ce_conv *conv);
void ce_sens_init_proxy(ce_sens *s, int type, int proxied, ce_proxy_fn fn, void *ctx);
void ce_sens_init_fallback(ce_sens *s, int type, int primary, int fallback);
void ce_sens_init_redundant(ce_sens *s, int type, int first, int second);
void ce_sens_init_ford(ce_sens *s, int type, int first, int second);
void ce_sens_set_conv(ce_sens *s, ce_conv *conv);      /* FunctionalSensor::setFunction */
void ce_sens_redundant_cfg(ce_sens *s, float max_diff, int ignore_second);
void ce_sens_ford_cfg(ce_sens *s, float max_diff, float secondary_max);

/* Sensor::Register: 1 on success; 0 and r->errors++ when another sensor owns the type
   (registering the same sensor twice is fine) */
int  ce_sens_register(ce_sreg *r, ce_sens *s);
/* unregister(): only if s is the registered one */
void ce_sens_unregister(ce_sreg *r, ce_sens *s);

/* StoredValueSensor */
void ce_sens_set_valid(ce_sens *s, float v, p_u32 now_us);
void ce_sens_invalidate(ce_sens *s, int code);          /* CE_SC_UNKNOWN for plain invalidate() */
void ce_sens_set_timeout_ms(ce_sens *s, p_u32 ms);
/* FunctionalSensor::postRawValue */
void ce_sens_post_raw(ce_sens *s, float raw, p_u32 now_us);

/* the Sensor:: statics */
ce_sres ce_sensor_get(const ce_sreg *r, int type);
float   ce_sensor_or(const ce_sreg *r, int type, float fallback);        /* getOr */
float   ce_sensor_or_zero(const ce_sreg *r, int type);                   /* getOrZero */
float   ce_sensor_or_default(const ce_sreg *r, int type, float low, float dflt, float high);
float   ce_sensor_raw(const ce_sreg *r, int type);                       /* getRaw */
int     ce_sensor_redundant(const ce_sreg *r, int type);                 /* isRedundant */
int     ce_sensor_has(const ce_sreg *r, int type);                       /* hasSensor */
const ce_sens *ce_sensor_of_type(const ce_sreg *r, int type);            /* getSensorOfType */
void    ce_sensor_mock(ce_sreg *r, int type, float value, int mock_redundant);
void    ce_sensor_mock_invalid(ce_sreg *r, int type);
void    ce_sensor_mock_reset(ce_sreg *r, int type);
void    ce_sensor_mock_reset_all(ce_sreg *r);

/* ---------------------------------------------------------------- digital sensors */
/* FrequencySensor: a functional sensor fed by pulse edges; converter output is the value */
typedef struct {
    ce_sens s;
    ce_biquad q;
    p_u32 last_edge_us;
    p_u8 use_biquad;           /* rusEFI useBiQuad, 1 */
    p_u8 active;               /* initIfValid succeeded */
    p_u32 events;              /* eventCounter (wraps) */
    p_u8 has_edge;             /* an edge was seen since init */
} ce_freqsens;

void ce_freqsens_init(ce_freqsens *f, int type, p_u32 timeout_us);
/* initIfValid after the pin check: filterParameter is clamped as rusEFI does; 0 on success */
int  ce_freqsens_start(ce_freqsens *f, ce_sreg *r, ce_conv *conv, float filter_param);
void ce_freqsens_stop(ce_freqsens *f);                     /* deInit: the sensor stays registered, as in rusEFI */
void ce_freqsens_edge(ce_freqsens *f, p_u32 now_us);       /* onEdge */

/* FlexSensor: ethanol percent (frequency) and fuel temperature (pulse width) */
typedef struct {
    ce_sens ethanol;           /* CE_ST_FuelEthanolPercent */
    ce_sens fuel_temp;         /* CE_ST_FuelTemperature */
    ce_cv_flex conv;
    ce_biquad temp_filter;
    p_u32 freq_us, pulse_us;
    p_u8 got_rising;
    p_u32 low_cb, cb;          /* lowFlexCallbackCounter, flexCallbackCounter */
    float frequency, pulse_width_us;
    p_u32 warn_low, warn_high; /* "flex low" / "flex high" warnings raised (rusEFI warning()) */
} ce_flexsens;

void ce_flexsens_init(ce_flexsens *f, p_u32 timeout_us);
void ce_flexsens_register(ce_flexsens *f, ce_sreg *r, int with_temp_sensor);
void ce_flexsens_unregister(ce_flexsens *f, ce_sreg *r);
void ce_flexsens_callback(ce_flexsens *f, p_u32 now_us, int value);

P_END_DECLS

#endif
