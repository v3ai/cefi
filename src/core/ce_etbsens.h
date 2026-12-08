/* ce_etbsens.h - throttle and pedal position sensors for the electronic throttle
 * (universal C): result type, linear conversion, redundant pairs (plain and Ford style),
 * calibration checks and smoothing.
 * Translated from rusEFI firmware/controllers/sensors/redundant_sensor.cpp/.h,
 * redundant_ford_tps.cpp/.h, controllers/sensors/converters/linear_func.cpp/.h,
 * controllers/sensors/tps_smoothing.h, util/math/exp_average.h and
 * init/sensor/init_tps.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * rusEFI keeps sensors in a global registry that functional sensors, the ADC and
 * the controllers share. Here the sensor chain is plain functions on values: the platform
 * reads the ADC volts (ce_res), calls these, and passes the results to the ETB controller
 * (ce_etb.h). */
#ifndef CE_ETBSENS_H
#define CE_ETBSENS_H

#include "port.h"

P_BEGIN_DECLS

/* rusEFI SensorResult: a value or an UnexpectedCode */
#define CE_SR_OK            0
#define CE_SR_UNKNOWN       1
#define CE_SR_TIMEOUT       2
#define CE_SR_LOW           3
#define CE_SR_HIGH          4
#define CE_SR_INCONSISTENT  5
#define CE_SR_CONFIGURATION 6

typedef struct ce_res {
    float v;          /* the value; 0 when not valid */
    p_bool ok;        /* rusEFI Valid */
    int code;         /* CE_SR_*, CE_SR_OK when ok */
} ce_res;

ce_res ce_res_val(float v);
ce_res ce_res_err(int code);

/* ---- LinearFunc ---- */
typedef struct ce_linf {
    float a, b;
    float min_out, max_out;
    float divide;     /* divideInput */
} ce_linf;

void   ce_linf_init(ce_linf *f, float divide_input);   /* a = 1, b = 0, limits 0 */
/* in1/in2 are divided by divide_input first */
void   ce_linf_configure(ce_linf *f, float in1, float out1, float in2, float out2,
                         float min_out, float max_out);
ce_res ce_linf_convert(const ce_linf *f, float in);

/* ---- RedundantSensor, RedundantFordTps ---- */
/* Average of the two when they agree within max_diff, else inconsistent. With
 * ignore_second the first passes through. */
ce_res ce_red_get(ce_res s1, ce_res s2, float max_diff, p_bool ignore_second);
/* Ford: sensor 2 is compressed into 0 .. secondary_max %. */
ce_res ce_red_ford_get(ce_res tps1, ce_res tps2, float max_diff, float secondary_max);

/* ---- init_tps.cpp ---- */
#define CE_TPS_PPS_TOO_LOW   (-10)    /* TPS_PPS_TOO_LOW_THRESHOLD */
#define CE_TPS_PPS_TOO_HIGH  110      /* TPS_PPS_TOO_HIGH_THRESHOLD */
#define CE_MAX_TPS_PPS_DISCREPANCY 5  /* MAX_TPS_PPS_DISCREPANCY (default etbSplit) */
/* TPS_TS_CONVERSION: the TPS calibration in the tune is in "10 bit ADC" counts of 5 mV */
#define CE_TPS_TS_CONVERSION (1.0f / 0.005f)
#define CE_PACK_MULT_VOLTAGE 1000.0f   /* the idle position sensor is in mV */
#define CE_POSITION_FULLY_OPEN 100.0f

/* convertVoltageTo10bitADC */
p_s32 ce_volts_to_adc10(float volts);

/* TpsConfig: one sensor's calibration */
typedef struct ce_tpscfg {
    p_bool has_channel;   /* isAdcChannelValid(channel) */
    float closed, open;   /* tune units (counts of 5 mV for TPS, volts for a pedal) */
    float min, max;       /* output limits, tpsErrorDetectionTooLow/High */
} ce_tpscfg;

/* LinearSensorUnit */
typedef struct ce_linunit {
    ce_linf f;
    p_bool present;       /* init() found a channel */
    p_bool cal_ok;        /* the calibration is usable */
} ce_linunit;

#define CE_TPSERR_NONE        0
#define CE_TPSERR_SPLIT       1   /* open/closed too close: firmwareError in rusEFI */
#define CE_TPSERR_IDENTICAL   2   /* one sensor wired to both inputs */

#define CE_FUNC_PAIR_SPLIT 0.5f   /* getFuncPairAllowedSplit() */

void ce_linunit_init(ce_linunit *u, float divide_input);
/* LinearSensorUnit::init: returns P_TRUE with a usable calibration; *err is a
 * CE_TPSERR_* (CE_TPSERR_SPLIT when the calibration is rejected). */
p_bool ce_linunit_setup(ce_linunit *u, const ce_tpscfg *cfg, int *err);
/* convert the ADC volts of the sensor; an invalid input or unit gives an error */
ce_res ce_linunit_get(const ce_linunit *u, ce_res volts);

/* RedundantPair: primary + secondary of a TPS or the pedal */
typedef struct ce_tpspair {
    ce_linunit pri, sec;
    p_bool configured;    /* the primary exists: the sensor is registered */
    p_bool has_second;
    p_bool is_ford;
    float max_diff;       /* the effective etbSplit */
    float secondary_max;  /* Ford: percent where the secondary tops out */
} ce_tpspair;

void ce_tpspair_init(ce_tpspair *p, float divide_input);
/* RedundantPair::init. etb_split is the tune's etbSplit; returns the effective value
 * (<= 0 or above CE_MAX_TPS_PPS_DISCREPANCY becomes CE_MAX_TPS_PPS_DISCREPANCY, rusEFI
 * writes it back to the tune). Returns a CE_TPSERR_* in *err. */
float ce_tpspair_setup(ce_tpspair *p, p_bool is_ford, float secondary_max,
                       const ce_tpscfg *primary, const ce_tpscfg *secondary,
                       p_bool allow_identical, float etb_split, int *err);
/* the unfiltered resolved position from the two ADC volts; *redundant is what
 * Sensor::isRedundant() tells */
ce_res ce_tpspair_get(const ce_tpspair *p, ce_res volts_pri, ce_res volts_sec,
                      p_bool *redundant);

/* ---- smoothing ---- */
typedef struct ce_expavg {
    float current;
    float alpha;          /* smoothingFactor */
} ce_expavg;

void  ce_expavg_reset(ce_expavg *a);            /* current 0, smoothing 0.5 */
void  ce_expavg_set_alpha(ce_expavg *a, float alpha);
float ce_expavg_average(ce_expavg *a, float v);
float ce_expavg_init_or_average(ce_expavg *a, float v);

/* SmartExpAverage (TPS) */
typedef struct ce_smartavg {
    ce_expavg avg;
    float last_raw;
    p_u32 last_us;
    p_bool has_prev;
} ce_smartavg;

void  ce_smartavg_reset(ce_smartavg *s);
float ce_smartavg_update(ce_smartavg *s, float value, float alpha, float reset_threshold,
                         float reset_time_ms, p_u32 now_us);
/* filterTps: the TPS smoothing on a result */
ce_res ce_tps_filter(ce_smartavg *s, ce_res raw, float alpha, float reset_threshold,
                     float reset_time_ms, p_u32 now_us);
/* the pedal smoothing (ppsFilterSensor's converter) */
ce_res ce_pps_filter(ce_expavg *a, ce_res raw, float alpha);

/* DriverThrottleIntent: the pedal if it has an ADC channel, else TPS 1 */
ce_res ce_driver_intent(p_bool pedal_channel_valid, ce_res pedal, ce_res tps1);

P_END_DECLS

#endif
