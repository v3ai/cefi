/* ce_sensp.h - sensor presets and sensor setup (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/init/sensor/{init_map,init_baro,init_thermistors,init_lambda,init_fluid_pressure,
 *     init_fuel_level,init_tps,init_flex,init_vehicle_speed_sensor,init_turbocharger_speed_sensor,
 *     init_input_shaft_speed_sensor,init_output_shaft_speed_sensor,init_aux,init_sensors}.cpp,
 *   controllers/sensors/{thermistors.cpp,sensor_checker.cpp,impl/ego.cpp,impl/map.cpp,tps.h,
 *     tps.cpp (decodeTpsSentValue, sentTpsDecode)}, hw_layer/drivers/sent/sent.cpp (the
 *     routing of a decoded frame to the sensors; the decoder itself is not here),
 *   controllers/algo/{engine_configuration.cpp,defaults/default_base_engine.cpp,
 *     engine_configuration_defaults.h} (the sensor defaults),
 *   hw_layer/adc/adc_subscription.cpp (the per-sensor divider and low-pass).
 *
 * ce_sensors is rusEFI's whole sensor layer in one struct: the registry (ce_sens.h) and every
 * sensor it registers at start-up. Its settings are a plain C struct, ce_scfg, filled with
 * rusEFI's defaults by ce_scfg_defaults(); nothing here reads cefi's tune page. The caller
 *   - fills ce_scfg (from the tune), calls ce_sensors_start();
 *   - every ADC sample calls ce_sensors_adc(type, volts, now): the divider and low-pass of
 *     rusEFI's AdcSubscription, then the converter;
 *   - feeds pulses to ce_sensors_vss_edge() and so on, the fast MAP average to
 *     ce_sensors_map_fast();
 *   - reads results with ce_sensor_get(&S->reg, CE_ST_...).
 * Not ported: SENT digital TPS (isDigitalTps1 / sentEtbType) and consumeObdSensors (an OBD
 * provider that replaces native TPS registration); rusEFI's TpsSmoothing.SentHasOneResolvedProvider
 * and ObdProviderIsNotReplaced are therefore not translated either.
 * Channel fields follow rusEFI: 0 = not used (EFI_ADC_NONE), anything else is a channel the
 * board maps to an ADC input. */
#ifndef CE_SENSP_H
#define CE_SENSP_H

#include "ce_sens.h"

P_BEGIN_DECLS

/* ---------------------------------------------------------------- MAP presets */
/* air_pressure_sensor_type_e */
#define CE_MT_CUSTOM              0
#define CE_MT_DENSO183            1
#define CE_MT_MPX4250             2
#define CE_MT_HONDA3BAR           3
#define CE_MT_DODGE_NEON_2003     4
#define CE_MT_SUBY_DENSO          5
#define CE_MT_GM_3_BAR            6
#define CE_MT_MPX4100             7
#define CE_MT_TOYOTA_89420_02010  8
#define CE_MT_MPX4250A            9
#define CE_MT_BOSCH_2_5          10
#define CE_MT_MAZDA_1_BAR        11
#define CE_MT_GM_2_BAR           12
#define CE_MT_GM_1_BAR           13
#define CE_MT_MPXH6400           14
#define CE_MT_MPXH6300           15
#define CE_MT_BOSCH_3_BAR        16
#define CE_MT_COUNT              17

/* air_pressure_sensor_config_s (+ the channel) */
typedef struct {
    p_u8 type;                 /* CE_MT_* */
    p_u8 ch;                   /* hwChannel, 0: none */
    float low_kpa, high_kpa;   /* lowValue, highValue: used by CE_MT_CUSTOM */
} ce_map_cfg;

/* getMapCfg: the two calibration points of a MAP type. v[0], kpa[0] is the low point.
   For CE_MT_CUSTOM the points are (low_v, cfg.low_kpa) and (high_v, cfg.high_kpa).
   Returns -1 for a type that does not exist (rusEFI: firmwareError, then all zero). */
int ce_map_preset(const ce_map_cfg *cfg, float low_v, float high_v, float v[2], float kpa[2]);

/* ---------------------------------------------------------------- EGO presets */
/* ego_sensor_e */
#define CE_ES_BPSX_D1         0
#define CE_ES_INNOVATE_MTX_L  1
#define CE_ES_14POINT7_FREE   2
#define CE_ES_PLX             4
#define CE_ES_CUSTOM          5
#define CE_ES_AEM             6

/* afr_sensor_s */
typedef struct {
    p_u8 ch, ch2;              /* hwChannel, hwChannel2 */
    float v1, afr1, v2, afr2;  /* v1, value1, v2, value2 */
} ce_afr_cfg;

/* initEgoSensor: fills v1/afr1/v2/afr2 of a known type; -1 for an unknown one (rusEFI:
   firmwareError). CE_ES_CUSTOM leaves them alone, as rusEFI's canned tunes do. */
int ce_ego_preset(ce_afr_cfg *a, int type);

/* ---------------------------------------------------------------- thermistor presets */
/* thermistors.cpp */
void ce_therm_set_at(ce_therm_cfg *c, float t_lo, float r_lo, float t_mid, float r_mid,
                     float t_hi, float r_hi);
void ce_therm_common_ntc_params(ce_therm_cfg *c);          /* setCommonNTCSensorParameters */
void ce_therm_common_ntc(ce_therm_cfg *c, float pullup);   /* setCommonNTCSensor */
void ce_therm_gm_clt(ce_therm_cfg *c);                     /* setGmCltSensor */
void ce_therm_dodge(ce_therm_cfg *c, float pullup);        /* setDodgeSensor */

/* ---------------------------------------------------------------- settings */
typedef struct {            /* ThermistorConf */
    ce_therm_cfg c;
    p_u8 ch;
    float supply_v;         /* pull-up supply of this input (a board override in rusEFI); 0: therm_supply_v */
} ce_therm_in;

typedef struct {            /* linear_sensor_s */
    p_u8 ch;
    float v1, val1, v2, val2;
} ce_lin_cfg;

typedef struct {            /* one TPS / pedal channel */
    p_u8 ch;
    float closed, open;     /* tpsMin/tpsMax (counts of 1/200 V) or pedal volts */
} ce_pos_in;

#define CE_SENS_AUX_N 8

typedef struct {
    /* analog input electrical */
    float adc_divider;             /* analogInputDividerCoefficient (volts at the sensor per volt at the MCU) */
    float therm_supply_v;          /* thermistor pull-up supply: board override, 5 */
    float adc_rate_hz;             /* SLOW_ADC_RATE, the rate ce_sensors_adc() is called per sensor */

    /* MAP, baro */
    ce_map_cfg map, baro;
    float map_low_v, map_high_v;   /* mapLowValueVoltage, mapHighValueVoltage (custom types) */
    float map_err_low, map_err_high;       /* mapErrorDetectionTooLow/High */
    p_u8 throttle_inlet_ch, compressor_discharge_ch;
    p_u8 use_fixed_baro_from_map;  /* useFixedBaroCorrFromMap */

    /* temperatures */
    ce_therm_in clt, iat, oil_temp, fuel_temp, ambient_temp, comp_disch_temp, aux_temp1, aux_temp2;
    p_u8 clt_linear, iat_linear, clt_pulldown, iat_pulldown;   /* useLinear*Sensor, *SensorPulldown */

    /* wideband */
    ce_afr_cfg afr;
    p_u8 afr_type;
    float ego_shift;               /* egoValueShift */
    float afr_alpha;               /* afrExpAverageAlpha */
    p_u8 can_wideband;             /* enableAemXSeries: a CAN provider owns Lambda1/2 */

    /* fluid pressures */
    ce_lin_cfg oil_pressure, fuel_low, fuel_high, ac_pressure, aux_linear[4];
    p_u8 injector_pressure_high;   /* injectorPressureType == IPT_High */

    /* fuel level */
    p_u8 fuel_level_ch;
    ce_fuel_level_cfg fuel_level;

    /* throttle and pedal */
    ce_pos_in tps1p, tps1s, tps2p, tps2s, pedp, peds;
    p_u8 use_ford_tps, use_ford_pps, allow_identical_pps;
    float tps_sec_max, pps_sec_max;        /* tpsSecondaryMaximum, ppsSecondaryMaximum */
    float etb_split;                       /* etbSplit, percent (0 or too large: 5) */
    float err_low, err_high;               /* tpsErrorDetectionTooLow/High */
    float tps_alpha, tps_reset_thr, tps_reset_ms;
    float pps_alpha;
    float func_pair_split;                 /* getFuncPairAllowedSplit(): 0.5 V */
    ce_pos_in wastegate;                   /* closed/open in volts */
    ce_pos_in idle_pos;                    /* idlePositionMin/Max in mV */

    /* digital */
    p_u8 vss_enabled;
    p_u8 vss_filter_recip;                 /* vssFilterReciprocal, 3..200 */
    float rev_per_km, vss_gear_ratio;      /* driveWheelRevPerKm, vssGearRatio */
    p_u8 vss_tooth_count;
    p_u8 turbo_enabled;
    float turbo_mult, turbo_filter;        /* turboSpeedSensorMultiplier, turbochargerFilter */
    p_u8 iss_enabled, iss_filter_recip, iss_teeth;     /* tcuInputSpeedSensor* */
    p_u8 oss_enabled, oss_filter_recip, oss_teeth;     /* outputShaftSpeedSensor* */
    p_u8 flex_enabled;
    p_u8 aux_analog[CE_SENS_AUX_N];     /* auxAnalogInputs channels */

    /* SENT digital sensors (tps.cpp, init_fluid_pressure.cpp), see ce_sensors_sent_frame() */
    p_u8 sent_etb_type;            /* sentEtbType, CE_SENT_ETB_*; 0: analog TPS1 */
    p_u8 sent_etb_input;           /* EtbSentInput: 0 none, 1 .. SENT input */
    p_u16 sent_tps_min, sent_tps_max;  /* customSentTpsMin/Max (SentEtbType CUSTOM) */
    p_u8 sent_fp_type;             /* FuelHighPressureSentType, CE_SENT_FP_*; 0: analog */
    p_u8 sent_fp_input;            /* FuelHighPressureSentInput: 0 none, 1 .. */
    /* consumeObdSensors: CLT, IAT, TPS and pedal come from another ECU over CAN (ce_rcan.h)
       so none of their analog inputs is set up */
    p_u8 consume_obd;
} ce_scfg;

/* SentEtbType, SentFuelHighPressureType */
#define CE_SENT_ETB_NONE    0
#define CE_SENT_ETB_GM1     1
#define CE_SENT_ETB_FORD1   2
#define CE_SENT_ETB_CUSTOM  3
#define CE_SENT_FP_NONE     0
#define CE_SENT_FP_GM       1

/* rusEFI's defaults for everything above */
void ce_scfg_defaults(ce_scfg *c);

/* ---------------------------------------------------------------- the sensors */
typedef struct {            /* LinearSensorUnit */
    ce_cv_lin f;
    ce_sens s;
    p_u8 ok;                       /* calibration accepted */
} ce_lsu;

typedef struct {            /* a thermistor or linear temperature sensor */
    ce_cv_lin lin;
    ce_cv_thermistor th;
    ce_sens s;
} ce_tsens;

typedef struct {            /* RedundantPair */
    ce_lsu *pri, *sec;
    ce_sens redund, ford;
} ce_rpair;

struct ce_sensors;

typedef struct {            /* the TPS smoothing proxy */
    struct ce_sensors *S;
    ce_smartavg avg;
} ce_tpsfilt;

typedef struct {            /* one AdcSubscription entry */
    p_u8 type;                     /* sensor type, CE_ST_Invalid: free */
    p_u8 ch;                       /* the channel it listens to */
    p_u8 touched;                  /* re-subscribed by the current start() */
    p_u8 updated;
    float volts_per_adc_volt;
    float sensor_volts;
    ce_biquad f;
} ce_asub;

#define CE_ASUBS 24

/* ---- the OBD codes of the sensor checker (rusEFI ObdCode values), 0 = none */
int ce_sens_obd_code(int type, int code);

typedef struct {
    int type, code, obd;
} ce_sfault;

typedef struct {            /* SensorChecker */
    p_u8 ign_on, should_work;
    p_u8 ign_seen, burn_seen;
    p_u32 ign_us, burn_us;
} ce_schk;

typedef struct ce_sensors {
    ce_sreg reg;
    ce_scfg *cfg;

    ce_asub subs[CE_ASUBS];

    /* MAP and baro */
    ce_cv_lin map_conv, baro_conv;
    ce_sens map_slow, map_fast, map_fast2, map, map2, baro, throttle_inlet, compressor_discharge;
    p_u8 baro_pending;
    p_u32 baro_timer_us;

    /* temperatures */
    ce_tsens clt, iat, oil_t, fuel_t, ambient_t, cdt, aux1, aux2;

    /* wideband */
    ce_sens lambda1, lambda2, smoothed1, smoothed2;
    ce_expavg avg1, avg2;

    /* fluid pressures */
    ce_cv_lin oil_f, fuel_low_f, fuel_high_f, ac_f, aux_lin_f[4];
    ce_sens oil_s, fuel_low_s, fuel_high_s, ac_s, aux_lin_s[4], injector_p;

    /* fuel level */
    ce_cv_fuel fuel_level_f;
    ce_sens fuel_level_s;

    /* throttle and pedal */
    ce_lsu tps1p, tps1s, tps2p, tps2s, pedp, peds, wastegate, idle_pos;
    ce_rpair tps1, tps2, ped;
    ce_sens tps1_filt, tps2_filt, pps_filt, driver_intent;
    ce_tpsfilt tps1_flt, tps2_flt;
    ce_expavg pps_avg;

    /* digital */
    ce_cv_vss vss_conv;
    ce_cv_turbo turbo_conv;
    ce_cv_shaft iss_conv, oss_conv;
    ce_freqsens vss, turbo, iss, oss;
    ce_flexsens flex;

    /* aux */
    ce_cv_ident ident;
    ce_sens aux_analog[CE_SENS_AUX_N];
    ce_sens lua_gauge[8];

    /* SENT: SentTps (a stored, redundant Tps1Unfiltered) and the GM high pressure line */
    ce_sens sent_tps;
    ce_cv_lin sent_fp_f;

    ce_schk chk;
    int config_errors;            /* firmwareError()s raised by start(): bad calibration etc. */
    const char *last_config_error;
} ce_sensors;

/* initNewSensors / reconfigureSensors: registers every sensor the settings enable.
   Settings errors (a thermistor that fails rusEFI's self test, TPS open/closed too close)
   count in S->config_errors and leave that sensor unregistered / unconfigured. Calling it
   again after stop() is the "burn" reconfiguration. cfg is kept (and etb_split repaired). */
void ce_sensors_start(ce_sensors *S, ce_scfg *cfg);
/* construct the sensor objects; once, before the first ce_sensors_start() */
void ce_sensors_init(ce_sensors *S);
/* stopSensors: unregister what start() registered (sensors other code registered stay) */
void ce_sensors_stop(ce_sensors *S);

/* the clock, every loop (ce_sreg_time) */
void ce_sensors_time(ce_sensors *S, p_u32 now_us);

/* AdcSubscription::UpdateSubscribers for one input: the raw MCU voltage of the input that
   feeds sensor type `type` (a no-op if that type has no subscription). */
void ce_sensors_adc(ce_sensors *S, int type, float mcu_volts, p_u32 now_us);
/* UpdateSubscribers: for every subscription calls read_volts(channel, ctx) (the raw MCU
   voltage of that ADC channel) and feeds it to ce_sensors_adc(); no need to know the layout */
void ce_sensors_adc_update(ce_sensors *S, float (*read_volts)(int ch, void *ctx), void *ctx,
                           p_u32 now_us);
/* the voltage a subscription last handed to its sensor (adc->sensorVolts), 0 if none */
float ce_sensors_adc_volts(const ce_sensors *S, int type);
/* getAfr(): AFR of the wideband analog input idx (1 or 2) from the MCU voltage; posts
   Lambda and SmoothedLambda. Returns the AFR (0 when the channel is not configured). */
float ce_sensors_afr(ce_sensors *S, int idx, float mcu_volts, p_u32 now_us);
/* the fast (cylinder-synchronous) MAP: the averaged sensor voltage (MapAverager::submit),
   converted like the slow one; bank 0 or 1 */
void ce_sensors_map_fast(ce_sensors *S, int bank, float volts, p_u32 now_us);
void ce_sensors_map_fast_invalidate(ce_sensors *S, int bank);
/* digital inputs */
void ce_sensors_vss_edge(ce_sensors *S, p_u32 now_us);
void ce_sensors_turbo_edge(ce_sensors *S, p_u32 now_us);
void ce_sensors_iss_edge(ce_sensors *S, p_u32 now_us);
void ce_sensors_oss_edge(ce_sensors *S, p_u32 now_us);
void ce_sensors_flex_edge(ce_sensors *S, p_u32 now_us, int level);

/* decodeTpsSentValue: throttle percent (not clamped) from SENT signal 0 for the configured
   SentEtbType (GM 0xE48 .. 0x1A0, Ford 250 .. 3560, custom: customSentTpsMin/Max) */
float ce_sent_tps_decode(const ce_scfg *cfg, float sig0);
/* sentTpsDecode + sentPressureDecode (what rusEFI's SENT decoder thread calls after every
   good frame of channel n, 0-based): sig0/sig1 are the signals of that frame, as
   sent_channel::GetSignals() returns them. Posts SentTps when sentEtbType is set and
   EtbSentInput is n + 1, and the high fuel pressure (the average of both signals) when
   FuelHighPressureSentInput is n + 1 and the type is GM. */
void ce_sensors_sent_frame(ce_sensors *S, int n, unsigned sig0, unsigned sig1, p_u32 now_us);

/* initMapDecoder / updateFixedBaroFromMap: call the update every slow callback (10 Hz or so) */
void ce_sensors_baro_init(ce_sensors *S, p_u32 now_us);
void ce_sensors_baro_update(ce_sensors *S, p_u32 now_us);

/* getThermistorResistance(): the last resistance of a thermistor chain, ohms; 0 for a
   linear/unconfigured sensor or a failed conversion */
float ce_sensors_therm_resistance(const ce_sensors *S, int type);

/* SensorChecker */
void ce_schk_init(ce_schk *c);
void ce_schk_ignition(ce_schk *c, int on, p_u32 now_us);
void ce_schk_burn(ce_schk *c, p_u32 now_us);          /* engine->configBurnTimer.reset() */
/* onSlowCallback: fills faults[] with up to max entries for the sensors that are present and
   invalid; returns the count (ce_schk_should_work() is analogSensorsShouldWork()) */
int  ce_schk_slow(ce_schk *c, const ce_sensors *S, p_u32 now_us, ce_sfault *faults, int max);
int  ce_schk_should_work(const ce_schk *c);

P_END_DECLS

#endif
