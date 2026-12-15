/* ce_p2_sens.c - tune page 2, area "sensors": the rusEFI sensor layer (ce_sens.c, ce_sensp.c)
 * wired to the tune and to the engine's main loop.
 *
 * Off by default (sens_en = 0): the engine then reads its sensors exactly as before and this
 * file does nothing. With sens_en on, every sensor whose ADC channel is set is registered in
 * the library and fed every main-loop pass from the same ADC counts the engine uses (channel n
 * is the engine's analog input n, ce_engine.h CE_AN_*: 1 VBAT, 2 VIGN, 3 TPS, 4 MAP, 5 CLT, 6 IAT,
 * 7 AFR, 8 AUX1, 9 AUX2, 10 AUX3; 0 is "not used"; use 3 - 10 for sensors, 1 and 2 have their
 * own divider). The readings are in the output channels (sens_*), and the sens_use_* switches
 * let the library's MAP, CLT, IAT, TPS, lambda and vehicle speed replace the engine's own
 * while the library has a valid reading (otherwise the engine's own stays). */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_canio.h"
#include "ce_fmath.h"
/* the libraries index their tables with compile-time sizes: the tune's must be the same */
#define NELEM(f) (sizeof(((const ce_cfg *)0)->f) / sizeof(((const ce_cfg *)0)->f[0]))
P_STATIC_ASSERT(NELEM(map_samplingAngleBins) == CE_MAPAVG_TAB, mapavg_angle_bins);
P_STATIC_ASSERT(NELEM(map_samplingAngle) == CE_MAPAVG_TAB, mapavg_angle);
P_STATIC_ASSERT(NELEM(map_samplingWindowBins) == CE_MAPAVG_TAB, mapavg_window_bins);
P_STATIC_ASSERT(NELEM(map_samplingWindow) == CE_MAPAVG_TAB, mapavg_window);
P_STATIC_ASSERT(NELEM(gearRatio) == CE_GEAR_MAX, gear_table);


/* the tune -> the library's settings (generated list: field names are rusEFI's) */
void ce_p2_sens_scfg(const ce_cfg *c, ce_scfg *s)
{
    s->adc_divider = (float)c->an_div * 0.001f;     /* the board's divider is the engine's */
    s->adc_rate_hz = 1000.0f;                       /* the main loop runs every millisecond */
    s->vss_enabled = (p_u8)CE_B(c, sens_vss_en);
    /* the shaft speed sensors of the transmission control (tcu area): a pin selects the sensor, the rest is rusEFI's */
    s->iss_enabled = c->tcuInputSpeedSensorPin != 0u;
    s->iss_teeth = c->tcuInputSpeedSensorTeeth;
    s->iss_filter_recip = c->issFilterReciprocal;
    s->oss_enabled = c->outputShaftSpeedSensorPin != 0u;
    s->oss_teeth = c->outputShaftSpeedSensorTeeth;
    s->oss_filter_recip = c->ossFilterReciprocal;
    s->map.type = (p_u8)c->map_sensor_type;
    s->map.ch = (p_u8)c->map_sensor_hwChannel;
    s->map.low_kpa = c->map_sensor_lowValue;
    s->map.high_kpa = c->map_sensor_highValue;
    s->map_low_v = c->mapLowValueVoltage;
    s->map_high_v = c->mapHighValueVoltage;
    s->map_err_low = c->mapErrorDetectionTooLow;
    s->map_err_high = c->mapErrorDetectionTooHigh;
    s->baro.type = (p_u8)c->baroSensor_type;
    s->baro.ch = (p_u8)c->baroSensor_hwChannel;
    s->baro.low_kpa = c->baroSensor_lowValue;
    s->baro.high_kpa = c->baroSensor_highValue;
    s->throttle_inlet_ch = (p_u8)c->throttleInletPressureChannel;
    s->compressor_discharge_ch = (p_u8)c->compressorDischargePressureChannel;
    s->use_fixed_baro_from_map = (p_u8)CE_B(c, useFixedBaroCorrFromMap);
    s->clt_linear = (p_u8)CE_B(c, useLinearCltSensor);
    s->iat_linear = (p_u8)CE_B(c, useLinearIatSensor);
    s->clt_pulldown = (p_u8)CE_B(c, cltSensorPulldown);
    s->iat_pulldown = (p_u8)CE_B(c, iatSensorPulldown);
    s->clt.c.temp_c[0] = c->clt_tempC_1;
    s->clt.c.temp_c[1] = c->clt_tempC_2;
    s->clt.c.temp_c[2] = c->clt_tempC_3;
    s->clt.c.res_ohm[0] = c->clt_resistance_1;
    s->clt.c.res_ohm[1] = c->clt_resistance_2;
    s->clt.c.res_ohm[2] = c->clt_resistance_3;
    s->clt.c.bias_ohm = c->clt_bias_resistor;
    s->clt.ch = (p_u8)c->clt_adcChannel;
    s->iat.c.temp_c[0] = c->iat_tempC_1;
    s->iat.c.temp_c[1] = c->iat_tempC_2;
    s->iat.c.temp_c[2] = c->iat_tempC_3;
    s->iat.c.res_ohm[0] = c->iat_resistance_1;
    s->iat.c.res_ohm[1] = c->iat_resistance_2;
    s->iat.c.res_ohm[2] = c->iat_resistance_3;
    s->iat.c.bias_ohm = c->iat_bias_resistor;
    s->iat.ch = (p_u8)c->iat_adcChannel;
    s->oil_temp.c.temp_c[0] = c->oilTempSensor_tempC_1;
    s->oil_temp.c.temp_c[1] = c->oilTempSensor_tempC_2;
    s->oil_temp.c.temp_c[2] = c->oilTempSensor_tempC_3;
    s->oil_temp.c.res_ohm[0] = c->oilTempSensor_resistance_1;
    s->oil_temp.c.res_ohm[1] = c->oilTempSensor_resistance_2;
    s->oil_temp.c.res_ohm[2] = c->oilTempSensor_resistance_3;
    s->oil_temp.c.bias_ohm = c->oilTempSensor_bias_resistor;
    s->oil_temp.ch = (p_u8)c->oilTempSensor_adcChannel;
    s->fuel_temp.c.temp_c[0] = c->fuelTempSensor_tempC_1;
    s->fuel_temp.c.temp_c[1] = c->fuelTempSensor_tempC_2;
    s->fuel_temp.c.temp_c[2] = c->fuelTempSensor_tempC_3;
    s->fuel_temp.c.res_ohm[0] = c->fuelTempSensor_resistance_1;
    s->fuel_temp.c.res_ohm[1] = c->fuelTempSensor_resistance_2;
    s->fuel_temp.c.res_ohm[2] = c->fuelTempSensor_resistance_3;
    s->fuel_temp.c.bias_ohm = c->fuelTempSensor_bias_resistor;
    s->fuel_temp.ch = (p_u8)c->fuelTempSensor_adcChannel;
    s->ambient_temp.c.temp_c[0] = c->ambientTempSensor_tempC_1;
    s->ambient_temp.c.temp_c[1] = c->ambientTempSensor_tempC_2;
    s->ambient_temp.c.temp_c[2] = c->ambientTempSensor_tempC_3;
    s->ambient_temp.c.res_ohm[0] = c->ambientTempSensor_resistance_1;
    s->ambient_temp.c.res_ohm[1] = c->ambientTempSensor_resistance_2;
    s->ambient_temp.c.res_ohm[2] = c->ambientTempSensor_resistance_3;
    s->ambient_temp.c.bias_ohm = c->ambientTempSensor_bias_resistor;
    s->ambient_temp.ch = (p_u8)c->ambientTempSensor_adcChannel;
    s->comp_disch_temp.c.temp_c[0] = c->compressorDischargeTemperature_tempC_1;
    s->comp_disch_temp.c.temp_c[1] = c->compressorDischargeTemperature_tempC_2;
    s->comp_disch_temp.c.temp_c[2] = c->compressorDischargeTemperature_tempC_3;
    s->comp_disch_temp.c.res_ohm[0] = c->compressorDischargeTemperature_resistance_1;
    s->comp_disch_temp.c.res_ohm[1] = c->compressorDischargeTemperature_resistance_2;
    s->comp_disch_temp.c.res_ohm[2] = c->compressorDischargeTemperature_resistance_3;
    s->comp_disch_temp.c.bias_ohm = c->compressorDischargeTemperature_bias_resistor;
    s->comp_disch_temp.ch = (p_u8)c->compressorDischargeTemperature_adcChannel;
    s->aux_temp1.c.temp_c[0] = c->auxTempSensor1_tempC_1;
    s->aux_temp1.c.temp_c[1] = c->auxTempSensor1_tempC_2;
    s->aux_temp1.c.temp_c[2] = c->auxTempSensor1_tempC_3;
    s->aux_temp1.c.res_ohm[0] = c->auxTempSensor1_resistance_1;
    s->aux_temp1.c.res_ohm[1] = c->auxTempSensor1_resistance_2;
    s->aux_temp1.c.res_ohm[2] = c->auxTempSensor1_resistance_3;
    s->aux_temp1.c.bias_ohm = c->auxTempSensor1_bias_resistor;
    s->aux_temp1.ch = (p_u8)c->auxTempSensor1_adcChannel;
    s->aux_temp2.c.temp_c[0] = c->auxTempSensor2_tempC_1;
    s->aux_temp2.c.temp_c[1] = c->auxTempSensor2_tempC_2;
    s->aux_temp2.c.temp_c[2] = c->auxTempSensor2_tempC_3;
    s->aux_temp2.c.res_ohm[0] = c->auxTempSensor2_resistance_1;
    s->aux_temp2.c.res_ohm[1] = c->auxTempSensor2_resistance_2;
    s->aux_temp2.c.res_ohm[2] = c->auxTempSensor2_resistance_3;
    s->aux_temp2.c.bias_ohm = c->auxTempSensor2_bias_resistor;
    s->aux_temp2.ch = (p_u8)c->auxTempSensor2_adcChannel;
    s->oil_pressure.ch = (p_u8)c->oilPressure_hwChannel;
    s->oil_pressure.v1 = c->oilPressure_v1;
    s->oil_pressure.val1 = c->oilPressure_value1;
    s->oil_pressure.v2 = c->oilPressure_v2;
    s->oil_pressure.val2 = c->oilPressure_value2;
    s->fuel_low.ch = (p_u8)c->lowPressureFuel_hwChannel;
    s->fuel_low.v1 = c->lowPressureFuel_v1;
    s->fuel_low.val1 = c->lowPressureFuel_value1;
    s->fuel_low.v2 = c->lowPressureFuel_v2;
    s->fuel_low.val2 = c->lowPressureFuel_value2;
    s->fuel_high.ch = (p_u8)c->highPressureFuel_hwChannel;
    s->fuel_high.v1 = c->highPressureFuel_v1;
    s->fuel_high.val1 = c->highPressureFuel_value1;
    s->fuel_high.v2 = c->highPressureFuel_v2;
    s->fuel_high.val2 = c->highPressureFuel_value2;
    s->ac_pressure.ch = (p_u8)c->acPressure_hwChannel;
    s->ac_pressure.v1 = c->acPressure_v1;
    s->ac_pressure.val1 = c->acPressure_value1;
    s->ac_pressure.v2 = c->acPressure_v2;
    s->ac_pressure.val2 = c->acPressure_value2;
    s->aux_linear[0].ch = (p_u8)c->auxLinear1_hwChannel;
    s->aux_linear[0].v1 = c->auxLinear1_v1;
    s->aux_linear[0].val1 = c->auxLinear1_value1;
    s->aux_linear[0].v2 = c->auxLinear1_v2;
    s->aux_linear[0].val2 = c->auxLinear1_value2;
    s->aux_linear[1].ch = (p_u8)c->auxLinear2_hwChannel;
    s->aux_linear[1].v1 = c->auxLinear2_v1;
    s->aux_linear[1].val1 = c->auxLinear2_value1;
    s->aux_linear[1].v2 = c->auxLinear2_v2;
    s->aux_linear[1].val2 = c->auxLinear2_value2;
    s->aux_linear[2].ch = (p_u8)c->auxLinear3_hwChannel;
    s->aux_linear[2].v1 = c->auxLinear3_v1;
    s->aux_linear[2].val1 = c->auxLinear3_value1;
    s->aux_linear[2].v2 = c->auxLinear3_v2;
    s->aux_linear[2].val2 = c->auxLinear3_value2;
    s->aux_linear[3].ch = (p_u8)c->auxLinear4_hwChannel;
    s->aux_linear[3].v1 = c->auxLinear4_v1;
    s->aux_linear[3].val1 = c->auxLinear4_value1;
    s->aux_linear[3].v2 = c->auxLinear4_v2;
    s->aux_linear[3].val2 = c->auxLinear4_value2;
    s->injector_pressure_high = (p_u8)CE_B(c, injectorPressureType);
    s->afr.ch = (p_u8)c->afr_hwChannel;
    s->afr.ch2 = (p_u8)c->afr_hwChannel2;
    s->afr_type = (p_u8)c->afr_type;
    s->afr.v1 = c->afr_v1;
    s->afr.afr1 = c->afr_value1;
    s->afr.v2 = c->afr_v2;
    s->afr.afr2 = c->afr_value2;
    s->ego_shift = c->egoValueShift;
    s->afr_alpha = c->afrExpAverageAlpha;
    s->can_wideband = (p_u8)CE_B(c, enableAemXSeries);
    s->consume_obd = (p_u8)CE_B(c, consumeObdSensors);
    s->fuel_level_ch = (p_u8)c->fuelLevelSensor;
    s->fuel_level.alpha = c->fuelLevelAveragingAlpha;
    s->fuel_level.update_period_s = c->fuelLevelUpdatePeriodSec;
    s->fuel_level.low_v = c->fuelLevelLowThresholdVoltage;
    s->fuel_level.high_v = c->fuelLevelHighThresholdVoltage;
    s->fuel_level.bins[0] = (float)c->fuelLevelBins[0] * 0.001f;
    s->fuel_level.bins[1] = (float)c->fuelLevelBins[1] * 0.001f;
    s->fuel_level.bins[2] = (float)c->fuelLevelBins[2] * 0.001f;
    s->fuel_level.bins[3] = (float)c->fuelLevelBins[3] * 0.001f;
    s->fuel_level.bins[4] = (float)c->fuelLevelBins[4] * 0.001f;
    s->fuel_level.bins[5] = (float)c->fuelLevelBins[5] * 0.001f;
    s->fuel_level.bins[6] = (float)c->fuelLevelBins[6] * 0.001f;
    s->fuel_level.bins[7] = (float)c->fuelLevelBins[7] * 0.001f;
    s->fuel_level.vals[0] = (p_u8)c->fuelLevelValues[0];
    s->fuel_level.vals[1] = (p_u8)c->fuelLevelValues[1];
    s->fuel_level.vals[2] = (p_u8)c->fuelLevelValues[2];
    s->fuel_level.vals[3] = (p_u8)c->fuelLevelValues[3];
    s->fuel_level.vals[4] = (p_u8)c->fuelLevelValues[4];
    s->fuel_level.vals[5] = (p_u8)c->fuelLevelValues[5];
    s->fuel_level.vals[6] = (p_u8)c->fuelLevelValues[6];
    s->fuel_level.vals[7] = (p_u8)c->fuelLevelValues[7];
    s->tps1p.ch = (p_u8)c->tps1_1AdcChannel;
    s->tps1s.ch = (p_u8)c->tps1_2AdcChannel;
    s->tps2p.ch = (p_u8)c->tps2_1AdcChannel;
    s->tps2s.ch = (p_u8)c->tps2_2AdcChannel;
    s->pedp.ch = (p_u8)c->throttlePedalPositionAdcChannel;
    s->peds.ch = (p_u8)c->throttlePedalPositionSecondAdcChannel;
    s->wastegate.ch = (p_u8)c->wastegatePositionSensor;
    s->idle_pos.ch = (p_u8)c->idlePositionChannel;
    s->tps1p.closed = (float)c->tpsMin;
    s->tps1p.open = (float)c->tpsMax;
    s->tps1s.closed = (float)c->tps1SecondaryMin;
    s->tps1s.open = (float)c->tps1SecondaryMax;
    s->tps2p.closed = (float)c->tps2Min;
    s->tps2p.open = (float)c->tps2Max;
    s->tps2s.closed = (float)c->tps2SecondaryMin;
    s->tps2s.open = (float)c->tps2SecondaryMax;
    s->pedp.closed = c->throttlePedalUpVoltage;
    s->pedp.open = c->throttlePedalWOTVoltage;
    s->peds.closed = c->throttlePedalSecondaryUpVoltage;
    s->peds.open = c->throttlePedalSecondaryWOTVoltage;
    s->wastegate.closed = c->wastegatePositionClosedVoltage;
    s->wastegate.open = c->wastegatePositionOpenedVoltage;
    s->idle_pos.closed = (float)c->idlePositionMin;
    s->idle_pos.open = (float)c->idlePositionMax;
    s->use_ford_tps = (p_u8)CE_B(c, useFordRedundantTps);
    s->use_ford_pps = (p_u8)CE_B(c, useFordRedundantPps);
    s->allow_identical_pps = (p_u8)CE_B(c, allowIdenticalPps);
    s->tps_sec_max = (float)c->tpsSecondaryMaximum * 0.5f;
    s->pps_sec_max = (float)c->ppsSecondaryMaximum * 0.5f;
    s->etb_split = (float)c->etbSplit * 0.1f;
    s->err_low = (float)c->tpsErrorDetectionTooLow;
    s->err_high = (float)c->tpsErrorDetectionTooHigh;
    s->tps_alpha = c->tpsExpAverageAlpha;
    s->tps_reset_thr = c->tpsExpAverageResetThreshold;
    s->tps_reset_ms = c->tpsExpAverageResetTimeMs;
    s->pps_alpha = c->ppsExpAverageAlpha;
    s->vss_filter_recip = (p_u8)c->vssFilterReciprocal;
    s->rev_per_km = c->driveWheelRevPerKm;
    s->vss_gear_ratio = (float)c->vssGearRatio * 0.001f;
    s->vss_tooth_count = (p_u8)c->vssToothCount;
    s->aux_analog[0] = (p_u8)c->auxAnalogInputs[0];
    s->aux_analog[1] = (p_u8)c->auxAnalogInputs[1];
    s->aux_analog[2] = (p_u8)c->auxAnalogInputs[2];
    s->aux_analog[3] = (p_u8)c->auxAnalogInputs[3];
    s->aux_analog[4] = (p_u8)c->auxAnalogInputs[4];
    s->aux_analog[5] = (p_u8)c->auxAnalogInputs[5];
    s->aux_analog[6] = (p_u8)c->auxAnalogInputs[6];
    s->aux_analog[7] = (p_u8)c->auxAnalogInputs[7];
    s->sent_tps = (p_u8)(c->sentEtbType != 0u ? 1 : 0);             /* isDigitalTps1 */
    s->sent_fuel_high = (p_u8)(c->FuelHighPressureSentInput != 0u ? c->FuelHighPressureSentType : 0);
    if (s->afr_type != CE_ES_CUSTOM)                /* a known sensor: its own two points */
        (void)ce_ego_preset(&s->afr, s->afr_type);
}

/* rusEFI's defaults of the MAP averaging and gear detector fields (engine_configuration.cpp
   setDefaultEngineConfiguration, default_base_engine.cpp) */
static void sens2_defaults(ce_cfg *c)
{
    /* setRpmTableBin: 650, then 800 + 900 * (i - 1), the last bin 7000 */
    static const float bins[CE_MAPAVG_TAB] = {650.0f, 800.0f, 1700.0f, 2600.0f, 3500.0f, 4400.0f,
                                              5300.0f, 7000.0f};
    /* setLinearCurve(samplingAngle, 100, 130, 1): 100 + 30 * i / 7 rounded to a whole degree */
    static const float angle[CE_MAPAVG_TAB] = {100.0f, 104.0f, 109.0f, 113.0f, 117.0f, 121.0f,
                                               126.0f, 130.0f};
    int i;

    for (i = 0; i < CE_MAPAVG_TAB; i++) {
        c->map_samplingAngleBins[i] = bins[i];
        c->map_samplingAngle[i] = angle[i];
        c->map_samplingWindowBins[i] = bins[i];
        c->map_samplingWindow[i] = 50.0f;      /* setLinearCurve(samplingWindow, 50, 50, 1) */
    }
    CE_SETB(c, isMapAveragingEnabled, 1);
    CE_SETB(c, measureMapOnlyInOneCylinder, 0);
    c->mapMinBufferLength = 1;
    c->mapExpAverageAlpha = 1.0f;              /* 0 in the structure, 1 after the default fixup */
    c->totalGearsCount = 0;
    for (i = 0; i < CE_GEAR_MAX; i++)
        c->gearRatio[i] = 0;
    c->finalGearRatio = 100;                   /* finalGearRatio = 1 */
    c->transmissionSlipMinVss = 5;
    CE_SETB(c, gearDetectionUseOutputShaftSpeed, 0);
    CE_SETB(c, gearDetectionRpmSourceIsInputShaftSpeed, 0);
    CE_SETB(c, transmissionSlipDetectionEnabled, 0);
    CE_SETB(c, transmissionSlipRpmSourceIsInputShaftSpeed, 0);
    CE_SETB(c, clutchDownPin, 0);                      /* no clutch switch (rusEFI: pin unassigned) */
}

/* factory settings: rusEFI's defaults of every field, taken from the library's own */
void ce_p2_sens_defaults(ce_cfg *c)
{
    ce_scfg d;

    /* CheckEngineLight::setDefaultConfiguration: 6 - 18 V, 0.2 - 4.8 V */
    c->cel_battery_min_v = 60;
    c->cel_battery_max_v = 180;
    c->cel_map_min_v = 10;
    c->cel_map_max_v = 240;
    c->cel_iat_min_v = 10;
    c->cel_iat_max_v = 240;
    c->cel_tps_min_v = 10;
    c->cel_tps_max_v = 240;
    ce_scfg_defaults(&d);
    CE_SETB(c, sens_vss_en, (p_u8)d.vss_enabled);
    c->map_sensor_type = (p_u8)d.map.type;
    c->map_sensor_hwChannel = (p_u8)d.map.ch;
    c->map_sensor_lowValue = d.map.low_kpa;
    c->map_sensor_highValue = d.map.high_kpa;
    c->mapLowValueVoltage = d.map_low_v;
    c->mapHighValueVoltage = d.map_high_v;
    c->mapErrorDetectionTooLow = d.map_err_low;
    c->mapErrorDetectionTooHigh = d.map_err_high;
    c->baroSensor_type = (p_u8)d.baro.type;
    c->baroSensor_hwChannel = (p_u8)d.baro.ch;
    c->baroSensor_lowValue = d.baro.low_kpa;
    c->baroSensor_highValue = d.baro.high_kpa;
    c->throttleInletPressureChannel = (p_u8)d.throttle_inlet_ch;
    c->compressorDischargePressureChannel = (p_u8)d.compressor_discharge_ch;
    CE_SETB(c, useFixedBaroCorrFromMap, (p_u8)d.use_fixed_baro_from_map);
    CE_SETB(c, useLinearCltSensor, (p_u8)d.clt_linear);
    CE_SETB(c, useLinearIatSensor, (p_u8)d.iat_linear);
    CE_SETB(c, cltSensorPulldown, (p_u8)d.clt_pulldown);
    CE_SETB(c, iatSensorPulldown, (p_u8)d.iat_pulldown);
    c->clt_tempC_1 = d.clt.c.temp_c[0];
    c->clt_tempC_2 = d.clt.c.temp_c[1];
    c->clt_tempC_3 = d.clt.c.temp_c[2];
    c->clt_resistance_1 = d.clt.c.res_ohm[0];
    c->clt_resistance_2 = d.clt.c.res_ohm[1];
    c->clt_resistance_3 = d.clt.c.res_ohm[2];
    c->clt_bias_resistor = d.clt.c.bias_ohm;
    c->clt_adcChannel = (p_u8)d.clt.ch;
    c->iat_tempC_1 = d.iat.c.temp_c[0];
    c->iat_tempC_2 = d.iat.c.temp_c[1];
    c->iat_tempC_3 = d.iat.c.temp_c[2];
    c->iat_resistance_1 = d.iat.c.res_ohm[0];
    c->iat_resistance_2 = d.iat.c.res_ohm[1];
    c->iat_resistance_3 = d.iat.c.res_ohm[2];
    c->iat_bias_resistor = d.iat.c.bias_ohm;
    c->iat_adcChannel = (p_u8)d.iat.ch;
    c->oilTempSensor_tempC_1 = d.oil_temp.c.temp_c[0];
    c->oilTempSensor_tempC_2 = d.oil_temp.c.temp_c[1];
    c->oilTempSensor_tempC_3 = d.oil_temp.c.temp_c[2];
    c->oilTempSensor_resistance_1 = d.oil_temp.c.res_ohm[0];
    c->oilTempSensor_resistance_2 = d.oil_temp.c.res_ohm[1];
    c->oilTempSensor_resistance_3 = d.oil_temp.c.res_ohm[2];
    c->oilTempSensor_bias_resistor = d.oil_temp.c.bias_ohm;
    c->oilTempSensor_adcChannel = (p_u8)d.oil_temp.ch;
    c->fuelTempSensor_tempC_1 = d.fuel_temp.c.temp_c[0];
    c->fuelTempSensor_tempC_2 = d.fuel_temp.c.temp_c[1];
    c->fuelTempSensor_tempC_3 = d.fuel_temp.c.temp_c[2];
    c->fuelTempSensor_resistance_1 = d.fuel_temp.c.res_ohm[0];
    c->fuelTempSensor_resistance_2 = d.fuel_temp.c.res_ohm[1];
    c->fuelTempSensor_resistance_3 = d.fuel_temp.c.res_ohm[2];
    c->fuelTempSensor_bias_resistor = d.fuel_temp.c.bias_ohm;
    c->fuelTempSensor_adcChannel = (p_u8)d.fuel_temp.ch;
    c->ambientTempSensor_tempC_1 = d.ambient_temp.c.temp_c[0];
    c->ambientTempSensor_tempC_2 = d.ambient_temp.c.temp_c[1];
    c->ambientTempSensor_tempC_3 = d.ambient_temp.c.temp_c[2];
    c->ambientTempSensor_resistance_1 = d.ambient_temp.c.res_ohm[0];
    c->ambientTempSensor_resistance_2 = d.ambient_temp.c.res_ohm[1];
    c->ambientTempSensor_resistance_3 = d.ambient_temp.c.res_ohm[2];
    c->ambientTempSensor_bias_resistor = d.ambient_temp.c.bias_ohm;
    c->ambientTempSensor_adcChannel = (p_u8)d.ambient_temp.ch;
    c->compressorDischargeTemperature_tempC_1 = d.comp_disch_temp.c.temp_c[0];
    c->compressorDischargeTemperature_tempC_2 = d.comp_disch_temp.c.temp_c[1];
    c->compressorDischargeTemperature_tempC_3 = d.comp_disch_temp.c.temp_c[2];
    c->compressorDischargeTemperature_resistance_1 = d.comp_disch_temp.c.res_ohm[0];
    c->compressorDischargeTemperature_resistance_2 = d.comp_disch_temp.c.res_ohm[1];
    c->compressorDischargeTemperature_resistance_3 = d.comp_disch_temp.c.res_ohm[2];
    c->compressorDischargeTemperature_bias_resistor = d.comp_disch_temp.c.bias_ohm;
    c->compressorDischargeTemperature_adcChannel = (p_u8)d.comp_disch_temp.ch;
    c->auxTempSensor1_tempC_1 = d.aux_temp1.c.temp_c[0];
    c->auxTempSensor1_tempC_2 = d.aux_temp1.c.temp_c[1];
    c->auxTempSensor1_tempC_3 = d.aux_temp1.c.temp_c[2];
    c->auxTempSensor1_resistance_1 = d.aux_temp1.c.res_ohm[0];
    c->auxTempSensor1_resistance_2 = d.aux_temp1.c.res_ohm[1];
    c->auxTempSensor1_resistance_3 = d.aux_temp1.c.res_ohm[2];
    c->auxTempSensor1_bias_resistor = d.aux_temp1.c.bias_ohm;
    c->auxTempSensor1_adcChannel = (p_u8)d.aux_temp1.ch;
    c->auxTempSensor2_tempC_1 = d.aux_temp2.c.temp_c[0];
    c->auxTempSensor2_tempC_2 = d.aux_temp2.c.temp_c[1];
    c->auxTempSensor2_tempC_3 = d.aux_temp2.c.temp_c[2];
    c->auxTempSensor2_resistance_1 = d.aux_temp2.c.res_ohm[0];
    c->auxTempSensor2_resistance_2 = d.aux_temp2.c.res_ohm[1];
    c->auxTempSensor2_resistance_3 = d.aux_temp2.c.res_ohm[2];
    c->auxTempSensor2_bias_resistor = d.aux_temp2.c.bias_ohm;
    c->auxTempSensor2_adcChannel = (p_u8)d.aux_temp2.ch;
    c->oilPressure_hwChannel = (p_u8)d.oil_pressure.ch;
    c->oilPressure_v1 = d.oil_pressure.v1;
    c->oilPressure_value1 = d.oil_pressure.val1;
    c->oilPressure_v2 = d.oil_pressure.v2;
    c->oilPressure_value2 = d.oil_pressure.val2;
    c->lowPressureFuel_hwChannel = (p_u8)d.fuel_low.ch;
    c->lowPressureFuel_v1 = d.fuel_low.v1;
    c->lowPressureFuel_value1 = d.fuel_low.val1;
    c->lowPressureFuel_v2 = d.fuel_low.v2;
    c->lowPressureFuel_value2 = d.fuel_low.val2;
    c->highPressureFuel_hwChannel = (p_u8)d.fuel_high.ch;
    c->highPressureFuel_v1 = d.fuel_high.v1;
    c->highPressureFuel_value1 = d.fuel_high.val1;
    c->highPressureFuel_v2 = d.fuel_high.v2;
    c->highPressureFuel_value2 = d.fuel_high.val2;
    c->acPressure_hwChannel = (p_u8)d.ac_pressure.ch;
    c->acPressure_v1 = d.ac_pressure.v1;
    c->acPressure_value1 = d.ac_pressure.val1;
    c->acPressure_v2 = d.ac_pressure.v2;
    c->acPressure_value2 = d.ac_pressure.val2;
    c->auxLinear1_hwChannel = (p_u8)d.aux_linear[0].ch;
    c->auxLinear1_v1 = d.aux_linear[0].v1;
    c->auxLinear1_value1 = d.aux_linear[0].val1;
    c->auxLinear1_v2 = d.aux_linear[0].v2;
    c->auxLinear1_value2 = d.aux_linear[0].val2;
    c->auxLinear2_hwChannel = (p_u8)d.aux_linear[1].ch;
    c->auxLinear2_v1 = d.aux_linear[1].v1;
    c->auxLinear2_value1 = d.aux_linear[1].val1;
    c->auxLinear2_v2 = d.aux_linear[1].v2;
    c->auxLinear2_value2 = d.aux_linear[1].val2;
    c->auxLinear3_hwChannel = (p_u8)d.aux_linear[2].ch;
    c->auxLinear3_v1 = d.aux_linear[2].v1;
    c->auxLinear3_value1 = d.aux_linear[2].val1;
    c->auxLinear3_v2 = d.aux_linear[2].v2;
    c->auxLinear3_value2 = d.aux_linear[2].val2;
    c->auxLinear4_hwChannel = (p_u8)d.aux_linear[3].ch;
    c->auxLinear4_v1 = d.aux_linear[3].v1;
    c->auxLinear4_value1 = d.aux_linear[3].val1;
    c->auxLinear4_v2 = d.aux_linear[3].v2;
    c->auxLinear4_value2 = d.aux_linear[3].val2;
    CE_SETB(c, injectorPressureType, (p_u8)d.injector_pressure_high);
    c->afr_hwChannel = (p_u8)d.afr.ch;
    c->afr_hwChannel2 = (p_u8)d.afr.ch2;
    c->afr_type = (p_u8)d.afr_type;
    c->afr_v1 = d.afr.v1;
    c->afr_value1 = d.afr.afr1;
    c->afr_v2 = d.afr.v2;
    c->afr_value2 = d.afr.afr2;
    c->egoValueShift = d.ego_shift;
    c->afrExpAverageAlpha = d.afr_alpha;
    CE_SETB(c, enableAemXSeries, (p_u8)d.can_wideband);
    c->fuelLevelSensor = (p_u8)d.fuel_level_ch;
    c->fuelLevelAveragingAlpha = d.fuel_level.alpha;
    c->fuelLevelUpdatePeriodSec = d.fuel_level.update_period_s;
    c->fuelLevelLowThresholdVoltage = d.fuel_level.low_v;
    c->fuelLevelHighThresholdVoltage = d.fuel_level.high_v;
    c->fuelLevelBins[0] = (ce_t_U16)ce_f2u(d.fuel_level.bins[0] / 0.001f + 0.5f);
    c->fuelLevelBins[1] = (ce_t_U16)ce_f2u(d.fuel_level.bins[1] / 0.001f + 0.5f);
    c->fuelLevelBins[2] = (ce_t_U16)ce_f2u(d.fuel_level.bins[2] / 0.001f + 0.5f);
    c->fuelLevelBins[3] = (ce_t_U16)ce_f2u(d.fuel_level.bins[3] / 0.001f + 0.5f);
    c->fuelLevelBins[4] = (ce_t_U16)ce_f2u(d.fuel_level.bins[4] / 0.001f + 0.5f);
    c->fuelLevelBins[5] = (ce_t_U16)ce_f2u(d.fuel_level.bins[5] / 0.001f + 0.5f);
    c->fuelLevelBins[6] = (ce_t_U16)ce_f2u(d.fuel_level.bins[6] / 0.001f + 0.5f);
    c->fuelLevelBins[7] = (ce_t_U16)ce_f2u(d.fuel_level.bins[7] / 0.001f + 0.5f);
    c->fuelLevelValues[0] = (p_u8)d.fuel_level.vals[0];
    c->fuelLevelValues[1] = (p_u8)d.fuel_level.vals[1];
    c->fuelLevelValues[2] = (p_u8)d.fuel_level.vals[2];
    c->fuelLevelValues[3] = (p_u8)d.fuel_level.vals[3];
    c->fuelLevelValues[4] = (p_u8)d.fuel_level.vals[4];
    c->fuelLevelValues[5] = (p_u8)d.fuel_level.vals[5];
    c->fuelLevelValues[6] = (p_u8)d.fuel_level.vals[6];
    c->fuelLevelValues[7] = (p_u8)d.fuel_level.vals[7];
    c->tps1_1AdcChannel = (p_u8)d.tps1p.ch;
    c->tps1_2AdcChannel = (p_u8)d.tps1s.ch;
    c->tps2_1AdcChannel = (p_u8)d.tps2p.ch;
    c->tps2_2AdcChannel = (p_u8)d.tps2s.ch;
    c->throttlePedalPositionAdcChannel = (p_u8)d.pedp.ch;
    c->throttlePedalPositionSecondAdcChannel = (p_u8)d.peds.ch;
    c->wastegatePositionSensor = (p_u8)d.wastegate.ch;
    c->idlePositionChannel = (p_u8)d.idle_pos.ch;
    c->tpsMin = (ce_t_S16)ce_f2i_round(d.tps1p.closed);
    c->tpsMax = (ce_t_S16)ce_f2i_round(d.tps1p.open);
    c->tps1SecondaryMin = (ce_t_S16)ce_f2i_round(d.tps1s.closed);
    c->tps1SecondaryMax = (ce_t_S16)ce_f2i_round(d.tps1s.open);
    c->tps2Min = (ce_t_S16)ce_f2i_round(d.tps2p.closed);
    c->tps2Max = (ce_t_S16)ce_f2i_round(d.tps2p.open);
    c->tps2SecondaryMin = (ce_t_S16)ce_f2i_round(d.tps2s.closed);
    c->tps2SecondaryMax = (ce_t_S16)ce_f2i_round(d.tps2s.open);
    c->throttlePedalUpVoltage = d.pedp.closed;
    c->throttlePedalWOTVoltage = d.pedp.open;
    c->throttlePedalSecondaryUpVoltage = d.peds.closed;
    c->throttlePedalSecondaryWOTVoltage = d.peds.open;
    c->wastegatePositionClosedVoltage = d.wastegate.closed;
    c->wastegatePositionOpenedVoltage = d.wastegate.open;
    c->idlePositionMin = (ce_t_U16)ce_f2u(d.idle_pos.closed + 0.5f);
    c->idlePositionMax = (ce_t_U16)ce_f2u(d.idle_pos.open + 0.5f);
    CE_SETB(c, useFordRedundantTps, (p_u8)d.use_ford_tps);
    CE_SETB(c, useFordRedundantPps, (p_u8)d.use_ford_pps);
    CE_SETB(c, allowIdenticalPps, (p_u8)d.allow_identical_pps);
    c->tpsSecondaryMaximum = (ce_t_U08)ce_f2u(d.tps_sec_max / 0.5f + 0.5f);
    c->ppsSecondaryMaximum = (ce_t_U08)ce_f2u(d.pps_sec_max / 0.5f + 0.5f);
    c->etbSplit = (ce_t_U08)ce_f2u(d.etb_split / 0.1f + 0.5f);
    c->tpsErrorDetectionTooLow = (ce_t_S16)ce_f2i_round(d.err_low);
    c->tpsErrorDetectionTooHigh = (ce_t_S16)ce_f2i_round(d.err_high);
    c->tpsExpAverageAlpha = d.tps_alpha;
    c->tpsExpAverageResetThreshold = d.tps_reset_thr;
    c->tpsExpAverageResetTimeMs = d.tps_reset_ms;
    c->ppsExpAverageAlpha = d.pps_alpha;
    c->vssFilterReciprocal = (p_u8)d.vss_filter_recip;
    c->driveWheelRevPerKm = d.rev_per_km;
    c->vssGearRatio = (ce_t_U16)ce_f2u(d.vss_gear_ratio / 0.001f + 0.5f);
    c->vssToothCount = (p_u8)d.vss_tooth_count;
    c->auxAnalogInputs[0] = (p_u8)d.aux_analog[0];
    c->auxAnalogInputs[1] = (p_u8)d.aux_analog[1];
    c->auxAnalogInputs[2] = (p_u8)d.aux_analog[2];
    c->auxAnalogInputs[3] = (p_u8)d.aux_analog[3];
    c->auxAnalogInputs[4] = (p_u8)d.aux_analog[4];
    c->auxAnalogInputs[5] = (p_u8)d.aux_analog[5];
    c->auxAnalogInputs[6] = (p_u8)d.aux_analog[6];
    c->auxAnalogInputs[7] = (p_u8)d.aux_analog[7];
    c->adcVcc = 3.0f;
    sens2_defaults(c);
}

const char *ce_p2_sens_check(const ce_cfg *c)
{
    if (CE_B(c, sens_en) && c->an_div == 0)
        return "sens_en needs an_div";
    return 0;
}

/* ---------------------------------------------------------------- run time */

static float read_volts(int ch, void *ctx)
{
    const ce_sensrt *r = (const ce_sensrt *)ctx;

    if (ch < 1 || ch > CE_NAN)
        return 0.0f;
    return (float)r->adc[ch - 1] * r->volts_per_count;
}

static void zero_cfg(ce_scfg *s)
{
    unsigned char *x = (unsigned char *)s;
    unsigned i;

    for (i = 0; i < (unsigned)sizeof(*s); i++)
        x[i] = 0;
}

static p_s32 tenth(float v)
{
    return ce_f2i_round(v * 10.0f);
}

/* the library's reading of a sensor; 0 if it has none (and then bit stays clear) */
static float val(const ce_sensrt *r, int type, int bit, p_u16 *valid)
{
    ce_sres s = ce_sensor_get(&r->S.reg, type);

    if (!s.ok)
        return 0.0f;
    if (bit >= 0)
        *valid = (p_u16)(*valid | (1u << bit));
    return s.v;
}

/* FNV-1a over the bytes of the derived settings (zero_cfg clears the padding first) */
static p_u32 cfg_hash(const ce_scfg *s)
{
    const unsigned char *x = (const unsigned char *)s;
    p_u32 h = 2166136261u;
    unsigned i;

    for (i = 0; i < (unsigned)sizeof(*s); i++)
        h = (h ^ x[i]) * 16777619u;
    return h;
}

/* step 4b: the MAP averaging and the gear detector follow the checked tune. Their interrupts are
   off while they change (mapon), and on again if averaging is enabled and the MAP has an input */
static void sens2_configure(ce_engine *e, ce_sensrt *r)
{
    const ce_cfg *c = e->cfg;

    r->mapon = 0;
    ce_mapavg_configure(&r->mapavg, c);
    (void)ce_gear_configure(&r->gear, c);
    r->map_ch = (p_u8)(c->map_sensor_hwChannel > CE_NAN ? 0 : c->map_sensor_hwChannel);
    r->volts_per_count = (float)c->vref * 0.001f / 4095.0f;
    /* rusEFI's adcToVoltsDivided: the volts at the sensor, as the slow path's divider gives them */
    r->map_vpc = r->volts_per_count * r->cfg.adc_divider;
    if (r->run && CE_B(c, isMapAveragingEnabled) && r->map_ch != 0)
        r->mapon = 1;
}

/* Rebuild the library from the tune. The platform calls it when tune.ok_ver changes (an edit
   that passed ce_cfg_check; force 0) and after every restart_engine (force 1). rusEFI
   reconfigures its sensors only after a burn or a configuration version change, not for an
   online edit of a map ("online tuning of most values in the maps does not count as
   configuration change", engine_configuration.cpp), so with force 0 the library is stopped and
   restarted only when the derived settings differ from the ones it runs with: an edit of a VE
   cell or an ignition table leaves its filters, the fuel level average and the checker's
   quiet period alone. Without a checked tune (restart_engine with eng.tune_ok clear) the
   caller does not call it. The ADC counts are the main loop's. */
void ce_p2_sens_configure(ce_engine *e, p_u32 now_us, int force)
{
    const ce_cfg *c = e->cfg;
    ce_sensrt *r = e->sr;
    ce_scfg n;
    p_u32 h;

    if (r == 0)
        return;
    r->mapon = 0;                            /* first: the MAP interrupts stop using the library */
    if (!CE_B(c, sens_en)) {
        if (r->run) {
            r->run = 0;                      /* first: the interrupt side stops feeding it */
            ce_sensors_stop(&r->S);
            if (r->vss_eng_reg) {
                ce_sens_unregister(&r->S.reg, &r->vss_eng);
                r->vss_eng_reg = 0;
            }
        }
        r->chash = 0;
        return;
    }
    zero_cfg(&n);
    ce_scfg_defaults(&n);
    ce_p2_sens_scfg(c, &n);
    h = cfg_hash(&n) + (p_u32)CE_B(c, enableCanVss);     /* and who provides VehicleSpeed */
    if (r->run && !force && h == r->chash) {
        sens2_configure(e, r);               /* nothing the library uses has changed */
        return;
    }
    if (r->run) {
        r->run = 0;
        ce_sensors_stop(&r->S);
        if (r->vss_eng_reg) {
            ce_sens_unregister(&r->S.reg, &r->vss_eng);
            r->vss_eng_reg = 0;
        }
    }
    if (!r->init) {
        ce_sensors_init(&r->S);
        ce_mapavg_init(&r->mapavg, &r->S.map_conv.base, &r->S.map_fast);
        ce_gear_init(&r->gear, &r->S.reg);
        ce_sens_init_stored(&r->rpm_s, CE_ST_Rpm, 0u);
        ce_sens_init_stored(&r->vss_eng, CE_ST_VehicleSpeed, 500000u);
        r->init = 1;
    }
    /* the sensors the CAN stack has in the registry come off before the library takes its own types: the platform calls
       ce_canio_configure next, which puts back what the tune asks for */
    if (e->canio)
        ce_canio_release(e->canio);
    r->chash = h;
    r->cfg = n;
    ce_sensors_time(&r->S, now_us);
    ce_schk_init(&r->S.chk);
    ce_sensors_start(&r->S, &r->cfg);
    ce_sensors_baro_init(&r->S, now_us);
    ce_schk_burn(&r->S.chk, now_us);
    /* what rusEFI's other modules register: the engine speed, and the vehicle speed while the
       library's own VSS is not on (cefi: the engine's reading stands in, for the gear detector). Not the ones that come in
       CAN frames: the engine speed with consumeObdSensors, the vehicle speed with enableCanVss */
    ce_sens_unregister(&r->S.reg, &r->rpm_s);
    if (!CE_B(c, consumeObdSensors))
        (void)ce_sens_register(&r->S.reg, &r->rpm_s);
    if (!CE_B(c, enableCanVss) && !ce_sensor_has(&r->S.reg, CE_ST_VehicleSpeed) &&
        ce_sens_register(&r->S.reg, &r->vss_eng))
        r->vss_eng_reg = 1;
    r->run = 1;
    sens2_configure(e, r);
}

void ce_p2_sens_slow(ce_engine *e, p_u32 ms, p_u32 now_us, const p_u16 *adc)
{
    const ce_cfg *c = e->cfg;
    ce_sensrt *r = e->sr;
    p_u16 valid = 0;

    if (r == 0 || !r->run)                   /* not configured (sens_en off, or no checked tune yet) */
        return;
    r->adc = adc;
    r->volts_per_count = (float)c->vref * 0.001f / 4095.0f;

    ce_sensors_time(&r->S, now_us);
    ce_sens_set_valid(&r->rpm_s, (float)e->rpm, now_us);
    if (r->vss_eng_reg)
        ce_sens_set_valid(&r->vss_eng, (float)e->speed10 * 0.1f, now_us);
    ce_sensors_adc_update(&r->S, read_volts, r, now_us);
    /* the analog wideband is read by the slow callback in rusEFI (getAfr), here every pass */
    if (r->cfg.afr.ch != 0)
        (void)ce_sensors_afr(&r->S, 1, read_volts(r->cfg.afr.ch, r), now_us);
    if (r->cfg.afr.ch2 != 0)
        (void)ce_sensors_afr(&r->S, 2, read_volts(r->cfg.afr.ch2, r), now_us);
    ce_schk_ignition(&r->S.chk, e->key_on, now_us);
    if ((ms & 63u) == 0u) {
        ce_sfault f[8];

        ce_sensors_baro_update(&r->S, now_us);
        r->faults = (p_u8)ce_schk_slow(&r->S.chk, &r->S, now_us, f, 8);
    }

    /* the output channels' validity mask, then the overrides */
    (void)val(r, CE_ST_Map, 0, &valid);
    (void)val(r, CE_ST_BarometricPressure, 1, &valid);
    (void)val(r, CE_ST_Clt, 2, &valid);
    (void)val(r, CE_ST_Iat, 3, &valid);
    (void)val(r, CE_ST_OilTemperature, 4, &valid);
    (void)val(r, CE_ST_FuelTemperature, 5, &valid);
    (void)val(r, CE_ST_OilPressure, 6, &valid);
    (void)val(r, CE_ST_FuelPressureLow, 7, &valid);
    (void)val(r, CE_ST_FuelPressureHigh, 8, &valid);
    (void)val(r, CE_ST_FuelLevel, 9, &valid);
    (void)val(r, CE_ST_Lambda1, 10, &valid);
    (void)val(r, CE_ST_Lambda2, 11, &valid);
    (void)val(r, CE_ST_Tps1, 12, &valid);
    (void)val(r, CE_ST_Tps2, 13, &valid);
    (void)val(r, CE_ST_AcceleratorPedal, 14, &valid);
    (void)val(r, CE_ST_VehicleSpeed, 15, &valid);
    r->valid = valid;

    /* step 4b. MAP averaging: window start per cylinder (rusEFI onFastCallback, here every
       5 ms) with each cylinder's TDC from the engine's own layout (firing order, odd fire and
       the trigger offset already in), then the gear detector (onSlowCallback, 20 Hz) */
    if (r->mapavg.enabled && (ms % 5u) == 0u) {
        float off[CE_MAPAVG_MAX_CYL];
        int i;

        for (i = 0; i < CE_MAPAVG_MAX_CYL; i++)
            off[i] = i < e->next.ncyl ? (float)e->next.tdc[i] * 0.01f : 0.0f;
        ce_mapavg_update(&r->mapavg, c, (float)e->rpm, 720.0f, off);
    }
    if ((ms % 50u) == 0u) {
        int cl = CE_B(c, clutchDownPin) ? (((e->din & CE_DIN_CLUTCH) != 0u) != (c->clutch_pol != 0)) : -1;

        ce_gear_update(&r->gear, c, now_us, cl, -1);
    }

    if (CE_B(c, sens_use_map) && (valid & 1u)) {
        e->map10 = ce_clamp(tenth(val(r, CE_ST_Map, -1, &valid)), 0L, 10000L);
        e->status &= ~(p_u32)CE_ST_MAP_FAIL;
    }
    if (CE_B(c, sens_use_clt) && (valid & 4u)) {
        e->clt10 = ce_clamp(tenth(val(r, CE_ST_Clt, -1, &valid)), -500L, 2500L);
        e->status &= ~(p_u32)CE_ST_CLT_FAIL;
    }
    if (CE_B(c, sens_use_iat) && (valid & 8u)) {
        e->iat10 = ce_clamp(tenth(val(r, CE_ST_Iat, -1, &valid)), -500L, 2500L);
        e->status &= ~(p_u32)CE_ST_IAT_FAIL;
    }
    if (CE_B(c, sens_use_tps) && (valid & 0x1000u)) {
        e->tps10 = ce_clamp(tenth(val(r, CE_ST_Tps1, -1, &valid)), 0L, 1000L);
        e->status &= ~(p_u32)CE_ST_TPS_FAIL;
    }
    if (CE_B(c, sens_use_lambda) && (valid & 0x400u)) {
        e->lam_meas = ce_f2i_round(val(r, CE_ST_Lambda1, -1, &valid) * 1000.0f);
        e->lam_ok = e->lam_meas > 0;
        if (e->lam_ok)
            e->status |= CE_ST_LAMBDA_OK;
    }
    if (CE_B(c, sens_use_vss) && (valid & 0x8000u))
        e->speed10 = ce_clamp(tenth(val(r, CE_ST_VehicleSpeed, -1, &valid)), 0L, 4000L);
}

void ce_p2_sens_vss_edge(ce_engine *e, p_u32 now_us)
{
    if (e->sr != 0 && e->sr->run)
        ce_sensors_vss_edge(&e->sr->S, now_us);
}

void ce_p2_sens_publish(ce_engine *e)
{
    if (e->sr != 0 && e->sr->run)
        ce_mapavg_publish(&e->sr->mapavg);
}

int ce_p2_sens_map_ch(const ce_engine *e)
{
    return e->sr != 0 && e->sr->mapon ? (int)e->sr->map_ch : 0;
}

void ce_p2_sens_map_adc(ce_engine *e, p_u32 counts)
{
    ce_sensrt *r = e->sr;

    if (r == 0 || !r->mapon)
        return;
    ce_mapavg_adc(&r->mapavg, (float)counts * r->map_vpc, 1);
}

void ce_p2_sens_mapw(ce_engine *e, int cyl, int on, p_u32 now_us)
{
    ce_sensrt *r = e->sr;

    if (r == 0 || !r->mapon)
        return;
    if (on)
        (void)ce_mapavg_start(&r->mapavg, cyl);
    else if (r->mapavg.active)
        ce_mapavg_end(&r->mapavg, now_us);
}

static p_s32 sat(float v, float scale)
{
    return ce_clamp(ce_f2i_round(v * scale), -32768L, 32767L);
}

static void put16(unsigned char *b, int off, p_s32 v)
{
    p_u32 u = (p_u32)(v < 0 ? v + 65536L : v);

    b[off] = (unsigned char)(u & 255u);
    b[off + 1] = (unsigned char)((u >> 8) & 255u);
}

void ce_p2_sens_och(const ce_engine *e, unsigned char *b)
{
    const ce_sensrt *r = e->sr;
    const ce_sreg *g;

    if (r == 0 || !r->run)
        return;
    g = &r->S.reg;
#define V(type) ce_sensor_or_zero(g, type)
    put16(b, 336, sat(V(CE_ST_Map), 10.0f));
    put16(b, 338, sat(V(CE_ST_BarometricPressure), 10.0f));
    put16(b, 340, sat(V(CE_ST_Clt), 10.0f));
    put16(b, 342, sat(V(CE_ST_Iat), 10.0f));
    put16(b, 344, sat(V(CE_ST_OilTemperature), 10.0f));
    put16(b, 346, sat(V(CE_ST_FuelTemperature), 10.0f));
    put16(b, 348, sat(V(CE_ST_OilPressure), 10.0f));
    put16(b, 350, sat(V(CE_ST_FuelPressureLow), 10.0f));
    put16(b, 352, sat(V(CE_ST_FuelPressureHigh), 1.0f));
    put16(b, 354, sat(V(CE_ST_FuelLevel), 10.0f));
    put16(b, 356, ce_clamp(ce_f2i_round(V(CE_ST_Lambda1) * 1000.0f), 0L, 65535L));
    put16(b, 358, ce_clamp(ce_f2i_round(V(CE_ST_Lambda2) * 1000.0f), 0L, 65535L));
    put16(b, 360, sat(V(CE_ST_Tps1), 10.0f));
    put16(b, 362, sat(V(CE_ST_Tps2), 10.0f));
    put16(b, 364, sat(V(CE_ST_AcceleratorPedal), 10.0f));
    put16(b, 366, sat(V(CE_ST_DriverThrottleIntent), 10.0f));
    put16(b, 368, sat(V(CE_ST_VehicleSpeed), 10.0f));
    put16(b, 370, sat(V(CE_ST_AuxAnalog1), 1000.0f));
    put16(b, 372, sat(V(CE_ST_AuxAnalog2), 1000.0f));
    put16(b, 374, sat(V(CE_ST_AmbientTemperature), 10.0f));
#undef V
    put16(b, 376, (p_s32)r->valid);
    b[378] = r->faults;
    b[379] = (unsigned char)(r->S.config_errors + r->gear.errors > 255 ? 255 : r->S.config_errors + r->gear.errors);
    b[380] = 1;
    /* step 4b */
    {
        const ce_mapavg *M = &r->mapavg;
        const ce_gear *G = &r->gear;
        int i;

        b[381] = M->is_averaging;
        b[382] = M->is_valid;
        put16(b, 383, ce_clamp(ce_f2i_round(M->instant * 10.0f), 0L, 65535L));
        for (i = 0; i < CE_MAPAVG_MAX_CYL; i++)
            b[385 + i] = M->per_cyl[i];
        b[397] = G->gear;
        b[398] = G->slip_valid;
        put16(b, 399, sat(G->slip_percent, 10.0f));
        put16(b, 401, ce_clamp(ce_f2i_round(G->ratio * 1000.0f), 0L, 65535L));
        put16(b, 403, (p_s32)(M->warn_instant > 65535u ? 65535u : M->warn_instant));
        put16(b, 405, (p_s32)(M->warn_no_samples > 65535u ? 65535u : M->warn_no_samples));
    }
}
