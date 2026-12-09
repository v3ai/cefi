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
#include "ce_fmath.h"

/* the tune -> the library's settings (generated list: field names are rusEFI's) */
void ce_p2_sens_scfg(const ce_cfg *c, ce_scfg *s)
{
    s->adc_divider = (float)c->an_div * 0.001f;     /* the board's divider is the engine's */
    s->adc_rate_hz = 1000.0f;                       /* the main loop runs every millisecond */
    s->vss_enabled = (p_u8)c->sens_vss_en;
    s->map.type = (p_u8)c->map_sensor_type;
    s->map.ch = (p_u8)c->map_sensor_hwChannel;
    s->map.low_kpa = (float)c->map_sensor_lowValue * 0.1f;
    s->map.high_kpa = (float)c->map_sensor_highValue * 0.1f;
    s->map_low_v = (float)c->mapLowValueVoltage * 0.001f;
    s->map_high_v = (float)c->mapHighValueVoltage * 0.001f;
    s->map_err_low = (float)c->mapErrorDetectionTooLow * 0.1f;
    s->map_err_high = (float)c->mapErrorDetectionTooHigh * 0.1f;
    s->baro.type = (p_u8)c->baroSensor_type;
    s->baro.ch = (p_u8)c->baroSensor_hwChannel;
    s->baro.low_kpa = (float)c->baroSensor_lowValue * 0.1f;
    s->baro.high_kpa = (float)c->baroSensor_highValue * 0.1f;
    s->throttle_inlet_ch = (p_u8)c->throttleInletPressureChannel;
    s->compressor_discharge_ch = (p_u8)c->compressorDischargePressureChannel;
    s->use_fixed_baro_from_map = (p_u8)c->useFixedBaroCorrFromMap;
    s->clt_linear = (p_u8)c->useLinearCltSensor;
    s->iat_linear = (p_u8)c->useLinearIatSensor;
    s->clt_pulldown = (p_u8)c->cltSensorPulldown;
    s->iat_pulldown = (p_u8)c->iatSensorPulldown;
    s->clt.c.temp_c[0] = (float)c->clt_tempC_1 * 0.01f;
    s->clt.c.temp_c[1] = (float)c->clt_tempC_2 * 0.01f;
    s->clt.c.temp_c[2] = (float)c->clt_tempC_3 * 0.01f;
    s->clt.c.res_ohm[0] = (float)c->clt_resistance_1;
    s->clt.c.res_ohm[1] = (float)c->clt_resistance_2;
    s->clt.c.res_ohm[2] = (float)c->clt_resistance_3;
    s->clt.c.bias_ohm = (float)c->clt_bias_resistor;
    s->clt.ch = (p_u8)c->clt_adcChannel;
    s->iat.c.temp_c[0] = (float)c->iat_tempC_1 * 0.01f;
    s->iat.c.temp_c[1] = (float)c->iat_tempC_2 * 0.01f;
    s->iat.c.temp_c[2] = (float)c->iat_tempC_3 * 0.01f;
    s->iat.c.res_ohm[0] = (float)c->iat_resistance_1;
    s->iat.c.res_ohm[1] = (float)c->iat_resistance_2;
    s->iat.c.res_ohm[2] = (float)c->iat_resistance_3;
    s->iat.c.bias_ohm = (float)c->iat_bias_resistor;
    s->iat.ch = (p_u8)c->iat_adcChannel;
    s->oil_temp.c.temp_c[0] = (float)c->oilTempSensor_tempC_1 * 0.01f;
    s->oil_temp.c.temp_c[1] = (float)c->oilTempSensor_tempC_2 * 0.01f;
    s->oil_temp.c.temp_c[2] = (float)c->oilTempSensor_tempC_3 * 0.01f;
    s->oil_temp.c.res_ohm[0] = (float)c->oilTempSensor_resistance_1;
    s->oil_temp.c.res_ohm[1] = (float)c->oilTempSensor_resistance_2;
    s->oil_temp.c.res_ohm[2] = (float)c->oilTempSensor_resistance_3;
    s->oil_temp.c.bias_ohm = (float)c->oilTempSensor_bias_resistor;
    s->oil_temp.ch = (p_u8)c->oilTempSensor_adcChannel;
    s->fuel_temp.c.temp_c[0] = (float)c->fuelTempSensor_tempC_1 * 0.01f;
    s->fuel_temp.c.temp_c[1] = (float)c->fuelTempSensor_tempC_2 * 0.01f;
    s->fuel_temp.c.temp_c[2] = (float)c->fuelTempSensor_tempC_3 * 0.01f;
    s->fuel_temp.c.res_ohm[0] = (float)c->fuelTempSensor_resistance_1;
    s->fuel_temp.c.res_ohm[1] = (float)c->fuelTempSensor_resistance_2;
    s->fuel_temp.c.res_ohm[2] = (float)c->fuelTempSensor_resistance_3;
    s->fuel_temp.c.bias_ohm = (float)c->fuelTempSensor_bias_resistor;
    s->fuel_temp.ch = (p_u8)c->fuelTempSensor_adcChannel;
    s->ambient_temp.c.temp_c[0] = (float)c->ambientTempSensor_tempC_1 * 0.01f;
    s->ambient_temp.c.temp_c[1] = (float)c->ambientTempSensor_tempC_2 * 0.01f;
    s->ambient_temp.c.temp_c[2] = (float)c->ambientTempSensor_tempC_3 * 0.01f;
    s->ambient_temp.c.res_ohm[0] = (float)c->ambientTempSensor_resistance_1;
    s->ambient_temp.c.res_ohm[1] = (float)c->ambientTempSensor_resistance_2;
    s->ambient_temp.c.res_ohm[2] = (float)c->ambientTempSensor_resistance_3;
    s->ambient_temp.c.bias_ohm = (float)c->ambientTempSensor_bias_resistor;
    s->ambient_temp.ch = (p_u8)c->ambientTempSensor_adcChannel;
    s->comp_disch_temp.c.temp_c[0] = (float)c->compressorDischargeTemperature_tempC_1 * 0.01f;
    s->comp_disch_temp.c.temp_c[1] = (float)c->compressorDischargeTemperature_tempC_2 * 0.01f;
    s->comp_disch_temp.c.temp_c[2] = (float)c->compressorDischargeTemperature_tempC_3 * 0.01f;
    s->comp_disch_temp.c.res_ohm[0] = (float)c->compressorDischargeTemperature_resistance_1;
    s->comp_disch_temp.c.res_ohm[1] = (float)c->compressorDischargeTemperature_resistance_2;
    s->comp_disch_temp.c.res_ohm[2] = (float)c->compressorDischargeTemperature_resistance_3;
    s->comp_disch_temp.c.bias_ohm = (float)c->compressorDischargeTemperature_bias_resistor;
    s->comp_disch_temp.ch = (p_u8)c->compressorDischargeTemperature_adcChannel;
    s->aux_temp1.c.temp_c[0] = (float)c->auxTempSensor1_tempC_1 * 0.01f;
    s->aux_temp1.c.temp_c[1] = (float)c->auxTempSensor1_tempC_2 * 0.01f;
    s->aux_temp1.c.temp_c[2] = (float)c->auxTempSensor1_tempC_3 * 0.01f;
    s->aux_temp1.c.res_ohm[0] = (float)c->auxTempSensor1_resistance_1;
    s->aux_temp1.c.res_ohm[1] = (float)c->auxTempSensor1_resistance_2;
    s->aux_temp1.c.res_ohm[2] = (float)c->auxTempSensor1_resistance_3;
    s->aux_temp1.c.bias_ohm = (float)c->auxTempSensor1_bias_resistor;
    s->aux_temp1.ch = (p_u8)c->auxTempSensor1_adcChannel;
    s->aux_temp2.c.temp_c[0] = (float)c->auxTempSensor2_tempC_1 * 0.01f;
    s->aux_temp2.c.temp_c[1] = (float)c->auxTempSensor2_tempC_2 * 0.01f;
    s->aux_temp2.c.temp_c[2] = (float)c->auxTempSensor2_tempC_3 * 0.01f;
    s->aux_temp2.c.res_ohm[0] = (float)c->auxTempSensor2_resistance_1;
    s->aux_temp2.c.res_ohm[1] = (float)c->auxTempSensor2_resistance_2;
    s->aux_temp2.c.res_ohm[2] = (float)c->auxTempSensor2_resistance_3;
    s->aux_temp2.c.bias_ohm = (float)c->auxTempSensor2_bias_resistor;
    s->aux_temp2.ch = (p_u8)c->auxTempSensor2_adcChannel;
    s->oil_pressure.ch = (p_u8)c->oilPressure_hwChannel;
    s->oil_pressure.v1 = (float)c->oilPressure_v1 * 0.001f;
    s->oil_pressure.val1 = (float)c->oilPressure_value1 * 0.1f;
    s->oil_pressure.v2 = (float)c->oilPressure_v2 * 0.001f;
    s->oil_pressure.val2 = (float)c->oilPressure_value2 * 0.1f;
    s->fuel_low.ch = (p_u8)c->lowPressureFuel_hwChannel;
    s->fuel_low.v1 = (float)c->lowPressureFuel_v1 * 0.001f;
    s->fuel_low.val1 = (float)c->lowPressureFuel_value1 * 0.1f;
    s->fuel_low.v2 = (float)c->lowPressureFuel_v2 * 0.001f;
    s->fuel_low.val2 = (float)c->lowPressureFuel_value2 * 0.1f;
    s->fuel_high.ch = (p_u8)c->highPressureFuel_hwChannel;
    s->fuel_high.v1 = (float)c->highPressureFuel_v1 * 0.001f;
    s->fuel_high.val1 = (float)c->highPressureFuel_value1;
    s->fuel_high.v2 = (float)c->highPressureFuel_v2 * 0.001f;
    s->fuel_high.val2 = (float)c->highPressureFuel_value2;
    s->ac_pressure.ch = (p_u8)c->acPressure_hwChannel;
    s->ac_pressure.v1 = (float)c->acPressure_v1 * 0.001f;
    s->ac_pressure.val1 = (float)c->acPressure_value1 * 0.1f;
    s->ac_pressure.v2 = (float)c->acPressure_v2 * 0.001f;
    s->ac_pressure.val2 = (float)c->acPressure_value2 * 0.1f;
    s->aux_linear[0].ch = (p_u8)c->auxLinear1_hwChannel;
    s->aux_linear[0].v1 = (float)c->auxLinear1_v1 * 0.001f;
    s->aux_linear[0].val1 = (float)c->auxLinear1_value1 * 0.1f;
    s->aux_linear[0].v2 = (float)c->auxLinear1_v2 * 0.001f;
    s->aux_linear[0].val2 = (float)c->auxLinear1_value2 * 0.1f;
    s->aux_linear[1].ch = (p_u8)c->auxLinear2_hwChannel;
    s->aux_linear[1].v1 = (float)c->auxLinear2_v1 * 0.001f;
    s->aux_linear[1].val1 = (float)c->auxLinear2_value1 * 0.1f;
    s->aux_linear[1].v2 = (float)c->auxLinear2_v2 * 0.001f;
    s->aux_linear[1].val2 = (float)c->auxLinear2_value2 * 0.1f;
    s->aux_linear[2].ch = (p_u8)c->auxLinear3_hwChannel;
    s->aux_linear[2].v1 = (float)c->auxLinear3_v1 * 0.001f;
    s->aux_linear[2].val1 = (float)c->auxLinear3_value1 * 0.1f;
    s->aux_linear[2].v2 = (float)c->auxLinear3_v2 * 0.001f;
    s->aux_linear[2].val2 = (float)c->auxLinear3_value2 * 0.1f;
    s->aux_linear[3].ch = (p_u8)c->auxLinear4_hwChannel;
    s->aux_linear[3].v1 = (float)c->auxLinear4_v1 * 0.001f;
    s->aux_linear[3].val1 = (float)c->auxLinear4_value1 * 0.1f;
    s->aux_linear[3].v2 = (float)c->auxLinear4_v2 * 0.001f;
    s->aux_linear[3].val2 = (float)c->auxLinear4_value2 * 0.1f;
    s->injector_pressure_high = (p_u8)c->injectorPressureType;
    s->afr.ch = (p_u8)c->afr_hwChannel;
    s->afr.ch2 = (p_u8)c->afr_hwChannel2;
    s->afr_type = (p_u8)c->afr_type;
    s->afr.v1 = (float)c->afr_v1 * 0.001f;
    s->afr.afr1 = (float)c->afr_value1 * 0.01f;
    s->afr.v2 = (float)c->afr_v2 * 0.001f;
    s->afr.afr2 = (float)c->afr_value2 * 0.01f;
    s->ego_shift = (float)c->egoValueShift * 0.01f;
    s->afr_alpha = (float)c->afrExpAverageAlpha * 0.0001f;
    s->can_wideband = (p_u8)c->enableAemXSeries;
    s->fuel_level_ch = (p_u8)c->fuelLevelSensor;
    s->fuel_level.alpha = (float)c->fuelLevelAveragingAlpha * 0.0001f;
    s->fuel_level.update_period_s = (float)c->fuelLevelUpdatePeriodSec * 0.001f;
    s->fuel_level.low_v = (float)c->fuelLevelLowThresholdVoltage * 0.01f;
    s->fuel_level.high_v = (float)c->fuelLevelHighThresholdVoltage * 0.01f;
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
    s->pedp.closed = (float)c->throttlePedalUpVoltage * 0.001f;
    s->pedp.open = (float)c->throttlePedalWOTVoltage * 0.001f;
    s->peds.closed = (float)c->throttlePedalSecondaryUpVoltage * 0.001f;
    s->peds.open = (float)c->throttlePedalSecondaryWOTVoltage * 0.001f;
    s->wastegate.closed = (float)c->wastegatePositionClosedVoltage * 0.001f;
    s->wastegate.open = (float)c->wastegatePositionOpenedVoltage * 0.001f;
    s->idle_pos.closed = (float)c->idlePositionMin;
    s->idle_pos.open = (float)c->idlePositionMax;
    s->use_ford_tps = (p_u8)c->useFordRedundantTps;
    s->use_ford_pps = (p_u8)c->useFordRedundantPps;
    s->allow_identical_pps = (p_u8)c->allowIdenticalPps;
    s->tps_sec_max = (float)c->tpsSecondaryMaximum * 0.5f;
    s->pps_sec_max = (float)c->ppsSecondaryMaximum * 0.5f;
    s->etb_split = (float)c->etbSplit * 0.1f;
    s->err_low = (float)c->tpsErrorDetectionTooLow;
    s->err_high = (float)c->tpsErrorDetectionTooHigh;
    s->tps_alpha = (float)c->tpsExpAverageAlpha * 0.0001f;
    s->tps_reset_thr = (float)c->tpsExpAverageResetThreshold * 0.01f;
    s->tps_reset_ms = (float)c->tpsExpAverageResetTimeMs;
    s->pps_alpha = (float)c->ppsExpAverageAlpha * 0.0001f;
    if (c->vssFilterReciprocal != 0)            /* 0 (a page stored before the area existed): the default */
        s->vss_filter_recip = (p_u8)c->vssFilterReciprocal;
    s->rev_per_km = (float)c->driveWheelRevPerKm;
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
    if (s->afr_type != CE_ES_CUSTOM)                /* a known sensor: its own two points */
        (void)ce_ego_preset(&s->afr, s->afr_type);
}

/* factory settings: rusEFI's defaults of every field, taken from the library's own */
void ce_p2_sens_defaults(ce_cfg *c)
{
    ce_scfg d;

    ce_scfg_defaults(&d);
    c->sens_vss_en = (p_u8)d.vss_enabled;
    c->map_sensor_type = (p_u8)d.map.type;
    c->map_sensor_hwChannel = (p_u8)d.map.ch;
    c->map_sensor_lowValue = (ce_t_S16)ce_f2i_round(d.map.low_kpa / 0.1f);
    c->map_sensor_highValue = (ce_t_S16)ce_f2i_round(d.map.high_kpa / 0.1f);
    c->mapLowValueVoltage = (ce_t_U16)ce_f2u(d.map_low_v / 0.001f + 0.5f);
    c->mapHighValueVoltage = (ce_t_U16)ce_f2u(d.map_high_v / 0.001f + 0.5f);
    c->mapErrorDetectionTooLow = (ce_t_S16)ce_f2i_round(d.map_err_low / 0.1f);
    c->mapErrorDetectionTooHigh = (ce_t_S16)ce_f2i_round(d.map_err_high / 0.1f);
    c->baroSensor_type = (p_u8)d.baro.type;
    c->baroSensor_hwChannel = (p_u8)d.baro.ch;
    c->baroSensor_lowValue = (ce_t_S16)ce_f2i_round(d.baro.low_kpa / 0.1f);
    c->baroSensor_highValue = (ce_t_S16)ce_f2i_round(d.baro.high_kpa / 0.1f);
    c->throttleInletPressureChannel = (p_u8)d.throttle_inlet_ch;
    c->compressorDischargePressureChannel = (p_u8)d.compressor_discharge_ch;
    c->useFixedBaroCorrFromMap = (p_u8)d.use_fixed_baro_from_map;
    c->useLinearCltSensor = (p_u8)d.clt_linear;
    c->useLinearIatSensor = (p_u8)d.iat_linear;
    c->cltSensorPulldown = (p_u8)d.clt_pulldown;
    c->iatSensorPulldown = (p_u8)d.iat_pulldown;
    c->clt_tempC_1 = (ce_t_S16)ce_f2i_round(d.clt.c.temp_c[0] / 0.01f);
    c->clt_tempC_2 = (ce_t_S16)ce_f2i_round(d.clt.c.temp_c[1] / 0.01f);
    c->clt_tempC_3 = (ce_t_S16)ce_f2i_round(d.clt.c.temp_c[2] / 0.01f);
    c->clt_resistance_1 = (ce_t_U32)ce_f2u(d.clt.c.res_ohm[0] + 0.5f);
    c->clt_resistance_2 = (ce_t_U32)ce_f2u(d.clt.c.res_ohm[1] + 0.5f);
    c->clt_resistance_3 = (ce_t_U32)ce_f2u(d.clt.c.res_ohm[2] + 0.5f);
    c->clt_bias_resistor = (ce_t_U32)ce_f2u(d.clt.c.bias_ohm + 0.5f);
    c->clt_adcChannel = (p_u8)d.clt.ch;
    c->iat_tempC_1 = (ce_t_S16)ce_f2i_round(d.iat.c.temp_c[0] / 0.01f);
    c->iat_tempC_2 = (ce_t_S16)ce_f2i_round(d.iat.c.temp_c[1] / 0.01f);
    c->iat_tempC_3 = (ce_t_S16)ce_f2i_round(d.iat.c.temp_c[2] / 0.01f);
    c->iat_resistance_1 = (ce_t_U32)ce_f2u(d.iat.c.res_ohm[0] + 0.5f);
    c->iat_resistance_2 = (ce_t_U32)ce_f2u(d.iat.c.res_ohm[1] + 0.5f);
    c->iat_resistance_3 = (ce_t_U32)ce_f2u(d.iat.c.res_ohm[2] + 0.5f);
    c->iat_bias_resistor = (ce_t_U32)ce_f2u(d.iat.c.bias_ohm + 0.5f);
    c->iat_adcChannel = (p_u8)d.iat.ch;
    c->oilTempSensor_tempC_1 = (ce_t_S16)ce_f2i_round(d.oil_temp.c.temp_c[0] / 0.01f);
    c->oilTempSensor_tempC_2 = (ce_t_S16)ce_f2i_round(d.oil_temp.c.temp_c[1] / 0.01f);
    c->oilTempSensor_tempC_3 = (ce_t_S16)ce_f2i_round(d.oil_temp.c.temp_c[2] / 0.01f);
    c->oilTempSensor_resistance_1 = (ce_t_U32)ce_f2u(d.oil_temp.c.res_ohm[0] + 0.5f);
    c->oilTempSensor_resistance_2 = (ce_t_U32)ce_f2u(d.oil_temp.c.res_ohm[1] + 0.5f);
    c->oilTempSensor_resistance_3 = (ce_t_U32)ce_f2u(d.oil_temp.c.res_ohm[2] + 0.5f);
    c->oilTempSensor_bias_resistor = (ce_t_U32)ce_f2u(d.oil_temp.c.bias_ohm + 0.5f);
    c->oilTempSensor_adcChannel = (p_u8)d.oil_temp.ch;
    c->fuelTempSensor_tempC_1 = (ce_t_S16)ce_f2i_round(d.fuel_temp.c.temp_c[0] / 0.01f);
    c->fuelTempSensor_tempC_2 = (ce_t_S16)ce_f2i_round(d.fuel_temp.c.temp_c[1] / 0.01f);
    c->fuelTempSensor_tempC_3 = (ce_t_S16)ce_f2i_round(d.fuel_temp.c.temp_c[2] / 0.01f);
    c->fuelTempSensor_resistance_1 = (ce_t_U32)ce_f2u(d.fuel_temp.c.res_ohm[0] + 0.5f);
    c->fuelTempSensor_resistance_2 = (ce_t_U32)ce_f2u(d.fuel_temp.c.res_ohm[1] + 0.5f);
    c->fuelTempSensor_resistance_3 = (ce_t_U32)ce_f2u(d.fuel_temp.c.res_ohm[2] + 0.5f);
    c->fuelTempSensor_bias_resistor = (ce_t_U32)ce_f2u(d.fuel_temp.c.bias_ohm + 0.5f);
    c->fuelTempSensor_adcChannel = (p_u8)d.fuel_temp.ch;
    c->ambientTempSensor_tempC_1 = (ce_t_S16)ce_f2i_round(d.ambient_temp.c.temp_c[0] / 0.01f);
    c->ambientTempSensor_tempC_2 = (ce_t_S16)ce_f2i_round(d.ambient_temp.c.temp_c[1] / 0.01f);
    c->ambientTempSensor_tempC_3 = (ce_t_S16)ce_f2i_round(d.ambient_temp.c.temp_c[2] / 0.01f);
    c->ambientTempSensor_resistance_1 = (ce_t_U32)ce_f2u(d.ambient_temp.c.res_ohm[0] + 0.5f);
    c->ambientTempSensor_resistance_2 = (ce_t_U32)ce_f2u(d.ambient_temp.c.res_ohm[1] + 0.5f);
    c->ambientTempSensor_resistance_3 = (ce_t_U32)ce_f2u(d.ambient_temp.c.res_ohm[2] + 0.5f);
    c->ambientTempSensor_bias_resistor = (ce_t_U32)ce_f2u(d.ambient_temp.c.bias_ohm + 0.5f);
    c->ambientTempSensor_adcChannel = (p_u8)d.ambient_temp.ch;
    c->compressorDischargeTemperature_tempC_1 = (ce_t_S16)ce_f2i_round(d.comp_disch_temp.c.temp_c[0] / 0.01f);
    c->compressorDischargeTemperature_tempC_2 = (ce_t_S16)ce_f2i_round(d.comp_disch_temp.c.temp_c[1] / 0.01f);
    c->compressorDischargeTemperature_tempC_3 = (ce_t_S16)ce_f2i_round(d.comp_disch_temp.c.temp_c[2] / 0.01f);
    c->compressorDischargeTemperature_resistance_1 = (ce_t_U32)ce_f2u(d.comp_disch_temp.c.res_ohm[0] + 0.5f);
    c->compressorDischargeTemperature_resistance_2 = (ce_t_U32)ce_f2u(d.comp_disch_temp.c.res_ohm[1] + 0.5f);
    c->compressorDischargeTemperature_resistance_3 = (ce_t_U32)ce_f2u(d.comp_disch_temp.c.res_ohm[2] + 0.5f);
    c->compressorDischargeTemperature_bias_resistor = (ce_t_U32)ce_f2u(d.comp_disch_temp.c.bias_ohm + 0.5f);
    c->compressorDischargeTemperature_adcChannel = (p_u8)d.comp_disch_temp.ch;
    c->auxTempSensor1_tempC_1 = (ce_t_S16)ce_f2i_round(d.aux_temp1.c.temp_c[0] / 0.01f);
    c->auxTempSensor1_tempC_2 = (ce_t_S16)ce_f2i_round(d.aux_temp1.c.temp_c[1] / 0.01f);
    c->auxTempSensor1_tempC_3 = (ce_t_S16)ce_f2i_round(d.aux_temp1.c.temp_c[2] / 0.01f);
    c->auxTempSensor1_resistance_1 = (ce_t_U32)ce_f2u(d.aux_temp1.c.res_ohm[0] + 0.5f);
    c->auxTempSensor1_resistance_2 = (ce_t_U32)ce_f2u(d.aux_temp1.c.res_ohm[1] + 0.5f);
    c->auxTempSensor1_resistance_3 = (ce_t_U32)ce_f2u(d.aux_temp1.c.res_ohm[2] + 0.5f);
    c->auxTempSensor1_bias_resistor = (ce_t_U32)ce_f2u(d.aux_temp1.c.bias_ohm + 0.5f);
    c->auxTempSensor1_adcChannel = (p_u8)d.aux_temp1.ch;
    c->auxTempSensor2_tempC_1 = (ce_t_S16)ce_f2i_round(d.aux_temp2.c.temp_c[0] / 0.01f);
    c->auxTempSensor2_tempC_2 = (ce_t_S16)ce_f2i_round(d.aux_temp2.c.temp_c[1] / 0.01f);
    c->auxTempSensor2_tempC_3 = (ce_t_S16)ce_f2i_round(d.aux_temp2.c.temp_c[2] / 0.01f);
    c->auxTempSensor2_resistance_1 = (ce_t_U32)ce_f2u(d.aux_temp2.c.res_ohm[0] + 0.5f);
    c->auxTempSensor2_resistance_2 = (ce_t_U32)ce_f2u(d.aux_temp2.c.res_ohm[1] + 0.5f);
    c->auxTempSensor2_resistance_3 = (ce_t_U32)ce_f2u(d.aux_temp2.c.res_ohm[2] + 0.5f);
    c->auxTempSensor2_bias_resistor = (ce_t_U32)ce_f2u(d.aux_temp2.c.bias_ohm + 0.5f);
    c->auxTempSensor2_adcChannel = (p_u8)d.aux_temp2.ch;
    c->oilPressure_hwChannel = (p_u8)d.oil_pressure.ch;
    c->oilPressure_v1 = (ce_t_U16)ce_f2u(d.oil_pressure.v1 / 0.001f + 0.5f);
    c->oilPressure_value1 = (ce_t_S16)ce_f2i_round(d.oil_pressure.val1 / 0.1f);
    c->oilPressure_v2 = (ce_t_U16)ce_f2u(d.oil_pressure.v2 / 0.001f + 0.5f);
    c->oilPressure_value2 = (ce_t_S16)ce_f2i_round(d.oil_pressure.val2 / 0.1f);
    c->lowPressureFuel_hwChannel = (p_u8)d.fuel_low.ch;
    c->lowPressureFuel_v1 = (ce_t_U16)ce_f2u(d.fuel_low.v1 / 0.001f + 0.5f);
    c->lowPressureFuel_value1 = (ce_t_S16)ce_f2i_round(d.fuel_low.val1 / 0.1f);
    c->lowPressureFuel_v2 = (ce_t_U16)ce_f2u(d.fuel_low.v2 / 0.001f + 0.5f);
    c->lowPressureFuel_value2 = (ce_t_S16)ce_f2i_round(d.fuel_low.val2 / 0.1f);
    c->highPressureFuel_hwChannel = (p_u8)d.fuel_high.ch;
    c->highPressureFuel_v1 = (ce_t_U16)ce_f2u(d.fuel_high.v1 / 0.001f + 0.5f);
    c->highPressureFuel_value1 = (ce_t_S16)ce_f2i_round(d.fuel_high.val1);
    c->highPressureFuel_v2 = (ce_t_U16)ce_f2u(d.fuel_high.v2 / 0.001f + 0.5f);
    c->highPressureFuel_value2 = (ce_t_S16)ce_f2i_round(d.fuel_high.val2);
    c->acPressure_hwChannel = (p_u8)d.ac_pressure.ch;
    c->acPressure_v1 = (ce_t_U16)ce_f2u(d.ac_pressure.v1 / 0.001f + 0.5f);
    c->acPressure_value1 = (ce_t_S16)ce_f2i_round(d.ac_pressure.val1 / 0.1f);
    c->acPressure_v2 = (ce_t_U16)ce_f2u(d.ac_pressure.v2 / 0.001f + 0.5f);
    c->acPressure_value2 = (ce_t_S16)ce_f2i_round(d.ac_pressure.val2 / 0.1f);
    c->auxLinear1_hwChannel = (p_u8)d.aux_linear[0].ch;
    c->auxLinear1_v1 = (ce_t_U16)ce_f2u(d.aux_linear[0].v1 / 0.001f + 0.5f);
    c->auxLinear1_value1 = (ce_t_S16)ce_f2i_round(d.aux_linear[0].val1 / 0.1f);
    c->auxLinear1_v2 = (ce_t_U16)ce_f2u(d.aux_linear[0].v2 / 0.001f + 0.5f);
    c->auxLinear1_value2 = (ce_t_S16)ce_f2i_round(d.aux_linear[0].val2 / 0.1f);
    c->auxLinear2_hwChannel = (p_u8)d.aux_linear[1].ch;
    c->auxLinear2_v1 = (ce_t_U16)ce_f2u(d.aux_linear[1].v1 / 0.001f + 0.5f);
    c->auxLinear2_value1 = (ce_t_S16)ce_f2i_round(d.aux_linear[1].val1 / 0.1f);
    c->auxLinear2_v2 = (ce_t_U16)ce_f2u(d.aux_linear[1].v2 / 0.001f + 0.5f);
    c->auxLinear2_value2 = (ce_t_S16)ce_f2i_round(d.aux_linear[1].val2 / 0.1f);
    c->auxLinear3_hwChannel = (p_u8)d.aux_linear[2].ch;
    c->auxLinear3_v1 = (ce_t_U16)ce_f2u(d.aux_linear[2].v1 / 0.001f + 0.5f);
    c->auxLinear3_value1 = (ce_t_S16)ce_f2i_round(d.aux_linear[2].val1 / 0.1f);
    c->auxLinear3_v2 = (ce_t_U16)ce_f2u(d.aux_linear[2].v2 / 0.001f + 0.5f);
    c->auxLinear3_value2 = (ce_t_S16)ce_f2i_round(d.aux_linear[2].val2 / 0.1f);
    c->auxLinear4_hwChannel = (p_u8)d.aux_linear[3].ch;
    c->auxLinear4_v1 = (ce_t_U16)ce_f2u(d.aux_linear[3].v1 / 0.001f + 0.5f);
    c->auxLinear4_value1 = (ce_t_S16)ce_f2i_round(d.aux_linear[3].val1 / 0.1f);
    c->auxLinear4_v2 = (ce_t_U16)ce_f2u(d.aux_linear[3].v2 / 0.001f + 0.5f);
    c->auxLinear4_value2 = (ce_t_S16)ce_f2i_round(d.aux_linear[3].val2 / 0.1f);
    c->injectorPressureType = (p_u8)d.injector_pressure_high;
    c->afr_hwChannel = (p_u8)d.afr.ch;
    c->afr_hwChannel2 = (p_u8)d.afr.ch2;
    c->afr_type = (p_u8)d.afr_type;
    c->afr_v1 = (ce_t_U16)ce_f2u(d.afr.v1 / 0.001f + 0.5f);
    c->afr_value1 = (ce_t_U16)ce_f2u(d.afr.afr1 / 0.01f + 0.5f);
    c->afr_v2 = (ce_t_U16)ce_f2u(d.afr.v2 / 0.001f + 0.5f);
    c->afr_value2 = (ce_t_U16)ce_f2u(d.afr.afr2 / 0.01f + 0.5f);
    c->egoValueShift = (ce_t_S16)ce_f2i_round(d.ego_shift / 0.01f);
    c->afrExpAverageAlpha = (ce_t_U16)ce_f2u(d.afr_alpha / 0.0001f + 0.5f);
    c->enableAemXSeries = (p_u8)d.can_wideband;
    c->fuelLevelSensor = (p_u8)d.fuel_level_ch;
    c->fuelLevelAveragingAlpha = (ce_t_U16)ce_f2u(d.fuel_level.alpha / 0.0001f + 0.5f);
    c->fuelLevelUpdatePeriodSec = (ce_t_U16)ce_f2u(d.fuel_level.update_period_s / 0.001f + 0.5f);
    c->fuelLevelLowThresholdVoltage = (ce_t_U16)ce_f2u(d.fuel_level.low_v / 0.01f + 0.5f);
    c->fuelLevelHighThresholdVoltage = (ce_t_U16)ce_f2u(d.fuel_level.high_v / 0.01f + 0.5f);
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
    c->throttlePedalUpVoltage = (ce_t_S16)ce_f2i_round(d.pedp.closed / 0.001f);
    c->throttlePedalWOTVoltage = (ce_t_S16)ce_f2i_round(d.pedp.open / 0.001f);
    c->throttlePedalSecondaryUpVoltage = (ce_t_S16)ce_f2i_round(d.peds.closed / 0.001f);
    c->throttlePedalSecondaryWOTVoltage = (ce_t_S16)ce_f2i_round(d.peds.open / 0.001f);
    c->wastegatePositionClosedVoltage = (ce_t_U16)ce_f2u(d.wastegate.closed / 0.001f + 0.5f);
    c->wastegatePositionOpenedVoltage = (ce_t_U16)ce_f2u(d.wastegate.open / 0.001f + 0.5f);
    c->idlePositionMin = (ce_t_U16)ce_f2u(d.idle_pos.closed + 0.5f);
    c->idlePositionMax = (ce_t_U16)ce_f2u(d.idle_pos.open + 0.5f);
    c->useFordRedundantTps = (p_u8)d.use_ford_tps;
    c->useFordRedundantPps = (p_u8)d.use_ford_pps;
    c->allowIdenticalPps = (p_u8)d.allow_identical_pps;
    c->tpsSecondaryMaximum = (ce_t_U08)ce_f2u(d.tps_sec_max / 0.5f + 0.5f);
    c->ppsSecondaryMaximum = (ce_t_U08)ce_f2u(d.pps_sec_max / 0.5f + 0.5f);
    c->etbSplit = (ce_t_U08)ce_f2u(d.etb_split / 0.1f + 0.5f);
    c->tpsErrorDetectionTooLow = (ce_t_S16)ce_f2i_round(d.err_low);
    c->tpsErrorDetectionTooHigh = (ce_t_S16)ce_f2i_round(d.err_high);
    c->tpsExpAverageAlpha = (ce_t_U16)ce_f2u(d.tps_alpha / 0.0001f + 0.5f);
    c->tpsExpAverageResetThreshold = (ce_t_U16)ce_f2u(d.tps_reset_thr / 0.01f + 0.5f);
    c->tpsExpAverageResetTimeMs = (ce_t_U16)ce_f2u(d.tps_reset_ms + 0.5f);
    c->ppsExpAverageAlpha = (ce_t_U16)ce_f2u(d.pps_alpha / 0.0001f + 0.5f);
    c->vssFilterReciprocal = (p_u8)d.vss_filter_recip;
    c->driveWheelRevPerKm = (ce_t_U16)ce_f2u(d.rev_per_km + 0.5f);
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
}

const char *ce_p2_sens_check(const ce_cfg *c)
{
    if (c->sens_en && c->an_div == 0)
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

/* FNV-1a of the settings' bytes (the struct is zeroed first, so its padding is too) */
static p_u32 hash_cfg(const ce_scfg *a)
{
    const unsigned char *x = (const unsigned char *)a;
    p_u32 h = 2166136261UL;
    unsigned i;

    for (i = 0; i < (unsigned)sizeof(*a); i++)
        h = (h ^ (p_u32)x[i]) * 16777619UL;
    return h;
}

static void copy_cfg(ce_scfg *to, const ce_scfg *from)
{
    unsigned char *x = (unsigned char *)to;
    const unsigned char *y = (const unsigned char *)from;
    unsigned i;

    for (i = 0; i < (unsigned)sizeof(*to); i++)
        x[i] = y[i];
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

void ce_p2_sens_slow(ce_engine *e, p_u32 ms, p_u32 now_us, const p_u16 *adc)
{
    const ce_cfg *c = e->cfg;
    ce_sensrt *r = e->sr;
    p_u16 valid = 0;

    if (r == 0)
        return;
    if (!c->sens_en) {
        if (r->run) {
            r->run = 0;                      /* first: the interrupt side stops feeding it */
            ce_sensors_stop(&r->S);
        }
        return;
    }
    r->adc = adc;
    r->volts_per_count = (float)c->vref * 0.001f / 4095.0f;

    /* (re)start when the tune's settings differ from the running ones: rusEFI's
       reconfigureSensors after a burn; checked every 50 ms */
    if (!r->run || ce_time_since(ms, r->chk_ms) >= 50u) {
        ce_scfg t;

        zero_cfg(&t);
        ce_scfg_defaults(&t);
        ce_p2_sens_scfg(c, &t);
        r->chk_ms = ms;
        if (!r->run || hash_cfg(&t) != r->prev_hash) {
            if (!r->init) {
                ce_sensors_init(&r->S);
                r->init = 1;
            } else if (r->run) {
                r->run = 0;                  /* first: the interrupt side stops feeding it */
                ce_sensors_stop(&r->S);
            }
            r->run = 0;
            r->prev_hash = hash_cfg(&t);
            copy_cfg(&r->cfg, &t);
            ce_sensors_time(&r->S, now_us);
            ce_schk_init(&r->S.chk);
            ce_sensors_start(&r->S, &r->cfg);
            ce_sensors_baro_init(&r->S, now_us);
            ce_schk_burn(&r->S.chk, now_us);
            r->run = 1;
        }
    }

    ce_sensors_time(&r->S, now_us);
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

    if (c->sens_use_map && (valid & 1u)) {
        e->map10 = ce_clamp(tenth(val(r, CE_ST_Map, -1, &valid)), 0L, 10000L);
        e->status &= ~(p_u32)CE_ST_MAP_FAIL;
    }
    if (c->sens_use_clt && (valid & 4u)) {
        e->clt10 = ce_clamp(tenth(val(r, CE_ST_Clt, -1, &valid)), -500L, 2500L);
        e->status &= ~(p_u32)CE_ST_CLT_FAIL;
    }
    if (c->sens_use_iat && (valid & 8u)) {
        e->iat10 = ce_clamp(tenth(val(r, CE_ST_Iat, -1, &valid)), -500L, 2500L);
        e->status &= ~(p_u32)CE_ST_IAT_FAIL;
    }
    if (c->sens_use_tps && (valid & 0x1000u)) {
        e->tps10 = ce_clamp(tenth(val(r, CE_ST_Tps1, -1, &valid)), 0L, 1000L);
        e->status &= ~(p_u32)CE_ST_TPS_FAIL;
    }
    if (c->sens_use_lambda && (valid & 0x400u)) {
        e->lam_meas = ce_f2i_round(val(r, CE_ST_Lambda1, -1, &valid) * 1000.0f);
        e->lam_ok = e->lam_meas > 0;
        if (e->lam_ok)
            e->status |= CE_ST_LAMBDA_OK;
    }
    if (c->sens_use_vss && (valid & 0x8000u))
        e->speed10 = ce_clamp(tenth(val(r, CE_ST_VehicleSpeed, -1, &valid)), 0L, 4000L);
}

void ce_p2_sens_vss_edge(ce_engine *e, p_u32 now_us)
{
    if (e->sr != 0 && e->sr->run)
        ce_sensors_vss_edge(&e->sr->S, now_us);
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
    b[379] = (unsigned char)(r->S.config_errors > 255 ? 255 : r->S.config_errors);
    b[380] = 1;
}
