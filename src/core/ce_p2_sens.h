/* ce_p2_sens.h - tune page 2, area "sensors": declarations.
 *
 * Page-2 bytes [4352, 4352 + 1024) and output-channel bytes [336, 336 + 72) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_sens.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_SENS_H
#define CE_P2_SENS_H

#include "port.h"
#include "ce_sensp.h"
#include "ce_mapavg.h"
#include "ce_gear.h"

P_BEGIN_DECLS

#define CE_P2_SENS_OFF      4352
#define CE_P2_SENS_SIZE     1024
#define CE_P2_SENS_BUDGET   856   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_SENS_OCH_OFF  336
#define CE_P2_SENS_OCH_SIZE 72
#define CE_P2_SENS_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_SENS_OCH2_SIZE 0

/* BIT fields: X(name, byte, bit, "off", "on", since), see ce_cfg.h */
#define CE_P2_SENS_BITS(X) \
 X(sens_en, 4352, 0, "off", "on", 1) \
 X(sens_use_map, 4353, 0, "off", "on", 1) \
 X(sens_use_clt, 4354, 0, "off", "on", 1) \
 X(sens_use_iat, 4355, 0, "off", "on", 1) \
 X(sens_use_tps, 4356, 0, "off", "on", 1) \
 X(sens_use_lambda, 4357, 0, "off", "on", 1) \
 X(sens_use_vss, 4358, 0, "off", "on", 1) \
 X(sens_vss_en, 4359, 0, "off", "on", 1) \
 X(useFixedBaroCorrFromMap, 4402, 0, "off", "on", 1) \
 X(useLinearCltSensor, 4403, 0, "off", "on", 1) \
 X(useLinearIatSensor, 4404, 0, "off", "on", 1) \
 X(cltSensorPulldown, 4405, 0, "off", "on", 1) \
 X(iatSensorPulldown, 4406, 0, "off", "on", 1) \
 X(injectorPressureType, 4820, 0, "Low", "High", 1) \
 X(enableAemXSeries, 4848, 0, "off", "on", 1) \
 X(useFordRedundantTps, 4944, 0, "off", "on", 1) \
 X(useFordRedundantPps, 4945, 0, "off", "on", 1) \
 X(allowIdenticalPps, 4946, 0, "off", "on", 1) \
 X(isMapAveragingEnabled, 4992, 0, "disabled", "enabled", 1) \
 X(measureMapOnlyInOneCylinder, 4993, 0, "no", "yes", 1) \
 X(gearDetectionUseOutputShaftSpeed, 4996, 0, "Main Vehicle Speed", "Output Shaft Speed", 1) \
 X(gearDetectionRpmSourceIsInputShaftSpeed, 4997, 0, "Engine RPM", "Input Shaft Speed", 1) \
 X(transmissionSlipDetectionEnabled, 4998, 0, "disabled", "enabled", 1) \
 X(transmissionSlipRpmSourceIsInputShaftSpeed, 4999, 0, "Engine RPM", "Input Shaft Speed", 1) \
 X(clutchDownPin, 5158, 0, "none", "clutch switch", 1)
#define CE_P2_SENS_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_SENS_SINCE(X) /* X(name, rev): fields added after tune revision 0: every sensor field */ \
 X(map_sensor_type, 1) X(map_sensor_hwChannel, 1) X(map_sensor_lowValue, 1) \
 X(map_sensor_highValue, 1) X(mapLowValueVoltage, 1) X(mapHighValueVoltage, 1) \
 X(mapErrorDetectionTooLow, 1) X(mapErrorDetectionTooHigh, 1) X(baroSensor_type, 1) \
 X(baroSensor_hwChannel, 1) X(baroSensor_lowValue, 1) X(baroSensor_highValue, 1) \
 X(throttleInletPressureChannel, 1) X(compressorDischargePressureChannel, 1) X(clt_tempC_1, 1) \
 X(clt_tempC_2, 1) X(clt_tempC_3, 1) X(clt_resistance_1, 1) X(clt_resistance_2, 1) \
 X(clt_resistance_3, 1) X(clt_bias_resistor, 1) X(clt_adcChannel, 1) X(iat_tempC_1, 1) \
 X(iat_tempC_2, 1) X(iat_tempC_3, 1) X(iat_resistance_1, 1) X(iat_resistance_2, 1) \
 X(iat_resistance_3, 1) X(iat_bias_resistor, 1) X(iat_adcChannel, 1) X(oilTempSensor_tempC_1, 1) \
 X(oilTempSensor_tempC_2, 1) X(oilTempSensor_tempC_3, 1) X(oilTempSensor_resistance_1, 1) \
 X(oilTempSensor_resistance_2, 1) X(oilTempSensor_resistance_3, 1) X(oilTempSensor_bias_resistor, 1) \
 X(oilTempSensor_adcChannel, 1) X(fuelTempSensor_tempC_1, 1) X(fuelTempSensor_tempC_2, 1) \
 X(fuelTempSensor_tempC_3, 1) X(fuelTempSensor_resistance_1, 1) X(fuelTempSensor_resistance_2, 1) \
 X(fuelTempSensor_resistance_3, 1) X(fuelTempSensor_bias_resistor, 1) \
 X(fuelTempSensor_adcChannel, 1) X(ambientTempSensor_tempC_1, 1) X(ambientTempSensor_tempC_2, 1) \
 X(ambientTempSensor_tempC_3, 1) X(ambientTempSensor_resistance_1, 1) \
 X(ambientTempSensor_resistance_2, 1) X(ambientTempSensor_resistance_3, 1) \
 X(ambientTempSensor_bias_resistor, 1) X(ambientTempSensor_adcChannel, 1) \
 X(compressorDischargeTemperature_tempC_1, 1) X(compressorDischargeTemperature_tempC_2, 1) \
 X(compressorDischargeTemperature_tempC_3, 1) X(compressorDischargeTemperature_resistance_1, 1) \
 X(compressorDischargeTemperature_resistance_2, 1) X(compressorDischargeTemperature_resistance_3, 1) \
 X(compressorDischargeTemperature_bias_resistor, 1) X(compressorDischargeTemperature_adcChannel, 1) \
 X(auxTempSensor1_tempC_1, 1) X(auxTempSensor1_tempC_2, 1) X(auxTempSensor1_tempC_3, 1) \
 X(auxTempSensor1_resistance_1, 1) X(auxTempSensor1_resistance_2, 1) \
 X(auxTempSensor1_resistance_3, 1) X(auxTempSensor1_bias_resistor, 1) \
 X(auxTempSensor1_adcChannel, 1) X(auxTempSensor2_tempC_1, 1) X(auxTempSensor2_tempC_2, 1) \
 X(auxTempSensor2_tempC_3, 1) X(auxTempSensor2_resistance_1, 1) X(auxTempSensor2_resistance_2, 1) \
 X(auxTempSensor2_resistance_3, 1) X(auxTempSensor2_bias_resistor, 1) \
 X(auxTempSensor2_adcChannel, 1) X(oilPressure_hwChannel, 1) X(oilPressure_v1, 1) \
 X(oilPressure_value1, 1) X(oilPressure_v2, 1) X(oilPressure_value2, 1) \
 X(lowPressureFuel_hwChannel, 1) X(lowPressureFuel_v1, 1) X(lowPressureFuel_value1, 1) \
 X(lowPressureFuel_v2, 1) X(lowPressureFuel_value2, 1) X(highPressureFuel_hwChannel, 1) \
 X(highPressureFuel_v1, 1) X(highPressureFuel_value1, 1) X(highPressureFuel_v2, 1) \
 X(highPressureFuel_value2, 1) X(acPressure_hwChannel, 1) X(acPressure_v1, 1) \
 X(acPressure_value1, 1) X(acPressure_v2, 1) X(acPressure_value2, 1) X(auxLinear1_hwChannel, 1) \
 X(auxLinear1_v1, 1) X(auxLinear1_value1, 1) X(auxLinear1_v2, 1) X(auxLinear1_value2, 1) \
 X(auxLinear2_hwChannel, 1) X(auxLinear2_v1, 1) X(auxLinear2_value1, 1) X(auxLinear2_v2, 1) \
 X(auxLinear2_value2, 1) X(auxLinear3_hwChannel, 1) X(auxLinear3_v1, 1) X(auxLinear3_value1, 1) \
 X(auxLinear3_v2, 1) X(auxLinear3_value2, 1) X(auxLinear4_hwChannel, 1) X(auxLinear4_v1, 1) \
 X(auxLinear4_value1, 1) X(auxLinear4_v2, 1) X(auxLinear4_value2, 1) X(afr_hwChannel, 1) \
 X(afr_hwChannel2, 1) X(afr_type, 1) X(afr_v1, 1) X(afr_value1, 1) X(afr_v2, 1) X(afr_value2, 1) \
 X(egoValueShift, 1) X(afrExpAverageAlpha, 1) X(fuelLevelSensor, 1) X(fuelLevelAveragingAlpha, 1) \
 X(fuelLevelUpdatePeriodSec, 1) X(fuelLevelLowThresholdVoltage, 1) \
 X(fuelLevelHighThresholdVoltage, 1) X(tps1_1AdcChannel, 1) X(tps1_2AdcChannel, 1) \
 X(tps2_1AdcChannel, 1) X(tps2_2AdcChannel, 1) X(throttlePedalPositionAdcChannel, 1) \
 X(throttlePedalPositionSecondAdcChannel, 1) X(wastegatePositionSensor, 1) X(idlePositionChannel, 1) \
 X(tpsMin, 1) X(tpsMax, 1) X(tps1SecondaryMin, 1) X(tps1SecondaryMax, 1) X(tps2Min, 1) X(tps2Max, 1) \
 X(tps2SecondaryMin, 1) X(tps2SecondaryMax, 1) X(throttlePedalUpVoltage, 1) \
 X(throttlePedalWOTVoltage, 1) X(throttlePedalSecondaryUpVoltage, 1) \
 X(throttlePedalSecondaryWOTVoltage, 1) X(wastegatePositionClosedVoltage, 1) \
 X(wastegatePositionOpenedVoltage, 1) X(idlePositionMin, 1) X(idlePositionMax, 1) \
 X(tpsSecondaryMaximum, 1) X(ppsSecondaryMaximum, 1) X(etbSplit, 1) X(tpsErrorDetectionTooLow, 1) \
 X(tpsErrorDetectionTooHigh, 1) X(tpsExpAverageAlpha, 1) X(tpsExpAverageResetThreshold, 1) \
 X(tpsExpAverageResetTimeMs, 1) X(ppsExpAverageAlpha, 1) X(vssFilterReciprocal, 1) \
 X(FuelHighPressureSentType, 16) X(FuelHighPressureSentInput, 16) \
 X(driveWheelRevPerKm, 1) X(vssGearRatio, 1) X(vssToothCount, 1) X(totalGearsCount, 1) \
 X(transmissionSlipMinVss, 1) X(mapMinBufferLength, 1) X(mapExpAverageAlpha, 1) X(finalGearRatio, 1) \
 X(fuelLevelBins, 1) X(fuelLevelValues, 1) X(auxAnalogInputs, 1) X(map_samplingAngleBins, 1) \
 X(map_samplingAngle, 1) X(map_samplingWindowBins, 1) X(map_samplingWindow, 1) X(gearRatio, 1) \
 X(cel_battery_min_v, 21) \
 X(cel_battery_max_v, 21) \
 X(cel_map_min_v, 21) \
 X(cel_map_max_v, 21) \
 X(cel_iat_min_v, 21) \
 X(cel_iat_max_v, 21) \
 X(cel_tps_min_v, 21) \
 X(cel_tps_max_v, 21) \
 X(adcVcc, 24) X(customSentTpsMin, 24) X(customSentTpsMax, 24) X(sentInputPins1, 24) \
 X(accelerometerCsPin, 24) X(dacOutputPins1, 24) X(dacOutputPins2, 24) X(max31855_cs1, 24) \
 X(max31855_cs2, 24) X(max31855_cs3, 24) X(max31855_cs4, 24) X(max31855_cs5, 24) \
 X(max31855_cs6, 24) X(max31855_cs7, 24) X(max31855_cs8, 24) X(sentEtbType, 24) \
 X(EtbSentInput, 24) X(accelerometerCsPinMode, 24) X(accelerometerSpiDevice, 24) X(max31855spiDevice, 24)
#define CE_P2_SENS_SCALARS(X) \
 X(map_sensor_type, U08, 4360, "", "1", "0", "16", 0, "\"Custom\", \"DENSO183\", \"MPX4250\", \"HONDA3BAR\", \"DODGE_NEON_2003\", \"SUBY_DENSO\", \"GM_3_BAR\", \"MPX4100\", \"TOYOTA_89420_02010\", \"MPX4250A\", \"BOSCH_2_5\", \"MAZDA_1_BAR\", \"GM_2_BAR\", \"GM_1_BAR\", \"MPXH6400\", \"MPXH6300\", \"BOSCH_3_BAR\"") \
 X(map_sensor_hwChannel, U08, 4361, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(map_sensor_lowValue, F32, 4364, "kPa", "1", "-400", "800", 2, "") \
 X(map_sensor_highValue, F32, 4368, "kPa", "1", "-400", "800", 2, "") \
 X(mapLowValueVoltage, F32, 4372, "V", "1", "0", "10", 2, "") \
 X(mapHighValueVoltage, F32, 4376, "V", "1", "0", "10", 2, "") \
 X(mapErrorDetectionTooLow, F32, 4380, "kPa", "1", "-100", "100", 2, "") \
 X(mapErrorDetectionTooHigh, F32, 4384, "kPa", "1", "-100", "800", 2, "") \
 X(baroSensor_type, U08, 4388, "", "1", "0", "16", 0, "\"Custom\", \"DENSO183\", \"MPX4250\", \"HONDA3BAR\", \"DODGE_NEON_2003\", \"SUBY_DENSO\", \"GM_3_BAR\", \"MPX4100\", \"TOYOTA_89420_02010\", \"MPX4250A\", \"BOSCH_2_5\", \"MAZDA_1_BAR\", \"GM_2_BAR\", \"GM_1_BAR\", \"MPXH6400\", \"MPXH6300\", \"BOSCH_3_BAR\"") \
 X(baroSensor_hwChannel, U08, 4389, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(baroSensor_lowValue, F32, 4392, "kPa", "1", "-400", "800", 2, "") \
 X(baroSensor_highValue, F32, 4396, "kPa", "1", "-400", "800", 2, "") \
 X(throttleInletPressureChannel, U08, 4400, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(compressorDischargePressureChannel, U08, 4401, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(clt_tempC_1, F32, 4408, "C", "1", "-55", "200", 1, "") \
 X(clt_tempC_2, F32, 4412, "C", "1", "-55", "200", 1, "") \
 X(clt_tempC_3, F32, 4416, "C", "1", "-55", "200", 1, "") \
 X(clt_resistance_1, F32, 4420, "Ohm", "1", "0", "1000000", 1, "") \
 X(clt_resistance_2, F32, 4424, "Ohm", "1", "0", "1000000", 1, "") \
 X(clt_resistance_3, F32, 4428, "Ohm", "1", "0", "1000000", 1, "") \
 X(clt_bias_resistor, F32, 4432, "Ohm", "1", "0", "200000", 1, "") \
 X(clt_adcChannel, U08, 4436, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(iat_tempC_1, F32, 4440, "C", "1", "-55", "200", 1, "") \
 X(iat_tempC_2, F32, 4444, "C", "1", "-55", "200", 1, "") \
 X(iat_tempC_3, F32, 4448, "C", "1", "-55", "200", 1, "") \
 X(iat_resistance_1, F32, 4452, "Ohm", "1", "0", "1000000", 1, "") \
 X(iat_resistance_2, F32, 4456, "Ohm", "1", "0", "1000000", 1, "") \
 X(iat_resistance_3, F32, 4460, "Ohm", "1", "0", "1000000", 1, "") \
 X(iat_bias_resistor, F32, 4464, "Ohm", "1", "0", "200000", 1, "") \
 X(iat_adcChannel, U08, 4468, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(oilTempSensor_tempC_1, F32, 4472, "C", "1", "-55", "200", 1, "") \
 X(oilTempSensor_tempC_2, F32, 4476, "C", "1", "-55", "200", 1, "") \
 X(oilTempSensor_tempC_3, F32, 4480, "C", "1", "-55", "200", 1, "") \
 X(oilTempSensor_resistance_1, F32, 4484, "Ohm", "1", "0", "1000000", 1, "") \
 X(oilTempSensor_resistance_2, F32, 4488, "Ohm", "1", "0", "1000000", 1, "") \
 X(oilTempSensor_resistance_3, F32, 4492, "Ohm", "1", "0", "1000000", 1, "") \
 X(oilTempSensor_bias_resistor, F32, 4496, "Ohm", "1", "0", "200000", 1, "") \
 X(oilTempSensor_adcChannel, U08, 4500, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(fuelTempSensor_tempC_1, F32, 4504, "C", "1", "-55", "200", 1, "") \
 X(fuelTempSensor_tempC_2, F32, 4508, "C", "1", "-55", "200", 1, "") \
 X(fuelTempSensor_tempC_3, F32, 4512, "C", "1", "-55", "200", 1, "") \
 X(fuelTempSensor_resistance_1, F32, 4516, "Ohm", "1", "0", "1000000", 1, "") \
 X(fuelTempSensor_resistance_2, F32, 4520, "Ohm", "1", "0", "1000000", 1, "") \
 X(fuelTempSensor_resistance_3, F32, 4524, "Ohm", "1", "0", "1000000", 1, "") \
 X(fuelTempSensor_bias_resistor, F32, 4528, "Ohm", "1", "0", "200000", 1, "") \
 X(fuelTempSensor_adcChannel, U08, 4532, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(ambientTempSensor_tempC_1, F32, 4536, "C", "1", "-55", "200", 1, "") \
 X(ambientTempSensor_tempC_2, F32, 4540, "C", "1", "-55", "200", 1, "") \
 X(ambientTempSensor_tempC_3, F32, 4544, "C", "1", "-55", "200", 1, "") \
 X(ambientTempSensor_resistance_1, F32, 4548, "Ohm", "1", "0", "1000000", 1, "") \
 X(ambientTempSensor_resistance_2, F32, 4552, "Ohm", "1", "0", "1000000", 1, "") \
 X(ambientTempSensor_resistance_3, F32, 4556, "Ohm", "1", "0", "1000000", 1, "") \
 X(ambientTempSensor_bias_resistor, F32, 4560, "Ohm", "1", "0", "200000", 1, "") \
 X(ambientTempSensor_adcChannel, U08, 4564, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(compressorDischargeTemperature_tempC_1, F32, 4568, "C", "1", "-55", "200", 1, "") \
 X(compressorDischargeTemperature_tempC_2, F32, 4572, "C", "1", "-55", "200", 1, "") \
 X(compressorDischargeTemperature_tempC_3, F32, 4576, "C", "1", "-55", "200", 1, "") \
 X(compressorDischargeTemperature_resistance_1, F32, 4580, "Ohm", "1", "0", "1000000", 1, "") \
 X(compressorDischargeTemperature_resistance_2, F32, 4584, "Ohm", "1", "0", "1000000", 1, "") \
 X(compressorDischargeTemperature_resistance_3, F32, 4588, "Ohm", "1", "0", "1000000", 1, "") \
 X(compressorDischargeTemperature_bias_resistor, F32, 4592, "Ohm", "1", "0", "200000", 1, "") \
 X(compressorDischargeTemperature_adcChannel, U08, 4596, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxTempSensor1_tempC_1, F32, 4600, "C", "1", "-55", "200", 1, "") \
 X(auxTempSensor1_tempC_2, F32, 4604, "C", "1", "-55", "200", 1, "") \
 X(auxTempSensor1_tempC_3, F32, 4608, "C", "1", "-55", "200", 1, "") \
 X(auxTempSensor1_resistance_1, F32, 4612, "Ohm", "1", "0", "1000000", 1, "") \
 X(auxTempSensor1_resistance_2, F32, 4616, "Ohm", "1", "0", "1000000", 1, "") \
 X(auxTempSensor1_resistance_3, F32, 4620, "Ohm", "1", "0", "1000000", 1, "") \
 X(auxTempSensor1_bias_resistor, F32, 4624, "Ohm", "1", "0", "200000", 1, "") \
 X(auxTempSensor1_adcChannel, U08, 4628, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxTempSensor2_tempC_1, F32, 4632, "C", "1", "-55", "200", 1, "") \
 X(auxTempSensor2_tempC_2, F32, 4636, "C", "1", "-55", "200", 1, "") \
 X(auxTempSensor2_tempC_3, F32, 4640, "C", "1", "-55", "200", 1, "") \
 X(auxTempSensor2_resistance_1, F32, 4644, "Ohm", "1", "0", "1000000", 1, "") \
 X(auxTempSensor2_resistance_2, F32, 4648, "Ohm", "1", "0", "1000000", 1, "") \
 X(auxTempSensor2_resistance_3, F32, 4652, "Ohm", "1", "0", "1000000", 1, "") \
 X(auxTempSensor2_bias_resistor, F32, 4656, "Ohm", "1", "0", "200000", 1, "") \
 X(auxTempSensor2_adcChannel, U08, 4660, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(oilPressure_hwChannel, U08, 4661, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(oilPressure_v1, F32, 4664, "V", "1", "0", "10", 2, "") \
 X(oilPressure_value1, F32, 4668, "", "1", "-100000", "1000000", 2, "") \
 X(oilPressure_v2, F32, 4672, "V", "1", "0", "10", 2, "") \
 X(oilPressure_value2, F32, 4676, "", "1", "-100000", "1000000", 2, "") \
 X(lowPressureFuel_hwChannel, U08, 4680, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(lowPressureFuel_v1, F32, 4684, "V", "1", "0", "10", 2, "") \
 X(lowPressureFuel_value1, F32, 4688, "", "1", "-100000", "1000000", 2, "") \
 X(lowPressureFuel_v2, F32, 4692, "V", "1", "0", "10", 2, "") \
 X(lowPressureFuel_value2, F32, 4696, "", "1", "-100000", "1000000", 2, "") \
 X(highPressureFuel_hwChannel, U08, 4700, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(highPressureFuel_v1, F32, 4704, "V", "1", "0", "10", 2, "") \
 X(highPressureFuel_value1, F32, 4708, "", "1", "-100000", "1000000", 2, "") \
 X(highPressureFuel_v2, F32, 4712, "V", "1", "0", "10", 2, "") \
 X(highPressureFuel_value2, F32, 4716, "", "1", "-100000", "1000000", 2, "") \
 X(acPressure_hwChannel, U08, 4720, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(acPressure_v1, F32, 4724, "V", "1", "0", "10", 2, "") \
 X(acPressure_value1, F32, 4728, "", "1", "-100000", "1000000", 2, "") \
 X(acPressure_v2, F32, 4732, "V", "1", "0", "10", 2, "") \
 X(acPressure_value2, F32, 4736, "", "1", "-100000", "1000000", 2, "") \
 X(auxLinear1_hwChannel, U08, 4740, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxLinear1_v1, F32, 4744, "V", "1", "0", "10", 2, "") \
 X(auxLinear1_value1, F32, 4748, "", "1", "-100000", "1000000", 2, "") \
 X(auxLinear1_v2, F32, 4752, "V", "1", "0", "10", 2, "") \
 X(auxLinear1_value2, F32, 4756, "", "1", "-100000", "1000000", 2, "") \
 X(auxLinear2_hwChannel, U08, 4760, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxLinear2_v1, F32, 4764, "V", "1", "0", "10", 2, "") \
 X(auxLinear2_value1, F32, 4768, "", "1", "-100000", "1000000", 2, "") \
 X(auxLinear2_v2, F32, 4772, "V", "1", "0", "10", 2, "") \
 X(auxLinear2_value2, F32, 4776, "", "1", "-100000", "1000000", 2, "") \
 X(auxLinear3_hwChannel, U08, 4780, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxLinear3_v1, F32, 4784, "V", "1", "0", "10", 2, "") \
 X(auxLinear3_value1, F32, 4788, "", "1", "-100000", "1000000", 2, "") \
 X(auxLinear3_v2, F32, 4792, "V", "1", "0", "10", 2, "") \
 X(auxLinear3_value2, F32, 4796, "", "1", "-100000", "1000000", 2, "") \
 X(auxLinear4_hwChannel, U08, 4800, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxLinear4_v1, F32, 4804, "V", "1", "0", "10", 2, "") \
 X(auxLinear4_value1, F32, 4808, "", "1", "-100000", "1000000", 2, "") \
 X(auxLinear4_v2, F32, 4812, "V", "1", "0", "10", 2, "") \
 X(auxLinear4_value2, F32, 4816, "", "1", "-100000", "1000000", 2, "") \
 X(afr_hwChannel, U08, 4821, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(afr_hwChannel2, U08, 4822, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(afr_type, U08, 4823, "", "1", "0", "6", 0, "\"BPSX\", \"Innovate\", \"14Point7\", \"INVALID\", \"PLX\", \"Custom\", \"AEM\"") \
 X(afr_v1, F32, 4824, "V", "1", "0", "10", 2, "") \
 X(afr_value1, F32, 4828, "AFR", "1", "0", "1000", 2, "") \
 X(afr_v2, F32, 4832, "V", "1", "0", "10", 2, "") \
 X(afr_value2, F32, 4836, "AFR", "1", "0", "1000", 2, "") \
 X(egoValueShift, F32, 4840, "", "1", "-10", "10", 2, "") \
 X(afrExpAverageAlpha, F32, 4844, "", "1", "0", "1", 4, "") \
 X(fuelLevelSensor, U08, 4849, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(fuelLevelAveragingAlpha, F32, 4852, "", "1", "0", "1", 4, "") \
 X(fuelLevelUpdatePeriodSec, F32, 4856, "s", "1", "0", "60000", 3, "") \
 X(fuelLevelLowThresholdVoltage, F32, 4860, "V", "1", "0", "10", 2, "") \
 X(fuelLevelHighThresholdVoltage, F32, 4864, "V", "1", "0", "10", 2, "") \
 X(tps1_1AdcChannel, U08, 4892, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(tps1_2AdcChannel, U08, 4893, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(tps2_1AdcChannel, U08, 4894, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(tps2_2AdcChannel, U08, 4895, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(throttlePedalPositionAdcChannel, U08, 4896, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(throttlePedalPositionSecondAdcChannel, U08, 4897, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(wastegatePositionSensor, U08, 4898, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(idlePositionChannel, U08, 4899, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(tpsMin, S16, 4900, "V", "0.005", "0", "5", 2, "") \
 X(tpsMax, S16, 4902, "V", "0.005", "0", "5", 2, "") \
 X(tps1SecondaryMin, S16, 4904, "V", "0.005", "0", "5", 2, "") \
 X(tps1SecondaryMax, S16, 4906, "V", "0.005", "0", "5", 2, "") \
 X(tps2Min, S16, 4908, "V", "0.005", "0", "5", 2, "") \
 X(tps2Max, S16, 4910, "V", "0.005", "0", "5", 2, "") \
 X(tps2SecondaryMin, S16, 4912, "V", "0.005", "0", "5", 2, "") \
 X(tps2SecondaryMax, S16, 4914, "V", "0.005", "0", "5", 2, "") \
 X(throttlePedalUpVoltage, F32, 4916, "V", "1", "-6", "6", 2, "") \
 X(throttlePedalWOTVoltage, F32, 4920, "V", "1", "-6", "6", 2, "") \
 X(throttlePedalSecondaryUpVoltage, F32, 4924, "V", "1", "-6", "6", 2, "") \
 X(throttlePedalSecondaryWOTVoltage, F32, 4928, "V", "1", "-6", "6", 2, "") \
 X(wastegatePositionClosedVoltage, F32, 4932, "V", "1", "0", "10", 2, "") \
 X(wastegatePositionOpenedVoltage, F32, 4936, "V", "1", "0", "10", 2, "") \
 X(idlePositionMin, U16, 4940, "mv", "1", "0", "5000", 0, "") \
 X(idlePositionMax, U16, 4942, "mv", "1", "0", "5000", 0, "") \
 X(tpsSecondaryMaximum, U08, 4947, "%", "0.5", "0", "100", 1, "") \
 X(ppsSecondaryMaximum, U08, 4948, "%", "0.5", "0", "100", 1, "") \
 X(etbSplit, U08, 4949, "%", "0.1", "0", "5", 1, "") \
 X(tpsErrorDetectionTooLow, S16, 4950, "%", "1", "-100", "100", 0, "") \
 X(tpsErrorDetectionTooHigh, S16, 4952, "%", "1", "0", "200", 0, "") \
 X(tpsExpAverageAlpha, F32, 4956, "", "1", "0", "1", 3, "") \
 X(tpsExpAverageResetThreshold, F32, 4960, "%", "1", "0", "100", 1, "") \
 X(tpsExpAverageResetTimeMs, F32, 4964, "ms", "1", "0", "1000", 0, "") \
 X(ppsExpAverageAlpha, F32, 4968, "", "1", "0", "1", 4, "") \
 X(FuelHighPressureSentType, U08, 5159, "", "1", "0", "2", 0, "\"None\", \"GM type\", \"Custom\"") \
 X(FuelHighPressureSentInput, U08, 5160, "", "1", "0", "7", 0, "\"None\", \"SENT input 1\", \"SENT input 2\", \"SENT input 3\", \"SENT input 4\", \"SENT input 5\", \"SENT input 6\", \"SENT input 7\"") \
 X(vssFilterReciprocal, U08, 4972, "", "1", "3", "200", 0, "") \
 X(driveWheelRevPerKm, F32, 4976, "rev/km", "1", "0", "1000", 1, "") \
 X(vssGearRatio, U16, 4980, "", "0.001", "0", "65", 3, "") \
 X(vssToothCount, U08, 4982, "", "1", "0", "255", 0, "") \
 X(totalGearsCount, U08, 4994, "", "1", "0", "10", 0, "") \
 X(transmissionSlipMinVss, U08, 4995, "km/h", "1", "0", "100", 0, "") \
 X(mapMinBufferLength, U32, 5000, "count", "1", "0", "24", 0, "") \
 X(mapExpAverageAlpha, F32, 5004, "", "1", "0", "1", 3, "") \
 X(finalGearRatio, U16, 5156, "ratio", "0.01", "0", "10", 2, "") \
 X(cel_battery_min_v, U08, 5161, "V", "0.1", "0", "25", 1, "") \
 X(cel_battery_max_v, U08, 5162, "V", "0.1", "0", "25", 1, "") \
 X(cel_map_min_v, U08, 5163, "V", "0.02", "0", "5", 2, "") \
 X(cel_map_max_v, U08, 5164, "V", "0.02", "0", "5", 2, "") \
 X(cel_iat_min_v, U08, 5165, "V", "0.02", "0", "5", 2, "") \
 X(cel_iat_max_v, U08, 5166, "V", "0.02", "0", "5", 2, "") \
 X(cel_tps_min_v, U08, 5167, "V", "0.02", "0", "5", 2, "") \
 X(cel_tps_max_v, U08, 5168, "V", "0.02", "0", "5", 2, "") \
 X(adcVcc, F32, 5320, "volts", "1", "0", "6", 3, "") \
 X(customSentTpsMin, U16, 5324, "", "1", "0", "32000", 0, "") \
 X(customSentTpsMax, U16, 5326, "", "1", "0", "32000", 0, "") \
 X(sentInputPins1, U16, 5328, "", "1", "0", "32", 0, "") \
 X(accelerometerCsPin, U16, 5330, "", "1", "0", "32", 0, "") \
 X(dacOutputPins1, U16, 5332, "", "1", "0", "32", 0, "") \
 X(dacOutputPins2, U16, 5334, "", "1", "0", "32", 0, "") \
 X(max31855_cs1, U16, 5336, "", "1", "0", "32", 0, "") \
 X(max31855_cs2, U16, 5338, "", "1", "0", "32", 0, "") \
 X(max31855_cs3, U16, 5340, "", "1", "0", "32", 0, "") \
 X(max31855_cs4, U16, 5342, "", "1", "0", "32", 0, "") \
 X(max31855_cs5, U16, 5344, "", "1", "0", "32", 0, "") \
 X(max31855_cs6, U16, 5346, "", "1", "0", "32", 0, "") \
 X(max31855_cs7, U16, 5348, "", "1", "0", "32", 0, "") \
 X(max31855_cs8, U16, 5350, "", "1", "0", "32", 0, "") \
 X(sentEtbType, U08, 5352, "", "1", "0", "3", 0, "\"None\", \"GM type 1\", \"Ford type 1\", \"Custom\"") \
 X(EtbSentInput, U08, 5353, "", "1", "0", "7", 0, "\"None\", \"SENT input 1\", \"SENT input 2\", \"SENT input 3\", \"SENT input 4\", \"SENT input 5\", \"SENT input 6\", \"SENT input 7\"") \
 X(accelerometerCsPinMode, U08, 5354, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(accelerometerSpiDevice, U08, 5355, "", "1", "0", "6", 0, "\"Off\", \"SPI1\", \"SPI2\", \"SPI3\", \"SPI4\", \"SPI5\", \"SPI6\"") \
 X(max31855spiDevice, U08, 5356, "", "1", "0", "6", 0, "\"Off\", \"SPI1\", \"SPI2\", \"SPI3\", \"SPI4\", \"SPI5\", \"SPI6\"")
/* the ADC input of every sensor: which pin a sensor reads is hardware, so a change is applied with
   the engine stopped and the library is reconfigured at the restart (docs/TUNE_LAYOUT.md) */
#define CE_P2_SENS_RESTART(X) \
 X(map_sensor_hwChannel) X(baroSensor_hwChannel) X(throttleInletPressureChannel) \
 X(compressorDischargePressureChannel) X(clt_adcChannel) X(iat_adcChannel) \
 X(oilTempSensor_adcChannel) X(fuelTempSensor_adcChannel) X(ambientTempSensor_adcChannel) \
 X(compressorDischargeTemperature_adcChannel) X(auxTempSensor1_adcChannel) \
 X(auxTempSensor2_adcChannel) X(oilPressure_hwChannel) X(lowPressureFuel_hwChannel) \
 X(highPressureFuel_hwChannel) X(acPressure_hwChannel) X(auxLinear1_hwChannel) \
 X(auxLinear2_hwChannel) X(auxLinear3_hwChannel) X(auxLinear4_hwChannel) X(afr_hwChannel) \
 X(afr_hwChannel2) X(fuelLevelSensor) X(tps1_1AdcChannel) X(tps1_2AdcChannel) \
 X(tps2_1AdcChannel) X(tps2_2AdcChannel) X(throttlePedalPositionAdcChannel) \
 X(throttlePedalPositionSecondAdcChannel) X(wastegatePositionSensor) X(idlePositionChannel) \
 X(auxAnalogInputs) \
 X(sentInputPins1) X(accelerometerCsPin) X(dacOutputPins1) X(dacOutputPins2) \
 X(max31855_cs1) X(max31855_cs2) X(max31855_cs3) X(max31855_cs4) \
 X(max31855_cs5) X(max31855_cs6) X(max31855_cs7) X(max31855_cs8) \
 X(sentEtbType) X(EtbSentInput) X(accelerometerCsPinMode) X(accelerometerSpiDevice) \
 X(max31855spiDevice)
#define CE_P2_SENS_F(X)   /* X(name, factor): the rusEFI floats are F32, read as c->name; scaled: */ \
 X(finalGearRatio, 0.01f) \
 X(cel_battery_min_v, 0.1f) \
 X(cel_battery_max_v, 0.1f) \
 X(cel_map_min_v, 0.02f) \
 X(cel_map_max_v, 0.02f) \
 X(cel_iat_min_v, 0.02f) \
 X(cel_iat_max_v, 0.02f) \
 X(cel_tps_min_v, 0.02f) \
 X(cel_tps_max_v, 0.02f)
/* rusEFI reads its scaled_channel<uint16_t, 100, 1> ratios as raw * (float(1) / 100) = raw * 0.01f,
   not raw / 100.0f (they differ in the last bit for about a quarter of the values) */
#define CE_F_finalGearRatio(c)  ((float)(c)->finalGearRatio * 0.01f)
#define CE_F_gearRatio(c, i)    ((float)(c)->gearRatio[i] * 0.01f)
#define CE_P2_SENS_ARRAYS(X) \
 X(fuelLevelBins, U16, 4868, 8, 1, "V", "0.001", "0", "5", 3) \
 X(fuelLevelValues, U08, 4884, 8, 1, "%", "1", "0", "100", 0) \
 X(auxAnalogInputs, U08, 4983, 8, 1, "", "1", "0", "10", 0) \
 X(map_samplingAngleBins, F32, 5008, 8, 1, "RPM", "1", "0", "18000", 2) \
 X(map_samplingAngle, F32, 5040, 8, 1, "deg", "1", "-720", "720", 2) \
 X(map_samplingWindowBins, F32, 5072, 8, 1, "RPM", "1", "0", "18000", 2) \
 X(map_samplingWindow, F32, 5104, 8, 1, "deg", "1", "-720", "720", 2) \
 X(gearRatio, U16, 5136, 10, 1, "ratio", "0.01", "0", "30", 2)
#define CE_F_cel_battery_min_v(c) ((float)(c)->cel_battery_min_v * 0.1f)
#define CE_F_cel_battery_max_v(c) ((float)(c)->cel_battery_max_v * 0.1f)
#define CE_F_cel_map_min_v(c) ((float)(c)->cel_map_min_v * 0.02f)
#define CE_F_cel_map_max_v(c) ((float)(c)->cel_map_max_v * 0.02f)
#define CE_F_cel_iat_min_v(c) ((float)(c)->cel_iat_min_v * 0.02f)
#define CE_F_cel_iat_max_v(c) ((float)(c)->cel_iat_max_v * 0.02f)
#define CE_F_cel_tps_min_v(c) ((float)(c)->cel_tps_min_v * 0.02f)
#define CE_F_cel_tps_max_v(c) ((float)(c)->cel_tps_max_v * 0.02f)
#define CE_P2_SENS_OCH(X) \
 X(sens_map,       S16, 336, "kPa",  "0.1",   1) \
 X(sens_baro,      S16, 338, "kPa",  "0.1",   1) \
 X(sens_clt,       S16, 340, "C",    "0.1",   1) \
 X(sens_iat,       S16, 342, "C",    "0.1",   1) \
 X(sens_oil_temp,  S16, 344, "C",    "0.1",   1) \
 X(sens_fuel_temp, S16, 346, "C",    "0.1",   1) \
 X(sens_oil_press, S16, 348, "kPa",  "0.1",   1) \
 X(sens_fuel_low,  S16, 350, "kPa",  "0.1",   1) \
 X(sens_fuel_high, S16, 352, "kPa",  "1",     0) \
 X(sens_fuel_level, S16, 354, "%",   "0.1",   1) \
 X(sens_lambda1,   U16, 356, "",     "0.001", 3) \
 X(sens_lambda2,   U16, 358, "",     "0.001", 3) \
 X(sens_tps1,      S16, 360, "%",    "0.1",   1) \
 X(sens_tps2,      S16, 362, "%",    "0.1",   1) \
 X(sens_pedal,     S16, 364, "%",    "0.1",   1) \
 X(sens_intent,    S16, 366, "%",    "0.1",   1) \
 X(sens_vss,       S16, 368, "km/h", "0.1",   1) \
 X(sens_aux1,      S16, 370, "V",    "0.001", 3) \
 X(sens_aux2,      S16, 372, "V",    "0.001", 3) \
 X(sens_ambient,   S16, 374, "C",    "0.1",   1) \
 X(sens_valid,     U16, 376, "",     "1",     0) \
 X(sens_faults,    U08, 378, "",     "1",     0) \
 X(sens_cfg_errors, U08, 379, "",    "1",     0) \
 X(sens_running,   U08, 380, "",     "1",     0) \
 X(isMapAveraging, U08, 381, "",     "1",     0) \
 X(isMapValid,     U08, 382, "",     "1",     0) \
 X(instantMAPValue, U16, 383, "kPa", "0.1",   1) \
 X(mapPerCylinder1, U08, 385, "kPa", "1",     0) \
 X(mapPerCylinder2, U08, 386, "kPa", "1",     0) \
 X(mapPerCylinder3, U08, 387, "kPa", "1",     0) \
 X(mapPerCylinder4, U08, 388, "kPa", "1",     0) \
 X(mapPerCylinder5, U08, 389, "kPa", "1",     0) \
 X(mapPerCylinder6, U08, 390, "kPa", "1",     0) \
 X(mapPerCylinder7, U08, 391, "kPa", "1",     0) \
 X(mapPerCylinder8, U08, 392, "kPa", "1",     0) \
 X(mapPerCylinder9, U08, 393, "kPa", "1",     0) \
 X(mapPerCylinder10, U08, 394, "kPa", "1",    0) \
 X(mapPerCylinder11, U08, 395, "kPa", "1",    0) \
 X(mapPerCylinder12, U08, 396, "kPa", "1",    0) \
 X(detectedGear,   U08, 397, "",     "1",     0) \
 X(transmissionSlipValid, U08, 398, "", "1",  0) \
 X(transmissionSlipPercent, S16, 399, "%", "0.1", 1) \
 X(gearboxRatio,   U16, 401, "",     "0.001", 3) \
 X(mapWarnInstant, U16, 403, "",     "1",     0) \
 X(mapWarnNoSamples, U16, 405, "",   "1",     0)

/* Sensor library state of the engine (docs/PARITY.md, Sensors). valid is the bit mask
   reported as sens_valid: 0 map, 1 baro, 2 clt, 3 iat, 4 oil temp, 5 fuel temp, 6 oil pressure,
   7 fuel low, 8 fuel high, 9 fuel level, 10 lambda1, 11 lambda2, 12 tps1, 13 tps2, 14 pedal,
   15 vehicle speed */
typedef struct ce_sensrt {
    ce_sensors S;
    ce_scfg cfg;               /* derived cache: what the library runs with, built only from a checked tune
                                  (ce_p2_sens_configure; the library repairs some settings) */
    const unsigned short *adc; /* the counts of the current loop */
    float volts_per_count;
    p_u32 chash;               /* hash of the settings the library was started with (before its repairs) */
    p_u8 init;
    volatile p_u8 run;         /* read by the VSS interrupt */
    p_u16 valid;
    p_u8 faults;
    /* step 4b: the sensor leftovers, on the same registry (all need sens_en) */
    ce_mapavg mapavg;          /* MAP averaging windows, published into MapFast */
    ce_gear gear;              /* the gear detector, published as DetectedGear */
    ce_sens rpm_s;             /* the engine's rpm as the registry's Rpm (rusEFI: RpmCalculator) */
    ce_sens vss_eng;           /* the engine's own speed reading as VehicleSpeed while the library's VSS is off */
    p_u8 vss_eng_reg;          /* vss_eng is registered */
    volatile p_u8 mapon;       /* the MAP window and fast ADC interrupts may use mapavg (clear while it is rebuilt) */
    p_u8 map_ch;               /* the MAP input of the fast ADC, 1 based like the tune's channels (0: none) */
    float map_vpc;             /* volts at the MAP sensor per count of that input (the interrupt's scale) */
} ce_sensrt;

struct ce_cfg;
struct ce_engine;
/* fill the library's settings from the tune (after ce_scfg_defaults, the board's ADC scale
   comes from an_div and vref) */
void ce_p2_sens_scfg(const struct ce_cfg *c, ce_scfg *s);
/* (re)build the library from the checked tune (sens_en off: stop it). The platform calls it with
   force 0 when tune.ok_ver changes (the library restarts only if its derived settings changed)
   and with force 1 after restart_engine; now_us is the microsecond clock */
void ce_p2_sens_configure(struct ce_engine *e, p_u32 now_us, int force);
/* the engine's main loop, after its own sensors: runs the library (sens_en) from the
   counts, and lets it replace the engine's own readings (sens_use_*) */
void ce_p2_sens_slow(struct ce_engine *e, p_u32 ms, p_u32 now_us, const p_u16 *adc);
/* a vehicle speed edge (interrupt): feeds the library's VSS sensor */
void ce_p2_sens_vss_edge(struct ce_engine *e, p_u32 now_us);
/* with interrupts masked, right after ce_engine_slow (ce_engine_publish calls it): the MAP
   averaging windows the main loop computed become the ones the interrupts read */
void ce_p2_sens_publish(struct ce_engine *e);
/* the fast ADC (interrupt, after each scan): 1 based channel of the MAP input if MAP averaging
   runs, else 0, and the sample's 12-bit count (rusEFI onFastAdcComplete -> mapAveragingAdcCallback) */
int  ce_p2_sens_map_ch(const struct ce_engine *e);
void ce_p2_sens_map_adc(struct ce_engine *e, p_u32 counts);
/* the output queue (interrupt): the MAP window of cylinder cyl (0 based) opens (on) or closes */
void ce_p2_sens_mapw(struct ce_engine *e, int cyl, int on, p_u32 now_us);
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_sens_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_sens_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_sens_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_SENS_H */
