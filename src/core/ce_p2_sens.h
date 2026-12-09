/* ce_p2_sens.h - tune page 2, area "sensors": declarations.
 *
 * Page-2 bytes [4352, 4352 + 1024) and output-channel bytes [336, 336 + 48) are reserved for this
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

P_BEGIN_DECLS

#define CE_P2_SENS_OFF      4352
#define CE_P2_SENS_SIZE     1024
#define CE_P2_SENS_BUDGET   1024   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_SENS_OCH_OFF  336
#define CE_P2_SENS_OCH_SIZE 48

#define CE_P2_SENS_SCALARS(X) \
 X(sens_en, U08, 4352, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(sens_use_map, U08, 4353, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(sens_use_clt, U08, 4354, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(sens_use_iat, U08, 4355, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(sens_use_tps, U08, 4356, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(sens_use_lambda, U08, 4357, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(sens_use_vss, U08, 4358, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(sens_vss_en, U08, 4359, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(map_sensor_type, U08, 4360, "", "1", "0", "16", 0, "\"Custom\", \"DENSO183\", \"MPX4250\", \"HONDA3BAR\", \"DODGE_NEON_2003\", \"SUBY_DENSO\", \"GM_3_BAR\", \"MPX4100\", \"TOYOTA_89420_02010\", \"MPX4250A\", \"BOSCH_2_5\", \"MAZDA_1_BAR\", \"GM_2_BAR\", \"GM_1_BAR\", \"MPXH6400\", \"MPXH6300\", \"BOSCH_3_BAR\"") \
 X(map_sensor_hwChannel, U08, 4361, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(map_sensor_lowValue, S16, 4362, "kPa", "0.1", "-400", "800", 1, "") \
 X(map_sensor_highValue, S16, 4364, "kPa", "0.1", "-400", "800", 1, "") \
 X(mapLowValueVoltage, U16, 4366, "V", "0.001", "0", "5", 3, "") \
 X(mapHighValueVoltage, U16, 4368, "V", "0.001", "0", "5", 3, "") \
 X(mapErrorDetectionTooLow, S16, 4370, "kPa", "0.1", "-400", "800", 1, "") \
 X(mapErrorDetectionTooHigh, S16, 4372, "kPa", "0.1", "-400", "800", 1, "") \
 X(baroSensor_type, U08, 4374, "", "1", "0", "16", 0, "\"Custom\", \"DENSO183\", \"MPX4250\", \"HONDA3BAR\", \"DODGE_NEON_2003\", \"SUBY_DENSO\", \"GM_3_BAR\", \"MPX4100\", \"TOYOTA_89420_02010\", \"MPX4250A\", \"BOSCH_2_5\", \"MAZDA_1_BAR\", \"GM_2_BAR\", \"GM_1_BAR\", \"MPXH6400\", \"MPXH6300\", \"BOSCH_3_BAR\"") \
 X(baroSensor_hwChannel, U08, 4375, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(baroSensor_lowValue, S16, 4376, "kPa", "0.1", "-400", "800", 1, "") \
 X(baroSensor_highValue, S16, 4378, "kPa", "0.1", "-400", "800", 1, "") \
 X(throttleInletPressureChannel, U08, 4380, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(compressorDischargePressureChannel, U08, 4381, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(useFixedBaroCorrFromMap, U08, 4382, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(useLinearCltSensor, U08, 4383, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(useLinearIatSensor, U08, 4384, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(cltSensorPulldown, U08, 4385, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(iatSensorPulldown, U08, 4386, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(clt_tempC_1, S16, 4388, "C", "0.01", "-55", "200", 2, "") \
 X(clt_tempC_2, S16, 4390, "C", "0.01", "-55", "200", 2, "") \
 X(clt_tempC_3, S16, 4392, "C", "0.01", "-55", "200", 2, "") \
 X(clt_resistance_1, U32, 4396, "Ohm", "1", "0", "1000000", 0, "") \
 X(clt_resistance_2, U32, 4400, "Ohm", "1", "0", "1000000", 0, "") \
 X(clt_resistance_3, U32, 4404, "Ohm", "1", "0", "1000000", 0, "") \
 X(clt_bias_resistor, U32, 4408, "Ohm", "1", "0", "200000", 0, "") \
 X(clt_adcChannel, U08, 4412, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(iat_tempC_1, S16, 4414, "C", "0.01", "-55", "200", 2, "") \
 X(iat_tempC_2, S16, 4416, "C", "0.01", "-55", "200", 2, "") \
 X(iat_tempC_3, S16, 4418, "C", "0.01", "-55", "200", 2, "") \
 X(iat_resistance_1, U32, 4420, "Ohm", "1", "0", "1000000", 0, "") \
 X(iat_resistance_2, U32, 4424, "Ohm", "1", "0", "1000000", 0, "") \
 X(iat_resistance_3, U32, 4428, "Ohm", "1", "0", "1000000", 0, "") \
 X(iat_bias_resistor, U32, 4432, "Ohm", "1", "0", "200000", 0, "") \
 X(iat_adcChannel, U08, 4436, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(oilTempSensor_tempC_1, S16, 4438, "C", "0.01", "-55", "200", 2, "") \
 X(oilTempSensor_tempC_2, S16, 4440, "C", "0.01", "-55", "200", 2, "") \
 X(oilTempSensor_tempC_3, S16, 4442, "C", "0.01", "-55", "200", 2, "") \
 X(oilTempSensor_resistance_1, U32, 4444, "Ohm", "1", "0", "1000000", 0, "") \
 X(oilTempSensor_resistance_2, U32, 4448, "Ohm", "1", "0", "1000000", 0, "") \
 X(oilTempSensor_resistance_3, U32, 4452, "Ohm", "1", "0", "1000000", 0, "") \
 X(oilTempSensor_bias_resistor, U32, 4456, "Ohm", "1", "0", "200000", 0, "") \
 X(oilTempSensor_adcChannel, U08, 4460, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(fuelTempSensor_tempC_1, S16, 4462, "C", "0.01", "-55", "200", 2, "") \
 X(fuelTempSensor_tempC_2, S16, 4464, "C", "0.01", "-55", "200", 2, "") \
 X(fuelTempSensor_tempC_3, S16, 4466, "C", "0.01", "-55", "200", 2, "") \
 X(fuelTempSensor_resistance_1, U32, 4468, "Ohm", "1", "0", "1000000", 0, "") \
 X(fuelTempSensor_resistance_2, U32, 4472, "Ohm", "1", "0", "1000000", 0, "") \
 X(fuelTempSensor_resistance_3, U32, 4476, "Ohm", "1", "0", "1000000", 0, "") \
 X(fuelTempSensor_bias_resistor, U32, 4480, "Ohm", "1", "0", "200000", 0, "") \
 X(fuelTempSensor_adcChannel, U08, 4484, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(ambientTempSensor_tempC_1, S16, 4486, "C", "0.01", "-55", "200", 2, "") \
 X(ambientTempSensor_tempC_2, S16, 4488, "C", "0.01", "-55", "200", 2, "") \
 X(ambientTempSensor_tempC_3, S16, 4490, "C", "0.01", "-55", "200", 2, "") \
 X(ambientTempSensor_resistance_1, U32, 4492, "Ohm", "1", "0", "1000000", 0, "") \
 X(ambientTempSensor_resistance_2, U32, 4496, "Ohm", "1", "0", "1000000", 0, "") \
 X(ambientTempSensor_resistance_3, U32, 4500, "Ohm", "1", "0", "1000000", 0, "") \
 X(ambientTempSensor_bias_resistor, U32, 4504, "Ohm", "1", "0", "200000", 0, "") \
 X(ambientTempSensor_adcChannel, U08, 4508, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(compressorDischargeTemperature_tempC_1, S16, 4510, "C", "0.01", "-55", "200", 2, "") \
 X(compressorDischargeTemperature_tempC_2, S16, 4512, "C", "0.01", "-55", "200", 2, "") \
 X(compressorDischargeTemperature_tempC_3, S16, 4514, "C", "0.01", "-55", "200", 2, "") \
 X(compressorDischargeTemperature_resistance_1, U32, 4516, "Ohm", "1", "0", "1000000", 0, "") \
 X(compressorDischargeTemperature_resistance_2, U32, 4520, "Ohm", "1", "0", "1000000", 0, "") \
 X(compressorDischargeTemperature_resistance_3, U32, 4524, "Ohm", "1", "0", "1000000", 0, "") \
 X(compressorDischargeTemperature_bias_resistor, U32, 4528, "Ohm", "1", "0", "200000", 0, "") \
 X(compressorDischargeTemperature_adcChannel, U08, 4532, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxTempSensor1_tempC_1, S16, 4534, "C", "0.01", "-55", "200", 2, "") \
 X(auxTempSensor1_tempC_2, S16, 4536, "C", "0.01", "-55", "200", 2, "") \
 X(auxTempSensor1_tempC_3, S16, 4538, "C", "0.01", "-55", "200", 2, "") \
 X(auxTempSensor1_resistance_1, U32, 4540, "Ohm", "1", "0", "1000000", 0, "") \
 X(auxTempSensor1_resistance_2, U32, 4544, "Ohm", "1", "0", "1000000", 0, "") \
 X(auxTempSensor1_resistance_3, U32, 4548, "Ohm", "1", "0", "1000000", 0, "") \
 X(auxTempSensor1_bias_resistor, U32, 4552, "Ohm", "1", "0", "200000", 0, "") \
 X(auxTempSensor1_adcChannel, U08, 4556, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxTempSensor2_tempC_1, S16, 4558, "C", "0.01", "-55", "200", 2, "") \
 X(auxTempSensor2_tempC_2, S16, 4560, "C", "0.01", "-55", "200", 2, "") \
 X(auxTempSensor2_tempC_3, S16, 4562, "C", "0.01", "-55", "200", 2, "") \
 X(auxTempSensor2_resistance_1, U32, 4564, "Ohm", "1", "0", "1000000", 0, "") \
 X(auxTempSensor2_resistance_2, U32, 4568, "Ohm", "1", "0", "1000000", 0, "") \
 X(auxTempSensor2_resistance_3, U32, 4572, "Ohm", "1", "0", "1000000", 0, "") \
 X(auxTempSensor2_bias_resistor, U32, 4576, "Ohm", "1", "0", "200000", 0, "") \
 X(auxTempSensor2_adcChannel, U08, 4580, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(oilPressure_hwChannel, U08, 4581, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(oilPressure_v1, U16, 4582, "V", "0.001", "0", "10", 3, "") \
 X(oilPressure_value1, S16, 4584, "", "0.1", "-3276", "3276", 1, "") \
 X(oilPressure_v2, U16, 4586, "V", "0.001", "0", "10", 3, "") \
 X(oilPressure_value2, S16, 4588, "", "0.1", "-3276", "3276", 1, "") \
 X(lowPressureFuel_hwChannel, U08, 4590, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(lowPressureFuel_v1, U16, 4592, "V", "0.001", "0", "10", 3, "") \
 X(lowPressureFuel_value1, S16, 4594, "", "0.1", "-3276", "3276", 1, "") \
 X(lowPressureFuel_v2, U16, 4596, "V", "0.001", "0", "10", 3, "") \
 X(lowPressureFuel_value2, S16, 4598, "", "0.1", "-3276", "3276", 1, "") \
 X(highPressureFuel_hwChannel, U08, 4600, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(highPressureFuel_v1, U16, 4602, "V", "0.001", "0", "10", 3, "") \
 X(highPressureFuel_value1, S16, 4604, "", "1", "-32768", "32767", 0, "") \
 X(highPressureFuel_v2, U16, 4606, "V", "0.001", "0", "10", 3, "") \
 X(highPressureFuel_value2, S16, 4608, "", "1", "-32768", "32767", 0, "") \
 X(acPressure_hwChannel, U08, 4610, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(acPressure_v1, U16, 4612, "V", "0.001", "0", "10", 3, "") \
 X(acPressure_value1, S16, 4614, "", "0.1", "-3276", "3276", 1, "") \
 X(acPressure_v2, U16, 4616, "V", "0.001", "0", "10", 3, "") \
 X(acPressure_value2, S16, 4618, "", "0.1", "-3276", "3276", 1, "") \
 X(auxLinear1_hwChannel, U08, 4620, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxLinear1_v1, U16, 4622, "V", "0.001", "0", "10", 3, "") \
 X(auxLinear1_value1, S16, 4624, "", "0.1", "-3276", "3276", 1, "") \
 X(auxLinear1_v2, U16, 4626, "V", "0.001", "0", "10", 3, "") \
 X(auxLinear1_value2, S16, 4628, "", "0.1", "-3276", "3276", 1, "") \
 X(auxLinear2_hwChannel, U08, 4630, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxLinear2_v1, U16, 4632, "V", "0.001", "0", "10", 3, "") \
 X(auxLinear2_value1, S16, 4634, "", "0.1", "-3276", "3276", 1, "") \
 X(auxLinear2_v2, U16, 4636, "V", "0.001", "0", "10", 3, "") \
 X(auxLinear2_value2, S16, 4638, "", "0.1", "-3276", "3276", 1, "") \
 X(auxLinear3_hwChannel, U08, 4640, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxLinear3_v1, U16, 4642, "V", "0.001", "0", "10", 3, "") \
 X(auxLinear3_value1, S16, 4644, "", "0.1", "-3276", "3276", 1, "") \
 X(auxLinear3_v2, U16, 4646, "V", "0.001", "0", "10", 3, "") \
 X(auxLinear3_value2, S16, 4648, "", "0.1", "-3276", "3276", 1, "") \
 X(auxLinear4_hwChannel, U08, 4650, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(auxLinear4_v1, U16, 4652, "V", "0.001", "0", "10", 3, "") \
 X(auxLinear4_value1, S16, 4654, "", "0.1", "-3276", "3276", 1, "") \
 X(auxLinear4_v2, U16, 4656, "V", "0.001", "0", "10", 3, "") \
 X(auxLinear4_value2, S16, 4658, "", "0.1", "-3276", "3276", 1, "") \
 X(injectorPressureType, U08, 4660, "", "1", "0", "1", 0, "\"Low\", \"High\"") \
 X(afr_hwChannel, U08, 4661, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(afr_hwChannel2, U08, 4662, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(afr_type, U08, 4663, "", "1", "0", "6", 0, "\"BPSX\", \"Innovate\", \"14Point7\", \"INVALID\", \"PLX\", \"Custom\", \"AEM\"") \
 X(afr_v1, U16, 4664, "V", "0.001", "0", "10", 3, "") \
 X(afr_value1, U16, 4666, "AFR", "0.01", "0", "655", 2, "") \
 X(afr_v2, U16, 4668, "V", "0.001", "0", "10", 3, "") \
 X(afr_value2, U16, 4670, "AFR", "0.01", "0", "655", 2, "") \
 X(egoValueShift, S16, 4672, "", "0.01", "-10", "10", 2, "") \
 X(afrExpAverageAlpha, U16, 4674, "", "0.0001", "0", "1", 4, "") \
 X(enableAemXSeries, U08, 4676, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(fuelLevelSensor, U08, 4677, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(fuelLevelAveragingAlpha, U16, 4678, "", "0.0001", "0", "1", 4, "") \
 X(fuelLevelUpdatePeriodSec, U16, 4680, "s", "0.001", "0", "60", 3, "") \
 X(fuelLevelLowThresholdVoltage, U16, 4682, "V", "0.01", "0", "10", 2, "") \
 X(fuelLevelHighThresholdVoltage, U16, 4684, "V", "0.01", "0", "10", 2, "") \
 X(tps1_1AdcChannel, U08, 4710, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(tps1_2AdcChannel, U08, 4711, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(tps2_1AdcChannel, U08, 4712, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(tps2_2AdcChannel, U08, 4713, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(throttlePedalPositionAdcChannel, U08, 4714, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(throttlePedalPositionSecondAdcChannel, U08, 4715, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(wastegatePositionSensor, U08, 4716, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(idlePositionChannel, U08, 4717, "", "1", "0", "10", 0, "\"none\", \"VBAT (not for sensors)\", \"VIGN (not for sensors)\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"AFR\", \"AUX1\", \"AUX2\", \"AUX3\"") \
 X(tpsMin, S16, 4718, "V", "0.005", "0", "5", 2, "") \
 X(tpsMax, S16, 4720, "V", "0.005", "0", "5", 2, "") \
 X(tps1SecondaryMin, S16, 4722, "V", "0.005", "0", "5", 2, "") \
 X(tps1SecondaryMax, S16, 4724, "V", "0.005", "0", "5", 2, "") \
 X(tps2Min, S16, 4726, "V", "0.005", "0", "5", 2, "") \
 X(tps2Max, S16, 4728, "V", "0.005", "0", "5", 2, "") \
 X(tps2SecondaryMin, S16, 4730, "V", "0.005", "0", "5", 2, "") \
 X(tps2SecondaryMax, S16, 4732, "V", "0.005", "0", "5", 2, "") \
 X(throttlePedalUpVoltage, S16, 4734, "V", "0.001", "-6", "6", 3, "") \
 X(throttlePedalWOTVoltage, S16, 4736, "V", "0.001", "-6", "6", 3, "") \
 X(throttlePedalSecondaryUpVoltage, S16, 4738, "V", "0.001", "-6", "6", 3, "") \
 X(throttlePedalSecondaryWOTVoltage, S16, 4740, "V", "0.001", "-6", "6", 3, "") \
 X(wastegatePositionClosedVoltage, U16, 4742, "V", "0.001", "0", "10", 3, "") \
 X(wastegatePositionOpenedVoltage, U16, 4744, "V", "0.001", "0", "10", 3, "") \
 X(idlePositionMin, U16, 4746, "mv", "1", "0", "5000", 0, "") \
 X(idlePositionMax, U16, 4748, "mv", "1", "0", "5000", 0, "") \
 X(useFordRedundantTps, U08, 4750, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(useFordRedundantPps, U08, 4751, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(allowIdenticalPps, U08, 4752, "", "1", "0", "1", 0, "\"off\", \"on\"") \
 X(tpsSecondaryMaximum, U08, 4753, "%", "0.5", "0", "100", 1, "") \
 X(ppsSecondaryMaximum, U08, 4754, "%", "0.5", "0", "100", 1, "") \
 X(etbSplit, U08, 4755, "%", "0.1", "0", "5", 1, "") \
 X(tpsErrorDetectionTooLow, S16, 4756, "%", "1", "-100", "100", 0, "") \
 X(tpsErrorDetectionTooHigh, S16, 4758, "%", "1", "0", "200", 0, "") \
 X(tpsExpAverageAlpha, U16, 4760, "", "0.0001", "0", "1", 4, "") \
 X(tpsExpAverageResetThreshold, U16, 4762, "%", "0.01", "0", "100", 2, "") \
 X(tpsExpAverageResetTimeMs, U16, 4764, "ms", "1", "0", "60000", 0, "") \
 X(ppsExpAverageAlpha, U16, 4766, "", "0.0001", "0", "1", 4, "") \
 X(vssFilterReciprocal, U08, 4768, "", "1", "0", "200", 0, "") \
 X(driveWheelRevPerKm, U16, 4770, "rev/km", "1", "0", "65535", 0, "") \
 X(vssGearRatio, U16, 4772, "", "0.001", "0", "65", 3, "") \
 X(vssToothCount, U08, 4774, "", "1", "0", "255", 0, "")
#define CE_P2_SENS_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_SENS_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_SENS_ARRAYS(X) \
 X(fuelLevelBins, U16, 4686, 8, 1, "V", "0.001", "0", "5", 3) \
 X(fuelLevelValues, U08, 4702, 8, 1, "%", "1", "0", "100", 0) \
 X(auxAnalogInputs, U08, 4775, 8, 1, "", "1", "0", "10", 0)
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
 X(sens_running,   U08, 380, "",     "1",     0)

/* Sensor library state of the engine (docs/PARITY.md, Sensors). valid is the bit mask
   reported as sens_valid: 0 map, 1 baro, 2 clt, 3 iat, 4 oil temp, 5 fuel temp, 6 oil pressure,
   7 fuel low, 8 fuel high, 9 fuel level, 10 lambda1, 11 lambda2, 12 tps1, 13 tps2, 14 pedal,
   15 vehicle speed */
typedef struct ce_sensrt {
    ce_sensors S;
    ce_scfg cfg;               /* what the library runs with (it repairs some settings) */
    p_u32 prev_hash;           /* of the settings the tune had when the library was last (re)started */
    const unsigned short *adc; /* the counts of the current loop */
    float volts_per_count;
    p_u8 init;
    volatile p_u8 run;         /* read by the VSS interrupt */
    p_u32 chk_ms;              /* last 50 ms housekeeping */
    p_u16 valid;
    p_u8 faults;
} ce_sensrt;

struct ce_cfg;
struct ce_engine;
/* fill the library's settings from the tune (after ce_scfg_defaults, the board's ADC scale
   comes from an_div and vref) */
void ce_p2_sens_scfg(const struct ce_cfg *c, ce_scfg *s);
/* the engine's main loop, after its own sensors: runs the library (sens_en) from the
   counts, and lets it replace the engine's own readings (sens_use_*) */
void ce_p2_sens_slow(struct ce_engine *e, p_u32 ms, p_u32 now_us, const p_u16 *adc);
/* a vehicle speed edge (interrupt): feeds the library's VSS sensor */
void ce_p2_sens_vss_edge(struct ce_engine *e, p_u32 now_us);
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_sens_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_sens_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_sens_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_SENS_H */
