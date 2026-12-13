/* ce_p2_act.h - tune page 2, area "act": declarations.
 * Fans, A/C, fuel pump, alternator, tach, the general purpose PWM channels.
 *
 * Page-2 bytes [24320, 24320 + 1024) are reserved for this
 * area, with no output channels (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_act.c. Booleans are BIT rows, a field new since the last
 * release goes in the SINCE list with the CE_TUNE_REV that adds it.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Bit:     X(name, byte, bit, "off label", "on label", since)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_ACT_H
#define CE_P2_ACT_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_ACT_OFF      24320
#define CE_P2_ACT_SIZE     1024
#define CE_P2_ACT_BUDGET   760   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_ACT_OCH_OFF  0
#define CE_P2_ACT_OCH_SIZE 0
#define CE_P2_ACT_OCH2_OFF  1536   /* the channel block's extension (CE_OCH_SIZE 1664, docs/TUNE_LAYOUT.md): 1536 - 1599, the channels use 64 bytes */
#define CE_P2_ACT_OCH2_SIZE 64

#define CE_P2_ACT_SCALARS(X) \
 X(fuelPumpMode, U08, 24320, "", "1", "0", "2", 0, "\"Single relay\", \"Dual relay\", \"PWM pressure control\"") \
 X(fuelPump2PinMode, U08, 24321, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(fuelPump2Pin, U16, 24322, "", "1", "0", "32", 0, "") \
 X(auxValves1, U16, 24324, "", "1", "0", "32", 0, "") \
 X(auxValves2, U16, 24326, "", "1", "0", "32", 0, "") \
 X(gppwm1_pin, U16, 24328, "", "1", "0", "32", 0, "") \
 X(gppwm2_pin, U16, 24330, "", "1", "0", "32", 0, "") \
 X(gppwm3_pin, U16, 24332, "", "1", "0", "32", 0, "") \
 X(gppwm4_pin, U16, 24334, "", "1", "0", "32", 0, "") \
 X(fanOnTemperature, S16, 24336, "C", "1", "-40", "250", 0, "") \
 X(fanOffTemperature, S16, 24338, "C", "1", "-40", "250", 0, "") \
 X(fan2OnTemperature, S16, 24340, "C", "1", "-40", "250", 0, "") \
 X(fan2OffTemperature, S16, 24342, "C", "1", "-40", "250", 0, "") \
 X(disableFan1AtSpeed, S08, 24344, "km/h", "1", "0", "127", 0, "") \
 X(disableFan2AtSpeed, S08, 24345, "km/h", "1", "0", "127", 0, "") \
 X(disableFan1AtSpeedHysteresis, S08, 24346, "km/h", "1", "0", "100", 0, "") \
 X(disableFan2AtSpeedHysteresis, S08, 24347, "km/h", "1", "0", "100", 0, "") \
 X(fan1PwmFrequency, U16, 24348, "Hz", "1", "1", "30000", 0, "") \
 X(fan2PwmFrequency, U16, 24350, "Hz", "1", "1", "30000", 0, "") \
 X(fan1MinPwm, U08, 24400, "%", "1", "0", "100", 0, "") \
 X(fan1MaxPwm, U08, 24401, "%", "1", "0", "100", 0, "") \
 X(fan2MinPwm, U08, 24402, "%", "1", "0", "100", 0, "") \
 X(fan2MaxPwm, U08, 24403, "%", "1", "0", "100", 0, "") \
 X(fan1SoftStartSec, F32, 24404, "s", "1", "0", "30", 1, "") \
 X(fan2SoftStartSec, F32, 24408, "s", "1", "0", "30", 1, "") \
 X(fan1AcMode, U08, 24412, "", "1", "0", "2", 0, "\"Disabled\", \"Relay\", \"Pressure\"") \
 X(fan2AcMode, U08, 24413, "", "1", "0", "2", 0, "\"Disabled\", \"Relay\", \"Pressure\"") \
 X(fan1AcPressureOn, U16, 24414, "kPa", "1", "0", "4000", 0, "") \
 X(fan1AcPressureOff, U16, 24416, "kPa", "1", "0", "4000", 0, "") \
 X(fan2AcPressureOn, U16, 24418, "kPa", "1", "0", "4000", 0, "") \
 X(fan2AcPressureOff, U16, 24420, "kPa", "1", "0", "4000", 0, "") \
 X(maxAcRpm, U08, 24422, "rpm", "50.0", "0", "10000", 0, "") \
 X(maxAcTps, U08, 24423, "%", "1", "0", "100", 0, "") \
 X(maxAcClt, S16, 24424, "C", "1", "0", "250", 0, "") \
 X(minAcPressure, U16, 24426, "kPa", "1", "0", "3000", 0, "") \
 X(maxAcPressure, U16, 24428, "kPa", "1", "0", "3000", 0, "") \
 X(acPressureEnableHyst, U08, 24430, "kPa", "0.5", "0", "125", 1, "") \
 X(acDelay, U08, 24431, "sec", "0.1", "0", "10", 1, "") \
 X(acRelayAlternatorDutyAdder, U08, 24432, "%", "1", "0", "100", 0, "") \
 X(startUpFuelPumpDuration, S16, 24434, "seconds", "1", "0", "6000", 0, "") \
 X(secondaryFpActivationRpm, U16, 24436, "rpm", "1", "0", "20000", 0, "") \
 X(secondaryFpActivationLoad, U16, 24438, "load", "1", "0", "1000", 0, "") \
 X(secondaryFpRpmHysteresis, U16, 24440, "rpm", "1", "0", "20000", 0, "") \
 X(secondaryFpLoadHysteresis, U16, 24442, "load", "1", "0", "1000", 0, "") \
 X(secondaryFpActivationTps, U08, 24444, "%", "1", "0", "100", 0, "") \
 X(secondaryFpTpsHysteresis, U08, 24445, "%", "1", "0", "100", 0, "") \
 X(fuelPumpPwmFrequency, U16, 24446, "Hz", "1", "1", "3000", 0, "") \
 X(fuelPumpMinDuty, U08, 24448, "%", "1", "0", "100", 0, "") \
 X(fuelPumpMaxDuty, U08, 24449, "%", "1", "0", "100", 0, "") \
 X(fuelPumpControl_pFactor, F32, 24452, "", "1", "-10000", "10000", 4, "") \
 X(fuelPumpControl_iFactor, F32, 24456, "", "1", "-10000", "10000", 4, "") \
 X(fuelPumpControl_dFactor, F32, 24460, "", "1", "-10000", "10000", 4, "") \
 X(fuelPumpControl_offset, S16, 24464, "", "1", "-1000", "1000", 0, "") \
 X(fuelPumpControl_periodMs, S16, 24466, "ms", "1", "0", "3000", 0, "") \
 X(fuelPumpControl_minValue, S16, 24468, "", "1", "-30000", "30000", 0, "") \
 X(fuelPumpControl_maxValue, S16, 24470, "", "1", "-30000", "30000", 0, "") \
 X(fuelPump_iTermMin, S16, 24472, "%", "1", "-100", "100", 1, "") \
 X(fuelPump_iTermMax, S16, 24474, "%", "1", "-100", "100", 1, "") \
 X(fuelPumpReliefMaxInjectedMass, U16, 24476, "mg", "1", "0", "2000", 0, "") \
 X(fuelPumpReliefEngageOverpressure, U16, 24478, "kPa", "1", "0", "500", 0, "") \
 X(fuelPumpReliefRecoverOverpressure, U16, 24480, "kPa", "1", "0", "500", 0, "") \
 X(alternatorControl_pFactor, F32, 24580, "", "1", "-10000", "10000", 4, "") \
 X(alternatorControl_iFactor, F32, 24584, "", "1", "-10000", "10000", 4, "") \
 X(alternatorControl_dFactor, F32, 24588, "", "1", "-10000", "10000", 4, "") \
 X(alternatorControl_offset, S16, 24592, "", "1", "-1000", "1000", 0, "") \
 X(alternatorControl_periodMs, S16, 24594, "ms", "1", "0", "3000", 0, "") \
 X(alternatorControl_minValue, S16, 24596, "", "1", "-30000", "30000", 0, "") \
 X(alternatorControl_maxValue, S16, 24598, "", "1", "-30000", "30000", 0, "") \
 X(alternator_iTermMin, S16, 24600, "", "1", "-30000", "30000", 0, "") \
 X(alternator_iTermMax, S16, 24602, "", "1", "-30000", "30000", 0, "") \
 X(alternatorPwmFrequency, U32, 24604, "Hz", "1", "0", "3000", 0, "") \
 X(tachPulsePerRev, U16, 24656, "", "0.001", "1", "15", 3, "") \
 X(tachPulseDuractionMs, F32, 24660, "", "1", "0", "100", 2, "") \
 X(speedometerPulsePerKm, U16, 24664, "", "1", "0", "65000", 0, "") \
 X(speedometerBenchTestFrequency, U16, 24666, "Hz", "1", "0", "2000", 0, "") \
 X(gppwm1_dutyIfError, U08, 24669, "%", "1", "0", "100", 0, "") \
 X(gppwm1_pwmFrequency, U16, 24670, "hz", "1", "0", "500", 0, "") \
 X(gppwm1_onAboveDuty, U08, 24672, "%", "1", "0", "100", 0, "") \
 X(gppwm1_offBelowDuty, U08, 24673, "%", "1", "0", "100", 0, "") \
 X(gppwm1_loadAxis, U08, 24674, "", "1", "0", "34", 0, "\"Zero\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"Fuel Load\", \"Ign Load\", \"Aux T1\", \"Aux T2\", \"Pedal\", \"Vbatt\", \"VVT1 In\", \"VVT1 Ex\", \"VVT2 In\", \"VVT2 Ex\", \"Flex %\", \"AuxLin1\", \"AuxLin2\", \"GPPWM 1\", \"GPPWM 2\", \"GPPWM 3\", \"GPPWM 4\", \"Lua 1\", \"Lua 2\", \"RPM\", \"Gear\", \"Baro\", \"EGT 1\", \"EGT 2\", \"AuxLin3\", \"AuxLin4\", \"VSS\", \"Oil P\", \"Oil T\", \"Fuel P\"") \
 X(gppwm1_rpmAxis, U08, 24675, "", "1", "0", "34", 0, "\"Zero\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"Fuel Load\", \"Ign Load\", \"Aux T1\", \"Aux T2\", \"Pedal\", \"Vbatt\", \"VVT1 In\", \"VVT1 Ex\", \"VVT2 In\", \"VVT2 Ex\", \"Flex %\", \"AuxLin1\", \"AuxLin2\", \"GPPWM 1\", \"GPPWM 2\", \"GPPWM 3\", \"GPPWM 4\", \"Lua 1\", \"Lua 2\", \"RPM\", \"Gear\", \"Baro\", \"EGT 1\", \"EGT 2\", \"AuxLin3\", \"AuxLin4\", \"VSS\", \"Oil P\", \"Oil T\", \"Fuel P\"") \
 X(gppwm2_dutyIfError, U08, 24772, "%", "1", "0", "100", 0, "") \
 X(gppwm2_pwmFrequency, U16, 24774, "hz", "1", "0", "500", 0, "") \
 X(gppwm2_onAboveDuty, U08, 24776, "%", "1", "0", "100", 0, "") \
 X(gppwm2_offBelowDuty, U08, 24777, "%", "1", "0", "100", 0, "") \
 X(gppwm2_loadAxis, U08, 24778, "", "1", "0", "34", 0, "\"Zero\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"Fuel Load\", \"Ign Load\", \"Aux T1\", \"Aux T2\", \"Pedal\", \"Vbatt\", \"VVT1 In\", \"VVT1 Ex\", \"VVT2 In\", \"VVT2 Ex\", \"Flex %\", \"AuxLin1\", \"AuxLin2\", \"GPPWM 1\", \"GPPWM 2\", \"GPPWM 3\", \"GPPWM 4\", \"Lua 1\", \"Lua 2\", \"RPM\", \"Gear\", \"Baro\", \"EGT 1\", \"EGT 2\", \"AuxLin3\", \"AuxLin4\", \"VSS\", \"Oil P\", \"Oil T\", \"Fuel P\"") \
 X(gppwm2_rpmAxis, U08, 24779, "", "1", "0", "34", 0, "\"Zero\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"Fuel Load\", \"Ign Load\", \"Aux T1\", \"Aux T2\", \"Pedal\", \"Vbatt\", \"VVT1 In\", \"VVT1 Ex\", \"VVT2 In\", \"VVT2 Ex\", \"Flex %\", \"AuxLin1\", \"AuxLin2\", \"GPPWM 1\", \"GPPWM 2\", \"GPPWM 3\", \"GPPWM 4\", \"Lua 1\", \"Lua 2\", \"RPM\", \"Gear\", \"Baro\", \"EGT 1\", \"EGT 2\", \"AuxLin3\", \"AuxLin4\", \"VSS\", \"Oil P\", \"Oil T\", \"Fuel P\"") \
 X(gppwm3_dutyIfError, U08, 24876, "%", "1", "0", "100", 0, "") \
 X(gppwm3_pwmFrequency, U16, 24878, "hz", "1", "0", "500", 0, "") \
 X(gppwm3_onAboveDuty, U08, 24880, "%", "1", "0", "100", 0, "") \
 X(gppwm3_offBelowDuty, U08, 24881, "%", "1", "0", "100", 0, "") \
 X(gppwm3_loadAxis, U08, 24882, "", "1", "0", "34", 0, "\"Zero\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"Fuel Load\", \"Ign Load\", \"Aux T1\", \"Aux T2\", \"Pedal\", \"Vbatt\", \"VVT1 In\", \"VVT1 Ex\", \"VVT2 In\", \"VVT2 Ex\", \"Flex %\", \"AuxLin1\", \"AuxLin2\", \"GPPWM 1\", \"GPPWM 2\", \"GPPWM 3\", \"GPPWM 4\", \"Lua 1\", \"Lua 2\", \"RPM\", \"Gear\", \"Baro\", \"EGT 1\", \"EGT 2\", \"AuxLin3\", \"AuxLin4\", \"VSS\", \"Oil P\", \"Oil T\", \"Fuel P\"") \
 X(gppwm3_rpmAxis, U08, 24883, "", "1", "0", "34", 0, "\"Zero\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"Fuel Load\", \"Ign Load\", \"Aux T1\", \"Aux T2\", \"Pedal\", \"Vbatt\", \"VVT1 In\", \"VVT1 Ex\", \"VVT2 In\", \"VVT2 Ex\", \"Flex %\", \"AuxLin1\", \"AuxLin2\", \"GPPWM 1\", \"GPPWM 2\", \"GPPWM 3\", \"GPPWM 4\", \"Lua 1\", \"Lua 2\", \"RPM\", \"Gear\", \"Baro\", \"EGT 1\", \"EGT 2\", \"AuxLin3\", \"AuxLin4\", \"VSS\", \"Oil P\", \"Oil T\", \"Fuel P\"") \
 X(gppwm4_dutyIfError, U08, 24980, "%", "1", "0", "100", 0, "") \
 X(gppwm4_pwmFrequency, U16, 24982, "hz", "1", "0", "500", 0, "") \
 X(gppwm4_onAboveDuty, U08, 24984, "%", "1", "0", "100", 0, "") \
 X(gppwm4_offBelowDuty, U08, 24985, "%", "1", "0", "100", 0, "") \
 X(gppwm4_loadAxis, U08, 24986, "", "1", "0", "34", 0, "\"Zero\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"Fuel Load\", \"Ign Load\", \"Aux T1\", \"Aux T2\", \"Pedal\", \"Vbatt\", \"VVT1 In\", \"VVT1 Ex\", \"VVT2 In\", \"VVT2 Ex\", \"Flex %\", \"AuxLin1\", \"AuxLin2\", \"GPPWM 1\", \"GPPWM 2\", \"GPPWM 3\", \"GPPWM 4\", \"Lua 1\", \"Lua 2\", \"RPM\", \"Gear\", \"Baro\", \"EGT 1\", \"EGT 2\", \"AuxLin3\", \"AuxLin4\", \"VSS\", \"Oil P\", \"Oil T\", \"Fuel P\"") \
 X(gppwm4_rpmAxis, U08, 24987, "", "1", "0", "34", 0, "\"Zero\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"Fuel Load\", \"Ign Load\", \"Aux T1\", \"Aux T2\", \"Pedal\", \"Vbatt\", \"VVT1 In\", \"VVT1 Ex\", \"VVT2 In\", \"VVT2 Ex\", \"Flex %\", \"AuxLin1\", \"AuxLin2\", \"GPPWM 1\", \"GPPWM 2\", \"GPPWM 3\", \"GPPWM 4\", \"Lua 1\", \"Lua 2\", \"RPM\", \"Gear\", \"Baro\", \"EGT 1\", \"EGT 2\", \"AuxLin3\", \"AuxLin4\", \"VSS\", \"Oil P\", \"Oil T\", \"Fuel P\"")
#define CE_P2_ACT_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(disableFan1WhenStopped, 24668, 0, "no", "yes", 21) \
 X(disableFan2WhenStopped, 24668, 1, "no", "yes", 21) \
 X(fan1PwmEnabled, 24668, 2, "no", "yes", 21) \
 X(fan2PwmEnabled, 24668, 3, "no", "yes", 21) \
 X(fuelPumpAggressiveRelief, 24668, 4, "disabled", "enabled", 21) \
 X(isAlternatorControlEnabled, 24668, 5, "disable", "enable", 21) \
 X(tachPulseDurationAsDutyCycle, 24668, 6, "Constant time", "Duty cycle", 21)
#define CE_P2_ACT_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_ACT_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(fuelPumpMode, 21) \
 X(fuelPump2PinMode, 21) \
 X(fuelPump2Pin, 21) \
 X(auxValves1, 21) \
 X(auxValves2, 21) \
 X(gppwm1_pin, 21) \
 X(gppwm2_pin, 21) \
 X(gppwm3_pin, 21) \
 X(gppwm4_pin, 21) \
 X(fanOnTemperature, 21) \
 X(fanOffTemperature, 21) \
 X(fan2OnTemperature, 21) \
 X(fan2OffTemperature, 21) \
 X(disableFan1AtSpeed, 21) \
 X(disableFan2AtSpeed, 21) \
 X(disableFan1AtSpeedHysteresis, 21) \
 X(disableFan2AtSpeedHysteresis, 21) \
 X(fan1PwmFrequency, 21) \
 X(fan2PwmFrequency, 21) \
 X(fan1TempBins, 21) \
 X(fan2TempBins, 21) \
 X(fan1PwmValues, 21) \
 X(fan2PwmValues, 21) \
 X(fan1MinPwm, 21) \
 X(fan1MaxPwm, 21) \
 X(fan2MinPwm, 21) \
 X(fan2MaxPwm, 21) \
 X(fan1SoftStartSec, 21) \
 X(fan2SoftStartSec, 21) \
 X(fan1AcMode, 21) \
 X(fan2AcMode, 21) \
 X(fan1AcPressureOn, 21) \
 X(fan1AcPressureOff, 21) \
 X(fan2AcPressureOn, 21) \
 X(fan2AcPressureOff, 21) \
 X(maxAcRpm, 21) \
 X(maxAcTps, 21) \
 X(maxAcClt, 21) \
 X(minAcPressure, 21) \
 X(maxAcPressure, 21) \
 X(acPressureEnableHyst, 21) \
 X(acDelay, 21) \
 X(acRelayAlternatorDutyAdder, 21) \
 X(startUpFuelPumpDuration, 21) \
 X(secondaryFpActivationRpm, 21) \
 X(secondaryFpActivationLoad, 21) \
 X(secondaryFpRpmHysteresis, 21) \
 X(secondaryFpLoadHysteresis, 21) \
 X(secondaryFpActivationTps, 21) \
 X(secondaryFpTpsHysteresis, 21) \
 X(fuelPumpPwmFrequency, 21) \
 X(fuelPumpMinDuty, 21) \
 X(fuelPumpMaxDuty, 21) \
 X(fuelPumpControl_pFactor, 21) \
 X(fuelPumpControl_iFactor, 21) \
 X(fuelPumpControl_dFactor, 21) \
 X(fuelPumpControl_offset, 21) \
 X(fuelPumpControl_periodMs, 21) \
 X(fuelPumpControl_minValue, 21) \
 X(fuelPumpControl_maxValue, 21) \
 X(fuelPump_iTermMin, 21) \
 X(fuelPump_iTermMax, 21) \
 X(fuelPumpReliefMaxInjectedMass, 21) \
 X(fuelPumpReliefEngageOverpressure, 21) \
 X(fuelPumpReliefRecoverOverpressure, 21) \
 X(fuelPressureTargetTable, 21) \
 X(fuelPressureTargetLoadBins, 21) \
 X(fuelPressureTargetRpmBins, 21) \
 X(fuelPumpBaseDutyTable, 21) \
 X(fuelPumpBaseDutyFpBins, 21) \
 X(fuelPumpBaseDutyRpmBins, 21) \
 X(alternatorControl_pFactor, 21) \
 X(alternatorControl_iFactor, 21) \
 X(alternatorControl_dFactor, 21) \
 X(alternatorControl_offset, 21) \
 X(alternatorControl_periodMs, 21) \
 X(alternatorControl_minValue, 21) \
 X(alternatorControl_maxValue, 21) \
 X(alternator_iTermMin, 21) \
 X(alternator_iTermMax, 21) \
 X(alternatorPwmFrequency, 21) \
 X(alternatorVoltageTargetTable, 21) \
 X(alternatorVoltageTargetLoadBins, 21) \
 X(alternatorVoltageTargetRpmBins, 21) \
 X(tachPulsePerRev, 21) \
 X(tachPulseDuractionMs, 21) \
 X(speedometerPulsePerKm, 21) \
 X(speedometerBenchTestFrequency, 21) \
 X(gppwm1_dutyIfError, 21) \
 X(gppwm1_pwmFrequency, 21) \
 X(gppwm1_onAboveDuty, 21) \
 X(gppwm1_offBelowDuty, 21) \
 X(gppwm1_loadAxis, 21) \
 X(gppwm1_rpmAxis, 21) \
 X(gppwm1_loadBins, 21) \
 X(gppwm1_rpmBins, 21) \
 X(gppwm1_table, 21) \
 X(gppwm2_dutyIfError, 21) \
 X(gppwm2_pwmFrequency, 21) \
 X(gppwm2_onAboveDuty, 21) \
 X(gppwm2_offBelowDuty, 21) \
 X(gppwm2_loadAxis, 21) \
 X(gppwm2_rpmAxis, 21) \
 X(gppwm2_loadBins, 21) \
 X(gppwm2_rpmBins, 21) \
 X(gppwm2_table, 21) \
 X(gppwm3_dutyIfError, 21) \
 X(gppwm3_pwmFrequency, 21) \
 X(gppwm3_onAboveDuty, 21) \
 X(gppwm3_offBelowDuty, 21) \
 X(gppwm3_loadAxis, 21) \
 X(gppwm3_rpmAxis, 21) \
 X(gppwm3_loadBins, 21) \
 X(gppwm3_rpmBins, 21) \
 X(gppwm3_table, 21) \
 X(gppwm4_dutyIfError, 21) \
 X(gppwm4_pwmFrequency, 21) \
 X(gppwm4_onAboveDuty, 21) \
 X(gppwm4_offBelowDuty, 21) \
 X(gppwm4_loadAxis, 21) \
 X(gppwm4_rpmAxis, 21) \
 X(gppwm4_loadBins, 21) \
 X(gppwm4_rpmBins, 21) \
 X(gppwm4_table, 21)
#define CE_P2_ACT_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(fuelPumpMode) \
 X(fuelPump2PinMode) \
 X(fuelPump2Pin) \
 X(auxValves1) \
 X(auxValves2) \
 X(gppwm1_pin) \
 X(gppwm2_pin) \
 X(gppwm3_pin) \
 X(gppwm4_pin)
#define CE_P2_ACT_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(maxAcRpm, 50.0f) \
 X(acPressureEnableHyst, 0.5f) \
 X(acDelay, 0.1f) \
 X(tachPulsePerRev, 0.001f)
#define CE_P2_ACT_ARRAYS(X) \
 X(fan1TempBins, S16, 24352, 8, 1, "C", "1", "-40", "250", 0) \
 X(fan2TempBins, S16, 24368, 8, 1, "C", "1", "-40", "250", 0) \
 X(fan1PwmValues, U08, 24384, 8, 1, "%", "1", "0", "100", 0) \
 X(fan2PwmValues, U08, 24392, 8, 1, "%", "1", "0", "100", 0) \
 X(fuelPressureTargetTable, U16, 24482, 4, 4, "kPa", "0.1", "0", "1275", 1) \
 X(fuelPressureTargetLoadBins, U16, 24514, 4, 1, "load", "1", "0", "1000", 0) \
 X(fuelPressureTargetRpmBins, U16, 24522, 4, 1, "rpm", "1", "0", "20000", 0) \
 X(fuelPumpBaseDutyTable, U16, 24530, 4, 4, "%", "0.1", "0", "100", 1) \
 X(fuelPumpBaseDutyFpBins, U16, 24562, 4, 1, "kPa", "1", "0", "1275", 0) \
 X(fuelPumpBaseDutyRpmBins, U16, 24570, 4, 1, "rpm", "1", "0", "20000", 0) \
 X(alternatorVoltageTargetTable, S16, 24608, 4, 4, "volts", "0.1", "0", "30", 1) \
 X(alternatorVoltageTargetLoadBins, U16, 24640, 4, 1, "Load", "1", "0", "1000", 0) \
 X(alternatorVoltageTargetRpmBins, U16, 24648, 4, 1, "RPM", "1", "0", "18000", 0) \
 X(gppwm1_loadBins, S16, 24676, 8, 1, "", "0.5", "-1000", "10000", 1) \
 X(gppwm1_rpmBins, S16, 24692, 8, 1, "", "1", "-30000", "30000", 0) \
 X(gppwm1_table, U08, 24708, 8, 8, "duty", "0.5", "0", "100", 1) \
 X(gppwm2_loadBins, S16, 24780, 8, 1, "", "0.5", "-1000", "10000", 1) \
 X(gppwm2_rpmBins, S16, 24796, 8, 1, "", "1", "-30000", "30000", 0) \
 X(gppwm2_table, U08, 24812, 8, 8, "duty", "0.5", "0", "100", 1) \
 X(gppwm3_loadBins, S16, 24884, 8, 1, "", "0.5", "-1000", "10000", 1) \
 X(gppwm3_rpmBins, S16, 24900, 8, 1, "", "1", "-30000", "30000", 0) \
 X(gppwm3_table, U08, 24916, 8, 8, "duty", "0.5", "0", "100", 1) \
 X(gppwm4_loadBins, S16, 24988, 8, 1, "", "0.5", "-1000", "10000", 1) \
 X(gppwm4_rpmBins, S16, 25004, 8, 1, "", "1", "-30000", "30000", 0) \
 X(gppwm4_table, U08, 25020, 8, 8, "duty", "0.5", "0", "100", 1)
#define CE_F_maxAcRpm(c) ((float)(c)->maxAcRpm * 50.0f)
#define CE_F_acPressureEnableHyst(c) ((float)(c)->acPressureEnableHyst * 0.5f)
#define CE_F_acDelay(c) ((float)(c)->acDelay * 0.1f)
#define CE_F_tachPulsePerRev(c) ((float)(c)->tachPulsePerRev * 0.001f)
#define CE_S_fuelPressureTargetTable (1.0f / 10.0f)
#define CE_BM_fuelPressureTargetTable (10.0f)
#define CE_S_fuelPumpBaseDutyTable (1.0f / 10.0f)
#define CE_BM_fuelPumpBaseDutyTable (10.0f)
#define CE_S_alternatorVoltageTargetTable (1.0f / 10.0f)
#define CE_BM_alternatorVoltageTargetTable (10.0f)
#define CE_S_gppwm1_loadBins (1.0f / 2.0f)
#define CE_BM_gppwm1_loadBins (2.0f)
#define CE_S_gppwm1_table (1.0f / 2.0f)
#define CE_BM_gppwm1_table (2.0f)
#define CE_S_gppwm2_loadBins (1.0f / 2.0f)
#define CE_BM_gppwm2_loadBins (2.0f)
#define CE_S_gppwm2_table (1.0f / 2.0f)
#define CE_BM_gppwm2_table (2.0f)
#define CE_S_gppwm3_loadBins (1.0f / 2.0f)
#define CE_BM_gppwm3_loadBins (2.0f)
#define CE_S_gppwm3_table (1.0f / 2.0f)
#define CE_BM_gppwm3_table (2.0f)
#define CE_S_gppwm4_loadBins (1.0f / 2.0f)
#define CE_BM_gppwm4_loadBins (2.0f)
#define CE_S_gppwm4_table (1.0f / 2.0f)
#define CE_BM_gppwm4_table (2.0f)
/* The channels (rusEFI's names: fan_control_s of each fan with the prefixes fan1 and fan2, ac_control_s, fuel_pump_control_s, the GPPWM
   outputs and axes, testBenchIter; the flag words are the bits of those structs in rusEFI's order, the ini names each bit). The fans are
   the engine's own (ce_engine.fanrt: the engine runs them); the rest is published from the cea_rt the platform points ce_engine.act
   at (none: zero). fanNflags: bit 0 cranking, 1 notRunning, 2 disabledWhileEngineStopped, 3 brokenClt, 4 enabledForAc, 5 enabledForAcPressure,
   6 hot, 7 cold, 8 disabledBySpeed, 9 m_state, 10 pwmActive. acFlags: 0 m_acEnabled, 1 engineTooSlow, 2 engineTooFast, 3 noClt,
   4 engineTooHot, 5 tpsTooHigh, 6 isDisabledByLua, 7 acCompressorState, 8 acPressureTooLow, 9 acPressureTooHigh. fuelPumpFlags: 0 isPrime,
   1 engineTurnedRecently, 2 isFuelPumpOn, 3 ignitionOn, 4 isSecondaryPumpOn, 5 isFpPidActive, 6 isFpReliefActive. actFlags: 0 acrActive,
   1 acrEngineMovedRecently, 2 the long term idle trim has updated. */
#define CE_P2_ACT_OCH(X) \
 X(fan1radiatorFanStatus, U08, 1536, "", "1", 0) \
 X(fan1flags, U16, 1538, "", "1", 0) \
 X(fan1fanSpeedTarget, F32, 1540, "%", "1", 1) \
 X(fan1fanSpeedApplied, F32, 1544, "%", "1", 1) \
 X(fan1pwmAppliedPwm, F32, 1548, "%", "1", 1) \
 X(fan2radiatorFanStatus, U08, 1552, "", "1", 0) \
 X(fan2flags, U16, 1554, "", "1", 0) \
 X(fan2fanSpeedTarget, F32, 1556, "%", "1", 1) \
 X(fan2fanSpeedApplied, F32, 1560, "%", "1", 1) \
 X(fan2pwmAppliedPwm, F32, 1564, "%", "1", 1) \
 X(acFlags, U16, 1568, "", "1", 0) \
 X(fuelPumpFlags, U08, 1570, "", "1", 0) \
 X(actFlags, U08, 1571, "", "1", 0) \
 X(fuelPumpDuty, U16, 1572, "%", "0.1", 1) \
 X(fuelPressureTarget, U16, 1574, "kPa", "0.1", 1) \
 X(gppwmOutput1, U08, 1576, "%", "0.5", 1) \
 X(gppwmOutput2, U08, 1577, "%", "0.5", 1) \
 X(gppwmOutput3, U08, 1578, "%", "0.5", 1) \
 X(gppwmOutput4, U08, 1579, "%", "0.5", 1) \
 X(gppwmXAxis1, S16, 1580, "", "1", 0) \
 X(gppwmXAxis2, S16, 1582, "", "1", 0) \
 X(gppwmXAxis3, S16, 1584, "", "1", 0) \
 X(gppwmXAxis4, S16, 1586, "", "1", 0) \
 X(gppwmYAxis1, S16, 1588, "", "0.1", 1) \
 X(gppwmYAxis2, S16, 1590, "", "0.1", 1) \
 X(gppwmYAxis3, S16, 1592, "", "0.1", 1) \
 X(gppwmYAxis4, S16, 1594, "", "0.1", 1) \
 X(testBenchIter, U16, 1598, "count", "1", 0)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_act_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_act_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_act_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_ACT_H */
