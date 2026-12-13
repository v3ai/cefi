/* ce_p2_tcu.h - tune page 2, area "tcu": declarations.
 * The gearbox control settings.
 *
 * Page-2 bytes [25344, 25344 + 768) are reserved for this
 * area, with no output channels (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_tcu.c. Booleans are BIT rows, a field new since the last
 * release goes in the SINCE list with the CE_TUNE_REV that adds it.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Bit:     X(name, byte, bit, "off label", "on label", since)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_TCU_H
#define CE_P2_TCU_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_TCU_OFF      25344
#define CE_P2_TCU_SIZE     768
#define CE_P2_TCU_BUDGET   616   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_TCU_OCH_OFF  0
#define CE_P2_TCU_OCH_SIZE 0
#define CE_P2_TCU_OCH2_OFF  1600   /* the channel block's extension (CE_OCH_SIZE 1664, docs/TUNE_LAYOUT.md): 1600 - 1631, the channels use 21 bytes */
#define CE_P2_TCU_OCH2_SIZE 32

#define CE_P2_TCU_SCALARS(X) \
 X(gearControllerMode, U08, 25345, "", "1", "0", "3", 0, "\"None\", \"Button Shift\", \"Automatic\", \"Generic\"") \
 X(transmissionControllerMode, U08, 25346, "", "1", "0", "3", 0, "\"None\", \"Simple Transmission\", \"Generic 4-Speed\", \"GM 4L6X\"") \
 X(tcu_solenoid1, U16, 25348, "", "1", "0", "32", 0, "") \
 X(tcu_solenoid2, U16, 25350, "", "1", "0", "32", 0, "") \
 X(tcu_solenoid3, U16, 25352, "", "1", "0", "32", 0, "") \
 X(tcu_solenoid4, U16, 25354, "", "1", "0", "32", 0, "") \
 X(tcu_solenoid5, U16, 25356, "", "1", "0", "32", 0, "") \
 X(tcu_solenoid6, U16, 25358, "", "1", "0", "32", 0, "") \
 X(tcu_tcc_onoff_solenoid, U16, 25360, "", "1", "0", "32", 0, "") \
 X(tcu_tcc_pwm_solenoid, U16, 25362, "", "1", "0", "32", 0, "") \
 X(tcu_pc_solenoid_pin, U16, 25364, "", "1", "0", "32", 0, "") \
 X(tcu_32_solenoid_pin, U16, 25366, "", "1", "0", "32", 0, "") \
 X(tcuInputSpeedSensorPin, U16, 25368, "", "1", "0", "32", 0, "") \
 X(outputShaftSpeedSensorPin, U16, 25370, "", "1", "0", "32", 0, "") \
 X(tcuUpshiftButtonPin, U16, 25372, "", "1", "0", "32", 0, "") \
 X(tcuDownshiftButtonPin, U16, 25374, "", "1", "0", "32", 0, "") \
 X(tcu_rangeInput1, U16, 25376, "", "1", "0", "32", 0, "") \
 X(tcu_rangeInput2, U16, 25378, "", "1", "0", "32", 0, "") \
 X(tcu_rangeInput3, U16, 25380, "", "1", "0", "32", 0, "") \
 X(tcu_rangeInput4, U16, 25382, "", "1", "0", "32", 0, "") \
 X(tcu_rangeInput5, U16, 25384, "", "1", "0", "32", 0, "") \
 X(tcu_rangeInput6, U16, 25386, "", "1", "0", "32", 0, "") \
 X(tcu_solenoid_mode1, U08, 25388, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcu_solenoid_mode2, U08, 25389, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcu_solenoid_mode3, U08, 25390, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcu_solenoid_mode4, U08, 25391, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcu_solenoid_mode5, U08, 25392, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcu_solenoid_mode6, U08, 25393, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcu_tcc_onoff_solenoid_mode, U08, 25394, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcu_tcc_pwm_solenoid_mode, U08, 25395, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcu_pc_solenoid_pin_mode, U08, 25396, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcu_32_solenoid_pin_mode, U08, 25397, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tcuUpshiftButtonPinMode, U08, 25398, "", "1", "0", "2", 0, "\"default\", \"pull-up\", \"pull-down\"") \
 X(tcuDownshiftButtonPinMode, U08, 25399, "", "1", "0", "2", 0, "\"default\", \"pull-up\", \"pull-down\"") \
 X(tcu_rangeInputMode1, U08, 25400, "", "1", "0", "2", 0, "\"default\", \"pull-up\", \"pull-down\"") \
 X(tcu_rangeInputMode2, U08, 25401, "", "1", "0", "2", 0, "\"default\", \"pull-up\", \"pull-down\"") \
 X(tcu_rangeInputMode3, U08, 25402, "", "1", "0", "2", 0, "\"default\", \"pull-up\", \"pull-down\"") \
 X(tcu_rangeInputMode4, U08, 25403, "", "1", "0", "2", 0, "\"default\", \"pull-up\", \"pull-down\"") \
 X(tcu_rangeInputMode5, U08, 25404, "", "1", "0", "2", 0, "\"default\", \"pull-up\", \"pull-down\"") \
 X(tcu_rangeInputMode6, U08, 25405, "", "1", "0", "2", 0, "\"default\", \"pull-up\", \"pull-down\"") \
 X(tcu_rangeAnalogInput1, U08, 25406, "", "1", "0", "16", 0, "") \
 X(tcu_rangeAnalogInput2, U08, 25407, "", "1", "0", "16", 0, "") \
 X(tcu_rangeAnalogInput3, U08, 25408, "", "1", "0", "16", 0, "") \
 X(tcu_rangeAnalogInput4, U08, 25409, "", "1", "0", "16", 0, "") \
 X(tcu_rangeAnalogInput5, U08, 25410, "", "1", "0", "16", 0, "") \
 X(tcu_rangeAnalogInput6, U08, 25411, "", "1", "0", "16", 0, "") \
 X(tcu_tcc_pwm_solenoid_freq, U16, 25412, "Hz", "1", "0", "3000", 0, "") \
 X(tcu_pc_solenoid_freq, U16, 25414, "Hz", "1", "0", "3000", 0, "") \
 X(tcu_32_solenoid_freq, U16, 25416, "Hz", "1", "0", "3000", 0, "") \
 X(tcuInputSpeedSensorTeeth, U08, 25418, "", "1", "0", "255", 0, "") \
 X(issFilterReciprocal, U08, 25419, "", "1", "0", "255", 0, "") \
 X(outputShaftSpeedSensorTeeth, U08, 25420, "", "1", "0", "255", 0, "") \
 X(ossFilterReciprocal, U08, 25421, "", "1", "0", "255", 0, "") \
 X(tcu_shiftTime, F32, 25424, "ms", "1", "0", "3000", 0, "") \
 X(tcu_rangeSensorBiasResistor, F32, 25428, "Ohm", "1", "0", "200000", 1, "")
#define CE_P2_TCU_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(tcuEnabled, 25344, 0, "disabled", "enabled", 22) \
 X(tcu_rangeSensorPulldown, 25432, 0, "no", "yes", 22)
#define CE_P2_TCU_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */ \
 X(tcuEnabled)
#define CE_P2_TCU_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(gearControllerMode, 22) \
 X(transmissionControllerMode, 22) \
 X(tcu_solenoid1, 22) \
 X(tcu_solenoid2, 22) \
 X(tcu_solenoid3, 22) \
 X(tcu_solenoid4, 22) \
 X(tcu_solenoid5, 22) \
 X(tcu_solenoid6, 22) \
 X(tcu_tcc_onoff_solenoid, 22) \
 X(tcu_tcc_pwm_solenoid, 22) \
 X(tcu_pc_solenoid_pin, 22) \
 X(tcu_32_solenoid_pin, 22) \
 X(tcuInputSpeedSensorPin, 22) \
 X(outputShaftSpeedSensorPin, 22) \
 X(tcuUpshiftButtonPin, 22) \
 X(tcuDownshiftButtonPin, 22) \
 X(tcu_rangeInput1, 22) \
 X(tcu_rangeInput2, 22) \
 X(tcu_rangeInput3, 22) \
 X(tcu_rangeInput4, 22) \
 X(tcu_rangeInput5, 22) \
 X(tcu_rangeInput6, 22) \
 X(tcu_solenoid_mode1, 22) \
 X(tcu_solenoid_mode2, 22) \
 X(tcu_solenoid_mode3, 22) \
 X(tcu_solenoid_mode4, 22) \
 X(tcu_solenoid_mode5, 22) \
 X(tcu_solenoid_mode6, 22) \
 X(tcu_tcc_onoff_solenoid_mode, 22) \
 X(tcu_tcc_pwm_solenoid_mode, 22) \
 X(tcu_pc_solenoid_pin_mode, 22) \
 X(tcu_32_solenoid_pin_mode, 22) \
 X(tcuUpshiftButtonPinMode, 22) \
 X(tcuDownshiftButtonPinMode, 22) \
 X(tcu_rangeInputMode1, 22) \
 X(tcu_rangeInputMode2, 22) \
 X(tcu_rangeInputMode3, 22) \
 X(tcu_rangeInputMode4, 22) \
 X(tcu_rangeInputMode5, 22) \
 X(tcu_rangeInputMode6, 22) \
 X(tcu_rangeAnalogInput1, 22) \
 X(tcu_rangeAnalogInput2, 22) \
 X(tcu_rangeAnalogInput3, 22) \
 X(tcu_rangeAnalogInput4, 22) \
 X(tcu_rangeAnalogInput5, 22) \
 X(tcu_rangeAnalogInput6, 22) \
 X(tcu_tcc_pwm_solenoid_freq, 22) \
 X(tcu_pc_solenoid_freq, 22) \
 X(tcu_32_solenoid_freq, 22) \
 X(tcuInputSpeedSensorTeeth, 22) \
 X(issFilterReciprocal, 22) \
 X(outputShaftSpeedSensorTeeth, 22) \
 X(ossFilterReciprocal, 22) \
 X(tcu_shiftTime, 22) \
 X(tcu_rangeSensorBiasResistor, 22) \
 X(tcuSolenoidTable, 22) \
 X(tcu_pcAirmassBins, 22) \
 X(tcu_pcValsR, 22) \
 X(tcu_pcValsN, 22) \
 X(tcu_pcVals1, 22) \
 X(tcu_pcVals2, 22) \
 X(tcu_pcVals3, 22) \
 X(tcu_pcVals4, 22) \
 X(tcu_pcVals12, 22) \
 X(tcu_pcVals23, 22) \
 X(tcu_pcVals34, 22) \
 X(tcu_pcVals21, 22) \
 X(tcu_pcVals32, 22) \
 X(tcu_pcVals43, 22) \
 X(tcu_tccTpsBins, 22) \
 X(tcu_tccLockSpeed, 22) \
 X(tcu_tccUnlockSpeed, 22) \
 X(tcu_32SpeedBins, 22) \
 X(tcu_32Vals, 22) \
 X(tcu_shiftTpsBins, 22) \
 X(tcu_shiftSpeed12, 22) \
 X(tcu_shiftSpeed23, 22) \
 X(tcu_shiftSpeed34, 22) \
 X(tcu_shiftSpeed21, 22) \
 X(tcu_shiftSpeed32, 22) \
 X(tcu_shiftSpeed43, 22) \
 X(tcu_rangeP, 22) \
 X(tcu_rangeR, 22) \
 X(tcu_rangeN, 22) \
 X(tcu_rangeD, 22) \
 X(tcu_rangeM, 22) \
 X(tcu_rangeM3, 22) \
 X(tcu_rangeM2, 22) \
 X(tcu_rangeM1, 22) \
 X(tcu_rangePlus, 22) \
 X(tcu_rangeMinus, 22) \
 X(tcu_rangeLow, 22)
#define CE_P2_TCU_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(gearControllerMode) \
 X(transmissionControllerMode) \
 X(tcu_solenoid1) \
 X(tcu_solenoid2) \
 X(tcu_solenoid3) \
 X(tcu_solenoid4) \
 X(tcu_solenoid5) \
 X(tcu_solenoid6) \
 X(tcu_tcc_onoff_solenoid) \
 X(tcu_tcc_pwm_solenoid) \
 X(tcu_pc_solenoid_pin) \
 X(tcu_32_solenoid_pin) \
 X(tcuInputSpeedSensorPin) \
 X(outputShaftSpeedSensorPin) \
 X(tcuUpshiftButtonPin) \
 X(tcuDownshiftButtonPin) \
 X(tcu_rangeInput1) \
 X(tcu_rangeInput2) \
 X(tcu_rangeInput3) \
 X(tcu_rangeInput4) \
 X(tcu_rangeInput5) \
 X(tcu_rangeInput6) \
 X(tcu_solenoid_mode1) \
 X(tcu_solenoid_mode2) \
 X(tcu_solenoid_mode3) \
 X(tcu_solenoid_mode4) \
 X(tcu_solenoid_mode5) \
 X(tcu_solenoid_mode6) \
 X(tcu_tcc_onoff_solenoid_mode) \
 X(tcu_tcc_pwm_solenoid_mode) \
 X(tcu_pc_solenoid_pin_mode) \
 X(tcu_32_solenoid_pin_mode) \
 X(tcuUpshiftButtonPinMode) \
 X(tcuDownshiftButtonPinMode) \
 X(tcu_rangeInputMode1) \
 X(tcu_rangeInputMode2) \
 X(tcu_rangeInputMode3) \
 X(tcu_rangeInputMode4) \
 X(tcu_rangeInputMode5) \
 X(tcu_rangeInputMode6) \
 X(tcu_rangeAnalogInput1) \
 X(tcu_rangeAnalogInput2) \
 X(tcu_rangeAnalogInput3) \
 X(tcu_rangeAnalogInput4) \
 X(tcu_rangeAnalogInput5) \
 X(tcu_rangeAnalogInput6) \
 X(tcu_tcc_pwm_solenoid_freq) \
 X(tcu_pc_solenoid_freq) \
 X(tcu_32_solenoid_freq) \
 X(tcuInputSpeedSensorTeeth) \
 X(issFilterReciprocal) \
 X(outputShaftSpeedSensorTeeth) \
 X(ossFilterReciprocal)
#define CE_P2_TCU_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_TCU_ARRAYS(X) \
 X(tcuSolenoidTable, U08, 25433, 6, 10, "onoff", "1", "0", "1", 0) \
 X(tcu_pcAirmassBins, U08, 25493, 8, 1, "Airmass", "5.0", "0", "1200", 0) \
 X(tcu_pcValsR, U08, 25501, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcValsN, U08, 25509, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals1, U08, 25517, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals2, U08, 25525, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals3, U08, 25533, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals4, U08, 25541, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals12, U08, 25549, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals23, U08, 25557, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals34, U08, 25565, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals21, U08, 25573, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals32, U08, 25581, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_pcVals43, U08, 25589, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_tccTpsBins, U08, 25597, 8, 1, "TPS", "1", "0", "255", 0) \
 X(tcu_tccLockSpeed, U08, 25605, 8, 1, "km/h", "1", "0", "255", 0) \
 X(tcu_tccUnlockSpeed, U08, 25613, 8, 1, "km/h", "1", "0", "255", 0) \
 X(tcu_32SpeedBins, U08, 25621, 8, 1, "km/h", "1", "0", "255", 0) \
 X(tcu_32Vals, U08, 25629, 8, 1, "%", "1", "0", "255", 0) \
 X(tcu_shiftTpsBins, U08, 25637, 8, 1, "%", "1", "0", "255", 2) \
 X(tcu_shiftSpeed12, U08, 25645, 8, 1, "km/h", "1", "0", "255", 0) \
 X(tcu_shiftSpeed23, U08, 25653, 8, 1, "km/h", "1", "0", "255", 0) \
 X(tcu_shiftSpeed34, U08, 25661, 8, 1, "km/h", "1", "0", "255", 0) \
 X(tcu_shiftSpeed21, U08, 25669, 8, 1, "km/h", "1", "0", "255", 0) \
 X(tcu_shiftSpeed32, U08, 25677, 8, 1, "km/h", "1", "0", "255", 0) \
 X(tcu_shiftSpeed43, U08, 25685, 8, 1, "km/h", "1", "0", "255", 0) \
 X(tcu_rangeP, F32, 25696, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangeR, F32, 25720, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangeN, F32, 25744, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangeD, F32, 25768, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangeM, F32, 25792, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangeM3, F32, 25816, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangeM2, F32, 25840, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangeM1, F32, 25864, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangePlus, F32, 25888, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangeMinus, F32, 25912, 6, 1, "level", "1", "0", "200000", 0) \
 X(tcu_rangeLow, F32, 25936, 6, 1, "level", "1", "0", "200000", 0)
#define CE_S_tcu_pcAirmassBins (5.0f)
#define CE_BM_tcu_pcAirmassBins (1.0f / 5.0f)
/* tcu_controller_s and the shaft sensors' channels (rusEFI's names), published from the ce_tcu_rt the platform points ce_engine.tcu at
   (none: zero). tcuFlags: bit 0 isShifting. */
#define CE_P2_TCU_OCH(X) \
 X(tcuCurrentGear, S08, 1600, "gear", "1", 0) \
 X(pressureControlDuty, S08, 1601, "%", "1", 0) \
 X(torqueConverterDuty, S08, 1602, "%", "1", 0) \
 X(tcuDesiredGear, S08, 1603, "gear", "1", 0) \
 X(tcRatio, U16, 1604, "value", "0.01", 2) \
 X(ISSValue, U16, 1606, "RPM", "1", 0) \
 X(lastShiftTime, F32, 1608, "s", "1", 3) \
 X(issEdgeCounter, U32, 1612, "", "1", 0) \
 X(outputShaftSpeed, F32, 1616, "RPM", "1", 1) \
 X(tcuFlags, U08, 1620, "", "1", 0)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_tcu_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_tcu_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_tcu_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_TCU_H */
