/* ce_p2_idle2.h - tune page 2, area "idle2": declarations.
 * More idle tables (extends idle): rusEFI's modeled-flow idle (modeledFlowIdle, the idle flow estimate, the airmass to timing
 * table, idleMaximumAirmass; the library is ce_thrm.h, run by ce_idlex). Tune revision 15.
 *
 * Page-2 bytes [17920, 17920 + 512) are reserved for this
 * area, with no output channels (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_idle2.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_IDLE2_H
#define CE_P2_IDLE2_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_IDLE2_OFF      17920
#define CE_P2_IDLE2_SIZE     512
#define CE_P2_IDLE2_BUDGET   160   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_IDLE2_OCH_OFF  0
#define CE_P2_IDLE2_OCH_SIZE 0
#define CE_P2_IDLE2_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_IDLE2_OCH2_SIZE 0

#define CE_P2_IDLE2_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(modeledFlowIdle, 17961, 0, "no", "yes", 15) \
 X(ltitEnabled, 17962, 0, "no", "yes", 21) \
 X(useStepperIdle, 18045, 0, "no", "yes", 23) \
 X(useRawOutputToDriveIdleStepper, 18046, 0, "no", "yes", 23) \
 X(stepper_dc_use_two_wires, 18047, 0, "no", "yes", 23) \
 X(stepperForceParkingEveryRestart, 18052, 0, "no", "yes", 23)
#define CE_P2_IDLE2_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */ \
 X(useStepperIdle) X(useRawOutputToDriveIdleStepper) X(stepper_dc_use_two_wires)
#define CE_P2_IDLE2_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(idleMaximumAirmass, 15) X(idleFlowEstimateFlow, 15) X(idleFlowEstimatePosition, 15) X(airmassToTimingBins, 15) \
 X(airmassToTimingValues, 15) \
 X(ltitEmaAlpha, 21) \
 X(ltitStableRpmThreshold, 21) \
 X(ltitStableTime, 21) \
 X(ltitCorrectionRate, 21) \
 X(ltitIgnitionOnDelay, 21) \
 X(ltitIgnitionOffSaveDelay, 21) \
 X(ltitClampMin, 21) \
 X(ltitClampMax, 21) \
 X(ltitIntegratorThreshold, 21) \
 X(ltitSmoothingIntensity, 21) \
 X(ltitTable, 21) \
 X(idleStepperReactionTime, 23) X(idleStepperTotalSteps, 23) X(idle_stepperStepPin, 23) X(idle_stepperDirectionPin, 23) \
 X(stepperEnablePin, 23) X(stepperDcIo1_directionPin1, 23) X(stepperDcIo1_directionPin2, 23) X(stepperDcIo1_controlPin, 23) \
 X(stepperDcIo1_disablePin, 23) X(stepperDcIo2_directionPin1, 23) X(stepperDcIo2_directionPin2, 23) X(stepperDcIo2_controlPin, 23) \
 X(stepperDcIo2_disablePin, 23) X(stepper_raw_output1, 23) X(stepper_raw_output2, 23) X(stepper_raw_output3, 23) \
 X(stepper_raw_output4, 23) X(stepperDirectionPinMode, 23) X(stepperEnablePinMode, 23) X(stepperNumMicroSteps, 23) \
 X(stepperParkingExtraSteps, 23) X(stepperMinDutyCycle, 23) X(stepperMaxDutyCycle, 23)
#define CE_P2_IDLE2_SCALARS(X) \
 X(idleMaximumAirmass, U08, 17960, "mg", "2", "0", "500", 1, "") \
 X(ltitEmaAlpha, U08, 17963, "0-255", "1", "1", "255", 0, "") \
 X(ltitStableRpmThreshold, U08, 17964, "rpm", "1", "1", "100", 0, "") \
 X(ltitStableTime, U08, 17965, "s", "1", "1", "30", 0, "") \
 X(ltitCorrectionRate, U08, 17966, "%/s", "1", "1", "100", 0, "") \
 X(ltitIgnitionOnDelay, U08, 17967, "s", "1", "1", "60", 0, "") \
 X(ltitIgnitionOffSaveDelay, U08, 17968, "s", "1", "1", "60", 0, "") \
 X(ltitClampMin, F32, 17972, "%", "1", "0", "100", 1, "") \
 X(ltitClampMax, F32, 17976, "%", "1", "100", "300", 1, "") \
 X(ltitIntegratorThreshold, F32, 17980, "%", "1", "0", "25", 0, "") \
 X(ltitSmoothingIntensity, U08, 17984, "ratio", "0.01", "0", "2.5", 2, "") \
 X(idleStepperReactionTime, F32, 18004, "ms", "1", "1", "300", 0, "") \
 X(idleStepperTotalSteps, U32, 18008, "count", "1", "5", "3000", 0, "") \
 X(idle_stepperStepPin, U16, 18012, "", "1", "0", "32", 0, "") \
 X(idle_stepperDirectionPin, U16, 18014, "", "1", "0", "32", 0, "") \
 X(stepperEnablePin, U16, 18016, "", "1", "0", "32", 0, "") \
 X(stepperDcIo1_directionPin1, U16, 18018, "", "1", "0", "32", 0, "") \
 X(stepperDcIo1_directionPin2, U16, 18020, "", "1", "0", "32", 0, "") \
 X(stepperDcIo1_controlPin, U16, 18022, "", "1", "0", "32", 0, "") \
 X(stepperDcIo1_disablePin, U16, 18024, "", "1", "0", "32", 0, "") \
 X(stepperDcIo2_directionPin1, U16, 18026, "", "1", "0", "32", 0, "") \
 X(stepperDcIo2_directionPin2, U16, 18028, "", "1", "0", "32", 0, "") \
 X(stepperDcIo2_controlPin, U16, 18030, "", "1", "0", "32", 0, "") \
 X(stepperDcIo2_disablePin, U16, 18032, "", "1", "0", "32", 0, "") \
 X(stepper_raw_output1, U16, 18034, "", "1", "0", "32", 0, "") \
 X(stepper_raw_output2, U16, 18036, "", "1", "0", "32", 0, "") \
 X(stepper_raw_output3, U16, 18038, "", "1", "0", "32", 0, "") \
 X(stepper_raw_output4, U16, 18040, "", "1", "0", "32", 0, "") \
 X(stepperDirectionPinMode, U08, 18042, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(stepperEnablePinMode, U08, 18043, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(stepperNumMicroSteps, U08, 18044, "", "1", "0", "8", 0, "\"Full-Step (Default)\", \"INVALID\", \"Half-Step\", \"INVALID\", \"1/4 Micro-Step\", \"INVALID\", \"INVALID\", \"INVALID\", \"1/8 Micro-Step\"") \
 X(stepperParkingExtraSteps, S16, 18048, "%", "1", "0", "3000", 0, "") \
 X(stepperMinDutyCycle, U08, 18050, "%", "1", "0", "100", 0, "") \
 X(stepperMaxDutyCycle, U08, 18051, "%", "1", "0", "100", 0, "")
#define CE_P2_IDLE2_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(idleStepperReactionTime) X(idleStepperTotalSteps) X(idle_stepperStepPin) X(idle_stepperDirectionPin) \
 X(stepperEnablePin) X(stepperDcIo1_directionPin1) X(stepperDcIo1_directionPin2) X(stepperDcIo1_controlPin) \
 X(stepperDcIo1_disablePin) X(stepperDcIo2_directionPin1) X(stepperDcIo2_directionPin2) X(stepperDcIo2_controlPin) \
 X(stepperDcIo2_disablePin) X(stepper_raw_output1) X(stepper_raw_output2) X(stepper_raw_output3) \
 X(stepper_raw_output4) X(stepperDirectionPinMode) X(stepperEnablePinMode) X(stepperNumMicroSteps)
#define CE_P2_IDLE2_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(idleMaximumAirmass, 2.0f) \
 X(ltitSmoothingIntensity, 0.01f)
#define CE_F_idleMaximumAirmass(c) ((float)(c)->idleMaximumAirmass * 2.0f)
#define CE_P2_IDLE2_ARRAYS(X) \
 X(idleFlowEstimateFlow, U16, 17920, 8, 1, "kg/h", "0.01", "0", "200", 2) \
 X(idleFlowEstimatePosition, U08, 17936, 8, 1, "%", "0.5", "0", "100", 1) \
 X(airmassToTimingBins, S08, 17944, 8, 1, "mg", "1", "-100", "100", 0) \
 X(airmassToTimingValues, S08, 17952, 8, 1, "deg", "1", "-30", "30", 0) \
 X(ltitTable, U16, 17986, 8, 1, "%", "0.1", "50", "150", 1)
/* rusEFI's scaled_channel reads (ce_tab.h): a value is raw * CE_S_, a bin is compared as value * CE_BM_ */
#define CE_S_idleFlowEstimateFlow (1.0f / 100.0f)
#define CE_BM_idleFlowEstimateFlow 100.0f
#define CE_S_idleFlowEstimatePosition (1.0f / 2.0f)
#define CE_BM_idleFlowEstimatePosition 2.0f
#define CE_F_ltitSmoothingIntensity(c) ((float)(c)->ltitSmoothingIntensity * 0.01f)
#define CE_S_ltitTable (1.0f / 10.0f)
#define CE_BM_ltitTable (10.0f)
#define CE_P2_IDLE2_OCH(X)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_idle2_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_idle2_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_idle2_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_IDLE2_H */
