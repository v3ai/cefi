/* ce_p2_etb.h - tune page 2, area "etb": declarations.
 * Electronic throttle: two throttles, pedal map, PID, bias tables, and the throttle airflow model's effective area table.
 * The libraries are ce_etb.h and ce_thrm.h. The traction control tables
 * (tractionControlSlipBins, tractionControlSpeedBins, tractionControlEtbDrop) are the ign and prot areas'.
 *
 * Page-2 bytes [8192, 8192 + 2048) and output-channel bytes [512, 512 + 96) are reserved for this
 * area (docs/TUNE_LAYOUT.md); the second throttle's channels and the throttle model's are in the extension range [1456, 1536). The sensor
 * calibration of the throttles and the pedal (tpsMin ... ppsExpAverageAlpha) is the sens area's. Fields carry rusEFI's
 * names, storage types, scales and limits (rusefi_config.txt at 4185dc5, the limits of its generated ini).
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_ETB_H
#define CE_P2_ETB_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_ETB_OFF      8192
#define CE_P2_ETB_SIZE     2048
#define CE_P2_ETB_BUDGET   400   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_ETB_OCH_OFF  512
#define CE_P2_ETB_OCH_SIZE 96
#define CE_P2_ETB_OCH2_OFF  1456     /* the second throttle's channels and the throttle model's */
#define CE_P2_ETB_OCH2_SIZE 80

/* etb_use_two_wires, stepperDcInvertedPins and useHbridgesToDriveIdleStepper choose the hardware: restart bits, a byte each
   (the lint of a restart bit), next to etbFreq and etbFunctions1/2 (one restart range of the tune's hold, 8330 - 8336);
   disableEtbWhenEngineStopped and pauseEtbControl are live, in a byte of their own */
#define CE_P2_ETB_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(disableEtbWhenEngineStopped, 8341, 0, "no", "yes", 14) \
 X(pauseEtbControl, 8341, 1, "no", "yes", 14) \
 X(etb_use_two_wires, 8334, 0, "no", "yes", 14) \
 X(stepperDcInvertedPins, 8335, 0, "no", "yes", 14) \
 X(useHbridgesToDriveIdleStepper, 8336, 0, "no", "yes", 14)
#define CE_P2_ETB_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */ \
 X(etb_use_two_wires) X(stepperDcInvertedPins) X(useHbridgesToDriveIdleStepper)
#define CE_P2_ETB_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(etb_pFactor, 14) X(etb_iFactor, 14) X(etb_dFactor, 14) X(etb_offset, 14) X(etb_periodMs, 14) \
 X(etb_minValue, 14) X(etb_maxValue, 14) X(etbWastegatePid_pFactor, 14) X(etbWastegatePid_iFactor, 14) \
 X(etbWastegatePid_dFactor, 14) X(etbWastegatePid_offset, 14) X(etbWastegatePid_periodMs, 14) \
 X(etbWastegatePid_minValue, 14) X(etbWastegatePid_maxValue, 14) X(etbIdleThrottleRange, 14) \
 X(ALSEtbAdd, 14) X(etb_iTermMin, 14) X(etb_iTermMax, 14) X(etbFreq, 14) X(etbRevLimitStart, 14) \
 X(etbRevLimitRange, 14) X(etbFunctions1, 14) X(etbFunctions2, 14) X(etbMinimumPosition, 14) \
 X(etbMaximumPosition, 14) X(etbJamDetectThreshold, 14) X(etbJamTimeout, 14) \
 X(etbBiasBins, 14) X(etbBiasValues, 14) X(dcWastegateBiasBins, 14) X(dcWastegateBiasValues, 14) \
 X(pedalToTpsTable, 14) X(pedalToTpsPedalBins, 14) X(pedalToTpsRpmBins, 14) X(throttle2TrimTable, 14) \
 X(throttle2TrimTpsBins, 14) X(throttle2TrimRpmBins, 14) \
 X(throttleEstimateEffectiveAreaBins, 15) X(throttleEstimateEffectiveAreaValues, 15)
#define CE_P2_ETB_SCALARS(X) \
 X(etb_pFactor, F32, 8192, "", "1", "-10000", "10000", 4, "") \
 X(etb_iFactor, F32, 8196, "", "1", "-10000", "10000", 4, "") \
 X(etb_dFactor, F32, 8200, "", "1", "-10000", "10000", 4, "") \
 X(etb_offset, S16, 8204, "", "1", "-1000", "1000", 0, "") \
 X(etb_periodMs, S16, 8206, "ms", "1", "0", "3000", 0, "") \
 X(etb_minValue, S16, 8208, "", "1", "-30000", "30000", 0, "") \
 X(etb_maxValue, S16, 8210, "", "1", "-30000", "30000", 0, "") \
 X(etbWastegatePid_pFactor, F32, 8212, "", "1", "-10000", "10000", 4, "") \
 X(etbWastegatePid_iFactor, F32, 8216, "", "1", "-10000", "10000", 4, "") \
 X(etbWastegatePid_dFactor, F32, 8220, "", "1", "-10000", "10000", 4, "") \
 X(etbWastegatePid_offset, S16, 8224, "", "1", "-1000", "1000", 0, "") \
 X(etbWastegatePid_periodMs, S16, 8226, "ms", "1", "0", "3000", 0, "") \
 X(etbWastegatePid_minValue, S16, 8228, "", "1", "-30000", "30000", 0, "") \
 X(etbWastegatePid_maxValue, S16, 8230, "", "1", "-30000", "30000", 0, "") \
 X(etbIdleThrottleRange, F32, 8296, "%", "1", "0", "45", 0, "") \
 X(ALSEtbAdd, U32, 8300, "%", "1", "0", "100", 2, "") \
 X(etb_iTermMin, S16, 8304, "", "1", "-30000", "30000", 0, "") \
 X(etb_iTermMax, S16, 8306, "", "1", "-30000", "30000", 0, "") \
 X(etbFreq, S16, 8330, "Hz", "1", "0", "3000", 0, "") \
 X(etbRevLimitStart, U16, 8310, "rpm", "1", "0", "15000", 0, "") \
 X(etbRevLimitRange, U16, 8312, "rpm", "1", "0", "2000", 0, "") \
 X(etbFunctions1, U08, 8332, "", "1", "0", "5", 0, "\"None\", \"Throttle 1\", \"Throttle 2\", \"Idle Valve\", \"Wastegate\", \"GPIO (uaEFI only)\"") \
 X(etbFunctions2, U08, 8333, "", "1", "0", "5", 0, "\"None\", \"Throttle 1\", \"Throttle 2\", \"Idle Valve\", \"Wastegate\", \"GPIO (uaEFI only)\"") \
 X(etbMinimumPosition, U08, 8337, "%", "0.1", "0", "10", 1, "") \
 X(etbMaximumPosition, U08, 8338, "%", "1", "70", "100", 0, "") \
 X(etbJamDetectThreshold, U08, 8339, "%", "1", "0", "50", 0, "") \
 X(etbJamTimeout, U08, 8340, "sec", "0.02", "0", "5", 2, "")
/* the hardware: the functions and the frequency take effect with the engine stopped (rusEFI: requiresPowerCycle) */
#define CE_P2_ETB_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(etbFunctions1) X(etbFunctions2) X(etbFreq)
#define CE_P2_ETB_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(etbMinimumPosition, (1.0f / 10.0f)) X(etbJamTimeout, (1.0f / 50.0f))
#define CE_P2_ETB_ARRAYS(X) \
 X(etbBiasBins, F32, 8232, 8, 1, "target TPS position", "1", "0", "100", 0) \
 X(etbBiasValues, F32, 8264, 8, 1, "ETB duty cycle bias", "1", "-100", "100", 2) \
 X(dcWastegateBiasValues, S16, 8314, 8, 1, "DC wastegate duty cycle bias", "0.01", "-100", "100", 2) \
 X(throttleEstimateEffectiveAreaBins, U16, 8342, 12, 1, "%", "0.1", "0", "100", 1) \
 X(throttleEstimateEffectiveAreaValues, U16, 8366, 12, 1, "g/s", "0.1", "0", "6500", 1) \
 X(dcWastegateBiasBins, S08, 8396, 8, 1, "target DC position", "1", "0", "100", 0) \
 X(pedalToTpsTable, U08, 8404, 8, 8, "%", "1", "0", "100", 0) \
 X(pedalToTpsPedalBins, U08, 8468, 8, 1, "%", "1", "0", "120", 0) \
 X(pedalToTpsRpmBins, U08, 8476, 8, 1, "RPM", "100", "0", "25000", 0) \
 X(throttle2TrimTable, S08, 8484, 6, 6, "%", "0.1", "-10", "10", 1) \
 X(throttle2TrimTpsBins, U08, 8520, 6, 1, "%", "1", "0", "120", 0) \
 X(throttle2TrimRpmBins, U08, 8526, 6, 1, "RPM", "100", "0", "25000", 0)
/* rusEFI's scaled_channel reads (ce_tab.h): a scalar is raw * (float(div) / mul) (CE_F_), a table or curve value likewise
   (CE_S_), a bin is compared as value * (float(mul) / div) (CE_BM_) */
#define CE_F_etbMinimumPosition(c) ((float)(c)->etbMinimumPosition * (1.0f / 10.0f))
#define CE_F_etbJamTimeout(c) ((float)(c)->etbJamTimeout * (1.0f / 50.0f))
#define CE_S_dcWastegateBiasValues (1.0f / 100.0f)
#define CE_S_throttleEstimateEffectiveAreaBins (1.0f / 10.0f)
#define CE_BM_throttleEstimateEffectiveAreaBins 10.0f
#define CE_S_throttleEstimateEffectiveAreaValues (1.0f / 10.0f)
#define CE_S_pedalToTpsRpmBins 100.0f
#define CE_BM_pedalToTpsRpmBins (1.0f / 100.0f)
#define CE_S_throttle2TrimTable (1.0f / 10.0f)
#define CE_S_throttle2TrimRpmBins 100.0f
#define CE_BM_throttle2TrimRpmBins (1.0f / 100.0f)

/* the function of throttle i (0, 1): rusEFI's etbFunctions[i] */
#define CE_ETB_FUNC(c, i) ((i) ? (c)->etbFunctions2 : (c)->etbFunctions1)

/* electronic_throttle_s of throttle 1 (the base range) and 2 (the extension) with rusEFI's "etb1" / "etb2" prefix; the three
   flags are bytes (rusEFI has them as bits of a word). Then rusEFI's output_channels.txt entries etb1DutyCycle, etbStatus and
   wastegateDcStatus (pid_status_s) */
#define CE_P2_ETB_OCH(X) \
 X(etb1etbCurrentTarget, F32, 512, "%", "1", 2) \
 X(etb1boardEtbAdjustment, F32, 516, "%", "1", 2) \
 X(etb1targetWithIdlePosition, F32, 520, "%", "1", 2) \
 X(etb1luaAdjustment, F32, 524, "%", "1", 2) \
 X(etb1trim, F32, 528, "%", "1", 2) \
 X(etb1adjustedEtbTarget, S16, 532, "%", "0.01", 2) \
 X(etb1m_adjustedTarget, S16, 534, "%", "0.01", 2) \
 X(etb1m_wastegatePosition, F32, 536, "%", "1", 2) \
 X(etb1m_lastPidDtMs, F32, 540, "mS", "1", 3) \
 X(etb1etbFeedForward, F32, 544, "", "1", 2) \
 X(etb1integralError, F32, 548, "", "1", 3) \
 X(etb1etbRevLimitActive, U08, 552, "", "1", 0) \
 X(etb1jamDetected, U08, 553, "", "1", 0) \
 X(etb1validPlantPosition, U08, 554, "", "1", 0) \
 X(etb1etbTpsErrorCounter, U16, 556, "count", "1", 0) \
 X(etb1etbPpsErrorCounter, U16, 558, "count", "1", 0) \
 X(etb1etbErrorCode, S08, 560, "", "1", 0) \
 X(etb1etbErrorCodeBlinker, S08, 561, "", "1", 0) \
 X(etb1tcEtbDrop, S08, 562, "%", "1", 0) \
 X(etb1jamTimer, U16, 564, "sec", "0.01", 2) \
 X(etb1state, U08, 566, "", "1", 0) \
 X(etb1DutyCycle, S16, 568, "%", "0.01", 2) \
 X(etbStatus_pTerm, F32, 572, "", "1", 2) \
 X(etbStatus_iTerm, S16, 576, "", "0.01", 2) \
 X(etbStatus_dTerm, S16, 578, "", "0.01", 2) \
 X(etbStatus_output, S16, 580, "", "0.01", 2) \
 X(etbStatus_error, S16, 582, "", "0.01", 2) \
 X(etbStatus_resetCounter, U32, 584, "", "1", 0) \
 X(wastegateDcStatus_pTerm, F32, 588, "", "1", 2) \
 X(wastegateDcStatus_iTerm, S16, 592, "", "0.01", 2) \
 X(wastegateDcStatus_dTerm, S16, 594, "", "0.01", 2) \
 X(wastegateDcStatus_output, S16, 596, "", "0.01", 2) \
 X(wastegateDcStatus_error, S16, 598, "", "0.01", 2) \
 X(wastegateDcStatus_resetCounter, U32, 600, "", "1", 0) \
 X(etb2etbCurrentTarget, F32, 1456, "%", "1", 2) \
 X(etb2boardEtbAdjustment, F32, 1460, "%", "1", 2) \
 X(etb2targetWithIdlePosition, F32, 1464, "%", "1", 2) \
 X(etb2luaAdjustment, F32, 1468, "%", "1", 2) \
 X(etb2trim, F32, 1472, "%", "1", 2) \
 X(etb2adjustedEtbTarget, S16, 1476, "%", "0.01", 2) \
 X(etb2m_adjustedTarget, S16, 1478, "%", "0.01", 2) \
 X(etb2m_wastegatePosition, F32, 1480, "%", "1", 2) \
 X(etb2m_lastPidDtMs, F32, 1484, "mS", "1", 3) \
 X(etb2etbFeedForward, F32, 1488, "", "1", 2) \
 X(etb2integralError, F32, 1492, "", "1", 3) \
 X(etb2etbRevLimitActive, U08, 1496, "", "1", 0) \
 X(etb2jamDetected, U08, 1497, "", "1", 0) \
 X(etb2validPlantPosition, U08, 1498, "", "1", 0) \
 X(etb2etbTpsErrorCounter, U16, 1500, "count", "1", 0) \
 X(etb2etbPpsErrorCounter, U16, 1502, "count", "1", 0) \
 X(etb2etbErrorCode, S08, 1504, "", "1", 0) \
 X(etb2etbErrorCodeBlinker, S08, 1505, "", "1", 0) \
 X(etb2tcEtbDrop, S08, 1506, "%", "1", 0) \
 X(etb2jamTimer, U16, 1508, "sec", "0.01", 2) \
 X(etb2state, U08, 1510, "", "1", 0) \
 X(AirthrottleUseWotModel, U08, 1512, "", "1", 0) \
 X(AirthrottleModelCrossoverAngle, S16, 1514, "%", "0.01", 2) \
 X(AirthrottleEstimatedFlow, F32, 1516, "g/s", "1", 2)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_etb_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_etb_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_etb_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_ETB_H */
