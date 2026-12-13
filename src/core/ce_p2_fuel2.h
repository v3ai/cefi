/* ce_p2_fuel2.h - tune page 2, area "fuel 2: long-term trim, blends, second tables, injection timing": declarations.
 *
 * Page-2 bytes [5376, 5376 + 1536) and output-channel bytes [408, 408 + 40) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_fuel2.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_FUEL2_H
#define CE_P2_FUEL2_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_FUEL2_OFF      5376
#define CE_P2_FUEL2_SIZE     1536
#define CE_P2_FUEL2_BUDGET   1072   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_FUEL2_OCH_OFF  408   /* was 384 + 64: sens2 took the first 24 bytes (step 4b) */
#define CE_P2_FUEL2_OCH_SIZE 40
#define CE_P2_FUEL2_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_FUEL2_OCH2_SIZE 0

#define CE_P2_FUEL2_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(ltft_enabled, 5376, 0, "no", "yes", 10) \
 X(ltft_correctionEnabled, 5376, 1, "no", "yes", 10) \
 X(enableStagedInjection, 5388, 0, "disabled", "enabled", 11) \
 X(fuelClosedLoopCorrectionEnabled, 5388, 1, "disabled", "enabled", 11) \
 X(stftIgnoreErrorMagnitude, 5388, 2, "no", "yes", 11) \
 X(useEngineStateMachine, 5388, 3, "disabled", "enabled", 11) \
 X(stateBasedStft, 5388, 4, "disabled", "enabled", 11) \
 X(injectorFlowAsMassFlow, 5388, 5, "cc/min", "grams per second", 11) \
 X(wallWettingPerEvent, 6348, 0, "per cycle", "per injection event", 13) \
 X(useAbsolutePressureForLagTime, 6430, 0, "no", "yes", 16) \
 X(useInjectorFlowLinearizationTable, 6430, 1, "no", "yes", 16)
#define CE_P2_FUEL2_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_FUEL2_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(ltft_deadband, 10) \
 X(ltft_maxAdd, 10) \
 X(ltft_maxRemove, 10) \
 X(ltft_timeConstant1, 10) \
 X(ltft_timeConstant2, 10) \
 X(ltft_timeConstant3, 10) \
 X(ltft_timeConstant4, 10) \
 X(injectorStagingTable, 11) \
 X(injectorStagingLoadBins, 11) \
 X(injectorStagingRpmBins, 11) \
 X(injectionTimingMode, 11) \
 X(injectionPhase, 11) \
 X(injPhaseLoadBins, 11) \
 X(injPhaseRpmBins, 11) \
 X(noFuelTrimAfterDfcoTime, 11) \
 X(noFuelTrimAfterAccelTime, 11) \
 X(stft_maxIdleRegionRpm, 11) \
 X(stft_maxOverrunLoad, 11) \
 X(stft_minPowerLoad, 11) \
 X(stft_deadband, 11) \
 X(stft_minClt, 11) \
 X(stft_minAfr, 11) \
 X(stft_maxAfr, 11) \
 X(stft_startupDelay, 11) \
 X(stft_cellCfgs1_maxAdd, 11) \
 X(stft_cellCfgs1_maxRemove, 11) \
 X(stft_cellCfgs1_timeConstant, 11) \
 X(stft_cellCfgs2_maxAdd, 11) \
 X(stft_cellCfgs2_maxRemove, 11) \
 X(stft_cellCfgs2_timeConstant, 11) \
 X(stft_cellCfgs3_maxAdd, 11) \
 X(stft_cellCfgs3_maxRemove, 11) \
 X(stft_cellCfgs3_timeConstant, 11) \
 X(stft_cellCfgs4_maxAdd, 11) \
 X(stft_cellCfgs4_maxRemove, 11) \
 X(stft_cellCfgs4_timeConstant, 11) \
 X(cylinderBankSelect1, 11) \
 X(cylinderBankSelect2, 11) \
 X(cylinderBankSelect3, 11) \
 X(cylinderBankSelect4, 11) \
 X(cylinderBankSelect5, 11) \
 X(cylinderBankSelect6, 11) \
 X(cylinderBankSelect7, 11) \
 X(cylinderBankSelect8, 11) \
 X(cylinderBankSelect9, 11) \
 X(cylinderBankSelect10, 11) \
 X(cylinderBankSelect11, 11) \
 X(cylinderBankSelect12, 11) \
 X(injectorSecondary_flow, 11) \
 X(injectorSecondary_battLagCorrBattBins, 11) \
 X(injectorSecondary_battLagCorrPressBins, 11) \
 X(injectorSecondary_battLagCorrTable, 11) \
 X(secondaryInjectorCompensationMode, 11) \
 X(secondaryInjectorFuelReferencePressure, 11) \
 X(fuelTrims1_table, 13) \
 X(fuelTrims2_table, 13) \
 X(fuelTrims3_table, 13) \
 X(fuelTrims4_table, 13) \
 X(fuelTrims5_table, 13) \
 X(fuelTrims6_table, 13) \
 X(fuelTrims7_table, 13) \
 X(fuelTrims8_table, 13) \
 X(fuelTrims9_table, 13) \
 X(fuelTrims10_table, 13) \
 X(fuelTrims11_table, 13) \
 X(fuelTrims12_table, 13) \
 X(fuelTrimLoadBins, 13) \
 X(fuelTrimRpmBins, 13) \
 X(fuelReferencePressure, 16) X(fuelPressureSensorMode, 16) X(injectorCompensationMode, 16) \
 X(injector_battLagCorrPressBins, 16) X(injector_battLagCorrBattBins, 16) X(injector_battLagCorrTable, 16) \
 X(injectorFlowLinearization, 16) X(injectorFlowLinearizationFuelMassBins, 16) X(injectorFlowLinearizationPressureBins, 16)
#define CE_P2_FUEL2_SCALARS(X) \
 X(ltft_deadband, U08, 5377, "%", "0.1", "0", "3", 1, "") \
 X(ltft_maxAdd, U08, 5378, "%", "0.1", "0", "25", 1, "") \
 X(ltft_maxRemove, U08, 5379, "%", "0.1", "0", "25", 1, "") \
 X(ltft_timeConstant1, U16, 5380, "sec", "0.1", "0.1", "3000", 1, "") \
 X(ltft_timeConstant2, U16, 5382, "sec", "0.1", "0.1", "3000", 1, "") \
 X(ltft_timeConstant3, U16, 5384, "sec", "0.1", "0.1", "3000", 1, "") \
 X(ltft_timeConstant4, U16, 5386, "sec", "0.1", "0.1", "3000", 1, "") \
 X(injectionTimingMode, U08, 5450, "", "1", "", "", 0, CE_P2_FUEL2_INJECTIONTIMINGMODE_OPTS) \
 X(noFuelTrimAfterDfcoTime, U08, 6028, "sec", "0.1", "0", "10", 1, "") \
 X(noFuelTrimAfterAccelTime, U08, 6029, "sec", "0.1", "0", "10", 1, "") \
 X(stft_maxIdleRegionRpm, U08, 6030, "RPM", "50.0", "0", "12000", 0, "") \
 X(stft_maxOverrunLoad, U16, 6032, "load", "1", "0", "250", 0, "") \
 X(stft_minPowerLoad, U16, 6034, "load", "1", "0", "250", 0, "") \
 X(stft_deadband, U08, 6036, "%", "0.1", "0", "3", 1, "") \
 X(stft_minClt, S08, 6037, "C", "1", "-20", "100", 0, "") \
 X(stft_minAfr, U08, 6038, "afr", "0.1", "10", "20", 1, "") \
 X(stft_maxAfr, U08, 6039, "afr", "0.1", "10", "20", 1, "") \
 X(stft_startupDelay, U08, 6040, "seconds", "1", "0", "250", 0, "") \
 X(stft_cellCfgs1_maxAdd, U08, 6041, "%", "0.1", "0", "25", 1, "") \
 X(stft_cellCfgs1_maxRemove, U08, 6042, "%", "0.1", "0", "25", 1, "") \
 X(stft_cellCfgs1_timeConstant, U16, 6044, "sec", "0.1", "0.1", "100", 2, "") \
 X(stft_cellCfgs2_maxAdd, U08, 6046, "%", "0.1", "0", "25", 1, "") \
 X(stft_cellCfgs2_maxRemove, U08, 6047, "%", "0.1", "0", "25", 1, "") \
 X(stft_cellCfgs2_timeConstant, U16, 6048, "sec", "0.1", "0.1", "100", 2, "") \
 X(stft_cellCfgs3_maxAdd, U08, 6050, "%", "0.1", "0", "25", 1, "") \
 X(stft_cellCfgs3_maxRemove, U08, 6051, "%", "0.1", "0", "25", 1, "") \
 X(stft_cellCfgs3_timeConstant, U16, 6052, "sec", "0.1", "0.1", "100", 2, "") \
 X(stft_cellCfgs4_maxAdd, U08, 6054, "%", "0.1", "0", "25", 1, "") \
 X(stft_cellCfgs4_maxRemove, U08, 6055, "%", "0.1", "0", "25", 1, "") \
 X(stft_cellCfgs4_timeConstant, U16, 6056, "sec", "0.1", "0.1", "100", 2, "") \
 X(cylinderBankSelect1, U08, 6058, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect2, U08, 6059, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect3, U08, 6060, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect4, U08, 6061, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect5, U08, 6062, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect6, U08, 6063, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect7, U08, 6064, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect8, U08, 6065, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect9, U08, 6066, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect10, U08, 6067, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect11, U08, 6068, "", "1", "0", "1", 0, "") \
 X(cylinderBankSelect12, U08, 6069, "", "1", "0", "1", 0, "") \
 X(injectorSecondary_flow, F32, 6072, "", "1", "0", "99999", 2, "") \
 X(secondaryInjectorCompensationMode, U08, 6132, "", "1", "", "", 0, CE_P2_FUEL2_SECONDARYINJECTORCOMPENSATIONMODE_OPTS) \
 X(secondaryInjectorFuelReferencePressure, F32, 6136, "kPa", "1", "0", "700000", 0, "") \
 X(fuelReferencePressure, F32, 6352, "kPa", "1", "50", "700000", 0, "") \
 X(fuelPressureSensorMode, U08, 6428, "", "1", "0", "2", 0, "\"Absolute\", \"Gauge\", \"Differential\"") \
 X(injectorCompensationMode, U08, 6429, "", "1", "", "", 0, CE_P2_FUEL2_SECONDARYINJECTORCOMPENSATIONMODE_OPTS)
/* rusEFI: requiresPowerCycle = injectorCompensationMode */
#define CE_P2_FUEL2_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(injectorCompensationMode)
#define CE_P2_FUEL2_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(ltft_deadband, (1.0f / 10.0f)) \
 X(ltft_maxAdd, (1.0f / 10.0f)) \
 X(ltft_maxRemove, (1.0f / 10.0f)) \
 X(ltft_timeConstant1, (1.0f / 10.0f)) \
 X(ltft_timeConstant2, (1.0f / 10.0f)) \
 X(ltft_timeConstant3, (1.0f / 10.0f)) \
 X(ltft_timeConstant4, (1.0f / 10.0f)) \
 X(noFuelTrimAfterDfcoTime, (1.0f / 10.0f)) \
 X(noFuelTrimAfterAccelTime, (1.0f / 10.0f)) \
 X(stft_maxIdleRegionRpm, 50.0f) \
 X(stft_deadband, (1.0f / 10.0f)) \
 X(stft_minAfr, (1.0f / 10.0f)) \
 X(stft_maxAfr, (1.0f / 10.0f)) \
 X(stft_cellCfgs1_maxAdd, (1.0f / 10.0f)) \
 X(stft_cellCfgs1_maxRemove, (1.0f / 10.0f)) \
 X(stft_cellCfgs1_timeConstant, (1.0f / 10.0f)) \
 X(stft_cellCfgs2_maxAdd, (1.0f / 10.0f)) \
 X(stft_cellCfgs2_maxRemove, (1.0f / 10.0f)) \
 X(stft_cellCfgs2_timeConstant, (1.0f / 10.0f)) \
 X(stft_cellCfgs3_maxAdd, (1.0f / 10.0f)) \
 X(stft_cellCfgs3_maxRemove, (1.0f / 10.0f)) \
 X(stft_cellCfgs3_timeConstant, (1.0f / 10.0f)) \
 X(stft_cellCfgs4_maxAdd, (1.0f / 10.0f)) \
 X(stft_cellCfgs4_maxRemove, (1.0f / 10.0f)) \
 X(stft_cellCfgs4_timeConstant, (1.0f / 10.0f))
#define CE_P2_FUEL2_ARRAYS(X) \
 X(injector_battLagCorrPressBins, U32, 6356, 2, 1, "kPa", "0.1", "0", "30000", 2) \
 X(injector_battLagCorrBattBins, S16, 6364, 8, 1, "volts", "0.01", "0", "22", 2) \
 X(injector_battLagCorrTable, S16, 6380, 2, 8, "ms", "0.01", "0", "50", 2) \
 X(injectorFlowLinearization, U16, 6412, 2, 2, "ms", "0.01", "0", "600", 2) \
 X(injectorFlowLinearizationFuelMassBins, U16, 6420, 2, 1, "fuel mass/mg", "0.01", "0", "650", 2) \
 X(injectorFlowLinearizationPressureBins, U16, 6424, 2, 1, "bar", "0.1", "0", "300", 1) \
 X(injectorStagingTable, U08, 5389, 6, 6, "%", "1", "0", "90", 0) \
 X(injectorStagingLoadBins, U16, 5426, 6, 1, "load", "1", "0", "650", 0) \
 X(injectorStagingRpmBins, U16, 5438, 6, 1, "RPM", "1", "0", "18000", 0) \
 X(injectionPhase, S16, 5452, 16, 16, "deg", "1", "-720", "720", 0) \
 X(injPhaseLoadBins, U16, 5964, 16, 1, "kPa", "1", "0", "650", 0) \
 X(injPhaseRpmBins, U16, 5996, 16, 1, "RPM", "1", "0", "18000", 0) \
 X(injectorSecondary_battLagCorrBattBins, S16, 6076, 8, 1, "volts", "0.01", "0", "22", 2) \
 X(injectorSecondary_battLagCorrPressBins, U32, 6092, 2, 1, "kPa", "0.1", "0", "30000", 2) \
 X(injectorSecondary_battLagCorrTable, S16, 6100, 2, 8, "ms", "0.01", "0", "50", 2) \
 X(fuelTrims1_table, S08, 6140, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims2_table, S08, 6156, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims3_table, S08, 6172, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims4_table, S08, 6188, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims5_table, S08, 6204, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims6_table, S08, 6220, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims7_table, S08, 6236, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims8_table, S08, 6252, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims9_table, S08, 6268, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims10_table, S08, 6284, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims11_table, S08, 6300, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrims12_table, S08, 6316, 4, 4, "", "0.2", "-25", "25", 1) \
 X(fuelTrimLoadBins, U16, 6332, 4, 1, "load", "1", "0", "650", 0) \
 X(fuelTrimRpmBins, U16, 6340, 4, 1, "rpm", "1", "0", "20000", 0)
#define CE_P2_FUEL2_OCH(X) \
 X(ltftFlags, U08, 408, "", "1", 0) \
 X(lambdaMonitorFlags, U08, 409, "", "1", 0) \
 X(rollingLaunchFlags, U08, 410, "", "1", 0) \
 X(stftCorrectionState, U08, 411, "", "1", 0) \
 X(stftLearningState1, U08, 412, "", "1", 0) \
 X(stftLearningState2, U08, 413, "", "1", 0) \
 X(stftCorrectionBinIdx, S08, 414, "", "1", 0) \
 X(stftLearningBinIdx, S08, 415, "", "1", 0) \
 X(stftInputError1, S16, 416, "", "0.0001", 4) \
 X(stftInputError2, S16, 418, "", "0.0001", 4) \
 X(stftCorrection1, U16, 420, "", "0.0001", 4) \
 X(stftCorrection2, U16, 422, "", "0.0001", 4) \
 X(lambdaTimeSinceGood, U16, 424, "s", "0.1", 1) \
 X(injectionStage2Fraction, U16, 426, "", "0.0001", 4) \
 X(injectionDurationStage2, U16, 428, "ms", "0.001", 3) \
 X(injectorDutyStage2, U16, 430, "%", "0.01", 2) \
 X(injectionOffset, S16, 432, "deg", "0.1", 1) \
 X(rollingLaunchSparkSkipRatio, U16, 434, "", "0.0001", 4) \
 X(rollingLaunchTimingRetardOut, S16, 436, "deg", "0.1", 1) \
 X(rollingLaunchTargetRpm, U16, 438, "rpm", "1", 0) \
 X(rollingLaunchCapturedRpm, U16, 440, "rpm", "1", 0) \
 X(ltftCorrection1, U16, 442, "", "0.0001", 4) \
 X(ltftCorrection2, U16, 444, "", "0.0001", 4)

#define CE_F_ltft_deadband(c) ((float)(c)->ltft_deadband * (1.0f / 10.0f))
#define CE_F_ltft_maxAdd(c) ((float)(c)->ltft_maxAdd * (1.0f / 10.0f))
#define CE_F_ltft_maxRemove(c) ((float)(c)->ltft_maxRemove * (1.0f / 10.0f))
#define CE_F_ltft_timeConstant1(c) ((float)(c)->ltft_timeConstant1 * (1.0f / 10.0f))
#define CE_F_ltft_timeConstant2(c) ((float)(c)->ltft_timeConstant2 * (1.0f / 10.0f))
#define CE_F_ltft_timeConstant3(c) ((float)(c)->ltft_timeConstant3 * (1.0f / 10.0f))
#define CE_F_ltft_timeConstant4(c) ((float)(c)->ltft_timeConstant4 * (1.0f / 10.0f))

#define CE_P2_FUEL2_INJECTIONTIMINGMODE_OPTS "\"End of injection\", \"Start of injection\", \"Center of injection\", \"INVALID\""
#define CE_S_injector_battLagCorrBattBins (1.0f / 100.0f)
#define CE_BM_injector_battLagCorrBattBins 100.0f
#define CE_S_injector_battLagCorrPressBins (1.0f / 10.0f)
#define CE_BM_injector_battLagCorrPressBins 10.0f
#define CE_S_injector_battLagCorrTable (1.0f / 100.0f)
#define CE_S_injectorFlowLinearization (1.0f / 100.0f)
#define CE_S_injectorFlowLinearizationFuelMassBins (1.0f / 100.0f)
#define CE_BM_injectorFlowLinearizationFuelMassBins 100.0f
#define CE_S_injectorFlowLinearizationPressureBins (1.0f / 10.0f)
#define CE_BM_injectorFlowLinearizationPressureBins 10.0f
#define CE_S_injectorSecondary_battLagCorrBattBins (1.0f / 100.0f)
#define CE_BM_injectorSecondary_battLagCorrBattBins 100.0f
#define CE_S_injectorSecondary_battLagCorrPressBins (1.0f / 10.0f)
#define CE_BM_injectorSecondary_battLagCorrPressBins 10.0f
#define CE_S_injectorSecondary_battLagCorrTable (1.0f / 100.0f)
#define CE_BM_injectorSecondary_battLagCorrTable 100.0f
#define CE_P2_FUEL2_SECONDARYINJECTORCOMPENSATIONMODE_OPTS "\"None\", \"Fixed rail pressure\", \"Sensed Rail Pressure\", \"HPFP fuel mass compensation\""
#define CE_F_noFuelTrimAfterDfcoTime(c) ((float)(c)->noFuelTrimAfterDfcoTime * (1.0f / 10.0f))
#define CE_F_noFuelTrimAfterAccelTime(c) ((float)(c)->noFuelTrimAfterAccelTime * (1.0f / 10.0f))
#define CE_F_stft_maxIdleRegionRpm(c) ((float)(c)->stft_maxIdleRegionRpm * 50.0f)
#define CE_F_stft_deadband(c) ((float)(c)->stft_deadband * (1.0f / 10.0f))
#define CE_F_stft_minAfr(c) ((float)(c)->stft_minAfr * (1.0f / 10.0f))
#define CE_F_stft_maxAfr(c) ((float)(c)->stft_maxAfr * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs1_maxAdd(c) ((float)(c)->stft_cellCfgs1_maxAdd * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs1_maxRemove(c) ((float)(c)->stft_cellCfgs1_maxRemove * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs1_timeConstant(c) ((float)(c)->stft_cellCfgs1_timeConstant * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs2_maxAdd(c) ((float)(c)->stft_cellCfgs2_maxAdd * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs2_maxRemove(c) ((float)(c)->stft_cellCfgs2_maxRemove * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs2_timeConstant(c) ((float)(c)->stft_cellCfgs2_timeConstant * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs3_maxAdd(c) ((float)(c)->stft_cellCfgs3_maxAdd * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs3_maxRemove(c) ((float)(c)->stft_cellCfgs3_maxRemove * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs3_timeConstant(c) ((float)(c)->stft_cellCfgs3_timeConstant * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs4_maxAdd(c) ((float)(c)->stft_cellCfgs4_maxAdd * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs4_maxRemove(c) ((float)(c)->stft_cellCfgs4_maxRemove * (1.0f / 10.0f))
#define CE_F_stft_cellCfgs4_timeConstant(c) ((float)(c)->stft_cellCfgs4_timeConstant * (1.0f / 10.0f))

#define CE_S_fuelTrims1_table (1.0f / 5.0f)
#define CE_BM_fuelTrims1_table 5.0f
#define CE_S_fuelTrims2_table (1.0f / 5.0f)
#define CE_BM_fuelTrims2_table 5.0f
#define CE_S_fuelTrims3_table (1.0f / 5.0f)
#define CE_BM_fuelTrims3_table 5.0f
#define CE_S_fuelTrims4_table (1.0f / 5.0f)
#define CE_BM_fuelTrims4_table 5.0f
#define CE_S_fuelTrims5_table (1.0f / 5.0f)
#define CE_BM_fuelTrims5_table 5.0f
#define CE_S_fuelTrims6_table (1.0f / 5.0f)
#define CE_BM_fuelTrims6_table 5.0f
#define CE_S_fuelTrims7_table (1.0f / 5.0f)
#define CE_BM_fuelTrims7_table 5.0f
#define CE_S_fuelTrims8_table (1.0f / 5.0f)
#define CE_BM_fuelTrims8_table 5.0f
#define CE_S_fuelTrims9_table (1.0f / 5.0f)
#define CE_BM_fuelTrims9_table 5.0f
#define CE_S_fuelTrims10_table (1.0f / 5.0f)
#define CE_BM_fuelTrims10_table 5.0f
#define CE_S_fuelTrims11_table (1.0f / 5.0f)
#define CE_BM_fuelTrims11_table 5.0f
#define CE_S_fuelTrims12_table (1.0f / 5.0f)
#define CE_BM_fuelTrims12_table 5.0f

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_fuel2_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_fuel2_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_fuel2_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_FUEL2_H */
