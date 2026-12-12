/* ce_p2_prot.h - tune page 2, area "protections: limp, oil pressure, launch, DFCO, shift": declarations.
 *
 * Page-2 bytes [3328, 3328 + 1024) and output-channel bytes [272, 272 + 64) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_prot.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_PROT_H
#define CE_P2_PROT_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_PROT_OFF      3328
#define CE_P2_PROT_SIZE     1024
#define CE_P2_PROT_BUDGET   640   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_PROT_OCH_OFF  272
#define CE_P2_PROT_OCH_SIZE 64
#define CE_P2_PROT_OCH2_OFF  1104   /* the channel block's extension (CE_OCH_SIZE 1536, docs/TUNE_LAYOUT.md) */
#define CE_P2_PROT_OCH2_SIZE 32

/* Misfire detection (diag, tune revision 7): rusEFI's names, types and limits (engine_configuration), read in
   place by ce_misfire. rusEFI's defaults are all zero (off); a zero filter constant means "the built-in value", so
   the factory tune holds that value, inside the limits (the limits begin above 0). */
#define CE_P2_PROT_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(misfireDetectionEnabled, 3328, 0, "disabled", "enabled", 7) \
 X(isInjectionEnabled, 3364, 0, "disabled", "enabled", 10) \
 X(isIgnitionEnabled, 3364, 1, "disabled", "enabled", 10) \
 X(useCltBasedRpmLimit, 3364, 2, "no", "yes", 10) \
 X(cutFuelOnHardLimit, 3364, 3, "no", "yes", 10) \
 X(cutSparkOnHardLimit, 3364, 4, "no", "yes", 10) \
 X(enableOilPressureProtect, 3364, 5, "no", "yes", 10) \
 X(isCylinderCleanupEnabled, 3364, 6, "disabled", "enabled", 10) \
 X(launchSparkCutEnable, 3364, 7, "no", "yes", 10) \
 X(launchFuelCutEnable, 3440, 0, "no", "yes", 10) \
 X(limitTorqueReductionTime, 3440, 1, "no", "yes", 10) \
 X(nitrousControlArmingMethod, 3440, 2, "Digital Switch Input", "Lua Gauge", 10) \
 X(nitrousLuaGaugeMeaning, 3440, 3, "greater than", "less than", 10) \
 X(antiLagEnabled, 3440, 4, "disabled", "enabled", 10) \
 X(coastingFuelCutEnabled, 3440, 5, "disabled", "enabled", 10) \
 X(coastingFuelCutRequiresGear, 3440, 6, "disabled", "enabled", 10) \
 X(useHardSkipInTraction, 3440, 7, "no", "yes", 10) \
 X(lambdaProtectionEnable, 3748, 0, "disabled", "enabled", 11) \
 X(rollingLaunchEnabled, 3748, 1, "disabled", "enabled", 11)
#define CE_P2_PROT_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_PROT_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(misfireConsecutiveCount, 7) X(misfireWindowFirings, 7) X(misfireCountThreshold, 7) X(misfireSettleCycles, 7) \
 X(misfireK, 7) X(misfireWindowStart, 7) X(misfireWindowEnd, 7) X(misfireEmaAlphaDecel, 7) \
 X(misfireEmaAlphaAccel, 7) X(misfireWobbleAlphaRise, 7) X(misfireWobbleAlphaFall, 7) \
 X(rpmHardLimit, 10) \
 X(rpmHardLimitHyst, 10) \
 X(rpmSoftLimitTimingRetard, 10) \
 X(rpmSoftLimitFuelAdded, 10) \
 X(cltRevLimitRpmBins, 10) \
 X(cltRevLimitRpm, 10) \
 X(boostCutPressure, 10) \
 X(boostCutPressureHyst, 10) \
 X(minOilPressureAfterStart, 10) \
 X(minimumOilPressureTimeout, 10) \
 X(maxOilPressureTimeout, 10) \
 X(minimumOilPressureBins, 10) \
 X(minimumOilPressureValues, 10) \
 X(maximumOilPressureBins, 10) \
 X(maximumOilPressureValues, 10) \
 X(maxInjectorDutyInstant, 10) \
 X(maxInjectorDutySustained, 10) \
 X(maxInjectorDutySustainedTimeout, 10) \
 X(launchActivationMode, 10) \
 X(launchSpeedThreshold, 10) \
 X(launchTpsThreshold, 10) \
 X(launchRpmThreshold, 10) \
 X(initialIgnitionCutPercent, 10) \
 X(finalIgnitionCutPercentBeforeLaunch, 10) \
 X(launchFuelAdderPercent, 10) \
 X(torqueReductionActivationMode, 10) \
 X(torqueReductionActivationTemperature, 10) \
 X(torqueReductionArmingRpm, 10) \
 X(torqueReductionArmingApp, 10) \
 X(torqueReductionCutGearBins, 10) \
 X(torqueReductionCutXBins, 10) \
 X(torqueReductionIgnitionCutTable, 10) \
 X(torqueReductionTimeGearBins, 10) \
 X(torqueReductionTimeXBins, 10) \
 X(torqueReductionTimeTable, 10) \
 X(torqueReductionIgnitionRetardGearBins, 10) \
 X(torqueReductionIgnitionRetardXBins, 10) \
 X(torqueReductionIgnitionRetardTable, 10) \
 X(nitrousLuaGaugeArmingValue, 10) \
 X(nitrousMinimumVehicleSpeed, 10) \
 X(nitrousMinimumTps, 10) \
 X(nitrousMinimumClt, 10) \
 X(nitrousMaximumMap, 10) \
 X(nitrousMaximumAfr, 10) \
 X(nitrousActivationRpm, 10) \
 X(nitrousDeactivationRpm, 10) \
 X(nitrousDeactivationRpmWindow, 10) \
 X(nitrousFuelAdderPercent, 10) \
 X(antiLagActivationMode, 10) \
 X(ALSMinRPM, 10) \
 X(ALSMaxRPM, 10) \
 X(ALSMinCLT, 10) \
 X(ALSMaxCLT, 10) \
 X(ALSMaxTPS, 10) \
 X(ALSMaxDuration, 10) \
 X(alsFuelAdjustmentLoadBins, 10) \
 X(alsFuelAdjustmentrpmBins, 10) \
 X(ALSFuelAdjustment, 10) \
 X(tractionControlEtbDrop, 10) \
 X(dfcoFuelCutMode, 10) \
 X(coastingFuelCutClt, 10) \
 X(coastingFuelCutMap, 10) \
 X(coastingFuelCutTps, 10) \
 X(coastingFuelCutRpmHigh, 10) \
 X(coastingFuelCutRpmLow, 10) \
 X(coastingFuelCutVssHigh, 10) \
 X(coastingFuelCutVssLow, 10) \
 X(dfcoDelay, 10) \
 X(dfcoRetardDeg, 10) \
 X(dfcoRetardRampInTime, 10) \
 X(smDecelRateThreshold, 10) \
 X(torqueReductionCutXaxis, 10) \
 X(torqueReductionTimeXaxis, 10) \
 X(torqueReductionIgnitionRetardXaxis, 10) \
 X(nitrousLuaGauge, 10) \
 X(lambdaProtectionMinRpm, 11) \
 X(lambdaProtectionMinLoad, 11) \
 X(lambdaProtectionMinTps, 11) \
 X(lambdaProtectionTimeout, 11) \
 X(lambdaProtectionRestoreRpm, 11) \
 X(lambdaProtectionRestoreLoad, 11) \
 X(lambdaProtectionRestoreTps, 11) \
 X(lambdaMaxDeviationTable, 11) \
 X(lambdaMaxDeviationLoadBins, 11) \
 X(lambdaMaxDeviationRpmBins, 11) \
 X(rollingLaunchRpmWindow, 11) \
 X(rollingLaunchMinArmRpm, 11) \
 X(rollingLaunchMaxRpm, 11) \
 X(rollingLaunchMinVss, 11) \
 X(rollingLaunchTimingRetard, 11) \
 X(rollingLaunchFuelAdderPercent, 11) \
 X(rollingLaunchRampOutTime, 11)
#define CE_P2_PROT_SCALARS(X) \
 X(misfireConsecutiveCount, U08, 3329, "events", "1", "1", "20", 0, "") \
 X(misfireWindowFirings, U08, 3330, "firings", "1", "1", "32", 0, "") \
 X(misfireCountThreshold, U16, 3332, "events", "1", "0", "10000", 0, "") \
 X(misfireSettleCycles, U16, 3334, "cycles", "1", "0", "5000", 0, "") \
 X(misfireK, F32, 3336, "", "1", "0.5", "20", 1, "") \
 X(misfireWindowStart, F32, 3340, "deg", "1", "0", "360", 0, "") \
 X(misfireWindowEnd, F32, 3344, "deg", "1", "0", "360", 0, "") \
 X(misfireEmaAlphaDecel, F32, 3348, "", "1", "0.001", "1", 3, "") \
 X(misfireEmaAlphaAccel, F32, 3352, "", "1", "0.001", "1", 3, "") \
 X(misfireWobbleAlphaRise, F32, 3356, "", "1", "0.001", "1", 3, "") \
 X(misfireWobbleAlphaFall, F32, 3360, "", "1", "0.001", "1", 3, "") \
 X(rpmHardLimit, U16, 3366, "rpm", "1", "0", "20000", 0, "") \
 X(rpmHardLimitHyst, U08, 3368, "RPM", "10.0", "0", "2500", 0, "") \
 X(rpmSoftLimitTimingRetard, U08, 3369, "deg", "0.2", "0", "50", 1, "") \
 X(rpmSoftLimitFuelAdded, U08, 3370, "%", "0.2", "0", "50", 1, "") \
 X(boostCutPressure, F32, 3388, "kPa", "1", "0", "650", 0, "") \
 X(boostCutPressureHyst, U08, 3392, "kPa", "0.5", "0", "125", 1, "") \
 X(minOilPressureAfterStart, U16, 3394, "kPa", "1", "0", "1000", 0, "") \
 X(minimumOilPressureTimeout, U08, 3396, "sec", "0.1", "0", "5", 1, "") \
 X(maxOilPressureTimeout, U08, 3397, "sec", "0.1", "0", "5", 1, "") \
 X(maxInjectorDutyInstant, U08, 3422, "%", "1", "50", "200", 0, "") \
 X(maxInjectorDutySustained, U08, 3423, "%", "1", "50", "120", 0, "") \
 X(maxInjectorDutySustainedTimeout, U08, 3424, "sec", "0.1", "0", "5", 1, "") \
 X(launchActivationMode, U08, 3425, "", "1", "", "", 0, CE_P2_PROT_LAUNCHACTIVATIONMODE_OPTS) \
 X(launchSpeedThreshold, U32, 3428, "km/h", "1", "0", "300", 0, "") \
 X(launchTpsThreshold, U32, 3432, "", "1", "0", "20000", 0, "") \
 X(launchRpmThreshold, U16, 3436, "rpm", "1", "0", "20000", 0, "") \
 X(initialIgnitionCutPercent, S08, 3438, "%", "1", "0", "100", 0, "") \
 X(finalIgnitionCutPercentBeforeLaunch, S08, 3439, "%", "1", "0", "100", 0, "") \
 X(launchFuelAdderPercent, S08, 3441, "%", "1", "-100", "100", 0, "") \
 X(torqueReductionActivationMode, U08, 3442, "", "1", "", "", 0, CE_P2_PROT_TORQUEREDUCTIONACTIVATIONMODE_OPTS) \
 X(torqueReductionActivationTemperature, S08, 3443, "C", "1", "0", "90", 0, "") \
 X(torqueReductionArmingRpm, U16, 3444, "rpm", "1", "0", "20000", 0, "") \
 X(torqueReductionArmingApp, U32, 3448, "", "1", "0", "20000", 0, "") \
 X(nitrousLuaGaugeArmingValue, F32, 3604, "", "1", "-30000", "30000", 3, "") \
 X(nitrousMinimumVehicleSpeed, U16, 3608, "km/h", "1", "0", "300", 0, "") \
 X(nitrousMinimumTps, U32, 3612, "", "1", "0", "20000", 0, "") \
 X(nitrousMinimumClt, S16, 3616, "C", "1", "0", "250", 0, "") \
 X(nitrousMaximumMap, S16, 3618, "kPa", "1", "0", "650", 0, "") \
 X(nitrousMaximumAfr, U08, 3620, "afr", "0.1", "0", "20", 1, "") \
 X(nitrousActivationRpm, U16, 3622, "rpm", "1", "0", "20000", 0, "") \
 X(nitrousDeactivationRpm, U16, 3624, "rpm", "1", "0", "20000", 0, "") \
 X(nitrousDeactivationRpmWindow, U16, 3626, "rpm", "1", "0", "20000", 0, "") \
 X(nitrousFuelAdderPercent, S08, 3628, "%", "1", "0", "100", 0, "") \
 X(antiLagActivationMode, U08, 3629, "", "1", "", "", 0, CE_P2_PROT_ANTILAGACTIVATIONMODE_OPTS) \
 X(ALSMinRPM, S16, 3630, "rpm", "1", "0", "20000", 0, "") \
 X(ALSMaxRPM, S16, 3632, "rpm", "1", "0", "20000", 0, "") \
 X(ALSMinCLT, S08, 3634, "C", "1", "0", "90", 0, "") \
 X(ALSMaxCLT, S08, 3635, "C", "1", "0", "105", 0, "") \
 X(ALSMaxTPS, U08, 3636, "%", "1", "0", "10", 0, "") \
 X(ALSMaxDuration, S16, 3638, "sec", "1", "0", "10", 0, "") \
 X(dfcoFuelCutMode, U08, 3724, "", "1", "", "", 0, CE_P2_PROT_DFCOFUELCUTMODE_OPTS) \
 X(coastingFuelCutClt, S16, 3726, "C", "1", "-100", "250", 0, "") \
 X(coastingFuelCutMap, S16, 3728, "kPa", "1", "0", "650", 0, "") \
 X(coastingFuelCutTps, S16, 3730, "%", "1", "0", "20", 0, "") \
 X(coastingFuelCutRpmHigh, S16, 3732, "rpm", "1", "0", "5000", 0, "") \
 X(coastingFuelCutRpmLow, S16, 3734, "rpm", "1", "0", "5000", 0, "") \
 X(coastingFuelCutVssHigh, U08, 3736, "km/h", "1", "0", "255", 0, "") \
 X(coastingFuelCutVssLow, U08, 3737, "km/h", "1", "0", "255", 0, "") \
 X(dfcoDelay, U08, 3738, "sec", "0.1", "0", "10", 1, "") \
 X(dfcoRetardDeg, U08, 3739, "deg", "1", "0", "30", 0, "") \
 X(dfcoRetardRampInTime, U08, 3740, "s", "0.1", "0", "25.5", 1, "") \
 X(smDecelRateThreshold, S16, 3742, "RPM/s", "1", "0", "10000", 0, "") \
 X(torqueReductionCutXaxis, U08, 3744, "", "1", "", "", 0, CE_GPPWM_OPTS) \
 X(torqueReductionTimeXaxis, U08, 3745, "", "1", "", "", 0, CE_GPPWM_OPTS) \
 X(torqueReductionIgnitionRetardXaxis, U08, 3746, "", "1", "", "", 0, CE_GPPWM_OPTS) \
 X(nitrousLuaGauge, U08, 3747, "", "1", "", "", 0, CE_P2_PROT_NITROUSLUAGAUGE_OPTS) \
 X(lambdaProtectionMinRpm, U08, 3749, "RPM", "100.0", "0", "25000", 0, "") \
 X(lambdaProtectionMinLoad, U08, 3750, "%", "10.0", "0", "650", 0, "") \
 X(lambdaProtectionMinTps, U08, 3751, "%", "1", "0", "100", 0, "") \
 X(lambdaProtectionTimeout, U08, 3752, "s", "0.1", "0", "10", 1, "") \
 X(lambdaProtectionRestoreRpm, U08, 3753, "RPM", "100.0", "0", "25000", 0, "") \
 X(lambdaProtectionRestoreLoad, U08, 3754, "%", "10.0", "0", "650", 0, "") \
 X(lambdaProtectionRestoreTps, U08, 3755, "%", "1", "0", "100", 0, "") \
 X(rollingLaunchRpmWindow, U16, 3788, "rpm", "1", "0", "4000", 0, "") \
 X(rollingLaunchMinArmRpm, U16, 3790, "rpm", "1", "0", "15000", 0, "") \
 X(rollingLaunchMaxRpm, U16, 3792, "rpm", "1", "0", "15000", 0, "") \
 X(rollingLaunchMinVss, U16, 3794, "km/h", "1", "0", "300", 0, "") \
 X(rollingLaunchTimingRetard, U08, 3796, "deg", "1", "0", "30", 0, "") \
 X(rollingLaunchFuelAdderPercent, U08, 3797, "%", "1", "0", "50", 0, "") \
 X(rollingLaunchRampOutTime, U08, 3798, "s", "0.1", "0", "10", 1, "")
#define CE_P2_PROT_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_PROT_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(rpmHardLimitHyst, 10.0f) \
 X(rpmSoftLimitTimingRetard, (1.0f / 5.0f)) \
 X(rpmSoftLimitFuelAdded, (1.0f / 5.0f)) \
 X(boostCutPressureHyst, (1.0f / 2.0f)) \
 X(minimumOilPressureTimeout, (1.0f / 10.0f)) \
 X(maxOilPressureTimeout, (1.0f / 10.0f)) \
 X(maxInjectorDutySustainedTimeout, (1.0f / 10.0f)) \
 X(nitrousMaximumAfr, (1.0f / 10.0f)) \
 X(dfcoDelay, (1.0f / 10.0f)) \
 X(dfcoRetardRampInTime, (1.0f / 10.0f)) \
 X(lambdaProtectionMinRpm, 100.0f) \
 X(lambdaProtectionMinLoad, 10.0f) \
 X(lambdaProtectionTimeout, (1.0f / 10.0f)) \
 X(lambdaProtectionRestoreRpm, 100.0f) \
 X(lambdaProtectionRestoreLoad, 10.0f) \
 X(rollingLaunchRampOutTime, (1.0f / 10.0f))
#define CE_P2_PROT_ARRAYS(X) \
 X(cltRevLimitRpmBins, S16, 3372, 4, 1, "C", "1", "-40", "200", 0) \
 X(cltRevLimitRpm, U16, 3380, 4, 1, "RPM", "1", "0", "20000", 0) \
 X(minimumOilPressureBins, U08, 3398, 8, 1, "RPM", "100.0", "0", "25000", 0) \
 X(minimumOilPressureValues, U08, 3406, 8, 1, "kPa", "10", "0", "1000", 0) \
 X(maximumOilPressureBins, U08, 3414, 4, 1, "RPM", "100.0", "0", "25000", 0) \
 X(maximumOilPressureValues, U08, 3418, 4, 1, "kPa", "10", "0", "2000", 0) \
 X(torqueReductionCutGearBins, S08, 3452, 2, 1, "gear N", "1", "0", "20", 0) \
 X(torqueReductionCutXBins, S16, 3454, 6, 1, "", "1", "-30000", "30000", 0) \
 X(torqueReductionIgnitionCutTable, S08, 3466, 2, 6, "%", "1", "0", "100", 0) \
 X(torqueReductionTimeGearBins, S08, 3478, 2, 1, "gear N", "1", "0", "20", 0) \
 X(torqueReductionTimeXBins, S16, 3480, 6, 1, "", "1", "-30000", "30000", 0) \
 X(torqueReductionTimeTable, F32, 3492, 2, 6, "ms", "1", "0", "2000", 0) \
 X(torqueReductionIgnitionRetardGearBins, S08, 3540, 2, 1, "gear N", "1", "0", "20", 0) \
 X(torqueReductionIgnitionRetardXBins, S16, 3542, 6, 1, "", "1", "-30000", "30000", 0) \
 X(torqueReductionIgnitionRetardTable, F32, 3556, 2, 6, "deg", "1", "-180", "180", 2) \
 X(alsFuelAdjustmentLoadBins, U16, 3640, 4, 1, "TPS", "1", "0", "100", 0) \
 X(alsFuelAdjustmentrpmBins, U16, 3648, 4, 1, "RPM", "1", "0", "25000", 0) \
 X(ALSFuelAdjustment, S16, 3656, 4, 4, "percent", "0.1", "0", "50", 1) \
 X(tractionControlEtbDrop, S08, 3688, 6, 6, "%", "1", "-100", "0", 0) \
 X(lambdaMaxDeviationTable, U08, 3756, 4, 4, "lambda", "0.01", "0", "1", 2) \
 X(lambdaMaxDeviationLoadBins, U16, 3772, 4, 1, "load", "1", "0", "650", 0) \
 X(lambdaMaxDeviationRpmBins, U16, 3780, 4, 1, "RPM", "1", "0", "18000", 0)
/* misfire_detection_state_s (rusEFI output_channels): the two bits and the count, five times in microseconds
   as floats; the channel block's extension */
#define CE_P2_PROT_OCH(X) \
 X(limpFuelCutReason, U08, 272, "", "1", 0) \
 X(limpIgnCutReason, U08, 273, "", "1", 0) \
 X(limpWarnings, U08, 274, "", "1", 0) \
 X(launchFlags, U16, 276, "", "1", 0) \
 X(trqFlags, U08, 278, "", "1", 0) \
 X(nosFlags, U08, 279, "", "1", 0) \
 X(alsFlags, U08, 280, "", "1", 0) \
 X(dfcoActive, U08, 281, "", "1", 0) \
 X(revLimitRpm, S16, 282, "rpm", "1", 0) \
 X(limpTimingRetard, S16, 284, "deg", "0.01", 2) \
 X(limpFuelCorrection, S16, 286, "%", "0.01", 2) \
 X(timeSinceAnyCut, U16, 288, "s", "0.1", 1) \
 X(launchSparkSkipRatio, U16, 290, "", "0.0001", 4) \
 X(alsFuelCorrection, S16, 292, "%", "0.1", 1) \
 X(alsTimingCorrection, S16, 294, "deg", "0.1", 1) \
 X(dfcoRetardNow, S16, 296, "deg", "0.1", 1) \
 X(retardThresholdRpm, S16, 298, "rpm", "1", 0) \
 X(misfireFlags, U08, 1104, "", "1", 0) \
 X(misfireTotalCount, U32, 1108, "events", "1", 0) \
 X(misfireEmaUs, F32, 1112, "ms", "0.001", 3) \
 X(misfireLastSegUs, F32, 1116, "ms", "0.001", 3) \
 X(misfireThreshUs, F32, 1120, "ms", "0.001", 3) \
 X(misfireWobbleUs, F32, 1124, "ms", "0.001", 3) \
 X(misfireWobbleThreshUs, F32, 1128, "ms", "0.001", 3)
#define CE_MISFIRE_FL_ACTIVE  0x01u
#define CE_MISFIRE_FL_LATCHED 0x02u

#define CE_S_minimumOilPressureBins 100.0f
#define CE_BM_minimumOilPressureBins (1.0f / 100.0f)
#define CE_S_minimumOilPressureValues 10.0f
#define CE_BM_minimumOilPressureValues (1.0f / 10.0f)
#define CE_S_maximumOilPressureBins 100.0f
#define CE_BM_maximumOilPressureBins (1.0f / 100.0f)
#define CE_S_maximumOilPressureValues 10.0f
#define CE_BM_maximumOilPressureValues (1.0f / 10.0f)
#define CE_P2_PROT_LAUNCHACTIVATIONMODE_OPTS "\"Launch Button\", \"Clutch Down Switch\", \"Speed Based\", \"Brake Pedal\", \"Lua\", \"INVALID\", \"INVALID\", \"INVALID\""
#define CE_P2_PROT_TORQUEREDUCTIONACTIVATIONMODE_OPTS "\"Torque Reduction Button\", \"Launch Button\", \"Clutch Down Switch\", \"Clutch Up Switch\""
#define CE_P2_PROT_ANTILAGACTIVATIONMODE_OPTS "\"Switch Input\", \"Always Active\", \"Lua\", \"INVALID\""
#define CE_S_ALSFuelAdjustment (1.0f / 10.0f)
#define CE_BM_ALSFuelAdjustment 10.0f
#define CE_P2_PROT_DFCOFUELCUTMODE_OPTS "\"Overrun\", \"Decel\", \"Both\", \"INVALID\""
#define CE_P2_PROT_NITROUSLUAGAUGE_OPTS "\"Lua Gauge 1\", \"Lua Gauge 2\", \"Lua Gauge 3\", \"Lua Gauge 4\", \"Lua Gauge 5\", \"Lua Gauge 6\", \"Lua Gauge 7\", \"Lua Gauge 8\""
#define CE_F_rpmHardLimitHyst(c) ((float)(c)->rpmHardLimitHyst * 10.0f)
#define CE_F_rpmSoftLimitTimingRetard(c) ((float)(c)->rpmSoftLimitTimingRetard * (1.0f / 5.0f))
#define CE_F_rpmSoftLimitFuelAdded(c) ((float)(c)->rpmSoftLimitFuelAdded * (1.0f / 5.0f))
#define CE_F_boostCutPressureHyst(c) ((float)(c)->boostCutPressureHyst * (1.0f / 2.0f))
#define CE_F_minimumOilPressureTimeout(c) ((float)(c)->minimumOilPressureTimeout * (1.0f / 10.0f))
#define CE_F_maxOilPressureTimeout(c) ((float)(c)->maxOilPressureTimeout * (1.0f / 10.0f))
#define CE_F_maxInjectorDutySustainedTimeout(c) ((float)(c)->maxInjectorDutySustainedTimeout * (1.0f / 10.0f))
#define CE_F_nitrousMaximumAfr(c) ((float)(c)->nitrousMaximumAfr * (1.0f / 10.0f))
#define CE_F_dfcoDelay(c) ((float)(c)->dfcoDelay * (1.0f / 10.0f))
#define CE_F_dfcoRetardRampInTime(c) ((float)(c)->dfcoRetardRampInTime * (1.0f / 10.0f))

#define CE_S_lambdaMaxDeviationTable (1.0f / 100.0f)
#define CE_BM_lambdaMaxDeviationTable 100.0f
#define CE_F_lambdaProtectionMinRpm(c) ((float)(c)->lambdaProtectionMinRpm * 100.0f)
#define CE_F_lambdaProtectionMinLoad(c) ((float)(c)->lambdaProtectionMinLoad * 10.0f)
#define CE_F_lambdaProtectionTimeout(c) ((float)(c)->lambdaProtectionTimeout * (1.0f / 10.0f))
#define CE_F_lambdaProtectionRestoreRpm(c) ((float)(c)->lambdaProtectionRestoreRpm * 100.0f)
#define CE_F_lambdaProtectionRestoreLoad(c) ((float)(c)->lambdaProtectionRestoreLoad * 10.0f)
#define CE_F_rollingLaunchRampOutTime(c) ((float)(c)->rollingLaunchRampOutTime * (1.0f / 10.0f))

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_prot_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_prot_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_prot_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_PROT_H */
