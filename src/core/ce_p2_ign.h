/* ce_p2_ign.h - tune page 2, area "ignition": declarations.
 *
 * Page-2 bytes [1024, 1024 + 1280) and output-channel bytes [176, 176 + 48) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_ign.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_IGN_H
#define CE_P2_IGN_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_IGN_OFF      1024
#define CE_P2_IGN_SIZE     1280
#define CE_P2_IGN_BUDGET   792   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_IGN_OCH_OFF  176
#define CE_P2_IGN_OCH_SIZE 48
#define CE_P2_IGN_OCH2_OFF  1160   /* the channel block's extension (CE_OCH_SIZE 1536, docs/TUNE_LAYOUT.md) */
#define CE_P2_IGN_OCH2_SIZE 80

#define CE_P2_IGN_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(useSeparateAdvanceForCranking, 1024, 0, "Fixed (auto taper)", "Table", 9) \
 X(useAdvanceCorrectionsForCranking, 1024, 1, "no", "yes", 9) \
 X(useSeparateAdvanceForIdle, 1024, 2, "disabled", "enabled", 9) \
 X(launchControlEnabled, 1024, 3, "disabled", "enabled", 9) \
 X(enableLaunchRetard, 1024, 4, "no", "yes", 9) \
 X(launchSmoothRetard, 1024, 5, "disabled", "enabled", 9) \
 X(torqueReductionEnabled, 1024, 6, "disabled", "enabled", 9) \
 X(nitrousControlEnabled, 1024, 7, "disabled", "enabled", 9) \
 X(dwellDutyModeEnabled, 1025, 0, "disabled", "enabled", 9) \
 X(multisparkEnable, 1025, 1, "no", "yes", 9) \
 X(rotationalIdleController_enabled, 1025, 2, "disabled", "enabled", 9) \
 X(rotationalIdleController_auto_engage, 1025, 3, "disabled", "enabled", 9) \
 X(rotationalIdleController_auto_engage_clt_enable, 1025, 4, "disabled", "enabled", 9)
#define CE_P2_IGN_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_IGN_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(launchTimingRetard, 9) \
 X(nitrousIgnitionRetard, 9) \
 X(launchRpmWindow, 9) \
 X(idleAdvance, 9) \
 X(launchRpm, 9) \
 X(launchCorrectionsEndRpm, 9) \
 X(crankingAdvanceBins, 9) \
 X(crankingAdvance, 9) \
 X(ignitionIatCorrTable, 9) \
 X(ignitionCltCorrTable, 9) \
 X(ignitionCltCorrTempBins, 9) \
 X(ignTrimLoadBins, 9) \
 X(ignTrimRpmBins, 9) \
 X(tractionControlSlipBins, 9) \
 X(ALSTimingRetardTable, 9) \
 X(alsIgnRetardLoadBins, 9) \
 X(alsIgnRetardrpmBins, 9) \
 X(sparkDwellRpmBins, 9) \
 X(sparkDwellValues, 9) \
 X(multisparkSparkDuration, 9) \
 X(multisparkDwell, 9) \
 X(idleAdvanceBins, 9) \
 X(ignitionIatCorrLoadBins, 9) \
 X(ignitionIatCorrTempBins, 9) \
 X(ignitionCltCorrLoadBins, 9) \
 X(ignTrims1_table, 9) \
 X(ignTrims2_table, 9) \
 X(ignTrims3_table, 9) \
 X(ignTrims4_table, 9) \
 X(ignTrims5_table, 9) \
 X(ignTrims6_table, 9) \
 X(ignTrims7_table, 9) \
 X(ignTrims8_table, 9) \
 X(ignTrims9_table, 9) \
 X(ignTrims10_table, 9) \
 X(ignTrims11_table, 9) \
 X(ignTrims12_table, 9) \
 X(trailingSparkTable, 9) \
 X(trailingSparkLoadBins, 9) \
 X(trailingSparkRpmBins, 9) \
 X(sparkHardwareLatencyCorrection, 9) \
 X(tractionControlTimingDrop, 9) \
 X(tractionControlIgnitionSkip, 9) \
 X(tractionControlSpeedBins, 9) \
 X(dwellVoltageCorrVoltBins, 9) \
 X(dwellVoltageCorrValues, 9) \
 X(dwellDutyPercent, 9) \
 X(multisparkMaxRpm, 9) \
 X(multisparkMaxSparkingAngle, 9) \
 X(multisparkMaxExtraSparkCount, 9) \
 X(rotationalIdleController_cut_mode, 9) \
 X(rotationalIdleController_max_tps, 9) \
 X(rotationalIdleController_auto_engage_clt, 9) \
 X(rotationalIdleController_accumulators1_acc_adder, 9) \
 X(rotationalIdleController_accumulators1_acc_max, 9) \
 X(rotationalIdleController_accumulators1_acc_offset, 9) \
 X(rotationalIdleController_accumulators2_acc_adder, 9) \
 X(rotationalIdleController_accumulators2_acc_max, 9) \
 X(rotationalIdleController_accumulators2_acc_offset, 9) \
 X(rotationalIdleController_accumulators3_acc_adder, 9) \
 X(rotationalIdleController_accumulators3_acc_max, 9) \
 X(rotationalIdleController_accumulators3_acc_offset, 9) \
 X(timing_offset_cylinder1, 13) \
 X(timing_offset_cylinder2, 13) \
 X(timing_offset_cylinder3, 13) \
 X(timing_offset_cylinder4, 13) \
 X(timing_offset_cylinder5, 13) \
 X(timing_offset_cylinder6, 13) \
 X(timing_offset_cylinder7, 13) \
 X(timing_offset_cylinder8, 13) \
 X(timing_offset_cylinder9, 13) \
 X(timing_offset_cylinder10, 13) \
 X(timing_offset_cylinder11, 13) \
 X(timing_offset_cylinder12, 13)
#define CE_P2_IGN_SCALARS(X) \
 X(launchTimingRetard, F32, 1028, "deg", "1", "-180", "180", 2, "") \
 X(nitrousIgnitionRetard, F32, 1032, "deg", "1", "-180", "180", 2, "") \
 X(launchRpmWindow, U32, 1036, "RPM", "1", "0", "8000", 0, "") \
 X(launchRpm, U16, 1072, "rpm", "1", "0", "20000", 0, "") \
 X(launchCorrectionsEndRpm, U16, 1074, "RPM", "1", "0", "1000", 0, "") \
 X(multisparkSparkDuration, U16, 1388, "ms", "0.001", "0", "3", 2, "") \
 X(multisparkDwell, U16, 1390, "ms", "0.001", "0", "3", 2, "") \
 X(sparkHardwareLatencyCorrection, U08, 1637, "uS", "1", "0", "250", 0, "") \
 X(dwellDutyPercent, U08, 1732, "%", "1", "1", "90", 0, "") \
 X(multisparkMaxRpm, U08, 1733, "rpm", "50", "0", "3000", 0, "") \
 X(multisparkMaxSparkingAngle, U08, 1734, "deg", "1", "0", "60", 0, "") \
 X(multisparkMaxExtraSparkCount, U08, 1735, "count", "1", "1", "5", 0, "") \
 X(rotationalIdleController_cut_mode, U08, 1736, "", "", "", "", 0, "\"Spark\", \"Fuel\", \"Both\"") \
 X(rotationalIdleController_max_tps, U08, 1737, "%TPS", "1", "0", "100", 0, "") \
 X(rotationalIdleController_auto_engage_clt, S08, 1738, "C", "1", "-20", "127", 0, "") \
 X(rotationalIdleController_accumulators1_acc_adder, U08, 1739, "", "1", "0", "100", 0, "") \
 X(rotationalIdleController_accumulators1_acc_max, U08, 1740, "", "1", "0", "255", 0, "") \
 X(rotationalIdleController_accumulators1_acc_offset, U08, 1741, "", "1", "0", "100", 0, "") \
 X(rotationalIdleController_accumulators2_acc_adder, U08, 1742, "", "1", "0", "100", 0, "") \
 X(rotationalIdleController_accumulators2_acc_max, U08, 1743, "", "1", "0", "255", 0, "") \
 X(rotationalIdleController_accumulators2_acc_offset, U08, 1744, "", "1", "0", "100", 0, "") \
 X(rotationalIdleController_accumulators3_acc_adder, U08, 1745, "", "1", "0", "100", 0, "") \
 X(rotationalIdleController_accumulators3_acc_max, U08, 1746, "", "1", "0", "255", 0, "") \
 X(rotationalIdleController_accumulators3_acc_offset, U08, 1747, "", "1", "0", "100", 0, "") \
 X(timing_offset_cylinder1, F32, 1748, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder2, F32, 1752, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder3, F32, 1756, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder4, F32, 1760, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder5, F32, 1764, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder6, F32, 1768, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder7, F32, 1772, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder8, F32, 1776, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder9, F32, 1780, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder10, F32, 1784, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder11, F32, 1788, "deg", "1", "-720", "720", 1, "") \
 X(timing_offset_cylinder12, F32, 1792, "deg", "1", "-720", "720", 1, "")
#define CE_P2_IGN_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_IGN_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(multisparkSparkDuration, (1.0f / 1000.0f)) \
 X(multisparkDwell, (1.0f / 1000.0f)) \
 X(multisparkMaxRpm, 50.0f)
#define CE_P2_IGN_ARRAYS(X) \
 X(idleAdvance, F32, 1040, 8, 1, "deg", "1", "-20", "90", 1) \
 X(crankingAdvanceBins, U16, 1076, 4, 1, "RPM", "1", "0", "25000", 0) \
 X(crankingAdvance, S16, 1084, 4, 1, "deg", "0.01", "-20", "90", 2) \
 X(ignitionIatCorrTable, S16, 1092, 8, 8, "deg", "0.1", "-50", "50", 1) \
 X(ignitionCltCorrTable, S16, 1220, 5, 5, "deg", "0.1", "-50", "50", 1) \
 X(ignitionCltCorrTempBins, S16, 1270, 5, 1, "C", "1", "-40", "150", 0) \
 X(ignTrimLoadBins, U16, 1280, 4, 1, "load", "1", "0", "650", 0) \
 X(ignTrimRpmBins, U16, 1288, 4, 1, "rpm", "1", "0", "20000", 0) \
 X(tractionControlSlipBins, U16, 1296, 6, 1, "ratio", "0.01", "0", "650", 2) \
 X(ALSTimingRetardTable, S16, 1308, 4, 4, "deg", "0.1", "-60", "0", 1) \
 X(alsIgnRetardLoadBins, U16, 1340, 4, 1, "TPS", "1", "0", "100", 0) \
 X(alsIgnRetardrpmBins, U16, 1348, 4, 1, "RPM", "1", "0", "25000", 0) \
 X(sparkDwellRpmBins, U16, 1356, 8, 1, "RPM", "1", "0", "25000", 0) \
 X(sparkDwellValues, U16, 1372, 8, 1, "ms", "0.01", "0", "30", 2) \
 X(idleAdvanceBins, U08, 1392, 8, 1, "RPM", "50", "0", "12000", 0) \
 X(ignitionIatCorrLoadBins, U08, 1400, 8, 1, "kPa", "5", "0", "650", 0) \
 X(ignitionIatCorrTempBins, S08, 1408, 8, 1, "C", "1", "-40", "150", 0) \
 X(ignitionCltCorrLoadBins, U08, 1416, 5, 1, "kPa", "5", "0", "650", 0) \
 X(ignTrims1_table, S08, 1421, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims2_table, S08, 1437, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims3_table, S08, 1453, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims4_table, S08, 1469, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims5_table, S08, 1485, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims6_table, S08, 1501, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims7_table, S08, 1517, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims8_table, S08, 1533, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims9_table, S08, 1549, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims10_table, S08, 1565, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims11_table, S08, 1581, 4, 4, "", "0.2", "-25", "25", 1) \
 X(ignTrims12_table, S08, 1597, 4, 4, "", "0.2", "-25", "25", 1) \
 X(trailingSparkTable, S08, 1613, 4, 4, "deg", "0.1", "0", "12", 1) \
 X(trailingSparkLoadBins, U08, 1629, 4, 1, "kPa", "5", "0", "650", 0) \
 X(trailingSparkRpmBins, U08, 1633, 4, 1, "rpm", "50", "0", "12000", 0) \
 X(tractionControlTimingDrop, S08, 1638, 6, 6, "Deg", "1", "-100", "100", 0) \
 X(tractionControlIgnitionSkip, S08, 1674, 6, 6, "%", "1", "0", "100", 0) \
 X(tractionControlSpeedBins, U08, 1710, 6, 1, "RPM", "1", "0", "250", 0) \
 X(dwellVoltageCorrVoltBins, U08, 1716, 8, 1, "volts", "0.1", "0", "20", 1) \
 X(dwellVoltageCorrValues, U08, 1724, 8, 1, "multiplier", "0.02", "0", "5", 2)
/* rusEFI's scaled_channel reads: a scalar is raw * (float(div) / mul) (CE_F_), a table or curve value likewise (CE_S_), a bin
   is compared as value * (float(mul) / div) (CE_BM_); ce_tab.h */
#define CE_F_multisparkSparkDuration(c) ((float)(c)->multisparkSparkDuration * (1.0f / 1000.0f))
#define CE_F_multisparkDwell(c) ((float)(c)->multisparkDwell * (1.0f / 1000.0f))
#define CE_F_multisparkMaxRpm(c) ((float)(c)->multisparkMaxRpm * 50.0f)
#define CE_S_crankingAdvance (1.0f / 100.0f)
#define CE_BM_crankingAdvance 100.0f
#define CE_S_ignitionIatCorrTable (1.0f / 10.0f)
#define CE_BM_ignitionIatCorrTable 10.0f
#define CE_S_ignitionCltCorrTable (1.0f / 10.0f)
#define CE_BM_ignitionCltCorrTable 10.0f
#define CE_S_tractionControlSlipBins (1.0f / 100.0f)
#define CE_BM_tractionControlSlipBins 100.0f
#define CE_S_ALSTimingRetardTable (1.0f / 10.0f)
#define CE_BM_ALSTimingRetardTable 10.0f
#define CE_S_sparkDwellValues (1.0f / 100.0f)
#define CE_BM_sparkDwellValues 100.0f
#define CE_S_idleAdvanceBins 50.0f
#define CE_BM_idleAdvanceBins (1.0f / 50.0f)
#define CE_S_ignitionIatCorrLoadBins 5.0f
#define CE_BM_ignitionIatCorrLoadBins (1.0f / 5.0f)
#define CE_S_ignitionCltCorrLoadBins 5.0f
#define CE_BM_ignitionCltCorrLoadBins (1.0f / 5.0f)
#define CE_S_ignTrims1_table (1.0f / 5.0f)
#define CE_BM_ignTrims1_table 5.0f
#define CE_S_ignTrims2_table (1.0f / 5.0f)
#define CE_BM_ignTrims2_table 5.0f
#define CE_S_ignTrims3_table (1.0f / 5.0f)
#define CE_BM_ignTrims3_table 5.0f
#define CE_S_ignTrims4_table (1.0f / 5.0f)
#define CE_BM_ignTrims4_table 5.0f
#define CE_S_ignTrims5_table (1.0f / 5.0f)
#define CE_BM_ignTrims5_table 5.0f
#define CE_S_ignTrims6_table (1.0f / 5.0f)
#define CE_BM_ignTrims6_table 5.0f
#define CE_S_ignTrims7_table (1.0f / 5.0f)
#define CE_BM_ignTrims7_table 5.0f
#define CE_S_ignTrims8_table (1.0f / 5.0f)
#define CE_BM_ignTrims8_table 5.0f
#define CE_S_ignTrims9_table (1.0f / 5.0f)
#define CE_BM_ignTrims9_table 5.0f
#define CE_S_ignTrims10_table (1.0f / 5.0f)
#define CE_BM_ignTrims10_table 5.0f
#define CE_S_ignTrims11_table (1.0f / 5.0f)
#define CE_BM_ignTrims11_table 5.0f
#define CE_S_ignTrims12_table (1.0f / 5.0f)
#define CE_BM_ignTrims12_table 5.0f
#define CE_S_trailingSparkTable (1.0f / 10.0f)
#define CE_BM_trailingSparkTable 10.0f
#define CE_S_trailingSparkLoadBins 5.0f
#define CE_BM_trailingSparkLoadBins (1.0f / 5.0f)
#define CE_S_trailingSparkRpmBins 50.0f
#define CE_BM_trailingSparkRpmBins (1.0f / 50.0f)
#define CE_S_dwellVoltageCorrVoltBins (1.0f / 10.0f)
#define CE_BM_dwellVoltageCorrVoltBins 10.0f
#define CE_S_dwellVoltageCorrValues (1.0f / 50.0f)
#define CE_BM_dwellVoltageCorrValues 50.0f
/* ignition_state_s (rusEFI output_channels / its state structs): published by ce_ignidle_out.h, zero while no one does */
#define CE_P2_IGN_OCH(X) \
 X(tractionAdvanceDrop, S16, 1160, "deg", "0.02", 2) \
 X(timingIatCorrection, S16, 1162, "deg", "0.01", 2) \
 X(cltTimingCorrection, S16, 1164, "deg", "0.01", 2) \
 X(timingPidCorrection, S16, 1166, "deg", "0.01", 2) \
 X(dfcoTimingRetard, S16, 1168, "deg", "0.01", 2) \
 X(baseDwell, F32, 1170, "ms", "1", 2) \
 X(sparkDwell, F32, 1174, "ms", "1", 2) \
 X(dwellDurationAngle, F32, 1178, "deg", "1", 1) \
 X(dwellVoltageCorrection, F32, 1182, "", "1", 2) \
 X(tractionControlSparkSkip, F32, 1186, "", "1", 1) \
 X(loadForIgnitionTableDot, F32, 1190, "", "1", 1) \
 X(rpmForIgnitionTableDot, S16, 1194, "", "1", 0) \
 X(rpmForIgnitionIdleTableDot, S16, 1196, "", "1", 0) \
 X(secondIgnitionBlendBias, U08, 1198, "%", "0.5", 1) \
 X(multiSparkCounter, U08, 1199, "", "1", 0) \
 X(ignBlendParameter1, S16, 1200, "", "0.1", 1) X(ignBlendParameter2, S16, 1202, "", "0.1", 1) \
 X(ignBlendParameter3, S16, 1204, "", "0.1", 1) X(ignBlendParameter4, S16, 1206, "", "0.1", 1) \
 X(ignBlendBias1, U08, 1208, "%", "0.5", 1) X(ignBlendBias2, U08, 1209, "%", "0.5", 1) \
 X(ignBlendBias3, U08, 1210, "%", "0.5", 1) X(ignBlendBias4, U08, 1211, "%", "0.5", 1) \
 X(ignBlendOutput1, S16, 1212, "deg", "0.01", 2) X(ignBlendOutput2, S16, 1214, "deg", "0.01", 2) \
 X(ignBlendOutput3, S16, 1216, "deg", "0.01", 2) X(ignBlendOutput4, S16, 1218, "deg", "0.01", 2) \
 X(ignBlendYAxis1, S16, 1220, "", "0.1", 1) X(ignBlendYAxis2, S16, 1222, "", "0.1", 1) \
 X(ignBlendYAxis3, S16, 1224, "", "0.1", 1) X(ignBlendYAxis4, S16, 1226, "", "0.1", 1) \
 X(ignFlags, U08, 1228, "", "1", 0)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_ign_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_ign_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_ign_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_IGN_H */
