/* ce_p2_vvt.h - tune page 2, area "vvt": declarations.
 * VVT per cam (intake and exhaust, banks): tables, targets, PID.
 *
 * Page-2 bytes [15872, 15872 + 1024) and output-channel bytes [928, 928 + 64) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_vvt.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_VVT_H
#define CE_P2_VVT_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_VVT_OFF      15872
#define CE_P2_VVT_SIZE     1024
#define CE_P2_VVT_BUDGET   784   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_VVT_OCH_OFF  928
#define CE_P2_VVT_OCH_SIZE 64
#define CE_P2_VVT_OCH2_OFF  1360   /* the channel block's extension (CE_OCH_SIZE 1536, docs/TUNE_LAYOUT.md) */
#define CE_P2_VVT_OCH2_SIZE 64

#define CE_P2_VVT_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(vvtAdvancedModeEnabled, 15880, 0, "disabled", "enabled", 9) \
 X(invertVvtControlIntake, 15880, 1, "advance", "retard", 9) \
 X(invertVvtControlExhaust, 15880, 2, "advance", "retard", 9) \
 X(vvlControlEnabled, 15880, 3, "disabled", "enabled", 9)
#define CE_P2_VVT_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
/* VVT_MAP_V_TWIN, the cam phase from the MAP signal (trigio, tune revision 4): the angle to compare the instant
   MAP at, and the rise that counts; they decide the engine's phase, so restart fields */
#define CE_P2_VVT_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(mapCamDetectionAnglePosition, 4) X(mapSyncThreshold, 4) \
 X(auxPid1_pFactor, 9) \
 X(auxPid1_iFactor, 9) \
 X(auxPid1_dFactor, 9) \
 X(auxPid2_pFactor, 9) \
 X(auxPid2_iFactor, 9) \
 X(auxPid2_dFactor, 9) \
 X(vvtAdvDistanceBinsIntake, 9) \
 X(vvtAdvPFactorIntake, 9) \
 X(vvtAdvDistanceBinsExhaust, 9) \
 X(vvtAdvPFactorExhaust, 9) \
 X(vvtAdvOilPressureBinsIntake, 9) \
 X(vvtAdvDutyIntake, 9) \
 X(vvtAdvOilPressureBinsExhaust, 9) \
 X(vvtAdvDutyExhaust, 9) \
 X(vvlController_ignitionRetard, 9) \
 X(vvlController_minimumTps, 9) \
 X(vvtControlMinRpm, 9) \
 X(vvtControlMinClt, 9) \
 X(vvtActivationDelayMs, 9) \
 X(vvtIntake_iTermMin, 9) \
 X(vvtIntake_iTermMax, 9) \
 X(vvtExhaust_iTermMin, 9) \
 X(vvtExhaust_iTermMax, 9) \
 X(auxPid1_offset, 9) \
 X(auxPid1_periodMs, 9) \
 X(auxPid1_minValue, 9) \
 X(auxPid1_maxValue, 9) \
 X(auxPid2_offset, 9) \
 X(auxPid2_periodMs, 9) \
 X(auxPid2_minValue, 9) \
 X(auxPid2_maxValue, 9) \
 X(vvtTable1LoadBins, 9) \
 X(vvtTable1RpmBins, 9) \
 X(vvtTable2LoadBins, 9) \
 X(vvtTable2RpmBins, 9) \
 X(vvlController_minimumClt, 9) \
 X(vvlController_maximumMap, 9) \
 X(vvlController_activationRpm, 9) \
 X(vvlController_deactivationRpm, 9) \
 X(vvlController_deactivationRpmWindow, 9) \
 X(vvtTable1, 9) \
 X(vvtTable2, 9) \
 X(vvlController_fuelAdderPercent, 9) \
 X(vvlController_maximumAfr, 9) \
 X(acrPin, 21) \
 X(acrPin2, 21) \
 X(acrRevolutions, 21) \
 X(acrDisablePhase, 21)
#define CE_P2_VVT_SCALARS(X) \
 X(mapCamDetectionAnglePosition, F32, 15872, "Deg", "1", "0", "360", 0, "") \
 X(mapSyncThreshold, U08, 15876, "kPa", "1", "0", "50", 0, "") \
 X(auxPid1_pFactor, F32, 15884, "", "1", "-10000", "10000", 4, "") \
 X(auxPid1_iFactor, F32, 15888, "", "1", "-10000", "10000", 4, "") \
 X(auxPid1_dFactor, F32, 15892, "", "1", "-10000", "10000", 4, "") \
 X(auxPid2_pFactor, F32, 15896, "", "1", "-10000", "10000", 4, "") \
 X(auxPid2_iFactor, F32, 15900, "", "1", "-10000", "10000", 4, "") \
 X(auxPid2_dFactor, F32, 15904, "", "1", "-10000", "10000", 4, "") \
 X(vvlController_ignitionRetard, F32, 16148, "deg", "1", "-180", "180", 2, "") \
 X(vvlController_minimumTps, U32, 16152, "", "1", "0", "20000", 0, "") \
 X(vvtControlMinRpm, S16, 16156, "RPM", "1", "0", "3000", 0, "") \
 X(vvtControlMinClt, S16, 16158, "C", "1", "-40", "250", 0, "") \
 X(vvtActivationDelayMs, U16, 16160, "ms", "1", "0", "65000", 0, "") \
 X(vvtIntake_iTermMin, S16, 16162, "%", "1", "-30000", "30000", 0, "") \
 X(vvtIntake_iTermMax, S16, 16164, "%", "1", "-30000", "30000", 0, "") \
 X(vvtExhaust_iTermMin, S16, 16166, "%", "1", "-30000", "30000", 0, "") \
 X(vvtExhaust_iTermMax, S16, 16168, "%", "1", "-30000", "30000", 0, "") \
 X(auxPid1_offset, S16, 16170, "", "1", "-1000", "1000", 0, "") \
 X(auxPid1_periodMs, S16, 16172, "ms", "1", "0", "3000", 0, "") \
 X(auxPid1_minValue, S16, 16174, "", "1", "-30000", "30000", 0, "") \
 X(auxPid1_maxValue, S16, 16176, "", "1", "-30000", "30000", 0, "") \
 X(auxPid2_offset, S16, 16178, "", "1", "-1000", "1000", 0, "") \
 X(auxPid2_periodMs, S16, 16180, "ms", "1", "0", "3000", 0, "") \
 X(auxPid2_minValue, S16, 16182, "", "1", "-30000", "30000", 0, "") \
 X(auxPid2_maxValue, S16, 16184, "", "1", "-30000", "30000", 0, "") \
 X(vvlController_minimumClt, S16, 16250, "C", "1", "0", "250", 0, "") \
 X(vvlController_maximumMap, S16, 16252, "kPa", "1", "0", "650", 0, "") \
 X(vvlController_activationRpm, U16, 16254, "rpm", "1", "0", "20000", 0, "") \
 X(vvlController_deactivationRpm, U16, 16256, "rpm", "1", "0", "20000", 0, "") \
 X(vvlController_deactivationRpmWindow, U16, 16258, "rpm", "1", "0", "20000", 0, "") \
 X(vvlController_fuelAdderPercent, S08, 16388, "%", "1", "0", "100", 0, "") \
 X(vvlController_maximumAfr, U08, 16389, "afr", "0.1", "0", "20", 1, "") \
 X(acrPin, U16, 16390, "", "1", "0", "32", 0, "") \
 X(acrPin2, U16, 16392, "", "1", "0", "32", 0, "") \
 X(acrRevolutions, U08, 16394, "", "1", "0", "100", 0, "") \
 X(acrDisablePhase, U16, 16396, "deg", "1", "0", "720", 0, "")
#define CE_P2_VVT_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(mapCamDetectionAnglePosition) X(mapSyncThreshold) \
 X(acrPin) \
 X(acrPin2)
#define CE_P2_VVT_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(vvlController_maximumAfr, (1.0f / 10.0f))
#define CE_P2_VVT_ARRAYS(X) \
 X(vvtAdvDistanceBinsIntake, F32, 15908, 9, 1, "deg", "1", "-40", "40", 0) \
 X(vvtAdvPFactorIntake, F32, 15944, 9, 1, "x100", "1", "-10", "10", 1) \
 X(vvtAdvDistanceBinsExhaust, F32, 15980, 9, 1, "deg", "1", "-40", "40", 0) \
 X(vvtAdvPFactorExhaust, F32, 16016, 9, 1, "x100", "1", "-10", "10", 1) \
 X(vvtAdvOilPressureBinsIntake, F32, 16052, 6, 1, "kPa", "1", "0", "1000", 0) \
 X(vvtAdvDutyIntake, F32, 16076, 6, 1, "%", "1", "-100", "100", 1) \
 X(vvtAdvOilPressureBinsExhaust, F32, 16100, 6, 1, "kPa", "1", "0", "1000", 0) \
 X(vvtAdvDutyExhaust, F32, 16124, 6, 1, "%", "1", "-100", "100", 1) \
 X(vvtTable1LoadBins, U16, 16186, 8, 1, "L", "1", "0", "650", 0) \
 X(vvtTable1RpmBins, U16, 16202, 8, 1, "RPM", "1", "0", "18000", 0) \
 X(vvtTable2LoadBins, U16, 16218, 8, 1, "L", "1", "0", "650", 0) \
 X(vvtTable2RpmBins, U16, 16234, 8, 1, "RPM", "1", "0", "18000", 0) \
 X(vvtTable1, S08, 16260, 8, 8, "value", "1", "-125", "125", 0) \
 X(vvtTable2, S08, 16324, 8, 8, "value", "1", "-125", "125", 0)
/* rusEFI's scaled_channel reads: a scalar is raw * (float(div) / mul) (CE_F_), a table or curve value likewise (CE_S_), a bin
   is compared as value * (float(mul) / div) (CE_BM_); ce_tab.h */
#define CE_F_vvlController_maximumAfr(c) ((float)(c)->vvlController_maximumAfr * (1.0f / 10.0f))
/* the VVT targets and outputs, vvl_controller_state_s (rusEFI output_channels / its state structs): published by ce_ignidle_out.h, zero while no one does */
#define CE_P2_VVT_OCH(X) \
 X(vvtTargets1, S08, 1360, "deg", "1", 0) X(vvtTargets2, S08, 1361, "deg", "1", 0) \
 X(vvtTargets3, S08, 1362, "deg", "1", 0) X(vvtTargets4, S08, 1363, "deg", "1", 0) \
 X(vvtOutput1, U08, 1364, "%", "1", 0) X(vvtOutput2, U08, 1365, "%", "1", 0) \
 X(vvtOutput3, U08, 1366, "%", "1", 0) X(vvtOutput4, U08, 1367, "%", "1", 0) \
 X(vvlFlags, U08, 1368, "", "1", 0)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_vvt_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_vvt_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_vvt_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_VVT_H */
