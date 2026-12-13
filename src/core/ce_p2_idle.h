/* ce_p2_idle.h - tune page 2, area "idle": declarations.
 *
 * Page-2 bytes [2304, 2304 + 1024) and output-channel bytes [224, 224 + 48) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_idle.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_IDLE_H
#define CE_P2_IDLE_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_IDLE_OFF      2304
#define CE_P2_IDLE_SIZE     1024
#define CE_P2_IDLE_BUDGET   448   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_IDLE_OCH_OFF  224
#define CE_P2_IDLE_OCH_SIZE 48
#define CE_P2_IDLE_OCH2_OFF  1240   /* the channel block's extension (CE_OCH_SIZE 1536, docs/TUNE_LAYOUT.md) */
#define CE_P2_IDLE_OCH2_SIZE 48

#define CE_P2_IDLE_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(useCicPidForIdle, 2304, 0, "Industrial", "Cic", 9) \
 X(useIacTableForCoasting, 2304, 1, "disabled", "enabled", 9) \
 X(useSeparateIdleTablesForCrankingTaper, 2304, 2, "disabled", "enabled", 9) \
 X(useIdleAdvanceWhileCoasting, 2304, 3, "no", "yes", 9) \
 X(idleReturnTargetRamp, 2304, 4, "no", "yes", 9) \
 X(useIacPidMultTable, 2304, 5, "no", "yes", 9) \
 X(useIdleTimingPidControl, 2304, 6, "no", "yes", 9) \
 X(idleMode, 2304, 7, "Open Loop + Closed Loop", "Open Loop", 9)
#define CE_P2_IDLE_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_IDLE_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(cltCrankingCorrBins, 9) \
 X(cltCrankingCorr, 9) \
 X(afterCrankingIACtaperDurationBins, 9) \
 X(cltIdleCorrBins, 9) \
 X(cltIdleCorrTable, 9) \
 X(idleParkNeutralOffset, 9) \
 X(ALSIdleAdd, 9) \
 X(airByRpmTaper, 9) \
 X(idle_antiwindupFreq, 9) \
 X(idle_derivativeFilterLoss, 9) \
 X(idleRpmPid_pFactor, 9) \
 X(idleRpmPid_iFactor, 9) \
 X(idleRpmPid_dFactor, 9) \
 X(idleTimingPid_pFactor, 9) \
 X(idleTimingPid_iFactor, 9) \
 X(idleTimingPid_dFactor, 9) \
 X(idleTimingSoftEntryTime, 9) \
 X(cltIdleRpmBins, 9) \
 X(acIdleRpmTarget, 9) \
 X(idlePidRpmUpperLimit, 9) \
 X(afterCrankingIACtaperDuration, 9) \
 X(iacByTpsTaper, 9) \
 X(idlePidDeactivationTpsThreshold, 9) \
 X(idlePidRpmDeadZone, 9) \
 X(pidExtraForLowRpm, 9) \
 X(idleRpmPid_offset, 9) \
 X(idleRpmPid_periodMs, 9) \
 X(idleRpmPid_minValue, 9) \
 X(idleRpmPid_maxValue, 9) \
 X(idlerpmpid_iTermMin, 9) \
 X(idlerpmpid_iTermMax, 9) \
 X(idleTimingPid_offset, 9) \
 X(idleTimingPid_periodMs, 9) \
 X(idleTimingPid_minValue, 9) \
 X(idleTimingPid_maxValue, 9) \
 X(cltIdleRpm, 9) \
 X(idleReturnTargetRampDuration, 9) \
 X(rpmIdleCorrBins, 9) \
 X(acIdleExtraOffset, 9) \
 X(fan1ExtraIdle, 9) \
 X(fan2ExtraIdle, 9) \
 X(iacByTpsHoldTime, 9) \
 X(iacByTpsDecayTime, 9) \
 X(iacCoastingRpmBins, 9) \
 X(iacCoasting, 9) \
 X(maxIdleVss, 9) \
 X(iacPidMultTable, 9) \
 X(iacPidMultLoadBins, 9) \
 X(iacPidMultRpmBins, 9)
#define CE_P2_IDLE_SCALARS(X) \
 X(idleParkNeutralOffset, F32, 2492, "%", "1", "-100", "100", 1, "") \
 X(ALSIdleAdd, U32, 2496, "%", "1", "0", "100", 2, "") \
 X(airByRpmTaper, F32, 2500, "%", "1", "0", "50", 1, "") \
 X(idle_antiwindupFreq, F32, 2504, "x", "1", "-1000000", "1000000", 4, "") \
 X(idle_derivativeFilterLoss, F32, 2508, "x", "1", "-1000000", "1000000", 4, "") \
 X(idleRpmPid_pFactor, F32, 2512, "", "1", "-10000", "10000", 4, "") \
 X(idleRpmPid_iFactor, F32, 2516, "", "1", "-10000", "10000", 4, "") \
 X(idleRpmPid_dFactor, F32, 2520, "", "1", "-10000", "10000", 4, "") \
 X(idleTimingPid_pFactor, F32, 2524, "", "1", "-10000", "10000", 4, "") \
 X(idleTimingPid_iFactor, F32, 2528, "", "1", "-10000", "10000", 4, "") \
 X(idleTimingPid_dFactor, F32, 2532, "", "1", "-10000", "10000", 4, "") \
 X(idleTimingSoftEntryTime, F32, 2536, "", "1", "0", "100", 1, "") \
 X(acIdleRpmTarget, S16, 2572, "RPM", "1", "0", "2000", 0, "") \
 X(idlePidRpmUpperLimit, S16, 2574, "RPM", "1", "0", "1000", 0, "") \
 X(iacByTpsTaper, S16, 2588, "percent", "1", "0", "500", 0, "") \
 X(idlePidDeactivationTpsThreshold, S16, 2590, "%", "1", "0", "50", 0, "") \
 X(idlePidRpmDeadZone, S16, 2592, "RPM", "1", "0", "800", 0, "") \
 X(pidExtraForLowRpm, S16, 2594, "%", "1", "0", "100", 0, "") \
 X(idleRpmPid_offset, S16, 2596, "", "1", "-1000", "1000", 0, "") \
 X(idleRpmPid_periodMs, S16, 2598, "ms", "1", "0", "3000", 0, "") \
 X(idleRpmPid_minValue, S16, 2600, "", "1", "-30000", "30000", 0, "") \
 X(idleRpmPid_maxValue, S16, 2602, "", "1", "-30000", "30000", 0, "") \
 X(idlerpmpid_iTermMin, S16, 2604, "", "1", "-30000", "30000", 0, "") \
 X(idlerpmpid_iTermMax, S16, 2606, "", "1", "-30000", "30000", 0, "") \
 X(idleTimingPid_offset, S16, 2608, "", "1", "-1000", "1000", 0, "") \
 X(idleTimingPid_periodMs, S16, 2610, "ms", "1", "0", "3000", 0, "") \
 X(idleTimingPid_minValue, S16, 2612, "", "1", "-30000", "30000", 0, "") \
 X(idleTimingPid_maxValue, S16, 2614, "", "1", "-30000", "30000", 0, "") \
 X(idleReturnTargetRampDuration, U08, 2632, "seconds", "0.1", "0.1", "15", 1, "") \
 X(acIdleExtraOffset, U08, 2635, "%", "1", "0", "100", 0, "") \
 X(fan1ExtraIdle, U08, 2636, "%", "1", "0", "100", 0, "") \
 X(fan2ExtraIdle, U08, 2637, "%", "1", "0", "100", 0, "") \
 X(iacByTpsHoldTime, U08, 2638, "seconds", "0.1", "0", "25", 1, "") \
 X(iacByTpsDecayTime, U08, 2639, "seconds", "0.1", "0", "25", 1, "") \
 X(maxIdleVss, U08, 2672, "kph", "1", "0", "100", 0, "")
#define CE_P2_IDLE_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_IDLE_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(idleReturnTargetRampDuration, (1.0f / 10.0f)) \
 X(iacByTpsHoldTime, (1.0f / 10.0f)) \
 X(iacByTpsDecayTime, (1.0f / 10.0f))
#define CE_P2_IDLE_ARRAYS(X) \
 X(cltCrankingCorrBins, F32, 2308, 8, 1, "C", "1", "-100", "250", 2) \
 X(cltCrankingCorr, F32, 2340, 8, 1, "percent", "1", "0", "100", 2) \
 X(afterCrankingIACtaperDurationBins, F32, 2372, 6, 1, "C", "1", "-100", "250", 2) \
 X(cltIdleCorrBins, F32, 2396, 8, 1, "C", "1", "-100", "250", 2) \
 X(cltIdleCorrTable, F32, 2428, 8, 2, "%", "1", "0", "100", 2) \
 X(cltIdleRpmBins, S16, 2540, 16, 1, "C", "1", "-40", "250", 0) \
 X(afterCrankingIACtaperDuration, U16, 2576, 6, 1, "cycles", "1", "0", "500", 1) \
 X(cltIdleRpm, U08, 2616, 16, 1, "RPM", "20", "0", "5000", 0) \
 X(rpmIdleCorrBins, U08, 2633, 2, 1, "Target RPM", "100", "0", "25000", 0) \
 X(iacCoastingRpmBins, U08, 2640, 16, 1, "RPM", "100", "0", "25000", 0) \
 X(iacCoasting, U08, 2656, 16, 1, "%", "0.5", "0", "100", 1) \
 X(iacPidMultTable, U08, 2673, 8, 8, "%", "0.05", "0", "10", 2) \
 X(iacPidMultLoadBins, U08, 2737, 8, 1, "Load", "1", "0", "250", 2) \
 X(iacPidMultRpmBins, U08, 2745, 8, 1, "RPM", "10", "0", "2500", 0)
/* rusEFI's scaled_channel reads: a scalar is raw * (float(div) / mul) (CE_F_), a table or curve value likewise (CE_S_), a bin
   is compared as value * (float(mul) / div) (CE_BM_); ce_tab.h */
#define CE_F_idleReturnTargetRampDuration(c) ((float)(c)->idleReturnTargetRampDuration * (1.0f / 10.0f))
#define CE_F_iacByTpsHoldTime(c) ((float)(c)->iacByTpsHoldTime * (1.0f / 10.0f))
#define CE_F_iacByTpsDecayTime(c) ((float)(c)->iacByTpsDecayTime * (1.0f / 10.0f))
#define CE_S_cltIdleRpm 20.0f
#define CE_BM_cltIdleRpm (1.0f / 20.0f)
#define CE_S_rpmIdleCorrBins 100.0f
#define CE_BM_rpmIdleCorrBins (1.0f / 100.0f)
#define CE_S_iacCoastingRpmBins 100.0f
#define CE_BM_iacCoastingRpmBins (1.0f / 100.0f)
#define CE_S_iacCoasting (1.0f / 2.0f)
#define CE_BM_iacCoasting 2.0f
#define CE_S_iacPidMultTable (1.0f / 20.0f)
#define CE_BM_iacPidMultTable 20.0f
#define CE_S_iacPidMultRpmBins 10.0f
#define CE_BM_iacPidMultRpmBins (1.0f / 10.0f)
/* idle_state_s (rusEFI output_channels / its state structs): published by ce_ignidle_out.h, zero while no one does */
#define CE_P2_IDLE_OCH(X) \
 X(idleState, S32, 1240, "", "1", 0) \
 X(baseIdlePosition, F32, 1244, "%", "1", 1) \
 X(iacByRpmTaper, F32, 1248, "%", "1", 1) \
 X(idleClosedLoop, F32, 1252, "%", "1", 1) \
 X(currentIdlePosition, F32, 1256, "%", "1", 1) \
 X(idleTargetRpm, U16, 1260, "rpm", "1", 0) \
 X(idleEntryRpm, U16, 1262, "rpm", "1", 0) \
 X(idleExitRpm, U16, 1264, "rpm", "1", 0) \
 X(targetRpmByClt, S32, 1268, "rpm", "1", 0) \
 X(targetRpmAc, S32, 1272, "rpm", "1", 0) \
 X(idleFlags, U16, 1276, "", "1", 0) \
 X(idleTargetAirmass, U16, 1280, "mg", "1", 0) \
 X(idleTargetFlow, U16, 1282, "kg/h", "0.01", 2)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_idle_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_idle_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_idle_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_IDLE_H */
