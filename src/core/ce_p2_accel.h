/* ce_p2_accel.h - tune page 2, area "accel": declarations.
 * The accel enrichment and transient fuel settings (rusEFI tpsTpsAccel*, wall wetting).
 *
 * Page-2 bytes [23296, 23296 + 1024) are reserved for this
 * area, with no output channels (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_accel.c. Booleans are BIT rows, a field new since the last
 * release goes in the SINCE list with the CE_TUNE_REV that adds it.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Bit:     X(name, byte, bit, "off label", "on label", since)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_ACCEL_H
#define CE_P2_ACCEL_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_ACCEL_OFF      23296
#define CE_P2_ACCEL_SIZE     1024
#define CE_P2_ACCEL_BUDGET   784   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_ACCEL_OCH_OFF  0
#define CE_P2_ACCEL_OCH_SIZE 0
#define CE_P2_ACCEL_OCH2_OFF  1424      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_ACCEL_OCH2_SIZE 32   /* 1424 - 1455 (the channels use 30 bytes); 1456 - 1535 are the etb area's */

#define CE_P2_ACCEL_SCALARS(X) \
 X(accelEnrichmentMode, U08, 23296, "", "1", "", "", 0, CE_P2_ACCEL_ACCELENRICHMENTMODE_OPTS) \
 X(tpsAccelLookback, U08, 23297, "sec", "0.05", "0", "5", 2, "") \
 X(tpsAccelEnrichmentThreshold, F32, 23300, "%/sample", "1", "0", "200", 1, "") \
 X(tpsDecelEnleanmentThreshold, F32, 23304, "%/sample", "1", "0", "200", 1, "") \
 X(tpsDecelEnleanmentMultiplier, F32, 23308, "coeff", "1", "0", "200", 2, "") \
 X(tpsAccelFractionPeriod, S16, 23312, "cycles", "1", "0", "500", 0, "") \
 X(tpsAccelFractionDivisor, F32, 23316, "coef", "1", "1", "100", 2, "")
#define CE_P2_ACCEL_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(flexFuelTransientComp, 23320, 0, "disabled", "enabled", 12) \
 X(flexCranking, 23320, 1, "disabled", "enabled", 12) \
 X(useRunningMathForCranking, 23320, 2, "Fixed", "Fuel Map", 12)
#define CE_P2_ACCEL_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_ACCEL_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(accelEnrichmentMode, 12) \
 X(tpsAccelLookback, 12) \
 X(tpsAccelEnrichmentThreshold, 12) \
 X(tpsDecelEnleanmentThreshold, 12) \
 X(tpsDecelEnleanmentMultiplier, 12) \
 X(tpsAccelFractionPeriod, 12) \
 X(tpsAccelFractionDivisor, 12) \
 X(tpsTpsAccelTable, 12) \
 X(tpsTpsAccelFromRpmBins, 12) \
 X(tpsTpsAccelToRpmBins, 12) \
 X(tpsTspCorrValuesBins, 12) \
 X(tpsTspCorrValues, 12) \
 X(predictiveMapBlendDurationBins, 12) \
 X(predictiveMapBlendDurationValues, 12) \
 X(flexTransientCltBins, 12) \
 X(flexTransientEthanolBins, 12) \
 X(flexAeMult, 12) \
 X(crankingCycleBins, 12) \
 X(crankingCycleFuelCltBins, 12) \
 X(crankingCycleBaseFuel, 12) \
 X(crankingFuelBins, 12) \
 X(crankingFuelCoef, 12) \
 X(crankingFuelFlexBins, 12) \
 X(crankingFuelFlexTable, 12) \
 X(crankingTpsBins, 12) \
 X(crankingTpsCoef, 12)
#define CE_P2_ACCEL_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_ACCEL_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(tpsAccelLookback, (1.0f / 20.0f))
#define CE_P2_ACCEL_ARRAYS(X) \
 X(tpsTpsAccelTable, F32, 23324, 8, 8, "ms/frac", "1", "0", "30000", 2) \
 X(tpsTpsAccelFromRpmBins, F32, 23580, 8, 1, "%", "1", "0", "30000", 2) \
 X(tpsTpsAccelToRpmBins, F32, 23612, 8, 1, "%", "1", "0", "25500", 2) \
 X(tpsTspCorrValuesBins, U08, 23644, 4, 1, "RPM", "50.0", "0", "12500", 0) \
 X(tpsTspCorrValues, U08, 23648, 4, 1, "multiplier", "0.02", "0", "5", 2) \
 X(predictiveMapBlendDurationBins, U08, 23652, 4, 1, "RPM", "50.0", "0", "12500", 0) \
 X(predictiveMapBlendDurationValues, U08, 23656, 4, 1, "second", "0.02", "0", "5", 2) \
 X(flexTransientCltBins, S16, 23660, 8, 1, "C", "1", "-40", "200", 0) \
 X(flexTransientEthanolBins, U08, 23676, 8, 1, "%", "1", "0", "100", 0) \
 X(flexAeMult, U08, 23684, 8, 8, "mult", "0.02", "0", "5", 2) \
 X(crankingCycleBins, F32, 23748, 8, 1, "counter", "1", "-80", "170", 0) \
 X(crankingCycleFuelCltBins, S16, 23780, 4, 1, "C", "1", "-100", "250", 2) \
 X(crankingCycleBaseFuel, F32, 23788, 4, 8, "mg", "1", "0", "500", 1) \
 X(crankingFuelBins, F32, 23916, 8, 1, "C", "1", "-80", "250", 2) \
 X(crankingFuelCoef, F32, 23948, 8, 1, "ratio", "1", "0", "50", 2) \
 X(crankingFuelFlexBins, U08, 23980, 4, 1, "%", "1", "0", "100", 0) \
 X(crankingFuelFlexTable, U08, 23984, 4, 8, "mult", "0.02", "0", "5", 2) \
 X(crankingTpsBins, F32, 24016, 8, 1, "%", "1", "0", "100", 2) \
 X(crankingTpsCoef, F32, 24048, 8, 1, "Ratio", "1", "0", "700", 2)
#define CE_P2_ACCEL_OCH(X) \
 X(accelFlags, U16, 1424, "", "1", 0) \
 X(tpsFrom, S16, 1426, "%", "0.01", 2) \
 X(tpsTo, S16, 1428, "%", "0.01", 2) \
 X(deltaTps, S16, 1430, "%", "0.01", 2) \
 X(extraFuel, S16, 1432, "ms", "0.001", 3) \
 X(valueFromTable, S16, 1434, "", "0.01", 2) \
 X(fractionalInjFuel, S16, 1436, "", "0.001", 3) \
 X(accumulatedValue, S16, 1438, "", "0.001", 3) \
 X(maxExtraPerCycle, S16, 1440, "", "0.001", 3) \
 X(accelCycleCnt, U16, 1442, "", "1", 0) \
 X(luaAccelFuel, S16, 1444, "g", "0.001", 3) \
 X(flexAeMultiplier, U16, 1446, "", "0.001", 3) \
 X(effectiveMap, S16, 1448, "kPa", "0.1", 1) \
 X(fallbackMap, S16, 1450, "kPa", "0.1", 1) \
 X(predTimerResetCnt, U16, 1452, "", "1", 0)

#define CE_P2_ACCEL_ACCELENRICHMENTMODE_OPTS "\"MS Adder\", \"Percent Adder\", \"MAP Prediction\", \"Lua\""
#define CE_S_tpsTspCorrValuesBins 50.0f
#define CE_BM_tpsTspCorrValuesBins (1.0f / 50.0f)
#define CE_S_tpsTspCorrValues (1.0f / 50.0f)
#define CE_BM_tpsTspCorrValues 50.0f
#define CE_S_predictiveMapBlendDurationBins 50.0f
#define CE_BM_predictiveMapBlendDurationBins (1.0f / 50.0f)
#define CE_S_predictiveMapBlendDurationValues (1.0f / 50.0f)
#define CE_BM_predictiveMapBlendDurationValues 50.0f
#define CE_S_flexAeMult (1.0f / 50.0f)
#define CE_BM_flexAeMult 50.0f
#define CE_S_crankingFuelFlexTable (1.0f / 50.0f)
#define CE_BM_crankingFuelFlexTable 50.0f
#define CE_F_tpsAccelLookback(c) ((float)(c)->tpsAccelLookback * (1.0f / 20.0f))

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_accel_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_accel_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_accel_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_ACCEL_H */
