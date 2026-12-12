/* ce_p2_blend.h - tune page 2, area "blend": declarations.
 * The rusEFI blend_table_s instances: ignBlends1-4, veBlends1-4, boostOpenLoopBlends1-2,
 * boostClosedLoopBlends1-2 and targetAfrBlends1-2, in that order, 188 bytes apart as rusEFI
 * lays them out (a table 8x8, load and rpm bins, the blend parameter and y-axis override, the
 * blend bins and values).
 *
 * Page-2 bytes [20480, 20480 + 2816) are reserved for this
 * area, with no output channels (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_blend.c. Booleans are BIT rows, a field new since the last
 * release goes in the SINCE list with the CE_TUNE_REV that adds it.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Bit:     X(name, byte, bit, "off label", "on label", since)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_BLEND_H
#define CE_P2_BLEND_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_BLEND_OFF      20480
#define CE_P2_BLEND_SIZE     2816
#define CE_P2_BLEND_BUDGET   2608   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_BLEND_OCH_OFF  0
#define CE_P2_BLEND_OCH_SIZE 0
#define CE_P2_BLEND_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_BLEND_OCH2_SIZE 0

/* rusEFI gppwm_channel_e names (the blend parameter and the y axis override, also page 4: C89 caps a string at 509 characters, so "Gear (detected)" is "Gear") */
#define CE_GPPWM_OPTS "\"Zero\", \"TPS\", \"MAP\", \"CLT\", \"IAT\", \"Fuel Load\", \"Ignition Load\", \"Aux Temp 1\", \"Aux Temp 2\", \"Accel Pedal\", \"Battery Voltage\", \"VVT 1 In Actual\", \"VVT 1 Ex Actual\", \"VVT 2 In Actual\", \"VVT 2 Ex Actual\", \"Ethanol (Flex) %\", \"Aux Linear 1\", \"Aux Linear 2\", \"GPPWM Output 1\", \"GPPWM Output 2\", \"GPPWM Output 3\", \"GPPWM Output 4\", \"Lua Gauge 1\", \"Lua Gauge 2\", \"RPM\", \"Gear\", \"Baro pressure\", \"EGT 1\", \"EGT 2\", \"Aux Linear 3\", \"Aux Linear 4\", \"Vehicle speed\", \"Oil pressure\", \"Oil temp\", \"Fuel Pressure\""

/* One blend_table_s: scalars, arrays at their rusEFI offsets from the instance start O. SC is the
   table's scale (rusEFI: 0.1, and 0.01 for the target AFR blends). */
#define CE_BL_S(X, P, O) \
 X(P##_blendParameter, U08, (O) + 160, "", "", "", "", 0, CE_GPPWM_OPTS) \
 X(P##_yAxisOverride, U08, (O) + 161, "", "", "", "", 0, CE_GPPWM_OPTS)
#define CE_BL_A(X, P, O, SC) \
 X(P##_table, S16, (O) + 0, 8, 8, "", SC, "-100", "100", 1) \
 X(P##_loadBins, U16, (O) + 128, 8, 1, "Load", "1", "0", "1000", 0) \
 X(P##_rpmBins, U16, (O) + 144, 8, 1, "RPM", "1", "0", "18000", 0) \
 X(P##_blendBins, S16, (O) + 162, 8, 1, "", "0.1", "-3200", "3200", 1) \
 X(P##_blendValues, U08, (O) + 178, 8, 1, "%", "0.5", "0", "100", 1)
#define CE_BL_SINCE(X, P) \
 X(P##_table, 1) X(P##_loadBins, 1) X(P##_rpmBins, 1) X(P##_blendParameter, 1) \
 X(P##_yAxisOverride, 1) X(P##_blendBins, 1) X(P##_blendValues, 1)

#define CE_P2_BLEND_SCALARS(X) \
 CE_BL_S(X, ignBlends1, 20480) \
 CE_BL_S(X, ignBlends2, 20668) \
 CE_BL_S(X, ignBlends3, 20856) \
 CE_BL_S(X, ignBlends4, 21044) \
 CE_BL_S(X, veBlends1, 21232) \
 CE_BL_S(X, veBlends2, 21420) \
 CE_BL_S(X, veBlends3, 21608) \
 CE_BL_S(X, veBlends4, 21796) \
 CE_BL_S(X, boostOpenLoopBlends1, 21984) \
 CE_BL_S(X, boostOpenLoopBlends2, 22172) \
 CE_BL_S(X, boostClosedLoopBlends1, 22360) \
 CE_BL_S(X, boostClosedLoopBlends2, 22548) \
 CE_BL_S(X, targetAfrBlends1, 22736) \
 CE_BL_S(X, targetAfrBlends2, 22924)
#define CE_P2_BLEND_ARRAYS(X) \
 CE_BL_A(X, ignBlends1, 20480, "0.1") \
 CE_BL_A(X, ignBlends2, 20668, "0.1") \
 CE_BL_A(X, ignBlends3, 20856, "0.1") \
 CE_BL_A(X, ignBlends4, 21044, "0.1") \
 CE_BL_A(X, veBlends1, 21232, "0.1") \
 CE_BL_A(X, veBlends2, 21420, "0.1") \
 CE_BL_A(X, veBlends3, 21608, "0.1") \
 CE_BL_A(X, veBlends4, 21796, "0.1") \
 CE_BL_A(X, boostOpenLoopBlends1, 21984, "0.1") \
 CE_BL_A(X, boostOpenLoopBlends2, 22172, "0.1") \
 CE_BL_A(X, boostClosedLoopBlends1, 22360, "0.1") \
 CE_BL_A(X, boostClosedLoopBlends2, 22548, "0.1") \
 CE_BL_A(X, targetAfrBlends1, 22736, "0.01") \
 CE_BL_A(X, targetAfrBlends2, 22924, "0.01")
#define CE_P2_BLEND_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */
#define CE_P2_BLEND_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_BLEND_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 CE_BL_SINCE(X, ignBlends1) \
 CE_BL_SINCE(X, ignBlends2) \
 CE_BL_SINCE(X, ignBlends3) \
 CE_BL_SINCE(X, ignBlends4) \
 CE_BL_SINCE(X, veBlends1) \
 CE_BL_SINCE(X, veBlends2) \
 CE_BL_SINCE(X, veBlends3) \
 CE_BL_SINCE(X, veBlends4) \
 CE_BL_SINCE(X, boostOpenLoopBlends1) \
 CE_BL_SINCE(X, boostOpenLoopBlends2) \
 CE_BL_SINCE(X, boostClosedLoopBlends1) \
 CE_BL_SINCE(X, boostClosedLoopBlends2) \
 CE_BL_SINCE(X, targetAfrBlends1) \
 CE_BL_SINCE(X, targetAfrBlends2)
#define CE_P2_BLEND_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_BLEND_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field */
#define CE_P2_BLEND_OCH(X)

/* the 14 instances, in rusEFI's order (X(name)) */
#define CE_BLEND_ALL(X) \
 X(ignBlends1) \
 X(ignBlends2) \
 X(ignBlends3) \
 X(ignBlends4) \
 X(veBlends1) \
 X(veBlends2) \
 X(veBlends3) \
 X(veBlends4) \
 X(boostOpenLoopBlends1) \
 X(boostOpenLoopBlends2) \
 X(boostClosedLoopBlends1) \
 X(boostClosedLoopBlends2) \
 X(targetAfrBlends1) \
 X(targetAfrBlends2)

#define CE_BLEND_COUNT 14
#define CE_BLEND_STRIDE 188   /* rusEFI sizeof(blend_table_s) */

struct ce_cfg;
struct ce_engine;
/* rusEFI's setLinearCurve(0, 100) as the blend bins (x0.1) and blend values (x0.5) store it: the
   defaults of every blend curve, page 4's included */
extern const p_s16 ce_blend_bins_default[8];
extern const p_u8 ce_blend_values_default[8];
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_blend_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_blend_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_blend_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_BLEND_H */
