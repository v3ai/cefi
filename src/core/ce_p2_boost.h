/* ce_p2_boost.h - tune page 2, area "boost": declarations.
 *
 * Page-2 bytes [6912, 6912 + 768) and output-channel bytes [448, 448 + 32) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_boost.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_BOOST_H
#define CE_P2_BOOST_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_BOOST_OFF      6912
#define CE_P2_BOOST_SIZE     768
#define CE_P2_BOOST_BUDGET   376   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_BOOST_OCH_OFF  448
#define CE_P2_BOOST_OCH_SIZE 32
#define CE_P2_BOOST_OCH2_OFF  1288   /* the channel block's extension (CE_OCH_SIZE 1536, docs/TUNE_LAYOUT.md) */
#define CE_P2_BOOST_OCH2_SIZE 72

#define CE_P2_BOOST_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(isBoostControlEnabled, 6912, 0, "disabled", "enabled", 9) \
 X(boostType, 6912, 1, "Open Loop", "Open + Closed Loop", 9)
#define CE_P2_BOOST_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_BOOST_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(cltBoostCorrBins, 9) \
 X(cltBoostCorr, 9) \
 X(iatBoostCorrBins, 9) \
 X(iatBoostCorr, 9) \
 X(cltBoostAdderBins, 9) \
 X(cltBoostAdder, 9) \
 X(iatBoostAdderBins, 9) \
 X(iatBoostAdder, 9) \
 X(boostPid_pFactor, 9) \
 X(boostPid_iFactor, 9) \
 X(boostPid_dFactor, 9) \
 X(boostControlMinRpm, 9) \
 X(boostControlMinMap, 9) \
 X(minimumBoostClosedLoopMap, 9) \
 X(boostOpenLoopLoadBins, 9) \
 X(boostClosedLoopLoadBins, 9) \
 X(boostPid_offset, 9) \
 X(boostPid_periodMs, 9) \
 X(boostPid_minValue, 9) \
 X(boostPid_maxValue, 9) \
 X(boostControlSafeDutyCycle, 9) \
 X(boostControlMinTps, 9) \
 X(boostRpmBins, 9) \
 X(boostTableOpenLoop, 9) \
 X(boostTableClosedLoop, 9) \
 X(gearBasedOpenLoopBoostAdder, 9) \
 X(boostOpenLoopYAxis, 9)
#define CE_P2_BOOST_SCALARS(X) \
 X(boostPid_pFactor, F32, 7076, "", "1", "-10000", "10000", 4, "") \
 X(boostPid_iFactor, F32, 7080, "", "1", "-10000", "10000", 4, "") \
 X(boostPid_dFactor, F32, 7084, "", "1", "-10000", "10000", 4, "") \
 X(boostControlMinRpm, U16, 7088, "", "1", "0", "25000", 0, "") \
 X(boostControlMinMap, U16, 7090, "", "1", "0", "650", 0, "") \
 X(minimumBoostClosedLoopMap, U16, 7092, "kPa", "1", "0", "650", 0, "") \
 X(boostPid_offset, S16, 7126, "", "1", "-1000", "1000", 0, "") \
 X(boostPid_periodMs, S16, 7128, "ms", "1", "0", "3000", 0, "") \
 X(boostPid_minValue, S16, 7130, "", "1", "-30000", "30000", 0, "") \
 X(boostPid_maxValue, S16, 7132, "", "1", "-30000", "30000", 0, "") \
 X(boostControlSafeDutyCycle, U08, 7134, "%", "1", "0", "100", 0, "") \
 X(boostControlMinTps, U08, 7135, "", "1", "0", "100", 0, "") \
 X(boostOpenLoopYAxis, U08, 7282, "", "", "", "", 0, CE_GPPWM_OPTS)
#define CE_P2_BOOST_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_BOOST_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_BOOST_ARRAYS(X) \
 X(cltBoostCorrBins, F32, 6916, 5, 1, "C", "1", "-100", "250", 2) \
 X(cltBoostCorr, F32, 6936, 5, 1, "ratio", "1", "0", "5", 2) \
 X(iatBoostCorrBins, F32, 6956, 5, 1, "C", "1", "-100", "250", 2) \
 X(iatBoostCorr, F32, 6976, 5, 1, "ratio", "1", "0", "5", 2) \
 X(cltBoostAdderBins, F32, 6996, 5, 1, "C", "1", "-100", "250", 2) \
 X(cltBoostAdder, F32, 7016, 5, 1, "", "1", "0", "5", 2) \
 X(iatBoostAdderBins, F32, 7036, 5, 1, "C", "1", "-100", "250", 2) \
 X(iatBoostAdder, F32, 7056, 5, 1, "", "1", "0", "5", 2) \
 X(boostOpenLoopLoadBins, U16, 7094, 8, 1, "", "1", "0", "650", 0) \
 X(boostClosedLoopLoadBins, U16, 7110, 8, 1, "", "1", "0", "650", 0) \
 X(boostRpmBins, U08, 7136, 8, 1, "RPM", "100", "0", "25000", 0) \
 X(boostTableOpenLoop, U08, 7144, 8, 8, "", "0.5", "0", "100", 1) \
 X(boostTableClosedLoop, U08, 7208, 8, 8, "", "2", "0", "510", 0) \
 X(gearBasedOpenLoopBoostAdder, S08, 7272, 10, 1, "%", "0.5", "-63", "63", 1)
/* rusEFI's scaled_channel reads: a scalar is raw * (float(div) / mul) (CE_F_), a table or curve value likewise (CE_S_), a bin
   is compared as value * (float(mul) / div) (CE_BM_); ce_tab.h */
#define CE_S_boostRpmBins 100.0f
#define CE_BM_boostRpmBins (1.0f / 100.0f)
#define CE_S_boostTableOpenLoop (1.0f / 2.0f)
#define CE_BM_boostTableOpenLoop 2.0f
#define CE_S_boostTableClosedLoop 2.0f
#define CE_BM_boostTableClosedLoop (1.0f / 2.0f)
#define CE_S_gearBasedOpenLoopBoostAdder (1.0f / 2.0f)
#define CE_BM_gearBasedOpenLoopBoostAdder 2.0f
/* boost_control_s (rusEFI output_channels / its state structs): published by ce_ignidle_out.h, zero while no one does */
#define CE_P2_BOOST_OCH(X) \
 X(boostControlTarget, S16, 1288, "kPa", "0.03333333", 1) \
 X(boostOutput, S16, 1290, "%", "0.01", 2) \
 X(openLoopPart, F32, 1292, "%", "1", 1) \
 X(luaTargetMult, F32, 1296, "", "1", 2) \
 X(luaOpenLoopAdd, F32, 1300, "%", "1", 1) \
 X(luaTargetAdd, S16, 1304, "%", "0.5", 1) \
 X(openLoopYAxis, S16, 1306, "", "0.1", 1) \
 X(boostControllerClosedLoopPart, S08, 1308, "%", "0.5", 1) \
 X(boostFlags, U16, 1310, "", "1", 0)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_boost_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_boost_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_boost_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_BOOST_H */
