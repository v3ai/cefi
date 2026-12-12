/* ce_p2_ign2.h - tune page 2, area "ign2": declarations.
 * More ignition tables (extends ign): burst knock.
 *
 * Page-2 bytes [16896, 16896 + 1024) are reserved for this
 * area, with no output channels (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_ign2.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_IGN2_H
#define CE_P2_IGN2_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_IGN2_OFF      16896
#define CE_P2_IGN2_SIZE     1024
#define CE_P2_IGN2_BUDGET   328   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_IGN2_OCH_OFF  0
#define CE_P2_IGN2_OCH_SIZE 0
#define CE_P2_IGN2_OCH2_OFF  1088   /* the channel block's extension (CE_OCH_SIZE 1536, docs/TUNE_LAYOUT.md) */
#define CE_P2_IGN2_OCH2_SIZE 16

/* Burst knock (diag, tune revision 7): rusEFI's burst_knock_*.txt, read in place by ce_burst. The
   bins and the table are F32 as rusEFI stores them; the table is [tps rate][rpm]. */
#define CE_P2_IGN2_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(burstKnockEnabled, 16897, 0, "disabled", "enabled", 7)
#define CE_P2_IGN2_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_IGN2_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(burstKnockDecayTime, 7) X(burstKnockRpmBins, 7) X(burstKnockTpsRateBins, 7) X(burstKnockRetardTable, 7)
#define CE_P2_IGN2_SCALARS(X) \
 X(burstKnockDecayTime, U08, 16896, "s", "0.1", "0", "10", 1, "")
#define CE_P2_IGN2_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_IGN2_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(burstKnockDecayTime, 0.1f)
#define CE_P2_IGN2_ARRAYS(X) \
 X(burstKnockRpmBins, F32, 16900, 8, 1, "rpm", "1", "0", "15000", 0) \
 X(burstKnockTpsRateBins, F32, 16932, 8, 1, "%/s", "1", "0", "30000", 0) \
 X(burstKnockRetardTable, F32, 16964, 8, 8, "deg", "1", "0", "30", 1)
/* burst_knock_state_s: isBurstKnockActive (bit 0 of burstFlags), burstKnockRetard, burstKnockTpsRate; the
   extension of the channel block, after the knock's (ce_p2_knock.h) */
#define CE_P2_IGN2_OCH(X) \
 X(burstKnockRetard, F32, 1088, "deg", "1", 1) \
 X(burstKnockTpsRate, F32, 1092, "%/s", "1", 1) \
 X(burstFlags, U08, 1096, "", "1", 0)
#define CE_BURST_FL_ACTIVE 0x01u
#define CE_F_burstKnockDecayTime(c) ((float)(c)->burstKnockDecayTime * (1.0f / 10.0f))   /* seconds */

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_ign2_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_ign2_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_ign2_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_IGN2_H */
