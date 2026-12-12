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
#define CE_P2_VVT_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_VVT_OCH2_SIZE 0

#define CE_P2_VVT_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */
#define CE_P2_VVT_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_VVT_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(mapCamDetectionAnglePosition, 4) X(mapSyncThreshold, 4)
/* VVT_MAP_V_TWIN, the cam phase from the MAP signal (trigio, tune revision 4): the angle to compare the instant
   MAP at, and the rise that counts; they decide the engine's phase, so restart fields */
#define CE_P2_VVT_SCALARS(X) \
 X(mapCamDetectionAnglePosition, F32, 15872, "Deg", "1", "0", "360", 0, "") \
 X(mapSyncThreshold, U08, 15876, "kPa", "1", "0", "50", 0, "")
#define CE_P2_VVT_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(mapCamDetectionAnglePosition) X(mapSyncThreshold)
#define CE_P2_VVT_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_VVT_ARRAYS(X)
#define CE_P2_VVT_OCH(X)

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
