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
 X(misfireDetectionEnabled, 3328, 0, "disabled", "enabled", 7)
#define CE_P2_PROT_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_PROT_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(misfireConsecutiveCount, 7) X(misfireWindowFirings, 7) X(misfireCountThreshold, 7) X(misfireSettleCycles, 7) \
 X(misfireK, 7) X(misfireWindowStart, 7) X(misfireWindowEnd, 7) X(misfireEmaAlphaDecel, 7) \
 X(misfireEmaAlphaAccel, 7) X(misfireWobbleAlphaRise, 7) X(misfireWobbleAlphaFall, 7)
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
 X(misfireWobbleAlphaFall, F32, 3360, "", "1", "0.001", "1", 3, "")
#define CE_P2_PROT_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_PROT_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_PROT_ARRAYS(X)
/* misfire_detection_state_s (rusEFI output_channels): the two bits and the count, five times in microseconds
   as floats; the channel block's extension */
#define CE_P2_PROT_OCH(X) \
 X(misfireFlags, U08, 1104, "", "1", 0) \
 X(misfireTotalCount, U32, 1108, "events", "1", 0) \
 X(misfireEmaUs, F32, 1112, "ms", "0.001", 3) \
 X(misfireLastSegUs, F32, 1116, "ms", "0.001", 3) \
 X(misfireThreshUs, F32, 1120, "ms", "0.001", 3) \
 X(misfireWobbleUs, F32, 1124, "ms", "0.001", 3) \
 X(misfireWobbleThreshUs, F32, 1128, "ms", "0.001", 3)
#define CE_MISFIRE_FL_ACTIVE  0x01u
#define CE_MISFIRE_FL_LATCHED 0x02u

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
