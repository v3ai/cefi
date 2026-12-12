/* ce_p2_fuel2.h - tune page 2, area "fuel 2: long-term trim, blends, second tables, injection timing": declarations.
 *
 * Page-2 bytes [5376, 5376 + 1536) and output-channel bytes [408, 408 + 40) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_fuel2.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_FUEL2_H
#define CE_P2_FUEL2_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_FUEL2_OFF      5376
#define CE_P2_FUEL2_SIZE     1536
#define CE_P2_FUEL2_BUDGET   1072   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_FUEL2_OCH_OFF  408   /* was 384 + 64: sens2 took the first 24 bytes (step 4b) */
#define CE_P2_FUEL2_OCH_SIZE 40
#define CE_P2_FUEL2_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_FUEL2_OCH2_SIZE 0

#define CE_P2_FUEL2_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(ltft_enabled, 5376, 0, "no", "yes", 10) \
 X(ltft_correctionEnabled, 5376, 1, "no", "yes", 10)
#define CE_P2_FUEL2_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_FUEL2_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(ltft_deadband, 10) \
 X(ltft_maxAdd, 10) \
 X(ltft_maxRemove, 10) \
 X(ltft_timeConstant1, 10) \
 X(ltft_timeConstant2, 10) \
 X(ltft_timeConstant3, 10) \
 X(ltft_timeConstant4, 10)
#define CE_P2_FUEL2_SCALARS(X) \
 X(ltft_deadband, U08, 5377, "%", "0.1", "0", "3", 1, "") \
 X(ltft_maxAdd, U08, 5378, "%", "0.1", "0", "25", 1, "") \
 X(ltft_maxRemove, U08, 5379, "%", "0.1", "0", "25", 1, "") \
 X(ltft_timeConstant1, U16, 5380, "sec", "0.1", "0.1", "3000", 1, "") \
 X(ltft_timeConstant2, U16, 5382, "sec", "0.1", "0.1", "3000", 1, "") \
 X(ltft_timeConstant3, U16, 5384, "sec", "0.1", "0.1", "3000", 1, "") \
 X(ltft_timeConstant4, U16, 5386, "sec", "0.1", "0.1", "3000", 1, "")
#define CE_P2_FUEL2_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_FUEL2_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(ltft_deadband, (1.0f / 10.0f)) \
 X(ltft_maxAdd, (1.0f / 10.0f)) \
 X(ltft_maxRemove, (1.0f / 10.0f)) \
 X(ltft_timeConstant1, (1.0f / 10.0f)) \
 X(ltft_timeConstant2, (1.0f / 10.0f)) \
 X(ltft_timeConstant3, (1.0f / 10.0f)) \
 X(ltft_timeConstant4, (1.0f / 10.0f))
#define CE_P2_FUEL2_ARRAYS(X)
#define CE_P2_FUEL2_OCH(X)

#define CE_F_ltft_deadband(c) ((float)(c)->ltft_deadband * (1.0f / 10.0f))
#define CE_F_ltft_maxAdd(c) ((float)(c)->ltft_maxAdd * (1.0f / 10.0f))
#define CE_F_ltft_maxRemove(c) ((float)(c)->ltft_maxRemove * (1.0f / 10.0f))
#define CE_F_ltft_timeConstant1(c) ((float)(c)->ltft_timeConstant1 * (1.0f / 10.0f))
#define CE_F_ltft_timeConstant2(c) ((float)(c)->ltft_timeConstant2 * (1.0f / 10.0f))
#define CE_F_ltft_timeConstant3(c) ((float)(c)->ltft_timeConstant3 * (1.0f / 10.0f))
#define CE_F_ltft_timeConstant4(c) ((float)(c)->ltft_timeConstant4 * (1.0f / 10.0f))

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_fuel2_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_fuel2_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_fuel2_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_FUEL2_H */
