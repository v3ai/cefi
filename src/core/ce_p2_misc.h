/* ce_p2_misc.h - tune page 2, area "instant rpm and miscellaneous": declarations.
 *
 * Page-2 bytes [7808, 7808 + 256) and output-channel bytes [496, 496 + 16) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_misc.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_MISC_H
#define CE_P2_MISC_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_MISC_OFF      7808
#define CE_P2_MISC_SIZE     256
#define CE_P2_MISC_BUDGET   224   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_MISC_OCH_OFF  496
#define CE_P2_MISC_OCH_SIZE 16

#define CE_P2_MISC_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */
#define CE_P2_MISC_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_MISC_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(vinNumber, 2)
#define CE_P2_MISC_SCALARS(X)
#define CE_P2_MISC_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_MISC_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
/* vinNumber: rusEFI vin_number_t, 17 characters, getVin() of a script; declared here by the Lua port, the
   CAN and console ports reuse it (one VIN field, rusEFI's) */
#define CE_P2_MISC_ARRAYS(X) \
 X(vinNumber, U08, 7808, 1, 17, "ASCII", "1", "0", "255", 0)
#define CE_P2_MISC_OCH(X)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_misc_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_misc_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_misc_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_MISC_H */
