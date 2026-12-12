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
#define CE_P2_ACCEL_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_ACCEL_OCH2_SIZE 0

#define CE_P2_ACCEL_SCALARS(X)
#define CE_P2_ACCEL_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */
#define CE_P2_ACCEL_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_ACCEL_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */
#define CE_P2_ACCEL_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_ACCEL_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_ACCEL_ARRAYS(X)
#define CE_P2_ACCEL_OCH(X)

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
