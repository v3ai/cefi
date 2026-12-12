/* ce_p2_sys.h - tune page 2, area "system and demonstration": declarations.
 *
 * Page-2 bytes [8064, 8064 + 128) and output-channel bytes [0, 0 + 0) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_sys.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_SYS_H
#define CE_P2_SYS_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_SYS_OFF      8064
#define CE_P2_SYS_SIZE     128
#define CE_P2_SYS_BUDGET   128   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_SYS_OCH_OFF  0
#define CE_P2_SYS_OCH_SIZE 0

/* tune2_layout (offset 8190) never moves; bump CE_CFG2_LAYOUT (ce_cfg2.h) when a page-2
   field moves or changes meaning. The demo_* fields exercise every kind of page-2 field
   (scalar, list, 1-D and 2-D table) for the tests and the .ini; they have no effect on
   the engine and may be deleted once real page-2 fields cover the same cases. Stored
   tunes hold the demo values in bytes 8064-8091, so those bytes stay reserved after the
   demos are deleted: reusing them for a real field needs a CE_CFG2_LAYOUT bump. */
#define CE_P2_SYS_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */
#define CE_P2_SYS_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_SYS_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(tune2_rev, 1)
#define CE_P2_SYS_SCALARS(X) \
 X(demo_gain,       S16, 8064, "%",     "0.1",   "0",    "200",   1, "") \
 X(demo_mode,       U08, 8066, "",      "",      "",     "",      0, "\"off\", \"on\"") \
 X(tune2_rev,       U16, 8188, "",      "1",     "0",    "65535", 0, "") \
 X(tune2_layout,    U16, 8190, "",      "1",     "0",    "65535", 0, "")
#define CE_P2_SYS_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_SYS_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_SYS_ARRAYS(X) \
 X(demo_bins,       S16, 8068,   4,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(demo_tab,        U08, 8076,   4,  4, "%",   "1",     "0",    "100",   0)
#define CE_P2_SYS_OCH(X)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_sys_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_sys_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_sys_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_SYS_H */
