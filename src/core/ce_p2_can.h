/* ce_p2_can.h - tune page 2, area "can": declarations.
 * CAN core: buses and bit rates, OBD, CAN sensors, CAN VSS.
 *
 * Page-2 bytes [10240, 10240 + 768) and output-channel bytes [608, 608 + 64) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_can.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_CAN_H
#define CE_P2_CAN_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_CAN_OFF      10240
#define CE_P2_CAN_SIZE     768
#define CE_P2_CAN_BUDGET   56   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_CAN_OCH_OFF  608
#define CE_P2_CAN_OCH_SIZE 64
#define CE_P2_CAN_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_CAN_OCH2_SIZE 0

/* the two Lua CAN settings, at the end of the area (the CAN port places its own fields from the start) */
#define CE_P2_CAN_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(luaCanRxWorkaround, 11006, 0, "disable", "enable", 2) \
 X(enableExtendedCanBroadcast, 11007, 0, "no", "yes", 2)
#define CE_P2_CAN_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_CAN_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */
#define CE_P2_CAN_SCALARS(X)
#define CE_P2_CAN_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_CAN_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_CAN_ARRAYS(X)
#define CE_P2_CAN_OCH(X)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_can_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_can_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_can_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_CAN_H */
