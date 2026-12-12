/* ce_cfg2.h - tune page 2: the second byte page of the tune (26624 bytes).
 *
 * Page 1 (ce_cfg.h) is full. Page 2 is declared the same way, with the same X-macros,
 * but its fields live in per-area headers (ce_p2_<area>.h), each owning a reserved byte
 * range of the page and a range of the output channels, so ports of different features
 * do not touch the same lines. The page-2 fields are members of the same ce_cfg struct as
 * the page-1 fields: engine code reads c->knock_x exactly like c->rev_limit. Offsets in
 * a page-2 field are relative to the start of page 2. See docs/TUNE_LAYOUT.md.
 */
#ifndef CE_CFG2_H
#define CE_CFG2_H

#include "port.h"
/* INC-BEGIN */
#include "ce_p2_knock.h"
#include "ce_p2_ign.h"
#include "ce_p2_idle.h"
#include "ce_p2_prot.h"
#include "ce_p2_sens.h"
#include "ce_p2_fuel2.h"
#include "ce_p2_boost.h"
#include "ce_p2_log.h"
#include "ce_p2_misc.h"
#include "ce_p2_sys.h"
#include "ce_p2_etb.h"
#include "ce_p2_can.h"
#include "ce_p2_candash.h"
#include "ce_p2_chips.h"
#include "ce_p2_lua.h"
#include "ce_p2_boards.h"
#include "ce_p2_gdi.h"
#include "ce_p2_vvt.h"
#include "ce_p2_ign2.h"
#include "ce_p2_idle2.h"
#include "ce_p2_boost2.h"
#include "ce_p2_spare.h"
#include "ce_p2_blend.h"
#include "ce_p2_accel.h"
#include "ce_p2_act.h"
#include "ce_p2_tcu.h"
#include "ce_p2_trigio.h"
#include "ce_p2_spare2.h"
/* INC-END */

P_BEGIN_DECLS

/* Size of page 2 in bytes. The stored record and the TunerStudio page are this long.
   It may grow later without invalidating a stored tune: a shorter stored page 2 is read
   with the rest zero (then ce_cfg_check decides), see ce_store.h. */
#define CE_PAGE2_SIZE 26624

/* The RAM budget for the decoded tune (docs/TUNE_LAYOUT.md, "RAM"): sizeof(ce_cfg), page-2
   members included, must stay at or below this. The tune exists once in RAM (the STM32F405
   keeps it in the CCM, as rusEFI does persistentState; rusEFI's is 17680 bytes); the
   TunerStudio pages and the flash records are encoded from it on the way (ce_tune.h). A field
   costs its declared bytes once. Per platform; the STM32F405 value is this one. A test checks it
   and build.sh links the firmware with the struct grown to this size; do not raise it
   without redoing that budget. */
#define CE_CFG_RAM_MAX 19456

/* Padding the struct may add beyond the declared bytes (the bit words round up to 4 bytes, the
   struct to its alignment): sizeof(ce_cfg) - declared must stay within it (test_gen). */
#define CE_CFG_PAD_ALLOW 16

/* Bump when a page-2 field moves or changes meaning (a field added in free space needs
   no bump: an older tune reads it as 0). A page 2 whose tune2_layout is not this is
   refused and replaced by the factory page 2; page 1 is kept. */
#define CE_CFG2_LAYOUT 1

/* the page-2 field lists of every area, in page order (generated chain) */
/* GEN-BEGIN (tools: merge/gen_cfg2.py) */
#define CE_CFG2_SCALARS(X) \
    CE_P2_KNOCK_SCALARS(X) CE_P2_IGN_SCALARS(X) CE_P2_IDLE_SCALARS(X) CE_P2_PROT_SCALARS(X) \
    CE_P2_SENS_SCALARS(X) CE_P2_FUEL2_SCALARS(X) CE_P2_BOOST_SCALARS(X) CE_P2_LOG_SCALARS(X) \
    CE_P2_MISC_SCALARS(X) CE_P2_SYS_SCALARS(X) CE_P2_ETB_SCALARS(X) CE_P2_CAN_SCALARS(X) \
    CE_P2_CANDASH_SCALARS(X) CE_P2_CHIPS_SCALARS(X) CE_P2_LUA_SCALARS(X) \
    CE_P2_BOARDS_SCALARS(X) CE_P2_GDI_SCALARS(X) CE_P2_VVT_SCALARS(X) CE_P2_IGN2_SCALARS(X) \
    CE_P2_IDLE2_SCALARS(X) CE_P2_BOOST2_SCALARS(X) CE_P2_SPARE_SCALARS(X) \
    CE_P2_BLEND_SCALARS(X) CE_P2_ACCEL_SCALARS(X) CE_P2_ACT_SCALARS(X) CE_P2_TCU_SCALARS(X) \
    CE_P2_TRIGIO_SCALARS(X) CE_P2_SPARE2_SCALARS(X)
#define CE_CFG2_ARRAYS(X) \
    CE_P2_KNOCK_ARRAYS(X) CE_P2_IGN_ARRAYS(X) CE_P2_IDLE_ARRAYS(X) CE_P2_PROT_ARRAYS(X) \
    CE_P2_SENS_ARRAYS(X) CE_P2_FUEL2_ARRAYS(X) CE_P2_BOOST_ARRAYS(X) CE_P2_LOG_ARRAYS(X) \
    CE_P2_MISC_ARRAYS(X) CE_P2_SYS_ARRAYS(X) CE_P2_ETB_ARRAYS(X) CE_P2_CAN_ARRAYS(X) \
    CE_P2_CANDASH_ARRAYS(X) CE_P2_CHIPS_ARRAYS(X) CE_P2_LUA_ARRAYS(X) CE_P2_BOARDS_ARRAYS(X) \
    CE_P2_GDI_ARRAYS(X) CE_P2_VVT_ARRAYS(X) CE_P2_IGN2_ARRAYS(X) CE_P2_IDLE2_ARRAYS(X) \
    CE_P2_BOOST2_ARRAYS(X) CE_P2_SPARE_ARRAYS(X) CE_P2_BLEND_ARRAYS(X) CE_P2_ACCEL_ARRAYS(X) \
    CE_P2_ACT_ARRAYS(X) CE_P2_TCU_ARRAYS(X) CE_P2_TRIGIO_ARRAYS(X) CE_P2_SPARE2_ARRAYS(X)
#define CE_CFG2_BITS(X) \
    CE_P2_KNOCK_BITS(X) CE_P2_IGN_BITS(X) CE_P2_IDLE_BITS(X) CE_P2_PROT_BITS(X) \
    CE_P2_SENS_BITS(X) CE_P2_FUEL2_BITS(X) CE_P2_BOOST_BITS(X) CE_P2_LOG_BITS(X) \
    CE_P2_MISC_BITS(X) CE_P2_SYS_BITS(X) CE_P2_ETB_BITS(X) CE_P2_CAN_BITS(X) \
    CE_P2_CANDASH_BITS(X) CE_P2_CHIPS_BITS(X) CE_P2_LUA_BITS(X) CE_P2_BOARDS_BITS(X) \
    CE_P2_GDI_BITS(X) CE_P2_VVT_BITS(X) CE_P2_IGN2_BITS(X) CE_P2_IDLE2_BITS(X) \
    CE_P2_BOOST2_BITS(X) CE_P2_SPARE_BITS(X) CE_P2_BLEND_BITS(X) CE_P2_ACCEL_BITS(X) \
    CE_P2_ACT_BITS(X) CE_P2_TCU_BITS(X) CE_P2_TRIGIO_BITS(X) CE_P2_SPARE2_BITS(X)
#define CE_CFG2_RESTART(X) \
    CE_P2_KNOCK_RESTART(X) CE_P2_IGN_RESTART(X) CE_P2_IDLE_RESTART(X) CE_P2_PROT_RESTART(X) \
    CE_P2_SENS_RESTART(X) CE_P2_FUEL2_RESTART(X) CE_P2_BOOST_RESTART(X) CE_P2_LOG_RESTART(X) \
    CE_P2_MISC_RESTART(X) CE_P2_SYS_RESTART(X) CE_P2_ETB_RESTART(X) CE_P2_CAN_RESTART(X) \
    CE_P2_CANDASH_RESTART(X) CE_P2_CHIPS_RESTART(X) CE_P2_LUA_RESTART(X) \
    CE_P2_BOARDS_RESTART(X) CE_P2_GDI_RESTART(X) CE_P2_VVT_RESTART(X) CE_P2_IGN2_RESTART(X) \
    CE_P2_IDLE2_RESTART(X) CE_P2_BOOST2_RESTART(X) CE_P2_SPARE_RESTART(X) \
    CE_P2_BLEND_RESTART(X) CE_P2_ACCEL_RESTART(X) CE_P2_ACT_RESTART(X) CE_P2_TCU_RESTART(X) \
    CE_P2_TRIGIO_RESTART(X) CE_P2_SPARE2_RESTART(X)
#define CE_CFG2_RESTART_BITS(X) \
    CE_P2_KNOCK_RESTART_BITS(X) CE_P2_IGN_RESTART_BITS(X) CE_P2_IDLE_RESTART_BITS(X) \
    CE_P2_PROT_RESTART_BITS(X) CE_P2_SENS_RESTART_BITS(X) CE_P2_FUEL2_RESTART_BITS(X) \
    CE_P2_BOOST_RESTART_BITS(X) CE_P2_LOG_RESTART_BITS(X) CE_P2_MISC_RESTART_BITS(X) \
    CE_P2_SYS_RESTART_BITS(X) CE_P2_ETB_RESTART_BITS(X) CE_P2_CAN_RESTART_BITS(X) \
    CE_P2_CANDASH_RESTART_BITS(X) CE_P2_CHIPS_RESTART_BITS(X) CE_P2_LUA_RESTART_BITS(X) \
    CE_P2_BOARDS_RESTART_BITS(X) CE_P2_GDI_RESTART_BITS(X) CE_P2_VVT_RESTART_BITS(X) \
    CE_P2_IGN2_RESTART_BITS(X) CE_P2_IDLE2_RESTART_BITS(X) CE_P2_BOOST2_RESTART_BITS(X) \
    CE_P2_SPARE_RESTART_BITS(X) CE_P2_BLEND_RESTART_BITS(X) CE_P2_ACCEL_RESTART_BITS(X) \
    CE_P2_ACT_RESTART_BITS(X) CE_P2_TCU_RESTART_BITS(X) CE_P2_TRIGIO_RESTART_BITS(X) \
    CE_P2_SPARE2_RESTART_BITS(X)
#define CE_CFG2_SINCE(X) \
    CE_P2_KNOCK_SINCE(X) CE_P2_IGN_SINCE(X) CE_P2_IDLE_SINCE(X) CE_P2_PROT_SINCE(X) \
    CE_P2_SENS_SINCE(X) CE_P2_FUEL2_SINCE(X) CE_P2_BOOST_SINCE(X) CE_P2_LOG_SINCE(X) \
    CE_P2_MISC_SINCE(X) CE_P2_SYS_SINCE(X) CE_P2_ETB_SINCE(X) CE_P2_CAN_SINCE(X) \
    CE_P2_CANDASH_SINCE(X) CE_P2_CHIPS_SINCE(X) CE_P2_LUA_SINCE(X) CE_P2_BOARDS_SINCE(X) \
    CE_P2_GDI_SINCE(X) CE_P2_VVT_SINCE(X) CE_P2_IGN2_SINCE(X) CE_P2_IDLE2_SINCE(X) \
    CE_P2_BOOST2_SINCE(X) CE_P2_SPARE_SINCE(X) CE_P2_BLEND_SINCE(X) CE_P2_ACCEL_SINCE(X) \
    CE_P2_ACT_SINCE(X) CE_P2_TCU_SINCE(X) CE_P2_TRIGIO_SINCE(X) CE_P2_SPARE2_SINCE(X)
#define CE_CFG2_F(X) \
    CE_P2_KNOCK_F(X) CE_P2_IGN_F(X) CE_P2_IDLE_F(X) CE_P2_PROT_F(X) CE_P2_SENS_F(X) \
    CE_P2_FUEL2_F(X) CE_P2_BOOST_F(X) CE_P2_LOG_F(X) CE_P2_MISC_F(X) CE_P2_SYS_F(X) \
    CE_P2_ETB_F(X) CE_P2_CAN_F(X) CE_P2_CANDASH_F(X) CE_P2_CHIPS_F(X) CE_P2_LUA_F(X) \
    CE_P2_BOARDS_F(X) CE_P2_GDI_F(X) CE_P2_VVT_F(X) CE_P2_IGN2_F(X) CE_P2_IDLE2_F(X) \
    CE_P2_BOOST2_F(X) CE_P2_SPARE_F(X) CE_P2_BLEND_F(X) CE_P2_ACCEL_F(X) CE_P2_ACT_F(X) \
    CE_P2_TCU_F(X) CE_P2_TRIGIO_F(X) CE_P2_SPARE2_F(X)
#define CE_P2_OCH(X) \
    CE_P2_KNOCK_OCH(X) CE_P2_IGN_OCH(X) CE_P2_IDLE_OCH(X) CE_P2_PROT_OCH(X) CE_P2_SENS_OCH(X) \
    CE_P2_FUEL2_OCH(X) CE_P2_BOOST_OCH(X) CE_P2_LOG_OCH(X) CE_P2_MISC_OCH(X) CE_P2_SYS_OCH(X) \
    CE_P2_ETB_OCH(X) CE_P2_CAN_OCH(X) CE_P2_CANDASH_OCH(X) CE_P2_CHIPS_OCH(X) CE_P2_LUA_OCH(X) \
    CE_P2_BOARDS_OCH(X) CE_P2_GDI_OCH(X) CE_P2_VVT_OCH(X) CE_P2_IGN2_OCH(X) CE_P2_IDLE2_OCH(X) \
    CE_P2_BOOST2_OCH(X) CE_P2_SPARE_OCH(X) CE_P2_BLEND_OCH(X) CE_P2_ACCEL_OCH(X) \
    CE_P2_ACT_OCH(X) CE_P2_TCU_OCH(X) CE_P2_TRIGIO_OCH(X) CE_P2_SPARE2_OCH(X)
/* GEN-END */

/* The areas, for the .ini generator, the layout tests and the docs. */
typedef struct ce_p2_area {
    const char *id;        /* "knock": field and dialog group name */
    const char *title;     /* dialog title */
    int off, size;         /* its bytes of page 2 */
    int och_off, och_size; /* its output channel bytes (0, 0: none) */
    int och2_off, och2_size; /* and its extension past 1024 (0, 0: none) */
    /* its fields in ce_cfg_fields: the scalars f_first..f_end-1 and the arrays a_first..a_end-1
       (the table lists every area's scalars, then every area's arrays, then its bits, in area order) */
    int f_first, f_end, a_first, a_end;
    /* its BIT fields in ce_cfg_fields: b_first..b_end-1 (after every area's arrays, in area order) */
    int b_first, b_end;
    /* the declared bytes (sum of element size x count) the area's fields may use: the RAM it
       may cost. Page 1's declared bytes plus every area's budget stay within CE_CFG_RAM_MAX
       (test_page2); raising one needs the RAM table of docs/TUNE_LAYOUT.md updated with it. */
    int budget;
} ce_p2_area;

#define CE_P2_NAREAS 28
extern const ce_p2_area ce_p2_areas[CE_P2_NAREAS];

P_END_DECLS

#endif /* CE_CFG2_H */
