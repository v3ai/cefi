/* ce_cfg2.c - tune page 2: the area table and the hooks every area provides. */
#include "ce_cfg.h"
#include "ce_engine.h"

/* The field-table range of each area. ce_cfg_fields lists page 1, then every area's scalars,
   then every area's arrays (both in area order), so an area has one run of each: the counts
   are added up here, by the preprocessor, for the static initialiser. */
/* RANGES-BEGIN */
#define CE_X_NS(name, type, off, u, sc, lo, hi, dg, opts) + 1
#define CE_X_NA(name, type, off, rows, cols, u, sc, lo, hi, dg) + 1
#define CE_X_NB(name, byte, bit, off, on, since) + 1
#define CE_NS(A) (0 CE_P2_##A##_SCALARS(CE_X_NS))
#define CE_NA(A) (0 CE_P2_##A##_ARRAYS(CE_X_NA))
#define CE_NB(A) (0 CE_P2_##A##_BITS(CE_X_NB))
#define CE_FS0 (0 CE_CFG_SCALARS(CE_X_NS) CE_CFG_ARRAYS(CE_X_NA))
#define CE_FS1 (CE_FS0 + CE_NS(KNOCK))
#define CE_FS2 (CE_FS1 + CE_NS(IGN))
#define CE_FS3 (CE_FS2 + CE_NS(IDLE))
#define CE_FS4 (CE_FS3 + CE_NS(PROT))
#define CE_FS5 (CE_FS4 + CE_NS(SENS))
#define CE_FS6 (CE_FS5 + CE_NS(FUEL2))
#define CE_FS7 (CE_FS6 + CE_NS(BOOST))
#define CE_FS8 (CE_FS7 + CE_NS(LOG))
#define CE_FS9 (CE_FS8 + CE_NS(MISC))
#define CE_FS10 (CE_FS9 + CE_NS(SYS))
#define CE_FS11 (CE_FS10 + CE_NS(ETB))
#define CE_FS12 (CE_FS11 + CE_NS(CAN))
#define CE_FS13 (CE_FS12 + CE_NS(CANDASH))
#define CE_FS14 (CE_FS13 + CE_NS(CHIPS))
#define CE_FS15 (CE_FS14 + CE_NS(LUA))
#define CE_FS16 (CE_FS15 + CE_NS(BOARDS))
#define CE_FS17 (CE_FS16 + CE_NS(GDI))
#define CE_FS18 (CE_FS17 + CE_NS(VVT))
#define CE_FS19 (CE_FS18 + CE_NS(IGN2))
#define CE_FS20 (CE_FS19 + CE_NS(IDLE2))
#define CE_FS21 (CE_FS20 + CE_NS(BOOST2))
#define CE_FS22 (CE_FS21 + CE_NS(SPARE))
#define CE_FS23 (CE_FS22 + CE_NS(BLEND))
#define CE_FS24 (CE_FS23 + CE_NS(ACCEL))
#define CE_FS25 (CE_FS24 + CE_NS(ACT))
#define CE_FS26 (CE_FS25 + CE_NS(TCU))
#define CE_FS27 (CE_FS26 + CE_NS(TRIGIO))
#define CE_FS28 (CE_FS27 + CE_NS(SPARE2))
#define CE_FA0 CE_FS28
#define CE_FA1 (CE_FA0 + CE_NA(KNOCK))
#define CE_FA2 (CE_FA1 + CE_NA(IGN))
#define CE_FA3 (CE_FA2 + CE_NA(IDLE))
#define CE_FA4 (CE_FA3 + CE_NA(PROT))
#define CE_FA5 (CE_FA4 + CE_NA(SENS))
#define CE_FA6 (CE_FA5 + CE_NA(FUEL2))
#define CE_FA7 (CE_FA6 + CE_NA(BOOST))
#define CE_FA8 (CE_FA7 + CE_NA(LOG))
#define CE_FA9 (CE_FA8 + CE_NA(MISC))
#define CE_FA10 (CE_FA9 + CE_NA(SYS))
#define CE_FA11 (CE_FA10 + CE_NA(ETB))
#define CE_FA12 (CE_FA11 + CE_NA(CAN))
#define CE_FA13 (CE_FA12 + CE_NA(CANDASH))
#define CE_FA14 (CE_FA13 + CE_NA(CHIPS))
#define CE_FA15 (CE_FA14 + CE_NA(LUA))
#define CE_FA16 (CE_FA15 + CE_NA(BOARDS))
#define CE_FA17 (CE_FA16 + CE_NA(GDI))
#define CE_FA18 (CE_FA17 + CE_NA(VVT))
#define CE_FA19 (CE_FA18 + CE_NA(IGN2))
#define CE_FA20 (CE_FA19 + CE_NA(IDLE2))
#define CE_FA21 (CE_FA20 + CE_NA(BOOST2))
#define CE_FA22 (CE_FA21 + CE_NA(SPARE))
#define CE_FA23 (CE_FA22 + CE_NA(BLEND))
#define CE_FA24 (CE_FA23 + CE_NA(ACCEL))
#define CE_FA25 (CE_FA24 + CE_NA(ACT))
#define CE_FA26 (CE_FA25 + CE_NA(TCU))
#define CE_FA27 (CE_FA26 + CE_NA(TRIGIO))
#define CE_FA28 (CE_FA27 + CE_NA(SPARE2))
#define CE_FB0 CE_FA28
#define CE_FB1 (CE_FB0 + CE_NB(KNOCK))
#define CE_FB2 (CE_FB1 + CE_NB(IGN))
#define CE_FB3 (CE_FB2 + CE_NB(IDLE))
#define CE_FB4 (CE_FB3 + CE_NB(PROT))
#define CE_FB5 (CE_FB4 + CE_NB(SENS))
#define CE_FB6 (CE_FB5 + CE_NB(FUEL2))
#define CE_FB7 (CE_FB6 + CE_NB(BOOST))
#define CE_FB8 (CE_FB7 + CE_NB(LOG))
#define CE_FB9 (CE_FB8 + CE_NB(MISC))
#define CE_FB10 (CE_FB9 + CE_NB(SYS))
#define CE_FB11 (CE_FB10 + CE_NB(ETB))
#define CE_FB12 (CE_FB11 + CE_NB(CAN))
#define CE_FB13 (CE_FB12 + CE_NB(CANDASH))
#define CE_FB14 (CE_FB13 + CE_NB(CHIPS))
#define CE_FB15 (CE_FB14 + CE_NB(LUA))
#define CE_FB16 (CE_FB15 + CE_NB(BOARDS))
#define CE_FB17 (CE_FB16 + CE_NB(GDI))
#define CE_FB18 (CE_FB17 + CE_NB(VVT))
#define CE_FB19 (CE_FB18 + CE_NB(IGN2))
#define CE_FB20 (CE_FB19 + CE_NB(IDLE2))
#define CE_FB21 (CE_FB20 + CE_NB(BOOST2))
#define CE_FB22 (CE_FB21 + CE_NB(SPARE))
#define CE_FB23 (CE_FB22 + CE_NB(BLEND))
#define CE_FB24 (CE_FB23 + CE_NB(ACCEL))
#define CE_FB25 (CE_FB24 + CE_NB(ACT))
#define CE_FB26 (CE_FB25 + CE_NB(TCU))
#define CE_FB27 (CE_FB26 + CE_NB(TRIGIO))
#define CE_FB28 (CE_FB27 + CE_NB(SPARE2))
#define CE_FSN0 CE_FS1
#define CE_FSN1 CE_FS2
#define CE_FSN2 CE_FS3
#define CE_FSN3 CE_FS4
#define CE_FSN4 CE_FS5
#define CE_FSN5 CE_FS6
#define CE_FSN6 CE_FS7
#define CE_FSN7 CE_FS8
#define CE_FSN8 CE_FS9
#define CE_FSN9 CE_FS10
#define CE_FSN10 CE_FS11
#define CE_FSN11 CE_FS12
#define CE_FSN12 CE_FS13
#define CE_FSN13 CE_FS14
#define CE_FSN14 CE_FS15
#define CE_FSN15 CE_FS16
#define CE_FSN16 CE_FS17
#define CE_FSN17 CE_FS18
#define CE_FSN18 CE_FS19
#define CE_FSN19 CE_FS20
#define CE_FSN20 CE_FS21
#define CE_FSN21 CE_FS22
#define CE_FSN22 CE_FS23
#define CE_FSN23 CE_FS24
#define CE_FSN24 CE_FS25
#define CE_FSN25 CE_FS26
#define CE_FSN26 CE_FS27
#define CE_FSN27 CE_FS28
#define CE_FAN0 CE_FA1
#define CE_FAN1 CE_FA2
#define CE_FAN2 CE_FA3
#define CE_FAN3 CE_FA4
#define CE_FAN4 CE_FA5
#define CE_FAN5 CE_FA6
#define CE_FAN6 CE_FA7
#define CE_FAN7 CE_FA8
#define CE_FAN8 CE_FA9
#define CE_FAN9 CE_FA10
#define CE_FAN10 CE_FA11
#define CE_FAN11 CE_FA12
#define CE_FAN12 CE_FA13
#define CE_FAN13 CE_FA14
#define CE_FAN14 CE_FA15
#define CE_FAN15 CE_FA16
#define CE_FAN16 CE_FA17
#define CE_FAN17 CE_FA18
#define CE_FAN18 CE_FA19
#define CE_FAN19 CE_FA20
#define CE_FAN20 CE_FA21
#define CE_FAN21 CE_FA22
#define CE_FAN22 CE_FA23
#define CE_FAN23 CE_FA24
#define CE_FAN24 CE_FA25
#define CE_FAN25 CE_FA26
#define CE_FAN26 CE_FA27
#define CE_FAN27 CE_FA28
#define CE_FBN0 CE_FB1
#define CE_FBN1 CE_FB2
#define CE_FBN2 CE_FB3
#define CE_FBN3 CE_FB4
#define CE_FBN4 CE_FB5
#define CE_FBN5 CE_FB6
#define CE_FBN6 CE_FB7
#define CE_FBN7 CE_FB8
#define CE_FBN8 CE_FB9
#define CE_FBN9 CE_FB10
#define CE_FBN10 CE_FB11
#define CE_FBN11 CE_FB12
#define CE_FBN12 CE_FB13
#define CE_FBN13 CE_FB14
#define CE_FBN14 CE_FB15
#define CE_FBN15 CE_FB16
#define CE_FBN16 CE_FB17
#define CE_FBN17 CE_FB18
#define CE_FBN18 CE_FB19
#define CE_FBN19 CE_FB20
#define CE_FBN20 CE_FB21
#define CE_FBN21 CE_FB22
#define CE_FBN22 CE_FB23
#define CE_FBN23 CE_FB24
#define CE_FBN24 CE_FB25
#define CE_FBN25 CE_FB26
#define CE_FBN26 CE_FB27
#define CE_FBN27 CE_FB28

#define AREA(k, id, title, N) \
    { id, title, CE_P2_##N##_OFF, CE_P2_##N##_SIZE, CE_P2_##N##_OCH_OFF, CE_P2_##N##_OCH_SIZE, \
      CE_P2_##N##_OCH2_OFF, CE_P2_##N##_OCH2_SIZE, \
      CE_FS##k, CE_FSN##k, CE_FA##k, CE_FAN##k, CE_FB##k, CE_FBN##k, CE_P2_##N##_BUDGET }

const ce_p2_area ce_p2_areas[CE_P2_NAREAS] = {
    AREA(0, "knock", "Knock (page 2)", KNOCK),
    AREA(1, "ign", "Ignition (page 2)", IGN),
    AREA(2, "idle", "Idle (page 2)", IDLE),
    AREA(3, "prot", "Protections (page 2)", PROT),
    AREA(4, "sens", "Sensors (page 2)", SENS),
    AREA(5, "fuel2", "Fuel 2 (page 2)", FUEL2),
    AREA(6, "boost", "Boost (page 2)", BOOST),
    AREA(7, "log", "Tooth and composite logger (page 2)", LOG),
    AREA(8, "misc", "Instant rpm and miscellaneous (page 2)", MISC),
    AREA(9, "sys", "Page 2 system", SYS),
    AREA(10, "etb", "Electronic throttle (page 2)", ETB),
    AREA(11, "can", "CAN core (page 2)", CAN),
    AREA(12, "candash", "CAN dashes and devices (page 2)", CANDASH),
    AREA(13, "chips", "Smart driver chips (page 2)", CHIPS),
    AREA(14, "lua", "Lua settings, tables and curves (page 2)", LUA),
    AREA(15, "boards", "Board and engine preset pins (page 2)", BOARDS),
    AREA(16, "gdi", "GDI and high-pressure pump (page 2)", GDI),
    AREA(17, "vvt", "VVT per cam (page 2)", VVT),
    AREA(18, "ign2", "More ignition tables (page 2)", IGN2),
    AREA(19, "idle2", "More idle tables (page 2)", IDLE2),
    AREA(20, "boost2", "More boost tables (page 2)", BOOST2),
    AREA(21, "spare", "Page 2 headroom", SPARE),
    AREA(22, "blend", "Blend tables (page 2)", BLEND),
    AREA(23, "accel", "Transient fuel (page 2)", ACCEL),
    AREA(24, "act", "Actuators (page 2)", ACT),
    AREA(25, "tcu", "Transmission control (page 2)", TCU),
    AREA(26, "trigio", "Trigger I/O (page 2)", TRIGIO),
    AREA(27, "spare2", "Page 2 reserve", SPARE2)
};
/* RANGES-END */

/* every area's factory settings (c is already zeroed) */
void ce_cfg2_defaults(ce_cfg *c)
{
/* DEFAULTS-BEGIN */
    ce_p2_knock_defaults(c);
    ce_p2_ign_defaults(c);
    ce_p2_idle_defaults(c);
    ce_p2_prot_defaults(c);
    ce_p2_sens_defaults(c);
    ce_p2_fuel2_defaults(c);
    ce_p2_boost_defaults(c);
    ce_p2_log_defaults(c);
    ce_p2_misc_defaults(c);
    ce_p2_sys_defaults(c);
    ce_p2_etb_defaults(c);
    ce_p2_can_defaults(c);
    ce_p2_candash_defaults(c);
    ce_p2_chips_defaults(c);
    ce_p2_lua_defaults(c);
    ce_p2_boards_defaults(c);
    ce_p2_gdi_defaults(c);
    ce_p2_vvt_defaults(c);
    ce_p2_ign2_defaults(c);
    ce_p2_idle2_defaults(c);
    ce_p2_boost2_defaults(c);
    ce_p2_spare_defaults(c);
    ce_p2_blend_defaults(c);
    ce_p2_accel_defaults(c);
    ce_p2_act_defaults(c);
    ce_p2_tcu_defaults(c);
    ce_p2_trigio_defaults(c);
    ce_p2_spare2_defaults(c);
/* DEFAULTS-END */
}

/* the first area's complaint, or NULL (every field's range is checked first, in
   ce_cfg_check) */
const char *ce_cfg2_check(const ce_cfg *c)
{
    const char *w;

#define CHECK_AREA(f) w = f(c); if (w != 0) return w
/* CHECK-BEGIN */
    CHECK_AREA(ce_p2_knock_check);
    CHECK_AREA(ce_p2_ign_check);
    CHECK_AREA(ce_p2_idle_check);
    CHECK_AREA(ce_p2_prot_check);
    CHECK_AREA(ce_p2_sens_check);
    CHECK_AREA(ce_p2_fuel2_check);
    CHECK_AREA(ce_p2_boost_check);
    CHECK_AREA(ce_p2_log_check);
    CHECK_AREA(ce_p2_misc_check);
    CHECK_AREA(ce_p2_sys_check);
    CHECK_AREA(ce_p2_etb_check);
    CHECK_AREA(ce_p2_can_check);
    CHECK_AREA(ce_p2_candash_check);
    CHECK_AREA(ce_p2_chips_check);
    CHECK_AREA(ce_p2_lua_check);
    CHECK_AREA(ce_p2_boards_check);
    CHECK_AREA(ce_p2_gdi_check);
    CHECK_AREA(ce_p2_vvt_check);
    CHECK_AREA(ce_p2_ign2_check);
    CHECK_AREA(ce_p2_idle2_check);
    CHECK_AREA(ce_p2_boost2_check);
    CHECK_AREA(ce_p2_spare_check);
    CHECK_AREA(ce_p2_blend_check);
    CHECK_AREA(ce_p2_accel_check);
    CHECK_AREA(ce_p2_act_check);
    CHECK_AREA(ce_p2_tcu_check);
    CHECK_AREA(ce_p2_trigio_check);
    CHECK_AREA(ce_p2_spare2_check);
/* CHECK-END */
#undef CHECK_AREA
    return 0;
}

/* every area's output channels (b is already zeroed) */
void ce_cfg2_och(const ce_engine *e, unsigned char *b)
{
/* OCH-BEGIN */
    ce_p2_knock_och(e, b);
    ce_p2_ign_och(e, b);
    ce_p2_idle_och(e, b);
    ce_p2_prot_och(e, b);
    ce_p2_sens_och(e, b);
    ce_p2_fuel2_och(e, b);
    ce_p2_boost_och(e, b);
    ce_p2_log_och(e, b);
    ce_p2_misc_och(e, b);
    ce_p2_sys_och(e, b);
    ce_p2_etb_och(e, b);
    ce_p2_can_och(e, b);
    ce_p2_candash_och(e, b);
    ce_p2_chips_och(e, b);
    ce_p2_lua_och(e, b);
    ce_p2_boards_och(e, b);
    ce_p2_gdi_och(e, b);
    ce_p2_vvt_och(e, b);
    ce_p2_ign2_och(e, b);
    ce_p2_idle2_och(e, b);
    ce_p2_boost2_och(e, b);
    ce_p2_spare_och(e, b);
    ce_p2_blend_och(e, b);
    ce_p2_accel_och(e, b);
    ce_p2_act_och(e, b);
    ce_p2_tcu_och(e, b);
    ce_p2_trigio_och(e, b);
    ce_p2_spare2_och(e, b);
/* OCH-END */
}
