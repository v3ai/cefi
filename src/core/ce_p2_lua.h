/* ce_p2_lua.h - tune page 2, area "lua": declarations.
 * Lua settings, script tables and curves (the script text is page 3).
 *
 * Page-2 bytes [12288, 12288 + 2304) and output-channel bytes [800, 800 + 64) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_lua.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_LUA_H
#define CE_P2_LUA_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_LUA_OFF      12288
#define CE_P2_LUA_SIZE     2304
#define CE_P2_LUA_BUDGET   1664   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_LUA_OCH_OFF  800
#define CE_P2_LUA_OCH_SIZE 64
#define CE_P2_LUA_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_LUA_OCH2_SIZE 0

#define CE_P2_LUA_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */
#define CE_P2_LUA_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
/* every field of the area is rusEFI's (name, type, shape, limits), except the layout's alignment; revision 2 */
#define CE_P2_LUA_SINCE(X) \
 X(scriptSetting, 2) X(scriptSettingName, 2) X(scriptCurve1Bins, 2) X(scriptCurve1, 2) \
 X(scriptCurve2Bins, 2) X(scriptCurve2, 2) X(scriptCurve3Bins, 2) X(scriptCurve3, 2) \
 X(scriptCurve4Bins, 2) X(scriptCurve4, 2) X(scriptCurve5Bins, 2) X(scriptCurve5, 2) \
 X(scriptCurve6Bins, 2) X(scriptCurve6, 2) X(scriptCurveName, 2) \
 X(scriptTable1, 2) X(scriptTable2, 2) X(scriptTable3, 2) X(scriptTable4, 2) \
 X(scriptTable1LoadBins, 2) X(scriptTable1RpmBins, 2) X(scriptTable2LoadBins, 2) \
 X(scriptTable2RpmBins, 2) X(scriptTable3LoadBins, 2) X(scriptTable3RpmBins, 2) \
 X(scriptTable4LoadBins, 2) X(scriptTable4RpmBins, 2) X(scriptTableName, 2) \
 X(engineShutDownPeriod, 2) X(luaOutputPins, 2) X(luaDigitalInputPins, 2) \
 X(luaDigitalInputPinModes, 2)
#define CE_P2_LUA_SCALARS(X) \
 X(engineShutDownPeriod, F32, 13620, "sec", "1", "0", "10", 1, "")
/* the pins are the board's output numbers (0 none, 1..32); the digital inputs 1..3 are the engine's
   AC, clutch and nitrous switches. Pins and modes change the hardware: restart fields. */
#define CE_P2_LUA_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(luaOutputPins) X(luaDigitalInputPins) X(luaDigitalInputPinModes)
#define CE_P2_LUA_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
/* rusEFI's names for the names (gppwm_note_t, 16 bytes, zero-terminated unless full) use units "ASCII": the .ini
   writes them as strings (scriptSettingName1 ..), the tune holds them as bytes */
#define CE_P2_LUA_ARRAYS(X) \
 X(scriptSetting, F32, 12288, 8, 1, "", "1", "-18000", "18000", 2) \
 X(scriptCurve1Bins, F32, 12320, 16, 1, "x", "1", "-10000", "10000", 3) \
 X(scriptCurve1, F32, 12384, 16, 1, "y", "1", "-10000", "10000", 3) \
 X(scriptCurve2Bins, F32, 12448, 16, 1, "x", "1", "-10000", "10000", 3) \
 X(scriptCurve2, F32, 12512, 16, 1, "y", "1", "-10000", "10000", 3) \
 X(scriptCurve3Bins, F32, 12576, 8, 1, "x", "1", "-10000", "10000", 3) \
 X(scriptCurve3, F32, 12608, 8, 1, "y", "1", "-10000", "10000", 3) \
 X(scriptCurve4Bins, F32, 12640, 8, 1, "x", "1", "-10000", "10000", 3) \
 X(scriptCurve4, F32, 12672, 8, 1, "y", "1", "-10000", "10000", 3) \
 X(scriptCurve5Bins, F32, 12704, 8, 1, "x", "1", "-10000", "10000", 3) \
 X(scriptCurve5, F32, 12736, 8, 1, "y", "1", "-10000", "10000", 3) \
 X(scriptCurve6Bins, F32, 12768, 8, 1, "x", "1", "-10000", "10000", 3) \
 X(scriptCurve6, F32, 12800, 8, 1, "y", "1", "-10000", "10000", 3) \
 X(scriptTable1, F32, 12832, 8, 8, "value", "1", "-100000", "100000", 2) \
 X(scriptTable2, F32, 13088, 8, 8, "value", "1", "-100000", "100000", 2) \
 X(scriptTable3, U08, 13344, 8, 8, "value", "1", "0", "255", 0) \
 X(scriptTable4, U08, 13408, 8, 10, "value", "1", "0", "255", 0) \
 X(scriptTable1LoadBins, S16, 13488, 8, 1, "L", "1", "-32000", "32000", 0) \
 X(scriptTable1RpmBins, S16, 13504, 8, 1, "RPM", "1", "-32000", "32000", 0) \
 X(scriptTable2LoadBins, S16, 13520, 8, 1, "L", "1", "-32000", "32000", 0) \
 X(scriptTable2RpmBins, S16, 13536, 8, 1, "RPM", "1", "-32000", "32000", 0) \
 X(scriptTable3LoadBins, S16, 13552, 8, 1, "L", "1", "-32000", "32000", 0) \
 X(scriptTable3RpmBins, S16, 13568, 8, 1, "RPM", "1", "-32000", "32000", 0) \
 X(scriptTable4LoadBins, S16, 13584, 8, 1, "L", "1", "-32000", "32000", 0) \
 X(scriptTable4RpmBins, S16, 13600, 10, 1, "RPM", "1", "-32000", "32000", 0) \
 X(luaOutputPins, U16, 13624, 8, 1, "", "1", "0", "32", 0) \
 X(luaDigitalInputPins, U16, 13640, 8, 1, "", "1", "0", "32", 0) \
 X(luaDigitalInputPinModes, U08, 13656, 8, 1, "", "1", "0", "3", 0) \
 X(scriptSettingName, U08, 13664, 8, 16, "ASCII", "1", "0", "255", 0) \
 X(scriptCurveName, U08, 13792, 6, 16, "ASCII", "1", "0", "255", 0) \
 X(scriptTableName, U08, 13888, 4, 16, "ASCII", "1", "0", "255", 0)
/* The Lua runtime's channels (rusEFI output_channels.txt: luaInvocationCounter, luaLastCycleDuration,
   luaGauges, the dash bits; luaMemoryUsed is rusEFI's debug i1 for Lua, here a channel; the maximum
   cycle, the state and the CAN drop counts are cefi's). Written from ce_engine.lua (below). */
#define CE_P2_LUA_OCH(X) \
 X(luaInvocationCounter, U32, 800, "count", "1", 0) \
 X(luaLastCycleDuration, U32, 804, "us", "1", 0) \
 X(luaMaxCycleDuration, U32, 808, "us", "1", 0) \
 X(luaMemoryUsed, U32, 812, "B", "1", 0) \
 X(luaGauge1, S32, 816, "", "0.001", 3) \
 X(luaGauge2, S32, 820, "", "0.001", 3) \
 X(luaGauge3, S32, 824, "", "0.001", 3) \
 X(luaGauge4, S32, 828, "", "0.001", 3) \
 X(luaGauge5, S32, 832, "", "0.001", 3) \
 X(luaGauge6, S32, 836, "", "0.001", 3) \
 X(luaGauge7, S32, 840, "", "0.001", 3) \
 X(luaGauge8, S32, 844, "", "0.001", 3) \
 X(luaState, U08, 848, "", "1", 0) \
 X(luaDash, U08, 849, "", "1", 0) \
 X(luaCanTxDropped, U16, 850, "count", "1", 0) \
 X(luaCanRxDropped, U16, 852, "count", "1", 0)

/* what the Lua runtime publishes for the channels: the platform points ce_engine.lua at it (0: no
   Lua). luaState: 0 no script, 1 running, 2 failed to start. luaDash: bit k is setDashLight(k). */
typedef struct ce_lua_stat {
    p_u32 invocations, last_us, max_us, mem_used;
    p_s32 gauge_milli[8];
    p_u8 state, dash;
    p_u16 tx_dropped, rx_dropped;
} ce_lua_stat;

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_lua_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_lua_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_lua_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_LUA_H */
