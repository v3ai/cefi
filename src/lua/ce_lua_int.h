/* ce_lua_int.h - what the files of the Lua runtime share (universal C). Not for users of
 * the runtime: see ce_lua.h. */
#ifndef CE_LUA_INT_H
#define CE_LUA_INT_H

#include "lua.h"
#include "lauxlib.h"
#include "ce_lua.h"
#include "ce_lua_fmt.h"

P_BEGIN_DECLS

/* the runtime a Lua state belongs to (kept in the state's extra space) */
ce_lua *ce_lua_of(lua_State *L);

/* rusEFI: luaProtectedCall(), [tag:lua_protected_call]. Returns 1 on success, 0 after
   reporting the error through the host's warning callback. */
int ce_lua_pcall(ce_lua *rt, lua_CFunction cb, void *context, const char *what);

float ce_lua_random(ce_lua *rt);                 /* tinymt32, seeded as rusEFI */
void  ce_lua_rng_seed(ce_lua *rt, p_u32 seed);

p_u32 ce_lua_now(ce_lua *rt);                    /* host clock, 0 without one */

/* ce_lua_hooks.c: the global functions (lua_hooks.cpp, lua_hooks_util.cpp) */
void ce_lua_register_hooks(lua_State *L);
/* ce_lua_cls.c: Timer, Sensor, Biquad, Pid, IndustrialPid, SignalDebounce */
void ce_lua_register_classes(lua_State *L);

/* ce_lua_can.c: filters and the frame queue (can_filter.cpp, lua_can_rx.cpp) */
void ce_lua_can_reset(ce_lua *rt);
int  ce_lua_can_add_filter(ce_lua *rt, p_u32 id, p_u32 mask, int bus, int callback);
int  ce_lua_can_begin(ce_lua *rt);               /* oldest frame: prepare its callback on the job thread */

/* tune objects by name / index (script_impl.cpp); -1 = not found; names ignore case */
struct ce_cfg;
int   ce_lua_find_curve(const struct ce_cfg *c, const char *name);
int   ce_lua_find_table(const struct ce_cfg *c, const char *name);
int   ce_lua_find_setting(const struct ce_cfg *c, const char *name);
float ce_lua_setting(const struct ce_cfg *c, int idx);
float ce_lua_curve_value(const struct ce_cfg *c, int idx, float x);
float ce_lua_table_value(const struct ce_cfg *c, int idx, float x, float y);
/* rusEFI interpolateMsg() for the interpolate() binding; NaN on a degenerate input */
float ce_lua_interpolate(float x1, float y1, float x2, float y2, float x);

P_END_DECLS

#endif /* CE_LUA_INT_H */
