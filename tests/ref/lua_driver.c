/* Runs rusEFI's gdi4-communication.lua (and gdi8-pressure-input.lua) under rusEFI's own Lua
   (ext/lua, 32-bit ints and floats as rusEFI builds it) with the calibrations given on the
   command line, prints each frame it transmits. C (scratch tool, not part of cefi). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lua.h"
#include "lauxlib.h"
#include "lualib.h"

static const char *names[] = { "mc33_hvolt", "mc33_i_boost", "mc33_i_peak", "mc33_i_hold",
    "mc33_t_min_boost", "mc33_t_max_boost", "mc33_t_peak_off", "mc33_t_peak_tot", "mc33_t_bypass",
    "mc33_t_hold_off", "mc33_t_hold_tot", "mc33_hpfp_i_peak", "mc33_hpfp_i_hold", 0 };
static double vals[16];

static int l_getCalibration(lua_State *L) {
    const char *n = luaL_checkstring(L, 1);
    int i;
    for (i = 0; names[i]; i++)
        if (!strcmp(names[i], n)) { lua_pushnumber(L, (lua_Number)vals[i]); return 1; }
    lua_pushnumber(L, 0);
    return 1;
}
static int l_txCan(lua_State *L) {
    int bus = (int)luaL_checkinteger(L, 1);
    long id = (long)luaL_checkinteger(L, 2);
    int ext = (int)luaL_checkinteger(L, 3);
    int i;
    luaL_checktype(L, 4, LUA_TTABLE);
    printf("tx bus %d id %lx ext %d:", bus, id, ext);
    for (i = 1; i <= 7; i++) {
        lua_rawgeti(L, 4, i);
        printf(" %02x", (unsigned)lua_tointeger(L, -1) & 0xFFu);
        lua_pop(L, 1);
    }
    printf("\n");
    return 0;
}
static int l_nop(lua_State *L) { (void)L; return 0; }
static int l_print(lua_State *L) { (void)L; return 0; }

int main(int argc, char **argv) {
    lua_State *L = luaL_newstate();
    int i, ticks = 12;
    if (argc < 15) { fprintf(stderr, "usage: script 13 calibrations [ticks]\n"); return 2; }
    for (i = 0; i < 13; i++) vals[i] = atof(argv[2 + i]);
    if (argc > 15) ticks = atoi(argv[15]);
    luaL_openlibs(L);
    lua_register(L, "getCalibration", l_getCalibration);
    lua_register(L, "txCan", l_txCan);
    lua_register(L, "canRxAdd", l_nop);
    lua_register(L, "setTickRate", l_nop);
    lua_register(L, "setLuaGauge", l_nop);
    lua_register(L, "print", l_print);
    lua_register(L, "arrayToString", l_nop);
    if (luaL_dofile(L, argv[1])) { fprintf(stderr, "%s\n", lua_tostring(L, -1)); return 1; }
    for (i = 0; i < ticks; i++) {
        lua_getglobal(L, "onTick");
        if (lua_pcall(L, 0, 0, 0)) { fprintf(stderr, "%s\n", lua_tostring(L, -1)); return 1; }
    }
    return 0;
}

float strtof_rusefi(const char *s, char **e);
float strtof_rusefi(const char *s, char **e) { return strtof(s, e); }
