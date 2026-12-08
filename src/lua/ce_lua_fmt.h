/* ce_lua_fmt.h - bounded formatting for the Lua runtime (see ce_lua_fmt.c). Every function
 * writes at most sz bytes including the NUL and returns the length stored. */
#ifndef CE_LUA_FMT_H
#define CE_LUA_FMT_H

#include <stddef.h>

int ce_lua_fmt_int(char *s, size_t sz, long v);
int ce_lua_fmt_num(char *s, size_t sz, float x);   /* printf("%.7f") */
int ce_lua_fmt_fixed(char *s, size_t sz, float x, int nd);   /* printf("%.*f", nd, x), nd 1..7 */
int ce_lua_fmt_ptr(char *s, size_t sz, const void *p);
int ce_lua_snprintf(char *s, size_t sz, const char *fmt, ...);

#endif
