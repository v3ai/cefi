/* ce_lua_can.c - CAN receive filters and the frame queue for scripts (universal C).
 * Translated from rusEFI firmware/controllers/lua/can_filter.cpp, can_filter.h and
 * lua_can_rx.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Deviations: the two ChibiOS mailboxes (free buffers, filled buffers) became one ring in
 * the runtime; ce_lua_can_rx() must be called from the main loop (or with the receive
 * interrupt masked), where rusEFI locks. The data table is built with lua_createtable;
 * rusEFI calls an internal variant without the GC check (lua_createtable_noGC, which
 * needs Lua's private headers). */
#include <stdio.h>
#include <string.h>
#include "ce_cfg.h"
#include "ce_lua.h"
#include "ce_lua_int.h"

void ce_lua_can_reset(ce_lua *rt)
{
    /* "Clear all lua filters - reloading the script will reinit them" */
    rt->nfilter = 0;
    rt->rx_head = 0;
    rt->rx_count = 0;
}

int ce_lua_can_add_filter(ce_lua *rt, p_u32 id, p_u32 mask, int bus, int callback)
{
    ce_lua_filter *f;
    char b[80];

    if (rt->nfilter >= CE_LUA_MAXFILTER)
        return 0;                       /* rusEFI: criticalError("Too many Lua CAN RX filters") */
    f = &rt->filter[rt->nfilter++];
    f->id = id;
    f->mask = mask;
    f->bus = bus;
    f->callback = callback;
    if (rt->host.print != NULL) {
        ce_lua_snprintf(b, sizeof b, "Added Lua CAN RX filter id 0x%x mask 0x%x with%s custom function",
                (unsigned)id, (unsigned)mask, callback == CE_LUA_NO_CALLBACK ? "out" : "");
        rt->host.print(rt->host.ctx, b);
    }
    return 1;
}

static const ce_lua_filter *filter_for(const ce_lua *rt, int bus, p_u32 id)
{
    int i;

    for (i = 0; i < rt->nfilter; i++) {
        const ce_lua_filter *f = &rt->filter[i];

        if ((id & f->mask) == f->id && (f->bus == CE_LUA_ANY_BUS || f->bus == bus))
            return f;
    }
    return NULL;
}

void ce_lua_can_rx(ce_lua *rt, int bus, const ce_lua_frame *fr)
{
    const ce_lua_filter *f = filter_for(rt, bus, fr->id);
    ce_lua_frame_rx *slot;

    if (f == NULL)
        return;                         /* "Filter the frame if we aren't listening for it" */
    if (rt->rx_count >= CE_LUA_NFRAME) {
        rt->rx_dropped++;               /* all buffers in use: the frame is dropped */
        return;
    }
    slot = &rt->rx[(rt->rx_head + rt->rx_count) % CE_LUA_NFRAME];
    slot->bus = (unsigned char)bus;
    slot->f = *fr;
    slot->callback = f->callback;
    rt->rx_count++;
}

/* handleCanFrameCallback(): puts the function, bus (1 based), id, dlc and the data table
   on the job thread (job_args = 4); no function: job_args stays -1 */
static int frame_prep(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);
    ce_lua_frame_rx *d = (ce_lua_frame_rx *)lua_touserdata(L, 1);
    int i, dlc = d->f.len;

    if (d->callback == CE_LUA_NO_CALLBACK)
        lua_getglobal(L, "onCanRx");     /* catch-all function */
    else
        lua_rawgeti(L, LUA_REGISTRYINDEX, d->callback);
    if (lua_isnil(L, -1)) {
        if (rt->host.print != NULL) {
            char b[64];

            ce_lua_snprintf(b, sizeof b, "LUA CAN rx missing function onCanRx ID=%ld", (long)d->f.id);
            rt->host.print(rt->host.ctx, b);
        }
        return 0;
    }
    lua_pushinteger(L, 1 + d->bus);
    lua_pushinteger(L, (lua_Integer)d->f.id);
    lua_pushinteger(L, dlc);
    if (CE_B(rt->c, luaCanRxWorkaround)) {
        /* rusEFI issue 6041: reuse the script's global_can_data table */
        if (lua_getglobal(L, "global_can_data") != LUA_TTABLE)
            return luaL_error(L, "luaCanRxWorkaround without global_can_data");
    } else {
        lua_createtable(L, dlc, 0);
    }
    for (i = 0; i < dlc; i++) {
        lua_pushinteger(L, d->f.d[i]);
        lua_rawseti(L, -2, i + 1);       /* Lua arrays start at 1 */
    }
    lua_xmove(L, rt->co, 5);
    rt->job_args = 4;
    return 0;
}

/* takes the oldest frame out of the ring and prepares its callback on the job thread
   (the frame is copied into Lua, so its slot is free at once); 1 = ready to run. A failure
   to prepare abandons this frame; the callback itself is not replayed when it fails (the
   script may have done side effects already). */
int ce_lua_can_begin(ce_lua *rt)
{
    ce_lua_frame_rx *d = &rt->rx[rt->rx_head];
    int ok = ce_lua_pcall(rt, frame_prep, d, "CAN RX failed") && rt->job_args >= 0;

    lua_settop(rt->L, 0);
    rt->rx_head = (rt->rx_head + 1) % CE_LUA_NFRAME;
    rt->rx_count--;
    rt->rx_total++;
    return ok;
}
