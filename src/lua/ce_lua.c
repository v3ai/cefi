/* ce_lua.c - the Lua runtime: heap, VM set-up, script loading, the periodic onTick call
 * (universal C).
 * Translated from rusEFI firmware/controllers/lua/lua.cpp (VM life cycle, luaProtectedCall,
 * runOneLua, loadScript, doInteractive, strtof_rusefi), lua_heap.cpp (the heap: rusEFI
 * allocates from a ChibiOS memory_heap_t, here a first-fit list over a caller-given
 * block) and util/tinymt32.c + lua_hooks.cpp (random()) at 4185dc5, (C) rusEFI
 * contributors, GPL v3. tinymt32 is (C) 2011 Mutsuo Saito, Makoto Matsumoto, Hiroshima
 * University and The University of Tokyo, 3-clause BSD.
 *
 * Deviations from rusEFI:
 *  - a wall-clock slice per poll and a limit per start (ce_lua_opt poll_limit_us /
 *    start_limit_us), and resumable jobs: onTick and the CAN callbacks run on a coroutine
 *    that yields from the count hook when the slice is over and continues at the next poll
 *    (rusEFI's thread is preempted by the RTOS instead); only a job over job_limit_us or
 *    the instruction budget is a runaway and stopped with an error (see budget_hook)
 *  - CAN frames are given to the script every poll (1 kHz loop), not once per tick as in
 *    rusEFI's runOneLua; interactive output prints a number with the same "%f" rounding
 *    (6 decimals); the RNG is re-seeded at each VM start as rusEFI does
 *  - all formatting goes through ce_lua_fmt.c (bounded, no heap), not snprintf
 *  - no thread: ce_lua_poll() is called from the main loop and does what one pass of
 *    runOneLua()'s while loop does, when the tick period has elapsed; the sleep between
 *    ticks became a deadline (setTickRate keeps its meaning)
 *  - only the math library is opened, like rusEFI (loadLibraries); the base library is
 *    not (rusEFI: "TODO: do we even need the base lib?")
 *  - bindings are registered eagerly (rusEFI's default); its lazy native hook registry
 *    (LUA_LAZY_NATIVE_HOOKS, lua_hooks_registry.cpp) is not translated
 *  - a Lua panic (an API error outside any protected call, which cannot happen through
 *    this file's entry points) longjmps out of the entry point and abandons the VM;
 *    rusEFI sleeps forever in the panic handler
 *  - efiPrintf and warning() go through host callbacks */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "lua.h"
#include "lauxlib.h"
#include "lualib.h"
#include "ce_cfg.h"
#include "ce_lua.h"
#include "ce_lua_int.h"

/* ---- Lua's own output hooks (luaconf.h): nothing to write to on the controller ---- */
void ce_lua_out(const char *s, size_t l)
{
    (void)s;
    (void)l;
}

void ce_lua_err(const char *fmt, const char *p)
{
    (void)fmt;
    (void)p;
}

/* ---- the heap ---- */
/* Each region is an array of 8-byte cells. Cell 0 is the head of the region's free list (address
   order, by cell index); a block is a header cell and its payload. The header of a block in use
   keeps its region number in `next` (a free block keeps the next free one there), so free and
   realloc find the owner without comparing pointers of different arrays. */
typedef union ce_cell {
    struct {
        p_u32 size;       /* cells in this block, header included */
        p_u32 next;       /* free blocks: index of the next free block; blocks in use: their region */
    } h;
    double align;
} ce_cell;

#define CELL_END 0xFFFFFFFFUL

static void region_init(ce_lua_heap *h, int k, void *mem, size_t bytes)
{
    ce_cell *c = (ce_cell *)mem;
    size_t n = bytes / sizeof(ce_cell);

    h->mem[k] = mem;
    h->cells[k] = n;
    if (n < 2) {
        h->cells[k] = 0;
        return;
    }
    c[0].h.size = 0;
    c[0].h.next = 1;
    c[1].h.size = (p_u32)(n - 1);
    c[1].h.next = (p_u32)CELL_END;
}

void ce_lua_heap_init_regions(ce_lua_heap *h, const ce_lua_region *r, int nr)
{
    int i;

    memset(h, 0, sizeof *h);
    for (i = 0; i < nr && h->nr < CE_LUA_NREGION; i++)
        if (r[i].p != NULL && r[i].n >= 2u * sizeof(ce_cell)) {
            region_init(h, h->nr, r[i].p, r[i].n);
            h->nr++;
        }
}

void ce_lua_heap_init(ce_lua_heap *h, void *mem, size_t bytes)
{
    ce_lua_region r;

    r.p = mem;
    r.n = bytes;
    ce_lua_heap_init_regions(h, &r, 1);
}

/* free everything: the same regions, empty (a teardown that leaked, see ce_lua_stop) */
static void heap_reset(ce_lua_heap *h)
{
    int k;
    ce_lua_region r[CE_LUA_NREGION];
    int n = h->nr;

    for (k = 0; k < n; k++) {
        r[k].p = h->mem[k];
        r[k].n = h->cells[k] * sizeof(ce_cell);
    }
    ce_lua_heap_init_regions(h, r, n);
}

static void heap_free(ce_lua_heap *h, void *p)
{
    ce_cell *blk = (ce_cell *)p - 1;
    int k = (int)blk->h.next;
    ce_cell *c = (ce_cell *)h->mem[k];
    p_u32 idx = (p_u32)(blk - c);
    p_u32 prev = 0, cur;

    h->used_cells -= c[idx].h.size;
    cur = c[0].h.next;
    while (cur != CELL_END && cur < idx) {
        prev = cur;
        cur = c[cur].h.next;
    }
    c[idx].h.next = cur;
    c[prev].h.next = idx;
    if (cur != CELL_END && idx + c[idx].h.size == cur) {     /* merge with the next block */
        c[idx].h.size += c[cur].h.size;
        c[idx].h.next = c[cur].h.next;
    }
    if (prev != 0 && prev + c[prev].h.size == idx) {         /* merge with the previous one */
        c[prev].h.size += c[idx].h.size;
        c[prev].h.next = c[idx].h.next;
    }
}

static void *region_alloc(ce_lua_heap *h, int k, size_t need)
{
    ce_cell *c = (ce_cell *)h->mem[k];
    p_u32 prev = 0, cur;

    if (h->cells[k] == 0)
        return NULL;
    cur = c[0].h.next;
    while (cur != CELL_END) {
        if (c[cur].h.size >= need) {
            if (c[cur].h.size - need >= 2u) {               /* split */
                p_u32 rest = cur + (p_u32)need;

                c[rest].h.size = c[cur].h.size - (p_u32)need;
                c[rest].h.next = c[cur].h.next;
                c[cur].h.size = (p_u32)need;
                c[prev].h.next = rest;
            } else {
                c[prev].h.next = c[cur].h.next;
            }
            c[cur].h.next = (p_u32)k;                       /* in use: its region */
            h->used_cells += c[cur].h.size;
            if (h->used_cells > h->peak_cells)
                h->peak_cells = h->used_cells;
            return &c[cur + 1u];
        }
        prev = cur;
        cur = c[cur].h.next;
    }
    return NULL;
}

/* first fit in the first region, then in the next (rusEFI: the CCM leftover first, then the heap) */
static void *heap_alloc(ce_lua_heap *h, size_t bytes)
{
    size_t need;
    int k;

    for (k = 0; k < h->nr; k++) {
        void *p;

        if (bytes > h->cells[k] * sizeof(ce_cell))     /* also keeps `need` from wrapping */
            continue;
        need = (bytes + sizeof(ce_cell) - 1u) / sizeof(ce_cell) + 1u;
        if (need > h->cells[k])
            continue;
        p = region_alloc(h, k, need);
        if (p != NULL)
            return p;
    }
    h->denied++;
    return NULL;
}

/* lua_Alloc. rusEFI's luaHeapAlloc: free when nsize is 0; shrinking never fails */
void *ce_lua_heap_alloc(void *ud, void *ptr, size_t osize, size_t nsize)
{
    ce_lua_heap *h = (ce_lua_heap *)ud;
    void *n;
    size_t cap;

    if (nsize == 0) {
        if (ptr != NULL)
            heap_free(h, ptr);
        return NULL;
    }
    if (ptr == NULL)
        return heap_alloc(h, nsize);
    cap = ((size_t)((ce_cell *)ptr - 1)->h.size - 1u) * sizeof(ce_cell);
    if (nsize <= cap)
        return ptr;
    n = heap_alloc(h, nsize);
    if (n == NULL)
        return NULL;
    memcpy(n, ptr, osize < nsize ? osize : nsize);
    heap_free(h, ptr);
    return n;
}

size_t ce_lua_heap_used(const ce_lua_heap *h)
{
    return h->used_cells * sizeof(ce_cell);
}

size_t ce_lua_heap_size(const ce_lua_heap *h)
{
    size_t n = 0;
    int k;

    for (k = 0; k < h->nr; k++)
        n += h->cells[k];
    return n * sizeof(ce_cell);
}

/* ---- strtof_rusefi: Lua's string to number (lua.cpp) ----
   "technically non-compliant, but only used for lua float parsing: doesn't properly
   handle very small and very large numbers, and doesn't parse 1.3e5 at all" */
float strtof_rusefi(const char *str, char **end)
{
    int after = 0;
    float div = 1.0f;
    float ipart = 0.0f, fpart = 0.0f;

    if (end != NULL)
        *end = (char *)str;
    while (*str != '\0') {
        char ch = *str;

        if (ch >= '0' && ch <= '9') {
            float d = (float)(ch - '0');

            if (!after) {
                ipart = 10.0f * ipart + d;
            } else {
                fpart = 10.0f * fpart + d;
                div *= 10.0f;
            }
        } else if (ch == '.') {
            after = 1;
        } else {
            break;
        }
        str++;
        if (end != NULL)
            *end = (char *)str;
    }
    return ipart + fpart / div;
}

/* ---- random(): tinymt32 as rusEFI uses it ----
   rusEFI never sets the generator's mat1, mat2 and tmat (a static, so zero); the same
   here, so random() gives rusEFI's numbers. */
static void rng_next(p_u32 *s)
{
    p_u32 x, y;

    y = s[3];
    x = (s[0] & 0x7fffffffUL) ^ s[1] ^ s[2];
    x ^= (x << 1) & 0xFFFFFFFFUL;
    y ^= (y >> 1) ^ x;
    s[0] = s[1];
    s[1] = s[2];
    s[2] = (x ^ (y << 10)) & 0xFFFFFFFFUL;
    s[3] = y;
}

void ce_lua_rng_seed(ce_lua *rt, p_u32 seed)
{
    p_u32 *s = rt->rng;
    p_u32 i;

    s[0] = seed;
    s[1] = s[2] = s[3] = 0;
    for (i = 1; i < 8; i++) {
        p_u32 p = s[(i - 1) & 3u];

        s[i & 3u] ^= (i + 1812433253UL * (p ^ (p >> 30))) & 0xFFFFFFFFUL;
    }
    if ((s[0] & 0x7fffffffUL) == 0 && s[1] == 0 && s[2] == 0 && s[3] == 0) {
        s[0] = 'T';
        s[1] = 'I';
        s[2] = 'N';
        s[3] = 'Y';
    }
    for (i = 0; i < 8; i++)
        rng_next(s);
}

float ce_lua_random(ce_lua *rt)
{
    p_u32 t0, t1;

    rng_next(rt->rng);
    t0 = rt->rng[3];
    t1 = (rt->rng[0] + (rt->rng[2] >> 8)) & 0xFFFFFFFFUL;
    t0 ^= t1;
    return (float)(t0 >> 8) * (1.0f / 16777216.0f);
}

/* ---- the runtime ---- */
ce_lua *ce_lua_of(lua_State *L)
{
    return *(ce_lua **)lua_getextraspace(L);
}

p_u32 ce_lua_now(ce_lua *rt)
{
    return rt->host.now_us != NULL ? rt->host.now_us(rt->host.ctx) : 0;
}

static void warn(ce_lua *rt, const char *what, const char *msg)
{
    char b[160];

    ce_lua_snprintf(b, sizeof b, "Lua %.40s: %.100s", what, msg);
    strncpy(rt->last_error, msg, sizeof rt->last_error - 1u);
    rt->last_error[sizeof rt->last_error - 1u] = '\0';
    if (rt->host.warning != NULL)
        rt->host.warning(rt->host.ctx, b);
}

/* rusEFI luaProtectedCall(): a zero-upvalue C function and a light userdata do not
   allocate; no message handler (a traceback could need memory) */
int ce_lua_pcall(ce_lua *rt, lua_CFunction cb, void *context, const char *what)
{
    lua_State *L = rt->L;

    lua_pushcfunction(L, cb);
    lua_pushlightuserdata(L, context);
    if (lua_pcall(L, 1, 0, 0) != LUA_OK) {
        /* only read an existing string: converting a number could allocate when we are
           already out of memory */
        const char *m = lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1)
                                                       : "non-string error";

        warn(rt, what, m);
        lua_pop(L, 1);
        return 0;
    }
    return 1;
}

/* Time and instruction limits (not in rusEFI, which runs the script in its own
   lowest-priority thread, thread_priority.h: "the user's code may get stuck in an infinite
   loop", and lets the RTOS preempt it). cefi runs the script in the main loop, so a loop
   that never ends would stop the engine control.
   - A job (onTick, a CAN callback) runs on the coroutine rt->co. When the slice of the poll
     (rt->limit_us from rt->t_start, by the host clock host.now_us, 0 = no limit) is over,
     the count hook yields (allowed from a count hook in Lua 5.4) and the next poll resumes
     it at the instruction it stopped at. At a C boundary that cannot yield (Lua called from
     a C function through lua_call, e.g. a sort comparator; none of the opened libraries
     does it) the hook goes on and yields at the next check.
   - A job that needs more than job_limit_us in all its slices, or more than rt->budget VM
     instructions, is a runaway and ends with a Lua error. The instruction budget is a
     host-only guard (counted only while the hook runs all the time, never in the timer
     mode; it is what stops a loop under a frozen test clock); its default (20 million) is
     above what the target runs within job_limit_us, so it does not stop a job the firmware
     would let finish. The start and the console command run on the main
     thread and cannot be suspended: they end with an error at the start / slice limit.
   The hook is installed for good (every BUDGET_STEP instructions) or, with the timer
   (ce_lua_use_timer), only armed by ce_lua_timer_isr once the slice is over: a count hook
   makes Lua 5.4 trace every instruction, +66% run time on the Cortex-M4. */
#define BUDGET_STEP 100

static void budget_hook(lua_State *L, lua_Debug *ar)
{
    ce_lua *rt = ce_lua_of(L);
    p_u32 now, used;

    (void)ar;
    if (!rt->async)
        rt->steps += BUDGET_STEP;
    if (rt->budget > 0 && rt->steps > rt->budget)
        luaL_error(L, "instruction budget exceeded");
    if (rt->limit_us == 0u)
        return;
    now = ce_lua_now(rt);
    used = (p_u32)(now - rt->t_start);
    if (L == rt->co) {
        if (rt->opt.job_limit_us != 0u && (p_u32)(rt->job_us + used) >= rt->opt.job_limit_us)
            luaL_error(L, "time limit exceeded (script runs too long)");
        if (used >= rt->limit_us && lua_isyieldable(L))
            (void)lua_yield(L, 0);       /* slice over: continue at the next poll */
    } else if (used >= rt->limit_us) {
        luaL_error(L, "time limit exceeded");
    }
}

/* the 1 ms interrupt: with the timer mode, arm the count hook of the running thread once
   its slice is over (lua_sethook may be called from an interrupt); budget_hook then yields
   or stops it. No effect without the mode. */
void ce_lua_timer_isr(ce_lua *rt)
{
    lua_State *r = rt->running;

    if (rt->async && r != NULL && rt->limit_us != 0u &&
        (p_u32)(ce_lua_now(rt) - rt->t_start) >= rt->limit_us)
        lua_sethook(r, budget_hook, LUA_MASKCOUNT, 1);
}

/* a thread starts running: publish it (t_start and limit_us were stored before; all are
   volatile); if the slice is already over (the alarm fired while nothing ran) arm the hook
   now. Also arms the one-shot alarm for the end of the slice (host.alarm), so a poll ends
   at limit_us and not at the next periodic tick. */
static void enter(ce_lua *rt, lua_State *L)
{
    rt->running = L;
    if (rt->async) {
        if (rt->limit_us != 0u && rt->host.alarm != NULL)
            rt->host.alarm(rt->host.ctx, (p_u32)(rt->t_start + rt->limit_us));
        ce_lua_timer_isr(rt);
    }
}

int ce_lua_stop_window(ce_lua *rt)
{
    p_u32 elapsed;

    if (!rt->stop_requested)
        return 0;
    elapsed = (p_u32)(ce_lua_now(rt) - rt->stop_t_us);
    /* a NaN or negative period gives an empty window */
    if ((float)elapsed < rt->c->engineShutDownPeriod * 1000000.0f)
        return 1;
    rt->stop_requested = 0;               /* over: also keeps the 2^32 us clock wrap from reopening it */
    return 0;
}

void ce_lua_stop_cancel(ce_lua *rt)
{
    rt->stop_requested = 0;
}

void ce_lua_use_timer(ce_lua *rt, int on)
{
    rt->async = on != 0;
}

static int on_panic(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);
    const char *m = lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : "non-string error";

    warn(rt, "panic", m);
    if (rt->in_panic_scope)
        longjmp(rt->panic, 1);
    return 0;                  /* Lua aborts */
}

/* Lua's last resort when an error has no handler and the panic function returned (cannot
   happen through this file's entry points). The firmware halts: the watchdog resets the
   controller (CE_LUA_HALT, set by build.sh); the host aborts. */
void ce_lua_abort(void)
{
#ifdef CE_LUA_HALT
    for (;;) {
    }
#else
    abort();
#endif
}

/* rusEFI lua_setTickRate: 1..2000 Hz (clamped) */
static int lua_set_tick_rate(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);
    float uf = luaL_checknumber(L, 1);
    float f = uf;

    if (!(f >= 1.0f))
        f = 1.0f;
    if (f > 2000.0f)
        f = 2000.0f;
    if ((f < uf || f > uf) && rt->host.print != NULL) {   /* "clamping tickrate %f" */
        char nb[64], b[96];

        ce_lua_fmt_fixed(nb, sizeof nb, f, 6);
        ce_lua_snprintf(b, sizeof b, "LUA clamping tickrate %s", nb);
        rt->host.print(rt->host.ctx, b);
    }
    if (f > 150.0f && !CE_B(rt->c, luaCanRxWorkaround) && rt->host.print != NULL)
        rt->host.print(rt->host.ctx, "LUA luaCanRxWorkaround recommended at high tick rate!");
    rt->env.tick_period_us = (int)(1000000.0f / f);
    return 0;
}

/* rusEFI initializeLuaState(): runs inside a protected call so that an allocation
   failure while registering cannot be fatal */
static int init_state(lua_State *L)
{
    luaL_requiref(L, LUA_MATHLIBNAME, luaopen_math, 1);
    lua_pop(L, 1);
    lua_register(L, "setTickRate", lua_set_tick_rate);
    ce_lua_register_hooks(L);
    ce_lua_register_classes(L);
    lua_gc(L, LUA_GCCOLLECT, 0);
    /* https://www.lua.org/manual/5.4/manual.html#2.5.1 */
    lua_gc(L, LUA_GCINC, 50, 1000, 9);
    return 0;
}

void ce_lua_env_reset(ce_lua_env *e)
{
    int i;

    memset(e, 0, sizeof *e);
    e->timing_mult = 1.0f;
    e->fuel_mult = 1.0f;
    e->boost_target_mult = 1.0f;
    e->can_tx_enabled = 1;
    e->tick_period_us = 5000;
    for (i = 0; i < CE_LUA_NGAUGE; i++)
        e->gauge_valid[i] = 0;
}

void ce_lua_opt_defaults(ce_lua_opt *o)
{
    memset(o, 0, sizeof *o);
    o->script = "";
    o->poll_limit_us = 400u;
    o->start_limit_us = 50000u;
    o->job_limit_us = 1000000u;          /* one onTick, in all its slices */
}

void ce_lua_init(ce_lua *rt, const ce_lua_region *regions, int nregions, const ce_lua_host *host,
                 const struct ce_cfg *c)
{
    memset(rt, 0, sizeof *rt);
    rt->budget = 20000000L;    /* host-only guard (see budget_hook): above what the target does in job_limit_us */
    if (host != NULL)
        rt->host = *host;
    rt->c = c;
    ce_lua_opt_defaults(&rt->opt);
    ce_lua_heap_init_regions(&rt->heap, regions, nregions);
    ce_lua_env_reset(&rt->env);
    ce_lua_rng_seed(rt, 1534525UL);       /* rusEFI: tinymt32_init(&tinymt, 1534525); again at each VM start */
}

/* the sensors scripts made: gone with the VM (a VM abandoned after a panic never ran their
   finalisers) */
static void ce_lua_forget_sensors(ce_lua *rt)
{
    if (rt->host.sensor_op != NULL)
        (void)rt->host.sensor_op(rt->host.ctx, 0, CE_LUA_SOP_UNREGISTER_ALL, 0.0f);
}

void ce_lua_stop(ce_lua *rt)
{
    rt->running = NULL;
    rt->co = NULL;
    rt->job = 0;
    if (rt->L != NULL) {
        if (setjmp(rt->panic) == 0) {
            rt->in_panic_scope = 1;
            lua_close(rt->L);
        }
        rt->in_panic_scope = 0;
        rt->L = NULL;
    }
    /* rusEFI: memory still used after teardown is a leak; reset the heap so the next
       run does not overflow */
    if (ce_lua_heap_used(&rt->heap) != 0)
        heap_reset(&rt->heap);
    ce_lua_forget_sensors(rt);
    /* resetLua(): de-init pins, forget the CAN filters, put the adjustments back */
    ce_lua_can_reset(rt);
    if (rt->host.pwm_stop_all != NULL)
        rt->host.pwm_stop_all(rt->host.ctx);
    ce_lua_env_reset(&rt->env);
    rt->started = 0;
    rt->loaded_ok = 0;
}

/* the script, as lua_load wants it: the text in one piece, or the platform's reader */
typedef struct ce_src {
    const char *text;                              /* NULL: use rd */
    const char *(*rd)(void *ud, size_t *n);
    void *ud;
    int done;
} ce_src;

static const char *src_read(lua_State *L, void *ud, size_t *sz)
{
    ce_src *s = (ce_src *)ud;
    const char *p;

    (void)L;
    if (s->text != NULL) {
        if (s->done) {
            *sz = 0;
            return NULL;
        }
        s->done = 1;
        *sz = strlen(s->text);
        return s->text;
    }
    *sz = 0;
    p = s->rd != NULL ? s->rd(s->ud, sz) : NULL;
    if (p == NULL)
        *sz = 0;
    return p;
}

/* rusEFI doString(): the chunk name is not the script (lua_chunk_name) */
static int do_source(lua_State *L, ce_src *src, const char *name)
{
    int status = lua_load(L, src_read, src, name, "t");

    return status == LUA_OK ? lua_pcall(L, 0, LUA_MULTRET, 0) : status;
}

static int do_string(lua_State *L, const char *script, const char *name)
{
    ce_src src;

    src.text = script;
    src.rd = NULL;
    src.ud = NULL;
    src.done = 0;
    return do_source(L, &src, name);
}

/* the coroutine onTick and the CAN callbacks run on */
static int make_thread(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);

    rt->co = lua_newthread(L);
    rt->co_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    return 0;
}

static int start_inner(ce_lua *rt, ce_src *src)
{
    lua_State *L;
    int status;

    L = lua_newstate(ce_lua_heap_alloc, &rt->heap);
    if (L == NULL) {
        warn(rt, "start", "Failed to start Lua interpreter: not enough memory");
        return 0;
    }
    *(ce_lua **)lua_getextraspace(L) = rt;
    rt->L = L;
    /* rusEFI configureRusefiLuaHooks(): tinymt32_init(&tinymt, 1534525) on every VM start */
    ce_lua_rng_seed(rt, 1534525UL);
    rt->t_start = ce_lua_now(rt);
    rt->limit_us = rt->host.now_us != NULL ? rt->opt.start_limit_us : 0u;
    lua_atpanic(L, on_panic);
    if (!rt->async)
        lua_sethook(L, budget_hook, LUA_MASKCOUNT, BUDGET_STEP);
    enter(rt, L);
    if (!ce_lua_pcall(rt, init_state, NULL, "initialization failed")) {
        /* a half-registered VM is not usable: close it, wait for a reset */
        rt->running = NULL;
        lua_close(L);
        rt->L = NULL;
        return 0;
    }
    rt->env.tick_period_us = 5000;      /* "Reset default tick rate" */
    rt->steps = 0;
    rt->t_start = ce_lua_now(rt);
    enter(rt, L);                       /* the slice of the script itself */
    status = do_source(L, src, "@script.lua");
    rt->running = NULL;
    if (rt->async)
        lua_sethook(L, NULL, 0, 0);
    if (status != LUA_OK) {
        const char *m = lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : "non-string error";

        if (status == LUA_ERRMEM)
            warn(rt, "script", "script loading failed: not enough memory");
        else
            warn(rt, "script", m);
        lua_pop(L, 1);
        return 0;
    }
    lua_settop(L, 0);
    /* the job thread (created after the hook is set: a new thread inherits it); kept in
       the registry */
    if (!ce_lua_pcall(rt, make_thread, NULL, "initialization failed"))
        return 0;
    return 1;
}

static int start_src(ce_lua *rt, ce_src *src)
{
    int ok = 0;

    ce_lua_stop(rt);
    rt->needs_reset = 0;
    rt->failed = 0;
    if (setjmp(rt->panic) == 0) {
        rt->in_panic_scope = 1;
        ok = start_inner(rt, src);
    } else {
        rt->L = NULL;
        ok = 0;
    }
    rt->in_panic_scope = 0;
    if (!ok) {
        /* the VM, if there is one, is dropped; the heap may hold its pieces */
        rt->running = NULL;
        rt->co = NULL;
        if (rt->L != NULL) {
            lua_close(rt->L);
            rt->L = NULL;
        }
        heap_reset(&rt->heap);
        rt->failed = 1;
        return 0;
    }
    rt->started = 1;
    rt->loaded_ok = 1;
    rt->next_tick_us = ce_lua_now(rt);
    return 1;
}

int ce_lua_start(ce_lua *rt, const char *script)
{
    ce_src src;

    src.text = script != NULL ? script : "";
    src.rd = NULL;
    src.ud = NULL;
    src.done = 0;
    return start_src(rt, &src);
}

int ce_lua_start_reader(ce_lua *rt, const char *(*rd)(void *ud, size_t *n), void *ud)
{
    ce_src src;

    src.text = NULL;
    src.rd = rd;
    src.ud = ud;
    src.done = 0;
    if (rd != NULL)
        (void)rd(ud, NULL);              /* rewind */
    return start_src(rt, &src);
}

void ce_lua_reset(ce_lua *rt)
{
    rt->needs_reset = 1;
}

int ce_lua_interactive(ce_lua *rt, const char *line)
{
    if (rt->interactive_pending)
        return 0;
    strncpy(rt->interactive, line, sizeof rt->interactive - 1u);
    rt->interactive[sizeof rt->interactive - 1u] = '\0';
    rt->interactive_pending = 1;
    return 1;
}

/* rusEFI doInteractive(): run the pending console command, print what it returns */
static void do_interactive(ce_lua *rt)
{
    lua_State *L = rt->L;
    char b[160];
    int status;

    if (!rt->interactive_pending)
        return;
    enter(rt, L);
    status = do_string(L, rt->interactive, "@interactive.lua");
    rt->running = NULL;
    if (rt->async)
        lua_sethook(L, NULL, 0, 0);
    if (status == LUA_OK) {
        if (lua_isinteger(L, -1))
            ce_lua_snprintf(b, sizeof b, "LUA interactive returned integer: %ld", (long)lua_tointeger(L, -1));
        else if (lua_isnumber(L, -1)) {
            /* rusEFI prints "%f" (6 decimals; here exact for a float) */
            char nb[64];

            ce_lua_fmt_fixed(nb, sizeof nb, (float)lua_tonumber(L, -1), 6);
            ce_lua_snprintf(b, sizeof b, "LUA interactive returned number: %s", nb);
        }
        else if (lua_isstring(L, -1))
            ce_lua_snprintf(b, sizeof b, "LUA interactive returned string: '%.60s'", lua_tostring(L, -1));
        else if (lua_isboolean(L, -1))
            ce_lua_snprintf(b, sizeof b, "LUA interactive returned bool: %s", lua_toboolean(L, -1) ? "true" : "false");
        else if (lua_isnil(L, -1))
            ce_lua_snprintf(b, sizeof b, "LUA interactive returned nil.");
        else
            ce_lua_snprintf(b, sizeof b, "LUA interactive returned nothing.");
    } else {
        if (status == LUA_ERRMEM)
            warn(rt, "interactive", "command failed: not enough memory");
        ce_lua_snprintf(b, sizeof b, "LUA interactive error: %.100s",
                lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : "non-string error");
    }
    if (rt->host.print != NULL)
        rt->host.print(rt->host.ctx, b);
    rt->interactive_pending = 0;
    lua_settop(L, 0);
}

/* rusEFI invokeTickCallback(): the global lookup can allocate, so it is inside a protected
   call; it leaves onTick on the job thread (job_args stays -1 if there is none) */
static int tick_prep(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);

    lua_getglobal(L, "onTick");
    if (lua_isnil(L, -1))
        return 0;
    lua_xmove(L, rt->co, 1);
    rt->job_args = 0;
    return 0;
}

/* run (or go on with) the job on the thread until it ends or yields; 1 = suspended */
static int job_run(ce_lua *rt)
{
    lua_State *L = rt->L, *co = rt->co;
    int nres, status;
    p_u32 t0 = ce_lua_now(rt);

    enter(rt, co);
    status = lua_resume(co, L, rt->job_args, &nres);
    rt->running = NULL;
    if (rt->async)
        lua_sethook(co, NULL, 0, 0);     /* disarmed until the next slice is over */
    rt->job_args = 0;
    rt->job_us += (p_u32)(ce_lua_now(rt) - t0);
    if (status == LUA_YIELD)
        return 1;
    if (status != LUA_OK) {
        const char *m = lua_type(co, -1) == LUA_TSTRING ? lua_tostring(co, -1)
                                                        : "non-string error";

        warn(rt, rt->job == 2 ? "onTick failed" : "CAN RX failed", m);
        (void)lua_closethread(co, L);    /* the thread is reusable again */
    }
    lua_settop(co, 0);
    return 0;
}

static int slice_left(ce_lua *rt)
{
    return rt->limit_us == 0u || (p_u32)(ce_lua_now(rt) - rt->t_start) < rt->limit_us;
}

/* the tick ended (or failed): rusEFI's cycle bookkeeping; the time is the job's run time
   in all its slices */
static void tick_done(ce_lua *rt, p_u32 now_us)
{
    /* Deviation: luaLastCycleDuration is the onTick job only (rusEFI also counts the CAN rx
       callbacks and the console command of the pass in it) */
    rt->env.last_cycle_us = rt->job_us;
    if (rt->env.last_cycle_us > rt->env.max_cycle_us)
        rt->env.max_cycle_us = rt->env.last_cycle_us;
    rt->env.invocations++;
    rt->tick_starved = 0;
    rt->next_tick_us = now_us + (p_u32)rt->env.tick_period_us;
}

static void job_new(ce_lua *rt, int kind)
{
    rt->steps = 0;                      /* the budget is per job */
    rt->job_us = 0;
    rt->job = kind;
    rt->job_args = -1;                  /* the prepare function sets the argument count */
}

static void poll_inner(ce_lua *rt, p_u32 now_us)
{
    int due;

    rt->t_start = ce_lua_now(rt);       /* the slice of this poll */
    rt->limit_us = rt->host.now_us != NULL ? rt->opt.poll_limit_us : 0u;

    /* not yet due: now before next_tick_us, compared modulo 2^32 without a signed cast */
    due = (p_u32)(now_us - rt->next_tick_us) <= 0x7FFFFFFFUL;
    /* a job (tick or CAN callback) the last slice left suspended goes on first; a poll that
       ends here while the tick is due counts as starving it (a CAN callback longer than a
       slice yields at every slice end and would otherwise never let the tick start) */
    if (rt->job != 0) {
        if (job_run(rt)) {
            if (due)
                rt->tick_starved++;
            return;
        }
        if (rt->job == 2) {
            tick_done(rt, now_us);
            due = 0;                    /* the tick just ended: the next one is a period away */
        }
        rt->job = 0;
    }
    /* "First, process any pending can RX messages": frames wait in the ring while the slice
       is used up. Deviation: a steady burst that fills every slice would starve the tick
       for good (rusEFI drains the queue, then runs the tick, late); so a poll that ended
       before a due tick makes the next poll skip the CAN work and run the tick (and the
       console command) first. */
    if (!(due && rt->tick_starved > 0)) {
        while (rt->rx_count > 0 && slice_left(rt)) {
            job_new(rt, 1);
            if (ce_lua_can_begin(rt) && job_run(rt)) {
                if (due)
                    rt->tick_starved++;
                return;
            }
            rt->job = 0;
        }
        if (rt->rx_count > 0 || !slice_left(rt)) {
            if (due)
                rt->tick_starved++;
            return;
        }
    }
    if (!slice_left(rt)) {
        if (due)
            rt->tick_starved++;
        return;
    }
    do_interactive(rt);
    if (!due)
        return;
    rt->tick_starved = 0;
    job_new(rt, 2);
    if (ce_lua_pcall(rt, tick_prep, NULL, "onTick failed") && rt->job_args >= 0 && job_run(rt))
        return;
    tick_done(rt, now_us);              /* ended, failed or no onTick: as rusEFI counts it */
    rt->job = 0;
    lua_settop(rt->L, 0);
}

static void poll_vm(ce_lua *rt, p_u32 now_us)
{
    if (!rt->started)
        return;
    if (setjmp(rt->panic) == 0) {
        rt->in_panic_scope = 1;
        poll_inner(rt, now_us);
    } else {
        rt->L = NULL;
        rt->started = 0;
        rt->failed = 1;
        ce_lua_forget_sensors(rt);
        heap_reset(&rt->heap);
    }
    rt->in_panic_scope = 0;
}

void ce_lua_poll(ce_lua *rt, p_u32 now_us)
{
    if (rt->needs_reset || (!rt->started && !rt->failed))
        (void)(rt->opt.reader != NULL ? ce_lua_start_reader(rt, rt->opt.reader, rt->opt.reader_ud)
                                      : ce_lua_start(rt, rt->opt.script));
    poll_vm(rt, now_us);
}

void ce_lua_poll_running(ce_lua *rt, p_u32 now_us)
{
    poll_vm(rt, now_us);
}

/* rusEFI runScript() / testLuaReturnsNumber(): a fresh VM, run the chunk, call testFunc */
static int run_number_inner(ce_lua *rt, const char *script, float *out)
{
    lua_State *L;
    int status;

    if (!ce_lua_start(rt, script))
        return 1;
    L = rt->L;
    lua_getglobal(L, "testFunc");
    if (lua_isnil(L, -1)) {
        strcpy(rt->last_error, "Failed to find function testFunc");
        return 2;
    }
    status = lua_pcall(L, 0, 1, 0);
    if (status != LUA_OK) {
        const char *m = lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : "non-string error";

        strncpy(rt->last_error, m, sizeof rt->last_error - 1u);
        return 3;
    }
    if (lua_isnil(L, -1)) {
        strcpy(rt->last_error, "Returned value is nil");
        return 5;
    }
    if (!lua_isnumber(L, -1)) {
        strcpy(rt->last_error, "Returned value is not a number");
        return 4;
    }
    *out = lua_tonumber(L, -1);
    return 0;
}

int ce_lua_run_number(ce_lua *rt, const char *script, float *out)
{
    int r;

    rt->last_error[0] = '\0';
    r = run_number_inner(rt, script, out);
    ce_lua_stop(rt);
    return r;
}
