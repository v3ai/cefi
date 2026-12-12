/* ce_lua_cls.c - the classes a script can create: Timer, Sensor, Biquad, Pid,
 * IndustrialPid, SignalDebounce (universal C).
 * Translated from rusEFI firmware/controllers/lua/lua_class_adapters.cpp (the class list
 * and the LuaSensor class), lua_pid.h (LuaPid, LuaIndustrialPid), lua_biquad.h,
 * hw_layer/signaldebounce.h, util/math/efi_pid.cpp (Pid, PidIndustrial), util/math/
 * biquad.cpp and libfirmware util (Timer, tanf_taylor) at 4185dc5, (C) rusEFI
 * contributors, GPL v3.
 *
 * The class objects are Lua userdata with a metatable, which is what luaaa builds in
 * rusEFI; a method call checks its receiver (luaL_checkudata).
 *
 * Deviations:
 *  - time is the host's microsecond clock (32 bit), not 64-bit ticks: a Timer that is not
 *    reset for 71 minutes wraps (a longer elapsed time reads as a shorter one); a Timer
 *    never reset reads 2^32 us, where rusEFI reads the largest value its 32-bit tick count
 *    holds converted to us (a different number: 2^32 ticks of 1/168 us or so). Both are
 *    "a very long time"; a 64-bit clock is not used because the core has none.
 *  - criticalError() / criticalAssertVoid() (fatal in rusEFI) are Lua errors here: a Pid
 *    with min >= max, a Biquad with a sampling rate outside 2.5x..1000x the cutoff
 *  - a division by a zero dTime, by a zero P factor, or by a zero denominator is skipped
 *    where rusEFI divides in IEEE float (C leaves it undefined)
 *  - PidCic and conditionalIntegration are not translated: no script class uses them */
#include <string.h>
#include <stdio.h>
#include "lua.h"
#include "lauxlib.h"
#include "ce_lua.h"
#include "ce_lua_int.h"
#include "ce_fmath.h"

/* ---- Timer (libfirmware timer.cpp) ---- */
typedef struct tm_obj {
    p_u32 last;
    int fresh;                  /* never reset */
} tm_obj;

static void tm_reset(ce_lua *rt, tm_obj *t)
{
    t->last = ce_lua_now(rt);
    t->fresh = 0;
}

/* microseconds since the last reset, as a float; fresh timers read 2^32 */
static float tm_elapsed_us(ce_lua *rt, const tm_obj *t)
{
    if (t->fresh)
        return 4294967295.0f;
    return (float)(ce_lua_now(rt) - t->last);
}

/* hasElapsedUs(): strictly more than `us` */
static int tm_has_elapsed_us(ce_lua *rt, const tm_obj *t, float us)
{
    if (us <= 0.0f)
        return 1;
    if (t->fresh)
        return 1;
    if (us >= 4294967295.0f)
        return 0;
    return ce_lua_now(rt) - t->last > ce_f2u(us);
}

static int timer_new(lua_State *L)
{
    tm_obj *t = (tm_obj *)lua_newuserdatauv(L, sizeof *t, 0);

    t->last = 0;
    t->fresh = 1;                         /* Timer::InitialState */
    luaL_setmetatable(L, "Timer");
    return 1;
}

static int timer_reset(lua_State *L)
{
    tm_reset(ce_lua_of(L), (tm_obj *)luaL_checkudata(L, 1, "Timer"));
    return 0;
}

static int timer_elapsed(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);
    tm_obj *t = (tm_obj *)luaL_checkudata(L, 1, "Timer");

    lua_pushnumber(L, 1.0f / 1000000.0f * tm_elapsed_us(rt, t));
    return 1;
}

/* ---- Sensor (LuaSensor) ---- */
typedef struct sens_obj {
    int idx;
    int registered;
} sens_obj;


static void sens_op(ce_lua *rt, int idx, int op, float v)
{
    if (rt->host.sensor_op != NULL)
        rt->host.sensor_op(rt->host.ctx, idx, op, v);
}

static int sensor_new(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);
    const char *name = luaL_checkstring(L, 1);
    int idx = ce_lua_sensor_find(name);
    sens_obj *s;

    if (idx == 0)
        return luaL_error(L, "Invalid sensor type: %s", name);
    /* "a soft collision check to avoid a fatal error from the hard check in Register()" */
    if (rt->host.has_sensor != NULL && rt->host.has_sensor(rt->host.ctx, idx))
        return luaL_error(L, "Tried to create a Lua sensor of type %s, but one was already registered.",
                          ce_lua_sensor_name(idx));
    s = (sens_obj *)lua_newuserdatauv(L, sizeof *s, 0);
    s->idx = idx;
    s->registered = 0;
    luaL_setmetatable(L, "Sensor");
    sens_op(rt, idx, CE_LUA_SOP_REGISTER, 0.0f);
    s->registered = 1;
    if (rt->host.print != NULL) {
        char b[80];

        ce_lua_snprintf(b, sizeof b, "LUA registered sensor of type %.40s", ce_lua_sensor_name(idx));
        rt->host.print(rt->host.ctx, b);
    }
    return 1;
}

static int sensor_set(lua_State *L)
{
    sens_obj *s = (sens_obj *)luaL_checkudata(L, 1, "Sensor");

    sens_op(ce_lua_of(L), s->idx, CE_LUA_SOP_SET, luaL_checknumber(L, 2));
    return 0;
}

static int sensor_set_redundant(lua_State *L)
{
    sens_obj *s = (sens_obj *)luaL_checkudata(L, 1, "Sensor");

    sens_op(ce_lua_of(L), s->idx, CE_LUA_SOP_REDUNDANT, lua_toboolean(L, 2) ? 1.0f : 0.0f);
    return 0;
}

static int sensor_set_timeout(lua_State *L)
{
    sens_obj *s = (sens_obj *)luaL_checkudata(L, 1, "Sensor");

    sens_op(ce_lua_of(L), s->idx, CE_LUA_SOP_TIMEOUT, (float)luaL_checkinteger(L, 2));
    return 0;
}

static int sensor_invalidate(lua_State *L)
{
    sens_obj *s = (sens_obj *)luaL_checkudata(L, 1, "Sensor");

    sens_op(ce_lua_of(L), s->idx, CE_LUA_SOP_INVALIDATE, 0.0f);
    return 0;
}

/* ~LuaSensor: unregister() */
static int sensor_gc(lua_State *L)
{
    sens_obj *s = (sens_obj *)lua_touserdata(L, 1);

    if (s != NULL && s->registered) {
        sens_op(ce_lua_of(L), s->idx, CE_LUA_SOP_UNREGISTER, 0.0f);
        s->registered = 0;
    }
    return 0;
}

/* ---- Biquad (biquad.cpp, lua_biquad.h) ---- */
typedef struct bq_obj {
    float a0, a1, a2, b1, b2, z1, z2;
    int first;
} bq_obj;

/* tanf_taylor(): "only specified from [0, pi/2 - 0.01)" */
static float tan_taylor(float x)
{
    float x2 = x * x;
    float x3 = x2 * x;
    float x4 = x3 * x;
    float x5 = x4 * x;
    float x6 = x5 * x;
    float x8 = x6 * x2;
    float s = x - (x3 / 6.0f) + (x5 / 120.0f);
    float c = 1.0f - (x2 / 2.0f) + (x4 / 24.0f) - (x6 / 720.0f) + (x8 / 40320.0f);

    return s / c;
}

static int bq_new(lua_State *L)
{
    bq_obj *q = (bq_obj *)lua_newuserdatauv(L, sizeof *q, 0);

    q->a0 = 1.0f;                       /* "Default to passthru" */
    q->a1 = q->a2 = q->b1 = q->b2 = 0.0f;
    q->z1 = q->z2 = 0.0f;
    q->first = 1;
    luaL_setmetatable(L, "Biquad");
    return 1;
}

static int bq_filter(lua_State *L)
{
    bq_obj *q = (bq_obj *)luaL_checkudata(L, 1, "Biquad");
    float in = luaL_checknumber(L, 2);
    float r;

    if (q->first) {                     /* cookSteadyState(input) */
        float den = 1.0f + q->b1 + q->b2;
        float y = (den > 0.0f || den < 0.0f) ? in * (q->a0 + q->a1 + q->a2) / den : in;
        float sz2 = in * q->a2 - y * q->b2;

        q->z2 = sz2;
        q->z1 = sz2 + in * q->a1 - y * q->b1;
        q->first = 0;
    }
    r = in * q->a0 + q->z1;
    q->z1 = in * q->a1 + q->z2 - q->b1 * r;
    q->z2 = in * q->a2 - q->b2 * r;
    lua_pushnumber(L, r);
    return 1;
}

static int bq_lowpass(lua_State *L)
{
    bq_obj *q = (bq_obj *)luaL_checkudata(L, 1, "Biquad");
    float fs = luaL_checknumber(L, 2);
    float fc = luaL_checknumber(L, 3);
    float Q = 0.54f;                    /* "the maximum quality factor without overshoot" */
    float K, norm;

    if (!(fs >= 2.5f * fc && fs <= 1000.0f * fc))
        return luaL_error(L, "Invalid biquad parameters");
    K = tan_taylor(3.14159265358979323846f * fc / fs);
    norm = 1.0f / (1.0f + K / Q + K * K);
    q->b1 = 2.0f * (K * K - 1.0f) * norm;
    q->b2 = (1.0f - K / Q + K * K) * norm;
    /* "Normalize DC gain using the feedback coefficients we actually stored" */
    q->a0 = (1.0f + q->b1 + q->b2) / 4.0f;
    q->a1 = 2.0f * q->a0;
    q->a2 = q->a0;
    q->first = 1;
    return 0;
}

/* ---- Pid, IndustrialPid (efi_pid.cpp, lua_pid.h) ---- */
typedef struct pid_obj {
    float p, i, d, offset;
    float min, max;                     /* int16_t in rusEFI's pid_s */
    float iterm, dterm, prev_err, output, input, target;
    float amp;                          /* errorAmplificationCoef */
    float aw_freq, d_loss;              /* PidIndustrial */
    int ind;
    tm_obj last;
} pid_obj;

static float to_s16f(float v)
{
    p_s32 n = ce_f2i(v);

    if (n < -32768L)
        n = -32768L;
    if (n > 32767L)
        n = 32767L;
    return (float)n;                    /* static_cast<int16_t>(float) */
}

static void pid_reset_state(pid_obj *p)
{
    p->dterm = p->iterm = 0.0f;
    p->output = p->input = p->target = p->prev_err = 0.0f;
    p->amp = 1.0f;
}

static int pid_make(lua_State *L, int ind)
{
    pid_obj *p;
    float mn, mx;

    mn = to_s16f(luaL_checknumber(L, 4));
    mx = to_s16f(luaL_checknumber(L, 5));
    if (!(mn < mx))
        return luaL_error(L, "Lua: minValue %d/maxValue %d", (int)mn, (int)mx);
    p = (pid_obj *)lua_newuserdatauv(L, sizeof *p, 0);
    memset(p, 0, sizeof *p);
    p->p = luaL_checknumber(L, 1);
    p->i = luaL_checknumber(L, 2);
    p->d = luaL_checknumber(L, 3);
    p->min = mn;
    p->max = mx;
    p->ind = ind;
    pid_reset_state(p);
    tm_reset(ce_lua_of(L), &p->last);
    luaL_setmetatable(L, ind ? "IndustrialPid" : "Pid");
    return 1;
}

static int pid_new(lua_State *L)
{
    return pid_make(L, 0);
}

static int ipid_new(lua_State *L)
{
    return pid_make(L, 1);
}

/* Pid::updateITerm */
static void pid_iterm(pid_obj *p, float v)
{
    p->iterm += v;
    if (p->iterm > p->max * 100.0f)
        p->iterm = p->max * 100.0f;
    if (p->iterm > 1000000.0f)
        p->iterm = 1000000.0f;
    if (p->iterm < -p->max * 100.0f)
        p->iterm = -p->max * 100.0f;
    if (p->iterm < -1000000.0f)
        p->iterm = -1000000.0f;
}

static float pid_limit(const pid_obj *p, float v)
{
    if (v < p->min)
        v = p->min;
    if (v > p->max)
        v = p->max;
    return v;
}

/* Pid::getOutput(target, input, dTime) */
static float pid_out(pid_obj *p, float target, float input, float dt)
{
    float err, pterm, out;

    p->target = target;
    p->input = input;
    err = (target - input) * p->amp;
    pterm = p->p * err;
    pid_iterm(p, p->i * dt * err);
    p->dterm = dt > 0.0f ? p->d / dt * (err - p->prev_err) : 0.0f;
    p->prev_err = err;
    if (dt <= 0.0f)
        out = pterm + p->offset;                 /* "PID: unexpected dTime" */
    else
        out = pterm + p->iterm + p->dterm + p->offset;
    out = pid_limit(p, out);
    p->output = out;
    return out;
}

/* PidIndustrial::getOutput */
static float ipid_out(pid_obj *p, float target, float input, float dt)
{
    float ad, bd, err, pterm, out, lim;

    err = (target - input) * p->amp;
    pterm = p->p * err;
    if (ce_fabs(p->d_loss) > 2.220446049250313e-16f) {
        float Td = (p->p > 0.0f || p->p < 0.0f) ? p->d / p->p : 0.0f;
        float den = Td + dt / p->d_loss;

        ad = (den > 0.0f || den < 0.0f) ? Td / den : 0.0f;
        bd = p->p * ad / p->d_loss;
    } else {
        ad = 0.0f;
        bd = dt > 0.0f ? p->d / dt : 0.0f;
    }
    p->dterm = p->dterm * ad + (err - p->prev_err) * bd;
    pid_iterm(p, p->i * dt * err);
    out = pterm + p->iterm + p->dterm + p->offset;
    lim = pid_limit(p, out);
    p->iterm += dt * p->aw_freq * (lim - out);
    p->prev_err = err;
    return lim;
}

static int pid_get_common(lua_State *L, const char *cls)
{
    ce_lua *rt = ce_lua_of(L);
    pid_obj *p = (pid_obj *)luaL_checkudata(L, 1, cls);
    float target = luaL_checknumber(L, 2);
    float input = luaL_checknumber(L, 3);
    float dt = 1.0f / 1000000.0f * tm_elapsed_us(rt, &p->last);

    tm_reset(rt, &p->last);                      /* getElapsedSecondsAndReset */
    lua_pushnumber(L, p->ind ? ipid_out(p, target, input, dt) : pid_out(p, target, input, dt));
    return 1;
}

static int pid_get(lua_State *L)
{
    return pid_get_common(L, "Pid");
}

static int ipid_get(lua_State *L)
{
    return pid_get_common(L, "IndustrialPid");
}

static int pid_set_offset_common(lua_State *L, const char *cls)
{
    pid_obj *p = (pid_obj *)luaL_checkudata(L, 1, cls);

    p->offset = to_s16f(luaL_checknumber(L, 2));
    pid_reset_state(p);
    return 0;
}

static int pid_set_offset(lua_State *L)
{
    return pid_set_offset_common(L, "Pid");
}

static int ipid_set_offset(lua_State *L)
{
    return pid_set_offset_common(L, "IndustrialPid");
}

static int pid_reset(lua_State *L)
{
    pid_reset_state((pid_obj *)luaL_checkudata(L, 1, "Pid"));
    return 0;
}

static int ipid_reset(lua_State *L)
{
    pid_reset_state((pid_obj *)luaL_checkudata(L, 1, "IndustrialPid"));
    return 0;
}

static int ipid_set_dloss(lua_State *L)
{
    pid_obj *p = (pid_obj *)luaL_checkudata(L, 1, "IndustrialPid");

    p->d_loss = luaL_checknumber(L, 2);
    pid_reset_state(p);
    return 0;
}

static int ipid_set_awfreq(lua_State *L)
{
    pid_obj *p = (pid_obj *)luaL_checkudata(L, 1, "IndustrialPid");

    p->aw_freq = luaL_checknumber(L, 2);
    pid_reset_state(p);
    return 0;
}

/* ---- SignalDebounce (signaldebounce.h) ---- */
typedef struct db_obj {
    tm_obj timer;
    float period;
    int state;
} db_obj;

static int db_new(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);
    float period = luaL_checknumber(L, 1);
    db_obj *d = (db_obj *)lua_newuserdatauv(L, sizeof *d, 0);

    (void)rt;
    d->timer.last = 0;
    d->timer.fresh = 1;
    d->period = period;
    d->state = 0;
    luaL_setmetatable(L, "SignalDebounce");
    return 1;
}

static int db_set(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);
    db_obj *d = (db_obj *)luaL_checkudata(L, 1, "SignalDebounce");
    int ns;

    luaL_checktype(L, 2, LUA_TBOOLEAN);          /* luaaa: a bool argument */
    ns = lua_toboolean(L, 2);
    if (d->state == ns) {
        tm_reset(rt, &d->timer);
    } else if (tm_has_elapsed_us(rt, &d->timer, d->period * 1000.0f * 1000.0f)) {
        d->state = ns;
        tm_reset(rt, &d->timer);
    }
    return 0;
}

static int db_get(lua_State *L)
{
    db_obj *d = (db_obj *)luaL_checkudata(L, 1, "SignalDebounce");

    lua_pushboolean(L, d->state);
    return 1;
}

/* ---- registration (configureRusefiLuaClassHooks) ---- */
static void make_class(lua_State *L, const char *name, const luaL_Reg *methods,
                       lua_CFunction ctor, lua_CFunction gc)
{
    luaL_newmetatable(L, name);
    luaL_setfuncs(L, methods, 0);
    if (gc != NULL) {
        lua_pushcfunction(L, gc);
        lua_setfield(L, -2, "__gc");
    }
    lua_pushvalue(L, -1);
    lua_setfield(L, -2, "__index");
    lua_pop(L, 1);
    lua_newtable(L);
    lua_pushcfunction(L, ctor);
    lua_setfield(L, -2, "new");
    lua_setglobal(L, name);
}

void ce_lua_register_classes(lua_State *L)
{
    static const luaL_Reg timer_m[] = {
        { "reset", timer_reset }, { "getElapsedSeconds", timer_elapsed }, { NULL, NULL }
    };
    static const luaL_Reg sensor_m[] = {
        { "set", sensor_set }, { "setRedundant", sensor_set_redundant },
        { "setTimeout", sensor_set_timeout }, { "invalidate", sensor_invalidate },
        { NULL, NULL }
    };
    static const luaL_Reg biquad_m[] = {
        { "filter", bq_filter }, { "configureLowpass", bq_lowpass }, { NULL, NULL }
    };
    static const luaL_Reg pid_m[] = {
        { "get", pid_get }, { "setOffset", pid_set_offset }, { "reset", pid_reset },
        { NULL, NULL }
    };
    static const luaL_Reg ipid_m[] = {
        { "get", ipid_get }, { "setOffset", ipid_set_offset },
        { "setDerivativeFilterLoss", ipid_set_dloss },
        { "setAntiwindupFreq", ipid_set_awfreq }, { "reset", ipid_reset }, { NULL, NULL }
    };
    static const luaL_Reg db_m[] = {
        { "set", db_set }, { "get", db_get }, { NULL, NULL }
    };

    make_class(L, "Timer", timer_m, timer_new, NULL);
    make_class(L, "Sensor", sensor_m, sensor_new, sensor_gc);
    make_class(L, "Biquad", biquad_m, bq_new, NULL);
    make_class(L, "Pid", pid_m, pid_new, NULL);
    make_class(L, "IndustrialPid", ipid_m, ipid_new, NULL);
    make_class(L, "SignalDebounce", db_m, db_new, NULL);
}
