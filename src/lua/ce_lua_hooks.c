/* ce_lua_hooks.c - the functions a script can call (universal C).
 * Translated from rusEFI firmware/controllers/lua/lua_hooks.cpp (enumerateMainRusefiLuaHooks
 * and the static functions above it), lua_hooks_util.cpp (print, interpolate,
 * findCurveIndex, findTableIndex, findSetting, mcu_standby) and the CRC in
 * libfirmware util/src/crc.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * rusEFI registers each hook with luaaa-free C++ lambdas under #if guards for what the
 * firmware has; here every name is registered, and one whose host callback is missing does
 * what a hook does on a firmware built without that feature: nothing, or nil / 0 / false
 * as a result. The scripts then keep running instead of failing on a missing name.
 *
 * Deviations:
 *  - settings the hooks changed in the engine (setAirmass, setIdleRpm, setTimingAdd ...)
 *    are kept in ce_lua_env for the engine side to read, instead of in rusEFI's engine
 *    objects
 *  - criticalError() and std assertions are Lua errors; vin(17) is nil (rusEFI reads one
 *    byte past the array)
 *  - getCalibration / getOutput return nil for an unknown name (rusEFI returns whatever
 *    its generated lookup gives, NaN or 0)
 *  - the lazy hook registry and the board hook (boardConfigureLuaHooks) do not exist */
#include <string.h>
#include <stdio.h>
#include "lua.h"
#include "lauxlib.h"
#include "ce_cfg.h"
#include "ce_lua.h"
#include "ce_lua_int.h"
#include "ce_fmath.h"

#define HOST(L) (&ce_lua_of(L)->host)
#define ENV(L)  (&ce_lua_of(L)->env)
#define CFG(L)  (ce_lua_of(L)->c)

/* a hook that stores its number argument */
#define SET_NUM(fn, field) \
    static int fn(lua_State *L) { ENV(L)->field = luaL_checknumber(L, 1); return 0; }
/* a hook that stores its argument as a boolean */
#define SET_BOOL(fn, field) \
    static int fn(lua_State *L) { ENV(L)->field = lua_toboolean(L, 1); return 0; }

static void say(lua_State *L, const char *msg)
{
    const ce_lua_host *h = HOST(L);

    if (h->print != NULL)
        h->print(h->ctx, msg);
}

/* a tune field a script changes, as rusEFI's hooks write engineConfiguration: the live tune only,
   through the platform (ce_tune_set, the same rules as a TunerStudio write) */
static void set_config(lua_State *L, const char *name, float v)
{
    const ce_lua_host *h = HOST(L);

    if (h->config_set != NULL)
        (void)h->config_set(h->ctx, name, v);
}

/* ---- sensors and inputs ---- */
static int h_vin(lua_State *L)
{
    int i = (int)luaL_checkinteger(L, 1);

    if (i < 0 || i >= CE_LUA_VIN)
        lua_pushnil(L);
    else
        lua_pushinteger(L, (unsigned char)CFG(L)->vinNumber[i]);
    return 1;
}

static int h_readpin(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    const char *name = luaL_checkstring(L, 1);
    int v = h->read_pin != NULL ? h->read_pin(h->ctx, name) : -1;

    if (v < 0) {
        char b[80];

        ce_lua_snprintf(b, sizeof b, "LUA: invalid pin [%.40s]", name);
        say(L, b);
        lua_pushnil(L);
    } else {
        lua_pushinteger(L, v);
    }
    return 1;
}

/* getSensor(): the value when valid, nil otherwise */
static int push_sensor(lua_State *L, int idx)
{
    const ce_lua_host *h = HOST(L);
    float v;

    if (idx > 0 && idx < CE_LUA_NSENSOR && h->sensor != NULL && h->sensor(h->ctx, idx, &v))
        lua_pushnumber(L, v);
    else
        lua_pushnil(L);
    return 1;
}

static int h_get_aux_analog(lua_State *L)
{
    lua_Integer i = luaL_checkinteger(L, 1);

    /* CEFI: range checked before the addition (a script may pass any integer; the sum
       would overflow); outside the auxiliary inputs the value is nil */
    if (i < 0 || i >= CE_LUA_NAUXA) {
        lua_pushnil(L);
        return 1;
    }
    return push_sensor(L, (int)i + CE_LUA_S_AUXANALOG1);
}

static int h_get_sensor_by_index(lua_State *L)
{
    return push_sensor(L, (int)luaL_checkinteger(L, 1));
}

static int h_get_sensor(lua_State *L)
{
    const char *name = luaL_checkstring(L, 1);
    int idx = ce_lua_sensor_find(name);

    if (idx == 0)
        return luaL_error(L, "Invalid sensor type: %s", name);
    return push_sensor(L, idx);
}

static int h_get_sensor_raw(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int idx = (int)luaL_checkinteger(L, 1);
    float v = 0.0f;

    if (h->sensor_raw != NULL)
        (void)h->sensor_raw(h->ctx, idx, &v);
    lua_pushnumber(L, v);
    return 1;
}

static int h_has_sensor(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int idx = (int)luaL_checkinteger(L, 1);

    lua_pushboolean(L, h->has_sensor != NULL && h->has_sensor(h->ctx, idx));
    return 1;
}

/* getLuaArray(): the numbers of the table at paramIndex, 1.. until the first nil */
static int get_array(lua_State *L, int param, unsigned char *data, int size)
{
    int n = 0;

    luaL_checktype(L, param, LUA_TTABLE);
    for (;;) {
        int t;
        float val;

        lua_pushnumber(L, (float)(n + 1));
        t = lua_gettable(L, param);
        val = lua_tonumber(L, -1);
        if (t == LUA_TNIL) {                 /* the end of the array */
            lua_pop(L, 1);
            break;
        }
        if (t != LUA_TNUMBER)
            return luaL_error(L, "Unexpected data at position %d", n);
        lua_pop(L, 1);
        n++;
        if (n > size)
            return luaL_error(L, "Input array longer than buffer");
        data[n - 1] = (unsigned char)ce_f2u(val);
    }
    return n;
}

static int h_get_digital(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int v = h->digital != NULL ? h->digital(h->ctx, (int)luaL_checkinteger(L, 1)) : -1;

    if (v < 0)
        lua_pushnil(L);                      /* "Return nil to indicate invalid parameter" */
    else
        lua_pushboolean(L, v);
    return 1;
}

static int h_get_aux_digital(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int idx = (int)luaL_checkinteger(L, 1);
    int v;

    if (idx < 0 || idx >= CE_LUA_NDIN || h->aux_digital == NULL) {
        lua_pushnil(L);
        return 1;
    }
    v = h->aux_digital(h->ctx, idx);
    if (v < 0)
        lua_pushnil(L);                      /* no pin configured */
    else
        lua_pushboolean(L, v);
    return 1;
}

static int h_get_airmass(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int mode = lua_gettop(L) == 0 ? -1 : (int)luaL_checkinteger(L, 1);

    if (h->airmass == NULL)
        return luaL_error(L, "null airmass");
    lua_pushnumber(L, h->airmass(h->ctx, mode));
    return 1;
}

static int h_set_airmass(lua_State *L)
{
    ce_lua_env *e = ENV(L);
    float a = luaL_checknumber(L, 1);
    float load = luaL_checknumber(L, 2);

    e->airmass = ce_fclamp(a, 0.0f, 10.0f);              /* clampF(0, airmass, 10) */
    e->airmass_load = ce_fclamp(load, 0.0f, 1000.0f);
    e->airmass_set = 1;
    return 0;
}

static int h_get_engine_state(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    lua_pushinteger(L, h->engine_state != NULL ? h->engine_state(h->ctx) : 0);
    return 1;
}

static int h_get_torque(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    lua_pushnumber(L, h->torque != NULL ? h->torque(h->ctx) : 0.0f);
    return 1;
}

static int h_get_gp_pwm(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int i = (int)luaL_checkinteger(L, 1);

    lua_pushnumber(L, h->gp_pwm != NULL ? h->gp_pwm(h->ctx, i) : 0.0f);
    return 1;
}

static int h_get_etb_target(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    lua_pushnumber(L, h->etb_target != NULL ? h->etb_target(h->ctx) : 0.0f);
    return 1;
}

static int consumed(lua_State *L, int what)
{
    const ce_lua_host *h = HOST(L);

    lua_pushnumber(L, h->consumed_grams != NULL ? h->consumed_grams(h->ctx, what) : 0.0f);
    return 1;
}

static int h_consumed_grams(lua_State *L) { return consumed(L, 0); }
static int h_consumed_remainder(lua_State *L) { return consumed(L, 1); }
static int h_consumption_gps(lua_State *L) { return consumed(L, 2); }

static int h_reset_odometer(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    if (h->reset_odometer != NULL)
        h->reset_odometer(h->ctx);
    return 0;
}

static int fan_state(lua_State *L, int which)
{
    const ce_lua_host *h = HOST(L);

    lua_pushboolean(L, h->fan != NULL && h->fan(h->ctx, which));
    return 1;
}

static int h_get_fan(lua_State *L) { return fan_state(L, 0); }
static int h_get_fan2(lua_State *L) { return fan_state(L, 1); }
static int h_get_ac_relay(lua_State *L) { return fan_state(L, 2); }

static int h_time_since_ac(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    lua_pushnumber(L, h->time_since_ac_ms != NULL ? h->time_since_ac_ms(h->ctx) : 0.0f);
    return 1;
}

static int h_time_since_trigger(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    lua_pushinteger(L, h->time_since_trigger_ms != NULL ? h->time_since_trigger_ms(h->ctx) : 0);
    return 1;
}

static int h_seconds_since_ts(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    lua_pushinteger(L, h->seconds_since_ts != NULL ? h->seconds_since_ts(h->ctx) : 0);
    return 1;
}

static int h_ts_button_count(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int i = (int)luaL_checkinteger(L, 1);

    if (i < 1 || i > CE_LUA_NBUTTON)
        return luaL_error(L, "Invalid button index: %d", i);
    lua_pushinteger(L, h->ts_button_count != NULL ? h->ts_button_count(h->ctx, i - 1) : 0);
    return 1;
}

static float nan_f(void)
{
    static const p_u32 bits = 0x7FC00000UL;
    float f;

    memcpy(&f, &bits, sizeof(f));
    return f;
}

/* SENT sensors: rusEFI has the hooks with EFI_SENT_SUPPORT only; 0 where the platform has no SENT input */
static int h_get_sent_value(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int in = (int)luaL_checkinteger(L, 1);
    p_u16 s0 = 0, s1 = 0;
    int r = h->sent != NULL ? h->sent(h->ctx, in, &s0, &s1) : -1;

    lua_pushnumber(L, r == 0 ? nan_f() : (float)s0);
    return 1;
}

static int h_get_sent_values(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int in = (int)luaL_checkinteger(L, 1);
    p_u16 s0 = 0, s1 = 0;

    if (h->sent != NULL)
        (void)h->sent(h->ctx, in, &s0, &s1);
    lua_pushinteger(L, (lua_Integer)s0);        /* rusEFI: whatever was on the stack without a frame */
    lua_pushinteger(L, (lua_Integer)s1);
    return 2;
}

/* ---- tune access ---- */
static int h_table3d(lua_State *L)
{
    int idx = (int)luaL_checkinteger(L, 1);
    float x = luaL_checknumber(L, 2);
    float y = luaL_checknumber(L, 3);

    lua_pushnumber(L, ce_lua_table_value(CFG(L), idx - 1, x, y));
    return 1;
}

static int h_curve(lua_State *L)
{
    int idx = (int)luaL_checkinteger(L, 1);
    float x = luaL_checknumber(L, 2);

    lua_pushnumber(L, ce_lua_curve_value(CFG(L), idx - 1, x));
    return 1;
}

static int h_find_curve(lua_State *L)
{
    int i = ce_lua_find_curve(CFG(L), luaL_checkstring(L, 1));

    if (i < 0)
        lua_pushnil(L);
    else
        lua_pushnumber(L, (float)(i + 1));   /* "TS counts curve from 1" */
    return 1;
}

static int h_find_table(lua_State *L)
{
    int i = ce_lua_find_table(CFG(L), luaL_checkstring(L, 1));

    if (i < 0)
        lua_pushnil(L);
    else
        lua_pushnumber(L, (float)(i + 1));
    return 1;
}

static int h_find_setting(lua_State *L)
{
    const char *name = luaL_checkstring(L, 1);
    float def = luaL_checknumber(L, 2);
    int i = ce_lua_find_setting(CFG(L), name);

    lua_pushnumber(L, i < 0 ? def : ce_lua_setting(CFG(L), i));
    return 1;
}

static int h_get_calibration(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    float v;

    if (h->config_get != NULL && h->config_get(h->ctx, luaL_checkstring(L, 1), &v))
        lua_pushnumber(L, v);
    else
        lua_pushnil(L);
    return 1;
}

static int h_set_calibration(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    const char *name = luaL_checkstring(L, 1);
    float v = luaL_checknumber(L, 2);
    int incr = lua_toboolean(L, 3);
    char b[100];

    if (h->config_set != NULL && h->config_set(h->ctx, name, v))
        ce_lua_snprintf(b, sizeof b, "LUA: applying [%.40s]", name);
    else
        ce_lua_snprintf(b, sizeof b, "LUA: invalid calibration key [%.40s]", name);
    say(L, b);
    if (incr && h->config_version_bump != NULL)
        h->config_version_bump(h->ctx);
    return 0;
}

static int h_get_output(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    float v;

    if (h->output != NULL && h->output(h->ctx, luaL_checkstring(L, 1), &v))
        lua_pushnumber(L, v);
    else
        lua_pushnil(L);
    return 1;
}

static int h_burn(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    if (h->burn != NULL)
        h->burn(h->ctx);
    return 0;
}

static int h_config_version(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    lua_pushinteger(L, h->config_version != NULL ? h->config_version(h->ctx) : 0);
    return 1;
}

/* ---- overrides ---- */
SET_NUM(h_set_timing_add, timing_add)
SET_NUM(h_set_timing_mult, timing_mult)
SET_NUM(h_set_fuel_add, fuel_add)
SET_NUM(h_set_fuel_mult, fuel_mult)
SET_NUM(h_set_idle_add, idle_add)
SET_NUM(h_set_etb_add, etb_add)
SET_NUM(h_set_ewg_add, ewg_add)
SET_NUM(h_set_boost_target_add, boost_target_add)
SET_NUM(h_set_boost_target_mult, boost_target_mult)
SET_NUM(h_set_boost_duty_add, boost_duty_add)
SET_NUM(h_set_spark_skip, spark_skip)
SET_NUM(h_set_spark_hard_skip, spark_hard_skip)
SET_NUM(h_set_engine_torque, engine_torque)
SET_BOOL(h_set_etb_disabled, etb_disabled)
SET_BOOL(h_set_ign_disabled, ign_cut)
SET_BOOL(h_set_fuel_disabled, fuel_cut)
SET_BOOL(h_set_dfco_disabled, dfco_disabled)
SET_BOOL(h_set_clutch_up, clutch_up)
SET_BOOL(h_set_clutch_down, clutch_down)
SET_BOOL(h_set_brake, brake)
SET_BOOL(h_set_ac_request, ac_request)
SET_BOOL(h_set_ac_disabled, ac_disabled)
SET_BOOL(h_set_torque_reduction, torque_reduction)
SET_BOOL(h_enable_can_tx, can_tx_enabled)

static int h_set_launch_trigger(lua_State *L)
{
    ENV(L)->launch_trigger = (int)luaL_checkinteger(L, 1);
    return 0;
}

static int h_set_rolling_launch(lua_State *L)
{
    ENV(L)->rolling_launch = (int)luaL_checkinteger(L, 1);
    return 0;
}

static int h_set_rolling_idle(lua_State *L)
{
    ENV(L)->rolling_idle = (int)luaL_checkinteger(L, 1);
    return 0;
}

static int h_set_park_neutral(lua_State *L)
{
    luaL_checktype(L, 1, LUA_TBOOLEAN);      /* "Lua treats numeric zero as truthy" */
    ENV(L)->park_neutral = lua_toboolean(L, 1);
    return 0;
}

static int h_set_idle_rpm(lua_State *L)
{
    ENV(L)->idle_rpm = luaL_checknumber(L, 1);
    return 0;
}

/* [tag:lua_accel_enrichment] grams, finite and >= 0 (setLuaEnrichment) */
static int h_set_accel_enrichment(lua_State *L)
{
    float g = luaL_checknumber(L, 1);

    luaL_argcheck(L, ce_fisfinite(g) && g >= 0.0f, 1, "finite g>=0");
    ENV(L)->accel_enrichment = g;
    ENV(L)->accel_set = 1;
    return 0;
}

static int h_set_dash_light(lua_State *L)
{
    int i = (int)luaL_checkinteger(L, 1);
    int state = lua_toboolean(L, 2);

    if (i < 0 || i > 4)
        return luaL_error(L, "setDashLight invalid index %d, expected 0..4", i);
    ENV(L)->dash[i] = state;
    return 0;
}

static int h_set_lua_gauge(lua_State *L)
{
    ce_lua_env *e = ENV(L);
    int i = (int)luaL_checkinteger(L, 1) - 1;
    float v = luaL_checknumber(L, 2);

    if (i < 0 || i >= CE_LUA_NGAUGE)
        return 0;
    e->gauge[i] = v;
    e->gauge_valid[i] = 1;
    return 0;
}

static int h_self_stimulate(lua_State *L)
{
    int rpm = (int)luaL_checkinteger(L, 1);

    ENV(L)->self_stim_rpm = rpm < 1 ? 0 : rpm;
    return 0;
}

static int h_start_cranking(lua_State *L)
{
    ENV(L)->start_cranking = 1;
    /* rusEFI startCrankingEngine -> doStartCranking -> cancelStop(): the starter engaging
       ends a stopEngine() window (the only place rusEFI cancels it). Deviation: rusEFI calls
       cancelStop() only when the starter was not already engaged (!wasStarterEngaged); cefi
       has no starter output, so every call counts as a new engagement. */
    ce_lua_stop_cancel(ce_lua_of(L));
    return 0;
}

static int h_stop_engine(lua_State *L)
{
    ce_lua *rt = ce_lua_of(L);

    /* rusEFI ShutdownController::stopEngine(): (re)starts the window */
    rt->stop_requested = 1;
    rt->stop_t_us = ce_lua_now(rt);
    return 0;
}

static int h_is_stop_requested(lua_State *L)
{
    /* rusEFI isEngineStop(now): inside the window, not a latch */
    lua_pushboolean(L, ce_lua_stop_window(ce_lua_of(L)));
    return 1;
}

static int h_is_firmware_error(lua_State *L)
{
    lua_pushboolean(L, 0);
    return 1;
}

static int h_restart_etb(lua_State *L)
{
    ENV(L)->etb_restart = 1;
    return 0;
}

static int h_nothing(lua_State *L)
{
    (void)L;
    return 0;
}

static int h_standby(lua_State *L)
{
    const ce_lua_host *h = HOST(L);

    if (h->standby != NULL)
        h->standby(h->ctx);
    return 0;
}

/* ---- PWM and DAC ---- */
/* luaL_checkPwmIndex(): 0 based */
static int pwm_index(lua_State *L, int pos)
{
    int ch = (int)luaL_checkinteger(L, pos);

    if (ch < 0 || ch >= CE_LUA_NPWM)
        return luaL_error(L, "setPwmDuty invalid channel %d", ch);
    return ch;
}

static float clampf(float v, float lo, float hi)
{
    return ce_fclamp(v, lo, hi);
}

static int h_start_pwm(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int ch = pwm_index(L, 1);
    float freq = luaL_checknumber(L, 2);
    float duty = luaL_checknumber(L, 3);

    if (!(duty >= 0.0f && duty <= 1.0f))     /* PWM_MAX_DUTY */
        return luaL_error(L, "Duty parameter should be from 0 to 1");
    if (h->pwm_start != NULL)
        h->pwm_start(h->ctx, ch, clampf(freq, 1.0f, 1000.0f), duty);  /* "clamp to 1..1000 hz" */
    return 0;
}

static int h_set_pwm_duty(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int ch = pwm_index(L, 1);
    float duty = luaL_checknumber(L, 2);

    if (h->pwm_duty != NULL)
        h->pwm_duty(h->ctx, ch, clampf(duty, 0.0f, 1.0f));
    return 0;
}

static int h_set_pwm_freq(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int ch = pwm_index(L, 1);
    float freq = luaL_checknumber(L, 2);

    if (h->pwm_freq != NULL)
        h->pwm_freq(h->ctx, ch, clampf(freq, 1.0f, 1000.0f));
    return 0;
}

static int h_set_dac(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int ch = (int)luaL_checkinteger(L, 1);
    float v = luaL_checknumber(L, 2);

    if (h->dac != NULL)
        h->dac(h->ctx, ch, v);
    return 0;
}

/* the I2C DAC hooks exist with LUA_I2C_DAC only: cefi has no such driver */
static int h_i2c_false(lua_State *L)
{
    lua_pushboolean(L, 0);
    return 1;
}

/* ---- CAN ---- */
static int can_bus(lua_State *L)
{
    int ch = (int)luaL_checkinteger(L, 1);

    luaL_argcheck(L, ch >= 1 && ch <= CE_LUA_NBUS, 1, "Invalid bus index");
    return ch - 1;
}

static int h_tx_can(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int bus, ext, data_idx, dlc = 0;
    p_s32 id;
    ce_lua_frame f;

    if (lua_gettop(L) == 2) {
        bus = 0;
        id = (p_s32)luaL_checkinteger(L, 1);
        ext = 0;
        data_idx = 2;
    } else {
        bus = can_bus(L);
        id = (p_s32)luaL_checkinteger(L, 2);
        ext = (int)luaL_checkinteger(L, 3);
        data_idx = 4;
    }
    if (ext == 0)
        luaL_argcheck(L, id <= 0x7FF, 2, "ID specified is greater than max std ID");
    else
        luaL_argcheck(L, id <= 0x1FFFFFFFL, 2, "ID specified is greater than max ext ID");
    memset(&f, 0, sizeof f);
    f.id = (p_u32)id;
    f.ext = ext != 0;
    /* "there is no way to inspect the length of a table": count until the first nil */
    luaL_checktype(L, data_idx, LUA_TTABLE);
    for (;;) {
        int t;
        float val;

        lua_pushnumber(L, (float)(dlc + 1));
        t = lua_gettable(L, data_idx);
        val = lua_tonumber(L, -1);
        if (t == LUA_TNIL) {
            lua_pop(L, 1);
            break;
        }
        if (t != LUA_TNUMBER)
            return luaL_error(L, "Unexpected CAN data at position %d", dlc);
        lua_pop(L, 1);
        dlc++;
        if (dlc > 8)
            return luaL_error(L, "CAN frame length cannot be longer than 8");
        f.d[dlc - 1] = (unsigned char)ce_f2u(val);
    }
    f.len = dlc;
    if (ENV(L)->can_tx_enabled && h->can_tx != NULL)
        (void)h->can_tx(h->ctx, bus, &f);
    return 0;
}

static int h_can_set_baud(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int bus = can_bus(L);
    int baud = (int)luaL_checkinteger(L, 2);

    if (h->can_set_baud != NULL && h->can_set_baud(h->ctx, bus, baud) < 0)
        return luaL_error(L, "Failed to change CAN%d baudrate to %d", bus + 1, baud);
    return 0;
}

static int h_can_set_listen(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    int bus = can_bus(L);
    int listen = lua_toboolean(L, 2);

    if (h->can_set_listen != NULL && h->can_set_listen(h->ctx, bus, listen) < 0)
        return luaL_error(L, "Failed to change CAN%d listen-only mode to %d", bus + 1, listen);
    return 0;
}

static int is_function(lua_State *L, int idx)
{
    return lua_type(L, idx) == LUA_TFUNCTION;
}

static int get_func(lua_State *L)
{
    if (!is_function(L, 1))
        return luaL_error(L, "expected function");
    return luaL_ref(L, LUA_REGISTRYINDEX);
}

static void add_filter(lua_State *L, p_u32 id, p_u32 mask, int bus, int cb)
{
    if (!ce_lua_can_add_filter(ce_lua_of(L), id, mask, bus, cb))
        luaL_error(L, "Too many Lua CAN RX filters");
}

static int h_can_rx_add(lua_State *L)
{
    p_u32 eid;
    int bus = CE_LUA_ANY_BUS;
    int cb = CE_LUA_NO_CALLBACK;
    int n = lua_gettop(L);

    switch (n) {
    case 1:                                   /* canRxAdd(id) */
        eid = (p_u32)luaL_checkinteger(L, 1);
        break;
    case 2:
        if (is_function(L, 2)) {              /* canRxAdd(id, callback) */
            eid = (p_u32)luaL_checkinteger(L, 1);
            lua_remove(L, 1);
            cb = get_func(L);
        } else {                              /* canRxAdd(bus, id) */
            bus = can_bus(L);
            eid = (p_u32)luaL_checkinteger(L, 2);
        }
        break;
    case 3:                                   /* canRxAdd(bus, id, callback) */
        bus = can_bus(L);
        eid = (p_u32)luaL_checkinteger(L, 2);
        lua_remove(L, 1);
        lua_remove(L, 1);
        cb = get_func(L);
        break;
    default:
        return luaL_error(L, "Wrong number of arguments to canRxAdd. Got %d, expected 1, 2, or 3.", n);
    }
    add_filter(L, eid, CE_LUA_FILTER_SPECIFIC, bus, cb);
    return 0;
}

static int h_can_rx_add_mask(lua_State *L)
{
    p_u32 eid;
    p_u32 mask;
    int bus = CE_LUA_ANY_BUS;
    int cb = CE_LUA_NO_CALLBACK;
    int n = lua_gettop(L);

    switch (n) {
    case 2:                                   /* canRxAddMask(id, mask) */
        eid = (p_u32)luaL_checkinteger(L, 1);
        mask = (p_u32)luaL_checkinteger(L, 2);
        break;
    case 3:
        if (is_function(L, 3)) {              /* canRxAddMask(id, mask, callback) */
            eid = (p_u32)luaL_checkinteger(L, 1);
            mask = (p_u32)luaL_checkinteger(L, 2);
            lua_remove(L, 1);
            lua_remove(L, 1);
            cb = get_func(L);
        } else {                              /* canRxAddMask(bus, id, mask) */
            bus = can_bus(L);
            eid = (p_u32)luaL_checkinteger(L, 2);
            mask = (p_u32)luaL_checkinteger(L, 3);
        }
        break;
    case 4:                                   /* canRxAddMask(bus, id, mask, callback) */
        bus = can_bus(L);
        eid = (p_u32)luaL_checkinteger(L, 2);
        mask = (p_u32)luaL_checkinteger(L, 3);
        lua_remove(L, 1);
        lua_remove(L, 1);
        lua_remove(L, 1);
        cb = get_func(L);
        break;
    default:
        return luaL_error(L, "Wrong number of arguments to canRxAddMask. Got %d, expected 2, 3, or 4.", n);
    }
    add_filter(L, eid, mask, bus, cb);
    return 0;
}

static int h_enable_can_rx_workaround(lua_State *L)
{
    set_config(L, "luaCanRxWorkaround", 1.0f);   /* "that's about global_can_data" */
    return 0;
}

static int h_get_can_rx_dropped(lua_State *L)
{
    lua_pushinteger(L, (lua_Integer)ce_lua_of(L)->rx_dropped);
    return 1;
}

static int h_disable_ext_can_broadcast(lua_State *L)
{
    set_config(L, "enableExtendedCanBroadcast", 0.0f);
    return 0;
}

static int h_get_can_baud(lua_State *L)
{
    int idx = (int)luaL_checkinteger(L, 1);

    float v;
    const ce_lua_host *h = HOST(L);

    /* canBaudRate / can2BaudRate (can_baudrate_e); the CAN port declares them, until then
       rusEFI's default B500KBPS (6) */
    if (h->config_get == NULL || !h->config_get(h->ctx, idx == 1 ? "canBaudRate" : "can2BaudRate", &v))
        v = 6.0f;
    lua_pushinteger(L, (lua_Integer)v);
    return 1;
}

/* crc8(): SAE J1850, polynomial 0x1D, initial and final xor 0xFF */
static int h_crc8_j1850(lua_State *L)
{
    unsigned char data[8];
    int n = get_array(L, 1, data, (int)sizeof data);
    int trim = (int)luaL_checkinteger(L, 2);
    unsigned crc = 0xFFu;
    int i, k;

    if (trim < n)
        n = trim;
    if (n < 0)
        n = 0;
    for (i = 0; i < n; i++) {
        crc ^= data[i];
        for (k = 0; k < 8; k++)
            crc = (crc & 0x80u) ? ((crc << 1) ^ 0x1Du) & 0xFFu : (crc << 1) & 0xFFu;
    }
    lua_pushinteger(L, (int)((crc & 0xFFu) ^ 0xFFu));
    return 1;
}

/* ---- utilities ---- */
static int h_print(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    const char *msg = luaL_checkstring(L, 1);
    char b[260];

    /* one line holds 255 characters with the "LUA: " prefix (LogLineBuffer) */
    ce_lua_snprintf(b, sizeof b, "LUA: %.245s", msg);
    if (h->print != NULL)
        h->print(h->ctx, b);
    return 0;
}

static int h_interpolate(lua_State *L)
{
    float x1 = luaL_checknumber(L, 1);
    float y1 = luaL_checknumber(L, 2);
    float x2 = luaL_checknumber(L, 3);
    float y2 = luaL_checknumber(L, 4);
    float x = luaL_checknumber(L, 5);

    lua_pushnumber(L, ce_lua_interpolate(x1, y1, x2, y2, x));
    return 1;
}

static int h_random(lua_State *L)
{
    lua_pushnumber(L, ce_lua_random(ce_lua_of(L)));
    return 1;
}

static int h_advance_time_us(lua_State *L)
{
    const ce_lua_host *h = HOST(L);
    float us = luaL_checknumber(L, 1);

    if (h->advance_us != NULL) {
        int n = (int)ce_f2i(us);

        h->advance_us(h->ctx, n);
        /* a jump of the (test) clock is not script run time: the time limit starts again */
        ce_lua_of(L)->t_start += (p_u32)n;
    }
    return 0;
}

void ce_lua_register_hooks(lua_State *L)
{
    static const luaL_Reg hooks[] = {
        { "random", h_random },
        { "print", h_print },
        { "interpolate", h_interpolate },
        { "findCurveIndex", h_find_curve },
        { "findTableIndex", h_find_table },
        { "findSetting", h_find_setting },
        { "mcu_standby", h_standby },
        { "readPin", h_readpin },
        { "startCrankingEngine", h_start_cranking },
        { "vin", h_vin },
        { "getAuxAnalog", h_get_aux_analog },
        { "getSensorByIndex", h_get_sensor_by_index },
        { "getSensor", h_get_sensor },
        { "getSensorRaw", h_get_sensor_raw },
        { "hasSensor", h_has_sensor },
        { "getConsumedGrams", h_consumed_grams },
        { "getConsumedGramsRemainder", h_consumed_remainder },
        { "getConsumptionGramPerSecond", h_consumption_gps },
        { "resetOdometer", h_reset_odometer },
        { "table3d", h_table3d },
        { "secondsSinceTsActivity", h_seconds_since_ts },
        { "curve", h_curve },
        { "getTsButtonCount", h_ts_button_count },
        { "getSentValue", h_get_sent_value },
        { "getSentValues", h_get_sent_values },
        { "setSparkSkipRatio", h_set_spark_skip },
        { "setSparkHardSkipRatio", h_set_spark_hard_skip },
        { "setRollingLaunchTrigger", h_set_rolling_launch },
        { "setLaunchTrigger", h_set_launch_trigger },
        { "setRollingIdleTrigger", h_set_rolling_idle },
        { "selfStimulateRPM", h_self_stimulate },
        { "setLuaGauge", h_set_lua_gauge },
        { "enableCanTx", h_enable_can_tx },
        { "enableCanRxWorkaround", h_enable_can_rx_workaround },
        { "getCanRxDropped", h_get_can_rx_dropped },
        { "disableExtendedCanBroadcast", h_disable_ext_can_broadcast },
        { "getCanBaudRate", h_get_can_baud },
        { "setEngineTorque", h_set_engine_torque },
        { "getGpPwm", h_get_gp_pwm },
        { "getEtbTarget", h_get_etb_target },
        { "restartEtb", h_restart_etb },
        { "crc8_j1850", h_crc8_j1850 },
        { "setBoostTargetAdd", h_set_boost_target_add },
        { "setBoostTargetMult", h_set_boost_target_mult },
        { "setBoostDutyAdd", h_set_boost_duty_add },
        { "setParkNeutral", h_set_park_neutral },
        { "setIdleAdd", h_set_idle_add },
        { "setIdleRpm", h_set_idle_rpm },
        { "setTimingAdd", h_set_timing_add },
        { "setTimingMult", h_set_timing_mult },
        { "setFuelAdd", h_set_fuel_add },
        { "setFuelMult", h_set_fuel_mult },
        { "setAccelEnrichment", h_set_accel_enrichment },
        { "setEtbAdd", h_set_etb_add },
        { "setEwgAdd", h_set_ewg_add },
        { "setEtbDisabled", h_set_etb_disabled },
        { "setIgnDisabled", h_set_ign_disabled },
        { "setFuelDisabled", h_set_fuel_disabled },
        { "setDfcoDisabled", h_set_dfco_disabled },
        { "setClutchUpState", h_set_clutch_up },
        { "setClutchDownState", h_set_clutch_down },
        { "setBrakePedalState", h_set_brake },
        { "setAcRequestState", h_set_ac_request },
        { "setDashLight", h_set_dash_light },
        { "getTorque", h_get_torque },
        { "setTorqueReductionState", h_set_torque_reduction },
        { "getCalibration", h_get_calibration },
        { "getOutput", h_get_output },
        { "getEngineState", h_get_engine_state },
        { "setCalibration", h_set_calibration },
        { "burnconfig", h_burn },
        { "getGlobalConfigurationVersion", h_config_version },
        { "setAcDisabled", h_set_ac_disabled },
        { "getTimeSinceAcToggleMs", h_time_since_ac },
        { "startPwm", h_start_pwm },
        { "setPwmDuty", h_set_pwm_duty },
        { "setPwmFreq", h_set_pwm_freq },
        { "getFan", h_get_fan },
        { "getFan2", h_get_fan2 },
        { "getAcRelay", h_get_ac_relay },
        { "getDigital", h_get_digital },
        { "getAuxDigital", h_get_aux_digital },
        { "getAirmass", h_get_airmass },
        { "setAirmass", h_set_airmass },
        { "isFirmwareError", h_is_firmware_error },
        { "stopEngine", h_stop_engine },
        { "isEngineStopRequested", h_is_stop_requested },
        { "getTimeSinceTriggerEventMs", h_time_since_trigger },
        { "canRxAdd", h_can_rx_add },
        { "canRxAddMask", h_can_rx_add_mask },
        { "txCan", h_tx_can },
        { "canSetBaud", h_can_set_baud },
        { "canSetListenMode", h_can_set_listen },
        { "hellenEnablePower", h_nothing },
        { "hellenDisablePower", h_nothing },
        { "setDacVoltage", h_set_dac },
        { "initI2cDac", h_i2c_false },
        { "setI2cDac", h_i2c_false },
        { "setI2cDacVoltage", h_i2c_false },
        { "setI2cDacChannels", h_i2c_false },
        { NULL, NULL }
    };

    lua_pushglobaltable(L);
    luaL_setfuncs(L, hooks, 0);
    if (ce_lua_of(L)->host.advance_us != NULL) {
        lua_pushcfunction(L, h_advance_time_us);
        lua_setfield(L, -2, "advanceTimeUs");
    }
    lua_pop(L, 1);
}
