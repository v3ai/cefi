/* ce_lua_eng.c - Lua scripting on the cefi engine (universal C). The rusEFI sensor,
 * output and calibration lookups (lua_hooks.cpp getSensor*, value_lookup.cpp /
 * lua/generated) are cefi's: sensors come from ce_engine, getOutput() reads the output
 * channels by name (ce_och_fields), getCalibration()/setCalibration() the tune scalars by
 * name (ce_cfg_fields). Translated in spirit from rusEFI firmware/controllers/lua/
 * lua_hooks.cpp and value_lookup.cpp at 4185dc5, (C) rusEFI contributors, GPL v3; the
 * data is cefi's, so only the behaviour is rusEFI's.
 *
 * What a script sees:
 *  - getSensor(name) / getSensorByIndex(i) use rusEFI's SensorType numbers and names (see
 *    ce_lua_sens.c); cefi has values for Clt, Iat, Rpm, Map, Maf, Tps1 (and Tps1Primary),
 *    BatteryVoltage, VehicleSpeed, Lambda1, BarometricPressure, FuelEthanolPercent,
 *    IdlePosition, IgnKeyVoltage, AuxAnalog1..3 (volts) and LuaGauge1..8. Every other
 *    index is nil unless a script made the sensor with Sensor.new(name).
 *  - getOutput(name) takes cefi's output channel names (rpm, map, clt, advance, ...), in
 *    the units the tuner shows, not rusEFI's names
 *  - getCalibration/setCalibration take the tune's field names (ce_tune_find: rusEFI's names
 *    for every field that came from rusEFI, cefi's for page 1); rusEFI's dotted names
 *    ("cranking.rpm") do not exist here. "name[3]" is element 3 of an array. A setCalibration is a
 *    tuner write (ce_tune_set): out of range or a restart field while the engine runs, it is held
 *    and the tune is unchanged until it can be applied; it changes the running tune only (a burn is
 *    the tuner's), so the next tuner write wins
 * What is applied to the engine, by ce_lua_eng_apply(): the timing add and multiplier,
 * the fuel add and multiplier (g per injection converted with the injector flow), the fuel
 * and spark cuts. The other setters keep their value in rt.env for the code that owns the
 * function (idle, boost, ETB, launch, A/C ...), which cefi's engine does not take yet. */
#include <string.h>
#include "ce_engine.h"
#include "ce_extdev.h"
#include "ce_can.h"
#include "ce_fmath.h"
#include "ce_math.h"
#include "ce_sens.h"
#include "ce_lua_eng.h"
#include "ce_lua_int.h"

#define BUILTIN_DEFAULT_TIMEOUT_MS 100u     /* LuaSensor: MS2NT(100) */

/* ---- name tables ---- */
static int ieq(const char *a, const char *b)
{
    for (;; a++, b++) {
        int ca = (unsigned char)*a, cb = (unsigned char)*b;

        if (ca >= 'A' && ca <= 'Z')
            ca += 'a' - 'A';
        if (cb >= 'A' && cb <= 'Z')
            cb += 'a' - 'A';
        if (ca != cb)
            return 0;
        if (ca == 0)
            return 1;
    }
}

static float scale_of(const char *s)
{
    float v;

    if (s == NULL || s[0] == '\0')
        return 1.0f;
    v = strtof_rusefi(s, NULL);
    return v;
}

/* output channels: ce_och_fields by name */
int ce_lua_eng_output(const ce_engine *e, const char *name, float *v)
{
    unsigned char b[CE_OCH_SIZE];
    int i;

    for (i = 0; i < ce_och_nfields; i++) {
        const ce_och_field *f = &ce_och_fields[i];
        p_u32 raw = 0;
        int sz, k;
        float x;

        if (!ieq(f->name, name))
            continue;
        ce_engine_och(e, b);
        sz = ce_type_size(f->type);
        for (k = sz - 1; k >= 0; k--)
            raw = (raw << 8) | b[f->offset + k];
        if (f->type[0] == 'S') {
            p_s32 s;

            if (sz == 1)
                s = (raw & 0x80UL) ? (p_s32)raw - 256L : (p_s32)raw;
            else if (sz == 2)
                s = (raw & 0x8000UL) ? (p_s32)raw - 65536L : (p_s32)raw;
            else
                s = raw >= 0x80000000UL ? -(p_s32)(0xFFFFFFFFUL - raw) - 1L : (p_s32)raw;
            x = (float)s;
        } else {
            x = (float)raw;
        }
        *v = x * scale_of(f->scale);
        return 1;
    }
    return 0;
}

/* a tune field by name through ce_tune (R5): "name" or "name[i]"; 1 if it exists */
static int cfg_find(const char *name, int *field, int *idx)
{
    char b[64];
    size_t n = strlen(name), k;

    *idx = 0;
    for (k = 0; k < n && name[k] != '['; k++)
        ;
    if (k >= sizeof b)
        return 0;
    memcpy(b, name, k);
    b[k] = '\0';
    if (k < n) {
        size_t j = k + 1;
        long v = 0;

        if (j >= n || name[j] < '0' || name[j] > '9')
            return 0;
        for (; j < n && name[j] >= '0' && name[j] <= '9' && v < 100000L; j++)
            v = v * 10L + (long)(name[j] - '0');
        if (j != n - 1u || name[j] != ']')
            return 0;
        *idx = (int)v;
    }
    *field = ce_tune_find(b);
    return *field >= 0;
}

int ce_lua_eng_cfg_get(const ce_tune *t, const char *name, float *v)
{
    int f, i;

    return cfg_find(name, &f, &i) && ce_tune_get(t, f, i, v);
}

/* 1 if the write was taken (applied, or held for the engine to stop / for the range), 0 if the name,
   the index or the hold refused it */
int ce_lua_eng_cfg_set(ce_tune *t, const char *name, float v, p_u32 ms)
{
    int f, i;

    return cfg_find(name, &f, &i) && ce_tune_set(t, f, i, v, ms) != CE_TUNE_REFUSED;
}

/* ---- sensors ---- */
static int builtin(ce_lua_eng *g, int idx, float *v)
{
    const ce_engine *e = g->e;
    p_u32 st = e->status;

    switch (idx) {
    case CE_ST_Clt:  if (st & CE_ST_CLT_FAIL) return 0; *v = (float)e->clt10 / 10.0f; return 1;
    case CE_ST_Iat:  if (st & CE_ST_IAT_FAIL) return 0; *v = (float)e->iat10 / 10.0f; return 1;
    case CE_ST_Rpm:  *v = (float)e->rpm; return 1;
    case CE_ST_Map:  if (st & CE_ST_MAP_FAIL) return 0; *v = (float)e->map10 / 10.0f; return 1;
    case CE_ST_Maf:  *v = (float)e->maf10 / 10.0f; return 1;
    case CE_ST_Tps1: case CE_ST_Tps1Primary:
        if (st & CE_ST_TPS_FAIL) return 0;
        *v = (float)e->tps10 / 10.0f;
        return 1;
    case CE_ST_Lambda1: if (!e->lam_ok) return 0; *v = (float)e->lam_meas / 1000.0f; return 1;
    case CE_ST_IdlePosition: *v = (float)e->idle_pos10 / 10.0f; return 1;
    case CE_ST_FuelEthanolPercent: if (st & CE_ST_FLEX_FAIL) return 0; *v = (float)e->eth; return 1;
    case CE_ST_BatteryVoltage: *v = (float)e->vbat / 1000.0f; return 1;
    case CE_ST_BarometricPressure: *v = (float)e->baro10 / 10.0f; return 1;
    case CE_ST_VehicleSpeed: *v = (float)e->speed10 / 10.0f; return 1;
    case CE_ST_IgnKeyVoltage: *v = (float)e->vign / 1000.0f; return 1;
    default:
        break;
    }
    if (idx >= CE_ST_AuxAnalog1 && idx < CE_ST_AuxAnalog1 + 3) {
        *v = (float)e->mv[CE_AN_AUX1 + (idx - CE_ST_AuxAnalog1)] / 1000.0f;
        return 1;
    }
    if (idx >= CE_ST_LuaGauge1 && idx < CE_ST_LuaGauge1 + CE_LUA_NGAUGE) {
        int k = idx - CE_ST_LuaGauge1;

        if (!g->rt.env.gauge_valid[k])
            return 0;
        *v = g->rt.env.gauge[k];
        return 1;
    }
    return 0;
}

/* CEFI: a built-in sensor cefi has no input configured for does not exist (rusEFI: no
   sensor registered), so a script can provide it with Sensor.new(). Script sensors are
   visible to scripts (getSensor) only; the engine does not read them. */
static int configured(const ce_lua_eng *g, int idx)
{
    const ce_cfg *c = g->cfg;

    if (c == NULL)
        return 1;
    switch (idx) {
    case CE_ST_Maf:          return c->load_mode == CE_LOAD_MAF;
    case CE_ST_Lambda1:      return c->lambda_src != CE_LAM_NONE;
    case CE_ST_VehicleSpeed: return c->vss_ppkm != 0u;
    default: return 1;
    }
}

int ce_lua_eng_sensor(ce_lua_eng *g, int idx, float *v)
{
    if (idx <= 0 || idx >= CE_LUA_NSENSOR)
        return 0;
    if (g->s_flag[idx] & 1u) {             /* made by a script */
        if (!(g->s_flag[idx] & 2u))
            return 0;
        if (g->s_timeout[idx] != 0 && g->ms - g->s_ms[idx] > g->s_timeout[idx])
            return 0;
        *v = g->s_val[idx];
        return 1;
    }
    return configured(g, idx) && builtin(g, idx, v);
}

/* ---- the host callbacks ---- */
static p_u32 h_now(void *c)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    /* the real clock when there is one: the cycle times and the time limits need time
       that passes inside a poll; else the time of the pass */
    return g->clock_us != NULL ? g->clock_us() : g->now_us;
}

static int h_sensor(void *c, int idx, float *v)
{
    return ce_lua_eng_sensor((ce_lua_eng *)c, idx, v);
}

static int h_sensor_raw(void *c, int idx, float *v)
{
    ce_lua_eng *g = (ce_lua_eng *)c;
    int pin;

    switch (idx) {
    case CE_ST_Clt: pin = CE_AN_CLT; break;
    case CE_ST_Iat: pin = CE_AN_IAT; break;
    case CE_ST_Map: pin = CE_AN_MAP; break;
    case CE_ST_Tps1: case CE_ST_Tps1Primary: pin = CE_AN_TPS; break;
    case CE_ST_BatteryVoltage: pin = CE_AN_VBAT; break;
    default:
        return 0;
    }
    *v = (float)g->e->mv[pin] / 1000.0f;
    return 1;
}

static int h_has_sensor(void *c, int idx)
{
    ce_lua_eng *g = (ce_lua_eng *)c;
    float v;

    if (idx <= 0 || idx >= CE_LUA_NSENSOR)
        return 0;
    if (g->s_flag[idx] & 1u)
        return 1;
    /* a sensor exists when cefi can give it a value (a failed one still exists) */
    if (!configured(g, idx))
        return 0;
    switch (idx) {
    case CE_ST_Clt: case CE_ST_Iat: case CE_ST_Rpm: case CE_ST_Map: case CE_ST_Maf: case CE_ST_Tps1:
    case CE_ST_Tps1Primary: case CE_ST_IdlePosition: case CE_ST_FuelEthanolPercent:
    case CE_ST_BatteryVoltage: case CE_ST_BarometricPressure: case CE_ST_VehicleSpeed:
    case CE_ST_IgnKeyVoltage:
        return 1;
    default:
        return builtin(g, idx, &v);
    }
}

static int h_sensor_op(void *c, int idx, int op, float v)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    if (idx <= 0 || idx >= CE_LUA_NSENSOR)
        return 0;
    switch (op) {
    case CE_LUA_SOP_REGISTER:
        g->s_flag[idx] = 1u;
        g->s_timeout[idx] = BUILTIN_DEFAULT_TIMEOUT_MS;
        break;
    case CE_LUA_SOP_SET:
        g->s_val[idx] = v;
        g->s_ms[idx] = g->ms;
        g->s_flag[idx] = (unsigned char)(g->s_flag[idx] | 2u);
        break;
    case CE_LUA_SOP_INVALIDATE:
        g->s_flag[idx] = (unsigned char)(g->s_flag[idx] & ~2u);
        break;
    case CE_LUA_SOP_REDUNDANT:
        g->s_flag[idx] = (unsigned char)(v > 0.5f ? (g->s_flag[idx] | 4u) : (g->s_flag[idx] & ~4u));
        break;
    case CE_LUA_SOP_TIMEOUT:
        g->s_timeout[idx] = ce_f2u(v);
        break;
    default:                                /* unregister */
        g->s_flag[idx] = 0;
        break;
    }
    return 1;
}

static int h_output(void *c, const char *name, float *v)
{
    return ce_lua_eng_output(((ce_lua_eng *)c)->e, name, v);
}

static int h_config_get(void *c, const char *name, float *v)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    return ce_lua_eng_cfg_get(g->tune, name, v);
}

static int h_config_set(void *c, const char *name, float v)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    /* rusEFI writes the live configuration. Here it is a tuner write: ce_tune_set keeps every
       element inside its limits and holds a restart field (the trigger, the cylinder count, the
       outputs) until the engine stops; the platform sees the change through the tune's versions */
    return ce_lua_eng_cfg_set(g->tune, name, v, g->ms);
}

static void h_config_bump(void *c)
{
    ((ce_lua_eng *)c)->config_version++;
}

static int h_config_version(void *c)
{
    return ((ce_lua_eng *)c)->config_version;
}

static int h_digital(void *c, int idx)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    switch (idx) {
    case 0: return (g->e->din & CE_DIN_CLUTCH) != 0;   /* clutch down */
    case 1: return 0;                                  /* clutch up: no input */
    case 2: return 0;                                  /* brake pedal: no input */
    case 3: return (g->e->din & CE_DIN_AC) != 0;       /* A/C button */
    default: return -1;
    }
}

/* luaDigitalInputPins[idx] (+ luaDigitalInputPinModes): cefi's digital inputs are the engine's
   A/C, clutch and nitrous switches, pins 1 to 3; 0 and any other number is no pin (-1). The mode
   inverts: pin_input_mode_e has no inversion in rusEFI, the level is the switch's polarity
   (the tune's *_pol), already applied to e->din. */
static int h_aux_digital(void *c, int idx)
{
    ce_lua_eng *g = (ce_lua_eng *)c;
    unsigned pin;

    if (idx < 0 || idx >= CE_LUA_NDIN)
        return -1;
    pin = g->cfg->luaDigitalInputPins[idx];
    switch (pin) {
    case 1: return (g->e->din & CE_DIN_AC) != 0;
    case 2: return (g->e->din & CE_DIN_CLUTCH) != 0;
    case 3: return (g->e->din & CE_DIN_N2O) != 0;
    default: return -1;
    }
}

static int h_engine_state(void *c)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    if (g->e->rpm == 0)
        return 0;
    return (g->e->status & CE_ST_CRANKING) ? 1 : 2;
}

static int h_since_trigger(void *c)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    p_u32 d = ce_time_since(g->ms, g->e->last_tooth_ms);

    return d > 0x7FFFFFFFUL ? 0x7FFFFFFF : (int)d;   /* clamped: a larger value is not an int */
}

/* getAirmass(): the cylinder air mass in grams. cefi has one air model (its own, e->air_ug,
   micrograms per cylinder per cycle), so every mode returns it */
static float h_airmass(void *c, int mode)
{
    (void)mode;
    return (float)((ce_lua_eng *)c)->e->air_ug / 1000000.0f;
}

static float h_gp_pwm(void *c, int idx)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    return idx >= 0 && idx < 2 ? (float)g->e->gp10[idx] / 10.0f : 0.0f;
}

static float h_consumed(void *c, int what)
{
    float v = 0.0f;

    if (what == 2)
        (void)ce_lua_eng_output(((ce_lua_eng *)c)->e, "fuelRate", &v);
    else if (what == 0)
        (void)ce_lua_eng_output(((ce_lua_eng *)c)->e, "fuelUsed", &v);
    return v;
}

static int h_fan(void *c, int which)
{
    const ce_engine *e = ((ce_lua_eng *)c)->e;

    return which == 0 ? e->fan : which == 1 ? e->fan2 : e->ac;
}

static float h_since_ac(void *c)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    return (float)ce_time_since(g->ms, g->e->ac_since);
}

static int h_ts_seconds(void *c)
{
    return ((ce_lua_eng *)c)->ts_seconds;
}

static int h_ts_button(void *c, int idx)
{
    return ((ce_lua_eng *)c)->buttons[idx];
}

static int h_can_tx(void *c, int bus, const ce_lua_frame *f)
{
    ce_lua_eng *g = (ce_lua_eng *)c;
    ce_can_frame *o;
    int i;

    /* CEFI: the platform has one CAN bus (0); a frame for another bus is dropped and
       counted, not sent on the vehicle bus */
    if (bus != 0) {
        g->tx_dropped++;
        return -1;
    }
    if (g->tx_n >= CE_LUA_TXQ) {
        g->tx_dropped++;
        return -1;
    }
    o = &g->txq[g->tx_n++];
    o->id = f->id;
    o->ext = f->ext;
    o->len = f->len;
    for (i = 0; i < 8; i++)
        o->d[i] = f->d[i];
    return 0;
}

static int h_can_baud(void *c, int bus, int baud)
{
    ((ce_lua_eng *)c)->baud_req[bus] = baud;
    return 0;
}

static int h_can_listen(void *c, int bus, int listen)
{
    ((ce_lua_eng *)c)->listen_req[bus] = listen;
    return 0;
}

static void h_pwm_start(void *c, int idx, float hz, float duty)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    g->pwm_hz[idx] = hz;
    g->pwm_duty[idx] = duty;
    g->pwm_on[idx] = 1;
}

static void h_pwm_duty(void *c, int idx, float duty)
{
    ((ce_lua_eng *)c)->pwm_duty[idx] = duty;
}

static void h_pwm_freq(void *c, int idx, float hz)
{
    ((ce_lua_eng *)c)->pwm_hz[idx] = hz;
}

static void h_pwm_stop_all(void *c)
{
    ce_lua_eng *g = (ce_lua_eng *)c;
    int i;

    for (i = 0; i < CE_LUA_NPWM; i++)
        g->pwm_on[i] = 0;
}

static void h_dac(void *c, int ch, float volts)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    if (ch >= 0 && ch < 2)
        g->dac_volts[ch] = volts;
    if (g->e->xd != 0)
        ce_xd_dac(g->e->xd, ch, volts);         /* setDacVoltage: checks the channel itself */
}

static int h_sent(void *c, int input, p_u16 *s0, p_u16 *s1)
{
    const ce_engine *e = ((const ce_lua_eng *)c)->e;

    if (e->xd == 0)
        return -1;
    if (input < 1 || input > CE_XD_SENT_N)
        return 0;
    return ce_sent_get_signals(&e->xd->sent[input - 1], 0, s0, s1) == 0 ? 1 : 0;
}

static void h_log(void *c, const char *m)
{
    ce_lua_eng *g = (ce_lua_eng *)c;
    int i;

    /* the platform has no console: keep the last four lines (log_ring) for a debugger or
       a channel, and pass them on when the platform wants them as they come */
    for (i = 0; i < 3; i++)
        memcpy(g->log_ring[i], g->log_ring[i + 1], sizeof g->log_ring[i]);
    strncpy(g->log_ring[3], m, sizeof g->log_ring[3] - 1u);
    g->log_ring[3][sizeof g->log_ring[3] - 1u] = '\0';
    g->log_n++;
    if (g->log != NULL)
        g->log(g->log_ctx, m);
}

static void h_burn(void *c)
{
    /* CEFI: the platform burns the tune page the tuner holds, not the live tune a script
       changes with setCalibration, so burnconfig is not supported: say so */
    h_log(c, "LUA: burnconfig is not supported");
}

void ce_lua_eng_init(ce_lua_eng *g, ce_engine *e, ce_tune *tune, const ce_lua_region *regions,
                     int nregions, p_u32 (*clock_us)(void))
{
    ce_lua_host h;
    int i;

    memset(g, 0, sizeof *g);
    g->e = e;
    g->tune = tune;
    g->cfg = tune->c;
    g->clock_us = clock_us;
    for (i = 0; i < CE_LUA_NBUS; i++)
        g->listen_req[i] = -1;
    memset(&h, 0, sizeof h);
    h.ctx = g;
    h.now_us = h_now;
    h.sensor = h_sensor;
    h.sensor_raw = h_sensor_raw;
    h.has_sensor = h_has_sensor;
    h.sensor_op = h_sensor_op;
    h.output = h_output;
    h.config_get = h_config_get;
    h.config_set = h_config_set;
    h.config_version_bump = h_config_bump;
    h.config_version = h_config_version;
    h.digital = h_digital;
    h.aux_digital = h_aux_digital;
    h.engine_state = h_engine_state;
    h.time_since_trigger_ms = h_since_trigger;
    h.airmass = h_airmass;
    h.gp_pwm = h_gp_pwm;
    h.consumed_grams = h_consumed;
    h.fan = h_fan;
    h.time_since_ac_ms = h_since_ac;
    h.seconds_since_ts = h_ts_seconds;
    h.ts_button_count = h_ts_button;
    h.can_tx = h_can_tx;
    h.can_set_baud = h_can_baud;
    h.can_set_listen = h_can_listen;
    h.pwm_start = h_pwm_start;
    h.pwm_duty = h_pwm_duty;
    h.pwm_freq = h_pwm_freq;
    h.pwm_stop_all = h_pwm_stop_all;
    h.dac = h_dac;
    h.sent = h_sent;
    h.print = h_log;
    h.warning = h_log;
    h.burn = h_burn;
    ce_lua_init(&g->rt, regions, nregions, &h, g->cfg);
}

/* the channels: what the runtime and the script have now */
static void publish_stat(ce_lua_eng *g)
{
    ce_lua_stat *t = &g->stat;
    const ce_lua_env *v = &g->rt.env;
    int i;

    t->invocations = v->invocations;
    t->last_us = v->last_cycle_us;
    t->max_us = v->max_cycle_us;
    t->mem_used = (p_u32)ce_lua_heap_used(&g->rt.heap);
    for (i = 0; i < CE_LUA_NGAUGE; i++)
        t->gauge_milli[i] = v->gauge_valid[i] ? ce_clamp(ce_f2i_round(v->gauge[i] * 1000.0f), -2000000000L, 2000000000L) : 0L;
    t->state = (p_u8)(g->rt.failed ? 2 : g->rt.started ? 1 : 0);
    t->dash = 0;
    for (i = 0; i < 5; i++)
        if (v->dash[i])
            t->dash = (p_u8)(t->dash | (1u << i));
    t->tx_dropped = (p_u16)(g->tx_dropped > 65535UL ? 65535UL : g->tx_dropped);
    t->rx_dropped = (p_u16)(g->rt.rx_dropped > 65535UL ? 65535UL : g->rt.rx_dropped);
}

void ce_lua_eng_poll(ce_lua_eng *g, p_u32 now_us, p_u32 ms)
{
    g->now_us = now_us;
    g->ms = ms;
    /* A (re)start parses the script and runs its top level: tens of ms on the M4, far over
       a poll's time limit. With the engine turning the 1 ms loop must not stall, so a
       start (the first one, or a luareset) waits until rpm is 0; the running VM, if any,
       keeps running meanwhile. */
    if (g->e->rpm > 0u && (g->rt.needs_reset || (!g->rt.started && !g->rt.failed)))
        ce_lua_poll_running(&g->rt, now_us);   /* the old VM (onTick, CAN) goes on meanwhile */
    else
        ce_lua_poll(&g->rt, now_us);
    publish_stat(g);
}

/* The script's adjustments onto the targets of this pass (e->next).
 * Fuel: rusEFI (engine2.cpp, getInjectionMass) applies fuelMult and fuelAdd (g per
 * injection) to the injection mass, before the injector model turns the mass into a
 * pulse. cefi's fuel_us is that mass as time at the reference flow, so the multiplier and
 * the add (grams to us with inj_flow and fuel_density) go onto fuel_us (and the cranking
 * mass), and the injector's small-pulse correction (ce_fx_pulse) is applied after, as
 * rusEFI does. Deviations: the add is not run through the wall-wetting model and the
 * short-term trim (their order differs from rusEFI's), and the gram to us conversion
 * ignores the rail pressure compensation (fps_comp) that cefi already folded into fuel_us.
 * In batch mode each squirt carries half the cycle's fuel: half * mult + add per
 * injection. Timing: ignition_state.cpp, base * mult + add. DEVIATION: rusEFI applies them
 * to getAdvance() (the table and its corrections) before the knock and limp retards; cefi
 * applies them to e->next.adv, which already holds the soft-limiter, N2O and launch
 * retards, so a multiplier scales those too.
 * cefi clamps the results to the ranges its engine guarantees (adv -2000..6000 cdeg, fuel
 * 0..100000 us, as ce_engine.c does): the interrupt does signed arithmetic on them, and a
 * script can set any float (1/0, NaN). rusEFI wraps the angle instead. */
#define APPLY_ADV_MIN (-2000L)
#define APPLY_ADV_MAX 6000L
#define APPLY_US_MAX 100000.0f

static p_u32 us_clamped(float f)
{
    if (!(f >= 0.0f))                  /* negative, or NaN */
        return 0u;
    if (f > APPLY_US_MAX)
        return (p_u32)APPLY_US_MAX;
    return ce_f2u(f);
}

void ce_lua_eng_apply(ce_lua_eng *g)
{
    ce_engine *e = g->e;
    const ce_lua_env *v = &g->rt.env;
    float us_per_g = 0.0f;

    if (!g->rt.started)
        return;
    if (e->cfg != NULL && e->cfg->inj_flow > 0 && e->cfg->fuel_density > 0)
        us_per_g = 60000000000.0f / ((float)e->cfg->inj_flow * (float)e->cfg->fuel_density);
    /* untouched while the script leaves the values at neutral (mult 1, add 0); a NaN from
       the script (0/0) counts as neutral */
    if (v->fuel_mult > 1.0f || v->fuel_mult < 1.0f || v->fuel_add > 0.0f || v->fuel_add < 0.0f) {
        float m = ce_fisnan(v->fuel_mult) ? 1.0f : v->fuel_mult;
        float add = ce_fisnan(v->fuel_add) ? 0.0f : v->fuel_add * us_per_g;
        float f = (float)e->next.fuel_us * m + add;
        p_u32 fu = us_clamped(f);
        p_u32 half = e->next.fuel_us / 2u + (e->next.fuel_us & 1u);   /* (fuel_us + 1) / 2 */
        p_u32 hb = us_clamped((float)half * m + add);
        p_u32 cr = us_clamped((float)e->fx.crank_us * m + add);

        e->next.fuel_us = fu;
        e->next.seq_us = ce_fx_pulse(e, fu);
        e->next.batch_us = ce_fx_pulse(e, hb);
        if (e->next.cranking)
            e->next.crank_us = ce_fx_pulse(e, cr);
    }
    if (v->timing_mult > 1.0f || v->timing_mult < 1.0f || v->timing_add > 0.0f ||
        v->timing_add < 0.0f) {
        float tm = ce_fisnan(v->timing_mult) ? 1.0f : v->timing_mult;
        float ta = ce_fisnan(v->timing_add) ? 0.0f : v->timing_add;
        float a = (float)e->next.adv * tm + ta * 100.0f;

        if (ce_fisnan(a))
            a = 0.0f;                                  /* inf - inf */
        e->next.adv = ce_clamp(ce_f2i(a), APPLY_ADV_MIN, APPLY_ADV_MAX);
    }
    if (v->fuel_cut)
        e->next.fuel_cut = 1;
    if (v->ign_cut)
        e->next.spark_cut = 1;
    /* stopEngine(): rusEFI ShutdownController (doScheduleStopEngine, StopRequestedReason::Lua)
       holds a time window of engineShutDownPeriod (default 3 s) in which limp_manager.cpp
       cuts the fuel (allowFuel.clear(StopRequested)); a new starter engagement cancels it (cancelStop() in doStartCranking: here
       startCrankingEngine(), ce_lua_stop_cancel() for a start button or starter path; NOT
       an edge of next.cranking, which cefi derives from rpm and which rises while the
       engine coasts down inside the window).
       Fuel only, as rusEFI (its todo notes the spark is not cut). Deviation: only while the
       engine turns (rpm > 0), as before: cefi's cut applies to injections, and nothing is
       to cut at rpm 0. */
    if (ce_lua_stop_window(&g->rt) && e->rpm > 0u)
        e->next.fuel_cut = 1;
}

void ce_lua_eng_can_rx(ce_lua_eng *g, int bus, const ce_can_frame *f)
{
    ce_lua_frame lf;
    int i;

    lf.id = f->id;
    lf.ext = f->ext;
    lf.len = f->len;
    for (i = 0; i < 8; i++)
        lf.d[i] = f->d[i];
    ce_lua_can_rx(&g->rt, bus, &lf);
}

int ce_lua_eng_can_tx(ce_lua_eng *g, ce_can_frame *out, int max)
{
    int n = g->tx_n < max ? g->tx_n : max;
    int i;

    for (i = 0; i < n; i++)
        out[i] = g->txq[i];
    for (i = n; i < g->tx_n; i++)
        g->txq[i - n] = g->txq[i];
    g->tx_n -= n;
    return n;
}
