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
 *  - getCalibration/setCalibration take cefi's tune field names (displacement_cc, ...);
 *    rusEFI's dotted names ("cranking.rpm") do not exist here. A setCalibration changes
 *    the running tune only (the tuner page is not touched, so the next tuner write wins)
 * What is applied to the engine, by ce_lua_eng_apply(): the timing add and multiplier,
 * the fuel add and multiplier (g per injection converted with the injector flow), the fuel
 * and spark cuts. The other setters keep their value in rt.env for the code that owns the
 * function (idle, boost, ETB, launch, A/C ...), which cefi's engine does not take yet. */
#include <string.h>
#include "ce_engine.h"
#include "ce_can.h"
#include "ce_fmath.h"
#include "ce_math.h"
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

/* tune scalars: the members of ce_cfg by name, with the type and the scale */
#define CT_U08 0
#define CT_S08 1
#define CT_U16 2
#define CT_S16 3
#define CT_U32 4

typedef struct sc_ent {
    const char *name;
    const char *scale;
    unsigned short off;
    unsigned char type;
} sc_ent;

#define SC_ENT(name, type, off, u, sc, lo, hi, dg, opts) \
    { #name, sc, (unsigned short)offsetof(ce_cfg, name), CT_##type },

static const sc_ent sc_tab[] = {
    CE_CFG_SCALARS(SC_ENT)
    { NULL, NULL, 0, 0 }
};

static const sc_ent *sc_find(const char *name)
{
    int i;

    for (i = 0; sc_tab[i].name != NULL; i++)
        if (ieq(sc_tab[i].name, name))
            return &sc_tab[i];
    return NULL;
}

int ce_lua_eng_cfg_get(const ce_cfg *c, const char *name, float *v)
{
    const sc_ent *s = sc_find(name);
    const unsigned char *p;
    float x;

    if (s == NULL)
        return 0;
    p = (const unsigned char *)c + s->off;
    switch (s->type) {
    case CT_U08: x = (float)*p; break;
    case CT_S08: { p_s8 t; memcpy(&t, p, 1); x = (float)t; break; }
    case CT_U16: { p_u16 t; memcpy(&t, p, sizeof t); x = (float)t; break; }
    case CT_S16: { p_s16 t; memcpy(&t, p, sizeof t); x = (float)t; break; }
    default:     { p_u32 t; memcpy(&t, p, sizeof t); x = (float)t; break; }
    }
    *v = x * scale_of(s->scale);
    return 1;
}

int ce_lua_eng_cfg_set(ce_cfg *c, const char *name, float v)
{
    const sc_ent *s = sc_find(name);
    unsigned char *p;
    float sc;
    p_s32 raw;

    if (s == NULL)
        return 0;
    p = (unsigned char *)c + s->off;
    sc = scale_of(s->scale);
    raw = ce_f2i_round(sc > 0.0f ? v / sc : v);
    switch (s->type) {
    case CT_U08: *p = (unsigned char)ce_clamp(raw, 0L, 255L); break;
    case CT_S08: { p_s8 t = (p_s8)ce_clamp(raw, -128L, 127L); memcpy(p, &t, 1); break; }
    case CT_U16: { p_u16 t = (p_u16)ce_clamp(raw, 0L, 65535L); memcpy(p, &t, sizeof t); break; }
    case CT_S16: { p_s16 t = (p_s16)ce_clamp(raw, -32768L, 32767L); memcpy(p, &t, sizeof t); break; }
    default:     { p_u32 t = raw < 0 ? 0UL : (p_u32)raw; memcpy(p, &t, sizeof t); break; }
    }
    return 1;
}

/* ---- sensors ---- */
static int builtin(ce_lua_eng *g, int idx, float *v)
{
    const ce_engine *e = g->e;
    p_u32 st = e->status;

    switch (idx) {
    case 1:  if (st & CE_ST_CLT_FAIL) return 0; *v = (float)e->clt10 / 10.0f; return 1;   /* Clt */
    case 2:  if (st & CE_ST_IAT_FAIL) return 0; *v = (float)e->iat10 / 10.0f; return 1;   /* Iat */
    case 3:  *v = (float)e->rpm; return 1;                                                /* Rpm */
    case 4:  if (st & CE_ST_MAP_FAIL) return 0; *v = (float)e->map10 / 10.0f; return 1;   /* Map */
    case 5:  *v = (float)e->maf10 / 10.0f; return 1;                                      /* Maf */
    case 13: case 14:                                                                     /* Tps1, Tps1Primary */
        if (st & CE_ST_TPS_FAIL) return 0;
        *v = (float)e->tps10 / 10.0f;
        return 1;
    case 26: if (!e->lam_ok) return 0; *v = (float)e->lam_meas / 1000.0f; return 1;       /* Lambda1 */
    case 31: *v = (float)e->idle_pos10 / 10.0f; return 1;                                 /* IdlePosition */
    case 32: if (st & CE_ST_FLEX_FAIL) return 0; *v = (float)e->eth; return 1;            /* FuelEthanolPercent */
    case 33: *v = (float)e->vbat / 1000.0f; return 1;                                     /* BatteryVoltage */
    case 34: *v = (float)e->baro10 / 10.0f; return 1;                                     /* BarometricPressure */
    case 36: *v = (float)e->speed10 / 10.0f; return 1;                                    /* VehicleSpeed */
    case 80: *v = (float)e->vign / 1000.0f; return 1;                                     /* IgnKeyVoltage */
    default:
        break;
    }
    if (idx >= CE_LUA_S_AUXANALOG1 && idx < CE_LUA_S_AUXANALOG1 + 3) {
        *v = (float)e->mv[CE_AN_AUX1 + (idx - CE_LUA_S_AUXANALOG1)] / 1000.0f;
        return 1;
    }
    if (idx >= CE_LUA_S_LUAGAUGE1 && idx < CE_LUA_S_LUAGAUGE1 + CE_LUA_NGAUGE) {
        int k = idx - CE_LUA_S_LUAGAUGE1;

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
    case 5:  return c->load_mode == CE_LOAD_MAF;       /* Maf */
    case 26: return c->lambda_src != CE_LAM_NONE;      /* Lambda1 */
    case 36: return c->vss_ppkm != 0u;                 /* VehicleSpeed */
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
    case 1: pin = CE_AN_CLT; break;
    case 2: pin = CE_AN_IAT; break;
    case 4: pin = CE_AN_MAP; break;
    case 13: case 14: pin = CE_AN_TPS; break;
    case 33: pin = CE_AN_VBAT; break;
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
    case 1: case 2: case 3: case 4: case 5: case 13: case 14: case 31: case 32:
    case 33: case 34: case 36: case 80:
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

    return g->cfg != NULL && ce_lua_eng_cfg_get(g->cfg, name, v);
}

static int h_config_set(void *c, const char *name, float v)
{
    ce_lua_eng *g = (ce_lua_eng *)c;

    /* CEFI: rusEFI writes the live configuration. cefi's tune has rules (ce_cfg_check, and
       the trigger, cylinder count and outputs only change with the engine stopped, applied
       by the platform), so the value is set on a copy, which must pass the check and keep
       the layout before it replaces the running tune. */
    if (g->cfg == NULL || g->scratch == NULL || g->layout_changed == NULL)
        return 0;
    *g->scratch = *g->cfg;
    if (!ce_lua_eng_cfg_set(g->scratch, name, v))
        return 0;
    if (ce_cfg_check(g->scratch) != NULL || g->layout_changed(g->scratch, g->cfg))
        return 0;
    *g->cfg = *g->scratch;
    if (g->cfg_applied != NULL)
        g->cfg_applied();                 /* live fields (trigger offset, cam offsets) */
    return 1;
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

static int h_aux_digital(void *c, int idx)
{
    (void)c;
    (void)idx;
    return -1;                                         /* cefi has no Lua digital input pins */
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

void ce_lua_eng_init(ce_lua_eng *g, ce_engine *e, ce_cfg *cfg, void *heap, size_t heap_bytes,
                     p_u32 (*clock_us)(void))
{
    ce_lua_host h;
    int i;

    memset(g, 0, sizeof *g);
    g->e = e;
    g->cfg = cfg;
    g->clock_us = clock_us;
    ce_lua_cfg_defaults(&g->lcfg);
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
    h.print = h_log;
    h.warning = h_log;
    h.burn = h_burn;
    ce_lua_init(&g->rt, heap, heap_bytes, &h, &g->lcfg);
}

void ce_lua_eng_poll(ce_lua_eng *g, p_u32 now_us, p_u32 ms)
{
    g->now_us = now_us;
    g->ms = ms;
    /* A (re)start parses the script and runs its top level: tens of ms on the M4, far over
       a poll's time limit. With the engine turning the 1 ms loop must not stall, so a
       start (the first one, or a luareset) waits until rpm is 0; the running VM, if any,
       keeps running meanwhile. */
    if (g->e->rpm > 0u && (g->rt.needs_reset || (!g->rt.started && !g->rt.failed))) {
        ce_lua_poll_running(&g->rt, now_us);   /* the old VM (onTick, CAN) goes on meanwhile */
        return;
    }
    ce_lua_poll(&g->rt, now_us);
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
