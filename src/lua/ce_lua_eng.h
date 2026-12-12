/* ce_lua_eng.h - Lua scripting on the cefi engine (universal C): the host callbacks of
 * ce_lua.h connected to ce_engine, ce_can and the tune.
 *
 * Calling pattern (the main loop, ~1 kHz; the Lua heap is memory the caller provides,
 * 16 kB or more):
 *   ce_lua_eng_init(g, e, tune, regions, n, clock)    once
 *   ce_engine_slow(...)
 *   ce_lua_eng_apply(g)                               adders, cuts onto e->next, with the
 *                                                     values of the previous poll
 *   ce_engine_publish(...)                            the targets go out on time
 *   ce_lua_eng_poll(g, now_us, ms)                    scripts run in here, last, for
 *                                                     poll_limit_us (default 400 us); a longer
 *                                                     onTick goes on at the next poll
 * A 1 ms interrupt may call ce_lua_timer_isr(&g->rt) (see ce_lua_use_timer in ce_lua.h).
 * A script therefore never delays the targets; its output is one pass old, as rusEFI's
 * Lua thread is asynchronous too.
 *   ce_lua_eng_can_rx(g, bus, f)                      each CAN frame received
 *   n = ce_lua_eng_can_tx(g, out, max)                frames the scripts queued: send them
 */
#ifndef CE_LUA_ENG_H
#define CE_LUA_ENG_H

#include "ce_lua.h"
#include "ce_can.h"
#include "ce_tune.h"

P_BEGIN_DECLS

#define CE_LUA_TXQ 16

typedef struct ce_lua_eng {
    ce_lua rt;
    ce_engine *e;
    ce_tune *tune;                   /* the one tune: getCalibration / setCalibration go through it (ce_tune_set) */
    const ce_cfg *cfg;               /* tune->c, read in place */
    ce_lua_stat stat;                /* the output channels' view of the runtime (ce_engine.lua points here) */
    p_u32 now_us, ms;
    char log_ring[4][100];           /* the last script messages (print(), errors), newest last */
    unsigned long log_n;             /* messages in all */
    p_u32 (*clock_us)(void);         /* real clock, see ce_lua_eng_init */
    /* sensors made by scripts (Sensor.new) */
    float s_val[CE_LUA_NSENSOR];
    p_u32 s_ms[CE_LUA_NSENSOR];      /* when set */
    p_u32 s_timeout[CE_LUA_NSENSOR];
    unsigned char s_flag[CE_LUA_NSENSOR];   /* 1 registered, 2 valid, 4 redundant */
    /* CAN frames from scripts */
    ce_can_frame txq[CE_LUA_TXQ];
    int tx_n;
    unsigned long tx_dropped;
    int baud_req[CE_LUA_NBUS];       /* canSetBaud: kbit/s asked for, 0 = none */
    int listen_req[CE_LUA_NBUS];     /* canSetListenMode: -1 none, 0, 1 */
    /* outputs for the platform */
    float pwm_hz[CE_LUA_NPWM], pwm_duty[CE_LUA_NPWM];
    unsigned char pwm_on[CE_LUA_NPWM];
    float dac_volts[2];
    int burn_requested, config_version;
    int ts_seconds;                  /* seconds since the tuner last asked (platform sets) */
    int buttons[CE_LUA_NBUTTON];     /* TunerStudio lua buttons (platform counts) */
    void (*log)(void *ctx, const char *line);   /* print() and script errors; may be 0 */
    void *log_ctx;
} ce_lua_eng;

/* regions: the Lua heap (two, as in rusEFI: the CCM leftover and the main one), see ce_lua.h.
   clock_us: a free-running microsecond clock (the platform's hw_us); the runtime's time limits and
   the script's cycle times are measured with it. NULL: no limits, the clock stands still between
   polls. */
void ce_lua_eng_init(ce_lua_eng *g, ce_engine *e, ce_tune *tune, const ce_lua_region *regions,
                     int nregions, p_u32 (*clock_us)(void));
void ce_lua_eng_poll(ce_lua_eng *g, p_u32 now_us, p_u32 ms);
void ce_lua_eng_apply(ce_lua_eng *g);
void ce_lua_eng_can_rx(ce_lua_eng *g, int bus, const ce_can_frame *f);
int  ce_lua_eng_can_tx(ce_lua_eng *g, ce_can_frame *out, int max);

/* the sensor value a script sees by rusEFI index; 1 if valid */
int  ce_lua_eng_sensor(ce_lua_eng *g, int idx, float *v);
/* an output channel (ce_och_fields) by name, as a number; 1 if the name exists */
int  ce_lua_eng_output(const ce_engine *e, const char *name, float *v);
/* a tune element by name ("name" or "name[i]", ce_tune_find), in its units; set: the same rules as a
   tuner write (ce_tune_set), 1 if applied or held */
int  ce_lua_eng_cfg_get(const ce_tune *t, const char *name, float *v);
int  ce_lua_eng_cfg_set(ce_tune *t, const char *name, float v, p_u32 ms);

P_END_DECLS

#endif /* CE_LUA_ENG_H */
