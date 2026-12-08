/* ce_lua_eng.h - Lua scripting on the cefi engine (universal C): the host callbacks of
 * ce_lua.h connected to ce_engine, ce_can and the tune.
 *
 * Calling pattern (the main loop, ~1 kHz; the Lua heap is memory the caller provides,
 * 16 kB or more):
 *   ce_lua_eng_init(g, e, cfg, heap, sizeof heap)     once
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

P_BEGIN_DECLS

#define CE_LUA_TXQ 16

typedef struct ce_lua_eng {
    ce_lua rt;
    ce_lua_cfg lcfg;                 /* the script settings (a tune page; see the report) */
    ce_engine *e;
    ce_cfg *cfg;                     /* the running tune: getCalibration / setCalibration */
    p_u32 now_us, ms;
    int was_cranking;                /* ce_lua_eng_apply: starter engagement edge (cancels stopEngine) */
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
    /* setCalibration: the platform's layout rule (main.c layout_changed): a change of the
       trigger, cylinder count or output assignment needs the engine stopped and restarted,
       which a script cannot do, so setCalibration refuses it. Both must be set for
       setCalibration to work; scratch is a ce_cfg the call may overwrite. */
    int (*layout_changed)(const ce_cfg *a, const ce_cfg *b);
    ce_cfg *scratch;
    void (*cfg_applied)(void);       /* after a setCalibration took effect: the platform copies
                                        the live fields (trigger offset ...) into the engine; may be 0 */
    void (*log)(void *ctx, const char *line);   /* print() and script errors; may be 0 */
    void *log_ctx;
} ce_lua_eng;

/* clock_us: a free-running microsecond clock (the platform's hw_us); the runtime's time
   limits and the script's cycle times are measured with it. NULL: no limits, the clock
   stands still between polls. */
void ce_lua_eng_init(ce_lua_eng *g, ce_engine *e, ce_cfg *cfg, void *heap, size_t heap_bytes,
                     p_u32 (*clock_us)(void));
void ce_lua_eng_poll(ce_lua_eng *g, p_u32 now_us, p_u32 ms);
void ce_lua_eng_apply(ce_lua_eng *g);
void ce_lua_eng_can_rx(ce_lua_eng *g, int bus, const ce_can_frame *f);
int  ce_lua_eng_can_tx(ce_lua_eng *g, ce_can_frame *out, int max);

/* the sensor value a script sees by rusEFI index; 1 if valid */
int  ce_lua_eng_sensor(ce_lua_eng *g, int idx, float *v);
/* an output channel (ce_och_fields) by name, as a number; 1 if the name exists */
int  ce_lua_eng_output(const ce_engine *e, const char *name, float *v);
/* a tune scalar by name (ce_cfg_fields), scaled to its units */
int  ce_lua_eng_cfg_get(const ce_cfg *c, const char *name, float *v);
int  ce_lua_eng_cfg_set(ce_cfg *c, const char *name, float v);

P_END_DECLS

#endif /* CE_LUA_ENG_H */
