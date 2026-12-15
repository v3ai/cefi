/* ce_lua.h - Lua scripting for cefi (universal C): the runtime and the binding surface.
 * Translated from rusEFI firmware/controllers/lua/ (lua.cpp, lua_heap.cpp, lua_hooks.cpp,
 * lua_hooks_util.cpp, lua_class_adapters.cpp, lua_can_rx.cpp, can_filter.cpp,
 * script_impl.cpp, lua_pid.h, lua_biquad.h) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * The interpreter is Lua 5.4 (src/lua/l*.c, MIT licence, see src/lua/LICENSE), with
 * 32-bit integers and 32-bit floats as in rusEFI (luaconf.h), running in a fixed heap.
 *
 * The library does not know the engine. Everything a script reads or writes goes through
 *   ce_cfg         the tune, read in place: scriptSetting, scriptCurve1..6, scriptTable1..4 and
 *                  their names, vinNumber, engineShutDownPeriod ... (src/core/ce_p2_lua.h)
 *   ce_lua_opt     the runtime's own options: the script, the time limits (not tune fields)
 *   ce_lua_env     what the script set (adders, cuts, button states ...): the engine
 *                  side reads it, ce_lua_env_reset() puts it back to neutral
 *   ce_lua_host    callbacks into the engine for what a script reads or does
 * src/lua/ce_lua_eng.c connects them to ce_engine (the cefi engine).
 *
 * Calling pattern (the main loop; there is no thread):
 *   ce_lua_init(rt, regions, n, &host, &tune)   once (the heap is the n regions given)
 *   ce_lua_start(rt, script)                    (re)load the script: new VM, run the chunk
 *   ce_lua_start_reader(rt, rd, ud)             the same from a reader (the flash record, zero copy)
 *   ce_lua_poll(rt, now_us)                     every loop pass: CAN frames, onTick when
 *                                               its period (setTickRate) elapsed
 *   ce_lua_can_rx(rt, bus, &frame)              from the CAN receive path
 *   ce_lua_reset(rt)                            (the console "luareset") reload next poll
 */
#ifndef CE_LUA_H
#define CE_LUA_H

#include <setjmp.h>
#include "port.h"
#include "ce_tinymt.h"

P_BEGIN_DECLS

struct lua_State;

/* sizes of the tune objects the scripts use (rusEFI: LUA_SCRIPT_SIZE, SCRIPT_*_COUNT ...) */
#define CE_LUA_SCRIPT_SIZE   8000   /* luaScript[], rusEFI's default */
#define CE_LUA_NSETTING      8      /* SCRIPT_SETTING_COUNT */
#define CE_LUA_NCURVE        6      /* SCRIPT_CURVE_COUNT */
#define CE_LUA_NTABLE        4      /* SCRIPT_TABLE_COUNT */
#define CE_LUA_NAME          16     /* GPPWM_NOTE_SIZE: names of curves, tables, settings */
#define CE_LUA_NPWM          8      /* LUA_PWM_COUNT */
#define CE_LUA_NDIN          8      /* LUA_DIGITAL_INPUT_COUNT */
#define CE_LUA_NGAUGE        8      /* LUA_GAUGE_COUNT */
#define CE_LUA_NBUTTON       10     /* LUA_BUTTON_COUNT */
#define CE_LUA_NAUXA         8      /* LUA_ANALOG_INPUT_COUNT */
#define CE_LUA_VIN           17     /* VIN_NUMBER_SIZE */
#define CE_LUA_MAXFILTER     48     /* LUA_RX_MAX_FILTER_COUNT */
#define CE_LUA_NFRAME        32     /* LUA_canFrameCount (F4) */
#define CE_LUA_NBUS          2      /* EFI_CAN_BUS_COUNT */

/* rusEFI's sensor numbering (SensorType in controllers/sensors/sensor_type.h): scripts use
   these numbers in getSensorByIndex() */
#define CE_LUA_NSENSOR       95     /* Invalid .. Tps2Unfiltered */
#define CE_LUA_S_AUXANALOG1  64
#define CE_LUA_S_LUAGAUGE1   72
const char *ce_lua_sensor_name(int idx);
int         ce_lua_sensor_find(const char *name);   /* case-insensitive; 0 = Invalid */

/* ---- the runtime's options ----
   Everything the tuner edits is in the tune (ce_cfg, read in place). These are not tune fields:
   rusEFI runs the script in its own thread; cefi runs it from the main loop in slices, so it has
   time limits, and the script text is given by the platform (the F405 reads it from flash). */
typedef struct ce_lua_opt {
    const char *script;           /* the script text, zero-terminated (used when `reader` is NULL) */
    const char *(*reader)(void *ud, size_t *n);   /* the script in pieces (see ce_lua_start_reader), NULL at the end */
    void *reader_ud;
    /* the time one poll (CAN callbacks, interactive command, onTick) and one start (compile and
       run the chunk) may take by the host clock, microseconds; 0 = no limit */
    p_u32 poll_limit_us, start_limit_us;
    /* the time one onTick (or one CAN callback) may take in all its slices together,
       microseconds, 0 = no limit. A longer one is a runaway and ends with an error. */
    p_u32 job_limit_us;
} ce_lua_opt;

/* the poll runs inside the 1 ms engine tick, so its limit is well below it: a script takes at
   most 400 us of each tick (40% of the CPU) and ms time stays real time; a script needing more
   is suspended at the limit and goes on at the next tick (ce_lua_poll) */
void ce_lua_opt_defaults(ce_lua_opt *o);

/* ---- what a script set ---- */
typedef struct ce_lua_env {
    float timing_add, timing_mult;     /* setTimingAdd (deg), setTimingMult */
    float fuel_add, fuel_mult;         /* setFuelAdd (g/cycle), setFuelMult */
    float accel_enrichment;            /* setAccelEnrichment (g) */
    int   accel_set;
    float airmass, airmass_load;       /* setAirmass(g, load %) */
    int   airmass_set;
    float idle_add;                    /* setIdleAdd */
    float etb_add, ewg_add;            /* setEtbAdd, setEwgAdd */
    float boost_target_add, boost_target_mult, boost_duty_add;
    float spark_skip, spark_hard_skip; /* setSparkSkipRatio, setSparkHardSkipRatio */
    float engine_torque;               /* setEngineTorque */
    int   etb_disabled, ign_cut, fuel_cut, dfco_disabled;
    int   clutch_up, clutch_down, brake, ac_request, ac_disabled;
    int   launch_trigger, rolling_launch, rolling_idle;
    int   torque_reduction, park_neutral;
    int   start_cranking, etb_restart;
    int   dash[5];                     /* setDashLight 0..4 */
    float gauge[CE_LUA_NGAUGE];        /* setLuaGauge */
    unsigned char gauge_valid[CE_LUA_NGAUGE];
    int   can_tx_enabled;              /* enableCanTx (default 1) */
    int   self_stim_rpm;               /* selfStimulateRPM, 0 = off */
    float idle_rpm;                    /* setIdleRpm, 0 = not set */
    int   tick_period_us;              /* setTickRate */
    p_u32 invocations, last_cycle_us, max_cycle_us;   /* luaInvocationCounter ... */
} ce_lua_env;

void ce_lua_env_reset(ce_lua_env *e);   /* engine->resetLua() */

#define CE_LUA_SOP_REGISTER   0
#define CE_LUA_SOP_SET        1
#define CE_LUA_SOP_INVALIDATE 2
#define CE_LUA_SOP_REDUNDANT  3   /* v: 0 or 1 */
#define CE_LUA_SOP_TIMEOUT    4   /* v: ms */
#define CE_LUA_SOP_UNREGISTER 5
#define CE_LUA_SOP_UNREGISTER_ALL 6   /* idx 0: forget every script sensor (the VM is gone) */

/* ---- the engine side ---- */
typedef struct ce_lua_frame {
    p_u32 id;
    int ext;
    int len;
    unsigned char d[8];
} ce_lua_frame;

/* Every callback may be NULL: the script function then does nothing / returns nil (the
   stubs listed in the report). ctx is ce_lua_host.ctx. */
typedef struct ce_lua_host {
    void *ctx;
    p_u32 (*now_us)(void *ctx);
    /* sensors, by rusEFI SensorType index; returns 1 and *v when valid */
    int   (*sensor)(void *ctx, int idx, float *v);
    int   (*sensor_raw)(void *ctx, int idx, float *v);
    int   (*has_sensor)(void *ctx, int idx);
    /* scripts may create sensors (Sensor.new): the host stores the value */
    int   (*sensor_op)(void *ctx, int idx, int op, float v);   /* CE_LUA_SOP_* */
    /* getOutput / getCalibration / setCalibration by name; return 1 if the name exists */
    int   (*output)(void *ctx, const char *name, float *v);
    int   (*config_get)(void *ctx, const char *name, float *v);
    int   (*config_set)(void *ctx, const char *name, float v);
    void  (*config_version_bump)(void *ctx);
    int   (*config_version)(void *ctx);
    /* 0 clutch down, 1 clutch up, 2 brake, 3 AC button; 1 / 0, or -1 for an invalid index */
    int   (*digital)(void *ctx, int idx);
    int   (*aux_digital)(void *ctx, int idx);          /* -1: no such pin */
    int   (*read_pin)(void *ctx, const char *name);    /* -1: invalid */
    int   (*engine_state)(void *ctx);                  /* 0 stopped, 1 cranking, 2 running */
    int   (*time_since_trigger_ms)(void *ctx);
    float (*airmass)(void *ctx, int mode);             /* mode < 0: configured */
    float (*torque)(void *ctx);
    float (*gp_pwm)(void *ctx, int idx);
    float (*etb_target)(void *ctx);
    float (*consumed_grams)(void *ctx, int what);      /* 0 total, 1 remainder, 2 g/s */
    void  (*reset_odometer)(void *ctx);
    int   (*fan)(void *ctx, int which);                /* 0 fan, 1 fan2, 2 ac relay */
    float (*time_since_ac_ms)(void *ctx);
    int   (*seconds_since_ts)(void *ctx);
    int   (*ts_button_count)(void *ctx, int idx);
    /* actuators */
    int   (*can_tx)(void *ctx, int bus, const ce_lua_frame *f);
    int   (*can_set_baud)(void *ctx, int bus, int baud);
    int   (*can_set_listen)(void *ctx, int bus, int listen_only);
    void  (*pwm_start)(void *ctx, int idx, float hz, float duty);
    void  (*pwm_duty)(void *ctx, int idx, float duty);
    void  (*pwm_freq)(void *ctx, int idx, float hz);
    void  (*pwm_stop_all)(void *ctx);
    void  (*dac)(void *ctx, int ch, float volts);
    int   (*sent)(void *ctx, int input, p_u16 *sig0, p_u16 *sig1);  /* SENT input 1..: -1 not here, 0 no frame yet, 1 the signals */
    void  (*print)(void *ctx, const char *msg);        /* print() and diagnostics */
    void  (*warning)(void *ctx, const char *msg);      /* script errors (code C6730) */
    void  (*burn)(void *ctx);
    void  (*advance_us)(void *ctx, int us);            /* advanceTimeUs(): unit tests only */
    void  (*standby)(void *ctx);
    /* optional, for the timer mode: call ce_lua_timer_isr(rt) from an interrupt at (or just
       after) the given time on now_us, once; a new call replaces the previous one */
    void  (*alarm)(void *ctx, p_u32 at_us);
} ce_lua_host;

/* ---- the fixed heap (lua_heap.cpp: ChibiOS chHeap, the CCM leftover and then the main heap; here a
   first-fit list with merging in each region, the first region first). A block remembers its region. */
#define CE_LUA_NREGION 2
typedef struct ce_lua_region {
    void *p;                      /* 8-byte aligned */
    size_t n;                     /* bytes */
} ce_lua_region;

typedef struct ce_lua_heap {
    void *mem[CE_LUA_NREGION];
    size_t cells[CE_LUA_NREGION];             /* 8-byte cells of each region */
    int nr;
    size_t used_cells, peak_cells;
    unsigned long denied;
} ce_lua_heap;
/* one region */
void   ce_lua_heap_init(ce_lua_heap *h, void *mem, size_t bytes);   /* mem aligned for double */
/* up to CE_LUA_NREGION regions (more are ignored); a region of fewer than 16 bytes is skipped */
void   ce_lua_heap_init_regions(ce_lua_heap *h, const ce_lua_region *r, int nr);
void  *ce_lua_heap_alloc(void *ud, void *ptr, size_t osize, size_t nsize);  /* lua_Alloc */
size_t ce_lua_heap_used(const ce_lua_heap *h);
size_t ce_lua_heap_size(const ce_lua_heap *h);

/* ---- CAN receive filters (can_filter.cpp) ---- */
#define CE_LUA_ANY_BUS     (-1)
#define CE_LUA_NO_CALLBACK (-1)
#define CE_LUA_FILTER_SPECIFIC 0x1FFFFFFFUL
typedef struct ce_lua_filter {
    p_u32 id, mask;
    int bus, callback;
} ce_lua_filter;

/* ---- the runtime ---- */
typedef struct ce_lua_frame_rx {
    unsigned char bus;
    int callback;
    ce_lua_frame f;
} ce_lua_frame_rx;

typedef struct ce_lua {
    struct lua_State *L;
    ce_lua_heap heap;
    ce_lua_host host;
    const struct ce_cfg *c;                 /* the tune, read in place (never NULL) */
    ce_lua_opt opt;
    ce_lua_env env;
    int loaded_ok, needs_reset, started, failed;
    p_u32 next_tick_us;
    ce_lua_filter filter[CE_LUA_MAXFILTER];
    int nfilter;
    ce_lua_frame_rx rx[CE_LUA_NFRAME];      /* ring of received frames not yet given to Lua */
    int rx_head, rx_count;
    unsigned long rx_dropped, rx_total;
    ce_tinymt rng;                          /* random() state */
    char interactive[100];
    int interactive_pending;
    char last_error[96];
    jmp_buf panic;                          /* where a Lua panic (outside any protected call) lands */
    int in_panic_scope;
    long budget;                            /* VM instructions one job (onTick, CAN callback) may use (0: no limit) */
    long steps;
    volatile p_u32 t_start, limit_us;       /* the slice limit running now (see budget_hook); volatile: read by the timer interrupt */
    /* stopEngine() window. Deviation: kept here and not in the script env, so a VM restart
       does not clear it (rusEFI: ShutdownController belongs to LimpManager, not to Lua) */
    int   stop_requested;
    p_u32 stop_t_us;                        /* when stopEngine() was last called (valid if stop_requested) */
    int   tick_starved;                     /* polls that ended before a due tick (CAN or slice) */
    /* resumable jobs: onTick and the CAN callbacks run on a coroutine (co, kept in the
       registry as co_ref) and yield from the count hook when the slice is over */
    struct lua_State *co;
    int co_ref;
    int job;                                /* 0 none, else a job is suspended (JOB_* in ce_lua.c) */
    p_u32 job_us;                           /* run time of the suspended job so far */
    int job_args;                           /* arguments the next resume starts with */
    int async;                              /* count hook only armed by ce_lua_timer_isr */
    struct lua_State *volatile running;     /* the thread Lua is executing now (for the timer ISR) */
} ce_lua;

/* regions: the memory the interpreter may use (the heap), 8-byte aligned; they must outlive rt.
   c: the tune the script reads (scriptSetting ...), kept by pointer. */
void  ce_lua_init(ce_lua *rt, const ce_lua_region *regions, int nregions, const ce_lua_host *host,
                  const struct ce_cfg *c);
/* creates a VM, opens the math library, registers the bindings, runs the script text
   once. Returns 1 if the script loaded and ran (onTick is then called by ce_lua_poll). */
int   ce_lua_start(ce_lua *rt, const char *script);
/* the same, the script read piece by piece by rd (a NULL piece or length 0 ends it); the platform's
   reader returns the flash record at once, in place. rd(ud, NULL) is called first, to rewind.
   Chunk name "@script.lua". */
int   ce_lua_start_reader(ce_lua *rt, const char *(*rd)(void *ud, size_t *n), void *ud);
void  ce_lua_stop(ce_lua *rt);                       /* close the VM, free everything */
void  ce_lua_reset(ce_lua *rt);                      /* reload at the next poll */
/* one pass of what rusEFI's Lua thread does between sleeps. Runs for poll_limit_us at most;
   an onTick (or CAN callback) that needs more is suspended (a coroutine yield from the
   count hook) and continues at the next poll; the tick counts as one invocation when it
   ends. Only a job over job_limit_us (or the instruction budget) in all is stopped with an
   error. Received CAN frames wait in the ring while a job is suspended. */
void  ce_lua_poll(ce_lua *rt, p_u32 now_us);
/* poll the running VM only: never (re)starts, so a pending reset or first start waits */
void  ce_lua_poll_running(ce_lua *rt, p_u32 now_us);
/* Cost: Lua calls its count hook for every VM instruction as soon as one is installed
   (about +66% run time on the Cortex-M4). With ce_lua_use_timer(rt, 1) the hook is only
   installed when the time is up: call ce_lua_timer_isr() from a periodic interrupt (1 ms)
   and scripts run at full speed. Without it (the default; the host tests) the hook is
   always there and checks the clock every 100 instructions. Call before the first poll. */
/* rusEFI ShutdownController::isEngineStop(): 1 while stopEngine() was called less than
   engineShutDownPeriod ago (by the host clock; the window ends, and stays ended, once
   over). The engine side cuts the fuel in that time. */
int   ce_lua_stop_window(ce_lua *rt);
/* a new starter engagement ends the window early (rusEFI cancelStop()) */
void  ce_lua_stop_cancel(ce_lua *rt);
void  ce_lua_use_timer(ce_lua *rt, int on);
void  ce_lua_timer_isr(ce_lua *rt);       /* interrupt-safe: lua_sethook only */
/* queues a CAN frame if a filter wants it; call from the receive path */
void  ce_lua_can_rx(ce_lua *rt, int bus, const ce_lua_frame *f);
/* the "lua" console command: run one line next poll (100 characters at most) */
int   ce_lua_interactive(ce_lua *rt, const char *line);

/* helpers for tests, like rusEFI's testLuaReturnsNumber(): load the script in a fresh VM,
   call testFunc() and return its result; 0 = ok, else the error text in rt->last_error: 1 start
   failed, 2 no testFunc, 3 it raised an error, 4 it returned a non-number (boolean, string,
   table), 5 it returned nil */
int   ce_lua_run_number(ce_lua *rt, const char *script, float *out);

/* Lua's strtof replacement (rusEFI strtof_rusefi) */
float strtof_rusefi(const char *str, char **end);

P_END_DECLS

#endif /* CE_LUA_H */
