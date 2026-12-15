/* ce_engine.h - engine control: sensors, fuel, spark, scheduling, auxiliary
 * controls (universal C).
 *
 * Call pattern (the platform owns the clock and the interrupts):
 *   ce_engine_init()                once, and again after the trigger setup changed
 *   ce_engine_edge()                from the crank/cam input interrupt, every edge
 *   ce_q_pop_due(&e->q, ...)        from the output timer interrupt (same priority)
 *   ce_freq_edge(&e->vss / &e->flex) from the speed / flex input interrupts
 *   ce_engine_slow()                ~1 kHz from the main loop: sensors, fuel and spark
 *                                   targets (into e->next), every auxiliary control
 *                                   (into e->aux_duty / e->aux_hz)
 *   ce_engine_publish()             right after, with the interrupts masked: copies
 *                                   e->next to e->cur, which the interrupt code reads,
 *                                   and queues any bench-test or priming pulses
 *   ce_engine_stall()               from the main loop; stops all outputs if the engine stopped
 */
#ifndef CE_ENGINE_H
#define CE_ENGINE_H

#include "ce_cfg.h"
#include "ce_trig.h"
#include "ce_sched.h"
#include "ce_ctl.h"
#include "ce_fuel.h"
#include "ce_prime.h"
#include "ce_kick.h"
#include "ce_knockc.h"
#include "ce_swknock.h"
#include "ce_misfire.h"
#include "ce_dtc.h"
#include "ce_cyl.h"
#include "ce_act.h"

P_BEGIN_DECLS

/* analog inputs, in the order the platform fills them (12-bit counts) */
#define CE_AN_VBAT 0
#define CE_AN_VIGN 1
#define CE_AN_TPS  2
#define CE_AN_MAP  3
#define CE_AN_CLT  4
#define CE_AN_IAT  5
#define CE_AN_AFR  6
#define CE_AN_AUX1 7
#define CE_AN_AUX2 8
#define CE_AN_AUX3 9
#define CE_NAN     10

/* digital inputs (e->din: raw pin levels, before the configured polarity) */
#define CE_DIN_AC     0x01u
#define CE_DIN_CLUTCH 0x02u
#define CE_DIN_N2O    0x04u

/* auxiliary output pins, in the order of the out_* fields */
#define CE_AUX_IACV    0
#define CE_AUX_VVT     1
#define CE_AUX_BOOST   2
#define CE_AUX_ALT     3
#define CE_AUX_FP      4
#define CE_AUX_MAINRLY 5
#define CE_AUX_AC      6
#define CE_AUX_FAN     7
#define CE_AUX_CEL     8
#define CE_AUX_LS7     9
#define CE_NAUX        10

/* status bits (output channel "status") */
#define CE_ST_CRANKING  0x00000001UL
#define CE_ST_RUNNING   0x00000002UL
#define CE_ST_REVLIMIT  0x00000004UL
#define CE_ST_FAN       0x00000008UL
#define CE_ST_PUMP      0x00000010UL
#define CE_ST_DRIVERS   0x00000020UL
#define CE_ST_AE        0x00000040UL
#define CE_ST_CLT_FAIL  0x00000080UL
#define CE_ST_MAP_FAIL  0x00000100UL
#define CE_ST_TUNE_BAD  0x00000200UL   /* stored tune invalid, or an edit was not applied */
#define CE_ST_DEFAULTS  0x00000400UL   /* running on the factory tune */
#define CE_ST_HSE_FAIL  0x00000800UL   /* crystal did not start: internal oscillator, no USB */
#define CE_ST_IAT_FAIL  0x00001000UL
#define CE_ST_TPS_FAIL  0x00002000UL
#define CE_ST_DFCO      0x00004000UL
#define CE_ST_STFT      0x00008000UL   /* closed-loop fuel active */
#define CE_ST_IDLE_CL   0x00010000UL   /* closed-loop idle active */
#define CE_ST_VVT       0x00020000UL   /* VVT closed loop active */
#define CE_ST_LAUNCH    0x00040000UL
#define CE_ST_N2O       0x00080000UL
#define CE_ST_AC        0x00100000UL
#define CE_ST_FAN2      0x00200000UL
#define CE_ST_LAM_CUT   0x00400000UL   /* lambda protection cut */
#define CE_ST_OVERBOOST 0x00800000UL
#define CE_ST_KEY_ON    0x01000000UL
#define CE_ST_FLEX_FAIL 0x02000000UL
#define CE_ST_KNOCK     0x04000000UL   /* knock in the last second */
#define CE_ST_LAMBDA_OK 0x08000000UL   /* a lambda reading is available */
#define CE_ST_LOGGING   0x10000000UL   /* SD log being written */
#define CE_ST_CAN       0x20000000UL   /* CAN bus running */
#define CE_ST_SPARK_CUT 0x40000000UL
#define CE_ST_BENCH     0x80000000UL   /* a bench test is running */

/* Output channels: one list for the tuner, the SD log and the .ini.
   X(name, type, offset, "units", "scale", digits) */
#define CE_OCH_FIELDS(X) \
 X(rpm,         U16,  0, "rpm",  "1",     0) \
 X(map,         U16,  2, "kPa",  "0.1",   1) \
 X(clt,         S16,  4, "C",    "0.1",   1) \
 X(iat,         S16,  6, "C",    "0.1",   1) \
 X(tps,         S16,  8, "%",    "0.1",   1) \
 X(vbat,        U16, 10, "V",    "0.001", 2) \
 X(pulseWidth,  U16, 12, "ms",   "0.001", 3) \
 X(advance,     S16, 14, "deg",  "0.1",   1) \
 X(dwellTime,   U16, 16, "ms",   "0.001", 2) \
 X(veCurr,      U16, 18, "%",    "0.1",   1) \
 X(lambdaTgt,   U16, 20, "",     "0.001", 3) \
 X(warmup,      U16, 22, "%",    "0.1",   1) \
 X(sync,        U08, 24, "",     "1",     0) \
 X(ethanol,     U08, 25, "%",    "1",     0) \
 X(trigErrors,  U16, 26, "",     "1",     0) \
 X(status,      U32, 28, "",     "1",     0) \
 X(uptime,      U32, 32, "s",    "0.001", 3) \
 X(fuelBase,    U16, 36, "ms",   "0.001", 3) \
 X(accelPct,    S16, 38, "%",    "0.1",   1) \
 X(qDropped,    U16, 40, "",     "1",     0) \
 X(lambdaMeas,  U16, 42, "",     "0.001", 3) \
 X(stft,        S16, 44, "%",    "0.1",   1) \
 X(baro,        U16, 46, "kPa",  "0.1",   1) \
 X(speed,       U16, 48, "km/h", "0.1",   1) \
 X(idlePos,     S16, 50, "%",    "0.1",   1) \
 X(idleTarget,  U16, 52, "rpm",  "1",     0) \
 X(vvtPos,      S16, 54, "deg",  "0.1",   1) \
 X(vvtTarget,   S16, 56, "deg",  "0.1",   1) \
 X(vvtDuty,     S16, 58, "%",    "0.1",   1) \
 X(boostTarget, U16, 60, "kPa",  "0.1",   1) \
 X(boostDuty,   S16, 62, "%",    "0.1",   1) \
 X(altDuty,     S16, 64, "%",    "0.1",   1) \
 X(gp1Duty,     S16, 66, "%",    "0.1",   1) \
 X(gp2Duty,     S16, 68, "%",    "0.1",   1) \
 X(knockLevel,  S16, 70, "dB",   "0.1",   1) \
 X(knockRet1,   S16, 72, "deg",  "0.1",   1) \
 X(knockRet2,   S16, 74, "deg",  "0.1",   1) \
 X(knockRet3,   S16, 76, "deg",  "0.1",   1) \
 X(knockRet4,   S16, 78, "deg",  "0.1",   1) \
 X(knockCount,  U16, 80, "",     "1",     0) \
 X(aux1,        S16, 82, "",     "0.1",   1) \
 X(aux2,        S16, 84, "",     "0.1",   1) \
 X(aux3,        S16, 86, "",     "0.1",   1) \
 X(wboTemp,     U16, 88, "C",    "1",     0) \
 X(wboStatus,   U08, 90, "",     "1",     0) \
 X(inputs,      U08, 91, "",     "1",     0) \
 X(vign,        U16, 92, "V",    "0.001", 2) \
 X(maf,         U16, 94, "g/s",  "0.1",   1) \
 X(load,        U16, 96, "",     "0.1",   1) \
 X(logStatus,   U08, 98, "",     "1",     0) \
 X(benchStatus, U08, 99, "",     "1",     0) \
 X(tCharge,     S16, 100, "C",   "0.1",   1) \
 X(iatFuelCorr, U16, 102, "%",   "0.1",   1) \
 X(wallFuel,    U16, 104, "mg",  "0.001", 3) \
 X(wallFuelCorr, S16, 106, "mg", "0.001", 3) \
 X(wotAfrAdder, S16, 108, "AFR", "0.01",  2) \
 X(fuelRate,    U16, 110, "g/s", "0.01",  2) \
 X(fuelUsed,    U32, 112, "g",   "1",     0) \
 X(tripDist,    U32, 116, "m",   "1",     0) \
 X(engineRunTime, U32, 120, "s", "1",     0) \
 X(ignOnTime,   U32, 124, "s",   "1",     0) \
 CE_P2_OCH(X)

/* Output channel block: bytes 0-127 are the list above; 128-1663 are reserved for the
   page-2 areas (ce_cfg2.h: each ce_p2_<area>.h owns a range, and from step 7 an extension range past 1024,
   docs/TUNE_LAYOUT.md). */
#define CE_OCH_SIZE 1664

typedef struct ce_och_field {
    const char *name, *type;
    int offset;
    const char *units, *scale;
    int digits;
} ce_och_field;

extern const ce_och_field ce_och_fields[];
/* every page-2 area's output channels into b (ce_engine_och calls it) */
struct ce_engine;
void ce_cfg2_och(const struct ce_engine *e, unsigned char *b);
extern const int ce_och_nfields;

/* what the interrupt code needs; computed in the main loop */
typedef struct ce_targets {
    p_u32 fuel_us;       /* fuel per cylinder per cycle, without dead time */
    p_u32 seq_us;        /* sequential squirt (fuel_us after the injector correction) */
    p_u32 batch_us;      /* batch / simultaneous squirt: half of fuel_us, corrected */
    p_u32 crank_us;      /* cranking squirt, without dead time */
    p_u32 dead_us;
    p_s32 adv;           /* spark advance, cdeg BTDC (before per-cylinder trims) */
    p_s32 cyl_adv[CE_NCYL_MAX];  /* per cylinder: trim - knock retard, cdeg */
    p_s32 cyl_fuel[CE_NCYL_MAX]; /* per cylinder: fuel trim, 0.1 % */
    p_s32 tdc[CE_NCYL_MAX];      /* per cylinder: compression TDC in the cycle, cdeg */
    int fire[CE_NCYL_MAX];       /* cylinder index at each firing position */
    int ncyl;
    p_s32 cyc;           /* the engine cycle, cdeg: 72000, or 36000 on a two-stroke */
    p_u32 dwell_us;
    p_u32 max_dwell_us;
    p_s32 inj_end;       /* end of injection, cdeg BTDC compression */
    p_s32 knock_start;   /* knock window, cdeg ATDC */
    p_s32 knock_len;
    int cranking;
    int rest;            /* worked out with the engine stopped: the first speed makes them the
                            cranking ones at the tooth (first_speed, rusEFI's periodicFastCallback) */
    p_s32 rest_adv;      /* the cranking advance and dwell for that, and the cranking limit, rpm */
    p_u32 rest_dwell_us;
    p_u32 crank_rpm;
    int fuel_cut;
    int spark_cut;
    int ign_mode;        /* CE_IGN_* the tune asks for */
    int inj_mode;        /* CE_INJ_* */
    int tach;            /* tach pulse with every spark */
    int knock;           /* schedule knock windows */
    int ev_ign;          /* ignition per firing event (ce_cyl: two coils, odd fire) */
    int ev_odd;          /* odd fire or an odd cylinder count (rusEFI useOddFireWastedSpark) */
    p_s32 pt_gap[2];     /* single point: smallest angle between two events (cdeg) over a cycle / a turn; 0 unknown */
    p_s32 coil_gap;      /* per-event ignition: smallest angle between two events on one coil over a cycle (cdeg); 0 unknown */
    int pc_on;           /* pc_seq / pc_batch hold per-cylinder pulses (wall wetting per event) */
    p_u32 pc_seq[CE_NCYL_MAX];   /* per cylinder: sequential squirt, us, without dead time */
    p_u32 pc_batch[CE_NCYL_MAX]; /* per cylinder: batch / simultaneous squirt */
} ce_targets;

/* bench test / priming: pulses the main loop asks the interrupt side to queue */
typedef struct ce_bench {
    int out;             /* CE_OUT_* for engine outputs, 100 + CE_AUX_* for aux pins, -1 idle */
    int left;            /* pulses still to do */
    p_u32 on_ms, off_ms;
    p_u32 next_ms;       /* when the next pulse starts */
    int pending;         /* a pulse is waiting for ce_engine_publish */
    p_u32 pend_us;       /* its width */
    unsigned pend_mask;  /* CE_OUT_* bit mask */
} ce_bench;

struct ce_sdm_out;
struct ce_ignidle_out;
struct ce_etbs;
struct ce_tcu_rt;
struct ce_thr;
struct ce_gdi_out;
struct ce_fuelout;
struct ce_canio;
struct ce_dyno;
struct ce_err;
struct ce_chips;
struct ce_extdev;

typedef struct ce_engine {
    const ce_cfg *cfg;
    ce_tsk_cfg tsk;      /* two-stroke / no-sync trigger settings (the tune's: ce_tsk_tune; the engine's copy, read at init and by the interrupt side) */
    ce_trig trig;
    ce_queue q;
    ce_targets next, cur;

    /* inputs the platform fills */
    p_u32 din;           /* CE_DIN_* raw levels */
    ce_freq vss, flex;   /* speed sensor and flex sensor edges */

    /* sensors (main loop) */
    p_s32 mv[CE_NAN];    /* pin voltages, mV */
    p_s32 map10, tps10, clt10, iat10, vbat, vign;
    p_s32 baro10, load10, maf10, speed10, eth;
    p_u32 air_ug;        /* air per cylinder per cycle, micrograms */
    p_s32 aux[3];
    p_s32 ve10, lam1000, wue10, ae10, ase10;
    ce_fuelst fx;        /* the fuel models translated from rusEFI (ce_fuel.c) */
    p_s32 lam_meas;      /* measured lambda x1000; valid when lam_ok */
    int lam_ok;
    p_u32 rpm;
    p_u32 ms;            /* main-loop clock, ms */
    p_u32 status;
    p_u32 ext_status;    /* CE_ST_* bits the platform adds */
    int revlim, tune_ok, key_on;
    p_s32 tps_last10;
    p_u32 tps_last_ms;
    p_u32 ae_end_ms;
    p_s32 ae_peak10;
    p_u32 last_tooth_ms; /* main-loop view of engine rotation */
    p_u32 teeth_seen;
    p_u32 run_ms;        /* when the engine left cranking (0 = not running) */
    p_u32 key_off_ms;
    int was_cranking;
    cea_fan fanrt[2];                 /* the radiator fans (rusEFI FanController, ce_act.h), run from ce_aux_slow every 50 ms */
    p_u32 fan_ms;                     /* when they last ran */
    int fan, fan2, pump, drivers, ac, n2o, launch, dfco, lam_cut, ob_cut, main_on;
    p_u32 dfco_since, lamp_since, ac_since;
    int ac_req_last;

    /* closed loops */
    p_s32 stft[3];       /* trims per region (idle, cruise, power), 1e-6 */
    int stft_region;
    p_s32 stft10;        /* trim in use, 0.1 % */
    ce_pid idle_pid, vvt_pid, boost_pid, alt_pid;
    p_s32 idle_pos10, idle_tgt, idle_adv;
    int idle_cl;
    p_s32 vvt_tgt10, vvt_pos10, vvt_duty10;
    int vvt_cl;
    p_s32 boost_tgt10, boost_duty10, alt_duty10, gp10[2];
    int gp_on[2];

    /* knock (per firing position) */
    p_s32 knock_ret[CE_NCYL_MAX];  /* per cylinder, cdeg */
    p_s32 knock_db10;
    p_u32 knock_count, knock_ms;
    p_s32 knock_frac;    /* recovery remainder */
    p_s32 knock_coeff;   /* Goertzel coefficient, Q14, for knock_coeff_hz / knock_coeff_fs */
    p_u32 knock_coeff_hz, knock_coeff_fs;

    /* the rusEFI sensor layer (ce_p2_sens.c; idle unless sens_en). Its state is about 8 KB, so
       it is a separate object the platform places (the F4 firmware: in the CCM) */
    ce_sensrt *sr;       /* set by the platform after ce_engine_init (0: no sensor layer) */
    const struct ce_lua_stat *lua;   /* what the Lua runtime publishes for the channels (0: no Lua) */

    /* CAN wideband */
    p_s32 wbo_lam, wbo_temp;
    int wbo_valid, wbo_status;
    p_u32 wbo_ms;
    int wbo_seen;

    /* outputs to the auxiliary pins */
    p_s32 aux_duty[CE_NAUX];   /* 0.1 % */
    p_u32 aux_hz[CE_NAUX];     /* 0 = on/off */

    ce_bench bench;
    p_u32 bench_aux_until;     /* ms: aux bench pulse end */
    int primed;
    ce_kick kick;              /* kick-start cranking (kickStartCranking): the interrupt side's copy of the tune's bit */
    /* diagnostics (diag): the knock controller and its burst knock, the software knock's filter and spectrum, misfire
       detection, the warning store and the check engine lamp's blink state. The libraries read the tune in place;
       what the platform feeds them (the knock windows, the DTC producers) is not wired yet. */
    ce_knockc knockc;
    ce_burst burst;
    ce_swknock swk;
    ce_misfire misfire;
    ce_dtc dtc;
    ce_mil mil;
    const struct ce_fuelout *fo;       /* what the protection, launch, trim, fuel and transient libraries publish for the channels (0: none); set by the platform */
    const struct ce_ignidle_out *ig;   /* what the ignition, idle, boost and VVT libraries publish for the channels (0: none); set by the platform */
    const struct ce_gdi_out *gdi;      /* what the high pressure pump and the GDI driver publish for the channels (0: none); set by the platform */
    const struct ce_thr *thr;          /* the throttle airflow model (0: none); set by the platform */
    struct ce_canio *canio;      /* the CAN stack: the bus counters for the channels (0: none); set by the platform */
    const struct ce_chips *chips;      /* the smart driver chips: their counters for the channels (0: none); set by the platform */
    struct ce_extdev *xd;              /* the external devices the tune configures (0: none); set by the platform */
    struct ce_tcu_rt *tcu;             /* the transmission control (0: none); set by the platform */
    const struct cea_rt *act;          /* the actuator libraries' state for the channels (0: none); set by the platform */
    const struct ce_etbs *etb;         /* what the electronic throttle controllers publish for the channels (0: none); set by the platform */
    const struct ce_sdm_out *sd;   /* what the SD manager publishes for the channels (0: no manager); set by the platform */
    unsigned char sd_logging_state;    /* sdLoggingState: the log trigger's state (CE_SDL_*); set by the platform */
    struct ce_dyno *dyno;              /* the virtual dyno (0: none); set by the platform */
    const struct ce_err *err;          /* the error state (0: none): a critical error cuts fuel and spark and switches the drivers
                                          and the auxiliary outputs off; set by the platform */
    int halted;                        /* a critical error is latched: 1 seen by the slow loop, 2 the output queue is emptied too */
    unsigned char sd_wb_status;    /* canReWidebandCmdStatus (ce_wbc, ce_wbsd): CE_WBC_* */
    p_u16 dtc_recent[8];       /* ce_dtc_channels, every slow tick */
    p_u32 rtc_epoch;           /* rtcUnixEpochTime: the real-time clock as Unix time (0: the platform has none) */
    p_s16 mcu_vref_mv;         /* internalVref, mV, and internalMcuTemperature, deg C: the MCU's own sensors, set by */
    signed char mcu_temp;      /* a platform whose board scans them (BOARD_ADC_MCU), else 0 */
    p_u16 dtc_last;
    int dtc_count;
    p_u32 knock_fast_ms;       /* the 200 Hz knock controller callback */
    int prime_armed;           /* key-on seen, prime_t0 valid */
    p_u32 prime_t0;            /* ms of the key-on the delay counts from */
    unsigned char log_status, bench_status;

    /* interrupt-side state */
    p_u32 armed;         /* coil dwell scheduled, bit per coil */
    p_u32 coil_on[CE_NCYL_MAX], coil_fire[CE_NCYL_MAX];
    p_u32 inj_last[CE_NCYL_MAX];
    p_u32 inj_seen;
    p_u32 knock_last[CE_NCYL_MAX];
    p_u32 knock_seen;
    p_u32 map_last[CE_NCYL_MAX];   /* MAP averaging windows (ce_p2_sens.c): last start per cylinder */
    p_u32 map_seen;
    p_u32 squirt_us;     /* last scheduled pulse incl. dead time (for display) */

    /* ce_cyl.h: NULL keeps the stock behaviour */
    const ce_cyl_cfg *cyl;
    ce_cylst cs;
    p_u32 inj_cnt[CE_NCYL_MAX];  /* squirts scheduled per injection slot (interrupt side) */
    int inj_spc;                 /* squirts per cycle and slot at the last scheduling (1 or 2) */
} ce_engine;

void  ce_engine_init(ce_engine *e, const ce_cfg *cfg);
/* init with the two-stroke / no-sync trigger settings given (ce_trig.h; ce_engine_init takes the
   tune's: twoStroke, allow_no_sync). Two-stroke: the cycle is one crank turn, so every cylinder's
   coil and injector run once per turn at the angle ahead of its TDC (cylinder i of the
   firing order at i * 360 / cylinders), as rusEFI's getEngineCycle does. */
void  ce_engine_init_tsk(ce_engine *e, const ce_cfg *cfg, const ce_tsk_cfg *k);
/* init again on a live engine (a restart field of the tune applied): keeps the self-stimulation flag */
void  ce_engine_reload(ce_engine *e, const ce_cfg *cfg);
int   ce_engine_edge(ce_engine *e, int ch, int level, p_u32 now_us);
/* A cam edge on cam input `input` (0..3 = bank * 2 + cam; input 0 is also what ch 1 of
   ce_engine_edge gives) for CE_TRIG_RUSEFI: the engine phase and the VVT position of that
   cam (ce_trigrf_cam_edge). Does nothing for the other trigger types. */
void  ce_engine_cam_edge(ce_engine *e, int input, int level, p_u32 now_us);
/* the same after the cam's inversion (handleVvtCamSignal): for the trigger emulator,
   which plays the signals as the decoder is to see them */
void  ce_engine_cam_front(ce_engine *e, int input, int level, p_u32 now_us);
/* Self-stimulation (the trigger emulator, ce_temu): while on, the sensors' edges
   (ce_engine_edge, ce_engine_cam_edge) are ignored and the emulator's go in through
   ce_engine_stim_edge / ce_engine_cam_front. */
void  ce_engine_self_stim(ce_engine *e, int on);
int   ce_engine_stim_edge(ce_engine *e, int ch, int level, p_u32 now_us);
/* ms: main-loop clock; now_us: the interrupt time base (for the frequency inputs) */
void  ce_engine_slow(ce_engine *e, p_u32 ms, p_u32 now_us, const p_u16 *adc);
/* returns 1 if it queued something (the platform re-arms its output timer) */
int   ce_engine_publish(ce_engine *e, p_u32 now_us);
/* returns 1 if the engine stopped now (all outputs were switched off) */
int   ce_engine_stall(ce_engine *e, p_u32 now_us);
void  ce_engine_och(const ce_engine *e, unsigned char *buf);

/* Bench test (engine stopped only): pulse an output `count` times. out is CE_OUT_*
   (injectors, coils, tach) or 100 + CE_AUX_* (auxiliary pins). Returns 0 if refused. */
int   ce_engine_bench(ce_engine *e, int out, int count, p_u32 on_ms, p_u32 off_ms);

/* Controller commands from the tuner ('Z' sub idx, see ce_ts.h):
     CE_CMD_INJ  idx 1-4   five 5 ms injector pulses
     CE_CMD_COIL idx 1-4   five 3 ms coil charges, a spark each
     CE_CMD_AUX  idx 0-9   an auxiliary pin (CE_AUX_*) on for one second, three times
                 idx 10    the tachometer output
     CE_CMD_PRESET idx 1-CE_NPRESETS, CE_CMD_ETYPE idx = a rusEFI engine_type with a
                 preset (ce_etype.h), CE_CMD_SYS: handled by the platform.
   ce_engine_cmd() returns 1 if started, 0 if refused, -1 if not its command. */
#define CE_CMD_INJ     1
#define CE_CMD_COIL    2
#define CE_CMD_AUX     3
#define CE_CMD_PRESET  4
#define CE_CMD_SYS     5
#define CE_CMD_ETYPE   6
#define CE_SYS_REBOOT   1
#define CE_SYS_DFU      2   /* reboot into the STM32 ROM bootloader (USB DFU) */
#define CE_SYS_WBO      3   /* flash the wideband controller */
#define CE_SYS_LOG_NEW  4   /* close the SD log and start a new file */
#define CE_SYS_LUA_RESET 5  /* reload the Lua script (the console "luareset") */
/* 6: the SD card as a USB drive (conn); 16 and 17 kept from the bootloader branch, 18: remove
   the flash write protection (hwmisc, not merged yet: keep 18 free for it) */
#define CE_SYS_MSC_SD   6   /* toggle: the SD card as a USB drive (the log pauses meanwhile) */
#define CE_SYS_BLT      16  /* reboot into the OpenBLT bootloader (rusEFI console "reboot_openblt";
                               only in a firmware linked behind it, BLT=1) */
#define CE_SYS_WBC      17  /* update the wideband controllers over CAN (rusEFI's "update wideband
                               firmware" bench command; ce_wbc) */
#define CE_SYS_TORQUE   19  /* fill the torque table from the VE table (rusEFI's TS_ESTIMATE_TORQUE_TABLE, ce_torque) */
int   ce_engine_cmd(ce_engine *e, unsigned sub, unsigned idx);

/* Knock: a sampling window has ended. samples: ADC counts (12-bit, biased to mid-
   scale), fs_hz: sample rate; pos: firing position 0..3. Main loop. */
void  ce_knock_window(ce_engine *e, int pos, const p_u16 *samples, int n, p_u32 fs_hz);

/* inside the core: the auxiliary controls (ce_aux.c), run by ce_engine_slow */
void  ce_aux_slow(ce_engine *e, p_u32 dt_ms);
void  ce_knock_slow(ce_engine *e, p_u32 dt_ms);
/* the fuel models translated from rusEFI (ce_fuel.c), in the order ce_engine_slow runs
   them; each is neutral while its setting is off */
void  ce_fx_tcharge_update(ce_engine *e, p_u32 dt_ms);  /* -> e->fx.tchg10 */
p_s32 ce_fx_idle_ve(ce_engine *e, p_s32 ve10, p_s32 load);
p_s32 ce_fx_wot_lambda(ce_engine *e, p_s32 lam1000, p_s32 stoich100);
p_s32 ce_fx_iat_corr(ce_engine *e);                     /* 0.1 %, 1000 = none */
p_s32 ce_fx_baro(ce_engine *e);                         /* 0.1 %, 1000 = none */
p_s32 ce_fx_wall(ce_engine *e, p_s32 fuel_us);           /* the pulse with wall wetting */
p_s32 ce_fx_crank_tps(ce_engine *e, p_s32 crank_us);
p_u32 ce_fx_pulse(ce_engine *e, p_u32 base_us);          /* injector small-pulse correction */
void  ce_fx_cycle(ce_engine *e, p_u32 dt_ms, int fuel_cut, int dfco);
/* the per-cylinder layer of ce_engine_slow() (ce_cyl.c, ce_engine.c) */
p_u32 ce_fuel_rail(ce_engine *e, p_s32 fuel_us);         /* rail pressure compensation, clamp */
void  ce_cyl_slow(ce_engine *e);
void  ce_cyl_dfco(ce_engine *e);                         /* decel cut: films evaporate, per cycle */
float ce_fx_flow(const ce_cfg *c);                       /* the reference injector flow, g/s */

/* exposed for tests */
p_u32 ce_fuel_us(const ce_cfg *c, p_s32 ve10, p_s32 map10, p_s32 iat10, p_s32 lam1000);
p_u32 ce_fuel_air_us(const ce_cfg *c, p_u64 air_ug, p_s32 stoich100, p_s32 lam1000);
p_s32 ce_db10(p_u64 power);
p_s32 ce_goertzel_db10(const p_u16 *x, int n, p_s32 coeff_q14);
p_s32 ce_cos_q14(p_u32 num, p_u32 den);   /* cos(2 pi num / den), Q14 */
p_u32 ce_isqrt64(p_u64 v);

P_END_DECLS

#endif /* CE_ENGINE_H */
