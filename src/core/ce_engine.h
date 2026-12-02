/* ce_engine.h - engine control: sensors, fuel, spark, scheduling (universal C).
 *
 * Call pattern (the platform owns the clock and the interrupts):
 *   ce_engine_init()                once, and again after the tune changed
 *   ce_engine_edge()                from the crank/cam input interrupt, every edge
 *   ce_q_pop_due(&e->q, ...)        from the output timer interrupt (same priority)
 *   ce_engine_slow()                ~1 kHz from the main loop: sensors, fuel and spark
 *                                   targets (into e->next)
 *   ce_engine_publish()             right after, with the two interrupts masked: copies
 *                                   e->next to e->cur, which the interrupt code reads
 *   ce_engine_stall()               from the main loop; stops all outputs if the engine stopped
 */
#ifndef CE_ENGINE_H
#define CE_ENGINE_H

#include "ce_cfg.h"
#include "ce_trig.h"
#include "ce_sched.h"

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

/* status bits (output channel "status") */
#define CE_ST_CRANKING  0x0001u
#define CE_ST_RUNNING   0x0002u
#define CE_ST_REVLIMIT  0x0004u
#define CE_ST_FAN       0x0008u
#define CE_ST_PUMP      0x0010u
#define CE_ST_DRIVERS   0x0020u
#define CE_ST_AE        0x0040u
#define CE_ST_CLT_FAIL  0x0080u
#define CE_ST_MAP_FAIL  0x0100u
#define CE_ST_TUNE_BAD  0x0200u   /* stored tune invalid, or an edit was not applied */
#define CE_ST_DEFAULTS  0x0400u   /* running on the factory tune */
#define CE_ST_HSE_FAIL  0x0800u   /* crystal did not start: internal oscillator, no USB */

#define CE_OCH_SIZE 40

/* what the interrupt code needs; computed in the main loop */
typedef struct ce_targets {
    p_u32 fuel_us;       /* fuel per cylinder per cycle, without dead time */
    p_u32 crank_us;      /* cranking squirt, without dead time */
    p_u32 dead_us;
    p_s32 adv;           /* spark advance, cdeg BTDC */
    p_u32 dwell_us;
    p_u32 max_dwell_us;
    p_s32 inj_end;       /* end of injection, cdeg BTDC compression */
    int cranking;
    int fuel_cut;
    int ign_cop;         /* config wants coil on plug */
    int inj_seq;         /* config wants sequential */
} ce_targets;

typedef struct ce_engine {
    const ce_cfg *cfg;
    ce_trig trig;
    ce_queue q;
    ce_targets next, cur;

    /* sensors (main loop) */
    p_s32 mv[CE_NAN];    /* pin voltages, mV */
    p_s32 map10, tps10, clt10, iat10, vbat;
    p_s32 ve10, lam1000, wue10, ae10;
    p_u32 rpm;
    p_u32 ms;            /* main-loop clock, ms */
    p_u32 status;
    p_u32 ext_status;    /* CE_ST_* bits the platform adds */
    int revlim;
    p_s32 tps_last10;
    p_u32 tps_last_ms;
    p_u32 ae_end_ms;
    p_u32 last_tooth_ms; /* main-loop view of engine rotation */
    p_u32 teeth_seen;
    int fan, pump, drivers;
    int tune_ok;

    /* interrupt-side state */
    unsigned armed;      /* coil dwell scheduled, bit per IGN output */
    p_u32 coil_on[4], coil_fire[4];
    p_u32 inj_last[4];
    unsigned inj_seen;
    p_u32 squirt_us;     /* last scheduled pulse incl. dead time (for display) */
} ce_engine;

void  ce_engine_init(ce_engine *e, const ce_cfg *cfg);
int   ce_engine_edge(ce_engine *e, int ch, int level, p_u32 now_us);
void  ce_engine_slow(ce_engine *e, p_u32 ms, const p_u16 *adc);
void  ce_engine_publish(ce_engine *e);
/* returns 1 if the engine stopped now (all outputs were switched off) */
int   ce_engine_stall(ce_engine *e, p_u32 now_us);
void  ce_engine_och(const ce_engine *e, unsigned char *buf);

/* exposed for tests */
p_u32 ce_fuel_us(const ce_cfg *c, p_s32 ve10, p_s32 map10, p_s32 iat10, p_s32 lam1000);

P_END_DECLS

#endif /* CE_ENGINE_H */
