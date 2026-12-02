/* ce_stim.h - trigger patterns and their playback (universal C).
 *
 * The geometry of the crank and cam signals the tests feed the engine, and the player
 * that turns a pattern into edge times for the "stim" bench firmware (a board that
 * plays a pattern out of two pins into a real ECU). The tests' simulator and the
 * firmware use this one module, so the bench and the simulator agree by construction.
 *
 * A pattern is a list of edges over the 720-degree cycle, sorted by angle:
 * angle in centidegrees (0 = TDC of cylinder 1), channel 0 = crank, 1 = cam, level
 * after the edge (1 = high).
 */
#ifndef CE_STIM_H
#define CE_STIM_H

#include "port.h"
#include "ce_math.h"

P_BEGIN_DECLS

#define CE_STIM_MAXEDGE 260

typedef struct ce_stim_edge {
    p_s32 ang;
    int ch, lvl;
} ce_stim_edge;

typedef struct ce_stim_pat {
    ce_stim_edge e[CE_STIM_MAXEDGE];
    int n;
} ce_stim_pat;

/* Miata NA CAS (SGT on the crank channel, SGC on the cam channel) in the TDC-1 frame */
void ce_stim_pat_na(ce_stim_pat *p);
/* Miata NB: crank teeth 4 deg low pulses ending 100/170 deg after each TDC; cam pair at
   cam_sync - 38 and cam_sync, single at cam_sync + 360, each 20 deg high (centidegrees);
   vvt shifts the cam edges (centidegrees) */
void ce_stim_pat_nb(ce_stim_pat *p, p_s32 cam_sync, p_s32 vvt);
/* n-m missing-tooth wheel: teeth rising at off + k * turn / n (k = 0 first after the
   gap), half a tooth high; on the crank repeated each turn, on the cam (on_cam) one
   720-degree turn. cam >= 0 adds one cam tooth rising at cam + vvt, 20 deg high.
   Returns 0, or -1 if the wheel is unusable (3 <= n <= 200, 1 <= m <= n - 2, and
   the edges must fit CE_STIM_MAXEDGE). */
int ce_stim_pat_wheel(ce_stim_pat *p, int n, int m, int on_cam, p_s32 off, p_s32 cam, p_s32 vvt);

/* ---- the player ---------------------------------------------------------- */

#define CE_STIM_NA    0
#define CE_STIM_NB    1
#define CE_STIM_WHEEL 2

#define CE_STIM_RPM_MIN10   100L        /* 10 rpm: an edge gap stays under 2^31 ticks */
#define CE_STIM_RPM_MAX10   200000L     /* 20000 rpm */
#define CE_STIM_NB_CAM      9000L       /* NB cam_sync of the 'p nb' pattern: 90 deg */

typedef struct ce_stim {
    /* what was asked for; the playing pattern follows at the next cycle start */
    int kind, wn, wm, w_on_cam;
    p_s32 w_off, w_cam, vvt;            /* centidegrees */
    int pending;
    char name[16];
    p_u32 rpm10;                        /* rpm x 10 now */
    p_u32 ramp_from10, ramp_to10;
    p_u64 ramp_len, ramp_el;            /* ticks; ramp_len 0 = no ramp */
    /* playing */
    ce_stim_pat pat;
    int run, pi;
    int level[2];                       /* what each pin should be now */
    p_u32 clk;                          /* timer ticks per second */
    p_u32 t_next;                       /* timer tick of the next edge, pat.e[pi] */
    p_u64 rem;                          /* fraction of a tick carried between edges */
    /* the command line being received */
    char line[40];
    int nline;
} ce_stim;

void ce_stim_init(ce_stim *s, p_u32 clk);
/* Start playing at timer tick `now` (the first edge comes 10 ms later). Returns 0, or
   -1 if the pattern cannot be built. */
int  ce_stim_start(ce_stim *s, p_u32 now);
void ce_stim_stop(ce_stim *s);
/* The edge due at s->t_next: puts its channel and level in *ch and *lvl, updates
   s->level, and sets s->t_next to the following edge. Call while s->run. */
void ce_stim_step(ce_stim *s, int *ch, int *lvl);

/* Text protocol, one command per line:
     p na | p nb | p N-M [cam_deg [off_deg]] | p N-Mc [off_deg]   pattern (Mc: wheel on the cam)
     r <rpm>      rpm, 10..20000, one decimal allowed
     n <deg>      cam phase offset, -360..360, applied from the next cycle
     g            go        s   stop
     a <from> <to> <seconds>   rpm ramp, 1..3600 s, then holds <to>
     ?            status
   ce_stim_putc takes one received byte; returns 1 when a reply (no newline) is in
   `reply` (cap bytes). `now` is the timer tick, used when a command starts the player. */
int  ce_stim_putc(ce_stim *s, int c, char *reply, size_t cap, p_u32 now);

P_END_DECLS

#endif
