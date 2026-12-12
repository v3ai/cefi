/* ce_sched.h - time-ordered queue of output actions (universal C).
 *
 * The engine core adds actions from the trigger interrupt; the platform's timer
 * interrupt pops the due ones and drives the pins. The two interrupts must run at
 * the same priority (they never preempt each other), so no locking is needed.
 */
#ifndef CE_SCHED_H
#define CE_SCHED_H

#include "ce_math.h"

P_BEGIN_DECLS

/* Logical output channels. Injector k and coil k belong to cylinder k + 1; the
   platform maps each to a board pin (the tune's inj_pin / ign_pin). */
#define CE_NCYL_MAX    12
#define CE_OUT_INJ(k)  (k)
#define CE_OUT_IGN(k)  (CE_NCYL_MAX + (k))
#define CE_OUT_TACH    (2 * CE_NCYL_MAX)        /* tachometer pulse */
#define CE_OUT_KNOCK(k) (2 * CE_NCYL_MAX + 1 + (k))   /* knock window, cylinder k (not a pin) */
#define CE_OUT_MAPW(k) (3 * CE_NCYL_MAX + 1 + (k))   /* MAP averaging window, cylinder k (not a pin) */
#define CE_NOUT        (4 * CE_NCYL_MAX + 1)
#define CE_NPIN        (2 * CE_NCYL_MAX + 1)    /* channels below this drive pins */
#define CE_IS_INJ(o)   ((o) >= 0 && (o) < CE_NCYL_MAX)
#define CE_IS_IGN(o)   ((o) >= CE_NCYL_MAX && (o) < 2 * CE_NCYL_MAX)
#define CE_IS_KNOCK(o) ((o) > CE_OUT_TACH && (o) < CE_OUT_MAPW(0))
#define CE_IS_MAPW(o)  ((o) >= CE_OUT_MAPW(0) && (o) < CE_NOUT)

/* the first four, by name */
#define CE_OUT_INJ1 CE_OUT_INJ(0)
#define CE_OUT_INJ2 CE_OUT_INJ(1)
#define CE_OUT_INJ3 CE_OUT_INJ(2)
#define CE_OUT_INJ4 CE_OUT_INJ(3)
#define CE_OUT_IGN1 CE_OUT_IGN(0)
#define CE_OUT_IGN2 CE_OUT_IGN(1)
#define CE_OUT_IGN3 CE_OUT_IGN(2)
#define CE_OUT_IGN4 CE_OUT_IGN(3)

#define CE_QLEN 128

typedef struct ce_act {
    p_u32 t;
    unsigned char out;
    unsigned char on;
} ce_act;

typedef struct ce_queue {
    ce_act a[CE_QLEN];
    int n;
    p_u32 dropped;        /* actions lost because the queue was full */
} ce_queue;

void   ce_q_init(ce_queue *q);
/* insert in time order (stable for equal times). P_FALSE if full. */
p_bool ce_q_add(ce_queue *q, p_u32 t, int out, int on);
/* earliest pending time; P_FALSE if empty */
p_bool ce_q_next(const ce_queue *q, p_u32 *t);
/* pop the earliest action if it is due at `now`; P_FALSE if none is */
p_bool ce_q_pop_due(ce_queue *q, p_u32 now, ce_act *out);
/* remove pending actions for `out` with level `on` scheduled after `t` */
int    ce_q_cancel_after(ce_queue *q, int out, int on, p_u32 t);
/* remove one pending action for `out` with level `on` at exactly time `t`; 1 if found */
int    ce_q_cancel_at(ce_queue *q, int out, int on, p_u32 t);
/* remove everything for `out` */
void   ce_q_cancel_out(ce_queue *q, int out);

P_END_DECLS

#endif /* CE_SCHED_H */
