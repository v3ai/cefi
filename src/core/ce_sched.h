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

/* outputs */
#define CE_OUT_INJ1 0
#define CE_OUT_INJ2 1
#define CE_OUT_INJ3 2
#define CE_OUT_INJ4 3
#define CE_OUT_IGN1 4
#define CE_OUT_IGN2 5
#define CE_OUT_IGN3 6
#define CE_OUT_IGN4 7
#define CE_OUT_TACH 8      /* tachometer pulse */
#define CE_OUT_KNOCK1 9    /* knock sampling window, firing positions 1..4 (not a pin) */
#define CE_OUT_KNOCK4 12
#define CE_NOUT     13
#define CE_NPIN     9      /* outputs 0..8 are pins */

#define CE_QLEN 64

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
/* remove everything for `out` */
void   ce_q_cancel_out(ce_queue *q, int out);

P_END_DECLS

#endif /* CE_SCHED_H */
