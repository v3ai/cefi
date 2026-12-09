/* ce_sched.c - output action queue (universal C). */
#include "ce_sched.h"

void ce_q_init(ce_queue *q)
{
    q->n = 0;
    q->dropped = 0;
}

p_bool ce_q_add(ce_queue *q, p_u32 t, int out, int on)
{
    int i;

    if (q->n >= CE_QLEN) {
        q->dropped++;
        return P_FALSE;
    }
    i = q->n;
    /* shift later actions up; equal times keep insertion order */
    while (i > 0 && ce_time_before(t, q->a[i - 1].t)) {
        q->a[i] = q->a[i - 1];
        i--;
    }
    q->a[i].t = t;
    q->a[i].out = (unsigned char)out;
    q->a[i].on = (unsigned char)(on ? 1 : 0);
    q->n++;
    return P_TRUE;
}

p_bool ce_q_next(const ce_queue *q, p_u32 *t)
{
    if (q->n == 0)
        return P_FALSE;
    *t = q->a[0].t;
    return P_TRUE;
}

static void remove_at(ce_queue *q, int k)
{
    int i;
    for (i = k; i + 1 < q->n; i++)
        q->a[i] = q->a[i + 1];
    q->n--;
}

p_bool ce_q_pop_due(ce_queue *q, p_u32 now, ce_act *out)
{
    if (q->n == 0 || ce_time_before(now, q->a[0].t))
        return P_FALSE;
    *out = q->a[0];
    remove_at(q, 0);
    return P_TRUE;
}

int ce_q_cancel_after(ce_queue *q, int out, int on, p_u32 t)
{
    int i = 0, n = 0;

    while (i < q->n) {
        if ((int)q->a[i].out == out && (int)q->a[i].on == (on ? 1 : 0) &&
            ce_time_before(t, q->a[i].t)) {
            remove_at(q, i);
            n++;
        } else {
            i++;
        }
    }
    return n;
}

void ce_q_cancel_out(ce_queue *q, int out)
{
    int i = 0;

    while (i < q->n) {
        if ((int)q->a[i].out == out)
            remove_at(q, i);
        else
            i++;
    }
}

int ce_q_cancel_at(ce_queue *q, int out, int on, p_u32 t)
{
    int i;

    for (i = 0; i < q->n; i++) {
        if ((int)q->a[i].out == out && (int)q->a[i].on == (on ? 1 : 0) && q->a[i].t == t) {
            remove_at(q, i);
            return 1;
        }
    }
    return 0;
}
