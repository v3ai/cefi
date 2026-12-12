/* ce_kick.c - kick-start cranking for bikes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_central.cpp
 * (handleKickStart, kickStartFire) and controllers/limp_manager.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. See ce_kick.h. */
#include "ce_kick.h"

void ce_kick_defaults(ce_kick_cfg *c)
{
    c->enabled = P_FALSE;
    c->max_rpm = CE_KICK_MAX_RPM;
}

void ce_kick_init(ce_kick *k, const ce_kick_cfg *c)
{
    k->cfg = *c;
    k->pending = P_FALSE;
    k->fire_t = 0u;
}

void ce_kick_reset(ce_kick *k)
{
    k->pending = P_FALSE;
    k->fire_t = 0u;
}

p_bool ce_kick_suppress_spark(const ce_kick_cfg *c, p_u32 rpm)
{
    return c->enabled && rpm < c->max_rpm;
}

/* rusEFI's scheduling_s::isScheduled: the release counts as pending only while it is
 * really still in the queue (not when the timer already popped it, nor when its time has
 * merely passed with the timer late). */
static p_bool kick_release_queued(ce_kick *k, const ce_queue *q)
{
    int i;

    if (!k->pending)
        return P_FALSE;
    for (i = 0; i < q->n; i++) {
        if (q->a[i].out == (unsigned char)CE_OUT_IGN(0) && q->a[i].on == 0u && q->a[i].t == k->fire_t)
            return P_TRUE;
    }
    k->pending = P_FALSE;
    return P_FALSE;
}

unsigned ce_kick_edge(ce_kick *k, ce_queue *q, int level, p_u32 rpm, p_bool ign_enabled,
                      p_bool spark_allowed, p_u32 dwell_us, p_u32 now)
{
    if (!k->cfg.enabled || !ign_enabled)
        return 0u;
    if (!level)
        return 0u;                        /* SHAFT_PRIMARY_RISING only */
    if (rpm >= k->cfg.max_rpm)
        return 0u;
    if (!spark_allowed)
        return 0u;
    if (dwell_us == 0u)
        return 0u;                        /* refuse to charge a coil with no release time */
    /* if the previous release is still pending the scheduler ignores this reschedule */
    if (!kick_release_queued(k, q)) {
        /* both releases must fit, else the coils would stay charged: do nothing */
        if (q->n + 2 > CE_QLEN)
            return 0u;
        k->fire_t = now + dwell_us;
        k->pending = P_TRUE;
        (void)ce_q_add(q, k->fire_t, CE_OUT_IGN(0), 0);
        (void)ce_q_add(q, k->fire_t, CE_OUT_IGN(1), 0);
    }
    return 3u;
}
