/* ce_trignf.c - rusEFI's noiseless trigger decoder filter (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_central.cpp
 * (TriggerNoiseFilter::noiseFilter, resetAccumSignalData) at 4185dc5, (C) rusEFI
 * contributors, GPL v3. See ce_trignf.h for what differs. */
#include <string.h>
#include "ce_trignf.h"
#include "ce_math.h"

void ce_trignf_defaults(ce_trignf_cfg *c)
{
    c->enabled = P_FALSE;
}

void ce_trignf_reset(ce_trignf *f)
{
    f->seen[0] = f->seen[1] = P_FALSE;
    f->last[0] = f->last[1] = 0u;
    f->accum[0] = f->accum[1] = 0u;
    f->prev[0] = f->prev[1] = 0u;
}

p_bool ce_trignf_pass(ce_trignf *f, const ce_tw *s, const ce_tdec *d, int level, p_u32 now)
{
    int sig = level ? 1 : 0, os = 1 - sig;
    p_u64 allowed, min_allowed, max_allowed, cur;
    p_bool gap_expected;

    /* update the period accumulator: a rising edge ends the '0' period (it is added to
       the rising slot, as rusEFI does) */
    if (f->seen[sig])
        f->accum[sig] += ce_time_since(now, f->last[sig]);
    f->seen[sig] = P_TRUE;
    f->last[sig] = now;

    cur = f->accum[sig];
    /* compare with the other level's last normal period */
    allowed = f->prev[os];
    /* rusEFI: isSynchronizationNeeded && getShaftSynchronized() &&
       eventCount[primary] + 1 == getExpectedEventCount(primary) */
    gap_expected = s->sync_needed && d->synced &&
                   (d->event_count[CE_TW_PRIMARY] + 1u) == ce_tw_expected(s, CE_TW_PRIMARY);
    if (gap_expected)
        allowed *= (p_u64)(s->sync_ratio_avg > 0 ? s->sync_ratio_avg : 0);
    /* at least 2/3 of the previous period (rapid speed changes), at most 5/4 to count as
       a normal period (rusEFI's empirical 'magic' coefficients) */
    min_allowed = 2u * allowed / 3u;
    max_allowed = 5u * allowed / 4u;
    if (cur >= min_allowed) {
        if (!gap_expected && (max_allowed == 0u || cur <= max_allowed))
            f->prev[sig] = (p_u32)cur;
        f->accum[sig] = 0u;
        return P_TRUE;
    }
    /* premature edges are interference */
    f->drops++;
    return P_FALSE;
}
