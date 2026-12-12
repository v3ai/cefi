/* ce_irpm.c - instant rpm and the spinning-up state (universal C).
 * Translated from rusEFI firmware/controllers/trigger/instant_rpm_calculator.{h,cpp} and
 * firmware/controllers/engine_cycle/rpm_calculator.cpp (setSpinningUp, setStopSpinning,
 * rpmShaftPositionCallback) at 4185dc5, (C) rusEFI contributors, GPL v3. The changes are
 * listed in ce_irpm.h. */
#include <string.h>
#include "ce_irpm.h"

#define NO_RPM_EVENTS_TIMEOUT_SECS 2UL   /* rpm_calculator.cpp */

void ce_irpm_defaults(ce_irpm_cfg *k)
{
    k->faster_spinup = 0;
    k->always_instant = 0;
}

int ce_irpm_usable(int len)
{
    return len > 0 && len <= CE_IRPM_N;
}

void ce_irpm_reset(ce_irpm *s)
{
    memset(s->t, 0, sizeof(s->t));
    s->spin_n = 0;
    s->have_sync = 0;
    s->prev = 0.0f;
    s->inst = 0.0f;
    s->cmin = 0.0f;
    s->cmax = 0.0f;
    s->range = 0.0f;
    s->last_idx = 0u;
}

void ce_irpm_stop(ce_irpm *s)
{
    s->spinning = 0;
    s->up = 0;
    ce_irpm_reset(s);
}

void ce_irpm_error(ce_irpm *s)
{
    ce_irpm_reset(s);
    s->tdc_set = 0;
}

/* InstantRpmCalculator::setLastEventTimeForInstantRpm */
void ce_irpm_spin_event(ce_irpm *s, const ce_tw *tw, p_u32 now)
{
    if (s->spin_n >= CE_IRPM_SPIN || s->spin_n >= CE_IRPM_N)
        return;                 /* too many events while trying to find the sync point */
    if (s->have_sync) {
        /* not reached after a reset (every loss of sync resets); the shared array holds
           synchronized times, which the pre-sync events would corrupt */
        ce_irpm_reset(s);
    }
    s->t[s->spin_n] = now;
    /* with only rising edges the odd slots, where falling edges would go, stay empty */
    s->spin_n += tw->only_rising ? 2 : 1;
}

void ce_irpm_proper_state(ce_irpm *s, const ce_irpm_cfg *k, const ce_tw *tw, int synced,
                          p_u32 now)
{
    if (!k->faster_spinup)
        return;
    /* rusEFI: only a completely stopped and non-spinning engine can enter spinning up.
       After setStopSpinning the state is STOPPED, so !isSpinning is the whole test */
    if (!s->spinning) {
        s->up = 1;
        s->spin_n = 0;
        s->spinning = 1;
    }
    /* update the variables the early instant rpm needs */
    if (s->up && !synced)
        ce_irpm_spin_event(s, tw, now);
}

/* InstantRpmCalculator::movePreSynchTimestamps: the events before the sync go where
   they belong in the cycle (the last one is the one before the sync point) */
void ce_irpm_move_presync(ce_irpm *s, const ce_tw *tw)
{
    int size = ce_tw_length(tw), n, src, dst, i;

    if (!ce_irpm_usable(size)) {
        s->spin_n = 0;
        return;
    }
    n = s->spin_n < size ? s->spin_n : size;
    if (n >= size) {
        /* only copy one trigger length worth of events, filling the whole buffer */
        src = s->spin_n - size;
        dst = 0;
    } else {
        /* less than one full cycle: copy to the end of the buffer */
        src = 0;
        dst = size - s->spin_n;
    }
    /* rusEFI copies from spinningEvents[] into a zeroed timeOfLastEvent[]; one array here,
       so move, then clear everything outside the destination */
    if (n > 0)
        memmove(s->t + dst, s->t + src, (size_t)n * sizeof(s->t[0]));
    for (i = 0; i < dst; i++)
        s->t[i] = 0u;
    for (i = dst + n; i < CE_IRPM_N; i++)
        s->t[i] = 0u;
    s->spin_n = 0;              /* deviation: the pre-sync events are used once */
    s->have_sync = 1;
}

/* InstantRpmCalculator::calculateInstantRpm */
static float calc(ce_irpm *s, const ce_tw *tw, const ce_tw_angles *fa, p_u32 index,
                  p_u32 now, float ticks_per_us, float cycle)
{
    p_u32 before, ago, time;
    float cur, prev_angle, diff, rpm;
    int pi;

    if (index >= (p_u32)ce_tw_length(tw) || index >= (p_u32)CE_IRPM_N)
        return s->prev;
    /* the previous time at this index: a single tooth trigger needs it (see below) */
    before = s->t[index];
    s->t[index] = now;
    s->have_sync = 1;
    cur = fa->a[index];
    /* hunt for a tooth ~90 degrees ago to compare to the current time */
    prev_angle = ce_tw_wrap(cur - 90.0f, cycle);
    pi = ce_tw_find_angle_index(tw, fa, prev_angle);
    if (pi < 0 || pi >= CE_IRPM_N)
        return s->prev;
    ago = s->t[pi];
    /* wrap into the right range (could be -630 when we want +90) */
    diff = ce_tw_wrap(cur - fa->a[pi], cycle);
    /* a single tooth trigger: every angle maps to the same index, so use the previous
       time at it and the whole engine cycle: one revolution to the next */
    if (pi == (int)index) {
        ago = before;
        diff = cycle;
    }
    /* no previous timestamp: the instant rpm is not ready yet */
    if (ago == 0u)
        return s->prev;
    time = now - ago;
    if (time == 0u)
        return s->prev;               /* avoid divide-by-0 */
    rpm = (60000000.0f / 360.0f * ticks_per_us) * diff / (float)time;
    /* this fixes early rpm instability based on incomplete data */
    if (rpm < CE_IRPM_LOW)
        return s->prev;
    s->prev = rpm;
    /* track min/max within the engine cycle and publish the range once per cycle. An index
       at or below the previous one means a new engine cycle started; '<=' also covers
       single tooth triggers where every event is the same index */
    if (index <= s->last_idx) {
        s->range = s->cmin > 0.0f ? s->cmax - s->cmin : 0.0f;
        s->cmin = rpm;
        s->cmax = rpm;
    } else {
        /* std::min(a, b) is (b < a) ? b : a, std::max(a, b) is (a < b) ? b : a */
        s->cmin = !(s->cmin > 0.0f) ? rpm : (rpm < s->cmin ? rpm : s->cmin);
        s->cmax = s->cmax < rpm ? rpm : s->cmax;
    }
    s->last_idx = index;
    return rpm;
}

/* InstantRpmCalculator::updateInstantRpm */
float ce_irpm_update(ce_irpm *s, const ce_tw *tw, const ce_tw_angles *fa, p_u32 index,
                     p_u32 now, float ticks_per_us, float cycle)
{
    s->inst = calc(s, tw, fa, index, now, ticks_per_us, cycle);
    return s->inst;
}

int ce_irpm_shaft(ce_irpm *s, const ce_irpm_cfg *k, const ce_tw *tw, const ce_tw_angles *fa,
                  p_u32 index, p_u32 now, p_u32 ticks_per_s, float ticks_per_us, float cycle,
                  float *rpm)
{
    if (index == 0u) {
        /* checkIfSpinning: lastTdcTimer within 2 s (the engine moved: this edge; the stop
           window of the shutdown controller is not modelled) */
        int had = s->tdc_set &&
                  (p_u32)(now - s->tdc_t) <= (p_u32)(NO_RPM_EVENTS_TIMEOUT_SECS * ticks_per_s);

        s->tdc_t = now;
        s->tdc_set = 1;
        if (had) {
            /* rusEFI sets the cycle rpm here (setRpmValue), which ends SPINNING_UP;
               cefi's own speed takes over */
            if (!k->always_instant)
                s->up = 0;
        } else {
            /* we are here only once the trigger is synchronized for the first time, while
               going from spinning to running */
            ce_irpm_move_presync(s, tw);
        }
    }
    (void)ce_irpm_update(s, tw, fa, index, now, ticks_per_us, cycle);
    if (k->always_instant) {
        s->up = 0;                    /* setRpmValue leaves SPINNING_UP */
        *rpm = s->inst;
        return 1;
    }
    if (s->up) {
        *rpm = s->inst;
        return 1;
    }
    return 0;
}

/* rotateArray: element i moves to (i + offset) % total, in place by three reversals */
static void reverse(p_u32 *a, int from, int to)
{
    to--;
    while (from < to) {
        p_u32 x = a[from];
        a[from] = a[to];
        a[to] = x;
        from++;
        to--;
    }
}

void ce_irpm_offset(ce_irpm *s, int total, int offset)
{
    int k;

    if (total <= 1 || total > CE_IRPM_N)
        return;
    k = offset % total;
    if (k < 0)
        k += total;
    if (k == 0)
        return;
    reverse(s->t, 0, total);
    reverse(s->t, 0, k);
    reverse(s->t, k, total);
}

float ce_irpm_rpm(const ce_irpm *s)
{
    return s->inst;
}

float ce_irpm_range(const ce_irpm *s)
{
    return s->range;
}
