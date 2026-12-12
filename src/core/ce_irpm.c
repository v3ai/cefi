/* ce_irpm.c - instant RPM (universal C).
 * Translated from rusEFI firmware/controllers/trigger/instant_rpm_calculator.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Differences from the C++: plain arrays and
 * integer indices; the cycle length and the trigger angles are arguments, not read
 * from the global engine; std::min / std::max written out with their exact operand
 * order; the tick length is a field (rusEFI's US_TO_NT_MULTIPLIER). */
#include <string.h>
#include "ce_irpm.h"
#include "ce_fmath.h"

void ce_irpm_reset(ce_irpm *r)
{
    memset(r->tole, 0, sizeof(r->tole));
    memset(r->spin, 0, sizeof(r->spin));
    r->spin_index = 0;
    r->prev = 0.0f;
    r->rpm = 0.0f;
    r->cmin = 0.0f;
    r->cmax = 0.0f;
    r->range = 0.0f;
    r->last_index = 0u;
    /* rusEFI's resetInstantRpm leaves instantRpmValue[] and the ratio alone */
}

void ce_irpm_init(ce_irpm *r, int ticks_per_us)
{
    memset(r, 0, sizeof(*r));
    r->ticks_per_us = (float)(ticks_per_us > 0 ? ticks_per_us : 1);
    r->low_rpm = CE_IRPM_LOW_RPM;
}

void ce_irpm_spin_event(ce_irpm *r, p_u32 now, p_bool only_rising)
{
    /* too many events while looking for the sync point: rusEFI stops recording too */
    if (r->spin_index < 0 || r->spin_index >= CE_IRPM_SPIN)
        return;
    r->spin[r->spin_index] = now;
    /* with only rising edges the odd slots (the falls) are never written */
    r->spin_index += only_rising ? 2 : 1;
}

void ce_irpm_move_presync(ce_irpm *r, int length)
{
    /* the teeth that came before synchronization go where they would have been */
    int n, src, dst;

    if (length < 0)
        length = 0;
    if (length > CE_IRPM_EVENTS)
        length = CE_IRPM_EVENTS;
    n = r->spin_index < length ? r->spin_index : length;
    if (n >= length) {
        /* one cycle of events fills the whole buffer */
        src = r->spin_index - length;
        dst = 0;
    } else {
        /* less than a cycle: to the end of the buffer */
        src = 0;
        dst = length - r->spin_index;
    }
    if (n > 0 && src + n <= CE_IRPM_SPIN)
        memcpy(r->tole + dst, r->spin + src, (size_t)n * sizeof(r->tole[0]));
}

/* rusEFI: rotateArray (firmware/util/arrays_util.h): element i moves to (i + offset) mod
   size, in place with three reversals (no buffer: this runs in the trigger interrupt).
   Deviation: the offset is normalised by the caller below. */
static void rev_u32(p_u32 *a, int n)
{
    int i = 0, j = n - 1;
    p_u32 t;

    while (i < j) {
        t = a[i];
        a[i++] = a[j];
        a[j--] = t;
    }
}

static void rev_f(float *a, int n)
{
    int i = 0, j = n - 1;
    float t;

    while (i < j) {
        t = a[i];
        a[i++] = a[j];
        a[j--] = t;
    }
}

void ce_irpm_offset_indices(ce_irpm *r, int total, int offset)
{
    if (total <= 0 || total > CE_IRPM_EVENTS)
        return;
    offset %= total;
    if (offset < 0)
        offset += total;
    if (offset == 0)
        return;
    rev_u32(r->tole, total - offset);
    rev_u32(r->tole + (total - offset), offset);
    rev_u32(r->tole, total);
    rev_f(r->ival, total - offset);
    rev_f(r->ival + (total - offset), offset);
    rev_f(r->ival, total);
}

float ce_irpm_update(ce_irpm *r, const ce_tw *s, const ce_tw_angles *d, float engine_cycle,
                     p_u32 index, p_u32 now)
{
    p_u32 before, t90, dt;
    float cur, prev_angle, diff, rpm;
    int pi;

    if (index >= (p_u32)CE_IRPM_EVENTS) {
        /* rusEFI: assertIsInBoundsWithResult, which returns 0 */
        r->rpm = 0.0f;
        return 0.0f;
    }
    /* the time of the previous event at this index, for single tooth triggers */
    before = r->tole[index];
    r->tole[index] = now;

    cur = d->a[index];
    /* look for the tooth about 90 degrees ago */
    prev_angle = ce_tw_wrap(cur - 90.0f, engine_cycle);
    pi = ce_tw_find_angle_index(s, d, prev_angle);
    if (pi < 0 || pi >= CE_IRPM_EVENTS) {
        r->rpm = r->prev;
        return r->prev;
    }
    t90 = r->tole[pi];
    diff = ce_tw_wrap(cur - d->a[pi], engine_cycle);
    /* a single tooth: every event has one angle, so findAngleIndex gives this index; the
       time was just overwritten and the angle is 0: use the last turn instead */
    if (pi == (int)index) {
        t90 = before;
        diff = engine_cycle;
    }
    /* no earlier timestamp: not ready yet */
    if (t90 == 0u) {
        r->rpm = r->prev;
        return r->prev;
    }
    dt = now - t90;
    if (dt == 0u) {
        r->rpm = r->prev;
        return r->prev;
    }
    rpm = (60000000.0f / 360.0f * r->ticks_per_us) * diff / (float)dt;
    r->ival[index] = rpm;
    /* keeps the early, incomplete data from jumping about */
    if (rpm < r->low_rpm) {
        r->rpm = r->prev;
        return r->prev;
    }
    r->prev = rpm;
    /* min and max within the engine cycle; an index at or below the last one means the
       trigger wrapped (also every event of a single tooth trigger) */
    if (index <= r->last_index) {
        r->range = r->cmin > 0.0f ? r->cmax - r->cmin : 0.0f;
        r->cmin = rpm;
        r->cmax = rpm;
    } else {
        /* std::min(a, b) is (b < a) ? b : a; std::max(a, b) is (a < b) ? b : a */
        r->cmin = r->cmin > 0.0f ? (rpm < r->cmin ? rpm : r->cmin) : rpm;
        r->cmax = r->cmax < rpm ? rpm : r->cmax;
    }
    r->last_index = index;
    if (r->ival[pi] > 0.0f || r->ival[pi] < 0.0f)
        r->ratio = rpm / r->ival[pi];
    else
        r->ratio = 0.0f;     /* rusEFI divides by zero here and gets inf/nan */
    r->rpm = rpm;
    return rpm;
}

float ce_irpm_range(const ce_irpm *r)
{
    return r->range;
}
