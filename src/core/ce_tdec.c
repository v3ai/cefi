/* ce_tdec.c - the trigger decoder (universal C). See ce_tdec.h.
 * Translated from rusEFI firmware/controllers/trigger/trigger_decoder.cpp,
 * trigger_simulator.cpp and trigger_emulator_algo.cpp at 4185dc5, (C) rusEFI
 * contributors, GPL v3. Comments marked "rusEFI:" name the C++ they stand for. */
#include <string.h>
#include "ce_tdec.h"
#include "ce_fmath.h"

#define NOISE_RATIO_THRESHOLD 3000.0f
#define TEST_REVOLUTIONS 6

void ce_tdec_reset(ce_tdec *d)
{
    p_u32 tps = d->ticks_per_s;
    int type = d->trigger_type;
    float *log = d->gap_log;
    p_bool *log_set = d->gap_log_set;
    int log_n = d->gap_log_n;
    float rpm = d->rpm;

    memset(d, 0, sizeof(*d));
    d->ticks_per_s = tps ? tps : 1000000UL;
    d->trigger_type = type;
    d->gap_log = log;
    d->gap_log_set = log_set;
    d->gap_log_n = log_n;
    d->rpm = rpm;
    d->prev_signal = CE_EV_PRIMARY_FALL;
    d->first_event = P_TRUE;
}

/* rusEFI: (float)a / b, where b == 0 gives inf or NaN; neither is used before the
   decoder has two real gaps, and both compare like these stand-ins */
static float ratio(p_u32 a, p_u32 b)
{
    if (b == 0u)
        return a > 0u ? 3.0e38f : 0.0f;
    return (float)a / (float)b;
}

static p_bool in_range(float lo, float v, float hi)
{
    return v >= lo && v <= hi;
}

static p_bool consider_edge(const ce_tw *s, int wheel, int edge)
{
    if (wheel != CE_TW_PRIMARY && s->only_primary_for_sync)
        return P_FALSE;
    switch (s->sync_edge) {
    case CE_SE_BOTH:
        return P_TRUE;
    case CE_SE_FALL:
        return edge == CE_TV_FALL;
    default:                                /* Rise, RiseOnly */
        return edge == CE_TV_RISE;
    }
}

/* rusEFI: nextTriggerEvent() */
static void next_event(ce_tdec *d, const ce_tw *s)
{
    if (s->only_rising)
        d->index++;
    d->index++;
}

static int counters_error(const ce_tdec *d, const ce_tw *s)
{
    int i, e = 0;
    for (i = 0; i < CE_TW_WHEELS; i++) {
        e = (int)d->event_count[i] - (int)ce_tw_expected(s, i);
        if (e != 0)
            break;
    }
    return e;
}

/* rusEFI: incrementShaftSynchronizationCounter. cefi: the counter stays below 30000 (an
   int may be 16 bits, and a running engine would overflow any int): it steps back by
   29880, a multiple of 120 and so of every crank divider (1 2 4 6 10 12 24), so
   sync_counter % divider is what rusEFI's unbounded counter gives, and it stays > 0. */
void ce_tdec_inc_sync(ce_tdec *d)
{
    if (d->sync_counter >= 30000)
        d->sync_counter -= 29880;
    d->sync_counter++;
}

/* rusEFI: onShaftSynchronization */
static void on_shaft_sync(ce_tdec *d, p_bool was, p_u32 now, const ce_tw *s)
{
    if (was)
        d->last_rev = now - d->cycle_start;
    d->cycle_start = now;
    d->event_count[0] = 0u;
    d->event_count[1] = 0u;
    d->index = 0u;
    if (was)
        ce_tdec_inc_sync(d);
    else
        d->sync_counter = 0;
    d->total_base += (p_u32)ce_tw_size(s);
}

p_bool ce_tdec_is_sync_point(const ce_tdec *d, const ce_tw *s)
{
    int i;

    if (d->trigger_type == CE_TT_MIATA_VVT) {
        float second = ratio(d->tooth[1], d->tooth[2]);
        p_bool cur_ok = in_range(s->ratio_from[0], d->gap_ratio, s->ratio_to[0]);
        p_bool second_ok = in_range(s->ratio_from[1], second, s->ratio_to[1]);
        if (!cur_ok || !second_ok)
            return P_FALSE;
        return d->gap_ratio < second;
    }
    for (i = 0; i < s->gap_len; i++) {
        /* rusEFI: per-tooth profile factors, 1 below twice the cranking rpm */
        const float factor_i = 1.0f, factor_i1 = 1.0f;
        float from = s->ratio_from[i], to = s->ratio_to[i];
        if (!s->ratio_set[i])                /* rusEFI: isnan(from) */
            continue;
        if (!((float)d->tooth[i] * factor_i1 > (float)d->tooth[i + 1] * factor_i * from &&
              (float)d->tooth[i] * factor_i1 < (float)d->tooth[i + 1] * factor_i * to))
            return P_FALSE;
    }
    return P_TRUE;
}

int ce_tdec_event(ce_tdec *d, const ce_tw *s, int signal, p_u32 now, p_u32 *index)
{
    int wheel = signal >= CE_EV_SECONDARY_FALL ? CE_TW_SECONDARY : CE_TW_PRIMARY;
    int type = (signal & 1) ? CE_TV_RISE : CE_TV_FALL;
    p_u32 dur, limit;
    int i;

    d->last_sync_clean = P_FALSE;
    /* rusEFI: previousEventTimer.getElapsedSecondsAndReset(nowNt) > 1 (a timer never
       reset counts as long ago) */
    if (!d->timer_started || now - d->last_event_time > d->ticks_per_s)
        d->synced = P_FALSE;
    d->timer_started = P_TRUE;
    d->last_event_time = now;

    if (!s->only_rising && d->prev_signal == signal)
        d->ordering_errors++;
    d->prev_signal = signal;
    d->event_count[wheel]++;
    dur = d->first_event ? 0u : now - d->prev_time;
    limit = 10u * d->ticks_per_s;
    d->tooth[0] = dur > limit ? limit : dur;

    if (!consider_edge(s, wheel, type)) {
        next_event(d, s);
    } else {
        p_bool is_sync, was = d->synced;

        d->first_event = P_FALSE;
        if (s->sync_needed) {
            d->gap_ratio = ratio(d->tooth[0], d->tooth[1]);
            if (was && d->gap_ratio > NOISE_RATIO_THRESHOLD)
                d->total_errors += 100u;
            is_sync = ce_tdec_is_sync_point(d, s);
        } else {
            p_u32 end = (p_u32)(ce_tw_size(s) - (s->only_rising ? 2 : 1));
            is_sync = !d->synced || d->index >= end;
        }
        if (is_sync) {
            p_bool decoding_error;
            d->counters_error = counters_error(d, s);
            decoding_error = d->counters_error != 0;
            d->last_sync_clean = !s->sync_needed || !decoding_error;
            if (was && decoding_error) {
                d->total_errors++;
                d->synced = P_FALSE;      /* not enough (or too many) teeth */
            } else {
                d->synced = P_TRUE;
            }
            next_event(d, s);
            on_shaft_sync(d, was, now, s);
        } else {
            next_event(d, s);
        }
        for (i = s->gap_len; i > 0; i--)
            d->tooth[i] = d->tooth[i - 1];
        d->prev_time = now;
        if (was && d->gap_log) {
            int len = ce_tw_length(s);
            int ui = len > 0 ? (int)(d->index % (p_u32)len) : 0;
            if (ui < d->gap_log_n) {
                d->gap_log[ui] = d->gap_ratio;
                d->gap_log_set[ui] = P_TRUE;
            }
        }
    }
    if (d->synced && !(d->index < (p_u32)ce_tw_size(s))) {
        /* too many teeth: an error only while turning (rusEFI: Rpm != 0) */
        if (!(d->rpm <= 0.0f))
            d->total_errors++;
        d->synced = P_FALSE;
        return 0;
    }
    if (!(d->index < (p_u32)ce_tw_size(s)))
        d->too_many_teeth++;              /* tooManyTeethCounter */
    if (d->synced) {
        if (index)
            *index = d->index;
        return 1;
    }
    return 0;
}

p_u32 ce_tdec_sim_time(const ce_tw *s, int i)
{
    int size = ce_tw_size(s);
    int state = i % size, loop = i / size;
    /* rusEFI: (int)(SIMULATION_CYCLE_PERIOD * (loopIndex + switchTime)), in float */
    return (p_u32)ce_f2i((float)CE_TDEC_SIM_PERIOD * ((float)loop + s->switch_time[state]));
}

void ce_tdec_sim_feed(ce_tdec *d, const ce_tw *s, int i)
{
    int size = ce_tw_size(s), state, prev, w;
    p_u32 t;

    if (size <= 0)
        return;
    state = i % size;
    prev = (state + size - 1) % size;
    t = ce_tdec_sim_time(s, i);
    for (w = 0; w < CE_TW_WHEELS; w++) {
        int cur = ce_tw_channel_state(s, w, state);
        int ev;
        if (ce_tw_channel_state(s, w, prev) == cur)
            continue;                       /* rusEFI: needEvent */
        if (cur == CE_TV_RISE)
            ev = w ? CE_EV_SECONDARY_RISE : CE_EV_PRIMARY_RISE;
        else
            ev = w ? CE_EV_SECONDARY_FALL : CE_EV_PRIMARY_FALL;
        if (s->only_rising && !(ev & 1))
            continue;                       /* rusEFI: isUsefulSignal */
        (void)ce_tdec_event(d, s, ev, t, 0);
    }
}

int ce_tdec_find_sync(ce_tdec *d, ce_tw *s)
{
    int i, j, found = -1, size;

    ce_tdec_reset(d);
    if (s->def_error) {
        s->sync_index = 0;
        return 0;
    }
    for (i = 0; i < 4 * CE_TW_MAX_PHASE; i++) {
        ce_tdec_sim_feed(d, s, i);
        if (d->synced) {
            found = i;
            break;
        }
    }
    if (found < 0) {
        s->def_error = P_TRUE;
        s->sync_index = -1;               /* rusEFI: EFI_ERROR_CODE */
        return -1;
    }
    size = ce_tw_size(s);
    /* rusEFI: assertSyncPosition: synced every cycle for the next 6 */
    for (j = found + 1; j <= found + TEST_REVOLUTIONS * size; j++)
        ce_tdec_sim_feed(d, s, j);
    s->def_error = d->sync_counter != TEST_REVOLUTIONS ? P_TRUE : P_FALSE;
    s->sync_index = found % size;
    return s->sync_index;
}
