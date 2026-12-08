/* ce_misfire.c - tooth-timing misfire detection (universal C).
 * Translated from rusEFI firmware/controllers/algo/misfire_detection.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. What it is and where it differs from rusEFI:
 * ce_misfire.h. Comments marked "rusEFI:" name the C++ they stand for. */
#include <string.h>
#include "ce_misfire.h"
#include "ce_fmath.h"
#include "ce_tw.h"

/* fallbacks when the settings are zero or out of range */
#define EMA_ALPHA_RISE_DEFAULT    0.05f
#define EMA_ALPHA_FALL_DEFAULT    0.005f
#define K_DEFAULT                 3.0f
#define WOBBLE_ALPHA_RISE_DEFAULT 0.1f
#define WOBBLE_ALPHA_FALL_DEFAULT 0.01f
/* the wobble never falls below this (us): the threshold must not collapse on a signal
   without variation (bench tests with perfectly even teeth). With K = 3, 50 us gives a
   150 us margin, about 1 degree at 1500 rpm, below any real misfire. */
#define WOBBLE_FLOOR_US           50.0f

void ce_misfire_cfg_defaults(ce_misfire_cfg *c)
{
    memset(c, 0, sizeof(*c));
}

static void reset_detection(ce_misfire *m)
{
    int i;

    for (i = 0; i < CE_MISFIRE_MAX_CYL; i++)
        m->seg_active[i] = P_FALSE;
    m->ema_seeded = P_FALSE;
    m->ema_seg = 0.0f;
    m->wobble_seeded = P_FALSE;
    m->ema_wobble = 0.0f;
    m->settle_count = 0u;
    m->window_head = 0u;
    m->window_fill = 0u;
    m->window_too_narrow = P_FALSE;
}

void ce_misfire_init(ce_misfire *m, const ce_misfire_cfg *cfg, ce_dtc *dtc)
{
    memset(m, 0, sizeof(*m));
    if (cfg != 0)
        m->cfg = *cfg;
    m->dtc = dtc;
    reset_detection(m);
}

static p_bool is_settled(const ce_misfire *m)
{
    p_u16 settle = m->cfg.settle_cycles;

    return settle == 0u || m->settle_count >= settle;
}

void ce_misfire_stop(ce_misfire *m)
{
    /* prepare for the next start; the count and the lamp latch persist until power off */
    reset_detection(m);
}

void ce_misfire_slow(ce_misfire *m, p_u64 now_us)
{
    if (m->latched && m->dtc != 0)
        (void)ce_dtc_warning(m->dtc, CE_OBD_OBD_Random_Misfire, 0, P_FALSE, now_us, m->rtc);
}

static void record_firing(ce_misfire *m, p_bool flagged)
{
    m->window[m->window_head] = flagged;
    m->window_head = (p_u8)((m->window_head + 1u) % CE_MISFIRE_WINDOW_MAX);
    if (m->window_fill < CE_MISFIRE_WINDOW_MAX)
        m->window_fill++;
}

static p_u8 flagged_in_window(const ce_misfire *m, p_u8 window_size)
{
    p_u8 n = window_size < m->window_fill ? window_size : m->window_fill;
    p_u8 flagged = 0u, k;
    p_u8 idx = m->window_head;              /* one past the newest entry */

    for (k = 0u; k < n; k++) {
        idx = (idx == 0u) ? (p_u8)(CE_MISFIRE_WINDOW_MAX - 1u) : (p_u8)(idx - 1u);
        if (m->window[idx])
            flagged++;
    }
    return flagged;
}

static void register_misfire(ce_misfire *m)
{
    p_u16 threshold = m->cfg.count_threshold;

    m->total_count++;
    if (!m->latched && threshold > 0u && m->total_count >= threshold) {
        m->latched = P_TRUE;
        /* engine-wide detection: the generic random / multiple cylinder misfire, P0300 */
        if (m->dtc != 0)
            (void)ce_dtc_warning(m->dtc, CE_OBD_OBD_Random_Misfire, "Misfire detected", P_FALSE,
                                 m->now_us, m->rtc);
    }
}

static float alpha_or(float a, float fallback)
{
    return (a <= 0.0f || a > 1.0f) ? fallback : a;
}

static void evaluate_segment(ce_misfire *m, float seg_us)
{
    float k, k_wobble, thresh, deviation, diff, alpha, wobble_diff, wobble_alpha;
    p_bool settled, flagged;

    if (seg_us <= 0.0f)
        return;                        /* degenerate timing (phase wrap, first sample) */

    if (!m->ema_seeded) {
        /* warm-up: seed the shared baseline with the first valid segment, don't judge it */
        m->ema_seg = seg_us;
        m->ema_seeded = P_TRUE;
        return;
    }

    /* adaptive wobble threshold: baseline + K * wobble. Flagging waits until the wobble
       is seeded and the settle period is over; the baseline and wobble still update in
       the settle period, so they are warm when detection starts */
    k = m->cfg.k;
    if (k <= 0.0f)
        k = K_DEFAULT;
    k_wobble = k * m->ema_wobble;
    settled = is_settled(m);
    thresh = (settled && m->wobble_seeded) ? (m->ema_seg + k_wobble) : 0.0f;
    flagged = settled && m->wobble_seeded && (seg_us > thresh);

    /* live data: the current segment against the baseline, threshold and wobble */
    m->last_seg_us = seg_us;
    m->ema_us = m->ema_seg;
    m->thresh_us = thresh;
    m->wobble_thresh_us = (settled && m->wobble_seeded) ? k_wobble : 0.0f;

    /* the firing goes in the engine-wide rate-test window */
    record_firing(m, flagged);

    if (flagged) {
        /* "N of the last M": counts once at least `consecutive` flagged firings (any
           cylinder) are within the last window_firings firings. The baseline and the
           wobble are frozen on flagged firings so they cannot drift upwards. */
        p_u8 window_size = m->cfg.window_firings;
        p_u8 need = m->cfg.consecutive;

        if (window_size < 1u)
            window_size = 1u;
        if (window_size > CE_MISFIRE_WINDOW_MAX)
            window_size = CE_MISFIRE_WINDOW_MAX;
        if (need < 1u)
            need = 1u;
        if (flagged_in_window(m, window_size) >= need)
            register_misfire(m);
    } else {
        /* the settle counter advances while we are still settling */
        if (!settled && m->settle_count < 65535u)
            m->settle_count++;

        /* a clean firing: the deviation from the baseline before it is updated, so the
           baseline and the wobble use the same reference */
        deviation = ce_fabs(seg_us - m->ema_seg);

        /* baseline EMA, asymmetric: a slower segment (the engine decelerating) tracks
           fast so that real rpm drops do not give false positives; a faster one
           (recovering) tracks slowly so that borderline clean firings between misfires
           do not pull it up */
        diff = seg_us - m->ema_seg;
        if (diff > 0.0f)
            alpha = alpha_or(m->cfg.ema_alpha_decel, EMA_ALPHA_RISE_DEFAULT);
        else
            alpha = alpha_or(m->cfg.ema_alpha_accel, EMA_ALPHA_FALL_DEFAULT);
        m->ema_seg += alpha * diff;

        /* wobble EMA, asymmetric: rising wobble (the engine roughening) tracks fast so
           the threshold rises with a load step; falling wobble relaxes slowly. The floor
           stops it collapsing to zero on a signal without variation. */
        if (!m->wobble_seeded) {
            /* std::max(deviation, floor) is (deviation < floor) ? floor : deviation */
            m->ema_wobble = deviation < WOBBLE_FLOOR_US ? WOBBLE_FLOOR_US : deviation;
            m->wobble_seeded = P_TRUE;
        } else {
            wobble_diff = deviation - m->ema_wobble;
            if (wobble_diff > 0.0f)
                wobble_alpha = alpha_or(m->cfg.wobble_alpha_rise, WOBBLE_ALPHA_RISE_DEFAULT);
            else
                wobble_alpha = alpha_or(m->cfg.wobble_alpha_fall, WOBBLE_ALPHA_FALL_DEFAULT);
            m->ema_wobble += wobble_alpha * wobble_diff;
            if (m->ema_wobble < WOBBLE_FLOOR_US)
                m->ema_wobble = WOBBLE_FLOOR_US;
        }
        m->wobble_us = m->ema_wobble;
    }
}

/* rusEFI: isPhaseInRange(test, current, next) */
static p_bool phase_in_range(float test, float current, float next)
{
    p_bool after_current = test >= current;
    p_bool before_next = test < next;

    if (next > current)
        return after_current && before_next;     /* not near the end of the cycle */
    return after_current || before_next;         /* near the end: the wrap */
}

void ce_misfire_phase(ce_misfire *m, const ce_misfire_eng *e, float rpm, p_u64 edge_us,
                      float current_phase, float next_phase)
{
    p_bool monitoring = m->cfg.enabled && e->idle;
    float start_off, end_off, width, spacing, tdc, ws, we;
    int i, cyl;

    (void)rpm;
    m->now_us = edge_us;
    m->active = monitoring && m->ema_seeded && is_settled(m);

    if (!monitoring) {
        /* leaving idle: forget the transient state once, so that the next idle seeds
           its baselines again instead of judging against stale norms */
        if (m->was_monitoring)
            reset_detection(m);
        m->was_monitoring = P_FALSE;
        return;
    }
    m->was_monitoring = P_TRUE;

    start_off = m->cfg.window_start;
    end_off = m->cfg.window_end;

    /* The segment is timed between the trigger edges that bracket the window's start
       and end, so the crank gives a real speed sample only at each tooth. A window
       inside one tooth interval has both ends on the same edge: the time is zero, every
       firing is skipped and the live data freeze. Refuse (and say so) when the window is
       narrower than the mean tooth spacing (engine cycle / events per cycle). */
    width = end_off - start_off;
    spacing = e->trigger_events > 0 ? e->cycle / (float)e->trigger_events : 0.0f;
    if (width < spacing) {
        m->active = P_FALSE;
        if (!m->window_too_narrow) {
            m->window_too_narrow = P_TRUE;
            /* rusEFI: configError("misfire window %.0f deg too narrow for trigger, need >= %.0f deg") */
            m->config_error = P_TRUE;
            m->err_width = width;
            m->err_spacing = spacing;
        }
        return;
    }
    m->window_too_narrow = P_FALSE;

    cyl = e->cylinders;
    if (cyl > CE_MISFIRE_MAX_CYL)
        cyl = CE_MISFIRE_MAX_CYL;
    for (i = 0; i < cyl; i++) {
        /* each cylinder's TDC within the cycle (firing order, odd fire); the window
           sits in the expansion stroke */
        tdc = e->tdc[i];
        ws = ce_tw_wrap(tdc + start_off, e->cycle);
        we = ce_tw_wrap(tdc + end_off, e->cycle);

        if (phase_in_range(ws, current_phase, next_phase)) {
            m->seg_start[i] = edge_us;
            m->seg_active[i] = P_TRUE;
        }
        if (m->seg_active[i] && phase_in_range(we, current_phase, next_phase)) {
            m->seg_active[i] = P_FALSE;
            evaluate_segment(m, (float)(edge_us - m->seg_start[i]));
        }
    }
}
