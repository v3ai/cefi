/* ce_logan.c - the logic analyzer inputs (universal C). See ce_logan.h.
 * Translated from rusEFI firmware/development/logic_analyzer.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Comments marked "rusEFI:" name the C++ they stand for. */
#include <string.h>
#include "ce_logan.h"
#include "ce_fmath.h"

void ce_logan_init(ce_logan *l, ce_wchart *chart)
{
    memset(l, 0, sizeof(*l));
    l->chart = chart;
}

void ce_logan_enable(ce_logan *l, int channel, p_bool enabled)
{
    if (channel < 0 || channel >= CE_LOGAN_CHANNELS)
        return;
    /* rusEFI: in case we are running, and we select none for a channel that was running,
       this way we ensure that we do not get false report from that channel */
    l->ch[channel].enabled = enabled;
}

static void rise(ce_logan *l, int index, p_u32 now)
{
    ce_logan_ch *r = &l->ch[index];

    r->rise_cnt++;
    r->last_activity_us = now;
    if (l->chart != 0)
        ce_wchart_la(l->chart, index, P_TRUE, now);
    r->low_us = now - r->period_event_us;
    r->signal_period_us = now - r->width_event_us;
    r->width_event_us = now;
}

static void fall(ce_logan *l, int index, p_u32 now, p_u32 rev)
{
    ce_logan_ch *r = &l->ch[index];
    p_u32 width;

    r->fall_cnt++;
    r->last_activity_us = now;
    if (l->chart != 0)
        ce_wchart_la(l->chart, index, P_FALSE, now);
    width = now - r->width_event_us;
    r->high_us = width;
    r->total_on_acc_us += width;
    if (r->revolution != rev) {
        /* We are here in case of a new engine cycle */
        r->revolution = rev;
        r->prev_total_on_us = r->total_on_acc_us;
        r->total_on_acc_us = 0u;
        r->wave_offset_us = now - l->prev_cycle_us;
    }
    r->period_event_us = now;
}

void ce_logan_edge(ce_logan *l, int channel, p_bool level, p_u32 now_us, p_u32 rev)
{
    if (channel < 0 || channel >= CE_LOGAN_CHANNELS || !l->ch[channel].enabled)
        return;
    if (level)
        rise(l, channel, now_us);
    else
        fall(l, channel, now_us, rev);
}

void ce_logan_trigger(ce_logan *l, p_u32 index, p_u32 now_us)
{
    if (index != 0u)
        return;
    l->cycle_us = now_us - l->prev_cycle_us;
    l->prev_cycle_us = now_us;
}

float ce_logan_on_ms(const ce_logan *l, int channel, p_u32 now_us)
{
    const ce_logan_ch *r;

    if (channel < 0 || channel >= CE_LOGAN_CHANNELS)
        return 0.0f;
    r = &l->ch[channel];
    if (now_us - r->last_activity_us > (p_u32)CE_LOGAN_IDLE_US)
        return 0.0f;                  /* dwell time has expired */
    return (float)r->high_us / 1000.0f;
}

float ce_logan_period_ms(const ce_logan *l, int channel)
{
    if (channel < 0 || channel >= CE_LOGAN_CHANNELS)
        return 0.0f;
    return (float)l->ch[channel].signal_period_us / 1000.0f;
}

void ce_logan_report_ts(const ce_logan *l, p_u32 now_us, ce_logan_report *r)
{
    int i;

    for (i = 0; i < CE_LOGAN_CHANNELS; i++) {
        float high, period;
        r->duty[i] = 0.0f;
        r->freq[i] = 0;
        if (!l->ch[i].enabled)
            continue;
        high = ce_logan_on_ms(l, i, now_us);
        period = ce_logan_period_ms(l, i);
        if (period > 0.0f) {            /* rusEFI: period != 0 */
            r->duty[i] = (high * 1000.0f) / (period * 10.0f);
            r->freq[i] = ce_f2i(1.0f / (period / 1000.0f));
        }
    }
}
