/* ce_wchart.c - the engine sniffer's wave chart (universal C). See ce_wchart.h.
 * Translated from rusEFI firmware/development/engine_sniffer.cpp, controllers/trigger/
 * trigger_central.cpp (reportEventToWaveChart) and controllers/algo/engine.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Comments marked "rusEFI:" name the C++ they
 * stand for. */
#include <string.h>
#include "ce_wchart.h"
#include "ce_math.h"

#define NAME_MAX_LEN 16       /* longest name or message accepted */

/* rusEFI: itoa10 for an unsigned number; returns the length, writes a NUL */
static int utoa10(char *p, p_u32 v)
{
    char t[12];
    int n = 0, i;

    do {
        t[n++] = (char)('0' + (int)(v % 10u));
        v /= 10u;
    } while (v != 0u);
    for (i = 0; i < n; i++)
        p[i] = t[n - 1 - i];
    p[n] = '\0';
    return n;
}

static void put(ce_wchart *w, const char *s)
{
    while (*s != '\0')
        w->buf[w->used++] = *s++;
    w->buf[w->used] = '\0';
}

static void put_char(ce_wchart *w, char c)
{
    w->buf[w->used++] = c;
    w->buf[w->used] = '\0';
}

void ce_wchart_reset(ce_wchart *w)
{
    w->used = 0;
    w->buf[0] = '\0';
    w->counter = 0u;
    w->start_us = 0u;
    w->started = P_FALSE;
    w->collecting = P_FALSE;
    w->published = P_FALSE;
    /* rusEFI: logging.appendPrintf("%s%s", PROTOCOL_ENGINE_SNIFFER, LOG_DELIMITER) */
    put(w, CE_WC_PROTOCOL);
    put_char(w, CE_WC_DELIMITER);
}

void ce_wchart_init(ce_wchart *w, p_u32 size, p_u32 rpm_threshold)
{
    memset(w, 0, sizeof(*w));
    w->size = size;
    w->rpm_threshold = rpm_threshold;
    w->initialized = P_TRUE;
    ce_wchart_reset(w);
}

void ce_wchart_set_rpm(ce_wchart *w, float rpm)
{
    w->enabled = rpm < (float)w->rpm_threshold;
}

void ce_wchart_set_cycle(ce_wchart *w, p_u32 revolutions)
{
    w->cycles = revolutions;
}

p_bool ce_wchart_full(const ce_wchart *w)
{
    /* rusEFI: counter >= engineChartSize || remainingSize() <= WAVE_LOGGING_TAIL_GUARD */
    return w->counter >= w->size || CE_WC_SIZE - w->used <= CE_WC_TAIL_GUARD;
}

p_bool ce_wchart_too_long(const ce_wchart *w, p_u32 now_us)
{
    /* Say at 300rpm we should get at least four events per revolution.
       That's 300/60*4=20 events per second: engineChartSize/20 is the longest meaningful
       chart. rusEFI: NT2US(duration) > engineChartSize * 1000000 / 20 */
    p_u64 limit = (p_u64)w->size * 1000000u / 20u;
    return w->started && (p_u64)(p_u32)(now_us - w->start_us) > limit;
}

void ce_wchart_add(ce_wchart *w, const char *name, const char *msg, p_u32 now_us)
{
    p_u32 time100;
    int need, nl, ml;

    if (w->paused) {
        if (ce_time_before(now_us, w->pause_until_us))
            return;
        w->paused = P_FALSE;          /* pause over; keep the time wrap from re-arming it */
    }
    if (!w->enabled)
        return;
    if (w->skip_until_cycle != 0u && w->cycles < w->skip_until_cycle)
        return;
    if (w->simulator && !w->collecting)
        return;                       /* rusEFI: EFI_SIMULATOR, until the first TDC mark */
    if (!w->initialized)
        return;                       /* rusEFI: an assertion */
    /* this also checks if we have enough (WAVE_LOGGING_TAIL_GUARD) space in logging */
    if (w->published || ce_wchart_full(w))
        return;
    /* Deviation: names and messages are short in rusEFI; refuse a record that would
       not fit instead of overrunning */
    nl = (int)strlen(name);
    ml = (int)strlen(msg);
    need = nl + ml + 15;              /* the record, and room for the closing delimiter */
    if (nl > NAME_MAX_LEN || ml > NAME_MAX_LEN)
        return;
    if (w->used + need > CE_WC_SIZE) {
        /* the chart is as full as this record can make it (not "full" by the tail guard,
           which is sized for rusEFI's short records): publish it, so it does not wait
           for a record that fits */
        if (w->counter != 0u)
            ce_wchart_publish(w);
        return;
    }

    if (w->counter == 0u) {
        w->start_us = now_us;
        w->started = P_TRUE;
    }
    w->counter++;
    /* We want smaller times within a chart in order to reduce packet size: units of
       ENGINE_SNIFFER_UNIT_US from the first event */
    time100 = (now_us - w->start_us) / (p_u32)CE_WC_UNIT_US;
    put(w, name);
    put_char(w, CE_WC_FIELD);
    put(w, msg);
    put_char(w, CE_WC_FIELD);
    (void)utoa10(w->tmp, time100);
    put(w, w->tmp);
    put_char(w, CE_WC_FIELD);
}

void ce_wchart_tdc(ce_wchart *w, int rpm, p_u32 now_us)
{
    char b[12];

    (void)utoa10(b, rpm < 0 ? 0u : (p_u32)rpm);   /* the rpm is never negative */
    w->collecting = P_TRUE;           /* startDataCollection */
    ce_wchart_add(w, CE_WC_TDC, b, now_us);
}

void ce_wchart_crank(ce_wchart *w, int wheel, int index, p_bool up, p_u32 now_us)
{
    char msg[14];

    /* rusEFI: shaft_signal_msg_index: 'u' / 'd', '_', the index */
    msg[0] = up ? 'u' : 'd';
    msg[1] = '_';
    (void)utoa10(msg + 2, index < 0 ? 0u : (p_u32)index);
    ce_wchart_add(w, wheel ? CE_WC_CRANK2 : CE_WC_CRANK1, msg, now_us);
}

void ce_wchart_vvt(ce_wchart *w, int cam, p_bool up, p_u32 now_us)
{
    static const char *const names[4] = { "VVT1", "VVT2", "VVT3", "VVT4" };

    if (cam >= 0 && cam < 4)
        ce_wchart_add(w, names[cam], up ? CE_WC_UP : CE_WC_DOWN, now_us);
}

void ce_wchart_la(ce_wchart *w, int input, p_bool up, p_u32 now_us)
{
    static const char *const names[4] = { "input1", "input2", "input3", "input4" };

    if (input >= 0 && input < 4)
        ce_wchart_add(w, names[input], up ? CE_WC_UP : CE_WC_DOWN, now_us);
}

void ce_wchart_out(ce_wchart *w, const char *short_name, p_bool up, p_u32 now_us)
{
    if (!w->focus_inputs)
        ce_wchart_add(w, short_name, up ? CE_WC_UP : CE_WC_DOWN, now_us);
}

void ce_wchart_trigger(ce_wchart *w, int signal, int index, p_bool opposite, p_u32 now_us)
{
    int wheel;
    p_bool up;

    if (!w->enabled)                  /* the shortcut: avoid the sniffer as soon as possible */
        return;
    wheel = signal >= 2 ? 1 : 0;      /* wheelIndeces { 0, 0, 1, 1 } */
    up = (signal & 1) != 0;           /* isTriggerUpEvent: the rising events */
    ce_wchart_crank(w, wheel, index, up, now_us);
    if (opposite)
        ce_wchart_crank(w, wheel, index, !up, now_us);   /* the opposite event right away */
}

void ce_wchart_publish(ce_wchart *w)
{
    if (w->used + 1 >= CE_WC_SIZE) {
        ce_wchart_reset(w);           /* not reached (ce_wchart_add keeps room): never stay stuck */
        return;
    }
    put_char(w, CE_WC_DELIMITER);
    if (w->enabled) {
        w->published = P_TRUE;        /* loggingPostBuffer: the console takes it */
    } else {
        ce_wchart_reset(w);
    }
}

p_bool ce_wchart_publish_if_full(ce_wchart *w, p_u32 now_us)
{
    /* already queued: posting it again would append one more delimiter per status poll
       and send the same buffer several times until free() is called */
    if (w->published)
        return P_TRUE;
    if (ce_wchart_full(w) || ce_wchart_too_long(w, now_us))
        ce_wchart_publish(w);
    return w->published;
}

const char *ce_wchart_data(const ce_wchart *w, int *len)
{
    if (!w->published) {
        if (len != 0)
            *len = 0;
        return 0;
    }
    if (len != 0)
        *len = w->used;
    return w->buf;
}

void ce_wchart_free(ce_wchart *w)
{
    ce_wchart_reset(w);
}

p_u32 ce_wchart_set_size(ce_wchart *w, int size)
{
    if (size >= 5)
        w->size = (p_u32)size;
    return w->size;
}

void ce_wchart_reset_in_test_mode(ce_wchart *w)
{
    /* rusEFI: resetNow: skipUntilEngineCycle = getRevolutionCounter() + 3 */
    w->skip_until_cycle = w->cycles + 3u;
    ce_wchart_reset(w);
}

void ce_wchart_pause(ce_wchart *w, p_u32 now_us, p_u32 ms)
{
    w->pause_until_us = now_us + ms * 1000u;
    w->paused = P_TRUE;
    ce_wchart_reset(w);
}
