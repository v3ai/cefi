/* ce_perf.c - performance trace (universal C).
 * Translated from rusEFI firmware/development/perf_trace.cpp and perf_trace.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: the 8-byte entry is written byte by byte (no struct overlay), the buffer is the
 * caller's, the interrupt mask, the cycle counter, the interrupt number and the thread
 * id are the platform's and come in as arguments, there is no ScopePerf class (call
 * begin and end), and the lock/unlock hooks of rusEFI's critical sections have no
 * counterpart. */
#include "ce_perf.h"

void ce_perf_init(ce_perf *p)
{
    p->buf = NULL;
    p->buf_size = 0;
    p->next = 0;
    p->tracing = P_FALSE;
    p->written = 0;
}

static void stop_trace(ce_perf *p)
{
    p->tracing = P_FALSE;
    p->next = 0;
}

void ce_perf_enable(ce_perf *p, unsigned char *buf, size_t size)
{
    size_t i;
    for (i = 0; i < size; i++)
        buf[i] = 0;                 /* the unused tail is zero, event INVALID */
    p->buf = buf;
    p->buf_size = size - size % CE_PERF_ENTRY_SIZE;
    p->next = 0;
    p->written = 0;
    p->tracing = P_TRUE;
}

void ce_perf_event(ce_perf *p, int event, int phase, unsigned isr, unsigned thread, p_u32 timestamp)
{
    size_t idx, len;
    unsigned char *e;
    if (!p->tracing || p->buf == NULL)
        return;
    len = p->buf_size / CE_PERF_ENTRY_SIZE;
    idx = p->next++;
    if (p->next >= len)
        stop_trace(p);              /* the buffer is written once, then tracing stops */
    if (idx >= len)
        return;
    e = p->buf + idx * CE_PERF_ENTRY_SIZE;
    p->written = idx + 1;
    e[0] = (unsigned char)event;
    e[1] = (unsigned char)phase;
    if (isr == 0) {
        e[2] = 0;
        e[3] = (unsigned char)thread;
    } else {
        e[2] = (unsigned char)isr;
        e[3] = 0;                   /* interrupts have no thread: all are T0 */
    }
    e[4] = (unsigned char)(timestamp & 0xFFu);
    e[5] = (unsigned char)((timestamp >> 8) & 0xFFu);
    e[6] = (unsigned char)((timestamp >> 16) & 0xFFu);
    e[7] = (unsigned char)((timestamp >> 24) & 0xFFu);
}

void ce_perf_begin(ce_perf *p, int event, unsigned isr, unsigned thread, p_u32 timestamp)
{
    ce_perf_event(p, event, CE_PERF_START, isr, thread, timestamp);
}

void ce_perf_end(ce_perf *p, int event, unsigned isr, unsigned thread, p_u32 timestamp)
{
    ce_perf_event(p, event, CE_PERF_END, isr, thread, timestamp);
}

void ce_perf_instant_global(ce_perf *p, int event, unsigned isr, unsigned thread, p_u32 timestamp)
{
    ce_perf_event(p, event, CE_PERF_INSTANT_GLOBAL, isr, thread, timestamp);
}

unsigned char *ce_perf_get_buffer(ce_perf *p, size_t *size)
{
    unsigned char *b = p->buf;
    stop_trace(p);                  /* stop tracing if the buffer is asked for early */
    *size = p->buf_size;
    p->buf = NULL;                  /* the caller owns it now */
    p->buf_size = 0;
    return b;
}

size_t ce_perf_count(const ce_perf *p)
{
    return p->written;
}

p_bool ce_perf_entry(const unsigned char *buf, size_t index, int *event, int *phase,
                     unsigned *isr, unsigned *thread, p_u32 *timestamp)
{
    const unsigned char *e = buf + index * CE_PERF_ENTRY_SIZE;
    *event = e[0];
    *phase = e[1];
    *isr = e[2];
    *thread = e[3];
    *timestamp = (p_u32)e[4] | ((p_u32)e[5] << 8) | ((p_u32)e[6] << 16) | ((p_u32)e[7] << 24);
    return P_TRUE;
}
