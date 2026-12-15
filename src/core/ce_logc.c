/* ce_logc.c - text logging central (universal C).
 * Translated from rusEFI firmware/util/loggingcentral.cpp and loggingcentral.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Changes: no ChibiOS mailboxes (plain rings,
 * the caller serializes), no chvsnprintf (ce_vsnprintf), the drain copies into the
 * caller's buffer instead of writing a TS packet (the packet framing belongs to
 * ce_ts), printf in unit tests/simulator is not carried over. */
#include "ce_logc.h"
#include "ce_str.h"

static void line_release(void *owner, ce_logc_buf *b)
{
    ce_logc *l = (ce_logc *)owner;
    ce_logc_line *line = (ce_logc_line *)b;     /* buf is the first member */
    size_t tail = (l->free_head + l->free_n) % CE_LOGC_LINES;
    l->freeq[tail] = line;
    l->free_n++;
}

void ce_logc_init(ce_logc *l)
{
    size_t i;
    l->free_head = 0;
    l->free_n = 0;
    l->fill_head = 0;
    l->fill_n = 0;
    l->max_printf = 0;
    l->dropped = 0;
    for (i = 0; i < CE_LOGC_LINES; i++) {
        ce_logc_line *line = &l->lines[i];
        line->buf.data = line->text;
        line->buf.len = 0;
        line->buf.release = line_release;
        line->buf.owner = l;
        line_release(l, &line->buf);
    }
}

size_t ce_logc_terminate(char *buffer, size_t size, size_t untruncated_len)
{
    if (untruncated_len > size - 1) {
        /* truncated: the closing delimiter is the last visible character, and the
           terminator at buffer[size - 1] must survive (rusEFI issue 10159) */
        untruncated_len = size - 1;
        buffer[untruncated_len - 1] = CE_LOGC_DELIMITER[0];
        buffer[untruncated_len] = '\0';
    }
    return untruncated_len;
}

p_bool ce_logc_post(ce_logc *l, ce_logc_buf *b)
{
    size_t tail;
    if (l->fill_n >= CE_LOGC_FILLED)
        return P_FALSE;
    tail = (l->fill_head + l->fill_n) % CE_LOGC_FILLED;
    l->filled[tail] = b;
    l->fill_n++;
    return P_TRUE;
}

/* take a free line, or NULL when the pool is empty (the message is lost) */
static ce_logc_line *take_line(ce_logc *l)
{
    ce_logc_line *line;
    if (l->free_n == 0) {
        l->dropped++;
        return NULL;
    }
    line = l->freeq[l->free_head];
    l->free_head = (l->free_head + 1) % CE_LOGC_LINES;
    l->free_n--;
    return line;
}

static void finish_line(ce_logc *l, ce_logc_line *line, size_t untruncated)
{
    size_t len = ce_logc_terminate(line->text, sizeof(line->text), untruncated), i;
    for (i = 0; i < len; i++) {
        char c = line->text[i];
        if (c < 32 || c > 126)      /* isprint() in the C locale: replaced with space */
            line->text[i] = ' ';
    }
    line->buf.len = len;
    if (len > l->max_printf)
        l->max_printf = len;
    if (!ce_logc_post(l, &line->buf))
        line_release(l, &line->buf);
}

void ce_logc_raw(ce_logc *l, const char *fmt, ...)
{
    ce_logc_line *line = take_line(l);
    va_list ap;
    int n;
    if (line == NULL)
        return;
    va_start(ap, fmt);
    n = ce_vsnprintf(line->text, sizeof(line->text), fmt, ap);
    va_end(ap);
    finish_line(l, line, (size_t)n);
}

void ce_logc_vprintf(ce_logc *l, const char *fmt, va_list ap)
{
    ce_logc_line *line = take_line(l);
    size_t pre, total;
    int n;
    if (line == NULL)
        return;
    pre = (size_t)ce_snprintf(line->text, sizeof(line->text), "%s%s", CE_LOGC_PROTOCOL_MSG,
                              CE_LOGC_DELIMITER);
    n = ce_vsnprintf(line->text + pre, sizeof(line->text) - pre, fmt, ap);
    total = pre + (size_t)n;
    /* the closing delimiter: rusEFI has it in the format string, so a long message is
       cut and ce_logc_terminate puts it back */
    if (total + 1 < sizeof(line->text)) {
        line->text[total] = CE_LOGC_DELIMITER[0];
        line->text[total + 1] = '\0';
    }
    finish_line(l, line, total + 1);
}

void ce_logc_printf(ce_logc *l, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    ce_logc_vprintf(l, fmt, ap);
    va_end(ap);
}

size_t ce_logc_pending(const ce_logc *l)
{
    return l->fill_n;
}

size_t ce_logc_drain(ce_logc *l, unsigned char *out, size_t cap, size_t threshold)
{
    size_t total = 0, nbuf = 0, i;
    while (total < threshold && nbuf < CE_LOGC_PACKET && l->fill_n > 0) {
        ce_logc_buf *b = l->filled[l->fill_head];
        size_t take = b->len;
        if (total + take > cap) {
            if (total > 0)
                break;              /* does not fit after others: next packet */
            take = cap;             /* a lone oversized buffer is cut */
        }
        l->fill_head = (l->fill_head + 1) % CE_LOGC_FILLED;
        l->fill_n--;
        for (i = 0; i < take; i++)
            out[total + i] = (unsigned char)b->data[i];
        total += take;
        nbuf++;
        b->release(b->owner, b);
    }
    return total;
}
