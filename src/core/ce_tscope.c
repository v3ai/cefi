/* ce_tscope.c - the trigger scope (universal C). See ce_tscope.h.
 * Translated from rusEFI firmware/console/binary/trigger_scope.cpp and
 * console/binary/tunerstudio.cpp at 4185dc5, (C) rusEFI contributors, GPL v3. */
#include <string.h>
#include "ce_tscope.h"
#include "ce_bigbuf.h"
#include "ce_math.h"

void ce_tscope_init(ce_tscope *s, const ce_tscope_cfg *cfg)
{
    memset(s, 0, sizeof(*s));
    ce_bigbuf_give(CE_BB_SCOPE);
    s->cfg = *cfg;
    s->adc_ready = P_TRUE;
}

void ce_tscope_start(ce_tscope *s)
{
    /* rusEFI: startSampling, inside a critical section */
    if (s->has_buffer && !s->cfg.knock) {
        /* Cancel if ADC isn't ready */
        if (!s->adc_ready) {
            ce_tscope_disable(s);
            return;
        }
        s->sampling = P_TRUE;
        s->runs++;
    }
}

int ce_tscope_enable(ce_tscope *s)
{
    /* rusEFI: buffer = getBigBuffer(BigBufferUser::TriggerScope) */
    ce_bigbuf *bb = ce_bigbuf_take(CE_BB_SCOPE);

    s->has_buffer = bb != 0;
    s->buf = bb != 0 ? bb->scope : 0;
    if (s->has_buffer)
        memset(s->buf, 0, CE_TSCOPE_BYTES);
    s->running = P_TRUE;
    ce_tscope_start(s);
    return s->has_buffer ? 0 : -1;
}

void ce_tscope_disable(ce_tscope *s)
{
    /* we're done with the buffer - let somebody else have it */
    if (s->has_buffer)
        ce_bigbuf_give(CE_BB_SCOPE);
    s->buf = 0;
    s->has_buffer = P_FALSE;
    s->running = P_FALSE;
    s->sampling = P_FALSE;
    s->restart_set = P_FALSE;
    s->ready = P_FALSE;
}

void ce_tscope_done(ce_tscope *s)
{
    /* the completion callback: the trigger-scope conversion is linear */
    s->sampling = P_FALSE;
    if (s->running)
        s->ready = P_TRUE;
}

const unsigned char *ce_tscope_read(ce_tscope *s, p_u32 now_ms)
{
    s->ready = P_FALSE;
    /* Start the next sample once we've read out this one */
    if (s->running) {
        s->restart_set = P_TRUE;
        s->restart_at_ms = now_ms + (p_u32)CE_TSCOPE_RESTART_MS;
    }
    return s->has_buffer ? s->buf : 0;
}

void ce_tscope_poll(ce_tscope *s, p_u32 now_ms)
{
    if (s->restart_set && !ce_time_before(now_ms, s->restart_at_ms)) {
        s->restart_set = P_FALSE;
        ce_tscope_start(s);
    }
}

int ce_tscope_command(ce_tscope *s, int sub, p_u32 now_ms, const unsigned char **data, int *len)
{
    const unsigned char *b;

    switch (sub) {
    case CE_TSCOPE_ENABLE:
        (void)ce_tscope_enable(s);
        return CE_TSCOPE_OK;
    case CE_TSCOPE_DISABLE:
        ce_tscope_disable(s);
        return CE_TSCOPE_OK;
    case CE_TSCOPE_READ:
        b = ce_tscope_read(s, now_ms);
        if (b == 0)
            return CE_TSCOPE_OUT_OF_RANGE;   /* TS asked for a buffer, but we have none */
        if (data != 0)
            *data = b;
        if (len != 0)
            *len = CE_TSCOPE_BYTES;
        return CE_TSCOPE_DATA;
    default:
        return CE_TSCOPE_UNKNOWN;
    }
}

p_u32 ce_tscope_mv(unsigned char sample)
{
    /* recordField = channel1, "...", 0, 8, {6.6 / 255}, "v": the sample times 6.6 / 255 V */
    return ((p_u32)sample * 6600u + 127u) / 255u;
}

unsigned char ce_tscope_ch(const ce_tscope *s, int record, int channel)
{
    if (s->buf == 0 || record < 0 || record >= CE_TSCOPE_RECORDS || channel < 0 || channel > 1)
        return 0;
    return s->buf[record * 2 + channel];
}

void ce_tscope_put(ce_tscope *s, int record, unsigned char ch1, unsigned char ch2)
{
    if (s->buf == 0 || record < 0 || record >= CE_TSCOPE_RECORDS)
        return;
    s->buf[record * 2] = ch1;
    s->buf[record * 2 + 1] = ch2;
}
