/* ce_bean.c - Toyota BEAN decoder and encoder (universal C).
 * Translated from rusEFI firmware/controllers/algo/bean/bean_decoder.h and
 * bean_encoder.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: times are integer microseconds, so the bit count of an edge gap is
 * (gap + 30 us) / 100 us in integers instead of (duration + 0.00003) / 0.0001 in double
 * (identical on rusEFI's capture, checked by tests/test_bean.c); the cyclic buffers
 * are plain arrays; the decoder can report finished messages (ce_bean_msg_fn). */
#include "ce_bean.h"

void ce_bean_dec_init(ce_bean_dec *d)
{
    size_t i;
    for (i = 0; i < CE_BEAN_ALL_BYTES; i++)
        d->all_bytes[i] = 0;
    d->all_pos = 0;
    d->total_bytes = 0;
    d->cur_byte = 0;
    d->bit_count = 0;
    d->stuffing_count = 0;
    d->last_bit = P_FALSE;
    d->msg_len = 0;
    d->last_us = 0;
    d->last_value = P_FALSE;
    d->has_first_edge = P_FALSE;
    d->on_message = NULL;
    d->on_message_ctx = NULL;
}

/* processBit: one bit of the BEAN state machine */
static void process_bit(ce_bean_dec *d, p_bool bit)
{
    if (d->stuffing_count == 5) {
        /* after 5 equal bits this one is a stuff bit from the transmitter: discard it */
        d->stuffing_count = 1;
        d->last_bit = bit;
        return;
    }

    if (bit == d->last_bit) {
        d->stuffing_count++;
    } else {
        d->stuffing_count = 1;
        d->last_bit = bit;
    }

    d->cur_byte = (unsigned char)(((unsigned)d->cur_byte << 1) | (bit ? 1u : 0u));
    d->bit_count++;

    if (d->bit_count == 8) {
        d->all_bytes[d->all_pos] = d->cur_byte;
        d->all_pos = (d->all_pos + 1) % CE_BEAN_ALL_BYTES;
        d->total_bytes++;
        /* cyclic_buffer<uint8_t, 16>: keep the newest 16 */
        if (d->msg_len >= CE_BEAN_MESSAGE_MAX) {
            size_t i;
            for (i = 1; i < CE_BEAN_MESSAGE_MAX; i++)
                d->msg[i - 1] = d->msg[i];
            d->msg[CE_BEAN_MESSAGE_MAX - 1] = d->cur_byte;
        } else {
            d->msg[d->msg_len] = d->cur_byte;
        }
        d->msg_len++;
        /* 0x7E is the canonical end of message; 0x7C and 0x7D are accepted because
           sampling jitter can spoil the last 1-2 bits (all are 0b011111xx) */
        if (d->cur_byte == 0x7E || d->cur_byte == 0x7C || d->cur_byte == 0x7D) {
            if (d->on_message)
                d->on_message(d->on_message_ctx, d->msg,
                              d->msg_len < CE_BEAN_MESSAGE_MAX ? d->msg_len : CE_BEAN_MESSAGE_MAX);
            d->msg_len = 0;
        }
        d->bit_count = 0;
        d->cur_byte = 0;
    }
}

void ce_bean_dec_edge(ce_bean_dec *d, p_u32 us, p_bool value)
{
    p_u32 duration;
    int bit_count, i;

    if (!d->has_first_edge) {
        d->last_us = us;
        d->last_value = value;
        d->has_first_edge = P_TRUE;
        return;
    }
    duration = us - d->last_us;
    /* 100 us a bit, with 30 us added to compensate rounding in the analyzer's sampling;
       an idle bus (more than 50 bits) counts as one bit */
    {
        p_u32 n = (duration + 30u) / CE_BEAN_BIT_US;
        bit_count = n > 50u ? 1 : (int)n;
    }
    for (i = 0; i < bit_count; i++)
        process_bit(d, d->last_value);
    d->last_us = us;
    d->last_value = value;
}

unsigned char ce_bean_dec_get(const ce_bean_dec *d, int i)
{
    while (i < 0)
        i += CE_BEAN_ALL_BYTES;
    while (i >= CE_BEAN_ALL_BYTES)
        i -= CE_BEAN_ALL_BYTES;
    return d->all_bytes[i];
}

size_t ce_bean_dec_count(const ce_bean_dec *d)
{
    return d->total_bytes < CE_BEAN_ALL_BYTES ? d->total_bytes : CE_BEAN_ALL_BYTES;
}

/* ---- encoder ---- */
void ce_bean_enc_init(ce_bean_enc *e)
{
    e->cb = NULL;
    e->cb_ctx = NULL;
    ce_bean_enc_reset(e, 0u);
}

void ce_bean_enc_reset(ce_bean_enc *e, p_u32 start_us)
{
    e->timestamp = start_us;
    e->current_level = P_FALSE;
    e->stuffing_count = 0;
    e->last_bit = P_FALSE;
    e->edge_count = 0;
}

void ce_bean_enc_set_callback(ce_bean_enc *e, ce_bean_edge_fn cb, void *ctx)
{
    e->cb = cb;
    e->cb_ctx = ctx;
}

/* emitBit: an edge when the level changes, then one bit period passes */
static void emit_bit(ce_bean_enc *e, p_bool bit)
{
    if (bit != e->current_level) {
        if (e->cb)
            e->cb(e->cb_ctx, e->timestamp, bit);
        e->current_level = bit;
        e->edge_count++;
    }
    e->timestamp += CE_BEAN_BIT_US;
}

static void encode_bit(ce_bean_enc *e, p_bool bit)
{
    if (e->stuffing_count == 5) {
        emit_bit(e, e->last_bit ? P_FALSE : P_TRUE);       /* complementary stuff bit */
        e->stuffing_count = 1;
        e->last_bit = e->last_bit ? P_FALSE : P_TRUE;
    }
    emit_bit(e, bit);
    if (bit == e->last_bit) {
        e->stuffing_count++;
    } else {
        e->stuffing_count = 1;
        e->last_bit = bit;
    }
}

void ce_bean_enc_byte(ce_bean_enc *e, unsigned byte)
{
    int i;
    for (i = 7; i >= 0; i--)
        encode_bit(e, ((byte >> i) & 1u) ? P_TRUE : P_FALSE);
}

void ce_bean_enc_bytes(ce_bean_enc *e, const unsigned char *data, int length)
{
    int i;
    for (i = 0; i < length; i++)
        ce_bean_enc_byte(e, data[i]);
}

p_u32 ce_bean_enc_next_timestamp(const ce_bean_enc *e)
{
    return e->timestamp;
}

int ce_bean_enc_edge_count(const ce_bean_enc *e)
{
    return e->edge_count;
}

p_bool ce_bean_enc_level(const ce_bean_enc *e)
{
    return e->current_level;
}
