/* ce_bean.h - Toyota BEAN (Body Electronics Area Network) bit-level decoder and encoder
 * (universal C).
 *
 * Translated from rusEFI firmware/controllers/algo/bean/bean_decoder.h and
 * bean_encoder.h at 4185dc5. BEAN is a single wire at 10 kbit/s (100 us a bit) with bit
 * stuffing: after 5 equal bits the transmitter inserts a complementary bit. The decoder
 * takes the edges of a logic analyzer capture (time, level), de-stuffs, assembles bytes
 * and finds the message ends (0x7E, or 0x7C / 0x7D when sampling jitter spoils the last
 * bits). The encoder makes the edges for a byte string.
 * Times are p_u32 microseconds (rusEFI uses double seconds).
 */
#ifndef CE_BEAN_H
#define CE_BEAN_H

#include "port.h"

P_BEGIN_DECLS

#define CE_BEAN_MESSAGE_MAX   16      /* BEAN_MESSAGE_MAX_SIZE */
#define CE_BEAN_ALL_BYTES     128     /* BEAN_ALL_BYTES_BUFFER_SIZE */
#define CE_BEAN_BIT_US        100u    /* BIT_PERIOD */

/* a complete message was found: the bytes before the end marker, then the marker */
typedef void (*ce_bean_msg_fn)(void *ctx, const unsigned char *msg, size_t len);

typedef struct ce_bean_dec {
    /* rolling buffer of every decoded byte, EOM markers and noise included
       (rusEFI m_allBytes); all_bytes[i] is the slot, the newest byte is at all_pos - 1 */
    unsigned char all_bytes[CE_BEAN_ALL_BYTES];
    size_t all_pos;                    /* next slot, 0..127 */
    size_t total_bytes;                /* m_totalBytesDecoded */
    unsigned char cur_byte;
    int bit_count;
    int stuffing_count;
    p_bool last_bit;
    unsigned char msg[CE_BEAN_MESSAGE_MAX];   /* current message (the last 16 bytes of it) */
    size_t msg_len;                    /* bytes of the current message, may exceed 16 */
    p_u32 last_us;
    p_bool last_value, has_first_edge;
    ce_bean_msg_fn on_message;         /* cefi addition, may be NULL */
    void *on_message_ctx;
} ce_bean_dec;

void ce_bean_dec_init(ce_bean_dec *d);
/* processEdge: the level changed to `value` at time `us` */
void ce_bean_dec_edge(ce_bean_dec *d, p_u32 us, p_bool value);
/* i-th slot of the rolling buffer, as rusEFI cyclic_buffer::get(i) */
unsigned char ce_bean_dec_get(const ce_bean_dec *d, int i);
/* how many bytes the rolling buffer holds (rusEFI getCount, capped at its size) */
size_t ce_bean_dec_count(const ce_bean_dec *d);

typedef void (*ce_bean_edge_fn)(void *ctx, p_u32 us, p_bool level);

typedef struct ce_bean_enc {
    p_u32 timestamp;
    p_bool current_level;
    int stuffing_count;
    p_bool last_bit;
    int edge_count;
    ce_bean_edge_fn cb;
    void *cb_ctx;
} ce_bean_enc;

/* a new encoder with no callback, starting at 0 */
void ce_bean_enc_init(ce_bean_enc *e);
/* reset(startTimestamp); keeps the callback */
void ce_bean_enc_reset(ce_bean_enc *e, p_u32 start_us);
void ce_bean_enc_set_callback(ce_bean_enc *e, ce_bean_edge_fn cb, void *ctx);
void ce_bean_enc_byte(ce_bean_enc *e, unsigned byte);
void ce_bean_enc_bytes(ce_bean_enc *e, const unsigned char *data, int length);
p_u32 ce_bean_enc_next_timestamp(const ce_bean_enc *e);
int   ce_bean_enc_edge_count(const ce_bean_enc *e);
p_bool ce_bean_enc_level(const ce_bean_enc *e);

P_END_DECLS

#endif /* CE_BEAN_H */
