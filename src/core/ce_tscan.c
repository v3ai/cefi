/* ce_tscan.c - TunerStudio over CAN (ISO-TP) (universal C). Translated from rusEFI
 * console/binary/{serial_can,ts_can_channel}.cpp and controllers/can/isotp/isotp.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. See ce_tscan.h for what changed. */
#include <string.h>
#include "ce_tscan.h"
#include "ce_math.h"
#include "p_util.h"

void ce_tscan_cfg_defaults(ce_tscan_cfg *c)
{
    c->rx_id = CE_TSCAN_RX_ID;
    c->tx_id = CE_TSCAN_TX_ID;
    c->pad = 0x0Au;
    c->timeout_ms = 1000u;
    c->pause_ms = CE_ISOTP_PAUSE_MS;
}

void ce_tscan_init(ce_tscan *s, const ce_tscan_cfg *c)
{
    memset(s, 0, sizeof(*s));
    s->cfg = *c;
}

int ce_tscan_is_ours(const ce_tscan *s, const ce_can_frame *f)
{
    return f->id == s->cfg.rx_id && (f->ext != 0) == (s->cfg.rx_id > 0x7FFUL);
}

static void touch(ce_tscan *s, p_u32 ms)
{
    s->quiet_until = ms + s->cfg.pause_ms;
    s->quiet_set = 1;
}

int ce_tscan_quiet(const ce_tscan *s, p_u32 ms)
{
    return s->quiet_set && ce_time_before(ms, s->quiet_until);
}

/* ---- receive: CanStreamerState::receiveFrame ---- */

static void rx_reset(ce_tscan *s)
{
    s->rq_n -= s->rq_msg;                 /* "do not retain payload from a broken packet" */
    s->rq_msg = 0;
    s->waiting_bytes = 0;
    s->waiting_idx = 0;
}

static void rx_data(ce_tscan *s, const unsigned char *src, int n)
{
    if (n <= 0)
        return;
    if ((size_t)n > CE_TSCAN_RXQ - s->rq_n) {     /* the TS parser is not keeping up */
        s->rx_errors++;
        rx_reset(s);
        return;
    }
    memcpy(s->rxq + s->rq_n, src, (size_t)n);
    s->rq_n += (size_t)n;
    s->rq_msg += (size_t)n;
}

void ce_tscan_rx(ce_tscan *s, const ce_can_frame *f, p_u32 ms)
{
    int type, n, idx;

    if (f->len < 1 || !ce_tscan_is_ours(s, f))
        return;
    s->rx_frames++;
    type = (f->d[0] >> 4) & 0xF;

    if (type == CE_ISOTP_FLOW) {
        /* acknowledgements of our transmission; listener rejects a truncated one */
        if (f->len < 3)
            return;
        if (s->tx_state != CE_TSCAN_TX_WAIT_FC)
            return;                         /* a stale one authorises nothing */
        if ((f->d[0] & 0xF) == CE_ISOTP_FC_OK) {
            p_u32 st = f->d[2];

            s->block = f->d[1];
            s->stmin_ms = st <= 0x7Fu ? st : 0u;       /* 100 us units: below our tick */
            s->in_block = 0;
            s->tx_state = CE_TSCAN_TX_CF;
            s->next_cf = ms;
        } else if ((f->d[0] & 0xF) == CE_ISOTP_FC_WAIT && s->fc_waits < 3) {
            /* CanStreamerState::sendDataTimeout (the TS stream) tolerates 3 WAITs and fails
               on the 4th (numFcReceived 0..2); IsoTpRxTx::writeTimeout (UDS) only 2 */
            s->fc_waits++;
            s->deadline = ms + s->cfg.timeout_ms;
        } else {                            /* abort, unknown status, too many waits */
            s->tx_state = CE_TSCAN_TX_IDLE;
            s->tx_pos = s->tx_n;
            s->tx_aborts++;
        }
        return;
    }

    touch(s, ms);                           /* pauseCANdueToSerialUntil */
    switch (type) {
    case CE_ISOTP_SINGLE:
        /* the length is bounded by the frame (rusEFI singleFrameLengthIsBoundedByDlc) */
        n = f->len - 1;
        if (n > 7)
            n = 7;
        if ((f->d[0] & 0xF) < n)
            n = f->d[0] & 0xF;
        s->rq_n -= s->rq_msg;               /* a half-received message is abandoned */
        s->rq_msg = 0;
        s->waiting_bytes = 0;
        rx_data(s, f->d + 1, n);
        s->rq_msg = 0;                      /* complete */
        break;
    case CE_ISOTP_FIRST:
        s->waiting_bytes = ((f->d[0] & 0xF) << 8) | f->d[1];
        s->waiting_idx = 1;
        n = s->waiting_bytes < 6 ? s->waiting_bytes : 6;
        if (f->len < 2 + n)
            n = f->len > 2 ? f->len - 2 : 0;
        s->rq_n -= s->rq_msg;               /* a new message abandons a half-received one */
        s->rq_msg = 0;
        rx_data(s, f->d + 2, n);
        s->waiting_bytes -= n;
        if (s->waiting_bytes <= 0)
            s->rq_msg = 0;
        s->fc_pending = 1;                  /* "acknowledge the received multi-frame start" */
        break;
    case CE_ISOTP_CONSEC:
        idx = f->d[0] & 0xF;
        if (s->waiting_bytes <= 0 || s->waiting_idx != idx) {
            rx_reset(s);                    /* a missing or stale frame */
            s->rx_errors++;
            return;
        }
        n = s->waiting_bytes < 7 ? s->waiting_bytes : 7;
        if (f->len - 1 < n)
            n = f->len - 1;
        s->waiting_idx = (s->waiting_idx + 1) & 0xF;
        rx_data(s, f->d + 1, n);
        s->waiting_bytes -= n;
        if (s->waiting_bytes <= 0) {
            s->waiting_bytes = 0;
            s->rq_msg = 0;
        }
        break;
    default:
        break;                              /* bad frame type */
    }
}

static void rx_take(ce_tscan *s, size_t n)
{
    memmove(s->rxq, s->rxq + n, s->rq_n - n);
    s->rq_n -= n;
}

size_t ce_tscan_read(ce_tscan *s, unsigned char *buf, size_t n)
{
    /* only bytes of complete messages: the ones of a message still arriving (at the
       tail of rxq) are held back, so a broken message can be taken back whole */
    size_t avail = s->rq_n - s->rq_msg;

    if (n > avail)
        n = avail;
    memcpy(buf, s->rxq, n);
    rx_take(s, n);
    return n;
}

void ce_tscan_serve(ce_tscan *s, ce_ts *ts, p_u32 ms)
{
    size_t n = s->rq_n - s->rq_msg;

    if (s->tx_aborts != s->seen_aborts) {
        /* the aborted answer goes only if the protocol is still on it: when its last piece
           had been handed over, what ts holds now answers a newer command (a host that came
           back during the flow-control wait), and that is sent once the channel is free */
        s->seen_aborts = s->tx_aborts;
        if (s->ts_tail)
            ce_ts_drop(ts);
        s->ts_tail = 0;
    }
    if (s->tx_frames != s->seen_tx) {
        s->seen_tx = s->tx_frames;
        ce_ts_alive(ts);
    }
    if (n != 0 && ts->txn == 0)
        rx_take(s, ce_ts_rx(ts, s->rxq, n, ms));
    ce_ts_tick(ts, ms);
    if (ts->txn != 0 && ce_tscan_write(s, ts->tx, ts->txn)) {
        ts->txn = 0;
        s->ts_tail = ce_ts_more(ts) != 0;
    }
}

/* ---- transmit: CanStreamerState::sendDataTimeout ---- */

int ce_tscan_write(ce_tscan *s, const unsigned char *data, size_t n)
{
    if (n == 0 || n > CE_TSCAN_TXQ)
        return 0;
    if (s->tx_pos < s->tx_n)
        return 0;                           /* still sending */
    memcpy(s->txq, data, n);
    s->tx_n = n;
    s->tx_pos = 0;
    s->tx_state = CE_TSCAN_TX_IDLE;
    s->msg_len = 0;
    s->msg_sent = 0;
    return 1;
}

int ce_tscan_busy(const ce_tscan *s)
{
    return s->tx_pos < s->tx_n || s->fc_pending;
}

static void frame_begin(const ce_tscan *s, ce_can_frame *out)
{
    out->id = s->cfg.tx_id;
    out->ext = s->cfg.tx_id > 0x7FFUL;
    out->len = 8;
    memset(out->d, s->cfg.pad, 8);
}

int ce_tscan_poll(ce_tscan *s, p_u32 ms, ce_can_frame *out)
{
    size_t k;

    /* the pause has run out: drop the latch, or ce_time_before would see it as ahead again
       after 2^31 ms (rusEFI keeps a 64-bit time) */
    if (s->quiet_set && !ce_time_before(ms, s->quiet_until))
        s->quiet_set = 0;

    /* flow control for a first frame we received (continue, no block limit, no gap) */
    if (s->fc_pending) {
        s->fc_pending = 0;
        frame_begin(s, out);
        out->d[0] = (unsigned char)(CE_ISOTP_FLOW << 4);
        out->d[1] = 0;
        out->d[2] = 0;
        s->tx_frames++;
        return 1;
    }

    if (s->tx_state == CE_TSCAN_TX_WAIT_FC) {
        if (!ce_time_before(ms, s->deadline)) {
            /* "CAN Flow Control frame not received": give the response up */
            s->tx_state = CE_TSCAN_TX_IDLE;
            s->tx_pos = s->tx_n;
            s->tx_aborts++;
        }
        return 0;
    }

    if (s->tx_state == CE_TSCAN_TX_IDLE && s->tx_pos < s->tx_n) {
        /* the next message: at most 76 bytes */
        s->msg_len = s->tx_n - s->tx_pos;
        if (s->msg_len > CE_TSCAN_MSG_MAX)
            s->msg_len = CE_TSCAN_MSG_MAX;
        s->msg_sent = 0;
        touch(s, ms);
        frame_begin(s, out);
        if (s->msg_len <= 7) {
            out->d[0] = (unsigned char)((CE_ISOTP_SINGLE << 4) | s->msg_len);
            memcpy(out->d + 1, s->txq + s->tx_pos, s->msg_len);
            s->tx_pos += s->msg_len;
            s->msg_sent = s->msg_len;
        } else {
            out->d[0] = (unsigned char)((CE_ISOTP_FIRST << 4) | ((s->msg_len >> 8) & 0xF));
            out->d[1] = (unsigned char)(s->msg_len & 0xFF);
            memcpy(out->d + 2, s->txq + s->tx_pos, 6);
            s->tx_pos += 6;
            s->msg_sent = 6;
            s->tx_idx = 1;
            s->fc_waits = 0;
            s->tx_state = CE_TSCAN_TX_WAIT_FC;
            s->deadline = ms + s->cfg.timeout_ms;
        }
        s->tx_frames++;
        return 1;
    }

    if (s->tx_state == CE_TSCAN_TX_CF) {
        if (ce_time_before(ms, s->next_cf))
            return 0;                       /* the receiver's minimum separation time */
        k = s->msg_len - s->msg_sent;
        if (k > 7)
            k = 7;
        touch(s, ms);
        frame_begin(s, out);
        out->d[0] = (unsigned char)((CE_ISOTP_CONSEC << 4) | (s->tx_idx & 0xF));
        memcpy(out->d + 1, s->txq + s->tx_pos, k);
        s->tx_idx = (s->tx_idx + 1) & 0xF;
        s->tx_pos += k;
        s->msg_sent += k;
        s->in_block++;
        s->next_cf = ms + s->stmin_ms;
        if (s->msg_sent >= s->msg_len) {
            s->tx_state = CE_TSCAN_TX_IDLE;           /* message done; the next one follows */
        } else if (s->block > 0 && s->in_block >= s->block) {
            s->tx_state = CE_TSCAN_TX_WAIT_FC;        /* the next block needs a new go */
            s->fc_waits = 0;
            s->deadline = ms + s->cfg.timeout_ms;
        }
        s->tx_frames++;
        return 1;
    }

    /* the announcement of the ids (every 250 ms, ts_can_channel.cpp announceCanConsole) */
    if (!ce_time_before(ms, s->next_announce)) {
        s->next_announce = ms + 250u;
        out->id = CE_TSCAN_ANNOUNCE;
        out->ext = 1;
        out->len = 8;
        p_store_u32le(out->d, s->cfg.tx_id);
        p_store_u32le(out->d + 4, s->cfg.rx_id);
        return 1;
    }
    return 0;
}
