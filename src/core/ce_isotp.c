/* ce_isotp.c - ISO 15765-2 transport over CAN (universal C). See ce_isotp.h.
 * Translated from rusEFI firmware/controllers/can/isotp/isotp.cpp (and isotp.h) at
 * 4185dc5, (C) rusEFI contributors, GPL v3. The blocking send and receive calls of
 * rusEFI become state machines; the flow control rules are those of
 * CanStreamerState::sendDataTimeout (three WAITs allowed, ABORT and unknown status end the
 * message, block size and separation time honoured). Changes: separation times in 100 us
 * units are rounded up to 1 ms (the loop's resolution); a consecutive frame out of
 * sequence drops the message (as CanStreamerState::receiveFrame, not the early return of
 * IsoTpRx::readTimeout); a message that is ready and unread is not overwritten by a new
 * one; WAIT follows sendDataTimeout's count (three WAITs allowed), not writeTimeout's (two);
 * hdr is clamped to 0..5. */
#include "ce_isotp.h"

static int imin(int a, int b)
{
    return a < b ? a : b;
}

/* the vendor header is at most 5 bytes (a frame has 8; the ISO-TP header needs up to 3):
   a larger or negative value is clamped, so no frame access can run out of bounds */
static int hdr_of(const ce_isotp *it)
{
    return it->hdr < 0 ? 0 : (it->hdr > 5 ? 5 : it->hdr);
}

void ce_isotp_init(ce_isotp *it, int bus, p_u32 rx_id, p_u32 tx_id,
                   unsigned char *txbuf, size_t txcap, unsigned char *rxbuf, size_t rxcap)
{
    it->bus = bus;
    it->rx_id = rx_id;
    it->tx_id = tx_id;
    it->tx_ext = tx_id >= 2048u;        /* IS_EXT_RANGE_ID */
    it->hdr = 0;
    it->pad = 0x0Au;
    it->fc_ms = 1000u;
    it->cr_ms = 1000u;
    it->txbuf = txbuf;
    it->txcap = txcap;
    it->rxbuf = rxbuf;
    it->rxcap = rxcap;
    it->pause_until_ms = 0;
    it->pause_set = 0;
    it->n_tx = 0;
    it->n_rx = 0;
    it->n_drop = 0;
    it->tx_err = CE_ISOTP_E_NONE;
    it->rx_err = CE_ISOTP_E_NONE;
    ce_isotp_reset(it);
}

void ce_isotp_reset(ce_isotp *it)
{
    it->tx_state = 0;
    it->tx_len = 0;
    it->tx_off = 0;
    it->rx_state = 0;
    it->rx_waiting = 0;
    it->rx_idx = 0;
    it->rx_len = 0;
    it->rx_pos = 0;
    it->rx_overflow = 0;
    it->rx_ready = 0;
    it->fifo_n = 0;
}

int ce_isotp_frame(const ce_isotp *it, const ce_isotp_hdr *h, const unsigned char *data, int num,
                   ce_can_frame *out)
{
    int off, nb, i, hd = hdr_of(it);

    switch (h->type) {
    case CE_ISOTP_SINGLE:
    case CE_ISOTP_CONSEC:
        off = hd + 1;
        nb = imin(num, 8 - off);
        break;
    case CE_ISOTP_FIRST:
        off = hd + 2;
        nb = imin(num, 8 - off);
        break;
    case CE_ISOTP_FLOW:
        off = hd + 3;
        nb = 0;                            /* no data with a flow control frame */
        break;
    default:
        return 0;
    }
    if (off > 8 || nb < 0)
        return 0;
    out->id = it->tx_id;
    out->ext = it->tx_ext;
    out->len = 8;
    for (i = 0; i < 8; i++)
        out->d[i] = i >= off ? it->pad : 0u;
    out->d[hd] = (unsigned char)((h->type & 0xf) << 4);
    switch (h->type) {
    case CE_ISOTP_SINGLE:
        out->d[hd] = (unsigned char)(out->d[hd] | (nb & 0xf));
        break;
    case CE_ISOTP_FIRST:
        out->d[hd] = (unsigned char)(out->d[hd] | ((h->nbytes >> 8) & 0xf));
        out->d[hd + 1] = (unsigned char)(h->nbytes & 0xff);
        break;
    case CE_ISOTP_CONSEC:
        out->d[hd] = (unsigned char)(out->d[hd] | (h->index & 0xf));
        break;
    default:                               /* flow control */
        out->d[hd] = (unsigned char)(out->d[hd] | (h->fc_flag & 0xf));
        out->d[hd + 1] = (unsigned char)(h->block & 0xff);
        out->d[hd + 2] = (unsigned char)(h->sep & 0xff);
        break;
    }
    if (data != NULL)
        for (i = 0; i < nb; i++)
            out->d[i + off] = data[i];
    if (hd)                                /* IsoTpBase::transmit: the vendor byte is our id, truncated */
        out->d[0] = (unsigned char)(it->rx_id & 0xffu);
    return nb;
}

void ce_isotp_flow_frame(const ce_isotp *it, ce_can_frame *out)
{
    ce_isotp_hdr h;
    h.type = CE_ISOTP_FLOW;
    h.nbytes = 0;
    h.index = 0;
    h.fc_flag = CE_ISOTP_FC_OK;            /* continue to send */
    h.block = 0;                           /* no limit */
    h.sep = 0;                             /* send immediately */
    (void)ce_isotp_frame(it, &h, NULL, 0, out);
}

static void touch(ce_isotp *it, p_u32 now_ms)
{
    it->pause_until_ms = now_ms + CE_ISOTP_PAUSE_MS;
    it->pause_set = 1;
}

int ce_isotp_paused(const ce_isotp *it, p_u32 now_ms)
{
    return it->pause_set && ce_time_before(now_ms, it->pause_until_ms);
}

/* ---------------------------------------------------------------- send */

int ce_isotp_send(ce_isotp *it, const unsigned char *data, size_t len, p_u32 now_ms)
{
    size_t i;
    if (len < 1u || len > it->txcap || len > (size_t)CE_ISOTP_MAX)
        return 0;
    if (it->tx_state != 0) {
        return 0;
    }
    for (i = 0; i < len; i++)
        it->txbuf[i] = data[i];
    it->tx_len = len;
    it->tx_off = 0;
    it->tx_idx = 1;
    it->tx_err = CE_ISOTP_E_NONE;
    it->tx_state = 1;
    touch(it, now_ms);                     /* the pause is extended on TX too */
    return (int)len;
}

int ce_isotp_tx_busy(const ce_isotp *it)
{
    return it->tx_state != 0;
}

int ce_isotp_tx_error(const ce_isotp *it)
{
    return it->tx_err;
}

int ce_isotp_poll(ce_isotp *it, p_u32 now_ms, ce_can_frame *out, int max)
{
    int n = 0, hd = hdr_of(it);
    ce_isotp_hdr h;

    if (max < 1 || it->tx_state == 0)
        return 0;
    if (it->tx_state == 1) {               /* single frame or first frame */
        if (it->tx_len <= (size_t)(7 - hd)) {
            h.type = CE_ISOTP_SINGLE;
            h.nbytes = (int)it->tx_len;
            (void)ce_isotp_frame(it, &h, it->txbuf, (int)it->tx_len, &out[n++]);
            it->tx_state = 0;
        } else {
            int sent;
            h.type = CE_ISOTP_FIRST;
            h.nbytes = (int)it->tx_len;
            sent = ce_isotp_frame(it, &h, it->txbuf, (int)it->tx_len, &out[n++]);
            it->tx_off = (size_t)sent;
            it->tx_state = 3;              /* wait for the first flow control */
            it->tx_t0 = now_ms;
            it->tx_waits = 0;
        }
        it->n_tx += (p_u32)n;
        return n;
    }
    if (it->tx_state == 3) {
        if (ce_time_since(now_ms, it->tx_t0) > it->fc_ms) {
            it->tx_err = CE_ISOTP_E_NOFC;
            it->tx_state = 0;
        }
        return 0;
    }
    /* state 2: consecutive frames */
    while (n < max && it->tx_off < it->tx_len && !ce_time_before(now_ms, it->tx_next_ms)) {
        int len = (int)(it->tx_len - it->tx_off), sent;
        if (len > 7 - hd)
            len = 7 - hd;
        touch(it, now_ms);                 /* keep the pause alive through the whole burst */
        h.type = CE_ISOTP_CONSEC;
        h.index = it->tx_idx & 0x0f;
        it->tx_idx++;
        h.nbytes = len;
        sent = ce_isotp_frame(it, &h, it->txbuf + it->tx_off, len, &out[n++]);
        it->tx_off += (size_t)sent;
        it->tx_in_block++;
        if (it->tx_sep_ms) {
            it->tx_next_ms = now_ms + it->tx_sep_ms;
            break;
        }
        if (it->tx_off < it->tx_len && it->tx_block > 0 && it->tx_in_block >= it->tx_block)
            break;
    }
    if (it->tx_off >= it->tx_len) {
        it->tx_state = 0;
    } else if (it->tx_block > 0 && it->tx_in_block >= it->tx_block) {
        it->tx_state = 3;                  /* the next block needs another flow control */
        it->tx_t0 = now_ms;
        it->tx_waits = 0;
    }
    it->n_tx += (p_u32)n;
    return n;
}

static void got_flow(ce_isotp *it, const ce_can_frame *f, p_u32 now_ms)
{
    int hd = hdr_of(it), status;
    unsigned st;

    if (it->tx_state != 3)                 /* a stale acknowledgement authorises nothing */
        return;
    if (f->len < hd + 3) {
        it->tx_err = CE_ISOTP_E_STATUS;
        it->tx_state = 0;
        return;
    }
    status = f->d[hd] & 0xf;
    if (status == CE_ISOTP_FC_WAIT) {
        if (it->tx_waits < 3) {            /* give the receiver 3 attempts */
            it->tx_waits++;
            it->tx_t0 = now_ms;
            return;
        }
        it->tx_err = CE_ISOTP_E_WAIT;
        it->tx_state = 0;
        return;
    }
    if (status == CE_ISOTP_FC_ABORT) {
        it->tx_err = CE_ISOTP_E_ABORT;
        it->tx_state = 0;
        return;
    }
    if (status != CE_ISOTP_FC_OK) {
        it->tx_err = CE_ISOTP_E_STATUS;
        it->tx_state = 0;
        return;
    }
    it->tx_block = f->d[hd + 1];
    st = f->d[hd + 2];
    if (st <= 0x7fu)
        it->tx_sep_ms = st;                /* ms */
    else if (st >= 0xf1u && st <= 0xf9u)
        it->tx_sep_ms = 1u;                /* 100 us units: rounded up to the loop's 1 ms */
    else
        it->tx_sep_ms = 0u;
    it->tx_in_block = 0;
    it->tx_next_ms = now_ms;
    it->tx_state = 2;
}

/* ---------------------------------------------------------------- receive */

static void put(ce_isotp *it, const unsigned char *src, int n)
{
    int i;
    for (i = 0; i < n; i++) {
        if (it->rx_len < it->rxcap)
            it->rxbuf[it->rx_len++] = src[i];
        else
            it->rx_overflow = 1;
    }
}

static void rx_abort(ce_isotp *it, int err)
{
    it->rx_state = 0;
    it->rx_waiting = 0;
    it->rx_idx = 0;
    it->rx_len = 0;
    it->rx_pos = 0;
    it->rx_overflow = 0;
    it->rx_err = err;
}

int ce_isotp_rx(ce_isotp *it, const ce_can_frame *f, p_u32 now_ms, ce_can_frame *fc)
{
    int hd = hdr_of(it), type, avail, nb, total;

    if (f->len < 1 + hd)
        return 0;
    if (hd && f->d[0] != (unsigned char)(it->tx_id & 0xffu))
        return 0;                          /* not from our peer (IsoTpRx::decodeFrame) */
    it->n_rx++;
    touch(it, now_ms);
    type = (f->d[hd] >> 4) & 0xf;
    avail = imin(f->len, 8);               /* DLC is 4 bits: a bad frame can claim more than data[] has */
    if (type == CE_ISOTP_FLOW) {
        got_flow(it, f, now_ms);
        return 0;
    }
    if (it->rx_ready) {                    /* the last message was not read yet */
        it->n_drop++;
        return 0;
    }
    switch (type) {
    case CE_ISOTP_SINGLE:
        nb = imin(f->d[hd] & 0xf, avail - 1 - hd);   /* bounded by both the length nibble and the frame */
        it->rx_len = 0;
        it->rx_pos = 0;
        it->rx_overflow = 0;
        it->rx_state = 0;
        put(it, f->d + 1 + hd, nb);
        it->rx_err = CE_ISOTP_E_NONE;
        it->rx_ready = 1;
        return 0;
    case CE_ISOTP_FIRST:
        if (avail < 2 + hd)
            return 0;
        total = ((f->d[hd] & 0xf) << 8) | f->d[hd + 1];
        nb = imin(total, imin(6 - hd, avail - 2 - hd));
        it->rx_len = 0;
        it->rx_pos = 0;
        it->rx_overflow = 0;
        it->rx_err = CE_ISOTP_E_NONE;
        put(it, f->d + 2 + hd, nb);
        it->rx_waiting = total - nb;
        it->rx_idx = 1;
        it->rx_t0 = now_ms;
        if (it->rx_waiting > 0) {
            it->rx_state = 1;
        } else {
            it->rx_state = 0;
            it->rx_ready = 1;
        }
        ce_isotp_flow_frame(it, fc);       /* acknowledge the start of a multi-frame message */
        return 1;
    case CE_ISOTP_CONSEC:
        if (it->rx_state != 1 || it->rx_idx != (f->d[hd] & 0xf)) {
            /* do not retain the payload of a packet with a missing or stale frame */
            rx_abort(it, CE_ISOTP_E_SEQ);
            return 0;
        }
        nb = imin(it->rx_waiting, imin(7 - hd, avail - 1 - hd));
        put(it, f->d + 1 + hd, nb);
        it->rx_waiting -= imin(it->rx_waiting, 7 - hd);
        it->rx_idx = (it->rx_idx + 1) & 0xf;
        it->rx_t0 = now_ms;
        if (it->rx_waiting <= 0) {
            it->rx_state = 0;
            it->rx_ready = 1;
        }
        return 0;
    default:
        return 0;                          /* bad frame type */
    }
}

void ce_isotp_rx_poll(ce_isotp *it, p_u32 now_ms)
{
    if (it->rx_state == 1 && ce_time_since(now_ms, it->rx_t0) > it->cr_ms)
        rx_abort(it, CE_ISOTP_E_TIMEOUT);
}

int ce_isotp_rx_ready(const ce_isotp *it, size_t *len)
{
    if (it->rx_ready && len != NULL)
        *len = it->rx_len;
    return it->rx_ready;
}

int ce_isotp_rx_overflow(const ce_isotp *it)
{
    return it->rx_overflow;
}

void ce_isotp_rx_done(ce_isotp *it)
{
    it->rx_ready = 0;
    it->rx_len = 0;
    it->rx_pos = 0;
    it->rx_overflow = 0;
}

size_t ce_isotp_read(ce_isotp *it, unsigned char *buf, size_t n)
{
    size_t i, left;
    if (!it->rx_ready)
        return 0;
    left = it->rx_len - it->rx_pos;
    if (n > left)
        n = left;
    for (i = 0; i < n; i++)
        buf[i] = it->rxbuf[it->rx_pos + i];
    it->rx_pos += n;
    if (it->rx_pos >= it->rx_len)
        ce_isotp_rx_done(it);
    return n;
}

/* ---------------------------------------------------------------- stream */

size_t ce_isotp_stream_add(ce_isotp *it, const unsigned char *data, size_t n, p_u32 now_ms)
{
    size_t taken = 0, room, i;

    /* we send only if the FIFO would overflow */
    while (n - taken >= (size_t)(CE_ISOTP_FIFO - it->fifo_n)) {
        room = (size_t)(CE_ISOTP_FIFO - it->fifo_n);
        if (it->tx_state != 0 || it->txcap < (size_t)CE_ISOTP_FIFO)
            return taken;
        for (i = 0; i < room; i++)
            it->fifo[it->fifo_n + (int)i] = data[taken + i];
        (void)ce_isotp_send(it, it->fifo, (size_t)CE_ISOTP_FIFO, now_ms);
        it->fifo_n = 0;
        taken += room;
    }
    for (i = 0; i < n - taken; i++)
        it->fifo[it->fifo_n + (int)i] = data[taken + i];
    it->fifo_n += (int)(n - taken);
    return n;
}

int ce_isotp_stream_flush(ce_isotp *it, p_u32 now_ms)
{
    if (it->fifo_n == 0)
        return 1;
    if (it->tx_state != 0 || ce_isotp_send(it, it->fifo, (size_t)it->fifo_n, now_ms) == 0)
        return 0;
    it->fifo_n = 0;
    return 1;
}
