/* ce_tsch.c - TunerStudio channel on a byte stream (universal C).
 * Draws on rusEFI firmware/console/binary/tunerstudio_io.h, tunerstudio_io_serial.cpp,
 * tunerstudio_io_serial_ports.cpp and bluetooth.cpp at 4185dc5, (C) rusEFI contributors,
 * GPL v3 (the channel objects, the bluetooth channel choice and the one-second
 * disconnect notification). Deviations: no thread per channel (readTimeout blocking in
 * rusEFI): a polled state machine; a response is sent in as many writes as the
 * transmitter takes (rusEFI's write blocks up to BINARY_IO_TIMEOUT); the one-second silence
 * that starts a Bluetooth setup is counted from the last received byte, where rusEFI
 * notices a readTimeout of one byte that returned nothing. */
#include <string.h>
#include "ce_tsch.h"
#include "ce_cfg.h"

void ce_tsch_cfg_defaults(ce_tsch_cfg *c)
{
    c->console_speed = 115200UL;
    c->ts_speed = CE_TSCH_DEFAULT_TS_SPEED;
    c->tx_pin = CE_TSCH_PIN(2, 10);         /* Gpio::C10 */
    c->rx_pin = CE_TSCH_PIN(2, 11);         /* Gpio::C11 */
}

void ce_tsch_cfg_tune(ce_tsch_cfg *c, const ce_cfg *tune)
{
    c->console_speed = tune->uartConsoleSerialSpeed;
    c->ts_speed = tune->tunerStudioSerialSpeed;
    c->tx_pin = (unsigned char)tune->binarySerialTxPin;      /* 144 at most (ce_cfg_check) */
    c->rx_pin = (unsigned char)tune->binarySerialRxPin;
}

p_u32 ce_tsch_brr(p_u32 clk, p_u32 baud)
{
    p_u32 brr;

    if (baud == 0u || baud < clk / 65535u)
        return 65535u;
    if (baud > clk / 16u)
        return 16u;
    brr = (clk + baud / 2u) / baud;
    return brr > 65535u ? 65535u : brr < 16u ? 16u : brr;
}

void ce_tsch_init(ce_tsch *c, const ce_ts_hooks *h, const ce_tsch_io *io)
{
    memset(c, 0, sizeof(*c));
    ce_ts_init(&c->ts, h);
    c->io = *io;
    ce_ring_init(&c->rx, c->rxbuf, sizeof(c->rxbuf));
}

void ce_tsch_bt_attach(ce_tsch *c, ce_bt *storage, p_u32 ts_speed)
{
    memset(storage, 0, sizeof(*storage));
    c->bt = storage;
    storage->cfg.ts_speed = ts_speed;
}

size_t ce_tsch_rx_put(ce_tsch *c, const unsigned char *p, size_t n)
{
    return ce_ring_put(&c->rx, p, n);
}

size_t ce_tsch_dma_sync(ce_tsch *c, const unsigned char *dma, size_t dma_size, size_t remaining)
{
    return ce_ring_dma_sync(&c->rx, dma, dma_size, remaining);
}

/* ---- the Bluetooth setup's view of this channel ---- */

static void bt_write(void *ctx, const char *s, size_t n)
{
    ce_tsch *c = (ce_tsch *)ctx;

    /* appended behind what the transmitter may still be reading */
    if (n > sizeof(c->btx) - c->btx_n)
        n = sizeof(c->btx) - c->btx_n;      /* a command line is shorter than the buffer */
    memcpy(c->btx + c->btx_n, s, n);
    c->btx_n += n;
}

static int bt_getc(void *ctx)
{
    return ce_ring_getc(&((ce_tsch *)ctx)->rx);
}

static void bt_log(void *ctx, const char *line)
{
    ce_tsch *c = (ce_tsch *)ctx;

    if (c->io.log)
        c->io.log(c->io.ctx, line);
}

static void bt_set_baud(void *ctx, p_u32 baud)
{
    ce_tsch *c = (ce_tsch *)ctx;

    if (c->io.set_baud)
        c->io.set_baud(c->io.ctx, baud);
    ce_ring_clear(&c->rx);      /* bytes of the old speed are noise */
}

int ce_tsch_bt_request(ce_tsch *c, ce_bt_module type, p_u32 baud, const char *name, const char *pin)
{
    ce_bt_io io;
    ce_bt_cfg cfg;
    int r;

    if (!c->bt)
        return CE_TSCH_BT_NONE;      /* no module on this channel (rusEFI: "does not support bluetooth") */
    if (!c->bt_on) {
        cfg = c->bt->cfg;
        if (cfg.ts_speed == 0u)             /* rusEFI TS_DEFAULT_SPEED (ce_bt's own default is 115200) */
            cfg.ts_speed = CE_TSCH_DEFAULT_TS_SPEED;
        io.ctx = c;
        io.write = bt_write;
        io.getc = bt_getc;
        io.set_baud = bt_set_baud;
        io.log = bt_log;
        ce_bt_init(c->bt, &io, &cfg);
    }
    r = ce_bt_request(c->bt, type, baud, name, pin);
    if (r == CE_BT_REQ_OK)
        c->bt_on = 1;
    return r;
}

int ce_tsch_bt_active(const ce_tsch *c)
{
    return c->bt_on && ce_bt_busy(c->bt);
}

/* give the transmitter what it takes of buf[*pos .. *n); both are 0 again once it has taken
   everything and reads none of it any more. Returns 1 if it took something. */
static int flush(ce_tsch *c, const unsigned char *buf, size_t *pos, size_t *n)
{
    size_t k = 0;

    if (*n == 0u)
        return 0;
    if (*pos < *n) {
        k = c->io.write(c->io.ctx, buf + *pos, *n - *pos);
        if (k > *n - *pos)
            k = *n - *pos;
        *pos += k;
        c->bytes_out += (p_u32)k;
    }
    if (*pos >= *n && !(c->io.busy && c->io.busy(c->io.ctx)))
        *pos = *n = 0;
    return k != 0u;
}

static int flush_tx(ce_tsch *c)
{
    return flush(c, c->ts.tx, &c->txpos, &c->ts.txn);
}

int ce_tsch_service(ce_tsch *c, p_u32 ms)
{
    const unsigned char *p;
    size_t n, used;
    int act = 0, pass;

    if (c->rx.head != c->rx_seen) {     /* a byte arrived since the last step */
        c->rx_seen = c->rx.head;
        c->last_rx_ms = ms;
    }
    if (c->bt_on && ce_bt_busy(c->bt)) {
        if (ce_bt_running(c->bt)) {
            /* the setup owns the UART */
            (void)ce_bt_poll(c->bt, ms);
            return flush(c, c->btx, &c->btx_pos, &c->btx_n);
        }
        /* armed: starts when the link has been quiet (rusEFI: a one-byte read timed out) */
        if (ce_time_since(ms, c->last_rx_ms) >= CE_TSCH_SILENT && c->ts.txn == 0u && c->ts.rxn == 0u &&
            !ce_ts_more(&c->ts))
            ce_bt_disconnect_notify(c->bt, ms);
    }
    /* protocol: a response may free room for more input, so a few rounds */
    for (pass = 0; pass < 4; pass++) {
        int progressed = 0;

        if (flush_tx(c))
            progressed = 1;
        if (c->ts.txn == 0u) {
            n = ce_ring_peek(&c->rx, &p);
            if (n != 0u) {
                used = ce_ts_rx(&c->ts, p, n, ms);
                ce_ring_drop(&c->rx, used);
                c->bytes_in += (p_u32)used;
                progressed = 1;
            }
        }
        if (progressed)
            act = 1;
        else
            break;
    }
    if (flush_tx(c))
        act = 1;
    ce_ts_tick(&c->ts, ms);
    return act;
}
