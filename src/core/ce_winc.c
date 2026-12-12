/* ce_winc.c - ATWINC1500 WiFi module driver (universal C). See ce_winc.h.
 *
 * Clean-room implementation from Microchip's public ATWINC15x0 Software Design Guide (SPI
 * protocol chapter 14, HIF chapter 13); it contains no code from Microchip's driver and none
 * of it was read. The behaviour of rusEFI's console/wifi_console.cpp (translated, GPL v3, at
 * 4185dc5, (C) rusEFI contributors): open access point, TCP port 17999, one client, the
 * receive queue, one send at a time in chunks. rusEFI keeps the listener open and every accept
 * event re-arms the channel (new connection socket, new recv); cefi does the same, without an
 * explicit accept request (accept() is a no-op in Microchip's socket API).
 * Deviations from rusEFI:
 *  - the service is a polled state machine instead of a thread with semaphores, and the
 *    interrupt line is polled (hw.irq) instead of being an interrupt handler;
 *  - after a failure it starts over after cfg.retry_ms (rusEFI's setupChannel() gives up);
 *  - a bind or listen event, or a send-done event, that does not come within cfg.event_ms
 *    fails the link (rusEFI waits forever);
 *  - a new accept event while a client is connected closes the old connection socket first
 *    (rusEFI leaves it open);
 *  - at boot the service probes whether the module wants CRC on the SPI link (the guide only
 *    says CRC is optional), see ce_winc_probe();
 *  - a received message too big for ce_winc_msg is acknowledged and dropped (n_drop), it does
 *    not stop the link.
 */
#include <string.h>
#include "ce_winc.h"

void ce_winc_cfg_defaults(ce_winc_cfg *c)
{
    memset(c, 0, sizeof *c);
    strcpy(c->ssid, "FOME EFI");     /* wifi_console.cpp: strcpy(apConfig.au8SSID, "FOME EFI") */
    c->channel = 1;
    c->sec_open = 1;
    c->ssid_hide = 0;
    c->ap_ip[0] = 192; c->ap_ip[1] = 168; c->ap_ip[2] = 1; c->ap_ip[3] = 1;
    c->port = 17999u;                /* address.sin_port = _htons(17999) */
    c->send_max = 1400u;             /* SOCKET_BUFFER_MAX_LENGTH of Microchip's socket API */
    c->reset_ms = 10u;               /* wifi_bsp.cpp nm_bus_init: 10 ms low, 10 ms high */
    c->boot_ms = 100u;               /* not in rusEFI (the driver polls the chip); see docs/WIFI.md */
    c->retry_ms = 5000u;
    c->event_ms = 2000u;             /* not in rusEFI, see the header comment */
    c->data_packet = 1024u;          /* the SPI protocol's default DATA_PACKET_SIZE */
    c->poll_max = 1000u;
    c->crc = 0;
    c->rd_lsb_first = 0;
}

/* ---------------------------------------------------------------- layer 1: SPI client */

unsigned ce_winc_crc7(const unsigned char *p, size_t n)
{
    unsigned crc = 0x7Fu, i, b;
    size_t k;

    for (k = 0; k < n; k++) {
        for (i = 0; i < 8u; i++) {
            b = ((unsigned)p[k] >> (7u - i)) & 1u;
            b ^= (crc >> 6) & 1u;
            crc = (crc << 1) & 0x7Fu;
            if (b)
                crc ^= 0x09u;                        /* x^7 + x^3 + 1 */
        }
    }
    return (crc << 1) | 1u;
}

unsigned ce_winc_crc16(const unsigned char *p, size_t n)
{
    unsigned crc = 0xFFFFu, i, b;
    size_t k;

    for (k = 0; k < n; k++) {
        for (i = 0; i < 8u; i++) {
            b = ((unsigned)p[k] >> (7u - i)) & 1u;
            b ^= (crc >> 15) & 1u;
            crc = (crc << 1) & 0xFFFFu;
            if (b)
                crc ^= 0x1021u;                      /* x^16 + x^12 + x^5 + 1 */
        }
    }
    return crc;
}

static unsigned char rd1(ce_winc *w)
{
    unsigned char b = 0xFF;

    w->spi.xfer(w->spi.ctx, NULL, &b, 1);
    return b;
}

static void put(ce_winc *w, const unsigned char *p, size_t n)
{
    w->spi.xfer(w->spi.ctx, p, NULL, n);
}

/* clock until a byte with this high nibble arrives (0 if it never does) */
static int wait_nibble(ce_winc *w, unsigned nib, unsigned char *out)
{
    unsigned i;
    unsigned char b;

    for (i = 0; i < w->cfg.poll_max; i++) {
        b = rd1(w);
        if (((unsigned)b & 0xF0u) == nib) {
            *out = b;
            return 1;
        }
    }
    return 0;
}

/* send the command and take its response; leaves chip select asserted */
static int cmd_start(ce_winc *w, unsigned type, const unsigned char *pl, size_t pn)
{
    unsigned char f[12], b, st;
    size_t n = 0, i;

    if (!w->spi.xfer)
        return CE_WINC_ERR_BUS;
    f[n++] = (unsigned char)type;
    for (i = 0; i < pn; i++)
        f[n++] = pl[i];
    if (w->cfg.crc) {
        f[n] = (unsigned char)ce_winc_crc7(f, n);
        n++;
    }
    if (w->spi.select)
        w->spi.select(w->spi.ctx, 1);
    put(w, f, n);
    if (!wait_nibble(w, 0xC0u, &b) || (unsigned)b != type) {
        if (w->spi.select)
            w->spi.select(w->spi.ctx, 0);
        return CE_WINC_ERR_RSP;
    }
    st = rd1(w);
    if ((unsigned)st & 0x0Fu) {                         /* B0..B3 error state */
        if (w->spi.select)
            w->spi.select(w->spi.ctx, 0);
        return CE_WINC_ERR_STATE;
    }
    return CE_WINC_OK;
}

static void cs_off(ce_winc *w)
{
    if (w->spi.select)
        w->spi.select(w->spi.ctx, 0);
}

static void u24(unsigned char *d, p_u32 v)
{
    d[0] = (unsigned char)((v >> 16) & 0xFFu);
    d[1] = (unsigned char)((v >> 8) & 0xFFu);
    d[2] = (unsigned char)(v & 0xFFu);
}

static void u32be(unsigned char *d, p_u32 v)
{
    d[0] = (unsigned char)((v >> 24) & 0xFFu);
    d[1] = (unsigned char)((v >> 16) & 0xFFu);
    d[2] = (unsigned char)((v >> 8) & 0xFFu);
    d[3] = (unsigned char)(v & 0xFFu);
}

static p_u32 get32(const ce_winc *w, const unsigned char *d)
{
    if (w->cfg.rd_lsb_first)
        return (p_u32)d[0] | ((p_u32)d[1] << 8) | ((p_u32)d[2] << 16) | ((p_u32)d[3] << 24);
    return (p_u32)d[3] | ((p_u32)d[2] << 8) | ((p_u32)d[1] << 16) | ((p_u32)d[0] << 24);
}

/* after a read command's response: the data packet header, 4 data bytes, the CRC16 if used */
static int rd_word(ce_winc *w, int check_crc, p_u32 *v)
{
    unsigned char b, d[4], c[2];

    if (!wait_nibble(w, 0xF0u, &b)) {
        cs_off(w);
        return CE_WINC_ERR_RSP;
    }
    w->spi.xfer(w->spi.ctx, NULL, d, 4);
    if (w->cfg.crc && check_crc) {
        w->spi.xfer(w->spi.ctx, NULL, c, 2);
        if ((((unsigned)c[0] << 8) | c[1]) != ce_winc_crc16(d, 4)) {
            cs_off(w);
            return CE_WINC_ERR_CRC;
        }
    }
    cs_off(w);
    *v = get32(w, d);
    return CE_WINC_OK;
}

int ce_winc_reg_read(ce_winc *w, unsigned reg, p_u32 *v)
{
    unsigned char pl[3];
    int r;

    pl[0] = (unsigned char)(((reg >> 8) & 0x7Fu) | 0x80u);   /* bit 15 set: clockless access */
    pl[1] = (unsigned char)(reg & 0xFFu);
    pl[2] = 0;
    r = cmd_start(w, CE_WINC_CMD_REG_READ, pl, 3);
    if (r != CE_WINC_OK)
        return r;
    return rd_word(w, 0, v);        /* "the client may not send a CRC16" for clockless reads */
}

int ce_winc_reg_write(ce_winc *w, unsigned reg, p_u32 v)
{
    unsigned char pl[6];
    int r;

    pl[0] = (unsigned char)(((reg >> 8) & 0x7Fu) | 0x80u);
    pl[1] = (unsigned char)(reg & 0xFFu);
    u32be(pl + 2, v);
    r = cmd_start(w, CE_WINC_CMD_REG_WRITE, pl, 6);
    if (r == CE_WINC_OK)
        cs_off(w);
    return r;
}

int ce_winc_read32(ce_winc *w, p_u32 addr, p_u32 *v)
{
    unsigned char pl[3];
    int r;

    u24(pl, addr);
    r = cmd_start(w, CE_WINC_CMD_WORD_READ, pl, 3);
    if (r != CE_WINC_OK)
        return r;
    return rd_word(w, 1, v);
}

int ce_winc_write32(ce_winc *w, p_u32 addr, p_u32 v)
{
    unsigned char pl[7];
    int r;

    u24(pl, addr);
    u32be(pl + 3, v);
    r = cmd_start(w, CE_WINC_CMD_WORD_WRITE, pl, 7);
    if (r == CE_WINC_OK)
        cs_off(w);
    return r;
}

int ce_winc_dma_read(ce_winc *w, p_u32 addr, unsigned char *buf, size_t n)
{
    unsigned char pl[6], b, c[2];
    size_t done = 0, k;
    int r;

    if (n == 0 || n > 0xFFFFFFuL)
        return CE_WINC_ERR_SIZE;
    u24(pl, addr);
    u24(pl + 3, (p_u32)n);
    r = cmd_start(w, CE_WINC_CMD_DMA_EXT_READ, pl, 6);
    if (r != CE_WINC_OK)
        return r;
    while (done < n) {
        k = n - done;
        if (k > w->cfg.data_packet)
            k = w->cfg.data_packet;
        if (!wait_nibble(w, 0xF0u, &b)) {
            cs_off(w);
            return CE_WINC_ERR_RSP;
        }
        w->spi.xfer(w->spi.ctx, NULL, buf + done, k);
        if (w->cfg.crc) {
            w->spi.xfer(w->spi.ctx, NULL, c, 2);
            if ((((unsigned)c[0] << 8) | c[1]) != ce_winc_crc16(buf + done, k)) {
                cs_off(w);
                return CE_WINC_ERR_CRC;
            }
        }
        done += k;
    }
    cs_off(w);
    return CE_WINC_OK;
}

int ce_winc_dma_write(ce_winc *w, p_u32 addr, const unsigned char *buf, size_t n)
{
    unsigned char pl[6], h, c[2], b, st;
    size_t done = 0, k;
    int r;

    if (n == 0 || n > 0xFFFFFFuL)
        return CE_WINC_ERR_SIZE;
    u24(pl, addr);
    u24(pl + 3, (p_u32)n);
    r = cmd_start(w, CE_WINC_CMD_DMA_EXT_WRITE, pl, 6);
    if (r != CE_WINC_OK)
        return r;
    while (done < n) {
        k = n - done;
        if (k > w->cfg.data_packet)
            k = w->cfg.data_packet;
        /* Data Packet Format: start 1111, order 1 first, 2 middle, 3 last; a lone packet is
           sent as the last one, as the read direction shows it (F3) */
        h = (unsigned char)(done + k >= n ? 0xF3u : (done == 0 ? 0xF1u : 0xF2u));
        put(w, &h, 1);
        put(w, buf + done, k);
        if (w->cfg.crc) {
            unsigned x = ce_winc_crc16(buf + done, k);

            c[0] = (unsigned char)(x >> 8);
            c[1] = (unsigned char)(x & 0xFFu);
            put(w, c, 2);
        }
        /* the client answers every data packet with a response (type 1 first, 2 receiving,
           3 last) and its error state */
        if (!wait_nibble(w, 0xC0u, &b)) {
            cs_off(w);
            return CE_WINC_ERR_RSP;
        }
        st = rd1(w);
        if ((unsigned)st & 0x0Fu) {
            cs_off(w);
            return CE_WINC_ERR_STATE;
        }
        done += k;
    }
    cs_off(w);
    return CE_WINC_OK;
}

int ce_winc_soft_reset(ce_winc *w)
{
    unsigned char f[8];
    unsigned i;
    unsigned char b;

    if (!w->spi.xfer)
        return CE_WINC_ERR_BUS;
    f[0] = (unsigned char)CE_WINC_CMD_SOFT_RESET;
    f[1] = f[2] = f[3] = 0xFF;
    if (w->cfg.crc)
        f[4] = (unsigned char)ce_winc_crc7(f, 4);
    if (w->spi.select)
        w->spi.select(w->spi.ctx, 1);
    put(w, f, w->cfg.crc ? 5u : 4u);
    /* Error Recovery: "transmit all ones until the host receives all ones back" */
    memset(f, 0xFF, sizeof f);
    for (i = 0; i < w->cfg.poll_max; i++) {
        w->spi.xfer(w->spi.ctx, f, &b, 1);
        if (b == 0xFF) {
            cs_off(w);
            return CE_WINC_OK;
        }
    }
    cs_off(w);
    return CE_WINC_ERR_RSP;
}

/* ---------------------------------------------------------------- layer 2: HIF */

int ce_winc_wake(ce_winc *w)
{
    p_u32 v = 0;
    unsigned i;
    int r;

    r = ce_winc_reg_read(w, 0x01u, &v);
    if (r != CE_WINC_OK)
        return r;
    r = ce_winc_reg_write(w, 0x01u, v | 2u);                /* bit 1: wake request */
    if (r != CE_WINC_OK)
        return r;
    for (i = 0; i < w->cfg.poll_max; i++) {                 /* clock status, 0x07 in the example */
        r = ce_winc_reg_read(w, 0x0Fu, &v);
        if (r != CE_WINC_OK)
            return r;
        if (v & 4u)
            break;
    }
    if (i >= w->cfg.poll_max)
        return CE_WINC_ERR_TIMEOUT;
    return ce_winc_write32(w, CE_WINC_REG_WAKE, CE_WINC_WAKE_VALUE);
}

int ce_winc_sleep(ce_winc *w)
{
    p_u32 v = 0;
    int r;

    r = ce_winc_write32(w, CE_WINC_REG_WAKE, CE_WINC_SLEEP_VALUE);
    if (r != CE_WINC_OK)
        return r;
    r = ce_winc_reg_read(w, 0x01u, &v);
    if (r != CE_WINC_OK)
        return r;
    if (v & 2u)
        r = ce_winc_reg_write(w, 0x01u, v & ~(p_u32)2u);
    return r;
}

static int hif_send_awake(ce_winc *w, const ce_winc_req *r)
{
    unsigned char h[CE_WINC_HIF_HDR];
    p_u32 v = 0, dma;
    size_t doff = r->data_off < r->ctrl_n ? r->ctrl_n : r->data_off;
    size_t total = CE_WINC_HIF_HDR + doff + r->data_n;
    unsigned i;
    int e;

    if (total > 0xFFFFu || r->data_n > 0xFFFFu || r->ctrl_n > CE_WINC_CTRL_MAX || doff > 0xFFFFu)
        return CE_WINC_ERR_SIZE;
    /* Frame Transmit step 2: the 4-byte header into NMI_STATE_REG (the example writes length
       0x0C, opcode 0x30, group 0x01 as the word 0x000C3001), then the interrupt request */
    e = ce_winc_write32(w, CE_WINC_REG_NMI_STATE,
                        ((p_u32)total << 16) | ((p_u32)r->op << 8) | r->group);
    if (e != CE_WINC_OK)
        return e;
    e = ce_winc_write32(w, CE_WINC_REG_RCV_CTRL_2, 2u);
    if (e != CE_WINC_OK)
        return e;
    for (i = 0; i < w->cfg.poll_max; i++) {                /* step 3: the chip clears bit 1 */
        e = ce_winc_read32(w, CE_WINC_REG_RCV_CTRL_2, &v);
        if (e != CE_WINC_OK)
            return e;
        if (!(v & 2u))
            break;
    }
    if (i >= w->cfg.poll_max)
        return CE_WINC_ERR_TIMEOUT;
    e = ce_winc_read32(w, CE_WINC_REG_TX_ADDR, &dma);
    if (e != CE_WINC_OK)
        return e;
    /* step 4: header (8 bytes), control buffer, data buffer. The byte order inside the
       header is not in the public pages (docs/WIFI.md); the data buffer goes where the
       profile says (data_off), by default directly behind the control buffer */
    memset(h, 0, sizeof h);
    h[0] = r->group;
    h[1] = r->op;
    h[2] = (unsigned char)(total & 0xFFu);
    h[3] = (unsigned char)(total >> 8);
    e = ce_winc_dma_write(w, dma, h, sizeof h);
    if (e != CE_WINC_OK)
        return e;
    if (r->ctrl_n) {
        e = ce_winc_dma_write(w, dma + CE_WINC_HIF_HDR, r->ctrl, r->ctrl_n);
        if (e != CE_WINC_OK)
            return e;
    }
    if (r->data_n) {
        e = ce_winc_dma_write(w, dma + CE_WINC_HIF_HDR + (p_u32)doff, r->data, r->data_n);
        if (e != CE_WINC_OK)
            return e;
    }
    /* step 5: TX done = (dma address << 2) | 2 into WIFI_HOST_RCV_CTRL_3 */
    return ce_winc_write32(w, CE_WINC_REG_RCV_CTRL_3, (dma << 2) | 2u);
}

int ce_winc_hif_send(ce_winc *w, const ce_winc_req *r)
{
    int e = ce_winc_wake(w), e2;

    if (e == CE_WINC_OK)
        e = hif_send_awake(w, r);
    e2 = ce_winc_sleep(w);                 /* step 6 */
    if (e == CE_WINC_OK) {
        e = e2;
        w->n_tx++;
    }
    return e;
}

int ce_winc_hif_recv(ce_winc *w, ce_winc_msg *m)
{
    unsigned char h[CE_WINC_HIF_HDR];
    p_u32 v = 0, addr = 0;
    unsigned size;
    int e, e2;

    if (w->hw.irq && !w->hw.irq(w->hw.ctx))
        return 0;
    e = ce_winc_wake(w);
    if (e != CE_WINC_OK)
        goto out;
    /* deviation from the guide's RX example, which reads RCV_CTRL_0 twice: once is enough here,
       the value read is the one used for the new-message bit and the size */
    e = ce_winc_read32(w, CE_WINC_REG_RCV_CTRL_0, &v);
    if (e != CE_WINC_OK)
        goto out;
    if (!(v & 1u)) {                       /* nothing new */
        e = 0;
        goto out;
    }
    e = ce_winc_write32(w, CE_WINC_REG_RCV_CTRL_0, v & ~(p_u32)1u);   /* clear the interrupt */
    if (e != CE_WINC_OK)
        goto out;
    size = (unsigned)((v >> 2) & 0xFFFu);
    e = ce_winc_read32(w, CE_WINC_REG_RCV_CTRL_1, &addr);
    if (e != CE_WINC_OK)
        goto out;
    if (size < CE_WINC_HIF_HDR) {
        e = CE_WINC_RECV_SKIPPED;
        w->n_drop++;
    } else {
        /* the header is read as 8 bytes (the guide says 4 or 8; see docs/WIFI.md) */
        e = ce_winc_dma_read(w, addr, h, sizeof h);
        if (e == CE_WINC_OK) {
            m->group = h[0];
            m->op = h[1];
            m->len = (unsigned)h[2] | ((unsigned)h[3] << 8);
            m->payload_n = 0;
            if (m->len > size || m->len < CE_WINC_HIF_HDR)
                m->len = size;
            if (m->len - CE_WINC_HIF_HDR > CE_WINC_MSG_MAX) {
                e = CE_WINC_RECV_SKIPPED;    /* acknowledged below, not delivered */
                w->n_drop++;
                m->payload_n = 0;
            } else if (m->len > CE_WINC_HIF_HDR) {
                m->payload_n = m->len - CE_WINC_HIF_HDR;
                e = ce_winc_dma_read(w, addr + CE_WINC_HIF_HDR, m->payload, m->payload_n);
            }
        }
    }
    /* RX done (even after an error, or the chip waits for it): bit 1 of RCV_CTRL_0 */
    if (ce_winc_read32(w, CE_WINC_REG_RCV_CTRL_0, &v) == CE_WINC_OK)
        (void)ce_winc_write32(w, CE_WINC_REG_RCV_CTRL_0, v | 2u);
    if (e == CE_WINC_OK) {
        e = 1;
        w->n_rx++;
    }
out:
    e2 = ce_winc_sleep(w);
    if (e >= 0 && e2 != CE_WINC_OK)
        e = e2;
    return e;
}

/* ---------------------------------------------------------------- layer 3: the socket service */

void ce_winc_init(ce_winc *w, const ce_winc_cfg *c, const ce_winc_spi *spi, const ce_winc_hw *hw,
                  const ce_winc_profile *p)
{
    memset(w, 0, sizeof *w);
    w->cfg = *c;
    w->spi = *spi;
    w->hw = *hw;
    w->prof = *p;
    w->state = CE_WINC_ST_OFF;
    w->lsock = 0;                     /* the listener's socket number is ours to choose */
    w->csock = -1;
}

void ce_winc_start(ce_winc *w, p_u32 ms)
{
    w->now = ms;
    w->t0 = ms;
    w->csock = -1;
    w->sending = 0;
    w->rx_n = 0;
    w->ts_off = 0;
    w->n_start++;
    if (w->hw.reset)
        w->hw.reset(w->hw.ctx, 0);
    w->state = CE_WINC_ST_RST_LOW;
}

static void fail(ce_winc *w, int err)
{
    w->last_err = err;
    w->n_err++;
    w->state = CE_WINC_ST_FAIL;
    w->t0 = w->now;
    w->csock = -1;
    w->sending = 0;
    w->rx_n = 0;
}

static int request(ce_winc *w, int kind, int sock, unsigned arg, const unsigned char *data,
                   size_t n)
{
    int e;

    if (!w->prof.build)
        return CE_WINC_ERR_PROFILE;
    memset(&w->req, 0, sizeof w->req);
    e = w->prof.build(w->prof.ctx, kind, &w->cfg, sock, arg, &w->req);
    if (e == 2)
        return CE_WINC_OK;                       /* nothing to send for this one */
    if (e != 1)
        return CE_WINC_ERR_PROFILE;
    w->req.data = data;
    w->req.data_n = n;
    return ce_winc_hif_send(w, &w->req);
}

static unsigned recv_len(unsigned remaining)
{
    if (remaining < 1u)
        return 1u;                               /* "always try to read at least 1 byte" */
    if (remaining > 512u)
        return 512u;
    return remaining;
}

/* try one command with the CRC setting as it is; reg 0x01 answers without the clock */
static int probe_one(ce_winc *w, unsigned char crc)
{
    p_u32 v;

    w->cfg.crc = crc;
    return ce_winc_reg_read(w, 0x01u, &v);
}

/* The guide says CRC on the SPI link is optional but not whether it is on after a hardware
   reset. Ask a clockless register without CRC first, then with CRC, and keep whichever the
   module answers to. A module that answers neither leaves crc_probe = -1 and fails. */
static int probe(ce_winc *w)
{
    unsigned char keep = w->cfg.crc;

    if (probe_one(w, 0) == CE_WINC_OK) {
        w->crc_probe = 1;
        return CE_WINC_OK;
    }
    if (probe_one(w, 1) == CE_WINC_OK) {
        w->crc_probe = 2;
        return CE_WINC_OK;
    }
    w->cfg.crc = keep;
    w->crc_probe = -1;
    return CE_WINC_ERR_RSP;
}

static void connected(ce_winc *w, int sock)
{
    w->csock = sock;
    w->rx_n = 0;
    w->sending = 0;
    w->conn_gen++;                    /* the TS service drops its half-done frames */
}

static void event(ce_winc *w, const ce_winc_ev *ev)
{
    size_t room, k;
    int e = CE_WINC_OK;

    switch (ev->kind) {
    case CE_WINC_EV_BIND:
        if (w->state != CE_WINC_ST_BIND)
            break;
        if (ev->status != 0) {
            fail(w, CE_WINC_ERR_STATE);
            break;
        }
        e = request(w, CE_WINC_RQ_LISTEN, w->lsock, 1u, NULL, 0);
        w->state = CE_WINC_ST_LISTEN;
        w->t_ev = w->now;
        break;
    case CE_WINC_EV_LISTEN:
        if (w->state != CE_WINC_ST_LISTEN)
            break;
        if (ev->status != 0) {
            fail(w, CE_WINC_ERR_STATE);
            break;
        }
        /* accept events come unsolicited from the listener; the request is a no-op in
           Microchip's API and a profile has no message for it (build() returns 2) */
        e = request(w, CE_WINC_RQ_ACCEPT, w->lsock, 0, NULL, 0);
        w->state = CE_WINC_ST_ACCEPT;
        break;
    case CE_WINC_EV_ACCEPT:
        if (w->state != CE_WINC_ST_ACCEPT && w->state != CE_WINC_ST_UP)
            break;
        if (ev->sock < 0 || ev->sock == w->csock)
            break;                                 /* nothing accepted: keep waiting */
        if (w->state == CE_WINC_ST_UP)             /* a new client: rusEFI re-arms the channel too */
            e = request(w, CE_WINC_RQ_CLOSE, w->csock, 0, NULL, 0);
        connected(w, ev->sock);
        if (e == CE_WINC_OK)
            e = request(w, CE_WINC_RQ_RECV, w->csock, 1u, NULL, 0);   /* rusEFI: recv(.., 1, 0) */
        w->state = CE_WINC_ST_UP;
        break;
    case CE_WINC_EV_RECV:
        if (w->state != CE_WINC_ST_UP || ev->sock != w->csock)
            break;
        if (ev->n > 0 && ev->data) {
            room = CE_WINC_RXQ - w->rx_n;
            k = (size_t)ev->n < room ? (size_t)ev->n : room;   /* a full queue drops, as rusEFI */
            memcpy(w->rxq + w->rx_n, ev->data, k);
            w->rx_n += k;
            e = request(w, CE_WINC_RQ_RECV, w->csock, recv_len(ev->remaining), NULL, 0);
        } else {
            /* closed: rusEFI closes the socket and drops the queue; the listener stays open
               and the next accept event serves the next client */
            e = request(w, CE_WINC_RQ_CLOSE, w->csock, 0, NULL, 0);   /* a failure fails the link */
            w->csock = -1;
            w->rx_n = 0;
            w->sending = 0;
            w->conn_gen++;
            w->state = CE_WINC_ST_ACCEPT;
            if (e == CE_WINC_OK)
                e = request(w, CE_WINC_RQ_ACCEPT, w->lsock, 0, NULL, 0);
        }
        break;
    case CE_WINC_EV_SEND:
        if (w->state != CE_WINC_ST_UP || ev->sock != w->csock)
            break;                                 /* a late send-done of an old client */
        w->sending = 0;
        break;
    default:
        break;
    }
    if (e != CE_WINC_OK)
        fail(w, e);
}

void ce_winc_poll(ce_winc *w, p_u32 ms)
{
    ce_winc_ev ev;
    int e, i;

    w->now = ms;
    switch (w->state) {
    case CE_WINC_ST_OFF:
        return;
    case CE_WINC_ST_RST_LOW:
        if (ms - w->t0 >= w->cfg.reset_ms) {
            if (w->hw.reset)
                w->hw.reset(w->hw.ctx, 1);
            w->t0 = ms;
            w->state = CE_WINC_ST_RST_HIGH;
        }
        return;
    case CE_WINC_ST_RST_HIGH:
        if (ms - w->t0 >= w->cfg.reset_ms) {
            w->t0 = ms;
            w->state = CE_WINC_ST_BOOT;
        }
        return;
    case CE_WINC_ST_BOOT:
        if (ms - w->t0 < w->cfg.boot_ms)
            return;
        e = probe(w);
        if (e != CE_WINC_OK) {
            fail(w, e);                       /* last_err = CE_WINC_ERR_RSP, crc_probe = -1 */
            return;
        }
        if (w->prof.check && w->prof.check(w->prof.ctx, w) != 0) {
            fail(w, CE_WINC_ERR_PROFILE);
            return;
        }
        /* rusEFI: m2m_wifi_enable_ap(), then socket(), bind() */
        e = request(w, CE_WINC_RQ_AP, -1, 0, NULL, 0);
        if (e == CE_WINC_OK)
            e = request(w, CE_WINC_RQ_BIND, w->lsock, 0, NULL, 0);
        if (e != CE_WINC_OK)
            fail(w, e);
        else {
            w->state = CE_WINC_ST_BIND;
            w->t_ev = ms;
        }
        return;
    case CE_WINC_ST_FAIL:
        if (ms - w->t0 >= w->cfg.retry_ms)
            ce_winc_start(w, ms);
        return;
    default:
        break;
    }
    for (i = 0; i < 4; i++) {                        /* a few messages per poll */
        memset(&ev, 0, sizeof ev);
        e = ce_winc_hif_recv(w, &w->msg);
        if (e == 0)
            break;
        if (e < 0) {
            fail(w, e);
            return;
        }
        if (e == CE_WINC_RECV_SKIPPED)               /* counted in n_drop, the link goes on */
            continue;
        if (w->prof.parse)
            w->prof.parse(w->prof.ctx, &w->msg, &ev);
        event(w, &ev);
        if (w->state == CE_WINC_ST_FAIL)
            return;
    }
    /* deviation: rusEFI waits for these events forever */
    if ((w->state == CE_WINC_ST_BIND || w->state == CE_WINC_ST_LISTEN ||
         (w->state == CE_WINC_ST_UP && w->sending)) && ms - w->t_ev >= w->cfg.event_ms)
        fail(w, CE_WINC_ERR_TIMEOUT);
}

int ce_winc_connected(const ce_winc *w)
{
    return w->state == CE_WINC_ST_UP;
}

size_t ce_winc_rx_peek(const ce_winc *w, const unsigned char **p)
{
    *p = w->rxq;
    return w->rx_n;
}

void ce_winc_rx_drop(ce_winc *w, size_t k)
{
    if (k >= w->rx_n) {
        w->rx_n = 0;
        return;
    }
    memmove(w->rxq, w->rxq + k, w->rx_n - k);
    w->rx_n -= k;
}

int ce_winc_tx_ready(const ce_winc *w)
{
    return w->state == CE_WINC_ST_UP && !w->sending;
}

size_t ce_winc_write(ce_winc *w, const unsigned char *p, size_t n)
{
    int e;

    if (!ce_winc_tx_ready(w) || n == 0)
        return 0;
    if (n > w->cfg.send_max)
        n = w->cfg.send_max;
    e = request(w, CE_WINC_RQ_SEND, w->csock, (unsigned)n, p, n);
    if (e != CE_WINC_OK) {
        fail(w, e);
        return 0;
    }
    w->sending = 1;
    w->t_ev = w->now;
    return n;
}

/* send the rest of ts->tx, one chunk per send-done event; ts_off marks what has gone out */
static void ts_flush(ce_winc *w, ce_ts *ts)
{
    if (ts->txn) {
        w->ts_off += ce_winc_write(w, ts->tx + w->ts_off, ts->txn - w->ts_off);
        if (w->ts_off >= ts->txn) {
            w->ts_off = 0;
            ts->txn = 0;
        }
    }
}

void ce_winc_ts_service(ce_winc *w, ce_ts *ts, p_u32 ms)
{
    const unsigned char *p;
    size_t k, used;

    if (w->state != CE_WINC_ST_UP) {
        ts->rxn = 0;                              /* nothing half-received survives a disconnect */
        ts->txn = 0;
        w->ts_off = 0;
        w->ts_gen = w->conn_gen;
        return;
    }
    if (w->ts_gen != w->conn_gen) {               /* another client: its frames start fresh */
        ts->rxn = 0;
        ts->txn = 0;
        w->ts_off = 0;
        w->ts_gen = w->conn_gen;
    }
    ts_flush(w, ts);
    if (ts->txn)
        return;
    ce_ts_tick(ts, ms);
    k = ce_winc_rx_peek(w, &p);
    if (k) {
        used = ce_ts_rx(ts, p, k, ms);
        ce_winc_rx_drop(w, used);
    }
    ts_flush(w, ts);
}
