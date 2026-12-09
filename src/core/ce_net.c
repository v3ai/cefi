/* ce_net.c - ARP, IPv4, ICMP echo and one TCP server connection (universal C).
 * Replaces what rusEFI takes from lwIP 2.1 (ChibiOS ext/lwip, BSD licence) for
 * firmware/controllers/modules/ethernet_console/ethernet_console.cpp and
 * firmware/console/lwipopts.h at 4185dc5: the settings (address 192.168.10.239, port
 * 29001, one connection, TCP keep-alive 5 s / 1 s / 3, MAC C2:AF:51:03:CF:46 from ChibiOS'
 * lwipthread.h) are rusEFI's; the protocol code is written for cefi, from RFC 791, 792,
 * 793, 826 and 1122, not copied from lwIP. rusEFI's channel also coalesces a TunerStudio
 * answer into one segment (its txBuffer) to avoid delayed-ACK stalls: here an answer is
 * queued whole and leaves as one segment as well. */
#include <string.h>
#include "ce_net.h"
#include "p_util.h"

#define ETH_HDR   14u
#define F_FIN 0x01u
#define F_SYN 0x02u
#define F_RST 0x04u
#define F_PSH 0x08u
#define F_ACK 0x10u

#define RTO_MIN_MS   500u
#define RTO_MAX_MS   4000u
#define MAX_RETRIES  8u
#define KEEP_IDLE_MS 5000u
#define KEEP_INTV_MS 1000u
#define KEEP_COUNT   3u
#define CLOSE_MS     5000u
#define SYN_MS       3000u

p_u32 ce_net_ip(unsigned a, unsigned b, unsigned c, unsigned d)
{
    return ((p_u32)(a & 255u) << 24) | ((p_u32)(b & 255u) << 16) | ((p_u32)(c & 255u) << 8) |
           (p_u32)(d & 255u);
}

void ce_net_cfg_defaults(ce_net_cfg *c)
{
    static const unsigned char mac[6] = { 0xC2, 0xAF, 0x51, 0x03, 0xCF, 0x46 };

    memcpy(c->mac, mac, 6);
    c->ip = ce_net_ip(192, 168, 10, 239);
    c->port = 29001u;
}

/* sequence number comparisons modulo 2^32 */
static int seq_lt(p_u32 a, p_u32 b)
{
    return ((a - b) & 0x80000000UL) != 0u;
}


static p_u32 sum16(const unsigned char *p, size_t n, p_u32 acc)
{
    size_t i;

    for (i = 0; i + 1u < n; i += 2u)
        acc += ((p_u32)p[i] << 8) | p[i + 1u];
    if (n & 1u)
        acc += (p_u32)p[n - 1u] << 8;
    return acc;
}

static p_u32 fold16(p_u32 acc)
{
    while (acc >> 16)
        acc = (acc & 0xFFFFu) + (acc >> 16);
    return (~acc) & 0xFFFFu;
}

static void reset_conn(ce_net *n)
{
    n->state = CE_NET_LISTEN;
    n->rx_n = 0;
    n->tx_n = 0;
    n->fin_rcvd = n->fin_sent = n->fin_acked = n->fin_pending = 0;
    n->fin_seq_set = 0;
    n->ack_needed = 0;
    n->retries = 0;
    n->probes = 0;
    n->rto = RTO_MIN_MS;
}

void ce_net_init(ce_net *n, const ce_net_io *io, const ce_net_cfg *c)
{
    memset(n, 0, sizeof(*n));
    n->cfg = *c;
    n->io = *io;
    reset_conn(n);
}

static void send_frame(ce_net *n, size_t len)
{
    if (len < 60u) {
        memset(n->out + len, 0, 60u - len);
        len = 60u;
    }
    if (n->io.tx(n->io.ctx, n->out, len))
        n->n_tx++;
}

static void eth_header(ce_net *n, const unsigned char *dst, unsigned type)
{
    memcpy(n->out, dst, 6);
    memcpy(n->out + 6, n->cfg.mac, 6);
    ce_wr16be(n->out + 12, type);
}

/* IPv4 header at out+14 for `payload` bytes of protocol `proto`; returns the end */
static void ip_header(ce_net *n, p_u32 dst, unsigned proto, size_t payload)
{
    unsigned char *h = n->out + ETH_HDR;

    h[0] = 0x45u;
    h[1] = 0;
    ce_wr16be(h + 2, (p_u32)(20u + payload));
    ce_wr16be(h + 4, 0);
    ce_wr16be(h + 6, 0x4000u);                /* don't fragment */
    h[8] = 64u;
    h[9] = (unsigned char)proto;
    ce_wr16be(h + 10, 0);
    p_store_u32be(h + 12, n->cfg.ip);
    p_store_u32be(h + 16, dst);
    ce_wr16be(h + 10, fold16(sum16(h, 20, 0)));
}

/* one TCP segment to the peer; data may be 0 */
static void send_tcp(ce_net *n, unsigned flags, p_u32 seq, p_u32 ack, const unsigned char *data,
                     size_t len, int mss_opt)
{
    unsigned char *t = n->out + ETH_HDR + 20u;
    size_t hl = mss_opt ? 24u : 20u, tl = hl + len;
    p_u32 acc;
    p_u32 wnd = (p_u32)(CE_NET_RXBUF - n->rx_n);

    eth_header(n, n->peer_mac, 0x0800u);
    ip_header(n, n->peer_ip, 6u, tl);
    ce_wr16be(t, n->cfg.port);
    ce_wr16be(t + 2, n->peer_port);
    p_store_u32be(t + 4, seq);
    p_store_u32be(t + 8, ack);
    t[12] = (unsigned char)((hl / 4u) << 4);
    t[13] = (unsigned char)flags;
    ce_wr16be(t + 14, wnd);
    ce_wr16be(t + 16, 0);
    ce_wr16be(t + 18, 0);
    if (mss_opt) {
        t[20] = 2u;
        t[21] = 4u;
        ce_wr16be(t + 22, CE_NET_MSS);
    }
    if (len)
        memcpy(t + hl, data, len);
    /* checksum with the pseudo header */
    acc = sum16(n->out + ETH_HDR + 12, 8, 0);
    acc += 6u + (p_u32)tl;
    acc = sum16(t, tl, acc);
    ce_wr16be(t + 16, fold16(acc));
    send_frame(n, ETH_HDR + 20u + tl);
}

static void send_ack(ce_net *n)
{
    send_tcp(n, F_ACK, n->snd_nxt, n->rcv_nxt, 0, 0, 0);
    n->ack_needed = 0;
}

/* a reset for a segment that belongs to no connection of ours */
static void send_rst(ce_net *n, const unsigned char *src_mac, p_u32 src_ip, unsigned src_port,
                     unsigned dst_port, p_u32 seq, p_u32 ack, unsigned flags, size_t seglen)
{
    unsigned char mac[6], *t;
    p_u32 acc;

    memcpy(mac, src_mac, 6);
    t = n->out + ETH_HDR + 20u;
    eth_header(n, mac, 0x0800u);
    ip_header(n, src_ip, 6u, 20u);
    ce_wr16be(t, dst_port);                     /* from the port the segment was sent to */
    ce_wr16be(t + 2, src_port);
    if (flags & F_ACK) {
        p_store_u32be(t + 4, ack);
        p_store_u32be(t + 8, 0);
        t[13] = (unsigned char)F_RST;
    } else {
        p_store_u32be(t + 4, 0);
        p_store_u32be(t + 8, seq + (p_u32)seglen + ((flags & (F_SYN | F_FIN)) ? 1u : 0u));
        t[13] = (unsigned char)(F_RST | F_ACK);
    }
    t[12] = 5u << 4;
    ce_wr16be(t + 14, 0);
    ce_wr16be(t + 16, 0);
    ce_wr16be(t + 18, 0);
    acc = sum16(n->out + ETH_HDR + 12, 8, 0);
    acc += 6u + 20u;
    acc = sum16(t, 20, acc);
    ce_wr16be(t + 16, fold16(acc));
    send_frame(n, ETH_HDR + 40u);
    n->n_reset++;
}

static void abort_conn(ce_net *n)
{
    if (n->state != CE_NET_LISTEN) {
        send_tcp(n, F_RST | F_ACK, n->snd_nxt, n->rcv_nxt, 0, 0, 0);
        n->n_reset++;
    }
    reset_conn(n);
}

/* ---- receive ---------------------------------------------------------------------- */

static void do_arp(ce_net *n, const unsigned char *f, size_t len)
{
    unsigned char *a = n->out + ETH_HDR;

    if (len < ETH_HDR + 28u || ce_rd16be(f + 14) != 1u || ce_rd16be(f + 16) != 0x0800u ||
        f[18] != 6u || f[19] != 4u || ce_rd16be(f + 20) != 1u)
        return;
    if (p_load_u32be(f + 38) != n->cfg.ip)
        return;
    eth_header(n, f + 22, 0x0806u);
    ce_wr16be(a, 1u);
    ce_wr16be(a + 2, 0x0800u);
    a[4] = 6u;
    a[5] = 4u;
    ce_wr16be(a + 6, 2u);                       /* reply */
    memcpy(a + 8, n->cfg.mac, 6);
    p_store_u32be(a + 14, n->cfg.ip);
    memcpy(a + 18, f + 22, 6);
    memcpy(a + 24, f + 28, 4);
    send_frame(n, ETH_HDR + 28u);
    n->n_arp++;
}

static void do_icmp(ce_net *n, const unsigned char *f, size_t iplen, size_t ihl)
{
    const unsigned char *ic = f + ETH_HDR + ihl;
    size_t l = iplen - ihl;

    if (l < 8u || ic[0] != 8u || fold16(sum16(ic, l, 0)) != 0u)
        return;
    if (l > CE_NET_FRAME - ETH_HDR - 20u)
        return;
    eth_header(n, f + 6, 0x0800u);
    ip_header(n, p_load_u32be(f + ETH_HDR + 12), 1u, l);
    memcpy(n->out + ETH_HDR + 20u, ic, l);
    n->out[ETH_HDR + 20u] = 0;                  /* echo reply */
    ce_wr16be(n->out + ETH_HDR + 22u, 0);
    ce_wr16be(n->out + ETH_HDR + 22u, fold16(sum16(n->out + ETH_HDR + 20u, l, 0)));
    send_frame(n, ETH_HDR + 20u + l);
    n->n_ping++;
}

static void ack_data(ce_net *n, p_u32 seq, p_u32 ack, p_u32 wnd)
{
    p_u32 acked;

    if (seq_lt(ack, n->snd_una) || seq_lt(n->snd_max, ack))
        return;                                   /* an old ACK, or one for the future */
    /* RFC 793: the window of a segment that is not older than the one that set it (a
       reordered old ACK must not shrink or reopen it) */
    if (seq_lt(n->wl1, seq) || (n->wl1 == seq && !seq_lt(ack, n->wl2))) {
        n->peer_wnd = wnd;
        n->wl1 = seq;
        n->wl2 = ack;
    }
    if (!seq_lt(n->snd_una, ack))
        return;                                   /* nothing new, or an ACK for the future */
    acked = ack - n->snd_una;
    n->snd_una = ack;
    if (seq_lt(n->snd_nxt, ack))
        n->snd_nxt = ack;
    if (n->fin_seq_set && seq_lt(n->fin_seq, ack))
        n->fin_acked = 1;                         /* the byte after the data was our FIN */
    if ((size_t)acked > n->tx_n)
        acked = (p_u32)n->tx_n;
    memmove(n->txbuf, n->txbuf + acked, n->tx_n - acked);
    n->tx_n -= acked;
    n->retries = 0;
    n->rto = RTO_MIN_MS;
    n->rto_t0 = n->now;
}

static void do_tcp(ce_net *n, const unsigned char *f, size_t iplen, size_t ihl)
{
    const unsigned char *t = f + ETH_HDR + ihl;
    size_t l = iplen - ihl, hl, dlen;
    p_u32 src_ip = p_load_u32be(f + ETH_HDR + 12), seq, ack, acc, wnd;
    unsigned sport, flags, k;
    const unsigned char *d;

    if (l < 20u)
        return;
    hl = (size_t)(t[12] >> 4) * 4u;
    if (hl < 20u || hl > l)
        return;
    acc = sum16(f + ETH_HDR + 12, 8, 0);
    acc += 6u + (p_u32)l;
    if (fold16(sum16(t, l, acc)) != 0u) {
        n->n_bad++;
        return;
    }
    if (ce_rd16be(t + 2) != n->cfg.port) {
        sport = ce_rd16be(t);
        flags = t[13];
        if (!(flags & F_RST))
            send_rst(n, f + 6, src_ip, sport, ce_rd16be(t + 2), p_load_u32be(t + 4), p_load_u32be(t + 8), flags,
                     l - hl);
        return;
    }
    sport = ce_rd16be(t);
    seq = p_load_u32be(t + 4);
    ack = p_load_u32be(t + 8);
    flags = t[13];
    wnd = ce_rd16be(t + 14);
    d = t + hl;
    dlen = l - hl;

    if (n->state == CE_NET_LISTEN) {
        if (flags & F_RST)
            return;
        if (!(flags & F_SYN) || (flags & F_ACK)) {
            send_rst(n, f + 6, src_ip, sport, n->cfg.port, seq, ack, flags, dlen);
            return;
        }
        reset_conn(n);
        memcpy(n->peer_mac, f + 6, 6);
        n->peer_ip = src_ip;
        n->peer_port = sport;
        n->peer_mss = 536u;
        for (k = 20u; k + 1u < hl;) {            /* options: the MSS */
            if (t[k] == 0u)
                break;
            if (t[k] == 1u) {
                k++;
                continue;
            }
            if (t[k + 1u] < 2u || k + t[k + 1u] > hl)
                break;
            if (t[k] == 2u && t[k + 1u] == 4u)
                n->peer_mss = ce_rd16be(t + k + 2u);
            k += t[k + 1u];
        }
        if (n->peer_mss > CE_NET_MSS)
            n->peer_mss = CE_NET_MSS;
        if (n->peer_mss < 64u)
            n->peer_mss = 64u;
        n->iss = n->now * 250u + 0x1000u * (n->n_conn + 1u);
        n->snd_una = n->iss;
        n->snd_nxt = n->snd_max = n->iss + 1u;
        n->rcv_nxt = seq + 1u;
        n->peer_wnd = wnd;
        n->wl1 = seq;
        n->wl2 = n->iss;
        n->state = CE_NET_SYN_RCVD;
        n->rto_t0 = n->now;
        n->last_rx = n->now;
        n->n_conn++;
        send_tcp(n, F_SYN | F_ACK, n->iss, n->rcv_nxt, 0, 0, 1);
        return;
    }
    /* an existing connection: only its own peer may talk to it */
    if (src_ip != n->peer_ip || sport != n->peer_port) {
        if (!(flags & F_RST))
            send_rst(n, f + 6, src_ip, sport, n->cfg.port, seq, ack, flags, dlen);
        return;
    }
    n->last_rx = n->now;
    n->probes = 0;
    if (flags & F_RST) {
        if (seq == n->rcv_nxt || n->state == CE_NET_SYN_RCVD)
            reset_conn(n);
        return;
    }
    if (n->state == CE_NET_SYN_RCVD) {
        if (flags & F_SYN) {                      /* the SYN again: our answer was lost */
            send_tcp(n, F_SYN | F_ACK, n->iss, n->rcv_nxt, 0, 0, 1);
            return;
        }
        if (!(flags & F_ACK) || ack != n->iss + 1u) {
            send_rst(n, f + 6, src_ip, sport, n->cfg.port, seq, ack, flags, dlen);
            reset_conn(n);
            return;
        }
        n->snd_una = ack;
        n->state = CE_NET_ESTAB;
        n->retries = 0;
        n->rto = RTO_MIN_MS;
        n->peer_wnd = wnd;
        n->wl1 = seq;
        n->wl2 = ack;
    } else if (flags & F_SYN) {
        n->ack_needed = 1;                        /* a retransmitted SYN of this connection */
        return;
    }
    if (!(flags & F_ACK))
        return;
    ack_data(n, seq, ack, wnd);
    if (dlen == 0u && !(flags & F_FIN))
        return;
    /* data and FIN: only what comes next in order is taken */
    if (seq_lt(seq, n->rcv_nxt)) {
        p_u32 skip = n->rcv_nxt - seq;

        if (skip > dlen || (skip == dlen && !(flags & F_FIN))) {
            n->ack_needed = 1;                    /* all of it seen before */
            return;
        }
        d += skip;
        dlen -= skip;
        seq = n->rcv_nxt;
    }
    if (seq != n->rcv_nxt) {
        n->ack_needed = 1;                        /* a gap: ask again */
        return;
    }
    {
        size_t room = CE_NET_RXBUF - n->rx_n, take = dlen < room ? dlen : room;

        if (take) {
            memcpy(n->rxbuf + n->rx_n, d, take);
            n->rx_n += take;
            n->rcv_nxt += (p_u32)take;
        }
        if ((flags & F_FIN) && take == dlen && !n->fin_rcvd) {
            n->fin_rcvd = 1;
            n->rcv_nxt++;
        }
        n->ack_needed = 1;
    }
}

static void do_frame(ce_net *n, const unsigned char *f, size_t len)
{
    size_t ihl, tot;

    if (len < ETH_HDR)
        return;
    if (ce_rd16be(f + 12) == 0x0806u) {
        do_arp(n, f, len);
        return;
    }
    if (ce_rd16be(f + 12) != 0x0800u || len < ETH_HDR + 20u)
        return;
    if ((f[ETH_HDR] >> 4) != 4u)
        return;
    ihl = (size_t)(f[ETH_HDR] & 15u) * 4u;
    tot = ce_rd16be(f + ETH_HDR + 2);
    if (ihl < 20u || tot < ihl || ETH_HDR + tot > len)
        return;
    if (p_load_u32be(f + ETH_HDR + 16) != n->cfg.ip)
        return;
    if ((ce_rd16be(f + ETH_HDR + 6) & 0x3FFFu) != 0u)
        return;                                   /* fragment */
    if (fold16(sum16(f + ETH_HDR, ihl, 0)) != 0u) {
        n->n_bad++;
        return;
    }
    if (f[ETH_HDR + 9] == 1u)
        do_icmp(n, f, tot, ihl);
    else if (f[ETH_HDR + 9] == 6u)
        do_tcp(n, f, tot, ihl);
}

/* ---- output, timers --------------------------------------------------------------- */

static void pump(ce_net *n)
{
    size_t off, avail, mss = n->peer_mss < CE_NET_MSS ? n->peer_mss : CE_NET_MSS;
    p_u32 inflight;

    if (n->state != CE_NET_ESTAB)
        return;
    for (;;) {
        off = (size_t)(n->snd_nxt - n->snd_una);
        if (n->fin_sent && off > n->tx_n)
            return;                               /* the FIN is out */
        if (off > n->tx_n)
            return;
        avail = n->tx_n - off;
        inflight = (p_u32)off;
        if (avail > 0u) {
            size_t seg = avail < mss ? avail : mss;

            if (inflight >= n->peer_wnd)
                return;
            if (seg > n->peer_wnd - inflight)
                seg = (size_t)(n->peer_wnd - inflight);
            if (seg == 0u)
                return;
            send_tcp(n, F_ACK | F_PSH, n->snd_nxt, n->rcv_nxt, n->txbuf + off, seg, 0);
            if (off == 0u)
                n->rto_t0 = n->now;
            n->snd_nxt += (p_u32)seg;
            if (seq_lt(n->snd_max, n->snd_nxt))
                n->snd_max = n->snd_nxt;
            n->ack_needed = 0;
            continue;
        }
        if (n->fin_pending && !n->fin_sent) {
            send_tcp(n, F_FIN | F_ACK, n->snd_nxt, n->rcv_nxt, 0, 0, 0);
            n->fin_sent = 1;
            n->fin_seq = n->snd_nxt;
            n->fin_seq_set = 1;
            if (off == 0u)
                n->rto_t0 = n->now;
            n->snd_nxt++;
            if (seq_lt(n->snd_max, n->snd_nxt))
                n->snd_max = n->snd_nxt;
            n->ack_needed = 0;
        }
        return;
    }
}

void ce_net_poll(ce_net *n, p_u32 ms)
{
    int i;
    size_t len;

    n->now = ms;
    for (i = 0; i < 8; i++) {
        len = n->io.rx(n->io.ctx, n->in, sizeof(n->in));
        if (len == 0u)
            break;
        n->n_rx++;
        do_frame(n, n->in, len);
    }
    if (n->state == CE_NET_SYN_RCVD && ms - n->rto_t0 >= SYN_MS) {
        reset_conn(n);                            /* the client never finished */
        return;
    }
    if (n->state != CE_NET_ESTAB) {
        return;
    }
    /* the peer is done and everything it sent is taken: close our side too, as rusEFI does
       when its recv returns 0 */
    if (n->fin_rcvd && n->rx_n == 0u)
        n->fin_pending = 1;
    /* retransmission: go back to the first unacknowledged byte */
    if (n->snd_nxt != n->snd_una && ms - n->rto_t0 >= n->rto) {
        if (n->retries >= MAX_RETRIES) {
            abort_conn(n);
            return;
        }
        n->retries++;
        n->rto = n->rto * 2u < RTO_MAX_MS ? n->rto * 2u : RTO_MAX_MS;
        n->rto_t0 = ms;
        n->snd_nxt = n->snd_una;
        n->fin_sent = 0;
        n->n_retx++;
    }
    /* persist: the peer's window is shut and data waits: ask for the window now and then
       (a bare ACK, one sequence number back, as the keep-alive does, so the peer answers
       with its window) in case the update that opens it was lost */
    if (n->peer_wnd == 0u && n->tx_n > 0u && n->snd_nxt == n->snd_una && !n->fin_sent) {
        if (ms - n->persist_t0 >= n->persist_ms) {
            send_tcp(n, F_ACK, n->snd_una - 1u, n->rcv_nxt, 0, 0, 0);
            n->ack_needed = 0;
            n->persist_t0 = ms;
            n->persist_ms = n->persist_ms * 2u < RTO_MAX_MS ? n->persist_ms * 2u : RTO_MAX_MS;
        }
    } else {
        n->persist_t0 = ms;
        n->persist_ms = RTO_MIN_MS;
    }
    pump(n);
    /* keep-alive: a silent peer is probed, then dropped */
    if (n->fin_sent && n->fin_acked && n->fin_rcvd) {
        if (n->ack_needed)
            send_ack(n);
        reset_conn(n);                            /* closed on both sides */
        return;
    }
    if (ms - n->last_rx >= (n->fin_sent ? CLOSE_MS : KEEP_IDLE_MS) + n->probes * KEEP_INTV_MS) {
        if (n->fin_sent || n->probes >= KEEP_COUNT) {
            abort_conn(n);
            return;
        }
        n->probes++;
        send_tcp(n, F_ACK, n->snd_nxt - 1u, n->rcv_nxt, 0, 0, 0);
        n->ack_needed = 0;
    }
    if (n->ack_needed)
        send_ack(n);
}

int ce_net_connected(const ce_net *n)
{
    return n->state == CE_NET_ESTAB && !n->fin_rcvd && !n->fin_pending;
}

size_t ce_net_rx_peek(const ce_net *n, const unsigned char **p)
{
    *p = n->rxbuf;
    return n->rx_n;
}

void ce_net_rx_drop(ce_net *n, size_t k)
{
    if (k >= n->rx_n) {
        k = n->rx_n;
    }
    memmove(n->rxbuf, n->rxbuf + k, n->rx_n - k);
    /* the window was nearly shut: tell the peer it opened */
    if (CE_NET_RXBUF - n->rx_n < CE_NET_MSS && CE_NET_RXBUF - (n->rx_n - k) >= CE_NET_MSS)
        n->ack_needed = 1;
    n->rx_n -= k;
}

size_t ce_net_tx_free(const ce_net *n)
{
    if (!ce_net_connected(n))
        return 0;
    return CE_NET_TXBUF - n->tx_n;
}

size_t ce_net_write(ce_net *n, const unsigned char *p, size_t len)
{
    size_t room = ce_net_tx_free(n);

    if (len > room)
        len = room;
    if (len) {
        memcpy(n->txbuf + n->tx_n, p, len);
        n->tx_n += len;
    }
    return len;
}

void ce_net_close(ce_net *n)
{
    if (n->state == CE_NET_ESTAB)
        n->fin_pending = 1;
}

void ce_net_ts_service(ce_net *n, ce_ts *ts, p_u32 ms)
{
    const unsigned char *p;
    size_t k, used;

    if (n->state != CE_NET_ESTAB) {
        ts->rxn = 0;                              /* nothing half-received survives a disconnect */
        ts->txn = 0;
        return;
    }
    if (ts->txn) {
        if (ce_net_tx_free(n) < ts->txn)
            return;
        (void)ce_net_write(n, ts->tx, ts->txn);
        ts->txn = 0;
    }
    ce_ts_tick(ts, ms);                           /* a command left in the protocol buffer */
    k = ce_net_rx_peek(n, &p);
    if (k) {
        used = ce_ts_rx(ts, p, k, ms);
        ce_net_rx_drop(n, used);
    }
    if (ts->txn && ce_net_tx_free(n) >= ts->txn) {
        (void)ce_net_write(n, ts->tx, ts->txn);
        ts->txn = 0;
    }
}
