/* test_net.c - the Ethernet stack (ce_net) against a scripted client, and the TunerStudio
 * binary protocol over it. rusEFI has no unit test for its lwIP channel; what is checked is
 * the wire behaviour (RFC 826, 792, 793 formats and checksums, computed here independently
 * of the stack) and rusEFI's settings (192.168.10.239, port 29001, one connection). */
#include <string.h>
#include "t.h"
#include "ce_net.h"
#include "p_util.h"

#define NQ 16u
#define FL 1600u

static unsigned char to_dev[NQ][FL];
static size_t to_dev_n[NQ];
static size_t q_head, q_tail;
static unsigned char from_dev[64][FL];
static size_t from_dev_n[64];
static size_t f_head, f_tail;

static size_t io_rx(void *ctx, unsigned char *buf, size_t max)
{
    size_t n;

    (void)ctx;
    if (q_head == q_tail)
        return 0;
    n = to_dev_n[q_head % NQ];
    if (n > max)
        n = max;
    memcpy(buf, to_dev[q_head % NQ], n);
    q_head++;
    return n;
}

static int io_tx(void *ctx, const unsigned char *fr, size_t n)
{
    (void)ctx;
    if (f_tail - f_head >= 64u)
        f_head++;
    memcpy(from_dev[f_tail % 64u], fr, n);
    from_dev_n[f_tail % 64u] = n;
    f_tail++;
    return 1;
}

static const unsigned char cmac[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
#define CIP 0xC0A80A01UL       /* 192.168.10.1 */
#define DIP 0xC0A80AEFUL       /* 192.168.10.239 */

static p_u32 csum(const unsigned char *p, size_t n, p_u32 acc)
{
    size_t i;

    for (i = 0; i + 1 < n; i += 2)
        acc += ((p_u32)p[i] << 8) | p[i + 1];
    if (n & 1u)
        acc += (p_u32)p[n - 1] << 8;
    while (acc >> 16)
        acc = (acc & 0xFFFFu) + (acc >> 16);
    return acc;
}

static void put(const unsigned char *f, size_t n)
{
    memcpy(to_dev[q_tail % NQ], f, n);
    to_dev_n[q_tail % NQ] = n;
    q_tail++;
}

static size_t ip_wrap(unsigned char *f, const unsigned char *dst_mac, unsigned proto, size_t payload)
{
    unsigned char *h = f + 14;

    memcpy(f, dst_mac, 6);
    memcpy(f + 6, cmac, 6);
    ce_wr16be(f + 12, 0x0800);
    h[0] = 0x45;
    h[1] = 0;
    ce_wr16be(h + 2, (p_u32)(20 + payload));
    ce_wr16be(h + 4, 1);
    ce_wr16be(h + 6, 0);
    h[8] = 64;
    h[9] = (unsigned char)proto;
    ce_wr16be(h + 10, 0);
    p_store_u32be(h + 12, CIP);
    p_store_u32be(h + 16, DIP);
    ce_wr16be(h + 10, (~csum(h, 20, 0)) & 0xFFFFu);
    return 34 + payload;
}

static const unsigned char dmac[6] = { 0xC2, 0xAF, 0x51, 0x03, 0xCF, 0x46 };

static void send_tcp(unsigned sport, unsigned dport, p_u32 seq, p_u32 ack, unsigned flags,
                     unsigned wnd, const unsigned char *data, size_t len, int mss, int badsum)
{
    unsigned char f[FL];
    unsigned char *t = f + 34;
    size_t hl = mss ? 24 : 20;
    p_u32 acc;

    memset(f, 0, sizeof(f));
    ce_wr16be(t, sport);
    ce_wr16be(t + 2, dport);
    p_store_u32be(t + 4, seq);
    p_store_u32be(t + 8, ack);
    t[12] = (unsigned char)(hl * 4 / 4 * 4);
    t[12] = (unsigned char)((hl / 4) << 4);
    t[13] = (unsigned char)flags;
    ce_wr16be(t + 14, wnd);
    if (mss) {
        t[20] = 2;
        t[21] = 4;
        ce_wr16be(t + 22, 1460);
    }
    if (len)
        memcpy(t + hl, data, len);
    (void)ip_wrap(f, dmac, 6, hl + len);
    acc = csum(f + 26, 8, 0) + 6u + (p_u32)(hl + len);
    acc = csum(t, hl + len, acc);
    ce_wr16be(t + 16, ((~acc) & 0xFFFFu) ^ (badsum ? 1u : 0u));
    put(f, 34 + hl + len);
}

typedef struct seg {
    int ok;
    unsigned flags, sport, dport, wnd;
    p_u32 seq, ack;
    const unsigned char *data;
    size_t len;
    unsigned mss;
} seg;

/* take the next frame the device sent; must be a valid TCP segment to us */
static int next_seg(seg *s)
{
    const unsigned char *f, *t;
    size_t n, hl, tl;
    p_u32 acc;

    memset(s, 0, sizeof(*s));
    if (f_head == f_tail)
        return 0;
    f = from_dev[f_head % 64u];
    n = from_dev_n[f_head % 64u];
    f_head++;
    if (n < 60 || memcmp(f, cmac, 6) != 0 || memcmp(f + 6, dmac, 6) != 0 || ce_rd16be(f + 12) != 0x800)
        return -1;
    if (f[14] != 0x45 || f[23] != 6 || csum(f + 14, 20, 0) != 0xFFFFu)
        return -2;
    if (p_load_u32be(f + 26) != DIP || p_load_u32be(f + 30) != CIP)
        return -3;
    tl = ce_rd16be(f + 16) - 20u;
    t = f + 34;
    acc = csum(f + 26, 8, 0) + 6u + (p_u32)tl;
    if (csum(t, tl, acc) != 0xFFFFu)
        return -4;
    hl = (size_t)(t[12] >> 4) * 4u;
    s->sport = ce_rd16be(t);
    s->dport = ce_rd16be(t + 2);
    s->seq = p_load_u32be(t + 4);
    s->ack = p_load_u32be(t + 8);
    s->flags = t[13];
    s->wnd = ce_rd16be(t + 14);
    s->data = t + hl;
    s->len = tl - hl;
    if (hl == 24 && t[20] == 2)
        s->mss = ce_rd16be(t + 22);
    s->ok = 1;
    return 1;
}

static ce_net net;
static p_u32 now;

static void step(p_u32 ms)
{
    now += ms;
    ce_net_poll(&net, now);
}

static void reset_world(void)
{
    ce_net_io io;
    ce_net_cfg c;

    q_head = q_tail = f_head = f_tail = 0;
    io.ctx = 0;
    io.rx = io_rx;
    io.tx = io_tx;
    ce_net_cfg_defaults(&c);
    ce_net_init(&net, &io, &c);
    now = 1000;
}

/* connect from port 40000; returns the device's initial sequence number + 1 */
static p_u32 connect_client(p_u32 cseq)
{
    seg s;

    send_tcp(40000, 29001, cseq, 0, 0x02, 65535, 0, 0, 1, 0);
    step(1);
    EQ(next_seg(&s), 1);
    EQ(s.flags, 0x12);
    EQ(s.sport, 29001);
    EQ(s.dport, 40000);
    EQ(s.ack, cseq + 1u);
    EQ(s.mss, 1024);
    send_tcp(40000, 29001, cseq + 1u, s.seq + 1u, 0x10, 1500, 0, 0, 0, 0);
    step(1);
    CHECK(ce_net_connected(&net));
    EQ(net.state, CE_NET_ESTAB);
    return s.seq + 1u;
}

static void ts_cmd(const unsigned char *payload, size_t n, unsigned char *frame, size_t *fn)
{
    p_u32 c = ce_crc32(0, payload, n);

    ce_wr16be(frame, (p_u32)n);
    memcpy(frame + 2, payload, n);
    p_store_u32be(frame + 2 + n, c);
    *fn = n + 6;
}

static void och(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    size_t i;

    (void)ctx;
    for (i = 0; i < n; i++)
        buf[i] = (unsigned char)(off + i);
}

static void net_basic(void)
{
    unsigned char f[FL], arp[64];
    seg s;
    size_t n;

    reset_world();
    /* ARP who-has 192.168.10.239 */
    memset(arp, 0, sizeof(arp));
    memset(arp, 0xFF, 6);
    memcpy(arp + 6, cmac, 6);
    ce_wr16be(arp + 12, 0x0806);
    ce_wr16be(arp + 14, 1);
    ce_wr16be(arp + 16, 0x0800);
    arp[18] = 6;
    arp[19] = 4;
    ce_wr16be(arp + 20, 1);
    memcpy(arp + 22, cmac, 6);
    p_store_u32be(arp + 28, CIP);
    p_store_u32be(arp + 38, DIP);
    put(arp, 42);
    step(1);
    EQ(f_tail - f_head, 1);
    n = from_dev_n[f_head % 64u];
    EQ(n, 60);
    memcpy(f, from_dev[f_head % 64u], n);
    EQ(ce_rd16be(f + 12), 0x0806);
    EQ(ce_rd16be(f + 20), 2);
    CHECK(memcmp(f, cmac, 6) == 0);
    CHECK(memcmp(f + 22, dmac, 6) == 0);
    EQ(p_load_u32be(f + 28), DIP);
    CHECK(memcmp(f + 32, cmac, 6) == 0);
    EQ(p_load_u32be(f + 38), CIP);
    t_mix(f, 42);
    f_head = f_tail;
    /* for someone else: no answer */
    p_store_u32be(arp + 38, DIP + 1u);
    put(arp, 42);
    step(1);
    EQ(f_tail - f_head, 0);

    /* ping with 20 bytes of payload, odd length too */
    {
        size_t pl;

        for (pl = 20; pl <= 21; pl++) {
            unsigned char *ic = f + 34;
            size_t i;

            memset(f, 0, sizeof(f));
            ic[0] = 8;
            ce_wr16be(ic + 4, 0x1234);
            ce_wr16be(ic + 6, 7);
            for (i = 0; i < pl; i++)
                ic[8 + i] = (unsigned char)(i * 5 + 1);
            ce_wr16be(ic + 2, (~csum(ic, 8 + pl, 0)) & 0xFFFFu);
            (void)ip_wrap(f, dmac, 1, 8 + pl);
            put(f, 34 + 8 + pl);
            step(1);
            EQ(f_tail - f_head, 1);
            n = from_dev_n[f_head % 64u];
            memcpy(f, from_dev[f_head % 64u], n);
            f_head = f_tail;
            EQ(f[34], 0);
            EQ(csum(f + 34, 8 + pl, 0), 0xFFFF);
            EQ(csum(f + 14, 20, 0), 0xFFFF);
            EQ(ce_rd16be(f + 38), 0x1234);
            EQ(f[42 + 3], 16);
            t_mix(f + 34, 8 + pl);
        }
    }
    EQ(net.n_ping, 2);
    /* a segment to another port is refused with a reset; a bad checksum is dropped */
    send_tcp(40001, 80, 5, 0, 0x02, 1000, 0, 0, 0, 0);
    step(1);
    EQ(next_seg(&s), 1);
    EQ(s.flags, 0x14);                           /* RST|ACK */
    EQ(s.ack, 6);
    EQ(s.sport, 80);                             /* from the port that was asked, so the client matches it */
    EQ(s.dport, 40001);
    send_tcp(40001, 29001, 5, 0, 0x02, 1000, 0, 0, 0, 1);
    step(1);
    EQ(f_tail - f_head, 0);
    EQ(net.n_bad, 1);
    EQ(net.state, CE_NET_LISTEN);
    /* a stray ACK to the listener is reset, not accepted */
    send_tcp(40001, 29001, 5, 99, 0x10, 1000, 0, 0, 0, 0);
    step(1);
    EQ(next_seg(&s), 1);
    EQ(s.flags, 0x04);
    EQ(s.seq, 99);
}

/* the test's tune page: 64 bytes in RAM behind the page hooks */
static unsigned char page[64];

static void net_prd(void *ctx, int pg, size_t off, unsigned char *out, size_t n)
{
    (void)ctx;
    (void)pg;
    memcpy(out, page + off, n);
}

static int net_pwr(void *ctx, int pg, size_t off, const unsigned char *in, size_t n)
{
    (void)ctx;
    (void)pg;
    memcpy(page + off, in, n);
    return CE_TS_OK;
}

static void net_ts(void)
{
    static ce_ts ts;
    ce_ts_hooks h;
    unsigned char fr[64], reply[64];
    size_t fn, i;
    seg s;
    p_u32 dseq, cseq = 7000;
    unsigned char cmd[3];

    reset_world();
    memset(&h, 0, sizeof(h));
    h.page_size[0] = sizeof(page);
    h.page_read = net_prd;
    h.page_write = net_pwr;
    h.signature = "cefi test";
    h.och = och;
    ce_ts_init(&ts, &h);
    dseq = connect_client(cseq);
    cseq++;

    /* 'Q' in a TunerStudio envelope */
    cmd[0] = 'Q';
    ts_cmd(cmd, 1, fr, &fn);
    send_tcp(40000, 29001, cseq, dseq, 0x18, 65535, fr, fn, 0, 0);
    cseq += (p_u32)fn;
    step(1);
    ce_net_ts_service(&net, &ts, now);
    step(1);
    /* the stack acked the data, and the answer follows as one segment */
    n_again:
    EQ(next_seg(&s), 1);
    if (s.len == 0) {
        EQ(s.ack, cseq);
        goto n_again;
    }
    EQ(s.flags & 0x10, 0x10);
    EQ(s.seq, dseq);
    EQ(ce_rd16be(s.data), 1 + 9);                 /* status byte + signature */
    EQ(s.data[2], 0);
    CHECK(memcmp(s.data + 3, "cefi test", 9) == 0);
    EQ(p_load_u32be(s.data + 2 + 10), ce_crc32(0, s.data + 2, 10));
    EQ(s.len, 2 + 10 + 4);
    memcpy(reply, s.data, s.len);
    t_mix(reply, s.len);
    dseq += (p_u32)s.len;
    send_tcp(40000, 29001, cseq, dseq, 0x10, 65535, 0, 0, 0, 0);
    step(1);
    EQ(net.tx_n, 0);

    /* two commands in one segment and a command split over two segments */
    cmd[0] = 'F';
    ts_cmd(cmd, 1, fr, &fn);
    {
        unsigned char two[64];

        memcpy(two, fr, fn);
        memcpy(two + fn, fr, fn);
        send_tcp(40000, 29001, cseq, dseq, 0x18, 65535, two, 2 * fn, 0, 0);
        cseq += (p_u32)(2 * fn);
    }
    for (i = 0; i < 6; i++) {
        step(1);
        ce_net_ts_service(&net, &ts, now);
    }
    step(1);
    {
        int got = 0, tot = 0;

        while (next_seg(&s) == 1)
            if (s.len) {
                got++;
                tot += (int)s.len;
                dseq += (p_u32)s.len;
            }
        CHECK(got >= 1);
        EQ(tot, 2 * (2 + 4 + 4));                  /* "001" with its status byte, two answers */
    }
    send_tcp(40000, 29001, cseq, dseq, 0x10, 65535, 0, 0, 0, 0);
    step(1);
    cmd[0] = 'O';                                  /* output channels */
    {
        unsigned char o[5];

        o[0] = 'O';
        ce_wr16le(o + 1, 4);
        ce_wr16le(o + 3, 8);
        ts_cmd(o, 5, fr, &fn);
        send_tcp(40000, 29001, cseq, dseq, 0x18, 65535, fr, 3, 0, 0);       /* first 3 bytes */
        cseq += 3;
        step(1);
        ce_net_ts_service(&net, &ts, now);
        EQ(net.tx_n, 0);
        send_tcp(40000, 29001, cseq, dseq, 0x18, 65535, fr + 3, fn - 3, 0, 0);
        cseq += (p_u32)(fn - 3);
        step(1);
        ce_net_ts_service(&net, &ts, now);
        step(1);
        while (next_seg(&s) == 1)
            if (s.len) {
                EQ(s.len, 2 + 1 + 8 + 4);
                EQ(s.data[3], 4);
                EQ(s.data[10], 11);
                dseq += (p_u32)s.len;
            }
    }
}

static void net_flow(void)
{
    unsigned char big[3000], got[3000];
    size_t i, w, have = 0;
    seg s;
    p_u32 dseq, cseq = 100, exp;
    int guard;

    reset_world();
    dseq = connect_client(cseq);
    cseq++;
    for (i = 0; i < sizeof(big); i++)
        big[i] = (unsigned char)(i * 13 + 5);
    /* the client's window is 1500: segments of at most 1024, not more than the window in flight */
    w = ce_net_write(&net, big, 2000);
    EQ(w, 2000);
    step(1);
    exp = dseq;
    for (guard = 0; guard < 20 && have < 2000u; guard++) {
        p_u32 flight = 0;

        while (next_seg(&s) == 1) {
            if (!s.len)
                continue;
            EQ(s.seq, exp + flight);
            CHECK(s.len <= 1024u);
            CHECK(memcmp(s.data, big + have + flight, s.len) == 0);
            memcpy(got + have + flight, s.data, s.len);
            flight += (p_u32)s.len;
        }
        CHECK(flight <= 1500u);
        have += flight;
        exp += flight;
        send_tcp(40000, 29001, cseq, exp, 0x10, 1500, 0, 0, 0, 0);
        step(1);
    }
    EQ(have, 2000);
    CHECK(memcmp(got, big, 2000) == 0);
    EQ(net.tx_n, 0);
    t_mix(got, 64);

    /* nothing acked: the data comes again after the timeout, doubling */
    w = ce_net_write(&net, big, 100);
    EQ(w, 100);
    step(1);
    EQ(next_seg(&s), 1);
    EQ(s.len, 100);
    step(499);
    EQ(f_tail - f_head, 0);
    step(2);
    EQ(next_seg(&s), 1);
    EQ(s.len, 100);
    EQ(s.seq, exp);
    EQ(net.n_retx, 1);
    step(900);
    EQ(f_tail - f_head, 0);                        /* the second wait is 1 s */
    step(150);
    EQ(next_seg(&s), 1);
    EQ(net.n_retx, 2);
    send_tcp(40000, 29001, cseq, exp + 100u, 0x10, 1500, 0, 0, 0, 0);
    step(1);
    EQ(net.tx_n, 0);

    /* a duplicate and an out-of-order segment are not taken, and are answered with our ack */
    send_tcp(40000, 29001, cseq, exp + 100u, 0x18, 1500, big, 10, 0, 0);
    step(1);
    EQ(net.rx_n, 10);
    send_tcp(40000, 29001, cseq, exp + 100u, 0x18, 1500, big, 10, 0, 0);          /* again */
    step(1);
    EQ(net.rx_n, 10);
    send_tcp(40000, 29001, cseq + 50u, exp + 100u, 0x18, 1500, big, 10, 0, 0);    /* gap */
    step(1);
    EQ(net.rx_n, 10);
    send_tcp(40000, 29001, cseq + 5u, exp + 100u, 0x18, 1500, big + 5, 10, 0, 0);  /* overlap */
    step(1);
    EQ(net.rx_n, 15);
    CHECK(memcmp(net.rxbuf, big, 5) == 0);
    CHECK(memcmp(net.rxbuf + 5, big + 5, 10) == 0);
    while (next_seg(&s) == 1)
        EQ(s.len, 0);
    cseq += 15;
    ce_net_rx_drop(&net, 15);
    EQ(net.rx_n, 0);
    /* a full receive buffer closes the window; reading opens it with an update */
    for (i = 0; i < 3; i++) {
        send_tcp(40000, 29001, cseq, exp + 100u, 0x18, 1500, big, 512, 0, 0);
        cseq += 512;
        step(1);
    }
    EQ(net.rx_n, 1024);
    {
        int saw0 = 0;

        while (next_seg(&s) == 1)
            if (s.wnd == 0)
                saw0 = 1;
        CHECK(saw0);
    }
    ce_net_rx_drop(&net, 1024);
    step(1);
    EQ(next_seg(&s), 1);
    EQ(s.wnd, 1024);
}

/* the peer's window: an old (reordered) ACK must not change it, and a window update that
   was lost is asked for by a probe */
static void net_window(void)
{
    unsigned char data[200];
    seg s;
    p_u32 dseq, cseq = 7000, i, probes = 0;

    reset_world();
    dseq = connect_client(cseq);
    cseq++;                                      /* the client's next sequence number */
    for (i = 0; i < sizeof(data); i++)
        data[i] = (unsigned char)i;
    EQ(ce_net_write(&net, data, 100), 100);
    step(1);
    EQ(next_seg(&s), 1);
    EQ(s.len, 100);
    /* the client takes it all and closes its window */
    send_tcp(40000, 29001, cseq, dseq + 100u, 0x10, 0, 0, 0, 0, 0);
    step(1);
    EQ(net.peer_wnd, 0);
    EQ(ce_net_write(&net, data + 100, 100), 100);
    step(1);
    EQ(next_seg(&s), 0);                         /* nothing goes out into a closed window */
    /* an older ACK of the same data, with a window, arrives late: ignored */
    send_tcp(40000, 29001, cseq - 1u, dseq + 100u, 0x10, 1500, 0, 0, 0, 0);
    step(1);
    EQ(net.peer_wnd, 0);
    EQ(next_seg(&s), 0);
    /* the update that would open it is lost: the device asks, with growing gaps */
    for (i = 0; i < 6000u; i += 100u) {
        step(100);
        while (next_seg(&s) == 1) {
            EQ(s.len, 0);
            EQ(s.seq, dseq + 100u - 1u);         /* one back, like a keep-alive: the peer must answer */
            probes++;
        }
    }
    CHECK(probes >= 2u && probes <= 5u);
    /* the answer carries the window: the data goes */
    send_tcp(40000, 29001, cseq, dseq + 100u, 0x10, 1500, 0, 0, 0, 0);
    step(1);
    EQ(net.peer_wnd, 1500);
    EQ(next_seg(&s), 1);
    EQ(s.len, 100);
    EQ(s.seq, dseq + 100u);
    t_mix_u32(probes);
}

static void net_close(void)
{
    seg s;
    p_u32 dseq, cseq = 5000;
    int n;

    reset_world();
    dseq = connect_client(cseq);
    cseq++;
    /* the client closes: we ack and close too */
    send_tcp(40000, 29001, cseq, dseq, 0x11, 1500, 0, 0, 0, 0);
    cseq++;
    step(1);
    EQ(next_seg(&s), 1);
    CHECK((s.flags & 0x01) != 0);                  /* FIN with the ACK of the client's FIN */
    EQ(s.ack, cseq);
    EQ(f_tail - f_head, 0);
    send_tcp(40000, 29001, cseq, dseq + 1u, 0x10, 1500, 0, 0, 0, 0);
    step(1);
    EQ(net.state, CE_NET_LISTEN);
    /* the same client connects again at once */
    dseq = connect_client(9000);
    CHECK(net.n_conn == 2u);
    /* a second client while this one is connected is refused */
    send_tcp(40010, 29001, 1, 0, 0x02, 1000, 0, 0, 1, 0);
    step(1);
    EQ(next_seg(&s), 1);
    EQ(s.flags, 0x14);
    EQ(s.dport, 40010);
    EQ(net.state, CE_NET_ESTAB);
    /* we close first (ce_net_close): FIN, the client acks, then its FIN */
    ce_net_close(&net);
    step(1);
    EQ(next_seg(&s), 1);
    EQ(s.flags & 0x01, 1);
    EQ(s.seq, dseq);
    send_tcp(40000, 29001, 9001, dseq + 1u, 0x11, 1500, 0, 0, 0, 0);
    step(1);
    n = 0;
    while (next_seg(&s) == 1)
        n++;
    CHECK(n >= 1);
    EQ(net.state, CE_NET_LISTEN);
    /* the client vanishes: keep-alive probes at 5, 6 and 7 s, then a reset at 8 s */
    (void)connect_client(20000);
    f_head = f_tail;
    step(4900);
    EQ(f_tail - f_head, 0);
    step(200);
    EQ(next_seg(&s), 1);
    EQ(s.len, 0);
    CHECK(s.flags == 0x10);
    step(1000);
    EQ(next_seg(&s), 1);
    step(1000);
    EQ(next_seg(&s), 1);
    EQ(net.state, CE_NET_ESTAB);
    step(1000);
    EQ(next_seg(&s), 1);
    EQ(s.flags & 0x04, 4);
    EQ(net.state, CE_NET_LISTEN);
    /* a client that never completes the handshake is dropped; a reset ends a connection */
    send_tcp(40000, 29001, 1, 0, 0x02, 1000, 0, 0, 1, 0);
    step(1);
    EQ(net.state, CE_NET_SYN_RCVD);
    step(3100);
    f_head = f_tail;
    EQ(net.state, CE_NET_LISTEN);
    dseq = connect_client(30000);
    send_tcp(40000, 29001, 30001, dseq, 0x14, 0, 0, 0, 0, 0);
    step(1);
    EQ(net.state, CE_NET_LISTEN);
    t_mix_u32(net.n_tx);
    t_mix_u32(net.n_rx);
}

/* ce_tslink on a scripted connection (what ce_net and ce_winc share), the two rules a TCP client
   needs: a client that leaves in the middle of a long answer takes the rest of it with it, and a
   client that stops reading loses its answer after CE_TS_STALL_MS without holding up the link */
typedef struct fconn {
    const unsigned char *in;
    size_t in_n;
    unsigned char out[2048];
    size_t out_n;
    size_t room;               /* the most out_n may reach: the client stops reading there */
} fconn;

static size_t fc_peek(void *conn, const unsigned char **p)
{
    fconn *c = (fconn *)conn;

    *p = c->in;
    return c->in_n;
}

static void fc_drop(void *conn, size_t n)
{
    fconn *c = (fconn *)conn;

    c->in += n;
    c->in_n -= n;
}

static size_t fc_write(void *conn, const unsigned char *p, size_t n)
{
    fconn *c = (fconn *)conn;
    size_t k = c->room - c->out_n;

    if (k > 100u)
        k = 100u;                  /* a TCP segment's worth at a time */
    if (k > n)
        k = n;
    memcpy(c->out + c->out_n, p, k);
    c->out_n += k;
    return k;
}

static void net_tslink(void)
{
    static ce_ts ts;
    static fconn c1, c2;
    static const ce_tslink_io io = { fc_peek, fc_drop, fc_write };
    ce_tslink l;
    ce_ts_hooks h;
    unsigned char cmd[1], fa[16], ff[16];
    size_t na, nf;
    p_u32 ms = 1000;
    int i;

    memset(&h, 0, sizeof(h));
    h.page_size[0] = sizeof(page);
    h.page_read = net_prd;
    h.page_write = net_pwr;
    h.signature = "cefi test";
    h.och = och;
    h.och_size = 1100;
    ce_ts_init(&ts, &h);
    memset(&l, 0, sizeof(l));
    cmd[0] = 'A';
    ts_cmd(cmd, 1, fa, &na);
    cmd[0] = 'F';
    ts_cmd(cmd, 1, ff, &nf);

    /* client 1 asks for every output channel (1100 bytes: five pieces) and leaves after 600 */
    memset(&c1, 0, sizeof(c1));
    c1.in = fa;
    c1.in_n = na;
    c1.room = 600;
    for (i = 0; i < 20; i++)
        ce_tslink_service(&l, &ts, &io, &c1, 1, 1ul, ms++);
    EQ(c1.out_n, 600);
    EQ(c1.in_n, 0);
    EQ(ce_rd16be(c1.out), 1 + 1100);
    CHECK(ce_ts_more(&ts));
    /* client 2: the next connection asks for the protocol version and gets exactly its answer */
    memset(&c2, 0, sizeof(c2));
    c2.in = ff;
    c2.in_n = nf;
    c2.room = sizeof(c2.out);
    for (i = 0; i < 20; i++)
        ce_tslink_service(&l, &ts, &io, &c2, 1, 2ul, ms++);
    EQ(c2.out_n, 2 + 1 + 3 + 4);
    EQ(ce_rd16be(c2.out), 1 + 3);
    EQ(c2.out[2], CE_TS_OK);
    CHECK(memcmp(c2.out + 3, "001", 3) == 0);
    EQ(p_load_u32be(c2.out + 6), ce_crc32(0, c2.out + 2, 4));
    t_mix(c2.out, c2.out_n);

    /* a client that stops reading in the middle of 'A': after 1 s the rest is given up, the link
       is free (nothing more is made), and a new request on the same connection is answered once
       the client reads again */
    memset(&c1, 0, sizeof(c1));
    c1.in = fa;
    c1.in_n = na;
    c1.room = 300;
    for (i = 0; i < 900; i++)
        ce_tslink_service(&l, &ts, &io, &c1, 1, 3ul, ms++);
    EQ(c1.out_n, 300);
    CHECK(ce_ts_more(&ts));             /* 0.9 s: still waiting for the client */
    for (i = 0; i < 200; i++)
        ce_tslink_service(&l, &ts, &io, &c1, 1, 3ul, ms++);
    EQ(c1.out_n, 300);
    CHECK(!ce_ts_more(&ts));            /* given up: the rest of the answer is not made */
    EQ(ts.st.err_other, 1);
    c1.in = ff;
    c1.in_n = nf;
    c1.room = sizeof(c1.out);
    for (i = 0; i < 20; i++)
        ce_tslink_service(&l, &ts, &io, &c1, 1, 3ul, ms++);
    /* the piece already in tx (taken before the stall) goes out, then the answer to 'F' */
    CHECK(c1.out_n >= 300u + 10u);
    EQ(ce_rd16be(c1.out + c1.out_n - 10), 1 + 3);
    CHECK(memcmp(c1.out + c1.out_n - 7, "001", 3) == 0);
    EQ(ts.txn, 0);
    CHECK(!ce_ts_more(&ts));

    /* a slow client is not a stalled one: 10 bytes every 50 ms takes about 6 s for the 1100 bytes,
       and every byte arrives */
    memset(&c1, 0, sizeof(c1));
    c1.in = fa;
    c1.in_n = na;
    c1.room = 0;
    for (i = 0; i < 8000 && c1.out_n < 2u + 1u + 1100u + 4u; i++) {
        if (i % 50 == 0)
            c1.room = c1.out_n + 10u;
        ce_tslink_service(&l, &ts, &io, &c1, 1, 4ul, ms++);
    }
    EQ(c1.out_n, 2 + 1 + 1100 + 4);
    EQ(p_load_u32be(c1.out + 3 + 1100), ce_crc32(0, c1.out + 2, 1 + 1100));
    EQ(c1.out[3 + 1099], (unsigned char)1099);
    t_mix_u32((p_u32)i);
}

void test_net(void)
{
    net_basic();
    net_ts();
    net_flow();
    net_window();
    net_close();
    net_tslink();
}
