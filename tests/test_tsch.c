/* test_tsch.c - TunerStudio channels on byte streams (ce_tsch, ce_ring): two channels on
 * one tune, framing and CRC errors on one not touching the other, the ring buffer and DMA
 * drain wrapping, partial transmits, and the Bluetooth setup running over a UART channel.
 * rusEFI has no unit test for its UART channels (they need ChibiOS drivers); the DMA drain
 * of connector_uart_dma.cpp is checked here against a simulated circular DMA buffer.
 * test_nobaud translates rusEFI's unit_tests/tests/test_bluetooth.cpp
 * (bluetooth.findBaudIndexRestoresConsoleSpeedWhenNoModuleResponds) through a channel. */
#include <string.h>
#include "t.h"
#include "ce_tsch.h"
#include "ce_cfg.h"
#include "p_util.h"

#define PAGE 512

static unsigned char page[PAGE];
static int n_changed;

static void h_och(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    size_t i;

    (void)ctx;
    for (i = 0; i < n; i++)
        buf[i] = (unsigned char)(off + i);
}

static void h_read(void *ctx, int pg, size_t off, unsigned char *out, size_t n)
{
    (void)ctx;
    (void)pg;
    memcpy(out, page + off, n);
}

static int h_write(void *ctx, int pg, size_t off, const unsigned char *in, size_t n)
{
    (void)ctx;
    (void)pg;
    memcpy(page + off, in, n);
    n_changed++;
    return CE_TS_OK;
}

static void hooks(ce_ts_hooks *h)
{
    memset(h, 0, sizeof(*h));
    h->page_size[0] = PAGE;
    h->page_read = h_read;
    h->page_write = h_write;
    h->signature = "cefi uart";
    h->och = h_och;
}

/* a simulated UART transmitter: takes at most `per_call` bytes per write; with `module`
   set it is an AT module on the other end instead, answering "+OK" at its own speed */
typedef struct sim {
    unsigned char out[1024];
    size_t out_n;
    size_t per_call;
    p_u32 baud;
    int bauds;
    p_u32 baud_log[16];         /* every set_baud call, in order (the first 16) */
    struct ce_tsch *ch;
    int module;
    p_u32 module_baud;
    char line[64];
    size_t line_n;
    char log[1024];
} sim;

static size_t s_write(void *ctx, const unsigned char *p, size_t n)
{
    sim *s = (sim *)ctx;
    size_t k = n < s->per_call ? n : s->per_call;
    size_t i;

    if (s->module) {
        for (i = 0; i < k; i++) {
            if (s->line_n < sizeof(s->line) - 1u)
                s->line[s->line_n++] = (char)p[i];
            if (p[i] == '\n') {
                s->line[s->line_n] = '\0';
                if (strlen(s->log) + s->line_n + 1u < sizeof(s->log))
                    strcat(s->log, s->line);
                if (s->baud == s->module_baud)
                    (void)ce_tsch_rx_put(s->ch, (const unsigned char *)"+OK\r\n", 5u);
                s->line_n = 0;
            }
        }
        return k;
    }
    if (s->out_n + k > sizeof(s->out))
        k = sizeof(s->out) - s->out_n;
    memcpy(s->out + s->out_n, p, k);
    s->out_n += k;
    return k;
}

static void s_baud(void *ctx, p_u32 baud)
{
    sim *s = (sim *)ctx;

    s->baud = baud;
    if (s->bauds < 16)
        s->baud_log[s->bauds] = baud;
    s->bauds++;
}

static size_t frame(unsigned char *buf, const unsigned char *cmd, size_t n)
{
    ce_wr16be(buf, (p_u32)n);
    memcpy(buf + 2, cmd, n);
    p_store_u32be(buf + 2 + n, ce_crc32(0, cmd, n));
    return n + 6u;
}

/* the first response frame in s->out: returns its status byte (-1: none or bad CRC); the
   payload after the status goes to pl, its length to *pln; the frame is removed */
static int take(sim *s, unsigned char *pl, size_t *pln)
{
    size_t len;
    int st;

    if (s->out_n < 7u)
        return -1;
    len = (size_t)ce_rd16be(s->out);
    if (len + 6u > s->out_n || p_load_u32be(s->out + 2 + len) != ce_crc32(0, s->out + 2, len))
        return -1;
    st = s->out[2];
    if (pl)
        memcpy(pl, s->out + 3, len - 1u);
    if (pln)
        *pln = len - 1u;
    memmove(s->out, s->out + len + 6u, s->out_n - (len + 6u));
    s->out_n -= len + 6u;
    return st;
}

static void setup_one(ce_tsch *a, sim *sa)
{
    ce_ts_hooks h;
    ce_tsch_io io;

    hooks(&h);
    memset(sa, 0, sizeof(*sa));
    sa->per_call = 1000u;
    sa->ch = a;
    io.write = s_write;
    io.busy = 0;
    io.log = 0;
    io.set_baud = s_baud;
    io.ctx = sa;
    ce_tsch_init(a, &h, &io);
}

static void feed(ce_tsch *c, const unsigned char *p, size_t n)
{
    EQ(ce_tsch_rx_put(c, p, n), n);
}

static void test_two_channels(void)
{
    static ce_tsch a, b;
    static sim sa, sb;
    unsigned char fa[64], fb[64], cmd[16], pl[300], junk[6];
    size_t na, nb, i, pln;
    p_u32 ms = 10;

    setup_one(&a, &sa);
    setup_one(&b, &sb);
    memset(page, 0, sizeof(page));
    page[40] = 0x5a;
    cmd[0] = 'Q';
    na = frame(fa, cmd, 1);
    cmd[0] = 'R';
    ce_wr16le(cmd + 1, 0);
    ce_wr16le(cmd + 3, 40);
    ce_wr16le(cmd + 5, 2);
    nb = frame(fb, cmd, 7);
    /* the two requests arrive a byte at a time, interleaved */
    for (i = 0; i < (na > nb ? na : nb); i++) {
        if (i < na)
            feed(&a, fa + i, 1);
        if (i < nb)
            feed(&b, fb + i, 1);
        (void)ce_tsch_service(&a, ms);
        (void)ce_tsch_service(&b, ms);
        ms++;
    }
    EQ(take(&sa, pl, &pln), CE_TS_OK);
    CHECK(pln == 9u && memcmp(pl, "cefi uart", 9) == 0);
    EQ(take(&sb, pl, &pln), CE_TS_OK);
    CHECK(pln == 2u && pl[0] == 0x5a && pl[1] == 0);
    EQ(sa.out_n, 0);
    EQ(sb.out_n, 0);

    /* a CRC error on A while B is half way through a frame: B is not disturbed */
    cmd[0] = 'Q';
    na = frame(fa, cmd, 1);
    fa[na - 1] ^= 0x40u;
    cmd[0] = 'R';
    ce_wr16le(cmd + 1, 0);
    ce_wr16le(cmd + 3, 40);
    ce_wr16le(cmd + 5, 1);
    nb = frame(fb, cmd, 7);
    feed(&b, fb, 5);
    (void)ce_tsch_service(&b, ms);
    feed(&a, fa, na);
    (void)ce_tsch_service(&a, ms);
    (void)ce_tsch_service(&b, ms);
    EQ(take(&sa, 0, 0), CE_TS_CRC_ERR);
    EQ(a.ts.crc_errors, 1);
    EQ(b.ts.crc_errors, 0);
    EQ(sb.out_n, 0);
    feed(&b, fb + 5, nb - 5u);
    (void)ce_tsch_service(&b, ms);
    EQ(take(&sb, pl, &pln), CE_TS_OK);
    CHECK(pln == 1u && pl[0] == 0x5a);
    /* A carries on: the next good frame works */
    cmd[0] = 'F';
    na = frame(fa, cmd, 1);
    feed(&a, fa, na);
    (void)ce_tsch_service(&a, ms);
    EQ(take(&sa, pl, &pln), CE_TS_OK);
    CHECK(pln == 3u && memcmp(pl, "001", 3) == 0);

    /* an impossible length on A is skipped; B answers meanwhile */
    junk[0] = 0x01; junk[1] = 0xff; junk[2] = 0; junk[3] = 0; junk[4] = 0; junk[5] = 0;
    feed(&a, junk, 6);
    cmd[0] = 'Q';
    na = frame(fa, cmd, 1);
    feed(&b, fa, na);
    (void)ce_tsch_service(&a, ms);
    (void)ce_tsch_service(&b, ms);
    EQ(take(&sb, pl, &pln), CE_TS_OK);
    CHECK(pln == 9u);
    /* A: the junk drew the one error rusEFI sends for a length out of range while the link was
       in sync, and nothing more; what is left is one 0x00 byte waiting for the second byte of
       a length (the 200 ms timeout below clears it) */
    EQ(take(&sa, 0, 0), CE_TS_OVERRUN);
    EQ(sa.out_n, 0);
    EQ(a.ts.rxn, 1);
    EQ(ce_ring_count(&a.rx), 0);

    /* a half frame on A is dropped after 200 ms of silence and the channel recovers */
    ms += 300u;
    (void)ce_tsch_service(&a, ms);
    sa.out_n = 0;
    feed(&a, fa, 3);
    (void)ce_tsch_service(&a, ms);
    EQ(a.ts.rxn, 3);
    ms += 250u;
    (void)ce_tsch_service(&a, ms);
    EQ(a.ts.rxn, 0);
    feed(&a, fa, na);
    (void)ce_tsch_service(&a, ms);
    EQ(take(&sa, pl, &pln), CE_TS_OK);

    /* a write to the tune on one channel is seen by the other */
    cmd[0] = 'C';
    ce_wr16le(cmd + 1, 0);
    ce_wr16le(cmd + 3, 7);
    ce_wr16le(cmd + 5, 1);
    cmd[7] = 0x77;
    na = frame(fa, cmd, 8);
    feed(&a, fa, na);
    (void)ce_tsch_service(&a, ms);
    EQ(take(&sa, 0, 0), CE_TS_OK);
    cmd[0] = 'R';
    nb = frame(fb, cmd, 7);
    feed(&b, fb, nb);
    (void)ce_tsch_service(&b, ms);
    EQ(take(&sb, pl, &pln), CE_TS_OK);
    CHECK(pln == 1u && pl[0] == 0x77);
    EQ(n_changed, 1);
}

static void test_partial_tx(void)
{
    static ce_tsch a;
    static sim sa;
    unsigned char f[64], cmd[16], pl[300];
    size_t n, pln;
    p_u32 ms = 5;
    int i;

    setup_one(&a, &sa);
    sa.per_call = 7u;                   /* the transmitter takes 7 bytes at a time */
    cmd[0] = 'O';
    ce_wr16le(cmd + 1, 10);
    ce_wr16le(cmd + 3, 100);
    n = frame(f, cmd, 5);
    feed(&a, f, n);
    cmd[0] = 'Q';
    n = frame(f, cmd, 1);
    feed(&a, f, n);                     /* a second request queued behind the first */
    for (i = 0; i < 100; i++) {
        (void)ce_tsch_service(&a, ms);
        ms++;
    }
    EQ(take(&sa, pl, &pln), CE_TS_OK);
    CHECK(pln == 100u && pl[0] == 10 && pl[99] == 109);
    EQ(take(&sa, pl, &pln), CE_TS_OK);
    CHECK(pln == 9u);
    EQ(a.bytes_out, 107 + 16);
    /* a transmitter that is busy (takes nothing) holds the response, the input waits */
    sa.per_call = 0;
    cmd[0] = 'Q';
    n = frame(f, cmd, 1);
    feed(&a, f, n);
    feed(&a, f, n);
    (void)ce_tsch_service(&a, ms);
    ms++;
    EQ(a.ts.txn, 16);
    EQ(a.ts.rxn, n);                  /* the second request waits in the protocol buffer */
    sa.per_call = 4u;
    for (i = 0; i < 20; i++) {
        (void)ce_tsch_service(&a, ms);
        ms++;
    }
    EQ(take(&sa, 0, 0), CE_TS_OK);
    EQ(take(&sa, 0, 0), CE_TS_OK);
    EQ(ce_ring_count(&a.rx), 0);
}

static void test_ring(void)
{
    ce_ring r;
    unsigned char buf[16], in[40], out[40];
    const unsigned char *p;
    size_t i, n;

    ce_ring_init(&r, buf, 20u);          /* rounds down to 16 */
    EQ(r.size, 16);
    for (i = 0; i < 40; i++)
        in[i] = (unsigned char)(i + 1u);
    EQ(ce_ring_put(&r, in, 12), 12);
    EQ(ce_ring_count(&r), 12);
    ce_ring_drop(&r, 10);
    EQ(ce_ring_put(&r, in + 12, 10), 10);     /* wraps: 2 + 10 in the ring, head at 22 */
    EQ(ce_ring_count(&r), 12);
    n = ce_ring_peek(&r, &p);                 /* the first run ends at the buffer end */
    EQ(n, 6);
    CHECK(p[0] == 11 && p[5] == 16);
    ce_ring_drop(&r, n);
    n = ce_ring_peek(&r, &p);
    EQ(n, 6);
    CHECK(p[0] == 17 && p[5] == 22);
    ce_ring_drop(&r, 6);
    EQ(ce_ring_peek(&r, &p), 0);
    EQ(ce_ring_getc(&r), -1);
    /* a full ring refuses and counts */
    EQ(ce_ring_put(&r, in, 20), 16);
    EQ(r.overflow, 4);
    EQ(ce_ring_getc(&r), 1);
    EQ(ce_ring_put(&r, in + 16, 3), 1);
    EQ(r.overflow, 6);
    for (i = 0; i < 16; i++)
        out[i] = (unsigned char)ce_ring_getc(&r);
    CHECK(out[0] == 2 && out[14] == 16 && out[15] == 17);
    /* the counters run over their range: wrap-around of head and tail */
    r.head = r.tail = (size_t)0 - (size_t)5;
    EQ(ce_ring_put(&r, in, 9), 9);
    n = ce_ring_peek(&r, &p);
    CHECK(n >= 1 && n <= 9);
    for (i = 0; i < 9; i++)
        out[i] = (unsigned char)ce_ring_getc(&r);
    CHECK(memcmp(out, in, 9) == 0);
    t_mix(out, 9);
}

/* a circular DMA buffer of 32 bytes written by a simulated DMA: `remaining` counts down
   and reloads, as NDTR does */
static void test_dma(void)
{
    static ce_ring r;
    static unsigned char rb[64];
    unsigned char dma[32], stream[200], got[200];
    size_t i, k, total = 0, sent = 0, rem;

    ce_ring_init(&r, rb, sizeof(rb));
    memset(dma, 0, sizeof(dma));
    for (i = 0; i < sizeof(stream); i++)
        stream[i] = (unsigned char)(i * 7u + 3u);
    /* the DMA writes bursts of 1..20 bytes; the driver drains after each */
    for (k = 0; sent < sizeof(stream); k++) {
        size_t burst = (k * 5u) % 20u + 1u;

        if (burst > sizeof(stream) - sent)
            burst = sizeof(stream) - sent;
        for (i = 0; i < burst; i++)
            dma[(sent + i) % 32u] = stream[sent + i];
        sent += burst;
        rem = 32u - (sent % 32u);                 /* NDTR: 32 right after a reload */
        (void)ce_ring_dma_sync(&r, dma, 32u, rem);
        while (ce_ring_count(&r) != 0u) {         /* the consumer takes what is there */
            const unsigned char *p;
            size_t n = ce_ring_peek(&r, &p);

            memcpy(got + total, p, n);
            total += n;
            ce_ring_drop(&r, n);
        }
    }
    EQ(total, sizeof(stream));
    CHECK(memcmp(got, stream, sizeof(stream)) == 0);
    EQ(r.overflow, 0);
    /* an idle sync adds nothing */
    EQ(ce_ring_dma_sync(&r, dma, 32u, 32u - (sent % 32u)), 0);
    /* a full ring: the DMA position is not consumed (as rusEFI), the bytes follow when
       there is room, and nothing is counted as lost */
    {
        unsigned char fill[64];

        memset(fill, 9, sizeof(fill));
        EQ(ce_ring_put(&r, fill, sizeof(fill)), sizeof(fill));
        dma[(sent) % 32u] = 0xAA;
        dma[(sent + 1u) % 32u] = 0xBB;
        sent += 2u;
        rem = 32u - (sent % 32u);
        EQ(ce_ring_dma_sync(&r, dma, 32u, rem), 0);
        EQ(r.overflow, 0);
        ce_ring_drop(&r, 10);
        EQ(ce_ring_dma_sync(&r, dma, 32u, rem), 2);
        for (i = 0; i < 54u; i++)
            (void)ce_ring_getc(&r);
        CHECK(ce_ring_count(&r) == 2u);
        EQ(ce_ring_getc(&r), 0xAA);
        EQ(ce_ring_getc(&r), 0xBB);
    }
    /* a transfer counter of 0 (reload pending) is position 0 */
    ce_ring_clear(&r);
    r.dma_pos = 30u;
    dma[30] = 1;
    dma[31] = 2;
    EQ(ce_ring_dma_sync(&r, dma, 32u, 0u), 2);
    /* a lap: more bytes than the DMA buffer holds between two drains overwrite the oldest
       unread ones; they are lost silently (as in rusEFI, where the interrupts make it
       rarer) - here 40 bytes into 32: the sync sees position 8 and copies 8 */
    ce_ring_clear(&r);
    r.dma_pos = 0u;
    r.overflow = 0u;
    for (i = 0; i < 40u; i++)
        dma[i % 32u] = (unsigned char)(100u + i);
    EQ(ce_ring_dma_sync(&r, dma, 32u, 32u - 8u), 8);
    EQ(ce_ring_getc(&r), 100 + 32);       /* the first byte of the new lap, bytes 0..7 were overwritten */
    t_mix(got, sizeof(got));
}

static void test_bluetooth(void)
{
    static ce_tsch a, b;
    static sim sa, sb;
    static ce_bt bt;
    unsigned char f[64], cmd[4], pl[32];
    size_t n, pln;
    p_u32 ms = 100;
    int r;

    setup_one(&a, &sa);
    setup_one(&b, &sb);
    ce_tsch_bt_attach(&b, &bt, 38400UL);
    sb.baud = 115200UL;
    sb.module_baud = 9600UL;
    r = ce_tsch_bt_request(&b, CE_BT_HC05, 38400UL, "cefi", "4321");
    EQ(r, CE_BT_REQ_OK);
    EQ(ce_tsch_bt_active(&b), 1);
    EQ(ce_tsch_bt_request(&b, CE_BT_HC05, 38400UL, "x", "1234"), CE_BT_REQ_BUSY);
    EQ(ce_tsch_bt_request(&b, CE_BT_HC05, 1234UL, "x", "1234"), CE_BT_REQ_BUSY);
    EQ(ce_tsch_bt_request(&a, CE_BT_HC05, 9600UL, "x", "1234"), CE_TSCH_BT_NONE);   /* no module on A */
    EQ(ce_tsch_bt_active(&a), 0);
    /* armed: TunerStudio still works on both channels */
    cmd[0] = 'Q';
    n = frame(f, cmd, 1);
    feed(&b, f, n);
    (void)ce_tsch_service(&b, ms);
    EQ(take(&sb, pl, &pln), CE_TS_OK);
    feed(&a, f, n);
    (void)ce_tsch_service(&a, ms);
    EQ(take(&sa, pl, &pln), CE_TS_OK);
    /* the link is quiet for a second: the setup starts; A carries on meanwhile */
    sb.module = 1;
    EQ(b.last_rx_ms, 100);
    for (; ms < 100u + CE_TSCH_SILENT; ms++) {
        (void)ce_tsch_service(&b, ms);
        if (ms == 100u + CE_TSCH_SILENT - 1u)
            EQ(ce_bt_running(&bt), 0);          /* 999 ms of silence: not yet */
        if (ms == 400u) {
            feed(&a, f, n);
            (void)ce_tsch_service(&a, ms);
            EQ(take(&sa, pl, &pln), CE_TS_OK);
        }
    }
    (void)ce_tsch_service(&b, ms);            /* ms = last byte + 1000 */
    CHECK(ce_bt_running(&bt));
    ms++;
    EQ(sb.baud, 115200UL);              /* first probe speed */
    for (; ms < 100u + 60000u && ce_tsch_bt_active(&b); ms++)
        (void)ce_tsch_service(&b, ms);
    EQ(ce_tsch_bt_active(&b), 0);
    EQ(bt.result, CE_BT_OK);
    CHECK(strstr(sb.log, "AT+NAME=cefi\r\n") != 0);
    CHECK(strstr(sb.log, "AT+PSWD=4321\r\n") != 0);
    CHECK(strstr(sb.log, "AT+UART=38400,0,0\r\n") != 0);
    /* the speeds: rusEFI's baudRates[] order, 115200 (no answer) then 9600 (the module's); as
       rusEFI the UART is not restarted after a successful setup (only after NOBAUD) */
    EQ(sb.bauds, 3);
    EQ(sb.baud_log[0], 115200UL);       /* setup start = first probe */
    EQ(sb.baud_log[1], 9600UL);         /* second probe: the module answers */
    EQ(sb.baud_log[2], 9600UL);         /* the script's own baud step at the working speed */
    t_mix((const unsigned char *)sb.log, strlen(sb.log));
    t_mix_u32(sb.baud);
    /* afterwards TunerStudio works on B again */
    sb.module = 0;
    feed(&b, f, n);
    (void)ce_tsch_service(&b, ms);
    EQ(take(&sb, pl, &pln), CE_TS_OK);
    CHECK(pln == 9u);
    /* a byte during the 3 s wait for a silent link cancels the setup */
    r = ce_tsch_bt_request(&b, CE_BT_HC05, 9600UL, "n", "0000");
    EQ(r, CE_BT_REQ_OK);
    ms += 2000u;
    (void)ce_tsch_service(&b, ms);
    ms += 1u;
    feed(&b, f, 1);
    (void)ce_tsch_service(&b, ms);
    EQ(ce_tsch_bt_active(&b), 0);
    EQ(bt.result, CE_BT_CANCELLED);
}

/* rusEFI test_bluetooth.cpp, bluetooth.findBaudIndexRestoresConsoleSpeedWhenNoModuleResponds:
   tunerStudioSerialSpeed = 250000 (not a probe rate), HC-05, nothing answers; rusEFI
   expects result 255 (here CE_BT_NOBAUD) and the last start at 250000. Through a channel
   (ce_tsch_bt_attach -> bt cfg -> set_baud -> io.set_baud); also the 7 probe speeds first.
   Checked against the real rusefi_test: same result and final speed. */
static void test_nobaud(void)
{
    static ce_tsch c;
    static sim s;
    static ce_bt bt;
    static const p_u32 probes[7] = { 115200UL, 9600UL, 38400UL, 2400UL, 4800UL, 19200UL, 57600UL };
    p_u32 ms = 5000;
    int i;

    setup_one(&c, &s);
    ce_tsch_bt_attach(&c, &bt, 250000UL);
    s.module = 1;                       /* an AT module that never answers: module_baud unreachable */
    s.module_baud = 1u;
    EQ(ce_tsch_bt_request(&c, CE_BT_HC05, 38400UL, "x", "1234"), CE_BT_REQ_OK);
    for (i = 0; i < 100000 && (ce_tsch_bt_active(&c) || i == 0); i++) {
        ms++;
        (void)ce_tsch_service(&c, ms);
    }
    EQ(ce_tsch_bt_active(&c), 0);
    EQ(bt.result, CE_BT_NOBAUD);
    EQ(s.bauds, 8);
    for (i = 0; i < 7; i++)
        EQ(s.baud_log[i], probes[i]);
    EQ(s.baud_log[7], 250000UL);
    EQ(s.baud, 250000UL);
    /* a channel whose speed is not set falls back to rusEFI's TS_DEFAULT_SPEED, 38400 */
    setup_one(&c, &s);
    ce_tsch_bt_attach(&c, &bt, 0UL);
    s.module = 1;
    s.module_baud = 1u;
    EQ(ce_tsch_bt_request(&c, CE_BT_HC05, 38400UL, "x", "1234"), CE_BT_REQ_OK);
    for (i = 0; i < 100000 && (ce_tsch_bt_active(&c) || i == 0); i++) {
        ms++;
        (void)ce_tsch_service(&c, ms);
    }
    EQ(bt.result, CE_BT_NOBAUD);
    EQ(s.baud, 38400UL);
    t_mix_u32(s.baud);
}

/* a maximum-size 'C' write (256 data bytes, a 269-byte frame) arriving through a circular
   DMA buffer of dma_size bytes, which the driver drains once per loop pass into the
   256-byte ring: a burst bigger than the ring must wait in the DMA buffer, not be lost */
static void big_frame(size_t dma_size, size_t piece)
{
    static ce_tsch c;
    static sim s;
    unsigned char dma[512], cmd[263], fr[269];
    size_t i, fn, sent = 0, wpos = 0, pass;
    p_u32 ms = 100;

    setup_one(&c, &s);
    memset(page, 0, sizeof(page));
    memset(dma, 0, sizeof(dma));
    cmd[0] = 'C';
    ce_wr16le(cmd + 1, 0);
    ce_wr16le(cmd + 3, 100);
    ce_wr16le(cmd + 5, 256);
    for (i = 0; i < 256u; i++)
        cmd[7 + i] = (unsigned char)(i * 3u + 1u);
    fn = frame(fr, cmd, 263);
    EQ(fn, 269);
    for (pass = 0; pass < 20u && sent < fn; pass++) {
        size_t k = fn - sent < piece ? fn - sent : piece;

        for (i = 0; i < k; i++)
            dma[(wpos + i) % dma_size] = fr[sent + i];
        wpos += k;
        sent += k;
        (void)ce_tsch_dma_sync(&c, dma, dma_size, dma_size - (wpos % dma_size));
        (void)ce_tsch_service(&c, ms++);
    }
    for (pass = 0; pass < 4u; pass++) {            /* the rest waiting in the DMA buffer */
        (void)ce_tsch_dma_sync(&c, dma, dma_size, dma_size - (wpos % dma_size));
        (void)ce_tsch_service(&c, ms++);
    }
    EQ(take(&s, 0, 0), CE_TS_OK);
    EQ(c.rx.overflow, 0);
    for (i = 0; i < 256u; i++)
        EQ(page[100 + i], (unsigned char)(i * 3u + 1u));
    EQ(page[99], 0);
    EQ(page[356], 0);
    t_mix(page + 100, 256u);
}

static void test_big_frame(void)
{
    big_frame(64u, 60u);       /* 60-byte DMA pieces synced one by one (a whole buffer between two syncs is a lap) */
    big_frame(512u, 269u);     /* the whole frame in one burst, 512-byte DMA buffer (tsuart.c) */
    big_frame(512u, 100u);
}

/* a second request after a setup that ended in CE_BT_NOBAUD reuses the channel's ce_bt (no
   ce_bt_init): it must still run, here against a module that is reachable the second time */
static void test_rerequest(void)
{
    static ce_tsch c;
    static sim s;
    static ce_bt bt;
    p_u32 ms = 5000;
    int i;

    setup_one(&c, &s);
    ce_tsch_bt_attach(&c, &bt, 38400UL);
    s.module = 1;
    s.module_baud = 1u;
    EQ(ce_tsch_bt_request(&c, CE_BT_HC05, 38400UL, "x", "1234"), CE_BT_REQ_OK);
    for (i = 0; i < 100000 && (ce_tsch_bt_active(&c) || i == 0); i++)
        (void)ce_tsch_service(&c, ms++);
    EQ(bt.result, CE_BT_NOBAUD);
    EQ(ce_tsch_bt_active(&c), 0);
    EQ(s.baud, 38400UL);
    /* the module is plugged in at 9600 now */
    s.module_baud = 9600UL;
    s.log[0] = '\0';
    EQ(ce_tsch_bt_request(&c, CE_BT_HC05, 38400UL, "x", "1234"), CE_BT_REQ_OK);
    EQ(ce_tsch_bt_active(&c), 1);
    ms += 2000u;
    for (i = 0; i < 100000 && (ce_tsch_bt_active(&c) || i == 0); i++)
        (void)ce_tsch_service(&c, ms++);
    EQ(ce_tsch_bt_active(&c), 0);
    EQ(bt.result, CE_BT_OK);
    CHECK(strstr(s.log, "AT") != 0);
    t_mix_u32(s.baud);
}

/* a DMA transmitter (tsuart.c): it takes a whole block, keeps the pointer and reads from it at
   its own pace; what comes out must be what was given, and a new block only fits when it is done */
typedef struct dma_tx {
    const unsigned char *p;
    size_t n, at;
    unsigned char out[3000];
    size_t out_n;
} dma_tx;

static size_t d_write(void *ctx, const unsigned char *p, size_t n)
{
    dma_tx *d = (dma_tx *)ctx;

    if (d->at < d->n)
        return 0;
    d->p = p;
    d->n = n;
    d->at = 0;
    return n;
}

static int d_busy(void *ctx)
{
    const dma_tx *d = (const dma_tx *)ctx;

    return d->at < d->n;
}

static void d_step(dma_tx *d, size_t k)
{
    while (k-- != 0u && d->at < d->n)
        d->out[d->out_n++] = d->p[d->at++];
}

static void test_dma_tx(void)
{
    static ce_tsch c;
    static dma_tx d;
    ce_ts_hooks h;
    ce_tsch_io io;
    unsigned char f[64], cmd[8];
    size_t n, at = 0, len;
    p_u32 ms = 10;
    int i, frames = 0;

    hooks(&h);
    memset(&d, 0, sizeof(d));
    memset(&io, 0, sizeof(io));
    io.ctx = &d;
    io.write = d_write;
    io.busy = d_busy;
    ce_tsch_init(&c, &h, &io);
    /* requests keep coming while the answers go out three bytes a pass */
    for (i = 0; i < 2000; i++) {
        if (i % 60 == 0 && i < 600) {
            cmd[0] = 'O';
            ce_wr16le(cmd + 1, (p_u32)(i / 60));
            ce_wr16le(cmd + 3, 100);
            n = frame(f, cmd, 5);
            feed(&c, f, n);
        }
        (void)ce_tsch_service(&c, ms++);
        if (d.at < d.n)
            CHECK(c.ts.txn != 0u);             /* the buffer is not free while it is read */
        d_step(&d, 3);
    }
    EQ(c.ts.txn, 0);
    EQ(c.txpos, 0);
    while (at + 7u <= d.out_n) {               /* ten whole answers, each the right bytes */
        len = (size_t)ce_rd16be(d.out + at);
        if (len != 101u)
            break;
        EQ(p_load_u32be(d.out + at + 2 + len), ce_crc32(0, d.out + at + 2, len));
        EQ(d.out[at + 3], (unsigned)frames);
        EQ(d.out[at + 2 + len - 1u], (unsigned)frames + 99u);
        at += len + 6u;
        frames++;
    }
    EQ(frames, 10);
    EQ(at, d.out_n);
    EQ(c.bytes_out, 1070);
    t_mix(d.out, d.out_n);
}

static void test_settings(void)
{
    static ce_cfg c;
    ce_tsch_cfg t;

    /* 16x oversampling, rounded: RM0090 table 136 has 45.5625, 22.8125 and 11.375 as the
       dividers of 42 MHz for 57600, 115200 and 230400 */
    EQ(ce_tsch_brr(42000000UL, 57600UL), 729);
    EQ(ce_tsch_brr(42000000UL, 115200UL), 365);
    EQ(ce_tsch_brr(42000000UL, 230400UL), 182);
    EQ(ce_tsch_brr(84000000UL, 38400UL), 2188);
    EQ(ce_tsch_brr(42000000UL, 1000000UL), 42);
    EQ(ce_tsch_brr(42000000UL, 9000000UL), 16);          /* the fastest there is */
    EQ(ce_tsch_brr(84000000UL, 1281UL), 65535);
    EQ(ce_tsch_brr(84000000UL, 1UL), 65535);             /* a speed BRR cannot hold */
    EQ(ce_tsch_brr(84000000UL, 0UL), 65535);
    /* the factory tune is rusEFI's: 115200, TS_DEFAULT_SPEED, C10 and C11 */
    ce_cfg_defaults(&c);
    ce_tsch_cfg_tune(&t, &c);
    EQ(t.console_speed, 115200UL);
    EQ(t.ts_speed, 38400UL);
    EQ(t.tx_pin, 1 + 16 * 2 + 10);
    EQ(t.rx_pin, 1 + 16 * 2 + 11);
    c.tunerStudioSerialSpeed = 250000UL;
    c.binarySerialTxPin = 0;
    ce_tsch_cfg_tune(&t, &c);
    EQ(t.ts_speed, 250000UL);
    EQ(t.tx_pin, 0);
}

void test_tsch(void)
{
    test_dma_tx();
    test_settings();
    test_two_channels();
    test_partial_tx();
    test_ring();
    test_dma();
    test_bluetooth();
    test_nobaud();
    test_big_frame();
    test_rerequest();
}
