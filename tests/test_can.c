/* test_can.c - the CAN core and diagnostics transport: the multi-bus layer (ce_cbus), ISO-TP
 * (ce_isotp), OBD-II (ce_obd2), CAN sensors (ce_cansens), CAN VSS (ce_canvss), UDS (ce_uds)
 * and the QC bench protocol (ce_cbench).
 * Expected frames are rusEFI's: unit_tests/tests/controllers/can/test_can_serial.cpp,
 * test_obd2.cpp, test_can_vss.cpp, test_uds.cpp, test_can_rx.cpp (CanListener); the values
 * rusEFI's tests leave to the code under test are computed by hand from obd2.cpp. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_cbus.h"
#include "ce_sens.h"
#include "ce_isotp.h"
#include "ce_obd2.h"
#include "ce_cansens.h"
#include "ce_canvss.h"
#include "ce_uds.h"
#include "ce_cbench.h"
#include "ce_fmath.h"
#include "ce_math.h"
#include "p_util.h"

/* the tune the libraries read in place: the factory tune, with the settings a test changes */
static ce_cfg tc;

static void tc_reset(void)
{
    ce_cfg_defaults(&tc);
}

static void mix_frame(const ce_can_frame *f)
{
    t_mix_u32(f->id);
    t_mix_u32((p_u32)((f->ext ? 0x100 : 0) | f->len));
    t_mix(f->d, 8);
}

static void mk(ce_can_frame *f, p_u32 id, int ext, int len, int b0, int b1, int b2, int b3,
               int b4, int b5, int b6, int b7)
{
    f->id = id;
    f->ext = ext;
    f->len = len;
    f->d[0] = (unsigned char)b0;
    f->d[1] = (unsigned char)b1;
    f->d[2] = (unsigned char)b2;
    f->d[3] = (unsigned char)b3;
    f->d[4] = (unsigned char)b4;
    f->d[5] = (unsigned char)b5;
    f->d[6] = (unsigned char)b6;
    f->d[7] = (unsigned char)b7;
}

static int frame_is(const ce_can_frame *f, p_u32 id, int ext, int b0, int b1, int b2, int b3,
                    int b4, int b5, int b6, int b7)
{
    mix_frame(f);
    return f->id == id && f->ext == ext && f->len == 8 && f->d[0] == b0 && f->d[1] == b1 &&
           f->d[2] == b2 && f->d[3] == b3 && f->d[4] == b4 && f->d[5] == b5 && f->d[6] == b6 &&
           f->d[7] == b7;
}

/* ================================================================ the bus layer */

static int seen_id, seen_bus, seen_n;
static void on_seen(void *user, int bus, const ce_can_frame *f, p_u32 now)
{
    (void)user;
    (void)now;
    seen_id = (int)f->id;
    seen_bus = bus;
    seen_n++;
}

static int req_log[8], req_n;
static void on_req(void *user, ce_cb *cb, p_u32 now)
{
    (void)cb;
    (void)now;
    if (req_n < 8)
        req_log[req_n++] = *(int *)user;
}

static void test_cbus(void)
{
    static ce_cb cb;
    ce_cb_frame o;
    ce_can_frame f;
    ce_cb_listener l;
    int i, nfl, k;
    unsigned fl;
    static const int bauds[] = { CE_CB_B33K, CE_CB_B50K, CE_CB_B83K, CE_CB_B100K, CE_CB_B125K,
                                 CE_CB_B250K, CE_CB_B500K, CE_CB_B666K, CE_CB_B1M };
    int idA = 1, idB = 2, idC = 3;

    tc_reset();
    EQ(tc.canBaudRate, CE_CB_B500K);                  /* the tune's defaults: 500 kbps, writing and reading on */
    EQ(CE_B(&tc, canWriteEnabled), 1);
    EQ(CE_B(&tc, canReadEnabled), 1);
    EQ(CE_B(&tc, can1ListenMode), 0);
    ce_cb_init(&cb, 2);
    ce_cb_configure(&cb, &tc);
    EQ(cb.nbuses, 2);
    EQ(cb.baud[0], CE_CB_B500K);
    tc.can2BaudRate = CE_CB_B100K;                    /* the rates come from the tune, an unknown one is 500 kbps */
    tc.can3BaudRate = 77;
    ce_cb_configure(&cb, &tc);
    EQ(cb.baud[1], CE_CB_B100K);
    EQ(cb.baud[2], CE_CB_B500K);
    tc.can2BaudRate = CE_CB_B500K;
    ce_cb_configure(&cb, &tc);

    /* baud: the bxCAN timing of rusEFI's table (42 MHz) gives the rate it names */
    EQ(ce_cb_btr_f4(CE_CB_B500K), 5UL | (10UL << 16) | (1UL << 20));
    EQ(ce_cb_btr_f4(CE_CB_B33K), 139UL | (6UL << 16));
    EQ(ce_cb_btr_f4(CE_CB_B666K), 2UL | (15UL << 16) | (3UL << 20));
    EQ(ce_cb_btr_f4(99), ce_cb_btr_f4(CE_CB_B500K));
    for (i = 0; i < 9; i++) {
        p_u32 b = ce_cb_btr_f4(bauds[i]);
        p_u32 q = 1u + ((b >> 16) & 15u) + 1u + ((b >> 20) & 7u) + 1u;
        p_u32 rate = 42000000UL / ((b & 0x3FFu) + 1u) / q;
        NEAR((long)rate, (long)ce_cb_bps(bauds[i]), (long)ce_cb_bps(bauds[i]) / 100L);
        t_mix_u32(b);
    }
    EQ(ce_cb_bps(42), 0);
    EQ(ce_cb_baud_from_bps(83333UL), CE_CB_B83K);
    EQ(ce_cb_baud_from_bps(666000UL), CE_CB_B666K);
    EQ(ce_cb_baud_from_bps(1000000UL), CE_CB_B1M);
    EQ(ce_cb_baud_from_bps(12345UL), -1);
    EQ(ce_cb_set_baud(&cb, 1, CE_CB_B250K), 1);
    EQ(cb.baud[1], CE_CB_B250K);
    EQ(ce_cb_set_baud(&cb, 2, CE_CB_B250K), 0);       /* only two buses in use */
    EQ(ce_cb_set_baud(&cb, 0, 9), 0);

    /* CanCycle::computeFlags and roundTxPeriodToCycle */
    EQ(ce_cb_cycle_flags(0), 0x1FF);
    EQ(ce_cb_cycle_flags(1), CE_CB_5MS);
    EQ(ce_cb_cycle_flags(2), CE_CB_5MS | CE_CB_10MS);
    EQ(ce_cb_cycle_flags(20), CE_CB_5MS | CE_CB_10MS | CE_CB_20MS | CE_CB_50MS | CE_CB_100MS);
    EQ(ce_cb_cycle_flags(50), CE_CB_5MS | CE_CB_10MS | CE_CB_50MS | CE_CB_250MS);
    EQ(ce_cb_round_interval(4), CE_CB_5MS);
    EQ(ce_cb_round_interval(10), CE_CB_10MS);
    EQ(ce_cb_round_interval(19), CE_CB_10MS);
    EQ(ce_cb_round_interval(20), CE_CB_20MS);
    EQ(ce_cb_round_interval(99), CE_CB_50MS);
    EQ(ce_cb_round_interval(100), CE_CB_100MS);
    EQ(ce_cb_round_interval(249), CE_CB_200MS);
    EQ(ce_cb_round_interval(250), CE_CB_250MS);
    EQ(ce_cb_round_interval(999), CE_CB_500MS);
    EQ(ce_cb_round_interval(1000), CE_CB_1000MS);

    /* the 200 Hz clock: one cycle per 5 ms, the full set at cycle 0 and again at cycle 200 */
    nfl = 0;
    for (k = 0; k < 210; k++) {
        fl = ce_cb_cycle(&cb, &tc, 1000u + 5u * (p_u32)k);
        if (k == 0 || k == 200)
            EQ(fl, 0x1FF);
        if (k == 1 || k == 201)
            EQ(fl, CE_CB_5MS);
        EQ(ce_cb_cycle(&cb, &tc, 1000u + 5u * (p_u32)k + 2u), 0);
        if (fl == 0x1FFu)
            nfl++;
    }
    EQ(nfl, 2);
    EQ(ce_cb_cycle(&cb, &tc, 1000u + 5u * 209u + 10000u) != 0u, 1);   /* a long pause: one cycle ... */
    EQ(ce_cb_cycle(&cb, &tc, 1000u + 5u * 209u + 10001u), 0);         /* ... not a burst */
    EQ(ce_cb_cycle(&cb, &tc, 1000u + 5u * 209u + 10005u) != 0u, 1);
    ce_cb_cycle_reset(&cb);

    /* TX queue: 32 deep per bus, dropped beyond, a bad bus refused, buses independent */
    mk(&f, 0x123, 0, 8, 1, 2, 3, 4, 5, 6, 7, 8);
    for (i = 0; i < CE_CB_TXQ; i++) {
        f.d[0] = (unsigned char)i;
        EQ(ce_cb_tx(&cb, 0, CE_CB_CAT_NBC, &f), 1);
    }
    EQ(ce_cb_tx(&cb, 0, CE_CB_CAT_NBC, &f), 0);
    EQ(cb.drops[0], 1);
    EQ(ce_cb_tx(&cb, 1, CE_CB_CAT_LUA, &f), 1);
    EQ(ce_cb_tx(&cb, 2, CE_CB_CAT_LUA, &f), 0);       /* bus 3 is not in use */
    EQ(ce_cb_tx(&cb, -1, CE_CB_CAT_LUA, &f), 0);
    EQ(ce_cb_pop(&cb, 1, &o), 1);
    EQ(o.bus, 1);
    EQ(o.cat, CE_CB_CAT_LUA);
    EQ(ce_cb_pop(&cb, 1, &o), 0);
    for (i = 0; i < CE_CB_TXQ; i++) {
        EQ(ce_cb_pop(&cb, 0, &o), 1);
        EQ(o.f.d[0], i);
    }
    EQ(ce_cb_pop(&cb, 0, &o), 0);
    ce_cb_tx_result(&cb, 0, 1);
    ce_cb_tx_result(&cb, 0, 0);
    EQ(cb.tx_ok[0], 1);
    EQ(cb.tx_err[0], 1);
    ce_cb_tx(&cb, 0, 0, &f);
    ce_cb_flush(&cb, 0);
    EQ(ce_cb_pop(&cb, 0, &o), 0);

    /* listeners: id match (CanListener::acceptFrame), bus mask, unlisten */
    l.id = 0x123;
    l.bus_mask = 0;
    l.decode = on_seen;
    l.request = NULL;
    l.req_delay_ms = 0;
    l.user = &seen_n;
    l.used = 0;
    EQ(ce_cb_listen(&cb, &l), 1);
    EQ(ce_cb_listen(&cb, &l), 1);                     /* the same listener twice is one */
    seen_n = 0;
    ce_cb_rx(&cb, &tc, 0, &f, 10);
    EQ(seen_n, 1);
    EQ(seen_id, 0x123);
    f.id = 0x456;
    ce_cb_rx(&cb, &tc, 0, &f, 10);
    EQ(seen_n, 1);                                    /* FrameNotAcceptedChecksId */
    l.id = 0x456;
    l.bus_mask = 2u;                                  /* bus 1 only */
    l.user = &seen_id;
    ce_cb_listen(&cb, &l);
    ce_cb_rx(&cb, &tc, 0, &f, 10);
    EQ(seen_n, 1);
    ce_cb_rx(&cb, &tc, 1, &f, 10);
    EQ(seen_n, 2);
    EQ(seen_bus, 1);
    EQ(cb.rx[0], 3);
    ce_cb_unlisten(&cb, &seen_id);
    ce_cb_rx(&cb, &tc, 1, &f, 10);
    EQ(seen_n, 2);
    for (i = 0; i < CE_CB_LISTENERS; i++) {           /* a full table refuses */
        l.id = (p_u32)(0x600 + i);
        l.user = &cb.cycle_started;
        ce_cb_listen(&cb, &l);
    }
    l.id = 0x7FF;
    EQ(ce_cb_listen(&cb, &l), 0);

    /* the request walk: a delay stops it and the next call resumes after it */
    ce_cb_init(&cb, 2);
    l.bus_mask = 0;
    l.decode = on_seen;
    l.request = on_req;
    /* rusEFI's registerCanListener() puts a listener at the head of its list: the walk asks the newest first, so C is
       registered first and A last for the order A, B, C */
    l.id = 3; l.user = &idC; l.req_delay_ms = 100; ce_cb_listen(&cb, &l);
    l.id = 2; l.user = &idB; l.req_delay_ms = 0;   ce_cb_listen(&cb, &l);
    l.id = 1; l.user = &idA; l.req_delay_ms = 300; ce_cb_listen(&cb, &l);
    req_n = 0;
    ce_cb_requests(&cb, 0);
    EQ(req_n, 1);                                     /* A, then its window is open */
    ce_cb_requests(&cb, 299);
    EQ(req_n, 1);
    ce_cb_requests(&cb, 300);
    EQ(req_n, 3);                                     /* B and C */
    EQ(req_log[1], 2);
    EQ(req_log[2], 3);
    ce_cb_requests(&cb, 399);
    EQ(req_n, 3);
    ce_cb_requests(&cb, 400);
    EQ(req_n, 3);                                     /* C was last: its resume slot is empty (rusEFI: the tail sentinel) */
    ce_cb_requests(&cb, 401);
    EQ(req_n, 4);                                     /* the walk starts again at A */
    EQ(req_log[3], 1);
}

/* ================================================================ ISO-TP */

/* drive a started send to its end: when the sender waits for flow control feed one */
static int drive(ce_isotp *it, ce_can_frame *out, int maxn, int block, int stmin, p_u32 *t)
{
    int cnt = 0, guard = 0;
    ce_can_frame fc, junk;
    while (ce_isotp_tx_busy(it) && guard++ < 2000 && cnt < maxn) {
        int n = ce_isotp_poll(it, *t, out + cnt, maxn - cnt);
        cnt += n;
        if (it->tx_state == 3 && cnt > 0) {
            mk(&fc, it->rx_id, 0, 8, 0x30, block, stmin, 0, 0, 0, 0, 0);
            ce_isotp_rx(it, &fc, *t, &junk);
        }
        *t += 1u;
    }
    return cnt;
}

static void test_isotp(void)
{
    static unsigned char txb[256], rxb[256], txb2[256], rxb2[256];
    ce_isotp a, b;
    ce_can_frame fr[24], fc, x;
    unsigned char big[125], got[100];
    unsigned char buf71[71];
    p_u32 t = 100;
    size_t len;
    int i, n;

    /* --- testCanSerial: 1 byte, padding 0 (state.paddingByte = 0), 10 / 10 ids */
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    a.pad = 0;
    ce_isotp_stream_add(&a, (const unsigned char *)"1", 1, t);
    EQ(a.fifo_n, 1);
    EQ(ce_isotp_stream_flush(&a, t), 1);
    n = drive(&a, fr, 24, 0, 0, &t);
    EQ(n, 1);
    CHECK(frame_is(&fr[0], 10, 0, 0x01, '1', 0, 0, 0, 0, 0, 0));

    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    ce_isotp_stream_add(&a, (const unsigned char *)"0123456", 7, t);
    EQ(a.fifo_n, 7);
    ce_isotp_stream_flush(&a, t);
    n = drive(&a, fr, 24, 0, 0, &t);
    EQ(n, 1);
    CHECK(frame_is(&fr[0], 10, 0, 7, '0', '1', '2', '3', '4', '5', '6'));
    /* ... fed back, read in pieces 1,1,1,1,1,1,1 and 3,4 */
    ce_isotp_init(&b, 0, 10, 10, txb2, sizeof(txb2), rxb2, sizeof(rxb2));
    EQ(ce_isotp_rx(&b, &fr[0], t, &fc), 0);
    EQ(ce_isotp_rx_ready(&b, &len), 1);
    EQ(len, 7);
    EQ(ce_isotp_read(&b, got, 3), 3);
    EQ(ce_isotp_read(&b, got + 3, 4), 4);
    CHECK(memcmp(got, "0123456", 7) == 0);
    EQ(ce_isotp_rx_ready(&b, &len), 0);

    /* 7 bytes added one at a time still make one frame */
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    for (i = 0; i < 7; i++)
        ce_isotp_stream_add(&a, (const unsigned char *)"0123456" + i, 1, t);
    ce_isotp_stream_flush(&a, t);
    n = drive(&a, fr, 24, 0, 0, &t);
    EQ(n, 1);
    CHECK(frame_is(&fr[0], 10, 0, 7, '0', '1', '2', '3', '4', '5', '6'));

    /* --- test2Frames */
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    a.pad = 0;
    ce_isotp_stream_add(&a, (const unsigned char *)"01234567", 8, t);
    EQ(a.fifo_n, 8);
    ce_isotp_stream_flush(&a, t);
    n = drive(&a, fr, 24, 0, 0, &t);
    EQ(n, 2);
    CHECK(frame_is(&fr[0], 10, 0, 0x10, 0x08, '0', '1', '2', '3', '4', '5'));
    CHECK(frame_is(&fr[1], 10, 0, 0x21, '6', '7', 0, 0, 0, 0, 0));
    /* the receiver reads 8 bytes back and answers the first frame with flow control */
    ce_isotp_init(&b, 0, 10, 10, txb2, sizeof(txb2), rxb2, sizeof(rxb2));
    b.pad = 0;
    EQ(ce_isotp_rx(&b, &fr[0], t, &fc), 1);
    CHECK(frame_is(&fc, 10, 0, 0x30, 0, 0, 0, 0, 0, 0, 0));
    EQ(ce_isotp_rx_ready(&b, &len), 0);
    EQ(ce_isotp_rx(&b, &fr[1], t, &fc), 0);
    EQ(ce_isotp_rx_ready(&b, &len), 1);
    EQ(len, 8);
    EQ(ce_isotp_read(&b, got, 8), 8);
    CHECK(memcmp(got, "01234567", 8) == 0);

    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    a.pad = 0;
    ce_isotp_stream_add(&a, (const unsigned char *)"0123456ABCDEFG", 14, t);
    ce_isotp_stream_flush(&a, t);
    n = drive(&a, fr, 24, 0, 0, &t);
    EQ(n, 3);
    CHECK(frame_is(&fr[0], 10, 0, 0x10, 0x0E, '0', '1', '2', '3', '4', '5'));
    CHECK(frame_is(&fr[1], 10, 0, 0x21, '6', 'A', 'B', 'C', 'D', 'E', 'F'));
    CHECK(frame_is(&fr[2], 10, 0, 0x22, 'G', 0, 0, 0, 0, 0, 0));

    /* --- testIrregularSplits: the same 14 bytes added as 3 + 11 and 10 + 4 */
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    a.pad = 0;
    ce_isotp_stream_add(&a, (const unsigned char *)"012", 3, t);
    ce_isotp_stream_add(&a, (const unsigned char *)"3456ABCDEFG", 11, t);
    EQ(a.fifo_n, 14);
    ce_isotp_stream_flush(&a, t);
    n = drive(&a, fr, 24, 0, 0, &t);
    EQ(n, 3);
    CHECK(frame_is(&fr[2], 10, 0, 0x22, 'G', 0, 0, 0, 0, 0, 0));

    /* --- testLongMessage: 26 bytes, default padding 0x0A */
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    ce_isotp_stream_add(&a, (const unsigned char *)"abcdefghijklmnopqrstuvwxyz", 26, t);
    ce_isotp_stream_flush(&a, t);
    n = drive(&a, fr, 24, 0, 0, &t);
    EQ(n, 4);
    CHECK(frame_is(&fr[0], 10, 0, 0x10, 0x1A, 'a', 'b', 'c', 'd', 'e', 'f'));
    CHECK(frame_is(&fr[1], 10, 0, 0x21, 'g', 'h', 'i', 'j', 'k', 'l', 'm'));
    CHECK(frame_is(&fr[2], 10, 0, 0x22, 'n', 'o', 'p', 'q', 'r', 's', 't'));
    CHECK(frame_is(&fr[3], 10, 0, 0x23, 'u', 'v', 'w', 'x', 'y', 'z', 0x0A));

    /* --- test64_7Message: 71 bytes, [0] = 1 and [70] = 4, 11 frames */
    memset(buf71, 0, sizeof(buf71));
    buf71[0] = 1;
    buf71[70] = 4;
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    EQ(ce_isotp_stream_add(&a, buf71, 71, t), 71);
    EQ(a.fifo_n, 71);
    ce_isotp_stream_flush(&a, t);
    n = drive(&a, fr, 24, 0, 0, &t);
    EQ(n, 11);
    CHECK(frame_is(&fr[0], 10, 0, 0x10, 0x47, 1, 0, 0, 0, 0, 0));
    CHECK(frame_is(&fr[1], 10, 0, 0x21, 0, 0, 0, 0, 0, 0, 0));
    CHECK(frame_is(&fr[9], 10, 0, 0x29, 0, 0, 0, 0, 0, 0, 0));
    CHECK(frame_is(&fr[10], 10, 0, 0x2A, 0, 4, 0x0A, 0x0A, 0x0A, 0x0A, 0x0A));
    /* and a receiver gets 71 bytes in reads of 64 + 7 */
    ce_isotp_init(&b, 0, 10, 10, txb2, sizeof(txb2), rxb2, sizeof(rxb2));
    for (i = 0; i < 11; i++)
        ce_isotp_rx(&b, &fr[i], t, &fc);
    EQ(ce_isotp_rx_ready(&b, &len), 1);
    EQ(len, 71);
    EQ(ce_isotp_read(&b, big, 64), 64);
    EQ(ce_isotp_rx_ready(&b, &len), 1);
    EQ(ce_isotp_read(&b, big + 64, 7), 7);
    CHECK(memcmp(big, buf71, 71) == 0);
    EQ(ce_isotp_rx_ready(&b, &len), 0);

    /* --- test3_64_4Message: "123" + 64 bytes + "abcd" added separately */
    memset(buf71, 0, sizeof(buf71));
    buf71[0] = 1;
    buf71[63] = 4;
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    ce_isotp_stream_add(&a, (const unsigned char *)"123", 3, t);
    ce_isotp_stream_add(&a, buf71, 64, t);
    ce_isotp_stream_add(&a, (const unsigned char *)"abcd", 4, t);
    EQ(a.fifo_n, 71);
    ce_isotp_stream_flush(&a, t);
    n = drive(&a, fr, 24, 0, 0, &t);
    EQ(n, 11);
    CHECK(frame_is(&fr[0], 10, 0, 0x10, 0x47, '1', '2', '3', 1, 0, 0));
    CHECK(frame_is(&fr[9], 10, 0, 0x29, 0, 0, 0, 0, 4, 'a', 'b'));
    CHECK(frame_is(&fr[10], 10, 0, 0x2A, 'c', 'd', 0x0A, 0x0A, 0x0A, 0x0A, 0x0A));

    /* a full FIFO goes out by itself: 76 bytes in one add */
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    memset(big, 0x55, sizeof(big));
    EQ(ce_isotp_stream_add(&a, big, 76, t), 76);
    EQ(a.fifo_n, 0);
    EQ(ce_isotp_tx_busy(&a), 1);
    EQ(ce_isotp_stream_add(&a, big, 80, t), 0u);            /* the next full FIFO waits for the sender */
    EQ(a.fifo_n, 0);
    drive(&a, fr, 24, 0, 0, &t);
    EQ(ce_isotp_stream_add(&a, big, 80, t), 80u);           /* 76 go out, 4 stay */
    EQ(a.fifo_n, 4);

    /* --- singleFrameLengthIsBoundedByDlc / PayloadSize: the length nibble 15 is cut to the frame */
    ce_isotp_init(&b, 0, 10, 10, txb2, sizeof(txb2), rxb2, sizeof(rxb2));
    mk(&x, 10, 0, 8, 0x0F, 1, 2, 3, 4, 5, 6, 7);
    ce_isotp_rx(&b, &x, t, &fc);
    EQ(ce_isotp_rx_ready(&b, &len), 1);
    EQ(len, 7);
    ce_isotp_rx_done(&b);
    x.len = 15;                                       /* DLC is 4 bits: it can claim more than 8 */
    ce_isotp_rx(&b, &x, t, &fc);
    EQ(ce_isotp_rx_ready(&b, &len), 1);
    EQ(len, 7);
    ce_isotp_rx_done(&b);

    /* --- MissingConsecutiveFrameRecovery: a wrong sequence number drops the message */
    mk(&x, 10, 0, 8, 0x10, 0x0A, 1, 2, 3, 4, 5, 6);
    EQ(ce_isotp_rx(&b, &x, t, &fc), 1);
    mk(&x, 10, 0, 5, 0x22, 7, 8, 9, 10, 0, 0, 0);
    EQ(ce_isotp_rx(&b, &x, t, &fc), 0);
    EQ(b.rx_err, CE_ISOTP_E_SEQ);
    EQ(b.rx_state, 0);
    EQ(b.rx_len, 0);
    mk(&x, 10, 0, 8, 0x02, 0x55, 0x66, 0, 0, 0, 0, 0);
    ce_isotp_rx(&b, &x, t, &fc);
    EQ(ce_isotp_rx_ready(&b, &len), 1);
    EQ(len, 2);
    EQ(b.rxbuf[0], 0x55);
    EQ(b.rxbuf[1], 0x66);
    /* a message that is ready and unread is not overwritten */
    mk(&x, 10, 0, 8, 0x01, 0x77, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&b, &x, t, &fc);
    EQ(b.n_drop, 1);
    EQ(b.rxbuf[0], 0x55);
    ce_isotp_rx_done(&b);
    /* the next consecutive frame must come within cr_ms */
    mk(&x, 10, 0, 8, 0x10, 0x0A, 1, 2, 3, 4, 5, 6);
    ce_isotp_rx(&b, &x, 5000, &fc);
    ce_isotp_rx_poll(&b, 5900);
    EQ(b.rx_state, 1);
    ce_isotp_rx_poll(&b, 6001);
    EQ(b.rx_state, 0);
    EQ(b.rx_err, CE_ISOTP_E_TIMEOUT);

    /* the pause of periodic traffic during a session */
    EQ(ce_isotp_paused(&b, 5000 + 9999), 1);     /* the last frame was at 5000 */
    EQ(ce_isotp_paused(&b, 5000 + 10001), 0);

    /* --- flow control (IsoTpFlowControl): ids 0x7e9 rx / 0x7e1 tx */
    ce_isotp_init(&a, 0, 0x7E9, 0x7E1, txb, sizeof(txb), rxb, sizeof(rxb));
    for (i = 0; i < 10; i++)
        big[i] = (unsigned char)(i + 1);
    EQ(ce_isotp_send(&a, big, 10, t), 10);
    EQ(ce_isotp_send(&a, big, 10, t), 0);             /* busy */
    n = ce_isotp_poll(&a, t, fr, 8);
    EQ(n, 1);
    CHECK(frame_is(&fr[0], 0x7E1, 0, 0x10, 0x0A, 1, 2, 3, 4, 5, 6));
    EQ(ce_isotp_poll(&a, t, fr, 8), 0);               /* waits for flow control */
    mk(&x, 0x7E9, 0, 8, 0x30, 0, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    n = ce_isotp_poll(&a, t, fr, 8);
    EQ(n, 1);
    CHECK(frame_is(&fr[0], 0x7E1, 0, 0x21, 7, 8, 9, 10, 0x0A, 0x0A, 0x0A));
    EQ(ce_isotp_tx_busy(&a), 0);
    EQ(ce_isotp_tx_error(&a), CE_ISOTP_E_NONE);

    /* a stale acknowledgement authorises nothing: it arrives with no message waiting */
    ce_isotp_rx(&a, &x, t, &fc);
    ce_isotp_send(&a, big, 10, t);
    ce_isotp_poll(&a, t, fr, 8);
    EQ(ce_isotp_poll(&a, t, fr, 8), 0);
    EQ(ce_isotp_tx_busy(&a), 1);
    /* the first flow control never comes: the message ends with no further frame */
    EQ(ce_isotp_poll(&a, t + 999u, fr, 8), 0);
    EQ(ce_isotp_tx_busy(&a), 1);
    EQ(ce_isotp_poll(&a, t + 1001u, fr, 8), 0);
    EQ(ce_isotp_tx_busy(&a), 0);
    EQ(ce_isotp_tx_error(&a), CE_ISOTP_E_NOFC);

    /* receiver abort stops after the first frame */
    ce_isotp_send(&a, big, 10, t);
    EQ(ce_isotp_poll(&a, t, fr, 8), 1);
    mk(&x, 0x7E9, 0, 8, 0x32, 0, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    EQ(ce_isotp_tx_error(&a), CE_ISOTP_E_ABORT);
    EQ(ce_isotp_poll(&a, t, fr, 8), 0);
    EQ(ce_isotp_tx_busy(&a), 0);

    /* wait, then continue: the message completes */
    ce_isotp_send(&a, big, 10, t);
    ce_isotp_poll(&a, t, fr, 8);
    mk(&x, 0x7E9, 0, 8, 0x31, 0, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    EQ(ce_isotp_poll(&a, t, fr, 8), 0);
    mk(&x, 0x7E9, 0, 8, 0x30, 0, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    EQ(ce_isotp_poll(&a, t, fr, 8), 1);
    EQ(ce_isotp_tx_error(&a), CE_ISOTP_E_NONE);
    /* more than three waits ends it */
    ce_isotp_send(&a, big, 10, t);
    ce_isotp_poll(&a, t, fr, 8);
    mk(&x, 0x7E9, 0, 8, 0x31, 0, 0, 0, 0, 0, 0, 0);
    for (i = 0; i < 4; i++)
        ce_isotp_rx(&a, &x, t, &fc);
    EQ(ce_isotp_tx_error(&a), CE_ISOTP_E_WAIT);
    EQ(ce_isotp_tx_busy(&a), 0);
    /* unknown flow status, short flow frame */
    ce_isotp_send(&a, big, 10, t);
    ce_isotp_poll(&a, t, fr, 8);
    mk(&x, 0x7E9, 0, 8, 0x35, 0, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    EQ(ce_isotp_tx_error(&a), CE_ISOTP_E_STATUS);

    /* --- IsoTpWrite.MultipleFlowControlBlocks: 125 bytes, blocks of 2, 1, then all */
    ce_isotp_init(&a, 0, 0x7E9, 0x7E1, txb, sizeof(txb), rxb, sizeof(rxb));
    a.pad = 0;
    for (i = 0; i < 125; i++)
        big[i] = (unsigned char)i;
    EQ(ce_isotp_send(&a, big, 125, t), 125);
    n = 0;
    {
        static const int blocks[3] = { 2, 1, 0 };
        int fcs = 0, guard = 0;
        while (ce_isotp_tx_busy(&a) && guard++ < 100) {
            n += ce_isotp_poll(&a, t, fr + n, 24 - n);
            if (a.tx_state == 3 && fcs < 3) {
                mk(&x, 0x7E9, 0, 8, 0x30, blocks[fcs++], 0, 0, 0, 0, 0, 0);
                ce_isotp_rx(&a, &x, t, &fc);
            }
        }
        EQ(fcs, 3);
    }
    EQ(n, 18);
    CHECK(frame_is(&fr[0], 0x7E1, 0, 0x10, 0x7D, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05));
    {
        int off = 6, byte;
        for (i = 1; i <= 17; i++) {              /* 17 consecutive frames: the sequence number rolls over */
            EQ(fr[i].d[0], 0x20 | (i & 0x0f));
            for (byte = 1; byte < 8; byte++)
                EQ(fr[i].d[byte], (unsigned char)(off++));
        }
    }
    /* and a receiver puts it back together */
    ce_isotp_init(&b, 0, 0x7E1, 0x7E9, txb2, sizeof(txb2), rxb2, sizeof(rxb2));
    for (i = 0; i < 18; i++)
        ce_isotp_rx(&b, &fr[i], t, &fc);
    EQ(ce_isotp_rx_ready(&b, &len), 1);
    EQ(len, 125);
    CHECK(memcmp(b.rxbuf, big, 125) == 0);

    /* --- HonorsMultipleReceiveBlocks: blocks of 8 with STmin 1 ms: 3 flow controls, 18 frames,
       and not two consecutive frames in the same millisecond */
    ce_isotp_init(&a, 0, 0x7E9, 0x7E1, txb, sizeof(txb), rxb, sizeof(rxb));
    memset(big, 0, sizeof(big));
    ce_isotp_send(&a, big, 125, t);
    {
        int fcs = 0, guard = 0, per_ms;
        n = 0;
        while (ce_isotp_tx_busy(&a) && guard++ < 400) {
            per_ms = ce_isotp_poll(&a, t, fr + n, 24 - n);
            if (a.tx_state == 2 || per_ms)
                EQ(per_ms <= 1, 1);
            n += per_ms;
            if (a.tx_state == 3 && fcs < 3) {
                mk(&x, 0x7E9, 0, 8, 0x30, 8, 1, 0, 0, 0, 0, 0);
                ce_isotp_rx(&a, &x, t, &fc);
                fcs++;
            }
            t++;
        }
        EQ(fcs, 3);
        EQ(n, 18);
    }

    /* --- ExactBlockDoesNotConsumeAnotherFlowControl / AbortAtBlockBoundary */
    ce_isotp_init(&a, 0, 0x7E9, 0x7E1, txb, sizeof(txb), rxb, sizeof(rxb));
    memset(big, 0, sizeof(big));
    ce_isotp_send(&a, big, 20, t);                    /* the first frame and exactly two consecutive */
    n = ce_isotp_poll(&a, t, fr, 8);
    mk(&x, 0x7E9, 0, 8, 0x30, 2, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    n += ce_isotp_poll(&a, t, fr + n, 8);
    EQ(n, 3);
    EQ(ce_isotp_tx_busy(&a), 0);                      /* complete: no flow control wanted */
    ce_isotp_send(&a, big, 21, t);                    /* one byte pending at the block boundary */
    n = ce_isotp_poll(&a, t, fr, 8);
    ce_isotp_rx(&a, &x, t, &fc);
    n += ce_isotp_poll(&a, t, fr + n, 8);
    EQ(n, 3);
    EQ(a.tx_state, 3);
    mk(&x, 0x7E9, 0, 8, 0x32, 2, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    EQ(ce_isotp_tx_error(&a), CE_ISOTP_E_ABORT);
    EQ(ce_isotp_poll(&a, t, fr, 8), 0);

    /* --- the vendor byte (isoHeaderByteIndex 1): our id's low byte first, ISO-TP bytes after */
    ce_isotp_init(&a, 0, 0x7E9, 0x7E1, txb, sizeof(txb), rxb, sizeof(rxb));
    a.hdr = 1;
    a.pad = 0;
    EQ(ce_isotp_send(&a, (const unsigned char *)"abcdefgh", 8, t), 8);
    n = ce_isotp_poll(&a, t, fr, 8);
    CHECK(frame_is(&fr[0], 0x7E1, 0, 0xE9, 0x10, 0x08, 'a', 'b', 'c', 'd', 'e'));
    mk(&x, 0x7E9, 0, 8, 0xE1, 0x30, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    n = ce_isotp_poll(&a, t, fr, 8);
    CHECK(frame_is(&fr[0], 0x7E1, 0, 0xE9, 0x21, 'f', 'g', 'h', 0, 0, 0));
    mk(&x, 0x7E9, 0, 8, 0x55, 0x01, 'x', 0, 0, 0, 0, 0);     /* from someone else: ignored */
    EQ(ce_isotp_rx(&a, &x, t, &fc), 0);
    EQ(ce_isotp_rx_ready(&a, &len), 0);
    mk(&x, 0x7E9, 0, 8, 0xE1, 0x01, 'x', 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    EQ(ce_isotp_rx_ready(&a, &len), 1);
    EQ(len, 1);

    /* ce_isotp_frame: a bad type builds nothing; a first frame of 4095 bytes */
    {
        ce_isotp_hdr h;
        h.type = 7;
        EQ(ce_isotp_frame(&a, &h, NULL, 0, &x), 0);
        a.hdr = 0;
        h.type = CE_ISOTP_FIRST;
        h.nbytes = 4095;
        EQ(ce_isotp_frame(&a, &h, big, 125, &x), 6);
        EQ(x.d[0], 0x1F);
        EQ(x.d[1], 0xFF);
    }
    EQ(ce_isotp_send(&a, big, 4096, t), 0);           /* longer than 12 bits */
    EQ(ce_isotp_send(&a, big, 0, t), 0);
    ce_isotp_reset(&a);
    EQ(ce_isotp_tx_busy(&a), 0);
}

/* TestCanStreamerState::test: parts added, nexp frames out (padding 0), the frames fed
   back, and read in the given chunks */
static void stream_case(const char **parts, int np, const unsigned char (*exp)[8], int nexp,
                        int fifo_left, const int *chunks, int nch)
{
    static unsigned char txb[256], rxb[256], txb2[256], rxb2[256];
    ce_isotp a, b;
    ce_can_frame fr[8], fc;
    unsigned char got[64], want[64];
    p_u32 t = 100;
    size_t len;
    int i, k, n, total = 0, rd = 0;

    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    a.pad = 0;
    for (i = 0; i < np; i++) {
        size_t l = strlen(parts[i]);
        memcpy(want + total, parts[i], l);
        total += (int)l;
        ce_isotp_stream_add(&a, (const unsigned char *)parts[i], l, t);
    }
    EQ(a.fifo_n, fifo_left);
    ce_isotp_stream_flush(&a, t);
    n = drive(&a, fr, 8, 0, 0, &t);
    EQ(n, nexp);
    for (i = 0; i < n && i < nexp; i++)
        CHECK(frame_is(&fr[i], 10, 0, exp[i][0], exp[i][1], exp[i][2], exp[i][3], exp[i][4],
                       exp[i][5], exp[i][6], exp[i][7]));
    ce_isotp_init(&b, 0, 10, 10, txb2, sizeof(txb2), rxb2, sizeof(rxb2));
    for (i = 0; i < n; i++)
        ce_isotp_rx(&b, &fr[i], t, &fc);
    EQ(ce_isotp_rx_ready(&b, &len), 1);
    EQ(len, total);
    for (k = 0; k < nch; k++) {
        EQ(ce_isotp_read(&b, got + rd, (size_t)chunks[k]), chunks[k]);
        rd += chunks[k];
    }
    EQ(rd, total);
    CHECK(memcmp(got, want, (size_t)total) == 0);
    EQ(ce_isotp_rx_ready(&b, &len), 0);
}

static void test_isotp2(void)
{
    static const unsigned char f7[1][8] = {{7, '0', '1', '2', '3', '4', '5', '6'}};
    static const unsigned char f11[2][8] = {{0x10, 0x0B, '0', '1', '2', '3', '4', '5'},
                                            {0x21, '6', '7', '8', '9', 'A', 0, 0}};
    static const unsigned char f14[3][8] = {{0x10, 0x0E, '0', '1', '2', '3', '4', '5'},
                                            {0x21, '6', 'A', 'B', 'C', 'D', 'E', 'F'},
                                            {0x22, 'G', 0, 0, 0, 0, 0, 0}};
    static const char *p7[1] = {"0123456"};
    static const char *p11[1] = {"0123456789A"};
    static const char *p14s[2] = {"0123456ABC", "DEFG"};
    static const char *p14i[2] = {"012", "3456ABCDEFG"};
    static const int c1[7] = {1, 1, 1, 1, 1, 1, 1};
    static const int c254[3] = {2, 5, 4};
    static const int c77[2] = {7, 7};
    static const int c14[1] = {14};
    static unsigned char txb[256], rxb[256];
    ce_isotp a;
    ce_can_frame fr[4], fc, x;
    static const unsigned char req[10] = {0x23, 0x44, 0xFF, 0xF8, 0x9B, 0xCD, 0, 0, 0, 2};
    unsigned char got[16];
    p_u32 t = 100;
    size_t len;
    int i, n, bs;

    stream_case(p7, 1, f7, 1, 7, c1, 7);         /* test1Frame: seven 1-byte reads */
    stream_case(p11, 1, f11, 2, 11, c254, 3);    /* test2Frames: 11 bytes read as 2, 5, 4 */
    stream_case(p14s, 2, f14, 3, 14, c14, 1);    /* testIrregularSplits: "0123456ABC" + "DEFG" */
    stream_case(p14i, 2, f14, 3, 14, c77, 2);    /* testIrregularSplits: 3 + 11, read as 7 + 7 */

    /* --- IsoTpWrite.DodgeReadAcceptsBlockSizeEight / UnlimitedBlockSize: ids 0x7E9 / 0x7E1,
       the flow control with BS 8 (or 0) lets the 10 byte request out in two frames. In cefi
       the flow control must arrive while the sender waits (a stale one authorises nothing,
       as in IsoTpFlowControl.StaleAcknowledgement...), so it is fed after the first frame. */
    for (bs = 8; bs >= 0; bs -= 8) {
        ce_isotp_init(&a, 0, 0x7E9, 0x7E1, txb, sizeof(txb), rxb, sizeof(rxb));
        a.pad = 0;
        EQ(ce_isotp_send(&a, req, 10, t), 10);
        n = ce_isotp_poll(&a, t, fr, 4);
        EQ(n, 1);
        CHECK(frame_is(&fr[0], 0x7E1, 0, 0x10, 0x0A, 0x23, 0x44, 0xFF, 0xF8, 0x9B, 0xCD));
        mk(&x, 0x7E9, 0, 8, 0x30, bs, 0, 0, 0, 0, 0, 0);
        ce_isotp_rx(&a, &x, t, &fc);
        n = ce_isotp_poll(&a, t + 1, fr, 4);
        EQ(n, 1);
        CHECK(frame_is(&fr[0], 0x7E1, 0, 0x21, 0, 0, 0, 2, 0, 0, 0));
        EQ(ce_isotp_tx_busy(&a), 0);
        EQ(ce_isotp_tx_error(&a), CE_ISOTP_E_NONE);
        EQ(ce_isotp_rx_ready(&a, &len), 0);      /* the flow control was consumed */
    }

    /* --- IsoTpFlowControl.WaitPreservesPartiallyReceivedCommandAndCompletesResponse:
       a command arrives in pieces while we send a 10 byte response */
    ce_isotp_init(&a, 0, 0x7E9, 0x7E1, txb, sizeof(txb), rxb, sizeof(rxb));
    a.pad = 0;
    mk(&x, 0x7E9, 0, 8, 0x10, 10, 1, 2, 3, 4, 5, 6);
    EQ(ce_isotp_rx(&a, &x, t, &fc), 1);          /* answered with a flow control */
    EQ(a.rx_waiting, 4);
    EQ(a.rx_idx, 1);
    EQ(ce_isotp_send(&a, req, 10, t), 10);
    n = ce_isotp_poll(&a, t, fr, 4);
    EQ(n, 1);
    mk(&x, 0x7E9, 0, 8, 0x30, 0, 0, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    n = ce_isotp_poll(&a, t + 1, fr, 4);
    EQ(n, 1);
    EQ(ce_isotp_tx_busy(&a), 0);
    EQ(a.rx_waiting, 4);                         /* the partial command is untouched */
    EQ(a.rx_idx, 1);
    EQ(ce_isotp_rx_ready(&a, &len), 0);
    EQ(a.rx_len, 6);
    mk(&x, 0x7E9, 0, 5, 0x21, 7, 8, 9, 10, 0, 0, 0);
    EQ(ce_isotp_rx(&a, &x, t + 2, &fc), 0);
    EQ(ce_isotp_rx_ready(&a, &len), 1);
    EQ(len, 10);
    EQ(ce_isotp_read(&a, got, 10), 10);
    for (i = 0; i < 10; i++)
        EQ(got[i], i + 1);

    /* --- SingleFrameResponseDoesNotReadCommandQueue: a 3 byte response is one frame and
       leaves the received command alone */
    ce_isotp_init(&a, 0, 0x7E9, 0x7E1, txb, sizeof(txb), rxb, sizeof(rxb));
    mk(&x, 0x7E9, 0, 8, 0x02, 0x55, 0x66, 0, 0, 0, 0, 0);
    ce_isotp_rx(&a, &x, t, &fc);
    EQ(ce_isotp_send(&a, req, 3, t), 3);
    n = ce_isotp_poll(&a, t, fr, 4);
    EQ(n, 1);
    EQ(ce_isotp_tx_busy(&a), 0);
    EQ(ce_isotp_rx_ready(&a, &len), 1);
    EQ(len, 2);

    /* a message longer than rxcap is flagged */
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, 4);
    mk(&x, 10, 0, 8, 0x07, 1, 2, 3, 4, 5, 6, 7);
    ce_isotp_rx(&a, &x, t, &fc);
    EQ(ce_isotp_rx_ready(&a, &len), 1);
    EQ(len, 4);
    EQ(ce_isotp_rx_overflow(&a), 1);

    /* hdr beyond the frame is clamped: no out of bounds read, no endless empty frames */
    ce_isotp_init(&a, 0, 10, 10, txb, sizeof(txb), rxb, sizeof(rxb));
    a.hdr = 9;
    mk(&x, 10, 0, 8, 10, 0x1F, 1, 2, 3, 4, 5, 6);
    ce_isotp_rx(&a, &x, t, &fc);
    a.hdr = 7;
    EQ(ce_isotp_send(&a, req, 10, t), 10);
    for (i = 0; i < 40 && ce_isotp_tx_busy(&a); i++) {
        n = ce_isotp_poll(&a, t + (p_u32)i, fr, 4);
        if (n && a.tx_state == 3) {
            mk(&x, 10, 0, 8, 10, 0, 0, 0, 0, 0x30, 0, 0);
            ce_isotp_rx(&a, &x, t, &fc);
        }
    }
    CHECK(i < 40);
}

/* ================================================================ OBD-II */

static void obd_vals(ce_obd_in *in)
{
    int i;
    in->fuel_load = 40.0f;
    in->clt = 90.0f;
    in->iat = 25.4f;
    in->oil_temp = 100.0f;
    in->stft1 = 1.0f;
    in->stft2 = 1.05f;
    in->map_kpa = 101.3f;
    in->rpm = 2500.0f;
    in->speed_kph = 65.4f;
    in->tps = 40.0f;
    in->lambda = 1.0f;
    in->maf_gps = 12.34f;
    in->vbat_v = 13.8f;
    in->ethanol_pct = 85.0f;
    in->timing_deg = 15.0f;
    in->fuel_gps = 0.5f;
    in->ndtc = 0;
    for (i = 0; i < CE_OBD_NDTC; i++)
        in->dtc[i] = 0;
}

static int pid_is(const ce_obd_in *in, int pid, int n, int b0, int b1, int b2, int b3)
{
    unsigned char d[4];
    int got = ce_obd2_pid(in, pid, d);
    t_mix(d, (size_t)(got > 0 ? got : 0));
    if (got != n)
        return 0;
    return (n < 1 || d[0] == b0) && (n < 2 || d[1] == b1) && (n < 3 || d[2] == b2) && (n < 4 || d[3] == b3);
}

static void test_obd2(void)
{
    ce_obd_in in;
    static ce_obd2 o;
    static ce_cb cb;
    ce_cb_frame r;
    ce_can_frame f, x;
    unsigned char d[4];
    int n;

    obd_vals(&in);

    /* obdSendPacket: {3, 0x40, PID, value ...} */
    ce_obd2_packet(0, CE_PID_RPM, 1, 0xff, &x);
    EQ(x.d[0], 3);
    EQ(x.d[1], 0x40);
    EQ(x.d[2], CE_PID_RPM);
    EQ(x.d[3], 0xff);
    EQ(x.id, 0x7E8);
    ce_obd2_packet(1, CE_PID_FUEL_AIR_RATIO_1, 4, 0x80000000UL, &x);
    CHECK(frame_is(&x, 0x7E8, 0, 6, 0x41, 0x24, 0x80, 0, 0, 0, 0));

    /* the supported-PID bitmaps (the data size 6, header 0x41 and PID echo of rusEFI's tests;
       the bits from obdWriteSupportedPids) */
    EQ(ce_obd2_pid(&in, CE_PID_SUPPORTED_01_20, d), 4);
    EQ(p_load_u32be(d), 0xBD3F8001UL);
    EQ(ce_obd2_pid(&in, CE_PID_SUPPORTED_21_40, d), 4);
    EQ(p_load_u32be(d), 0x10000001UL);
    EQ(ce_obd2_pid(&in, CE_PID_SUPPORTED_41_60, d), 4);
    EQ(p_load_u32be(d), 0x40004014UL);
    EQ(ce_obd2_pid(&in, 0x60, d), 0);

    /* every PID: size and value (rounded, clamped to a byte or two bytes) */
    CHECK(pid_is(&in, CE_PID_MONITOR_STATUS, 4, 0, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_FUEL_SYSTEM_STATUS, 2, 2, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_ENGINE_LOAD, 1, 102, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_COOLANT_TEMP, 1, 130, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_STFT_BANK1, 1, 128, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_STFT_BANK2, 1, 134, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_INTAKE_MAP, 1, 101, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_RPM, 2, 0x27, 0x10, 0, 0));
    CHECK(pid_is(&in, CE_PID_SPEED, 1, 65, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_TIMING_ADVANCE, 1, 158, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_INTAKE_TEMP, 1, 65, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_INTAKE_MAF, 2, 0x04, 0xD2, 0, 0));
    CHECK(pid_is(&in, CE_PID_THROTTLE, 1, 102, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_FUEL_AIR_RATIO_1, 4, 0x80, 0x00, 0, 0));
    CHECK(pid_is(&in, CE_PID_CONTROL_UNIT_VOLTAGE, 2, 0x35, 0xE8, 0, 0));
    CHECK(pid_is(&in, CE_PID_ETHANOL, 1, 217, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_OIL_TEMPERATURE, 1, 140, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_FUEL_RATE, 2, 0, 50, 0, 0));
    EQ(ce_obd2_pid(&in, 0x99, d), 0);                 /* unhandled PIDs are ignored */
    EQ(ce_obd2_pid(&in, CE_PID_FUEL_PRESSURE, d), 0);
    /* limits */
    in.rpm = 20000.0f;                                /* 80000: two bytes clamp */
    CHECK(pid_is(&in, CE_PID_RPM, 2, 0xFF, 0xFF, 0, 0));
    in.clt = -100.0f;
    CHECK(pid_is(&in, CE_PID_COOLANT_TEMP, 1, 0, 0, 0, 0));
    in.clt = 300.0f;
    CHECK(pid_is(&in, CE_PID_COOLANT_TEMP, 1, 255, 0, 0, 0));
    in.timing_deg = 700.0f;                           /* above 360: negative, (700 - 720 + 64) * 2 */
    CHECK(pid_is(&in, CE_PID_TIMING_ADVANCE, 1, 88, 0, 0, 0));
    in.lambda = 5.0f;                                 /* clamped to 1.99: 65208 */
    CHECK(pid_is(&in, CE_PID_FUEL_AIR_RATIO_1, 4, 0xFE, 0xB8, 0, 0));
    in.lambda = -1.0f;
    CHECK(pid_is(&in, CE_PID_FUEL_AIR_RATIO_1, 4, 0, 0, 0, 0));
    in.tps = 0.0f;
    in.rpm = 0.0f;
    CHECK(pid_is(&in, CE_PID_THROTTLE, 1, 0, 0, 0, 0));
    CHECK(pid_is(&in, CE_PID_RPM, 2, 0, 0, 0, 0));
    obd_vals(&in);

    /* the responder on the bus layer: answered on the bus the request came from */
    tc_reset();
    ce_cb_init(&cb, 2);
    ce_obd2_init(&o, &tc, "");
    EQ(ce_obd2_attach(&o, &cb, &in), 1);
    mk(&f, 0x7DF, 0, 8, 2, 1, CE_PID_RPM, 0, 0, 0, 0, 0);
    ce_cb_rx(&cb, &tc, 1, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 0);
    EQ(ce_cb_pop(&cb, 1, &r), 1);
    EQ(r.cat, CE_CB_CAT_OBD);
    CHECK(frame_is(&r.f, 0x7E8, 0, 4, 0x41, 0x0C, 0x27, 0x10, 0, 0, 0));
    /* the physical id too */
    f.id = 0x7E0;
    f.d[2] = CE_PID_COOLANT_TEMP;
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 3, 0x41, 0x05, 130, 0, 0, 0, 0));
    /* unsupported PID: no answer; wrong length byte: no answer */
    f.d[2] = 0x99;
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 0);
    f.d[2] = CE_PID_RPM;
    f.d[0] = 3;
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 0);
    f.d[0] = 2;
    f.ext = 1;
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 0);
    f.ext = 0;

    /* mode 03 / 07: the trouble codes, one frame for up to two */
    in.ndtc = 2;
    in.dtc[0] = 0x0123;
    in.dtc[1] = 0x0456;
    mk(&f, 0x7DF, 0, 8, 1, 3, 0, 0, 0, 0, 0, 0);
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 6, 0x43, 2, 0x01, 0x23, 0x04, 0x56, 0));
    f.d[1] = 7;
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 6, 0x47, 2, 0x01, 0x23, 0x04, 0x56, 0));
    in.ndtc = 0;
    f.d[1] = 3;
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    ce_cb_pop(&cb, 0, &r);
    CHECK(frame_is(&r.f, 0x7E8, 0, 2, 0x43, 0, 0, 0, 0, 0, 0));
    /* five codes: a multi-frame answer with the tester's flow control */
    in.ndtc = 5;
    {
        int i;
        for (i = 0; i < 5; i++)
            in.dtc[i] = 0x0100u + (p_u32)i;
    }
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x10, 0x0C, 0x43, 5, 0x01, 0x00, 0x01, 0x01));
    EQ(ce_cb_pop(&cb, 0, &r), 0);                     /* waits for the tester */
    mk(&x, 0x7E0, 0, 8, 0x30, 0, 0, 0, 0, 0, 0, 0);
    ce_cb_rx(&cb, &tc, 0, &x, 101);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x21, 0x01, 0x02, 0x01, 0x03, 0x01, 0x04, 0));
    in.ndtc = 0;

    /* mode 04: clear */
    mk(&f, 0x7DF, 0, 8, 1, 4, 0, 0, 0, 0, 0, 0);
    EQ(o.clear_req, 0);
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(o.clear_req, 1);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 1, 0x44, 0, 0, 0, 0, 0, 0));

    /* mode 09: nothing without a VIN; with one: supported list, then the VIN in 3 frames */
    mk(&f, 0x7DF, 0, 8, 2, 9, 2, 0, 0, 0, 0, 0);
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 0);
    memcpy(tc.vinNumber, "1HGCM82633A004352", 17);       /* the tune's vinNumber, 17 characters, no NUL */
    ce_obd2_init(&o, &tc, "CEFI-1");
    ce_obd2_attach(&o, &cb, &in);
    f.d[2] = 0;
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 6, 0x49, 0x00, 0x50, 0x00, 0x00, 0x00, 0));
    f.d[2] = 2;
    ce_cb_rx(&cb, &tc, 0, &f, 100);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x10, 0x14, 0x49, 0x02, 0x01, '1', 'H', 'G'));
    ce_cb_rx(&cb, &tc, 0, &x, 101);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x21, 'C', 'M', '8', '2', '6', '3', '3'));
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x22, 'A', '0', '0', '4', '3', '5', '2'));
    EQ(ce_cb_pop(&cb, 0, &r), 0);
    n = o.tp.tx_state;
    EQ(n, 0);
    f.d[2] = 4;
    ce_cb_rx(&cb, &tc, 0, &f, 200);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x10, 0x13, 0x49, 0x04, 0x01, 'C', 'E', 'F'));
    ce_cb_rx(&cb, &tc, 0, &x, 201);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x21, 'I', '-', '1', 0, 0, 0, 0));
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x22, 0, 0, 0, 0, 0, 0, 0));
    EQ(ce_cb_pop(&cb, 0, &r), 0);

    /* the factory tune has no VIN: the tune's vinNumber is zero all the way */
    tc_reset();
    EQ(tc.vinNumber[CE_OBD_VINLEN - 1], 0);
    /* a short VIN and calibration id: bytes after the NUL are not sent */
    memset(tc.vinNumber, 0x5A, sizeof(tc.vinNumber));
    memset(tc.vinNumber, 0, sizeof(tc.vinNumber));
    memcpy(tc.vinNumber, "ABC", 3);
    ce_obd2_init(&o, &tc, "CEFI-1");
    ce_obd2_attach(&o, &cb, &in);
    f.d[2] = 2;
    ce_cb_rx(&cb, &tc, 0, &f, 300);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x10, 0x14, 0x49, 0x02, 0x01, 'A', 'B', 'C'));
    ce_cb_rx(&cb, &tc, 0, &x, 301);
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x21, '0', '0', '0', '0', '0', '0', '0'));
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7E8, 0, 0x22, '0', '0', '0', '0', '0', '0', '0'));
    ce_obd2_service(&o, 302);
}

/* ================================================================ CAN sensors and VSS */

static void set_bits(unsigned char *d, int bit, int width, p_u32 v)
{
    int i;
    for (i = 0; i < width; i++)
        if ((v >> i) & 1u)
            d[(bit + i) >> 3] = (unsigned char)(d[(bit + i) >> 3] | (1u << ((bit + i) & 7)));
}

static void test_cansens_vss(void)
{
    static ce_cb cb;
    ce_cb_frame r;
    ce_cansens s8, s16, sdu;
    static ce_cansens ob[4];
    static ce_sreg reg;
    ce_can_frame f;
    static ce_canvss v;
    float x;
    int ok, k;

    tc_reset();
    ce_cb_init(&cb, 2);

    /* CanSensor<TStorage, TScale>: a little-endian value at an offset, divided by the scale;
       it times out */
    ce_cansens_init(&s8, CE_ST_Invalid, 0x300, 2, CE_CS_U8, 1u, 0u);
    ce_cansens_init(&s16, CE_ST_Invalid, 0x301, 4, CE_CS_S16, 10u, 100u);
    ce_cansens_init(&sdu, CE_ST_Invalid, 0x302, 0, CE_CS_U16, 100u, 0u);
    EQ(ce_cansens_register(&cb, NULL, &s8), 1);
    EQ(ce_cansens_register(&cb, NULL, &s16), 1);
    EQ(ce_cansens_register(&cb, NULL, &sdu), 1);
    x = ce_cansens_get(&s8, 0, &ok);
    EQ(ok, 0);                                        /* nothing yet */
    mk(&f, 0x300, 0, 8, 0, 0, 200, 0, 0, 0, 0, 0);
    ce_cb_rx(&cb, &tc, 0, &f, 1000);
    x = ce_cansens_get(&s8, 99999, &ok);
    EQ(ok, 1);                                        /* timeout 0: lasts forever */
    EQ(ce_f2i_round(x), 200);
    mk(&f, 0x301, 0, 8, 0, 0, 0, 0, 0x38, 0xFF, 0, 0);    /* 0xFF38 = -200 -> -20.0 */
    ce_cb_rx(&cb, &tc, 1, &f, 1000);
    x = ce_cansens_get(&s16, 1100, &ok);
    EQ(ok, 1);
    EQ(ce_f2i_round(x * 10.0f), -200);
    x = ce_cansens_get(&s16, 1101, &ok);
    EQ(ok, 0);                                        /* 101 ms: stale */
    mk(&f, 0x302, 0, 8, 0xE8, 0x03, 0, 0, 0, 0, 0, 0);    /* 1000 / 100 = 10.0 */
    ce_cb_rx(&cb, &tc, 0, &f, 5);
    x = ce_cansens_get(&sdu, 5, &ok);
    EQ(ce_f2i_round(x * 10.0f), 100);
    ce_stored_invalidate(&sdu.val);
    x = ce_cansens_get(&sdu, 5, &ok);
    EQ(ok, 0);
    t_mix_u32((p_u32)ce_f2i_round(x * 1000.0f));

    /* ObdCanSensor: ask for rpm, coolant, intake air, throttle in turn, 300 ms apart, read the answers */
    ce_sreg_init(&reg);
    ce_cansens_init_obd_set(ob);
    EQ(ce_cansens_register_obd_set(&cb, &reg, ob), 1);
    for (k = 0; k < 4; k++) {
        ce_cb_requests(&cb, (p_u32)(k * 300));
        EQ(ce_cb_pop(&cb, 0, &r), 1);
        EQ(r.cat, CE_CB_CAT_OBD);
        {
            static const int pids[4] = { 0x11, 0x0F, 0x05, 0x0C };   /* newest first, as rusEFI: throttle, intake air, coolant, rpm */
            CHECK(frame_is(&r.f, 0x7DF, 0, 2, 1, pids[k & 3], 0, 0, 0, 0, 0));
        }
        EQ(ce_cb_pop(&cb, 0, &r), 0);
        ce_cb_requests(&cb, (p_u32)(k * 300 + 299));
        EQ(ce_cb_pop(&cb, 0, &r), 0);
    }
    ce_cb_requests(&cb, 1200);                        /* the slot after the last sensor is empty, as in rusEFI */
    EQ(ce_cb_pop(&cb, 0, &r), 0);
    ce_cb_requests(&cb, 1500);                        /* then the first again: the walk is newest first, the throttle sensor was registered last */
    EQ(ce_cb_pop(&cb, 0, &r), 1);
    CHECK(frame_is(&r.f, 0x7DF, 0, 2, 1, 0x11, 0, 0, 0, 0, 0));
    mk(&f, 0x7E8, 0, 8, 4, 0x41, 0x0C, 0x27, 0x10, 0, 0, 0);
    ce_cb_rx(&cb, &tc, 0, &f, 2000);
    x = ce_cansens_get(&ob[0], 2000 + 100000u, &ok);
    EQ(ok, 1);                                        /* never expires */
    EQ(ce_f2i_round(x), 2500);
    mk(&f, 0x7E8, 0, 8, 3, 0x41, 0x05, 130, 0, 0, 0, 0);
    ce_cb_rx(&cb, &tc, 0, &f, 2000);
    x = ce_cansens_get(&ob[1], 2000, &ok);
    EQ(ce_f2i_round(x), 90);
    mk(&f, 0x7E8, 0, 8, 3, 0x41, 0x11, 102, 0, 0, 0, 0);
    ce_cb_rx(&cb, &tc, 0, &f, 2000);
    x = ce_cansens_get(&ob[3], 2000, &ok);
    EQ(ce_f2i_round(x * 10.0f), 400);
    x = ce_cansens_get(&ob[2], 2000, &ok);
    EQ(ok, 0);                                        /* the intake air answer did not come */

    /* --- CAN VSS */
    EQ(ce_can_bits_lsb((const unsigned char *)"\x34\x12\x00\x00\x00\x00\x00\x00", 0, 12), 0x234);
    EQ(ce_can_bits_lsb((const unsigned char *)"\x34\x12\x00\x00\x00\x00\x00\x00", 4, 8), 0x23);
    EQ(ce_can_bits_lsb((const unsigned char *)"\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF", 52, 12), 0xFFF);
    EQ(ce_can_bits_lsb((const unsigned char *)"\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF", 0, 32), 0xFFFFFFFFUL);

    tc_reset();
    CE_SETB(&tc, enableCanVss, 1);
    tc.canVssNbcType = CE_VSS_BMW_E90;
    EQ(ce_canvss_init(&v, &tc), 1);
    EQ(v.vss_id, 0x1A0);
    /* rusEFI test CanVss.bmwE90SpeedIgnoresStatusBits: 50.0, 50.0 with a flag set, 409.5 */
    mk(&f, 0x1A0, 0, 8, 0xF4, 0x01, 0, 0, 0, 0, 0, 0);
    ce_canvss_rx(&v, &f, 100);
    x = ce_canvss_speed(&v, 100, &ok);
    EQ(ok, 1);
    EQ(ce_f2i_round(x * 10.0f), 500);
    f.d[1] = 0x11;
    ce_canvss_rx(&v, &f, 100);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 100, &ok) * 10.0f), 500);
    f.d[0] = 0xFF;
    f.d[1] = 0xFF;
    ce_canvss_rx(&v, &f, 100);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 100, &ok) * 10.0f), 4095);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 600, &ok) * 10.0f), 4095);
    ce_canvss_speed(&v, 601, &ok);
    EQ(ok, 0);                                        /* 500 ms timeout */
    mk(&f, 0x1A1, 0, 8, 0xF4, 0x01, 0, 0, 0, 0, 0, 0);    /* another id: not ours */
    ce_canvss_rx(&v, &f, 700);
    ce_canvss_speed(&v, 700, &ok);
    EQ(ok, 0);
    /* scaling 1.1: 50 km/h reads 55 */
    tc.canVssScaling = 11000;
    ce_canvss_init(&v, &tc);
    mk(&f, 0x1A0, 0, 8, 0xF4, 0x01, 0, 0, 0, 0, 0, 0);
    ce_canvss_rx(&v, &f, 100);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 100, &ok) * 10.0f), 550);
    tc.canVssScaling = 10000;

    /* BMW E46: the two rear wheels, integer arithmetic: (512 + 1024) / 32 */
    tc.canVssNbcType = CE_VSS_BMW_E46;
    ce_canvss_init(&v, &tc);
    mk(&f, 0x1F0, 0, 8, 0, 0, 0, 0, 0x00, 0x02, 0x00, 0x04);
    ce_canvss_rx(&v, &f, 100);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 100, &ok)), 48);
    f.len = 6;                                        /* too short: ignored */
    f.d[4] = 0xFF;
    ce_canvss_rx(&v, &f, 150);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 150, &ok)), 48);
    /* W202 */
    tc.canVssNbcType = CE_VSS_W202;
    ce_canvss_init(&v, &tc);
    mk(&f, 0x200, 0, 8, 0, 0, 0x03, 0x20, 0, 0, 0, 0);
    ce_canvss_rx(&v, &f, 100);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 100, &ok) * 10.0f), 500);
    /* Nissan 350Z: 644 front, 645 rear for the slip ratio */
    tc.canVssNbcType = CE_VSS_NISSAN_350;
    ce_canvss_init(&v, &tc);
    EQ(v.vss_id, 644);
    EQ(v.vss_id2, 645);
    mk(&f, 644, 0, 8, 0x13, 0x88, 0x13, 0x88, 0, 0, 0, 0);
    ce_canvss_rx(&v, &f, 100);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 100, &ok) * 10.0f), 500);
    mk(&f, 645, 0, 8, 0x11, 0x94, 0x11, 0x94, 0, 0, 0, 0);    /* 4500 + 4500 = 9000 */
    ce_canvss_rx(&v, &f, 100);
    x = ce_canvss_slip(&v, 100, &ok);
    EQ(ok, 1);
    EQ(ce_f2i_round(x * 10000.0f), 11111);            /* 10000 / 9000 */
    ce_canvss_slip(&v, 1101, &ok);
    EQ(ok, 0);                                        /* 1 s timeout */
    /* Hyundai PB: four 12 bit wheel speeds from bit 16, front 400 + 400, rear 380 + 380 */
    tc.canVssNbcType = CE_VSS_HYUNDAI_PB;
    ce_canvss_init(&v, &tc);
    EQ(v.vss_id, 497);
    memset(f.d, 0, 8);
    f.id = 497;
    f.len = 8;
    set_bits(f.d, 16, 12, 400);
    set_bits(f.d, 28, 12, 400);
    set_bits(f.d, 40, 12, 380);
    set_bits(f.d, 52, 12, 380);
    ce_canvss_rx(&v, &f, 100);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 100, &ok)), 50);
    EQ(ce_f2i_round(ce_canvss_slip(&v, 100, &ok) * 10000.0f), 10526);   /* 800 / 760 */
    /* Honda Civic 9: the ids exist (speed 0x309, rpm 0x17C), as in rusEFI no decoder */
    tc.canVssNbcType = CE_VSS_HONDA_CIVIC9;
    CE_SETB(&tc, canInputBCM, 1);
    EQ(ce_canvss_init(&v, &tc), 1);
    EQ(v.vss_id, 0x309);
    EQ(v.rpm_id, 0x17C);
    mk(&f, 0x309, 0, 8, 1, 2, 3, 4, 5, 6, 7, 8);
    ce_canvss_rx(&v, &f, 100);
    ce_canvss_speed(&v, 100, &ok);
    EQ(ok, 0);
    /* BMW has no RPM frame: an error, as rusEFI's firmwareError */
    tc.canVssNbcType = CE_VSS_BMW_E46;
    ce_canvss_init(&v, &tc);
    EQ(v.err, 2);
    /* an invalid type, and off */
    tc.canVssNbcType = 9;
    CE_SETB(&tc, canInputBCM, 0);
    EQ(ce_canvss_init(&v, &tc), 0);
    EQ(v.err, 1);
    tc.canVssNbcType = CE_VSS_BMW_E90;
    CE_SETB(&tc, enableCanVss, 0);
    EQ(ce_canvss_init(&v, &tc), 0);
    mk(&f, 0x1A0, 0, 8, 0xF4, 0x01, 0, 0, 0, 0, 0, 0);
    ce_canvss_rx(&v, &f, 100);
    ce_canvss_speed(&v, 100, &ok);
    EQ(ok, 0);
    /* through the bus layer, from either bus */
    CE_SETB(&tc, enableCanVss, 1);
    ce_cb_init(&cb, 2);
    ce_canvss_init(&v, &tc);
    EQ(ce_canvss_listen(&cb, &v), 1);
    ce_cb_rx(&cb, &tc, 1, &f, 300);
    EQ(ce_f2i_round(ce_canvss_speed(&v, 300, &ok) * 10.0f), 500);
}

/* ================================================================ UDS and the QC bench */

static void test_uds_bench(void)
{
    ce_can_frame f, r;
    static ce_cb cb;
    ce_cb_frame o;
    ce_bench_cmd bc;
    static ce_bench_in in;
    int v;
    p_u32 dur[2];

    /* test_uds.cpp: identity without session or authentication */
    mk(&f, 0x7E0, 0, 8, 3, 0x22, 0xF1, 0xA4, 0, 0, 0, 0);
    EQ(ce_uds_rx(&f, &r), 1);
    CHECK(frame_is(&r, 0x7E8, 0, 7, 0x62, 0xF1, 0xA4, 'r', 'E', 'F', 'I'));
    /* any other traffic is left alone: 9 variations */
    for (v = 0; v < 9; v++) {
        mk(&f, 0x7E0, 0, 8, 3, 0x22, 0xF1, 0xA4, 0, 0, 0, 0);
        switch (v) {
        case 0: f.ext = 1; break;
        case 1: f.id = 0x7E1; break;                  /* (rusEFI: RTR set) */
        case 2: f.id = 0x7DF; break;
        case 3: f.len = 3; break;
        case 4: f.len = 9; break;
        case 5: f.d[0] = 0x10; break;
        case 6: f.d[1] = 0x10; break;
        case 7: f.d[2] = 0xF0; break;
        default: f.d[3] = 0xA0; break;
        }
        EQ(ce_uds_rx(&f, &r), 0);
    }
    /* InvalidLengthAndUnpaddedRequest */
    mk(&f, 0x7E0, 0, 8, 5, 0x22, 0xF1, 0xA4, 0, 0, 0, 0);
    EQ(ce_uds_rx(&f, &r), 1);
    EQ(r.d[1], 0x7F);
    EQ(r.d[2], 0x22);
    EQ(r.d[3], 0x13);
    f.d[0] = 3;
    f.len = 4;
    EQ(ce_uds_rx(&f, &r), 1);
    EQ(r.d[1], 0x62);
    /* on the bus */
    tc_reset();
    ce_cb_init(&cb, 2);
    EQ(ce_uds_attach(&cb), 1);
    ce_cb_rx(&cb, &tc, 1, &f, 10);
    EQ(ce_cb_pop(&cb, 1, &o), 1);
    EQ(o.f.d[1], 0x62);

    /* the QC command frame */
    mk(&f, 0x770002UL, 1, 8, 0x66, 1, 5, 0, 0, 0, 0, 0);
    EQ(ce_bench_decode(&f, &bc), 1);
    EQ(bc.cmd, CE_BENCH_CMD_OUTPUT_SET);
    EQ(bc.arg, 5);
    f.d[1] = 8;
    f.d[2] = 1;
    f.d[3] = 1;
    EQ(ce_bench_decode(&f, &bc), 1);
    EQ(bc.cmd, CE_BENCH_CMD_ETB);
    EQ(bc.arg, 1);
    EQ(bc.arg2, 1);
    f.d[1] = 9;
    EQ(ce_bench_decode(&f, &bc), 0);                  /* not a command */
    f.d[1] = 1;
    f.d[0] = 0x65;
    EQ(ce_bench_decode(&f, &bc), 0);                  /* wrong magic */
    f.d[0] = 0x66;
    f.ext = 0;
    EQ(ce_bench_decode(&f, &bc), 0);                  /* not a 29 bit id */
    f.ext = 1;
    f.id = 0x770003UL;
    EQ(ce_bench_decode(&f, &bc), 0);

    /* the broadcast frames */
    memset(&in, 0, sizeof(in));
    in.prim_events = 0x1FFu;                          /* truncated to a byte */
    in.sec_events = 3;
    in.cam_events[0] = 4;
    in.cam_events[3] = 7;
    in.vss_events = 9;
    ce_bench_event_counters(&in, &f);
    CHECK(frame_is(&f, 0x770000UL, 1, 0xFF, 3, 4, 0, 0, 7, 9, 0));
    in.analog1[0] = 2.5f;                             /* 127.5 -> 127 */
    in.analog1[1] = 5.0f;
    in.analog1[7] = 1.0f;                             /* 51 */
    ce_bench_raw_analog(&in, 0, &f);
    CHECK(frame_is(&f, 0x770001UL, 1, 127, 255, 0, 0, 0, 0, 0, 51));
    in.analog2[2] = 3.3f;                             /* 168.3 */
    ce_bench_raw_analog(&in, 1, &f);
    CHECK(frame_is(&f, 0x770006UL, 1, 0, 0, 168, 0, 0, 0, 0, 0));
    in.lua_analog1[7] = 5.0f;
    ce_bench_raw_analog(&in, 2, &f);
    CHECK(frame_is(&f, 0x770013UL, 1, 0, 0, 0, 0, 0, 0, 0, 255));
    in.baro_kpa = 100.0f;                             /* 2 "volts" -> 102 */
    ce_bench_raw_analog(&in, 3, &f);
    CHECK(frame_is(&f, 0x770014UL, 1, 102, 0, 0, 0, 0, 0, 0, 0));
    in.board_id = 0x1234;
    in.seconds = 0x010203UL;
    in.engine_type = 0x0105;
    ce_bench_board_status(&in, &f);
    CHECK(frame_is(&f, 0x770003UL, 1, 0x12, 0x34, 0x01, 0x02, 0x03, 0x01, 0x05, 0));
    in.n_outputs = 24;
    in.n_lowside = 12;
    in.n_dc = 2;
    ce_bench_io_meta(&in, &f);
    CHECK(frame_is(&f, 0x770005UL, 1, 0x66, 0, 24, 12, 2, 0, 0, 0));
    in.button[0] = 1;
    in.button[1] = 2;
    in.button[2] = 3;
    ce_bench_button_counters(&in, &f);
    CHECK(frame_is(&f, 0x770004UL, 1, 1, 2, 3, 0, 0, 0, 0, 0));
    in.digital[0] = 5;
    in.digital[7] = 0x105;
    ce_bench_aux_digital(&in, &f);
    CHECK(frame_is(&f, 0x770008UL, 1, 5, 0, 0, 0, 0, 0, 0, 5));
    dur[0] = 0x010203UL;
    dur[1] = 0x040506UL;
    ce_bench_pin_state(0x0102, dur, &f);
    CHECK(frame_is(&f, 0x770007UL, 1, 1, 2, 1, 2, 3, 4, 5, 6));
    ce_bench_manual_pin_test(7, &f);
    CHECK(frame_is(&f, 0x770009UL, 1, 7, 0, 0, 0, 0, 0, 0, 0));

    /* the periodic part: 100 ms (event counters + 4 raw analog), 250 ms (status, meta, buttons, digital) */
    ce_cb_init(&cb, 2);
    EQ(ce_bench_tick(&cb, 1, CE_CB_5MS | CE_CB_10MS, &in), 0);
    EQ(ce_bench_tick(&cb, 1, CE_CB_100MS, &in), 5);
    EQ(cb.qn[1], 5);
    EQ(ce_bench_tick(&cb, 1, CE_CB_250MS, &in), 4);
    EQ(cb.qn[1], 7);                                  /* buttons and digital counters go to bus 0 */
    EQ(cb.qn[0], 2);
    ce_cb_pop(&cb, 1, &o);
    EQ(o.cat, CE_CB_CAT_BENCH);
    EQ(o.f.id, 0x770000UL);
}

void test_cancore(void)
{
    test_cbus();
    test_isotp();
    test_isotp2();
    test_obd2();
    test_cansens_vss();
    test_uds_bench();
}
