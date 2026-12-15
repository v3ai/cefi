/* test_tslog.c - the tooth / composite logger, the TunerStudio command set, the text console
 * and the SD logging options.
 *
 * Translated from rusEFI unit_tests/tests/test_tooth_logger_buffer.cpp, test_tooth_logger.cpp,
 * test_tunerstudio.cpp (the command and frame tests) and test_sd_log_trigger.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3: same inputs, same expected numbers (rusEFI's own run of
 * these tests passes: rusefi_test --gtest_filter='ToothLogger*:sdLog*:binary.*:Tunerstudio*').
 * The protocol tests drive ce_ts byte for byte, as TunerStudio would. */
#include <string.h>
#include "t.h"
#include "ce_ts.h"
#include "ce_con.h"
#include "ce_tlog.h"
#include "ce_mlg.h"
#include "ce_bigbuf.h"
#include "ce_engine.h"
#include "p_util.h"
#include "ts_take.h"

/* ---------------------------------------------------------------- tooth logger */

static ce_tlog tl;

/* the fields of an entry, from its wire bytes */
static p_u32 ent_ts(const ce_tl_buf *b, unsigned i)
{
    return p_load_u32be(b->ent + (size_t)i * CE_TL_PACKET + 4);
}

static unsigned ent_flags(const ce_tl_buf *b, unsigned i)
{
    return b->ent[(size_t)i * CE_TL_PACKET + 3];
}

/* n events of the primary tooth at base + k * step_us */
static void feed(ce_tlog *t, p_u32 base, p_u32 step_us, unsigned n)
{
    unsigned k;

    for (k = 0; k < n; k++)
        ce_tlog_primary(t, base + k * step_us, 1);
}

/* the tune the logger reads its engine sniffer threshold from (engineSnifferRpmThreshold, rusEFI default 2500) */
static ce_cfg tcfg;

static const ce_cfg *tcf(unsigned thr)
{
    ce_cfg_defaults(&tcfg);
    ce_test_setf(&tcfg, "engineSnifferRpmThreshold", (float)thr);
    return &tcfg;
}

static void test_buffers(void)
{
    ce_tl_buf *b;
    unsigned k, drained;
    p_u32 base = 1000000u;

    /* StartStopBigBufferOwnership (no big buffer here): a fresh logger holds nothing */
    ce_tlog_init(&tl);
    CHECK(!ce_tlog_is_enabled(&tl));
    CHECK(ce_tlog_enable(&tl, CE_TLM_FULL));
    CHECK(!ce_tlog_enable(&tl, CE_TLM_FULL));          /* already on */
    CHECK(!ce_tlog_has_data(&tl));
    CHECK(ce_tlog_get(&tl) == 0);
    CHECK(!ce_tlog_disable(&tl, CE_TLM_PRIMARY));      /* a mode that is not running */
    CHECK(ce_tlog_disable(&tl, CE_TLM_FULL));
    CHECK(!ce_tlog_disable(&tl, CE_TLM_FULL));

    /* FillPostsBufferWithRelativeTimestamps */
    ce_tlog_enable(&tl, CE_TLM_FULL);
    feed(&tl, base, 100u, CE_TL_ENTRIES - 1u);         /* one entry shy of full */
    CHECK(!ce_tlog_ready(&tl));
    CHECK(ce_tlog_has_data(&tl));
    CHECK(ce_tlog_get(&tl) == 0);
    ce_tlog_primary(&tl, base + (CE_TL_ENTRIES - 1u) * 100u, 1);
    CHECK(ce_tlog_ready(&tl));
    b = ce_tlog_get(&tl);
    CHECK(b != 0);
    EQ(b->start, base);
    EQ(b->n, CE_TL_ENTRIES);
    EQ(ent_ts(b, 0), 0);
    EQ(ent_ts(b, 1), 100);
    EQ(ent_ts(b, CE_TL_ENTRIES - 1u), (CE_TL_ENTRIES - 1u) * 100u);
    CHECK(ent_flags(b, 0) & CE_TLF_PRI);
    t_mix(b->ent, CE_TL_ENTRIES * CE_TL_PACKET);
    ce_tlog_return(&tl, b);
    CHECK(!ce_tlog_ready(&tl));
    ce_tlog_disable(&tl, CE_TLM_FULL);

    /* CircularModeReusesBuffers */
    CHECK(ce_tlog_enable(&tl, CE_TLM_BACKGROUND));
    for (k = 0; k < CE_TL_BUFS; k++)
        feed(&tl, base + k * 10000u, 1u, CE_TL_ENTRIES);
    EQ(tl.fill_n, CE_TL_BUFS);
    EQ(tl.free_n, 0);
    EQ(tl.cur, -1);
    ce_tlog_primary(&tl, base + 1000000u, 1);
    CHECK(tl.cur >= 0);
    EQ(tl.buf[tl.cur].n, 1);
    for (k = 0; k + 1u < CE_TL_BUFS; k++) {
        b = ce_tlog_get(&tl);
        CHECK(b != 0 && b != &tl.buf[tl.cur]);
        ce_tlog_return(&tl, b);
    }
    CHECK(ce_tlog_get(&tl) == 0);
    ce_tlog_disable(&tl, CE_TLM_BACKGROUND);

    /* NormalModeDoesNotReuseBuffers */
    ce_tlog_enable(&tl, CE_TLM_FULL);
    for (k = 0; k < CE_TL_BUFS; k++)
        feed(&tl, base + k * 10000u, 1u, CE_TL_ENTRIES);
    ce_tlog_primary(&tl, base + 1000000u, 1);
    EQ(tl.cur, -1);
    CHECK(tl.dropped >= 1u);
    ce_tlog_disable(&tl, CE_TLM_FULL);

    /* StaleBufferFlushedAfter5Seconds */
    ce_tlog_enable(&tl, CE_TLM_FULL);
    ce_tlog_primary(&tl, 0u, 1);
    CHECK(!ce_tlog_ready(&tl));
    ce_tlog_primary(&tl, 1000000u, 1);
    ce_tlog_primary(&tl, 7000000u, 1);                 /* 6 s on: the first buffer is posted */
    CHECK(ce_tlog_ready(&tl));
    b = ce_tlog_get(&tl);
    CHECK(b != 0);
    EQ(b->n, 2);
    EQ(ent_ts(b, 1), 1000000);
    ce_tlog_return(&tl, b);
    ce_tlog_primary(&tl, 13000000u, 1);                /* another 6 s: the third event goes out */
    CHECK(ce_tlog_ready(&tl));
    b = ce_tlog_get(&tl);
    CHECK(b != 0);
    EQ(b->n, 1);
    ce_tlog_return(&tl, b);
    ce_tlog_disable(&tl, CE_TLM_FULL);

    /* StopWhileConsumerHoldsBufferThenRestartClean */
    ce_tlog_enable(&tl, CE_TLM_FULL);
    feed(&tl, base, 1u, CE_TL_ENTRIES);
    b = ce_tlog_get(&tl);
    CHECK(b != 0);
    ce_tlog_disable(&tl, CE_TLM_FULL);
    ce_tlog_return(&tl, b);                            /* tolerated: the post is dropped */
    EQ(tl.free_n, 0);
    CHECK(ce_tlog_enable(&tl, CE_TLM_FULL));
    CHECK(!ce_tlog_has_data(&tl));
    CHECK(ce_tlog_get(&tl) == 0);
    EQ(tl.free_n, CE_TL_BUFS);
    feed(&tl, base + 5000000u, 1u, CE_TL_ENTRIES);
    b = ce_tlog_get(&tl);
    CHECK(b != 0);
    ce_tlog_return(&tl, b);
    ce_tlog_disable(&tl, CE_TLM_FULL);

    /* EntriesDroppedWhenAllBuffersFull */
    ce_tlog_enable(&tl, CE_TLM_FULL);
    for (k = 0; k < CE_TL_BUFS * CE_TL_ENTRIES + 2u; k++)
        ce_tlog_primary(&tl, base + k, 1);
    drained = 0;
    while ((b = ce_tlog_get(&tl)) != 0) {
        EQ(b->n, CE_TL_ENTRIES);
        ce_tlog_return(&tl, b);
        drained++;
    }
    EQ(drained, CE_TL_BUFS);
    ce_tlog_primary(&tl, base + 100000u, 1);           /* with buffers back, logging resumes */
    CHECK(ce_tlog_has_data(&tl));
    ce_tlog_disable(&tl, CE_TLM_FULL);

    /* FlushCurrentTakesPartialBuffer */
    ce_tlog_enable(&tl, CE_TLM_FULL);
    CHECK(ce_tlog_flush(&tl) == 0);
    ce_tlog_primary(&tl, base, 1);
    ce_tlog_primary(&tl, base + 100u, 1);
    ce_tlog_primary(&tl, base + 200u, 1);
    b = ce_tlog_flush(&tl);
    CHECK(b != 0);
    EQ(b->n, 3);
    EQ(b->start, base);
    CHECK(!ce_tlog_has_data(&tl));
    CHECK(ce_tlog_flush(&tl) == 0);
    ce_tlog_return(&tl, b);
    ce_tlog_disable(&tl, CE_TLM_FULL);
}

/* ---- the snapshot taken with each entry */
static ce_engine eng;
static ce_cfg cfg;

static void test_snapshot(void)
{
    ce_tl_buf *b;
    ce_tl_snap s;

    ce_cfg_defaults(&cfg);
    ce_engine_init(&eng, &cfg);
    ce_tlog_init(&tl);
    tl.sample = ce_tlog_engine_sample;
    tl.sctx = &eng;
    ce_tlog_enable(&tl, CE_TLM_FULL);

    /* AppendSamplesSensorSnapshotPerEvent: values exact at the snapshot scaling */
    eng.vbat = 12500;
    eng.clt10 = 800;
    eng.tps10 = 105;
    eng.map10 = 555;
    ce_tlog_primary(&tl, 5000u, 1);
    eng.vbat = 13750;
    eng.clt10 = 950;
    eng.tps10 = 250;
    eng.map10 = 600;
    ce_tlog_primary(&tl, 5100u, 0);
    b = ce_tlog_flush(&tl);
    CHECK(b != 0);
    EQ(b->n, 2);
    EQ(b->snap[0].vbatt, 1250);
    EQ(b->snap[0].et, 120);                            /* 80 C = -40 + 120 */
    EQ(b->snap[0].map, 5550);
    EQ(b->snap[0].tps, 56);                            /* 10.5 % = -17.5 + 56 * 0.5 */
    EQ(b->snap[1].vbatt, 1375);
    EQ(b->snap[1].et, 135);
    EQ(b->snap[1].map, 6000);
    EQ(b->snap[1].tps, 85);
    /* engine not running: phase unknown */
    EQ(b->snap[0].phase, -40);
    EQ(b->snap[1].phase, -40);
    ce_tlog_return(&tl, b);

    /* SnapshotByteFieldsRoundAndSaturate */
    EQ(ce_tl_enc_et(-400), 0);                         /* -40.0 */
    EQ(ce_tl_enc_et(2150), 255);                       /* 215.0 */
    EQ(ce_tl_enc_et(896), 130);                        /* 89.6 -> 90 */
    EQ(ce_tl_enc_et(-1000), 0);
    EQ(ce_tl_enc_et(3000), 255);
    EQ(ce_tl_enc_tps(-175), 0);                        /* -17.5 */
    EQ(ce_tl_enc_tps(1100), 255);                      /* 110.0 */
    EQ(ce_tl_enc_tps(333), 102);                       /* 33.3 -> 33.5 */
    EQ(ce_tl_enc_tps(-500), 0);
    EQ(ce_tl_enc_tps(1500), 255);

    /* the engine phase at the event time (rusEFI: AppendSamplesEnginePhase): 3000 rpm,
       tooth at 100 deg, 5 ms later is 90 deg on */
    eng.trig.sync = CE_SYNC_FULL;
    eng.trig.angle = 10000;
    eng.trig.rev_us = 20000u;
    eng.trig.t_tooth = 100000u;
    ce_tlog_engine_sample(&eng, &s, 105000u);
    EQ(s.phase, 7600);                                 /* 190 deg x 40 */
    eng.trig.angle = 70000;                            /* wraps into the 720 degree cycle */
    ce_tlog_engine_sample(&eng, &s, 105000u);
    EQ(s.phase, 2800);                                 /* 70 deg x 40 */
    eng.trig.sync = CE_SYNC_NONE;
    ce_tlog_engine_sample(&eng, &s, 105000u);
    EQ(s.phase, -40);
    ce_tlog_disable(&tl, CE_TLM_FULL);
}

/* ---- the producers and the wire format */
static void test_producers(void)
{
    ce_tl_buf *b;
    static const unsigned char want[16] = {
        /* acr  inj   coil  flags            time, big-endian */
        0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,     /* t0: primary up */
        0x01, 0x05, 0x0A, 0x09, 0x00, 0x12, 0x34, 0x56      /* 1193046 us on: sync + primary,
                                                               coils 1,3, injectors 0,2, ACR */
    };

    ce_tlog_init(&tl);
    ce_tlog_enable(&tl, CE_TLM_FULL);
    ce_tlog_primary(&tl, 70000u, 1);
    /* state changes before the second entry carry into it; each one is an entry of its own,
       so build the state first with the logger gated off (engine sniffer: rpm above the
       threshold) and let only the last event through */
    ce_tlog_slow(&tl, tcf(2500u), 3000u, 0u);
    ce_tlog_sync(&tl, 70001u, 1);
    ce_tlog_coil(&tl, 70002u, 1, 1);
    ce_tlog_coil(&tl, 70003u, 3, 1);
    ce_tlog_inj(&tl, 70004u, 0, 1);
    ce_tlog_inj(&tl, 70005u, 2, 1);
    ce_tlog_acr(&tl, 70006u, 1);
    ce_tlog_slow(&tl, tcf(2500u), 2499u, 0u);                          /* below the 2500 rpm threshold again */
    ce_tlog_primary(&tl, 70000u + 0x123456u, 1);
    b = ce_tlog_flush(&tl);
    CHECK(b != 0);
    EQ(b->n, 2);
    CHECK(memcmp(b->ent, want, 16) == 0);
    t_mix(b->ent, 16);
    ce_tlog_return(&tl, b);
    ce_tlog_disable(&tl, CE_TLM_FULL);

    /* the primary tooth logger keeps rising edges of the primary only */
    ce_tlog_init(&tl);
    ce_tlog_enable(&tl, CE_TLM_PRIMARY);
    ce_tlog_primary(&tl, 1000u, 1);
    ce_tlog_primary(&tl, 1100u, 0);
    ce_tlog_cam(&tl, 1150u, 0, 1);
    ce_tlog_tdc(&tl, 1160u);
    ce_tlog_coil(&tl, 1170u, 0, 1);
    ce_tlog_inj(&tl, 1180u, 0, 1);
    ce_tlog_acr(&tl, 1190u, 1);
    ce_tlog_primary(&tl, 1200u, 1);
    b = ce_tlog_flush(&tl);
    CHECK(b != 0);
    EQ(b->n, 2);
    EQ(ent_ts(b, 1), 200);
    /* the falling edge was seen by the state: level 1 again, the other bits did not log but
       are in the state */
    EQ(ent_flags(b, 1) & CE_TLF_PRI, CE_TLF_PRI);
    EQ(ent_flags(b, 1) & CE_TLF_CAM1, CE_TLF_CAM1);
    EQ(b->ent[(size_t)CE_TL_PACKET + 2], 1);           /* coil 1 */
    EQ(b->ent[(size_t)CE_TL_PACKET + 1], 1);           /* injector 1 */
    ce_tlog_return(&tl, b);

    /* TDC toggles, the camshaft gives the trigger flag, and the sniffer gate stops it all */
    ce_tlog_init(&tl);
    ce_tlog_enable(&tl, CE_TLM_FULL);
    ce_tlog_tdc(&tl, 10u);
    ce_tlog_tdc(&tl, 20u);
    ce_tlog_cam(&tl, 30u, 1, 1);
    ce_tlog_cam(&tl, 35u, 4, 1);                       /* no such cam: nothing */
    ce_tlog_slow(&tl, tcf(2500u), 2500u, 0u);                          /* rpm < threshold is false at 2500 */
    ce_tlog_primary(&tl, 40u, 1);
    ce_tlog_slow(&tl, tcf(2500u), 100u, 0u);
    b = ce_tlog_flush(&tl);
    EQ(b->n, 3);
    EQ(ent_flags(b, 0) & CE_TLF_TDC, CE_TLF_TDC);
    EQ(ent_flags(b, 1) & CE_TLF_TDC, 0);
    EQ(ent_flags(b, 2) & (CE_TLF_CAM2 | CE_TLF_TRIG), CE_TLF_CAM2 | CE_TLF_TRIG);
    ce_tlog_return(&tl, b);

    /* a clock that wraps: the buffer's start is 64 bit */
    ce_tlog_init(&tl);
    ce_tlog_enable(&tl, CE_TLM_FULL);
    ce_tlog_primary(&tl, 0xFFFFFF00UL, 1);
    ce_tlog_primary(&tl, 0x00000100UL, 0);
    b = ce_tlog_flush(&tl);
    EQ(ent_ts(b, 1), 0x200);
    ce_tlog_return(&tl, b);
}

/* ---- CSV, rusEFI test_tooth_logger.cpp */
static char csv[24000];

static void put_entry(ce_tl_buf *b, unsigned i, p_u32 ts, unsigned flags, unsigned coil,
                      unsigned inj, unsigned acr)
{
    unsigned char *e = b->ent + (size_t)i * CE_TL_PACKET;

    e[0] = (unsigned char)acr;
    e[1] = (unsigned char)inj;
    e[2] = (unsigned char)coil;
    e[3] = (unsigned char)flags;
    p_store_u32be(e + 4, ts);
}

static void test_csv(void)
{
    static ce_tl_buf b;
    int n, total;
    unsigned i;
    char *row1;
    static const char head[] =
        "Time[s], Phase, Primary, Cam 1, Cam 2, Cam 3, Cam 4, Sync, TDC, Coils, Injectors, ACR, "
        "VBatt, ET, InstantMAP, TPS\r\n";

    /* WriteCsvHeader */
    n = ce_tlog_csv_header(csv, sizeof(csv));
    EQ(n, (long)strlen(head));
    CHECK(memcmp(csv, head, (size_t)n) == 0);
    EQ(ce_tlog_csv_header(csv, 10), -1);

    /* WriteCsvRows */
    memset(&b, 0, sizeof(b));
    b.n = 2;
    b.start = 0;
    b.snap[0].vbatt = 1234;
    b.snap[0].et = ce_tl_enc_et(568);                  /* 56.78 -> 57 C */
    b.snap[0].map = 10125;
    b.snap[0].tps = ce_tl_enc_tps(432);                /* 43.21 -> 43.0 % */
    b.snap[0].phase = 4938;                            /* 123.45 deg */
    b.snap[1].vbatt = 1350;
    b.snap[1].et = ce_tl_enc_et(572);
    b.snap[1].map = 4575;
    b.snap[1].tps = ce_tl_enc_tps(1000);
    b.snap[1].phase = -40;                             /* unknown: -1 */
    put_entry(&b, 0, 1000002u, CE_TLF_PRI | CE_TLF_SYNC, 3, 5, 1);
    put_entry(&b, 1, 2000500u, CE_TLF_CAM1 | CE_TLF_CAM2 | CE_TLF_TDC, 0, 0, 0);
    total = ce_tlog_csv_buffer(&b, csv, sizeof(csv));
    CHECK(total > 0);
    EQ(total, (long)strlen(csv));
    row1 = strstr(csv, "\r\n");
    CHECK(row1 != 0);
    CHECK(memcmp(csv, "1.000002, 123.45, 1", 19) == 0);
    CHECK(memcmp(row1 + 2, "2.000500, -1.00, 0", 18) == 0);
    CHECK(strstr(csv, "12.34, 57.00, 101.25, 43.00\r\n") != 0);
    CHECK(strstr(csv, "13.50, 57.00, 45.75, 100.00\r\n") != 0);
    /* the whole rows, spelt out in rusEFI's "%d.%06d, %.2f, %d, ..." order */
    CHECK(memcmp(csv, "1.000002, 123.45, 1, 0, 0, 0, 0, 1, 0, 3, 5, 1, 12.34, 57.00, 101.25, 43.00\r\n",
                 77) == 0);
    CHECK(strcmp(row1 + 2, "2.000500, -1.00, 0, 1, 1, 0, 0, 0, 1, 0, 0, 0, 13.50, 57.00, 45.75, 100.00\r\n") == 0);
    t_mix((const unsigned char *)csv, (size_t)total);

    /* WriteCsvRowsRecoverAbsoluteTime */
    memset(&b, 0, sizeof(b));
    b.n = 3;
    b.start = 100000000u;
    put_entry(&b, 0, 0u, 0, 0, 0, 0);
    put_entry(&b, 1, 1000002u, 0, 0, 0, 0);
    put_entry(&b, 2, 4999999u, 0, 0, 0, 0);
    total = ce_tlog_csv_buffer(&b, csv, sizeof(csv));
    CHECK(total > 0);
    CHECK(memcmp(csv, "100.000000, ", 12) == 0);
    row1 = strstr(csv, "\r\n") + 2;
    CHECK(memcmp(row1, "101.000002, ", 12) == 0);
    row1 = strstr(row1, "\r\n") + 2;
    CHECK(memcmp(row1, "104.999999, ", 12) == 0);
    EQ(strstr(row1, "\r\n") + 2 - csv, total);

    /* WriteCsvFullBuffer: one row per entry, the last one at 4.98 s */
    memset(&b, 0, sizeof(b));
    b.n = CE_TL_ENTRIES;
    for (i = 0; i < CE_TL_ENTRIES; i++)
        put_entry(&b, i, i * 20000u, (i % 2u) == 0u ? CE_TLF_PRI : 0u, 0, 0, 0);
    total = ce_tlog_csv_buffer(&b, csv, sizeof(csv));
    CHECK(total > 0);
    CHECK(memcmp(csv, "0.000000, ", 10) == 0);
    n = 0;
    for (row1 = csv; (row1 = strstr(row1, "\r\n")) != 0; row1 += 2)
        n++;
    EQ(n, CE_TL_ENTRIES);
    CHECK(strstr(csv, "4.980000, ") != 0);
    /* it does not fit: -1, nothing half written is reported */
    EQ(ce_tlog_csv_buffer(&b, csv, 100), -1);
}

/* ---------------------------------------------------------------- the protocol */

static unsigned char tp[CE_PAGE_SIZE];
static int tp_changed, tp_burns, exec_n;
static char exec_line[CE_TS_RXMAX];
static int test_err_code;
static const char *test_err;

static void h_och(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    size_t i;

    (void)ctx;
    for (i = 0; i < n; i++)
        buf[i] = (unsigned char)((off + i) & 0xFFu);
}

/* the settings page 1 as bytes (the platform's page hooks, ce_ts.h) */
static void h_prd(void *ctx, int pg, size_t off, unsigned char *out, size_t n)
{
    (void)ctx;
    if (pg == CE_PG_SET1)
        memcpy(out, tp + off, n);
    else
        memset(out, 0, n);
}

static int h_pwr(void *ctx, int pg, size_t off, const unsigned char *in, size_t n)
{
    (void)ctx;
    if (pg != CE_PG_SET1)
        return CE_TS_RANGE;
    memcpy(tp + off, in, n);
    tp_changed++;
    return CE_TS_OK;
}

static int h_burn(void *ctx, int pg)
{
    (void)ctx;
    (void)pg;
    tp_burns++;
    return CE_TS_BURN_OK;
}

static p_u32 h_uptime(void *ctx)
{
    (void)ctx;
    return 42u;
}

static const char *h_error(void *ctx, int *code)
{
    (void)ctx;
    *code = test_err_code;
    return test_err;
}

static ce_con con;
static ce_logc conlog;

static size_t h_text(void *ctx, unsigned char *buf, size_t max)
{
    (void)ctx;
    return ce_logc_drain(&conlog, buf, max, max);
}

static void h_exec(void *ctx, char *line)
{
    (void)ctx;
    exec_n++;
    strcpy(exec_line, line);
    (void)ce_con_line(&con, line);
}

static int h_board(void *ctx, const unsigned char *in, size_t n, unsigned char *out, size_t max)
{
    (void)ctx;
    if (n < 1 || in[0] != 0x42u || max < 3u)
        return -1;
    out[0] = 'o';
    out[1] = 'k';
    out[2] = (unsigned char)n;
    return 3;
}

static int h_boot(void *ctx)
{
    (void)ctx;
    return 1;
}

static size_t frame(unsigned char *buf, const unsigned char *cmd, size_t n)
{
    ce_wr16be(buf, (p_u32)n);
    memcpy(buf + 2, cmd, n);
    p_store_u32be(buf + 2 + n, ce_crc32(0, cmd, n));
    return n + 6;
}

/* send one framed command; returns the status byte of the response (-1 if there is none,
   -2 if the response is not a good frame), the data after it in out/outn */
static int xfer(ce_ts *s, const unsigned char *cmd, size_t n, unsigned char *out, size_t *outn)
{
    unsigned char buf[CE_TS_RXMAX];
    static unsigned char rx[CE_OCH_SIZE + 2100];        /* longer than any response */
    size_t len, m = frame(buf, cmd, n);
    int st;

    s->txn = 0;
    ce_ts_rx(s, buf, m, 1000u);
    while (s->txn == 0 && s->k_on)              /* a page CRC is worked on per ce_ts_tick */
        ce_ts_tick(s, 1000u);
    if (s->txn == 0)
        return -1;
    m = ts_take(s, rx, sizeof(rx));
    len = (size_t)ce_rd16be(rx);
    if (len + 6 != m || p_load_u32be(rx + 2 + len) != ce_crc32(0, rx + 2, len))
        return -2;
    st = rx[2];
    if (out) {
        memcpy(out, rx + 3, len - 1);
        *outn = len - 1;
    }
    t_mix(rx, m);
    return st;
}

static unsigned char rsp[CE_OCH_SIZE + 2100];

static int cmd1(ce_ts *s, int c, size_t *n)
{
    unsigned char cmd[1];

    cmd[0] = (unsigned char)c;
    return xfer(s, cmd, 1, rsp, n);
}

/* raw bytes in, raw bytes out (probes) */
static size_t raw(ce_ts *s, const char *in, size_t n)
{
    s->txn = 0;
    ce_ts_rx(s, (const unsigned char *)in, n, 2000u);
    n = s->txn;
    s->txn = 0;
    return n;
}

static void cmd_setx(ce_con *c, p_s32 v)
{
    ce_con_printf(c, "set_x %ld", (long)v);
}

#define MSG(text) CE_LOGC_PROTOCOL_MSG CE_LOGC_DELIMITER text CE_LOGC_DELIMITER   /* a line of rusEFI's text log */

static void test_ts_commands(void)
{
    static ce_ts s;
    ce_ts_hooks h;
    unsigned char cmd[300], tmp[300];
    size_t n, i;
    int st;
    p_u32 crc, prev;

    /* rusEFI testWriteCrc: code 2, payload "123" frames to 00 04 02 31 32 33 FC 44 AD 57 */
    cmd[0] = 2;
    memcpy(cmd + 1, "123", 3);
    n = frame(tmp, cmd, 4);
    EQ(n, 10);
    EQ(tmp[0], 0);
    EQ(tmp[1], 4);
    EQ(tmp[2], 2);
    CHECK(memcmp(tmp + 3, "123", 3) == 0);
    EQ(tmp[6], 252);
    EQ(tmp[7], 68);
    EQ(tmp[8], 173);
    EQ(tmp[9], 87);

    memset(&h, 0, sizeof(h));
    memset(tp, 0, sizeof(tp));
    h.page_read = h_prd;
    h.page_write = h_pwr;
    h.page_size[0] = sizeof(tp);
    h.signature = "cefi test sig";
    h.och = h_och;
    h.burn = h_burn;
    h.och_size = CE_OCH_SIZE;
    h.version = "cefi v1@123";
    h.build = "Dec  8 2026";
    h.uptime = h_uptime;
    h.error = h_error;
    h.text = h_text;
    h.exec = h_exec;
    h.bootloader = h_boot;
    h.board = h_board;
    h.tlog = &tl;
    h.scatter = 1;
    ce_tlog_init(&tl);
    ce_logc_init(&conlog);
    ce_con_init(&con, &conlog, 0, 0);
    ce_con_add_standard(&con);
    CHECK(ce_con_add_i(&con, "set_x", cmd_setx));
    ce_ts_init(&s, &h);
    test_err = "";
    test_err_code = 0;

    /* plain probes: unframed answers */
    EQ(raw(&s, "Q", 1), 13);
    CHECK(memcmp(s.tx, "cefi test sig", 13) == 0);
    EQ(raw(&s, "F", 1), 3);
    CHECK(memcmp(s.tx, "001", 3) == 0);
    n = raw(&s, "t", 1);
    CHECK(n > 20);
    s.tx[n] = 0;
    CHECK(strcmp((const char *)s.tx, "cefi test sig 0 1 uptime=42s Dec  8 2026 ts_p_alive\r\n") == 0);
    n = raw(&s, "T", 1);
    s.tx[n] = 0;
    CHECK(strstr((const char *)s.tx, "sig 0 2 uptime=42s") != 0);
    EQ(raw(&s, "x", 1), 0);                            /* anything else is skipped */

    /* Q, S, F, V, e framed */
    st = cmd1(&s, 'Q', &n);
    EQ(st, CE_TS_OK);
    CHECK(n == 13 && memcmp(rsp, "cefi test sig", 13) == 0);
    st = cmd1(&s, 'S', &n);
    EQ(st, CE_TS_OK);
    st = cmd1(&s, 'F', &n);
    CHECK(n == 3 && memcmp(rsp, "001", 3) == 0);
    st = cmd1(&s, 'V', &n);
    EQ(st, CE_TS_OK);
    EQ(n, 12);                                         /* with its NUL, as rusEFI sends it */
    CHECK(strcmp((const char *)rsp, "cefi v1@123") == 0);
    st = cmd1(&s, 'e', &n);
    EQ(st, CE_TS_OK);
    EQ(n, 0);
    test_err = "no trigger input";
    test_err_code = 7;
    st = cmd1(&s, 'e', &n);
    CHECK(n == 16 && memcmp(rsp, "no trigger input", 16) == 0);
    st = cmd1(&s, 't', &n);                            /* framed, the test line is unframed text */
    EQ(st, -2);
    test_err = "";
    test_err_code = 0;

    /* O with offset and count; with none: the whole block; A: the same; out of range */
    cmd[0] = 'O';
    ce_wr16le(cmd + 1, 10);
    ce_wr16le(cmd + 3, 3);
    st = xfer(&s, cmd, 5, rsp, &n);
    EQ(st, CE_TS_OK);
    CHECK(n == 3 && rsp[0] == 10 && rsp[2] == 12);
    st = cmd1(&s, 'O', &n);
    EQ(st, CE_TS_OK);
    EQ(n, CE_OCH_SIZE);
    EQ(rsp[CE_OCH_SIZE - 1], (CE_OCH_SIZE - 1) & 0xFF);
    st = cmd1(&s, 'A', &n);
    EQ(st, CE_TS_OK);
    EQ(n, CE_OCH_SIZE);
    ce_wr16le(cmd + 1, CE_OCH_SIZE - 2);
    ce_wr16le(cmd + 3, 4);
    EQ(xfer(&s, cmd, 5, rsp, &n), CE_TS_RANGE);        /* cmdOutputChannels: too much outputs */

    /* page write, read back, CRC of a range (k) and with 32-bit arguments (K, '(') */
    cmd[0] = 'C';
    ce_wr16le(cmd + 1, 0);
    ce_wr16le(cmd + 3, 100);
    ce_wr16le(cmd + 5, 4);
    cmd[7] = 1;
    cmd[8] = 2;
    cmd[9] = 3;
    cmd[10] = 4;
    EQ(xfer(&s, cmd, 11, rsp, &n), CE_TS_OK);
    EQ(tp_changed, 1);
    EQ(tp[103], 4);
    cmd[0] = 'R';
    EQ(xfer(&s, cmd, 7, rsp, &n), CE_TS_OK);
    CHECK(n == 4 && rsp[0] == 1 && rsp[3] == 4);
    cmd[0] = 'k';
    ce_wr16le(cmd + 3, 0);
    ce_wr16le(cmd + 5, CE_PAGE_SIZE);
    EQ(xfer(&s, cmd, 7, rsp, &n), CE_TS_OK);
    crc = ce_crc32(0, tp, CE_PAGE_SIZE);
    CHECK(n == 4 && p_load_u32be(rsp) == crc);
    cmd[0] = 'K';
    p_store_u32le(cmd + 1, 0u);
    p_store_u32le(cmd + 5, 100u);
    p_store_u32le(cmd + 9, 4u);
    EQ(xfer(&s, cmd, 13, rsp, &n), CE_TS_OK);
    CHECK(n == 4 && p_load_u32be(rsp) == ce_crc32(0, tp + 100, 4));
    cmd[0] = '(';
    EQ(xfer(&s, cmd, 13, rsp, &n), CE_TS_OK);
    CHECK(n == 4 && rsp[0] == 1 && rsp[3] == 4);
    /* a short '(' or 'K' gets no answer (rusEFI: the size test fails and nothing is sent) */
    EQ(xfer(&s, cmd, 5, rsp, &n), -1);
    cmd[0] = 'K';
    EQ(xfer(&s, cmd, 5, rsp, &n), -1);

    /* writeChunkCountBeyondPayload: a header with no data is an underrun, nothing written */
    memset(tp + 100, 0, 16);
    cmd[0] = 'C';
    ce_wr16le(cmd + 1, 0);
    ce_wr16le(cmd + 3, 100);
    ce_wr16le(cmd + 5, 16);
    EQ(xfer(&s, cmd, 7, rsp, &n), CE_TS_UNDERRUN);
    for (i = 0; i < 16; i++)
        EQ(tp[100 + i], 0);
    memset(cmd + 7, 0x5A, 16);
    EQ(xfer(&s, cmd, 23, rsp, &n), CE_TS_OK);
    for (i = 0; i < 16; i++)
        EQ(tp[100 + i], 0x5A);

    /* outOfRange*SendsExactlyOneError: 0xFFFF bytes is one 7-byte error frame, counted once */
    prev = s.st.err_range;
    cmd[0] = 'R';
    ce_wr16le(cmd + 3, 0);
    ce_wr16le(cmd + 5, 0xFFFFu);
    s.txn = 0;
    n = frame(tmp, cmd, 7);
    ce_ts_rx(&s, tmp, n, 3000u);
    EQ(s.txn, 7);
    EQ(s.tx[2], CE_TS_RANGE);
    s.txn = 0;
    EQ(s.st.err_range - prev, 1);
    cmd[0] = 'k';
    n = frame(tmp, cmd, 7);
    ce_ts_rx(&s, tmp, n, 3001u);
    EQ(s.txn, 7);
    EQ(s.tx[2], CE_TS_RANGE);
    s.txn = 0;
    cmd[0] = 'C';
    n = frame(tmp, cmd, 7);
    ce_ts_rx(&s, tmp, n, 3002u);
    EQ(s.txn, 7);
    EQ(s.tx[2], CE_TS_UNDERRUN);                       /* no data behind a count of 0xFFFF */
    s.txn = 0;
    /* a page that does not exist */
    cmd[0] = 'R';
    ce_wr16le(cmd + 1, 3);
    ce_wr16le(cmd + 5, 4);
    EQ(xfer(&s, cmd, 7, rsp, &n), CE_TS_RANGE);
    cmd[0] = 'B';
    EQ(xfer(&s, cmd, 3, rsp, &n), CE_TS_RANGE);        /* ERROR: Burn invalid page */
    ce_wr16le(cmd + 1, 0);
    EQ(xfer(&s, cmd, 3, rsp, &n), CE_TS_BURN_OK);
    EQ(tp_burns, 1);

    /* the scatter page: 128 entries, a 3-bit type and a 13-bit offset (TS_PAGE_SCATTER_OFFSETS) */
    cmd[0] = 'C';
    ce_wr16le(cmd + 1, CE_TS_SCATTER_PAGE);
    ce_wr16le(cmd + 3, 0);
    ce_wr16le(cmd + 5, 8);
    ce_wr16le(cmd + 7, (p_u32)((1u << 13) | 5u));     /* 1 byte at 5 */
    ce_wr16le(cmd + 9, (p_u32)((2u << 13) | 8u));     /* 2 bytes at 8 */
    ce_wr16le(cmd + 11, (p_u32)((3u << 13) | 32u));   /* 4 bytes at 32 */
    ce_wr16le(cmd + 13, (p_u32)((4u << 13) | 64u));   /* 8 bytes at 64 */
    EQ(xfer(&s, cmd, 15, rsp, &n), CE_TS_OK);
    st = cmd1(&s, '9', &n);
    EQ(st, CE_TS_OK);
    EQ(n, 1 + 2 + 4 + 8);
    EQ(s.txn, 0);
    CHECK(rsp[0] == 5 && rsp[1] == 8 && rsp[2] == 9 && rsp[3] == 32 && rsp[6] == 35);
    CHECK(rsp[7] == 64 && rsp[14] == 71);
    /* the frame itself: 2 + 1 + 15 + 4 = 22 bytes, length 16 */
    n = frame(tmp, (const unsigned char *)"9", 1);
    s.txn = 0;
    ce_ts_rx(&s, tmp, n, 3003u);
    EQ(s.txn, 22);
    EQ(s.tx[0], 0);
    EQ(s.tx[1], 16);
    EQ(s.tx[2], CE_TS_OK);
    s.txn = 0;
    /* page 2 read back and burned */
    cmd[0] = 'R';
    ce_wr16le(cmd + 5, 4);
    EQ(xfer(&s, cmd, 7, rsp, &n), CE_TS_OK);
    EQ(n, 4);
    cmd[0] = 'B';
    EQ(xfer(&s, cmd, 3, rsp, &n), CE_TS_BURN_OK);
    /* scatterReadRejectsOversizedEntryType (#10155): a type 5..7 anywhere is one error */
    cmd[0] = 'C';
    ce_wr16le(cmd + 3, 10);
    ce_wr16le(cmd + 5, 2);
    ce_wr16le(cmd + 7, 7u << 13);
    EQ(xfer(&s, cmd, 9, rsp, &n), CE_TS_OK);
    prev = s.st.err_range;
    n = frame(tmp, (const unsigned char *)"9", 1);
    ce_ts_rx(&s, tmp, n, 3004u);
    EQ(s.txn, 7);
    EQ(s.tx[2], CE_TS_RANGE);
    s.txn = 0;
    EQ(s.st.err_range - prev, 1);

    /* L, j, E, G */
    st = cmd1(&s, 'L', &n);
    CHECK(st == CE_TS_OK && n == 1 && rsp[0] == 1);
    cmd[0] = 'j';
    cmd[1] = 0x42;
    cmd[2] = 9;
    st = xfer(&s, cmd, 3, rsp, &n);
    CHECK(st == CE_TS_OK && n == 3 && rsp[0] == 'o' && rsp[2] == 2);
    cmd[1] = 0x41;
    EQ(xfer(&s, cmd, 3, rsp, &n), CE_TS_UNKNOWN);
    cmd[0] = 'E';
    memcpy(cmd + 1, "  echo 5  ", 10);
    EQ(xfer(&s, cmd, 11, rsp, &n), CE_TS_OK);
    EQ(exec_n, 1);
    CHECK(strcmp(exec_line, "echo 5") == 0);           /* trimmed, as handleExecuteCommand */
    memcpy(cmd + 1, "set_x 7", 7);
    EQ(xfer(&s, cmd, 8, rsp, &n), CE_TS_OK);
    memcpy(cmd + 1, "nosuch", 6);
    EQ(xfer(&s, cmd, 7, rsp, &n), CE_TS_OK);
    st = cmd1(&s, 'G', &n);
    EQ(st, CE_TS_OK);
    rsp[n] = 0;
    CHECK(strcmp((const char *)rsp,
                 MSG("got value: 5") MSG("confirmation_echo 5:6") MSG("set_x 7") MSG("confirmation_set_x 7:7")
                 MSG("unknown command [nosuch]") MSG("failed to handle command [nosuch]")) == 0);
    st = cmd1(&s, 'G', &n);
    CHECK(st == CE_TS_OK && n == 0);                   /* drained */

    /* an unknown command: an error in sync, and then out of sync until a good frame */
    EQ(cmd1(&s, 'z', &n), CE_TS_UNKNOWN);              /* '4' and 'z' are unknown in rusEFI too */
    EQ(cmd1(&s, '4', &n), -1);                         /* out of sync: silent */
    EQ(cmd1(&s, '_', &n), -1);                         /* perf trace: not supported here */
    EQ(cmd1(&s, 'Q', &n), CE_TS_OK);                   /* in sync again */
    /* a bad CRC is reported in sync, then silent */
    n = frame(tmp, (const unsigned char *)"Q", 1);
    tmp[n - 1] ^= 1u;
    s.txn = 0;
    ce_ts_rx(&s, tmp, n, 3005u);
    EQ(s.txn, 7);
    EQ(s.tx[2], CE_TS_CRC_ERR);
    s.txn = 0;
    ce_ts_rx(&s, tmp, n, 3006u);
    EQ(s.txn, 0);
    EQ(cmd1(&s, 'Q', &n), CE_TS_OK);
    /* garbage in front of a frame is skipped while out of sync */
    s.in_sync = 0;
    tmp[0] = 0x77;
    tmp[1] = 0x00;
    n = frame(tmp + 2, (const unsigned char *)"Q", 1);
    s.txn = 0;
    ce_ts_rx(&s, tmp, n + 2, 3007u);
    EQ(s.txn, 2 + 1 + 13 + 4);
    s.txn = 0;
    /* a size that is too big is an out-of-range error in sync */
    tmp[0] = 0x01;
    tmp[1] = 0xF0;
    ce_ts_rx(&s, tmp, 2, 3008u);
    EQ(s.txn, 7);
    EQ(s.tx[2], CE_TS_RANGE);
    s.txn = 0;
    s.rxn = 0;
    /* a frame cut short is an underrun after 200 ms of silence, in sync */
    EQ(cmd1(&s, 'Q', &n), CE_TS_OK);
    n = frame(tmp, (const unsigned char *)"Q", 1);
    ce_ts_rx(&s, tmp, 4, 5000u);
    EQ(s.txn, 0);
    ce_ts_tick(&s, 5300u);
    EQ(s.txn, 7);
    EQ(s.tx[2], CE_TS_UNDERRUN);
    s.txn = 0;
    EQ(s.rxn, 0);
    CHECK(s.st.err_underrun >= 2u);
    CHECK(s.st.total > 20u && s.st.output >= 3u && s.st.crc32_check >= 2u);
}

static void test_ts_logger(void)
{
    static ce_ts s;
    static ce_tl_buf copy;
    ce_ts_hooks h;
    unsigned char cmd[8];
    size_t n;
    int st;
    unsigned k;

    /* without a logger: 'l' is a command nobody knows, '8' is "out of range" */
    memset(&h, 0, sizeof(h));
    h.page_read = h_prd;
    h.page_write = h_pwr;
    h.page_size[0] = sizeof(tp);
    h.signature = "x";
    h.och = h_och;
    ce_ts_init(&s, &h);
    cmd[0] = 'l';
    cmd[1] = CE_TL_ENABLE;
    EQ(cmd1(&s, 'Q', &n), CE_TS_OK);
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_UNKNOWN);
    EQ(cmd1(&s, 'Q', &n), CE_TS_OK);
    EQ(cmd1(&s, '8', &n), CE_TS_RANGE);

    h.tlog = &tl;
    ce_tlog_init(&tl);
    ce_ts_init(&s, &h);
    EQ(cmd1(&s, 'Q', &n), CE_TS_OK);

    /* l 3 with the logger off: no buffer, out of range */
    cmd[1] = CE_TL_READ;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_RANGE);
    /* l 1: start; the entries of a full buffer come out of l 3 as 2000 bytes */
    cmd[1] = CE_TL_ENABLE;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_OK);
    CHECK(ce_tlog_is_enabled(&tl));
    for (k = 0; k < CE_TL_ENTRIES; k++)
        ce_tlog_primary(&tl, 10000u + k * 50u, (int)(k & 1u));
    CHECK(ce_tlog_ready(&tl));
    cmd[1] = CE_TL_READ;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_OK);
    EQ(n, CE_TL_ENTRIES * CE_TL_PACKET);
    EQ(rsp[3], 0);                                     /* entry 0: primary low */
    EQ(rsp[(CE_TL_PACKET) + 3], 1);                    /* entry 1: high */
    EQ(p_load_u32be(rsp + 4 + CE_TL_PACKET), 50);      /* 50 us later */
    EQ(p_load_u32be(rsp + 4 + 249 * CE_TL_PACKET), 249 * 50);
    CHECK(!ce_tlog_ready(&tl));
    /* the next read has nothing */
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_RANGE);
    /* l 7 while running does not change the mode; l 2 stops it, whatever the mode */
    cmd[1] = CE_TL_PRI_ENABLE;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_OK);
    EQ(tl.mode, CE_TLM_FULL);
    cmd[1] = CE_TL_DISABLE;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_OK);
    CHECK(!ce_tlog_is_enabled(&tl));
    cmd[1] = CE_TL_PRI_ENABLE;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_OK);
    EQ(tl.mode, CE_TLM_PRIMARY);
    /* '8' while the primary tooth logger runs: busy, out of range */
    EQ(cmd1(&s, '8', &n), CE_TS_RANGE);
    cmd[1] = CE_TL_DISABLE;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_OK);
    CHECK(!ce_tlog_is_enabled(&tl));
    /* an unknown sub-command, or none, is not answered */
    cmd[1] = 99;
    EQ(xfer(&s, cmd, 2, rsp, &n), -1);
    EQ(xfer(&s, cmd, 1, rsp, &n), -1);
    EQ(cmd1(&s, 'Q', &n), CE_TS_OK);                   /* the stream is still in step */

    /* '8': starts the composite logger if it is off, and hands over a buffer when there is one */
    st = cmd1(&s, '8', &n);
    EQ(st, CE_TS_RANGE);                               /* nothing yet */
    CHECK(ce_tlog_is_enabled(&tl));
    EQ(tl.mode, CE_TLM_FULL);
    for (k = 0; k < CE_TL_ENTRIES; k++)
        ce_tlog_primary(&tl, 90000u + k * 10u, 1);
    st = cmd1(&s, '8', &n);
    EQ(st, CE_TS_OK);
    EQ(n, CE_TL_ENTRIES * CE_TL_PACKET);
    memcpy(copy.ent, rsp, n);
    t_mix(copy.ent, n);
    /* it works through the 5 s staleness too: a part-filled buffer is posted at the next event */
    ce_tlog_primary(&tl, 200000u, 1);
    ce_tlog_primary(&tl, 6500000u, 1);
    st = cmd1(&s, '8', &n);
    EQ(st, CE_TS_OK);
    EQ(n, 1 * CE_TL_PACKET);
    cmd[0] = 'l';
    cmd[1] = CE_TL_DISABLE;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_OK);
}

/* 1 if an output channel lies across byte `at` of the block */
static int splits(size_t at)
{
    int i;
    size_t f, n;

    for (i = 0; i < ce_och_nfields; i++) {
        f = (size_t)ce_och_fields[i].offset;
        n = ce_och_fields[i].type[1] == '0' ? 1u : ce_och_fields[i].type[1] == '1' ? 2u : 4u;
        if (f < at && at < f + n)
            return 1;
    }
    return 0;
}

/* Long responses go out in pieces (writeCrcPacketLarge): a piece fits tx, output channel values are
   not cut in two, input waits, a tooth buffer is held until its last piece is in tx, and two
   channels at work on the same logger and channels do not disturb each other. */
static void test_ts_long(void)
{
    static ce_ts s, v;
    static unsigned char a[CE_OCH_SIZE + 2100], b[CE_OCH_SIZE + 2100];
    ce_ts_hooks h;
    unsigned char cmd[300], f[300];
    size_t n, m, an = 0, bn = 0, pieces = 0, at = 0, i;
    unsigned k;

    memset(&h, 0, sizeof(h));
    h.page_read = h_prd;
    h.page_write = h_pwr;
    h.page_size[0] = sizeof(tp);
    h.signature = "long";
    h.och = h_och;
    h.och_size = CE_OCH_SIZE;
    h.tlog = &tl;
    h.scatter = 1;
    ce_tlog_init(&tl);
    ce_ts_init(&s, &h);
    ce_ts_init(&v, &h);

    /* the whole block from an odd offset, with the next command behind it */
    cmd[0] = 'O';
    ce_wr16le(cmd + 1, 3);
    ce_wr16le(cmd + 3, CE_OCH_SIZE - 3);
    n = frame(f, cmd, 5);
    cmd[0] = 'S';
    m = frame(f + n, cmd, 1);
    EQ(ce_ts_rx(&s, f, n + m, 10u), n + m);
    EQ(ce_rd16be(s.tx), CE_OCH_SIZE - 3 + 1);
    while (s.txn != 0) {
        size_t data = s.txn - (pieces == 0 ? 3u : 0u) - (ce_ts_more(&s) ? 0u : 4u);

        CHECK(s.txn <= CE_TS_TXMAX);
        memcpy(a + an, s.tx, s.txn);
        an += s.txn;
        at += data;
        if (ce_ts_more(&s)) {
            EQ(splits(3u + at), 0);                     /* cut between two values */
            EQ(ce_ts_rx(&s, f, 4, 500u), 0);            /* no input while the piece is in tx */
        }
        pieces++;
        s.txn = 0;
        if (!ce_ts_more(&s))
            break;
        if (pieces % 2u)                                /* either call makes the next piece */
            ce_ts_tick(&s, 1000u + (p_u32)pieces * 400u);   /* a slow link: the waiting command is kept */
        else
            EQ(ce_ts_rx(&s, f, 4, 1000u + (p_u32)pieces * 400u), 0);
    }
    EQ(at, CE_OCH_SIZE - 3);
    EQ(an, CE_OCH_SIZE - 3 + 7);
    CHECK(pieces >= (CE_OCH_SIZE - 3) / CE_TS_BLOCK);
    EQ(p_load_u32be(a + an - 4), ce_crc32(0, a + 2, an - 6));
    for (i = 0; i < CE_OCH_SIZE - 3 && a[3 + i] == ((i + 3) & 0xFF); i++)
        ;
    EQ(i, CE_OCH_SIZE - 3);
    ce_ts_rx(&s, 0, 0, 5000u);                          /* now the command that waited */
    EQ(s.txn, 2 + 1 + 4 + 4);
    CHECK(memcmp(s.tx + 3, "long", 4) == 0);
    s.txn = 0;

    /* all 128 scatter entries, 8 bytes each: 1024 bytes of data */
    cmd[0] = 'C';
    ce_wr16le(cmd + 1, CE_TS_SCATTER_PAGE);
    ce_wr16le(cmd + 3, 0);
    ce_wr16le(cmd + 5, 256);
    for (k = 0; k < CE_TS_SCATTER_COUNT; k++)
        ce_wr16le(cmd + 7 + 2 * k, (p_u32)((4u << 13) | (8u * k + (k & 1u))));
    EQ(xfer(&s, cmd, 263, rsp, &n), CE_TS_OK);
    EQ(cmd1(&s, '9', &n), CE_TS_OK);
    EQ(n, 8 * CE_TS_SCATTER_COUNT);
    for (k = 0; k < CE_TS_SCATTER_COUNT && rsp[8 * k] == ((8 * k + (k & 1)) & 0xFF); k++)
        ;
    EQ(k, CE_TS_SCATTER_COUNT);

    /* two channels: one sends a tooth buffer while the other reads the channels */
    cmd[0] = 'l';
    cmd[1] = CE_TL_ENABLE;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_OK);
    for (k = 0; k < CE_TL_ENTRIES; k++)
        ce_tlog_primary(&tl, 10000u + k * 50u, (int)(k & 1u));
    cmd[1] = CE_TL_READ;
    n = frame(f, cmd, 2);
    ce_ts_rx(&s, f, n, 6000u);
    CHECK(ce_ts_more(&s));
    EQ(tl.free_n, CE_TL_BUFS - 1);                      /* the buffer stays out until it is read */
    EQ(tl.held, 0);                                     /* but nothing waits for it */
    n = frame(f, (const unsigned char *)"A", 1);
    ce_ts_rx(&v, f, n, 6000u);
    an = bn = 0;
    while (s.txn != 0 || v.txn != 0) {
        memcpy(a + an, s.tx, s.txn);
        an += s.txn;
        s.txn = 0;
        ce_ts_tick(&s, 6001u);
        memcpy(b + bn, v.tx, v.txn);
        bn += v.txn;
        v.txn = 0;
        ce_ts_tick(&v, 6001u);
        EQ(tl.free_n, CE_TL_BUFS - (ce_ts_more(&s) ? 1 : 0));    /* given back with the last piece */
    }
    EQ(an, CE_TL_ENTRIES * CE_TL_PACKET + 7);
    EQ(p_load_u32be(a + an - 4), ce_crc32(0, a + 2, an - 6));
    EQ(p_load_u32be(a + 3 + 4 + 249 * CE_TL_PACKET), 249 * 50);
    EQ(bn, CE_OCH_SIZE + 7);
    EQ(p_load_u32be(b + bn - 4), ce_crc32(0, b + 2, bn - 6));

    /* the link goes away in the middle: the buffer is given back, the next host starts clean */
    for (k = 0; k < CE_TL_ENTRIES; k++)
        ce_tlog_primary(&tl, 90000u + k * 50u, (int)(k & 1u));
    n = frame(f, cmd, 2);
    ce_ts_rx(&s, f, n, 7000u);
    CHECK(ce_ts_more(&s));
    EQ(tl.free_n, CE_TL_BUFS - 1);
    ce_ts_drop(&s);
    EQ(tl.free_n, CE_TL_BUFS);
    CHECK(!ce_ts_more(&s));
    EQ(s.txn, 0);
    ce_ts_tick(&s, 7001u);
    EQ(s.txn, 0);
    EQ(cmd1(&s, 'S', &n), CE_TS_OK);
    EQ(n, 4);
    cmd[1] = CE_TL_DISABLE;
    EQ(xfer(&s, cmd, 2, rsp, &n), CE_TS_OK);
}

static void long_stop(int owner)
{
    (void)owner;
    ce_tlog_disable(&tl, tl.mode);
}

static unsigned char live;                              /* what the live page and channels hold */
static void live_prd(void *ctx, int pg, size_t off, unsigned char *out, size_t n)
{
    (void)ctx;
    (void)pg;
    (void)off;
    memset(out, live, n);
}

/* a tooth read begun: the first of its pieces is in s->tx */
static void tooth_begin(ce_ts *s, p_u32 us, p_u32 ms)
{
    static const unsigned char rd[2] = { 'l', CE_TL_READ };
    unsigned char f[16];
    unsigned k;

    for (k = 0; k < CE_TL_ENTRIES; k++)
        ce_tlog_primary(&tl, us + k * 50u, (int)(k & 1u));
    (void)ce_ts_rx(s, f, frame(f, rd, 2), ms);
    CHECK(ce_ts_more(s));
}

/* Long responses that cannot go on: the host stops reading, the log is stopped under them, the
   tune changes; and the links that are only slow. */
static void test_ts_stall(void)
{
    static ce_ts s;
    static unsigned char a[CE_OCH_SIZE + 2100];
    static ce_bigbuf was;
    ce_ts_hooks h;
    ce_bigbuf *bb;
    ce_tl_buf *sd, *b;
    unsigned char cmd[16], f[32];
    size_t n, an, i, at, left;
    p_u32 ms, errs;
    int bad, k;

    memset(&h, 0, sizeof(h));
    h.page_read = live_prd;
    h.page_write = h_pwr;
    h.page_size[0] = 4000;
    h.signature = "stall";
    h.och = h_och;
    h.och_size = CE_OCH_SIZE;
    h.tlog = &tl;
    ce_tlog_init(&tl);
    ce_ts_init(&s, &h);
    ce_bigbuf_set_stop(long_stop);

    /* the host stops reading a tooth buffer: the trigger check gets the memory all the same */
    EQ(ce_tlog_enable(&tl, CE_TLM_FULL), 1);
    tooth_begin(&s, 10000u, 0u);
    bb = ce_bigbuf_steal(CE_BB_TRIGCHECK);
    CHECK(bb != 0);
    if (!bb)
        return;
    memset(bb, 0x5A, sizeof(*bb));
    errs = s.st.err_other;
    s.txn = 0;                                          /* it reads on: nothing of the new owner's goes out */
    ce_ts_tick(&s, 1u);
    EQ(s.txn, 0);
    CHECK(!ce_ts_more(&s));
    EQ(s.st.err_other, errs + 1);
    for (i = 0; i < sizeof(*bb) && bb->raw[i] == 0x5A; i++)
        ;
    EQ(i, sizeof(*bb));                                 /* and nothing was written there */
    EQ(ce_bigbuf_owner(), CE_BB_TRIGCHECK);
    ce_bigbuf_give(CE_BB_TRIGCHECK);
    EQ(cmd1(&s, 'S', &n), CE_TS_OK);                    /* the channel goes on with the next command */

    /* stopped and started again in between (a second channel, the SD logger), then given to the
       script editor: the same */
    for (k = 0; k < 2; k++) {
        EQ(ce_tlog_enable(&tl, CE_TLM_FULL), 1);
        tooth_begin(&s, 10000u, 0u);
        EQ(ce_tlog_disable(&tl, CE_TLM_FULL), 1);
        EQ(ce_tlog_enable(&tl, k ? CE_TLM_PRIMARY : CE_TLM_FULL), 1);
        if (k) {
            s.txn = 0;                                  /* it reads on while the new log runs */
            (void)ce_ts_rx(&s, f, 0, 1u);
            EQ(s.txn, 0);
            CHECK(!ce_ts_more(&s));
            EQ(tl.free_n, CE_TL_BUFS);                  /* the new log's buffers were not touched */
            EQ(ce_tlog_disable(&tl, CE_TLM_PRIMARY), 1);
            continue;
        }
        EQ(ce_tlog_disable(&tl, CE_TLM_FULL), 1);
        bb = ce_bigbuf_take(CE_BB_LUA_EDIT);
        CHECK(bb != 0);
        if (!bb)
            return;
        memset(bb, 3, sizeof(*bb));
        for (i = 0; i < CE_TL_BUFS; i++)
            bb->tl[i].state = 3 + (int)i;               /* what could pass for a buffer that is out */
        was = *bb;
        ce_ts_drop(&s);                                 /* the host goes away: the editor keeps its text */
        CHECK(memcmp(&was, bb, sizeof(was)) == 0);
        EQ(ce_bigbuf_owner(), CE_BB_LUA_EDIT);
        ce_bigbuf_give(CE_BB_LUA_EDIT);
    }

    /* a buffer the SD writer holds stays its own over a stop and a start, and joins the new log's
       pool when it comes back */
    EQ(ce_tlog_enable(&tl, CE_TLM_FULL), 1);
    for (i = 0; i < CE_TL_ENTRIES; i++)
        ce_tlog_primary(&tl, 10000u + (p_u32)i * 50u, (int)(i & 1u));
    sd = ce_tlog_fetch(&tl);
    CHECK(sd != 0);
    if (!sd)
        return;
    memcpy(a, sd->ent, sizeof(sd->ent));
    EQ(ce_tlog_disable(&tl, CE_TLM_FULL), 1);
    CHECK(ce_bigbuf_steal(CE_BB_TRIGCHECK) == 0);
    EQ(ce_tlog_enable(&tl, CE_TLM_PRIMARY), 1);
    EQ(tl.free_n, CE_TL_BUFS - 1);
    for (i = 0; i < 4 * CE_TL_ENTRIES; i++)
        ce_tlog_primary(&tl, 90000u + (p_u32)i * 70u, 1);
    CHECK(memcmp(a, sd->ent, sizeof(sd->ent)) == 0);
    while ((b = ce_tlog_fetch(&tl)) != 0) {
        CHECK(b != sd);
        ce_tlog_return(&tl, b);
    }
    ce_tlog_return(&tl, sd);
    EQ(tl.held, 0);
    EQ(tl.free_n, CE_TL_BUFS);
    EQ(ce_tlog_disable(&tl, CE_TLM_PRIMARY), 1);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);

    /* a piece nobody takes for a second: the rest is given up, the buffer is back in the log; the
       piece in tx stays, as a driver may be reading it */
    EQ(ce_tlog_enable(&tl, CE_TLM_FULL), 1);
    tooth_begin(&s, 10000u, 5000u);
    n = s.txn;
    ce_ts_tick(&s, 5000u);
    ce_ts_tick(&s, 9000u);                              /* a flash erase between two passes is not the host */
    CHECK(ce_ts_more(&s));
    for (ms = 9001u; ms < 9950u; ms++)
        ce_ts_tick(&s, ms);
    CHECK(ce_ts_more(&s));
    for (; ms < 10050u; ms++)
        ce_ts_tick(&s, ms);
    CHECK(!ce_ts_more(&s));
    EQ(s.txn, n);
    EQ(tl.free_n, CE_TL_BUFS);
    s.txn = 0;
    EQ(cmd1(&s, 'S', &n), CE_TS_OK);
    EQ(ce_tlog_disable(&tl, CE_TLM_FULL), 1);
    ce_bigbuf_set_stop(0);

    /* a slow link is not a stall: 4800 baud, a byte in 2.1 ms */
    cmd[0] = 'A';
    (void)ce_ts_rx(&s, f, frame(f, cmd, 1), 20000u);
    an = at = 0;
    for (ms = 20000u; ms < 60000u && s.txn != 0; ms++) {
        if (ms * 12u / 25u != (ms + 1u) * 12u / 25u && an < sizeof(a)) {
            a[an++] = s.tx[at++];
            if (at == s.txn)
                s.txn = at = 0;
        }
        ce_ts_tick(&s, ms);
    }
    EQ(an, CE_OCH_SIZE + 7);
    EQ(p_load_u32be(a + an - 4), ce_crc32(0, a + 2, an - 6));

    /* a tune read that changes while it goes out: the host sees a bad CRC and asks again */
    for (k = 0; k < 3; k++) {
        size_t cnt = k == 2 ? (size_t)CE_TS_BLOCK : 1000u;

        live = 1;
        cmd[0] = 'R';
        ce_wr16le(cmd + 1, 0);
        ce_wr16le(cmd + 3, 100);
        ce_wr16le(cmd + 5, (p_u32)cnt);
        (void)ce_ts_rx(&s, f, frame(f, cmd, 7), 70000u);
        memcpy(a, s.tx, s.txn);
        an = s.txn;
        s.txn = 0;
        EQ(ce_ts_more(&s), k != 2);                     /* what TunerStudio asks for is one piece */
        if (k)
            live = 2;
        ce_ts_tick(&s, 70001u);
        an += ts_take(&s, a + an, sizeof(a) - an);
        EQ(an, cnt + 7u);
        EQ(p_load_u32be(a + an - 4) == ce_crc32(0, a + 2, an - 6), k != 1);
    }

    /* no output channel is cut in two, from any offset */
    bad = 0;
    for (at = 0; at < CE_OCH_SIZE; at++) {
        cmd[0] = 'O';
        ce_wr16le(cmd + 1, (p_u32)at);
        ce_wr16le(cmd + 3, (p_u32)(CE_OCH_SIZE - at));
        (void)ce_ts_rx(&s, f, frame(f, cmd, 5), 80000u);
        left = at;
        for (i = 0; s.txn != 0; i++) {
            left += s.txn - (i == 0 ? 3u : 0u) - (ce_ts_more(&s) ? 0u : 4u);
            s.txn = 0;
            if (ce_ts_more(&s)) {
                bad += splits(left);
                ce_ts_tick(&s, 80000u);
            }
        }
        if (left != CE_OCH_SIZE)
            bad++;
    }
    EQ(bad, 0);
}

/* ---------------------------------------------------------------- console */

static size_t con_read(ce_logc *l, unsigned char *out, size_t max)
{
    size_t n = ce_logc_drain(l, out, max - 1u, max - 1u);

    out[n] = 0;
    return n;
}

static void test_console(void)
{
    static ce_con c;
    static ce_logc l;
    static unsigned char out[CE_LOGC_LINES * CE_LOGC_LINE];
    size_t n;
    int i;

    ce_logc_init(&l);
    ce_con_init(&c, &l, 0, 0);
    ce_con_add_standard(&c);
    CHECK(ce_con_add_i(&c, "set_x", cmd_setx));
    EQ(ce_con_line(&c, "echo 239"), 0);
    EQ(ce_con_line(&c, "echo  240"), 0);
    EQ(ce_con_line(&c, "set_x"), -1);                  /* wrong number of parameters */
    EQ(ce_con_line(&c, "   "), -1);
    EQ(ce_con_line(&c, "echo 1 2"), -1);
    EQ(ce_con_line(&c, "echo \"abc"), -1);             /* an open quote is invalid input */
    n = con_read(&l, out, sizeof(out));
    CHECK(strcmp((const char *)out,
                 MSG("got value: 239") MSG("confirmation_echo 239:8")
                 MSG("got value: 240") MSG("confirmation_echo  240:9")
                 MSG("Incorrect argument count 0, expected 1") MSG("failed to handle command [set_x]")
                 MSG("invalid input") MSG("failed to handle command [   ]")
                 MSG("Incorrect argument count 2, expected 1") MSG("failed to handle command [echo 1 2]")
                 MSG("invalid input") MSG("failed to handle command [echo \"abc]")) == 0);
    t_mix(out, n);
    EQ(ce_con_line(&c, "help"), 0);
    (void)con_read(&l, out, sizeof(out));
    CHECK(strstr((const char *)out, MSG("14 actions available")) == (const char *)out);
    while (strstr((const char *)out, "wiki.rusefi.com") == 0 && ce_logc_pending(&l) > 0u) {
        CHECK(strstr((const char *)out, "confirmation_") == 0);       /* the last line */
        (void)con_read(&l, out, sizeof(out));                         /* 16 lines a packet */
    }
    CHECK(strstr((const char *)out, MSG("  set_x: 1 parameters")) != 0);
    CHECK(strstr((const char *)out, "wiki.rusefi.com") != 0);
    while (ce_logc_pending(&l) > 0u)
        (void)con_read(&l, out, sizeof(out));
    EQ(ce_con_line(&c, "hello"), 0);
    n = con_read(&l, out, sizeof(out));
    CHECK(n > 10 && memcmp(out, "msg`*** ", 8) == 0);
    /* the pool drops what does not fit and counts it */
    for (i = 0; i < 100; i++)
        ce_logc_printf(&l, "0123456789012345678901234567890123456789012345678901234567890123456789");
    CHECK(l.dropped > 0u);
    EQ(ce_logc_drain(&l, out, 100, 100), 75);          /* whole lines only */
}

/* ---------------------------------------------------------------- SD logging options */

#define NSEC 1200u            /* the log record has every output channel (about 1.4 KB): 250 of them need room */
#define PART 8u
static unsigned char disk[NSEC][512];
static int d_fail;                                      /* the card refuses writes */

static int d_rd(void *ctx, p_u32 lba, unsigned char *b)
{
    (void)ctx;
    if (lba >= NSEC)
        return -1;
    memcpy(b, disk[lba], 512);
    return 0;
}

static int d_wr(void *ctx, p_u32 lba, const unsigned char *b)
{
    (void)ctx;
    if (lba >= NSEC || d_fail)
        return -1;
    memcpy(disk[lba], b, 512);
    return 0;
}

static void mkfs(void)
{
    unsigned char *b;
    p_u32 tot = NSEC - PART - 8u, fat0 = PART + 32u;

    memset(disk, 0, sizeof(disk));
    b = disk[0];
    b[446 + 4] = 0x0C;
    p_store_u32le(b + 446 + 8, PART);
    p_store_u32le(b + 446 + 12, tot);
    b[510] = 0x55;
    b[511] = 0xAA;
    b = disk[PART];
    b[0] = 0xEB;
    b[1] = 0x58;
    b[2] = 0x90;
    memcpy(b + 3, "MSWIN4.1", 8);
    ce_wr16le(b + 11, 512u);
    b[13] = 1;
    ce_wr16le(b + 14, 32u);
    b[16] = 2;
    b[21] = 0xF8;
    p_store_u32le(b + 32, tot);
    p_store_u32le(b + 36, 8u);
    p_store_u32le(b + 44, 2u);
    b[510] = 0x55;
    b[511] = 0xAA;
    p_store_u32le(disk[fat0] + 0, 0x0FFFFFF8UL);
    p_store_u32le(disk[fat0] + 4, 0x0FFFFFFFUL);
    p_store_u32le(disk[fat0] + 8, 0x0FFFFFFFUL);
    memcpy(disk[fat0 + 8u], disk[fat0], 512);
}

static p_u32 fat_next(p_u32 c)
{
    return p_load_u32le(disk[PART + 32u + c / 128u] + (c % 128u) * 4u) & 0x0FFFFFFFUL;
}

/* a file of the root directory, read through its chain (1 sector a cluster) */
static p_u32 file_read(const unsigned char *ent, unsigned char *out, p_u32 max)
{
    p_u32 c = (ce_rd16le(ent + 20) << 16) | ce_rd16le(ent + 26), size = p_load_u32le(ent + 28);
    p_u32 n = 0, k;

    while (n < size && c >= 2u && c < 0x0FFFFFF8UL) {
        k = size - n < 512u ? size - n : 512u;
        if (n + k > max)
            return 0;
        memcpy(out + n, disk[PART + 48u + (c - 2u)], k);
        n += k;
        c = fat_next(c);
    }
    return n;
}

static void test_sdlog_trigger(void)
{
    ce_logtrig t;
    ce_logopt o;

    ce_logopt_defaults(&o);
    EQ(o.mode, CE_SDM_MLG);
    EQ(o.rate_hz, 50);
    EQ(o.cond, 0);
    EQ(o.start_rpm, 800);
    EQ(o.stop_rpm, 700);
    EQ(o.stop_delay_s, 30);
    ce_logtrig_init(&t);

    /* sdLog.unconditionalWhenDisabled */
    CHECK(ce_logtrig_update(&t, &o, 0u, 0u, 0, 0, 0, -1));
    EQ(t.state, CE_SDL_UNCONDITIONAL);

    /* sdLog.rpmHysteresisAndStopDelay */
    o.cond = 1;
    o.start_rpm = 4000u;
    o.stop_rpm = 3000u;
    o.stop_delay_s = 2u;
    ce_logtrig_init(&t);
    CHECK(!ce_logtrig_update(&t, &o, 1000u, 1000u, 0, 0, 0, -1));
    EQ(t.state, CE_SDL_WAIT_RPM);
    CHECK(ce_logtrig_update(&t, &o, 1010u, 5000u, 0, 0, 0, -1));
    EQ(t.state, CE_SDL_ACTIVE);
    CHECK(ce_logtrig_update(&t, &o, 1020u, 3500u, 0, 0, 0, -1));     /* dead zone: keep going */
    EQ(t.state, CE_SDL_ACTIVE);
    CHECK(ce_logtrig_update(&t, &o, 1030u, 1000u, 0, 0, 0, -1));     /* below stop, in the delay */
    EQ(t.state, CE_SDL_STOP_DELAY);
    CHECK(!ce_logtrig_update(&t, &o, 4030u, 1000u, 0, 0, 0, -1));    /* 3 s later */
    EQ(t.state, CE_SDL_WAIT_RPM);

    /* sdLog.secondaryConditionGatesEntry */
    o.stop_delay_s = 30u;
    o.min_tps = 50u;
    ce_logtrig_init(&t);
    CHECK(!ce_logtrig_update(&t, &o, 100u, 5000u, 100, 0, 0, -1));   /* tps 10 % < 50 % */
    EQ(t.state, CE_SDL_WAIT_COND);
    CHECK(ce_logtrig_update(&t, &o, 110u, 5000u, 800, 0, 0, -1));
    EQ(t.state, CE_SDL_ACTIVE);
    CHECK(ce_logtrig_update(&t, &o, 120u, 5000u, 0, 0, 0, -1));      /* gates entry only */
    EQ(t.state, CE_SDL_ACTIVE);

    /* the toggle button: press on, press off; it beats the sensors */
    ce_logtrig_init(&t);
    CHECK(!ce_logtrig_update(&t, &o, 0u, 9000u, 1000, 0, 0, 0));
    EQ(t.state, CE_SDL_BUTTON_OFF);
    CHECK(ce_logtrig_update(&t, &o, 10u, 0u, 0, 0, 0, 1));
    EQ(t.state, CE_SDL_ACTIVE);
    CHECK(ce_logtrig_update(&t, &o, 20u, 0u, 0, 0, 0, 1));           /* held: no second toggle */
    CHECK(ce_logtrig_update(&t, &o, 30u, 0u, 0, 0, 0, 0));
    CHECK(!ce_logtrig_update(&t, &o, 40u, 0u, 0, 0, 0, 1));
    EQ(t.state, CE_SDL_BUTTON_OFF);
    /* map and speed conditions */
    o.min_tps = 0u;
    o.min_map = 90u;
    o.min_vss = 20u;
    ce_logtrig_init(&t);
    CHECK(!ce_logtrig_update(&t, &o, 0u, 5000u, 0, 899, 300, -1));
    EQ(t.state, CE_SDL_WAIT_COND);
    CHECK(!ce_logtrig_update(&t, &o, 1u, 5000u, 0, 900, 199, -1));
    CHECK(ce_logtrig_update(&t, &o, 2u, 5000u, 0, 900, 200, -1));
    /* a stop threshold above the start one is the start one */
    o.min_map = 0u;
    o.min_vss = 0u;
    o.start_rpm = 1000u;
    o.stop_rpm = 2000u;
    o.stop_delay_s = 0u;
    ce_logtrig_init(&t);
    CHECK(ce_logtrig_update(&t, &o, 5u, 1000u, 0, 0, 0, -1));
    CHECK(!ce_logtrig_update(&t, &o, 6u, 999u, 0, 0, 0, -1));
}

static p_u32 count_records(ce_log *l, ce_engine *e, const ce_logopt *o, p_u32 polls)
{
    p_u32 ms, size, hdr;

    mkfs();
    memset(l, 0, sizeof(*l));
    ce_log_options(l, o);
    ce_log_start(l, e, d_rd, d_wr, 0);
    for (ms = 1; ms <= polls; ms++)
        ce_log_poll(l, e, ms, ms * 1000u);
    ce_log_stop(l, e);
    size = p_load_u32le(disk[PART + 48u] + 28);      /* the file's size, from its directory entry */
    hdr = (p_u32)(24 + 89 * ce_och_nfields);
    return (size - hdr) / (p_u32)(ce_mlg_rec_len() + 5);
}

static void test_sdlog_rate(void)
{
    static ce_log l;
    ce_logopt o;

    ce_cfg_defaults(&cfg);
    ce_engine_init(&eng, &cfg);
    ce_logopt_defaults(&o);
    /* sdCardLogFrequency: a record every 1000 / Hz ms, clamped to 1..250 Hz */
    EQ(count_records(&l, &eng, &o, 1000u), 50);
    o.rate_hz = 250u;
    EQ(count_records(&l, &eng, &o, 1000u), 250);
    o.rate_hz = 1000u;
    EQ(count_records(&l, &eng, &o, 1000u), 250);
    o.rate_hz = 10u;
    EQ(count_records(&l, &eng, &o, 1000u), 10);
    o.rate_hz = 0u;
    EQ(count_records(&l, &eng, &o, 2000u), 2);
    /* off */
    o.rate_hz = 50u;
    o.mode = CE_SDM_NONE;
    mkfs();
    memset(&l, 0, sizeof(l));
    ce_log_options(&l, &o);
    EQ(ce_log_start(&l, &eng, d_rd, d_wr, 0), 0);
    CHECK(ce_log_idle(&l));
    /* paused: the file is open and nothing is written until it is resumed */
    o.mode = CE_SDM_MLG;
    mkfs();
    memset(&l, 0, sizeof(l));
    ce_log_options(&l, &o);
    CHECK(ce_log_start(&l, &eng, d_rd, d_wr, 0));
    ce_log_pause(&l, 1);
    {
        p_u32 ms;
        for (ms = 1; ms <= 500u; ms++)
            ce_log_poll(&l, &eng, ms, ms * 1000u);
        EQ(l.counter, 0);
        ce_log_pause(&l, 0);
        for (ms = 501; ms <= 700u; ms++)
            ce_log_poll(&l, &eng, ms, ms * 1000u);
        EQ(l.counter, 10);
    }
    ce_log_stop(&l, &eng);
}

static void test_sdlog_tooth(void)
{
    static ce_log l;
    static ce_tlog t2;
    static unsigned char out[30000];
    static char want[4000];
    p_u32 ms, size;
    unsigned k;
    ce_logopt o;
    ce_tl_buf *b;
    int n;

    ce_cfg_defaults(&cfg);
    ce_engine_init(&eng, &cfg);
    ce_logopt_defaults(&o);

    /* trigger bin: a filled buffer lands in LOGnnnnn.TTB as the raw entries, header-less */
    ce_tlog_init(&t2);
    o.mode = CE_SDM_TOOTH_BIN;
    mkfs();
    memset(&l, 0, sizeof(l));
    ce_log_options(&l, &o);
    ce_log_tooth(&l, &t2);
    CHECK(ce_log_start(&l, &eng, d_rd, d_wr, 0));
    CHECK(ce_tlog_is_enabled(&t2));                    /* sdLoggerStart: EnableToothLogger() */
    for (k = 0; k < CE_TL_ENTRIES; k++)
        ce_tlog_primary(&t2, 1000u + k * 10u, (int)(k & 1u));
    for (ms = 1; ms <= 20u; ms++)
        ce_log_poll(&l, &eng, ms, ms * 1000u);
    ce_log_stop(&l, &eng);
    CHECK(!ce_tlog_is_enabled(&t2));
    CHECK(memcmp(disk[PART + 48u], "LOG00001TTB", 11) == 0);
    size = file_read(disk[PART + 48u], out, sizeof(out));
    EQ(size, CE_TL_ENTRIES * CE_TL_PACKET);
    EQ(out[3], 0);
    EQ(out[CE_TL_PACKET + 3], 1);
    EQ(p_load_u32be(out + 4 + 7 * CE_TL_PACKET), 70);
    t_mix(out, size);

    /* trigger CSV: the header, then a row per entry; a part-filled buffer is flushed after
       3 s without a filled one */
    ce_tlog_init(&t2);
    o.mode = CE_SDM_TOOTH_CSV;
    mkfs();
    memset(&l, 0, sizeof(l));
    ce_log_options(&l, &o);
    ce_log_tooth(&l, &t2);
    CHECK(ce_log_start(&l, &eng, d_rd, d_wr, 0));
    ce_tlog_primary(&t2, 5000000u, 1);
    ce_tlog_primary(&t2, 5000100u, 0);
    ce_tlog_primary(&t2, 5000200u, 1);
    for (ms = 1; ms <= 2999u; ms++)
        ce_log_poll(&l, &eng, ms, ms * 1000u);
    ce_log_stop(&l, &eng);
    size = file_read(disk[PART + 48u], out, sizeof(out));
    EQ(size, ce_tlog_csv_header(want, sizeof(want)));   /* only the header: still inside the 3 s */
    ce_log_options(&l, &o);
    CHECK(ce_log_start(&l, &eng, d_rd, d_wr, 0));
    ce_tlog_primary(&t2, 6000000u, 1);
    ce_tlog_primary(&t2, 6000100u, 0);
    ce_tlog_primary(&t2, 6000200u, 1);
    for (ms = 1; ms <= 3100u; ms++)
        ce_log_poll(&l, &eng, ms, ms * 1000u);
    ce_log_stop(&l, &eng);
    CHECK(memcmp(disk[PART + 48u + 0u], "LOG00001TTH", 11) == 0);
    CHECK(memcmp(disk[PART + 48u] + 32, "LOG00002TTH", 11) == 0);
    size = file_read(disk[PART + 48u] + 32, out, sizeof(out));
    n = ce_tlog_csv_header(want, sizeof(want));
    b = ce_tlog_flush(&t2);
    CHECK(b == 0);                                     /* the logger took it */
    CHECK(size > (p_u32)n);
    CHECK(memcmp(out, want, (size_t)n) == 0);
    out[size] = 0;
    t_mix(out, size);
    CHECK(strstr((const char *)out + n, "6.000000, ") == (const char *)out + n);
    CHECK(strstr((const char *)out + n, "6.000200, ") != 0);
}

/* sdLoggerMode is live: an MLG log runs with TunerStudio's tooth logger on, and the mode becomes
   Trigger CSV, so the writer takes a buffer in a file that was not begun in a tooth mode. Both ends
   of that file, a new log and a card that fails, give the buffer back. */
static void test_sdlog_mode_change(void)
{
    static ce_log l;
    ce_logopt o;
    p_u32 ms, us;
    unsigned k;
    int way;

    for (way = 0; way < 2; way++) {
        ce_cfg_defaults(&cfg);
        ce_engine_init(&eng, &cfg);
        ce_logopt_defaults(&o);
        o.mode = CE_SDM_MLG;
        ce_tlog_init(&tl);
        mkfs();
        memset(&l, 0, sizeof(l));
        ce_log_options(&l, &o);
        ce_log_tooth(&l, &tl);
        CHECK(ce_log_start(&l, &eng, d_rd, d_wr, 0));
        for (ms = 1; ms <= 20u; ms++)
            ce_log_poll(&l, &eng, ms, ms * 1000u);
        EQ(ce_tlog_enable(&tl, CE_TLM_FULL), 1);        /* TunerStudio's */
        o.mode = CE_SDM_TOOTH_CSV;
        ce_log_options(&l, &o);
        us = 100000u;
        for (k = 0; k < CE_TL_ENTRIES; k++)
            ce_tlog_primary(&tl, us += 100u, (int)(k & 1u));
        ce_log_poll(&l, &eng, ms, us);
        EQ(tl.held, 1);                                 /* some rows are written, the buffer is still out */
        if (way == 0) {
            ce_log_stop(&l, &eng);                      /* "new log" */
        } else {
            d_fail = 1;
            for (k = 0; k < 100u && !ce_log_idle(&l); k++)
                ce_log_poll(&l, &eng, ++ms, us);
            d_fail = 0;
        }
        CHECK(ce_log_idle(&l));
        EQ(tl.held, 0);
        o.mode = CE_SDM_MLG;
        ce_log_options(&l, &o);
        mkfs();
        CHECK(ce_log_start(&l, &eng, d_rd, d_wr, 0));
        EQ(ce_tlog_is_enabled(&tl), 1);                 /* TunerStudio's log goes on */
        EQ(tl.free_n, CE_TL_BUFS);
        EQ(ce_tlog_disable(&tl, CE_TLM_FULL), 1);
        EQ(ce_tlog_enable(&tl, CE_TLM_FULL), 1);
        EQ(tl.free_n, CE_TL_BUFS);                      /* the pool is whole */
        ce_bigbuf_set_stop(long_stop);
        CHECK(ce_bigbuf_steal(CE_BB_TRIGCHECK) != 0);   /* and the trigger check gets the memory */
        ce_bigbuf_give(CE_BB_TRIGCHECK);
        ce_bigbuf_set_stop(0);
        ce_log_stop(&l, &eng);
    }
}

/* A tooth log's writer keeps no buffer while it writes none of it: a Trigger CSV log with a buffer half
   written (32 rows a pass) gives it back when sdLoggerMode becomes MLG (the file goes on with MLG
   records) and when the conditional logging pauses it (the file goes on after the pause). Either way
   the trigger check gets the big buffer while the file stays open. */
static void test_sdlog_tooth_idle(void)
{
    static ce_log l;
    ce_logopt o;
    p_u32 ms, us;
    unsigned k, recs;
    int way;

    for (way = 0; way < 2; way++) {
        ce_cfg_defaults(&cfg);
        ce_engine_init(&eng, &cfg);
        ce_logopt_defaults(&o);
        o.mode = CE_SDM_TOOTH_CSV;
        ce_tlog_init(&tl);
        mkfs();
        memset(&l, 0, sizeof(l));
        ce_log_options(&l, &o);
        ce_log_tooth(&l, &tl);
        CHECK(ce_log_start(&l, &eng, d_rd, d_wr, 0));
        for (ms = 1; ms <= 20u; ms++)
            ce_log_poll(&l, &eng, ms, ms * 1000u);
        EQ(l.state, CE_LOG_ON);
        us = 100000u;
        for (k = 0; k < CE_TL_ENTRIES; k++)
            ce_tlog_primary(&tl, us += 100u, (int)(k & 1u));
        ce_log_poll(&l, &eng, ++ms, us);
        EQ(tl.held, 1);                                 /* some rows are written, the buffer is still out */
        if (way == 0) {
            o.mode = CE_SDM_MLG;                        /* sdLoggerMode changed while logging */
            ce_log_options(&l, &o);
        } else {
            ce_log_pause(&l, 1);                        /* the conditional logging says no */
        }
        ce_log_poll(&l, &eng, ++ms, us);
        EQ(tl.held, 0);
        ce_bigbuf_set_stop(long_stop);
        CHECK(ce_bigbuf_steal(CE_BB_TRIGCHECK) != 0);   /* the trigger check gets the memory */
        ce_bigbuf_give(CE_BB_TRIGCHECK);
        ce_bigbuf_set_stop(0);
        EQ(l.state, CE_LOG_ON);                         /* and the file is still open */
        if (way == 0) {
            recs = l.counter;
            for (k = 0; k < 10u; k++)
                ce_log_poll(&l, &eng, ms += 50u, us += 50000u);
            CHECK(l.counter >= recs + 9u);              /* MLG records follow */
        } else {
            ce_log_pause(&l, 0);
            EQ(ce_tlog_enable(&tl, CE_TLM_FULL), 1);    /* the firmware starts the tooth logger again (tl_resume) */
            for (k = 0; k < CE_TL_ENTRIES; k++)
                ce_tlog_primary(&tl, us += 100u, (int)(k & 1u));
            ce_log_poll(&l, &eng, ++ms, us);
            EQ(tl.held, 1);                             /* the writer goes on with the next buffer */
        }
        ce_log_stop(&l, &eng);
        CHECK(ce_log_idle(&l));
        EQ(tl.held, 0);
        t_mix_u32(l.counter);
    }
}

/* rusEFI test_binary_log.cpp BinaryLogField.FieldHeader: the layout of a field's 89 bytes,
   for a 16-bit field with scale 0.1 and 1 digit (rusEFI's test uses an int8 with 2 digits;
   the layout is the same). Only the category differs: rusEFI writes one per field, cefi
   writes "cefi". */
static void test_mlg_field_layout(void)
{
    unsigned char h[CE_MLG_FIELD];
    int i, f = -1;

    for (i = 0; i < ce_och_nfields; i++)
        if (strcmp(ce_och_fields[i].name, "map") == 0)
            f = i;
    CHECK(f >= 0);
    EQ(ce_mlg_hdr(f, h), 89);                           /* map: U16, "kPa", 0.1, 1 */
    EQ(h[0], 2);                                        /* type: uint16_t */
    CHECK(memcmp(h + 1, "map", 4) == 0);                /* name, 34 bytes, 0 padded */
    for (i = 4; i < 35; i++)
        EQ(h[i], 0);
    CHECK(memcmp(h + 35, "kPa", 4) == 0);               /* units, 10 bytes, 0 padded */
    for (i = 38; i < 45; i++)
        EQ(h[i], 0);
    EQ(h[45], 0);                                       /* display style: float */
    EQ(h[46], 0x3d);                                    /* scale 0.1 as a big-endian float */
    EQ(h[47], 0xcc);
    EQ(h[48], 0xcc);
    EQ(h[49], 0xcd);
    for (i = 50; i < 54; i++)
        EQ(h[i], 0);                                    /* translation 0 */
    EQ(h[54], 1);                                       /* digits */
    CHECK(memcmp(h + 55, "cefi", 5) == 0);              /* category, 34 bytes, 0 padded */
    for (i = 59; i < 89; i++)
        EQ(h[i], 0);
    EQ(ce_mlg_hdr(-1, h), 24);
    t_mix(h, 24);
}

/* ce_tlog_edge / ce_tlog_out with a real decoder: a 36-1 wheel, invert 0 and 1. rusEFI logs
   the level after inversion (signal == SHAFT_PRIMARY_RISING), the TDC flag toggles once a
   revolution, and sync is logged once when it is gained. */
static void run_wheel(ce_tlog *t, ce_trig *tr, int inv, p_u32 *now, int revs)
{
    int i, k, r;
    int lv_hi = inv ? 0 : 1;            /* pin level of a tooth's start (before inversion) */

    for (i = 0; i < revs * 35; i++) {
        k = i % 35;
        *now += (k == 0) ? 556u : 278u;
        r = ce_trig_edge(tr, 0, lv_hi, *now);
        ce_tlog_edge(t, tr, 0, lv_hi, r, *now);
        r = ce_trig_edge(tr, 0, !lv_hi, *now + 100u);
        ce_tlog_edge(t, tr, 0, !lv_hi, r, *now + 100u);
    }
}

static void test_tlog_edge(void)
{
    static ce_tlog t;
    static ce_trig tr;
    ce_tl_buf *b;
    p_u32 now;
    unsigned i, rises, falls, tdc_changes, sync_entries, last_tdc, last_sync;
    unsigned char ref[256];
    int inv;

    for (inv = 0; inv < 2; inv++) {
        ce_tlog_init(&t);

        ce_tlog_slow(&t, tcf(30000u), 0u, 0u);
        ce_trig_init(&tr, CE_TRIG_WHEEL, 0, 14200, inv, 0);
        ce_trig_wheel(&tr, 36, 1, 0, 1);
        now = 1000u;
        /* the logger is off for the first revolutions: the state is tracked anyway */
        run_wheel(&t, &tr, inv, &now, 3);
        EQ(ce_tlog_has_data(&t), 0);
        CHECK(ce_tlog_enable(&t, CE_TLM_FULL));
        run_wheel(&t, &tr, inv, &now, 3);
        b = ce_tlog_flush(&t);
        CHECK(b != 0);
        CHECK(b->n > 100u);
        rises = falls = tdc_changes = sync_entries = 0;
        last_tdc = ent_flags(b, 0) & CE_TLF_TDC;
        last_sync = ent_flags(b, 0) & CE_TLF_SYNC;
        for (i = 0; i < b->n; i++) {
            unsigned f = ent_flags(b, i);

            if (i > 0u && (f & CE_TLF_PRI) != (ent_flags(b, i - 1u) & CE_TLF_PRI)) {
                if (f & CE_TLF_PRI)
                    rises++;
                else
                    falls++;
            }
            if (inv == 0 && i < sizeof(ref))
                ref[i] = (unsigned char)f;
            else if (i < sizeof(ref))
                EQ(f, ref[i]);              /* inverted wheel on inverted pins: same log */
            if ((f & CE_TLF_TDC) != last_tdc) {
                tdc_changes++;
                last_tdc = f & CE_TLF_TDC;
            }
            if ((f & CE_TLF_SYNC) != last_sync) {
                sync_entries++;
                last_sync = f & CE_TLF_SYNC;
            }
        }
        /* the logged level is the one the decoder uses: each tooth is a rising edge after
           inversion, the pin level is what is inverted */
        CHECK(rises > 0u && falls > 0u);
        CHECK(rises + 1u >= falls && falls + 1u >= rises);
        /* the first event after enabling is the decoded rising edge, with invert on or off */
        EQ(ent_flags(b, 0) & CE_TLF_PRI, CE_TLF_PRI);
        /* TDC toggles once per period (35 teeth, 3 periods, plus sync/TDC entries) */
        CHECK(tdc_changes >= 2u && tdc_changes <= 3u);
        CHECK(sync_entries <= 1u);          /* already synced: sync stays, no new change */
        t_mix((const unsigned char *)&tdc_changes, sizeof(tdc_changes));
    }

    /* the sync entry when it is gained, with the logger on from the start */
    ce_tlog_init(&t);

    ce_tlog_slow(&t, tcf(30000u), 0u, 0u);
    ce_trig_init(&tr, CE_TRIG_WHEEL, 0, 14200, 0, 0);
    ce_trig_wheel(&tr, 36, 1, 0, 1);
    CHECK(ce_tlog_enable(&t, CE_TLM_FULL));
    now = 1000u;
    run_wheel(&t, &tr, 0, &now, 3);
    b = ce_tlog_flush(&t);
    CHECK(b != 0);
    sync_entries = 0;
    last_sync = 0;
    for (i = 0; i < b->n; i++) {
        unsigned f = ent_flags(b, i) & CE_TLF_SYNC;

        if (f != last_sync)
            sync_entries++;
        last_sync = f;
    }
    EQ(sync_entries, 1u);
    CHECK(last_sync != 0u);
}

/* teeth of a 36-1 wheel, one rising and one falling edge each; gap = 1 puts the missing
   tooth in, 0 makes a wheel with no gap at all */
static void run_teeth(ce_tlog *t, ce_trig *tr, p_u32 *now, int n, int gap)
{
    int i, r;

    for (i = 0; i < n; i++) {
        *now += (gap && i % 35 == 0) ? 556u : 278u;
        r = ce_trig_edge(tr, 0, 1, *now);
        ce_tlog_edge(t, tr, 0, 1, r, *now);
        r = ce_trig_edge(tr, 0, 0, *now + 100u);
        ce_tlog_edge(t, tr, 0, 0, r, *now + 100u);
    }
}

/* the sequence of distinct sync flag values over all entries of the logger, as bits */
static unsigned sync_seq(ce_tlog *t, unsigned *count)
{
    ce_tl_buf *b;
    unsigned i, seq = 0u, n = 0u, last = 2u, f;

    while ((b = ce_tlog_get(t)) != 0 || (b = ce_tlog_flush(t)) != 0) {   /* oldest first */
        for (i = 0; i < b->n; i++) {
            f = (ent_flags(b, i) & CE_TLF_SYNC) ? 1u : 0u;
            if (f != last) {
                seq = (seq << 1) | f;
                n++;
                last = f;
            }
        }
        ce_tlog_return(t, b);
    }
    *count = n;
    return seq;
}

static void test_tlog_syncloss(void)
{
    static ce_tlog t;
    static ce_trig tr;
    p_u32 now = 1000u;
    unsigned n, seq;

    /* 3 good revolutions, 80 teeth with no gap (the decoder loses sync), 3 more: the Sync
       flag must read 0 -> 1 -> 0 -> 1 (rusEFI logs every change of shaft_is_synchronized) */
    ce_tlog_init(&t);

    ce_trig_init(&tr, CE_TRIG_WHEEL, 0, 14200, 0, 0);
    ce_trig_wheel(&tr, 36, 1, 0, 1);
    CHECK(ce_tlog_enable(&t, CE_TLM_PRIMARY));
    run_teeth(&t, &tr, &now, 105, 1);
    CHECK(tr.sync != CE_SYNC_NONE);
    run_teeth(&t, &tr, &now, 80, 0);
    run_teeth(&t, &tr, &now, 105, 1);
    CHECK(tr.sync != CE_SYNC_NONE);
    seq = sync_seq(&t, &n);
    EQ(n, 4u);
    EQ(seq, 5u);                                    /* 0, 1, 0, 1 */
    t_mix((const unsigned char *)&seq, sizeof(seq));

    /* a stall clears the sync with no edge: ce_tlog_stall logs the drop, once */
    ce_tlog_init(&t);

    ce_trig_init(&tr, CE_TRIG_WHEEL, 0, 14200, 0, 0);
    ce_trig_wheel(&tr, 36, 1, 0, 1);
    CHECK(ce_tlog_enable(&t, CE_TLM_PRIMARY));
    now = 1000u;
    run_teeth(&t, &tr, &now, 105, 1);
    CHECK(tr.sync != CE_SYNC_NONE);
    ce_tlog_stall(&t, &tr, now + 100u);             /* not stalled yet: nothing */
    CHECK(ce_trig_timeout(&tr, now + 2000000u));
    CHECK(tr.sync == CE_SYNC_NONE);
    ce_tlog_stall(&t, &tr, now + 2000000u);
    ce_tlog_stall(&t, &tr, now + 2000100u);         /* already logged: nothing more */
    seq = sync_seq(&t, &n);
    EQ(n, 3u);
    EQ(seq, 2u);                                    /* 0, 1, 0 */
}

/* a silence longer than 2^31 us: the main loop's ce_tlog_slow keeps the epoch, the 5 s
   stale rule posts the old buffer and the new events get right offsets */
static void test_tlog_idle(void)
{
    static ce_tlog t;
    ce_tl_buf *b;
    p_u32 now = 3000000000u;                        /* the 32-bit clock wraps during the silence */
    unsigned k;

    ce_tlog_init(&t);

    CHECK(ce_tlog_enable(&t, CE_TLM_PRIMARY));
    ce_tlog_slow(&t, tcf(30000u), 0u, now);
    for (k = 0; k < 10u; k++) {
        ce_tlog_primary(&t, now, 1);
        now += 100u;
    }
    for (k = 0; k < 4u; k++) {                      /* 40 minutes, a pass every 10 minutes */
        now += 600000000u;
        ce_tlog_slow(&t, tcf(30000u), 0u, now);
    }
    EQ(now, 1105033704u);                           /* 5400001000 us: past 2^32 */
    for (k = 0; k < 20u; k++) {
        ce_tlog_primary(&t, now, k % 2u);           /* alternate: rising edges only are logged */
        now += 100u;
    }
    CHECK(ce_tlog_ready(&t));
    b = ce_tlog_get(&t);                            /* the part-filled buffer was posted */
    CHECK(b != 0);
    EQ(b->n, 10u);
    EQ(ent_ts(b, 9), 900u);
    ce_tlog_return(&t, b);
    b = ce_tlog_flush(&t);
    CHECK(b != 0);
    EQ(b->n, 10u);                                  /* the 10 rising edges of the 20 */
    EQ(ent_ts(b, 0), 0u);                           /* the first rising edge (k = 1) starts the buffer */
    EQ(ent_ts(b, 1), 200u);
    EQ(ent_ts(b, 9), 1800u);
    EQ(b->start, (p_u64)5400001100u);               /* the 64-bit time kept its epoch over the wrap */
}

static void test_tlog_out(void)
{
    static ce_tlog t;
    ce_tl_buf *b;

    ce_tlog_init(&t);

    ce_tlog_slow(&t, tcf(30000u), 0u, 0u);
    /* off: the bits are tracked all the same */
    ce_tlog_out(&t, CE_OUT_INJ(2), 1, 100u);
    ce_tlog_out(&t, CE_OUT_IGN(1), 1, 110u);
    EQ(t.inj, 4);
    EQ(t.coil, 2);
    CHECK(ce_tlog_enable(&t, CE_TLM_FULL));
    ce_tlog_out(&t, CE_OUT_INJ(5), 1, 200u);
    ce_tlog_out(&t, CE_OUT_IGN(3), 1, 210u);
    ce_tlog_out(&t, CE_OUT_TACH, 1, 220u);          /* not an engine output of the logger */
    ce_tlog_out(&t, CE_OUT_KNOCK(0), 1, 230u);
    ce_tlog_out(&t, CE_OUT_INJ(2), 0, 300u);
    b = ce_tlog_flush(&t);
    CHECK(b != 0);
    EQ(b->n, 3u);                                    /* only injector and coil changes */
    EQ(b->ent[1], 4 | 32);                           /* injector mask of the first entry */
    EQ(b->ent[2], 2);
    EQ(b->ent[8 + 1], 4 | 32);
    EQ(b->ent[8 + 2], 2 | 8);
    EQ(b->ent[16 + 1], 32);
    EQ(b->ent[16 + 2], 2 | 8);
    EQ(ent_ts(b, 0), 0u);
    EQ(ent_ts(b, 1), 10u);
    EQ(ent_ts(b, 2), 100u);
    /* an output stamped before the buffer's start gets offset 0, not a wrapped value */
    ce_tlog_return(&t, b);
    ce_tlog_primary(&t, 5000u, 1);
    ce_tlog_out(&t, CE_OUT_INJ(0), 1, 4000u);
    ce_tlog_primary(&t, 5100u, 0);
    b = ce_tlog_flush(&t);
    CHECK(b != 0);
    EQ(b->n, 3u);
    EQ(ent_ts(b, 0), 0u);
    EQ(ent_ts(b, 1), 0u);
    EQ(ent_ts(b, 2), 100u);
}

/* an output block larger than 256 bytes ('A' and a bare 'O' have no limit in rusEFI) */
static void test_ts_big_och(void)
{
    static ce_ts s;
    ce_ts_hooks h;
    size_t n;
    int st;

    memset(&h, 0, sizeof(h));
    h.page_read = h_prd;
    h.page_write = h_pwr;
    h.page_size[0] = sizeof(tp);
    h.signature = "cefi test sig";
    h.och = h_och;
    h.och_size = 300;
    ce_ts_init(&s, &h);
    st = cmd1(&s, 'A', &n);
    EQ(st, CE_TS_OK);
    EQ(n, 300);
    EQ(rsp[0], 0);
    EQ(rsp[255], 255);
    EQ(rsp[256], 0);
    EQ(rsp[299], 43);
    st = cmd1(&s, 'O', &n);
    EQ(st, CE_TS_OK);
    EQ(n, 300);
    EQ(rsp[299], 43);
    t_mix(rsp, 300);
}

void test_tslog(void)
{
    test_mlg_field_layout();
    test_buffers();
    test_snapshot();
    test_producers();
    test_csv();
    test_ts_commands();
    test_ts_logger();
    test_ts_long();
    test_ts_stall();
    test_console();
    test_sdlog_trigger();
    test_sdlog_rate();
    test_sdlog_tooth();
    test_sdlog_mode_change();
    test_sdlog_tooth_idle();
    test_tlog_edge();
    test_tlog_syncloss();
    test_tlog_idle();
    test_tlog_out();
    test_ts_big_och();
}
