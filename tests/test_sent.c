/* test_sent.c - SENT decoder against rusEFI's logic analyser captures.
 * rusEFI's unit_tests/tests/sent/test_sent.cpp feeds nine .csv captures through
 * sent_channel and only checks that they decode (and few restarts). Here the same
 * captures (first 1500 pulses, tests/sent_data.c) are checked against the exact numbers
 * rusEFI's own sent_decoder.cpp gives for them (valid and failed frames, last message,
 * unit time, every statistic, slow channel contents), run at 4185dc5 on the same input. */
#include <string.h>
#include "t.h"
#include "sent_data.h"
#include "ce_sent.h"
#include "sent_fz.h"

typedef struct cap {
    const p_u16 *p;
    int n;
    int valid, bad, get;
    unsigned stat, s0, s1;
    unsigned long raw;
    unsigned tpu, restarts, shorte, longe, sync, crc, frames, pause, sc12, sc16, sccrc;
    int slow;
} cap;

static const cap caps[] = {
    {sent_cap_ford_sent_idle, 1500, 123, 26, 0, 0x0, 0x236, 0xdf1, 0x02361fd4UL, 127, 0, 23, 3, 0, 0, 123, 121, 0, 0, 0, 0},
    {sent_cap_ford_sent_closed, 1500, 133, 17, 0, 0x0, 0xf8, 0xf5e, 0x00f8e5f9UL, 127, 0, 16, 1, 0, 0, 133, 132, 1, 0, 0, 0},
    {sent_cap_opel_throttle_idle, 1500, 165, 0, 0, 0x0, 0xad7, 0x528, 0x0ad78253UL, 138, 0, 0, 0, 0, 0, 165, 0, 0, 0, 0, 0},
    {sent_cap_opel_throttle_move, 1500, 164, 0, 0, 0x0, 0x598, 0xa67, 0x059876afUL, 138, 0, 0, 0, 0, 0, 164, 0, 0, 0, 0, 0},
    {sent_cap_SENT_fuel_pressure, 1500, 164, 0, 0, 0x0, 0xc0, 0xc2, 0x00c02c08UL, 107, 0, 0, 0, 0, 0, 164, 0, 8, 0, 0, 2},
    {sent_cap_vag_04e_906_051, 1500, 149, 0, 0, 0xc, 0x41f, 0x308, 0xc41f8032UL, 121, 0, 0, 0, 0, 0, 149, 148, 7, 0, 0, 7},
    {sent_cap_mb_A_000_905_31_01_ambient, 1500, 149, 0, 0, 0x0, 0x122, 0xea4, 0x01224ae4UL, 505, 0, 0, 0, 0, 0, 149, 148, 7, 0, 0, 2},
    {sent_cap_mb_A_000_905_31_01_water_ice, 1500, 144, 3, 0, 0x8, 0xec, 0xf61, 0x80ec16f6UL, 505, 0, 0, 3, 0, 0, 144, 145, 5, 0, 0, 2},
    {sent_cap_mb_A_000_905_31_01_boiling_water, 1500, 148, 0, 0, 0x8, 0x1c0, 0xee5, 0x81c05ee4UL, 505, 0, 0, 0, 0, 0, 148, 148, 8, 0, 0, 2}
};

static void run_cap(const cap *k, ce_sent *c)
{
    int i, valid = 0, bad = 0, slow = 0;
    p_u8 st = 0;
    p_u16 s0 = 0, s1 = 0;
    p_u32 raw = 0;

    ce_sent_init(c);
    for (i = 0; i < k->n; i++) {
        int r = ce_sent_decode(c, (p_u32)k->p[i], 0);
        if (r > 0)
            valid++;
        if (r < 0)
            bad++;
    }
    EQ(valid, k->valid);
    EQ(bad, k->bad);
    EQ(ce_sent_get_signals(c, &st, &s0, &s1), k->get);
    EQ(st, k->stat);
    EQ(s0, k->s0);
    EQ(s1, k->s1);
    EQ(ce_sent_get_msg(c, &raw), 0);
    CHECK(raw == (p_u32)k->raw);
    EQ(ce_sent_tick_time(c), k->tpu);
    EQ(c->stat.restarts, k->restarts);
    EQ(c->stat.short_err, k->shorte);
    EQ(c->stat.long_err, k->longe);
    EQ(c->stat.sync_err, k->sync);
    EQ(c->stat.crc_err, k->crc);
    EQ(c->stat.frames, k->frames);
    EQ(c->stat.pause, k->pause);
    EQ(c->stat.sc12, k->sc12);
    EQ(c->stat.sc16, k->sc16);
    EQ(c->stat.sc_crc_err, k->sccrc);
    for (i = 0; i < 256; i++)
        if (ce_sent_slow_value(c, (p_u8)i) >= 0)
            slow++;
    EQ(slow, k->slow);
    t_mix_u32(raw);
    t_mix_u32((p_u32)(valid * 1000 + bad));
}

/* nibble value -> pulse of that many units */
static int pulse(ce_sent *c, int nib, p_u32 tpu)
{
    return ce_sent_decode(c, (p_u32)(12 + nib) * tpu, 0);
}

/* a frame from status, two 12 bit signals (sig1 transmitted LSN first), CRC by `kind` */
static int frame(ce_sent *c, int stat, int sig0, int sig1, int kind, p_u32 tpu, int pause)
{
    int n[8], i, ret;
    p_u32 m;
    n[0] = stat;
    n[1] = (sig0 >> 8) & 15; n[2] = (sig0 >> 4) & 15; n[3] = sig0 & 15;
    n[4] = sig1 & 15; n[5] = (sig1 >> 4) & 15; n[6] = (sig1 >> 8) & 15;
    n[7] = 0;
    m = 0;
    for (i = 0; i < 8; i++)
        m = (m << 4) | (p_u32)n[i];
    n[7] = kind == 0 ? ce_sent_crc4(m) : kind == 1 ? ce_sent_crc4_gm(m) :
           kind == 2 ? ce_sent_crc4_gm_v2(m) : (ce_sent_crc4(m) + 1) & 15;
    ce_sent_decode(c, 56u * tpu, 0);                     /* sync */
    ret = 0;
    for (i = 0; i < 8; i++)
        ret = pulse(c, n[i], tpu);
    if (pause)
        ce_sent_decode(c, 100u * tpu, 0);                /* pause pulse */
    return ret;
}

static void synthetic(void)
{
    ce_sent c;
    int i, ok = 0, kind;
    p_u8 st;
    p_u16 s0, s1;
    p_u32 tpu = 90;

    for (kind = 0; kind < 3; kind++) {
        ce_sent_init(&c);
        ok = 0;
        for (i = 0; i < 8; i++)
            if (frame(&c, 0, 0x123, 0xabc, kind, tpu, i & 1) > 0)
                ok++;
        CHECK(ok >= 3);
        EQ(ce_sent_get_signals(&c, &st, &s0, &s1), 0);
        EQ(s0, 0x123);
        EQ(s1, 0xabc);
        EQ(c.stat.restarts, 0);
        EQ(ce_sent_tick_time(&c), 90);
        t_mix_u32((p_u32)ok);
    }
    /* a bad CRC is reported and counted, and the last good message stays */
    EQ(frame(&c, 0, 0x555, 0x666, 0, tpu, 0), 1);
    EQ(frame(&c, 0, 0x111, 0x222, 3, tpu, 0), -1);
    EQ(c.stat.crc_err, 1);
    ce_sent_get_signals(&c, 0, &s0, 0);
    EQ(s0, 0x555);
    CHECK(ce_sent_error_rate(&c) > 0.0f);
    /* a pulse under 12 units resets to INIT */
    EQ(ce_sent_decode(&c, 5u * tpu, 0), -1);
    EQ(c.stat.short_err, 1);
    /* hardware overflow flag is only counted */
    ce_sent_decode(&c, 56u * tpu, CE_SENT_FLAG_HW_OVERFLOW);
    EQ(c.stat.hw_overflow, 1);
    /* nothing received */
    ce_sent_init(&c);
    EQ(ce_sent_get_msg(&c, 0), -1);
    EQ(ce_sent_get_signals(&c, 0, 0, 0), -1);
    EQ(ce_sent_slow_value(&c, 3), -1);
    /* tiny pulses leave the unit time 0 in CALIB, exactly as rusEFI does (it is never
     * divided by then) */
    ce_sent_decode(&c, 3, 0);
    ce_sent_decode(&c, 3, 0);
    EQ(ce_sent_tick_time(&c), 0);
    CHECK(ce_sent_error_rate(&c) < 0.5f);
}

static void routing(void)
{
    ce_sent c;
    ce_sent_cfg cfg;
    ce_sent_out o;
    float v = 0.0f;
    /* caps[2]: valid frames, last signals 0xad7 / 0x528 */
    run_cap(&caps[2], &c);
    ce_sent_defaults(&cfg);
    ce_sent_on_frame(&cfg, &c, 0, &o);
    EQ(o.value0, 0xad7);
    EQ(o.value1, 0x528);
    CHECK(o.error_rate >= 0.0f);
    EQ(o.tps_valid, 0);
    EQ(o.fp_valid, 0);
    ce_sent_on_frame(&cfg, &c, 1, &o);      /* only channel 0 reports */
    EQ(o.value0, 0);
    cfg.etb_type = CE_SENT_ETB_GM1;
    cfg.etb_input = 2;                      /* channel index 1 */
    ce_sent_on_frame(&cfg, &c, 0, &o);
    EQ(o.tps_valid, 0);
    ce_sent_on_frame(&cfg, &c, 1, &o);
    EQ(o.tps_valid, 1);
    NEAR((long)(o.tps * 10.0f), (long)(ce_sent_tps(&cfg, (float)0xad7) * 10.0f), 1);
    cfg.fp_type = CE_SENT_FP_GM;
    cfg.fp_input = 1;
    ce_sent_on_frame(&cfg, &c, 0, &o);
    EQ(o.fp_valid, 1);
    NEAR((long)o.fp_raw, (0xad7 + 0x528) / 2, 1);
    cfg.fp_type = CE_SENT_FP_CUSTOM;
    ce_sent_on_frame(&cfg, &c, 0, &o);
    EQ(o.fp_valid, 0);
    EQ(ce_sent_get_value(&c, &v), 0);
    NEAR((long)v, 0xad7, 0);
    ce_sent_init(&c);
    EQ(ce_sent_get_value(&c, &v), -1);
    ce_sent_on_frame(&cfg, &c, 0, &o);
    EQ(o.tps_valid, 0);
}

static void conversions(void)
{
    ce_sent_cfg cfg;
    float v = 0.0f;

    ce_sent_defaults(&cfg);
    EQ(cfg.etb_type, 0);
    cfg.etb_type = CE_SENT_ETB_GM1;
    NEAR((long)(ce_sent_tps(&cfg, 3656.0f) * 100.0f), 0, 1);
    NEAR((long)(ce_sent_tps(&cfg, 416.0f) * 100.0f), 10000, 1);
    NEAR((long)(ce_sent_tps(&cfg, 2036.0f) * 100.0f), 5000, 1);
    cfg.etb_type = CE_SENT_ETB_FORD1;
    NEAR((long)(ce_sent_tps(&cfg, 250.0f) * 100.0f), 0, 1);
    NEAR((long)(ce_sent_tps(&cfg, 3560.0f) * 100.0f), 10000, 1);
    cfg.etb_type = CE_SENT_ETB_CUSTOM;
    cfg.custom_tps_min = 100;
    cfg.custom_tps_max = 900;
    NEAR((long)(ce_sent_tps(&cfg, 500.0f) * 100.0f), 5000, 1);
    /* GM fuel pressure: 200 -> 100 kPa, 283 -> 1000 kPa */
    EQ(ce_sent_fuel_pressure(200.0f, 200.0f, &v), 0);
    NEAR((long)(v * 10.0f), 1000, 1);
    EQ(ce_sent_fuel_pressure(283.0f, 283.0f, &v), 0);
    NEAR((long)(v * 10.0f), 10000, 1);
    EQ(ce_sent_fuel_pressure(0.0f, 0.0f, &v), -1);      /* below 0 kPa */
    EQ(ce_sent_gm_pressure(198, 202), 1000);
    EQ(ce_sent_gm_pressure(0, 0), -19000);
}

static unsigned long f_bits(float f)
{
    p_u32 u;
    memcpy(&u, &f, sizeof(u));
    return (unsigned long)u;
}

/* rusEFI's etb.sentTpsIntegratedDecode (unit_tests/tests/actuators/test_etb_integrated.cpp)
 * plus the bit patterns of rusEFI's interpolateMsg formula over sig0 = 0..4095 (hash from
 * the formula compiled with -ffp-contract=off, see the report) for GM, Ford and Custom
 * types; Custom with min == max is NaN as in rusEFI (tps_valid stays 0). */
static void tps_rusefi(void)
{
    static const unsigned long want[6] = {938121526UL, 1317074031UL, 2654844313UL,
                                          2859318108UL, 2062540229UL, 2062540229UL};
    static const unsigned cust[6][2] = {{0, 0}, {0, 0}, {5000, 1000}, {123, 3971}, {0, 0}, {100, 100}};
    static const int types[6] = {CE_SENT_ETB_GM1, CE_SENT_ETB_FORD1, CE_SENT_ETB_CUSTOM,
                                 CE_SENT_ETB_CUSTOM, CE_SENT_ETB_CUSTOM, CE_SENT_ETB_CUSTOM};
    ce_sent_cfg cfg;
    int k, s;
    float tps;
    ce_sent c;
    ce_sent_out o;

    ce_sent_defaults(&cfg);
    cfg.etb_type = CE_SENT_ETB_GM1;
    tps = ce_sent_tps(&cfg, 3000.0f);
    NEAR((long)(tps * 1000.0f), 20246, 10);         /* ASSERT_NEAR(20.246, ..., EPS2D) */
    CHECK(tps > 20.2469f && tps < 20.2470f);       /* rusEFI: 20.246918 */
    cfg.etb_type = CE_SENT_ETB_CUSTOM;
    cfg.custom_tps_min = 5000;
    cfg.custom_tps_max = 1000;
    NEAR((long)(ce_sent_tps(&cfg, 2000.0f) * 1000.0f), 75000, 10);
    for (k = 0; k < 6; k++) {
        unsigned long h = 2166136261UL;
        cfg.etb_type = (p_u8)types[k];
        cfg.custom_tps_min = (p_u16)cust[k][0];
        cfg.custom_tps_max = (p_u16)cust[k][1];
        for (s = 0; s < 4096; s++) {
            float r = ce_sent_tps(&cfg, (float)s);
            h = ((h ^ (r >= 0.0f || r < 0.0f ? f_bits(r) : 0x7FC00000UL)) * 16777619UL) & 0xFFFFFFFFUL;
        }
        CHECK(h == want[k]);
    }
    /* equal x1, x2 (the default 0/0): NaN, not a valid throttle reading */
    cfg.custom_tps_min = 0;
    cfg.custom_tps_max = 0;
    cfg.etb_type = CE_SENT_ETB_CUSTOM;
    cfg.etb_input = 1;
    tps = ce_sent_tps(&cfg, 100.0f);
    CHECK(!(tps >= 0.0f || tps < 0.0f));
    run_cap(&caps[2], &c);
    ce_sent_on_frame(&cfg, &c, 0, &o);
    EQ(o.tps_valid, 0);
}

/* Random pulse streams (tests/sent_fz.h) hashed over the observable state after every
 * pulse; the expected values come from rusEFI's own sent_decoder.cpp at 4185dc5 run on
 * the same streams (return value, last message, unit time, statistics). */
static void fuzz(void)
{
    static const unsigned long want[SENT_FZ_MODES] = {3019359592UL, 2431290126UL, 725393553UL};
    int mode, run, i;
    for (mode = 0; mode < SENT_FZ_MODES; mode++) {
        unsigned long h = 2166136261UL;
        for (run = 0; run < SENT_FZ_RUNS; run++) {
            ce_sent c;
            sent_fz g;
            ce_sent_init(&c);
            sent_fz_start(&g, mode, run);
            for (i = 0; i < SENT_FZ_PULSES; i++) {
                p_u32 rx = 0;
                int a = ce_sent_decode(&c, (p_u32)sent_fz_pulse(&g, mode), 0);
                int has = ce_sent_get_msg(&c, &rx) == 0;
                h = sent_fz_mix(h, (unsigned long)(a + 2));
                h = sent_fz_mix(h, (unsigned long)has);
                h = sent_fz_mix(h, rx);
                h = sent_fz_mix(h, ce_sent_tick_time(&c));
                h = sent_fz_mix(h, c.stat.frames);
                h = sent_fz_mix(h, c.stat.restarts);
                h = sent_fz_mix(h, c.stat.short_err);
                h = sent_fz_mix(h, c.stat.pause);
                h = sent_fz_mix(h, c.stat.sc12);
                h = sent_fz_mix(h, c.stat.sc_crc_err);
                h = sent_fz_mix(h, c.stat.long_err);
                h = sent_fz_mix(h, c.stat.sync_err);
                h = sent_fz_mix(h, c.stat.crc_err);
                h = sent_fz_mix(h, c.stat.sc16);
                if (i % 50 == 49) {         /* the whole slow channel mailbox (-1: not found) */
                    int id;
                    for (id = 0; id < 256; id++)
                        h = sent_fz_mix(h, (unsigned long)ce_sent_slow_value(&c, (p_u8)id));
                }
            }
        }
        CHECK(h == want[mode]);
    }
}

void test_sent(void)
{
    ce_sent c;
    size_t i;
    fuzz();
    for (i = 0; i < P_ARRAY_LEN(caps); i++)
        run_cap(&caps[i], &c);
    /* slow channel contents, as rusEFI decodes them */
    run_cap(&caps[4], &c);
    EQ(ce_sent_slow_value(&c, 16), 757);
    EQ(ce_sent_slow_value(&c, 22), 759);
    run_cap(&caps[5], &c);
    EQ(ce_sent_slow_value(&c, 1), 0);
    EQ(ce_sent_slow_value(&c, 146), 1424);
    EQ(ce_sent_slow_value(&c, 147), 1360);
    EQ(ce_sent_slow_value(&c, 148), 2577);
    EQ(ce_sent_slow_value(&c, 149), 1087);
    EQ(ce_sent_slow_value(&c, 150), 3281);
    EQ(ce_sent_slow_value(&c, 151), 1262);
    run_cap(&caps[6], &c);
    EQ(ce_sent_slow_value(&c, 35), 786);
    run_cap(&caps[8], &c);
    EQ(ce_sent_slow_value(&c, 35), 785);
    synthetic();
    tps_rusefi();
    routing();
    conversions();
}
