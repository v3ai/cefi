/* test_cdash.c - CAN dash protocols (ce_cdash) against rusEFI.
 * rusEFI has no unit test for its dashes, so the reference is rusEFI's own
 * can_dash*.cpp (4185dc5) built unchanged on the host (CanTxMessage, Sensor and the engine
 * replaced by recorders): cdash_golden.h holds a hash of every frame group it sent for the
 * value sets of cdash_scen.h. Frames spelled out below are from the same run, except the E90
 * 0x39E clock frame (RTC 2026-12-08 13:45:07), which is derived by hand from the rusEFI code:
 * the harness ran with EFI_RTC 0. In-range values are identical on every host; the AiM boost
 * of a vacuum (MAP below baro) goes through an undefined float to uint16 conversion in rusEFI,
 * see test_cdash_aim_vacuum(). */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"

/* the tune the dashes read in place */
static ce_cfg tc;
#include "ce_cdash.h"
#include "ce_engine.h"
#include "fixtures/cdash_scen.h"
#include "fixtures/cdash_golden.h"

static void load(ce_cdash_in *in, const float *v)
{
    memset(in, 0, sizeof(*in));
    in->rpm = v[V_RPM]; in->clt = v[V_CLT]; in->iat = v[V_IAT]; in->map = v[V_MAP];
    in->baro = v[V_BARO]; in->tps1 = v[V_TPS]; in->pedal = v[V_PEDAL]; in->vss = v[V_VSS];
    in->vbat = v[V_VBAT]; in->fuel_temp = v[V_FUELT]; in->oil_temp = v[V_OILT];
    in->aux_temp1 = v[V_AUXT1]; in->oil_press = v[V_OILP]; in->fuel_press_low = v[V_FPLOW];
    in->fuel_press_inj = v[V_FPINJ]; in->lambda1 = v[V_LAM1]; in->lambda2 = v[V_LAM2];
    in->target_lambda = v[V_LAMT]; in->fuel_level = v[V_FUELLVL];
    in->egt[0] = v[V_EGT1]; in->egt[1] = v[V_EGT2]; in->egt[2] = v[V_EGT3]; in->egt[3] = v[V_EGT4];
    in->ethanol = v[V_ETH]; in->gear = v[V_GEAR]; in->timing = v[V_TIMING];
    in->inj_ms = v[V_INJMS]; in->inj_duty = v[V_INJDUTY]; in->stft = v[V_STFT];
    in->knock = v[V_KNOCK]; in->fuel_gps = v[V_FUELGPS];
    in->clt_valid = v[V_CLTOK] > 0.5f; in->vbat_valid = v[V_VBATOK] > 0.5f;
    in->baro_valid = v[V_BAROOK] > 0.5f;
    in->brake = v[V_BRAKE] > 0.5f; in->clutch = v[V_CLUTCH] > 0.5f;
    in->launch = v[V_LAUNCH] > 0.5f; in->launch_sw = v[V_LAUNCHSW] > 0.5f;
    in->ac_button = v[V_ACBTN] > 0.5f; in->ac_on = v[V_ACON] > 0.5f;
    in->fan = v[V_FAN] > 0.5f; in->fan2 = v[V_FAN2] > 0.5f;
    in->trig_errors = (p_u16)v[V_TRIGERR]; in->trig_events = (p_u16)v[V_TRIGEV];
}

static p_u32 fnv(p_u32 h, unsigned b)
{
    return ((h ^ (b & 0xFFu)) * 16777619UL) & 0xFFFFFFFFUL;
}

static p_u32 hash(const ce_cdash_out *o, int n)
{
    p_u32 h = 2166136261UL;
    int i, j;

    for (i = 0; i < n; i++) {
        for (j = 0; j < 4; j++)
            h = fnv(h, (unsigned)(o[i].f.id >> (8 * j)));
        h = fnv(h, (unsigned)o[i].f.len);
        h = fnv(h, o[i].bus);
        h = fnv(h, o[i].cat);
        for (j = 0; j < 8; j++)
            h = fnv(h, o[i].f.d[j]);
    }
    return h;
}

/* the frame with `id`, or 0 */
static const ce_cdash_out *find(const ce_cdash_out *o, int n, p_u32 id)
{
    int i;

    for (i = 0; i < n; i++)
        if (o[i].f.id == id)
            return &o[i];
    return 0;
}

static int is(const ce_cdash_out *o, int n, p_u32 id, int len, const unsigned char *d)
{
    const ce_cdash_out *f = find(o, n, id);

    return f && f->f.len == len && memcmp(f->f.d, d, 8) == 0;
}

static void cross_check(void)
{
    ce_cdash s;
    ce_cdash_in in;
    ce_cdash_out out[CE_CDASH_MAXOUT];
    int sc, p, k, n, idx = 0, bad = 0;

    ce_cfg_defaults(&tc);
    tc.canBaudRate = CE_CB_B1M;
    ce_cdash_init(&s);
    for (sc = 0; sc < CDASH_NSCEN; sc++) {
        load(&in, cdash_scen[sc]);
        for (p = 1; p <= CDASH_NPROTO; p++) {
            tc.canNbcType = (p_u8)((unsigned char)p);
            for (k = 0; k < CDASH_NCTR; k++) {
                in.now_ms = (p_u32)(1000UL + (unsigned long)sc * 100000UL + cdash_ctr[k] * 5UL);
                n = ce_cdash_update(&s, &tc, &in, ce_cb_cycle_flags(cdash_ctr[k]), out, CE_CDASH_MAXOUT);
                if (n != cdash_golden[idx].n || hash(out, n) != cdash_golden[idx].hash) {
                    if (bad < 10)
                        printf("cdash: scenario %d protocol %d tick %lu differs from rusEFI\n",
                               sc, p, (unsigned long)cdash_ctr[k]);
                    bad++;
                }
                idx++;
            }
        }
    }
    EQ(idx, 585);
    EQ(bad, 0);
}

static int upd(ce_cdash *s, int type, const ce_cdash_in *in, p_u32 ctr, ce_cdash_out *out)
{

    ce_cfg_defaults(&tc);
    tc.canNbcType = (p_u8)((unsigned char)type);
    tc.canBaudRate = CE_CB_B1M;
    return ce_cdash_update(s, &tc, in, ce_cb_cycle_flags(ctr), out, CE_CDASH_MAXOUT);
}

void test_cdash(void)
{
    ce_cdash s;
    ce_cdash_in in;
    ce_cdash_out o[CE_CDASH_MAXOUT];
    int n, i;
    const ce_cdash_out *f;
    static const unsigned char e46_a[8] = { 0x05, 0x0C, 0x00, 0x4B, 0x0C, 0x15, 0x00, 0x35 };
    static const unsigned char e46_b[8] = { 0x11, 0xB8, 0x00, 0x08, 0, 0, 0, 0 };
    static const unsigned char rx8[8] = { 0x2E, 0xE0, 0xFF, 0xFF, 0x4E, 0x20, 0x00, 0x00 };
    static const unsigned char rx8c[8] = { 0x93, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00 };
    static const unsigned char fiat[8] = { 0, 0, 0, 0x32, 0, 0, 0x5D, 0 };
    static const unsigned char w202[8] = { 0x08, 0x0B, 0xB8, 0, 0, 0, 0, 0 };
    static const unsigned char gen[8] = { 0, 0, 0, 0x2E, 0xE0, 0, 0, 0 };
    static const unsigned char mqb[8] = { 0, 0, 0, 0x59, 0x03, 0, 0, 0 };
    static const unsigned char mqb_on[8] = { 0, 0, 3, 0, 0, 0, 0, 0 };
    static const unsigned char nis_a[8] = { 0x23, 0x66, 0x00, 0xB8, 0x03, 0x00, 0x00, 0x70 };
    static const unsigned char nis_b[8] = { 0x42, 0x66, 0x00, 0xB8, 0x03, 0x00, 0x00, 0x70 };
    static const unsigned char e90_rpm[8] = { 0x01, 0xE0, 0x2E, 0, 0, 0, 0, 0 };
    static const unsigned char e90_rpm2[8] = { 0x02, 0xE0, 0x2E, 0, 0, 0, 0, 0 };
    static const unsigned char e90_tmp[8] = { 0x8B, 0x95, 0x01, 0xC8, 0xA7, 0xD3, 0x0D, 0xA8 };
    static const unsigned char e90_spd[8] = { 0x6D, 0x00, 0x6D, 0x00, 0x6D, 0x00, 0xD0, 0xF7 };
    static const unsigned char e90_time[8] = { 0x0D, 0x2D, 0x07, 0x08, 0xCF, 0xEA, 0xF7, 0xF2 };
    static const unsigned char aim0[8] = { 0xB8, 0x0B, 0x7A, 0x3F, 0x90, 0x65, 0x10, 0x27 };
    static const unsigned char aim4[8] = { 0x4E, 0x07, 0x00, 0xAF, 0xEF, 0x02, 0x03, 0x00 };
    static const unsigned char aim7[8] = { 0, 0, 0, 0, 0xD0, 0x07, 0xD0, 0x07 };
    static const unsigned char ms0[8] = { 0xB0, 0x04, 0xB8, 0x0B, 0x94, 0x07, 0xFA, 0x00 };
    static const unsigned char ms2[8] = { 0x93, 0x93, 0x0A, 0x00, 0x00, 0x00, 0x32, 0x00 };
    static const unsigned char ht360[8] = { 0x0B, 0xB8, 0x04, 0xB0, 0x00, 0xFA, 0, 0 };
    static const unsigned char ht3e4[8] = { 0x00, 0x04, 0x80, 0x31, 0, 0, 0, 0 };
    static const unsigned char ht3e0[8] = { 0x0E, 0x2F, 0x0B, 0xD7, 0x0B, 0x73, 0, 0 };
    static const unsigned char hon_tach[8] = { 0x02, 0x0B, 0xB8, 0x1D, 0, 0, 0, 0 };
    static const unsigned char hon_spd[8] = { 0x3E, 0x80, 0, 0, 0x3E, 0x80, 0, 0x17 };
    static const unsigned char hon_cel[8] = { 0x00, 0xEA, 0, 0, 0, 0, 0, 0x2A };
    static const unsigned char hon_tmp[8] = { 0x82, 0x46, 0, 0, 0, 0, 0, 0x29 };

    /* every protocol, five value sets, nine ticks: identical to rusEFI's frames */
    cross_check();

    /* the tick flags: CanCycle::computeFlags */
    EQ(ce_cb_cycle_flags(0), 0x1FFu);
    EQ(ce_cb_cycle_flags(1), 0x01u);
    EQ(ce_cb_cycle_flags(2), 0x03u);
    EQ(ce_cb_cycle_flags(4), 0x07u);
    EQ(ce_cb_cycle_flags(10), 0x0Bu);
    EQ(ce_cb_cycle_flags(20), 0x1Fu);
    EQ(ce_cb_cycle_flags(40), 0x3Fu);
    EQ(ce_cb_cycle_flags(50), 0x4Bu);
    EQ(ce_cb_cycle_flags(100), 0xDFu);

    load(&in, cdash_scen[0]);
    ce_cdash_init(&s);
    ce_cfg_defaults(&tc);
    EQ(tc.canNbcType, CE_NBC_NONE);
    EQ(tc.canBaudRate, CE_CB_B500K);
    EQ(ce_cdash_update(&s, &tc, &in, ce_cb_cycle_flags(0), o, CE_CDASH_MAXOUT), 0);   /* none: nothing sent */
    tc.canNbcType = (p_u8)(CE_NBC_COUNT);
    EQ(ce_cdash_update(&s, &tc, &in, ce_cb_cycle_flags(0), o, CE_CDASH_MAXOUT), -1);  /* unsupported */
    tc.canNbcType = (p_u8)(CE_NBC_HALTECH);                                   /* needs 1 Mbit/s */
    EQ(ce_cdash_update(&s, &tc, &in, ce_cb_cycle_flags(0), o, CE_CDASH_MAXOUT), -1);
    tc.canBaudRate = CE_CB_B1M;
    EQ(ce_cdash_update(&s, &tc, &in, ce_cb_cycle_flags(0), o, CE_CDASH_MAXOUT), 38);
    EQ(ce_cdash_update(&s, &tc, &in, ce_cb_cycle_flags(0), o, 5), 5);                  /* limited to max */

    /* frames of the first value set, spelled out */
    n = upd(&s, CE_NBC_BMW_E46, &in, 0, o);
    EQ(n, 2);
    CHECK(is(o, n, 0x316, 8, e46_a));
    CHECK(is(o, n, 0x329, 8, e46_b));
    n = upd(&s, CE_NBC_MAZDA_RX8, &in, 0, o);
    EQ(n, 4);
    CHECK(is(o, n, 0x201, 8, rx8));
    CHECK(is(o, n, 0x420, 8, rx8c));
    {   /* battery light below 13 V, coolant light on a sensor failure */
        ce_cdash_in lo = in;

        lo.vbat = 12.0f;
        lo.clt_valid = 0;
        n = upd(&s, CE_NBC_MAZDA_RX8, &lo, 0, o);
        f = find(o, n, 0x420);
        CHECK(f != 0);
        EQ(f->f.d[0], 57);
        EQ(f->f.d[6], 0x42);
    }
    n = upd(&s, CE_NBC_FIAT, &in, 0, o);
    CHECK(n == 1 && is(o, n, 0x561, 8, fiat));
    n = upd(&s, CE_NBC_W202_C180, &in, 0, o);
    EQ(n, 4);
    CHECK(is(o, n, 0x308, 8, w202));
    n = upd(&s, CE_NBC_GENESIS_COUPE, &in, 0, o);
    CHECK(n == 2 && is(o, n, 0x316, 8, gen));
    n = upd(&s, CE_NBC_MQB, &in, 0, o);
    CHECK(n == 2 && is(o, n, 0x107, 8, mqb) && is(o, n, 0x3C0, 4, mqb_on));

    /* Nissan: the rolling byte of 0x23D walks 0x23, 0x42, 0x63, 0x03 */
    ce_cdash_init(&s);
    n = upd(&s, CE_NBC_NISSAN_VQ, &in, 0, o);
    CHECK(n == 3 && is(o, n, 0x23D, 8, nis_a));
    EQ(find(o, n, 0x551)->cat, CE_CB_CAT_OBD);
    EQ(find(o, n, 0x551)->f.d[0], 135);
    n = upd(&s, CE_NBC_NISSAN_VQ, &in, 10, o);
    CHECK(is(o, n, 0x23D, 8, nis_b));
    n = upd(&s, CE_NBC_NISSAN_VQ, &in, 20, o);
    EQ(find(o, n, 0x23D)->f.d[0], 0x63);
    n = upd(&s, CE_NBC_NISSAN_VQ, &in, 30, o);
    EQ(find(o, n, 0x23D)->f.d[0], 0x03);

    /* BMW E90: counters, speed accumulator, the clock sent once */
    ce_cdash_init(&s);
    in.now_ms = 1000;
    in.rtc_year = 2026; in.rtc_month = 12; in.rtc_day = 8;
    in.rtc_hour = 13; in.rtc_min = 45; in.rtc_sec = 7;
    n = upd(&s, CE_NBC_BMW_E90, &in, 0, o);
    EQ(n, 11);
    CHECK(is(o, n, 0x175, 3, e90_rpm));
    CHECK(is(o, n, 0x1D0, 8, e90_tmp));
    CHECK(is(o, n, 0x1A6, 8, e90_spd));
    CHECK(is(o, n, 0x39E, 8, e90_time));
    EQ(find(o, n, 0x175)->cat, CE_CB_CAT_OBD);
    n = upd(&s, CE_NBC_BMW_E90, &in, 10, o);         /* 50 ms tick: no clock, no 100 ms frames */
    EQ(n, 4);
    CHECK(is(o, n, 0x175, 3, e90_rpm2));
    EQ(find(o, n, 0x1D0)->f.d[2], 2);
    n = upd(&s, CE_NBC_BMW_E90, &in, 1, o);
    EQ(n, 0);
    {   /* the rpm counter counts 1 .. 0xFE, then jumps to 0xF0 (never 0xFF) */
        int prev = 2, cur, jumps = 0;

        for (i = 0; i < 300; i++) {
            n = upd(&s, CE_NBC_BMW_E90, &in, 10u * (p_u32)(i + 1), o);
            cur = find(o, n, 0x175)->f.d[0];
            CHECK(cur != 0xFF);
            if (prev == 0xFE) {
                EQ(cur, 0xF0);
                jumps++;
            }
            prev = cur;
        }
        CHECK(jumps >= 2);
    }

    /* Honda: checksum of the first value set's tach frame, order of the frames */
    ce_cdash_init(&s);
    n = upd(&s, CE_NBC_HONDA_K, &in, 0, o);
    EQ(n, 9);
    EQ(o[0].f.id, 0x324u);
    EQ(o[8].f.id, 0x1DCu);
    CHECK(is(o, n, 0x1DC, 4, hon_tach));
    CHECK(is(o, n, 0x158, 8, hon_spd));
    CHECK(is(o, n, 0x17C, 8, hon_cel));
    CHECK(is(o, n, 0x324, 8, hon_tmp));
    EQ(o[0].cat, CE_CB_CAT_HONDA);
    {
        unsigned char d[4];

        d[0] = 0x02; d[1] = 0x0B; d[2] = 0xB8; d[3] = 0x10;
        EQ(ce_cdash_honda_csum(0x1DC, 4, d), 0x0D);
    }

    /* AiM (10 ms), MS broadcast (10 ms, base id from the settings) */
    ce_cdash_init(&s);
    n = upd(&s, CE_NBC_AIM, &in, 2, o);
    EQ(n, 8);
    CHECK(is(o, n, 0x5F0, 8, aim0));
    CHECK(is(o, n, 0x5F4, 8, aim4));
    CHECK(is(o, n, 0x5F7, 8, aim7));
    EQ(upd(&s, CE_NBC_AIM, &in, 1, o), 0);
    tc.canNbcType = (p_u8)(CE_NBC_AIM);
    tc.canBroadcastUseChannel = 1;
    n = ce_cdash_update(&s, &tc, &in, ce_cb_cycle_flags(2), o, CE_CDASH_MAXOUT);
    EQ(o[0].bus, 1);
    n = upd(&s, CE_NBC_MS_SIMPLE, &in, 2, o);
    EQ(n, 5);
    CHECK(is(o, n, 0x5E8, 8, ms0));
    CHECK(is(o, n, 0x5EA, 8, ms2));
    /* the base id is rusEFI's constant 1512 (can_dash_ms.cpp), no tune field */
    EQ(o[0].f.id, 1512u);
    EQ(o[4].f.id, 1516u);

    /* Haltech: 50 Hz, 20 Hz, 10 Hz and 5 Hz groups; the switch bits */
    n = upd(&s, CE_NBC_HALTECH, &in, 4, o);
    EQ(n, 9);
    CHECK(is(o, n, 0x360, 8, ht360));
    n = upd(&s, CE_NBC_HALTECH, &in, 40, o);
    EQ(n, 38);
    CHECK(is(o, n, 0x3E4, 8, ht3e4));
    CHECK(is(o, n, 0x3E0, 8, ht3e0));
    n = upd(&s, CE_NBC_HALTECH, &in, 10, o);         /* 20 Hz group only */
    EQ(n, 18);

    for (i = 0; i < n; i++)
        t_mix(o[i].f.d, 8);
}

/* AiM 0x5F4 Boost with MAP below baro. rusEFI converts the negative float to uint16: that is
 * undefined; the Cortex-M4 build (vcvt.u32.f32) saturates to 0, which is what cefi sends. The
 * rusEFI host build (x86) gives a wrapped value instead, so the cross-check sets avoid it. */
static void test_cdash_aim_vacuum(void)
{
    ce_cdash_in in;
    ce_cdash s;
    ce_cdash_out o[CE_CDASH_MAXOUT];
    int n;

    memset(&in, 0, sizeof(in));
    in.map = 40.0f;
    in.baro = 101.3f;
    in.baro_valid = 1;
    ce_cfg_defaults(&tc);
    tc.canNbcType = (p_u8)(CE_NBC_AIM);
    ce_cdash_init(&s);
    n = ce_cdash_update(&s, &tc, &in, ce_cb_cycle_flags(0), o, CE_CDASH_MAXOUT);
    CHECK(n > 0);
    EQ(find(o, n, 0x5F4u) != 0, 1);
    EQ(find(o, n, 0x5F4u)->f.d[0], 0);
    EQ(find(o, n, 0x5F4u)->f.d[1], 0);
}

/* the inputs from a cefi engine */
void test_cdash_engine(void)
{
    static ce_cfg cfg;
    static ce_engine e;
    ce_cdash_in in;
    ce_cdash s;
    ce_cdash_out o[CE_CDASH_MAXOUT];
    int n;
    static const unsigned char e46_a[8] = { 0x05, 0x0C, 0x00, 0x4B, 0x0C, 0x15, 0x00, 0x35 };

    ce_cfg_defaults(&cfg);
    ce_engine_init(&e, &cfg);
    e.rpm = 3000;
    e.clt10 = 900;
    e.iat10 = 300;
    e.map10 = 1200;
    e.baro10 = 1013;
    e.vbat = 14000;
    e.speed10 = 1000;
    e.cur.adv = -500;                      /* 5 deg ATDC */
    e.ms = 1234;
    ce_cdash_load(&in, &e);
    EQ((long)in.rpm, 3000);
    EQ((long)in.clt, 90);
    EQ((long)(in.map * 10.0f), 1200);
    EQ((long)in.vss, 100);
    EQ((long)in.vbat, 14);
    EQ((long)in.timing, 715);
    EQ(in.now_ms, 1234);
    EQ(in.clt_valid, 1);
    ce_cdash_init(&s);
    n = upd(&s, CE_NBC_BMW_E46, &in, 0, o);
    CHECK(n == 2 && is(o, n, 0x316, 8, e46_a));
    test_cdash_aim_vacuum();

    /* injector duty: ms * rpm / 1200 once per cycle (sequential), / 600 every revolution */
    e.squirt_us = 4000;
    e.inj_spc = 1;
    ce_cdash_load(&in, &e);
    NEAR((long)(in.inj_duty * 100.0f + 0.5f), 1000, 1);      /* 4 ms * 3000 / 1200 = 10 % */
    e.inj_spc = 2;                                      /* batch, simultaneous, cranking */
    ce_cdash_load(&in, &e);
    NEAR((long)(in.inj_duty * 100.0f + 0.5f), 2000, 1);      /* 20 % */

    /* a failed CLT reads 0, as Sensor::getOrZero() */
    e.status |= CE_ST_CLT_FAIL;
    ce_cdash_load(&in, &e);
    EQ((long)in.clt, 0);
    EQ(in.clt_valid, 0);
}

