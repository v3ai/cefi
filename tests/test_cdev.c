/* test_cdev.c - CAN devices: AEM X-series lambda and EGT receivers (ce_rcan), CAN IMUs and
 * the MS I/O box (ce_cdev). The AEM cases are rusEFI's own CanWideband tests
 * (unit_tests/tests/controllers/can/test_can_wideband.cpp), which also pass when run
 * in rusEFI's rusefi_test at 4185dc5; the IMU and I/O box cases are derived from
 * can_rx.cpp and can_gpio_msiobox.cpp. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_cdev.h"
#include "ce_rcan.h"

static void frame(ce_can_frame *f, p_u32 id, int ext, int len, const unsigned char *d)
{
    int i;

    f->id = id;
    f->ext = ext;
    f->len = len;
    for (i = 0; i < 8; i++)
        f->d[i] = d ? d[i] : 0;
}

/* the tune the receivers read in place */
static ce_cfg tc;

/* a frame for wideband `idx`: 1 if it gave a valid lambda */
static int wrx(ce_rcan *h, int idx, const ce_can_frame *f, p_u32 ms)
{
    unsigned r = ce_rcan_rx(h, &tc, 0, f, ms * 1000u) >> (idx * CE_RCAN_SHIFT);

    return (r & CE_RCAN_SAMPLE) != 0u && h->wbo[idx].afr_valid && !h->wbo[idx].is_fault;
}

static void test_aem(void)
{
    ce_rcan h;
    const ce_rcan_wbo *a = &h.wbo[0];
    ce_can_frame f;
    /* AcceptFrameId0 / AcceptFrameId1 */
    ce_cfg_defaults(&tc);
    tc.canWbo1_type = CE_WBO_AEM; tc.canWbo1_reId = 0; tc.canWbo1_aemId = 0; tc.afrExpAverageAlpha = 1.0f;
    frame(&f, 0x180, 1, 8, 0);
    CHECK(ce_rcan_accept(&tc, 0, 0, &f));                    /* AEM: extended 0x180 */
    f.ext = 0;
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));                   /* with a standard id: no */
    tc.canWbo1_type = CE_WBO_RUSEFI;
    f.id = 0x190;
    CHECK(ce_rcan_accept(&tc, 0, 0, &f));                    /* rusEFI standard data */
    f.id = 0x191;
    CHECK(ce_rcan_accept(&tc, 0, 0, &f));                    /* and diag */
    f.ext = 1; f.id = 0x190;
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));                   /* extended rusEFI id: no */
    f.id = 0x191;
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    tc.canWbo1_type = CE_WBO_AEM; tc.canWbo1_aemId = 1;
    f.id = 0x181;
    CHECK(ce_rcan_accept(&tc, 0, 0, &f));
    f.id = 0x180;
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    tc.canWbo1_type = CE_WBO_RUSEFI; tc.canWbo1_reId = 1;
    f.ext = 0; f.id = 0x192;
    CHECK(ce_rcan_accept(&tc, 0, 0, &f));
    f.id = 0x193;
    CHECK(ce_rcan_accept(&tc, 0, 0, &f));
    f.id = 0x190;
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    tc.canWbo1_type = CE_WBO_DISABLED;
    f.id = 0x192;
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    tc.canWbo1_type = CE_WBO_AEM; tc.canWbo1_aemId = 0;
    frame(&f, 0x180, 1, 7, 0);                       /* DLC must be 8 */
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));

    {   /* DecodeAemXSeriesInvalidLambda: byte 6 = 0b01000000 (valid bit clear) */
        static const unsigned char d[8] = { 0x1F, 0x40, 0, 0, 0x79, 0x6E, 0x40, 0 };

        ce_rcan_init(&h);
        frame(&f, 0x180, 1, 8, d);
        CHECK(!wrx(&h, 0, &f, 100));
        CHECK(!a->st.is_valid);
    }
    {   /* DecodeAemXSeriesSensorFault: byte 7 = 0b10 */
        static const unsigned char d[8] = { 0x1F, 0x40, 0, 0, 0x79, 0x6E, 0, 0x02 };

        ce_rcan_init(&h);
        frame(&f, 0x180, 1, 8, d);
        CHECK(!wrx(&h, 0, &f, 100));
    }
    {   /* DecodeAemXSeriesValidLambda: 0x2F00 = 12032 -> 1.2032 */
        static const unsigned char d[8] = { 0x2F, 0x00, 0, 0, 0, 0, 0x82, 0 };

        ce_rcan_init(&h);
        frame(&f, 0x180, 1, 8, d);
        CHECK(wrx(&h, 0, &f, 100));
        NEAR((long)(a->lambda * 10000.0f + 0.5f), 12032, 1);
        NEAR((long)(a->smoothed * 10000.0f + 0.5f), 12032, 1);
        CHECK(a->st.fae_detected);                                /* bit 1: LSU 4.9 detected */
        EQ(a->st.state_code, CE_WBS_RUNNING);
        EQ(a->st.can_silent, 0);
    }
    {   /* DecodeValidAemFormat: 0x1F40 = 8000 -> 0.8, then invalid data, then a fault */
        static const unsigned char ok[8] = { 0x1F, 0x40, 0, 0, 0, 0, 0x82, 0 };
        static const unsigned char inv[8] = { 0x1F, 0x40, 0, 0, 0, 0, 0x02, 0 };
        static const unsigned char flt[8] = { 0x1F, 0x40, 0, 0, 0, 0, 0x82, 0x40 };

        ce_rcan_init(&h);
        CHECK(!a->st.is_valid);
        frame(&f, 0x180, 1, 8, ok);
        CHECK(wrx(&h, 0, &f, 100));
        CHECK(a->st.is_valid);
        NEAR((long)(a->lambda * 10000.0f + 0.5f), 8000, 1);
        frame(&f, 0x180, 1, 8, inv);
        CHECK(!wrx(&h, 0, &f, 110));
        CHECK(!a->st.is_valid);
        EQ(a->st.state_code, CE_WBS_WARMUP);
        frame(&f, 0x180, 1, 8, ok);
        CHECK(wrx(&h, 0, &f, 120));
        frame(&f, 0x180, 1, 8, flt);
        CHECK(!wrx(&h, 0, &f, 130));
        CHECK(!a->st.is_valid);
        EQ(a->st.state_code, CE_WBS_HACK_INVALID_AEM);
        /* the sensor falls silent: three missed frames */
        frame(&f, 0x180, 1, 8, ok);
        CHECK(wrx(&h, 0, &f, 200));
        ce_rcan_time(&h, &tc, 220u * 1000u);
        CHECK(a->st.is_valid);
        ce_rcan_time(&h, &tc, 231u * 1000u);
        CHECK(!a->st.is_valid);
        EQ(a->st.can_silent, 1);
        EQ(a->st.state_code, CE_WBS_CAN_SILENT);
    }
    {   /* smoothing: ExpAverage, alpha 0.5 */
        static const unsigned char l1[8] = { 0x1F, 0x40, 0, 0, 0, 0, 0x82, 0 };
        static const unsigned char l2[8] = { 0x2F, 0x00, 0, 0, 0, 0, 0x82, 0 };

        tc.afrExpAverageAlpha = 0.5f;
        ce_rcan_init(&h);
        frame(&f, 0x180, 1, 8, l1);
        (void)wrx(&h, 0, &f, 10);
        frame(&f, 0x180, 1, 8, l2);
        (void)wrx(&h, 0, &f, 20);
        NEAR((long)(a->smoothed * 10000.0f + 0.5f), 10016, 1);   /* (0.8 + 1.2032) / 2 */
        t_mix_u32((p_u32)(a->smoothed * 10000.0f));
    }
    {   /* defaults: alpha 1 (default_base_engine.cpp:240), ids = sensor index; the smoothed
           value follows a second sample */
        static const unsigned char l1[8] = { 0x1F, 0x40, 0, 0, 0, 0, 0x82, 0 };
        static const unsigned char l2[8] = { 0x2F, 0x00, 0, 0, 0, 0, 0x82, 0 };

        ce_cfg_defaults(&tc);
        EQ(tc.canWbo2_reId, 1);
        EQ(tc.canWbo2_aemId, 1);
        EQ(tc.canWbo2_type, CE_WBO_RUSEFI);
        CHECK(tc.afrExpAverageAlpha > 0.99f && tc.afrExpAverageAlpha < 1.01f);
        tc.canWbo2_type = CE_WBO_AEM;
        ce_rcan_init(&h);
        frame(&f, 0x181, 1, 8, l1);
        CHECK(wrx(&h, 1, &f, 10));
        frame(&f, 0x181, 1, 8, l2);
        CHECK(wrx(&h, 1, &f, 20));
        NEAR((long)(h.wbo[1].smoothed * 10000.0f + 0.5f), 12032, 1);
        NEAR((long)(h.wbo[1].lambda * 10000.0f + 0.5f), 12032, 1);
    }
}

static void test_egt(void)
{
    ce_aem_egt e;
    ce_can_frame f;
    static const unsigned char d[8] = { 0x03, 0x20, 0, 0, 0, 0, 0, 0 };   /* 800 C */
    float v = 0.0f;

    ce_aem_egt_init(&e);
    CHECK(!ce_aem_egt_get(&e, 0, 0, &v));
    frame(&f, 0x000A0305UL + 2, 1, 8, d);
    CHECK(ce_aem_egt_rx(&e, &f, 1000));
    CHECK(ce_aem_egt_get(&e, 2, 1100, &v));
    EQ((long)v, 800);
    CHECK(!ce_aem_egt_get(&e, 1, 1100, &v));
    CHECK(!ce_aem_egt_get(&e, 2, 1301, &v));         /* 300 ms timeout */
    f.id = 0x000A0305UL + 6;
    CHECK(!ce_aem_egt_rx(&e, &f, 1000));             /* only 6 channels */
    f.id = 0x000A0304UL;
    CHECK(!ce_aem_egt_rx(&e, &f, 1000));
}

static void test_imu(void)
{
    ce_imu m;
    ce_can_frame f;
    /* yaw raw 0x8000 + 1000 = 0x83E8, lateral raw 0x8000 - 500 = 0x7E0C */
    static const unsigned char y[8] = { 0xE8, 0x83, 0, 0, 0x0C, 0x7E, 0, 0 };
    static const unsigned char r[8] = { 0, 0, 0, 0, 0x64, 0x80, 0, 0 };   /* +100 */
    static const unsigned char z[8] = { 0, 0, 0, 0, 0x00, 0x80, 0, 0 };   /* 0 */

    ce_imu_init(&m);
    frame(&f, 0x174, 0, 8, y);
    CHECK(!ce_imu_rx(&m, CE_IMU_NONE, &f));
    CHECK(!ce_imu_rx(&m, CE_IMU_VAG, &f));           /* rusEFI decodes nothing for VAG */
    CHECK(ce_imu_rx(&m, CE_IMU_MM5_10, &f));
    NEAR((long)(m.yaw_rate * 1000.0f), 5000, 1);     /* 1000 * 0.005 deg/s */
    NEAR((long)(m.lat * 1000000.0f), -63700, 5);     /* -500 * 0.0001274 g */
    frame(&f, 0x178, 0, 8, r);
    CHECK(ce_imu_rx(&m, CE_IMU_MM5_10, &f));
    NEAR((long)(m.lon * 1000000.0f), 12740, 5);
    frame(&f, 0x17C, 0, 8, z);
    CHECK(ce_imu_rx(&m, CE_IMU_MM5_10, &f));
    EQ((long)(m.vert * 1000.0f), 0);
    f.id = 0x175;
    CHECK(!ce_imu_rx(&m, CE_IMU_MM5_10, &f));
    f.id = 0x174; f.ext = 1;
    CHECK(!ce_imu_rx(&m, CE_IMU_MM5_10, &f));        /* standard ids only */

    ce_imu_init(&m);                                 /* Mercedes A 006 542 26 18 */
    frame(&f, 0x150, 0, 8, y);
    CHECK(ce_imu_rx(&m, CE_IMU_TYPE_MB_A0065422618, &f));
    NEAR((long)(m.yaw_rate * 1000.0f), 5000, 1);
    frame(&f, 0x151, 0, 8, r);
    CHECK(ce_imu_rx(&m, CE_IMU_TYPE_MB_A0065422618, &f));
    NEAR((long)(m.lon * 1000000.0f), 12740, 5);
    frame(&f, 0x17C, 0, 8, z);
    CHECK(!ce_imu_rx(&m, CE_IMU_TYPE_MB_A0065422618, &f));   /* no Z axis on this one */
}

static void test_iobox(void)
{
    ce_iobox b;
    ce_can_frame out[CE_IOBOX_MAXOUT], f;
    int n;
    static const unsigned char who[8] = { 3, 0, 0, 0, 0x13, 0x88, 0x00, 0x42 };
    static const unsigned char adc14[8] = { 0x01, 0x23, 0x04, 0x56, 0x07, 0x89, 0x0A, 0xBC };
    static const unsigned char adc57[8] = { 0x05, 0, 0x00, 0x11, 0x00, 0x22, 0x00, 0x33 };
    static const unsigned char tach[8] = { 0x00, 0x01, 0x23, 0x45, 0x00, 0x10, 0x02, 0x00 };

    ce_cfg_defaults(&tc);
    EQ(CE_IOBOX_PERIOD_MS, 20);
    ce_iobox_init(&b);
    EQ(ce_iobox_config(&b, &tc, 0), -1);              /* off in the tune */
    tc.msIoBox0_id = 2;                              /* ID220 */
    EQ(ce_iobox_config(&b, &tc, 0), 0);
    EQ(b.base, 0x220u);
    EQ(b.state, CE_IOBOX_WAIT_INIT);

    n = ce_iobox_tick(&b, 0, out, CE_IOBOX_MAXOUT);  /* ping */
    EQ(n, 1);
    EQ(out[0].id, 0x220u);
    EQ(out[0].len, 1);                                /* rusEFI: the ping is CanTxTyped<iobox_ping>, DLC sizeof(an empty packed struct) = 1 */
    EQ(b.state, CE_IOBOX_WAIT_WHOAMI);

    frame(&f, 0x228, 0, 8, who);
    CHECK(ce_iobox_accept(&b, &f));
    f.id = 0x227;
    CHECK(!ce_iobox_accept(&b, &f));
    f.id = 0x22E;
    CHECK(ce_iobox_accept(&b, &f));
    f.id = 0x22F;
    CHECK(!ce_iobox_accept(&b, &f));
    f.id = 0x228; f.ext = 1;
    CHECK(!ce_iobox_accept(&b, &f));

    /* outputs set before the box is up: sent with the answer to the whoami */
    EQ(ce_iobox_write(&b, 1, 1), 0);
    EQ(ce_iobox_write(&b, 8, 1), -1);
    EQ(ce_iobox_set_pwm(&b, 4, 100.0f, 0.25f), 0);
    EQ(ce_iobox_set_pwm(&b, 7, 100.0f, 0.25f), -1);
    EQ(ce_iobox_diag(&b, 0, 10), CE_PIN_DRIVER_OFF);
    EQ(ce_iobox_diag(&b, 16, 10), CE_PIN_UNKNOWN);

    frame(&f, 0x228, 0, 8, who);
    n = ce_iobox_rx(&b, &f, 10, out, CE_IOBOX_MAXOUT);
    EQ(n, 3);
    EQ(b.state, CE_IOBOX_READY);
    EQ(b.version, 3);
    EQ(b.pwm_hz, 20000UL);                           /* 0x1388 = 5000 -> 0.01 us units */
    EQ(out[0].id, 0x221u);                           /* config */
    EQ(out[0].d[0], 0x10);                           /* PWM mode on output 4 */
    EQ(out[0].d[4], 20);
    EQ(out[0].d[5], 20);
    EQ(out[1].id, 0x224u);                           /* PWM5 / PWM6 */
    EQ(out[1].len, 8);
    EQ(out[1].d[0], 0x00); EQ(out[1].d[1], 0x32);    /* 20000 Hz / 100 Hz = 200 ticks: 50 on */
    EQ(out[1].d[2], 0x00); EQ(out[1].d[3], 0x96);    /* 150 off */
    EQ(out[1].d[4], 0); EQ(out[1].d[7], 0);
    EQ(out[2].id, 0x225u);                           /* PWM7 and the output bits */
    EQ(out[2].len, 5);
    EQ(out[2].d[4], 0x02);

    EQ(ce_iobox_diag(&b, 0, 20), CE_PIN_OK);
    frame(&f, 0x229, 0, 8, adc14);
    EQ(ce_iobox_rx(&b, &f, 20, out, CE_IOBOX_MAXOUT), 0);
    EQ(b.adc[0], 0x0123); EQ(b.adc[3], 0x0ABC);
    frame(&f, 0x22A, 0, 8, adc57);
    EQ(ce_iobox_rx(&b, &f, 30, out, CE_IOBOX_MAXOUT), 0);
    EQ(b.adc[4], 0x11); EQ(b.adc[6], 0x33);
    EQ(ce_iobox_read(&b, 8), 1);                     /* inputs 0 and 2 high */
    EQ(ce_iobox_read(&b, 9), 0);
    EQ(ce_iobox_read(&b, 10), 1);
    EQ(ce_iobox_read(&b, 3), -1);                    /* an output */
    frame(&f, 0x22C, 0, 8, tach);                    /* TACH2 */
    EQ(ce_iobox_rx(&b, &f, 40, out, CE_IOBOX_MAXOUT), 0);
    EQ(b.tach[1].period, 0x00012345UL);
    EQ(b.tach[1].teeth, 0x10);
    EQ(b.tach[1].total_tooth, 0x200);

    /* a changed output goes out on the next tick */
    EQ(ce_iobox_write(&b, 0, 1), 0);
    n = ce_iobox_tick(&b, 50, out, CE_IOBOX_MAXOUT);
    EQ(n, 3);                  /* config (rusEFI does not clear it after whoami), PWM5/6, PWM7 + bits */
    EQ(out[n - 1].d[4], 0x03);
    n = ce_iobox_tick(&b, 51, out, CE_IOBOX_MAXOUT);
    EQ(n, 2);                                        /* rusEFI resends on every poll */
    /* going back to an on/off output reconfigures */
    EQ(ce_iobox_write(&b, 4, 0), 0);
    n = ce_iobox_tick(&b, 52, out, CE_IOBOX_MAXOUT);
    EQ(n, 2);
    EQ(out[0].id, 0x221u);
    EQ(out[0].d[0], 0x00);

    /* no packet for 3 periods: failed (strictly more than 60 ms, Timer::hasElapsedMs); a
       second later it pings again */
    (void)ce_iobox_tick(&b, 40 + 60, out, CE_IOBOX_MAXOUT);
    EQ(b.state, CE_IOBOX_READY);
    EQ(ce_iobox_diag(&b, 0, 40 + 60), CE_PIN_OK);
    (void)ce_iobox_tick(&b, 40 + 61, out, CE_IOBOX_MAXOUT);
    EQ(b.state, CE_IOBOX_FAILED);
    EQ(ce_iobox_diag(&b, 0, 200), CE_PIN_DRIVER_OFF);
    EQ(ce_iobox_tick(&b, 101 + 1000, out, CE_IOBOX_MAXOUT), 0);
    EQ(b.state, CE_IOBOX_FAILED);
    EQ(ce_iobox_tick(&b, 101 + 1001, out, CE_IOBOX_MAXOUT), 0);
    EQ(b.state, CE_IOBOX_WAIT_INIT);
    EQ(ce_iobox_tick(&b, 1102, out, CE_IOBOX_MAXOUT), 1);          /* ping */
    EQ(b.state, CE_IOBOX_WAIT_WHOAMI);
    EQ(ce_iobox_tick(&b, 1102 + 3, out, 4), -1);                   /* buffer too small: refused */
    (void)ce_iobox_tick(&b, 1102 + 100, out, CE_IOBOX_MAXOUT);
    EQ(b.state, CE_IOBOX_WAIT_WHOAMI);
    (void)ce_iobox_tick(&b, 1102 + 101, out, CE_IOBOX_MAXOUT);     /* no whoami in 100 ms */
    EQ(b.state, CE_IOBOX_FAILED);

    /* a whoami with zero periods must not divide by zero: defaults stay */
    ce_iobox_init(&b);
    tc.msIoBox0_id = 3;
    (void)ce_iobox_config(&b, &tc, 0);
    EQ(b.base, 0x240u);
    (void)ce_iobox_tick(&b, 0, out, CE_IOBOX_MAXOUT);
    memset(f.d, 0, 8);
    f.id = 0x248; f.ext = 0; f.len = 8;
    (void)ce_iobox_rx(&b, &f, 5, out, CE_IOBOX_MAXOUT);
    EQ(b.state, CE_IOBOX_READY);
    EQ(b.pwm_hz, 20000UL);
    t_mix_u32(b.pwm_hz);
}

void test_cdev(void)
{
    test_aem();
    test_egt();
    test_imu();
    test_iobox();
}
