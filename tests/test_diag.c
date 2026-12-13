/* test_diag.c - histograms, DynoView, the torque table, BEAN, the configuration wizard,
 * error handling and the performance trace (the SD log's cases are in test_tslog.c and
 * test_sdcard.c).
 * rusEFI's own tests were run on the rusEFI tree (unit_tests/build/rusefi_test, 4185dc5)
 * and their cases and numbers are translated here:
 *   test_util.cpp util.histogram                    test_dynoview.cpp DynoView.Base
 *   bean/test_bean_logic.cpp                        test_hash (util.hash)
 *   test_configuration_wizard.cpp                   test_config_error_refresh.cpp
 * The BEAN capture and the DynoView data are rusEFI's files (tests/fixtures). */
#include <string.h>
#include <stdlib.h>
#include "t.h"
#include "ce_hist.h"
#include "ce_dyno.h"
#include "ce_torque.h"
#include "ce_engine.h"
#include "ce_bean.h"
#include "ce_wiz.h"
#include "ce_err.h"
#include "ce_perf.h"
#include "ce_fmath.h"
#include "ce_str.h"
#include "fixtures/bean_mr2.h"
#include "fixtures/dyno_data.h"

/* ---- histogram ---- */
static ce_hist_ctx hctx;
static ce_hist hist;

static void test_hist(void)
{
    p_s32 result[5];
    int i;

    ce_hist_ctx_init(&hctx);
    /* util.histogram */
    EQ(ce_hist_index(&hctx, 239), 80);
    EQ(ce_hist_index(&hctx, 239239), 223);
    EQ(ce_hist_index(&hctx, 239239239), 364);
    /* the bounds, as rusEFI's double computation gives them (bucket 746 on differs, see ce_hist.c) */
    EQ(hctx.bounds[80], 231);
    EQ(hctx.bounds[100], 597);
    EQ(hctx.bounds[223], 236935L);
    EQ(hctx.bounds[364], 230304512L);
    CHECK(hctx.bounds[500] == 175407072013L);
    CHECK(hctx.bounds[600] == 23066250603304L);
    CHECK(hctx.bounds[700] == 3033240968131614L);
    CHECK(hctx.bounds[CE_HIST_BOUND_LENGTH - 1] == hctx.bounds[CE_HIST_BOUND_LENGTH - 2]);
    EQ(ce_hist_index(&hctx, -5), 0);

    CHECK(ce_hist_init(&hist, "test"));
    EQ(ce_hist_report(&hctx, &hist, result), 0);

    ce_hist_add(&hctx, &hist, 10);
    EQ(ce_hist_report(&hctx, &hist, result), 1);
    EQ(result[0], 10);

    ce_hist_add(&hctx, &hist, 10);                 /* the same value once more */
    EQ(ce_hist_report(&hctx, &hist, result), 2);
    EQ(result[0], 10);
    EQ(result[1], 10);

    ce_hist_add(&hctx, &hist, 10);
    ce_hist_add(&hctx, &hist, 10);
    ce_hist_add(&hctx, &hist, 10);
    ce_hist_add(&hctx, &hist, 1000);
    ce_hist_add(&hctx, &hist, 100);
    EQ(ce_hist_report(&hctx, &hist, result), 5);
    EQ(result[0], 5);
    EQ(result[1], 10);
    EQ(result[2], 10);
    EQ(result[3], 100);
    EQ(result[4], 1011);               /* "not expected to be exactly the same, the shape matters" */
    EQ(hist.total_count, 7);
    EQ(hist.total_value, 1150);

    /* extremes (no signed overflow, no read past the bounds; run by the sanitizer pass) */
    CHECK(ce_hist_init(&hist, "big"));
    ce_hist_add(&hctx, &hist, (p_s64)(P_U64_C(6000000000000000000)));
    ce_hist_add(&hctx, &hist, hctx.bounds[CE_HIST_BOUND_LENGTH - 1]);   /* INT64_MAX */
    EQ(ce_hist_report(&hctx, &hist, result), 2);
    EQ(result[1], 2147483647L);
    CHECK(hist.total_value == hctx.bounds[CE_HIST_BOUND_LENGTH - 1]);   /* saturated */
    for (i = 0; i < 6; i++)
        ce_hist_add(&hctx, &hist, hctx.bounds[CE_HIST_BOUND_LENGTH - 1]);
    EQ(ce_hist_report(&hctx, &hist, result), 5);
    EQ(result[4], 2147483647L);

    CHECK(!ce_hist_init(&hist, "a name longer than fifteen"));
    CHECK(strcmp(hist.name, "a name longer t") == 0);
    t_mix_u32((p_u32)result[4]);
}

/* ---- DynoView ---- */
static void test_dyno(void)
{
    static ce_cfg c;                        /* the tune: DynoView reads its settings there */
    ce_dyno d;
    long step_us_total = 0;
    int i;
    float dt, dh;
    float worst_t = 0.0f, worst_h = 0.0f;

    /* setDynoDefaults */
    ce_cfg_defaults(&c);
    EQ(c.dynoRpmStep, 100);
    EQ(c.dynoSaeTemperatureC, 20);
    EQ(c.dynoSaeRelativeHumidity, 80);
    EQ(c.dynoCarWheelDiaInch, 18);
    EQ(c.dynoCarWheelTireWidthMm, 235);
    EQ(c.dynoCarWheelAspectRatio, 40);
    EQ(c.dynoCarCarMassKg, 1000);
    EQ(c.dynoCarCargoMassKg, 95);
    CHECK(c.dynoCarGearFinalDrive > 4.19f && c.dynoCarGearFinalDrive < 4.21f);

    /* DynoView.Base */
    c.dynoRpmStep = 100;
    c.dynoSaeTemperatureC = 20;
    c.dynoSaeBaro = 101.32500411216164f;
    c.dynoSaeRelativeHumidity = 80;
    c.dynoCarWheelDiaInch = 18;
    c.dynoCarWheelTireWidthMm = 235;
    c.dynoCarWheelAspectRatio = 40;
    c.dynoCarGearPrimaryReduction = 1.0f;
    c.dynoCarGearRatio = 1.160f;
    c.dynoCarGearFinalDrive = 5.358f;
    c.dynoCarCarMassKg = 1413;
    c.dynoCarCargoMassKg = 180;
    c.dynoCarCoeffOfDrag = 0.29f;
    c.dynoCarFrontalAreaM2 = 1.8580608f;

    ce_dyno_clear(&d);
    ce_dyno_update(&d, &c, 0.0f, 0.0f, 0.0f);
    EQ(d.wheel_mm, 645);                   /* 18 in + 2 * 40 % of 235 mm */
    for (i = 0; i < DYNO_N; i++) {
        const dyno_row *r = &dyno_rows[i];
        float t, e1, e2;
        step_us_total += r->step_ms * 1000L;
        /* the clock as rusEFI hands it over: microseconds to float seconds */
        t = (float)step_us_total / 1000000.0f;
        ce_dyno_update(&d, &c, (float)r->rpm, (float)r->tps, t);
        /* rusEFI's own assert: close to the real car's numbers, +- 10 */
        CHECK(ce_fabs(r->hp - d.hp) <= 10.0f);
        CHECK(ce_fabs(r->torque - d.torque_nm) <= 10.0f);
        /* and what rusEFI's code computes for the same inputs: only powf/sqrtf differ */
        e1 = ce_fabs(r->ref_torque - d.torque_nm);
        e2 = ce_fabs(r->ref_hp - d.hp);
        if (e1 > worst_t)
            worst_t = e1;
        if (e2 > worst_h)
            worst_h = e2;
        t_mix_u32((p_u32)ce_f2i(d.torque_nm * 16.0f));
        t_mix_u32((p_u32)ce_f2i(d.hp * 16.0f));
    }
    dt = worst_t;
    dh = worst_h;
    CHECK(dt < 0.001f);                    /* measured: no difference at the fixture's digits */
    CHECK(dh < 0.001f);
    EQ(ce_dyno_hp(&d), 213);               /* getDynoviewHP / Torque truncate */
    EQ(ce_dyno_torque(&d), 243);

    /* a closed throttle ends the run; rpm 0 is ignored */
    ce_dyno_update(&d, &c, 3000.0f, 10.0f, 100.0f);
    EQ(ce_dyno_hp(&d), 0);
    EQ(ce_dyno_torque(&d), 0);
    CHECK(!ce_dyno_on_rpm(&d, &c, 3000, 100.5f, 98.0f));    /* the first point of a run */
    CHECK(ce_dyno_on_rpm(&d, &c, 3200, 101.0f, 98.0f));     /* the second one gives numbers */
    CHECK(d.hp > 0.0f);
    ce_dyno_update(&d, &c, 0.0f, 98.0f, 102.0f);
    CHECK(d.hp > 0.0f);                    /* no reset on rpm 0 */

    /* no gear ratio: no numbers, not a division by zero */
    c.dynoCarGearRatio = 0.0f;
    CHECK(!ce_dyno_on_rpm(&d, &c, 3400, 101.5f, 98.0f));
    EQ(ce_dyno_hp(&d), 0);
    c.dynoCarGearRatio = 1.160f;

    /* the engine's pass: every 50 ms, rusEFI's slow callback */
    ce_dyno_clear(&d);
    ce_dyno_slow(&d, &c, 1000u, 3000.0f, 98.0f);
    EQ(d.prev.rpm, 3000);
    ce_dyno_slow(&d, &c, 1049u, 3200.0f, 98.0f);
    EQ(d.prev_rpm, 0);                     /* not looked at yet */
    ce_dyno_slow(&d, &c, 1100u, 3200.0f, 98.0f);
    EQ(d.prev_rpm, 3200);
    CHECK(d.hp > 0.0f);

    /* the channels: hp and torque, zero without a dyno */
    {
        static ce_engine e;
        static unsigned char och[CE_OCH_SIZE];
        memset(&e, 0, sizeof(e));
        ce_engine_init(&e, &c);
        ce_engine_och(&e, och);
        EQ(ce_rd16le_s(och + 500), 0);
        EQ(ce_rd16le_s(och + 502), 0);
        d.hp = 213.9f;
        d.torque_nm = 243.2f;
        e.dyno = &d;
        ce_engine_och(&e, och);
        EQ(ce_rd16le_s(och + 500), 213);
        EQ(ce_rd16le_s(och + 502), 243);
    }
}

/* ---- torque ---- */
static void test_torque(void)
{
    static ce_cfg cfg;
    static ce_tune t;
    ce_cfg *c = &cfg;
    float first, v;
    int r, k;

    ce_cfg_defaults(c);
    /* a VE table that is 50 + 0.1 * kPa + 0.001 * rpm on every node (and so between them) */
    for (k = 0; k < 16; k++) {
        c->ve_rpm[k] = (p_s16)(500 + 500 * k);
        c->ve_map[k] = (p_s16)(100 * (k + 1));              /* 10 .. 160 kPa */
    }
    for (r = 0; r < 16; r++)
        for (k = 0; k < 16; k++)
            c->ve[r * 16 + k] = (p_s16)(500 + c->ve_map[r] / 10 + c->ve_rpm[k] / 100);
    for (r = 0; r < CE_TORQUE_SIZE; r++)
        c->torqueLoadBins[r] = (p_u16)(20 + 20 * r);
    for (k = 0; k < CE_TORQUE_RPM_SIZE; k++)
        c->torqueRpmBins[k] = (p_u16)(1000 + 1000 * k);
    c->referenceTorqueForGenerator = 200.0f;
    c->referenceMapForGenerator = 100.0f;
    c->referenceVeForGenerator = 80.0f;
    ce_tune_init(&t, c);
    first = ce_torque_estimate(&t, 10u);
    /* load 20 kPa, 1000 rpm: ve = 50 + 2 + 1 = 53; 200 * 53 / 80 * 20 / 100 = 26.5 */
    CHECK(ce_fabs(first - 26.5f) < 0.001f);
    EQ(c->torqueTable[0], 3);                               /* rusEFI's scaled_channel<uint8_t, 1, 10>: roundf */
    /* load 120 kPa, 6000 rpm: ve = 50 + 12 + 6 = 68; 200 * 68 / 80 * 120 / 100 = 204 */
    EQ(c->torqueTable[35], 20);
    CHECK(t.dirty);                                         /* an edit: a burn keeps it */

    /* on a node, edge clamping, between nodes (bilinear) */
#define TQ(row, col) ((float)c->torqueTable[(row) * CE_TORQUE_RPM_SIZE + (col)] * 10.0f)
    CHECK(ce_fabs(ce_torque_indicated(c, 40.0f, 2000.0f) - TQ(1, 1)) < 0.001f);
    CHECK(ce_fabs(ce_torque_indicated(c, 1.0f, 1.0f) - TQ(0, 0)) < 0.001f);
    CHECK(ce_fabs(ce_torque_indicated(c, 500.0f, 99999.0f) - TQ(5, 5)) < 0.001f);
    v = ce_torque_indicated(c, 50.0f, 2500.0f);
    CHECK(ce_fabs(v - (TQ(1, 1) + TQ(2, 1) + TQ(1, 2) + TQ(2, 2)) / 4.0f) < 0.01f);
#undef TQ
    t_mix_u32((p_u32)ce_f2i(v * 100.0f));

    /* above the field's 255 Nm the limit is stored, and nothing is held or bad */
    c->referenceTorqueForGenerator = 1000.0f;
    (void)ce_torque_estimate(&t, 20u);
    EQ(c->torqueTable[35], 25);
    EQ(t.hold.nr, 0);
    /* a zero reference counts as rusEFI's default (250 Nm, 100 kPa, 75 %) */
    c->referenceTorqueForGenerator = c->referenceMapForGenerator = c->referenceVeForGenerator = 0.0f;
    first = ce_torque_estimate(&t, 30u);
    CHECK(ce_fabs(first - 250.0f * 53.0f / 75.0f * 0.2f) < 0.001f);
    EQ(CE_TQ_DRIVER, 0);
    EQ(CE_TQ_FUEL_CUT, 7);
}

/* ---- BEAN ---- */
static const unsigned char bean_first127[127] = {
    0x58, 0xC4, 0xF5, 0xC8, 0x06, 0x1F, 0x02, 0xC6, 0x27, 0xAE,
    0x40, 0x30, 0xF8, 0x16, 0x31, 0x3D, 0x72, 0x01, 0x87, 0xC0,
    0x00, 0x00, 0x0C, 0x62, 0x7C, 0x82, 0x1A, 0x4F, 0x81, 0x63,
    0x13, 0xE4, 0x10, 0xD2, 0x7C, 0x0B, 0x18, 0x9F, 0x20, 0x86,
    0x93, 0xEB, 0x18, 0x9E, 0xB9, 0x00, 0xC3, 0xE0, 0x58, 0xC4,
    0xF5, 0xC8, 0x06, 0x1F, 0x02, 0xC6, 0x27, 0xAE, 0x40, 0x30,
    0xF8, 0x00, 0x00, 0x01, 0x8C, 0x4F, 0x90, 0x43, 0x49, 0xF0,
    0x2C, 0x62, 0x7C, 0x82, 0x1A, 0x4F, 0x81, 0x63, 0x13, 0xE4,
    0x10, 0xD2, 0x7D, 0x63, 0x13, 0xD7, 0x20, 0x18, 0x7C, 0x0B,
    0x18, 0x9E, 0xB9, 0x00, 0xC3, 0xE0, 0x58, 0xC4, 0xF5, 0xC8,
    0x06, 0x1F, 0x00, 0x00, 0x00, 0x31, 0x89, 0xF2, 0x08, 0x69,
    0x3E, 0x05, 0x8C, 0x4F, 0x90, 0x43, 0x49, 0xF0, 0x2C, 0x62,
    0x7C, 0x82, 0x1A, 0x4F, 0xAC, 0x62, 0x7A
};

static int nmsgs, msg_bytes;

static void on_msg(void *ctx, const unsigned char *msg, size_t len)
{
    (void)ctx;
    (void)msg;
    nmsgs++;
    msg_bytes += (int)len;
}

static p_u32 enc_ts[400];
static p_bool enc_lv[400];
static int enc_n;

static void on_edge(void *ctx, p_u32 us, p_bool level)
{
    (void)ctx;
    if (enc_n < 400) {
        enc_ts[enc_n] = us;
        enc_lv[enc_n] = level;
    }
    enc_n++;
}

static ce_bean_dec dec;
static ce_bean_enc enc;

static void test_bean(void)
{
    int i;
    p_bool asserted = P_FALSE;
    static const unsigned char data[10] = { 0x58, 0xC4, 0xF5, 0xC8, 0x06, 0x1F, 0x02, 0xC6, 0x27, 0xAE };

    /* bean.mr2_cluster */
    ce_bean_dec_init(&dec);
    dec.on_message = on_msg;
    for (i = 0; i < BEAN_MR2_N; i++) {
        ce_bean_dec_edge(&dec, (p_u32)bean_mr2_us[i], bean_mr2_lv[i] ? P_TRUE : P_FALSE);
        if (!asserted && dec.total_bytes >= 127) {
            int k;
            for (k = 0; k < 127; k++)
                EQ(ce_bean_dec_get(&dec, k), bean_first127[k]);
            asserted = P_TRUE;
        }
    }
    CHECK(asserted);
    EQ(dec.total_bytes, 786);
    EQ(ce_bean_dec_count(&dec), CE_BEAN_ALL_BYTES);
    CHECK(nmsgs > 20);                    /* the end markers 0x7C, 0x7D, 0x7E cut the stream into messages */
    t_mix_u32((p_u32)nmsgs);
    t_mix_u32((p_u32)msg_bytes);

    /* bean.encoder_roundtrip: the encoder's edges, an idle gap in front (the >50 bit cap),
       one trailing edge so the decoder flushes the last bit group */
    ce_bean_enc_init(&enc);
    ce_bean_enc_reset(&enc, 10000u);
    ce_bean_enc_set_callback(&enc, on_edge, NULL);
    enc_n = 0;
    ce_bean_enc_bytes(&enc, data, 10);
    CHECK(enc_n > 10 && enc_n < 400);
    EQ(ce_bean_enc_edge_count(&enc), enc_n);
    ce_bean_dec_init(&dec);
    ce_bean_dec_edge(&dec, 0u, P_FALSE);
    for (i = 0; i < enc_n; i++)
        ce_bean_dec_edge(&dec, enc_ts[i], enc_lv[i]);
    ce_bean_dec_edge(&dec, ce_bean_enc_next_timestamp(&enc) + CE_BEAN_BIT_US,
                     ce_bean_enc_level(&enc) ? P_FALSE : P_TRUE);
    EQ(dec.total_bytes, 10);
    for (i = 0; i < 10; i++)
        EQ(ce_bean_dec_get(&dec, i), data[i]);

    /* bit stuffing: five equal bits get a complementary one; 0x7F, 0x00, 0xFF survive (the first bit is the idle gap, so it must be 0) the round trip */
    {
        static const unsigned char edge_cases[4] = { 0x7F, 0x00, 0x1F, 0xFF };
        ce_bean_enc_reset(&enc, 10000u);
        enc_n = 0;
        ce_bean_enc_bytes(&enc, edge_cases, 4);
        ce_bean_dec_init(&dec);
        ce_bean_dec_edge(&dec, 0u, P_FALSE);
        for (i = 0; i < enc_n; i++)
            ce_bean_dec_edge(&dec, enc_ts[i], enc_lv[i]);
        ce_bean_dec_edge(&dec, ce_bean_enc_next_timestamp(&enc) + CE_BEAN_BIT_US,
                         ce_bean_enc_level(&enc) ? P_FALSE : P_TRUE);
        EQ(dec.total_bytes, 4);
        for (i = 0; i < 4; i++)
            EQ(ce_bean_dec_get(&dec, i), edge_cases[i]);
    }
}

/* ---- configuration wizard ---- */
static void test_wiz(void)
{
    p_s32 panel;
    const p_s32 vin_panel = ce_djb2_lower(CE_WIZ_DIALOG_VEHICLE_INFORMATION);

    EQ(vin_panel, 2053771691L);           /* djb2lowerCase("Vehicle Information") on rusEFI */
    EQ(ce_djb2_lower("VEHICLE information"), 2053771691L);
    /* util.hash */
    EQ(ce_djb2_lower("Hello1"), 30950378L);
    EQ(ce_djb2_lower("Hello2"), 30950379L);
    EQ(ce_djb2_lower("HELLO2"), 30950379L);

    panel = -1;                            /* VinEmptyMismatch_ShouldOpenVehicleInfoPanel */
    CHECK(ce_wiz_on_config("", &panel, P_FALSE));
    EQ(panel, vin_panel);
    panel = -1;                            /* IsRunningOnBurn_ShouldNotChangeStateOrPanel */
    CHECK(!ce_wiz_on_config("", &panel, P_TRUE));
    EQ(panel, -1);
    panel = 99;                            /* NoStateChange_ShouldNotTouchPanel */
    CHECK(!ce_wiz_on_config("", &panel, P_FALSE));
    EQ(panel, 99);
    panel = -1;                            /* VinEmpty_PanelNotSet: TS refresh pending */
    CHECK(ce_wiz_on_config("", &panel, P_FALSE));
    EQ(panel, vin_panel);
    panel = vin_panel;                     /* VinEmpty_PanelAlreadySet: no refresh */
    CHECK(!ce_wiz_on_config("", &panel, P_FALSE));
    EQ(panel, vin_panel);
    panel = vin_panel;                     /* VinFilled_WizardActive: dismissed, refresh */
    CHECK(ce_wiz_on_config("1HGBH41JXMN109186", &panel, P_FALSE));
    EQ(panel, -1);
    panel = -1;                            /* VinFilled_PanelAlreadyClear: no refresh */
    CHECK(!ce_wiz_on_config("1HGBH41JXMN109186", &panel, P_FALSE));
    EQ(panel, -1);
}

/* ---- error handling ---- */
static ce_err err;
static ce_err_backup backup;
static int first_active, second_active, shutdowns;
static char rep[40][CE_ERR_MSG_SIZE + 40];
static int nrep;

static p_bool prod_first(void *ctx, ce_err *e)
{
    (void)ctx;
    if (first_active) {
        ce_err_config_error(e, "first problem");
        return P_TRUE;
    }
    return P_FALSE;
}

static p_bool prod_second(void *ctx, ce_err *e)
{
    (void)ctx;
    if (second_active) {
        ce_err_config_error(e, "second problem");
        return P_TRUE;
    }
    return P_FALSE;
}

static void shutdown_hook(void *ctx)
{
    (void)ctx;
    shutdowns++;
}

static void rep_line(void *ctx, const char *line)
{
    (void)ctx;
    if (nrep < 40)
        (void)ce_snprintf(rep[nrep++], sizeof(rep[0]), "%s", line);
}

static int rep_has(const char *s)
{
    int i;
    for (i = 0; i < nrep; i++)
        if (strcmp(rep[i], s) == 0)
            return 1;
    return 0;
}

static void err_reset_state(void)
{
    ce_err_clear(&err, &backup);
    first_active = second_active = 0;
    CHECK(ce_err_add_producer(&err, ce_err_check_write, NULL));     /* the core producer first */
    CHECK(ce_err_add_producer(&err, prod_first, NULL));
    CHECK(ce_err_add_producer(&err, prod_second, NULL));
}

static void test_config_errors(void)
{
    p_u32 now = 0;

    /* priorityMaskingAndAutoClear */
    err_reset_state();
    first_active = second_active = 1;
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    CHECK(strcmp(err.config_msg, "first problem") == 0);
    first_active = 0;
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    CHECK(strcmp(err.config_msg, "second problem") == 0);
    second_active = 0;
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);

    /* reRaisesAfterConditionReturns */
    first_active = 1;
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    first_active = 0;
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);
    first_active = 1;
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    CHECK(strcmp(err.config_msg, "first problem") == 0);

    /* legacyDirectCallStaysLatched */
    err_reset_state();
    ce_err_config_error(&err, "legacy latched message");
    ce_err_refresh(&err);
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    CHECK(strcmp(err.config_msg, "legacy latched message") == 0);

    /* legacyCallAfterConditionStopsIsNotCleared */
    err_reset_state();
    first_active = 1;
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    first_active = 0;
    ce_err_config_error(&err, "legacy raised in between");
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    CHECK(strcmp(err.config_msg, "legacy raised in between") == 0);

    /* settingsWriteFailureRaisesAfterThresholdAndSelfClears */
    err_reset_state();
    ce_err_track_write(&err, P_FALSE, now);
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);
    now += 11000000u;
    ce_err_track_write(&err, P_FALSE, now);
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    CHECK(strcmp(err.config_msg,
                 "Settings write keeps failing - your changes are NOT saved to flash") == 0);
    ce_err_track_write(&err, P_TRUE, now);
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);

    /* settingsWriteTransientFailureStaysQuiet */
    err_reset_state();
    ce_err_track_write(&err, P_FALSE, now);
    now += 5000000u;
    ce_err_track_write(&err, P_TRUE, now);
    now += 20000000u;
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);

    /* settingsWriteFailureOutranksBoardHook */
    err_reset_state();
    second_active = 1;
    ce_err_track_write(&err, P_FALSE, now);
    now += 11000000u;
    ce_err_track_write(&err, P_FALSE, now);
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    CHECK(strncmp(err.config_msg, "Settings write keeps failing", 28) == 0);
    ce_err_track_write(&err, P_TRUE, now);
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    CHECK(strcmp(err.config_msg, "second problem") == 0);

    /* settingsWriteSingleFailureIsNotKeepsFailing: elapsed time alone raises nothing */
    err_reset_state();
    ce_err_track_write(&err, P_FALSE, now);
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);
    now += 11000000u;
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);
    now += 600000000u;
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);
    ce_err_track_write(&err, P_FALSE, now);                 /* attempts resume and still fail */
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    CHECK(strncmp(err.config_msg, "Settings write keeps failing", 28) == 0);

    /* settingsWriteFailureForgottenWhenRequestDropped */
    err_reset_state();
    ce_err_track_write(&err, P_FALSE, now);
    now += 11000000u;
    ce_err_track_write(&err, P_FALSE, now);
    ce_err_refresh(&err);
    CHECK(err.has_config_error);
    ce_err_reset_write(&err);
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);
    now += 60000000u;
    ce_err_track_write(&err, P_FALSE, now);                 /* the next Burn starts a new streak */
    ce_err_refresh(&err);
    CHECK(!err.has_config_error);

    CHECK(ce_err_add_producer(&err, prod_first, NULL));
    CHECK(!ce_err_add_producer(&err, prod_first, NULL));    /* the table is full */
}

/* the fault writer reads only the words it is told are there (the stack ends at the end of
   SRAM on the target); an exactly sized heap block lets the sanitizer catch any read past it */
static void test_fault_window(void)
{
    static ce_err_backup b2;
    size_t sizes[3];
    size_t n, i;
    sizes[0] = 0;
    sizes[1] = 5;               /* shorter than the 8-word frame */
    sizes[2] = 20;              /* frame plus part of the stack copy */
    for (n = 0; n < 3; n++) {
        p_u32 *w = (p_u32 *)malloc((sizes[n] ? sizes[n] : 1) * sizeof(p_u32));
        size_t k;
        CHECK(w != NULL);
        if (w == NULL)
            return;
        for (i = 0; i < sizes[n]; i++)
            w[i] = 0x100u + (p_u32)i;
        memset(&b2, 0, sizeof(b2));
        ce_err_log_hard_fault(&b2, 3, 0, w, 0x20000000u, sizes[n], 0x8200u);
        EQ(b2.err.cookie, CE_ERR_COOKIE_HARDFAULT);
        for (i = 0; i < CE_ERR_CTX_WORDS; i++)
            EQ(b2.err.ctx[i], i < sizes[n] ? 0x100u + (p_u32)i : 0u);
        k = sizes[n] < CE_ERR_STACK_DEPTH ? sizes[n] : CE_ERR_STACK_DEPTH;
        for (i = 0; i < CE_ERR_STACK_DEPTH; i++)
            EQ(b2.err.stack[i], i < k ? 0x100u + (p_u32)i : 0u);
        free(w);
    }
}

static void test_backup_ram(void)
{
    static p_u32 stack_words[CE_ERR_STACK_DEPTH + 8];
    int i;
    char name[48];

    for (i = 0; i < CE_ERR_STACK_DEPTH + 8; i++)
        stack_words[i] = 0x1000u + (p_u32)i;
    stack_words[0] = 0xAAAA0000u;       /* r0 */
    stack_words[6] = 0x08001234u;       /* pc */
    stack_words[7] = 0x01000000u;       /* xpsr */
    stack_words[20] = 0;                /* a zero word is not listed */

    /* first power-up: random memory in backup RAM is not a report, the boot counter starts */
    memset(&backup, 0xA5, sizeof(backup));
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_POR, P_FALSE);
    CHECK(!ce_err_start_from_error(&err));
    EQ(err.boot_count, 0);
    EQ(backup.boot_count, 1);
    EQ(backup.err.cookie, 0);
    CHECK(!ce_err_report_needed(&err));
    nrep = 0;
    ce_err_report(&err, rep_line, NULL);
    CHECK(rep_has("Reset Cause: Power on/power-down reset"));
    CHECK(rep_has("Power cycle count: 0"));
    EQ(nrep, 2);

    /* a hard fault: the writer, then the next boot reports it */
    ce_err_log_hard_fault(&backup, 3, 0x20001000u, stack_words, 0x20000F00u, CE_ERR_STACK_DEPTH + 8, 0x00008200u);
    EQ(backup.err.cookie, CE_ERR_COOKIE_HARDFAULT);
    ce_err_log_hard_fault(&backup, 4, 0, stack_words, 0, CE_ERR_STACK_DEPTH, 0);          /* first writer wins */
    EQ(backup.err.fault_type, 3);
    ce_err_log_reboot(&backup, CE_REBOOT_COMMAND);                    /* never hides a crash */
    EQ(backup.err.cookie, CE_ERR_COOKIE_HARDFAULT);
    {   /* a damaged record: strings without a NUL are terminated when read back */
        memset(backup.err.msg, 'x', sizeof(backup.err.msg));
        memset(backup.err.file, 'y', sizeof(backup.err.file));
        ce_err_clear(&err, &backup);
        ce_err_init(&err, &backup, CE_RESET_IWDG, P_FALSE);
        CHECK(strlen(err.last.msg) == CE_ERR_MSG_SIZE - 1);
        CHECK(strlen(err.last.file) == CE_ERR_MSG_SIZE - 1);
        backup.err = err.last;                                        /* put it back for the next block */
        backup.boot_count = 1;
    }
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_IWDG, P_FALSE);
    CHECK(ce_err_start_from_error(&err));
    CHECK(ce_err_last_was_crash(&err));                               /* hard fault + IWDG */
    EQ(err.boot_count, 1);
    EQ(backup.err.cookie, 0);                                         /* cleared in backup RAM */
    EQ(backup.boot_count, 2);
    CHECK(ce_err_report_needed(&err));
    ce_err_report_name(&err, name, sizeof(name));
    CHECK(strcmp(name, "00001_fail_HardFault.txt") == 0);
    nrep = 0;
    ce_err_report(&err, rep_line, NULL);
    CHECK(rep_has("Reset Cause: Independent hardware watchdog"));
    CHECK(rep_has("Power cycle count: 1"));
    CHECK(rep_has("Last error type HardFault"));
    CHECK(rep_has("type: 0x00000003 addr: 0x20001000 CSFR: 0x00008200"));
    CHECK(rep_has("r0  0xaaaa0000"));
    CHECK(rep_has("pc  0x08001234"));
    CHECK(rep_has("xpsr  0x01000000"));
    CHECK(rep_has("SP 0x20000f00"));
    CHECK(rep_has(" 0x20000f04: 0x00001001"));            /* the stack, ascending from sp */
    CHECK(!rep_has(" 0x20000f50: 0x00001014"));           /* the zero word */
    CHECK(err.watchdog_detected);

    /* a watchdog reset with no cookie still makes a report, named for the watchdog */
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_WWDG, P_FALSE);
    CHECK(ce_err_report_needed(&err));
    ce_err_report_name(&err, name, sizeof(name));
    CHECK(strcmp(name, "00002_fail_Watchdog.txt") == 0);
    err.shutdown = shutdown_hook;
    shutdowns = 0;
    ce_err_raise_watchdog(&err);
    CHECK(err.has_critical && err.watchdog_raised);
    CHECK(strcmp(err.critical_msg, "Watchdog Reset detected! Check SD card for report file.") == 0);
    EQ(shutdowns, 1);
    EQ(backup.err.cookie, CE_ERR_COOKIE_FIRMWARE);

    /* a critical error: the first one wins, version suffix, record in backup RAM, shutdown once */
    ce_err_clear(&err, &backup);
    memset(&backup.err, 0, sizeof(backup.err));
    err.shutdown = shutdown_hook;
    shutdowns = 0;
    (void)ce_snprintf(err.version_suffix, sizeof(err.version_suffix), " %d@%s", 1234, "cefi");
    ce_err_critical(&err, stack_words, 0x20000E00u, CE_ERR_STACK_DEPTH + 8, "bad thing %d at %s", 42, "here");
    CHECK(err.has_critical);
    CHECK(strcmp(err.critical_msg, "bad thing 42 at here 1234@cefi") == 0);
    ce_err_critical(&err, NULL, 0, 0, "second error");
    CHECK(strcmp(err.critical_msg, "bad thing 42 at here 1234@cefi") == 0);
    EQ(shutdowns, 1);
    EQ(backup.err.cookie, CE_ERR_COOKIE_FIRMWARE);
    CHECK(strcmp(backup.err.msg, "bad thing 42 at here 1234@cefi") == 0);
    EQ(backup.err.sp, 0x20000E00u);
    EQ(backup.err.stack[1], 0x1001u);
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_SOFT, P_FALSE);
    nrep = 0;
    ce_err_report(&err, rep_line, NULL);
    CHECK(rep_has("Last error type firmware"));
    CHECK(rep_has("bad thing 42 at here 1234@cefi"));
    ce_err_report_name(&err, name, sizeof(name));
    CHECK(strcmp(name, "00003_fail_FWerror.txt") == 0);

    /* rethrowHardFault: the old fault becomes a critical error of this run */
    ce_err_log_hard_fault(&backup, 5, 0x40000000u, stack_words, 0x20000F00u, CE_ERR_STACK_DEPTH + 8, 0x00000400u);
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_SOFT, P_TRUE);
    CHECK(err.has_critical);
    CHECK(strcmp(err.critical_msg, "Last boot had hard fault type: 5 addr: 40000000 CSFR: 400") == 0);

    /* the same when the tune is read after the boot record (the firmware's order) */
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_SOFT, P_FALSE);
    ce_err_rethrow(&err);                                             /* the last run left a firmware error: nothing */
    CHECK(!err.has_critical);
    CHECK(ce_err_last_was_crash(&err));                               /* firmware error alone */
    ce_err_log_hard_fault(&backup, 5, 0x40000000u, stack_words, 0x20000F00u, CE_ERR_STACK_DEPTH + 8, 0x00000400u);
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_SOFT, P_FALSE);
    CHECK(!err.has_critical);
    CHECK(ce_err_last_was_crash(&err));                               /* hard fault alone */
    ce_err_rethrow(&err);
    CHECK(strcmp(err.critical_msg, "Last boot had hard fault type: 5 addr: 40000000 CSFR: 400") == 0);
    /* a watchdog reset alone */
    memset(&backup.err, 0, sizeof(backup.err));
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_IWDG, P_FALSE);
    CHECK(ce_err_last_was_crash(&err) && !ce_err_start_from_error(&err));

    /* a deliberate reboot is a cookie that is no crash; a panic carries message, file, line */
    memset(&backup.err, 0, sizeof(backup.err));
    ce_err_log_reboot(&backup, CE_REBOOT_DFU);
    ce_err_log_panic(&backup, "msg", "file.c", 7, NULL, 0, 0);          /* wins nothing: cookie is set */
    EQ(backup.err.cookie, CE_ERR_COOKIE_REBOOT);
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_NRST_PIN, P_FALSE);
    nrep = 0;
    ce_err_report(&err, rep_line, NULL);
    CHECK(rep_has("Last error type Deliberate reboot"));
    CHECK(rep_has("Deliberate reboot: jump to DFU bootloader"));
    CHECK(ce_err_start_from_error(&err));
    CHECK(!ce_err_last_was_crash(&err));                              /* no warning LED after a reboot */
    ce_err_log_panic(&backup, "assert text", "ce_x.c", 77, stack_words, 0x20000D00u, 3);
    EQ(backup.err.stack[2], 0x1002u);
    EQ(backup.err.stack[3], 0);                                       /* only the words that are there */
    ce_err_clear(&err, &backup);
    ce_err_init(&err, &backup, CE_RESET_SOFT, P_FALSE);
    nrep = 0;
    ce_err_report(&err, rep_line, NULL);
    CHECK(rep_has("Last error type ChibiOS panic"));
    CHECK(ce_err_last_was_crash(&err));
    CHECK(rep_has("msg assert text"));
    CHECK(rep_has("file ce_x.c"));
    CHECK(rep_has("line 77"));

    /* reset causes from RCC_CSR */
    EQ(ce_err_reset_cause(1ul << 29), CE_RESET_IWDG);
    EQ(ce_err_reset_cause(1ul << 30), CE_RESET_WWDG);
    EQ(ce_err_reset_cause((1ul << 26) | (1ul << 27)), CE_RESET_POR);
    EQ(ce_err_reset_cause(1ul << 26), CE_RESET_NRST_PIN);
    EQ(ce_err_reset_cause((1ul << 26) | (1ul << 28)), CE_RESET_SOFT);
    EQ(ce_err_reset_cause(0), CE_RESET_UNKNOWN);
    CHECK(strcmp(ce_err_cookie_name(0x12345678ul), "Unknown") == 0);
    CHECK(strcmp(ce_err_reboot_reason_name(77), "unknown") == 0);
    t_mix_u32(err.boot_count);
}

/* a critical error stops the engine: fuel and spark cut, drivers off; the channels say why */
static void test_critical(void)
{
    static ce_cfg c;
    static ce_engine e;
    static ce_err er;
    static ce_err_backup b;
    static unsigned char och[CE_OCH_SIZE];
    p_u16 adc[CE_NAN];
    int i;

    for (i = 0; i < CE_NAN; i++)
        adc[i] = 2048u;
    adc[CE_AN_MAP] = 364u;                         /* 40 kPa: no overboost cut */
    ce_cfg_defaults(&c);
    memset(&e, 0, sizeof(e));
    ce_engine_init(&e, &c);
    e.tune_ok = 1;
    e.key_on = 1;
    memset(&b, 0, sizeof(b));
    b.boot_count_cookie = CE_BOOT_COUNT_COOKIE;
    b.boot_count = 258u;
    ce_err_clear(&er, &b);
    ce_err_init(&er, &b, CE_RESET_IWDG, P_FALSE);
    for (i = 1; i < 400; i++)
        ce_engine_slow(&e, (p_u32)(10 * i), (p_u32)(10000 * i), adc);
    CHECK(e.drivers && !e.next.fuel_cut && !e.next.spark_cut);
    ce_engine_och(&e, och);
    EQ(och[1156], 0);                              /* no error state given: no channels */
    EQ(och[1157], 0);
    e.err = &er;
    ce_engine_slow(&e, 4010u, 4010000u, adc);
    CHECK(e.drivers && !e.next.fuel_cut && !e.next.spark_cut);
    ce_engine_och(&e, och);
    EQ(och[1156], CE_ERRF_CRASHED);                /* the watchdog ended the last run */
    EQ(och[1157], CE_RESET_IWDG);
    EQ(ce_rd16le(och + 1158), 258);
    ce_err_critical(&er, NULL, 0, 0, "stop");
    ce_engine_slow(&e, 4020u, 4020000u, adc);
    CHECK(!e.drivers && e.next.fuel_cut && e.next.spark_cut);
    ce_engine_och(&e, och);
    EQ(och[1156], CE_ERRF_CRITICAL | CE_ERRF_CRASHED);
    e.sd_logging_state = 7;
    ce_engine_och(&e, och);
    EQ(och[485], 7);
}

/* ---- performance trace ---- */
static void test_perf(void)
{
    static unsigned char buf[8 * 10 + 3];
    ce_perf p;
    size_t size = 0;
    unsigned char *got;
    int ev, ph, i;
    unsigned isr, thr;
    p_u32 ts;

    ce_perf_init(&p);
    ce_perf_begin(&p, CE_PE_MAIN_LOOP, 0, 1, 100u);        /* not tracing: dropped */
    EQ(ce_perf_count(&p), 0);
    CHECK(ce_perf_get_buffer(&p, &size) == NULL);

    ce_perf_enable(&p, buf, sizeof(buf));
    ce_perf_begin(&p, CE_PE_MAIN_LOOP, 0, 1, 0x01020304u);
    ce_perf_end(&p, CE_PE_MAIN_LOOP, 0, 1, 0x01020400u);
    ce_perf_instant_global(&p, CE_PE_GLOBAL_LOCK, 25, 5, 7u);   /* in an interrupt: thread 0 */
    EQ(ce_perf_count(&p), 3);
    CHECK(ce_perf_entry(buf, 0, &ev, &ph, &isr, &thr, &ts));
    EQ(ev, CE_PE_MAIN_LOOP);
    EQ(ph, CE_PERF_START);
    EQ(isr, 0);
    EQ(thr, 1);
    CHECK(ts == 0x01020304u);
    EQ(buf[4], 0x04);                                         /* little-endian on the wire */
    EQ(buf[7], 0x01);
    CHECK(ce_perf_entry(buf, 1, &ev, &ph, &isr, &thr, &ts));
    EQ(ph, CE_PERF_END);
    CHECK(ce_perf_entry(buf, 2, &ev, &ph, &isr, &thr, &ts));
    EQ(ev, CE_PE_GLOBAL_LOCK);
    EQ(ph, CE_PERF_INSTANT_GLOBAL);
    EQ(isr, 25);
    EQ(thr, 0);

    /* the buffer fills once, then tracing stops */
    for (i = 0; i < 20; i++)
        ce_perf_event(&p, CE_PE_ISR, CE_PERF_START, 0, 0, (p_u32)i);
    CHECK(!p.tracing);
    EQ(ce_perf_count(&p), 10);
    ce_perf_event(&p, CE_PE_ISR, CE_PERF_START, 0, 0, 999u);   /* ignored */
    CHECK(ce_perf_entry(buf, 9, &ev, &ph, &isr, &thr, &ts));
    CHECK(ts == 6u);                                           /* entries 3..9 hold i = 0..6 */
    got = ce_perf_get_buffer(&p, &size);
    CHECK(got == buf);
    EQ(size, 80);                                              /* a whole number of entries */
    CHECK(ce_perf_get_buffer(&p, &size) == NULL);

    /* asking early stops the trace */
    ce_perf_enable(&p, buf, sizeof(buf));
    ce_perf_event(&p, CE_PE_ISR, CE_PERF_START, 3, 0, 1u);
    got = ce_perf_get_buffer(&p, &size);
    CHECK(got == buf && !p.tracing);
    EQ(ce_perf_count(&p), 1);
    t_mix(buf, 24);
}

void test_condiag(void)
{
    test_hist();
    test_dyno();
    test_torque();
    test_bean();
    test_critical();
    test_wiz();
    test_config_errors();
    test_backup_ram();
    test_fault_window();
    test_perf();
}
