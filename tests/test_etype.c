/* test_etype.c - rusEFI engine presets by engine_type number (ce_etype.c).
 * Expected values are rusEFI's: the preset functions in firmware/config/engines/ (the .cpp files)
 * at 4185dc5, and unit_tests/tests/test_change_engine_type.cpp (MiataNcPreset:
 * displacement 2.0, TT_36_2_2_2, VVT_MAZDA_L), whose run is quoted in the port notes. */
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_etype.h"
#include "ce_tt.h"

static ce_cfg c;
static unsigned char mixpage[CE_PAGE_SIZE];

static int fresh(int id)
{
    ce_cfg_defaults(&c);
    return ce_etype_apply(&c, id);
}

void test_etype(void)
{
    int n, i, k;

    /* every preset gives a tune that passes the checks */
    for (n = 0; n < ce_etype_count(); n++) {
        int id = ce_etype_id(n);
        const char *why;

        CHECK(ce_etype_name(id) != 0 && ce_etype_fn(id) != 0 && ce_etype_unmapped(id) != 0);
        CHECK(fresh(id));
        why = ce_cfg_check(&c);
        if (id == 7 || id == 8 || id == 90 || id == 98) {
            /* rusEFI runs these triggers, cefi's decoder does not (see ce_etype.c) */
            CHECK(why != 0);
            continue;
        }
        if (why) {
            printf("  engine type %d %s: tune refused: %s\n", id, ce_etype_name(id), why);
            CHECK(0);
        }
        /* the digest carries every preset's tune, so the Cortex-M4 run must match */
        memset(mixpage, 0, sizeof(mixpage));
        ce_cfg_encode(&c, mixpage);
        t_mix(mixpage, sizeof(mixpage));
        CHECK(c.trigger_type == CE_TRIG_RUSEFI);
        CHECK(c.year_preset == 0);
    }
    CHECK(ce_etype_count() >= 50);

    /* types without a preset leave the tune alone */
    ce_cfg_defaults(&c);
    CHECK(!ce_etype_apply(&c, 15));       /* FUEL_BENCH */
    CHECK(!ce_etype_apply(&c, 26));       /* TEST_ENGINE */
    CHECK(!ce_etype_apply(&c, -1));
    CHECK(!ce_etype_apply(&c, 106));
    EQ(c.cylinders, 4);
    EQ(c.trigger_type, CE_TRIG_NA_CAS);

    /* 20 MAZDA_MIATA_NC: rusEFI's unit test MiataNcPreset */
    CHECK(fresh(20));
    EQ(c.displacement_cc, 2000);          /* EXPECT_FLOAT_EQ(2.0f, displacement) */
    EQ(c.trig_rusefi, CE_TT_36_2_2_2);    /* EXPECT_EQ(TT_36_2_2_2, trigger.type) */
    EQ(c.vvt_cam_mode1, 22);              /* VVT_MAZDA_L */
    EQ(c.cylinders, 4);
    EQ(c.inj_flow, 210);
    EQ(c.ign_mode, CE_IGN_COP);

    /* 34 MAZDA_MIATA_NA6 (mazda_miata_1_6.cpp) */
    CHECK(fresh(34));
    EQ(c.cylinders, 4);
    EQ(c.displacement_cc, 1600);
    EQ(c.trig_rusefi, CE_TT_MAZDA_MIATA_NA);
    EQ(c.inj_flow, 212);
    EQ(c.rev_limit, 7200);
    EQ(c.crank_rpm, 400);
    EQ(c.inj_mode, CE_INJ_BATCH);
    EQ(c.ign_mode, CE_IGN_WASTED);
    EQ(c.crank_advance, 100);             /* crankingTimingAngle 10 */
    EQ(c.map_v1, 4896);                   /* MT_MPX4250 */
    EQ(c.map_p1, 2500);
    EQ(c.firing_order[1], 3);

    /* 80 MAZDA_MIATA_NA94 */
    CHECK(fresh(80));
    EQ(c.displacement_cc, 1800);
    EQ(c.inj_flow, 254);
    EQ(c.inj_mode, CE_INJ_SEQ);
    EQ(c.fan_on, 1000);
    EQ(c.fan_off, 960);

    /* 10 MAZDA_MIATA_NA96 */
    CHECK(fresh(10));
    EQ(c.displacement_cc, 1839);
    EQ(c.inj_flow, 265);
    EQ(c.map_v1, 4800);                   /* MT_MPXH6400 */
    EQ(c.map_p1, 4000);

    /* 83 NB1 and 69 NB2 (mazda_miata_vvt.cpp) */
    CHECK(fresh(83));
    EQ(c.trig_rusefi, CE_TT_MIATA_VVT);
    EQ(c.inj_flow, 256);
    EQ(c.vvt_cam_mode1, 3);               /* VVT_MIATA_NB */
    EQ(c.vvt_cam_off1, 980);              /* vvtOffsets[0] = 98 */
    EQ(c.vvt_cam_in1, 1);
    CHECK(fresh(69));
    EQ(c.inj_flow, 265);
    EQ(c.displacement_cc, 1839);
    CHECK(fresh(86));                     /* NB2 on a 36-1 wheel */
    EQ(c.trig_rusefi, CE_TT_TOOTHED_WHEEL_36_1);
    EQ(c.trigger_offset, -760);           /* globalTriggerAngleOffset 76 */

    /* 5 / 27 GM LS (gm_ls_4.cpp) */
    CHECK(fresh(27));
    EQ(c.cylinders, 8);
    EQ(c.displacement_cc, 6200);
    for (i = 0; i < 8; i++) {
        static const int fo[8] = { 1, 8, 7, 2, 6, 5, 4, 3 };
        EQ(c.firing_order[i], fo[i]);
    }
    EQ(c.firing_order[8], 0);
    EQ(c.inj_flow, 400);
    EQ(c.rev_limit, 6000);
    EQ(c.crank_rpm, 400);
    EQ(c.inj_mode, CE_INJ_BATCH);
    EQ(c.trigger_offset, -860);
    EQ(c.vvt_cam_mode1, 5);               /* VVT_BOSCH_QUICK_START */
    EQ(c.map_v1, 5000);                   /* MT_GM_1_BAR */
    EQ(c.map_p1, 1050);

    /* 90 HONDA_K (honda_k_dbc.cpp) */
    CHECK(fresh(90));
    EQ(c.displacement_cc, 2400);
    EQ(c.trig_rusefi, CE_TT_HONDA_K_CRANK_12_1);
    EQ(c.vvt_cam_mode1, 10);
    EQ(c.vvt_cam_mode2, 0);               /* VVT_HONDA_K_EXHAUST is not applied */
    EQ(c.vvt_cam_off1, -210);
    EQ(c.inj_flow, 310);
    EQ(c.trigger_offset, -3030);

    /* 63 PROTEUS_BMW_M73: 12 cylinders, bmw_m73.cpp */
    CHECK(fresh(63));
    EQ(c.cylinders, 12);
    EQ(c.displacement_cc, 5400);
    EQ(c.firing_order[0], 1);
    EQ(c.firing_order[1], 7);
    EQ(c.firing_order[11], 10);
    EQ(c.ign_mode, CE_IGN_WASTED);        /* IM_TWO_COILS */
    EQ(c.inj_flow, 180);

    /* 8 GY6_139QMB: the clamped values */
    CHECK(fresh(8));
    EQ(c.cylinders, 1);
    EQ(c.displacement_cc, 100);
    EQ(c.trig_rf_teeth, 8);
    EQ(c.trig_rf_skip, 1);
    EQ(c.rev_limit, 9000);
    EQ(c.crank_rpm, 1000);

    /* the board's outputs and analog scaling survive a preset */
    ce_cfg_defaults(&c);
    c.inj_pin[0] = 20;
    c.ign_pin[3] = 21;
    c.pin_fp = 24;
    c.pin_tach = 23;
    c.vref = 3300;
    c.an_div = 2000;
    c.vbat_div = 5853;
    CHECK(ce_etype_apply(&c, 34));
    EQ(c.inj_pin[0], 20);
    EQ(c.ign_pin[3], 21);
    EQ(c.pin_fp, 24);
    EQ(c.pin_tach, 23);
    EQ(c.an_div, 2000);
    EQ(c.vbat_div, 5853);

    /* the tune survives the page: encode, decode, same */
    {
        static unsigned char page[CE_PAGE_SIZE], page2[CE_PAGE_SIZE];
        static ce_cfg d;
        const char *why;
        memset(page, 0, sizeof(page));
        ce_cfg_encode(&c, page);
        ce_cfg_decode(&d, page);
        CHECK(ce_cfg_check(&c) == 0);
        why = ce_cfg_check(&d);
        if (why)
            printf("  decoded tune refused: %s\n", why);
        CHECK(why == 0);
        memset(page2, 0, sizeof(page2));
        ce_cfg_encode(&d, page2);
        k = memcmp(page, page2, sizeof(page));
        EQ(k, 0);
    }
}
