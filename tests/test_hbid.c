/* test_hbid.c - the Hellen board-ID decoding (ce_hbid.c) against rusEFI's own unit test
 * unit_tests/tests/test_hellen_board_id.cpp (same inputs, same expected numbers), plus
 * synthetic measurements of whole boards. The reference numbers of the second part come from
 * rusEFI's hellen_board_id.cpp functions with glibc expf/logf, run in a scratch program. */
#include "t.h"
#include "ce_hbid.h"

/* x in 1/1000 units, for comparing with rusEFI's EXPECT_NEAR(.., 0.001) */
static long milli(float x)
{
    return (long)(x * 1000.0f + (x < 0.0f ? -0.5f : 0.5f));
}

/* x in 1/10000 units (rusEFI's tolerance is 0.001 = 10 of these) */
static long e4(float x)
{
    return (long)(x * 10000.0f + (x < 0.0f ? -0.5f : 0.5f));
}

static void whole(float a1, float a2, float b1, float b2, int want, int i0, int i1)
{
    float tc1[2], tc2[2];
    int idx[2];

    tc1[0] = a1; tc1[1] = a2; tc2[0] = b1; tc2[1] = b2;
    EQ(ce_hb_board_id(tc1, tc2, 0, idx), want);
    t_mix_u32((p_u32)(want + 1));
    if (want >= 0) {
        EQ(idx[0], i0);
        EQ(idx[1], i1);
    }
}

void test_hbid(void)
{
    int ok, idx;
    float rm, nc, r;

    /* testNewtonSolver: the formula does not depend on the threshold voltage */
    r = ce_hb_solve(666.74938f, 353.32522f, 1000.0f, 1.0f, 1.0f, &ok);
    CHECK(ok);
    NEAR(milli(r), 1100000L, 1L);                       /* 1.5 V threshold: 1100 +- 0.001 */
    r = ce_hb_solve(1558.773f, 1335.563f, 1000.0f, 1.0f, 1.0f, &ok);
    CHECK(ok);
    NEAR(milli(r), 1100000L, 1L);                       /* 2.5 V threshold */

    /* testClosestResistor */
    NEAR(milli(ce_hb_closest(876.0f, 1, &idx)), 1000000L, 0L);
    NEAR(milli(ce_hb_closest(1090.0f, 1, &idx)), 1000000L, 0L);    /* break point ~1091 */
    NEAR(milli(ce_hb_closest(1091.0f, 1, &idx)), 1200000L, 0L);
    NEAR(milli(ce_hb_closest(1047.0f, 0, &idx)), 1000000L, 0L);
    NEAR(milli(ce_hb_closest(1049.0f, 0, &idx)), 1100000L, 0L);
    NEAR(milli(ce_hb_closest(1147.0f, 0, &idx)), 1100000L, 0L);
    NEAR(milli(ce_hb_closest(1149.0f, 0, &idx)), 1200000L, 0L);
    NEAR(milli(ce_hb_closest(0.0f, 1, &idx)), 510000L, 0L);
    EQ(idx, 0);

    /* testEstimatedResistor */
    NEAR(milli(ce_hb_est_resistance(6931.4718055995f, 1.0f)), 10000000L, 1L);

    /* testCalc */
    r = ce_hb_calc(1024.714f, 724.639555f, 1099.0f, 1.0f, 0, &rm, &nc, &idx);
    NEAR(milli(r), 1100000L, 0L);
    NEAR(e4(rm), 10999988L, 1L);                  /* rusEFI: 1099.998779 +- 0.001 */
    NEAR(e4(nc), 9803L, 1L);                       /* 0.980316 +- 0.001 */
    EQ(idx, 19);
    t_mix_u32((p_u32)milli(r));
    t_mix_u32((p_u32)milli(rm));
    t_mix_u32((p_u32)milli(nc));

    /* whole boards: R1 index (major series) * 100 + R2 index, C = 1.03 / 0.95 / ... uF */
    whole(729.648315f, 801.042480f, 426.816895f, 468.579803f, 319, 3, 19);
    whole(2681.836914f, 1261.974121f, 1406.252075f, 661.730652f, 1107, 11, 7);
    whole(8642.855469f, 6486.884766f, 5565.073242f, 4176.858887f, 1528, 15, 28);
    whole(339.253967f, 339.253967f, 198.450836f, 198.450836f, 0, 0, 0);
    whole(1054.969971f, 1401.543579f, 617.117920f, 819.850464f, 521, 5, 21);
    whole(3196.113770f, 5408.956055f, 2238.850586f, 3788.927734f, 912, 9, 12);
    /* no circuit: a charge time of 100 us estimates 144 ohms, which rusEFI refuses */
    whole(100.0f, 100.0f, 50.0f, 50.0f, -1, 0, 0);
    whole(729.648315f, 100.0f, 426.816895f, 50.0f, -1, 0, 0);   /* second resistor missing */
    /* solver failures: decoding stops and reports -1 (no uninitialised capacitance used) */
    whole(300.0f, 729.6f, 290.0f, 426.8f, -1, 0, 0);            /* R solve fails */
    whole(1425.0f, 729.6f, 1450.0f, 426.8f, -1, 0, 0);          /* C solve fails */
    whole(729.648315f, 300.0f, 426.816895f, 290.0f, -1, 0, 0);  /* second resistor R solve fails */
    {
        float rm2, nc2;
        int ix;
        r = ce_hb_calc(300.0f, 290.0f, ce_hb_est_resistance(300.0f, CE_HB_CAP), CE_HB_CAP, 1,
                       &rm2, &nc2, &ix);
        NEAR(milli(r), 0L, 0L);
        NEAR(milli(rm2), 0L, 0L);                   /* outputs defined on failure */
        NEAR(milli(nc2), 1000L, 0L);                /* C unchanged */
        EQ(ix, -1);
        r = ce_hb_calc(1425.0f, 1450.0f, ce_hb_est_resistance(1425.0f, CE_HB_CAP), CE_HB_CAP, 1,
                       &rm2, &nc2, &ix);
        NEAR(milli(r), 0L, 0L);
        NEAR(milli(nc2), 1000L, 0L);
        EQ(ix, -1);                                 /* idx reset on the C-solve failure too */
    }
}
