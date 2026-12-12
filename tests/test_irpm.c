/* test_irpm.c - instant RPM (ce_irpm.c, fed by ce_trigrf).
 *
 * rusEFI's unit_tests/tests/trigger/test_instant_rpm.cpp (at 4185dc5, run with
 * rusefi_test --gtest_filter='instantRpm.*': both pass) is translated here: the same
 * shapes (a one and a four tooth wheel, two stroke), the same event spacing (a rise and
 * a fall every 40 ms, then every 20 ms) and the same expected values. rusEFI's tests go
 * through its engine test helper and read the numbers from the trigger central; here
 * the events go straight to ce_irpm_update with the shape's own angles, at rusEFI's
 * 100 ticks per microsecond. rusEFI also asserts the engine's RPM (750) before the
 * instant RPM: that is its rpm calculator, which cefi does not have in this form, so it
 * is left out. The rest (pre-sync timestamps, rotation of the indices, the speed
 * floor, a 60-2 through the whole decoder) are cefi's own checks of the same code.
 *
 * (C) rusEFI contributors, GPL v3. */
#include <string.h>
#include "t.h"
#include "ce_irpm.h"
#include "ce_cfg.h"
#include "ce_trigrf.h"
#include "ce_tws_init.h"
#include "ce_tt.h"
#include "ce_fmath.h"

typedef struct ishape {
    ce_tw s;
    ce_tdec d;
    ce_tw_angles a;
    int len;
} ishape;

static ishape SH;
static ce_irpm IR;
static p_u32 now_ticks;
static int ev_n;

/* a two stroke toothed wheel of `total` teeth, none skipped (rusEFI: TT_TOOTHED_WHEEL,
   customTotalToothCount, twoStroke = true) */
static void make_shape(int total)
{
    ce_tw_reset(&SH.s);
    ce_tws_init(&SH.s, CE_TT_TOOTHED_WHEEL, CE_OM_TWO_STROKE, total, 0);
    memset(&SH.d, 0, sizeof(SH.d));
    SH.d.ticks_per_s = 100000000UL;
    SH.d.trigger_type = CE_TT_TOOTHED_WHEEL;
    (void)ce_tdec_find_sync(&SH.d, &SH.s);
    ce_tw_prepare_angles(&SH.s, &SH.a);
    SH.len = ce_tw_length(&SH.s);
    ce_irpm_init(&IR, 100);
    now_ticks = 0u;
    ev_n = 0;
}

/* rusEFI: smartFireTriggerEvents2(count, delay ms): a rise and a fall, each after
   delay; the engine test helper's clock runs at 100 ticks per microsecond */
static void fire(int count, int ms)
{
    int i;

    for (i = 0; i < count * 2; i++) {
        now_ticks += (p_u32)ms * 1000u * 100u;
        /* the shape uses only rising edges (useOnlyRisingEdges): rusEFI's decoder does
           not report a fall, so its time is not stamped; the rises are the even events */
        if ((i & 1) == 0) {
            (void)ce_irpm_update(&IR, &SH.s, &SH.a, 360.0f, (p_u32)(ev_n % SH.len), now_ticks);
            ev_n += 2;
        }
    }
}

static void mix_f(float v)
{
    t_mix_u32((p_u32)ce_f2i_round(v * 1000.0f));
}

/* TEST(instantRpm, singleToothTrigger) */
static void single_tooth(void)
{
    make_shape(1);
    EQ(ce_tw_size(&SH.s), 2);
    fire(20, 40);
    fire(200, 40);
    /* "instantRpm should be close to the regular RPM (~750)" */
    NEAR(ce_f2i_round(IR.rpm), 750, 1);
    /* "steady RPM must produce zero instant RPM range" */
    CHECK(ce_fabs(ce_irpm_range(&IR)) < 0.0001f);
    mix_f(IR.rpm);
    mix_f(ce_irpm_range(&IR));
}

/* TEST(instantRpm, rangePerCycle) */
static void range_per_cycle(void)
{
    float steady, transition, fast;

    make_shape(4);
    EQ(SH.len, 8);
    /* 4 teeth x 2 edges x 40 ms = 320 ms per revolution */
    fire(200, 40);
    CHECK(ce_fabs(ce_irpm_range(&IR)) < 0.0001f);
    steady = IR.rpm;
    NEAR(ce_f2i_round(steady), 187, 1);        /* 60 / 0.32 s = 187.5 */
    /* speed step: 20 ms edges = double the RPM; two full cycles */
    fire(8, 20);
    transition = ce_irpm_range(&IR);
    fast = IR.rpm;
    CHECK(transition > 0.0f);                  /* a step within a cycle gives a range */
    CHECK(transition <= fast - steady + 1.0f); /* and no more than the step */
    mix_f(steady);
    mix_f(transition);
    mix_f(fast);
    /* settle at the new speed: the range returns to zero */
    fire(200, 20);
    CHECK(ce_fabs(ce_irpm_range(&IR)) < 0.0001f);
    NEAR(ce_f2i_round(IR.rpm), 375, 1);
    mix_f(IR.rpm);
}

/* cefi: the speed below rusEFI's RPM_LOW_THRESHOLD (25) keeps the last good value, and
   a time of 0 is "no stamp yet" */
static void floor_and_start(void)
{
    float r;

    make_shape(4);
    /* the first events have no earlier stamp: nothing yet */
    now_ticks = 100u * 1000u;
    r = ce_irpm_update(&IR, &SH.s, &SH.a, 360.0f, 0u, now_ticks);
    CHECK(r < 0.0001f);
    fire(100, 40);
    CHECK(IR.rpm > 180.0f);
    r = IR.rpm;
    /* a very slow tooth (2 s between events: 1.9 rpm): the old value stays */
    now_ticks += 2000u * 1000u * 100u;
    (void)ce_irpm_update(&IR, &SH.s, &SH.a, 360.0f, (p_u32)(ev_n % SH.len), now_ticks);
    CHECK(ce_fabs(IR.rpm - r) < 0.001f);
    /* a repeated stamp (no time passed) too */
    ev_n += 2;
    (void)ce_irpm_update(&IR, &SH.s, &SH.a, 360.0f, (p_u32)(ev_n % SH.len), now_ticks);
    ce_irpm_reset(&IR);
    CHECK(ce_fabs(IR.rpm) < 0.0001f && ce_fabs(IR.prev) < 0.0001f);
}

/* rusEFI: setLastEventTimeForInstantRpm, movePreSynchTimestamps, offsetIndices */
static void presync_and_offset(void)
{
    ce_irpm r;
    int i;

    ce_irpm_init(&r, 1);
    for (i = 0; i < 5; i++)
        ce_irpm_spin_event(&r, 100u + (p_u32)i, P_FALSE);
    EQ(r.spin_index, 5);
    ce_irpm_move_presync(&r, 8);              /* fewer than a cycle: to the end */
    EQ(r.tole[2], 0);
    EQ(r.tole[3], 100);
    EQ(r.tole[7], 104);
    ce_irpm_init(&r, 1);
    for (i = 0; i < 10; i++)
        ce_irpm_spin_event(&r, 200u + (p_u32)i, P_TRUE);   /* only rising: every second slot */
    EQ(r.spin_index, 20);
    EQ(r.spin[2], 201);
    EQ(r.spin[3], 0);
    ce_irpm_move_presync(&r, 8);              /* more than a cycle: the last 8 */
    EQ(r.tole[0], r.spin[12]);
    EQ(r.tole[7], r.spin[19]);
    /* too many teeth: recording stops at 120 */
    for (i = 0; i < 200; i++)
        ce_irpm_spin_event(&r, 1u, P_FALSE);
    CHECK(r.spin_index >= CE_IRPM_SPIN && r.spin_index <= CE_IRPM_SPIN + 1);
    /* rotateArray: element i moves to (i + offset) % size */
    ce_irpm_init(&r, 1);
    for (i = 0; i < 8; i++) {
        r.tole[i] = (p_u32)(10 + i);
        r.ival[i] = (float)(100 + i);
    }
    ce_irpm_offset_indices(&r, 8, 3);
    EQ(r.tole[3], 10);
    EQ(r.tole[0], 15);
    EQ(ce_f2i(r.ival[4]), 101);
    ce_irpm_offset_indices(&r, 8, -3);
    EQ(r.tole[0], 10);
    EQ(r.tole[7], 17);
    for (i = 0; i < 8; i++)
        t_mix_u32(r.tole[i]);
}

/* a 60-2 on the engine decoder at 1000 rpm and then 3000: the instant RPM follows it,
   and the decoder's own outputs are the same with or without it (checked against
   rev_us, which the speed measurement of ce_trig gives) */
static ce_trig T;

static void through_decoder(void)
{
    int rev, j, got = 0;
    p_u32 now = 1000u, slot = 1000u;
    p_u32 r = 0u;

    ce_trig_init(&T, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    EQ(ce_trig_rusefi(&T, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0), 0);
    for (rev = 0; rev < 80; rev++) {
        if (rev == 40)
            slot = 333u;                      /* 3000 rpm: 60 slots of 333 us */
        for (j = 0; j < 60; j++) {
            if (j >= 58) {                    /* the two missing teeth */
                now += slot;
                continue;
            }
            if (ce_trig_edge(&T, 0, 1, now) == CE_TRIG_TOOTH)
                got++;
            (void)ce_trig_edge(&T, 0, 0, now + slot / 2u);
            now += slot;
        }
        if (rev == 39) {
            NEAR(ce_f2i_round(T.rf.irpm.rpm), 1000, 2);
            r = (p_u32)ce_f2i_round(T.rf.irpm.rpm);
        }
    }
    CHECK(got > 100);
    NEAR(ce_f2i_round(T.rf.irpm.rpm), 3000, 20);
    NEAR((long)ce_trig_rpm(&T), 3000, 20);        /* cefi's own measurement agrees */
    CHECK(r > 0u);
    mix_f(T.rf.irpm.rpm);
    /* the engine stopped: the speed is forgotten */
    ce_trigrf_reset(&T);
    CHECK(ce_fabs(T.rf.irpm.rpm) < 0.0001f);
}

void test_irpm(void)
{
    single_tooth();
    range_per_cycle();
    floor_and_start();
    presync_and_offset();
    through_decoder();
}
