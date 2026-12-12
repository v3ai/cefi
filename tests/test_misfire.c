/* test_misfire.c - misfire detection (ce_misfire.c).
 *
 * Translated from rusEFI unit_tests/tests/test_misfire_detection.cpp at 4185dc5 (run
 * with rusefi_test --gtest_filter='MisfireDetection.*': all six pass): the same
 * synthetic tooth feed (6 degree teeth, 100 us per degree, one cycle at a time, the
 * target cylinder's window slowed by a factor), the same settings, the same checks.
 * rusEFI's test engine gives the 4 cylinder TDC angles by its firing order 1-3-4-2
 * (0, 540, 180, 360 deg) and the trigger's events per cycle from its 60-2 shape; here
 * the shape comes from ce_tws_init and the angles are written out. Then cefi's own
 * checks of the pieces rusEFI's test leaves out (the settle count, the rate test
 * window, a fault on every cylinder, the stop). */
#include <string.h>
#include "t.h"
#include "ce_misfire.h"
#include "ce_tws_init.h"
#include "ce_tt.h"
#include "ce_tw.h"
#include "ce_fmath.h"

#define CYCLE      720.0f
#define TOOTH_DEG  6.0f
#define US_PER_DEG 100.0f

static ce_misfire M;
static ce_dtc D;
static ce_cfg TC;      /* the tune: the library reads it in place */
static ce_misfire_eng E;
static p_u64 NOW;
static float TDC[4];
static ce_tw SHAPE;

static void setup(void)
{
    ce_dtc_cfg dc;

    /* rusEFI's setupMisfireConfig: a fine wheel (60-2 on the crank), then the settings */
    ce_tw_reset(&SHAPE);
    ce_tws_init(&SHAPE, CE_TT_TOOTHED_WHEEL, CE_OM_CRANK, 60, 2);
    ce_dtc_cfg_defaults(&dc);
    ce_dtc_init(&D, &dc);
    ce_cfg_defaults(&TC);
    CE_SETB(&TC, misfireDetectionEnabled, 1);
    ce_test_setf(&TC, "misfireK", 3.0f);                 /* threshold = baseline + 3 * wobble */
    ce_test_setf(&TC, "misfireSettleCycles", 0.0f);      /* no settle delay in tests */
    ce_test_setf(&TC, "misfireConsecutiveCount", 2.0f);  /* at least 2 flagged firings within the window */
    ce_test_setf(&TC, "misfireWindowFirings", 16.0f);    /* sliding window across all cylinders (~4 cycles) */
    ce_test_setf(&TC, "misfireCountThreshold", 4.0f);    /* small, so the test latches quickly */
    ce_test_setf(&TC, "misfireWindowStart", 20.0f);
    ce_test_setf(&TC, "misfireWindowEnd", 120.0f);
    NOW = 0u;
    ce_misfire_init(&M, &D);
    TDC[0] = 0.0f;
    TDC[1] = 540.0f;
    TDC[2] = 180.0f;
    TDC[3] = 360.0f;
    E.cylinders = 4;
    E.tdc = TDC;
    E.cycle = CYCLE;
    E.trigger_events = ce_tw_length(&SHAPE);
    E.idle = P_TRUE;
}

static float norm_angle(float a)
{
    return ce_tw_wrap(a, CYCLE);
}

/* is phase inside the forward arc [start, end) (mod cycle)? */
static p_bool phase_in_arc(float start, float end, float phase)
{
    start = norm_angle(start);
    end = norm_angle(end);
    phase = norm_angle(phase);
    if (start <= end)
        return phase >= start && phase < end;
    return phase >= start || phase < end;
}

/* rusEFI: ToothDriver::feedCycle. One full engine cycle of teeth; with target >= 0 the
   teeth inside that cylinder's window take `factor` times as long. */
static void feed_cycle(int target, float factor)
{
    float win_start = 0.0f, win_end = 0.0f, phase, next, dt_us;

    if (target >= 0) {
        win_start = TDC[target] + TC.misfireWindowStart;
        win_end = TDC[target] + TC.misfireWindowEnd;
    }
    for (phase = 0.0f; phase < CYCLE; phase += TOOTH_DEG) {
        next = phase + TOOTH_DEG;
        dt_us = US_PER_DEG * TOOTH_DEG;
        if (target >= 0 && phase_in_arc(win_start, win_end, phase + TOOTH_DEG * 0.5f))
            dt_us *= factor;
        NOW += (p_u64)ce_f2u(dt_us);
        ce_misfire_phase(&M, &TC, &E, 1500.0f, NOW, phase, next);
    }
}

static void feed_healthy(void)
{
    feed_cycle(-1, 1.0f);
}

/* TEST(MisfireDetection, disabledByDefault) */
static void disabled_by_default(void)
{
    int i;

    setup();
    ce_cfg_defaults(&TC);
    ce_misfire_init(&M, &D);              /* the defaults: off */
    CHECK(!CE_B(&TC, misfireDetectionEnabled));
    /* even forcing idle, nothing is monitored or counted while disabled */
    for (i = 0; i < 6; i++)
        feed_cycle(0, 2.0f);              /* big slowdowns, but the feature is off */
    CHECK(!M.active);
    EQ(M.total_count, 0);
    CHECK(!M.latched);
}

/* TEST(MisfireDetection, healthyIdleNoMisfire) */
static void healthy_idle(void)
{
    int i;

    setup();
    for (i = 0; i < 20; i++)
        feed_healthy();
    CHECK(M.active);
    EQ(M.total_count, 0);
    CHECK(!M.latched);
    t_mix_u32((p_u32)ce_f2i_round(M.ema_us));
    t_mix_u32((p_u32)ce_f2i_round(M.wobble_us));
}

/* TEST(MisfireDetection, repeatedMisfireLatchesMil) */
static void repeated_latches(void)
{
    int i;
    ce_dtc_set errors;

    setup();
    for (i = 0; i < 5; i++)               /* seed the shared baseline with healthy cycles */
        feed_healthy();
    EQ(M.total_count, 0);
    /* now misfire cylinder 0 every cycle (1.6x slower: well above the threshold). The
       other cylinders fire cleanly in between, but one dead cylinder puts at least 2
       flagged firings in the 16-firing window, so the rate test counts it. */
    for (i = 0; i < 12; i++)
        feed_cycle(0, 1.6f);
    CHECK(M.total_count >= TC.misfireCountThreshold);
    CHECK(M.latched);
    ce_misfire_slow(&M, NOW);
    ce_dtc_get(&D, &errors, 0);
    EQ(errors.count, 1);
    EQ(errors.codes[0], CE_OBD_OBD_Random_Misfire);
    ce_dtc_clear(&D);
    ce_misfire_slow(&M, NOW);
    CHECK(ce_dtc_has(&D, 0));             /* the latched lamp keeps the code in force */
    t_mix_u32(M.total_count);
    t_mix_u32((p_u32)ce_f2i_round(M.thresh_us));
    t_mix_u32((p_u32)ce_f2i_round(M.last_seg_us));
}

/* TEST(MisfireDetection, thresholdZeroMonitorOnly) */
static void threshold_zero(void)
{
    int i;

    setup();
    TC.misfireCountThreshold = 0u;        /* monitor only */
    for (i = 0; i < 5; i++)
        feed_healthy();
    for (i = 0; i < 20; i++)
        feed_cycle(0, 1.6f);              /* misfire cylinder 0 every cycle */
    CHECK(M.total_count > 0u);            /* the counter accumulated */
    CHECK(!M.latched);                    /* never latched */
}

/* TEST(MisfireDetection, leavingIdleStopsMonitoring) */
static void leaving_idle(void)
{
    int i;

    setup();
    E.idle = P_TRUE;
    feed_healthy();
    CHECK(M.active);
    /* out of idle: the detector goes inactive and counts nothing */
    E.idle = P_FALSE;
    for (i = 0; i < 6; i++)
        feed_cycle(0, 2.0f);
    CHECK(!M.active);
    EQ(M.total_count, 0);
}

/* TEST(MisfireDetection, narrowWindowBelowToothSpacingRefuses) */
static void narrow_window(void)
{
    int i;

    setup();
    M.config_error = P_FALSE;
    /* a window inside one tooth: refuse, with a configError, never freeze */
    TC.misfireWindowStart = 20.0f;
    TC.misfireWindowEnd = 21.0f;
    for (i = 0; i < 6; i++)
        feed_cycle(0, 1.6f);
    CHECK(!M.active);
    EQ(M.total_count, 0);
    CHECK(!M.latched);
    CHECK(M.config_error);
    CHECK(M.err_width < 1.01f && M.err_width > 0.99f);
    CHECK(M.err_spacing > 3.0f && M.err_spacing < 3.2f);     /* 720 / 232 */
    /* widening it clears the refusal and detection resumes, and the configError is not
       raised again once the window is large enough */
    M.config_error = P_FALSE;
    TC.misfireWindowStart = 20.0f;
    TC.misfireWindowEnd = 120.0f;
    for (i = 0; i < 3; i++)
        feed_healthy();
    CHECK(M.active);
    CHECK(!M.config_error);
}

/* cefi: the settle count holds flagging back, and the baseline still warms up */
static void settle(void)
{
    int i;

    setup();
    TC.misfireSettleCycles = 40u;         /* firings: 10 cycles of 4 */
    for (i = 0; i < 3; i++)
        feed_healthy();
    CHECK(!M.active);                     /* seeded, not settled */
    for (i = 0; i < 5; i++)
        feed_cycle(0, 1.6f);              /* misfires during the settle period: not judged */
    EQ(M.total_count, 0);
    for (i = 0; i < 20; i++)
        feed_healthy();
    CHECK(M.active);
    for (i = 0; i < 12; i++)
        feed_cycle(2, 1.6f);
    CHECK(M.total_count > 0u);
    CHECK(M.latched);
}

/* cefi: the engine stopped drops the baseline but not the count or the lamp; one
   flagged firing is not enough where two are needed */
static void stop_and_rate(void)
{
    int i;
    p_u32 n;

    setup();
    for (i = 0; i < 5; i++)
        feed_healthy();
    for (i = 0; i < 12; i++)
        feed_cycle(1, 1.6f);
    n = M.total_count;
    CHECK(M.latched);
    ce_misfire_stop(&M);
    CHECK(!M.ema_seeded);
    EQ(M.total_count, n);
    CHECK(M.latched);
    /* one misfire among healthy cycles, every 8th cycle: never 2 flagged in 16 firings */
    setup();
    for (i = 0; i < 5; i++)
        feed_healthy();
    for (i = 0; i < 6; i++) {
        feed_cycle(3, 1.6f);
        feed_healthy();
        feed_healthy();
        feed_healthy();
        feed_healthy();
        feed_healthy();
    }
    EQ(M.total_count, 0);
}

void test_misfire(void)
{
    disabled_by_default();
    healthy_idle();
    repeated_latches();
    threshold_zero();
    leaving_idle();
    narrow_window();
    settle();
    stop_and_rate();
}
