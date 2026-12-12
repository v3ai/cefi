/* test_engtest.c - rusEFI's engine-level unit tests, translated.
 * Translated from rusEFI unit_tests/tests/trigger/test_trigger_noiseless.cpp (and the
 * others named at each test) at 4185dc5, (C) rusEFI contributors, GPL v3. The numbers
 * (event counts, angles, times, error counts) are rusEFI's; each was confirmed by
 * running rusEFI's own test at that commit (a copy of the test printing the filter's
 * drop counter, built against rusEFI's unit-test objects). Deviations are marked where
 * they are. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_trig.h"
#include "ce_trigrf.h"
#include "ce_tt.h"
#include "ce_tws_init.h"
#include "ce_kick.h"
#include "ce_prime.h"
#include "ce_fmath.h"
#include "ce_tdec.h"
#include "ce_bigbuf.h"

/* ------------------------------------------------ test_trigger_noiseless.cpp */

typedef struct nl {
    ce_trig t;
    p_u32 now;
    int idx;            /* rusEFI: the pulse index local to fireNoisyCycle60_2 */
} nl;

static nl N;

static void nl_edge(nl *n, int rise)
{
    /* rusEFI fireEvent: rises always; falls only with useNoiselessTriggerDecoder. cefi's
       ce_trig_edge wants the levels to alternate (a repeated level is a bounce), so the
       falls are always fed: without the filter the decoder ignores them, as rusEFI's
       isUsefulSignal does for a rising-edge shape. */
    (void)ce_trig_edge(&n->t, 0, rise, n->now);
}

/* rusEFI noisyPulse */
static void nl_pulse(nl *n, int idx, long dur, int rise, int noise_idx, long dur_noise,
                     long off_noise, int spikes)
{
    long interval;
    int i;

    n->now += (p_u32)off_noise;
    dur -= off_noise;
    if (idx == noise_idx) {
        interval = (dur - dur_noise * spikes) / spikes;
        for (i = 0; i < spikes; i++) {
            nl_edge(n, rise);
            n->now += (p_u32)dur_noise;
            dur -= dur_noise;
            nl_edge(n, !rise);
            n->now += (p_u32)interval;
            dur -= interval;
        }
    }
    n->now += (p_u32)dur;
    nl_edge(n, rise);
}

/* rusEFI fireNoisyCycle60_2 */
static void nl_cycle(nl *n, int cycles, long dur, int noise_idx, long dur_noise, long off_noise,
                     int spikes)
{
    int c, i;

    n->idx = 0;
    for (c = 0; c < cycles; c++) {
        for (i = 0; i < 60 - 2 - 1; i++) {
            nl_pulse(n, n->idx++, dur, 1, noise_idx, dur_noise, off_noise, spikes);
            nl_pulse(n, n->idx++, dur, 0, noise_idx, dur_noise, off_noise, spikes);
        }
        nl_pulse(n, n->idx++, dur * 4 + dur, 1, noise_idx, dur_noise, off_noise, spikes);
        nl_pulse(n, n->idx++, dur, 0, noise_idx, dur_noise, off_noise, spikes);
    }
}

/* rusEFI resetTrigger: applyTriggerWaveform, resetAccumSignalData, error counter 0.
   applyShapesConfiguration rebuilds the shape and finds its sync point with a separate
   decoder (initState); the live decoder keeps its state, so here too only the filter and
   the error counter start over. */
static void nl_reset(nl *n)
{
    ce_trignf_reset(&n->t.nf);
    n->t.rf.d.total_errors = 0;
}

static void test_noiseless(void)
{
    nl *n = &N;
    ce_trignf_cfg c;

    memset(n, 0, sizeof(*n));
    n->now = 1000000UL;
    ce_trig_init(&n->t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    /* rusEFI TEST_ENGINE runs the wheel in cam mode (60 teeth per 720 degrees), which
       is what makes the test's 1000 us edges 1000 rpm */
    CHECK(ce_trig_rusefi(&n->t, CE_TT_TOOTHED_WHEEL_60_2, 1, 0, 0) == 0);
    ce_trignf_defaults(&c);
    CHECK(!c.enabled);                       /* rusEFI: useNoiselessTriggerDecoder off */
    c.enabled = P_TRUE;
    n->t.nf.cfg = c;

    EQ(n->t.rf.d.total_errors, 0);
    EQ(ce_trig_rpm(&n->t), 0);

    /* first, no noise: no errors, the drops are the fall after each sync gap */
    nl_cycle(n, 2, 1000, -1, 0, 0, 0);
    EQ(n->t.rf.d.total_errors, 0);
    EQ(n->t.rf.d.index, 0);
    /* the one edge the filter drops with no noise at all: a fall (rusEFI logs it at
       234000 us); same in cefi */
    EQ(n->t.nf.drops, 1);
    /* 60 s / (1000 us * 60 teeth) = 1000 rpm, exact as rusEFI's ASSERT_EQ 1000 */
    EQ(ce_trig_rpm(&n->t), 1000);

    /* noise1 - 1 spike in the middle of the 2nd rising pulse */
    nl_cycle(n, 2, 1000, 2, 10, 500, 1);
    EQ(n->t.rf.d.total_errors, 0);
    EQ(n->t.nf.drops, 5);                    /* rusEFI triggerNoiseFilterDropCount */
    nl_reset(n);

    /* noise2 - 1 spike in the middle of the 2nd falling pulse (rusEFI's assert on the
       error count is commented out; it is 0) */
    nl_cycle(n, 2, 1000, 3, 10, 500, 1);
    EQ(n->t.rf.d.total_errors, 0);
    EQ(n->t.nf.drops, 9);
    nl_reset(n);

    /* noise3 - in the middle of the sync gap: the filter predicts the gap, so
       everything runs smoothly */
    nl_cycle(n, 2, 1000, 114, 10, 1500, 1);
    EQ(n->t.rf.d.total_errors, 0);
    EQ(n->t.nf.drops, 13);
    nl_reset(n);

    /* noise4 - too close to the start of the real next signal: the spike is accepted
       and the real edge is then treated as noise, and we do not get out of sync */
    nl_cycle(n, 2, 1000, 4, 10, 980, 1);
    EQ(n->t.rf.d.total_errors, 0);
    EQ(n->t.nf.drops, 17);
    nl_reset(n);

    /* noise5 - one very long 333 us spike: still ok */
    nl_cycle(n, 2, 1000, 4, 333, 10, 1);
    EQ(n->t.rf.d.total_errors, 0);
    EQ(n->t.nf.drops, 21);
    nl_reset(n);

    /* noise6 - 10 short spikes across the entire pulse: barely survived */
    nl_cycle(n, 2, 1000, 4, 5, 10, 10);
    EQ(n->t.rf.d.total_errors, 0);
    EQ(n->t.nf.drops, 43);
    nl_reset(n);

    /* noise7 - 11 short spikes: a hard case even for the filter, one error (rusEFI) */
    nl_cycle(n, 2, 1000, 2, 10, 10, 11);
    EQ(n->t.rf.d.total_errors, 1);
    EQ(n->t.nf.drops, 44);
    t_mix_u32(n->t.nf.drops);
    t_mix_u32(n->t.rf.d.total_errors);
    t_mix_u32(n->t.rev_us);
}

/* the filter is off by default: falls are not decoded, nothing is dropped */
static void test_noiseless_off(void)
{
    nl *n = &N;

    memset(n, 0, sizeof(*n));
    n->now = 1000000UL;
    ce_trig_init(&n->t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    CHECK(ce_trig_rusefi(&n->t, CE_TT_TOOTHED_WHEEL_60_2, 1, 0, 0) == 0);
    nl_cycle(n, 3, 1000, -1, 0, 0, 0);
    EQ(n->t.nf.drops, 0);
    EQ(n->t.rf.d.total_errors, 0);
    NEAR(ce_trig_rpm(&n->t), 1000, 1);
}

/* ------------------------------------------------ actuators/test_main_relay.cpp */

static p_u16 vcounts(p_s32 mv, p_s32 div)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)div);
}

static ce_cfg MC;
static ce_engine ME;

/* rusEFI Actuators.MainRelay: with the ignition off the main relay is off; with the
   battery (ignition voltage) above the threshold it is on. cefi: the relay follows the
   key sense on VIGN (ign_sense; VIGN above 6 V) and is held for main_off_delay after
   the key is turned off, rusEFI's mainRelayDisableTime / needsDelayedShutoff. */
static void test_main_relay(void)
{
    ce_cfg *c = &MC;
    ce_engine *e = &ME;
    p_u16 adc[CE_NAN];
    p_u32 ms = 5000u;
    int i;

    ce_cfg_defaults(c);
    c->ign_sense = 1;
    c->out_mainrly = CE_FN_MAIN;
    c->main_off_delay = 2000;
    ce_engine_init(e, c);
    memset(adc, 0, sizeof(adc));
    adc[CE_AN_VBAT] = vcounts(14000, 5853);
    adc[CE_AN_MAP] = vcounts(457, 1560);
    adc[CE_AN_CLT] = vcounts(523, 1560);
    adc[CE_AN_IAT] = vcounts(2198, 1560);
    adc[CE_AN_TPS] = vcounts(500, 1560);

    /* ignition is off: the relay is off. Deviation: cefi's engine starts with the key
       taken as on (the board holds its own relay through a restart), so it holds the
       relay for main_off_delay first; rusEFI's fresh controller has no ignition time to
       hold for. */
    for (i = 0; i < 5; i++, ms++)
        ce_engine_slow(e, ms, ms * 1000u, adc);
    EQ(e->main_on, 1);
    for (i = 0; i < 2100; i++, ms++)
        ce_engine_slow(e, ms, ms * 1000u, adc);
    EQ(e->main_on, 0);
    EQ(e->aux_duty[CE_AUX_MAINRLY], 0);

    /* ignition voltage 13 V: the relay is on */
    adc[CE_AN_VIGN] = vcounts(13000, 5853);
    for (i = 0; i < 20; i++, ms++)
        ce_engine_slow(e, ms, ms * 1000u, adc);
    EQ(e->main_on, 1);
    EQ(e->aux_duty[CE_AUX_MAINRLY], 1000);

    /* ignition off again: held for the delay (rusEFI mainRelayDisableTime), then off */
    adc[CE_AN_VIGN] = 0;
    for (i = 0; i < 60; i++, ms++)
        ce_engine_slow(e, ms, ms * 1000u, adc);
    EQ(e->main_on, 1);
    for (i = 0; i < 2100; i++, ms++)
        ce_engine_slow(e, ms, ms * 1000u, adc);
    EQ(e->main_on, 0);
    EQ(e->aux_duty[CE_AUX_MAINRLY], 0);
    t_mix_u32((p_u32)e->main_on);
}

/* ------------------------------------------------ trigger/test_real_bmw_e90_cam.cpp */

typedef struct bg {
    ce_tw s;
    ce_tdec d;
    p_u32 now;
} bg;

static bg BG;

static void bg_edge(bg *b, int signal, p_u32 delay_us)
{
    b->now += delay_us;
    (void)ce_tdec_event(&b->d, &b->s, signal, b->now, 0);
}

/* rusEFI: synthetic rising-edge positions, this decoder synchronizes on falls: always one
   rise and one fall per gap */
static void bg_gap(bg *b, p_u32 us)
{
    bg_edge(b, CE_EV_PRIMARY_RISE, us / 2u);
    bg_edge(b, CE_EV_PRIMARY_FALL, us - us / 2u);
}

/* rusEFI realBmwE90.ColdStart{Intake,Exhaust}GapWarns9004AndRecovers (cam 0, 1) and
   Intake/ExhaustGapDuringRequestedStop: not applicable, they differ from the cold-start
   runs only in warning counts (suppressed while a stop is requested), which cefi's decoder
   does not have. Falling-edge intervals from a real
   N52 log, cold start. Deviation: rusEFI also counts warnings (CUSTOM_CAM_TOO_MANY_TEETH
   once, none while a stop is requested); cefi's decoder has no warning list, so those
   expectations are not checked. */
static void bmw_cold_start(int cam)
{
    static const p_u32 gaps[2][11] = {
        {193731, 139354, 193431, 282899, 108226, 137350, 134050, 77509, 94824, 107126, 66942},
        {196068, 139251, 193918, 283018, 107643, 137448, 134071, 77354, 94921, 107117, 66889},
    };
    bg *b = &BG;
    ce_tdec init;
    float want, got;

    memset(b, 0, sizeof(*b));
    ce_tw_reset(&b->s);
    ce_tws_init(&b->s, CE_TT_BMW_VANOS_RELUCTOR, CE_OM_CAM, 0, 0);
    EQ(ce_tw_size(&b->s), 6);
    /* the sync point, found as rusEFI's applyShapesConfiguration does */
    memset(&init, 0, sizeof(init));
    init.ticks_per_s = 1000000UL;
    init.trigger_type = CE_TT_BMW_VANOS_RELUCTOR;
    (void)ce_tdec_find_sync(&init, &b->s);
    CHECK(!b->s.def_error);
    memset(&b->d, 0, sizeof(b->d));
    b->d.ticks_per_s = 1000000UL;
    b->d.trigger_type = CE_TT_BMW_VANOS_RELUCTOR;
    b->d.rpm = 250.0f;                       /* Sensor::setMockValue(Rpm, 250) */
    ce_tdec_reset(&b->d);
    b->now = 1000000UL;

    bg_gap(b, 1000u);
    bg_gap(b, gaps[cam][0]);
    bg_gap(b, gaps[cam][1]);
    CHECK(b->d.synced);

    bg_gap(b, gaps[cam][2]);
    bg_gap(b, gaps[cam][3]);
    CHECK(b->d.synced);
    EQ(b->d.index, 4);

    /* current rusEFI behaviour: the short-after-long ratio drops just below 0.4, so a
       complete six-edge cycle is rejected even though no edges were added */
    bg_gap(b, gaps[cam][4]);
    want = (float)gaps[cam][4] / (float)gaps[cam][3];
    got = b->d.gap_ratio;
    CHECK(got > want - 1.0e-6f && got < want + 1.0e-6f);
    CHECK(!b->d.synced);
    EQ(b->d.index, 6);
    EQ(b->d.total_errors, 1);

    bg_gap(b, gaps[cam][5]);
    bg_gap(b, gaps[cam][6]);
    bg_gap(b, gaps[cam][7]);
    CHECK(b->d.synced);
    EQ(b->d.counters_error, 6);              /* one missed cycle, not six more warnings */

    bg_gap(b, gaps[cam][8]);
    bg_gap(b, gaps[cam][9]);
    bg_gap(b, gaps[cam][10]);
    CHECK(b->d.synced);
    EQ(b->d.counters_error, 0);
    EQ(b->d.ordering_errors, 0);
    EQ(b->d.sync_counter, 1);
    t_mix_u32(b->d.total_errors);
    t_mix_u32((p_u32)b->d.index);
}

/* ------------------------------------------------ ignition_injection/test_kickstart.cpp */

typedef struct kk {
    ce_kick k;
    ce_queue q;
    int coil[2];
    p_u32 now;
} kk;

static kk KK;

static void kk_start(kk *x, p_bool enabled)
{
    ce_kick_cfg c;

    memset(x, 0, sizeof(*x));
    ce_kick_defaults(&c);
    c.enabled = enabled;
    ce_kick_init(&x->k, &c);
    ce_q_init(&x->q);
    x->now = 1000000UL;
}

/* firePrimaryTriggerRise: the coils the library asks to charge go high */
static void kk_rise(kk *x, p_u32 rpm, p_bool ign, p_bool allowed, p_u32 dwell_us)
{
    unsigned m = ce_kick_edge(&x->k, &x->q, 1, rpm, ign, allowed, dwell_us, x->now);

    if (m & 1u)
        x->coil[0] = 1;
    if (m & 2u)
        x->coil[1] = 1;
}

/* moveTimeForwardAndInvokeEventsUs */
static void kk_move(kk *x, p_u32 us)
{
    ce_act a;

    x->now += us;
    while (ce_q_pop_due(&x->q, x->now, &a)) {
        if (a.out == CE_OUT_IGN(0))
            x->coil[0] = a.on;
        if (a.out == CE_OUT_IGN(1))
            x->coil[1] = a.on;
    }
}

static void test_kickstart(void)
{
    kk *x = &KK;
    ce_kick_cfg c;
    int i;

    /* chargesAndFiresBothCoilsOffTriggerMark (ignitionDwellForCrankingMs = 3) */
    kk_start(x, P_TRUE);
    kk_rise(x, 0u, P_TRUE, P_TRUE, 3000u);
    EQ(x->coil[0], 1);
    EQ(x->coil[1], 1);
    /* rusEFI: one scheduled fire event; cefi: a release per coil */
    EQ(x->q.n, 2);
    kk_move(x, 2000u);                       /* 2 ms into the 3 ms dwell: still charging */
    EQ(x->coil[0], 1);
    EQ(x->coil[1], 1);
    kk_move(x, 2000u);                       /* past the end: both coils have fired */
    EQ(x->coil[0], 0);
    EQ(x->coil[1], 0);
    t_mix_u32((p_u32)x->q.n);

    /* inactiveWhenDisabled */
    kk_start(x, P_FALSE);
    kk_rise(x, 0u, P_TRUE, P_TRUE, 3000u);
    EQ(x->coil[0], 0);
    EQ(x->coil[1], 0);
    EQ(x->q.n, 0);

    /* inactiveAboveThresholdRpm: KICK_START_MODE_MAX_RPM (800) */
    kk_start(x, P_TRUE);
    EQ(CE_KICK_MAX_RPM, 800);
    kk_rise(x, CE_KICK_MAX_RPM, P_TRUE, P_TRUE, 3000u);
    EQ(x->coil[0], 0);
    EQ(x->coil[1], 0);
    kk_rise(x, CE_KICK_MAX_RPM - 1u, P_TRUE, P_TRUE, 3000u);
    EQ(x->coil[0], 1);

    /* refusesToChargeWithoutValidDwell */
    kk_start(x, P_TRUE);
    kk_rise(x, 0u, P_TRUE, P_TRUE, 0u);
    EQ(x->coil[0], 0);
    EQ(x->coil[1], 0);
    EQ(x->q.n, 0);

    /* limpManagerSuppressesNormalSpark */
    ce_kick_defaults(&c);
    CHECK(!c.enabled);                       /* kickStartCranking defaults to false */
    CHECK(!ce_kick_suppress_spark(&c, 500u));
    c.enabled = P_TRUE;
    CHECK(ce_kick_suppress_spark(&c, 500u));
    CHECK(!ce_kick_suppress_spark(&c, CE_KICK_MAX_RPM));

    /* sparkRespectsLuaIgnitionCut and sparkRespectsRequiredPhaseSync: the caller's
       spark_allowed is false (rusEFI: LimpManager's Lua cut / phase sync, which are not
       the kick-start reason) */
    kk_start(x, P_TRUE);
    kk_rise(x, 0u, P_TRUE, P_FALSE, 3000u);
    EQ(x->coil[0], 0);
    EQ(x->coil[1], 0);
    EQ(x->q.n, 0);

    /* isIgnitionEnabled off: nothing */
    kk_start(x, P_TRUE);
    kk_rise(x, 0u, P_FALSE, P_TRUE, 3000u);
    EQ(x->coil[0], 0);

    /* only the rising edge starts it; a second mark while the release is pending
       re-charges without a second release (rusEFI: the scheduler ignores it) */
    kk_start(x, P_TRUE);
    CHECK(ce_kick_edge(&x->k, &x->q, 0, 0u, P_TRUE, P_TRUE, 3000u, x->now) == 0u);
    kk_rise(x, 0u, P_TRUE, P_TRUE, 3000u);
    kk_move(x, 1000u);
    kk_rise(x, 0u, P_TRUE, P_TRUE, 3000u);
    EQ(x->q.n, 2);
    kk_move(x, 2100u);
    EQ(x->coil[0], 0);
    EQ(x->q.n, 0);

    /* cefi only: the queue is flushed (stall) while a release is pending. Without a
       reset the next mark would charge with no release queued; ce_kick_reset fixes it. */
    kk_start(x, P_TRUE);
    kk_rise(x, 0u, P_TRUE, P_TRUE, 3000u);
    ce_q_init(&x->q);
    ce_kick_reset(&x->k);
    x->coil[0] = 0;
    x->coil[1] = 0;
    kk_move(x, 1000u);
    kk_rise(x, 0u, P_TRUE, P_TRUE, 3000u);
    EQ(x->coil[0], 1);
    EQ(x->q.n, 2);
    /* an edge exactly at the release time: the release is still queued, no re-charge
       that the stale release would cut at once */
    x->now += 3000u;                  /* not popped yet */
    kk_rise(x, 0u, P_TRUE, P_TRUE, 3000u);
    EQ(x->q.n, 2);

    /* teeth every 1500 us, dwell 3000 us, the timer pops before the edge at the same
       time (moveTimeForwardAndInvokeEvents order): an edge exactly at the release time
       finds the release gone and queues a new pair, so the coils always go low one dwell
       after a charge; rusEFI's scheduler has run by then and accepts the new fire */
    kk_start(x, P_TRUE);
    for (i = 0; i < 8; i++) {
        kk_move(x, 0u);
        kk_rise(x, 500u, P_TRUE, P_TRUE, 3000u);
        EQ(x->coil[0], 1);
        CHECK(x->q.n >= 2);
        kk_move(x, 1500u);
    }
    kk_move(x, 3000u);
    EQ(x->coil[0], 0);
    EQ(x->coil[1], 0);
    EQ(x->q.n, 0);

    /* the opposite race: the edge is after fire_t but the timer has not run yet: the
       release is still queued (rusEFI isScheduled), so the mark only re-charges and the
       queued release (due now) ends it, with no second one queued */
    kk_start(x, P_TRUE);
    kk_rise(x, 500u, P_TRUE, P_TRUE, 3000u);
    x->now += 3200u;
    kk_rise(x, 500u, P_TRUE, P_TRUE, 3000u);
    EQ(x->q.n, 2);
    kk_move(x, 0u);
    EQ(x->coil[0], 0);
    EQ(x->q.n, 0);
}

/* ------------------------------------------------ trigger/test_override_gaps.cpp */

/* rusEFI subaru.overrideGap: FRANKENSO_MIATA_NA6_MAP, TT_VVT_SUBARU_7_WITHOUT_6 with
   gapTrackingLengthOverride 2 and gaps 0.75 * 11.3 .. 1.75 * 11.3 and 0.75 .. 1.25: the
   shape keeps a gap tracking length of 2 and has no definition error */
static void test_override_gaps(void)
{
    static ce_tw s;
    static ce_trig t;
    static ce_cfg g;
    ce_tsk_cfg k;

    ce_cfg_defaults(&g);
    ce_tsk_defaults(&k);
    CHECK(!CE_B(&g, overrideTriggerGaps));
    CE_SETB(&g, overrideTriggerGaps, 1);
    g.gapTrackingLengthOverride = 2;
    g.triggerGapOverrideFrom[0] = 0.75f * 11.3f;
    g.triggerGapOverrideTo[0] = 1.75f * 11.3f;
    g.triggerGapOverrideFrom[1] = 0.75f;
    g.triggerGapOverrideTo[1] = 1.25f;

    ce_tw_reset(&s);
    ce_tws_init(&s, CE_TT_VVT_SUBARU_7_WITHOUT_6, CE_OM_CRANK, 0, 0);
    ce_trigrf_gap_override(&s, &g);
    EQ(s.gap_len, 2);
    /* rusEFI asserts shapeDefinitionError after calculateTriggerSynchPoint: search it */
    {
        static ce_tdec d;

        memset(&d, 0, sizeof(d));
        d.ticks_per_s = 100000000UL;
        d.trigger_type = CE_TT_VVT_SUBARU_7_WITHOUT_6;
        (void)ce_tdec_find_sync(&d, &s);
        CHECK(!s.def_error);
        /* 6: confirmed against rusEFI (probe of triggerShapeSynchPointIndex on this
           override in the unit test harness gives 6); rusEFI's own test does not assert it */
        EQ(s.sync_index, 6);
        /* a gap window that never matches is a definition error */
        ce_tw_reset(&s);
        ce_tws_init(&s, CE_TT_VVT_SUBARU_7_WITHOUT_6, CE_OM_CRANK, 0, 0);
        g.triggerGapOverrideFrom[0] = 100.0f;
        g.triggerGapOverrideTo[0] = 200.0f;
        ce_trigrf_gap_override(&s, &g);
        memset(&d, 0, sizeof(d));
        d.ticks_per_s = 100000000UL;
        d.trigger_type = CE_TT_VVT_SUBARU_7_WITHOUT_6;
        (void)ce_tdec_find_sync(&d, &s);
        CHECK(s.def_error);
        /* an out-of-range length from the tune is clamped to the arrays */
        ce_tw_reset(&s);
        ce_tws_init(&s, CE_TT_VVT_SUBARU_7_WITHOUT_6, CE_OM_CRANK, 0, 0);
        g.gapTrackingLengthOverride = 100;
        ce_trigrf_gap_override(&s, &g);
        EQ(s.gap_len, CE_TW_GAPS);
        g.gapTrackingLengthOverride = -5;
        ce_trigrf_gap_override(&s, &g);
        EQ(s.gap_len, 0);
        /* back to the good override for the rest */
        ce_tw_reset(&s);
        ce_tws_init(&s, CE_TT_VVT_SUBARU_7_WITHOUT_6, CE_OM_CRANK, 0, 0);
        g.gapTrackingLengthOverride = 2;
        g.triggerGapOverrideFrom[0] = 0.75f * 11.3f;
        g.triggerGapOverrideTo[0] = 1.75f * 11.3f;
        ce_trigrf_gap_override(&s, &g);
    }
    CHECK(s.ratio_set[0] && s.ratio_set[1] && !s.ratio_set[2]);

    /* through the engine's set-up: a shape cefi can run with the override on, the
       override is in the shape (the 60-2 stands for a shape cefi accepts) */
    ce_trig_init(&t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    g.triggerGapOverrideFrom[0] = 2.0f;
    g.triggerGapOverrideTo[0] = 4.0f;
    g.triggerGapOverrideFrom[1] = 0.75f;
    g.triggerGapOverrideTo[1] = 1.25f;
    CHECK(ce_trig_rusefi_gaps(&t, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, &k, &g) == 0);
    EQ(t.rf.s.gap_len, 2);
    CHECK(!t.rf.s.def_error);
    t_mix_u32((p_u32)t.rf.s.gap_len);
}

/* ------------------------------------------------ trigger/test_fasterEngineSpinningUp.cpp,
                                                     ignition_injection/test_dwell_corner_case_issue_796.cpp */

static ce_trig ST;

static void st_fire(p_u32 *now, int rise, p_u32 delay_ms)
{
    *now += delay_ms * 1000u;
    (void)ce_trig_edge(&ST, 0, rise, *now);
}

/* rusEFI cranking.testFasterEngineSpinningUp60_2 (doTestFasterEngineSpinningUp60_2):
   isFasterEngineSpinUpEnabled, TT_TOOTHED_WHEEL_60_2 (cam mode in TEST_ENGINE); after a
   start-up delay, 30 teeth of 1 ms rise / 1 ms fall, then the rise after the missing
   teeth 5 ms later: 1000 rpm at once (instant rpm), and still after 30 more teeth.
   Deviation: no instant rpm before the decoder is synced (see the DEVIATION below). */
static void spin_60_2(p_u32 delay_ms)
{
    p_u32 now = 1000000UL;
    int i;

    ce_trig_init(&ST, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    CHECK(ce_trig_rusefi(&ST, CE_TT_TOOTHED_WHEEL_60_2, 1, 0, 0) == 0);
    now += delay_ms * 1000u;
    for (i = 0; i < 30; i++) {
        st_fire(&now, 1, 1u);
        st_fire(&now, 0, 1u);
    }
    st_fire(&now, 1, 5u);
    /* DEVIATION: rusEFI (isFasterEngineSpinUpEnabled, instant rpm from the unsynced
       teeth) reports 1000 here, EXPECT_EQ(1000, round(rpm)). cefi has no speed before the
       decoder is synced and has seen about 90 degrees of decoded events after that. */
    EQ(ce_trig_rpm(&ST), 0);
    st_fire(&now, 0, 1u);
    for (i = 0; i < 30; i++) {
        st_fire(&now, 1, 1u);
        st_fire(&now, 0, 1u);
    }
    EQ(ce_trig_rpm(&ST), 1000);
    t_mix_u32(ce_trig_rpm(&ST));
}

static void test_spinup(void)
{
    p_u32 now = 1000000UL;
    int i;

    spin_60_2(0u);
    spin_60_2(100u);
    spin_60_2(1000u);

    /* rusEFI scheduler.dwellIssue796: TT_HALF_MOON, rise and fall 600 ms apart, four
       pairs: oneDegreeUs * 180 == 300000 +-1; in
       cefi terms rev_us (one revolution) = 600000, identical to rusEFI's 300000 * 2;
       rpm 100 exactly. Not translated: rusEFI's final ASSERT_EQ(CRANKING, getState()),
       because this test drives only ce_trig; cefi's cranking state (rpm below crank_rpm)
       is computed by ce_engine_slow, not by the decoder. */
    ce_trig_init(&ST, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    CHECK(ce_trig_rusefi(&ST, CE_TT_HALF_MOON, 1, 0, 0) == 0);
    for (i = 0; i < 4; i++) {
        st_fire(&now, 1, 600u);
        st_fire(&now, 0, 600u);
    }
    EQ(ST.rev_us, 600000);
    EQ(ce_trig_rpm(&ST), 100);
    st_fire(&now, 1, 601u);
    st_fire(&now, 0, 600u);
    /* DEVIATION: rusEFI asserts oneDegreeUs * 180 == 300250 +-1 (600500 us per
       revolution) here, the speed averaged over the 720 degree cycle (the point of issue
       796). cefi takes the speed from the last 360 degree interval: 601000 us after the
       rise, 600000 us after the fall. rpm is 100 in both, as rusEFI's EXPECT_EQ 100. */
    EQ(ST.rev_us, 600000);
    EQ(ce_trig_rpm(&ST), 100);
    t_mix_u32(ST.rev_us);
}

/* ------------------------------------------------ trigger/test_gm_lt1_optispark.cpp */

/* Independent low-resolution edge angles from Ardu-Stim's optispark_lt1 sample stream
   (720 samples per engine cycle), as the rusEFI test lists them; not generated from the
   production waveform, so a wrong definition fails */
#define OS_EDGES 16
static const int os_edges[OS_EDGES] = {86, 100, 176, 180, 266, 290, 356, 360,
                                       446, 480, 536, 540, 626, 670, 716, 720};
#define OS_SYNC 1

typedef struct os {
    ce_tw s;
    ce_tdec d;
    p_u32 now;
} os;

static os OS;

static int os_gap(int index)
{
    return index == 0 ? 86 : os_edges[index] - os_edges[index - 1];
}

/* the shape of TT_GM_LT1_OPTISPARK_8 with a decoder that is not synced yet; the sync point
   found as applyShapesConfiguration does, rpm = 0 as an idle Sensor Rpm */
static void os_init(os *o, float rpm)
{
    ce_tdec init;

    memset(o, 0, sizeof(*o));
    ce_tw_reset(&o->s);
    ce_tws_init(&o->s, CE_TT_GM_LT1_OPTISPARK_8, CE_OM_CAM, 0, 0);
    memset(&init, 0, sizeof(init));
    init.ticks_per_s = 1000000UL;
    init.trigger_type = CE_TT_GM_LT1_OPTISPARK_8;
    (void)ce_tdec_find_sync(&init, &o->s);
    CHECK(!o->s.def_error);
    o->d.ticks_per_s = 1000000UL;
    o->d.trigger_type = CE_TT_GM_LT1_OPTISPARK_8;
    o->d.rpm = rpm;
    ce_tdec_reset(&o->d);
    o->now = 0u;
}

/* feed(): even indices are rising edges */
static void os_feed(os *o, int index, p_u32 now)
{
    o->now = now;
    (void)ce_tdec_event(&o->d, &o->s, index % 2 == 0 ? CE_EV_PRIMARY_RISE : CE_EV_PRIMARY_FALL,
                        now, 0);
}

/* expectPhase() */
static void os_phase(const os *o, int index)
{
    CHECK(o->d.synced);
    EQ(o->d.index, (index - OS_SYNC + OS_EDGES) % OS_EDGES);
}

static void os_startup(int start, int rpm)
{
    os *o = &OS;
    int n, index;
    p_u32 now = 0u;

    os_init(o, 0.0f);
    for (n = 0; n < 5 * OS_EDGES; n++) {
        index = (start + n) % OS_EDGES;
        now += (p_u32)((p_u64)os_gap(index) * 60000000UL / (360UL * (p_u64)rpm)); /* 64 bit: 32-bit long overflows */
        os_feed(o, index, now);
        if (o->d.synced)
            os_phase(o, index);
        if (n >= OS_EDGES + 3)
            CHECK(o->d.synced);
    }
    EQ(o->d.total_errors, 0);
}

static ce_trig OT;

static void test_optispark(void)
{
    static const int rpms[4] = {80, 200, 1000, 6500};
    os *o = &OS;
    int r, start, n, index, lost;
    p_u32 now;
    float us_per_deg;

    /* AcquiresCorrect720DegreePhaseFromEveryEdgeAndSpeed */
    for (r = 0; r < 4; r++)
        for (start = 0; start < OS_EDGES; start++)
            os_startup(start, rpms[r]);

    /* ReverseRotationCannotEstablishPhase: edges reverse polarity going backwards */
    os_init(o, 0.0f);
    now = 0u;
    for (n = 0; n < 5 * OS_EDGES; n++) {
        index = OS_EDGES - 1 - n % OS_EDGES;
        now += (p_u32)os_gap((index + 1) % OS_EDGES) * 100u;
        o->now = now;
        (void)ce_tdec_event(&o->d, &o->s, index % 2 == 0 ? CE_EV_PRIMARY_FALL : CE_EV_PRIMARY_RISE,
                            now, 0);
        CHECK(!o->d.synced);
    }

    /* WaveformUsesOneCamSpeedInputAndBothEdges */
    os_init(o, 0.0f);
    CHECK(!o->s.def_error);
    /* the shape's own operation mode: the test's EXPECT_EQ(FOUR_STROKE_CAM_SENSOR) */
    EQ(o->s.mode, CE_OM_CAM);
    EQ(o->s.sync_edge, CE_SE_BOTH);
    CHECK(!o->s.need_second);
    CHECK(!o->s.without_tdc);
    EQ(ce_tw_size(&o->s), OS_EDGES);
    EQ(o->s.sync_index, OS_SYNC);
    for (n = 0; n < OS_EDGES; n++) {
        float a = ce_tw_switch_angle(&o->s, n);
        CHECK(a > (float)os_edges[n] - 1.0e-3f && a < (float)os_edges[n] + 1.0e-3f);
    }

    /* TracksAccelerationAndIntervalJitter: from 167 rpm, 1 % faster per edge, +-3 % jitter */
    os_init(o, 0.0f);
    now = 0u;
    us_per_deg = 1000.0f;
    for (n = 0; n < 12 * OS_EDGES; n++) {
        float jitter = n % 2 == 0 ? 0.97f : 1.03f;

        index = n % OS_EDGES;
        now += (p_u32)ce_f2i((float)os_gap(index) * us_per_deg * jitter);
        os_feed(o, index, now);
        if (n >= OS_EDGES + 3)
            os_phase(o, index);
        us_per_deg *= 0.99f;
    }
    EQ(o->d.total_errors, 0);

    /* EqualWidthPulsesCannotEstablishPhase */
    os_init(o, 0.0f);
    now = 0u;
    for (n = 0; n < 5 * OS_EDGES; n++) {
        now += 4500u;
        os_feed(o, n % OS_EDGES, now);
        CHECK(!o->d.synced);
    }

    /* MissingPulseIsDetectedAndCleanSignalResynchronizes: a complete pulse dropped after
       two good cycles, the elapsed time kept */
    os_init(o, 0.0f);
    now = 0u;
    lost = 0;
    for (n = 0; n < 7 * OS_EDGES; n++) {
        index = n % OS_EDGES;
        now += (p_u32)os_gap(index) * 100u;
        if (n == 2 * OS_EDGES + 4 || n == 2 * OS_EDGES + 5)
            continue;
        os_feed(o, index, now);
        if (n >= 2 * OS_EDGES + 6 && !o->d.synced)
            lost = 1;
        if (n >= 5 * OS_EDGES)
            os_phase(o, index);
    }
    CHECK(lost);
    CHECK(o->d.total_errors > 0u);
    t_mix_u32(o->d.total_errors);

    /* EngineStopRequiresNewSynchronization: 2 s without edges */
    os_init(o, 0.0f);
    now = 0u;
    for (n = 0; n < 3 * OS_EDGES; n++) {
        index = n % OS_EDGES;
        now += (p_u32)os_gap(index) * 100u;
        os_feed(o, index, now);
    }
    CHECK(o->d.synced);
    now += 2000000u;
    os_feed(o, 0, now);
    CHECK(!o->d.synced);
    for (n = 1; n < 3 * OS_EDGES; n++) {
        index = n % OS_EDGES;
        now += (p_u32)os_gap(index) * 100u;
        os_feed(o, index, now);
        if (n >= OS_EDGES + 3)
            os_phase(o, index);
    }

    /* ExtraPulseIsDetectedAndCleanSignalResynchronizes (Rpm mocked to 1666.67: overflow
       diagnostics are suppressed at zero rpm) */
    os_init(o, 1666.67f);
    now = 0u;
    lost = 0;
    for (n = 0; n < 7 * OS_EDGES; n++) {
        index = n % OS_EDGES;
        if (n == 2 * OS_EDGES + 6) {
            /* an extra 100 us pulse in the low interval before the next real rise */
            os_feed(o, 0, now + 100u);
            os_feed(o, 1, now + 200u);
        }
        now += (p_u32)os_gap(index) * 100u;
        os_feed(o, index, now);
        if (n >= 2 * OS_EDGES + 6 && !o->d.synced)
            lost = 1;
        if (n >= 5 * OS_EDGES)
            os_phase(o, index);
    }
    CHECK(lost);
    CHECK(o->d.total_errors > 0u);
    t_mix_u32(o->d.total_errors);

    /* ReportsCrankshaftRpmWithOnlyLowResolutionInput: through the engine's trigger: 100
       us per degree is 1666.67 crank rpm, not the 833.33 of the cam */
    ce_trig_init(&OT, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    CHECK(ce_trig_rusefi(&OT, CE_TT_GM_LT1_OPTISPARK_8, 0, 0, 0) == 0);
    now = 1000000UL;
    for (n = 0; n < 6 * OS_EDGES; n++) {
        index = n % OS_EDGES;
        now += (p_u32)os_gap(index) * 100u;
        (void)ce_trig_edge(&OT, 0, index % 2 == 0, now);
    }
    NEAR(ce_trig_rpm(&OT), 1667, 1);         /* rusEFI: 1666.67 +- 1 */
    EQ(OT.sync, CE_SYNC_FULL);               /* shaft synchronized and phase synchronized */
    CHECK(OT.rf.d.synced);
    t_mix_u32(ce_trig_rpm(&OT));
}

/* Regression: the noise filter is for the primary input only (rusEFI
   TriggerNoiseFilter::noiseFilter returns true for T_SECONDARY). A clean two-channel
   shape with the filter on must decode as without it: synchronized, no errors, no drops. */
static void nl_two_channel(int type)
{
    static ce_trig t;
    int on_cam, c, i, n, w, lv;
    float cyc, a;
    const float usdeg = 60.0e6f / (1000.0f * 360.0f);   /* 1000 rpm */

    for (on_cam = 0; on_cam < 2; on_cam++) {
        ce_trig_init(&t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
        if (ce_trig_rusefi(&t, type, on_cam, 0, 0) == 0)
            break;
    }
    CHECK(on_cam < 2);
    CHECK(t.rf.s.need_second);
    t.nf.cfg.enabled = P_TRUE;
    n = ce_tw_size(&t.rf.s);
    cyc = ce_tw_cycle_duration(&t.rf.s);
    for (c = 0; c < 30; c++)
        for (i = 0; i < n; i++) {
            a = (float)c * cyc + ce_tw_switch_angle(&t.rf.s, i);
            w = ce_tw_wheel(&t.rf.s, i);
            lv = (t.rf.s.wave[i] >> w) & 1;
            (void)ce_trig_edge(&t, w, lv, 1000000UL + (p_u32)(a * usdeg));
        }
    EQ(t.nf.drops, 0);
    EQ(t.errors, 0);
    EQ(t.rf.d.total_errors, 0);
    CHECK(t.sync != CE_SYNC_NONE);
    t_mix_u32(ce_trig_rpm(&t));
}

/* rusEFI misc.testAngleResolver (ignition_injection/test_fuel_map.cpp): the Ford Aspire
   shape in cam mode, and configureFordAspireTriggerWaveform's shape and switch-time
   checks. Not translated: findAngleMatch / findInsertionAngle (no cefi counterpart;
   ce_tw_find_angle_index is the angle lookup cefi uses) and testPinHelper
   (getElectricalValue, platform pin code). */
#define NEARF(got, want, tol) CHECK((got) > (want) - (tol) && (got) < (want) + (tol))
static void test_angle_resolver(void)
{
    static ce_tw s;
    static ce_tdec d;
    static ce_tw_angles fa;

    ce_tw_reset(&s);
    ce_tws_init(&s, CE_TT_FORD_ASPIRE, CE_OM_CAM, 0, 0);
    memset(&d, 0, sizeof(d));
    d.ticks_per_s = 100000000UL;
    d.trigger_type = CE_TT_FORD_ASPIRE;
    (void)ce_tdec_find_sync(&d, &s);
    ce_tw_prepare_angles(&s, &fa);
    NEARF(fa.a[3], 232.76f, 0.0001f);
    NEARF(s.switch_time[2], 0.3233f, 0.0001f);
    NEARF(fa.a[6], 412.76f, 0.0001f);
    NEARF(s.switch_time[5], 0.5733f, 0.0001f);
    EQ(s.sync_index, 4);
    EQ(ce_tw_size(&s), 10);

    /* configureFordAspireTriggerWaveform: the same shape built event by event */
    ce_tw_reset(&s);
    ce_tw_initialize(&s, CE_OM_CAM, CE_SE_RISE);
    ce_tw_add720(&s, 53.747f, 1, CE_TW_SECONDARY);
    ce_tw_add720(&s, 121.90f, 0, CE_TW_SECONDARY);
    ce_tw_add720(&s, 232.76f, 1, CE_TW_SECONDARY);
    ce_tw_add720(&s, 300.54f, 0, CE_TW_SECONDARY);
    ce_tw_add720(&s, 360.0f, 1, CE_TW_PRIMARY);
    ce_tw_add720(&s, 409.8412f, 1, CE_TW_SECONDARY);
    ce_tw_add720(&s, 478.6505f, 0, CE_TW_SECONDARY);
    ce_tw_add720(&s, 588.045f, 1, CE_TW_SECONDARY);
    ce_tw_add720(&s, 657.03f, 0, CE_TW_SECONDARY);
    ce_tw_add720(&s, 720.0f, 0, CE_TW_PRIMARY);
    NEARF(s.switch_time[0], 53.747f / 720.0f, 1.0e-6f);
    EQ(ce_tw_channel_state(&s, 1, 0), 1);
    EQ(ce_tw_channel_state(&s, 0, 1), 0);
    EQ(ce_tw_channel_state(&s, 1, 1), 0);
    EQ(ce_tw_channel_state(&s, 0, 2), 0);
    EQ(ce_tw_channel_state(&s, 1, 2), 1);
    EQ(ce_tw_channel_state(&s, 0, 3), 0);
    EQ(ce_tw_channel_state(&s, 1, 3), 0);
    EQ(ce_tw_channel_state(&s, 0, 4), 1);
    EQ(ce_tw_channel_state(&s, 1, 5), 1);
    EQ(ce_tw_channel_state(&s, 1, 8), 0);
    NEARF(s.switch_time[1], 121.90f / 720.0f, 1.0e-6f);
    NEARF(s.switch_time[8], 657.03f / 720.0f, 1.0e-6f);
}

/* Kick-start with a full queue: no charge without room for both releases */
static void test_kick_full(void)
{
    static kk x;
    int i;

    kk_start(&x, P_TRUE);
    for (i = 0; i < CE_QLEN; i++)
        CHECK(ce_q_add(&x.q, 5000000UL, 0, 0));
    kk_rise(&x, 0u, P_TRUE, P_TRUE, 3000u);
    EQ(x.coil[0], 0);
    EQ(x.coil[1], 0);
    EQ(x.q.n, CE_QLEN);
    EQ(x.q.dropped, 0);
    CHECK(!x.k.pending);
    /* one free slot is not enough either */
    {
        ce_act dummy;

        CHECK(ce_q_pop_due(&x.q, 5000000UL, &dummy));
    }
    kk_rise(&x, 0u, P_TRUE, P_TRUE, 3000u);
    EQ(x.coil[0], 0);
    CHECK(!x.k.pending);
}

/* ------------------------------------------------ ignition_injection/test_startOfCrankingPrimingPulse.cpp */

typedef struct pr {
    ce_cfg c;
    ce_engine e;
    p_u16 adc[CE_NAN];
    p_u32 ms;
    int published;
    p_u32 pend_us;                           /* the width and the injectors of the last prime handed over */
    unsigned pend_mask;
} pr;

static pr PR;

/* configurePrimeForGateReproduction: prime 10 (here 10 ms) at every coolant point, CLT
   20 C (here 80 C from the rig: every point is the same), throttle closed */
static void pr_start(pr *x)
{
    int i;

    memset(x, 0, sizeof(*x));
    ce_cfg_defaults(&x->c);
    for (i = 0; i < 8; i++)
        x->c.prime[i] = 10000;
    ce_engine_init(&x->e, &x->c);
    x->adc[CE_AN_VBAT] = vcounts(14000, 5853);
    x->adc[CE_AN_VIGN] = vcounts(14000, 5853);
    x->adc[CE_AN_MAP] = vcounts(457, 1560);
    x->adc[CE_AN_CLT] = vcounts(523, 1560);
    x->adc[CE_AN_IAT] = vcounts(2198, 1560);
    x->adc[CE_AN_TPS] = vcounts(500, 1560);
}

/* eth.moveTimeForwardAndInvokeEventsUs in 10 ms steps; rpm fakes a running engine */
static void pr_run(pr *x, p_u32 rpm, p_u32 ms)
{
    p_u32 end = x->ms + ms;

    while (ce_time_before(x->ms, end)) {
        x->e.trig.rev_us = rpm ? ce_udiv_round((p_u64)60000000UL, (p_u64)rpm) : 0u;
        x->e.trig.sync = rpm ? CE_SYNC_FULL : CE_SYNC_NONE;
        if (rpm)
            x->e.trig.teeth++;
        ce_engine_slow(&x->e, x->ms, x->ms * 1000u + 7u, x->adc);
        if (x->e.bench.pending) {
            x->published++;                 /* the prime pulse is handed to the interrupt side */
            x->pend_us = x->e.bench.pend_us;
            x->pend_mask = x->e.bench.pend_mask;
        }
        (void)ce_engine_publish(&x->e, x->ms * 1000u + 7u);
        x->e.q.n = 0;
        x->ms += 10u;
    }
}

static void test_priming(void)
{
    pr *x = &PR;
    static ce_cfg pc;
    p_s16 bins[8], vals[8];
    int i;

    /* priming.startScheduling / delay: primingDelay 0.5 s + 100 ms after key-on */
    ce_cfg_defaults(&pc);
    EQ(pc.primingDelay, 50);                  /* rusEFI primingDelay 0.5 s, U08 in 0.01 s */
    EQ((int)ce_prime_delay_ms(&pc), 600);
    ce_test_setf(&pc, "primingDelay", 1.0f);
    EQ((int)ce_prime_delay_ms(&pc), 1100);
    pr_start(x);
    pr_run(x, 0u, 600u);                    /* the passes at 0 .. 590 ms: nothing before the 600 ms */
    EQ(x->published, 0);
    EQ(x->e.primed, 0);
    pr_run(x, 0u, 10u);                     /* the pass at 600 ms */
    EQ(x->published, 1);                    /* the prime is scheduled and fired once */
    pr_run(x, 0u, 2000u);
    EQ(x->published, 1);

    /* priming.duration: primeBins i * 10 C, the point at 50 C is 75; with a coolant reading
       it is the curve value, without one no prime (rusEFI: 75 mg through the injector
       model, here the pulse width stored in the curve) */
    for (i = 0; i < 8; i++) {
        bins[i] = (p_s16)(i * 100);
        vals[i] = 0;
    }
    vals[5] = 7500;
    EQ((int)ce_prime_duration(P_TRUE, 500, bins, vals, 8), 7500);
    EQ((int)ce_prime_duration(P_FALSE, 500, bins, vals, 8), 0);
    t_mix_u32(ce_prime_duration(P_TRUE, 500, bins, vals, 8));

    /* no coolant reading through the engine: no prime and the one-shot is used up */
    pr_start(x);
    x->adc[CE_AN_CLT] = 0;
    pr_run(x, 0u, 1000u);
    CHECK(x->e.status & CE_ST_CLT_FAIL);
    EQ(x->published, 0);

    /* PrimeRespectsDisabledInjection: the gate */
    CHECK(ce_prime_skip(P_FALSE, P_FALSE, P_FALSE, P_TRUE));
    CHECK(ce_prime_skip(P_FALSE, P_FALSE, P_TRUE, P_FALSE));
    CHECK(!ce_prime_skip(P_FALSE, P_FALSE, P_TRUE, P_TRUE));

    /* DelayedPrimeSkipsAfterEngineStarts: running at 100 ms, no pulse at 600 ms */
    pr_start(x);
    pr_run(x, 0u, 100u);
    pr_run(x, 1000u, 600u);
    EQ(x->published, 0);
    pr_run(x, 1000u, 500u);
    EQ(x->published, 0);

    /* DelayedPrimeRespectsFloodClear: throttle wide open before the delay is over */
    pr_start(x);
    pr_run(x, 0u, 100u);
    x->adc[CE_AN_TPS] = vcounts(4500, 1560);
    pr_run(x, 0u, 600u);
    CHECK(x->e.tps10 >= (p_s32)x->c.flood_tps);
    EQ(x->published, 0);

    /* AllowedPrimeStillInjects: the prime fires once after the delay */
    pr_start(x);
    pr_run(x, 0u, 700u);
    EQ(x->published, 1);
    /* the pulse is the curve's 10 ms plus the injector's dead time, on every injector (rusEFI
       schedules each cylinder's injection for the duration; the assert there is that it fires) */
    EQ((int)x->pend_us, 10000 + (int)x->e.next.dead_us);
    EQ(x->pend_mask, 0x0Fu);
    t_mix_u32((p_u32)x->published);

    /* the key goes off before the prime is due: the delay starts again at the next key-on (rusEFI
       onIgnitionStateChanged(true) schedules the prime at every key-on): the prime is due
       primingDelay + 100 ms after the second one, not after the first */
    pr_start(x);
    x->c.ign_sense = 1;
    pr_run(x, 0u, 300u);
    CHECK(x->e.key_on);
    x->adc[CE_AN_VIGN] = 0;
    pr_run(x, 0u, 200u);
    CHECK(!x->e.key_on);
    x->adc[CE_AN_VIGN] = vcounts(14000, 5853);
    pr_run(x, 0u, 200u);                    /* the second key-on at about 530 ms; 700 ms in all */
    CHECK(x->e.key_on);
    EQ(x->published, 0);                    /* the first key-on's 600 ms have passed: no prime */
    EQ(x->e.primed, 0);
    pr_run(x, 0u, 600u);                    /* 1300 ms: due at about 1130 */
    EQ(x->published, 1);
}

/* the tune's settings reach the engine when it starts: the noiseless decoder, kick-start cranking and
   the trigger gap override are the interrupt side's copies of the tune's bits, taken by ce_engine_init
   (and ce_engine_reload); the kick-start coils are on and off by the queue at the primary mark */
static void test_tune_wiring(void)
{
    static ce_cfg c;
    static ce_engine e;
    ce_queue *q;
    p_u32 now = 1000000UL;
    int i;

    ce_cfg_defaults(&c);
    ce_engine_init(&e, &c);
    CHECK(!e.trig.nf.cfg.enabled);
    CHECK(!e.kick.cfg.enabled);
    c.trigger_type = CE_TRIG_RUSEFI;
    c.trig_rusefi = (p_u8)CE_TT_TOOTHED_WHEEL_60_2;
    c.cylinders = 4;
    CE_SETB(&c, useNoiselessTriggerDecoder, 1);
    CE_SETB(&c, kickStartCranking, 1);
    CE_SETB(&c, overrideTriggerGaps, 1);
    c.gapTrackingLengthOverride = 2;
    c.triggerGapOverrideFrom[0] = 2.0f;
    c.triggerGapOverrideTo[0] = 4.0f;
    c.triggerGapOverrideFrom[1] = 0.75f;
    c.triggerGapOverrideTo[1] = 1.25f;
    ce_engine_init(&e, &c);
    CHECK(e.trig.nf.cfg.enabled);
    CHECK(e.kick.cfg.enabled);
    EQ(e.trig.rf.s.gap_len, 2);
    /* the engine reload takes them from the tune as well */
    CE_SETB(&c, kickStartCranking, 0);
    ce_engine_reload(&e, &c);
    CHECK(!e.kick.cfg.enabled && e.trig.nf.cfg.enabled);
    /* kick-start on: spark is the kick-start mode's below 800 rpm, not the schedule's */
    CE_SETB(&c, kickStartCranking, 1);
    ce_engine_init(&e, &c);
    CHECK(ce_kick_suppress_spark(&e.kick.cfg, 300u));
    CHECK(!ce_kick_suppress_spark(&e.kick.cfg, 900u));
    /* a primary rise at cranking speed with a dwell: both coils on at the mark, both released a dwell
       later (the engine's stall flushes the queue and its pending release together) */
    e.rpm = 300u;
    e.key_on = 1;
    e.cur.dwell_us = 3000u;
    q = &e.q;
    (void)ce_kick_edge(&e.kick, q, 1, e.rpm, P_TRUE, P_TRUE, e.cur.dwell_us, now);
    CHECK(e.kick.pending);
    for (i = 0; i < q->n; i++)
        if (q->a[i].out == (unsigned char)CE_OUT_IGN(0) && q->a[i].on == 0u)
            EQ((p_s32)(q->a[i].t - now), 3000);
    t_mix_u32((p_u32)q->n);
    (void)ce_engine_edge(&e, 0, 1, now + 200000UL);   /* the engine's own hook takes the edge too */
    (void)ce_engine_stall(&e, now + 5000000UL);
    CHECK(!e.kick.pending);

    /* the trigger check knows the override: gaps no tooth has make the shape unsyncable, and the
       tune is refused rather than starting with the decoder silently off */
    ce_bigbuf_give(CE_BB_TOOTH);               /* the check builds the shape in the big buffer: nobody else has it */
    ce_bigbuf_give(CE_BB_COMPOSITE);
    ce_bigbuf_give(CE_BB_SCOPE);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    ce_cfg_defaults(&c);
    c.trigger_type = CE_TRIG_RUSEFI;
    c.trig_rusefi = (p_u8)CE_TT_TOOTHED_WHEEL_60_2;
    c.cylinders = 4;
    CHECK(ce_cfg_check(&c) == 0);
    CE_SETB(&c, overrideTriggerGaps, 1);
    c.gapTrackingLengthOverride = 1;
    c.triggerGapOverrideFrom[0] = 20.0f;
    c.triggerGapOverrideTo[0] = 21.0f;
    CHECK(ce_cfg_check(&c) != 0);
    CHECK(ce_cfg_check(&c) != ce_trigrf_busy);
    ce_engine_init(&e, &c);
    CHECK(!e.trig.rf.ok);                      /* what the check just saved the tuner from */
    {                                          /* the shape's own gap window, written as an override: still syncs */
        static ce_tw w;

        ce_tw_reset(&w);
        ce_tws_init(&w, CE_TT_TOOTHED_WHEEL_60_2, CE_OM_CRANK, 0, 0);
        c.gapTrackingLengthOverride = (p_s8)w.gap_len;
        for (i = 0; i < w.gap_len; i++) {
            c.triggerGapOverrideFrom[i] = w.ratio_from[i];
            c.triggerGapOverrideTo[i] = w.ratio_to[i];
        }
    }
    CHECK(ce_cfg_check(&c) == 0);
    CE_SETB(&c, overrideTriggerGaps, 0);
    CHECK(ce_cfg_check(&c) == 0);
}

void test_engtest(void)
{
    test_priming();
    test_optispark();
    test_spinup();
    test_override_gaps();
    test_kickstart();
    bmw_cold_start(0);
    bmw_cold_start(1);
    test_noiseless();
    test_noiseless_off();
    nl_two_channel(CE_TT_FORD_ASPIRE);
    nl_two_channel(CE_TT_GM_60_2_2_2);
    test_kick_full();
    test_angle_resolver();
    test_main_relay();
    test_tune_wiring();
}
