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
    /* 60 s / (1000 us * 60 teeth) = 1000 rpm. rusEFI: exact; cefi measures the speed
       over about 90 degrees of decoded events, so allow a rounding */
    NEAR(ce_trig_rpm(&n->t), 1000, 1);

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

void test_engtest(void)
{
    test_noiseless();
    test_noiseless_off();
    test_main_relay();
}
