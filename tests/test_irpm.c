/* test_irpm.c - instant rpm and faster engine spin-up (ce_irpm.c, ce_trigrf.c).
 *
 * Translated from rusEFI unit_tests/tests/trigger/test_instant_rpm.cpp (singleToothTrigger,
 * rangePerCycle), test_fasterEngineSpinningUp.cpp (testFasterEngineSpinningUp,
 * testFasterEngineSpinningUp60_2), test_trigger_rpm_startup.cpp (the rpm part) and
 * unit_tests/tests/util/test_rotate_array.cpp at 4185dc5, (C) rusEFI contributors, GPL v3:
 * the same signals at the same times, rusEFI's expected numbers (all produced by rusEFI's
 * own test binary too, see the report of the port). rusEFI's EngineTestHelper fires
 * rises and falls on the primary input; here they go through ce_trig_edge. Where cefi
 * differs (its speed after the spin-up is rev_us, not the cycle rpm) the test says so. */
#include <string.h>
#include "t.h"
#include "ce_trigrf.h"
#include "ce_tt.h"
#include "ce_engine.h"
#include "ce_cfg.h"
#include "ce_fmath.h"
#include "ce_irpm.h"
#include "ce_stim.h"
#include "ce_sched.h"

typedef struct dec {
    ce_trig t;
    p_u32 now;
} dec;

static dec D;

/* a rusEFI trigger on the primary input; two_stroke, fast: engineConfiguration->twoStroke,
   isFasterEngineSpinUpEnabled; always: alwaysInstantRpm */
static int start(dec *d, int type, int on_cam, int total, int skipped, int two_stroke,
                 int fast, int always)
{
    ce_tsk_cfg k;
    ce_irpm_cfg ik;
    int r;

    ce_tsk_defaults(&k);
    k.two_stroke = (p_u8)two_stroke;
    k.allow_no_sync = 1;                    /* rusEFI runs the 4-0 wheel of rangePerCycle */
    ce_irpm_defaults(&ik);
    ik.faster_spinup = (p_u8)fast;
    ik.always_instant = (p_u8)always;
    memset(d, 0, sizeof(*d));
    d->now = 1000000UL;
    ce_trig_init(&d->t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    r = ce_trig_rusefi_tsk(&d->t, type, on_cam, total, skipped, &k);
    ce_trigrf_irpm_cfg(&d->t, &ik);
    return r;
}

static void fire(dec *d, int level, p_u32 delay_us)
{
    d->now += delay_us;
    (void)ce_trig_edge(&d->t, 0, level, d->now);
}

/* rusEFI: fireRise on the decoder directly: ce_trig_edge takes levels, so a second rise
   in a row is no edge to it; rusEFI's decoder counts every signal it is given */
static void rise(dec *d, p_u32 delay_us)
{
    d->now += delay_us;
    (void)ce_trigrf_edge(&d->t, 0, 1, d->now);
}

/* rusEFI: fireTriggerEvents2(count, durationMs) */
static void fire2(dec *d, int count, p_u32 delay_us)
{
    int i;

    for (i = 0; i < count; i++) {
        fire(d, 1, delay_us);
        fire(d, 0, delay_us);
    }
}

static int is_zero(float x)
{
    return !(x > 0.0f) && !(x < 0.0f);
}

/* ---------------------------------------------------------------- test_instant_rpm.cpp */

static void single_tooth(void)
{
    float r;

    /* TEST_CRANK_ENGINE, twoStroke, TT_TOOTHED_WHEEL 1 tooth, none skipped */
    EQ(start(&D, CE_TT_TOOTHED_WHEEL, 0, 1, 0, 1, 0, 0), 0);
    fire2(&D, 20, 40000UL);
    EQ(ce_trig_rpm(&D.t), 750);
    fire2(&D, 200, 40000UL);
    r = ce_trigrf_instant_rpm(&D.t);
    /* instantRpm should be close to the regular rpm (~750) */
    NEAR(ce_f2i_round(r), 750, 1);
    /* perfectly uniform trigger events: no rpm variation within a cycle */
    CHECK(is_zero(ce_trigrf_instant_range(&D.t)));
    t_mix_u32((p_u32)ce_f2i_round(r * 1000.0f));
}

static void range_per_cycle(void)
{
    float steady, fast, range;

    EQ(start(&D, CE_TT_TOOTHED_WHEEL, 0, 4, 0, 1, 0, 0), 0);
    /* settle at a steady speed: 4 teeth x 2 edges x 40 ms = 320 ms per revolution */
    fire2(&D, 200, 40000UL);
    CHECK(is_zero(ce_trigrf_instant_range(&D.t)));
    steady = ce_trigrf_instant_rpm(&D.t);
    /* speed step: 20 ms edges = double the rpm. Two full cycles so the mixed-speed cycle
       completes and publishes its range */
    fire2(&D, 8, 20000UL);
    range = ce_trigrf_instant_range(&D.t);
    fast = ce_trigrf_instant_rpm(&D.t);
    CHECK(range > 0.0f);                    /* a step within a cycle gives a range */
    CHECK(range <= fast - steady + 1.0f);   /* it cannot exceed the full speed step */
    /* settle at the new speed: the range returns to zero */
    fire2(&D, 200, 20000UL);
    CHECK(is_zero(ce_trigrf_instant_range(&D.t)));
    t_mix_u32((p_u32)ce_f2i_round(steady * 1000.0f));
    t_mix_u32((p_u32)ce_f2i_round(fast * 1000.0f));
    t_mix_u32((p_u32)ce_f2i_round(range * 1000.0f));
}

/* ---------------------------------------------------------------- test_rotate_array.cpp */

static void rotate(void)
{
    static ce_irpm s;
    int i;
    static const p_u32 want[5][5] = {
        { 1, 2, 3, 4, 5 },      /* by 0 */
        { 5, 1, 2, 3, 4 },      /* by 1 */
        { 1, 2, 3, 4, 5 },      /* by 5 */
        { 2, 3, 4, 5, 1 },      /* by -1 */
        { 4, 5, 1, 2, 3 }       /* by 7 */
    };
    static const int off[5] = { 0, 1, 5, -1, 7 };
    int c;

    for (c = 0; c < 5; c++) {
        for (i = 0; i < 5; i++)
            s.t[i] = (p_u32)(i + 1);
        s.t[5] = 99u;                       /* beyond the cycle: untouched */
        ce_irpm_offset(&s, 5, off[c]);
        for (i = 0; i < 5; i++)
            EQ(s.t[i], want[c][i]);
        EQ(s.t[5], 99);
    }
    s.t[0] = 42u;
    ce_irpm_offset(&s, 1, 10);              /* size 1: nothing */
    EQ(s.t[0], 42);
    ce_irpm_offset(&s, 0, 1);               /* empty: no crash */
    t_mix_u32(s.t[0]);
}

/* ---------------------------------------------------------------- test_fasterEngineSpinningUp.cpp */

/* cranking.testFasterEngineSpinningUp60_2 (doTestFasterEngineSpinningUp60_2):
   isFasterEngineSpinUpEnabled, TT_TOOTHED_WHEEL_60_2 on the cam (TEST_ENGINE), a start-up
   delay, 30 teeth of 1 ms rise / 1 ms fall, then the rise after the missing teeth 5 ms
   later: 1000 rpm at once (instant rpm), and still after 30 more teeth. */
static void spin_60_2(p_u32 delay_ms, int fast)
{
    int i;

    EQ(start(&D, CE_TT_TOOTHED_WHEEL_60_2, 1, 0, 0, 0, fast, 0), 0);
    D.now += delay_ms * 1000u;
    fire2(&D, 30, 1000UL);
    fire(&D, 1, 5000UL);
    if (fast) {
        EQ(ce_trig_rpm(&D.t), 1000);
        CHECK(ce_trigrf_spinning_up(&D.t));
    } else {
        /* cefi's own speed: none yet (see port-enginetests' DEVIATION) */
        EQ(ce_trig_rpm(&D.t), 0);
        CHECK(!ce_trigrf_spinning_up(&D.t));
    }
    fire(&D, 0, 1000UL);
    for (i = 0; i < 30; i++) {
        fire(&D, 1, 1000UL);
        fire(&D, 0, 1000UL);
    }
    /* after some more regular teeth the rpm is still right */
    EQ(ce_trig_rpm(&D.t), 1000);
    t_mix_u32(ce_trig_rpm(&D.t));
}

static void spin_up_60_2(void)
{
    spin_60_2(0u, 1);
    spin_60_2(100u, 1);
    spin_60_2(1000u, 1);
    spin_60_2(0u, 0);
    spin_60_2(1000u, 0);
}

/* cranking.testFasterEngineSpinningUp, the trigger side: TT_ONE is TT_HALF_MOON on the
   cam in rusEFI's helper (setupSimpleTestEngineWithMafAndTT_ONE_trigger); only rises are
   fired. The test's injection events are the engine's (test_irpm_engine below). */
static void spin_up_half_moon(void)
{
    EQ(start(&D, CE_TT_HALF_MOON, 1, 0, 0, 0, 1, 0), 0);
    /* lie that this trigger requires disambiguation */
    D.t.rf.cam.needs_disamb = 1;
    D.t.rf.cam.expect_disamb = 1;
    D.t.rf.cam.has_phase = 0;
    rise(&D, 1000000UL);
    CHECK(ce_trigrf_spinning_up(&D.t));
    EQ(ce_trig_rpm(&D.t), 0);
    /* the second rise is the half moon's fall slot (index 1): due to
       isFasterEngineSpinUp = true we have already detected the rpm: 300 */
    rise(&D, 200000UL);
    CHECK(ce_trigrf_spinning_up(&D.t));
    EQ(ce_trig_rpm(&D.t), 300);
    EQ(D.t.sync, CE_SYNC_HALF);          /* the lie: no engine phase yet */
    t_mix_u32(ce_trig_rpm(&D.t));
    /* skip the rest of the cycle, then the next rise (index 0): the spinning up is over.
       rusEFI: CRANKING at 200 rpm, from the cycle time 0.6 s; cefi's speed is rev_us over
       the last 90 degrees of events: the 400 ms the half moon took for 360 degrees */
    D.now += 200000UL;
    rise(&D, 200000UL);
    CHECK(!ce_trigrf_spinning_up(&D.t));
    EQ(ce_trig_rpm(&D.t), 150);
    t_mix_u32(ce_trig_rpm(&D.t));
    /* a fake VVT sync: the engine phase is known, the ignition goes sequential */
    (void)ce_tcam_sync_phase(&D.t.rf.cam, 2, 0);
    /* one more revolution at a higher rpm: fall (index 1), then rise and fall 60 ms apart */
    D.now += 60000UL;
    (void)ce_trigrf_edge(&D.t, 0, 0, D.now);
    rise(&D, 60000UL);
    D.now += 60000UL;
    (void)ce_trigrf_edge(&D.t, 0, 0, D.now);
    EQ(ce_trig_rpm(&D.t), 1000);
    EQ(D.t.sync, CE_SYNC_FULL);
    CHECK(!ce_trigrf_spinning_up(&D.t));
    t_mix_u32(ce_trig_rpm(&D.t));
}

/* ---------------------------------------------------------------- test_trigger_rpm_startup.cpp */

/* PrimaryInputRegistersAndPublishesRpmWithoutSelfStimulation, the rpm part: a half moon,
   four edges 40 ms apart: 120 / 0.080 = 1500 rpm. (The sensor registration part is rusEFI's
   hardware layer: cefi's platform feeds the decoder directly.) */
static void rpm_startup(void)
{
    int i, fast;

    for (fast = 0; fast < 2; fast++) {
        EQ(start(&D, CE_TT_HALF_MOON, 1, 0, 0, 0, fast, 0), 0);
        for (i = 0; i < 4; i++)
            fire(&D, i % 2 == 0, 40000UL);
        NEAR(ce_trig_rpm(&D.t), 1500, 0);
        t_mix_u32(ce_trig_rpm(&D.t));
    }
}

/* ---------------------------------------------------------------- engine level */

/* cefi's own (rusEFI's test checks the scheduler queue of a test engine): a four cylinder
   engine on a cam-speed 60-2 at 300 rpm, coil on plug, sequential injection, started from
   standstill on the library's edges (ce_trigrf_edges). With faster spin-up the engine
   schedules at the first synchronized teeth, with the individual coils run as wasted spark
   (two coils, as getCurrentIgnitionMode does) until the next cycle start; without it
   cefi waits for ~90 degrees of decoded events. */
#define MAXPAT (2 * CE_TW_MAX_PHASE + 64)

typedef struct esim {
    ce_cfg c;
    ce_engine e;
    ce_stim_edge pat[MAXPAT];
    p_u16 adc[CE_NAN];
    p_u32 ms_us;                 /* the next slow loop */
    int first_event;             /* edges played when the first action was queued, -1 none */
    int first_tooth;             /* edges played when the first position was given, -1 none */
    int up_at_first;             /* spinning up at that moment */
    unsigned coils_up;           /* ignition outputs scheduled while spinning up */
    unsigned coils_run;          /* ... and after it */
    int up_edges;                /* edges played while spinning up */
} esim;

static esim X;

static p_u16 adc_counts(p_s32 mv, p_s32 div)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)div);
}

static void eng_slow(esim *s, p_u32 until)
{
    while (!ce_time_before(until, s->ms_us)) {
        ce_engine_slow(&s->e, (p_u32)((s->ms_us - 1000000UL) / 1000u), s->ms_us, s->adc);
        ce_engine_publish(&s->e, s->ms_us);
        s->ms_us += 1000u;
    }
}

static void eng_run(esim *s, int fast, int always, int edges)
{
    ce_irpm_cfg ik;
    ce_tsk_cfg k;
    int npat, i, j, n = 0;
    p_u32 us_cycle = 400000UL, t0 = 1020000UL, te, tq;
    ce_act a;

    memset(s, 0, sizeof(*s));
    ce_cfg_defaults(&s->c);
    s->c.trigger_type = CE_TRIG_RUSEFI;
    s->c.trig_rusefi = CE_TT_TOOTHED_WHEEL_60_2;
    s->c.trig_rf_cam = 1;
    s->c.cylinders = 4;
    s->c.firing_order[0] = 1;
    s->c.firing_order[1] = 3;
    s->c.firing_order[2] = 4;
    s->c.firing_order[3] = 2;
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    s->c.ase_time = 0;
    s->adc[CE_AN_VBAT] = adc_counts(14000, 5853);
    s->adc[CE_AN_VIGN] = adc_counts(14000, 5853);
    s->adc[CE_AN_MAP] = adc_counts(457, 1560);
    s->adc[CE_AN_CLT] = adc_counts(523, 1560);
    s->adc[CE_AN_IAT] = adc_counts(2198, 1560);
    s->adc[CE_AN_TPS] = adc_counts(500, 1560);
    s->ms_us = 1000000UL;
    s->first_event = -1;
    s->first_tooth = -1;
    ce_tsk_defaults(&k);
    ce_irpm_defaults(&ik);
    ik.faster_spinup = (p_u8)fast;
    ik.always_instant = (p_u8)always;
    ce_engine_init_tsk(&s->e, &s->c, &k);
    ce_engine_set_irpm(&s->e, &ik);
    npat = ce_trigrf_edges(&s->e.trig, 0, s->pat, MAXPAT);
    CHECK(npat > 0);
    /* start in the middle of a cycle: the engine is not at the sync point yet */
    j = npat / 3;
    for (i = 0; i < edges && npat > 0; i++) {
        p_s32 ang = s->pat[j].ang;
        p_u64 da = (p_u64)((p_s32)(n * CE_CYCLE) + ang - s->pat[npat / 3].ang);

        te = t0 + (p_u32)ce_udiv_round(da * (p_u64)us_cycle, (p_u64)CE_CYCLE);
        eng_slow(s, te);
        while (ce_q_next(&s->e.q, &tq) && !ce_time_before(te, tq)) {
            ce_q_pop_due(&s->e.q, tq, &a);
            if (a.on && CE_IS_IGN(a.out)) {
                if (ce_trigrf_spinning_up(&s->e.trig))
                    s->coils_up |= 1u << (a.out - CE_OUT_IGN1);
                else
                    s->coils_run |= 1u << (a.out - CE_OUT_IGN1);
            }
        }
        if (ce_engine_edge(&s->e, s->pat[j].ch, s->pat[j].lvl, te) == CE_TRIG_TOOTH && s->first_tooth < 0)
            s->first_tooth = i;
        if (ce_trigrf_spinning_up(&s->e.trig))
            s->up_edges++;
        if (s->first_event < 0 && s->e.trig.sync != CE_SYNC_NONE && ce_q_next(&s->e.q, &tq)) {
            s->first_event = i;
            s->up_at_first = ce_trigrf_spinning_up(&s->e.trig);
        }
        if (++j == npat) {
            j = 0;
            n++;
        }
    }
    CHECK(s->e.q.dropped == 0u);
}

static void engine_spin_up(void)
{
    int off_first, on_first;

    /* cefi's own speed: a few synchronized teeth in (it takes the travel between
       two decoded events) */
    eng_run(&X, 0, 0, 400);
    off_first = X.first_tooth;
    CHECK(off_first > 0);
    EQ(X.up_edges, 0);
    EQ(X.coils_up, 0);
    EQ(X.coils_run, 15);                    /* all four coils, coil on plug */
    NEAR((long)ce_trig_rpm(&X.e.trig), 300, 3);

    /* faster spin-up: a speed, and a position, at the first synchronized tooth already
       (the tooth times before the sync give the 90 degrees) */
    eng_run(&X, 1, 0, 400);
    on_first = X.first_tooth;
    CHECK(on_first > 0);
    CHECK(on_first < off_first);             /* earlier than cefi's own speed (a few teeth) */
    CHECK(X.first_event >= on_first);
    CHECK(X.up_at_first);                    /* the first events come while spinning up */
    CHECK(X.up_edges > 0);
    /* wasted spark: two coils (the pairs), then all four once the spin-up is over */
    CHECK(X.coils_up != 0u && X.coils_up != 15u);
    EQ(X.coils_run, 15);
    NEAR((long)ce_trig_rpm(&X.e.trig), 300, 3);
    t_mix_u32((p_u32)off_first);
    t_mix_u32((p_u32)on_first);
    t_mix_u32((p_u32)X.up_edges);
    t_mix_u32(X.coils_up);
    t_mix_u32(X.coils_run);

    /* alwaysInstantRpm: the speed is the instant rpm throughout */
    eng_run(&X, 0, 1, 400);
    NEAR((long)ce_trig_rpm(&X.e.trig), 300, 3);
    NEAR((long)ce_f2i_round(ce_trigrf_instant_rpm(&X.e.trig)), 300, 3);
    EQ(X.e.trig.sync, CE_SYNC_FULL);
    t_mix_u32((p_u32)X.first_event);
}

void test_irpm(void)
{
    engine_spin_up();
    single_tooth();
    range_per_cycle();
    rotate();
    spin_up_60_2();
    spin_up_half_moon();
    rpm_startup();
}
