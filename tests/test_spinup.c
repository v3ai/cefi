/* test_spinup.c - faster engine spin-up and alwaysInstantRpm (ce_spinup.c, ce_irpm.c, ce_trigrf.c).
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
#include "ce_spinup.h"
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
    ce_spinup_cfg ik;
    int r;

    ce_tsk_defaults(&k);
    k.two_stroke = (p_u8)two_stroke;
    k.allow_no_sync = 1;                    /* rusEFI runs the 4-0 wheel of rangePerCycle */
    ce_spinup_defaults(&ik);
    ik.faster_spinup = (p_u8)fast;
    ik.always_instant = (p_u8)always;
    memset(d, 0, sizeof(*d));
    d->now = 1000000UL;
    ce_trig_init(&d->t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    r = ce_trig_rusefi_tsk(&d->t, type, on_cam, total, skipped, &k);
    ce_trigrf_spinup_cfg(&d->t, &ik);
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

/* the in-place rotation against a reference one (out[(i + off) mod size] = in[i], with a
   copy) for every size 1..70 and 560 (a full cycle) and every shift from -size-2 to
   size+2 (0, 1, size-1, size and beyond), tole and ival, the rest of the array untouched */
static void rotate_ref(void)
{
    static ce_irpm s;
    static p_u32 want[CE_IRPM_EVENTS];
    static float wantf[CE_IRPM_EVENTS];
    int size, off, i, m, bad = 0;
    p_u32 h = 0u;

    for (m = 1; m <= 71; m++) {
        size = m <= 70 ? m : CE_IRPM_EVENTS;
        for (off = -size - 2; off <= size + 2; off++) {
            int o = off % size;

            if (o < 0)
                o += size;
            for (i = 0; i < CE_IRPM_EVENTS; i++) {
                s.tole[i] = (p_u32)(1000 + i);
                s.ival[i] = (float)(i + 1);
                want[i] = s.tole[i];
                wantf[i] = s.ival[i];
            }
            for (i = 0; i < size; i++) {
                want[(i + o) % size] = s.tole[i];
                wantf[(i + o) % size] = s.ival[i];
            }
            ce_irpm_offset_indices(&s, size, off);
            for (i = 0; i < CE_IRPM_EVENTS; i++)
                if (s.tole[i] != want[i] || ce_f2i(s.ival[i]) != ce_f2i(wantf[i]))
                    bad++;
            h = h * 31u + s.tole[size - 1] + s.tole[0];
        }
    }
    EQ(bad, 0);
    t_mix_u32(h);
}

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
            s.tole[i] = (p_u32)(i + 1);
        s.tole[5] = 99u;                       /* beyond the cycle: untouched */
        ce_irpm_offset_indices(&s, 5, off[c]);
        for (i = 0; i < 5; i++)
            EQ(s.tole[i], want[c][i]);
        EQ(s.tole[5], 99);
    }
    s.tole[0] = 42u;
    ce_irpm_offset_indices(&s, 1, 10);              /* size 1: nothing */
    EQ(s.tole[0], 42);
    ce_irpm_offset_indices(&s, 0, 1);               /* empty: no crash */
    t_mix_u32(s.tole[0]);
    rotate_ref();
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
   fired. The test's injection events are the engine's (engine level below). */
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
    p_u32 up_on[4];              /* the first on time of each coil while spinning up (0 = none) */
    int up_edges;                /* edges played while spinning up */
    p_u32 inj_on[4];             /* the open time of each injector's pulse in progress */
    p_u32 inj_up[4][2];          /* the first two open times of each injector while spinning up */
    int inj_up_n[4];
    p_u32 inj_run[4][2];         /* ... and after it */
    int inj_run_n[4];
    int inj_bad_pw;              /* pulses while spinning up that are not crank_us + dead_us */
    int inj_pw_n;                /* pulses checked */
    int first_cranking;          /* the targets at the tooth that gave the first speed */
    p_s32 first_adv;
    p_u32 first_dwell;
    int tach_up;                 /* tach pulses started while spinning up */
    int spark_up;                /* sparks (coil off) while spinning up, one per pair */
    unsigned spark_seen;         /* coil-on actions without a matching off yet */
} esim;

static esim X;
static int eng_crank_rpm;              /* eng_run: the cranking rpm limit, 0 = the default */
static int eng_tach;                   /* eng_run: tach output on */
static int eng_no_cam;                 /* eng_run: the 60-2 on the crank (trig_rf_cam = 0) */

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
    int npat, i, j, n = 0;
    p_u32 us_cycle = 400000UL, t0 = 1020000UL, te, tq;
    ce_act a;

    memset(s, 0, sizeof(*s));
    ce_cfg_defaults(&s->c);
    s->c.tach_on = (p_u8)eng_tach;
    if (eng_crank_rpm)
        s->c.crank_rpm = (p_u16)eng_crank_rpm;
    s->c.trigger_type = CE_TRIG_RUSEFI;
    s->c.trig_rusefi = CE_TT_TOOTHED_WHEEL_60_2;
    s->c.trig_rf_cam = (p_u8)!eng_no_cam;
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
    CHECK(CE_B(&s->c, isFasterEngineSpinUpEnabled));       /* rusEFI's setDefaultCranking */
    CHECK(!CE_B(&s->c, alwaysInstantRpm));
    CE_SETB(&s->c, isFasterEngineSpinUpEnabled, fast);
    CE_SETB(&s->c, alwaysInstantRpm, always);
    ce_engine_init(&s->e, &s->c);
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
            if (CE_IS_INJ(a.out)) {
                int ij = a.out;

                if (a.on) {
                    int *nn = ce_trigrf_spinning_up(&s->e.trig) ? &s->inj_up_n[ij] : &s->inj_run_n[ij];

                    if (*nn < 2)
                        (ce_trigrf_spinning_up(&s->e.trig) ? s->inj_up[ij] : s->inj_run[ij])[(*nn)++] = tq;
                    s->inj_on[ij] = tq;
                } else if (s->inj_on[ij] != 0u) {
                    if (ce_trigrf_spinning_up(&s->e.trig)) {
                        /* the very first squirt too: scheduled at the first synchronized tooth,
                           before the slow loop has seen a speed, it is a cranking one already */
                        s->inj_pw_n++;
                        if (tq - s->inj_on[ij] != s->e.cur.crank_us + s->e.cur.dead_us)
                            s->inj_bad_pw++;
                    }
                    s->inj_on[ij] = 0u;
                }
            }
            if (a.out == CE_OUT_TACH && a.on && ce_trigrf_spinning_up(&s->e.trig))
                s->tach_up++;
            if (CE_IS_IGN(a.out) && !a.on && ce_trigrf_spinning_up(&s->e.trig))
                s->spark_up++;
            if (a.on && CE_IS_IGN(a.out)) {
                if (ce_trigrf_spinning_up(&s->e.trig)) {
                    s->coils_up |= 1u << (a.out - CE_OUT_IGN1);
                    if (s->up_on[a.out - CE_OUT_IGN1] == 0u)
                        s->up_on[a.out - CE_OUT_IGN1] = tq;
                }
                else
                    s->coils_run |= 1u << (a.out - CE_OUT_IGN1);
            }
        }
        if (ce_engine_edge(&s->e, s->pat[j].ch, s->pat[j].lvl, te) == CE_TRIG_TOOTH && s->first_tooth < 0)
            s->first_tooth = i;
        if (ce_trigrf_spinning_up(&s->e.trig))
            s->up_edges++;
        if (i == s->first_tooth) {
            /* rusEFI isCranking() from the moment the rpm is known, with the cranking advance and
               dwell, whatever the slow loop worked out at rest */
            s->first_cranking = s->e.cur.cranking;
            s->first_adv = s->e.cur.adv;
            s->first_dwell = s->e.cur.dwell_us;
        }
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
    EQ(X.first_cranking, 1);                /* the first speed is a cranking one here too */
    EQ(X.first_adv, (p_s32)X.c.crank_advance * 10L);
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
    EQ(X.first_cranking, 1);
    EQ(X.first_adv, (p_s32)X.c.crank_advance * 10L);
    EQ(X.first_dwell, X.c.crank_dwell);
    CHECK((p_s32)X.first_dwell != ce_interp1(X.c.dwell_bins, X.c.dwell, 8, 140L));  /* not the running one */
    /* two-wire wasted spark (rusEFI's isTwoWireWasted for individual coils): every coil
       fires while spinning up, the pairs n/2 apart in the firing order together (firing
       order 1 3 4 2: coils 1+4 and 3+2), then coil on plug once the spin-up is over */
    EQ(X.coils_up, 15);
    CHECK(X.up_on[0] != 0u && X.up_on[0] == X.up_on[3]);
    CHECK(X.up_on[2] != 0u && X.up_on[1] == X.up_on[2]);
    EQ(X.coils_run, 15);
    NEAR((long)ce_trig_rpm(&X.e.trig), 300, 3);
    /* injection while spinning up (testFasterEngineSpinningUp: simultaneous/batch injection
       while spinning up, sequential once running): the cranking pulse is crank_us + dead_us,
       the injectors fire in pairs (here 1+4 and 3+2, 100 ms = 180 degrees apart) once per
       turn, and while cranking the pulse stays crank_us + dead_us after the spin-up too */
    CHECK(X.inj_pw_n >= 4);
    EQ(X.inj_bad_pw, 0);
    EQ(X.inj_up_n[0], 2);
    EQ(X.inj_up[0][1], X.inj_up[3][1]);
    EQ(X.inj_up[1][1], X.inj_up[2][1]);
    CHECK(X.inj_up[0][1] != X.inj_up[1][1]);
    EQ(X.inj_run_n[0], 2);
    NEAR((long)(X.inj_run[0][1] - X.inj_run[0][0]), 200000L, 3000);   /* batch: once per turn */
    t_mix_u32(X.inj_up[0][1] - X.inj_up[1][1]);
    t_mix_u32((p_u32)X.inj_pw_n);

    /* running (cranking rpm below 300): the spin-up ends, injection turns sequential, one
       injector per 180 degrees and each once per cycle. While spinning up the engine is cranking
       at any speed (isCranking: SPINNING_UP with rpm > 0), so the squirts are cranking ones */
    eng_crank_rpm = 200;
    eng_run(&X, 1, 0, 400);
    EQ(X.first_cranking, 1);
    CHECK(X.inj_pw_n >= 4);
    EQ(X.inj_bad_pw, 0);
    EQ(X.e.cur.cranking, 0);
    CHECK(X.e.run_ms != 0u);
    eng_crank_rpm = 0;
    CHECK(X.inj_run_n[0] == 2 && X.inj_run_n[1] == 2);
    NEAR((long)(X.inj_run[0][1] - X.inj_run[0][0]), 400000L, 3000);   /* sequential: once per cycle */
    NEAR((long)(X.inj_run[1][1] - X.inj_run[1][0]), 400000L, 3000);
    NEAR((long)(X.inj_run[0][0] - X.inj_run[1][0]), 100000L, 3000);   /* firing order 1 3 4 2 */
    NEAR((long)(X.inj_run[2][0] - X.inj_run[0][0]), 100000L, 3000);
    NEAR((long)(X.inj_run[3][0] - X.inj_run[2][0]), 100000L, 3000);
    t_mix_u32(X.inj_run[0][1] - X.inj_run[0][0]);

    /* the tachometer: one pulse per spark (a two-wire pair is one spark) while spinning up */
    eng_tach = 1;
    eng_run(&X, 1, 0, 400);
    eng_tach = 0;
    CHECK(X.spark_up >= 4);
    EQ(X.tach_up * 2, X.spark_up);
    t_mix_u32((p_u32)X.tach_up);
    eng_run(&X, 1, 0, 400);
    t_mix_u32((p_u32)off_first);
    t_mix_u32((p_u32)on_first);
    t_mix_u32((p_u32)X.up_edges);
    t_mix_u32(X.coils_up);
    t_mix_u32(X.up_on[3] - X.up_on[0]);
    t_mix_u32(X.coils_run);

    /* the same on a crank-speed 60-2 without a cam: the phase stays unknown while spinning
       up, rusEFI still fires both coils of each pair (the unknown-phase one-wire fallback
       must not take over), and goes on doing so after it: getCurrentIgnitionMode is wasted
       spark as long as the engine phase is not known, and individual coils are two-wire */
    eng_no_cam = 1;
    eng_run(&X, 1, 0, 400);
    CHECK(X.up_edges > 0);
    EQ(X.coils_up, 15);
    CHECK(X.up_on[0] != 0u && X.up_on[0] == X.up_on[3]);
    CHECK(X.up_on[2] != 0u && X.up_on[1] == X.up_on[2]);
    EQ(X.coils_run, 15);
    t_mix_u32(X.coils_up);
    t_mix_u32(X.up_on[3] - X.up_on[0]);
    eng_run(&X, 0, 0, 400);                 /* off: no spin-up, the same wasted spark */
    EQ(X.up_edges, 0);
    EQ(X.coils_up, 0);
    EQ(X.coils_run, 15);
    eng_no_cam = 0;

    /* alwaysInstantRpm: the speed is the instant rpm throughout */
    eng_run(&X, 0, 1, 400);
    NEAR((long)ce_trig_rpm(&X.e.trig), 300, 3);
    NEAR((long)ce_f2i_round(ce_trigrf_instant_rpm(&X.e.trig)), 300, 3);
    EQ(X.e.trig.sync, CE_SYNC_FULL);
    t_mix_u32((p_u32)X.first_event);
}

/* the tune's two bits are live: the slow loop hands them to the trigger interrupt; the channels */
static void tune_live(void)
{
    unsigned char och[CE_OCH_SIZE];

    eng_run(&X, 1, 0, 400);
    EQ(X.e.trig.rf.ik.faster_spinup, 1);
    EQ(X.e.trig.rf.ik.always_instant, 0);
    CE_SETB(&X.c, isFasterEngineSpinUpEnabled, 0);
    CE_SETB(&X.c, alwaysInstantRpm, 1);
    ce_engine_slow(&X.e, (p_u32)((X.ms_us - 1000000UL) / 1000u), X.ms_us, X.adc);
    EQ(X.e.trig.rf.ik.faster_spinup, 0);
    EQ(X.e.trig.rf.ik.always_instant, 1);
    ce_engine_och(&X.e, och);
    NEAR((long)och[496] + 256L * och[497], 300, 3);       /* instantRpm */
    EQ(och[511], 0);                                      /* spinningUp */
    X.e.trig.rf.sp.up = 1;
    ce_engine_och(&X.e, och);
    EQ(och[511], 1);
}

/* engine.rpmAccelerationStaysZeroWithAlwaysInstantRpm, the rpm part (cefi has no rpm
   acceleration channel): TEST_ENGINE, alwaysInstantRpm, a half moon: smartFireTriggerEvents2
   (3, 40 ms), then (2, 80 ms), through the engine path (ce_trigrf_edge -> rev_us) */
static void always_instant_engine(void)
{
    EQ(start(&D, CE_TT_HALF_MOON, 1, 0, 0, 0, 0, 1), 0);
    fire2(&D, 3, 40000UL);
    EQ(D.t.errors, 0);
    NEAR(ce_trig_rpm(&D.t), 1500, 1);
    t_mix_u32(ce_trig_rpm(&D.t));
    /* slow down */
    fire2(&D, 2, 80000UL);
    EQ(D.t.errors, 0);
    NEAR(ce_trig_rpm(&D.t), 750, 1);
    t_mix_u32(ce_trig_rpm(&D.t));
}

/* rusEFI enters SPINNING_UP only if isStopped() && !isSpinning. Turning the setting on
   while the engine runs (live) must not put a running engine into spinning up: a 60-2 on
   the crank at 500 rpm (2 ms a tooth), running on cefi's own speed, then the setting on */
static void enable_while_running(void)
{
    ce_spinup_cfg ik;
    int rev, i, edges = 0;
    int up_seen = 0;

    EQ(start(&D, CE_TT_TOOTHED_WHEEL, 0, 60, 2, 0, 0, 0), 0);
    for (rev = 0; rev < 6; rev++) {
        for (i = 0; i < 58; i++) {
            fire2(&D, 1, 1000UL);
            edges += rev >= 3;
        }
        D.now += 4000UL;                    /* the gap: two missing teeth */
        if (rev == 2) {                     /* between revolutions, no extra tooth */
            CHECK(ce_trig_rpm(&D.t) != 0);
            ce_spinup_defaults(&ik);
            ik.faster_spinup = 1;           /* live */
            ce_trigrf_spinup_cfg(&D.t, &ik);
        }
        if (ce_trigrf_spinning_up(&D.t))
            up_seen = 1;
    }
    EQ(D.t.errors, 0);                      /* a clean running engine, not the error path */
    /* whole cycles of edges with the setting on, spinning up never started */
    CHECK(edges > 0);
    EQ(up_seen, 0);
    NEAR(ce_trig_rpm(&D.t), 500, 5);
    t_mix_u32(ce_trig_rpm(&D.t));
}

/* the setting off while spinning up: cefi's own speed at the next event */
static void disable_while_up(void)
{
    ce_spinup_cfg ik;

    spin_60_2(0u, 1);
    CHECK(ce_trigrf_spinning_up(&D.t));
    ce_spinup_defaults(&ik);
    ce_trigrf_spinup_cfg(&D.t, &ik);
    fire(&D, 1, 1000UL);
    CHECK(!ce_trigrf_spinning_up(&D.t));
}

/* test_hd_cranking2's assert: after a phase sync that moves the event indices the instant
   rpm is not reset (offsetIndices rotates it) and the engine is still SPINNING_UP. rusEFI
   plays a Harley CSV (EngineCsvReader, not available here); the same thing on a half moon
   on the crank (4 events per 720 degrees, 180 degrees apart): the first rise (index 0) is
   stamped, the phase sync moves the indices by 2 (sync counter + 1, two events per crank
   turn) so that stamp must rotate to index 2, and the next rise (index 3, 200 ms later,
   180 degrees on) finds it there: 60 / (2 * 0.2 s) = 150 rpm. Without the rotation the
   stamp at index 2 is missing and nothing is measured. */
static void sync_while_up(void)
{
    float shift;

    EQ(start(&D, CE_TT_HALF_MOON, 0, 0, 0, 0, 1, 0), 0);
    D.t.rf.cam.needs_disamb = 1;
    D.t.rf.cam.expect_disamb = 1;
    D.t.rf.cam.has_phase = 0;
    rise(&D, 1000000UL);
    CHECK(ce_trigrf_spinning_up(&D.t));
    EQ(D.t.rf.irpm.tole[0], D.now);
    EQ(D.t.rf.irpm.tole[2], 0UL);
    EQ(ce_trig_rpm(&D.t), 0);
    shift = ce_tcam_sync_phase(&D.t.rf.cam, 2, 1);
    NEAR(ce_f2i_round(shift), 360, 1);
    EQ(D.t.rf.cam.index_offset, 2);
    t_mix_u32((p_u32)ce_f2i_round(shift));
    /* the next crank edge applies the rotation (ce_irpm_offset_indices) */
    rise(&D, 200000UL);
    EQ(D.t.rf.cam.index_offset, 0);
    EQ(D.t.idx, 3);
    EQ(D.t.rf.irpm.tole[0], 0UL);          /* moved away from index 0 */
    EQ(D.t.rf.irpm.tole[2], D.now - 200000UL);
    EQ(D.t.rf.irpm.tole[3], D.now);
    NEAR(ce_f2i_round(ce_trigrf_instant_rpm(&D.t)), 150, 1);
    EQ(ce_trig_rpm(&D.t), 150);
    CHECK(ce_trigrf_spinning_up(&D.t));
    t_mix_u32(ce_trig_rpm(&D.t));
}

void test_spinup(void)
{
    engine_spin_up();
    tune_live();
    always_instant_engine();
    enable_while_running();
    disable_while_up();
    sync_while_up();
    single_tooth();
    range_per_cycle();
    rotate();
    spin_up_60_2();
    spin_up_half_moon();
    rpm_startup();
}
