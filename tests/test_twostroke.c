/* test_twostroke.c - two-stroke trigger shapes, shapes without a TDC / sync tooth and the
 * crank-speed multipliers (ce_trigrf.c, ce_engine.c).
 *
 * Translated from rusEFI unit_tests/tests/trigger/test_2_stroke.cpp (the three rpm
 * cases and the 30 degree offset case), test_rpm_multiplier.cpp and
 * test_symmetrical_crank.cpp at 4185dc5, (C) rusEFI contributors, GPL v3: the same
 * signals at the same times, rusEFI's expected numbers (all of them were also produced by
 * rusEFI's own test binary, see the report of the port). rusEFI's EngineTestHelper
 * fires rises and falls on the primary input; here they go through ce_trig_edge.
 * The engine runs (a single cylinder two-stroke, two cylinders, a shape with no sync
 * tooth) are cefi's own: the signals are the library's edges (ce_trigrf_edges) and every
 * spark and squirt is checked against the angle the tune asks for. */
#include <string.h>
#include "t.h"
#include "ce_engine.h"
#include "ce_cyl.h"
#include "ce_trigrf.h"
#include "ce_tt.h"
#include "ce_fmath.h"
#include "ce_temu.h"
#include "ce_can.h"

/* ---------------------------------------------------------------- decoder level */

typedef struct dec {
    ce_trig t;
    p_u32 now;
} dec;

static ce_trigchk_scratch chk_scr;   /* ce_trigrf_check builds in a scratch (the firmware lends the big buffer) */
static dec D;

static int dec_start(dec *d, int type, int on_cam, int total, int skipped, int two_stroke,
                     p_s32 offset)
{
    ce_tsk_cfg k;

    ce_tsk_defaults(&k);
    k.two_stroke = (p_u8)two_stroke;
    memset(d, 0, sizeof(*d));
    d->now = 1000000UL;
    ce_trig_init(&d->t, CE_TRIG_RUSEFI, offset, 0, 0, 0);
    return ce_trig_rusefi_tsk(&d->t, type, on_cam, total, skipped, &k);
}

/* rusEFI: fireRise / fireFall / smartFire*: time moves, then the edge */
static int fire(dec *d, int level, p_u32 delay_us)
{
    d->now += delay_us;
    return ce_trig_edge(&d->t, 0, level, d->now);
}

/* rusEFI: fireTriggerEvents2(count, durationMs) */
static void fire2(dec *d, int count, p_u32 delay_us)
{
    int i;

    for (i = 0; i < count; i++) {
        (void)fire(d, 1, delay_us);
        (void)fire(d, 0, delay_us);
    }
}

/* test_rpm_multiplier.cpp: runRpmTest */
static void rpm_case(int two_stroke, int on_cam, long expected, const char *what)
{
    EQ(dec_start(&D, CE_TT_HALF_MOON, on_cam, 0, 0, two_stroke, 0), 0);
    fire2(&D, 200, 40000UL);
    if ((long)ce_trig_rpm(&D.t) != expected)
        printf("  %s: rpm %ld, rusEFI %ld\n", what, (long)ce_trig_rpm(&D.t), expected);
    EQ(ce_trig_rpm(&D.t), expected);
    EQ(D.t.rf.s.mode, two_stroke ? CE_OM_TWO_STROKE : on_cam ? CE_OM_CAM : CE_OM_CRANK);
    EQ(D.t.rf.cyc, two_stroke ? CE_REV : CE_CYCLE);
    t_mix_u32(ce_trig_rpm(&D.t));
}

static void rpm_multiplier(void)
{
    rpm_case(0, 1, 1500L, "testRpmOfCamSensor");
    rpm_case(1, 0, 750L, "testRpmOfTwoStroke");
    rpm_case(0, 0, 750L, "testRpmOfCrankOnly");
}

/* test_2_stroke.cpp */
static void two_stroke_rpm(void)
{
    /* twoStrokeSingleToothAsSkippedWheel: TT_TOOTHED_WHEEL, 1 tooth, 0 skipped */
    EQ(dec_start(&D, CE_TT_TOOTHED_WHEEL, 0, 1, 0, 1, 0), 0);
    fire2(&D, 20, 40000UL);
    EQ(ce_trig_rpm(&D.t), 750);
    EQ(D.t.sync, CE_SYNC_FULL);                  /* one turn is the whole cycle */
    EQ(D.t.period, CE_REV);
    t_mix_u32(ce_trig_rpm(&D.t));

    /* twoStrokeSingleToothTrigger: TT_HALF_MOON */
    EQ(dec_start(&D, CE_TT_HALF_MOON, 0, 0, 0, 1, 0), 0);
    fire2(&D, 20, 40000UL);
    EQ(ce_trig_rpm(&D.t), 750);
    t_mix_u32(ce_trig_rpm(&D.t));

    /* twoStrokeSingleToothWith72DegOffset (globalTriggerAngleOffset 72 is cefi's
       trigger_offset -72 deg: the sign is reversed) */
    EQ(dec_start(&D, CE_TT_TOOTHED_WHEEL, 0, 1, 0, 1, -7200L), 0);
    fire2(&D, 20, 40000UL);
    EQ(ce_trig_rpm(&D.t), 750);
    t_mix_u32(ce_trig_rpm(&D.t));
}

/* test_symmetrical_crank.cpp: the Miata NB2 crank, 4 identical halves per cycle */
static void postfour(dec *d)
{
    /* rusEFI: fireFall(mult * 394) with mult = 0.02f: static_cast<int>(MS2US(7.88f)) is
       7879 us (the float product is 7.87999...), likewise 320, 5879 and 320 */
    (void)fire(d, 0, 7879UL);
    (void)fire(d, 1, 320UL);
    (void)fire(d, 0, 5879UL);
    (void)fire(d, 1, 320UL);
}

static void symmetrical(void)
{
    const ce_trigrf *r;
    int i;
    /* rusEFI: EXPECT_FINDANGLE(angle, idx): findAngleIndex(...) & 0xFFFFFFFE == idx */
    static const float ang[8] = { 5.0f, 115.0f, 185.0f, 295.0f, 365.0f, 475.0f, 545.0f, 655.0f };
    static const int idx[8] = { 0, 2, 4, 6, 8, 10, 12, 14 };

    EQ(dec_start(&D, CE_TT_MIATA_VVT, 0, 0, 0, 0, 0), 0);
    r = &D.t.rf;
    EQ(r->s.mode, CE_OM_SYM_CRANK);
    EQ(r->div, 4);
    for (i = 0; i < 8; i++) {
        int got = ce_tw_find_angle_index(&r->s, &r->fa, ang[i]);
        if ((got & ~1) != idx[i])
            printf("  findAngleIndex(%d) = %d, rusEFI %d\n", (int)ang[i], got, idx[i]);
        EQ(got & ~1, idx[i]);
        t_mix_u32((p_u32)got);
    }

    /* testSymmetricalCrank: no rpm until the shape is synchronised, and none of the
       positions is given before the cam names the engine phase (noFiringUntilVvtSync) */
    EQ(dec_start(&D, CE_TT_MIATA_VVT, 0, 0, 0, 0, 0), 0);
    EQ(ce_trig_rpm(&D.t), 0);
    postfour(&D);
    EQ(ce_trig_rpm(&D.t), 0);
    (void)fire(&D, 0, 7879UL);
    (void)fire(&D, 1, 320UL);
    (void)fire(&D, 0, 5879UL);
    CHECK(!D.t.rf.d.synced);
    (void)fire(&D, 1, 320UL);
    CHECK(D.t.rf.d.synced);
    EQ(ce_trig_rpm(&D.t), 0);
    EQ(D.t.sync, CE_SYNC_NONE);
    postfour(&D);
    if (ce_trig_rpm(&D.t) != 2084u)
        printf("  NB2 rpm %lu, rusEFI 2084 (alwaysInstantRpm)\n", (unsigned long)ce_trig_rpm(&D.t));
    t_mix_u32(ce_trig_rpm(&D.t));
    EQ(ce_trig_rpm(&D.t), 2084);
    postfour(&D);
    EQ(ce_trig_rpm(&D.t), 2084);
    postfour(&D);
    EQ(ce_trig_rpm(&D.t), 2084);
    EQ(D.t.sync, CE_SYNC_NONE);
}

/* ---------------------------------------------------------------- engine level */

#define MAXPAT (2 * CE_TW_MAX_PHASE + 64)
#define MAXLOG 4000

typedef struct sim {
    ce_cfg c;
    ce_engine e;
    ce_cyl_cfg y;                        /* the per-cylinder view of the tune, as the firmware always sets it */
    ce_stim_edge pat[MAXPAT];
    int npat, pi;
    p_s32 cyc, ang0;                     /* engine cycle; the engine angle at t0 */
    p_u32 t0, us_cycle, now, next_slow, cycles;
    int n, on[CE_NOUT], bad_order;
    p_u32 lt[MAXLOG];
    p_s32 la[MAXLOG];
    unsigned char lo[MAXLOG], lon[MAXLOG];
    p_u16 adc[CE_NAN];
    int bad_angle, good_angle;
    int first;                           /* pattern index the run starts at */
    p_s32 shift;                         /* the decoder's position is this much behind the real one */
} sim;

static sim S;

static p_u16 counts(p_s32 mv, p_s32 div)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)div);
}

static void set_order(ce_cfg *c, int n, const char *order)
{
    int k;

    c->cylinders = (p_u8)n;
    memset(c->firing_order, 0, sizeof(c->firing_order));
    for (k = 0; k < n; k++)
        c->firing_order[k] = (p_u8)(order[k] - '0');
}

static void sim_init(sim *s, int type, int on_cam, p_s32 off, int cyl, const char *order)
{
    memset(s, 0, sizeof(*s));
    ce_cfg_defaults(&s->c);
    s->c.trigger_type = CE_TRIG_RUSEFI;
    s->c.trig_rusefi = (p_u8)type;
    s->c.trig_rf_cam = (p_u8)on_cam;
    s->c.trigger_offset = (p_s16)(off / 10);
    s->c.ase_time = 0;
    set_order(&s->c, cyl, order);
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    s->now = 1000000UL;
    s->next_slow = s->now;
    s->adc[CE_AN_VBAT] = counts(14000, 5853);
    s->adc[CE_AN_VIGN] = counts(14000, 5853);
    s->adc[CE_AN_MAP] = counts(457, 1560);
    s->adc[CE_AN_CLT] = counts(523, 1560);
    s->adc[CE_AN_IAT] = counts(2198, 1560);
    s->adc[CE_AN_TPS] = counts(500, 1560);
}

/* the engine at `rpm`: the pattern's edge `first` comes at t0 + 20 ms; the engine angle
   of that edge is its pattern angle */
static int sim_start(sim *s, const ce_tsk_cfg *k, int first, p_u32 rpm)
{
    const char *why = ce_cfg_check_tsk(&s->c, k);

    if (why) {
        printf("  tune refused: %s\n", why);
        CHECK(0);
        return 0;
    }
    ce_engine_init_tsk(&s->e, &s->c, k);
    ce_cyl_view(&s->y, &s->c);
    s->e.cyl = &s->y;
    s->cyc = s->e.trig.rf.cyc;
    s->npat = ce_trigrf_edges(&s->e.trig, s->c.trigger_offset * 10L, s->pat, MAXPAT);
    CHECK(s->npat > 0);
    if (s->npat <= first)
        return 0;
    s->first = first;
    s->pi = first;
    /* cycles are 120e6 / rpm us on a four-stroke, 60e6 / rpm on a two-stroke */
    s->us_cycle = ce_udiv_round((p_u64)(s->cyc == CE_CYCLE ? 120000000UL : 60000000UL), (p_u64)rpm);
    s->t0 = s->now + 20000u;
    s->ang0 = s->pat[first].ang;
    s->cycles = 0;
    return 1;
}

static p_s32 angle_at(const sim *s, p_u32 t)
{
    p_s32 d = (p_s32)ce_udiv_round((p_u64)ce_time_since(t, s->t0) * (p_u64)s->cyc,
                                   (p_u64)s->us_cycle);
    return ce_wrap(s->ang0 + d, s->cyc);
}

static void do_action(sim *s, const ce_act *a)
{
    int o = a->out;

    if (s->on[o] && a->on)
        s->bad_order++;
    if (s->on[o] != (int)a->on && s->n < MAXLOG) {
        s->lt[s->n] = a->t;
        s->la[s->n] = angle_at(s, a->t);
        s->lo[s->n] = (unsigned char)o;
        s->lon[s->n] = a->on;
        s->n++;
        t_mix_u32(a->t);
        t_mix_u32((p_u32)o * 2u + a->on);
    }
    s->on[o] = a->on;
}

static void advance(sim *s, p_u32 until)
{
    ce_act a;
    p_u32 tq;

    for (;;) {
        p_bool hq = ce_q_next(&s->e.q, &tq);

        if (hq && !ce_time_before(until, tq) && !ce_time_before(s->next_slow, tq)) {
            ce_q_pop_due(&s->e.q, tq, &a);
            do_action(s, &a);
        } else if (!ce_time_before(until, s->next_slow)) {
            s->now = s->next_slow;
            ce_engine_slow(&s->e, (p_u32)((s->now - 1000000UL) / 1000u), s->now, s->adc);
            ce_engine_publish(&s->e, s->now);
            (void)ce_engine_stall(&s->e, s->now);
            s->next_slow += 1000u;
        } else {
            break;
        }
    }
}

/* play `edges` pattern edges */
static void play(sim *s, int edges)
{
    int i;
    p_u32 te;
    const ce_trig *t = &s->e.trig;
    p_s32 d;

    for (i = 0; i < edges; i++) {
        /* edge k of the run: its angle from the first one */
        p_s32 ang = s->pat[s->pi].ang;
        p_u64 da = (p_u64)((p_s32)s->cycles * s->cyc + ang - s->ang0);

        te = s->t0 + (p_u32)ce_udiv_round(da * (p_u64)s->us_cycle, (p_u64)s->cyc);
        advance(s, te);
        s->now = te;
        if (ce_engine_edge(&s->e, s->pat[s->pi].ch, s->pat[s->pi].lvl, te) == CE_TRIG_TOOTH) {
            d = ce_wrap(t->angle - angle_at(s, te) + s->shift + t->period / 2, t->period) -
                t->period / 2;
            if (d < 0)
                d = -d;
            if (d > 30)
                s->bad_angle++;
            else
                s->good_angle++;
        }
        if (++s->pi == s->npat) {
            s->pi = 0;
            s->cycles++;
        }
    }
}

/* the cylinder's TDC on the engine cycle: its place in the firing order spread over the cycle (rusEFI getAngleOffset takes
   getEngineCycle(operationMode), 360 degrees on a two-stroke) plus its timing offset */
static p_s32 want_tdc(const ce_cfg *c, int k, p_s32 cyc)
{
    int i;
    ce_cyl_cfg v;

    ce_cyl_view(&v, c);
    for (i = 0; i < c->cylinders; i++)
        if (c->firing_order[i] == k + 1)
            return ce_wrap((p_s32)i * cyc / (p_s32)c->cylinders + ce_f2i_round(v.timing_offset[k] * 100.0f), cyc);
    return -1;
}

/* every spark and squirt logged: the coil ends dwell at tdc - advance and the injector ends
   inj_end before TDC, once per cycle each; returns the number of sparks */
static int analyze(sim *s, p_s32 shift, const char *what)
{
    const ce_targets *g = &s->e.cur;
    int i, fires = 0, squirts = 0, bad = 0, j;
    p_s32 tdc, want, got, d;

    for (i = 0; i < s->n; i++) {
        int o = s->lo[i];

        if (s->lon[i] || !(CE_IS_INJ(o) || CE_IS_IGN(o)))
            continue;
        for (j = i - 1; j >= 0 && !(s->lo[j] == o && s->lon[j]); j--)
            ;
        if (j < 0)
            continue;
        if (CE_IS_IGN(o)) {
            want = ce_wrap(want_tdc(&s->c, o - CE_OUT_IGN1, s->cyc) - g->adv + shift, s->cyc);
            fires++;
        } else {
            tdc = want_tdc(&s->c, o, s->cyc);
            want = ce_wrap(tdc - g->inj_end + shift, s->cyc);
            d = (p_s32)ce_time_since(s->lt[i], s->lt[j]) - (p_s32)s->e.squirt_us;
            if (d > 1 || d < -1) {
                if (!bad)
                    printf("  %s: INJ%d %ld us, want %ld\n", what, o + 1,
                           (long)ce_time_since(s->lt[i], s->lt[j]), (long)s->e.squirt_us);
                bad++;
            }
            squirts++;
        }
        got = ce_wrap(s->la[i], s->cyc);
        d = ce_wrap(got - want + s->cyc / 2, s->cyc) - s->cyc / 2;
        if (CE_IS_IGN(o) && s->c.ign_mode == CE_IGN_TWO && s->c.cylinders == 4) {
            /* two coils on four cylinders: a coil serves the cylinders 180 degrees apart */
            p_s32 d2 = ce_wrap(got - want, s->cyc) - s->cyc / 2;

            if (d2 <= 15 && d2 >= -15)
                d = d2;
        }
        if (d > 15 || d < -15) {
            if (!bad)
                printf("  %s: out %d at %ld cdeg, want %ld\n", what, o, (long)got, (long)want);
            bad++;
        }
    }
    if (fires < 9 || squirts < 9 || bad || s->bad_order)
        printf("  %s: %d sparks, %d squirts, %d wrong, %d out of order\n", what, fires, squirts,
               bad, s->bad_order);
    CHECK(fires >= 9);
    CHECK(squirts >= 9);
    EQ(bad, 0);
    EQ(s->bad_order, 0);
    return fires;
}

/* the engine at `rpm` on the library's own edges: ramp-free, the edges are exact */
static void steady(sim *s, p_u32 rpm, const char *what)
{
    int per = s->npat;

    play(s, per * 8);                      /* sync, speed, targets */
    s->n = 0;
    s->bad_angle = 0;
    s->good_angle = 0;
    play(s, per * 12);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    if (s->cyc == CE_REV)
        EQ(s->e.trig.period, CE_REV);
    NEAR((long)ce_trig_rpm(&s->e.trig), (long)rpm, (long)rpm / 100 + 2);
    NEAR((long)s->e.rpm, (long)rpm, (long)rpm / 100 + 2);
    EQ(s->e.trig.errors, 0);
    EQ(s->e.trig.noise, 0);
    EQ(s->e.q.dropped, 0);
    EQ(s->bad_angle, 0);
    CHECK(s->good_angle >= 10);
    (void)what;
}

static int ign_count(const sim *s, int out)
{
    int i, n = 0;

    for (i = 0; i < s->n; i++)
        if (s->lo[i] == out && !s->lon[i])
            n++;
    return n;
}

/* the speeds frame (ce_can_bcast 1): injector duty d[4] = 200 * squirt / cycle time and coil
   duty d[5] = 400 * dwell / cycle time, the cycle being `turns` crank turns */
static void can_duty(const sim *s, p_u32 turns)
{
    ce_can_frame f;
    p_u32 cyc = s->e.trig.rev_us * turns;
    long wi = (long)((p_u64)s->e.squirt_us * 200u / cyc);
    long wc = (long)((p_u64)s->e.cur.dwell_us * 400u / cyc);

    ce_can_bcast(&s->e, 1, &f);
    CHECK(s->e.squirt_us > 0u && s->e.cur.dwell_us > 0u);
    NEAR((long)f.d[4], wi > 255 ? 255L : wi, 1);
    NEAR((long)f.d[5], wc > 255 ? 255L : wc, 1);
}

/* Two-stroke engines on the 360 degree cycle: a 36-1 wheel set to TWO_STROKE, one and two
   cylinders, and Arctic Cat (a two-stroke shape of its own) */
static void engine_two_stroke(void)
{
    sim *s = &S;
    ce_tsk_cfg k;
    p_u32 rpm;
    int n0, n1, fires;

    ce_tsk_defaults(&k);
    k.two_stroke = 1;

    /* twoStrokeSingleToothWith30DegOffset_sparkOutOfOrder: one tooth per turn, trigger
       offset 30 (cefi: -30 deg), 750 rpm, one cylinder. rusEFI counts sparkOutOfOrder;
       here every spark is on the angle the tune asks for, once per turn */
    sim_init(s, CE_TT_TOOTHED_WHEEL, 0, -3000L, 1, "1");
    s->c.trig_rf_teeth = 1;
    s->c.trig_rf_skip = 0;
    if (sim_start(s, &k, 0, 750u)) {
        steady(s, 750u, "two-stroke 1 tooth, 1 cyl, 750");
        fires = analyze(s, 0, "two-stroke 1 tooth, 1 cyl");
        t_mix_u32((p_u32)fires);
        /* one spark per turn: 12 turns of 80 ms were run after the log was cleared */
        NEAR(ign_count(s, CE_OUT_IGN1), 12, 1);
        /* rusEFI's test runs 20 + 200 + 200 more teeth and wants sparkOutOfOrderCounter 0:
           the same count again (one tooth is one turn, 40 ms here), every spark in order
           (bad_order) and on its angle (bad_angle / analyze) */
        s->n = 0;
        s->bad_angle = 0;
        s->bad_order = 0;
        play(s, s->npat * 420);
        EQ(s->bad_order, 0);
        EQ(s->bad_angle, 0);
        NEAR(ign_count(s, CE_OUT_IGN1), 420, 2);
        EQ(analyze(s, 0, "two-stroke 1 tooth, 420 turns") >= 400, 1);
    }

    /* 36-1 on the crank of a two-stroke twin, 3000 rpm: both cylinders once per turn,
       180 degrees apart */
    for (rpm = 1000u; rpm <= 6000u; rpm += 2500u) {
        sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, -900L, 2, "12");
        if (sim_start(s, &k, 0, rpm)) {
            steady(s, rpm, "two-stroke 36-1 twin");
            fires = analyze(s, 0, "two-stroke 36-1 twin");
            n0 = ign_count(s, CE_OUT_IGN1);
            n1 = ign_count(s, CE_OUT_IGN2);
            NEAR(n0, 12, 1);
            NEAR(n1, 12, 1);
            can_duty(s, 1);
            t_mix_u32((p_u32)fires);
        }
    }
    /* The engine's per-cylinder view (e.cyl, which the firmware always sets) on the 360 degree cycle: the TDCs are spread over
       the engine cycle, not 720 degrees (a twin has its cylinders 180 degrees apart, a three-cylinder 120), and an odd-fire offset
       moves one cylinder's spark and squirt. The same shapes without the view are the cases above. */
    for (rpm = 1000u; rpm <= 6000u; rpm += 5000u) {
        sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, -900L, 3, "132");
        if (sim_start(s, &k, 0, rpm)) {
            steady(s, rpm, "two-stroke 36-1 three cylinders, per-cylinder view");
            (void)analyze(s, 0, "two-stroke 36-1 three cylinders, per-cylinder view");
            NEAR(ign_count(s, CE_OUT_IGN1), 12, 1);
            NEAR(ign_count(s, CE_OUT_IGN(2)), 12, 1);
        }
    }
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, -900L, 2, "12");
    s->c.timing_offset_cylinder2 = 25.0f;                /* odd fire: cylinder 2 25 degrees late */
    if (sim_start(s, &k, 0, 3000u)) {
        steady(s, 3000u, "two-stroke 36-1 twin, odd fire");
        (void)analyze(s, 0, "two-stroke 36-1 twin, odd fire");
        EQ(want_tdc(&s->c, 1, s->cyc), 18000 + 2500);
        NEAR(ign_count(s, CE_OUT_IGN1), 12, 1);
        NEAR(ign_count(s, CE_OUT_IGN2), 12, 1);
    }
    /* a twin on two coils: the same outputs as coil on plug; with odd fire, too */
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, -900L, 2, "12");
    s->c.ign_mode = CE_IGN_TWO;
    s->c.timing_offset_cylinder1 = -10.0f;
    if (sim_start(s, &k, 0, 3000u)) {
        steady(s, 3000u, "two-stroke 36-1 twin, two coils");
        (void)analyze(s, 0, "two-stroke 36-1 twin, two coils");
        NEAR(ign_count(s, CE_OUT_IGN1), 12, 1);
        NEAR(ign_count(s, CE_OUT_IGN2), 12, 1);
    }
    /* two coils on four cylinders, order 1342 (rusEFI getIgnitionPinForIndex: firing position
       index % 2): only the outputs of fire[0] = cylinder 1 and fire[1] = cylinder 3 spark, two
       sparks per turn each (24 in 12 turns), the other two outputs stay silent */
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, -900L, 4, "1342");
    s->c.ign_mode = CE_IGN_TWO;
    if (sim_start(s, &k, 0, 3000u)) {
        steady(s, 3000u, "two-stroke 36-1 four cylinders, two coils");
        (void)analyze(s, 0, "two-stroke 36-1 four cylinders, two coils");
        NEAR(ign_count(s, CE_OUT_IGN(0)), 24, 2);
        NEAR(ign_count(s, CE_OUT_IGN(2)), 24, 2);
        EQ(ign_count(s, CE_OUT_IGN(1)), 0);
        EQ(ign_count(s, CE_OUT_IGN(3)), 0);
    }
    /* the same shape on one coil with odd fire (per-event path on the 360 degree cycle) */
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, -900L, 2, "12");
    s->c.ign_mode = CE_IGN_SINGLE;
    s->c.timing_offset_cylinder2 = 25.0f;
    if (sim_start(s, &k, 0, 3000u)) {
        play(s, s->npat * 20);
        EQ(s->e.trig.sync, CE_SYNC_FULL);
        EQ(s->e.cur.cyc, CE_REV);
        EQ(s->e.cur.coil_gap, 15500);                  /* the events 0 and 205 degrees apart: 155 degrees the short way */
        EQ(s->bad_order, 0);
    }
    /* the same 36-1 on a four-stroke engine: the cycle is two turns, duty half as big */
    {
        ce_tsk_cfg k4;

        ce_tsk_defaults(&k4);
        sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, -900L, 2, "12");
        if (sim_start(s, &k4, 0, 1000u)) {
            play(s, s->npat * 20);          /* no cam: half sync, the rpm and squirt are there */
            can_duty(s, 2);
        }
    }
    /* with a four-stroke shape the setting is refused, and the other way round */
    sim_init(s, CE_TT_GM_7X, 0, 0, 2, "12");
    CHECK(ce_cfg_check_tsk(&s->c, &k) != 0);
    sim_init(s, CE_TT_ARCTIC_CAT, 0, 0, 2, "12");
    CHECK(ce_cfg_check(&s->c) != 0);
    CHECK(ce_cfg_check_tsk(&s->c, &k) == 0);
    /* two-stroke applies to rusEFI trigger shapes only: another trigger type, wasted
       spark and batch / simultaneous injection are refused, not run as a four-stroke */
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 2, "12");
    s->c.trigger_type = CE_TRIG_WHEEL;
    CHECK(ce_cfg_check_tsk(&s->c, &k) != 0);
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 2, "12");
    CHECK(ce_cfg_check_tsk(&s->c, &k) == 0);
    s->c.ign_mode = CE_IGN_WASTED;
    CHECK(ce_cfg_check_tsk(&s->c, &k) != 0);
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_BATCH;
    CHECK(ce_cfg_check_tsk(&s->c, &k) != 0);
    s->c.inj_mode = CE_INJ_SIMUL;
    CHECK(ce_cfg_check_tsk(&s->c, &k) != 0);

    /* Arctic Cat (rusEFI trigger_misc.cpp configureArcticCat), twin, 4500 rpm */
    sim_init(s, CE_TT_ARCTIC_CAT, 0, -1500L, 2, "12");
    if (sim_start(s, &k, 0, 4500u)) {
        EQ(s->e.trig.rf.s.mode, CE_OM_TWO_STROKE);
        steady(s, 4500u, "Arctic Cat twin");
        fires = analyze(s, 0, "Arctic Cat twin");
        t_mix_u32((p_u32)fires);
    }

    /* no cam inputs on a two-stroke */
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 2, "12");
    s->c.vvt_cam_in1 = 1;
    s->c.vvt_cam_mode1 = CE_VVT_SINGLE_TOOTH;
    CHECK(ce_cfg_check_tsk(&s->c, &k) != 0);
}

/* Shapes without a sync tooth: the first edge decoded is the shape's event 0 (rusEFI
   decodeTriggerEvent: isSynchronizationPoint = !getShaftSynchronized()). Started on the
   shape's own first edge the positions are right; started one edge later every position
   is that edge's angle later: rusEFI's guess, and what the tune's offset is for. */
static void engine_no_sync(void)
{
    sim *s = &S;
    ce_tsk_cfg k;
    int type, accepted = 0, ran = 0;
    const char *why;

    ce_tsk_defaults(&k);
    k.allow_no_sync = 1;

    for (type = 0; type < CE_TT_COUNT; type++) {
        const char *was = ce_trigrf_check(type, 0, 36, 1, 4, 0, &chk_scr);

        why = ce_trigrf_check_tsk(type, 0, 36, 1, 4, 0, &k, &chk_scr);
        if (!was || why)
            continue;                    /* accepted before, or still refused */
        accepted++;
        t_mix_u32((p_u32)type);
        sim_init(s, type, 0, 0, 4, "1342");
        s->c.trig_rf_teeth = 36;
        s->c.trig_rf_skip = 1;
        if (!sim_start(s, &k, 0, 3000u))
            continue;
        if (s->e.trig.rf.div == 1) {
            s->c.ign_mode = CE_IGN_COP;
            s->c.inj_mode = CE_INJ_SEQ;
            steady(s, 3000u, ce_tt_name(type));
            (void)analyze(s, 0, ce_tt_name(type));
            ran++;
        } else {
            /* crank speed: half sync until a cam; positions are right modulo 360 */
            play(s, s->npat * 10);
            CHECK(s->e.trig.sync != CE_SYNC_NONE);
            NEAR((long)ce_trig_rpm(&s->e.trig), 3000L, 40L);
            ran++;
        }
    }
    t_mix_u32((p_u32)accepted);
    t_mix_u32((p_u32)ran);
    EQ(accepted, 3);                     /* SOHC 4, Toyota 3 tooth, 2JZ simulation */
    EQ(ran, 3);

    /* a custom 4-0 wheel (no missing tooth: no sync tooth at all) runs at half sync at
       crank speed without a cam: the tooth is a guess, only the turn is known */
    sim_init(s, CE_TT_TOOTHED_WHEEL, 0, 0, 4, "1342");
    s->c.trig_rf_teeth = 4;
    s->c.trig_rf_skip = 0;
    CHECK(ce_cfg_check(&s->c) != 0);
    if (sim_start(s, &k, 0, 3000u)) {
        play(s, s->npat * 10);
        CHECK(s->e.trig.sync != CE_SYNC_NONE);
        NEAR((long)ce_trig_rpm(&s->e.trig), 3000L, 40L);
    }

    /* Mazda SOHC 4 started on its third edge: the decoder takes that edge as event 0, so
       every spark and squirt is two edges' angle (180 deg) later than the tune asks for,
       as in rusEFI; the tune's trigger offset is how a user puts that right */
    sim_init(s, CE_TT_MAZDA_SOHC_4, 0, 0, 4, "1342");
    if (sim_start(s, &k, 2, 3000u)) {
        p_s32 shift = s->pat[2].ang - s->pat[0].ang;

        s->shift = shift;
        steady(s, 3000u, "SOHC 4, third edge first");
        (void)analyze(s, shift, "SOHC 4, third edge first");
        EQ(shift, 18000L);
    }
    /* the same shape without allow_no_sync, and a four-stroke wheel with 4 teeth and no
       missing tooth (shapeWithoutTdc), are refused as before */
    CHECK(ce_trigrf_check(CE_TT_MAZDA_SOHC_4, 0, 0, 0, 4, 0, &chk_scr) != 0);
    CHECK(ce_trigrf_check(CE_TT_TOOTHED_WHEEL, 0, 4, 0, 4, 0, &chk_scr) != 0);
    CHECK(ce_trigrf_check_tsk(CE_TT_TOOTHED_WHEEL, 0, 4, 0, 4, 0, &k, &chk_scr) == 0);
}

/* the trigger emulator on a two-stroke shape: the crank waveform's cycle is one turn
   (rpm multiplier 1), so 3000 rpm is a 20 ms period; a four-stroke cam shape is 40 ms */
static void temu_two_stroke(void)
{
    static ce_trig T;
    static ce_temu M;
    ce_tsk_cfg k;

    ce_tsk_defaults(&k);
    k.two_stroke = 1;
    EQ(ce_trig_rusefi_tsk(&T, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 0, &k), 0);
    ce_temu_init_trig(&M, &T);
    EQ(ce_temu_set_rpm(&M, 3000, 5000000UL), 0);
    NEAR((long)M.ch[0].period_us, 20000L, 2L);
    ce_tsk_defaults(&k);
    EQ(ce_trig_rusefi_tsk(&T, CE_TT_TOOTHED_WHEEL_36_1, 1, 0, 0, &k), 0);
    ce_temu_init_trig(&M, &T);
    EQ(ce_temu_set_rpm(&M, 3000, 5000000UL), 0);
    NEAR((long)M.ch[0].period_us, 40000L, 2L);
}

/* getTChargeCoefficient: airflow = airMassForEngine * 3600 / getEngineCycleDuration; the
   two-stroke cycle is one turn, so the same air and rpm give twice the airflow. The
   expected 18 and 36 kg/h are worked out from that formula (a formula check, not numbers
   taken from rusEFI's test binary, which has no such case) */
static void tcharge_airflow(void)
{
    sim *s = &S;
    ce_tsk_cfg k;
    float c4, c2;

    ce_tsk_defaults(&k);
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, 0L, 2, "12");
    s->c.tchg_mode = CE_TCHG_AIR;
    s->c.tchg_coef_min = 0;
    s->c.tchg_coef_max = 1000;           /* 1.0 */
    s->c.tchg_flow_max = 1000;           /* 100 kg/h: the coefficient is airflow / 100 */
    if (!sim_start(s, &k, 0, 3000u))
        return;
    s->e.rpm = 3000u;
    s->e.air_ug = 100000UL;              /* 0.1 g per cylinder, 2 cylinders */
    ce_fx_tcharge_update(&s->e, 100u);
    c4 = s->e.fx.tchg_coef;
    /* 0.2 g * 3600 / 40 ms = 18 kg/h */
    NEAR(c4 * 100000.0f, 18000.0f, 20);
    k.two_stroke = 1;
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 0, 0L, 2, "12");
    s->c.tchg_mode = CE_TCHG_AIR;
    s->c.tchg_coef_min = 0;
    s->c.tchg_coef_max = 1000;
    s->c.tchg_flow_max = 1000;
    if (!sim_start(s, &k, 0, 3000u))
        return;
    s->e.rpm = 3000u;
    s->e.air_ug = 100000UL;
    ce_fx_tcharge_update(&s->e, 100u);
    c2 = s->e.fx.tchg_coef;
    NEAR(c2 * 100000.0f, 36000.0f, 40);
}

void test_twostroke(void)
{
    tcharge_airflow();
    rpm_multiplier();
    two_stroke_rpm();
    symmetrical();
    engine_two_stroke();
    engine_no_sync();
    temu_two_stroke();
}
