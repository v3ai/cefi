/* test_trigrf.c - the engine on rusEFI's trigger shapes (CE_TRIG_RUSEFI, ce_trigrf.c).
 *
 * The whole engine core runs on simulated crank and cam signals, as test_engine.c does
 * for cefi's own decoders, and every spark and squirt is checked against the angle the
 * tune asks for. The signals for the Mitsubishi 4G63 cam, the 60-2 and the Subaru
 * 36-2-2-2 are written here from the shapes' descriptions in rusEFI's
 * trigger_mitsubishi.cpp, trigger_universal.cpp and trigger_subaru.cpp; every other shape
 * is run from the edges the library itself gives (ce_trigrf_edges), which checks the
 * decoding, the event angles and the scheduling of each shape cefi accepts. */
#include <string.h>
#include "t.h"
#include "ce_engine.h"
#include "ce_trigrf.h"
#include "ce_tt.h"
#include "ce_stim.h"
#include "ce_fmath.h"

#define MAXLOG 6000
#define MAXPAT (2 * CE_TW_MAX_PHASE + 64)

typedef struct sim {
    ce_cfg c;
    ce_engine e;
    ce_stim_edge pat[MAXPAT];
    int npat;
    /* motion: the engine is at absolute angle ang0 at time t_ang0, turning at us_cycle */
    p_s32 ang0;
    p_u32 t_ang0, us_cycle;
    p_u32 now, next_slow;
    int pi;
    p_s32 cyc;
    int n;
    p_u32 lt[MAXLOG];
    p_s32 la[MAXLOG];
    unsigned char lo[MAXLOG], lon[MAXLOG];
    int on[CE_NOUT];
    int bad_order;
    p_u16 adc[CE_NAN];
    /* every position the decoder reports against the simulated engine's real angle */
    int bad_angle, good_angle, max_err;
    int invert;                         /* feed the inverse of every level */
} sim;

static sim S;
static ce_trigchk_scratch chk_scr;   /* ce_trigrf_check builds in a scratch (the firmware lends the big buffer) */

static p_u16 counts(p_s32 mv, p_s32 div)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)div);
}

static void sort_pat(sim *s)
{
    int i, j;

    for (i = 1; i < s->npat; i++) {
        ce_stim_edge x = s->pat[i];
        j = i;
        while (j > 0 && s->pat[j - 1].ang > x.ang) {
            s->pat[j] = s->pat[j - 1];
            j--;
        }
        s->pat[j] = x;
    }
}

static void edge_at(sim *s, p_s32 a, int ch, int lvl)
{
    s->pat[s->npat].ang = ce_wrap(a, CE_CYCLE);
    s->pat[s->npat].ch = ch;
    s->pat[s->npat++].lvl = lvl;
}

static void set_order(ce_cfg *c, int n, const char *order)
{
    int k;

    c->cylinders = (p_u8)n;
    memset(c->firing_order, 0, sizeof(c->firing_order));
    for (k = 0; k < n; k++)
        c->firing_order[k] = (p_u8)(order[k] - '0');
}

static void sim_init(sim *s, int type, int on_cam, p_s32 off)
{
    memset(s, 0, sizeof(*s));
    ce_cfg_defaults(&s->c);
    s->c.trigger_type = CE_TRIG_RUSEFI;
    s->c.trig_rusefi = (p_u8)type;
    s->c.trig_rf_cam = (p_u8)on_cam;
    s->c.trigger_offset = (p_s16)(off / 10);
    s->c.ase_time = 0;
    s->now = 1000000UL;
    s->next_slow = s->now;
    s->t_ang0 = s->now;
    s->ang0 = 1000;
    s->adc[CE_AN_VBAT] = counts(14000, 5853);
    s->adc[CE_AN_VIGN] = counts(14000, 5853);
    s->adc[CE_AN_MAP] = counts(457, 1560);
    s->adc[CE_AN_CLT] = counts(523, 1560);
    s->adc[CE_AN_IAT] = counts(2198, 1560);
    s->adc[CE_AN_TPS] = counts(500, 1560);
}

/* the first pattern edge after the current angle */
static void resume(sim *s)
{
    p_s32 a = s->ang0, w;

    if (s->us_cycle)
        a += (p_s32)ce_udiv_round((p_u64)ce_time_since(s->now, s->t_ang0) * CE_CYCLE,
                                  (p_u64)s->us_cycle);
    w = a % CE_CYCLE;
    s->cyc = a / CE_CYCLE;
    s->pi = 0;
    while (s->pi < s->npat && s->pat[s->pi].ang <= w)
        s->pi++;
    if (s->pi == s->npat) {
        s->pi = 0;
        s->cyc++;
    }
}

static int sim_start(sim *s)
{
    const char *why = ce_cfg_check(&s->c);

    if (why) {
        printf("  tune refused: %s\n", why);
        CHECK(0);
        return 0;
    }
    ce_engine_init(&s->e, &s->c);
    resume(s);
    return 1;
}

static p_u32 time_of(const sim *s, p_s32 a)
{
    return s->t_ang0 + ce_udiv_round((p_u64)(a - s->ang0) * (p_u64)s->us_cycle, (p_u64)CE_CYCLE);
}

static p_s32 angle_at(const sim *s, p_u32 t)
{
    p_s32 d = (p_s32)ce_udiv_round((p_u64)ce_time_since(t, s->t_ang0) * (p_u64)CE_CYCLE,
                                   (p_u64)s->us_cycle);
    return ce_wrap(s->ang0 + d, CE_CYCLE);
}

static void do_action(sim *s, const ce_act *a)
{
    int o = a->out;

    if (s->on[o] && a->on)
        s->bad_order++;
    if (s->on[o] != (int)a->on && s->n < MAXLOG) {
        s->lt[s->n] = a->t;
        s->la[s->n] = s->us_cycle ? angle_at(s, a->t) : 0;
        s->lo[s->n] = (unsigned char)o;
        s->lon[s->n] = a->on;
        s->n++;
        t_mix_u32(a->t);
        t_mix_u32((p_u32)o * 2u + a->on);
    }
    s->on[o] = a->on;
}

static void feed_edge(sim *s, p_u32 te)
{
    const ce_trig *t = &s->e.trig;
    int r = ce_engine_edge(&s->e, s->pat[s->pi].ch, s->pat[s->pi].lvl ^ s->invert, te);
    p_s32 d;

    if (r == CE_TRIG_TOOTH) {
        d = ce_wrap(t->angle - angle_at(s, te) + t->period / 2, t->period) - t->period / 2;
        if (d < 0)
            d = -d;
        if (d > s->max_err)
            s->max_err = d;
        if (d > 30)
            s->bad_angle++;
        else
            s->good_angle++;
    }
}

static void run_until(sim *s, p_u32 until, int edges)
{
    ce_act a;
    p_u32 tq, te;
    int edge_due;

    for (;;) {
        edge_due = 0;
        te = until;
        if (edges && s->us_cycle && s->npat > 0) {
            p_u32 tn = time_of(s, s->cyc * CE_CYCLE + s->pat[s->pi].ang);
            if (!ce_time_before(until, tn)) {
                te = tn;
                edge_due = 1;
            }
        }
        for (;;) {
            p_bool hq = ce_q_next(&s->e.q, &tq);
            if (hq && !ce_time_before(te, tq) && !ce_time_before(s->next_slow, tq)) {
                ce_q_pop_due(&s->e.q, tq, &a);
                do_action(s, &a);
            } else if (!ce_time_before(te, s->next_slow)) {
                s->now = s->next_slow;
                ce_engine_slow(&s->e, (p_u32)((s->now - 1000000UL) / 1000u), s->now, s->adc);
                ce_engine_publish(&s->e, s->now);
                if (ce_engine_stall(&s->e, s->now))
                    t_mix_u32(0xDEADu);
                s->next_slow += 1000u;
            } else {
                break;
            }
        }
        if (!edge_due)
            break;
        s->now = te;
        feed_edge(s, te);
        if (++s->pi == s->npat) {
            s->pi = 0;
            s->cyc++;
        }
    }
    s->now = until;
}

static void run(sim *s, p_u32 rpm, int cycles)
{
    if (s->us_cycle) {
        s->ang0 += (p_s32)ce_udiv_round((p_u64)ce_time_since(s->now, s->t_ang0) * CE_CYCLE,
                                        (p_u64)s->us_cycle);
        s->t_ang0 = s->now;
    }
    s->us_cycle = ce_udiv_round((p_u64)120000000UL, (p_u64)rpm);
    run_until(s, s->now + s->us_cycle * (p_u32)cycles, 1);
}

static void ramp(sim *s, p_u32 from, p_u32 to)
{
    p_u32 r = from;
    while (r != to) {
        if (to > r)
            r = r + r / 20u + 1u > to ? to : r + r / 20u + 1u;
        else
            r = r - r / 20u - 1u < to ? to : r - r / 20u - 1u;
        run(s, r, 1);
    }
}

static p_s32 want_tdc(const ce_cfg *c, int k)
{
    int i;
    for (i = 0; i < c->cylinders; i++)
        if (c->firing_order[i] == k + 1)
            return (p_s32)i * CE_CYCLE / (p_s32)c->cylinders;
    return -1;
}

/* every spark and squirt logged from log index `from`: at the angle the tune asks for
   (as test_engine.c's analyze: cop 1 = coil on plug, seq 1 = sequential) */
static int analyze(sim *s, int from, int cop, int seq, const char *what)
{
    const ce_targets *g = &s->e.cur;
    int i, j, fires = 0, squirts = 0, bad = 0;
    p_s32 evp, tdc, want, got, d;

    for (i = from; i < s->n; i++) {
        int o = s->lo[i];
        if (s->lon[i] || !(CE_IS_INJ(o) || CE_IS_IGN(o)))
            continue;
        for (j = i - 1; j >= from && !(s->lo[j] == o && s->lon[j]); j--)
            ;
        if (j < from)
            continue;
        if (CE_IS_IGN(o)) {
            evp = cop ? CE_CYCLE : CE_REV;
            want = ce_wrap(want_tdc(&s->c, o - CE_OUT_IGN1) - g->adv, evp);
            d = (p_s32)ce_time_since(s->lt[i], s->lt[j]) - (p_s32)g->dwell_us;
            /* a few us: the speed of a coarse shape is measured over one gap of whole
               microseconds, and the coil is switched from two different events */
            if (d > 3 + (p_s32)g->dwell_us / 400 || d < -3 - (p_s32)g->dwell_us / 400) {
                if (!bad)
                    printf("  %s: IGN%d dwell %ld us, want %ld\n", what, o - CE_OUT_IGN1 + 1,
                           (long)ce_time_since(s->lt[i], s->lt[j]), (long)g->dwell_us);
                bad++;
            }
            fires++;
        } else {
            evp = seq ? CE_CYCLE : CE_REV;
            tdc = s->c.inj_mode == CE_INJ_SIMUL && !seq ? 0 : want_tdc(&s->c, o);
            want = ce_wrap(tdc - g->inj_end, evp);
            d = (p_s32)ce_time_since(s->lt[i], s->lt[j]) - (p_s32)s->e.squirt_us;
            if (d > 1 || d < -1) {
                if (!bad)
                    printf("  %s: INJ%d %ld us, want %ld\n", what, o + 1,
                           (long)ce_time_since(s->lt[i], s->lt[j]), (long)s->e.squirt_us);
                bad++;
            }
            squirts++;
        }
        got = ce_wrap(s->la[i], evp);
        d = ce_wrap(got - want + evp / 2, evp) - evp / 2;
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

/* ---------------------------------------------------------------- the signals */

/* Mitsubishi 4G63 cam (trigger_mitsubishi.cpp, initializeMitsubishi4g63Cam): one cam
   turn per cycle, two windows, both edges used: rise 131 deg BTDC 1, fall 49 deg ATDC 1,
   rise 131 deg BTDC 4, fall 41 deg BTDC 4 (cylinder 4 at 360 in 1-3-4-2). The sync point
   is the first rise, so trigger_offset = -131 deg puts the shape on the engine. */
static void pat_4g63(sim *s, p_s32 off)
{
    s->npat = 0;
    edge_at(s, off, 0, 1);
    edge_at(s, off + 18000L, 0, 0);
    edge_at(s, off + 36000L, 0, 1);
    edge_at(s, off + 45000L, 0, 0);
    sort_pat(s);
}

/* 60-2 (trigger_universal.cpp): 58 teeth 6 deg apart, rising edges used; the sync point
   is the first tooth after the gap, at trigger_offset */
static void pat_60_2(sim *s, p_s32 off)
{
    ce_stim_pat p;
    int i;

    EQ(ce_stim_pat_wheel(&p, 60, 2, 0, off, -1, 0), 0);
    for (i = 0; i < p.n; i++)
        s->pat[i] = p.e[i];
    s->npat = p.n;
}

/* Subaru 36-2-2-2 (trigger_subaru.cpp, initialize_one_of_36_2_2_2(12, 15)): low pulses
   ending in the rising edge the decoder uses; from the sync tooth (the one after the two
   30 deg gaps) 12 teeth 10 deg apart, a 30 deg gap, 15 teeth, then two 30 deg gaps.
   Pulses are 5 deg low, the one after the first gap 15 deg. */
static void pat_36_2_2_2(sim *s, p_s32 off)
{
    p_s32 a;
    int r, i;

    s->npat = 0;
    for (r = 0; r < 2; r++) {
        a = off + (p_s32)r * CE_REV;
        for (i = 0; i < 12; i++) {
            edge_at(s, a + (p_s32)i * (p_s32)1000 - (p_s32)500, 0, 0);
            edge_at(s, a + (p_s32)i * (p_s32)1000, 0, 1);
        }
        edge_at(s, a + 14000L - 1500L, 0, 0);
        edge_at(s, a + 14000L, 0, 1);
        for (i = 0; i < 15; i++) {
            edge_at(s, a + (p_s32)15000 + (p_s32)i * (p_s32)1000 - (p_s32)500, 0, 0);
            edge_at(s, a + (p_s32)15000 + (p_s32)i * (p_s32)1000, 0, 1);
        }
        edge_at(s, a + 32000L - 500L, 0, 0);
        edge_at(s, a + 32000L, 0, 1);
        edge_at(s, a + 35000L - 500L, 0, 0);
        edge_at(s, a + 35000L, 0, 1);
    }
    sort_pat(s);
}

/* the library's own edges of the set-up shape */
static int pat_lib(sim *s, p_s32 off)
{
    s->npat = ce_trigrf_edges(&s->e.trig, off, s->pat, MAXPAT);
    if (s->npat < 0) {
        s->npat = 0;
        return 0;
    }
    return 1;
}

/* ---------------------------------------------------------------- engine runs */

/* run up to rpm and check every spark, squirt and position; full: the sync level */
static void steady(sim *s, p_u32 rpm, int full, const char *what)
{
    int mark;
    long r;

    run(s, 250, 4);
    CHECK(s->e.trig.sync != CE_SYNC_NONE);
    ramp(s, 250, rpm);
    run(s, rpm, 6);
    s->n = 0;
    mark = 0;
    s->bad_angle = 0;
    s->good_angle = 0;
    run(s, rpm, 10);
    EQ(s->e.trig.sync, full ? CE_SYNC_FULL : CE_SYNC_HALF);
    analyze(s, mark, s->c.ign_mode == CE_IGN_COP && full, s->c.inj_mode == CE_INJ_SEQ && full, what);
    r = (long)ce_trig_rpm(&s->e.trig);
    if (r < (long)rpm - (long)rpm / 100 - 2 || r > (long)rpm + (long)rpm / 100 + 2)
        printf("  %s: rpm %ld, want %lu\n", what, r, (unsigned long)rpm);
    NEAR(r, (long)rpm, (long)rpm / 100 + 2);
    NEAR((long)s->e.rpm, (long)rpm, (long)rpm / 100 + 2);
    EQ(s->e.trig.errors, 0);
    EQ(s->e.trig.noise, 0);
    EQ(s->e.q.dropped, 0);
    EQ(s->bad_angle, 0);
    CHECK(s->good_angle >= 10);
}

static void engine_4g63(void)
{
    sim *s = &S;

    sim_init(s, CE_TT_MITSU_4G63_CAM, 0, -13100L);
    set_order(&s->c, 4, "1342");
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    pat_4g63(s, -13100L);
    if (!sim_start(s))
        return;
    steady(s, 3000, 1, "4G63 cam COP/seq 3000");
    EQ(s->e.trig.syncs, 1);
    t_mix_u32(s->e.trig.teeth);

    /* the same with the signal inverted and trigger_invert set: identical */
    sim_init(s, CE_TT_MITSU_4G63_CAM, 0, -13100L);
    set_order(&s->c, 4, "1342");
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    s->c.trigger_invert = 1;
    s->invert = 1;
    pat_4g63(s, -13100L);
    if (sim_start(s))
        steady(s, 6500, 1, "4G63 cam inverted 6500");

    /* inverted without trigger_invert: this shape uses both edges and syncs on edge
       times alone (syncEdge Both), so the polarity does not matter */
    sim_init(s, CE_TT_MITSU_4G63_CAM, 0, -13100L);
    set_order(&s->c, 4, "1342");
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    s->invert = 1;
    pat_4g63(s, -13100L);
    if (sim_start(s))
        steady(s, 2000, 1, "4G63 cam inverted, not set 2000");
}

static void engine_60_2(void)
{
    sim *s = &S;

    sim_init(s, CE_TT_TOOTHED_WHEEL_60_2, 0, -11400L);
    set_order(&s->c, 4, "1342");
    s->c.ign_mode = CE_IGN_WASTED;
    s->c.inj_mode = CE_INJ_BATCH;
    pat_60_2(s, -11400L);
    if (!sim_start(s))
        return;
    steady(s, 7000, 0, "60-2 crank wasted/batch 7000");
    EQ(s->e.trig.rf.div, 2);

    /* coil on plug and sequential asked for: wasted spark and batch on half sync */
    sim_init(s, CE_TT_TOOTHED_WHEEL_60_2, 0, -11400L);
    set_order(&s->c, 4, "1342");
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    pat_60_2(s, -11400L);
    if (sim_start(s))
        steady(s, 2500, 0, "60-2 crank, COP asked, half sync 2500");

    /* the 60-2 decodes rising edges only: inverted, with trigger_invert set, the same;
       without it the decoder takes the falls, half a tooth (3 deg) late */
    sim_init(s, CE_TT_TOOTHED_WHEEL_60_2, 0, -11400L);
    set_order(&s->c, 4, "1342");
    s->c.trigger_invert = 1;
    s->invert = 1;
    pat_60_2(s, -11400L);
    if (sim_start(s))
        steady(s, 3000, 0, "60-2 inverted 3000");
    sim_init(s, CE_TT_TOOTHED_WHEEL_60_2, 0, -11400L);
    set_order(&s->c, 4, "1342");
    s->invert = 1;
    pat_60_2(s, -11400L);
    if (sim_start(s)) {
        run(s, 250, 4);
        ramp(s, 250, 3000);
        s->bad_angle = 0;
        s->good_angle = 0;
        s->max_err = 0;
        run(s, 3000, 4);
        EQ(s->e.trig.sync, CE_SYNC_HALF);
        EQ(s->good_angle, 0);
        NEAR(s->max_err, 300, 5);
    }

    /* TT_TOOTHED_WHEEL with the tooth counts from the tune: the same wheel */
    sim_init(s, CE_TT_TOOTHED_WHEEL, 0, -11400L);
    s->c.trig_rf_teeth = 60;
    s->c.trig_rf_skip = 2;
    set_order(&s->c, 4, "1342");
    pat_60_2(s, -11400L);
    if (sim_start(s))
        steady(s, 5000, 0, "custom 60-2 5000");

    /* 36-1 on the cam (skippedWheelOnCam): full sync, 6 cylinders COP/seq */
    sim_init(s, CE_TT_TOOTHED_WHEEL_36_1, 1, 3000L);
    set_order(&s->c, 6, "153624");
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    if (sim_start(s)) {
        ce_stim_pat p;
        int i;
        EQ(ce_stim_pat_wheel(&p, 36, 1, 1, 3000L, -1, 0), 0);
        for (i = 0; i < p.n; i++)
            s->pat[i] = p.e[i];
        s->npat = p.n;
        resume(s);
        steady(s, 4000, 1, "36-1 on the cam I6 COP/seq");
    }
}

static void engine_36_2_2_2(void)
{
    sim *s = &S;

    sim_init(s, CE_TT_36_2_2_2, 0, -8000L);
    set_order(&s->c, 4, "1342");
    s->c.ign_mode = CE_IGN_WASTED;
    s->c.inj_mode = CE_INJ_BATCH;
    pat_36_2_2_2(s, -8000L);
    if (!sim_start(s))
        return;
    steady(s, 6500, 0, "36-2-2-2 6500 wasted/batch");
    sim_init(s, CE_TT_36_2_2_2, 0, -8000L);
    set_order(&s->c, 4, "1342");
    s->c.inj_mode = CE_INJ_SIMUL;
    pat_36_2_2_2(s, -8000L);
    if (sim_start(s))
        steady(s, 1200, 0, "36-2-2-2 1200 simultaneous");
}

/* the cam phase hook: a crank-speed shape on half sync, then the cam phase decoder
   (here the test, which knows the true angle) names the crank turn: full sync, coil on
   plug and sequential at the right cylinders */
static void phase_hook(void)
{
    sim *s = &S;
    p_s32 shift, d;
    int rem;

    sim_init(s, CE_TT_TOOTHED_WHEEL_60_2, 0, -11400L);
    set_order(&s->c, 4, "1342");
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    pat_60_2(s, -11400L);
    if (!sim_start(s))
        return;
    run(s, 250, 3);
    ramp(s, 250, 3000);
    run(s, 3000, 4);
    EQ(s->e.trig.sync, CE_SYNC_HALF);
    /* the true cycle angle of the last position against the one a full-sync decoder
       would give for each turn */
    d = ce_wrap(angle_at(s, s->e.trig.t_tooth) - ce_wrap(ce_trigrf_phase(&s->e.trig.rf, s->e.trig.idx) - 11400L, CE_CYCLE),
                CE_CYCLE);
    CHECK(d < 100 || d > CE_CYCLE - 100 || (d > CE_REV - 100 && d < CE_REV + 100));
    rem = s->e.trig.rf.d.sync_counter % 2;
    if (d > CE_REV - 100 && d < CE_REV + 100)
        rem ^= 1;
    shift = ce_f2i_round(ce_tcam_sync_phase(&s->e.trig.rf.cam, 2, rem) * 100.0f);
    CHECK(shift == 0 || shift == CE_REV);
    EQ(ce_f2i_round(ce_tcam_sync_phase(&s->e.trig.rf.cam, 2, 2)), 0);   /* refused, as rusEFI's assert */
    EQ(ce_f2i_round(ce_tcam_sync_phase(&s->e.trig.rf.cam, 1, 0)), 0);
    run(s, 3000, 2);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    EQ(s->e.trig.syncs, 2);
    s->n = 0;
    s->bad_angle = 0;
    run(s, 3000, 10);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    EQ(s->bad_angle, 0);
    analyze(s, 0, 1, 1, "60-2 + cam phase hook COP/seq");
    /* a stall forgets the phase: half sync again after the restart */
    run_until(s, s->now + 700000UL, 0);
    EQ(s->e.trig.sync, CE_SYNC_NONE);
    resume(s);
    run(s, 300, 4);
    EQ(s->e.trig.sync, CE_SYNC_HALF);
    /* channel 1 goes to the hook when the shape does not use it */
    {
        p_u32 n0 = s->e.trig.rf.cam_edges;
        ce_engine_edge(&s->e, 1, 1, s->now);
        ce_engine_edge(&s->e, 1, 0, s->now + 10u);
        EQ(s->e.trig.rf.cam_edges, n0 + 2u);
        EQ(s->e.trig.errors, 0);
    }
}

/* stall and restart, a lost tooth, a sudden slow-down */
static void trouble(void)
{
    sim *s = &S;
    int k, i;
    p_u32 e0;

    for (k = 0; k < 2; k++) {
        if (k == 0) {
            sim_init(s, CE_TT_MITSU_4G63_CAM, 0, -13100L);
            pat_4g63(s, -13100L);
            s->c.ign_mode = CE_IGN_COP;
            s->c.inj_mode = CE_INJ_SEQ;
        } else {
            sim_init(s, CE_TT_TOOTHED_WHEEL_60_2, 0, -11400L);
            pat_60_2(s, -11400L);
        }
        set_order(&s->c, 4, "1342");
        if (!sim_start(s))
            return;
        run(s, 250, 4);
        ramp(s, 250, 4000);
        run(s, 4000, 4);
        CHECK(s->e.trig.sync != CE_SYNC_NONE);
        /* the engine stops: sync and speed go, every output is off */
        run_until(s, s->now + 700000UL, 0);
        EQ(s->e.trig.sync, CE_SYNC_NONE);
        EQ(s->e.trig.rev_us, 0);
        EQ(s->e.rpm, 0);
        for (i = 0; i < CE_NOUT; i++)
            if (s->on[i] && (CE_IS_IGN(i) || CE_IS_INJ(i)))
                CHECK(0);
        /* and cranks again: sync comes back with no error, positions right */
        resume(s);
        s->bad_angle = 0;
        s->good_angle = 0;
        run(s, 300, 4);
        CHECK(s->e.trig.sync != CE_SYNC_NONE);
        EQ(s->e.trig.errors, 0);
        EQ(s->bad_angle, 0);
        CHECK(s->good_angle > 0);
        ramp(s, 300, 3000);
        run(s, 3000, 4);
        EQ(s->e.trig.syncs, 2);
        EQ(s->bad_angle, 0);
    }

    /* 60-2: a tooth lost. rusEFI's decoder counts the teeth between sync points: the
       next gap has one too few, which is an error, and sync is found again at the gap
       after. Until that gap the positions are a tooth late (rusEFI's behaviour). */
    sim_init(s, CE_TT_TOOTHED_WHEEL_60_2, 0, -11400L);
    set_order(&s->c, 4, "1342");
    pat_60_2(s, -11400L);
    if (!sim_start(s))
        return;
    run(s, 250, 4);
    ramp(s, 250, 4000);
    run(s, 4000, 2);
    for (i = 0; i < s->npat; i++)
        if (s->pat[i].ch == 0 && s->pat[i].ang > 2000 && s->pat[i].ang < 2700)
            s->pat[i].ch = 2;                   /* a tooth (both edges) the engine never sees */
    resume(s);
    s->bad_angle = 0;
    run(s, 4000, 1);
    CHECK(s->e.trig.errors >= 1u);
    for (i = 0; i < s->npat; i++)
        if (s->pat[i].ch == 2)
            s->pat[i].ch = 0;
    resume(s);
    run(s, 4000, 2);
    e0 = s->e.trig.errors;
    s->bad_angle = 0;
    run(s, 4000, 6);
    EQ(s->e.trig.sync, CE_SYNC_HALF);
    EQ(s->e.trig.errors, e0);
    EQ(s->bad_angle, 0);

    /* a sudden slow-down from 4000 to 1000 rpm in one tooth: the gap ratios go out of
       the shape's tolerance, so sync may drop; it comes back at the new speed */
    run(s, 1000, 3);
    s->bad_angle = 0;
    run(s, 1000, 6);
    EQ(s->e.trig.sync, CE_SYNC_HALF);
    EQ(s->bad_angle, 0);
    NEAR((long)ce_trig_rpm(&s->e.trig), 1000L, 12L);
}

/* noise on the 60-2 */
static void noise(void)
{
    sim *s = &S;
    int i, n0, teeth_turn = 58;
    p_u32 e0;

    sim_init(s, CE_TT_TOOTHED_WHEEL_60_2, 0, -11400L);
    set_order(&s->c, 4, "1342");
    pat_60_2(s, -11400L);
    if (!sim_start(s))
        return;
    run(s, 250, 4);
    ramp(s, 250, 4000);
    run(s, 4000, 2);
    /* a doubled edge 0.2 deg after every 5th tooth (a ringing sensor): above 1000 rpm
       rusEFI drops an edge under half a degree after the last one */
    n0 = s->npat;
    for (i = 0; i < n0; i++)
        if (s->pat[i].ch == 0 && s->pat[i].lvl == 1 && i % 10 == 0) {
            edge_at(s, s->pat[i].ang + 10L, 0, 0);
            edge_at(s, s->pat[i].ang + 20L, 0, 1);
        }
    sort_pat(s);
    resume(s);
    s->bad_angle = 0;
    s->good_angle = 0;
    run(s, 4000, 10);
    CHECK(s->e.trig.noise >= 100u);
    EQ(s->e.trig.errors, 0);
    EQ(s->e.trig.sync, CE_SYNC_HALF);
    EQ(s->bad_angle, 0);
    CHECK(s->good_angle > 500);

    /* one stray tooth in the middle of a gap: it is decoded as a tooth (rusEFI has no
       timing check that rejects it), the positions after it are a tooth early until the
       next gap, where the tooth count is wrong: an error, and sync from the gap after */
    pat_60_2(s, -11400L);
    edge_at(s, -11400L + 10L * 600L + 300L, 0, 1);
    edge_at(s, -11400L + 10L * 600L + 400L, 0, 0);
    sort_pat(s);
    resume(s);
    e0 = s->e.trig.errors;
    s->bad_angle = 0;
    s->max_err = 0;
    run(s, 4000, 1);
    pat_60_2(s, -11400L);
    resume(s);
    run(s, 4000, 1);
    CHECK(s->e.trig.errors > e0);
    CHECK(s->bad_angle <= teeth_turn);
    CHECK(s->max_err <= 650);
    e0 = s->e.trig.errors;
    s->bad_angle = 0;
    run(s, 4000, 4);
    EQ(s->e.trig.sync, CE_SYNC_HALF);
    EQ(s->e.trig.errors, e0);
    EQ(s->bad_angle, 0);

    /* noise on the unused cam input changes nothing */
    for (i = 0; i < 40; i++) {
        edge_at(s, (p_s32)i * (p_s32)1700, 1, 1);
        edge_at(s, (p_s32)i * (p_s32)1700 + (p_s32)300, 1, 0);
    }
    sort_pat(s);
    resume(s);
    s->bad_angle = 0;
    run(s, 4000, 4);
    EQ(s->e.trig.sync, CE_SYNC_HALF);
    EQ(s->e.trig.errors, e0);
    EQ(s->bad_angle, 0);
}

/* ---------------------------------------------------------------- the cam input */

/* channel 1 edges: a rusEFI cam shape (vvt_type, a TT_ number) with its sync event at
   engine angle `at` (cdeg); vvt_type < 0: one tooth, rising at `at`, 20 deg wide */
static void add_cam(sim *s, int vvt_type, p_s32 at)
{
    static ce_trig ct;
    static ce_stim_edge ce[2 * CE_TW_MAX_PHASE];
    int i, n;

    if (vvt_type < 0) {
        edge_at(s, at, 1, 1);
        edge_at(s, at + 2000L, 1, 0);
        sort_pat(s);
        return;
    }
    ce_trig_init(&ct, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    if (ce_trig_rusefi(&ct, vvt_type, 1, 0, 0) != 0) {
        CHECK(0);
        return;
    }
    n = ce_trigrf_edges(&ct, at - ce_trigrf_phase(&ct.rf, 0), ce, 2 * CE_TW_MAX_PHASE);
    for (i = 0; i < n && s->npat < MAXPAT; i++) {
        s->pat[s->npat] = ce[i];
        s->pat[s->npat++].ch = 1;
    }
    sort_pat(s);
}

static void drop_cam(sim *s)
{
    int i, n = 0;

    for (i = 0; i < s->npat; i++)
        if (s->pat[i].ch != 1)
            s->pat[n++] = s->pat[i];
    s->npat = n;
}

/* sparks and squirts logged from log index `from` */
static int fires(const sim *s, int from)
{
    int i, n = 0;

    for (i = from; i < s->n; i++)
        if (!s->lon[i] && (CE_IS_INJ(s->lo[i]) || CE_IS_IGN(s->lo[i])))
            n++;
    return n;
}

/* the engine angle of the crank shape's sync point (cdeg) */
static p_s32 crank_sync(const sim *s)
{
    return ce_wrap(ce_trigrf_phase(&s->e.trig.rf, 0) + s->e.trig.offset, CE_CYCLE);
}

static p_s32 vvt10(const sim *s)
{
    return ce_f2i_round(ce_tcam_vvt(&s->e.trig.rf.cam, 0, 0) * 10.0f);
}

/* a crank-only rusEFI shape, cam input 1 (ce_tcam) on channel 1 */
static void sim_cam(sim *s, int type, p_s32 off, int vvt_mode, int vvt_off10)
{
    sim_init(s, type, 0, off);
    set_order(&s->c, 4, "1342");
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    s->c.vvt_cam_in1 = 1;
    s->c.vvt_cam_mode1 = (p_u8)vvt_mode;
    s->c.vvt_cam_off1 = (p_s16)vvt_off10;
}

/* 60-2 on the crank and a one-tooth cam: half sync until the cam tooth, then full sync,
   coil on plug and sequential at the right cylinders; the cam position (VVT); the cam
   lost, a crank error, a stall */
static void engine_cam_60_2(void)
{
    sim *s = &S;
    p_s32 cs;
    p_u32 e0, l0;
    int i, n0;

    sim_cam(s, CE_TT_TOOTHED_WHEEL_60_2, -11400L, CE_VVT_SINGLE_TOOTH, 1000);
    pat_60_2(s, -11400L);
    if (!sim_start(s))
        return;
    cs = crank_sync(s);
    EQ(cs, 72000L - 11400L);
    /* rusEFI's single tooth names the crank turn it is seen in as the first one after
       the sync point (syncEnginePhase(2, 0)): the cam tooth at 100 deg ATDC 1 */
    add_cam(s, -1, 10000L);
    steady(s, 3000, 1, "60-2 + one-tooth cam COP/seq 3000");
    EQ(s->e.trig.syncs, 2);                       /* half, then full */
    CHECK(s->e.trig.rf.cam.phase_resyncs <= 1u);
    EQ(s->e.trig.rf.cam.w_no_mode, 0);
    /* the cam position: vvt_cam_off1 (100 deg) minus where the tooth came (100 deg) */
    NEAR((long)vvt10(s), 0L, 5L);
    CHECK(ce_tcam_vvt_fresh(&s->e.trig.rf.cam, 0, 0, s->now));
    run_until(s, s->now + 2000u, 1);              /* the slow loop: ce_aux reads it */
    NEAR((long)s->e.vvt_pos10, 0L, 5L);
    /* the cam 5 deg later (retarded): -5 deg */
    drop_cam(s);
    add_cam(s, -1, 10500L);
    resume(s);
    run(s, 3000, 4);
    NEAR((long)vvt10(s), -50L, 5L);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    EQ(s->e.trig.errors, 0);

    /* the cam signal lost: the engine phase stays (rusEFI keeps it); the position goes
       stale after a second */
    drop_cam(s);
    resume(s);
    s->n = 0;
    s->bad_angle = 0;
    run(s, 3000, 10);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    EQ(s->bad_angle, 0);
    analyze(s, 0, 1, 1, "60-2, cam lost, COP/seq");
    run(s, 3000, 30);
    CHECK(!ce_tcam_vvt_fresh(&s->e.trig.rf.cam, 0, 0, s->now));

    /* a crank tooth lost without the cam: the decoding error forgets the engine phase
       (rusEFI onTriggerError): half sync, wasted spark and batch fuel, no wrong cylinder */
    e0 = s->e.trig.rf.cam.trigger_errors;
    for (i = 0; i < s->npat; i++)
        if (s->pat[i].ch == 0 && s->pat[i].ang > 2000 && s->pat[i].ang < 2700)
            s->pat[i].ch = 2;
    resume(s);
    run(s, 3000, 1);
    for (i = 0; i < s->npat; i++)
        if (s->pat[i].ch == 2)
            s->pat[i].ch = 0;
    resume(s);
    run(s, 3000, 2);
    CHECK(s->e.trig.rf.cam.trigger_errors > e0);
    s->n = 0;
    s->bad_angle = 0;
    run(s, 3000, 10);
    EQ(s->e.trig.sync, CE_SYNC_HALF);
    EQ(s->bad_angle, 0);
    analyze(s, 0, 0, 0, "60-2, cam lost, crank error, wasted/batch");
    /* the cam back: full sync at its next tooth */
    add_cam(s, -1, 10000L);
    resume(s);
    run(s, 3000, 2);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    s->n = 0;
    s->bad_angle = 0;
    run(s, 3000, 10);
    EQ(s->bad_angle, 0);
    analyze(s, 0, 1, 1, "60-2, cam back, COP/seq");

    /* a stall: everything off and forgotten, cam decoders too (ce_tcam's
       OnTriggerSynchronizationLost at the first edge after it); cranking gives half
       sync, then full at the cam tooth */
    l0 = s->e.trig.rf.cam.sync_losses;
    run_until(s, s->now + 700000UL, 0);
    EQ(s->e.trig.sync, CE_SYNC_NONE);
    CHECK(!ce_tcam_phase_synced(&s->e.trig.rf.cam));
    resume(s);
    s->n = 0;
    s->bad_angle = 0;
    run(s, 300, 4);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    CHECK(s->e.trig.rf.cam.sync_losses > l0);
    EQ(s->bad_angle, 0);
    n0 = fires(s, 0);
    CHECK(n0 > 0);

    /* the cam tooth in the other crank turn is an engine 360 degrees out to rusEFI too:
       here only the sync, not the angles, is checked */
    sim_cam(s, CE_TT_TOOTHED_WHEEL_60_2, -11400L, CE_VVT_SINGLE_TOOTH, 1000);
    pat_60_2(s, -11400L);
    if (!sim_start(s))
        return;
    add_cam(s, -1, 10000L + CE_REV);
    run(s, 250, 4);
    EQ(s->e.trig.sync, CE_SYNC_FULL);

    /* cam input on, no VVT mode: refused; a cam input other than 1: refused */
    sim_cam(s, CE_TT_TOOTHED_WHEEL_60_2, -11400L, CE_VVT_INACTIVE, 0);
    CHECK(ce_cfg_check(&s->c) != 0);
    sim_cam(s, CE_TT_TOOTHED_WHEEL_60_2, -11400L, CE_VVT_SINGLE_TOOTH, 0);
    s->c.vvt_cam_in2 = 1;
    CHECK(ce_cfg_check(&s->c) != 0);
    /* a shape that uses channel 1 itself leaves no pin for a cam */
    sim_cam(s, CE_TT_MAZDA_MIATA_NA, 0L, CE_VVT_SINGLE_TOOTH, 0);
    CHECK(ce_cfg_check(&s->c) != 0);
    /* 3 cylinders on a crank-speed shape: only with the cam, and nothing fires before it */
    sim_cam(s, CE_TT_TOOTHED_WHEEL_60_2, -11400L, CE_VVT_SINGLE_TOOTH, 1000);
    set_order(&s->c, 3, "123");
    CHECK(ce_cfg_check(&s->c) == 0);
    s->c.vvt_cam_in1 = 0;
    CHECK(ce_cfg_check(&s->c) != 0);
    s->c.vvt_cam_in1 = 1;
    pat_60_2(s, -11400L);
    if (!sim_start(s))
        return;
    run(s, 250, 4);
    CHECK(s->e.trig.rf.d.synced);
    EQ(s->e.trig.sync, CE_SYNC_NONE);
    EQ(fires(s, 0), 0);
    add_cam(s, -1, 10000L);
    resume(s);
    run(s, 250, 2);
    ramp(s, 250, 3000);
    s->n = 0;
    s->bad_angle = 0;
    run(s, 3000, 10);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    EQ(s->bad_angle, 0);
    analyze(s, 0, 1, 1, "60-2 + cam, 3 cylinders COP/seq");
}

/* The Miata NB2: the crank (TT_MIATA_VVT) repeats every 180 deg, so nothing fires until
   the cam (VVT_MIATA_NB) names the quarter (rusEFI noFiringUntilVvtSync); then full
   sync. Cam lost: the phase stays; a stall: nothing until the cam again. */
static void engine_cam_nb2(void)
{
    sim *s = &S;
    p_s32 cs, off = -1000L;

    sim_cam(s, CE_TT_MIATA_VVT, off, CE_VVT_MIATA_NB, 0);
    if (!sim_start(s))
        return;
    EQ(s->e.trig.rf.div, 4);
    if (!pat_lib(s, off))
        return;
    cs = crank_sync(s);
    resume(s);
    /* crank only (after the key-on priming pulse) */
    run(s, 250, 1);
    s->n = 0;
    run(s, 250, 3);
    CHECK(s->e.trig.rf.d.synced);
    EQ(s->e.trig.sync, CE_SYNC_NONE);
    EQ(fires(s, 0), 0);
    CHECK(s->e.rpm > 200u);
    /* the cam's sync tooth in the first quarter after the crank sync point: rusEFI's
       syncEnginePhase(4, 0) */
    add_cam(s, CE_TT_VVT_MIATA_NB, cs + 9000L);
    resume(s);
    steady(s, 3000, 1, "NB2 crank + cam COP/seq 3000");
    EQ(s->e.trig.syncs, 1);
    CHECK(s->e.trig.rf.cam.vvt_pos_set[0][0]);
    EQ(s->e.trig.rf.cam.shape_error, 0);
    /* the cam lost: phase kept */
    drop_cam(s);
    resume(s);
    s->n = 0;
    s->bad_angle = 0;
    run(s, 3000, 10);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    EQ(s->bad_angle, 0);
    analyze(s, 0, 1, 1, "NB2, cam lost, COP/seq");
    /* a stall, then cranking without the cam: nothing fires */
    run_until(s, s->now + 700000UL, 0);
    EQ(s->e.trig.sync, CE_SYNC_NONE);
    resume(s);
    s->n = 0;
    run(s, 300, 4);
    EQ(s->e.trig.sync, CE_SYNC_NONE);
    EQ(fires(s, 0), 0);
    /* the cam back */
    add_cam(s, CE_TT_VVT_MIATA_NB, cs + 9000L);
    resume(s);
    run(s, 300, 3);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    ramp(s, 300, 4000);
    s->n = 0;
    s->bad_angle = 0;
    run(s, 4000, 10);
    EQ(s->bad_angle, 0);
    analyze(s, 0, 1, 1, "NB2, cam back, COP/seq 4000");
    /* without a cam input the tune is refused */
    sim_cam(s, CE_TT_MIATA_VVT, off, CE_VVT_MIATA_NB, 0);
    s->c.vvt_cam_in1 = 0;
    CHECK(ce_cfg_check(&s->c) != 0);
}

/* Every crank-speed or symmetrical shape that can take a cam input, with a one-tooth
   cam in the first part of the cycle after the crank sync point (syncEnginePhase(div,
   0)): full sync, coil on plug and sequential at the right angles */
static void every_shape_cam(void)
{
    sim *s = &S;
    ce_tcam_cfg k;
    int type, cam, ran = 0, div;
    p_s32 cs;

    for (type = 0; type < CE_TT_COUNT; type++)
        for (cam = 0; cam < 2; cam++) {
            sim_cam(s, type, 500L, CE_VVT_SINGLE_TOOTH, 0);
            s->c.trig_rf_cam = (p_u8)cam;
            s->c.trig_rf_teeth = 36;
            s->c.trig_rf_skip = 1;
            ce_tcam_cfg_tune(&k, &s->c);
            if (ce_trigrf_check(type, cam, 36, 1, 4, &k, &chk_scr) != 0)
                continue;
            ce_engine_init(&s->e, &s->c);
            div = s->e.trig.rf.div;
            if (div == 1)
                continue;                 /* no use for the cam */
            if (cam == 1) {
                /* the operation mode matters only to the wheels that may be on either
                   shaft: run the others once */
                static ce_trig t0;
                ce_trig_init(&t0, CE_TRIG_RUSEFI, 0, 0, 0, 0);
                if (ce_trig_rusefi(&t0, type, 0, 36, 1) == 0 && t0.rf.div == div &&
                    t0.rf.len == s->e.trig.rf.len)
                    continue;
            }
            if (!sim_start(s))
                continue;
            if (!pat_lib(s, 500L)) {
                CHECK(0);
                continue;
            }
            cs = crank_sync(s);
            add_cam(s, -1, cs + CE_CYCLE / (p_s32)div / 2);
            resume(s);
            {
                int f0 = t_fail;
                steady(s, 3000, 1, ce_tt_name(type));
                if (t_fail != f0)
                    printf("  ^ rusEFI trigger %d %s (%s) + one-tooth cam\n", type, ce_tt_name(type),
                           cam ? "cam" : "crank");
            }
            ran++;
        }
    t_mix_u32((p_u32)ran);
    CHECK(ran >= 30);
}

/* Every shape cefi accepts, on 4 cylinders, from the library's own edges at 5 deg after
   TDC: sync, the rpm, and every position, spark and squirt. Shapes on half sync run
   wasted spark and batch fuel, the others coil on plug and sequential. */
static void every_shape(void)
{
    sim *s = &S;
    int type, cam, ran = 0, refused = 0, full;
    const char *why;

    for (type = 0; type < CE_TT_COUNT; type++)
        for (cam = 0; cam < 2; cam++) {
            why = ce_trigrf_check(type, cam, 36, 1, 4, 0, &chk_scr);
            if (cam == 1) {
                /* the operation mode matters only to the wheels that may be on either
                   shaft: the others run once */
                static ce_trig t0;
                int m0 = -1, m1 = -1;
                ce_trig_init(&t0, CE_TRIG_RUSEFI, 0, 0, 0, 0);
                if (ce_trig_rusefi(&t0, type, 0, 36, 1) == 0)
                    m0 = t0.rf.s.mode;
                if (ce_trig_rusefi(&t0, type, 1, 36, 1) == 0)
                    m1 = t0.rf.s.mode;
                if (m0 == m1)
                    continue;
            }
            if (why) {
                refused++;
                continue;
            }
            sim_init(s, type, cam, 500L);
            s->c.trig_rf_teeth = 36;
            s->c.trig_rf_skip = 1;
            set_order(&s->c, 4, "1342");
            if (!sim_start(s))
                continue;
            full = s->e.trig.rf.div == 1;
            if (full) {
                s->c.ign_mode = CE_IGN_COP;
                s->c.inj_mode = CE_INJ_SEQ;
            }
            if (!pat_lib(s, 500L)) {
                CHECK(0);
                continue;
            }
            resume(s);
            {
                int f0 = t_fail;
                steady(s, 3000, full, ce_tt_name(type));
                if (t_fail != f0)
                    printf("  ^ rusEFI trigger %d %s (%s)\n", type, ce_tt_name(type), cam ? "cam" : "crank");
            }
            ran++;
        }
    /* the 104 numbers minus the unused ones and those ce_trigrf_check refuses
       (symmetrical crank shapes, two-stroke, no single sync tooth) */
    t_mix_u32((p_u32)ran);
    t_mix_u32((p_u32)refused);
    CHECK(ran >= 80);
}

/* The way from each event to the next reported one (ce_trigrf_next_gap, worked out at each edge)
   for every shape on both shafts, two-stroke too, the shapes without a sync tooth included: over 0
   and at most a cycle, the phase of the next event reached, and the reported events together go
   round the cycle once. The custom wheel is 36-1 and then 140-0,
   the most events the tables hold. */
static void next_gaps(void)
{
    static ce_trig t;
    ce_tsk_cfg k;
    int type, m, i, n, step, shapes = 0, bad = 0, most = 0;
    p_s32 gap, sum;

    for (type = 0; type < CE_TT_COUNT; type++)
        for (m = 0; m < 6; m++) {
            ce_tsk_defaults(&k);
            k.allow_no_sync = 1;
            k.two_stroke = (p_u8)(m % 3 == 2);
            ce_trig_init(&t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
            if (ce_trig_rusefi_tsk(&t, type, m % 3 == 1, m < 3 ? 36 : 140, m < 3 ? 1 : 0, &k) != 0)
                continue;
            shapes++;
            if (t.rf.len > most)
                most = t.rf.len;
            step = t.rf.s.only_rising ? 2 : 1;
            sum = 0;
            for (i = 0; i < t.rf.len; i++) {
                gap = ce_trigrf_next_gap(&t.rf, i);
                n = i + step;
                if (n >= t.rf.len)
                    n -= t.rf.len;
                if (ce_trigrf_phase(&t.rf, i) < 0 || ce_trigrf_phase(&t.rf, i) >= t.rf.cyc)
                    bad++;
                if (gap <= 0 || gap > t.rf.cyc || (ce_trigrf_phase(&t.rf, i) + gap) % t.rf.cyc != ce_trigrf_phase(&t.rf, n))
                    bad++;
                if (i % step == 0)
                    sum += gap;
            }
            if (sum != t.rf.cyc) {
                bad++;
                printf("  ^ rusEFI trigger %d %s: the gaps add up to %ld\n", type, ce_tt_name(type), (long)sum);
            }
            t_mix_u32((p_u32)sum);
        }
    EQ(bad, 0);
    CHECK(shapes >= 200);
    EQ(most, 2 * CE_TW_MAX_PHASE);
}

/* ---------------------------------------------------------------- decoder level */

static void decoder(void)
{
    static ce_trig t;
    static ce_cfg c;
    p_u32 now = 1000u;
    int i, k, r;

    /* 60-2 at 6000 rpm (6 deg = 166.7 us), rising edges at 167 / 500 us */
    ce_trig_init(&t, CE_TRIG_RUSEFI, 1000, 0, 0, 0);
    EQ(ce_trig_rusefi(&t, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0), 0);
    EQ(t.rf.size, 116);
    EQ(t.rf.len, 232);
    EQ(t.rf.div, 2);
    EQ(ce_trigrf_phase(&t.rf, 0), 0);
    EQ(ce_trigrf_next_gap(&t.rf, 0), 600);      /* a fall has its rise's angle: next is a rise */
    EQ(ce_trigrf_phase(&t.rf, 2), 600);
    EQ(ce_trigrf_next_gap(&t.rf, 114), 1800);   /* across the gap */
    EQ(ce_trigrf_phase(&t.rf, 116), 36000);              /* the second turn */
    for (i = 0; i < 3 * 58; i++) {
        k = i % 58;
        now += k == 0 ? 500u : 167u;
        r = ce_trig_edge(&t, 0, 1, now);
        ce_trig_edge(&t, 0, 0, now + 80u);
    }
    /* the first gap only gives the decoder its sync point; the second one counts */
    EQ(t.sync, CE_SYNC_HALF);
    EQ(t.period, CE_REV);
    EQ(t.angle, 1000 + 57 * 600);
    EQ(t.next, t.angle + 1800);
    EQ(r, CE_TRIG_TOOTH);
    NEAR((long)ce_trig_rpm(&t), 6000L, 30L);
    EQ(t.errors, 0);
    EQ(t.syncs, 1);
    now += 500u;
    EQ(ce_trig_edge(&t, 0, 1, now), CE_TRIG_TOOTH);
    EQ(t.angle, 1000);
    /* falls are not decoded (useOnlyRisingEdges), and a repeated level is not an edge */
    EQ(ce_trig_edge(&t, 0, 0, now + 80u), CE_TRIG_NOTHING);
    EQ(ce_trig_edge(&t, 0, 0, now + 90u), CE_TRIG_NOTHING);
    EQ(t.noise, 0);
    /* a doubled edge 0.1 deg after the tooth: noise */
    EQ(ce_trig_edge(&t, 0, 1, now + 3u), CE_TRIG_NOTHING);
    EQ(t.noise, 1);
    ce_trig_edge(&t, 0, 0, now + 110u);
    now += 167u;
    EQ(ce_trig_edge(&t, 0, 1, now), CE_TRIG_TOOTH);
    EQ(t.angle, 1600);
    /* a stop */
    EQ(ce_trig_timeout(&t, now + 600000UL), 1);
    EQ(t.sync, CE_SYNC_NONE);
    EQ(t.rf.d.synced, 0);

    /* the Miata NA through rusEFI's decoder, both edges and the cam level: full sync */
    ce_trig_init(&t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    EQ(ce_trig_rusefi(&t, CE_TT_MAZDA_MIATA_NA, 0, 0, 0), 0);
    EQ(t.rf.div, 1);
    CHECK(t.rf.s.need_second);

    /* the NB2 crank (symmetrical, 4 per cycle): no position without the cam phase */
    ce_trig_init(&t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    EQ(ce_trig_rusefi(&t, CE_TT_MIATA_VVT, 0, 0, 0), 0);
    EQ(t.rf.div, 4);
    now = 1000u;
    for (i = 0; i < 40; i++) {
        now += (i % 2) ? 5833u : 9167u;   /* 70 / 110 deg at 2000 rpm */
        EQ(ce_trig_edge(&t, 0, 1, now), CE_TRIG_NOTHING);
        ce_trig_edge(&t, 0, 0, now + 200u);
    }
    EQ(t.sync, CE_SYNC_NONE);
    CHECK(t.rf.d.synced);
    NEAR((long)ce_trig_rpm(&t), 2000L, 20L);   /* the speed is known all the same */
    /* the cam phase decoder names the quarter: full sync */
    (void)ce_tcam_sync_phase(&t.rf.cam, 4, 1);
    EQ(t.rf.d.sync_counter % 4, 1);
    now += 5833u;
    EQ(ce_trig_edge(&t, 0, 1, now), CE_TRIG_TOOTH);
    EQ(t.sync, CE_SYNC_FULL);
    EQ(t.period, CE_CYCLE);

    /* not usable shapes: no edge ever gives a position */
    ce_trig_init(&t, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    EQ(ce_trig_rusefi(&t, CE_TT_TOOTHED_WHEEL, 0, 0, 0), -1);
    EQ(ce_trig_rusefi(&t, CE_TT_COUNT, 0, 0, 0), -1);
    EQ(ce_trig_rusefi(&t, CE_TT_ARCTIC_CAT, 0, 0, 0), -1);     /* two-stroke */
    for (i = 0; i < 20; i++)
        EQ(ce_trig_edge(&t, 0, i & 1, 1000u + (p_u32)i * 100u), CE_TRIG_NOTHING);
    EQ(t.sync, CE_SYNC_NONE);

    /* the sync counter stays in range, and its residues stay right */
    t.rf.d.sync_counter = 29999;
    ce_tdec_inc_sync(&t.rf.d);
    EQ(t.rf.d.sync_counter, 30000);
    ce_tdec_inc_sync(&t.rf.d);
    EQ(t.rf.d.sync_counter, 121);
    EQ(30001 % 120, 121 % 120);

    /* the tune */
    ce_cfg_defaults(&c);
    c.trigger_type = CE_TRIG_RUSEFI;
    c.trig_rusefi = CE_TT_TOOTHED_WHEEL_60_2;
    CHECK(ce_cfg_check(&c) == 0);
    c.trig_rusefi = CE_TT_COUNT;
    CHECK(ce_cfg_check(&c) != 0);
    c.trig_rusefi = CE_TT_TOOTHED_WHEEL;
    CHECK(ce_cfg_check(&c) != 0);                 /* no teeth */
    c.trig_rf_teeth = 36;
    c.trig_rf_skip = 1;
    CHECK(ce_cfg_check(&c) == 0);
    c.trig_rf_skip = 40;
    CHECK(ce_cfg_check(&c) != 0);
    c.trig_rf_teeth = 300;                        /* more teeth than a shape holds */
    c.trig_rf_skip = 2;
    CHECK(ce_cfg_check(&c) != 0);
    c.trig_rf_teeth = 36;
    c.trig_rf_cam = 2;
    CHECK(ce_cfg_check(&c) != 0);
    c.trig_rf_cam = 0;
    c.trig_rusefi = CE_TT_MIATA_VVT;              /* needs the cam phase */
    CHECK(ce_cfg_check(&c) != 0);
    c.trig_rusefi = CE_TT_ARCTIC_CAT;             /* two-stroke */
    CHECK(ce_cfg_check(&c) != 0);
    c.trig_rusefi = CE_TT_GM_7X;                  /* crank: half sync, even cylinders */
    CHECK(ce_cfg_check(&c) == 0);
    set_order(&c, 3, "123");
    c.ign_mode = CE_IGN_COP;
    CHECK(ce_cfg_check(&c) != 0);
    c.trig_rusefi = CE_TT_MITSU_4G63_CAM;         /* cam: full sync */
    CHECK(ce_cfg_check(&c) == 0);
    c.trigger_type = CE_TRIG_RUSEFI + 1;
    CHECK(ce_cfg_check(&c) != 0);

    /* custom wheel counts all over the range: a usable shape or a refusal, never a
       crash (the sanitizer build runs this too) */
    for (i = 0; i <= 300; i += 13)
        for (k = 0; k <= 8; k++) {
            int sk = k < 6 ? k : k == 6 ? i - 1 : k == 7 ? i : i + 1;
            if (sk < 0)
                continue;
            r = ce_trigrf_check(CE_TT_TOOTHED_WHEEL, k & 1, i, sk, 4, 0, &chk_scr) == 0;
            t_mix_u32((p_u32)(i * 1000 + sk * 2 + r));
        }
}

/* ---------------------------------------------------------------- spark outputs */

/* Translated from rusEFI unit_tests/tests/ignition_injection/test_spark_outputs.cpp
 * (SparkOutputs.AdvanceStepLargerThanDwellAngle) at 4185dc5, (C) rusEFI contributors,
 * GPL v3. A crank-mounted 36-2 at 1450 rpm, wasted spark, 4 cylinders, dwell 1.9 ms,
 * advance 12 deg; after 20 revolutions the advance jumps to 35 deg: a step of 23 deg,
 * more than the dwell angle (1.9 ms at 1450 rpm is 16.5 deg). Every coil keeps firing once
 * per charge, at the angle asked for, with the dwell it was planned with.
 * Differences: rusEFI's wasted spark counts 4 ignition events per 720 degrees (each
 * cylinder's event drives the coil's two sparks); cefi charges each of the two coils
 * once per crank turn, so the period is 360 degrees and a coil fires once per turn
 * (rusEFI: (4 + 8) / 2 sparks per cylinder event in 12 revolutions; cefi 12 per coil).
 * rusEFI's overdwell backup and warning counter have no cefi counterpart (cefi's coil
 * on and off are one pair); the checks that stand for them are the order checks. */
static void spark_step(void)
{
    sim *s = &S;
    const p_u32 rpm = 1450u;
    const p_s32 old_adv = 1200L, new_adv = 3500L, period = CE_REV;
    p_u32 e0, sy0;
    int i, o, mark, settled_mark, ign, errs = 0;
    p_s32 old_angle[CE_NCYL_MAX], want, got, d, dwell_ms10;
    int have_old[CE_NCYL_MAX], sparks[CE_NCYL_MAX], settled[CE_NCYL_MAX];
    int charging[CE_NCYL_MAX];
    p_u32 on_t[CE_NCYL_MAX];

    sim_init(s, CE_TT_TOOTHED_WHEEL_36_2, 0, 0L);
    set_order(&s->c, 4, "1342");
    s->c.ign_mode = CE_IGN_WASTED;
    for (i = 0; i < 8; i++)
        s->c.dwell[i] = 1900;                   /* setArrayValues(sparkDwellValues, 1.9) */
    for (i = 0; i < (int)(sizeof(s->c.ign) / sizeof(s->c.ign[0])); i++)
        s->c.ign[i] = (p_s16)(old_adv / 10L);    /* setWholeTimingTable(12) */
    if (!sim_start(s))
        return;
    if (!pat_lib(s, 0L)) {
        CHECK(0);
        return;
    }
    resume(s);
    run(s, 250, 4);
    ramp(s, 250, rpm);
    run(s, rpm, 4);
    s->n = 0;
    s->bad_order = 0;
    run(s, rpm, 10);                            /* 20 revolutions */
    NEAR((long)ce_trig_rpm(&s->e.trig), (long)rpm, 1L);
    CHECK(s->e.trig.sync != CE_SYNC_NONE);
    dwell_ms10 = (p_s32)s->e.cur.dwell_us;
    EQ(dwell_ms10, 1900);

    /* where each coil sparks before the step: the reference for the angle check */
    memset(have_old, 0, sizeof(have_old));
    for (i = 0; i < s->n; i++)
        if (CE_IS_IGN(s->lo[i]) && !s->lon[i]) {
            old_angle[s->lo[i] - CE_OUT_IGN1] = s->la[i];
            have_old[s->lo[i] - CE_OUT_IGN1] = 1;
        }

    mark = s->n;
    e0 = s->e.trig.errors;
    sy0 = s->e.trig.syncs;
    for (i = 0; i < (int)(sizeof(s->c.ign) / sizeof(s->c.ign[0])); i++)
        s->c.ign[i] = (p_s16)(new_adv / 10L);   /* setWholeTimingTable(35) */
    run(s, rpm, 2);                             /* revolutionsToSettle = 4 */
    settled_mark = s->n;
    run(s, rpm, 4);                             /* revolutionsSettled = 8 */

    /* no trigger errors, sync kept, no queue loss, no coil switched on twice */
    EQ(s->e.trig.errors, e0);
    EQ(s->e.trig.syncs, sy0);
    CHECK(s->e.trig.sync != CE_SYNC_NONE);
    EQ(s->e.q.dropped, 0);
    EQ(s->bad_order, 0);

    memset(sparks, 0, sizeof(sparks));
    memset(settled, 0, sizeof(settled));
    memset(charging, 0, sizeof(charging));
    ign = 0;
    for (i = 0; i < s->n; i++) {
        o = s->lo[i];
        if (!CE_IS_IGN(o))
            continue;
        o -= CE_OUT_IGN1;
        if (s->lon[i]) {
            CHECK(!charging[o]);                /* charged twice */
            charging[o] = 1;
            on_t[o] = s->lt[i];
            continue;
        }
        /* nothing fired twice, and no spark without charge */
        CHECK(charging[o]);
        charging[o] = 0;
        if (i < mark)
            continue;
        sparks[o]++;
        ign++;
        d = (p_s32)ce_time_since(s->lt[i], on_t[o]);
        CHECK(d > dwell_ms10 * 3 / 4);          /* > 0.75 dwell */
        CHECK(d < dwell_ms10 * 18 / 10);        /* < 1.8 dwell */
        if (i >= settled_mark) {
            /* once the step has gone through, every spark is where it was asked for:
               the angle moved by 35 - 12 deg (rusEFI: within 0.5 deg) */
            settled[o]++;
            CHECK(have_old[o]);
            got = ce_wrap(old_angle[o] - s->la[i] + period / 2, period) - period / 2;
            want = new_adv - old_adv;
            if (got > want + 50 || got < want - 50)
                errs++;
        }
    }
    EQ(errs, 0);
    /* the two wasted-spark coils fire once per turn: 12 revolutions after the step, 8
       once settled (rusEFI: 6 and 4 per cylinder event, once per cycle) */
    EQ(ign, 24);
    for (i = 0; i < 4; i++)
        if (sparks[i] != 0) {
            NEAR(sparks[i], 12, 1);
            NEAR(settled[i], 8, 1);
        }
    t_mix_u32((p_u32)ign);
    t_mix_u32((p_u32)s->e.trig.syncs);
}

void test_trigrf(void)
{
    decoder();
    next_gaps();
    spark_step();
    engine_4g63();
    engine_60_2();
    engine_36_2_2_2();
    phase_hook();
    trouble();
    noise();
    every_shape();
    engine_cam_60_2();
    engine_cam_nb2();
    every_shape_cam();
}
