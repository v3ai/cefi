/* test_engine.c - the engine core driven by simulated Miata crank/cam signals.
 *
 * Everything is integer microseconds and centidegrees, so the run is identical on
 * every platform (main.c prints a digest of all output actions). */
#include <string.h>
#include "t.h"
#include "ce_engine.h"
#include "ce_stim.h"
#include "ce_trigtab.h"
#include "ce_p2_sens.h"
#include "ce_err.h"

/* the patterns are the shared ones in ce_stim.c, which the bench firmware plays too */
typedef ce_stim_edge pat_edge;

#define MAXLOG 6000
#define MAXPAT CE_STIM_MAXEDGE

typedef struct sim {
    ce_cfg c;
    ce_engine e;
    pat_edge pat[MAXPAT];
    int npat;
    /* motion: the engine is at absolute angle ang0 at time t_ang0, turning at us_cycle */
    p_s32 ang0;
    p_u32 t_ang0, us_cycle;
    p_u32 now, next_slow;
    int pi;          /* next pattern edge */
    p_s32 cyc;       /* cycle of that edge */
    /* log */
    int n;
    p_u32 lt[MAXLOG];
    p_s32 la[MAXLOG];
    unsigned char lo[MAXLOG], lon[MAXLOG];
    int on[CE_NOUT];
    p_u32 on_since[CE_NOUT];
    p_u32 max_coil_on;
    int bad_order;
    p_u16 adc[CE_NAN];
    /* checks for the table shapes: every position the decoder reports is compared with
       the simulated engine's real angle */
    int chk_ang, bad_angle, good_angle;
    int rises, lose_at, drop_fall;      /* lose the lose_at-th crank rise and its fall */
} sim;

static sim S;

static p_u16 counts(p_s32 mv, p_s32 div)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)div);
}

static void take(sim *s, const ce_stim_pat *p)
{
    int i;

    for (i = 0; i < p->n; i++)
        s->pat[i] = p->e[i];
    s->npat = p->n;
}

/* order a hand-built pattern by angle (the table-shape tests build theirs edge by edge) */
static void sort_pat(sim *s)
{
    int i, j;

    for (i = 1; i < s->npat; i++) {
        pat_edge x = s->pat[i];
        j = i;
        while (j > 0 && s->pat[j - 1].ang > x.ang) {
            s->pat[j] = s->pat[j - 1];
            j--;
        }
        s->pat[j] = x;
    }
}

static void pat_na(sim *s)
{
    ce_stim_pat p;

    ce_stim_pat_na(&p);
    take(s, &p);
}

static void pat_nb(sim *s, p_s32 cam_sync, p_s32 vvt)
{
    ce_stim_pat p;

    ce_stim_pat_nb(&p, cam_sync, vvt);
    take(s, &p);
}

/* cam < 0: no cam tooth */
static void pat_wheel(sim *s, int n, int m, int on_cam, p_s32 off, p_s32 cam, p_s32 vvt)
{
    ce_stim_pat p;

    EQ(ce_stim_pat_wheel(&p, n, m, on_cam, off, cam, vvt), 0);
    take(s, &p);
}

static void sim_init(sim *s, int nb)
{
    memset(s, 0, sizeof(*s));
    ce_cfg_defaults(&s->c);
    if (nb)
        s->c.trigger_type = CE_TRIG_NB;
    s->c.ase_time = 0;                  /* steady fuel, so every pulse can be checked */
    s->now = 1000000UL;                 /* not 0, to exercise the clock */
    s->next_slow = s->now;
    s->t_ang0 = s->now;
    s->ang0 = 1000;                     /* engine stopped at 10 deg ATDC 1 */
    s->adc[CE_AN_VBAT] = counts(14000, 5853);
    s->adc[CE_AN_VIGN] = counts(14000, 5853);
    s->adc[CE_AN_MAP] = counts(457, 1560);      /* 40 kPa */
    s->adc[CE_AN_CLT] = counts(523, 1560);      /* 80 C */
    s->adc[CE_AN_IAT] = counts(2198, 1560);     /* 20 C */
    s->adc[CE_AN_TPS] = counts(500, 1560);
}

static void sim_start(sim *s)
{
    ce_engine_init(&s->e, &s->c);
    /* first pattern edge after the start angle */
    s->cyc = 0;
    s->pi = 0;
    while (s->pi < s->npat && s->pat[s->pi].ang <= s->ang0)
        s->pi++;
    if (s->pi == s->npat) {
        s->pi = 0;
        s->cyc = 1;
    }
}

static p_s32 abs_edge(const sim *s)
{
    return s->cyc * CE_CYCLE + s->pat[s->pi].ang;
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
        s->bad_order++;                 /* switched on twice */
    if (s->on[o] && !a->on && o >= CE_OUT_IGN1 && o <= CE_OUT_IGN4) {
        p_u32 d = ce_time_since(a->t, s->on_since[o]);
        if (d > s->max_coil_on)
            s->max_coil_on = d;
    }
    if (a->on && !s->on[o])
        s->on_since[o] = a->t;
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
    if (CE_IS_MAPW(o))                  /* what the platform does with a MAP window (not a pin) */
        ce_p2_sens_mapw(&s->e, o - CE_OUT_MAPW(0), a->on, a->t);
}

/* give the pattern's next edge to the engine (or lose it, see lose_at) */
static void feed_edge(sim *s, p_u32 te)
{
    int ch = s->pat[s->pi].ch, lvl = s->pat[s->pi].lvl, r;
    p_s32 d;

    if (ch == 0 && lvl == 1 && ++s->rises == s->lose_at) {
        s->drop_fall = 1;
        return;
    }
    if (ch == 0 && lvl == 0 && s->drop_fall) {
        s->drop_fall = 0;
        return;
    }
    r = ce_engine_edge(&s->e, ch, lvl, te);
    if (s->chk_ang && r == CE_TRIG_TOOTH) {
        d = ce_wrap(s->e.trig.angle - angle_at(s, te) + s->e.trig.period / 2, s->e.trig.period) -
            s->e.trig.period / 2;
        if (d > 30 || d < -30)
            s->bad_angle++;
        else
            s->good_angle++;
    }
}

/* run until time `until`, feeding edges, popping actions, running the slow loop */
static void run_until(sim *s, p_u32 until, int edges)
{
    ce_act a;
    p_u32 tq, te;
    int edge_due;

    for (;;) {
        edge_due = 0;
        te = until;
        if (edges && s->us_cycle) {
            p_u32 tn = time_of(s, abs_edge(s));
            if (!ce_time_before(until, tn)) {
                te = tn;
                edge_due = 1;
            }
        }
        /* actions and slow ticks due up to te */
        for (;;) {
            p_bool hq = ce_q_next(&s->e.q, &tq);
            if (hq && !ce_time_before(te, tq) && !ce_time_before(s->next_slow, tq)) {
                ce_q_pop_due(&s->e.q, tq, &a);
                do_action(s, &a);
            } else if (!ce_time_before(te, s->next_slow)) {
                s->now = s->next_slow;
                ce_engine_slow(&s->e, (p_u32)((s->now - 1000000UL) / 1000u), s->now, s->adc);
                if (ce_p2_sens_map_ch(&s->e) > 0)     /* the fast ADC, a scan per ms */
                    ce_p2_sens_map_adc(&s->e, s->adc[ce_p2_sens_map_ch(&s->e) - 1]);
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

/* turn at `rpm` for `cycles` engine cycles */
static void run(sim *s, p_u32 rpm, int cycles)
{
    p_s32 a_now;
    p_u32 end;

    if (s->us_cycle) {
        /* re-anchor the motion at the current time and angle */
        a_now = s->ang0 + (p_s32)ce_udiv_round((p_u64)ce_time_since(s->now, s->t_ang0) * CE_CYCLE,
                                               (p_u64)s->us_cycle);
        s->ang0 = a_now;
        s->t_ang0 = s->now;
    }
    s->us_cycle = ce_udiv_round((p_u64)120000000UL, (p_u64)rpm);
    end = s->now + s->us_cycle * (p_u32)cycles;
    run_until(s, end, 1);
}

/* change speed by about 5 % per engine cycle */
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

/* expected compression TDC of cylinder k from the tune's firing order (even fire) */
static p_s32 want_tdc(const ce_cfg *c, int k)
{
    int i;
    for (i = 0; i < c->cylinders; i++)
        if (c->firing_order[i] == k + 1)
            return (p_s32)i * CE_CYCLE / (p_s32)c->cylinders;
    return -1;
}

/* check every action logged after log index `from` against the expected angles */
static void analyze(sim *s, int from, int cop, int seq, const char *what)
{
    const ce_targets *g = &s->e.cur;
    int i, j, fires = 0, squirts = 0, bad_ang = 0, bad_dwell = 0, bad_pw = 0, bad_end = 0;
    p_s32 evp, tdc, want, got, d;

    for (i = from; i < s->n; i++) {
        int o = s->lo[i];
        if (s->lon[i] || !(CE_IS_INJ(o) || CE_IS_IGN(o)))
            continue;                   /* tach and knock windows are checked elsewhere */
        for (j = i - 1; j >= 0 && !(s->lo[j] == o && s->lon[j]); j--)
            ;
        if (j < from)
            continue;
        if (CE_IS_IGN(o)) {
            /* cop: 0 wasted spark, 1 coil on plug, 2 one coil at every TDC */
            evp = cop == 2 ? CE_CYCLE / (p_s32)s->c.cylinders : cop ? CE_CYCLE : CE_REV;
            tdc = cop == 2 ? 0 : want_tdc(&s->c, o - CE_OUT_IGN1);
            want = ce_wrap(tdc - g->adv, evp);
            got = ce_wrap(s->la[i], evp);
            d = ce_wrap(got - want + evp / 2, evp) - evp / 2;
            if (d > 15 || d < -15) {
                if (!bad_ang)
                    printf("  %s: IGN%d fired at %ld cdeg, want %ld\n", what, o - CE_OUT_IGN1 + 1,
                           (long)got, (long)want);
                bad_ang++;
            }
            d = (p_s32)ce_time_since(s->lt[i], s->lt[j]) - (p_s32)g->dwell_us;
            if (d > 3 || d < -3) {
                if (!bad_dwell)
                    printf("  %s: dwell %ld us, want %ld\n", what,
                           (long)ce_time_since(s->lt[i], s->lt[j]), (long)g->dwell_us);
                bad_dwell++;
            }
            fires++;
        } else {
            /* injector: width and end angle */
            d = (p_s32)ce_time_since(s->lt[i], s->lt[j]) - (p_s32)s->e.squirt_us;
            if (d > 1 || d < -1) {
                if (!bad_pw)
                    printf("  %s: INJ%d %ld us, want %ld\n", what, o + 1,
                           (long)ce_time_since(s->lt[i], s->lt[j]), (long)s->e.squirt_us);
                bad_pw++;
            }
            evp = seq ? CE_CYCLE : CE_REV;
            tdc = s->c.inj_mode == CE_INJ_SIMUL && !seq ? 0 : want_tdc(&s->c, o);
            want = ce_wrap(tdc - g->inj_end, evp);
            got = ce_wrap(s->la[i], evp);
            d = ce_wrap(got - want + evp / 2, evp) - evp / 2;
            if (d > 15 || d < -15) {
                if (!bad_end)
                    printf("  %s: INJ%d closed at %ld cdeg, want %ld\n", what, o + 1,
                           (long)got, (long)want);
                bad_end++;
            }
            squirts++;
        }
    }
    if (fires < 9 || squirts < 9)
        printf("  %s: %d sparks, %d squirts\n", what, fires, squirts);
    CHECK(fires >= 9);
    CHECK(squirts >= 9);
    EQ(bad_ang, 0);
    EQ(bad_dwell, 0);
    EQ(bad_pw, 0);
    EQ(bad_end, 0);
    EQ(s->bad_order, 0);
}

static int count_out(const sim *s, int from, int out, int on)
{
    int i, n = 0;
    for (i = from; i < s->n; i++)
        if (s->lo[i] == out && s->lon[i] == on)
            n++;
    return n;
}

void test_trig(void)
{
    ce_trig t;
    int i;
    p_u32 now = 0;

    /* NA: a rising SGT edge with SGC low gives 360-degree sync at once */
    ce_trig_init(&t, CE_TRIG_NA_CAS, 0, 0, 0, 0);
    ce_trig_edge(&t, 0, 1, now);
    EQ(t.sync, CE_SYNC_HALF);
    EQ(t.angle, 11845);
    /* the next fall (SGC still low) keeps half sync; with SGC high it is unique */
    ce_trig_edge(&t, 0, 0, now += 10000u);
    EQ(t.sync, CE_SYNC_HALF);
    ce_trig_edge(&t, 1, 1, now += 9000u);
    ce_trig_edge(&t, 0, 1, now += 1000u);
    EQ(t.sync, CE_SYNC_HALF);
    ce_trig_edge(&t, 0, 0, now += 10000u);
    EQ(t.sync, CE_SYNC_FULL);
    EQ(t.angle, 36890);
    EQ(t.errors, 0);

    /* NB: crank alone never syncs */
    ce_trig_init(&t, CE_TRIG_NB, 0, 9000, 0, 0);
    for (i = 0; i < 40; i++) {
        ce_trig_edge(&t, 0, 1, now += (i % 2) ? 7000u : 11000u);
        ce_trig_edge(&t, 0, 0, now + 100u);
    }
    EQ(t.sync, CE_SYNC_NONE);
    EQ(ce_trig_timeout(&t, now + 600000UL), 1);
}

/* one engine layout on the NA trigger (any even-fire layout runs on any wheel that
   gives 720-degree sync): run up to rpm, then check every spark and squirt */
static void layout(int n, const char *order, int ign, int inj, p_u32 rpm, const char *what)
{
    sim *s = &S;
    int mark, k, coils = 0, want;

    sim_init(s, 0);
    pat_na(s);
    s->c.cylinders = (p_u8)n;
    memset(s->c.firing_order, 0, sizeof(s->c.firing_order));
    for (k = 0; k < n; k++)
        s->c.firing_order[k] = (p_u8)(order[k] - (order[k] <= '9' ? '0' : 'A' - 10));
    s->c.ign_mode = (p_u8)ign;
    s->c.inj_mode = (p_u8)inj;
    if (ce_cfg_check(&s->c)) {
        printf("  %s: tune refused: %s\n", what, ce_cfg_check(&s->c));
        CHECK(0);
        return;
    }
    sim_start(s);
    run(s, 250, 3);
    ramp(s, 250, rpm);
    run(s, rpm, 10);
    mark = s->n;
    run(s, rpm, 10);
    analyze(s, mark, ign == CE_IGN_SINGLE ? 2 : ign == CE_IGN_COP, inj == CE_INJ_SEQ, what);
    /* sparks per coil over 10 cycles */
    for (k = 0; k < CE_NCYL_MAX; k++) {
        int got = count_out(s, mark, CE_OUT_IGN(k), 0);
        if (ign == CE_IGN_COP)
            want = k < n ? 10 : 0;
        else if (ign == CE_IGN_SINGLE)
            want = k == 0 ? 10 * n : 0;
        else
            want = -1;                    /* wasted: checked below */
        if (want >= 0 && (got < want - 1 || got > want + 1)) {
            printf("  %s: IGN%d fired %d times, want %d\n", what, k + 1, got, want);
            CHECK(0);
        }
        if (got)
            coils++;
        /* every cylinder's injector, nothing past the last cylinder */
        got = count_out(s, mark, CE_OUT_INJ(k), 0);
        want = k >= n ? 0 : inj == CE_INJ_SEQ ? 10 : 20;
        if (got < want - 1 || got > want + 1) {
            printf("  %s: INJ%d squirted %d times, want %d\n", what, k + 1, got, want);
            CHECK(0);
        }
    }
    if (ign == CE_IGN_WASTED)
        EQ(coils, n / 2);
    EQ(s->e.trig.errors, 0);
    EQ(s->e.q.dropped, 0);
    CHECK(s->max_coil_on <= (p_u32)s->c.max_dwell);
}

/* an engine on a missing-tooth wheel: off = tooth 0 angle (cdeg), cam < 0 none */
static void wheel(int n, int m, int on_cam, p_s32 off, p_s32 cam, p_s32 vvt, int cyl, const char *order,
                  int ign, int inj, p_u32 rpm, const char *what)
{
    sim *s = &S;
    int k, mark;

    sim_init(s, 0);
    s->c.trigger_type = CE_TRIG_WHEEL;
    s->c.trig_teeth = (p_u8)n;
    s->c.trig_missing = (p_u8)m;
    s->c.trig_on_cam = (p_u8)on_cam;
    s->c.trig_cam = cam >= 0 ? 1u : 0u;
    s->c.trigger_offset = (p_s16)(off / 10);
    s->c.cam_sync_angle = (p_s16)((cam >= 0 ? cam : 0) / 10);
    s->c.cylinders = (p_u8)cyl;
    memset(s->c.firing_order, 0, sizeof(s->c.firing_order));
    for (k = 0; k < cyl; k++)
        s->c.firing_order[k] = (p_u8)(order[k] - '0');
    s->c.ign_mode = (p_u8)ign;
    s->c.inj_mode = (p_u8)inj;
    if (ce_cfg_check(&s->c)) {
        printf("  %s: tune refused: %s\n", what, ce_cfg_check(&s->c));
        CHECK(0);
        return;
    }
    pat_wheel(s, n, m, on_cam, off, cam, vvt);
    sim_start(s);
    run(s, 250, 4);
    CHECK(s->e.trig.sync != CE_SYNC_NONE);
    ramp(s, 250, rpm);
    run(s, rpm, 10);
    mark = s->n;
    run(s, rpm, 10);
    EQ(s->e.trig.sync, (on_cam || cam >= 0) ? CE_SYNC_FULL : CE_SYNC_HALF);
    analyze(s, mark, ign == CE_IGN_SINGLE ? 2 : ign == CE_IGN_COP, inj == CE_INJ_SEQ, what);
    EQ(s->e.trig.errors, 0);
    EQ(s->e.trig.noise, 0);
    EQ(s->e.q.dropped, 0);
    CHECK(s->max_coil_on <= (p_u32)s->c.max_dwell);
    if (cam >= 0 && !on_cam)
        NEAR(s->e.trig.cam_dev, vvt, 30);
}

static void test_wheels(void)
{
    ce_trig t;
    p_u32 now = 1000u;
    int i, k;

    /* 36-1, tooth 0 at 80 deg BTDC (Ford-style), cam at 100 deg: 4 cyl COP/seq */
    wheel(36, 1, 0, -8000, 10000, 0, 4, "1342", CE_IGN_COP, CE_INJ_SEQ, 6000, "36-1+cam 6000 COP/seq");
    /* the same with the cam 20 deg late: still in sync, phase measured */
    wheel(36, 1, 0, -8000, 10000, 2000, 4, "1342", CE_IGN_COP, CE_INJ_SEQ, 3000, "36-1+cam late cam");
    /* 60-2 crank only: half sync, wasted spark and batch */
    wheel(60, 2, 0, -11400, -1, 0, 4, "1342", CE_IGN_WASTED, CE_INJ_BATCH, 7000, "60-2 7000 wasted/batch");
    /* 60-2 + cam on a V8 */
    wheel(60, 2, 0, 2000, 30000, 0, 8, "18436572", CE_IGN_COP, CE_INJ_SEQ, 6000, "60-2+cam V8 COP/seq");
    /* 36-1 on the cam: 720-degree sync from the wheel alone, I6 */
    wheel(36, 1, 1, 0, -1, 0, 6, "153624", CE_IGN_COP, CE_INJ_SEQ, 5000, "36-1 cam wheel I6 COP/seq");
    /* 12-1 + cam, 3 cylinders */
    wheel(12, 1, 0, -6000, 20000, 0, 3, "123", CE_IGN_COP, CE_INJ_SEQ, 4000, "12-1+cam 3 cyl COP/seq");
    /* 24-1 + cam, 5 cylinders on one coil */
    wheel(24, 1, 0, 1000, 5000, 0, 5, "12453", CE_IGN_SINGLE, CE_INJ_BATCH, 2000, "24-1+cam 5 cyl distributor");
    /* 4-1, the fewest useful teeth */
    wheel(4, 1, 0, 0, 20000, 0, 4, "1342", CE_IGN_COP, CE_INJ_SEQ, 3000, "4-1+cam COP/seq");

    /* decoder details on a 36-1 crank wheel at 6000 rpm (10 deg = 277.8 us); the cam
       tooth comes just after tooth 14, about 142 deg */
    ce_trig_init(&t, CE_TRIG_WHEEL, 0, 14200, 0, 0);
    ce_trig_wheel(&t, 36, 1, 0, 1);
    for (i = 0; i < 3 * 35; i++) {
        k = i % 35;
        now += (k == 0) ? 556u : 278u;  /* tooth 0 comes after the double gap */
        ce_trig_edge(&t, 0, 1, now);
        ce_trig_edge(&t, 0, 0, now + 100u);
    }
    EQ(t.sync, CE_SYNC_HALF);
    EQ(t.mt_k, 34);
    NEAR((long)ce_trig_rpm(&t), 6000L, 10L);
    EQ(t.errors, 0);
    /* a noise spike between teeth is rejected */
    ce_trig_edge(&t, 0, 1, now + 30u);
    ce_trig_edge(&t, 0, 0, now + 40u);
    EQ(t.noise, 1);
    EQ(t.sync, CE_SYNC_HALF);
    /* a lost tooth: the gap arrives where tooth 34 should be, wait - 33 teeth then a gap */
    now += 556u;
    ce_trig_edge(&t, 0, 1, now);          /* tooth 0 */
    ce_trig_edge(&t, 0, 0, now + 100u);
    for (k = 1; k < 20; k++) {
        now += 278u;
        ce_trig_edge(&t, 0, 1, now);
        ce_trig_edge(&t, 0, 0, now + 100u);
    }
    now += 556u;                          /* tooth 20 missing */
    ce_trig_edge(&t, 0, 1, now);
    ce_trig_edge(&t, 0, 0, now + 100u);
    EQ(t.errors, 1);
    CHECK(t.sync == CE_SYNC_HALF || t.sync == CE_SYNC_NONE);
    /* with the cam: full sync; then the cam stops and it falls back to half */
    for (i = 0; i < 4 * 35 + 15; i++) {
        k = i % 35;
        now += (k == 0) ? 556u : 278u;
        ce_trig_edge(&t, 0, 1, now);
        ce_trig_edge(&t, 0, 0, now + 100u);
    }
    ce_trig_edge(&t, 1, 1, now + 50u);
    ce_trig_edge(&t, 1, 0, now + 150u);
    EQ(t.sync, CE_SYNC_HALF);             /* one cam tooth could be noise */
    for (i = 0; i < 2 * 35; i++) {        /* the same place a cycle later */
        k = (i + 15) % 35;
        now += (k == 0) ? 556u : 278u;
        ce_trig_edge(&t, 0, 1, now);
        ce_trig_edge(&t, 0, 0, now + 100u);
    }
    ce_trig_edge(&t, 1, 1, now + 50u);
    ce_trig_edge(&t, 1, 0, now + 150u);
    EQ(t.sync, CE_SYNC_FULL);
    /* with full sync confirmed, a stray cam pulse half a turn out is ignored, and two
       a few degrees apart in the wrong turn do not move the phase */
    {
        p_u32 e0 = t.errors;
        int h0 = t.mt_half;
        for (i = 0; i < 35; i++) {
            k = (i + 15) % 35;
            now += (k == 0) ? 556u : 278u;
            ce_trig_edge(&t, 0, 1, now);
            ce_trig_edge(&t, 0, 0, now + 100u);
            if (i == 10) {
                ce_trig_edge(&t, 1, 1, now + 50u);
                ce_trig_edge(&t, 1, 0, now + 60u);
            }
        }
        ce_trig_edge(&t, 1, 1, now + 50u);     /* the cam position, but the other turn */
        ce_trig_edge(&t, 1, 0, now + 60u);
        ce_trig_edge(&t, 1, 1, now + 120u);
        ce_trig_edge(&t, 1, 0, now + 130u);
        EQ(t.sync, CE_SYNC_FULL);
        EQ(t.errors, e0 + 1u);
        for (i = 0; i < 35; i++) {
            k = (i + 15) % 35;
            now += (k == 0) ? 556u : 278u;
            ce_trig_edge(&t, 0, 1, now);
            ce_trig_edge(&t, 0, 0, now + 100u);
        }
        ce_trig_edge(&t, 1, 1, now + 50u);     /* the real cam tooth: agrees again */
        ce_trig_edge(&t, 1, 0, now + 150u);
        EQ(t.sync, CE_SYNC_FULL);
        EQ(t.mt_half, h0);
    }
    for (i = 0; i < 4 * 35; i++) {
        k = (i + 15) % 35;
        now += (k == 0) ? 556u : 278u;
        ce_trig_edge(&t, 0, 1, now);
        ce_trig_edge(&t, 0, 0, now + 100u);
    }
    EQ(t.sync, CE_SYNC_HALF);
    EQ(ce_trig_timeout(&t, now + 600000UL), 1);
    EQ(t.sync, CE_SYNC_NONE);
}

/* ---- table shapes. The patterns are written from each shape's description (see
   ce_trigtab.c), not from the decoder's tables. Frame: cycle angle after TDC of
   cylinder 1, pulses 5 deg wide. */

static void pulse(sim *s, p_s32 a, int ch)
{
    s->pat[s->npat].ang = ce_wrap(a, CE_CYCLE);
    s->pat[s->npat].ch = ch;
    s->pat[s->npat++].lvl = 1;
    s->pat[s->npat].ang = ce_wrap(a + 500L, CE_CYCLE);
    s->pat[s->npat].ch = ch;
    s->pat[s->npat++].lvl = 0;
}

/* tooth 0 at off (the tune's trigger_offset); vvt shifts the cam teeth */
static void pat_shape(sim *s, int id, p_s32 off, p_s32 vvt)
{
    static const p_s32 tdc[4] = { 0L, 18000L, 36000L, 54000L };   /* cylinders 1 3 2 4 */
    static const int ncam[4] = { 3, 1, 2, 1 };                    /* cam teeth per group */
    static const int sub0[4] = { -1, 0, 0, 0 };                   /* first one: x 15 deg */
    int steps[30], n = 0, r, k, c, i;
    p_s32 a;

    s->npat = 0;
    if (id == CE_SHAPE_TOYOTA_36_2) {
        /* 36 places 10 deg apart, the last two empty: 34 teeth per turn */
        for (r = 0; r < 2; r++)
            for (k = 0; k < 34; k++)
                pulse(s, off + (p_s32)r * CE_REV + (p_s32)k * (p_s32)1000, 0);
    } else if (id == CE_SHAPE_SUBARU_36_2_2_2) {
        /* steps between teeth, in 10 deg: 12 of 1, a 3, 15 of 1, a 3 and a 3 */
        for (i = 0; i < 12; i++)
            steps[n++] = 1;
        steps[n++] = 3;
        for (i = 0; i < 15; i++)
            steps[n++] = 1;
        steps[n++] = 3;
        steps[n++] = 3;
        for (r = 0; r < 2; r++) {
            a = off + (p_s32)r * CE_REV;
            for (i = 0; i < n; i++) {
                pulse(s, a, 0);
                a += (p_s32)steps[i] * (p_s32)1000;
            }
        }
    } else {
        /* crank teeth 97, 65 and 10 deg before each TDC; cam teeth at TDC + 20 deg:
           3 (15 deg apart, centred), 1, 2 (the 20 and the 35) and 1 */
        for (c = 0; c < 4; c++) {
            pulse(s, tdc[c] - 9700L, 0);
            pulse(s, tdc[c] - 6500L, 0);
            pulse(s, tdc[c] - 1000L, 0);
            for (k = 0; k < ncam[c]; k++)
                pulse(s, tdc[c] + (p_s32)2000 + (p_s32)1500 * (p_s32)(sub0[c] + k) + vvt, 1);
        }
    }
    sort_pat(s);
}

static int shape_full(int id)
{
    return id == CE_SHAPE_SUBARU_6_7;
}

static p_s32 shape_off(int id)
{
    return id == CE_SHAPE_SUBARU_6_7 ? -9700L : -8000L;
}

static void shape_setup(sim *s, int id, p_s32 vvt, int cyl, const char *order, int ign, int inj)
{
    int k;

    sim_init(s, 0);
    s->c.trigger_type = CE_TRIG_SHAPE;
    s->c.trig_shape = (p_u8)id;
    s->c.trigger_offset = (p_s16)(shape_off(id) / 10);
    s->c.cylinders = (p_u8)cyl;
    memset(s->c.firing_order, 0, sizeof(s->c.firing_order));
    for (k = 0; k < cyl; k++)
        s->c.firing_order[k] = (p_u8)(order[k] - '0');
    s->c.ign_mode = (p_u8)ign;
    s->c.inj_mode = (p_u8)inj;
    if (ce_cfg_check(&s->c)) {
        printf("  shape %d: tune refused: %s\n", id, ce_cfg_check(&s->c));
        CHECK(0);
    }
    pat_shape(s, id, shape_off(id), vvt);
    s->chk_ang = 1;
    sim_start(s);
}

/* continue the motion after the pattern in s->pat changed, or time passed without
   edges: find the next edge */
static void resume(sim *s)
{
    p_s32 a = s->ang0 + (p_s32)ce_udiv_round((p_u64)ce_time_since(s->now, s->t_ang0) * CE_CYCLE,
                                              (p_u64)s->us_cycle);
    p_s32 w = a % CE_CYCLE;

    s->cyc = a / CE_CYCLE;
    s->pi = 0;
    while (s->pi < s->npat && s->pat[s->pi].ang <= w)
        s->pi++;
    if (s->pi == s->npat) {
        s->pi = 0;
        s->cyc++;
    }
}

/* every spark angle, sync level, no errors */
static void shape(int id, p_s32 vvt, int cyl, const char *order, int ign, int inj, p_u32 rpm,
                  const char *what)
{
    sim *s = &S;
    int mark;

    shape_setup(s, id, vvt, cyl, order, ign, inj);
    run(s, 250, 4);
    CHECK(s->e.trig.sync != CE_SYNC_NONE);
    ramp(s, 250, rpm);
    run(s, rpm, 10);
    mark = s->n;
    run(s, rpm, 10);
    EQ(s->e.trig.sync, shape_full(id) ? CE_SYNC_FULL : CE_SYNC_HALF);
    analyze(s, mark, ign == CE_IGN_SINGLE ? 2 : ign == CE_IGN_COP, inj == CE_INJ_SEQ, what);
    EQ(s->e.trig.errors, 0);
    EQ(s->e.trig.noise, 0);
    EQ(s->bad_angle, 0);
    CHECK(s->good_angle > 100);
    if (shape_full(id))
        NEAR(s->e.trig.cam_dev, vvt, 30);
}

/* an engine on the shape, then something goes wrong */
#define ST_CRANK_NOISE 0       /* stray crank edges between teeth */
#define ST_CAM_NOISE   1       /* stray cam edges */
#define ST_LOST        2       /* a tooth lost (scen = which one) */
#define ST_SLOWDOWN    3       /* 4000 -> 800 rpm in one tooth, and back */
#define ST_STALL       4       /* the engine stops, then cranks again */
#define ST_CAM_NOISE_START 5   /* a stray cam edge every cycle, from the start */
#define ST_CAM_STOPS   6       /* the cam signal goes away, then comes back */

/* a stray crank pulse in the low part of the gap after every `every`th tooth */
static void add_spikes(sim *s, int every)
{
    int i, j, n0 = s->npat, cnt = 0;
    p_s32 a, b, sp;

    for (i = 0; i < n0; i++) {
        if (s->pat[i].ch != 0 || s->pat[i].lvl != 1 || ++cnt % every != 0)
            continue;
        for (j = i + 1; j < n0 && !(s->pat[j].ch == 0 && s->pat[j].lvl == 1); j++)
            ;
        a = s->pat[i].ang;
        b = j < n0 ? s->pat[j].ang : s->pat[0].ang + CE_CYCLE;
        sp = a + (b - a) * (p_s32)55 / (p_s32)100;
        s->pat[s->npat].ang = ce_wrap(sp, CE_CYCLE);
        s->pat[s->npat].ch = 0;
        s->pat[s->npat++].lvl = 1;
        s->pat[s->npat].ang = ce_wrap(sp + 50L, CE_CYCLE);
        s->pat[s->npat].ch = 0;
        s->pat[s->npat++].lvl = 0;
    }
    sort_pat(s);
}

static void stress(int id, int kind, int scen, const char *what)
{
    sim *s = &S;
    const p_u32 rpm = 4000u;
    int full = shape_full(id) ? CE_SYNC_FULL : CE_SYNC_HALF, i, n;
    p_u32 err0, noise0;

    shape_setup(s, id, 0, 4, "1342", shape_full(id) ? CE_IGN_COP : CE_IGN_WASTED,
                shape_full(id) ? CE_INJ_SEQ : CE_INJ_BATCH);
    if (kind == ST_CAM_NOISE_START) {
        /* far from every cam tooth, and from each tooth moved by 180 or 360 deg */
        pulse(s, 9000L, 1);
        pulse(s, 45000L, 1);
        sort_pat(s);
        resume(s);
    }
    run(s, 250, 6);
    ramp(s, 250, rpm);
    run(s, rpm, 8);
    if (kind == ST_CAM_NOISE_START) {
        EQ(s->e.trig.sync, full);
        EQ(s->bad_angle, 0);
        CHECK(s->e.trig.noise > 0u);
        return;
    }
    EQ(s->e.trig.sync, full);
    EQ(s->e.trig.errors, 0);
    noise0 = s->e.trig.noise;
    s->bad_angle = 0;
    switch (kind) {
    case ST_CRANK_NOISE:
        add_spikes(s, 5);
        resume(s);
        run(s, rpm, 10);
        CHECK(s->e.trig.noise > noise0 + 10u);
        EQ(s->e.trig.errors, 0);
        EQ(s->e.trig.sync, full);
        break;
    case ST_CAM_NOISE:
        /* where the cam teeth of the other crank turn would be, and in between */
        pulse(s, 36500L, 1);
        pulse(s, 54500L, 1);
        pulse(s, 9000L, 1);
        pulse(s, 27000L, 1);
        sort_pat(s);
        resume(s);
        run(s, rpm, 10);
        CHECK(s->e.trig.noise > noise0 + 10u);
        EQ(s->e.trig.errors, 0);
        EQ(s->e.trig.sync, full);
        break;
    case ST_LOST:
        s->lose_at = s->rises + scen;
        run(s, rpm, 5);
        if (s->e.trig.errors < 1u)
            printf("  %s: shape %d scenario %d: no error\n", what, id, scen);
        CHECK(s->e.trig.errors >= 1u);
        run(s, rpm, 12);
        err0 = s->e.trig.errors;
        run(s, rpm, 10);
        EQ(s->e.trig.sync, full);
        EQ(s->e.trig.errors, err0);
        break;
    case ST_SLOWDOWN:
        run(s, 800, 3);
        run(s, 800, 6);
        EQ(s->e.trig.sync, full);
        NEAR((long)ce_trig_rpm(&s->e.trig), 800L, 20L);
        run(s, rpm, 3);
        run(s, rpm, 6);
        EQ(s->e.trig.sync, full);
        CHECK(s->e.trig.errors >= 1u);
        NEAR((long)ce_trig_rpm(&s->e.trig), 4000L, 40L);
        break;
    case ST_STALL:
        run_until(s, s->now + 700000UL, 0);
        EQ(s->e.trig.sync, CE_SYNC_NONE);
        EQ(s->e.trig.rev_us, 0);
        resume(s);
        run(s, 300, 6);
        EQ(s->e.trig.sync, full);
        EQ(s->e.trig.errors, 0);
        run(s, rpm, 6);
        EQ(s->e.trig.sync, full);
        break;
    case ST_CAM_STOPS:
        /* no cam edges: the phase is kept for a few turns, then given up, and
           found again when the cam is back */
        n = s->npat;
        for (i = 0; i < n; i++)
            if (s->pat[i].ch == 1)
                s->pat[i].ch = 2;           /* an unused channel: the engine ignores it */
        run(s, rpm, 1);
        EQ(s->e.trig.sync, full);
        run(s, rpm, 8);
        CHECK(s->e.trig.sync != CE_SYNC_FULL);
        EQ(s->e.trig.errors, 0);
        for (i = 0; i < n; i++)
            if (s->pat[i].ch == 2)
                s->pat[i].ch = 1;
        run(s, rpm, 8);
        EQ(s->e.trig.sync, CE_SYNC_FULL);
        EQ(s->e.trig.errors, 0);
        break;
    default:
        break;
    }
    if (s->bad_angle)
        printf("  %s (shape %d, %d): %d bad angles\n", what, id, scen, s->bad_angle);
    EQ(s->bad_angle, 0);
    CHECK(s->good_angle > 100);
}

/* One stray crank edge, once, at pct % of the gap after the gap-th crank tooth of the
   cycle (on 6/7 also a stray cam pulse where a cam tooth would be 180 deg on, while
   the decoder finds the phase again). Whatever the decoder does with it, no tooth may
   be reported at a wrong angle, and sync must come back. */
static void one_stray(int id, int gap, int pct)
{
    static pat_edge save[MAXPAT];
    sim *s = &S;
    const p_u32 rpm = 4000u;
    int full = shape_full(id) ? CE_SYNC_FULL : CE_SYNC_HALF, nsave, i, j, cnt = -1;
    p_s32 a, b;

    shape_setup(s, id, 0, 4, "1342", shape_full(id) ? CE_IGN_COP : CE_IGN_WASTED,
                shape_full(id) ? CE_INJ_SEQ : CE_INJ_BATCH);
    run(s, 250, 6);
    ramp(s, 250, rpm);
    run(s, rpm, 4);
    EQ(s->e.trig.sync, full);
    nsave = s->npat;
    memcpy(save, s->pat, sizeof(save[0]) * (size_t)nsave);
    for (i = 0; i < nsave; i++)
        if (s->pat[i].ch == 0 && s->pat[i].lvl == 1 && ++cnt == gap)
            break;
    for (j = i + 1; j < nsave && !(s->pat[j].ch == 0 && s->pat[j].lvl == 1); j++)
        ;
    a = s->pat[i].ang;
    b = j < nsave ? s->pat[j].ang : s->pat[0].ang + CE_CYCLE;
    a += (b - a) * (p_s32)pct / (p_s32)100;
    s->pat[s->npat].ang = ce_wrap(a, CE_CYCLE);
    s->pat[s->npat].ch = 0;
    s->pat[s->npat++].lvl = 1;
    s->pat[s->npat].ang = ce_wrap(a + 50L, CE_CYCLE);
    s->pat[s->npat].ch = 0;
    s->pat[s->npat++].lvl = 0;
    if (shape_full(id))
        pulse(s, 18500L, 1);
    sort_pat(s);
    resume(s);
    s->bad_angle = 0;
    s->good_angle = 0;
    run(s, rpm, 1);
    /* the crank edge was once; the cam pulse stays while the phase is found again */
    memcpy(s->pat, save, sizeof(save[0]) * (size_t)nsave);
    s->npat = nsave;
    if (shape_full(id)) {
        pulse(s, 18500L, 1);
        sort_pat(s);
    }
    resume(s);
    run(s, rpm, 4);
    memcpy(s->pat, save, sizeof(save[0]) * (size_t)nsave);
    s->npat = nsave;
    resume(s);
    run(s, rpm, 4);
    if (s->bad_angle || s->e.trig.sync != full)
        printf("  one stray edge (shape %d, gap %d, %d%%): %d bad angles, sync %d\n", id, gap,
               pct, s->bad_angle, s->e.trig.sync);
    EQ(s->bad_angle, 0);
    EQ(s->e.trig.sync, full);
    CHECK(s->good_angle > 50);
}

static void test_shapes(void)
{
    ce_trig t;
    const ce_shape *sh;
    p_u32 now = 5000u;
    int id, i, sc;

    /* the tables: repeat length, places where sync can be found */
    for (id = 0; id < CE_NSHAPES; id++) {
        sh = ce_trigtab_shape(id);
        CHECK(sh != 0);
        CHECK(ce_trigtab_anchors(sh) >= 1);
        EQ(sh->tooth[0], 0);
        for (i = 1; i < sh->n; i++)
            CHECK(sh->tooth[i] > sh->tooth[i - 1]);
        CHECK(sh->tooth[sh->n - 1] < sh->turn);
        for (i = 1; i < sh->ncam; i++)
            CHECK(sh->cam[i] > sh->cam[i - 1]);
    }
    EQ(ce_trigtab_repeat(ce_trigtab_shape(CE_SHAPE_TOYOTA_36_2)), 34);
    EQ(ce_trigtab_repeat(ce_trigtab_shape(CE_SHAPE_SUBARU_36_2_2_2)), 30);
    EQ(ce_trigtab_repeat(ce_trigtab_shape(CE_SHAPE_SUBARU_6_7)), 3);
    EQ(ce_trigtab_anchors(ce_trigtab_shape(CE_SHAPE_TOYOTA_36_2)), 2);
    CHECK(ce_trigtab_shape(CE_NSHAPES) == 0);
    CHECK(ce_trigtab_shape(-1) == 0);

    /* the tune check */
    sim_init(&S, 0);
    S.c.trigger_type = CE_TRIG_SHAPE;
    S.c.trig_shape = CE_SHAPE_TOYOTA_36_2;
    CHECK(ce_cfg_check(&S.c) == 0);
    S.c.cylinders = 3;                      /* no cam: half sync only */
    S.c.ign_mode = CE_IGN_COP;
    S.c.inj_mode = CE_INJ_SEQ;
    memset(S.c.firing_order, 0, sizeof(S.c.firing_order));
    S.c.firing_order[0] = 1;
    S.c.firing_order[1] = 2;
    S.c.firing_order[2] = 3;
    CHECK(ce_cfg_check(&S.c) != 0);
    S.c.trig_shape = CE_SHAPE_SUBARU_6_7;   /* has a cam signal */
    CHECK(ce_cfg_check(&S.c) == 0);
    S.c.trig_shape = CE_NSHAPES;
    CHECK(ce_cfg_check(&S.c) != 0);
    S.c.trigger_type = CE_TRIG_SHAPE + 1;
    S.c.trig_shape = 0;
    CHECK(ce_cfg_check(&S.c) != 0);

    /* Toyota 36-2 by hand at 6000 rpm (10 deg = 278 us): the place is found at the
       first tooth after the gap, whatever tooth the first edge was, and counts once a
       whole turn has been tracked against the table: sync at the next tooth 0 */
    ce_trig_init(&t, CE_TRIG_SHAPE, 100, 0, 0, 0);
    ce_trig_shape(&t, CE_SHAPE_TOYOTA_36_2);
    for (i = 0; i < 33; i++) {
        now += 278u;
        ce_trig_edge(&t, 0, 1, now);
        ce_trig_edge(&t, 0, 0, now + 100u);
    }
    EQ(t.sync, CE_SYNC_NONE);              /* only equal gaps so far: no place found */
    now += 834u;                            /* tooth 0: found, not yet confirmed */
    EQ(ce_trig_edge(&t, 0, 1, now), CE_TRIG_NOTHING);
    ce_trig_edge(&t, 0, 0, now + 100u);
    EQ(t.sync, CE_SYNC_NONE);
    for (i = 0; i < 33; i++) {
        now += 278u;
        EQ(ce_trig_edge(&t, 0, 1, now), CE_TRIG_NOTHING);
        ce_trig_edge(&t, 0, 0, now + 100u);
    }
    EQ(t.sync, CE_SYNC_NONE);
    now += 834u;                            /* tooth 0 again: confirmed */
    EQ(ce_trig_edge(&t, 0, 1, now), CE_TRIG_TOOTH);
    ce_trig_edge(&t, 0, 0, now + 100u);
    EQ(t.sync, CE_SYNC_HALF);
    EQ(t.angle, 100);
    EQ(t.next, 1100);
    EQ(t.period, CE_REV);
    NEAR((long)ce_trig_rpm(&t), 6000L, 150L);
    now += 278u;
    EQ(ce_trig_edge(&t, 0, 1, now), CE_TRIG_TOOTH);
    EQ(t.angle, 1100);
    EQ(t.errors, 0);
    EQ(t.syncs, 1);
    EQ(ce_trig_timeout(&t, now + 600000UL), 1);
    EQ(t.sync, CE_SYNC_NONE);

    /* each shape: every spark angle, level, no errors; fast, slow, ramped */
    shape(CE_SHAPE_TOYOTA_36_2, 0, 4, "1342", CE_IGN_WASTED, CE_INJ_BATCH, 6000, "Toyota 36-2 4 cyl 6000");
    shape(CE_SHAPE_TOYOTA_36_2, 0, 6, "153624", CE_IGN_WASTED, CE_INJ_BATCH, 3000, "Toyota 36-2 I6 3000");
    shape(CE_SHAPE_SUBARU_36_2_2_2, 0, 4, "1342", CE_IGN_WASTED, CE_INJ_BATCH, 6500, "Subaru 36-2-2-2 6500");
    shape(CE_SHAPE_SUBARU_36_2_2_2, 0, 4, "1342", CE_IGN_WASTED, CE_INJ_SIMUL, 1200, "Subaru 36-2-2-2 1200");
    shape(CE_SHAPE_SUBARU_6_7, 0, 4, "1342", CE_IGN_COP, CE_INJ_SEQ, 6000, "Subaru 6/7 6000 COP/seq");
    shape(CE_SHAPE_SUBARU_6_7, 300, 4, "1342", CE_IGN_COP, CE_INJ_SEQ, 2500, "Subaru 6/7 cam 3 deg late");
    shape(CE_SHAPE_SUBARU_6_7, -400, 4, "1342", CE_IGN_COP, CE_INJ_SEQ, 900, "Subaru 6/7 cam 4 deg early 900");
    shape(CE_SHAPE_SUBARU_6_7, 0, 3, "123", CE_IGN_COP, CE_INJ_SEQ, 4000, "Subaru 6/7 3 cyl");

    /* things going wrong on each shape */
    for (id = 0; id < CE_NSHAPES; id++) {
        stress(id, ST_CRANK_NOISE, 0, "crank noise");
        stress(id, ST_SLOWDOWN, 0, "slowdown");
        stress(id, ST_STALL, 0, "stall");
        for (sc = 1; sc < 40; sc += 3)
            stress(id, ST_LOST, sc, "lost tooth");
    }
    stress(CE_SHAPE_SUBARU_6_7, ST_CAM_NOISE, 0, "cam noise");
    stress(CE_SHAPE_SUBARU_6_7, ST_CAM_NOISE_START, 0, "cam noise from the start");
    stress(CE_SHAPE_SUBARU_6_7, ST_CAM_STOPS, 0, "cam stops");

    /* one stray crank edge late in each gap of the cycle: once it re-syncs on a wrong
       place (a tooth off, or 180 deg off on 6/7 with a stray cam pulse) */
    for (id = 0; id < CE_NSHAPES; id++) {
        sh = ce_trigtab_shape(id);
        sc = sh->turn == CE_REV ? 2 * sh->n : sh->n;    /* crank teeth in a cycle */
        for (i = 0; i < sc; i++) {
            one_stray(id, i, 62);
            one_stray(id, i, 66);
            one_stray(id, i, 70);
            one_stray(id, i, 74);
        }
    }
}

static void test_layouts(void)
{
    ce_cfg c;

    layout(1, "1", CE_IGN_COP, CE_INJ_SEQ, 3000, "1 cyl COP/seq");
    layout(2, "12", CE_IGN_WASTED, CE_INJ_BATCH, 3000, "2 cyl wasted/batch");
    layout(3, "123", CE_IGN_COP, CE_INJ_SEQ, 5000, "3 cyl COP/seq");
    layout(5, "12453", CE_IGN_SINGLE, CE_INJ_BATCH, 2000, "5 cyl distributor/batch");
    layout(6, "153624", CE_IGN_COP, CE_INJ_SEQ, 4000, "I6 COP/seq");
    layout(6, "153624", CE_IGN_WASTED, CE_INJ_BATCH, 3000, "I6 wasted/batch");
    layout(6, "123456", CE_IGN_SINGLE, CE_INJ_SIMUL, 1500, "V6 distributor/simultaneous");
    layout(8, "18436572", CE_IGN_COP, CE_INJ_SEQ, 6000, "V8 COP/seq");
    layout(8, "18436572", CE_IGN_WASTED, CE_INJ_BATCH, 4000, "V8 wasted/batch");
    layout(8, "18436572", CE_IGN_SINGLE, CE_INJ_SIMUL, 1500, "V8 distributor/simultaneous");
    layout(12, "175B396C284A", CE_IGN_COP, CE_INJ_SEQ, 6000, "V12 COP/seq");

    /* the tune check */
    ce_cfg_defaults(&c);
    CHECK(ce_cfg_check(&c) == 0);
    c.firing_order[1] = 1;                /* cylinder 1 twice */
    CHECK(ce_cfg_check(&c) != 0);
    ce_cfg_defaults(&c);
    c.firing_order[4] = 5;                /* five entries for four cylinders */
    CHECK(ce_cfg_check(&c) != 0);
    ce_cfg_defaults(&c);
    c.cylinders = 3;
    c.firing_order[3] = 0;
    c.firing_order[0] = 1; c.firing_order[1] = 3; c.firing_order[2] = 2;
    CHECK(ce_cfg_check(&c) != 0);         /* wasted spark on 3 cylinders */
    c.ign_mode = CE_IGN_COP;
    CHECK(ce_cfg_check(&c) == 0);
    c.cylinders = 13;
    CHECK(ce_cfg_check(&c) != 0);

    /* output assignment: injector and coil on one output, aux and tach clashes */
    ce_cfg_defaults(&c);
    c.ign_pin[0] = c.inj_pin[2];
    CHECK(ce_cfg_check(&c) != 0);
    ce_cfg_defaults(&c);
    c.inj_pin[1] = c.inj_pin[0];          /* two injectors on one driver: allowed */
    CHECK(ce_cfg_check(&c) == 0);
    c.pin_fan = c.pin_fp;
    CHECK(ce_cfg_check(&c) != 0);
    ce_cfg_defaults(&c);
    c.pin_tach = c.ign_pin[3];
    CHECK(ce_cfg_check(&c) != 0);
    ce_cfg_defaults(&c);
    c.pin_ac = 33;
    CHECK(ce_cfg_check(&c) != 0);
    c.pin_ac = 0;                         /* not connected: fine */
    CHECK(ce_cfg_check(&c) == 0);
    /* outputs past the cylinder count are not checked */
    c.cylinders = 2;
    c.firing_order[2] = 0;
    c.firing_order[3] = 0;
    c.firing_order[0] = 1;
    c.firing_order[1] = 2;
    c.inj_pin[3] = c.ign_pin[0];
    CHECK(ce_cfg_check(&c) == 0);

    /* a preset keeps the board's output assignment */
    ce_cfg_defaults(&c);
    c.inj_pin[0] = 20;
    c.ign_pin[0] = 21;
    c.pin_fan = 22;
    c.pin_tach = 23;
    CHECK(ce_cfg_preset(&c, 3));
    EQ(c.inj_pin[0], 20);
    EQ(c.ign_pin[0], 21);
    EQ(c.pin_fan, 22);
    EQ(c.pin_tach, 23);
    CHECK(ce_cfg_check(&c) == 0);

    /* every number within the limits TunerStudio shows: a fuel trim of -110 % used to
       wrap to an injector pulse of seconds */
    ce_cfg_defaults(&c);
    c.cyl_fuel[2] = -1100;
    CHECK(ce_cfg_check(&c) != 0 && strstr(ce_cfg_check(&c), "cyl_fuel") != 0);
    c.cyl_fuel[2] = -200;
    CHECK(ce_cfg_check(&c) == 0);
    c.cyl_fuel[2] = 201;
    CHECK(ce_cfg_check(&c) != 0);
    c.cyl_fuel[2] = 200;
    CHECK(ce_cfg_check(&c) == 0);
    c.ve[5] = 0x7FFF;
    CHECK(ce_cfg_check(&c) != 0);
}

/* the 90 % duty cap holds after a cylinder's fuel trim, at full load */
static void test_duty_cap(void)
{
    sim *s = &S;
    p_u32 on_at[2] = {0, 0}, max_on[2] = {0, 0}, evp;
    int i, mark, j, bad;

    sim_init(s, 0);
    s->c.inj_flow = 50;                         /* tiny injectors: fuel is at the cap */
    s->c.cyl_fuel[0] = 200;                     /* +20 %, the most the tune allows */
    s->adc[CE_AN_MAP] = counts(1143, 1560);     /* 100 kPa */
    CHECK(ce_cfg_check(&s->c) == 0);
    pat_na(s);
    sim_start(s);
    run(s, 250, 4);
    ramp(s, 250, 6000);
    run(s, 6000, 10);
    s->n = 0;                                   /* the log is full by now */
    mark = 0;
    bad = s->bad_order;
    run(s, 6000, 10);
    EQ(s->bad_order, bad);                      /* no pulse runs into the next */
    evp = s->e.cur.inj_mode == CE_INJ_SEQ && s->e.trig.sync == CE_SYNC_FULL ? s->us_cycle
                                                                            : s->us_cycle / 2u;
    for (i = mark; i < s->n; i++)
        for (j = 0; j < 2; j++)
            if (s->lo[i] == CE_OUT_INJ(j)) {
                if (s->lon[i])
                    on_at[j] = s->lt[i];
                else if (on_at[j] != 0u && ce_time_since(s->lt[i], on_at[j]) > max_on[j])
                    max_on[j] = ce_time_since(s->lt[i], on_at[j]);
            }
    CHECK(max_on[1] * 100u >= evp * 85u);       /* cylinder 2 is at the cap */
    CHECK(max_on[0] * 10u <= evp * 9u + 10u);   /* cylinder 1, trimmed, is not over it */
    CHECK(max_on[0] * 100u >= evp * 85u);       /* nor cut short: a pulse longer than its
                                                   period used to wrap to a few hundred us */
}

/* MAP averaging in the engine (step 4b, ce_p2_sens.c): a window opens at each cylinder's TDC plus
   the tune's start angle for the rpm (rusEFI's table: 113 deg at 2600 rpm, 117 at 3500) and
   lasts the table's 50 degrees; the fast ADC fills it and MapFast comes out of it */
static ce_sensrt map_rt;

static void test_mapavg_engine(void)
{
    sim *s = &S;
    int mark, i, k, n_on = 0, n_cyl[4] = {0, 0, 0, 0};
    p_s32 start;
    ce_sres mf, ms;

    sim_init(s, 0);
    CE_SETB(&s->c, sens_en, 1);
    s->c.map_sensor_hwChannel = (p_u8)(CE_AN_MAP + 1);
    pat_na(s);
    sim_start(s);
    memset(&map_rt, 0, sizeof(map_rt));
    s->e.sr = &map_rt;
    ce_p2_sens_configure(&s->e, s->now, 1);
    EQ(map_rt.mapon, 1);
    EQ(ce_p2_sens_map_ch(&s->e), CE_AN_MAP + 1);
    run(s, 250, 3);
    run(s, 900, 10);
    run(s, 3000, 10);
    mark = s->n;
    run(s, 3000, 20);
    EQ(s->e.rpm, 3000);
    /* 3000 rpm: 113 + (117 - 113) * 400 / 900 degrees after each cylinder's TDC */
    start = 11300 + (p_s32)((400L * 400L + 450L) / 900L);
    for (i = mark; i < s->n; i++) {
        p_s32 want, d;
        int o = s->lo[i];

        if (!CE_IS_MAPW(o))
            continue;
        k = o - CE_OUT_MAPW(0);
        CHECK(k >= 0 && k < 4);
        want = ce_wrap(want_tdc(&s->c, k) + start, CE_CYCLE);
        if (s->lon[i]) {
            d = ce_wrap(s->la[i] - want + CE_CYCLE / 2, CE_CYCLE) - CE_CYCLE / 2;
            CHECK(d < 150 && d > -150);
            n_on++;
            n_cyl[k]++;
        } else {
            want = ce_wrap(want + 5000L, CE_CYCLE);        /* the table's 50 degrees */
            d = ce_wrap(s->la[i] - want + CE_CYCLE / 2, CE_CYCLE) - CE_CYCLE / 2;
            CHECK(d < 250 && d > -250);
        }
    }
    /* 20 cycles, each cylinder once per cycle (the first and last may be cut) */
    CHECK(n_on >= 76 && n_on <= 80);
    for (k = 0; k < 4; k++)
        CHECK(n_cyl[k] >= 19 && n_cyl[k] <= 20);
    EQ(s->e.q.dropped, 0);
    /* the windows were filled and published: MapFast follows the same voltage as MapSlow */
    mf = ce_sensor_get(&map_rt.S.reg, CE_ST_MapFast);
    ms = ce_sensor_get(&map_rt.S.reg, CE_ST_MapSlow);
    CHECK(mf.ok);
    CHECK(ms.ok);
    CHECK(mf.v > ms.v - 1.0f && mf.v < ms.v + 1.0f);
    for (k = 0; k < 4; k++)
        CHECK(map_rt.mapavg.per_cyl[k] > 0);
    EQ(map_rt.mapavg.warn_instant, 0);
    {
        unsigned char b[CE_OCH_SIZE];

        ce_engine_och(&s->e, b);
        EQ(b[382], 1);                              /* isMapValid */
        for (k = 0; k < 4; k++)
            EQ(b[385 + k], map_rt.mapavg.per_cyl[k]);   /* mapPerCylinder */
        CHECK(b[383] || b[384]);                    /* instantMAPValue */
    }

    /* averaging off in the tune: no window is scheduled */
    CE_SETB(&s->c, isMapAveragingEnabled, 0);
    ce_p2_sens_configure(&s->e, s->now, 0);
    run(s, 3000, 4);
    mark = s->n;
    run(s, 3000, 10);
    n_on = 0;
    for (i = mark; i < s->n; i++)
        if (CE_IS_MAPW(s->lo[i]))
            n_on++;
    EQ(n_on, 0);

    /* the sensor layer off: the interrupts do nothing at all */
    CE_SETB(&s->c, sens_en, 0);
    ce_p2_sens_configure(&s->e, s->now, 0);
    EQ(map_rt.mapon, 0);
    EQ(ce_p2_sens_map_ch(&s->e), 0);
    s->e.sr = 0;
    ce_p2_sens_map_adc(&s->e, 100u);
    ce_p2_sens_mapw(&s->e, 0, 1, s->now);
}

/* A critical error (ce_err) stops everything until a reset: fuel, spark, the queue, the bench test
   and every auxiliary output but the main relay (it follows the key) and the check-engine lamp.
   The outputs are checked by themselves, without the drivers' enable, which not every board has. */
static void crit_aux(sim *s)
{
    int i;

    for (i = 0; i < CE_NAUX; i++)
        EQ(s->e.aux_duty[i], i == CE_AUX_MAINRLY || i == CE_AUX_CEL ? 1000 : 0);
    EQ(s->e.pump, 0);
    EQ(s->e.drivers, 0);
    EQ(s->e.status & (CE_ST_PUMP | CE_ST_DRIVERS | CE_ST_FAN | CE_ST_FAN2 | CE_ST_AC), 0);
    EQ(s->e.next.fuel_cut, 1);
    EQ(s->e.next.spark_cut, 1);
}

static void crit_setup(sim *s, ce_err *er)
{
    int i;

    sim_init(s, 0);
    s->adc[CE_AN_CLT] = counts(250, 1560);      /* hot: the fans are wanted */
    s->c.out_iacv = CE_FN_IDLE;
    s->c.out_vvt = CE_FN_GP1;
    s->c.out_boost = CE_FN_RUN;
    s->c.out_alt = CE_FN_ALT;
    s->c.alt_on = 1;
    s->c.out_fp = CE_FN_PUMP;
    s->c.out_mainrly = CE_FN_MAIN;
    s->c.out_ac = CE_FN_FAN2;
    s->c.out_fan = CE_FN_FAN1;
    s->c.out_cel = CE_FN_CEL;
    s->c.out_ls7 = CE_FN_O2H;
    for (i = 0; i < 64; i++)
        s->c.gp1[i] = 500;
    pat_na(s);
    sim_start(s);
    ce_err_clear(er, NULL);
    s->e.err = er;
}

static void crit_no_pulses(const sim *s, int from)
{
    int i, n = 0;

    for (i = from; i < s->n; i++)
        if (s->lon[i] && s->lo[i] < CE_NPIN)
            n++;
    EQ(n, 0);
    for (i = 0; i < CE_NPIN; i++)
        EQ(s->on[i], 0);
}

static void test_critical(void)
{
    static ce_err er;
    sim *s = &S;
    unsigned char b[CE_OCH_SIZE];
    int i, mark;

    /* latched while running */
    crit_setup(s, &er);
    run(s, 250, 4);
    ramp(s, 250, 2000);
    mark = s->n;
    run(s, 2000, 6);
    CHECK(count_out(s, mark, CE_OUT_INJ1, 1) > 0);
    CHECK(count_out(s, mark, CE_OUT_IGN1, 1) > 0);
    for (i = 0; i < CE_NAUX; i++)               /* every function set up above is on before it */
        if (i != CE_AUX_CEL)
            CHECK(s->e.aux_duty[i] > 0);
    EQ(s->e.aux_duty[CE_AUX_CEL], 0);
    EQ(s->e.pump, 1);
    ce_engine_och(&s->e, b);
    EQ(b[1156] & CE_ERRF_CRITICAL, 0);
    ce_err_critical(&er, NULL, 0, 0, "stop");
    run_until(s, s->now + 2000u, 0);            /* the next pass of the slow loop */
    crit_aux(s);
    mark = s->n;
    run(s, 2000, 10);
    EQ(s->e.rpm, 2000);
    crit_aux(s);
    crit_no_pulses(s, mark);
    ce_engine_och(&s->e, b);
    EQ(b[1156] & CE_ERRF_CRITICAL, CE_ERRF_CRITICAL);
    run_until(s, s->now + 600000UL, 0);         /* the engine has stopped: still off, no bench test */
    EQ(s->e.rpm, 0);
    EQ(ce_engine_bench(&s->e, CE_OUT_INJ1, 5, 5u, 100u), 0);
    EQ(ce_engine_bench(&s->e, 100 + CE_AUX_FP, 3, 1000u, 1000u), 0);
    crit_aux(s);
    crit_no_pulses(s, mark);

    /* latched at the start (rethrowHardFault): the pump does not prime, no priming pulse, nothing while cranking */
    crit_setup(s, &er);
    ce_err_critical(&er, NULL, 0, 0, "HardFault");
    for (i = 0; i < 30; i++) {
        run_until(s, s->now + 100000UL, 0);
        crit_aux(s);
    }
    run(s, 300, 8);
    CHECK(s->e.rpm > 250u);
    crit_aux(s);
    crit_no_pulses(s, 0);

    /* latched during a bench test: an open injector closes at once, an auxiliary output too */
    for (i = 0; i < 2; i++) {
        crit_setup(s, &er);
        run_until(s, s->now + 3000000UL, 0);
        EQ(s->e.drivers, 1);
        CHECK(ce_engine_bench(&s->e, i ? 100 + CE_AUX_FP : CE_OUT_INJ1, 3, 2000u, 1000u));
        run_until(s, s->now + 100000UL, 0);
        EQ(i ? s->e.aux_duty[CE_AUX_FP] == 1000 : s->on[CE_OUT_INJ1], 1);
        ce_err_critical(&er, NULL, 0, 0, "stop");
        mark = s->n;
        run_until(s, s->now + 2000u, 0);
        crit_aux(s);
        crit_no_pulses(s, mark);
        run_until(s, s->now + 7000000UL, 0);
        EQ(s->e.bench_status, 0);
        crit_aux(s);
        crit_no_pulses(s, mark);
    }
}

void test_engine(void)
{
    sim *s = &S;
    int mark, i;

    test_duty_cap();

    /* --- NA, factory tune: wasted spark, batch fuel ---------------------------- */
    sim_init(s, 0);
    pat_na(s);
    sim_start(s);
    run(s, 250, 3);                       /* cranking */
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    CHECK(s->e.cur.cranking);
    mark = s->n;
    run(s, 250, 4);
    CHECK(count_out(s, mark, CE_OUT_IGN1, 0) >= 7);
    analyze(s, mark, 0, 0, "NA cranking");
    run(s, 900, 10);
    run(s, 3000, 10);
    mark = s->n;
    run(s, 3000, 20);
    EQ(s->e.rpm, 3000);
    NEAR(s->e.cur.adv, 3420, 1);          /* 27 + 0.12 * 60 kPa = 34.2 deg at 40 kPa */
    analyze(s, mark, 0, 0, "NA 3000 wasted/batch");
    EQ(count_out(s, mark, CE_OUT_IGN1, 0), 40);
    EQ(s->e.trig.errors, 0);
    CHECK(s->max_coil_on <= (p_u32)s->c.max_dwell);

    /* acceleration 1000 -> 6000 rpm, about 10 % per cycle, and back down */
    for (i = 1000; i <= 6000; i = i * 11 / 10)
        run(s, (p_u32)i, 1);
    for (; i >= 1000; i = i * 9 / 10)
        run(s, (p_u32)i, 1);
    EQ(s->e.trig.errors, 0);
    CHECK(s->max_coil_on <= (p_u32)s->c.max_dwell);

    /* a noise pulse on the SGT line: sync is lost, regained, and nothing stays on */
    run(s, 3000, 5);
    ce_engine_edge(&s->e, 0, s->e.trig.lvl[0] ? 0 : 1, s->now + 300u);
    ce_engine_edge(&s->e, 0, s->e.trig.lvl[0] ? 0 : 1, s->now + 600u);
    s->now += 600u;
    run(s, 3000, 5);
    CHECK(s->e.trig.errors >= 1);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    mark = s->n;
    run(s, 3000, 10);
    analyze(s, mark, 0, 0, "NA after noise");
    CHECK(s->max_coil_on <= (p_u32)s->c.max_dwell);

    /* rev limiter: fuel cut, spark continues */
    run(s, 7600, 20);
    mark = s->n;
    run(s, 7600, 10);
    EQ(count_out(s, mark, CE_OUT_INJ1, 1), 0);
    CHECK(count_out(s, mark, CE_OUT_IGN1, 0) >= 18);
    run(s, 3000, 20);
    mark = s->n;
    run(s, 3000, 10);
    CHECK(count_out(s, mark, CE_OUT_INJ1, 1) >= 18);

    /* stall: no edges for 0.6 s, every output off */
    run_until(s, s->now + 600000UL, 0);
    EQ(s->e.trig.sync, CE_SYNC_NONE);
    for (i = 0; i < CE_NOUT; i++)
        EQ(s->on[i], 0);
    EQ(s->e.rpm, 0);

    /* --- NA, coil on plug + sequential at 6000 rpm ----------------------------- */
    sim_init(s, 0);
    pat_na(s);
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    sim_start(s);
    run(s, 250, 3);
    run(s, 2000, 10);
    run(s, 6000, 20);
    mark = s->n;
    run(s, 6000, 20);
    analyze(s, mark, 1, 1, "NA 6000 COP/seq");
    EQ(count_out(s, mark, CE_OUT_IGN3, 0), 20);
    EQ(count_out(s, mark, CE_OUT_INJ2, 0), 20);

    /* --- NB with the cam 25 deg advanced, wasted/batch ------------------------- */
    sim_init(s, 1);
    pat_nb(s, 9000, 2500);
    sim_start(s);
    run(s, 250, 4);
    EQ(s->e.trig.sync, CE_SYNC_FULL);
    ramp(s, 250, 3000);
    mark = s->n;
    run(s, 3000, 20);
    analyze(s, mark, 0, 0, "NB 3000 wasted/batch");
    EQ(s->e.trig.errors, 0);

    /* --- NB, COP + sequential, cam 30 deg retarded, 7000 rpm ------------------- */
    sim_init(s, 1);
    s->c.ign_mode = CE_IGN_COP;
    s->c.inj_mode = CE_INJ_SEQ;
    pat_nb(s, 9000, -3000);
    sim_start(s);
    run(s, 300, 4);
    ramp(s, 300, 3000);
    ramp(s, 3000, 7000);
    run(s, 7000, 20);
    mark = s->n;
    run(s, 7000, 20);
    analyze(s, mark, 1, 1, "NB 7000 COP/seq");
    EQ(s->e.trig.errors, 0);
    CHECK(s->max_coil_on <= (p_u32)s->c.max_dwell);
    EQ(s->e.q.dropped, 0);

    test_critical();
    test_layouts();
    test_wheels();
    test_shapes();
    test_mapavg_engine();
}
