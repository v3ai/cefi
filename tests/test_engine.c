/* test_engine.c - the engine core driven by simulated Miata crank/cam signals.
 *
 * Everything is integer microseconds and centidegrees, so the run is identical on
 * every platform (main.c prints a digest of all output actions). */
#include <string.h>
#include "t.h"
#include "ce_engine.h"

typedef struct pat_edge {
    p_s32 ang;
    int ch, lvl;
} pat_edge;

/* NA CAS in the TDC-1 frame (see ce_trig.c) */
static const pat_edge na_pat[12] = {
    {   865L, 0, 0 }, { 11845L, 0, 1 }, { 18882L, 0, 0 }, { 28304L, 1, 1 },
    { 29888L, 0, 1 }, { 36890L, 0, 0 }, { 42600L, 1, 0 }, { 47896L, 0, 1 },
    { 54864L, 0, 0 }, { 64290L, 1, 1 }, { 65864L, 0, 1 }, { 71482L, 1, 0 }
};

#define MAXLOG 6000
#define MAXPAT 260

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
} sim;

static sim S;

static p_u16 counts(p_s32 mv, p_s32 div)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)div);
}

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
    memcpy(s->pat, na_pat, sizeof(na_pat));
    s->npat = 12;
}

/* NB: crank teeth 4 deg low pulses ending at 100/170 deg after each TDC; cam pair at
   cam_sync - 38 and cam_sync, single at cam_sync + 360, each 20 deg high; vvt shifts the cam */
static void pat_nb(sim *s, p_s32 cam_sync, p_s32 vvt)
{
    static const p_s32 teeth[8] = { 10000L, 17000L, 28000L, 35000L, 46000L, 53000L, 64000L, 71000L };
    p_s32 cam[3];
    int i, n = 0;

    for (i = 0; i < 8; i++) {
        s->pat[n].ang = teeth[i] - 400;
        s->pat[n].ch = 0;
        s->pat[n++].lvl = 0;
        s->pat[n].ang = teeth[i];
        s->pat[n].ch = 0;
        s->pat[n++].lvl = 1;
    }
    cam[0] = cam_sync - 3800 + vvt;
    cam[1] = cam_sync + vvt;
    cam[2] = cam_sync + CE_REV + vvt;
    for (i = 0; i < 3; i++) {
        s->pat[n].ang = ce_wrap(cam[i], CE_CYCLE);
        s->pat[n].ch = 1;
        s->pat[n++].lvl = 1;
        s->pat[n].ang = ce_wrap(cam[i] + 2000, CE_CYCLE);
        s->pat[n].ch = 1;
        s->pat[n++].lvl = 0;
    }
    s->npat = n;
    sort_pat(s);
}

/* missing-tooth wheel: teeth rising at off + k * turn / n (k = 0 first after the gap),
   half a tooth high; on the crank repeated each turn. cam >= 0: one cam tooth rising at
   cam + vvt, 20 deg high. */
static void pat_wheel(sim *s, int n, int m, int on_cam, p_s32 off, p_s32 cam, p_s32 vvt)
{
    p_s32 turn = on_cam ? CE_CYCLE : CE_REV, a;
    int k, r, cnt = 0;

    for (r = 0; r < (on_cam ? 1 : 2); r++)
        for (k = 0; k < n - m; k++) {
            a = off + (p_s32)k * turn / (p_s32)n + (p_s32)r * CE_REV;
            s->pat[cnt].ang = ce_wrap(a, CE_CYCLE);
            s->pat[cnt].ch = 0;
            s->pat[cnt++].lvl = 1;
            s->pat[cnt].ang = ce_wrap(a + turn / (p_s32)n / 2, CE_CYCLE);
            s->pat[cnt].ch = 0;
            s->pat[cnt++].lvl = 0;
        }
    if (cam >= 0) {
        s->pat[cnt].ang = ce_wrap(cam + vvt, CE_CYCLE);
        s->pat[cnt].ch = 1;
        s->pat[cnt++].lvl = 1;
        s->pat[cnt].ang = ce_wrap(cam + vvt + 2000, CE_CYCLE);
        s->pat[cnt].ch = 1;
        s->pat[cnt++].lvl = 0;
    }
    s->npat = cnt;
    sort_pat(s);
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
        ce_engine_edge(&s->e, s->pat[s->pi].ch, s->pat[s->pi].lvl, te);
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

    test_layouts();
    test_wheels();
}
