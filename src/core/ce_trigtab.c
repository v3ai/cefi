/* ce_trigtab.c - the table-driven trigger decoder and the shape tables (universal C).
 * How it works is in ce_trigtab.h.
 *
 * Shapes. Angles are centidegrees from tooth 0 (see ce_trigtab.h).
 *
 * Toyota 36-2 (1JZ/2JZ crank, "NE" signal): 36 tooth places 10 deg apart with two
 * adjacent ones missing, 34 teeth. Geometry: rusEFI's missing-tooth generator
 * (trigger_universal.cpp, initializeSkippedToothTrigger) and the 2JZ-GE signal
 * description its trigger_toyota.cpp cites (thedeltaecho.wordpress.com, "2JZ-GE cam
 * crank signals"). Tooth 0 is the first tooth after the gap.
 *
 * Subaru 36-2-2-2 (EJ crank): 36 tooth places 10 deg apart with three missing pairs.
 * Geometry: rusEFI trigger_subaru.cpp, initialize_one_of_36_2_2_2(s, 12, 15): from
 * the tooth after the last pair, 12 ordinary steps (10 deg), one 30 deg step, 15
 * ordinary steps, then two 30 deg steps. That is 30 teeth. Tooth 0 is the tooth after
 * the two 30 deg steps. There is no cam signal in this shape: half sync only.
 *
 * Subaru 6/7 (EJ, crank with 3 teeth per 180 deg, cam with 7 teeth): rusEFI
 * trigger_subaru.cpp, initializeSubaru7_6 and initializeSubaru7_6_crankOnly. The
 * crank teeth sit 97, 65 and 10 deg before each cylinder's TDC (gaps 32, 55 and 93
 * deg), so the pattern repeats every 180 deg and the crank alone gives sync only
 * modulo 180. The cam has groups of 3, 1, 2 and 1 teeth at TDC + 20 deg of the four
 * cylinders: 3 teeth 15 deg apart centred on cylinder 1, one tooth at cylinder 3, two
 * teeth 15 deg apart at cylinder 2, one at cylinder 4 (cylinders in TDC order
 * 1-3-2-4). Tooth 0 is the crank tooth 97 deg BTDC of cylinder 1, so the
 * trigger_offset is -97 deg. rusEFI's pulse widths there are placeholders; the table
 * has the edge it lists at those angles. If the sensor's other edge is the one at
 * those angles, set trigger_invert.
 */
#include "ce_trigtab.h"
#include "ce_cfg.h"

static const p_s32 toyota_36_2[34] = {
        0L,  1000L,  2000L,  3000L,  4000L,  5000L,  6000L,  7000L,  8000L,  9000L,
    10000L, 11000L, 12000L, 13000L, 14000L, 15000L, 16000L, 17000L, 18000L, 19000L,
    20000L, 21000L, 22000L, 23000L, 24000L, 25000L, 26000L, 27000L, 28000L, 29000L,
    30000L, 31000L, 32000L, 33000L
};

static const p_s32 subaru_36_2_2_2[30] = {
        0L,  1000L,  2000L,  3000L,  4000L,  5000L,  6000L,  7000L,  8000L,  9000L,
    10000L, 11000L, 12000L, 15000L, 16000L, 17000L, 18000L, 19000L, 20000L, 21000L,
    22000L, 23000L, 24000L, 25000L, 26000L, 27000L, 28000L, 29000L, 30000L, 33000L
};

static const p_s32 subaru_6_crank[6] = { 0L, 3200L, 8700L, 18000L, 21200L, 26700L };
static const p_s32 subaru_7_cam[7] = {
    10200L, 11700L, 13200L, 29700L, 47700L, 49200L, 65700L
};

static const ce_shape shapes[CE_NSHAPES] = {
    { "Toyota 36-2", CE_REV, 34, toyota_36_2, 0, 0, 0L, 2 },
    { "Subaru 36-2-2-2", CE_REV, 30, subaru_36_2_2_2, 0, 0, 0L, 3 },
    { "Subaru 6/7", CE_REV, 6, subaru_6_crank, 7, subaru_7_cam, 700L, 3 }
};

/* ---------------------------------------------------------------- the table */

static int sh_nt(const ce_shape *sh)
{
    return sh->turn == CE_CYCLE ? sh->n : 2 * sh->n;
}

/* angle of tooth i in the cycle, i in [0, nt) */
static p_s32 sh_ang(const ce_shape *sh, int i)
{
    if (sh->turn == CE_CYCLE)
        return sh->tooth[i];
    return sh->tooth[i % sh->n] + (p_s32)(i / sh->n) * sh->turn;
}

/* angle from tooth i to the next; i is taken modulo the cycle */
static p_s32 sh_gap(const ce_shape *sh, int i)
{
    int nt = sh_nt(sh);

    i = ((i % nt) + nt) % nt;
    if (i + 1 >= nt)
        return CE_CYCLE - sh_ang(sh, i);
    return sh_ang(sh, i + 1) - sh_ang(sh, i);
}

const ce_shape *ce_trigtab_shape(int index)
{
    if (index < 0 || index >= CE_NSHAPES)
        return 0;
    return &shapes[index];
}

int ce_trigtab_repeat(const ce_shape *sh)
{
    int nt = sh_nt(sh), s, i, ok;

    for (s = 1; s < nt; s++) {
        if (nt % s != 0)
            continue;
        ok = 1;
        for (i = 0; i < nt && ok; i++)
            if (sh_gap(sh, i) != sh_gap(sh, i + s))
                ok = 0;
        if (ok)
            return s;
    }
    return nt;
}

/* Do the measured gaps d[0..win-1] (d[0] the newest, us) fit place r, where tooth r
   is the newest? Their speeds (us per cdeg) must agree within 1.3. */
static int win_fits(const ce_shape *sh, int r, const p_u32 *d)
{
    int j, imin = 0, imax = 0;
    p_u64 a, b;
    p_s32 ng[8];

    /* a window of 1..8 gaps; anything else never fits (and would leave ng unset) */
    if (sh->win < 1 || sh->win > 8)
        return 0;
    for (j = 0; j < sh->win; j++) {
        ng[j] = sh_gap(sh, r - 1 - j);
        if (d[j] == 0u)
            return 0;
    }
    for (j = 1; j < sh->win; j++) {
        /* rate_j < rate_min  <=>  d[j] * ng[min] < d[min] * ng[j] */
        if ((p_u64)d[j] * (p_u64)ng[imin] < (p_u64)d[imin] * (p_u64)ng[j])
            imin = j;
        if ((p_u64)d[j] * (p_u64)ng[imax] > (p_u64)d[imax] * (p_u64)ng[j])
            imax = j;
    }
    a = (p_u64)d[imax] * (p_u64)ng[imin] * 10u;
    b = (p_u64)d[imin] * (p_u64)ng[imax] * 13u;
    return a <= b;
}

int ce_trigtab_anchors(const ce_shape *sh)
{
    int s = ce_trigtab_repeat(sh), r, q, j, n = 0, fit;
    p_u32 d[8];

    if (sh->win < 1 || sh->win > 7)
        return 0;
    for (r = 0; r < s; r++) {
        for (j = 0; j < sh->win; j++)
            d[j] = (p_u32)sh_gap(sh, r - 1 - j);
        fit = 0;
        for (q = 0; q < s; q++)
            if (q != r && win_fits(sh, q, d))
                fit = 1;
        if (!fit)
            n++;
    }
    return n;
}

const char *ce_trigtab_check(const ce_shape *sh, int cylinders)
{
    int nt, s;

    if (sh == 0)
        return "unknown trigger shape";
    nt = sh_nt(sh);
    s = ce_trigtab_repeat(sh);
    if (ce_trigtab_anchors(sh) < 1)
        return "the trigger shape has no gap pattern to find sync from";
    if (sh->turn == CE_CYCLE) {
        if (s != nt && sh->ncam == 0)
            return "the trigger shape cannot give 720-degree sync";
    } else if (sh->ncam == 0) {
        if (s != sh->n)
            return "the trigger shape cannot give 360-degree sync";
        if (cylinders & 1)
            return "an odd cylinder count needs 720-degree sync: a cam signal or a cam wheel";
    }
    return 0;
}

/* ---------------------------------------------------------------- decoder */

void ce_trig_shape(ce_trig *t, int shape)
{
    const ce_shape *sh = ce_trigtab_shape(shape);

    t->tt_shape = sh;
    if (sh == 0)
        return;
    t->tt_nt = sh_nt(sh);
    t->tt_s = ce_trigtab_repeat(sh);
    ce_trigtab_reset(t);
}

void ce_trigtab_reset(ce_trig *t)
{
    t->tt_trk = 0;
    t->tt_k = -1;
    t->tt_i = 0;
    t->tt_r0 = 0;
    t->tt_steps = 0;
    t->tt_abs = 0;
    t->tt_nc = 0;
    t->tt_bad = 0;
    t->tt_turns = 0;
    t->tt_nrej = 0;
    t->tt_conf = 0;
    t->tt_nteeth = 0;
    t->tt_gd = 0;
    t->tt_gn = 0;
}

static void set_level(ce_trig *t)
{
    const ce_shape *sh = t->tt_shape;
    int was = t->sync, lv;

    if (!t->tt_trk || t->tt_conf > 0)
        lv = CE_SYNC_NONE;
    else if (t->tt_k >= 0)
        lv = CE_SYNC_FULL;
    else if (sh->turn == CE_REV && t->tt_s == sh->n)
        lv = CE_SYNC_HALF;
    else
        lv = CE_SYNC_NONE;
    if (lv != CE_SYNC_NONE && (was == CE_SYNC_NONE || (was == CE_SYNC_HALF && lv == CE_SYNC_FULL)))
        t->syncs++;
    t->sync = lv;
}

static void reset_origin(ce_trig *t)
{
    t->tt_r0 = t->tt_i;
    t->tt_steps = 0;
    t->tt_abs = 0;
    t->tt_nc = 0;
}

/* the position is known modulo the repeat length only: wait for the cam again */
static void unresolve(ce_trig *t)
{
    t->tt_i %= t->tt_s;
    t->tt_k = -1;
    t->tt_turns = 0;
    t->tt_bad = 0;
    reset_origin(t);
    set_level(t);
}

/* sync is lost: a pattern error */
static void drop(ce_trig *t)
{
    t->errors++;
    t->tt_trk = 0;
    t->tt_k = -1;
    t->tt_nc = 0;
    t->tt_bad = 0;
    t->tt_nrej = 0;
    t->mt_nr = 0;
    set_level(t);
}

static void add_time(ce_trig *t, p_u32 now)
{
    int i;

    for (i = 7; i > 0; i--)
        t->tt_t[i] = t->tt_t[i - 1];
    t->tt_t[0] = now;
    if (t->tt_nteeth < 8)
        t->tt_nteeth++;
    t->hist[0] = now;
    t->nhist = 1;
    t->t_tooth = now;
    t->teeth++;
}

/* signed angle a - b in [-36000, 36000) cdeg, for angles in the cycle */
static p_s32 sdist(p_s32 a, p_s32 b)
{
    return ce_wrap(a - b + CE_REV, CE_CYCLE) - CE_REV;
}

static p_s32 iabs(p_s32 a)
{
    return a < 0 ? -a : a;
}

/* the cam table tooth nearest to cycle angle a: 1 and its offset (a - tooth) if
   within the shape's tolerance */
static int near_cam(const ce_shape *sh, p_s32 a, p_s32 *dev)
{
    int c;
    p_s32 d, best = CE_CYCLE;

    for (c = 0; c < sh->ncam; c++) {
        d = sdist(a, sh->cam[c]);
        if (iabs(d) < iabs(best))
            best = d;
    }
    if (iabs(best) > sh->cam_tol)
        return 0;
    *dev = best;
    return 1;
}

/* How well does repeat k of the pattern explain the cam edges recorded so far? Gives
   the edges that fit no cam tooth (strays), or -1 if a cam tooth that fell inside the
   travelled span (less the tolerance at both ends) has no edge. */
static int hyp_strays(const ce_trig *t, int k)
{
    const ce_shape *sh = t->tt_shape;
    p_s32 base = sh_ang(sh, t->tt_r0 + k * t->tt_s), rel, dev;
    int c, e, found, strays = 0;

    for (c = 0; c < sh->ncam; c++) {
        rel = ce_wrap(sh->cam[c] - base, CE_CYCLE);
        if (rel < sh->cam_tol || rel + sh->cam_tol > t->tt_abs)
            continue;
        found = 0;
        for (e = 0; e < t->tt_nc; e++)
            if (iabs(t->tt_ca[e] - rel) <= sh->cam_tol)
                found = 1;
        if (!found)
            return -1;
    }
    for (e = 0; e < t->tt_nc; e++)
        if (!near_cam(sh, ce_wrap(base + t->tt_ca[e], CE_CYCLE), &dev))
            strays++;
    return strays;
}

#define TT_MAXSTRAY 2

/* Decide the 720-degree phase once a whole cycle of cam edges is on record. Before
   that a stray cam pulse can fit a wrong repeat while ruling out the right one (some
   cam patterns, like Subaru's 7 teeth, look alike at 180-degree shifts). Over a whole
   cycle a wrong repeat misses real cam teeth, so the one repeat that has every tooth
   and the fewest strays (at most TT_MAXSTRAY) wins; strays then never move the phase,
   and a stray every cycle does not keep it from being found. */
static void try_resolve(ce_trig *t)
{
    int k, m = t->tt_nt / t->tt_s, best = -1, kv = 0, tie = 0, n;

    if (t->tt_nc == 0 || t->tt_abs < CE_CYCLE)
        return;
    for (k = 0; k < m; k++) {
        n = hyp_strays(t, k);
        if (n < 0)
            continue;
        if (best < 0 || n < best) {
            best = n;
            kv = k;
            tie = 0;
        } else if (n == best) {
            tie = 1;
        }
    }
    if (best >= 0 && best <= TT_MAXSTRAY && !tie) {
        t->noise += (p_u32)best;
        t->tt_k = kv;
        t->tt_i = (t->tt_r0 + kv * t->tt_s + t->tt_steps) % t->tt_nt;
        t->tt_turns = 0;
        t->tt_bad = 0;
        t->tt_nc = 0;
        set_level(t);
    } else {
        t->noise++;              /* nothing fits clearly: start the record over */
        reset_origin(t);
    }
}

/* Look for the one place that fits the last win gaps. The window may hold a stray
   edge that happens to look like the pattern's gap, so a place found here only counts
   after a whole repeat of the pattern has been tracked against the table (a wrong place
   meets the real gap where the table has an ordinary one, and drops). Until then there
   is no sync, the speed ring holds only tracked teeth, and cam edges are not recorded. */
static int acquire(ce_trig *t)
{
    const ce_shape *sh = t->tt_shape;
    p_u32 d[8];
    int j, r, found = -1, cnt = 0;

    if (sh->win > 7 || t->tt_nteeth < sh->win + 1)
        return 0;
    for (j = 0; j < sh->win; j++)
        d[j] = ce_time_since(t->tt_t[j], t->tt_t[j + 1]);
    for (r = 0; r < t->tt_s; r++)
        if (win_fits(sh, r, d)) {
            cnt++;
            found = r;
        }
    if (cnt != 1)
        return 0;
    t->tt_trk = 1;
    t->tt_i = found;
    t->tt_k = t->tt_s == t->tt_nt ? 0 : -1;
    t->tt_nrej = 0;
    t->tt_bad = 0;
    t->tt_turns = 0;
    reset_origin(t);
    t->tt_gd = d[0];
    t->tt_gn = sh_gap(sh, found - 1);
    t->tt_conf = t->tt_s;
    t->mt_nr = 0;
    t->rev_us = 0;
    ce_trig_ring(t, t->tt_t[0], 0L);
    return 1;
}

static int emit(ce_trig *t)
{
    const ce_shape *sh = t->tt_shape;

    set_level(t);
    if (t->sync == CE_SYNC_NONE)
        return CE_TRIG_NOTHING;
    t->period = t->sync == CE_SYNC_FULL ? CE_CYCLE : CE_REV;
    t->angle = ce_wrap(sh_ang(sh, t->tt_i) + t->offset, t->period);
    t->next = t->angle + sh_gap(sh, t->tt_i);
    return t->rev_us != 0u ? CE_TRIG_TOOTH : CE_TRIG_NOTHING;
}

int ce_trigtab_crank(ce_trig *t, p_u32 now)
{
    const ce_shape *sh = t->tt_shape;
    p_u32 d;
    p_s32 n;
    p_u64 got, want;

    if (sh == 0)
        return CE_TRIG_NOTHING;
    if (!t->tt_trk) {
        add_time(t, now);
        if (!acquire(t))
            return CE_TRIG_NOTHING;
        return emit(t);
    }
    d = ce_time_since(now, t->tt_t[0]);
    n = sh_gap(sh, t->tt_i);
    /* this gap against the one the last gap predicts for the table's angle n:
       d * gn against gd * n (the speeds d / n and gd / gn) */
    got = (p_u64)d * (p_u64)t->tt_gn;
    want = (p_u64)t->tt_gd * (p_u64)n;
    if (got * 8u < want * 5u) {
        t->noise++;
        if (++t->tt_nrej < 2)
            return CE_TRIG_NOTHING;          /* one stray edge: ignore it */
        drop(t);                             /* two in a row: we are out of step */
        add_time(t, now);
        return CE_TRIG_NOTHING;
    }
    if (got * 4u > want * 5u || got * 4u < want * 3u) {
        drop(t);                             /* a lost or extra tooth, or a speed jump */
        add_time(t, now);
        return CE_TRIG_NOTHING;
    }
    t->tt_nrej = 0;
    t->tt_gd = d;
    t->tt_gn = n;
    add_time(t, now);
    ce_trig_ring(t, now, n);
    if (t->tt_conf > 0) {
        t->tt_i = (t->tt_i + 1) % (t->tt_k < 0 ? t->tt_s : t->tt_nt);
        if (--t->tt_conf == 0)
            reset_origin(t);                 /* confirmed: record cam edges from here */
        return emit(t);
    }
    if (t->tt_k < 0) {
        t->tt_abs += n;
        t->tt_steps++;
        t->tt_i = (t->tt_i + 1) % t->tt_s;
        if (sh->ncam > 0)
            try_resolve(t);
    } else {
        t->tt_i = (t->tt_i + 1) % t->tt_nt;
        if (sh->ncam > 0 && t->tt_nt > t->tt_s && t->tt_i % sh->n == 0 && ++t->tt_turns > 3)
            unresolve(t);                    /* the cam signal has stopped */
    }
    return emit(t);
}

void ce_trigtab_cam(ce_trig *t, p_u32 now)
{
    const ce_shape *sh = t->tt_shape;
    p_s32 since, dev;

    if (sh == 0 || sh->ncam == 0 || !t->tt_trk || t->tt_conf > 0 || t->rev_us == 0u ||
        t->tt_nteeth == 0)
        return;
    since = (p_s32)ce_udiv_round((p_u64)ce_time_since(now, t->tt_t[0]) * (p_u64)CE_REV,
                                 (p_u64)t->rev_us);
    if (since > CE_REV)
        return;
    if (t->tt_k < 0) {
        if (t->tt_nc >= 16)
            reset_origin(t);
        t->tt_ca[t->tt_nc++] = t->tt_abs + since;
        try_resolve(t);
        return;
    }
    if (near_cam(sh, ce_wrap(sh_ang(sh, t->tt_i) + since, CE_CYCLE), &dev)) {
        t->tt_bad = 0;
        t->tt_turns = 0;
        t->cam_dev = dev;
        t->cam_n++;
        return;
    }
    /* not a cam tooth: noise. It never moves the phase; only a run of them drops it. */
    t->noise++;
    if (++t->tt_bad >= 8 && t->tt_nt > t->tt_s) {
        t->errors++;
        unresolve(t);
    }
}
