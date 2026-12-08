/* ce_trig.c - Miata NA CAS and NB crank/cam decoders (universal C).
 *
 * Cycle angles below are centidegrees after TDC of cylinder 1 (compression), before
 * the configured offset.
 *
 * NA CAS (1990-97): edge angles from rusEFI's recorded shape TT_MAZDA_MIATA_NA
 * (trigger_mazda.cpp: SGC fall 288.82 is the sync point, TDC 5.181 deg after it,
 * so TDC 1 = 294.0 in that shape's frame). These are measurements of the sensor,
 * converted here to the TDC-1 frame. SGT has four ~70 deg windows per cycle, SGC
 * two windows of different width. Both SGT edges are position teeth; the SGC level
 * at each edge tells them apart:
 *     SGC high from 283.04 to 426.00 and from 642.90 to 714.82 deg.
 *
 * NB (1999-2005): four narrow crank teeth per turn at 80 and 10 deg BTDC (gaps 70 /
 * 110 deg; the 70/110 pattern is from rusEFI's NB shape and a recorded NB2 capture,
 * the 80/10 BTDC placement is the usual figure and is set right with trigger_offset
 * and a timing light). The cam has a pair of teeth ~35-41 deg apart and a single one
 * 360 deg later; the pair's second rising edge (configured cam_sync angle) gives the
 * 720 deg phase. Crank alone repeats every 180 deg, so NB needs the cam to run.
 *
 * Missing-tooth wheel: N evenly spaced tooth positions per wheel turn, M adjacent ones
 * missing (36-1, 60-2, ...). A tooth gap more than halfway between one and M+1
 * ordinary gaps marks the first tooth after the missing ones (tooth 0, at
 * trigger_offset from TDC 1). On the crank the position is known modulo 360 deg
 * after the first gap; a cam tooth once per cycle at cam_sync_angle then gives 720.
 * On the cam the wheel gives 720 at the first gap. Rising edges only.
 *
 * Table shapes (CE_TRIG_SHAPE) are in ce_trigtab.c, rusEFI's shapes and decoder
 * (CE_TRIG_RUSEFI) in ce_trigrf.c.
 */
#include "ce_trig.h"
#include "ce_trigtab.h"
#include "ce_trigrf.h"
#include "ce_cfg.h"

typedef struct na_tooth {
    p_s32 angle;
    int rise;
    int cam;
} na_tooth;

static const na_tooth na_tab[8] = {
    {   865L, 0, 0 },   /* SGT fall,   8.65 ATDC 1 */
    { 11845L, 1, 0 },   /* SGT rise, 118.45 */
    { 18882L, 0, 0 },   /* SGT fall, 188.82 */
    { 29888L, 1, 1 },   /* SGT rise, 298.88 */
    { 36890L, 0, 1 },   /* SGT fall, 368.90 */
    { 47896L, 1, 0 },   /* SGT rise, 478.96 */
    { 54864L, 0, 0 },   /* SGT fall, 548.64 */
    { 65864L, 1, 1 }    /* SGT rise, 658.64 */
};

/* NB crank teeth: even index = after the long gap (80 BTDC), odd = after the short (10 BTDC) */
static const p_s32 nb_tab[8] = {
    10000L, 17000L, 28000L, 35000L, 46000L, 53000L, 64000L, 71000L
};

#define NB_ABS_WRAP 720000000L
#define STALL_US    500000UL

void ce_trig_init(ce_trig *t, int type, p_s32 offset_cdeg, p_s32 cam_sync_cdeg,
                  int invert_crank, int invert_cam)
{
    int i;
    unsigned char *b = (unsigned char *)t;

    for (i = 0; i < (int)sizeof(*t); i++)
        b[i] = 0;
    t->type = type;
    t->offset = offset_cdeg;
    t->cam_sync = cam_sync_cdeg;
    t->invert[0] = invert_crank ? 1 : 0;
    t->invert[1] = invert_cam ? 1 : 0;
    t->sync = CE_SYNC_NONE;
    t->period = CE_CYCLE;
}

static void lose_sync(ce_trig *t)
{
    t->sync = CE_SYNC_NONE;
    t->nhist = 0;
    t->rev_us = 0;
    t->nb_phase = 0;
    t->cam_seen = 0;
    t->cam_odd = 0;
    t->cam_good = 0;
    t->gap_last = 0;
    t->gap_prev = 0;
    t->mt_norm = 0;
    t->mt_aftergap = 0;
    t->mt_nr = 0;
    t->mt_camless = 0;
    ce_trigtab_reset(t);
    if (t->type == CE_TRIG_RUSEFI)
        ce_trigrf_reset(t);
}

/* returns P_FALSE if the edge came too soon after the last tooth to be real */
static p_bool push_tooth(ce_trig *t, p_u32 now)
{
    int i;

    if (t->nhist > 0 && t->rev_us != 0u &&
        ce_time_since(now, t->hist[0]) < t->rev_us / 40u) {   /* < 9 degrees */
        t->noise++;
        return P_FALSE;
    }
    for (i = 3; i > 0; i--)
        t->hist[i] = t->hist[i - 1];
    t->hist[0] = now;
    if (t->nhist < 4)
        t->nhist++;
    /* both patterns have two position teeth per 180 degrees */
    if (t->nhist >= 3)
        t->rev_us = (p_u32)(2u * ce_time_since(t->hist[0], t->hist[2]));
    t->t_tooth = now;
    t->teeth++;
    return P_TRUE;
}

/* speed from the last two teeth spanning `span` cdeg (about 180 deg): uses the
   pattern's real tooth spacing instead of a nominal 180 */
static void set_rev(ce_trig *t, p_s32 span)
{
    if (t->nhist >= 3 && span > 0)
        t->rev_us = ce_mul_div_round(ce_time_since(t->hist[0], t->hist[2]), (p_u32)CE_REV, (p_u32)span);
}

static int popcount8(unsigned m)
{
    int n = 0;
    while (m) {
        n += (int)(m & 1u);
        m >>= 1;
    }
    return n;
}

static int lowest_bit(unsigned m)
{
    int i;
    for (i = 0; i < 8; i++)
        if (m & (1u << i))
            return i;
    return -1;
}

static int na_resolve(ce_trig *t, unsigned cand)
{
    int i, first;

    if (cand == 0u)
        return -1;
    if (popcount8(cand) == 1) {
        t->idx = lowest_bit(cand);
        return CE_SYNC_FULL;
    }
    first = lowest_bit(cand) % 4;
    for (i = 0; i < 8; i++)
        if ((cand & (1u << i)) && i % 4 != first)
            return CE_SYNC_NONE;
    t->idx = first;
    return CE_SYNC_HALF;
}

static int na_sgt_edge(ce_trig *t, int rise, p_u32 now)
{
    unsigned match = 0u, allowed, cand;
    int i, s, was = t->sync;
    p_s32 a, b;

    for (i = 0; i < 8; i++)
        if (na_tab[i].rise == rise && na_tab[i].cam == t->lvl[1])
            match |= 1u << i;
    if (!push_tooth(t, now))
        return CE_TRIG_NOTHING;
    if (t->sync == CE_SYNC_FULL)
        allowed = 1u << ((t->idx + 1) % 8);
    else if (t->sync == CE_SYNC_HALF)
        allowed = (1u << ((t->idx + 1) % 4)) | (1u << ((t->idx + 1) % 4 + 4));
    else
        allowed = 0xFFu;
    cand = match & allowed;
    if (cand == 0u && t->sync != CE_SYNC_NONE) {
        t->errors++;
        t->sync = CE_SYNC_NONE;
        cand = match;
    }
    s = na_resolve(t, cand);
    t->sync = s < 0 ? CE_SYNC_NONE : s;
    if (t->sync == CE_SYNC_NONE)
        return CE_TRIG_NOTHING;
    if (was == CE_SYNC_NONE || (was == CE_SYNC_HALF && t->sync == CE_SYNC_FULL))
        t->syncs++;
    if (t->sync == CE_SYNC_FULL) {
        t->period = CE_CYCLE;
        a = na_tab[t->idx].angle;
        b = na_tab[(t->idx + 1) % 8].angle;
        set_rev(t, ce_wrap(a - na_tab[(t->idx + 6) % 8].angle, CE_CYCLE));
    } else {
        t->period = CE_REV;
        a = na_tab[t->idx].angle;
        b = na_tab[(t->idx + 1) % 4].angle;
        set_rev(t, ce_wrap(a - na_tab[(t->idx + 2) % 4].angle, CE_REV));
    }
    t->angle = ce_wrap(a + t->offset, t->period);
    t->next = t->angle + ce_wrap(b - a, t->period);
    return t->rev_us != 0u ? CE_TRIG_TOOTH : CE_TRIG_NOTHING;
}

/* ---------------------------------------------------------------- NB */

static p_s32 circ_dist(p_s32 a, p_s32 b)
{
    p_s32 d = ce_wrap(a - b, CE_CYCLE);
    return d > CE_REV ? CE_CYCLE - d : d;
}

/* whether to take a cam reading. Once two readings in a row have agreed, one that
   disagrees is more likely noise than a slipped cycle: count it as an error and keep
   the phase; a second in a row moves it. Before that (a reading may itself have been
   noise) a disagreeing reading is taken at once. The second disagreeing reading must
   come about a cycle after the first: a cam tooth comes once a cycle, so two within a
   turn cannot both be real. */
static int cam_take(ce_trig *t, int agrees, p_u32 now)
{
    if (t->sync != CE_SYNC_FULL) {
        t->cam_odd = 0;
        t->cam_good = 1;
        return 1;
    }
    if (agrees) {
        t->cam_odd = 0;
        if (t->cam_good < 2)
            t->cam_good++;
        return 1;
    }
    if (t->cam_good >= 2) {
        if (t->cam_odd == 0) {
            t->errors++;
            t->cam_odd = 1;
            t->cam_odd_t = now;
            return 0;
        }
        if ((p_u64)ce_time_since(now, t->cam_odd_t) * 2u < (p_u64)t->rev_us * 3u) {
            t->noise++;
            return 0;
        }
    }
    t->errors++;
    t->cam_odd = 0;
    t->cam_good = 1;
    return 1;
}

static int nb_crank_rise(ce_trig *t, p_u32 now)
{
    p_u32 gap = 0;
    int ph = 0, expect;

    if (t->nhist > 0)
        gap = ce_time_since(now, t->hist[0]);
    if (!push_tooth(t, now))
        return CE_TRIG_NOTHING;
    t->gap_prev = t->gap_last;
    t->gap_last = gap;
    if (t->gap_prev != 0u && t->gap_last != 0u) {
        /* compare in 64 bits: gaps can be up to 0.5 s */
        p_u64 g = (p_u64)t->gap_last, p = (p_u64)t->gap_prev;
        if (g * 5u < p * 4u)
            ph = 2;               /* after the short (70 deg) gap: 10 BTDC tooth */
        else if (g * 4u > p * 5u)
            ph = 1;               /* after the long (110 deg) gap: 80 BTDC tooth */
    }
    if (t->nb_phase != 0) {
        expect = t->nb_phase == 1 ? 2 : 1;
        if (ph != 0 && ph != expect) {
            t->errors++;
            t->sync = CE_SYNC_NONE;
            t->cam_seen = 0;
            t->nb_phase = ph;
        } else {
            t->nb_phase = expect;
        }
    } else {
        t->nb_phase = ph;
    }
    t->nb_abs += (p_s32)(t->nb_phase == 2 ? 7000 : 11000);
    if (t->nb_abs >= NB_ABS_WRAP) {
        t->nb_abs -= NB_ABS_WRAP;
        t->cam_abs -= NB_ABS_WRAP;
    }
    if (t->sync != CE_SYNC_FULL)
        return CE_TRIG_NOTHING;
    t->idx = (t->idx + 1) % 8;
    if ((t->idx % 2 == 0 ? 1 : 2) != t->nb_phase) {
        t->errors++;
        t->sync = CE_SYNC_NONE;
        t->cam_seen = 0;
        return CE_TRIG_NOTHING;
    }
    t->period = CE_CYCLE;
    t->angle = ce_wrap(nb_tab[t->idx] + t->offset, CE_CYCLE);
    t->next = t->angle + (p_s32)(t->idx % 2 == 0 ? 7000 : 11000);
    return t->rev_us != 0u ? CE_TRIG_TOOTH : CE_TRIG_NOTHING;
}

static void nb_cam_rise(ce_trig *t, p_u32 now)
{
    p_s32 since_tooth, cam_abs, est, d, best_d = CE_CYCLE;
    int i, best = -1;

    if (t->nb_phase == 0 || t->rev_us == 0u || t->nhist == 0) {
        t->cam_seen = 0;
        return;
    }
    since_tooth = (p_s32)ce_udiv_round((p_u64)ce_time_since(now, t->hist[0]) * (p_u64)CE_REV,
                                       (p_u64)t->rev_us);
    if (since_tooth > 18000L)
        since_tooth = 18000L;
    cam_abs = t->nb_abs + since_tooth;
    if (t->cam_seen && cam_abs - t->cam_abs < 9000L) {
        /* second edge of the pair: cycle angle of the last crank tooth follows */
        est = t->cam_sync - since_tooth;
        for (i = (t->nb_phase == 1 ? 0 : 1); i < 8; i += 2) {
            d = circ_dist(nb_tab[i], est);
            if (d < best_d) {
                best_d = d;
                best = i;
            }
        }
        if (best >= 0 && cam_take(t, best == t->idx, now)) {
            if (t->sync != CE_SYNC_FULL)
                t->syncs++;
            t->idx = best;
            t->sync = CE_SYNC_FULL;
            /* cam phase: where the edge came, against where cam_sync says it belongs
               (positive = later = cam retarded) */
            t->cam_dev = ce_wrap(nb_tab[best] + since_tooth - t->cam_sync + CE_REV, CE_CYCLE) - CE_REV;
            t->cam_n++;
        }
    }
    t->cam_abs = cam_abs;
    t->cam_seen = 1;
}

/* ---------------------------------------------------------------- wheel */

void ce_trig_wheel(ce_trig *t, int teeth, int missing, int on_cam, int use_cam)
{
    t->mt_n = teeth;
    t->mt_m = missing;
    t->mt_on_cam = on_cam ? 1 : 0;
    t->mt_use_cam = use_cam && !on_cam ? 1 : 0;
}

static p_s32 mt_turn(const ce_trig *t)
{
    return t->mt_on_cam ? CE_CYCLE : CE_REV;
}

/* angle of tooth k from tooth 0 */
static p_s32 mt_ang(const ce_trig *t, int k)
{
    return (p_s32)k * mt_turn(t) / (p_s32)t->mt_n;
}

/* angle from tooth k to the next tooth (across the gap after the last one) */
static p_s32 mt_step(const ce_trig *t, int k)
{
    if (k >= t->mt_n - t->mt_m - 1)
        return mt_turn(t) - mt_ang(t, k);
    return mt_ang(t, k + 1) - mt_ang(t, k);
}

/* record a tooth `travel` cdeg after the previous one; speed over about 90 deg */
void ce_trig_ring(ce_trig *t, p_u32 now, p_s32 travel)
{
    int i, q;

    for (i = 15; i > 0; i--) {
        t->mt_t[i] = t->mt_t[i - 1];
        t->mt_a[i] = t->mt_a[i - 1] + travel;
    }
    t->mt_t[0] = now;
    t->mt_a[0] = 0;
    if (t->mt_nr < 16)
        t->mt_nr++;
    for (q = 1; q < t->mt_nr - 1 && t->mt_a[q] < 9000L; q++)
        ;
    if (q < t->mt_nr && t->mt_a[q] > 0)
        t->rev_us = ce_mul_div_round(ce_time_since(now, t->mt_t[q]), (p_u32)CE_REV, (p_u32)t->mt_a[q]);
}

static int mt_crank(ce_trig *t, p_u32 now)
{
    int real = t->mt_n - t->mt_m, was = t->sync, gap_tooth = 0;
    p_u32 gap = t->nhist > 0 ? ce_time_since(now, t->hist[0]) : 0u;
    p_s32 travel, a;

    /* noise: closer than a quarter of an ordinary gap */
    if (t->mt_norm != 0u && gap < t->mt_norm / 4u) {
        t->noise++;
        return CE_TRIG_NOTHING;
    }
    /* a long gap is the missing teeth; never two in a row, so a tooth after a gap is
       ordinary and refreshes mt_norm (a glitch or a sudden slow-down that shrank
       mt_norm cannot make every later tooth look like the gap) */
    if (t->mt_norm != 0u && !t->mt_aftergap &&
        (p_u64)gap * 2u > (p_u64)t->mt_norm * (p_u64)(t->mt_m + 2))
        gap_tooth = 1;
    t->mt_aftergap = gap_tooth;
    t->hist[0] = now;
    t->nhist = 1;
    t->t_tooth = now;
    t->teeth++;

    if (gap_tooth) {
        if (t->sync != CE_SYNC_NONE && t->mt_k != real - 1) {
            t->errors++;                  /* the gap came early: noise, lost teeth */
            t->sync = CE_SYNC_NONE;       /* or a slow-down; wait for the next gap */
            t->mt_nr = 0;
            t->cam_good = 0;
            return CE_TRIG_NOTHING;
        }
        travel = t->sync != CE_SYNC_NONE ? mt_step(t, real - 1) : 0;
        t->mt_k = 0;
        if (t->mt_on_cam) {
            t->sync = CE_SYNC_FULL;
        } else {
            t->mt_half ^= 1;
            if (t->mt_camless < 100)
                t->mt_camless++;
            if (t->mt_use_cam && t->mt_camless > 2 && t->sync == CE_SYNC_FULL) {
                t->sync = CE_SYNC_HALF;   /* the cam signal stopped */
                t->cam_good = 0;
            }
            if (t->sync == CE_SYNC_NONE)
                t->sync = CE_SYNC_HALF;
        }
        if (was == CE_SYNC_NONE)
            t->syncs++;
    } else {
        if (gap != 0u)
            t->mt_norm = gap;
        if (t->sync == CE_SYNC_NONE)
            return CE_TRIG_NOTHING;
        if (t->mt_k + 1 >= real) {
            t->errors++;                  /* no gap where it belongs */
            t->sync = CE_SYNC_NONE;
            t->mt_nr = 0;
            t->cam_good = 0;
            return CE_TRIG_NOTHING;
        }
        travel = mt_step(t, t->mt_k);
        t->mt_k++;
    }
    ce_trig_ring(t, now, travel);

    a = mt_ang(t, t->mt_k);
    if (t->sync == CE_SYNC_FULL) {
        t->period = CE_CYCLE;
        if (!t->mt_on_cam && t->mt_half)
            a += CE_REV;
    } else {
        t->period = CE_REV;
    }
    t->angle = ce_wrap(a + t->offset, t->period);
    t->next = t->angle + mt_step(t, t->mt_k);
    return t->rev_us != 0u ? CE_TRIG_TOOTH : CE_TRIG_NOTHING;
}

/* the cam tooth: picks which crank turn this is, and measures the cam phase */
static void mt_cam(ce_trig *t, p_u32 now)
{
    p_s32 since, a0, a1, d0, d1, cam;
    int half;

    if (!t->mt_use_cam || t->sync == CE_SYNC_NONE || t->rev_us == 0u)
        return;
    since = (p_s32)ce_udiv_round((p_u64)ce_time_since(now, t->hist[0]) * (p_u64)CE_REV,
                                 (p_u64)t->rev_us);
    if (since > CE_REV)
        return;
    /* the edge's cycle angle if this is the first turn, and if it is the second */
    a0 = ce_wrap(mt_ang(t, t->mt_k) + t->offset + since, CE_CYCLE);
    a1 = ce_wrap(a0 + CE_REV, CE_CYCLE);
    d0 = circ_dist(a0, t->cam_sync);
    d1 = circ_dist(a1, t->cam_sync);
    half = d1 < d0 ? 1 : 0;
    if ((half ? d1 : d0) > 9000L) {
        t->noise++;                       /* nowhere near where the cam tooth belongs */
        return;
    }
    if (t->sync != CE_SYNC_FULL) {
        /* full sync needs two cam teeth a cycle apart that agree, so one noise pulse
           near the cam position cannot put the engine a turn out */
        if (t->cam_good == 0 || half != t->mt_half) {
            t->mt_half = half;
            t->cam_good = 1;
            t->mt_camless = 0;
            return;
        }
        t->cam_good = 2;                  /* two in a row agreed: confirmed */
    } else if (!cam_take(t, half == t->mt_half, now)) {
        return;
    }
    cam = half ? a1 : a0;
    if (t->sync != CE_SYNC_FULL)
        t->syncs++;
    t->mt_half = half;
    t->mt_camless = 0;
    t->sync = CE_SYNC_FULL;
    t->cam_dev = ce_wrap(cam - t->cam_sync + CE_REV, CE_CYCLE) - CE_REV;
    t->cam_n++;
}

void ce_trig_level(ce_trig *t, int ch, int level)
{
    if (ch >= 0 && ch <= 1)
        t->lvl[ch] = (level ? 1 : 0) ^ t->invert[ch];
}

int ce_trig_edge(ce_trig *t, int ch, int level, p_u32 now)
{
    int lv;

    if (ch < 0 || ch > 1)
        return CE_TRIG_NOTHING;
    lv = (level ? 1 : 0) ^ t->invert[ch];
    if (lv == t->lvl[ch] && t->teeth != 0u)
        return CE_TRIG_NOTHING;      /* not an edge (bounce, or a missed one) */
    t->lvl[ch] = lv;
    if (t->type == CE_TRIG_RUSEFI)
        return ce_trigrf_edge(t, ch, lv, now);
    if (t->type == CE_TRIG_WHEEL) {
        if (!lv)
            return CE_TRIG_NOTHING;
        if (ch == 0)
            return t->mt_n - t->mt_m >= 2 ? mt_crank(t, now) : CE_TRIG_NOTHING;
        mt_cam(t, now);
        return CE_TRIG_NOTHING;
    }
    if (t->type == CE_TRIG_SHAPE) {
        if (!lv)
            return CE_TRIG_NOTHING;
        if (ch == 0)
            return ce_trigtab_crank(t, now);
        ce_trigtab_cam(t, now);
        return CE_TRIG_NOTHING;
    }
    if (t->type == CE_TRIG_NA_CAS) {
        if (ch == 0)
            return na_sgt_edge(t, lv, now);
        return CE_TRIG_NOTHING;      /* SGC: only its level is used */
    }
    if (ch == 0)
        return lv ? nb_crank_rise(t, now) : CE_TRIG_NOTHING;
    if (lv)
        nb_cam_rise(t, now);
    return CE_TRIG_NOTHING;
}

int ce_trig_timeout(ce_trig *t, p_u32 now)
{
    if (t->nhist > 0 && ce_time_since(now, t->hist[0]) > STALL_US) {
        lose_sync(t);
        return 1;
    }
    return 0;
}

p_u32 ce_trig_rpm(const ce_trig *t)
{
    if (t->rev_us == 0u)
        return 0u;
    return ce_udiv_round((p_u64)60000000UL, (p_u64)t->rev_us);
}
