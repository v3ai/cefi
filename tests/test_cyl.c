/* test_cyl.c - ce_cyl.h: per-cylinder fuel trims, odd fire, two coils, single point
 * injection and the wall film per injection.
 *
 * The library tests are rusEFI's unit tests with their numbers, run against rusEFI's own
 * test binary at 4185dc5 (FuelMath.CylinderFuelTrim, FuelMath.testDifferentInjectionModes,
 * issues.oneCylinderBatchDeliversWholeCycleFuel, issues.multiCylinderBatchHalvesFuel,
 * OddFire.*, OddFireRunningMode.hd). The engine tests run the real scheduler on the
 * simulated NA signals (the same simulator as test_engine.c, trimmed). */
#include <string.h>
#include "t.h"
#include "ce_engine.h"
#include "ce_stim.h"
#include "ce_fmath.h"
#include "ce_cfg.h"
#include "fx_ignidle.h"

#define MAXLOG 3000

typedef struct csim {
    ce_cfg c;
    ce_engine e;
    ce_cyl_cfg y;
    signed char trim[CE_NCYL_MAX * CE_CYL_TRIM_N * CE_CYL_TRIM_N];
    p_u16 load_bins[CE_CYL_TRIM_N], rpm_bins[CE_CYL_TRIM_N];
    ce_stim_pat pat;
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
    p_u32 max_coil_on;
    p_u32 on_since[CE_NOUT];
    int bad_order;
    p_u16 adc[CE_NAN];
} csim;

static csim S;

static p_u16 counts(p_s32 mv, p_s32 div)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)div);
}

/* a 4 cylinder engine on the NA signals; order like "1342" */
static void sim_init(csim *s, int n, const char *order, int ign, int inj)
{
    int k;

    memset(s, 0, sizeof(*s));
    ce_cfg_defaults(&s->c);
    ce_stim_pat_na(&s->pat);
    s->c.ase_time = 0;                  /* steady fuel */
    s->c.cylinders = (p_u8)n;
    memset(s->c.firing_order, 0, sizeof(s->c.firing_order));
    for (k = 0; k < n; k++)
        s->c.firing_order[k] = (p_u8)(order[k] - '0');
    s->c.ign_mode = (p_u8)(ign == CE_IGN_TWO ? CE_IGN_WASTED : ign);    /* two coils is the library's mode, not the tune's */
    s->c.inj_mode = (p_u8)inj;
    ce_cyl_defaults(&s->y);
    if (ign == CE_IGN_TWO)
        s->y.ign_mode = CE_IGN_TWO;
    s->now = 1000000UL;
    s->next_slow = s->now;
    s->t_ang0 = s->now;
    s->ang0 = 1000;
    s->adc[CE_AN_VBAT] = counts(14000, 5853);
    s->adc[CE_AN_VIGN] = counts(14000, 5853);
    s->adc[CE_AN_MAP] = counts(457, 1560);      /* 40 kPa */
    s->adc[CE_AN_CLT] = counts(523, 1560);      /* 80 C */
    s->adc[CE_AN_IAT] = counts(2198, 1560);     /* 20 C */
    s->adc[CE_AN_TPS] = counts(500, 1560);
}

static void sim_start(csim *s, int with_cyl)
{
    ce_engine_init(&s->e, &s->c);
    if (with_cyl)
        s->e.cyl = &s->y;
    s->cyc = 0;
    s->pi = 0;
    while (s->pi < s->pat.n && s->pat.e[s->pi].ang <= s->ang0)
        s->pi++;
    if (s->pi == s->pat.n) {
        s->pi = 0;
        s->cyc = 1;
    }
}

static p_s32 abs_edge(const csim *s)
{
    return s->cyc * CE_CYCLE + s->pat.e[s->pi].ang;
}

static p_u32 time_of(const csim *s, p_s32 a)
{
    return s->t_ang0 + ce_udiv_round((p_u64)(a - s->ang0) * (p_u64)s->us_cycle, (p_u64)CE_CYCLE);
}

static p_s32 angle_at(const csim *s, p_u32 t)
{
    p_s32 d = (p_s32)ce_udiv_round((p_u64)ce_time_since(t, s->t_ang0) * (p_u64)CE_CYCLE,
                                   (p_u64)s->us_cycle);
    return ce_wrap(s->ang0 + d, CE_CYCLE);
}

static void do_action(csim *s, const ce_act *a)
{
    int o = a->out;

    if (s->on[o] && a->on)
        s->bad_order++;
    if (s->on[o] && !a->on && CE_IS_IGN(o)) {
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

static void run_until(csim *s, p_u32 until)
{
    ce_act a;
    p_u32 tq, te;
    int edge_due;

    for (;;) {
        edge_due = 0;
        te = until;
        if (s->us_cycle) {
            p_u32 tn = time_of(s, abs_edge(s));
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
        (void)ce_engine_edge(&s->e, s->pat.e[s->pi].ch, s->pat.e[s->pi].lvl, te);
        if (++s->pi == s->pat.n) {
            s->pi = 0;
            s->cyc++;
        }
    }
    s->now = until;
}

static void run(csim *s, p_u32 rpm, int cycles)
{
    p_s32 a_now;
    p_u32 end;

    if (s->us_cycle) {
        a_now = s->ang0 + (p_s32)ce_udiv_round((p_u64)ce_time_since(s->now, s->t_ang0) * CE_CYCLE,
                                               (p_u64)s->us_cycle);
        s->ang0 = a_now;
        s->t_ang0 = s->now;
    }
    s->us_cycle = ce_udiv_round((p_u64)120000000UL, (p_u64)rpm);
    end = s->now + s->us_cycle * (p_u32)cycles;
    run_until(s, end);
}

/* start the engine and let it run: cranking, then `rpm` for 12 cycles */
static void warm(csim *s, p_u32 rpm, int with_cyl)
{
    sim_start(s, with_cyl);
    run(s, 250, 3);
    run(s, rpm, 12);
}

/* ---------------------------------------------------------------- the library */

static int near_f(float a, float b, float tol)
{
    return ce_fabs(a - b) <= tol;
}

static void lib_modes(void)
{
    /* issues.oneCylinderBatchDeliversWholeCycleFuel / multiCylinderBatchHalvesFuel */
    CHECK(near_f(ce_cyl_inj_multiplier(CE_INJ_SEQ, 1), 1.0f, 0.00001f));
    CHECK(near_f(ce_cyl_inj_multiplier(CE_INJ_BATCH, 1), 1.0f, 0.00001f));
    EQ(ce_cyl_injections(CE_INJ_BATCH, 1), 1);
    CHECK(near_f(ce_cyl_inj_multiplier(CE_INJ_BATCH, 2), 0.5f, 0.00001f));
    EQ(ce_cyl_injections(CE_INJ_BATCH, 2), 2);
    CHECK(near_f(ce_cyl_inj_multiplier(CE_INJ_BATCH, 4), 0.5f, 0.00001f));
    EQ(ce_cyl_injections(CE_INJ_BATCH, 4), 2);

    /* FuelMath.testDifferentInjectionModes: a 40 ms cycle fuel gives 20 ms batch, 10 ms
       simultaneous (4 cylinders), 40 ms sequential and single point */
    EQ(ce_f2i_round(40.0f * ce_cyl_inj_multiplier(CE_INJ_BATCH, 4) * 1000.0f), 20000);
    EQ(ce_f2i_round(40.0f * ce_cyl_inj_multiplier(CE_INJ_SIMUL, 4) * 1000.0f), 10000);
    EQ(ce_f2i_round(40.0f * ce_cyl_inj_multiplier(CE_INJ_SEQ, 4) * 1000.0f), 40000);
    EQ(ce_f2i_round(40.0f * ce_cyl_inj_multiplier(CE_INJ_POINT, 4) * 1000.0f), 40000);
    EQ(ce_cyl_injections(CE_INJ_SIMUL, 4), 4);
    EQ(ce_cyl_injections(CE_INJ_POINT, 4), 4);
    EQ(ce_cyl_injections(CE_INJ_SEQ, 4), 1);
    CHECK(near_f(ce_cyl_inj_multiplier(CE_INJ_SIMUL, 0), 0.0f, 0.00001f));

    /* getNumberOfSparks and getIgnitionPinForIndex */
    EQ(ce_cyl_sparks(CE_IGN_SINGLE, 4), 4);
    EQ(ce_cyl_sparks(CE_IGN_TWO, 4), 2);
    EQ(ce_cyl_sparks(CE_IGN_COP, 4), 1);
    EQ(ce_cyl_sparks(CE_IGN_WASTED, 4), 2);
    EQ(ce_cyl_coil_index(CE_IGN_SINGLE, 4, 3), 0);
    EQ(ce_cyl_coil_index(CE_IGN_TWO, 4, 0), 0);
    EQ(ce_cyl_coil_index(CE_IGN_TWO, 4, 1), 1);
    EQ(ce_cyl_coil_index(CE_IGN_TWO, 4, 2), 0);
    EQ(ce_cyl_coil_index(CE_IGN_TWO, 6, 5), 1);
    EQ(ce_cyl_coil_index(CE_IGN_COP, 4, 3), 3);
    EQ(ce_cyl_coil_index(CE_IGN_WASTED, 4, 3), 1);
    EQ(ce_cyl_coil_index(CE_IGN_WASTED, 1, 0), 0);          /* no division by zero */
}

static void lib_masks(void)
{
    static const int fire[4] = { 0, 2, 3, 1 };      /* 1-3-4-2 */

    /* InjectionEvent::calculateInjectorOutputMask */
    EQ(ce_cyl_inj_mask(CE_INJ_SIMUL, 4, 1, fire), 15);
    EQ(ce_cyl_inj_mask(CE_INJ_POINT, 4, 2, fire), 1);
    EQ(ce_cyl_inj_mask(CE_INJ_SEQ, 4, 1, fire), 1 << 2);
    EQ(ce_cyl_inj_mask(CE_INJ_BATCH, 4, 0, fire), (1 << 0) | (1 << 3));   /* twin: position 2 */
    EQ(ce_cyl_inj_mask(CE_INJ_BATCH, 4, 1, fire), (1 << 2) | (1 << 1));   /* twin: position 3 */
    EQ(ce_cyl_inj_mask(CE_INJ_BATCH, 1, 0, fire), 1);
    EQ(ce_cyl_inj_mask(CE_INJ_SEQ, 4, 4, fire), 0);
}

static void lib_trim(void)
{
    static signed char t[CE_NCYL_MAX * 16];
    static const p_u16 lb[4] = { 20, 50, 80, 100 };
    static const p_u16 rb[4] = { 1000, 3000, 5000, 7000 };
    ce_cyl_cfg y;
    int i, li, ri;
    float m;

    ce_cyl_defaults(&y);
    /* no tables: 1 */
    CHECK(near_f(ce_cyl_fuel_trim(&y, 0, 3000.0f, 50.0f), 1.0f, 0.0f));
    EQ(ce_cyl_fuel_trim10(&y, 0, 3000.0f, 50.0f), 0);
    CHECK(near_f(ce_cyl_fuel_trim((const ce_cyl_cfg *)0, 0, 3000.0f, 50.0f), 1.0f, 0.0f));

    /* FuelMath.CylinderFuelTrim: setTable(fuelTrims[0..3], -4, -2, 2, 4) -> the injection
       mass of cylinder k is the untrimmed mass times 0.96, 0.98, 1.02, 1.04 (EPS4D) */
    memset(t, 0, sizeof(t));
    for (i = 0; i < 16; i++) {
        t[0 * 16 + i] = -20;            /* raw counts of 0.2 % */
        t[1 * 16 + i] = -10;
        t[2 * 16 + i] = 10;
        t[3 * 16 + i] = 20;
    }
    y.fuel_trim = t;
    y.fuel_load_bins = lb;
    y.fuel_rpm_bins = rb;
    CHECK(near_f(ce_cyl_fuel_trim(&y, 0, 1500.0f, 60.0f) * 0.072142f, 0.072142f * 0.96f, 0.0001f));
    CHECK(near_f(ce_cyl_fuel_trim(&y, 1, 1500.0f, 60.0f), 0.98f, 0.0001f));
    CHECK(near_f(ce_cyl_fuel_trim(&y, 2, 1500.0f, 60.0f), 1.02f, 0.0001f));
    CHECK(near_f(ce_cyl_fuel_trim(&y, 3, 1500.0f, 60.0f), 1.04f, 0.0001f));
    EQ(ce_cyl_fuel_trim10(&y, 0, 1500.0f, 60.0f), -40);
    EQ(ce_cyl_fuel_trim10(&y, 3, 1500.0f, 60.0f), 40);
    CHECK(near_f(ce_cyl_fuel_trim(&y, 4, 1500.0f, 60.0f), 1.0f, 0.0001f));   /* zero table */
    CHECK(near_f(ce_cyl_fuel_trim(&y, CE_NCYL_MAX, 1500.0f, 60.0f), 1.0f, 0.0f));
    CHECK(near_f(ce_cyl_fuel_trim(&y, -1, 1500.0f, 60.0f), 1.0f, 0.0f));

    /* interpolation: cylinder 5, trim % = 2 * load row + rpm column, table[load][rpm] */
    for (li = 0; li < 4; li++)
        for (ri = 0; ri < 4; ri++)
            t[5 * 16 + li * 4 + ri] = (signed char)(5 * (2 * li + ri));
    m = ce_cyl_fuel_trim(&y, 5, 4000.0f, 35.0f);        /* half way in both: (1+2+3+4)/4 = 2.5 % */
    CHECK(near_f(m, 1.025f, 0.0001f));
    EQ(ce_cyl_fuel_trim10(&y, 5, 4000.0f, 35.0f), 25);
    CHECK(near_f(ce_cyl_fuel_trim(&y, 5, 0.0f, 0.0f), 1.0f, 0.0001f));          /* clamped */
    CHECK(near_f(ce_cyl_fuel_trim(&y, 5, 99999.0f, 1000.0f), 1.09f, 0.0001f));  /* clamped */
    CHECK(near_f(ce_cyl_fuel_trim(&y, 5, 3000.0f, 80.0f), 1.05f, 0.0001f));     /* on a node */
    CHECK(near_f(ce_cyl_fuel_trim(&y, 5, 1000.0f, 20.0f), 1.00f, 0.0001f));
}

static void lib_odd(void)
{
    static const int fire[4] = { 0, 2, 3, 1 };
    ce_cyl_cfg y;
    float a[4];
    int i;

    ce_cyl_defaults(&y);
    CHECK(!ce_cyl_is_odd_fire(&y, 4));
    /* OddFire.*: cylinder 3 fires second, ten degrees late; cylinder 4 third, five early */
    y.timing_offset[2] = 10.0f;
    y.timing_offset[3] = -5.0f;
    CHECK(ce_cyl_is_odd_fire(&y, 4));
    CHECK(!ce_cyl_is_odd_fire(&y, 2));                  /* only counts the cylinders in use */
    for (i = 0; i < 4; i++)
        a[i] = ce_cyl_angle_offset(&y, 4, i, fire[i], 720.0f);
    CHECK(near_f(a[1] - a[0], 190.0f, 0.01f));
    CHECK(near_f(a[2] - a[0], 355.0f, 0.01f));
    CHECK(near_f(a[3] - a[0], 540.0f, 0.01f));
    EQ(ce_cyl_tdc_cdeg(&y, 4, 1, 2, CE_CYCLE), 19000);
    EQ(ce_cyl_tdc_cdeg(&y, 4, 2, 3, CE_CYCLE), 35500);
    EQ(ce_cyl_tdc_cdeg(&y, 4, 3, 1, CE_CYCLE), 54000);
    EQ(ce_cyl_tdc_cdeg(&y, 4, 0, 0, CE_CYCLE), 0);
    /* an offset that goes below 0 wraps */
    y.timing_offset[0] = -19.0f;
    EQ(ce_cyl_tdc_cdeg(&y, 4, 0, 0, CE_CYCLE), 70100);
    /* invalid: no offset */
    CHECK(near_f(ce_cyl_angle_offset(&y, 0, 0, 0, 720.0f), 0.0f, 0.0f));
    CHECK(near_f(ce_cyl_angle_offset(&y, 4, 4, 0, 720.0f), 0.0f, 0.0f));
    CHECK(near_f(ce_cyl_angle_offset((const ce_cyl_cfg *)0, 4, 1, 2, 720.0f), 180.0f, 0.0001f));
    /* OddFireRunningMode.hd: a 32 degree V twin, -19 and +13 */
    ce_cyl_defaults(&y);
    y.timing_offset[0] = -19.0f;
    y.timing_offset[1] = 13.0f;
    CHECK(near_f(ce_cyl_angle_offset(&y, 2, 0, 0, 720.0f), -19.0f, 0.0001f));
    CHECK(near_f(ce_cyl_angle_offset(&y, 2, 1, 1, 720.0f), 373.0f, 0.0001f));

    /* EngineCylinders.getAngleOffset: 1-3-4-2 without offsets, angles 0, 540, 180, 360 for
       cylinders 1..4 (positions 0, 3, 1, 2); an invalid cylinder count gives 0 */
    ce_cyl_defaults(&y);
    EQ(ce_cyl_tdc_cdeg(&y, 4, 0, 0, CE_CYCLE), 0);
    EQ(ce_cyl_tdc_cdeg(&y, 4, 3, 1, CE_CYCLE), 54000);
    EQ(ce_cyl_tdc_cdeg(&y, 4, 1, 2, CE_CYCLE), 18000);
    EQ(ce_cyl_tdc_cdeg(&y, 4, 2, 3, CE_CYCLE), 36000);
    EQ(ce_cyl_tdc_cdeg(&y, 0, 0, 0, CE_CYCLE), 0);
    EQ(ce_cyl_tdc_cdeg(&y, CE_NCYL_MAX + 1, 1, 1, CE_CYCLE), 0);
}

/* ignition.twoCoils (FRANKENSO_BMW_M73_F, 12 cylinders, order 1-7-5-11-3-9-6-12-2-8-4-10):
   the coil of the events alternates between the coils of cylinders 1 and 7 (rusEFI coil
   indices 0 and 6), and the spark angles are k * 720 / 12 */
static void lib_m73(void)
{
    static const int fire[12] = { 0, 6, 4, 10, 2, 8, 5, 11, 1, 7, 3, 9 };
    ce_cyl_cfg y;
    int i;

    ce_cyl_defaults(&y);
    for (i = 0; i < 12; i++) {
        int pos = ce_cyl_coil_index(CE_IGN_TWO, 12, i);

        EQ(fire[pos], i % 2 ? 6 : 0);
        EQ(ce_cyl_tdc_cdeg(&y, 12, i, fire[i], CE_CYCLE), i * 6000);
    }
}

static void lib_wall(void)
{
    ce_wall w;
    float c0, c1;

    ce_fx_wall_reset(&w);
    /* the mass part of WallFuel::adjust: (desired - (1 - alpha) film) / (1 - beta), not below 0 */
    c0 = ce_cyl_wall_cmd(&w, 1, 0.8f, 0.3f, 0.07f);
    CHECK(near_f(c0, 0.07f / 0.7f, 0.000001f));
    CHECK(near_f(w.film, 0.0f, 0.0f));          /* no film update */
    c1 = ce_fx_wall_adjust(&w, 1, 0.8f, 0.3f, 0.07f);
    CHECK(near_f(c1, c0, 0.0f));
    CHECK(near_f(w.film, 0.3f * c0, 0.000001f));
    /* a big film asks for nothing */
    w.film = 1.0f;
    CHECK(near_f(ce_cyl_wall_cmd(&w, 1, 0.8f, 0.3f, 0.07f), 0.0f, 0.0f));
    /* disabled: the desired mass */
    CHECK(near_f(ce_cyl_wall_cmd(&w, 0, 0.8f, 0.3f, 0.07f), 0.07f, 0.0f));
}

/* ---------------------------------------------------------------- the engine */

/* the compression TDC the engine publishes, by cylinder */
static p_s32 tdc_of(const csim *s, int c)
{
    return s->e.cur.tdc[c];
}

/* a coil fire (off event) matches cylinder c's TDC less the advance; returns the
   difference in cdeg, wrapped */
static p_s32 chk_mod = CE_CYCLE;    /* the period a coil fires at: CE_REV when each cylinder fires every turn */

static p_s32 fire_err(const csim *s, int i, int c)
{
    p_s32 want = ce_wrap(tdc_of(s, c) - s->e.cur.adv, chk_mod);

    return ce_wrap(s->la[i] - want + chk_mod / 2, chk_mod) - chk_mod / 2;
}

static p_s32 abs_s32(p_s32 v)
{
    return v < 0 ? -v : v;
}

/* every fire of coil `out` must match a cylinder of `mask`; counts per cylinder */
static void check_coils(csim *s, int from, const unsigned *mask, int ncyl, int cycles, int per_cycle,
                        const char *what)
{
    int i, c, o, bad = 0, got[CE_NCYL_MAX][CE_NCYL_MAX];

    memset(got, 0, sizeof(got));
    for (i = from; i < s->n; i++) {
        o = s->lo[i];
        if (s->lon[i] || !CE_IS_IGN(o))
            continue;
        for (c = 0; c < ncyl; c++)
            if ((mask[o - CE_OUT_IGN1] >> c) & 1u && abs_s32(fire_err(s, i, c)) <= 20) {
                got[o - CE_OUT_IGN1][c]++;
                break;
            }
        if (c == ncyl) {
            if (!bad)
                printf("  %s: IGN%d fired at %ld cdeg, no cylinder of its coil\n", what, o - CE_OUT_IGN1 + 1,
                       (long)s->la[i]);
            bad++;
        }
    }
    EQ(bad, 0);
    for (o = 0; o < CE_NCYL_MAX; o++)
        for (c = 0; c < CE_NCYL_MAX; c++) {
            int want = (mask[o] >> c) & 1u ? cycles * per_cycle : 0;
            if (got[o][c] < want - 1 || got[o][c] > want + 1) {
                printf("  %s: coil %d cylinder %d fired %d times, want %d\n", what, o + 1, c + 1, got[o][c],
                       want);
                CHECK(0);
            }
        }
    EQ(s->bad_order, 0);
    CHECK(s->max_coil_on <= (p_u32)s->c.max_dwell);
}

/* the injector end angles match the TDC less inj_end; returns the number of matches per
   cylinder in cnt[], bad = squirts that fit no cylinder of the mask */
static int check_inj(csim *s, int from, int out_k, unsigned mask, int ncyl, int *cnt, p_u32 *width)
{
    int i, j, c, bad = 0;
    p_s32 want, d;

    for (i = from; i < s->n; i++) {
        if (s->lon[i] || s->lo[i] != (unsigned char)CE_OUT_INJ(out_k))
            continue;
        for (c = 0; c < ncyl; c++) {
            if (!((mask >> c) & 1u))
                continue;
            want = ce_wrap(tdc_of(s, c) - s->e.cur.inj_end, CE_CYCLE);
            d = ce_wrap(s->la[i] - want + CE_CYCLE / 2, CE_CYCLE) - CE_CYCLE / 2;
            if (abs_s32(d) <= 20)
                break;
        }
        if (c == ncyl) {
            bad++;
            continue;
        }
        cnt[c]++;
        for (j = i - 1; j >= from && !(s->lo[j] == s->lo[i] && s->lon[j]); j--)
            ;
        if (j >= from && width)
            width[c] = ce_time_since(s->lt[i], s->lt[j]);
    }
    return bad;
}

/* no settings: ce_engine.cyl pointing at the defaults gives exactly the stock run */
static void test_defaults_same(void)
{
    static p_u32 lt[MAXLOG];
    static unsigned char lo[MAXLOG], lon[MAXLOG];
    int i, same, n0, ign, inj;

    for (ign = 0; ign < 3; ign++) {
        for (inj = 0; inj < 3; inj++) {
            sim_init(&S, 4, "1342", ign, inj);
            warm(&S, 3000, 0);
            n0 = S.n;
            memcpy(lt, S.lt, sizeof(lt));
            memcpy(lo, S.lo, sizeof(lo));
            memcpy(lon, S.lon, sizeof(lon));
            sim_init(&S, 4, "1342", ign, inj);
            warm(&S, 3000, 1);
            same = S.n == n0;
            for (i = 0; i < n0 && same; i++)
                same = lt[i] == S.lt[i] && lo[i] == S.lo[i] && lon[i] == S.lon[i];
            CHECK(n0 > 100);
            CHECK(same);
        }
    }
}

/* OddFire.offsetOfFiringCylinder{WithSingleCoil, WithTwoCoils, WithIndividualCoils} and
   the hd test's per-cylinder spark and injection angles */
static void odd_run(int ign)
{
    unsigned mask[CE_NCYL_MAX];
    int mark;

    sim_init(&S, 4, "1342", ign, CE_INJ_SEQ);
    S.y.timing_offset[2] = 10.0f;               /* cylinder 3 fires second, ten degrees late */
    S.y.timing_offset[3] = -5.0f;               /* cylinder 4 third, five degrees early */
    warm(&S, 3000, 1);
    CHECK(S.e.tune_ok);
    mark = S.n;
    run(&S, 3000, 10);
    /* the spark angles of the events, relative to the first: 190, 355, 540 degrees */
    EQ(tdc_of(&S, 0), 0);
    EQ(tdc_of(&S, 2) - tdc_of(&S, 0), 19000);
    EQ(tdc_of(&S, 3) - tdc_of(&S, 0), 35500);
    EQ(tdc_of(&S, 1) - tdc_of(&S, 0), 54000);
    memset(mask, 0, sizeof(mask));
    if (ign == CE_IGN_COP) {
        mask[0] = 1u << 0;
        mask[1] = 1u << 1;
        mask[2] = 1u << 2;
        mask[3] = 1u << 3;
        check_coils(&S, mark, mask, 4, 10, 1, "odd COP");
    } else if (ign == CE_IGN_SINGLE) {
        mask[0] = 0xFu;                         /* one coil: every cylinder at its own angle */
        check_coils(&S, mark, mask, 4, 10, 1, "odd one coil");
    } else {
        mask[0] = (1u << 0) | (1u << 3);        /* firing positions 0 and 2 */
        mask[2] = (1u << 2) | (1u << 1);        /* positions 1 and 3, on the coil of cylinder 3 */
        check_coils(&S, mark, mask, 4, 10, 1, "odd two coils");
    }
    EQ(S.e.trig.errors, 0);
}

static void test_odd_fire(void)
{
    odd_run(CE_IGN_COP);
    odd_run(CE_IGN_SINGLE);
    odd_run(CE_IGN_TWO);
}

/* a crank only engine: a 36-1 wheel, tooth 0 at 80 deg BTDC, half sync (no cam) */
static void crank_only(csim *s, int n, const char *order, int ign, int inj)
{
    sim_init(s, n, order, ign, inj);
    s->c.trigger_type = CE_TRIG_WHEEL;
    s->c.trig_teeth = 36;
    s->c.trig_missing = 1;
    s->c.trig_on_cam = 0;
    s->c.trig_cam = 0;
    s->c.trigger_offset = -800;
    EQ(ce_stim_pat_wheel(&s->pat, 36, 1, 0, -8000L, -1L, 0L), 0);
}

/* every cylinder on its own coil, firing at its own angle every turn, 10 cycles from `mark`
   (rusEFI useOddFireWastedSpark: odd fire or an odd count on wasted spark) */
static void own_coils(csim *s, int mark, int n, const char *what)
{
    unsigned mask[CE_NCYL_MAX];
    int c, k, ninj = 0;

    /* a setup the firmware really runs: the tune is valid, no cut, the injectors fire */
    CHECK(s->e.tune_ok);
    CHECK(!s->e.cur.fuel_cut);
    for (k = mark; k < s->n; k++)
        if (CE_IS_INJ(s->lo[k]))
            ninj++;
    CHECK(ninj > 0);
    memset(mask, 0, sizeof(mask));
    for (c = 0; c < n; c++)
        mask[c] = 1u << c;
    chk_mod = CE_REV;
    check_coils(s, mark, mask, n, 10, 2, what);
    chk_mod = CE_CYCLE;
}

/* wasted spark with an odd-fire offset, with the cam: 4 cylinders, each on its own coil, at
   its own angle, twice a cycle (a shared coil would spark a partner plug away from its TDC) */
static void test_odd_wasted(void)
{
    int mark;

    sim_init(&S, 4, "1342", CE_IGN_WASTED, CE_INJ_SEQ);
    S.y.timing_offset[2] = 10.0f;
    S.y.timing_offset[3] = -5.0f;
    warm(&S, 3000, 1);
    EQ(S.e.trig.sync, CE_SYNC_FULL);
    mark = S.n;
    run(&S, 3000, 10);
    own_coils(&S, mark, 4, "odd wasted, cam");
    EQ(S.e.cur.ev_odd, 1);
}

/* the same crank only, and the same with COP (wasted spark until the cam is seen): the offsets
   work in half sync. One coil or two coils with odd fire cannot know the cylinder: no spark. */
static void test_odd_nocam(void)
{
    int mark, k, n_ign;

    crank_only(&S, 4, "1342", CE_IGN_WASTED, CE_INJ_BATCH);
    S.y.timing_offset[2] = 10.0f;
    S.y.timing_offset[3] = -5.0f;
    sim_start(&S, 1);
    run(&S, 250, 4);
    run(&S, 3000, 12);
    EQ(S.e.trig.sync, CE_SYNC_HALF);
    mark = S.n;
    run(&S, 3000, 10);
    own_coils(&S, mark, 4, "odd wasted, crank only");
    crank_only(&S, 4, "1342", CE_IGN_COP, CE_INJ_BATCH);
    S.y.timing_offset[2] = 10.0f;
    S.y.timing_offset[3] = -5.0f;
    sim_start(&S, 1);
    run(&S, 250, 4);
    run(&S, 3000, 12);
    mark = S.n;
    run(&S, 3000, 10);
    own_coils(&S, mark, 4, "odd COP, crank only");
    crank_only(&S, 4, "1342", CE_IGN_SINGLE, CE_INJ_BATCH);
    S.y.timing_offset[2] = 10.0f;
    sim_start(&S, 1);
    run(&S, 250, 4);
    run(&S, 3000, 12);
    mark = S.n;
    run(&S, 3000, 10);
    n_ign = 0;
    for (k = mark; k < S.n; k++)
        if (CE_IS_IGN(S.lo[k]))
            n_ign++;
    EQ(n_ign, 0);
    crank_only(&S, 4, "1342", CE_IGN_TWO, CE_INJ_BATCH);
    S.y.timing_offset[2] = 10.0f;
    sim_start(&S, 1);
    run(&S, 250, 4);
    run(&S, 3000, 12);
    mark = S.n;
    run(&S, 3000, 10);
    n_ign = 0;
    for (k = mark; k < S.n; k++)
        if (CE_IS_IGN(S.lo[k]))
            n_ign++;
    EQ(n_ign, 0);
}

/* the hd test as rusEFI runs it, without a cam: 36-1 crank only, COP, -19 / +13 degrees,
   timing 1: IGN1 fires at 700 (and 340), IGN2 at 372 (and 12) */
static void test_hd_nocam(void)
{
    int mark, k, n1 = 0, n2 = 0;

    crank_only(&S, 2, "12", CE_IGN_COP, CE_INJ_BATCH);
    S.c.timing_mode = 1;
    S.c.fixed_adv = 10;
    S.y.timing_offset[0] = -19.0f;
    S.y.timing_offset[1] = 13.0f;
    sim_start(&S, 1);
    run(&S, 250, 4);
    run(&S, 3000, 12);
    EQ(S.e.trig.sync, CE_SYNC_HALF);
    mark = S.n;
    run(&S, 3000, 10);
    EQ(tdc_of(&S, 0), 70100);
    EQ(tdc_of(&S, 1), 37300);
    for (k = mark; k < S.n; k++) {
        if (S.lon[k])
            continue;
        if (S.lo[k] == (unsigned char)CE_OUT_IGN(0)) {
            n1++;           /* 340 and 700 degrees */
            CHECK(abs_s32(ce_wrap(S.la[k] - 34000L + CE_REV / 2, CE_REV) - CE_REV / 2) <= 20);
        } else if (S.lo[k] == (unsigned char)CE_OUT_IGN(1)) {
            n2++;           /* 12 and 372 degrees */
            CHECK(abs_s32(ce_wrap(S.la[k] - 1200L + CE_REV / 2, CE_REV) - CE_REV / 2) <= 20);
        }
    }
    CHECK(n1 >= 18 && n1 <= 22);
    CHECK(n2 >= 18 && n2 <= 22);
    own_coils(&S, mark, 2, "hd, crank only");
}

/* odd cylinder counts. ce_cfg_check refuses a crank-only odd count and wasted spark on an odd
   count in the tune, so these run on a valid setup: the cam present, the tune on COP, the
   library's own ign_mode on wasted spark. Every cylinder then fires on its own coil each turn
   (rusEFI useOddFireWastedSpark; the issueOneCylinderSpecialCase968 analogue is one
   cylinder with the cam). */
static void test_odd_count(void)
{
    int mark, k, n0 = 0;

    sim_init(&S, 1, "1", CE_IGN_COP, CE_INJ_SEQ);
    S.y.ign_mode = CE_IGN_WASTED;
    warm(&S, 3000, 1);
    EQ(S.e.trig.sync, CE_SYNC_FULL);
    mark = S.n;
    run(&S, 3000, 10);
    own_coils(&S, mark, 1, "one cylinder");
    for (k = mark; k < S.n; k++)
        if (!S.lon[k] && S.lo[k] == (unsigned char)CE_OUT_IGN(0))
            n0++;
    CHECK(n0 >= 18);

    sim_init(&S, 3, "123", CE_IGN_COP, CE_INJ_SEQ);
    S.y.ign_mode = CE_IGN_WASTED;
    warm(&S, 3000, 1);
    EQ(S.e.trig.sync, CE_SYNC_FULL);
    mark = S.n;
    run(&S, 3000, 10);
    own_coils(&S, mark, 3, "three cylinders");
}

/* a shared coil with large odd-fire offsets: cylinders 1 and 3 only 140 degrees apart, so the
   dwell is capped at 40 % of that gap, not of the even spacing */
static void test_coil_gap(void)
{
    sim_init(&S, 4, "1342", CE_IGN_SINGLE, CE_INJ_SEQ);
    S.y.timing_offset[2] = -40.0f;
    warm(&S, 6000, 1);
    S.max_coil_on = 0u;
    run(&S, 6000, 10);
    EQ(S.e.cur.coil_gap, 14000);
    CHECK(S.e.cur.dwell_us > 1600u);                    /* the wanted dwell is longer */
    CHECK(S.max_coil_on > 0u && S.max_coil_on <= 1600u);   /* 40 % of 140 deg at 6000 rpm (even spacing: 2000) */
    EQ(S.bad_order, 0);
}

/* ignition.twoCoils on the engine: 12 cylinders, IM_TWO_COILS; coils 1 and 7 fire alternately,
   6 sparks per coil per cycle, each at its own cylinder's angle */
static void test_m73(void)
{
    int mark, k, bad = 0, n1 = 0, n7 = 0, other = 0;

    sim_init(&S, 12, "175;396<284:", CE_IGN_TWO, CE_INJ_SEQ);
    warm(&S, 1500, 1);
    EQ(S.e.trig.sync, CE_SYNC_FULL);
    CHECK(S.e.tune_ok);
    mark = S.n;
    run(&S, 1500, 10);
    for (k = mark; k < S.n; k++) {
        int o = S.lo[k], c;

        if (S.lon[k] || !CE_IS_IGN(o))
            continue;
        if (o == CE_OUT_IGN(0))
            n1++;
        else if (o == CE_OUT_IGN(6))
            n7++;
        else
            other++;
        /* fires at a cylinder of its coil's parity: positions 0, 2, 4.. on coil 1 */
        for (c = 0; c < 12; c++)
            if (abs_s32(fire_err(&S, k, c)) <= 20 &&
                ((c == 0 || c == 4 || c == 2 || c == 5 || c == 1 || c == 3) ==
                 (o == CE_OUT_IGN(0))))
                break;
        if (c == 12)
            bad++;
    }
    EQ(other, 0);
    EQ(bad, 0);
    CHECK(n1 >= 58 && n1 <= 62);
    CHECK(n7 >= 58 && n7 <= 62);
}

/* OddFire.injectionOffsetOfOwnCylinderBatch: batch injection of the odd-fire engine; each
   injector ends its squirt at its own cylinder's angle (190 / 355 / 540 degrees from the first
   cylinder, modulo a turn for batch) */
static void test_odd_batch(void)
{
    int k, mark, c, bad = 0, cnt[CE_NCYL_MAX];

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_BATCH);
    S.y.timing_offset[2] = 10.0f;
    S.y.timing_offset[3] = -5.0f;
    warm(&S, 3000, 1);
    mark = S.n;
    run(&S, 3000, 10);
    EQ(tdc_of(&S, 2) - tdc_of(&S, 0), 19000);
    EQ(tdc_of(&S, 3) - tdc_of(&S, 0), 35500);
    EQ(tdc_of(&S, 1) - tdc_of(&S, 0), 54000);
    memset(cnt, 0, sizeof(cnt));
    for (k = mark; k < S.n; k++) {
        p_s32 want, d;

        if (S.lon[k] || !CE_IS_INJ(S.lo[k]))
            continue;
        c = S.lo[k];
        want = ce_wrap(tdc_of(&S, c) - S.e.cur.inj_end, CE_REV);
        d = ce_wrap(S.la[k] - want + CE_REV / 2, CE_REV) - CE_REV / 2;
        if (abs_s32(d) <= 20)
            cnt[c]++;
        else
            bad++;
    }
    EQ(bad, 0);
    for (c = 0; c < 4; c++)
        CHECK(cnt[c] >= 18);
}

/* the hd test: V twin, -19 / +13 degrees, fixed 1 degree timing; the sparks and the
   injections of each cylinder at its own angle (sequential, as the test's second phase) */
static void test_hd(void)
{
    unsigned mask[CE_NCYL_MAX];
    int mark, cnt[CE_NCYL_MAX], k, bad;

    sim_init(&S, 2, "12", CE_IGN_COP, CE_INJ_SEQ);
    S.c.timing_mode = 1;
    S.c.fixed_adv = 10;                         /* 1.0 deg: the test's timing = 1 */
    S.y.timing_offset[0] = -19.0f;
    S.y.timing_offset[1] = 13.0f;
    warm(&S, 3000, 1);
    mark = S.n;
    run(&S, 3000, 10);
    EQ(S.e.cur.adv, 100);
    EQ(tdc_of(&S, 0), 70100);                   /* -19 degrees */
    EQ(tdc_of(&S, 1), 37300);                   /* 360 + 13 */
    memset(mask, 0, sizeof(mask));
    mask[0] = 1u << 0;
    mask[1] = 1u << 1;
    check_coils(&S, mark, mask, 2, 10, 1, "hd");
    /* the fire angles themselves: 700 and 372 degrees */
    for (k = mark; k < S.n; k++)
        if (!S.lon[k] && S.lo[k] == (unsigned char)CE_OUT_IGN(0))
            CHECK(abs_s32(ce_wrap(S.la[k] - 70000L + CE_CYCLE / 2, CE_CYCLE) - CE_CYCLE / 2) <= 20);
    for (k = mark; k < S.n; k++)
        if (!S.lon[k] && S.lo[k] == (unsigned char)CE_OUT_IGN(1))
            CHECK(abs_s32(ce_wrap(S.la[k] - 37200L + CE_CYCLE / 2, CE_CYCLE) - CE_CYCLE / 2) <= 20);
    /* each injector ends its squirt a fixed angle before its own TDC */
    memset(cnt, 0, sizeof(cnt));
    bad = check_inj(&S, mark, 0, 1u << 0, 2, cnt, (p_u32 *)0);
    EQ(bad, 0);
    CHECK(cnt[0] >= 9);
    memset(cnt, 0, sizeof(cnt));
    bad = check_inj(&S, mark, 1, 1u << 1, 2, cnt, (p_u32 *)0);
    EQ(bad, 0);
    CHECK(cnt[1] >= 9);
}

/* two coils with an even-fire engine: 1-3-4-2, coils of cylinders 1 and 3 */
static void test_two_coils(void)
{
    unsigned mask[CE_NCYL_MAX];
    int mark, c;

    sim_init(&S, 4, "1342", CE_IGN_WASTED, CE_INJ_SEQ);
    S.y.ign_mode = CE_IGN_TWO;                  /* the tune says wasted spark, the library overrides */
    warm(&S, 3000, 1);
    mark = S.n;
    run(&S, 3000, 10);
    for (c = 0; c < 4; c++)
        EQ(tdc_of(&S, c), c == 0 ? 0 : c == 2 ? 18000 : c == 3 ? 36000 : 54000);
    memset(mask, 0, sizeof(mask));
    mask[0] = (1u << 0) | (1u << 3);
    mask[2] = (1u << 2) | (1u << 1);
    check_coils(&S, mark, mask, 4, 10, 1, "two coils");
    EQ(S.e.cur.ign_mode, CE_IGN_TWO);
    CHECK(S.e.cur.ev_ign);
}

/* single point: one injector, an injection per cylinder at its own TDC, the sequential pulse */
static void test_single_point(void)
{
    int mark, k, cnt[CE_NCYL_MAX], bad;
    p_u32 w_sp[CE_NCYL_MAX], w_seq[CE_NCYL_MAX];

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    warm(&S, 3000, 0);
    mark = S.n;
    run(&S, 3000, 10);
    memset(cnt, 0, sizeof(cnt));
    memset(w_seq, 0, sizeof(w_seq));
    bad = 0;
    for (k = 0; k < 4; k++)
        bad += check_inj(&S, mark, k, 1u << k, 4, cnt, w_seq);
    EQ(bad, 0);

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    S.y.inj_mode = CE_INJ_POINT;
    warm(&S, 3000, 1);
    mark = S.n;
    run(&S, 3000, 10);
    EQ(S.e.cur.inj_mode, CE_INJ_POINT);
    memset(cnt, 0, sizeof(cnt));
    memset(w_sp, 0, sizeof(w_sp));
    bad = check_inj(&S, mark, 0, 0xFu, 4, cnt, w_sp);
    EQ(bad, 0);
    for (k = 0; k < 4; k++) {
        CHECK(cnt[k] >= 9 && cnt[k] <= 11);
        /* the same pulse as sequential, and rusEFI's 40 ms of FuelMath.testDifferentInjectionModes
           in the same ratio: multiplier 1 */
        CHECK(w_sp[k] > 0u);
        CHECK(w_sp[k] + 2u >= w_seq[k] && w_sp[k] <= w_seq[k] + 2u);
    }
    /* nothing on the other injectors */
    for (k = 1; k < 4; k++) {
        int i, n = 0;
        for (i = mark; i < S.n; i++)
            if (S.lo[i] == (unsigned char)CE_OUT_INJ(k))
                n++;
        EQ(n, 0);
    }
    EQ(S.e.q.dropped, 0);
    EQ(S.bad_order, 0);
}

/* per-cylinder fuel trim tables on the real scheduler: the pulse of cylinder k is the base
   times (1 + trim), plus the dead time (FuelMath.CylinderFuelTrim at -4, -2, 2, 4 %) */
static void test_trim_engine(void)
{
    p_u32 w0[CE_NCYL_MAX], w1[CE_NCYL_MAX], base, dead;
    int cnt[CE_NCYL_MAX], mark, k, i;
    static const int pct10[4] = { -40, -20, 20, 40 };

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    warm(&S, 3000, 0);
    mark = S.n;
    run(&S, 3000, 10);
    memset(w0, 0, sizeof(w0));
    memset(cnt, 0, sizeof(cnt));
    for (k = 0; k < 4; k++)
        EQ(check_inj(&S, mark, k, 1u << k, 4, cnt, w0), 0);
    base = S.e.cur.seq_us;
    dead = S.e.cur.dead_us;

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    memset(S.trim, 0, sizeof(S.trim));
    for (k = 0; k < 4; k++)
        for (i = 0; i < 16; i++)
            S.trim[k * 16 + i] = (signed char)(pct10[k] / 2);       /* 0.2 % per count */
    S.load_bins[0] = 20;
    S.load_bins[1] = 50;
    S.load_bins[2] = 80;
    S.load_bins[3] = 100;
    S.rpm_bins[0] = 1000;
    S.rpm_bins[1] = 3000;
    S.rpm_bins[2] = 5000;
    S.rpm_bins[3] = 7000;
    S.y.fuel_trim = S.trim;
    S.y.fuel_load_bins = S.load_bins;
    S.y.fuel_rpm_bins = S.rpm_bins;
    warm(&S, 3000, 1);
    mark = S.n;
    run(&S, 3000, 10);
    memset(w1, 0, sizeof(w1));
    memset(cnt, 0, sizeof(cnt));
    for (k = 0; k < 4; k++)
        EQ(check_inj(&S, mark, k, 1u << k, 4, cnt, w1), 0);
    EQ(S.e.cur.seq_us, base);
    for (k = 0; k < 4; k++) {
        p_u32 want = (p_u32)ce_muldiv((p_s32)base, 1000L + pct10[k], 1000L) + dead;

        CHECK(w1[k] + 1u >= want && w1[k] <= want + 1u);
        CHECK((k < 2) == (w1[k] < w0[k]));
        EQ(S.e.cur.cyl_fuel[k], pct10[k]);
    }
    /* with the tune's own per-cylinder trim: the two multiply (+10 % and +4 %: 14.4 %) */
    S.c.cyl_fuel[3] = 100;
    warm(&S, 3000, 1);
    run(&S, 3000, 3);
    EQ(S.e.cur.cyl_fuel[3], 144);
}

/* the wall film of each cylinder advances by that cylinder's own injections */
static void test_wall_engine(void)
{
    float f_ss, a, b, d;
    int i, mark, k;
    p_u32 w[CE_NCYL_MAX];
    int cnt[CE_NCYL_MAX];

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    S.c.ww_tau = 50;                            /* 0.5 s */
    S.c.ww_beta = 30;                           /* 0.30 */
    S.y.wall_per_event = 1;
    sim_start(&S, 1);
    run(&S, 250, 3);
    /* cranking: no wall wetting, no film */
    for (i = 0; i < 4; i++)
        CHECK(near_f(S.e.cs.wall[i].film, 0.0f, 0.0f));
    run(&S, 1500, 1);
    run(&S, 1500, 40);
    CHECK(S.e.fx.ww_on);
    CHECK(S.e.cur.pc_on);
    a = S.e.fx.ww_alpha;
    b = S.e.fx.ww_beta;
    d = S.e.fx.ww_desired_g;
    f_ss = b * d / (1.0f - a);
    /* every film at the steady state of its own injections: f = alpha f + beta cmd, cmd = desired */
    for (i = 0; i < 4; i++) {
        CHECK(S.e.inj_cnt[i] > 30u);
        CHECK(near_f(S.e.cs.wall[i].film, f_ss, f_ss * 0.02f));
    }
    /* the pulses are the desired fuel (the film is full) plus the dead time */
    mark = S.n;
    run(&S, 1500, 4);
    memset(cnt, 0, sizeof(cnt));
    memset(w, 0, sizeof(w));
    for (k = 0; k < 4; k++)
        EQ(check_inj(&S, mark, k, 1u << k, 4, cnt, w), 0);
    for (i = 0; i < 4; i++) {
        p_u32 want = S.e.cur.pc_seq[i] + S.e.cur.dead_us;

        CHECK(cnt[i] >= 3);
        CHECK(w[i] + 3u >= want && w[i] <= want + 3u);
    }
    EQ(S.e.q.dropped, 0);

    /* the film is built up injection by injection: from a start of the same engine, the film
       of each cylinder after k of its own injections is the k-step recurrence */
    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    S.c.ww_tau = 50;
    S.c.ww_beta = 30;
    S.y.wall_per_event = 1;
    sim_start(&S, 1);
    run(&S, 250, 3);
    run(&S, 1500, 2);
    {
        ce_wall w0[CE_NCYL_MAX], w1[CE_NCYL_MAX];
        p_u32 c0[CE_NCYL_MAX];

        memcpy(w0, S.e.cs.wall, sizeof(w0));
        memcpy(c0, S.e.cs.seen, sizeof(c0));
        run(&S, 1500, 3);
        memcpy(w1, w0, sizeof(w1));
        for (i = 0; i < 4; i++) {
            p_u32 m, kk = S.e.cs.seen[i] - c0[i];

            CHECK(kk >= 2u && kk < 10u);
            for (m = 0; m < kk; m++)
                (void)ce_fx_wall_adjust(&w1[i], 1, S.e.fx.ww_alpha, S.e.fx.ww_beta, S.e.fx.ww_desired_g);
            CHECK(near_f(S.e.cs.wall[i].film, w1[i].film, w1[i].film * 0.02f + 1e-6f));
            CHECK(S.e.cs.wall[i].film > w0[i].film);
        }
    }

    /* the film evaporates in a decel cut (ce_cyl_dfco), once per call */
    for (i = 0; i < 4; i++)
        CHECK(S.e.cs.wall[i].film > 0.0f);
    {
        float before = S.e.cs.wall[2].film;

        ce_cyl_dfco(&S.e);
        CHECK(near_f(S.e.cs.wall[2].film, S.e.fx.ww_alpha * before, before * 0.0001f));
    }
    /* standing still: the films are cleared */
    S.us_cycle = 0;
    S.e.trig.rev_us = 0;
    run_until(&S, S.now + 2000000UL);
    for (i = 0; i < 4; i++)
        CHECK(near_f(S.e.cs.wall[i].film, 0.0f, 0.0f));
}

/* a tip-out with the decel cut off: the films hold more than the engine asks for, so the
   commands go to 0 for a while. The events must still count, so the films decay and the
   squirts come back (rusEFI adjusts the film at every event, even with a zero mass). */
/* the delay from the tip-out to the first INJ1 squirt (us), or 0xFFFFFFFF if none in 40
   cycles. With wall_per_event the events must count even while the global command is 0. */
static p_u32 tipout_first(int wpe, int *zero_cycles)
{
    int k, c, mark;
    p_u32 t_tip, first = 0xFFFFFFFFUL;

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    S.c.ww_tau = 50;
    S.c.ww_beta = 30;
    S.c.dfco_on = 0;
    S.adc[CE_AN_MAP] = counts(846, 1560);
    S.y.wall_per_event = (p_u8)wpe;
    sim_start(&S, 1);
    run(&S, 250, 3);
    run(&S, 1500, 1);
    run(&S, 1500, 40);
    S.adc[CE_AN_MAP] = counts(426, 1560);
    t_tip = S.now;
    mark = S.n;
    *zero_cycles = 0;
    for (k = 0; k < 40; k++) {
        p_u32 c0[CE_NCYL_MAX];
        int zero0 = S.e.cur.seq_us == 0u;

        memcpy(c0, S.e.inj_cnt, sizeof(c0));
        run(&S, 1500, 1);
        if (wpe && zero0) {
            (*zero_cycles)++;
            for (c = 0; c < 4; c++)
                CHECK(S.e.inj_cnt[c] > c0[c]);  /* the events keep counting */
        }
    }
    for (k = mark; k < S.n; k++)
        if (S.lo[k] == (unsigned char)CE_OUT_INJ(0) && S.lon[k]) {
            first = ce_time_since(S.lt[k], t_tip);
            break;
        }
    return first;
}

static void test_wall_tipout(void)
{
    float f_hi, f_ss, a, b, d;
    int i, k, mark, zero_seen = 0, cnt[CE_NCYL_MAX], z;
    p_u32 w[CE_NCYL_MAX], t_stock, t_pc;

    t_stock = tipout_first(0, &z);
    t_pc = tipout_first(1, &z);
    CHECK(z >= 1);                              /* the global command really was 0 */
    CHECK(t_stock != 0xFFFFFFFFUL && t_pc != 0xFFFFFFFFUL);
    CHECK(t_pc <= t_stock + 80000UL);           /* at most one cycle (80 ms) later */

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    S.c.ww_tau = 50;                            /* 0.5 s */
    S.c.ww_beta = 30;
    S.c.dfco_on = 0;
    S.adc[CE_AN_MAP] = counts(846, 1560);       /* 100.5 kPa */
    S.y.wall_per_event = 1;
    sim_start(&S, 1);
    run(&S, 250, 3);
    run(&S, 1500, 1);
    run(&S, 1500, 40);
    CHECK(S.e.cur.pc_on);
    f_hi = S.e.cs.wall[0].film;
    CHECK(f_hi > 0.0f);
    CHECK(S.e.cur.pc_seq[0] > 0u);
    S.adc[CE_AN_MAP] = counts(426, 1560);       /* 35.1 kPa */
    for (k = 0; k < 40; k++) {
        run(&S, 1500, 1);
        if (S.e.cur.pc_seq[0] == 0u)
            zero_seen = 1;
    }
    CHECK(zero_seen);                           /* the case is really exercised */
    a = S.e.fx.ww_alpha;
    b = S.e.fx.ww_beta;
    d = S.e.fx.ww_desired_g;
    f_ss = b * d / (1.0f - a);
    CHECK(d > 0.0f);
    for (i = 0; i < 4; i++) {
        CHECK(S.e.cur.pc_seq[i] > 0u);
        CHECK(S.e.cs.wall[i].film < f_hi * 0.6f);
        CHECK(near_f(S.e.cs.wall[i].film, f_ss, f_ss * 0.05f));
    }
    mark = S.n;
    run(&S, 1500, 5);
    memset(cnt, 0, sizeof(cnt));
    memset(w, 0, sizeof(w));
    for (k = 0; k < 4; k++)
        EQ(check_inj(&S, mark, k, 1u << k, 4, cnt, w), 0);
    for (i = 0; i < 4; i++) {
        CHECK(cnt[i] >= 4);
        CHECK(w[i] > S.e.cur.dead_us);
    }
    EQ(S.e.q.dropped, 0);
}

/* the squirt the CAN duty and the display use follows the per-cylinder pulses and, in single
   point, the events of every cylinder */
static void test_duty_report(void)
{
    p_u32 sq;

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    S.c.ww_tau = 50;
    S.c.ww_beta = 30;
    S.y.wall_per_event = 1;
    warm(&S, 1500, 1);
    run(&S, 1500, 20);
    CHECK(S.e.cur.pc_on);
    sq = S.e.cur.pc_seq[0];
    if (S.e.cur.pc_seq[1] > sq)
        sq = S.e.cur.pc_seq[1];
    if (S.e.cur.pc_seq[2] > sq)
        sq = S.e.cur.pc_seq[2];
    if (S.e.cur.pc_seq[3] > sq)
        sq = S.e.cur.pc_seq[3];
    EQ(S.e.squirt_us, sq + S.e.cur.dead_us);
}

/* single point on an odd-fire engine: the pulses of the shared injector never overlap */
static void test_single_point_odd(void)
{
    int mark, k, n = 0;
    p_u32 on_at = 0u, longest = 0u, gap_min = 0xFFFFFFFFUL, last_on = 0u;
    int have_last = 0, bad0;

    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    S.y.inj_mode = CE_INJ_POINT;
    S.y.timing_offset[2] = -40.0f;              /* cylinder 3 only 140 degrees after cylinder 1 */
    warm(&S, 6000, 1);
    bad0 = S.bad_order;
    mark = S.n;
    run(&S, 6000, 10);
    CHECK(S.e.cur.pt_gap[0] > 0 && S.e.cur.pt_gap[0] < 18000);
    for (k = mark; k < S.n; k++) {
        if (S.lo[k] != (unsigned char)CE_OUT_INJ(0))
            continue;
        if (!S.lon[k]) {
            p_u32 w = ce_time_since(S.lt[k], on_at);

            if (have_last && w > longest)
                longest = w;
            n++;
        } else {
            on_at = S.lt[k];
            if (have_last && ce_time_since(on_at, last_on) < gap_min)
                gap_min = ce_time_since(on_at, last_on);
            last_on = on_at;
            have_last = 1;
        }
    }
    CHECK(n >= 35);
    CHECK(longest + 100u < gap_min);            /* no pulse reaches the next event */
    EQ(S.bad_order, bad0);
}

/* wall wetting off (tau 0): the library changes nothing */
static void test_wall_off(void)
{
    sim_init(&S, 4, "1342", CE_IGN_COP, CE_INJ_SEQ);
    S.y.wall_per_event = 1;
    warm(&S, 3000, 1);
    CHECK(!S.e.fx.ww_on);
    CHECK(!S.e.cur.pc_on);
}

/* the tune's settings (step 8): the factory tune's view is the library's defaults (no trim, no offset, rusEFI's trim axes), and
   what is written into the tune's fields is what the library reads */
static void lib_tune(void)
{
    static ce_cfg tune;
    ce_cyl_cfg v;
    int i;

    ce_cfg_defaults(&tune);
    ce_cyl_view(&v, &tune);
    EQ(v.ign_mode, CE_MODE_TUNE);
    EQ(v.inj_mode, CE_MODE_TUNE);
    EQ(v.wall_per_event, 0);
    for (i = 0; i < CE_NCYL_MAX; i++) {
        CHECK(near_f(v.timing_offset[i], 0.0f, 0.0f));
        CHECK(near_f(ce_cyl_fuel_trim(&v, i, 3000.0f, 50.0f), 1.0f, 0.0f));
    }
    EQ(v.fuel_load_bins[0], 20);
    EQ(v.fuel_load_bins[3], 100);
    EQ(v.fuel_rpm_bins[0], 1000);
    EQ(v.fuel_rpm_bins[3], 7000);
    CHECK(!ce_cyl_is_odd_fire(&v, 4));
    /* cylinder 2's table: +2 % (10 counts of 0.2) everywhere; cylinder 3's timing offset 10 degrees */
    for (i = 0; i < 16; i++)
        fx_put(&tune, "fuelTrims2_table", i, 2.0f);
    fx_put(&tune, "timing_offset_cylinder3", 0, 10.0f);
    CE_SETB(&tune, wallWettingPerEvent, 1);
    ce_cyl_view(&v, &tune);
    EQ(v.wall_per_event, 1);
    CHECK(near_f(ce_cyl_fuel_trim(&v, 1, 4000.0f, 60.0f), 1.02f, 0.0001f));
    EQ(ce_cyl_fuel_trim10(&v, 1, 4000.0f, 60.0f), 20);
    CHECK(near_f(ce_cyl_fuel_trim(&v, 0, 4000.0f, 60.0f), 1.0f, 0.0f));
    CHECK(near_f(ce_cyl_angle_offset(&v, 4, 2, 2, 720.0f), 360.0f + 10.0f, 0.0001f));
    CHECK(ce_cyl_is_odd_fire(&v, 4));
}

void test_cyl(void)
{
    fx_inexact_begin();
    lib_modes();
    lib_masks();
    lib_trim();
    lib_odd();
    lib_m73();
    lib_wall();
    lib_tune();
    test_defaults_same();
    test_odd_fire();
    test_odd_wasted();
    test_odd_nocam();
    test_odd_count();
    test_m73();
    test_coil_gap();
    test_odd_batch();
    test_hd();
    test_hd_nocam();
    test_two_coils();
    test_single_point();
    test_trim_engine();
    test_wall_engine();
    test_wall_tipout();
    test_duty_report();
    test_single_point_odd();
    test_wall_off();
    {
        static const char *const none[1] = { "" };      /* every input this test writes into the tune is exact */
        (void)fx_inexact_check("test_cyl: inexact fixture inputs", none, 0);
    }

}
