/* ce_cyl_eng.c - the engine side of ce_cyl.h (universal C): per-cylinder fuel trim tables,
 * odd-fire TDCs, the two-coil and single point modes and the wall film of each cylinder,
 * applied to the targets ce_engine_slow() publishes (ce_engine.c schedules them).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/algo/engine2.cpp            EngineState::periodicFastCallback (the
 *                                                    cylinder trim applied to the injection mass)
 *   firmware/controllers/engine_cycle/main_trigger_callback.cpp InjectionEvent::onTriggerTooth
 *                                                    (WallFuel::adjust on each event's mass)
 *   firmware/controllers/algo/wall_fuel.cpp          WallFuel::adjust
 *
 * Deviations from rusEFI:
 *  - rusEFI adjusts the film inside the trigger callback, when the event is scheduled; cefi's
 *    interrupt only counts the squirts of each slot and this 1 kHz step advances the film of
 *    the cylinder by the counted injections, then computes the next pulse of every cylinder
 *    from its film (so the interrupt reads no float and no tune);
 *  - a batch or simultaneous injector fires twice a cycle in cefi, so its film is advanced
 *    once per two squirts (rusEFI: once per cylinder event per cycle);
 *  - the film advances with the engine's desired mass (the same for every cylinder); the
 *    per-cylinder trim is applied to the pulse as before, after the film;
 *  - an event whose film command is 0 still counts as an injection (ce_engine.c schedule()
 *    queues no squirt but counts it), so the film evaporates as rusEFI's does;
 *  - the table trim is applied in every state, cranking included, as rusEFI does;
 *  - simultaneous injection fires every injector together at tdc 0 once a turn; rusEFI's
 *    simultaneous events each sit at their own cylinder's offset angle (odd fire included);
 *  - single point on an even count without the cam injects only the first n/2 firing
 *    positions, each at its own angle every turn: the other cylinders are fed at their
 *    partner's angle and their own odd-fire offsets are ignored (their films mirror the
 *    partner's, so the move to full sync does not jump);
 *  - a decel (DFCO) cut advances every film once per engine cycle with zero mass. */
#include "ce_engine.h"
#include "ce_fmath.h"

/* The smallest angle (cdeg) between two injection events of single point injection, with the
   TDCs taken modulo `period`; half = only the first n/2 firing positions inject (a turn of an
   even-count engine without the cam). 0 if two events coincide. */
static p_s32 pt_gap(const ce_targets *g, int n, p_s32 period, int half)
{
    p_s32 gap = period, d;
    int i, j, m = half ? n / 2 : n;

    for (i = 0; i < m; i++) {
        for (j = i + 1; j < m; j++) {
            d = ce_wrap(g->tdc[g->fire[i]] - g->tdc[g->fire[j]], period);
            if (d > period - d)
                d = period - d;
            if (d < gap)
                gap = d;
        }
    }
    return gap;
}

/* The per-cylinder layer of ce_engine_slow(), run once the stock targets are set. With
   e->cyl == NULL it only clears the flags. */
void ce_cyl_slow(ce_engine *e)
{
    const ce_cyl_cfg *y = e->cyl;
    const ce_cfg *c = e->cfg;
    ce_targets *g = &e->next;
    ce_fuelst *f = &e->fx;
    int i, n = g->ncyl, mode;
    float rpm = (float)e->rpm, load = (float)e->load10 / 10.0f, fl, a, b, desired;
    p_u32 spc, k;

    g->ev_ign = 0;
    g->ev_odd = 0;
    g->pt_gap[0] = g->pt_gap[1] = 0;
    g->pc_on = 0;
    if (y == (const ce_cyl_cfg *)0)
        return;
    if (y->ign_mode != CE_MODE_TUNE)
        g->ign_mode = y->ign_mode;
    if (y->inj_mode != CE_MODE_TUNE)
        g->inj_mode = y->inj_mode;
    mode = g->ign_mode;

    /* trim tables: rusEFI multiplies the bank, cylinder and knock trims; cefi's one
       percent per cylinder and the table's trim multiply the same way */
    if (ce_cyl_has_trim(y)) {   /* also while cranking, as rusEFI */
        for (i = 0; i < n; i++) {
            p_s32 t = ce_cyl_fuel_trim10(y, i, rpm, load);

            if (t != 0)
                g->cyl_fuel[i] = ce_muldiv(1000L + g->cyl_fuel[i], 1000L + t, 1000L) - 1000L;
        }
    }

    /* odd fire: every cylinder's TDC with its offset */
    for (i = 0; i < n; i++)
        g->tdc[g->fire[i]] = ce_cyl_tdc_cdeg(y, n, i, g->fire[i], g->cyc);

    /* ignition per event: two coils, odd fire on one or shared coils, odd-count wasted spark */
    if (g->cyc != CE_CYCLE) {
        /* two-stroke: the cycle is one turn and every cylinder has its own coil (two coils
           run as coil on plug, ce_engine.c); only odd fire needs the per-event paths, and an
           odd count is no wasted-spark case */
        g->ev_odd = ce_cyl_is_odd_fire(y, n);
        g->ev_ign = mode == CE_IGN_SINGLE && g->ev_odd;
    } else {
        g->ev_odd = ce_cyl_is_odd_fire(y, n) || (n & 1);
        g->ev_ign = mode == CE_IGN_TWO || (mode == CE_IGN_SINGLE && ce_cyl_is_odd_fire(y, n));
    }

    /* per-event ignition: the smallest angle between two events on one coil, for the dwell cap
       (odd fire can bring two events of a shared coil closer than the even spacing) */
    g->coil_gap = 0;
    if (g->ev_ign && n >= 1) {
        p_s32 gap = g->cyc, d;
        int j;

        for (i = 0; i < n; i++) {
            for (j = i + 1; j < n; j++) {
                if (mode != CE_IGN_SINGLE &&
                    g->fire[ce_cyl_coil_index(mode, n, i)] != g->fire[ce_cyl_coil_index(mode, n, j)])
                    continue;
                d = ce_wrap(g->tdc[g->fire[i]] - g->tdc[g->fire[j]], g->cyc);
                if (d > g->cyc - d)
                    d = g->cyc - d;
                if (d < gap)
                    gap = d;
            }
        }
        g->coil_gap = gap;
    }

    /* single point: the smallest angle between two events, to share the duty cap */
    g->pt_gap[0] = pt_gap(g, n, g->cyc, 0);
    g->pt_gap[1] = pt_gap(g, n, CE_REV, !(n & 1));

    /* wall wetting with a film per cylinder, advanced by each injection of that cylinder */
    if (!y->wall_per_event)
        return;
    if (e->rpm == 0u) {
        ce_cyl_init(&e->cs);
        for (i = 0; i < CE_NCYL_MAX; i++)
            e->cs.seen[i] = e->inj_cnt[i];
        return;
    }
    fl = ce_fx_flow(c);
    if (g->cranking || !f->ww_on || fl <= 0.0f) {
        for (i = 0; i < CE_NCYL_MAX; i++)
            e->cs.seen[i] = e->inj_cnt[i];
        return;
    }
    a = f->ww_alpha;
    b = f->ww_beta;
    desired = f->ww_desired_g;
    spc = (p_u32)(e->inj_spc == 2 ? 2 : 1);
    for (i = 0; i < n; i++) {
        float cmd;
        p_s32 us;

        /* the injections since last time: a batch injector fires twice a cycle, and its
           film is advanced once a cycle */
        for (k = (e->inj_cnt[i] - e->cs.seen[i]) / spc; k > 0u && k < 1000u; k--) {
            (void)ce_fx_wall_adjust(&e->cs.wall[i], 1, a, b, desired);
            e->cs.seen[i] += spc;
        }
        if (k != 0u)
            e->cs.seen[i] = e->inj_cnt[i];   /* an absurd backlog (a counter reset): resync */
        cmd = ce_cyl_wall_cmd(&e->cs.wall[i], 1, a, b, desired);
        us = ce_f2i_round(cmd * 1000000.0f / fl);
        us = (p_s32)ce_fuel_rail(e, us);
        g->pc_seq[i] = ce_fx_pulse(e, (p_u32)us);
        g->pc_batch[i] = ce_fx_pulse(e, ((p_u32)us + 1u) / 2u);
    }
    if (g->inj_mode == CE_INJ_POINT && !(n & 1) && e->trig.sync != CE_SYNC_FULL) {
        /* single point without the cam: only the first n/2 firing positions inject, so the
           others never count an injection; their film follows their partner's (360 degrees
           apart), so it does not start from 0 when the cam is seen */
        for (i = 0; i < n; i++) {
            int pos = ce_cyl_firing_pos(g->fire, n, i);

            if (pos >= n / 2) {
                e->cs.wall[i] = e->cs.wall[g->fire[pos - n / 2]];
                e->cs.seen[i] = e->inj_cnt[i];
            }
        }
    }
    g->pc_on = 1;
}

/* a decel cut injects zero mass at every event, so the films keep evaporating: called
   once per engine cycle from ce_fx_cycle() */
void ce_cyl_dfco(ce_engine *e)
{
    const ce_fuelst *f = &e->fx;
    int i;

    if (e->cyl == (const ce_cyl_cfg *)0 || !e->cyl->wall_per_event)
        return;
    for (i = 0; i < e->next.ncyl; i++)
        (void)ce_fx_wall_adjust(&e->cs.wall[i], f->ww_on, f->ww_alpha, f->ww_beta, 0.0f);
}
