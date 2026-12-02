/* ce_engine.c - engine control (universal C). See ce_engine.h for the call pattern. */
#include "ce_engine.h"
#include "p_util.h"

/* firing order 1-3-4-2: cylinder TDCs at 0, 180, 360, 540 deg are cylinders 1, 3, 4, 2.
   Coil on plug: cyl 1 IGN1, cyl 3 IGN2, cyl 4 IGN4, cyl 2 IGN3 (wasted spark uses IGN1
   for 1&4 and IGN2 for 2&3, so the COP wiring keeps those). Injector n = cylinder n. */
static const int cop_out[4] = { CE_OUT_IGN1, CE_OUT_IGN2, CE_OUT_IGN4, CE_OUT_IGN3 };
static const int seq_inj[4] = { CE_OUT_INJ1, CE_OUT_INJ3, CE_OUT_INJ4, CE_OUT_INJ2 };

void ce_engine_init(ce_engine *e, const ce_cfg *cfg)
{
    int i;
    unsigned char *b = (unsigned char *)e;

    for (i = 0; i < (int)sizeof(*e); i++)
        b[i] = 0;
    e->cfg = cfg;
    ce_q_init(&e->q);
    ce_trig_init(&e->trig, cfg->trigger_type, (p_s32)cfg->trigger_offset * 10L,
                 (p_s32)cfg->cam_sync_angle * 10L,
                 cfg->trigger_invert & 1, (cfg->trigger_invert >> 1) & 1);
    e->tune_ok = ce_cfg_check(cfg) == 0;
}

/* ---------------------------------------------------------------- fuel model */

/* Speed density. Air mass per cylinder in micrograms:
 *   m = VE * P * Vcyl / (R_air * T),  R_air = 287.05 J/(kg K)
 *     = 100000 * ve10 * map10 * disp / (28705 * T10 * ncyl)   [0.1 % / 0.1 kPa / cc / 0.1 K]
 * Fuel mass = m / (stoich * lambda); pulse = fuel / flow,
 *   flow [ug/us] = cc/min * g/L / 60000.
 * Inputs are clamped so the 64-bit products cannot overflow. */
p_u32 ce_fuel_us(const ce_cfg *c, p_s32 ve10, p_s32 map10, p_s32 iat10, p_s32 lam1000)
{
    p_u64 num, den, air_ug, fuel_ug;
    p_s32 t10 = ce_clamp(iat10, -400L, 1500L) + 2732L;

    ve10 = ce_clamp(ve10, 0L, 3000L);
    map10 = ce_clamp(map10, 0L, 4000L);
    lam1000 = ce_clamp(lam1000, 500L, 2000L);
    num = (p_u64)100000UL * (p_u64)ve10 * (p_u64)map10 * (p_u64)c->displacement_cc;
    den = (p_u64)28705UL * (p_u64)t10 * (p_u64)(c->cylinders ? c->cylinders : 4u);
    air_ug = num / den;
    fuel_ug = air_ug * 100000u / ((p_u64)c->stoich * (p_u64)lam1000);
    return ce_udiv_round(fuel_ug * 60000u, (p_u64)c->inj_flow * (p_u64)c->fuel_density);
}

static p_s32 pin_mv(p_u16 counts, p_s32 vref, p_s32 div)
{
    /* counts * vref * div / (4095 * 1000): < 4096 * 3600 * 20000 */
    return (p_s32)ce_udiv_round((p_u64)counts * (p_u64)vref * (p_u64)div, (p_u64)4095000UL);
}

static p_s32 ema(p_s32 old, p_s32 v, int shift, int first)
{
    if (first)
        return v;
    /* old + (v - old) / 2^shift, rounding toward old without dividing negatives */
    if (v >= old)
        return old + (p_s32)(((p_u32)(v - old)) >> shift);
    return old - (p_s32)(((p_u32)(old - v)) >> shift);
}

void ce_engine_slow(ce_engine *e, p_u32 ms, const p_u16 *adc)
{
    const ce_cfg *c = e->cfg;
    ce_targets *g = &e->next;
    int i, first = e->ms == 0u && e->vbat == 0;
    p_s32 mv, v, tps, fuel;
    p_u32 rpm, rev_us;

    e->ms = ms;
    for (i = 0; i < CE_NAN; i++)
        e->mv[i] = pin_mv(adc[i], c->vref, i <= CE_AN_VIGN ? c->vbat_div : c->an_div);
    e->vbat = ema(e->vbat, e->mv[CE_AN_VBAT], 2, first);
    e->status = e->ext_status;

    /* MAP: linear sensor */
    mv = e->mv[CE_AN_MAP];
    if (mv < 50 || mv > 4950)
        e->status |= CE_ST_MAP_FAIL;
    v = (p_s32)c->map_p0 + ce_muldiv(mv - (p_s32)c->map_v0, (p_s32)c->map_p1 - (p_s32)c->map_p0,
                                     (p_s32)c->map_v1 - (p_s32)c->map_v0);
    e->map10 = ema(e->map10, ce_clamp(v, 0L, 10000L), 1, first);

    /* TPS 0-100 % */
    if (c->tps_v1 > c->tps_v0)
        tps = ce_muldiv(e->mv[CE_AN_TPS] - (p_s32)c->tps_v0, 1000L, (p_s32)c->tps_v1 - (p_s32)c->tps_v0);
    else
        tps = ce_muldiv((p_s32)c->tps_v0 - e->mv[CE_AN_TPS], 1000L, (p_s32)c->tps_v0 - (p_s32)c->tps_v1);
    e->tps10 = ce_clamp(tps, 0L, 1000L);

    /* temperatures: thermistor curves (voltage at the pin -> 0.1 C) */
    mv = e->mv[CE_AN_CLT];
    if (mv < 50 || mv > 4900) {
        e->status |= CE_ST_CLT_FAIL;
        e->clt10 = ema(e->clt10, 800L, 3, first);   /* failed sensor: assume warm, fan on */
    } else {
        e->clt10 = ema(e->clt10, ce_interp1(c->clt_mv, c->clt_t, 16, mv), 3, first);
    }
    e->iat10 = ema(e->iat10, ce_interp1(c->iat_mv, c->iat_t, 16, e->mv[CE_AN_IAT]), 3, first);

    /* engine speed as the interrupt side last saw it */
    rev_us = e->trig.rev_us;
    rpm = rev_us ? ce_udiv_round((p_u64)60000000UL, (p_u64)rev_us) : 0u;
    if (e->trig.teeth != e->teeth_seen) {
        e->teeth_seen = e->trig.teeth;
        e->last_tooth_ms = ms;
    }
    if (ce_time_since(ms, e->last_tooth_ms) > 500u)
        rpm = 0;
    e->rpm = rpm;

    /* acceleration enrichment from the throttle rate, sampled every 10 ms */
    if (ce_time_since(ms, e->tps_last_ms) >= 10u) {
        p_u32 dt = ce_time_since(ms, e->tps_last_ms);
        p_s32 rate = e->tps10 > e->tps_last10
            ? ce_muldiv(e->tps10 - e->tps_last10, 100L, (p_s32)dt) : 0;   /* %/s */
        if (e->tps_last_ms != 0u && rate >= (p_s32)c->ae_rate)
            e->ae_end_ms = ms + c->ae_time;
        e->tps_last10 = e->tps10;
        e->tps_last_ms = ms;
    }
    e->ae10 = ce_time_before(ms, e->ae_end_ms) ? (p_s32)c->ae_amount : 0;

    /* fuel */
    e->ve10 = ce_interp2(c->ve_rpm, 16, c->ve_map, 16, c->ve, (p_s32)rpm, e->map10);
    e->lam1000 = ce_interp2(c->lam_rpm, 8, c->lam_map, 8, c->lambda, (p_s32)rpm, e->map10);
    e->wue10 = ce_interp1(c->wue_bins, c->wue, 8, e->clt10);
    fuel = (p_s32)ce_fuel_us(c, e->ve10, e->map10, e->iat10, e->lam1000);
    fuel = ce_muldiv(fuel, ce_clamp(e->wue10, 500L, 5000L), 1000L);
    fuel = ce_muldiv(fuel, 1000L + e->ae10, 1000L);
    g->fuel_us = (p_u32)ce_clamp(fuel, 0L, 100000L);
    g->crank_us = (p_u32)ce_clamp(ce_interp1(c->crank_bins, c->crank_pw, 8, e->clt10), 0L, 50000L);
    g->dead_us = (p_u32)ce_clamp(ce_interp1(c->dead_bins, c->dead, 8, e->vbat), 0L, 10000L);

    /* spark */
    g->cranking = rpm > 0u && rpm < (p_u32)c->crank_rpm;
    if (g->cranking)
        g->adv = (p_s32)c->crank_advance * 10L;
    else
        g->adv = ce_interp2(c->ign_rpm, 16, c->ign_map, 16, c->ign, (p_s32)rpm, e->map10) * 10L;
    g->adv = ce_clamp(g->adv, -2000L, 6000L);
    g->max_dwell_us = c->max_dwell;
    g->dwell_us = (p_u32)ce_clamp(ce_interp1(c->dwell_bins, c->dwell, 8, e->vbat), 500L,
                                  (p_s32)c->max_dwell);
    g->inj_end = (p_s32)c->inj_end_angle * 10L;
    g->ign_cop = c->ign_mode == CE_IGN_COP;
    g->inj_seq = c->inj_mode == CE_INJ_SEQ;

    /* rev limiter (fuel cut with hysteresis) */
    if (rpm > (p_u32)c->rev_limit)
        e->revlim = 1;
    else if (rpm + (p_u32)c->rev_hyst < (p_u32)c->rev_limit)
        e->revlim = 0;
    g->fuel_cut = e->revlim || !e->tune_ok;

    /* relays */
    if (e->clt10 >= (p_s32)c->fan_on || (e->status & CE_ST_CLT_FAIL))
        e->fan = 1;
    else if (e->clt10 <= (p_s32)c->fan_off)
        e->fan = 0;
    e->pump = (ms < (p_u32)c->fp_prime * 1000u) || rpm > 0u;
    e->drivers = e->tune_ok && ms >= (p_u32)c->drv_delay * 10u;

    if (g->cranking)
        e->status |= CE_ST_CRANKING;
    else if (rpm > 0u)
        e->status |= CE_ST_RUNNING;
    if (e->revlim)
        e->status |= CE_ST_REVLIMIT;
    if (e->fan)
        e->status |= CE_ST_FAN;
    if (e->pump)
        e->status |= CE_ST_PUMP;
    if (e->drivers)
        e->status |= CE_ST_DRIVERS;
    if (e->ae10)
        e->status |= CE_ST_AE;
    if (!e->tune_ok)
        e->status |= CE_ST_TUNE_BAD;
}

void ce_engine_publish(ce_engine *e)
{
    e->cur = e->next;
}

/* ---------------------------------------------------------------- scheduling */

static p_u32 ang_us(p_s32 cdeg, p_u32 rev_us)
{
    return ce_udiv_round((p_u64)cdeg * (p_u64)rev_us, (p_u64)CE_REV);
}

static p_s32 us_ang(p_u32 us, p_u32 rev_us)
{
    p_u32 a = ce_udiv_round((p_u64)us * (p_u64)CE_REV, (p_u64)rev_us);
    return a > 1000000UL ? 1000000L : (p_s32)a;
}

static void schedule_coil(ce_engine *e, int out, p_s32 tdc, p_s32 evp, p_s32 a, p_s32 win,
                          p_u32 t0, p_u32 rev)
{
    const ce_targets *g = &e->cur;
    int k = out - CE_OUT_IGN1;
    unsigned bit = 1u << k;
    p_s32 fire = ce_wrap(tdc - g->adv, evp);
    p_s32 dw = us_ang(g->dwell_us, rev), d;
    p_u32 tf;

    if (dw > evp * 4 / 10)
        dw = evp * 4 / 10;
    /* a coil whose fire time (estimate or refined) has passed is free again */
    if ((e->armed & bit) && !ce_time_before(t0, e->coil_fire[k]))
        e->armed &= ~bit;
    if (!(e->armed & bit)) {
        d = ce_wrap(fire - dw - a, evp);
        if (d < win) {
            p_u32 ton = t0 + ang_us(d, rev);
            p_u32 dwell = g->dwell_us < g->max_dwell_us ? g->dwell_us : g->max_dwell_us;
            ce_q_add(&e->q, ton, out, 1);
            /* fire by time unless a later tooth refines it; also the max-dwell bound */
            e->coil_on[k] = ton;
            e->coil_fire[k] = ton + dwell;
            ce_q_add(&e->q, e->coil_fire[k], out, 0);
            e->armed |= bit;
        }
    }
    if (e->armed & bit) {
        d = ce_wrap(fire - a, evp);
        if (d < win) {
            tf = t0 + ang_us(d, rev);
            /* never before the dwell started, never past the max dwell */
            if (ce_time_before(tf, e->coil_on[k] + 200u))
                tf = e->coil_on[k] + 200u;
            if (ce_time_before(e->coil_on[k] + g->max_dwell_us, tf))
                tf = e->coil_on[k] + g->max_dwell_us;
            if (tf != e->coil_fire[k]) {
                ce_q_cancel_after(&e->q, out, 0, t0 - 1u);
                ce_q_add(&e->q, tf, out, 0);
                e->coil_fire[k] = tf;
            }
        }
    }
}

static void schedule_inj(ce_engine *e, int out, p_s32 tdc, p_s32 evp, p_s32 a, p_s32 win,
                         p_u32 t0, p_u32 rev, p_u32 pw)
{
    const ce_targets *g = &e->cur;
    int k = out - CE_OUT_INJ1;
    p_s32 end = ce_wrap(tdc - g->inj_end, evp);
    p_s32 start = ce_wrap(end - us_ang(pw, rev), evp);
    p_s32 d = ce_wrap(start - a, evp);
    p_u32 ton, evp_us = ang_us(evp, rev);

    if (d >= win)
        return;
    ton = t0 + ang_us(d, rev);
    /* one squirt per event period, whatever the angle did between teeth */
    if ((e->inj_seen & (1u << k)) && ce_time_since(ton, e->inj_last[k]) < evp_us / 2u)
        return;
    e->inj_seen |= 1u << k;
    e->inj_last[k] = ton;
    ce_q_add(&e->q, ton, out, 1);
    ce_q_add(&e->q, ton + pw, out, 0);
}

static void schedule(ce_engine *e)
{
    const ce_trig *t = &e->trig;
    const ce_targets *g = &e->cur;
    p_u32 rev = t->rev_us, t0 = t->t_tooth, pw, evp_us;
    p_s32 win = t->next - t->angle, evp, a;
    int full = t->sync == CE_SYNC_FULL, i;

    if (rev == 0u || win <= 0)
        return;

    /* ignition */
    if (g->ign_cop && full) {
        evp = CE_CYCLE;
        a = ce_wrap(t->angle, evp);
        for (i = 0; i < 4; i++)
            schedule_coil(e, cop_out[i], (p_s32)i * 18000L, evp, a, win, t0, rev);
    } else {
        evp = CE_REV;
        a = ce_wrap(t->angle, evp);
        schedule_coil(e, CE_OUT_IGN1, 0, evp, a, win, t0, rev);
        schedule_coil(e, CE_OUT_IGN2, 18000L, evp, a, win, t0, rev);
    }

    /* fuel */
    if (g->fuel_cut)
        return;
    if (g->inj_seq && full && !g->cranking) {
        evp = CE_CYCLE;
        pw = g->fuel_us + g->dead_us;
    } else {
        evp = CE_REV;
        pw = (g->cranking ? g->crank_us : (g->fuel_us + 1u) / 2u) + g->dead_us;
    }
    evp_us = ang_us(evp, rev);
    if (pw > evp_us * 9u / 10u)
        pw = evp_us * 9u / 10u;          /* 90 % duty at most */
    if (pw <= g->dead_us)
        return;
    e->squirt_us = pw;
    a = ce_wrap(t->angle, evp);
    if (evp == CE_CYCLE) {
        for (i = 0; i < 4; i++)
            schedule_inj(e, seq_inj[i], (p_s32)i * 18000L, evp, a, win, t0, rev, pw);
    } else {
        /* batch: each output once per turn, paired with the cylinder 360 deg away */
        schedule_inj(e, CE_OUT_INJ1, 0, evp, a, win, t0, rev, pw);
        schedule_inj(e, CE_OUT_INJ4, 0, evp, a, win, t0, rev, pw);
        schedule_inj(e, CE_OUT_INJ3, 18000L, evp, a, win, t0, rev, pw);
        schedule_inj(e, CE_OUT_INJ2, 18000L, evp, a, win, t0, rev, pw);
    }
}

int ce_engine_edge(ce_engine *e, int ch, int level, p_u32 now_us)
{
    int r = ce_trig_edge(&e->trig, ch, level, now_us);
    if (r == CE_TRIG_TOOTH)
        schedule(e);
    return r;
}

int ce_engine_stall(ce_engine *e, p_u32 now_us)
{
    int i;

    if (!ce_trig_timeout(&e->trig, now_us))
        return 0;
    e->q.n = 0;
    for (i = 0; i < CE_NOUT; i++)
        ce_q_add(&e->q, now_us, i, 0);
    e->armed = 0;
    e->inj_seen = 0;
    return 1;
}

/* ---------------------------------------------------------------- output channels */

static void put16(unsigned char *b, int off, p_s32 v)
{
    v = ce_clamp(v, -32768L, 65535L);
    ce_wr16le(b + off, v < 0 ? (p_u32)(v + 65536L) : (p_u32)v);
}

void ce_engine_och(const ce_engine *e, unsigned char *b)
{
    int i;

    for (i = 0; i < CE_OCH_SIZE; i++)
        b[i] = 0;
    put16(b, 0, (p_s32)(e->rpm > 65535u ? 65535u : e->rpm));
    put16(b, 2, e->map10);
    put16(b, 4, e->clt10);
    put16(b, 6, e->iat10);
    put16(b, 8, e->tps10);
    put16(b, 10, e->vbat);
    put16(b, 12, (p_s32)(e->squirt_us > 65535u ? 65535u : e->squirt_us));
    put16(b, 14, ce_muldiv(e->cur.adv, 1L, 10L));
    put16(b, 16, (p_s32)e->cur.dwell_us);
    put16(b, 18, e->ve10);
    put16(b, 20, e->lam1000);
    put16(b, 22, e->wue10);
    b[24] = (unsigned char)e->trig.sync;
    put16(b, 26, (p_s32)(e->status & 0xFFFFu));
    put16(b, 28, (p_s32)(e->trig.errors & 0xFFFFu));
    p_store_u32le(b + 30, e->ms);
    put16(b, 34, (p_s32)(e->cur.fuel_us > 65535u ? 65535u : e->cur.fuel_us));
    put16(b, 36, e->ae10);
    put16(b, 38, (p_s32)(e->q.dropped & 0xFFFFu));
}
