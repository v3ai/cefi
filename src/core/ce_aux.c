/* ce_aux.c - auxiliary controls (universal C): idle air, VVT, boost, alternator,
 * fans, A/C, generic PWM, nitrous, relays, check-engine lamp, bench test, priming.
 * Run from ce_engine_slow() after the fuel and spark targets; the results go to
 * e->aux_duty / e->aux_hz per output pin, through the pin's configured function. */
#include "ce_engine.h"
#include "ce_extdev.h"
#include "ce_trigtab.h"
#include "ce_fmath.h"
#include "ce_tcu.h"

static int din(const ce_engine *e, p_u32 bit, int active_low)
{
    int raw = (e->din & bit) != 0u;
    return active_low ? !raw : raw;
}

static void idle(ce_engine *e, p_u32 dt)
{
    const ce_cfg *c = e->cfg;
    const ce_targets *g = &e->next;
    p_s32 base, crank, pos, tgt, err;
    p_u32 since;

    base = ce_interp1(c->idle_bins, c->idle_open, 8, e->clt10);
    crank = ce_interp1(c->idle_bins, c->idle_crank, 8, e->clt10);
    tgt = ce_interp1(c->idle_bins, c->idle_target, 8, e->clt10) + (e->ac ? (p_s32)c->idle_ac_rpm : 0);
    e->idle_tgt = tgt;
    e->idle_cl = 0;
    e->idle_adv = 0;
    if (e->rpm == 0u || g->cranking) {
        e->idle_pos10 = crank;
        ce_pid_reset(&e->idle_pid);
        return;
    }
    /* after start: from the cranking position down to the running one */
    since = e->run_ms ? ce_time_age(e->ms, e->run_ms) : 0u;
    pos = base;
    if (since < (p_u32)c->idle_taper)
        pos = crank + ce_muldiv(base - crank, (p_s32)since, (p_s32)c->idle_taper);
    if (e->ac)
        pos += c->idle_ac_add;
    if (e->fan || e->fan2)
        pos += c->idle_fan_add;
    if (e->tps10 > (p_s32)c->idle_tps) {
        /* off idle: hold at least the coasting position, so the rpm falls gently */
        p_s32 coast = ce_interp1(c->coast_rpm, c->coast, 8, (p_s32)e->rpm);
        if (pos < coast)
            pos = coast;
    } else if (c->idle_mode == 1 && since >= (p_u32)c->idle_taper && !e->dfco &&
               (p_s32)e->rpm < tgt + (p_s32)c->idle_window) {
        err = tgt - (p_s32)e->rpm;
        pos += ce_pid_run(&e->idle_pid, (p_s32)c->idle_p, (p_s32)c->idle_i, (p_s32)c->idle_d, err, dt,
                          c->idle_min, c->idle_max);
        e->idle_cl = 1;
        e->status |= CE_ST_IDLE_CL;
        if (c->idle_timing_on) {
            /* idle_tmg_gain: 0.01 deg per 100 rpm -> cdeg */
            e->idle_adv = ce_clamp(ce_muldiv(err, (p_s32)c->idle_tmg_gain, 100L),
                                   -(p_s32)c->idle_tmg_max * (p_s32)10, (p_s32)c->idle_tmg_max * (p_s32)10);
        }
    }
    e->idle_pos10 = ce_clamp(pos, 0L, 1000L);
}

static void vvt(ce_engine *e, p_u32 dt)
{
    const ce_cfg *c = e->cfg;
    const ce_trig *t = &e->trig;
    p_s32 err;

    e->vvt_tgt10 = ce_interp2(c->vvt_rpm, 8, c->vvt_map, 8, c->vvt_target, (p_s32)e->rpm, e->map10);
    if (t->type == CE_TRIG_RUSEFI) {
        /* rusEFI's getVVTPosition(bank 1, cam 1) (ce_tcam): vvt_cam_off1 minus where the
           cam's sync tooth came, in the engine cycle; only once the engine phase is known.
           One float, written by the edge interrupt: a 32-bit read is whole. */
        int have = t->rf.cam.vvt_pos_set[0][0] != P_FALSE;
        e->vvt_pos10 = have ? ce_f2i_round(ce_tcam_vvt(&t->rf.cam, 0, 0) * 10.0f) : 0;
        e->vvt_cl = c->vvt_on && have && t->sync == CE_SYNC_FULL &&
                    e->rpm >= (p_u32)c->vvt_min_rpm && e->clt10 >= (p_s32)c->vvt_min_clt;
    } else {
        /* advance = offset - how late the cam edge came */
        e->vvt_pos10 = t->cam_n ? (p_s32)c->vvt_offset - ce_muldiv(t->cam_dev, 1L, 10L) : 0;
        e->vvt_cl = c->vvt_on && (t->type == CE_TRIG_NB || (t->type == CE_TRIG_WHEEL && t->mt_use_cam) ||
                    (t->type == CE_TRIG_SHAPE && t->tt_shape != 0 && t->tt_shape->ncam > 0)) &&
                    t->sync == CE_SYNC_FULL && t->cam_n > 0u &&
                    e->rpm >= (p_u32)c->vvt_min_rpm && e->clt10 >= (p_s32)c->vvt_min_clt;
    }
    if (!e->vvt_cl) {
        e->vvt_duty10 = 0;                /* valve off: the cam parks fully retarded */
        ce_pid_reset(&e->vvt_pid);
        return;
    }
    err = e->vvt_tgt10 - e->vvt_pos10;
    e->vvt_duty10 = (p_s32)c->vvt_base +
        ce_pid_run(&e->vvt_pid, (p_s32)c->vvt_p, (p_s32)c->vvt_i, (p_s32)c->vvt_d, err, dt,
                   (p_s32)c->vvt_min - (p_s32)c->vvt_base, (p_s32)c->vvt_max - (p_s32)c->vvt_base);
    e->status |= CE_ST_VVT;
}

static void boost(ce_engine *e, p_u32 dt)
{
    const ce_cfg *c = e->cfg;
    p_s32 duty;

    e->boost_tgt10 = ce_interp2(c->boost_rpm, 8, c->boost_tps, 8, c->boost_target, (p_s32)e->rpm, e->tps10);
    if (c->boost_mode == CE_BOOST_OFF || e->rpm == 0u) {
        e->boost_duty10 = 0;
        ce_pid_reset(&e->boost_pid);
        return;
    }
    duty = ce_interp2(c->boost_rpm, 8, c->boost_tps, 8, c->boost_duty, (p_s32)e->rpm, e->tps10);
    if (c->boost_mode == CE_BOOST_CLOSED)
        duty += ce_pid_run(&e->boost_pid, (p_s32)c->boost_p, (p_s32)c->boost_i, (p_s32)c->boost_d,
                           e->boost_tgt10 - e->map10, dt, c->boost_min, c->boost_max);
    e->boost_duty10 = ce_clamp(duty, 0L, 1000L);
}

static void alternator(ce_engine *e, p_u32 dt)
{
    const ce_cfg *c = e->cfg;

    if (!c->alt_on || e->rpm == 0u) {
        e->alt_duty10 = 0;
        ce_pid_reset(&e->alt_pid);
        return;
    }
    e->alt_duty10 = (p_s32)c->alt_base +
        ce_pid_run(&e->alt_pid, (p_s32)c->alt_p, (p_s32)c->alt_i, (p_s32)c->alt_d,
                   (p_s32)c->alt_target - e->vbat, dt,
                   (p_s32)c->alt_min - (p_s32)c->alt_base, (p_s32)c->alt_max - (p_s32)c->alt_base);
}

static p_s32 axis_value(const ce_engine *e, int axis)
{
    switch (axis) {
    case CE_AXIS_TPS: return e->tps10;
    case CE_AXIS_CLT: return e->clt10;
    case CE_AXIS_IAT: return e->iat10;
    case CE_AXIS_VSS: return e->speed10;
    default:          return e->map10;
    }
}

static void gppwm(ce_engine *e, int k)
{
    const ce_cfg *c = e->cfg;
    const p_s16 *rpm = k ? c->gp2_rpm : c->gp1_rpm, *load = k ? c->gp2_load : c->gp1_load;
    const p_s16 *tab = k ? c->gp2 : c->gp1;
    p_s32 v = ce_interp2(rpm, 8, load, 8, tab, (p_s32)e->rpm, axis_value(e, k ? c->gp2_axis : c->gp1_axis));
    p_s32 on = k ? c->gp2_on : c->gp1_on, off = k ? c->gp2_off : c->gp1_off;

    e->gp10[k] = ce_clamp(v, 0L, 1000L);
    if (e->gp10[k] >= on)
        e->gp_on[k] = 1;
    else if (e->gp10[k] <= off)
        e->gp_on[k] = 0;
}

/* bench test and the injector priming pulse at key-on */
static void bench(ce_engine *e)
{
    const ce_cfg *c = e->cfg;
    ce_bench *b = &e->bench;
    p_u32 ms = e->ms;

    if (e->halted) {                      /* a critical error: a test under way ends, none starts, no priming */
        b->left = 0;
        b->pending = 0;
        e->bench_aux_until = ms;
        e->bench_status = 0;
        return;
    }
    if (b->left > 0) {
        if (e->rpm != 0u || e->trig.sync != CE_SYNC_NONE) {
            b->left = 0;                 /* the engine is turning: stop at once */
        } else if (!ce_time_before(ms, b->next_ms)) {
            if (b->out < 100) {
                b->pending = 1;
                b->pend_us = b->on_ms * 1000u;
                b->pend_mask = 1u << b->out;
            } else {
                e->bench_aux_until = ms + b->on_ms;
            }
            b->next_ms = ms + b->on_ms + b->off_ms;
            b->left--;
        }
    }
    e->bench_status = (unsigned char)(b->left > 0 || ce_time_before(ms, e->bench_aux_until) ? 1 : 0);
    if (e->bench_status)
        e->status |= CE_ST_BENCH;

    if (e->key_on && !e->prime_armed) {
        e->prime_armed = 1;               /* rusEFI onIgnitionStateChanged(true) */
        e->prime_t0 = ms;
    }
    if (!e->key_on && !e->primed)
        e->prime_armed = 0;               /* key off before the prime: the delay starts again at the next key-on */
    /* rusEFI: due primingDelay + 100 ms after key-on (was drv_delay + 50 ms), then the
       gates of onPrimeStart; the pulse is one-shot whether it fires or is skipped */
    if (!e->primed && e->drivers && e->prime_armed && e->key_on && e->tune_ok && b->left == 0 &&
        !b->pending && ce_time_age(ms, e->prime_t0) >= ce_prime_delay_ms(c)) {
        p_u32 p = ce_prime_duration(!(e->status & CE_ST_CLT_FAIL), e->clt10, c->prime_bins,
                                    c->prime, 8);

        e->primed = 1;
        if (p > 0u &&
            !ce_prime_skip(e->rpm != 0u || e->trig.sync != CE_SYNC_NONE,
                           e->tps10 >= (p_s32)c->flood_tps, P_TRUE, !e->next.fuel_cut)) {
            b->pending = 1;
            b->pend_us = p + e->next.dead_us;
            b->pend_mask = 0x0Fu;         /* all four injectors */
        }
    }
    if (e->rpm != 0u)
        e->primed = 1;
}

int ce_engine_bench(ce_engine *e, int out, int count, p_u32 on_ms, p_u32 off_ms)
{
    ce_bench *b = &e->bench;

    if (e->rpm != 0u || e->trig.sync != CE_SYNC_NONE || count <= 0 || count > 100 || !e->drivers)
        return 0;
    if (!((out >= 0 && out < CE_NPIN) || (out >= 100 && out < 100 + CE_NAUX)))
        return 0;
    if (on_ms < 1u)
        on_ms = 1u;
    if (on_ms > 5000u)
        on_ms = 5000u;
    /* a coil is never held longer than its max dwell */
    if (CE_IS_IGN(out) && on_ms * 1000u > (p_u32)e->cfg->max_dwell)
        on_ms = (p_u32)e->cfg->max_dwell / 1000u;
    if (off_ms < 20u)
        off_ms = 20u;
    b->out = out;
    b->left = count;
    b->on_ms = on_ms;
    b->off_ms = off_ms;
    b->next_ms = e->ms;
    return 1;
}

/* A critical error (ce_err): every function off until a reset, whatever the controllers above asked for, also on a
   board whose drivers have no common enable (PIN_DRV_EN). Two stay, as in rusEFI: the main relay follows the key
   (rusEFI's turnAllPinsOff drops it and MainRelayController::onSlowCallback takes it up again 50 ms later; without it
   some ECUs lose their own supply and the error could not be read), and the check-engine lamp goes on.
   The channels show what the pins do. */
static void halt(ce_engine *e, p_s32 *duty)
{
    int i;

    for (i = 0; i < CE_NFN; i++)
        if (i != CE_FN_MAIN)
            duty[i] = i == CE_FN_CEL ? 1000 : 0;
    e->pump = e->fan = e->fan2 = e->ac = e->n2o = 0;
    e->idle_pos10 = e->vvt_duty10 = e->boost_duty10 = e->alt_duty10 = 0;
    e->vvt_cl = e->idle_cl = 0;
    for (i = 0; i < 2; i++) {
        e->gp10[i] = 0;
        e->gp_on[i] = 0;
    }
    e->status &= ~(p_u32)(CE_ST_AC | CE_ST_N2O | CE_ST_VVT | CE_ST_IDLE_CL);
}

void ce_aux_slow(ce_engine *e, p_u32 dt)
{
    const ce_cfg *c = e->cfg;
    p_s32 duty[CE_NFN];
    p_u32 hz[CE_NFN];
    p_u8 fns[CE_NAUX];
    int i, req, cel, running = e->rpm > 0u;
    p_u32 ms = e->ms;

    /* A/C: the request, after a delay, only when the engine can take it */
    req = din(e, CE_DIN_AC, c->ac_sw_pol);
    if (req && !e->ac_req_last)
        e->ac_since = ms;
    e->ac_req_last = req;
    e->ac = req && e->key_on && e->rpm >= (p_u32)c->ac_min_rpm && e->tps10 < (p_s32)c->ac_max_tps &&
            e->clt10 < (p_s32)c->ac_max_clt && ce_time_since(ms, e->ac_since) >= (p_u32)c->ac_delay;
    if (e->ac)
        e->status |= CE_ST_AC;

    /* fans: rusEFI's FanController (ce_act.h) on the tune's fan fields, every 50 ms as rusEFI's slow callback runs it. The relay
       thresholds compare strictly (hot: above fanOnTemperature, cold: below fanOffTemperature; cefi's own were >= and <=),
       a broken coolant sensor turns both fans on, and the A/C turns both on while fanNAcMode is Relay (the default) */
    if (ce_time_age(ms, e->fan_ms) >= 50u) {
        cea_fan_in fin;
        cea_fan_cfg fv;
        int k;

        e->fan_ms = ms;
        fin.cranking = e->next.cranking != 0;
        fin.running = running && !fin.cranking;
        fin.vss.v = (float)e->speed10 * 0.1f;
        fin.vss.ok = 1;
        fin.clt.v = (float)e->clt10 * 0.1f;
        fin.clt.ok = (e->status & CE_ST_CLT_FAIL) == 0u;
        fin.ac_active = e->ac;
        fin.ac_pressure.v = 0.0f;
        fin.ac_pressure.ok = 0;
        fin.bench = 0;
        fin.board_disable = fin.board_enable = 0;
        for (k = 0; k < 2; k++) {
            cea_fan_view(&fv, c, k);
            cea_fan_slow(&e->fanrt[k], &fv, &fin);
        }
        e->fan = e->fanrt[0].pwm_active ? e->fanrt[0].state : e->fanrt[0].pin;
        e->fan2 = e->fanrt[1].pwm_active ? e->fanrt[1].state : e->fanrt[1].pin;
    }

    if (e->tcu != 0)
        ce_tcu_step(e->tcu, e, ms);

    idle(e, dt);
    vvt(e, dt);
    boost(e, dt);
    alternator(e, dt);
    gppwm(e, 0);
    gppwm(e, 1);

    /* nitrous: armed, throttle open, in the rpm window, warm, nothing cutting */
    e->n2o = c->n2o_on && din(e, CE_DIN_N2O, c->n2o_pol) && e->tps10 >= (p_s32)c->n2o_tps &&
             e->rpm >= (p_u32)c->n2o_min_rpm && e->rpm <= (p_u32)c->n2o_max_rpm &&
             e->clt10 >= (p_s32)c->n2o_min_clt && !e->revlim && !e->next.fuel_cut && !e->next.spark_cut &&
             e->key_on;
    if (e->n2o)
        e->status |= CE_ST_N2O;

    /* relays */
    e->pump = e->key_on && (ms < (p_u32)c->fp_prime * 1000u || running);
    if (c->ign_sense || (e->xd != 0 && e->xd->ign_pin))
        e->main_on = e->key_on || ce_time_since(ms, e->key_off_ms) < (p_u32)c->main_off_delay;
    else
        e->main_on = 1;
    cel = (ms < 2000u && !running) ||
          (e->status & (CE_ST_MAP_FAIL | CE_ST_CLT_FAIL | CE_ST_IAT_FAIL | CE_ST_TPS_FAIL |
                        CE_ST_TUNE_BAD | CE_ST_HSE_FAIL)) != 0u ||
          (c->flex_on && (e->status & CE_ST_FLEX_FAIL));

    for (i = 0; i < CE_NFN; i++) {
        duty[i] = 0;
        hz[i] = 0;
    }
    /* a stepper idle valve takes the position as steps (ce_extdev.c): the solenoid output stays off */
    duty[CE_FN_IDLE] = CE_B(c, useStepperIdle) ? 0 : e->idle_pos10;   hz[CE_FN_IDLE] = c->idle_hz;
    duty[CE_FN_VVT] = e->vvt_duty10;    hz[CE_FN_VVT] = c->vvt_hz;
    duty[CE_FN_BOOST] = e->boost_duty10; hz[CE_FN_BOOST] = c->boost_hz;
    duty[CE_FN_ALT] = e->alt_duty10;    hz[CE_FN_ALT] = c->alt_hz;
    /* past cranking only, as the wideband's heater bit (ce_can.c) */
    duty[CE_FN_O2H] = (running && e->run_ms != 0u) ? 1000 : 0;
    duty[CE_FN_PUMP] = e->pump ? 1000 : 0;
    duty[CE_FN_MAIN] = e->main_on ? 1000 : 0;
    duty[CE_FN_AC] = e->ac ? 1000 : 0;
    /* a fan in PWM mode: its curve's duty (fanNMinPwm to fanNMaxPwm, in 0.1 %) at fanNPwmFrequency, else the relay */
    duty[CE_FN_FAN1] = e->fanrt[0].pwm_active ? ce_f2i_round(e->fanrt[0].pwm_applied * 10.0f) : e->fan ? 1000 : 0;
    hz[CE_FN_FAN1] = e->fanrt[0].pwm_active ? (p_u32)c->fan1PwmFrequency : 0u;
    duty[CE_FN_FAN2] = e->fanrt[1].pwm_active ? ce_f2i_round(e->fanrt[1].pwm_applied * 10.0f) : e->fan2 ? 1000 : 0;
    hz[CE_FN_FAN2] = e->fanrt[1].pwm_active ? (p_u32)c->fan2PwmFrequency : 0u;
    duty[CE_FN_CEL] = cel ? 1000 : 0;
    duty[CE_FN_GP1] = c->gp1_hz ? e->gp10[0] : (e->gp_on[0] ? 1000 : 0);  hz[CE_FN_GP1] = c->gp1_hz;
    duty[CE_FN_GP2] = c->gp2_hz ? e->gp10[1] : (e->gp_on[1] ? 1000 : 0);  hz[CE_FN_GP2] = c->gp2_hz;
    duty[CE_FN_N2O] = e->n2o ? 1000 : 0;
    duty[CE_FN_RUN] = running ? 1000 : 0;
    if (e->halted)
        halt(e, duty);

    fns[CE_AUX_IACV] = c->out_iacv;
    fns[CE_AUX_VVT] = c->out_vvt;
    fns[CE_AUX_BOOST] = c->out_boost;
    fns[CE_AUX_ALT] = c->out_alt;
    fns[CE_AUX_FP] = c->out_fp;
    fns[CE_AUX_MAINRLY] = c->out_mainrly;
    fns[CE_AUX_AC] = c->out_ac;
    fns[CE_AUX_FAN] = c->out_fan;
    fns[CE_AUX_CEL] = c->out_cel;
    fns[CE_AUX_LS7] = c->out_ls7;

    bench(e);
    for (i = 0; i < CE_NAUX; i++) {
        int f = fns[i] < CE_NFN ? fns[i] : CE_FN_OFF;
        e->aux_duty[i] = duty[f];
        e->aux_hz[i] = hz[f];
        if (e->bench.out == 100 + i && ce_time_before(ms, e->bench_aux_until)) {
            e->aux_duty[i] = 1000;        /* bench test pulse */
            e->aux_hz[i] = 0;
        }
    }
}

int ce_engine_cmd(ce_engine *e, unsigned sub, unsigned idx)
{
    unsigned n = e->cfg->cylinders;

    switch (sub) {
    case CE_CMD_INJ:
        return idx >= 1u && idx <= n ? ce_engine_bench(e, CE_OUT_INJ((int)idx - 1), 5, 5u, 100u) : 0;
    case CE_CMD_COIL:
        return idx >= 1u && idx <= n ? ce_engine_bench(e, CE_OUT_IGN((int)idx - 1), 5, 3u, 500u) : 0;
    case CE_CMD_AUX:
        if (idx < (unsigned)CE_NAUX)
            return ce_engine_bench(e, 100 + (int)idx, 3, 1000u, 1000u);
        return idx == 10u ? ce_engine_bench(e, CE_OUT_TACH, 20, 5u, 20u) : 0;
    default:
        return -1;
    }
}
