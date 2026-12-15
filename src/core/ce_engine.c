/* ce_engine.c - engine control (universal C): sensors, fuel, spark, cuts, the
 * per-tooth scheduling and the output channels. The auxiliary controls (idle, VVT,
 * boost, alternator, fans, A/C, generic PWM, relays, bench test) are in ce_aux.c,
 * knock processing in ce_knock.c. See ce_engine.h for the call pattern. */
#include "ce_engine.h"
#include "ce_extdev.h"
#include "ce_trigrf.h"
#include "p_util.h"
#include "ce_fmath.h"
#include "ce_dyno.h"
#include "ce_err.h"

/* Cylinders are indexed 0..n-1 (cylinder 1 is index 0). Injector and coil channel k
   belong to cylinder k; the platform maps channels to pins. The firing order gives
   each cylinder's compression TDC: the i-th cylinder to fire is at i * cycle / n
   degrees after cylinder 1's (even fire). */

#define CE_X_OCHFIELD(name, type, off, u, sc, dg) { #name, #type, off, u, sc, dg },
const ce_och_field ce_och_fields[] = {
    CE_OCH_FIELDS(CE_X_OCHFIELD)
    { 0, 0, 0, 0, 0, 0 }
};
const int ce_och_nfields = (int)(sizeof(ce_och_fields) / sizeof(ce_och_fields[0])) - 1;

/* a tune reload: init, but the emulator's directSelfStimulation flag survives (rusEFI keeps
   it in the engine, outside the trigger initialisation) */
void ce_engine_reload(ce_engine *e, const ce_cfg *cfg)
{
    p_bool ss = e->trig.rf.self_stim;

    ce_engine_init(e, cfg);                 /* the trigger settings are the tune's */
    e->trig.rf.self_stim = ss;
}

/* isFasterEngineSpinUpEnabled and alwaysInstantRpm (page 2, area misc) into the copy the trigger
   interrupt reads; both are live, as rusEFI's */
static void spinup_live(ce_engine *e, const ce_cfg *c)
{
    ce_spinup_cfg k;

    ce_spinup_tune(&k, c);
    ce_trigrf_spinup_cfg(&e->trig, &k);
}

void ce_engine_init(ce_engine *e, const ce_cfg *cfg)
{
    ce_tsk_cfg k;

    ce_tsk_tune(&k, cfg);                   /* twoStroke, allow_no_sync: page 2, area sys */
    ce_engine_init_tsk(e, cfg, &k);
}

/* the engine cycle of the trigger in use, cdeg (rusEFI: getEngineCycle(operation mode)) */
static p_s32 ecyc(const ce_engine *e)
{
    return e->trig.type == CE_TRIG_RUSEFI && e->trig.rf.ok ? e->trig.rf.cyc : CE_CYCLE;
}

void ce_engine_init_tsk(ce_engine *e, const ce_cfg *cfg, const ce_tsk_cfg *tsk)
{
    int i;
    unsigned char *b = (unsigned char *)e;
    ce_tsk_cfg tk = *tsk;

    for (i = 0; i < (int)sizeof(*e); i++)
        b[i] = 0;
    e->cfg = cfg;
    e->tsk = tk;
    cea_fan_init(&e->fanrt[0]);
    cea_fan_init(&e->fanrt[1]);
    ce_q_init(&e->q);
    ce_trig_init(&e->trig, cfg->trigger_type, (p_s32)cfg->trigger_offset * 10L,
                 (p_s32)cfg->cam_sync_angle * 10L,
                 cfg->trigger_invert & 1, (cfg->trigger_invert >> 1) & 1);
    ce_trig_wheel(&e->trig, cfg->trig_teeth, cfg->trig_missing, cfg->trig_on_cam, cfg->trig_cam);
    if (cfg->trigger_type == CE_TRIG_SHAPE)
        ce_trig_shape(&e->trig, cfg->trig_shape);
    if (cfg->trigger_type == CE_TRIG_RUSEFI) {
        ce_tcam_cfg k;                    /* the cam inputs: engine phase, VVT position */
        /* the gap override is the tune's (overrideTriggerGaps and its settings, page 2) */
        (void)ce_trig_rusefi_gaps(&e->trig, cfg->trig_rusefi, cfg->trig_rf_cam,
                                  cfg->trig_rf_teeth, cfg->trig_rf_skip, &e->tsk, cfg);
        /* useNoiselessTriggerDecoder: the interrupt reads the engine's copy, not the tune */
        e->trig.nf.cfg.enabled = CE_B(cfg, useNoiselessTriggerDecoder) ? P_TRUE : P_FALSE;
        ce_tcam_cfg_tune(&k, cfg);
        ce_trigrf_cams(&e->trig, &k, cfg->cylinders);
        spinup_live(e, cfg);
    }
    {
        ce_kick_cfg kc;

        ce_kick_defaults(&kc);              /* KICK_START_MODE_MAX_RPM 800 */
        kc.enabled = CE_B(cfg, kickStartCranking) ? P_TRUE : P_FALSE;
        ce_kick_init(&e->kick, &kc);
    }
    e->tune_ok = ce_cfg_check_tsk(cfg, &e->tsk) == 0;
    e->baro10 = 1013;
    e->bench.out = -1;
    e->key_on = 1;
    ce_fx_init(&e->fx);
    {
        ce_swknock_hw hw;

        ce_swknock_hw_defaults(&hw);
        ce_swknock_init(&e->swk, &hw, 0, 0);          /* no spectrogram buffers: the platform gives them */
        (void)ce_swknock_configure(&e->swk, cfg);
    }
    ce_knockc_init(&e->knockc);
    ce_burst_init(&e->burst);
    ce_dtc_init(&e->dtc, 0);
    ce_dtc_configure(&e->dtc, cfg);
    ce_misfire_init(&e->misfire, &e->dtc);
    ce_mil_init(&e->mil, 0);
    /* inputs start at their idle (inactive) levels until the platform reads them */
    e->din = (cfg->ac_sw_pol ? CE_DIN_AC : 0u) | (cfg->clutch_pol ? CE_DIN_CLUTCH : 0u) |
             (cfg->n2o_pol ? CE_DIN_N2O : 0u);
}

/* ---------------------------------------------------------------- fuel model */

/* Speed density. Air mass per cylinder in micrograms:
 *   m = VE * P * Vcyl / (R_air * T),  R_air = 287.05 J/(kg K)
 *     = 100000 * ve10 * kpa10 * disp / (28705 * T10 * ncyl)   [0.1 % / 0.1 kPa / cc / 0.1 K]
 * Inputs are clamped so the 64-bit products cannot overflow. */
static p_u64 sd_air_ug(const ce_cfg *c, p_s32 ve10, p_s32 kpa10, p_s32 iat10)
{
    p_u64 num, den;
    p_s32 t10 = ce_clamp(iat10, -400L, 1500L) + 2732L;

    ve10 = ce_clamp(ve10, 0L, 3000L);
    kpa10 = ce_clamp(kpa10, 0L, 4000L);
    num = (p_u64)100000UL * (p_u64)ve10 * (p_u64)kpa10 * (p_u64)c->displacement_cc;
    den = (p_u64)28705UL * (p_u64)t10 * (p_u64)(c->cylinders ? c->cylinders : 4u);
    return num / den;
}

/* Fuel mass = air / (stoich * lambda); pulse = fuel / flow, flow [ug/us] = cc/min * g/L / 60000 */
p_u32 ce_fuel_air_us(const ce_cfg *c, p_u64 air_ug, p_s32 stoich100, p_s32 lam1000)
{
    p_u64 fuel_ug;

    stoich100 = ce_clamp(stoich100, 300L, 3000L);
    lam1000 = ce_clamp(lam1000, 500L, 2000L);
    if (air_ug > (p_u64)100000000UL)
        air_ug = (p_u64)100000000UL;
    fuel_ug = air_ug * 100000u / ((p_u64)stoich100 * (p_u64)lam1000);
    return ce_udiv_round(fuel_ug * 60000u, (p_u64)c->inj_flow * (p_u64)c->fuel_density);
}

p_u32 ce_fuel_us(const ce_cfg *c, p_s32 ve10, p_s32 map10, p_s32 iat10, p_s32 lam1000)
{
    return ce_fuel_air_us(c, sd_air_ug(c, ve10, map10, iat10), (p_s32)c->stoich, lam1000);
}

/* integer square root, floor */
p_u32 ce_isqrt64(p_u64 v)
{
    p_u64 r = 0, bit = (p_u64)1 << 62;

    while (bit > v)
        bit >>= 2;
    while (bit != 0u) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (p_u32)r;
}

/* returnless rail: the injector sees rail + baro - MAP; flow goes with its square root.
   The pulse then limited to 0..100 ms. */
p_u32 ce_fuel_rail(ce_engine *e, p_s32 fuel)
{
    const ce_cfg *c = e->cfg;

    if (c->fps_comp) {
        p_s32 dp = (p_s32)c->fps_rail + e->baro10 - e->map10;
        dp = ce_clamp(dp, 500L, 10000L);
        fuel = (p_s32)ce_udiv_round((p_u64)fuel * ce_isqrt64((p_u64)c->fps_ref * 1000000u / (p_u64)dp),
                                    (p_u64)1000u);
    }
    return (p_u32)ce_clamp(fuel, 0L, 100000L);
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

static p_s32 linear(p_s32 x, p_s32 x0, p_s32 x1, p_s32 y0, p_s32 y1)
{
    if (x1 == x0)
        return y0;
    return y0 + ce_muldiv(x - x0, y1 - y0, x1 - x0);
}

static int din(const ce_engine *e, p_u32 bit, int active_low)
{
    int raw = (e->din & bit) != 0u;
    return active_low ? !raw : raw;
}

/* ---------------------------------------------------------------- sensors */

static void sensors(ce_engine *e, p_u32 ms, p_u32 now_us, const p_u16 *adc, int first)
{
    const ce_cfg *c = e->cfg;
    p_s32 mv, v, tps;
    p_u32 hz100;
    int i;

    for (i = 0; i < CE_NAN; i++)
        e->mv[i] = pin_mv(adc[i], c->vref, i <= CE_AN_VIGN ? c->vbat_div : c->an_div);
    e->vbat = ema(e->vbat, e->mv[CE_AN_VBAT], 2, first);
    e->vign = ema(e->vign, e->mv[CE_AN_VIGN], 2, first);

    /* key sense (2003-05: the ECU holds the main relay, so the key is read on VIGN) */
    if (c->ign_sense || (e->xd != 0 && e->xd->ign_pin)) {
        /* isIgnVoltage(): the digital key input (ignitionKeyDigitalPin) has priority over the analog one */
        int on = (e->xd != 0 && e->xd->ign_pin) ? e->xd->ign : e->vign > 6000;
        if (e->key_on && !on)
            e->key_off_ms = ms;
        e->key_on = on;
    } else {
        e->key_on = 1;
    }
    if (e->key_on)
        e->status |= CE_ST_KEY_ON;

    /* TPS 0-100 % */
    mv = e->mv[CE_AN_TPS];
    if (mv < 50 || mv > 4950)
        e->status |= CE_ST_TPS_FAIL;
    if (c->tps_v1 > c->tps_v0)
        tps = ce_muldiv(mv - (p_s32)c->tps_v0, 1000L, (p_s32)c->tps_v1 - (p_s32)c->tps_v0);
    else
        tps = ce_muldiv((p_s32)c->tps_v0 - mv, 1000L, (p_s32)c->tps_v0 - (p_s32)c->tps_v1);
    e->tps10 = (e->status & CE_ST_TPS_FAIL) ? 0 : ce_clamp(tps, 0L, 1000L);

    /* MAP: linear sensor; when it fails, an estimate from TPS and rpm (mest table) */
    mv = e->mv[CE_AN_MAP];
    if (mv < 50 || mv > 4950) {
        e->status |= CE_ST_MAP_FAIL;
        v = ce_interp2(c->mest_rpm, 8, c->mest_tps, 8, c->mest, (p_s32)e->rpm, e->tps10);
    } else {
        v = (p_s32)c->map_p0 + ce_muldiv(mv - (p_s32)c->map_v0, (p_s32)c->map_p1 - (p_s32)c->map_p0,
                                         (p_s32)c->map_v1 - (p_s32)c->map_v0);
    }
    e->map10 = ema(e->map10, ce_clamp(v, 0L, 10000L), 1, first);
    /* barometer: the MAP reading with the engine stopped */
    if (e->rpm == 0u && !(e->status & CE_ST_MAP_FAIL))
        e->baro10 = ce_clamp(ema(e->baro10, e->map10, 4, first), 500L, 1100L);

    /* temperatures: thermistor curves (voltage at the pin -> 0.1 C) */
    mv = e->mv[CE_AN_CLT];
    if (mv < 50 || mv > 4900) {
        e->status |= CE_ST_CLT_FAIL;
        e->clt10 = ema(e->clt10, 800L, 3, first);   /* failed sensor: assume warm, fan on */
    } else {
        e->clt10 = ema(e->clt10, ce_interp1(c->clt_mv, c->clt_t, 16, mv), 3, first);
    }
    mv = e->mv[CE_AN_IAT];
    if (mv < 50 || mv > 4900) {
        e->status |= CE_ST_IAT_FAIL;
        e->iat10 = ema(e->iat10, 200L, 3, first);   /* failed: assume 20 C */
    } else {
        e->iat10 = ema(e->iat10, ce_interp1(c->iat_mv, c->iat_t, 16, mv), 3, first);
    }

    /* AUX inputs: linear */
    e->aux[0] = linear(e->mv[CE_AN_AUX1], c->aux1_v0, c->aux1_v1, c->aux1_y0, c->aux1_y1);
    e->aux[1] = linear(e->mv[CE_AN_AUX2], c->aux2_v0, c->aux2_v1, c->aux2_y0, c->aux2_y1);
    e->aux[2] = linear(e->mv[CE_AN_AUX3], c->aux3_v0, c->aux3_v1, c->aux3_y0, c->aux3_y1);
    /* MAF on AUX3 (the airflow-meter signal) */
    e->maf10 = c->load_mode == CE_LOAD_MAF
        ? ce_clamp(ce_interp1(c->maf_mv, c->maf_gs, 16, e->mv[CE_AN_AUX3]), 0L, 30000L) : 0;

    /* vehicle speed: pulses/s * 3600 / pulses per km, in 0.1 km/h */
    hz100 = ce_freq_hz100(&e->vss, now_us, 1000000UL);
    v = c->vss_ppkm ? (p_s32)ce_udiv_round((p_u64)hz100 * 360u, (p_u64)c->vss_ppkm) : 0;
    e->speed10 = ema(e->speed10, ce_clamp(v, 0L, 4000L), 2, first);

    /* flex sensor: 50 Hz = E0 .. 150 Hz = E100 */
    if (c->flex_on) {
        hz100 = ce_freq_hz100(&e->flex, now_us, 200000UL);
        if (hz100 < 4500u || hz100 > 15500u) {
            e->status |= CE_ST_FLEX_FAIL;      /* keep the last good reading */
        } else {
            v = ce_clamp((p_s32)hz100 - 5000L, 0L, 10000L);
            e->eth = ema(e->eth, ce_muldiv(v, 1L, 100L), 3, first || e->flex.n < 4u);
        }
    } else {
        e->eth = 0;
    }

    /* measured lambda */
    e->lam_ok = 0;
    if (c->lambda_src == CE_LAM_ANALOG) {
        mv = e->mv[CE_AN_AFR];
        if (mv >= 50 && mv <= 4950) {
            e->lam_meas = linear(mv, c->lam_v0, c->lam_v1, c->lam_l0, c->lam_l1);
            e->lam_ok = 1;
        }
    } else if (c->lambda_src == CE_LAM_CAN) {
        if (e->wbo_seen && e->wbo_valid && ce_time_since(ms, e->wbo_ms) < 500u && e->wbo_lam > 0) {
            e->lam_meas = e->wbo_lam;
            e->lam_ok = 1;
        }
    }
    if (e->lam_ok)
        e->status |= CE_ST_LAMBDA_OK;

    /* the rusEFI sensor library, when the tune turns it on (it may replace the readings above) */
    ce_p2_sens_slow(e, ms, now_us, adc);
}

/* ---------------------------------------------------------------- closed-loop fuel */

static void stft(ce_engine *e, p_u32 dt_ms, int active)
{
    const ce_cfg *c = e->cfg;
    p_s32 err, add, rem, *t;
    int r;

    if (e->tps10 < (p_s32)c->idle_tps && (p_s32)e->rpm < e->idle_tgt + (p_s32)c->idle_window)
        r = 0;
    else if (e->map10 > (p_s32)c->stft_power_map)
        r = 2;
    else
        r = 1;
    e->stft_region = r;
    if (!active) {
        e->stft10 = 0;
        return;
    }
    add = r == 0 ? c->stft_idle_add : (r == 1 ? c->stft_cruise_add : c->stft_power_add);
    rem = r == 0 ? c->stft_idle_rem : (r == 1 ? c->stft_cruise_rem : c->stft_power_rem);
    /* error in 0.1 %: positive = leaner than the target = add fuel */
    err = ce_muldiv(e->lam_meas, 1000L, e->lam1000) - 1000L;
    err = ce_clamp(err, -300L, 300L);
    t = &e->stft[r];
    *t += ce_muldiv(err * (p_s32)dt_ms, (p_s32)c->stft_gain, 100L);
    *t = ce_clamp(*t, -(p_s32)rem * (p_s32)1000, (p_s32)add * (p_s32)1000);
    e->stft10 = ce_muldiv(*t, 1L, 1000L);
    e->status |= CE_ST_STFT;
}

/* ---------------------------------------------------------------- the slow loop */

/* the diagnostics' slow tick: the warning store's refresh and its channels, the lamp's blink state, and, with
   software knock on, the knock controller's 200 Hz callback (the thresholds, the gains, the reapply of the retard) */
static void diag_slow(ce_engine *e, p_u32 ms, p_u32 now_us)
{
    const ce_cfg *c = e->cfg;
    p_u64 t = (p_u64)ms * 1000u;
    p_s32 load = c->load_mode == CE_LOAD_ALPHAN ? e->tps10 : e->map10;

    P_UNUSED(now_us);
    ce_dtc_configure(&e->dtc, c);
    e->dtc_count = ce_dtc_channels(&e->dtc, t, e->dtc_recent, 8, &e->dtc_last);
    ce_mil_slow(&e->mil, &e->dtc, t, e->rpm == 0u, -1);
    if (CE_B(c, enableSoftwareKnock) && ce_time_since(ms, e->knock_fast_ms) >= 5u) {
        ce_knockc_in in;

        e->knock_fast_ms = ms;
        in.rpm = (float)e->rpm;
        in.load = (float)load * 0.1f;
        in.tps = (float)e->tps10 * 0.1f;
        in.now_us = t;
        ce_knockc_fast(&e->knockc, c, &in);
    }
}

void ce_engine_slow(ce_engine *e, p_u32 ms, p_u32 now_us, const p_u16 *adc)
{
    const ce_cfg *c = e->cfg;
    ce_targets *g = &e->next;
    int i, first = e->ms == 0u && e->vbat == 0, clutch, cut_fuel, cut_spark, fatal;
    p_s32 fuel, adv, rate, limit, stoich, amt, load;
    p_u32 rpm, rev_us, dt = first ? 1u : ce_time_since(ms, e->ms);
    p_u64 air;

    if (dt == 0u)
        dt = 1u;
    e->ms = ms;
    e->status = e->ext_status;
    sensors(e, ms, now_us, adc, first);

    spinup_live(e, c);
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
    /* rusEFI isCranking(): below the cranking limit, or SPINNING_UP with a speed, whatever it is */
    g->cranking = rpm > 0u && (rpm < (p_u32)c->crank_rpm || ce_trigrf_spinning_up(&e->trig));
    g->rest = rpm == 0u;
    g->crank_rpm = c->crank_rpm;
    if (rpm == 0u) {
        e->run_ms = 0;
    } else if (!g->cranking && e->run_ms == 0u) {
        e->run_ms = ms ? ms : 1u;         /* just started (or caught running) */
    }

    /* load: MAP, or TPS for alpha-N */
    load = c->load_mode == CE_LOAD_ALPHAN ? e->tps10 : e->map10;
    e->load10 = load;

    /* acceleration enrichment from the throttle rate, sampled every 10 ms: the
       amount for the rate, decaying to nothing over ae_time */
    if (ce_time_since(ms, e->tps_last_ms) >= 10u) {
        p_u32 d = ce_time_since(ms, e->tps_last_ms);
        rate = e->tps10 > e->tps_last10 ? ce_muldiv(e->tps10 - e->tps_last10, 100L, (p_s32)d) : 0;
        if (e->tps_last_ms != 0u && rate >= (p_s32)c->ae_rate && c->ae_time > 0u) {
            amt = ce_interp1(c->ae_bins, c->ae_amt, 8, rate);
            if (amt >= e->ae10) {
                e->ae_peak10 = amt;
                e->ae_end_ms = ms + c->ae_time;
            }
        }
        e->tps_last10 = e->tps10;
        e->tps_last_ms = ms;
    }
    e->ae10 = ce_time_before(ms, e->ae_end_ms) && c->ae_time > 0u
        ? ce_muldiv(e->ae_peak10, (p_s32)ce_time_since(e->ae_end_ms, ms), (p_s32)c->ae_time) : 0;

    /* after-start enrichment, fading out over ase_time */
    if (e->run_ms != 0u && c->ase_time > 0u && ce_time_age(ms, e->run_ms) < (p_u32)c->ase_time)
        e->ase10 = ce_muldiv(ce_interp1(c->ase_bins, c->ase, 8, e->clt10),
                             (p_s32)c->ase_time - (p_s32)ce_time_age(ms, e->run_ms), (p_s32)c->ase_time);
    else
        e->ase10 = 0;

    /* air: VE (or the idle VE table while idling), the charge temperature */
    e->ve10 = ce_fx_idle_ve(e, ce_interp2(c->ve_rpm, 16, c->ve_map, 16, c->ve, (p_s32)rpm, load), load);
    ce_fx_tcharge_update(e, dt);
    e->lam1000 = ce_interp2(c->lam_rpm, 8, c->lam_map, 8, c->lambda, (p_s32)rpm, load);
    e->wue10 = ce_interp1(c->wue_bins, c->wue, 8, e->clt10);
    if (c->load_mode == CE_LOAD_MAF)
        air = rpm ? (p_u64)e->maf10 * 100000u * 120u / ((p_u64)rpm * (p_u64)(c->cylinders ? c->cylinders : 4u)) : 0u;
    else if (c->load_mode == CE_LOAD_ALPHAN)
        air = sd_air_ug(c, e->ve10, e->baro10, e->iat10);
    else
        air = sd_air_ug(c, e->ve10, e->map10, e->fx.tchg10);

    e->air_ug = air > (p_u64)0xFFFFFFFFUL ? 0xFFFFFFFFUL : (p_u32)air;

    /* fuel: stoichiometry blended for ethanol, then the corrections */
    stoich = (p_s32)c->stoich;
    if (c->flex_on)
        stoich += ce_muldiv((p_s32)c->flex_stoich - stoich, e->eth, 100L);
    e->lam1000 = ce_fx_wot_lambda(e, e->lam1000, stoich);
    fuel = (p_s32)ce_fuel_air_us(c, air, stoich, e->lam1000);
    fuel = ce_muldiv(fuel, ce_clamp(e->wue10, 500L, 5000L), 1000L);
    if (c->iat_fuel_on)
        fuel = ce_muldiv(fuel, ce_fx_iat_corr(e), 1000L);
    if (c->baro_corr_on)
        fuel = ce_muldiv(fuel, ce_fx_baro(e), 1000L);
    fuel = ce_muldiv(fuel, (p_s32)1000 + e->ae10 + e->ase10, 1000L);

    /* overrun fuel cut */
    if (c->dfco_on && !g->cranking && rpm > (p_u32)c->dfco_rpm && e->tps10 < (p_s32)c->dfco_tps &&
        e->map10 < (p_s32)c->dfco_map && e->clt10 > (p_s32)c->dfco_clt) {
        if (e->dfco_since == 0u)
            e->dfco_since = ms ? ms : 1u;
        if (ce_time_age(ms, e->dfco_since) >= (p_u32)c->dfco_delay)
            e->dfco = 1;
    } else if (!e->dfco || rpm < (p_u32)c->dfco_resume || e->tps10 >= (p_s32)c->dfco_tps ||
               e->map10 >= (p_s32)c->dfco_map || !c->dfco_on) {
        e->dfco = 0;
        e->dfco_since = 0;
    }

    /* closed-loop fuel trim */
    stft(e, dt, c->stft_on && e->lam_ok && !g->cranking && e->run_ms != 0u &&
                ce_time_age(ms, e->run_ms) >= (p_u32)c->stft_delay * 1000u &&
                e->clt10 >= (p_s32)c->stft_min_clt && e->ae10 == 0 && !e->dfco &&
                !e->revlim && !e->lam_cut && e->tune_ok);
    fuel = ce_muldiv(fuel, 1000L + e->stft10, 1000L);
    if (e->n2o)
        fuel = ce_muldiv(fuel, 1000L + (p_s32)c->n2o_fuel, 1000L);
    /* wall wetting acts on the fuel mass, before the rail pressure compensation */
    fuel = ce_fx_wall(e, fuel);
    g->fuel_us = ce_fuel_rail(e, fuel);
    /* each squirt through the injector's small-pulse correction */
    g->seq_us = ce_fx_pulse(e, g->fuel_us);
    g->batch_us = ce_fx_pulse(e, (g->fuel_us + 1u) / 2u);
    fuel = ce_clamp(ce_interp1(c->crank_bins, c->crank_pw, 8, e->clt10), 0L, 50000L);
    if (c->flex_on)
        fuel = ce_muldiv(fuel, ce_interp1(c->flex_bins, c->flex_crank, 8, e->eth), 1000L);
    fuel = ce_clamp(ce_fx_crank_tps(e, fuel), 0L, 50000L);
    if (e->tps10 >= (p_s32)c->flood_tps)
        fuel = 0;                         /* flood clear: throttle open while cranking */
    e->fx.crank_us = (p_u32)fuel;
    g->crank_us = ce_fx_pulse(e, (p_u32)fuel);
    g->dead_us = (p_u32)ce_clamp(ce_interp1(c->dead_bins, c->dead, 8, e->vbat), 0L, 10000L);
    g->inj_end = ce_interp2(c->phase_rpm, 8, c->phase_map, 8, c->inj_phase, (p_s32)rpm, load) * 10L;
    g->ncyl = c->cylinders >= 1 && c->cylinders <= CE_NCYL_MAX ? c->cylinders : 0;
    g->cyc = ecyc(e);
    for (i = 0; i < CE_NCYL_MAX; i++) {
        g->cyl_fuel[i] = c->cyl_fuel[i];
        g->fire[i] = 0;
        g->tdc[i] = 0;
    }
    for (i = 0; i < g->ncyl; i++) {
        int cyl = c->firing_order[i] - 1;
        if (cyl < 0 || cyl >= g->ncyl)
            cyl = i;                      /* the tune check refuses this; stay safe */
        g->fire[i] = cyl;
        /* rusEFI: the cylinders are spread over getEngineCycle: 360 degrees on a two-stroke */
        g->tdc[cyl] = (p_s32)(((p_s32)i * g->cyc) / (p_s32)g->ncyl);
    }

    /* rev limits: the coolant curve, a soft retard below it, launch and no-lift shift */
    limit = (p_s32)c->rev_limit;
    if (!(e->status & CE_ST_CLT_FAIL))
        limit = ce_clamp(ce_interp1(c->clt_rev_bins, c->clt_rev, 8, e->clt10), 500L, limit);
    if ((p_s32)rpm > limit)
        e->revlim = 1;
    else if ((p_s32)rpm + (p_s32)c->rev_hyst < limit)
        e->revlim = 0;
    clutch = din(e, CE_DIN_CLUTCH, c->clutch_pol);
    e->launch = c->launch_on && clutch && e->speed10 < (p_s32)c->launch_speed &&
                e->tps10 >= (p_s32)c->launch_tps;

    /* spark */
    if (g->cranking) {
        adv = (p_s32)c->crank_advance * 10L;
    } else {
        adv = ce_interp2(c->ign_rpm, 16, c->ign_map, 16, c->ign, (p_s32)rpm, load) * 10L;
        adv += ce_interp1(c->iat_adv_bins, c->iat_adv, 8, e->iat10) * (p_s32)10;
        adv += ce_interp1(c->clt_adv_bins, c->clt_adv, 8, e->clt10) * (p_s32)10;
        if (c->flex_on)
            adv += ce_interp1(c->flex_bins, c->flex_adv, 8, e->eth) * (p_s32)10;
        adv += e->idle_adv;
        if (e->n2o)
            adv -= (p_s32)c->n2o_retard * (p_s32)10;
        if (c->soft_window > 0u && (p_s32)rpm > limit - (p_s32)c->soft_window)
            adv -= ce_muldiv((p_s32)c->soft_retard * 10L,
                             ce_clamp((p_s32)rpm - (limit - (p_s32)c->soft_window), 0L, (p_s32)c->soft_window),
                             (p_s32)c->soft_window);
        if (e->launch)
            adv = (p_s32)c->launch_adv * 10L;
    }
    if (c->timing_mode == 1)
        adv = (p_s32)c->fixed_adv * 10L;  /* timing light check: everything else off */
    g->adv = ce_clamp(adv, -2000L, 6000L);
    g->rest_adv = ce_clamp((p_s32)(c->timing_mode == 1 ? c->fixed_adv : c->crank_advance) * 10L,
                           -2000L, 6000L);
    for (i = 0; i < CE_NCYL_MAX; i++)
        g->cyl_adv[i] = c->timing_mode == 1 ? 0
            : (p_s32)c->cyl_adv[i] * (p_s32)10 - e->knock_ret[i];
    g->max_dwell_us = c->max_dwell;
    g->rest_dwell_us = c->crank_dwell;
    if (g->cranking)
        g->dwell_us = c->crank_dwell;
    else
        g->dwell_us = (p_u32)ce_clamp(ce_interp1(c->dwell_bins, c->dwell, 8, e->vbat), 500L,
                                      (p_s32)c->max_dwell);
    g->ign_mode = c->ign_mode;
    g->inj_mode = c->inj_mode;
    ce_cyl_slow(e);                       /* per-cylinder layer: trims, odd fire, modes (ce_cyl.h) */
    g->tach = c->tach_on != 0;
    g->knock = c->knock_on != 0 && rpm > 0u;
    g->knock_start = (p_s32)c->knock_start * 10L;
    g->knock_len = (p_s32)c->knock_len * 10L;

    /* protections */
    if (c->boost_cut > 0u && e->map10 > (p_s32)c->boost_cut)
        e->ob_cut = 1;
    else if (e->map10 < (p_s32)c->boost_cut - 100L)
        e->ob_cut = 0;
    if (c->lam_prot_on && e->lam_ok && rpm > (p_u32)c->lamp_rpm && e->map10 > (p_s32)c->lamp_map &&
        e->tps10 > (p_s32)c->lamp_tps && e->lam_meas > e->lam1000 + (p_s32)c->lamp_dev) {
        if (e->lamp_since == 0u)
            e->lamp_since = ms ? ms : 1u;
        if (ce_time_age(ms, e->lamp_since) >= (p_u32)c->lamp_time)
            e->lam_cut = 1;
    } else {
        e->lamp_since = 0;
    }
    if (e->lam_cut && e->tps10 < (p_s32)c->lamp_restore_tps)
        e->lam_cut = 0;

    fatal = e->err != 0 && e->err->has_critical;      /* rusEFI: a critical error stops the engine until a reset */
    cut_fuel = (e->revlim && c->rev_cut != CE_CUT_SPARK) || !e->tune_ok || e->ob_cut ||
               e->lam_cut || e->dfco || !e->key_on || fatal;
    cut_spark = (e->revlim && c->rev_cut != CE_CUT_FUEL) || !e->key_on || fatal ||
                (e->launch && (p_s32)rpm > (p_s32)c->launch_rpm) ||
                (c->nls_rpm > 0u && clutch && e->speed10 >= (p_s32)c->launch_speed &&
                 e->tps10 >= (p_s32)c->launch_tps && rpm > (p_u32)c->nls_rpm);
    g->fuel_cut = cut_fuel;
    g->spark_cut = cut_spark;
    /* wall film and fuel used, once per engine cycle */
    ce_fx_cycle(e, dt, cut_fuel, e->dfco);

    /* everything else: idle, VVT, boost, alternator, fans, relays, PWM outputs */
    if (fatal && !e->halted)
        e->halted = 1;                    /* the next publish empties the queue */
    e->drivers = e->tune_ok && !fatal && ms >= (p_u32)c->drv_delay * 10u;
    ce_aux_slow(e, dt);
    ce_knock_slow(e, dt);
    if (e->dyno != 0)
        ce_dyno_slow(e->dyno, c, ms, (float)rpm, (float)e->tps10 * 0.1f);
    diag_slow(e, ms, now_us);
    if (g->cranking)
        e->status |= CE_ST_CRANKING;
    else if (rpm > 0u)
        e->status |= CE_ST_RUNNING;
    if (e->revlim)
        e->status |= CE_ST_REVLIMIT;
    if (e->fan)
        e->status |= CE_ST_FAN;
    if (e->fan2)
        e->status |= CE_ST_FAN2;
    if (e->pump)
        e->status |= CE_ST_PUMP;
    if (e->drivers)
        e->status |= CE_ST_DRIVERS;
    if (e->ae10)
        e->status |= CE_ST_AE;
    if (!e->tune_ok)
        e->status |= CE_ST_TUNE_BAD;
    if (e->dfco)
        e->status |= CE_ST_DFCO;
    if (e->launch)
        e->status |= CE_ST_LAUNCH;
    if (e->lam_cut)
        e->status |= CE_ST_LAM_CUT;
    if (e->ob_cut)
        e->status |= CE_ST_OVERBOOST;
    if (cut_spark)
        e->status |= CE_ST_SPARK_CUT;
}

/* nothing queued runs any more, and every output is switched off now */
static void all_off(ce_engine *e, p_u32 now_us)
{
    int i;

    e->q.n = 0;
    ce_kick_reset(&e->kick);                /* its pending release went with the queue */
    for (i = 0; i < CE_NOUT; i++)
        ce_q_add(&e->q, now_us, i, 0);
    e->armed = 0;
    e->inj_seen = 0;
    e->knock_seen = 0;
    e->map_seen = 0;
}

int ce_engine_publish(ce_engine *e, p_u32 now_us)
{
    int i, did = 0;
    ce_bench *b = &e->bench;

    e->cur = e->next;
    ce_p2_sens_publish(e);
    if (e->halted == 1) {
        /* a critical error: what the teeth and the bench test had queued does not run (rusEFI: turnAllPinsOff,
           and setHardwareSchedulerTimer arms no more events); the cuts in e->cur keep new events out */
        e->halted = 2;
        all_off(e, now_us);
        did = 1;
    }
    if (b->pending) {
        p_u32 t = now_us + 100u;
        b->pending = 0;
        for (i = 0; i < CE_NPIN; i++) {
            if (b->pend_mask & (1u << i)) {
                ce_q_add(&e->q, t, i, 1);
                ce_q_add(&e->q, t + b->pend_us, i, 0);
                did = 1;
            }
        }
    }
    return did;
}

/* ---------------------------------------------------------------- scheduling */

/* Angle <-> time at the speed of the current tooth.
 *
 * Every conversion in one tooth uses the same revolution time, so two factors are
 * computed once per tooth (one 32-bit division each, in the common case) and each
 * conversion is then a multiply and a shift:
 *   k  = rev_us / 36000, in units of 2^-20 us per centidegree
 *   ka = 36000 / rev_us, in units of 2^-16 centidegree per us
 * Both round to nearest, as the exact divisions did. What is added to the half unit of
 * rounding that remained is the rounding of the factor times the argument:
 *   ang_us: at most 0.5 * cdeg / 2^20 us, under 0.04 us for a whole 720 degree cycle
 *           (72000 cdeg), and far less for the angles inside one tooth;
 *   us_ang: a relative error of at most 0.5 / ka, with ka = 2^16 * 36000 / rev_us: 2e-6
 *           at 8000 rpm, 1e-5 at 1300 rpm, 6e-5 at 200 rpm and 6e-4 at 20 rpm (a 4 ms
 *           dwell at 8000 rpm, 14400 cdeg, is off by under 0.03 cdeg).
 * rev_us is limited to 2^27 us (134 s a turn) and us to 2^28 us, so nothing overflows. */
typedef struct tscale {
    p_u32 k;
    p_u32 ka;
} tscale;

#define SC_K_SHIFT  20
#define SC_KA_SHIFT 16

static void tscale_set(tscale *s, p_u32 rev)
{
    if (rev > 134217728UL)
        rev = 134217728UL;
    if (rev == 0u)
        rev = 1u;
    /* k = round(rev * 2^20 / 36000) = round(rev * 2^15 / 1125). The numerator fits
       32 bits below 131072 us (over 458 rpm); slower, use a 64-bit division. */
    if (rev < 131072UL)
        s->k = (rev * (p_u32)32768 + (p_u32)562) / (p_u32)1125;
    else
        s->k = (p_u32)(((p_u64)rev * 32768UL + 562UL) / 1125UL);
    /* 36000 * 2^16 = 2359296000 fits 32 bits */
    s->ka = ((p_u32)2359296000UL + rev / 2u) / rev;
}

static p_u32 ang_us(p_s32 cdeg, const tscale *s)
{
    p_u64 v = (p_u64)(p_u32)cdeg * (p_u64)s->k + ((p_u64)1 << (SC_K_SHIFT - 1));

    v >>= SC_K_SHIFT;
    return v > (p_u64)0xFFFFFFFFUL ? 0xFFFFFFFFUL : (p_u32)v;
}

static p_s32 us_ang(p_u32 us, const tscale *s)
{
    p_u64 v;

    if (us > 268435456UL)
        us = 268435456UL;
    v = ((p_u64)us * (p_u64)s->ka + ((p_u64)1 << (SC_KA_SHIFT - 1))) >> SC_KA_SHIFT;
    return v > 1000000UL ? 1000000L : (p_s32)v;
}

/* ce_wrap for the scheduler: the argument is nearly always within one period of the
   range, which needs no call and no division. */
static p_s32 wrapq(p_s32 a, p_s32 period)
{
    if (a >= 0 && a < period)
        return a;
    if (a < 0 && a >= -period)
        return a + period;
    return ce_wrap(a, period);
}

/* One coil. Angles are taken modulo the event period, so each sum is wrapped once:
   `fire` is the spark angle ahead of the engine (tdc - adv - a), `dwa` the dwell as an
   angle at this tooth's speed, limited to 40 % of the period (the same for every coil of
   a mode, so it is converted once per tooth). */
static void schedule_coil(ce_engine *e, int out, int slot, p_s32 tdc, p_s32 adv, p_s32 evp, p_s32 a,
                          p_s32 win, p_u32 t0, const tscale *sc, p_s32 dwa, int tach)
{
    const ce_targets *g = &e->cur;
    int k = slot;
    p_u32 bit = (p_u32)1 << k;
    p_s32 fire = tdc - adv - a;
    p_s32 dw = dwa, d;
    p_u32 tf;

    /* a coil whose fire time (estimate or refined) has passed is free again */
    if ((e->armed & bit) && !ce_time_before(t0, e->coil_fire[k]))
        e->armed &= ~bit;
    if (!(e->armed & bit) && !g->spark_cut) {
        d = wrapq(fire - dw, evp);
        if (d < win) {
            p_u32 ton = t0 + ang_us(d, sc);
            p_u32 dwell = g->dwell_us < g->max_dwell_us ? g->dwell_us : g->max_dwell_us;
            ce_q_add(&e->q, ton, out, 1);
            /* fire by time unless a later tooth refines it; also the max-dwell bound */
            e->coil_on[k] = ton;
            e->coil_fire[k] = ton + dwell;
            ce_q_add(&e->q, e->coil_fire[k], out, 0);
            e->armed |= bit;
            if (g->tach && tach) {   /* not for a pair's second wire: one pulse per spark */
                /* a tach pulse with every spark: 90 degrees long */
                ce_q_add(&e->q, e->coil_fire[k], CE_OUT_TACH, 1);
                ce_q_add(&e->q, e->coil_fire[k] + ang_us(9000L, sc), CE_OUT_TACH, 0);
            }
        }
    }
    if (e->armed & bit) {
        d = wrapq(fire, evp);
        if (d < win) {
            tf = t0 + ang_us(d, sc);
            /* never before the dwell started, never past the max dwell */
            if (ce_time_before(tf, e->coil_on[k] + 200u))
                tf = e->coil_on[k] + 200u;
            if (ce_time_before(e->coil_on[k] + g->max_dwell_us, tf))
                tf = e->coil_on[k] + g->max_dwell_us;
            if (tf != e->coil_fire[k]) {
                /* only this event's own pending off (a coil can serve several events) */
                (void)ce_q_cancel_at(&e->q, out, 0, e->coil_fire[k]);
                ce_q_add(&e->q, tf, out, 0);
                e->coil_fire[k] = tf;
            }
        }
    }
}

/* One injector: the squirt ends inj_end before TDC and lasts pw (pwa as an angle; evp_us
   is the event period as a time; both converted once per tooth). */
static void schedule_inj(ce_engine *e, int out, int slot, p_s32 tdc, p_s32 evp, p_s32 a, p_s32 win,
                         p_u32 t0, const tscale *sc, p_u32 pw, p_s32 pwa, p_u32 evp_us)
{
    const ce_targets *g = &e->cur;
    int k = slot;
    p_s32 d = wrapq(tdc - g->inj_end - pwa - a, evp);
    p_u32 ton;

    if (d >= win)
        return;
    ton = t0 + ang_us(d, sc);
    /* one squirt per event period, whatever the angle did between teeth */
    if ((e->inj_seen & ((p_u32)1 << k)) && ce_time_since(ton, e->inj_last[k]) < evp_us / 2u)
        return;
    e->inj_seen |= (p_u32)1 << k;
    e->inj_last[k] = ton;
    e->inj_cnt[k]++;                  /* for the per-cylinder wall film (ce_cyl_slow) */
    if (pw == 0u)
        return;                       /* an event with no fuel still counts (the film evaporates) */
    ce_q_add(&e->q, ton, out, 1);
    ce_q_add(&e->q, ton + pw, out, 0);
}

static void schedule_knock(ce_engine *e, int cyl, p_s32 a, p_s32 win, p_u32 t0, const tscale *sc)
{
    const ce_targets *g = &e->cur;
    p_s32 d = ce_wrap(g->tdc[cyl] + g->knock_start - a, ecyc(e));
    p_u32 ton;
    p_u32 bit = (p_u32)1 << cyl;

    if (d >= win)
        return;
    ton = t0 + ang_us(d, sc);
    /* one window per half cycle (a crank turn on a four-stroke) */
    if ((e->knock_seen & bit) && ce_time_since(ton, e->knock_last[cyl]) < ang_us(ecyc(e) / 2, sc))
        return;
    e->knock_seen |= bit;
    e->knock_last[cyl] = ton;
    ce_q_add(&e->q, ton, CE_OUT_KNOCK(cyl), 1);
    ce_q_add(&e->q, ton + ang_us(g->knock_len, sc), CE_OUT_KNOCK(cyl), 0);
}

/* MAP averaging windows (rusEFI MapAveragingModule::onEnginePhase): the windows that start
   between this tooth and the next are queued as the on and off of CE_OUT_MAPW(cylinder), at this
   tooth's speed (the platform opens and closes the averager from the queue; ce_p2_sens.c). The
   phase is in degrees, as rusEFI's. */
static void schedule_mapw(ce_engine *e, p_s32 a, p_s32 win, p_u32 t0, const tscale *sc)
{
    const ce_sensrt *r = e->sr;
    ce_mapavg_ev ev[CE_MAPAVG_MAX_CYL];
    float cur, next;
    int n, i;

    if (r == 0 || !r->mapon)
        return;
    cur = (float)a * 0.01f;
    next = (float)ce_wrap(a + win, CE_CYCLE) * 0.01f;
    n = ce_mapavg_phase(&r->mapavg, cur, next, ev);
    for (i = 0; i < n; i++) {
        int cyl = ev[i].cyl;
        p_s32 d = ce_f2i_round(ev[i].angle * 100.0f);
        p_u32 ton = t0 + ang_us(d, sc);
        p_u32 bit = (p_u32)1 << cyl;

        if ((e->map_seen & bit) && ce_time_since(ton, e->map_last[cyl]) < ang_us(CE_REV, sc))
            continue;
        e->map_seen |= bit;
        e->map_last[cyl] = ton;
        ce_q_add(&e->q, ton, CE_OUT_MAPW(cyl), 1);
        ce_q_add(&e->q, ton + ang_us(ce_f2i_round(r->mapavg.duration * 100.0f), sc),
                 CE_OUT_MAPW(cyl), 0);
    }
}

static p_s32 smin(p_s32 a, p_s32 b)
{
    return a < b ? a : b;
}

/* one cylinder's pulse: the base fuel times its trim, plus dead time, never over the
   duty cap (the trim comes after the cap on the base, so it is capped again here) */
static p_u32 trim_pw(p_u32 base, p_s32 trim10, p_u32 dead, p_u32 cap)
{
    p_u32 pw = base;

    if (trim10 <= -1000L)
        pw = 0u;
    else if (trim10 != 0)
        pw = (p_u32)ce_muldiv((p_s32)base, 1000L + trim10, 1000L);
    pw += dead;
    return pw < cap ? pw : cap;
}

/* Ignition. Coil on plug: each cylinder's coil once per cycle (needs the full engine cycle sync: 720, or 360 on a two-stroke).
   Wasted spark: the coil of the cylinder that fires first in each pair 360 degrees
   apart, once per turn, at the most retarded trim of the pair. One coil (distributor):
   coil 1 at every cylinder's TDC. */
static void schedule_spark(ce_engine *e, int full, int spin_up, p_s32 win, p_u32 t0, const tscale *sc)
{
    const ce_targets *g = &e->cur;
    const ce_trig *t = &e->trig;
    int n = g->ncyl, i, c, mode = g->ign_mode;
    p_s32 evp, a, trim, dwa = us_ang(g->dwell_us, sc), dwm, cyc = ecyc(e);
    int pair = 0;

    /* two-stroke: the cycle is one crank turn, so each cylinder's own coil fires once per
       turn: coil on plug. Two coils stay two coils (rusEFI fire[index % 2] over the 360
       degree cycle, per event below). ce_cfg_check_tsk refuses wasted spark (rusEFI shares a
       coil between cylinders n/2 apart; cefi's wiring has no such pairs), batch and
       simultaneous injection on a two-stroke */
    if (cyc != CE_CYCLE && mode != CE_IGN_SINGLE && mode != CE_IGN_TWO)
        mode = CE_IGN_COP;
    /* rusEFI getCurrentIgnitionMode: individual coils run as wasted spark while the engine phase is
       not known, and while spinning up (faster spin-up), the phase being a guess. rusEFI's
       prepareIgnitionSchedule then fires the paired cylinder's coil too (isTwoWireWasted: individual
       coils), so each pair of coils fires together at the wasted angle (pair). Spinning up: an odd
       cylinder count without the per-cylinder layer has no wasted spark, and a two-stroke keeps its
       coil on plug: its cylinders n/2 apart share no crank angle (ce_cfg_check_tsk refuses wasted
       spark there) */
    if (mode == CE_IGN_COP &&
        (!full || (spin_up && cyc == CE_CYCLE && (!(n & 1) || g->ev_odd)))) {
        mode = CE_IGN_WASTED;
        pair = cyc == CE_CYCLE;
    }
    if (mode == CE_IGN_WASTED && g->ev_odd && n >= 1) {
        /* rusEFI useOddFireWastedSpark (odd fire or an odd count): every cylinder has its own
           coil (as individual coils) and fires every 360 degrees, at its own angle and +360,
           so it needs no cam. Wasted spark is also what COP is before the cam is seen. */
        a = ce_wrap(t->angle, CE_REV);
        dwm = smin(dwa, CE_REV * 4 / 10);
        for (c = 0; c < n; c++)
            schedule_coil(e, CE_OUT_IGN(c), c, g->tdc[c], g->adv + g->cyl_adv[c], CE_REV, a, win, t0,
                          sc, dwm, 1);
        return;
    }
    if (!full && g->ev_odd && g->ev_ign)
        return;                           /* one or two coils, odd fire: the cylinder is not known yet */
    if (mode == CE_IGN_TWO && !full) {
        /* two coils need the cam; before it only pairs 360 degrees apart on one coil can
           be fired (4, 8, 12 cylinders), as wasted spark */
        if ((n & 1) || ((n / 2) & 1))
            return;
    }
    if (g->ev_ign && full && n >= 1) {
        /* ce_cyl.h: one event per cylinder at its own TDC (odd fire, two coils), on the coil
           rusEFI's getIgnitionPinForIndex gives its firing position. The state of an event
           is kept per cylinder (the slot), as a coil can serve several events. Per event
           trim: the firing cylinder's own (rusEFI looks it up by coil). */
        a = ce_wrap(t->angle, cyc);
        dwm = smin(dwa, cyc * (mode == CE_IGN_SINGLE ? 1 : 2) / n * 4 / 10);
        if (g->coil_gap > 0)              /* odd fire: the closest two events of one coil */
            dwm = smin(dwm, g->coil_gap * 4 / 10);
        for (i = 0; i < n; i++) {
            int pos = ce_cyl_coil_index(mode, n, i);
            int out = mode == CE_IGN_SINGLE ? 0 : g->fire[pos];

            c = g->fire[i];
            schedule_coil(e, CE_OUT_IGN(out), c, g->tdc[c], g->adv + g->cyl_adv[c], cyc, a, win,
                          t0, sc, dwm, 1);
        }
        return;
    }
    if (mode == CE_IGN_TWO)
        mode = CE_IGN_WASTED;             /* the pairs, with coils i % 2 (below) */
    if (mode == CE_IGN_SINGLE) {
        if (!full && (n & 1))
            return;
        evp = cyc / n;
        dwm = smin(dwa, evp * 4 / 10);
        trim = g->cyl_adv[0];
        for (i = 1; i < n; i++)
            trim = smin(trim, g->cyl_adv[i]);
        schedule_coil(e, CE_OUT_IGN(0), 0, 0, g->adv + trim, evp, ce_wrap(t->angle, evp), win, t0, sc, dwm, 1);
    } else if (mode == CE_IGN_COP) {
        a = ce_wrap(t->angle, cyc);
        dwm = smin(dwa, cyc * 4 / 10);
        for (c = 0; c < n; c++)
            schedule_coil(e, CE_OUT_IGN(c), c, g->tdc[c], g->adv + g->cyl_adv[c], cyc, a, win, t0, sc, dwm, 1);
    } else if (!(n & 1)) {
        a = ce_wrap(t->angle, CE_REV);
        /* two coils before the cam: each coil fires every 2 CE_CYCLE / n (180 degrees for 8
           cylinders), so the dwell cap follows that spacing, as in the per-event path */
        dwm = smin(dwa, (g->ign_mode == CE_IGN_TWO ? CE_CYCLE * 2 / n : CE_REV) * 4 / 10);
        for (i = 0; i < n / 2; i++) {
            c = g->fire[i];
            schedule_coil(e, g->ign_mode == CE_IGN_TWO ? CE_OUT_IGN(g->fire[i % 2]) : CE_OUT_IGN(c), c,
                          g->tdc[c],
                          g->adv + smin(g->cyl_adv[c], g->cyl_adv[g->fire[i + n / 2]]), CE_REV, a, win,
                          t0, sc, dwm, 1);
            if (pair)                     /* the second wire of the pair, rusEFI's secondOutput */
                schedule_coil(e, CE_OUT_IGN(g->fire[i + n / 2]), g->fire[i + n / 2], g->tdc[c],
                              g->adv + smin(g->cyl_adv[c], g->cyl_adv[g->fire[i + n / 2]]), CE_REV,
                              a, win, t0, sc, dwm, 0);
        }
    }
}

static void schedule(ce_engine *e)
{
    const ce_trig *t = &e->trig;
    const ce_targets *g = &e->cur;
    p_u32 rev = t->rev_us, t0 = t->t_tooth, base, evp_us, cap;
    tscale scale;
    const tscale *sc = &scale;
    p_s32 win = t->next - t->angle, evp, a, pwa = 0;
    p_u32 last_pw = 0xFFFFFFFFUL;
    int full = t->sync == CE_SYNC_FULL, c, n = g->ncyl, seq;
    p_s32 cyc = ecyc(e);

    if (rev == 0u || win <= 0 || n < 1)
        return;
    tscale_set(&scale, rev);

    /* LimpManager: below KICK_START_MODE_MAX_RPM the kick-start cranking mode owns the spark */
    if (!ce_kick_suppress_spark(&e->kick.cfg, e->rpm))
        schedule_spark(e, full, ce_trigrf_spinning_up(&e->trig), win, t0, sc);

    /* knock windows, per cylinder (needs the engine cycle position: 720, or 360 on a two-stroke) */
    if (g->knock && full) {
        a = ce_wrap(t->angle, cyc);
        for (c = 0; c < n; c++)
            schedule_knock(e, c, a, win, t0, sc);
    }

    /* MAP averaging windows (needs the 720-degree position too) */
    if (full)
        schedule_mapw(e, ce_wrap(t->angle, CE_CYCLE), win, t0, sc);

    /* fuel: sequential once per cycle at each cylinder's own phase; batch once per
       turn at each cylinder's phase; simultaneous all at once per turn. Cranking and
       half sync always batch. */
    if (g->fuel_cut)
        return;
    if (cyc != CE_CYCLE) {
        /* two-stroke: one squirt per cylinder per turn is the whole cycle's fuel (not
           the half of it a four-stroke batch squirt carries) */
        evp = cyc;
        base = g->cranking ? g->crank_us : g->seq_us;
        seq = 0;
    } else if ((g->inj_mode == CE_INJ_SEQ || g->inj_mode == CE_INJ_POINT) && full && !g->cranking) {
        evp = CE_CYCLE;
        base = g->seq_us;
        seq = 1;
    } else {
        evp = CE_REV;
        base = g->cranking ? g->crank_us : g->batch_us;
        seq = 0;
        if (g->inj_mode == CE_INJ_POINT && !(n & 1)) {
            /* single point without the cam: the cylinders 360 degrees apart share a phase,
               so one injection of a pair a turn, each a whole cycle's fuel of one cylinder */
            base = g->cranking ? 2u * g->crank_us : g->seq_us;
            seq = !g->cranking;
        }
    }
    e->inj_spc = evp == CE_REV ? 2 : 1;
    evp_us = ang_us(evp, sc);
    cap = evp_us * 9u / 10u;             /* 90 % duty at most */
    if (g->inj_mode == CE_INJ_POINT) {
        /* all the events share one injector: no pulse may reach the next event, so the cap
           is the smallest angle between two events (odd fire makes them uneven), as a share
           of the period; without it (0) each event gets an even share */
        p_s32 gap = g->pt_gap[evp == CE_REV ? 1 : 0];

        if (gap > 0)
            cap = ang_us(gap, sc) * 9u / 10u;
        else
            cap /= evp == CE_CYCLE || (n & 1) ? (p_u32)n : (p_u32)(n / 2);
    }
    if (base + g->dead_us > cap)
        base = cap > g->dead_us ? cap - g->dead_us : 0u;
    if (base == 0u && !(g->pc_on && !g->cranking))   /* the per-cylinder films do not depend on base */
        return;
    e->squirt_us = g->pc_on && !g->cranking ? 0u : base + g->dead_us;
    a = ce_wrap(t->angle, evp);
    for (c = 0; c < n; c++) {
        p_s32 tdc = g->inj_mode == CE_INJ_SIMUL && evp == CE_REV ? 0 : g->tdc[c];
        p_u32 b = base, pw;
        int out = c;

        if (g->inj_mode == CE_INJ_POINT) {
            /* one injector for every cylinder's event (rusEFI: injector 0, mask 1) */
            out = 0;
            if (evp == CE_REV && !(n & 1) && ce_cyl_firing_pos(g->fire, n, c) >= n / 2)
                continue;
        }
        if (g->pc_on && !g->cranking) {
            /* the film of this cylinder's own injections (ce_cyl_slow) */
            b = seq ? g->pc_seq[c] : g->pc_batch[c];
            if (b + g->dead_us > cap)
                b = cap > g->dead_us ? cap - g->dead_us : 0u;
        }
        if (g->pc_on && !g->cranking && b == 0u) {
            /* the film holds more than the engine wants: no squirt, but the event still
               happens, so the film keeps evaporating (rusEFI adjusts it at every event) */
            pw = 0u;
            pwa = 0;
            last_pw = 0xFFFFFFFFUL;
        } else {
            pw = trim_pw(b, g->cyl_fuel[c], g->dead_us, cap);
            if (pw != last_pw) {        /* cylinders without a trim share one pulse */
                last_pw = pw;
                pwa = us_ang(pw, sc);
            }
        }
        if (g->pc_on && !g->cranking && pw > e->squirt_us)
            e->squirt_us = pw;          /* the display shows the longest per-cylinder pulse */
        schedule_inj(e, CE_OUT_INJ(out), c, tdc, evp, a, win, t0, sc, pw, pwa, evp_us);
    }
}

int ce_engine_edge(ce_engine *e, int ch, int level, p_u32 now_us)
{
    /* rusEFI: handleShaftSignal / hwHandleVvtCamSignal: "if (directSelfStimulation ||
       !hwTriggerInputEnabled) return": the sensors are ignored while the trigger emulator
       plays the signals into the decoder */
    if (e->trig.rf.self_stim)
        return CE_TRIG_NOTHING;
    return ce_engine_stim_edge(e, ch, level, now_us);
}

void ce_engine_self_stim(ce_engine *e, int on)
{
    e->trig.rf.self_stim = on ? P_TRUE : P_FALSE;
}

/* rusEFI handleKickStart (ce_kick.c): the coils it asks for go on now, their release is queued */
static void kick_start(ce_engine *e, int level, p_u32 now)
{
    unsigned on = ce_kick_edge(&e->kick, &e->q, level, e->rpm, e->key_on ? P_TRUE : P_FALSE,
                               e->cur.spark_cut ? P_FALSE : P_TRUE, e->cur.dwell_us, now);
    int i;

    for (i = 0; i < 2; i++)
        if (on & (1u << i))
            (void)ce_q_add(&e->q, now, CE_OUT_IGN(i), 1);
}

/* The first speed after a stop, at the tooth that gives it. rusEFI's assignRpmValue runs
   periodicFastCallback when the rpm goes from 0 to nonzero ("good numbers for first cranking
   revolution"); here the targets of the slow loop were worked out at rest, so what cranking changes
   in them is put right at once: the cranking squirt, advance and dwell instead of the running ones.
   The next slow loop (1 ms) works out the rest. */
static void first_speed(ce_engine *e)
{
    ce_targets *g = &e->cur;
    p_u32 rpm = ce_udiv_round((p_u64)60000000UL, (p_u64)e->trig.rev_us);

    g->rest = 0;
    if (rpm >= g->crank_rpm && !ce_trigrf_spinning_up(&e->trig))
        return;
    g->cranking = 1;
    g->adv = g->rest_adv;
    g->dwell_us = g->rest_dwell_us;
}

int ce_engine_stim_edge(ce_engine *e, int ch, int level, p_u32 now_us)
{
    int r;

    /* for the MAP cam (VVT_MAP_V_TWIN), whose phase comes from the MAP at a crank angle:
       cefi's MAP reading: the slow loop's (rusEFI: the unfiltered instantMAPValue, read per
       tooth; a fast MAP sample per crank edge is a platform to-do) */
    if (ch == 0 && e->trig.type == CE_TRIG_RUSEFI && e->trig.rf.cam.cfg.mode[0] == CE_VVT_MAP_V_TWIN)
        ce_trigrf_map(&e->trig, (float)e->map10 * 0.1f);
    r = ce_trig_edge(&e->trig, ch, level, now_us);
    if (e->cur.rest && e->trig.rev_us != 0u)
        first_speed(e);
    if (ch == 0 && e->kick.cfg.enabled)     /* rusEFI handleKickStart: both coils at the mark, fired a dwell later */
        kick_start(e, (level ? 1 : 0) ^ (e->trig.invert[0] ? 1 : 0), now_us);
    if (r == CE_TRIG_TOOTH)
        schedule(e);
    return r;
}

void ce_engine_cam_edge(ce_engine *e, int input, int level, p_u32 now_us)
{
    if (e->trig.rf.self_stim)
        return;
    if (e->trig.type == CE_TRIG_RUSEFI)
        ce_trigrf_cam_edge(&e->trig, input, level, now_us);
}

void ce_engine_cam_front(ce_engine *e, int input, int level, p_u32 now_us)
{
    if (e->trig.type == CE_TRIG_RUSEFI)
        ce_trigrf_cam_front(&e->trig, input, level, now_us);
}

int ce_engine_stall(ce_engine *e, p_u32 now_us)
{
    if (!ce_trig_timeout(&e->trig, now_us))
        return 0;
    all_off(e, now_us);
    return 1;
}

/* ---------------------------------------------------------------- output channels */

static void put16(unsigned char *b, int off, p_s32 v)
{
    v = ce_clamp(v, -32768L, 65535L);
    ce_wr16le(b + off, v < 0 ? (p_u32)(v + 65536L) : (p_u32)v);
}

static p_s32 sat16u(p_u32 v)
{
    return (p_s32)(v > 65535u ? 65535u : v);
}

void ce_engine_och(const ce_engine *e, unsigned char *b)
{
    int i;
    const ce_wall *wall = e->cyl && e->cyl->wall_per_event ? &e->cs.wall[0] : &e->fx.wall;  /* rusEFI: cylinder 1 */

    for (i = 0; i < CE_OCH_SIZE; i++)
        b[i] = 0;
    put16(b, 0, sat16u(e->rpm));
    put16(b, 2, e->map10);
    put16(b, 4, e->clt10);
    put16(b, 6, e->iat10);
    put16(b, 8, e->tps10);
    put16(b, 10, e->vbat);
    put16(b, 12, sat16u(e->squirt_us));
    put16(b, 14, ce_muldiv(e->cur.adv, 1L, 10L));
    put16(b, 16, sat16u(e->cur.dwell_us));
    put16(b, 18, e->ve10);
    put16(b, 20, e->lam1000);
    put16(b, 22, e->wue10);
    b[24] = (unsigned char)e->trig.sync;
    b[25] = (unsigned char)ce_clamp(e->eth, 0L, 100L);
    put16(b, 26, (p_s32)(e->trig.errors & 0xFFFFu));
    p_store_u32le(b + 28, e->status);
    p_store_u32le(b + 32, e->ms);
    put16(b, 36, sat16u(e->cur.fuel_us));
    put16(b, 38, e->ae10 + e->ase10);
    put16(b, 40, (p_s32)(e->q.dropped & 0xFFFFu));
    put16(b, 42, e->lam_ok ? e->lam_meas : 0);
    put16(b, 44, e->stft10);
    put16(b, 46, e->baro10);
    put16(b, 48, e->speed10);
    put16(b, 50, e->idle_pos10);
    put16(b, 52, e->idle_tgt);
    put16(b, 54, e->vvt_pos10);
    put16(b, 56, e->vvt_tgt10);
    put16(b, 58, e->vvt_duty10);
    put16(b, 60, e->boost_tgt10);
    put16(b, 62, e->boost_duty10);
    put16(b, 64, e->alt_duty10);
    put16(b, 66, e->gp10[0]);
    put16(b, 68, e->gp10[1]);
    put16(b, 70, e->knock_db10);
    for (i = 0; i < 4; i++)
        put16(b, 72 + 2 * i, ce_muldiv(e->knock_ret[i], 1L, 10L));
    put16(b, 80, (p_s32)(e->knock_count & 0xFFFFu));
    put16(b, 82, e->aux[0]);
    put16(b, 84, e->aux[1]);
    put16(b, 86, e->aux[2]);
    put16(b, 88, e->wbo_temp);
    b[90] = (unsigned char)(e->wbo_status & 0xFF);
    b[91] = (unsigned char)(e->din & 0xFFu);
    put16(b, 92, e->vign);
    put16(b, 94, e->maf10);
    put16(b, 96, e->load10);
    b[98] = e->log_status;
    b[99] = e->bench_status;
    put16(b, 100, e->fx.tchg10);
    put16(b, 102, e->fx.iat_corr10);
    put16(b, 104, ce_f2i_round(wall->film * 1000000.0f));
    put16(b, 106, ce_f2i_round(wall->corr * 1000000.0f));
    put16(b, 108, ce_f2i_round(e->fx.wot_afr * 100.0f));
    put16(b, 110, ce_f2i_round(e->fx.trip.rate * 100.0f));
    p_store_u32le(b + 112, e->fx.trip.grams);
    p_store_u32le(b + 116, e->fx.trip.meters);
    p_store_u32le(b + 120, e->fx.trip.run_s);
    p_store_u32le(b + 124, e->fx.trip.ign_s);
    ce_cfg2_och(e, b);                    /* the page-2 areas' channels, bytes 128 up */
}
