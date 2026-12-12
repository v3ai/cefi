/* ce_fuel.c - fuel models translated from rusEFI (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/math/speed_density.cpp        getTChargeCoefficient, getTCharge
 *   firmware/controllers/algo/engine2.cpp               EngineState::updateTChargeK
 *   firmware/controllers/algo/fuel_math.cpp             getIatFuelCorrection, getBaroCorrection,
 *                                                       getCrankingFuel3
 *                                                       (TPS multiplier)
 *   firmware/controllers/algo/airmass/airmass.cpp       AirmassVeModelBase::getVe (idle VE)
 *   firmware/controllers/algo/wall_fuel.cpp             WallFuel, WallFuelController
 *   firmware/controllers/algo/fuel/injector_model.cpp   getBaseDurationImpl,
 *                                                       correctInjectionPolynomial
 *   firmware/controllers/algo/fuel/fuel_computer.cpp    getCycleFuel (the WOT AFR adder)
 *   firmware/controllers/modules/wot_enrichment/wot_enrichment.cpp
 *   firmware/controllers/modules/engine_state_machine/engine_state_machine.cpp
 *                                                       (determineState: the WOT state)
 *   firmware/controllers/modules/trip_odometer/trip_odometer.cpp
 *   firmware/libfirmware/util/include/rusefi/interpolation.h, util/math/interpolation.cpp,
 *   firmware/util/efilib.cpp, firmware/libfirmware/util/src/rusefi_math.cpp (helpers)
 *
 * cefi's fuel path is integer (microseconds, 0.1 % steps); these models are rusEFI's
 * float math, and their results go back into it rounded: the charge temperature to
 * 0.1 C, VE to 0.1 %, lambda to 0.001, pulse widths to 1 us. Deviations from rusEFI
 * are marked "cefi:" where they are made. Every model is off (neutral) unless its
 * setting turns it on, so a tune saved before these settings existed (they read as 0)
 * runs exactly as before. */
#include "ce_engine.h"
#include "ce_fmath.h"

/* ================================================================ rusEFI helpers */

float ce_fx_interp(const float *bins, const float *vals, int n, float x)
{
    int idx;
    float frac;

    /* priv::getBin */
    if (ce_fisnan(x) || x <= bins[0]) {
        idx = 0;
        frac = 0.0f;
    } else if (x >= bins[n - 1]) {
        idx = n - 2;
        frac = 1.0f;
    } else {
        for (idx = 0; idx < n - 1; idx++)
            if (bins[idx + 1] > x)
                break;
        frac = (x - bins[idx]) / (bins[idx + 1] - bins[idx]);
    }
    /* priv::linterp */
    return vals[idx + 1] * frac + vals[idx] * (1.0f - frac);
}

/* interpolate3d: table[row (y)][col (x)] */
static float interp3(const float *table, const float *ybins, int ny, float y, const float *xbins, int nx,
                     float x)
{
    int ri, ci;
    float rf, cf, ll, ul, lr, ur, left, right;

    if (ce_fisnan(y) || y <= ybins[0]) {
        ri = 0;
        rf = 0.0f;
    } else if (y >= ybins[ny - 1]) {
        ri = ny - 2;
        rf = 1.0f;
    } else {
        for (ri = 0; ri < ny - 1; ri++)
            if (ybins[ri + 1] > y)
                break;
        rf = (y - ybins[ri]) / (ybins[ri + 1] - ybins[ri]);
    }
    if (ce_fisnan(x) || x <= xbins[0]) {
        ci = 0;
        cf = 0.0f;
    } else if (x >= xbins[nx - 1]) {
        ci = nx - 2;
        cf = 1.0f;
    } else {
        for (ci = 0; ci < nx - 1; ci++)
            if (xbins[ci + 1] > x)
                break;
        cf = (x - xbins[ci]) / (xbins[ci + 1] - xbins[ci]);
    }
    ll = table[ri * nx + ci];
    ul = table[(ri + 1) * nx + ci];
    lr = table[ri * nx + ci + 1];
    ur = table[(ri + 1) * nx + ci + 1];
    left = ul * rf + ll * (1.0f - rf);
    right = ur * rf + lr * (1.0f - rf);
    return right * cf + left * (1.0f - cf);
}

float ce_fx_interp_clamped(float x1, float y1, float x2, float y2, float x)
{
    float a, b;

    if (x <= x1)
        return y1;
    if (x >= x2)
        return y2;
    a = (y1 - y2) / (x1 - x2);          /* INTERPOLATION_A */
    b = y1 - a * x1;
    return a * x + b;
}

float ce_fx_interp_line(float x1, float y1, float x2, float y2, float x)
{
    float a, b;

    /* rusEFI warns and returns NAN for x1 == x2. cefi: y1 (making a NaN by 0/0 is
       undefined in C89); every caller passes two distinct constants. A NaN argument
       gives NaN by the arithmetic, as in rusEFI. */
    if (!(x1 < x2) && !(x1 > x2))
        return y1;
    a = (y1 - y2) / (x1 - x2);
    if (ce_fisnan(a))
        return a;
    b = y1 - a * x1;
    return a * x + b;
}

float ce_fx_rate_limit(float new_v, float old_v, float incr_per_s, float decr_per_s, float secs)
{
    if (new_v >= old_v)
        return incr_per_s <= 0.0f ? new_v : old_v + ce_fmin(new_v - old_v, incr_per_s * secs);
    return decr_per_s <= 0.0f ? new_v : old_v - ce_fmin(old_v - new_v, decr_per_s * secs);
}

float ce_fx_expf_taylor(float x)
{
    float x_power, sum = 1.0f, fac = 1.0f;
    int i;

    /* rusEFI expf_taylor_impl(x, 4), quirks included: 0.818 below -2, 1 above 0 */
    if (x < -2.0f)
        return 0.818f;
    if (x > 0.0f)
        return 1.0f;
    x = x + 1.0f;
    x_power = x;
    for (i = 1; i <= 4; i++) {
        fac *= (float)i;                 /* rusEFI: int fac; exact as a float here */
        sum += x_power / fac;
        x_power *= x;
    }
    return sum / 2.71828f;
}

/* ================================================================ charge temperature */

/* tuning values held in fixed point, as rusEFI's floats: raw / 10^n is the correctly
   rounded float of the decimal the tuner shows */
static float k1000(p_u16 raw)
{
    return (float)raw / 1000.0f;
}

float ce_fx_tcharge_coef(const ce_cfg *c, float rpm, float tps, float airflow_kgh)
{
    /* rusEFI: rpmMin 500, rpmMax 8000, tpMin 0, tpMax 100 */
    if (c->tchg_mode == CE_TCHG_RPM_TPS) {
        float min_rpm_k = ce_fx_interp_line(0.0f, k1000(c->tchg_k_500_0), 100.0f, k1000(c->tchg_k_500_100), tps);
        float max_rpm_k = ce_fx_interp_line(0.0f, k1000(c->tchg_k_8000_0), 100.0f, k1000(c->tchg_k_8000_100), tps);
        return ce_fx_interp_line(500.0f, min_rpm_k, 8000.0f, max_rpm_k, rpm);
    }
    if (c->tchg_mode == CE_TCHG_AIR)
        return ce_fx_interp_clamped(0.0f, k1000(c->tchg_coef_min), (float)c->tchg_flow_max / 10.0f,
                                    k1000(c->tchg_coef_max), airflow_kgh);
    if (c->tchg_mode == CE_TCHG_TABLE) {
        float bins[8], vals[8];
        int i;
        for (i = 0; i < 8; i++) {
            bins[i] = (float)c->tchg_bins[i];
            vals[i] = (float)c->tchg_vals[i] * 0.01f;   /* uint8 autoscale 0.01, as rusEFI */
        }
        return ce_fx_interp(bins, vals, 8, airflow_kgh);
    }
    /* rusEFI: criticalError on an unknown mode. cefi: mode 0 (off) is the intake air. */
    return 1.0f;
}

float ce_fx_tcharge(const ce_cfg *c, int clt_ok, float clt, int iat_ok, float iat, float rpm, float tps,
                    float airflow_kgh, float *coef)
{
    float air, t;

    *coef = -1.0f;                       /* rusEFI leaves it unchanged; cefi: -1, not computed */
    /* without either valid, 0 C: wrong, but dense, so it will not go lean */
    if (!iat_ok && !clt_ok)
        return 0.0f;
    if (!clt_ok)
        return iat;                      /* the intake air is nearly always the colder */
    air = iat_ok ? iat : 0.0f;           /* no IAT: assume 0 C and interpolate anyway */
    *coef = ce_fx_tcharge_coef(c, rpm, tps, airflow_kgh);
    if (ce_fisnan(*coef))
        return clt;
    /* 0 -> coolant temperature (full heat transfer), 1 -> intake air (none) */
    t = ce_fx_interp_clamped(0.0f, clt, 1.0f, air, *coef);
    if (ce_fisnan(t))
        return clt;
    return t;
}

static p_s32 fx_cyc(const ce_engine *e);

/* the engine's air flow from the air per cylinder, as getTChargeCoefficient:
   airMassForEngine * 3600 / getEngineCycleDuration(rpm), kg/h */
static float airflow_kgh(p_u32 air_ug, int ncyl, p_u32 rpm, p_s32 cyc)
{
    float g, cycle_ms;

    if (rpm == 0u)
        return 0.0f;
    g = (float)air_ug / 1000000.0f * (float)ncyl;
    /* getEngineCycleDuration: one turn on a two-stroke, two on a four-stroke */
    cycle_ms = 360.0f * (1000.0f * 60.0f / 360.0f / (float)rpm) * (cyc == CE_CYCLE ? 2.0f : 1.0f);
    return g * 3600.0f / cycle_ms;
}

void ce_fx_tcharge_update(ce_engine *e, p_u32 dt_ms)
{
    const ce_cfg *c = e->cfg;
    ce_fuelst *f = &e->fx;
    int clt_ok = !(e->status & CE_ST_CLT_FAIL), iat_ok = !(e->status & CE_ST_IAT_FAIL);
    int first_clt, first_iat;
    float t;

    if (c->tchg_mode == CE_TCHG_OFF) {
        /* cefi: no model, the charge is at the intake air temperature (as before) */
        f->tchg_have = 0;
        f->tchg_clt_seen = 0;
        f->tchg_iat_seen = 0;
        f->tchg = (float)e->iat10 / 10.0f;
        f->tchg10 = e->iat10;
        return;
    }
    first_clt = !f->tchg_clt_seen && clt_ok;
    first_iat = !f->tchg_iat_seen && iat_ok;
    t = ce_fx_tcharge(c, clt_ok, (float)e->clt10 / 10.0f, iat_ok, (float)e->iat10 / 10.0f, (float)e->rpm,
                      (float)e->tps10 / 10.0f, airflow_kgh(e->air_ug, c->cylinders ? c->cylinders : 4, e->rpm, fx_cyc(e)),
                      &f->tchg_coef);
    if (!ce_fisnan(t)) {
        /* the first value, and each sensor's first valid reading, bypass the limiter */
        f->tchg = (!f->tchg_have || first_clt || first_iat)
            ? t
            : ce_fx_rate_limit(t, f->tchg, (float)c->tchg_incr / 10.0f, (float)c->tchg_decr / 10.0f,
                               (float)dt_ms / 1000.0f);
        f->tchg_have = 1;
        f->tchg_clt_seen |= first_clt;
        f->tchg_iat_seen |= first_iat;
    }
    f->tchg10 = ce_f2i_round(f->tchg * 10.0f);
}

/* ================================================================ IAT fuel correction */

p_s32 ce_fx_iat_corr(ce_engine *e)
{
    const ce_cfg *c = e->cfg;

    /* getIatFuelCorrection: 1 with a failed sensor. cefi: the curve is in 0.1 % (1000 =
       1.0) and interpolated as cefi's other curves (integer, ce_interp1). */
    if (!c->iat_fuel_on || (e->status & CE_ST_IAT_FAIL))
        e->fx.iat_corr10 = 1000;
    else
        e->fx.iat_corr10 = ce_clamp(ce_interp1(c->iat_fuel_bins, c->iat_fuel, 8, e->iat10), 0L, 5000L);
    return e->fx.iat_corr10;
}

/* ================================================================ barometric correction */

float ce_fx_baro_corr(const float *table, const float *kpa_bins, const float *rpm_bins, float kpa, float rpm)
{
    float corr = interp3(table, kpa_bins, 4, kpa, rpm_bins, 4, rpm);

    if (ce_fisnan(corr) || corr < 0.01f)
        return 1.0f;                     /* rusEFI: a warning, and no correction */
    return corr;
}

p_s32 ce_fx_baro(ce_engine *e)
{
    const ce_cfg *c = e->cfg;
    float kb[4], rb[4], t[16];
    int i;

    /* getBaroCorrection. cefi: rusEFI applies it only with a barometric pressure
       sensor; cefi has none and uses its barometer, the MAP reading with the engine
       stopped (1 atm until one is taken). */
    if (!c->baro_corr_on) {
        e->fx.baro_corr10 = 1000;
        return 1000;
    }
    for (i = 0; i < 4; i++) {
        kb[i] = (float)c->baro_corr_kpa[i];
        rb[i] = (float)c->baro_corr_rpm[i] * 50.0f;
    }
    for (i = 0; i < 16; i++)
        t[i] = (float)c->baro_corr[i] / 1000.0f;
    e->fx.baro_corr10 = ce_f2i_round(ce_fx_baro_corr(t, kb, rb, (float)e->baro10 / 10.0f, (float)e->rpm) * 1000.0f);
    return e->fx.baro_corr10;
}

/* ================================================================ idle VE */

/* cefi's idle phase, the counterpart of IdleController::determinePhase() == Idling:
   running, past the after-start taper, throttle at most idle_tps (rusEFI's
   idlePidDeactivationTpsThreshold), below the idle target + idle_window (cefi's
   coasting boundary). cefi has no maximum-idle-speed (VSS) condition. */
static int idling(const ce_engine *e)
{
    const ce_cfg *c = e->cfg;

    if (e->rpm == 0u || e->next.cranking || e->run_ms == 0u)
        return 0;
    if (ce_time_age(e->ms, e->run_ms) < (p_u32)c->idle_taper)
        return 0;
    return e->tps10 <= (p_s32)c->idle_tps && (p_s32)e->rpm < e->idle_tgt + (p_s32)c->idle_window;
}

p_s32 ce_fx_idle_ve(ce_engine *e, p_s32 ve10, p_s32 load)
{
    const ce_cfg *c = e->cfg;
    float rb[4], lb[4], t[16], idle_ve, thr, ve;
    int i;

    if (!c->ve_idle_on || (e->status & CE_ST_TPS_FAIL) || !idling(e))
        return ve10;
    for (i = 0; i < 4; i++) {
        rb[i] = (float)c->ve_idle_rpm[i] * 10.0f;
        lb[i] = (float)c->ve_idle_load[i];
    }
    for (i = 0; i < 16; i++)
        t[i] = (float)c->ve_idle[i] / 10.0f;
    /* cefi: the load is cefi's fuel load (MAP, or TPS for alpha-N); rusEFI's
       idleVeOverrideMode is not carried */
    idle_ve = interp3(t, lb, 4, (float)load / 10.0f, rb, 4, (float)e->rpm);
    /* 0 TPS .. half the idle threshold: the idle table; the threshold: the main one */
    thr = (float)c->idle_tps / 10.0f;
    ve = ce_fx_interp_clamped(thr / 2.0f, idle_ve, thr, (float)ve10 / 10.0f, (float)e->tps10 / 10.0f);
    return ce_f2i_round(ve * 10.0f);
}

/* ================================================================ WOT enrichment */

p_s32 ce_fx_wot_lambda(ce_engine *e, p_s32 lam1000, p_s32 stoich100)
{
    const ce_cfg *c = e->cfg;
    ce_fuelst *f = &e->fx;
    float bins[8], vals[8], stoich, afr, adj;
    int i;

    /* WotEnrichment::onSlowCallback, with the engine state machine's WOT state:
       running (not stopped, not cranking) and the throttle above smWotTpsThreshold.
       cefi: wot_tps is that threshold; no separate state-machine enable. */
    if (!c->wot_on || e->rpm == 0u || e->next.cranking || (e->status & CE_ST_TPS_FAIL) ||
        !(e->tps10 > (p_s32)c->wot_tps)) {
        f->wot_active = 0;
        f->wot_time = 0.0f;
        f->wot_afr = 0.0f;
        return lam1000;
    }
    if (!f->wot_active)
        f->wot_start_ms = e->ms;         /* from the first WOT sample */
    f->wot_time = ce_fclamp((float)ce_time_since(e->ms, f->wot_start_ms) / 1000.0f, 0.0f, 30.0f);
    for (i = 0; i < 8; i++) {
        bins[i] = (float)c->wot_time[i] / 10.0f;
        vals[i] = (float)c->wot_afr[i] / 100.0f;
    }
    f->wot_afr = ce_fx_interp(bins, vals, 8, f->wot_time);
    f->wot_active = 1;

    /* FuelComputerBase::getCycleFuel: the adder goes on the AFR, after the stoichiometric
       conversion; a non-positive result keeps the base target */
    stoich = (float)stoich100 / 100.0f;
    afr = stoich * ((float)lam1000 / 1000.0f);
    adj = afr + f->wot_afr;
    if (ce_fisfinite(adj) && adj > 0.0f)
        return ce_f2i_round(adj / stoich * 1000.0f);
    return lam1000;
}

/* ================================================================ wall wetting */

void ce_fx_wall_reset(ce_wall *w)
{
    w->film = 0.0f;
}

float ce_fx_wall_adjust(ce_wall *w, int enable, float alpha, float beta, float desired)
{
    float m_cmd;

    /* SAE 810494 (Aquino), SAE 1999-01-0553 (Maloney): alpha is the share of the film
       that stays on the wall per cycle, beta the share of the injected fuel that lands
       on it */
    if (ce_fisnan(desired) || !enable)
        return desired;
    m_cmd = (desired - (1.0f - alpha) * w->film) / (1.0f - beta);
    if (m_cmd <= 0.0f)
        m_cmd = 0.0f;                    /* cannot inject a negative amount */
    w->film = alpha * w->film + beta * m_cmd;
    w->corr = m_cmd - desired;
    return m_cmd;
}

/* the complex model's tables as floats: clt bins (0.1 C), map bins (kPa), U08 values / 100 */
static void ww_tables(const ce_cfg *c, float *cb, float *mb, const p_u8 *cv, const p_u8 *mv, float *cvf,
                      float *mvf)
{
    int i;
    for (i = 0; i < 8; i++) {
        cb[i] = (float)c->ww_clt_bins[i] / 10.0f;
        mb[i] = (float)c->ww_map_bins[i];
        cvf[i] = (float)cv[i] * 0.01f;   /* uint8 autoscale 0.01, as rusEFI */
        mvf[i] = (float)mv[i] * 0.01f;
    }
}

float ce_fx_wall_tau(const ce_cfg *c, int clt_ok, float clt, int map_ok, float map)
{
    float cb[8], mb[8], cv[8], mv[8], tau;

    /* default to normal operating temperature with a failed CLT */
    if (!clt_ok)
        clt = 90.0f;
    if (!c->ww_complex)
        return (float)c->ww_tau / 100.0f;
    ww_tables(c, cb, mb, c->ww_tau_clt, c->ww_tau_map, cv, mv);
    tau = ce_fx_interp(cb, cv, 8, clt);
    /* cefi always has a MAP input; a failed one reads 60 kPa here, as rusEFI */
    tau *= ce_fx_interp(mb, mv, 8, map_ok ? map : 60.0f);
    /* cefi: no flex-fuel transient multiplier (flexWwTauMult) */
    return tau;
}

float ce_fx_wall_beta(const ce_cfg *c, int clt_ok, float clt, int map_ok, float map)
{
    float cb[8], mb[8], cv[8], mv[8], beta;

    if (!clt_ok)
        clt = 90.0f;
    if (!c->ww_complex) {
        beta = (float)c->ww_beta / 100.0f;
    } else {
        ww_tables(c, cb, mb, c->ww_beta_clt, c->ww_beta_map, cv, mv);
        beta = ce_fx_interp(cb, cv, 8, clt);
        beta *= ce_fx_interp(mb, mv, 8, map_ok ? map : 60.0f);
    }
    /* you can't have more than 100 % of the fuel hit the wall */
    return ce_fclamp(beta, 0.0f, 1.0f);
}

int ce_fx_wall_params(const ce_cfg *c, int cranking, float rpm, int clt_ok, float clt, int map_ok, float map,
                      float *alpha, float *beta)
{
    float tau, b, a;

    if (cranking)
        return 0;                        /* rusEFI: no wall wetting while cranking */
    tau = ce_fx_wall_tau(c, clt_ok, clt, map_ok, map);
    b = ce_fx_wall_beta(c, clt_ok, clt, map_ok, map);
    /* a tiny tau or beta divides by almost zero: you meant to turn it off */
    if (tau < 0.01f || b < 0.01f)
        return 0;
    if (rpm < 100.0f)
        return 0;
    a = ce_fx_expf_taylor(-120.0f / (rpm * tau));
    /* beta above alpha is underdamped (only at very low speeds): limit it */
    if (b > a)
        b = a;
    *alpha = a;
    *beta = b;
    return 1;
}

/* injector flow at the reference pressure: cc/min x g/L / 60000 = g/s (= ug/us) */
static float flow_gs(const ce_cfg *c)
{
    return (float)c->inj_flow * (float)c->fuel_density / 60000.0f;
}

/* the engine cycle in use, cdeg (CE_CYCLE, or one turn on a two-stroke rusEFI shape) */
static p_s32 fx_cyc(const ce_engine *e)
{
    return e->trig.type == CE_TRIG_RUSEFI && e->trig.rf.ok ? e->trig.rf.cyc : CE_CYCLE;
}

float ce_fx_flow(const ce_cfg *c)
{
    return flow_gs(c);
}

p_s32 ce_fx_wall(ce_engine *e, p_s32 fuel_us)
{
    const ce_cfg *c = e->cfg;
    ce_fuelst *f = &e->fx;
    float fl = flow_gs(c), desired, cmd;

    /* WallFuelController::onFastCallback */
    /* rusEFI wall_fuel.cpp hardcodes -120 / (rpm * tau) and the rpm < 100 gate for every
       operation mode, two-stroke included: kept, the real rpm is passed unchanged */
    f->ww_on = ce_fx_wall_params(c, e->next.cranking, (float)e->rpm, !(e->status & CE_ST_CLT_FAIL),
                                 (float)e->clt10 / 10.0f, !(e->status & CE_ST_MAP_FAIL),
                                 (float)e->map10 / 10.0f, &f->ww_alpha, &f->ww_beta);
    desired = (float)fuel_us * fl / 1000000.0f;          /* us at the reference flow -> g */
    f->ww_desired_g = desired;
    f->ww_cmd_g = desired;
    if (!f->ww_on)
        return fuel_us;                  /* untouched: no rounding */
    /* WallFuel::adjust as it would run for an injection now. cefi: the film is advanced
       once per engine cycle by ce_fx_cycle(), here the mass is only computed. */
    cmd = (desired - (1.0f - f->ww_alpha) * f->wall.film) / (1.0f - f->ww_beta);
    if (cmd <= 0.0f)
        cmd = 0.0f;
    f->ww_cmd_g = cmd;
    return ce_f2i_round(cmd * 1000000.0f / fl);
}

/* ================================================================ injector non-linearity */

float ce_fx_inj_poly(const float *coef, float below_ms, float base_ms)
{
    float xi = 1.0f, adder = 0.0f;
    int i;

    if (base_ms > below_ms)
        return base_ms;                  /* large pulse: no correction */
    for (i = 0; i < 8; i++) {
        adder += coef[i] * xi;
        xi *= base_ms;
    }
    return base_ms + adder;
}

float ce_fx_inj_ford(float mass_g, float flow_gs_, float small_flow_gs, float bp_g)
{
    /* InjectorModelBase::prepare: the offset that joins the two slopes */
    float offset = 1000.0f * ((bp_g / flow_gs_) - (bp_g / small_flow_gs));

    if (mass_g < bp_g)
        return (mass_g / small_flow_gs * 1000.0f) + offset;
    return mass_g / flow_gs_ * 1000.0f;
}

p_u32 ce_fx_pulse(ce_engine *e, p_u32 base_us)
{
    const ce_cfg *c = e->cfg;
    float ms = (float)base_us / 1000.0f, r = 1.0f;

    /* getInjectionDuration: no mass, no pulse (and no correction) */
    if (c->inj_nl_mode == CE_INJNL_NONE || base_us == 0u)
        return base_us;
    if (c->inj_nl_mode == CE_INJNL_POLY) {
        float k[8];
        p_s16 poly[8];
        int i;
        poly[0] = c->inj_poly0;
        poly[1] = c->inj_poly1;
        poly[2] = c->inj_poly2;
        poly[3] = c->inj_poly3;
        poly[4] = c->inj_poly4;
        poly[5] = c->inj_poly5;
        poly[6] = c->inj_poly6;
        poly[7] = c->inj_poly7;
        for (i = 0; i < 8; i++)
            k[i] = (float)poly[i] / 10000.0f;
        ms = ce_fx_inj_poly(k, (float)c->inj_nl_below / 1000.0f, ms);
    } else if (c->inj_nl_mode == CE_INJNL_FORD && c->inj_ford_slope > 0u) {
        /* getInjectorFlowRatio for cefi's fixed rail compensation (fps_comp) */
        if (c->fps_comp && c->fps_ref > 0u) {
            p_s32 dp = ce_clamp((p_s32)c->fps_rail + e->baro10 - e->map10, 500L, 10000L);
            r = ce_fsqrt((float)dp / (float)c->fps_ref);
        }
        /* cefi: the mass is recovered from the duration (getFuelMassForDuration) */
        ms = ce_fx_inj_ford(ms * (r * flow_gs(c)) * 0.001f, r * flow_gs(c),
                            r * ((float)c->inj_ford_slope / 1000.0f), 0.001f * ((float)c->inj_ford_bp / 1000.0f));
    }
    /* rusEFI skips a negative pulse; cefi gives it 0 (the dead time is then not sent
       either: no pulse) */
    return ce_f2u(ms * 1000.0f + 0.5f);
}

/* ================================================================ cranking TPS multiplier */

p_s32 ce_fx_crank_tps(ce_engine *e, p_s32 crank_us)
{
    const ce_cfg *c = e->cfg;
    float bins[8], vals[8], k;
    int i;

    /* getCrankingFuel3: tpsCoefficient; 1 with a failed TPS */
    if (!c->crank_tps_on || (e->status & CE_ST_TPS_FAIL))
        return crank_us;
    for (i = 0; i < 8; i++) {
        bins[i] = (float)c->crank_tps_bins[i] / 10.0f;
        vals[i] = (float)c->crank_tps[i] / 100.0f;
    }
    k = ce_fx_interp(bins, vals, 8, (float)e->tps10 / 10.0f);
    return ce_f2i_round((float)crank_us * k);
}

/* ================================================================ trip computer */

void ce_fx_trip_reset(ce_trip *t)
{
    t->grams = 0;
    t->grams_rem = 0.0f;
    t->rate = 0.0f;
    t->meters = 0;
    t->meters_rem = 0.0f;
    t->ign_s = 0;
    t->run_s = 0;
    t->ms_acc = 0;
}

void ce_fx_trip_fuel(ce_trip *t, float grams)
{
    t->grams_rem += grams;
    /* rusEFI: firmwareError above 1000 g at once (a broken fuel calculation). cefi:
       never that much per call (one engine cycle); the excess is dropped. */
    if (t->grams_rem > 1000.0f) {
        t->grams_rem = 0.0f;
        return;
    }
    while (t->grams_rem >= 1.0f) {
        t->grams_rem -= 1.0f;
        t->grams++;
    }
}

void ce_fx_trip_tick(ce_trip *t, p_u32 dt_ms, float kmh, int running)
{
    /* rusEFI: every SLOW_CALLBACK_PERIOD_MS; cefi: every main loop, for its dt */
    t->meters_rem += kmh / 3.6f * ((float)dt_ms / 1000.0f);
    while (t->meters_rem > 1.0f) {
        t->meters++;
        t->meters_rem -= 1.0f;
    }
    t->ms_acc += dt_ms;
    while (t->ms_acc >= 1000u) {
        t->ms_acc -= 1000u;
        t->ign_s++;
        if (running)
            t->run_s++;
    }
}

/* ================================================================ once per engine cycle */

void ce_fx_cycle(ce_engine *e, p_u32 dt_ms, int fuel_cut, int dfco)
{
    const ce_cfg *c = e->cfg;
    ce_fuelst *f = &e->fx;
    int ncyl = c->cylinders ? c->cylinders : 4, n;
    int two = fx_cyc(e) != CE_CYCLE;     /* two-stroke: a cycle is one turn */
    p_u32 cyc_ms = two ? 60000u : 120000u;
    float per_cyl;

    if (e->key_on)
        ce_fx_trip_tick(&f->trip, dt_ms, (float)e->speed10 / 10.0f, e->rpm > 0u && !e->next.cranking);
    if (e->rpm == 0u) {
        /* engine stopped: resetAccel() clears the film */
        ce_fx_wall_reset(&f->wall);
        f->cyc_acc = 0;
        f->trip.rate = 0.0f;
        f->cycle_g = 0.0f;
        return;
    }
    /* cefi: rusEFI runs these at every injection event (in the trigger interrupt);
       cefi advances them once per engine cycle, counted here from the rpm. */
    if (dt_ms > 1000u)
        dt_ms = 1000u;
    f->cyc_acc += e->rpm * dt_ms;
    n = 0;
    while (f->cyc_acc >= cyc_ms) {
        f->cyc_acc -= cyc_ms;
        n++;
    }
    if (e->next.cranking) {
        /* cefi cranks in batch: the cranking pulse twice per cycle (once on a two-stroke); mass at the
           reference flow */
        per_cyl = (two ? 1.0f : 2.0f) * (float)f->crank_us * flow_gs(c) / 1000000.0f;
    } else if (dfco) {
        per_cyl = 0.0f;                  /* rusEFI: the decel cut injects zero mass */
    } else {
        per_cyl = f->ww_cmd_g;
    }
    f->cycle_g = fuel_cut && !dfco ? 0.0f : per_cyl * (float)ncyl;
    /* the fuel rate (rusEFI: grams of the last event / time since the one before) */
    f->trip.rate = f->cycle_g * (float)e->rpm / (two ? 60.0f : 120.0f);
    for (; n > 0; n--) {
        if (fuel_cut && !dfco)
            continue;                    /* limp cuts: no injection event at all */
        if (!e->next.cranking) {
            (void)ce_fx_wall_adjust(&f->wall, f->ww_on, f->ww_alpha, f->ww_beta,
                                    dfco ? 0.0f : f->ww_desired_g);
            if (dfco)
                ce_cyl_dfco(e);          /* the films of ce_cyl.h (injections are cut) */
        }
        ce_fx_trip_fuel(&f->trip, f->cycle_g);
    }
}

void ce_fx_init(ce_fuelst *f)
{
    f->tchg = 0.0f;
    f->tchg_coef = 0.0f;
    f->tchg_have = 0;
    f->tchg_clt_seen = 0;
    f->tchg_iat_seen = 0;
    f->tchg10 = 0;
    f->iat_corr10 = 1000;
    f->baro_corr10 = 1000;
    ce_fx_wall_reset(&f->wall);
    f->wall.corr = 0.0f;
    f->ww_on = 0;
    f->ww_alpha = 0.0f;
    f->ww_beta = 0.0f;
    f->ww_cmd_g = 0.0f;
    f->ww_desired_g = 0.0f;
    f->crank_us = 0;
    f->cyc_acc = 0;
    f->wot_active = 0;
    f->wot_start_ms = 0;
    f->wot_time = 0.0f;
    f->wot_afr = 0.0f;
    ce_fx_trip_reset(&f->trip);
    f->cycle_g = 0.0f;
}
