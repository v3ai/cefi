/* ce_knockc.c - knock control (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3, from
 * controllers/engine_cycle/knock_controller.cpp, knock_logic.h,
 * controllers/modules/burst_knock/burst_knock.cpp, the PeakDetect template and the
 * knock defaults (default_base_engine.cpp, engine_configuration.cpp). What it is and
 * where it differs from rusEFI: ce_knockc.h. Comments marked "rusEFI:" name the C++
 * they stand for. */
#include <string.h>
#include "ce_knockc.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

/* ------------------------------------------------------------ defaults and the tune */

/* rusEFI: a float stored in a scaled_channel<T, mul, div>: roundf(val * mul / div);
   in the range of the byte */
static p_u8 u8_scaled(float v)
{
    p_s32 r = ce_f2i_round(v);

    return (p_u8)(r < 0 ? 0 : (r > 255 ? 255 : r));
}

static p_s8 s8_scaled(float v)
{
    p_s32 r = ce_f2i_round(v);

    return (p_s8)(r < -128 ? -128 : (r > 127 ? 127 : r));
}

/* rusEFI: setRpmBin(array, size, 800, 7000): the first cell is idle - 150, then a round
   step, the last the top; as the integer type it is stored in (truncated) */
static float rpm_bin(int i, int size)
{
    float step_f;
    p_s32 step;

    /* efiRound(x, 50): roundf(x / 50) * 50 */
    step_f = (float)ce_f2i_round(((7000.0f - 800.0f) / (float)(size - 2)) / 50.0f) * 50.0f;
    step = ce_f2i(step_f) - 150;
    if (i == 0)
        return 650.0f;
    if (i == size - 1)
        return 7000.0f;
    return 800.0f + (float)(step * (i - 1));
}

void ce_knock_tune_defaults(ce_knock_tune *t)
{
    int i, j, c;

    memset(t, 0, sizeof(*t));
    t->retard_aggression = u8_scaled(20.0f * 10.0f);
    t->retard_reapply_rate = u8_scaled(3.0f * 10.0f);
    t->fuel_trim = 0u;
    t->suppress_min_tps = 10u;
    for (i = 0; i < CE_KNOCK_NOISE; i++) {
        /* a plain uint16: the float is truncated */
        t->noise_rpm_bins[i] = (p_u16)ce_f2u(rpm_bin(i, CE_KNOCK_NOISE));
        t->base_noise[i] = s8_scaled(-20.0f * 2.0f);        /* setDefaultEngineNoiseTable */
    }
    for (i = 0; i < CE_KNOCK_TABLE; i++) {
        /* setLinearCurve(bins, 0, 100, 1) is 0, 20, ..., 100 */
        t->gain_load_bins[i] = u8_scaled((float)(20 * i) / 10.0f);
        t->max_retard_load_bins[i] = (p_u8)(20 * i);
        /* setRpmTableBin: scaled by 1/100, rounded */
        t->gain_rpm_bins[i] = u8_scaled(rpm_bin(i, CE_KNOCK_TABLE) / 100.0f);
        t->max_retard_rpm_bins[i] = u8_scaled(rpm_bin(i, CE_KNOCK_TABLE) / 100.0f);
        for (j = 0; j < CE_KNOCK_TABLE; j++) {
            t->max_retard[i][j] = u8_scaled(2.0f * 4.0f);   /* setTable(maxKnockRetardTable, 2) */
            for (c = 0; c < CE_KNOCK_MAX_CYL; c++)
                t->gains[c][i][j] = 0;
        }
    }
}

void ce_knockc_cfg_load(ce_knockc_cfg *c, const ce_knock_tune *t)
{
    int i, j, k;

    /* rusEFI: scaled_channel<T, mul, div> reads as raw * (float(div) / mul) */
    c->retard_aggression = (float)t->retard_aggression * (1.0f / 10.0f);
    c->retard_reapply_rate = (float)t->retard_reapply_rate * (1.0f / 10.0f);
    c->fuel_trim_aggression = (float)t->fuel_trim_aggression * (1.0f / 10.0f);
    c->fuel_trim_reapply_rate = (float)t->fuel_trim_reapply_rate * (1.0f / 10.0f);
    c->fuel_trim = (float)t->fuel_trim;
    c->suppress_min_tps = (float)t->suppress_min_tps;
    for (i = 0; i < CE_KNOCK_MAX_CYL; i++)
        c->bank[i] = (p_u8)((t->bank_mask >> i) & 1u);
    for (i = 0; i < CE_KNOCK_NOISE; i++) {
        c->noise_rpm_bins[i] = (float)t->noise_rpm_bins[i];
        c->base_noise[i] = (float)t->base_noise[i] * (1.0f / 2.0f);
    }
    for (i = 0; i < CE_KNOCK_TABLE; i++) {
        c->gain_load_bins[i] = (float)t->gain_load_bins[i] * (10.0f / 1.0f);
        c->gain_rpm_bins[i] = (float)t->gain_rpm_bins[i] * (100.0f / 1.0f);
        c->max_retard_load_bins[i] = (float)t->max_retard_load_bins[i];
        c->max_retard_rpm_bins[i] = (float)t->max_retard_rpm_bins[i] * (100.0f / 1.0f);
        for (j = 0; j < CE_KNOCK_TABLE; j++) {
            c->max_retard[i][j] = (float)t->max_retard[i][j] * (1.0f / 4.0f);
            for (k = 0; k < CE_KNOCK_MAX_CYL; k++)
                c->gains[k][i][j] = (float)t->gains[k][i][j];
        }
    }
}

void ce_knockc_cfg_defaults(ce_knockc_cfg *c, int cylinders)
{
    ce_knock_tune t;

    memset(c, 0, sizeof(*c));
    ce_knock_tune_defaults(&t);
    ce_knockc_cfg_load(c, &t);
    c->cylinders = cylinders > CE_KNOCK_MAX_CYL ? CE_KNOCK_MAX_CYL : cylinders;
    /* engine_configuration.cpp: setDefaultEngineNoiseTable */
    c->detection_window_start = 15.0f + 5.0f;
    c->sampling_duration = 45.0f;
}

/* ------------------------------------------------------------ interpolation */

/* priv::getBin and linterp, as ce_fx_interp; the table is [row (y)][col (x)] */
static float interp3(const float *table, const float *ybins, int ny, float y,
                     const float *xbins, int nx, float x)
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

/* ------------------------------------------------------------ controller */

/* rusEFI: PeakDetect::detect */
static float peak_detect(ce_knock_peak *p, float value, p_u64 now_us)
{
    /* a timeout, or a higher value, takes the new peak (rusEFI starts from the least
       float and the earliest time: the first value always is one) */
    if (!p->have || now_us > p->last_us + CE_KNOCK_PEAK_US || value > p->peak) {
        p->peak = value;
        p->last_us = now_us;
        p->have = P_TRUE;
    }
    return p->peak;
}

float ce_knockc_threshold(const ce_knockc *k, const ce_knockc_in *in)
{
    return ce_fx_interp(k->cfg.noise_rpm_bins, k->cfg.base_noise, CE_KNOCK_NOISE, in->rpm);
}

float ce_knockc_max_retard(const ce_knockc *k, const ce_knockc_in *in)
{
    return interp3(&k->cfg.max_retard[0][0], k->cfg.max_retard_load_bins, CE_KNOCK_TABLE, in->load,
                   k->cfg.max_retard_rpm_bins, CE_KNOCK_TABLE, in->rpm);
}

void ce_knockc_init(ce_knockc *k, const ce_knockc_cfg *cfg)
{
    memset(k, 0, sizeof(*k));
    if (cfg != 0)
        k->cfg = *cfg;
    /* start with a threshold higher than any possible knock, to avoid recording
       spurious knocks */
    k->threshold = 100.0f;
    k->get_threshold = ce_knockc_threshold;
    k->get_max_retard = ce_knockc_max_retard;
}

int ce_knockc_bank(const ce_knockc_cfg *c, int cyl)
{
    /* rusEFI: a switch over the twelve bits; 0 for a cylinder beyond 12 */
    if (cyl < 0 || cyl >= CE_KNOCK_MAX_CYL)
        return 0;
    return c->bank[cyl] ? 1 : 0;
}

static float clamp_f(float lo, float v, float hi)
{
    /* rusEFI: clampF(min, value, max): NaN gives min */
    if (ce_fisnan(v))
        return lo;
    return v < lo ? lo : (v > hi ? hi : v);
}

p_bool ce_knockc_sensed(ce_knockc *k, int cyl, float dbv, p_u64 last_knock_us, float base_timing)
{
    p_bool is_knock;
    float cyl_peak, dist_to_min, retard_fraction, retard_amount, trim_fraction, trim_percent,
          trim_amount_percent, trim_amount, new_retard, new_trim;
    p_s32 r;

    if (cyl < 0 || cyl >= CE_KNOCK_MAX_CYL)
        return P_FALSE;
    /* the user's gain for this cylinder */
    dbv += (float)k->gain[cyl];
    is_knock = dbv > k->threshold;

    /* per-cylinder peak detector, and the all-cylinder one */
    cyl_peak = peak_detect(&k->peak_cyl[cyl], dbv, last_knock_us);
    r = ce_f2i_round(cyl_peak);
    k->cyl[cyl] = (p_s8)(r < -128 ? -128 : (r > 127 ? 127 : r));
    k->level = peak_detect(&k->peak_all, dbv, last_knock_us);

    if (is_knock) {
        k->count++;
        k->last_knock_us = last_knock_us;      /* cefi: see the header (m_lastKnockTimer) */
        k->knocked = P_TRUE;

        /* The distance from the current timing to the most it may be retarded (-20 deg
           is rusEFI's "TODO: 20 configurable?"), a share of it by aggression, added to
           the total and clamped to the maximum: even a high aggression never retards
           beyond the maximum. */
        dist_to_min = base_timing - (-20.0f);
        retard_fraction = k->cfg.retard_aggression * 0.01f;          /* percent to ratio */
        retard_amount = dist_to_min * retard_fraction;

        /* the fuel trim: clamped to the configured or the hard-wired 30%, times the
           aggression, as a ratio; the multiplier clamped again */
        trim_fraction = k->cfg.fuel_trim_aggression * 0.01f;
        trim_percent = clamp_f(0.0f, k->cfg.fuel_trim, CE_KNOCK_MAX_TRIM * 100.0f);
        trim_amount_percent = trim_percent * trim_fraction;
        trim_amount = trim_amount_percent / 100.0f;

        new_retard = k->retard + retard_amount;
        k->retard = clamp_f(0.0f, new_retard, k->max_retard);
        new_trim = k->fuel_trim_mult + trim_amount;
        k->fuel_trim_mult = clamp_f(0.0f, new_trim, CE_KNOCK_MAX_TRIM);
    }
    return is_knock;
}

float ce_knockc_retard(const ce_knockc *k)
{
    return k->retard;
}

p_u32 ce_knockc_count(const ce_knockc *k)
{
    return k->count;
}

float ce_knockc_fuel_mult(const ce_knockc *k)
{
    return 1.0f + k->fuel_trim_mult;
}

void ce_knockc_fast(ce_knockc *k, const ce_knockc_in *in)
{
    const float period_s = CE_KNOCK_FAST_MS / 1000.0f;
    float apply_retard = k->cfg.retard_reapply_rate * period_s;
    float apply_fuel = k->cfg.fuel_trim_reapply_rate * 0.01f * period_s;
    float new_retard, new_trim;
    int i;

    /* knock suppression is off at a low throttle position (deceleration): no retard,
       no trim; the thresholds and gains stay as they were */
    if (in->tps < k->cfg.suppress_min_tps) {
        k->retard = 0.0f;
        k->fuel_trim_mult = 0.0f;
        return;
    }

    /* reduce the retard and the trim at the requested rates, but never below zero */
    new_retard = k->retard - apply_retard;
    k->retard = new_retard < 0.0f ? 0.0f : new_retard;
    new_trim = k->fuel_trim_mult - apply_fuel;
    k->fuel_trim_mult = new_trim < 0.0f ? 0.0f : new_trim;

    /* rusEFI: !m_lastKnockTimer.hasElapsedSec(0.5f) */
    k->has_knock_recently = k->knocked && !(in->now_us >= k->last_knock_us &&
                                            (in->now_us - k->last_knock_us) > 500000u);
    k->has_retard_now = k->retard > 0.0f;

    k->threshold = k->get_threshold(k, in);
    k->max_retard = k->get_max_retard(k, in);

    for (i = 0; i < k->cfg.cylinders && i < CE_KNOCK_MAX_CYL; i++) {
        p_s32 g = ce_f2i(interp3(&k->cfg.gains[i][0][0], k->cfg.gain_load_bins, CE_KNOCK_TABLE, in->load,
                                 k->cfg.gain_rpm_bins, CE_KNOCK_TABLE, in->rpm));

        /* rusEFI: static_cast<int8_t>(float): out of range is undefined there */
        k->gain[i] = (p_s8)(g < -128 ? -128 : (g > 127 ? 127 : g));
    }
}

int ce_knockc_sampling(const ce_knockc_cfg *c, int cyl, float one_degree_us, float *seconds)
{
    /* the sampling angle in time: one degree's time times the window, in seconds */
    *seconds = one_degree_us * c->sampling_duration / 1000000.0f;
    return ce_knockc_bank(c, cyl);
}

/* ------------------------------------------------------------ burst knock */

void ce_burst_cfg_defaults(ce_burst_cfg *c)
{
    int i, j;

    memset(c, 0, sizeof(*c));
    c->enabled = P_FALSE;
    c->decay_time = 1.0f;
    for (i = 0; i < CE_BURST_RPM; i++)
        c->rpm_bins[i] = 800.0f + 800.0f * (float)i;       /* setLinearCurve(bins, 800, 6400) */
    for (i = 0; i < CE_BURST_TPS_RATE; i++) {
        c->tps_rate_bins[i] = 150.0f * (float)i;           /* setLinearCurve(bins, 0, 1050) */
        for (j = 0; j < CE_BURST_RPM; j++)
            c->retard[i][j] = 0.0f;
    }
}

void ce_burst_init(ce_burst *b, const ce_burst_cfg *cfg)
{
    memset(b, 0, sizeof(*b));
    if (cfg != 0)
        b->cfg = *cfg;
}

/* rusEFI: Timer::getElapsedSeconds: 1 / US_PER_SECOND * the elapsed us, in float */
static float elapsed_s(const ce_burst *b, p_u64 now_us)
{
    p_u64 d = now_us >= b->decay_us ? now_us - b->decay_us : 0u;

    if (d > 4294967295UL)
        d = 4294967295UL;
    return (1.0f / 1000000.0f) * (float)(p_u32)d;
}

void ce_burst_slow(ce_burst *b, const ce_burst_in *in)
{
    float lookback, retard, decay, elapsed;

    if (!b->cfg.enabled) {
        b->active = P_FALSE;
        b->retard = 0.0f;
        b->tps_rate = 0.0f;
        b->latched = 0.0f;
        return;
    }

    /* the throttle enrichment gives the largest adjacent TPS jump in its lookback: a
       rate by the configured lookback, not the instantaneous derivative */
    lookback = in->lookback < 0.001f ? 0.001f : in->lookback;
    b->tps_rate = in->delta_tps / lookback;

    if (in->above_threshold) {
        retard = interp3(&b->cfg.retard[0][0], b->cfg.tps_rate_bins, CE_BURST_TPS_RATE, b->tps_rate,
                         b->cfg.rpm_bins, CE_BURST_RPM, in->rpm);
        /* retard only: a negative cell never advances the timing */
        b->latched = retard < 0.0f ? 0.0f : retard;
        b->retard = b->latched;
        b->active = b->latched > 0.0f;
        b->decay_us = in->now_us;                  /* the decay timer starts again */
        b->decay_set = P_TRUE;
    } else if (b->active) {
        /* decay from the last table value and the last sample above the threshold */
        decay = b->cfg.decay_time;
        elapsed = b->decay_set ? elapsed_s(b, in->now_us) : 4294967.0f;
        if (decay <= 0.0f || elapsed >= decay) {
            b->active = P_FALSE;
            b->retard = 0.0f;
            b->latched = 0.0f;
        } else {
            b->retard = b->latched * (1.0f - elapsed / decay);
        }
    } else {
        b->retard = 0.0f;
    }
}

float ce_burst_retard(const ce_burst *b)
{
    return b->active ? b->retard : 0.0f;
}
