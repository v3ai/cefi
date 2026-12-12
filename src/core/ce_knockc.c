/* ce_knockc.c - knock control (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3, from
 * controllers/engine_cycle/knock_controller.cpp, knock_logic.h,
 * controllers/modules/burst_knock/burst_knock.cpp and the PeakDetect template. What it is and
 * where it differs from rusEFI: ce_knockc.h. The settings are the tune's (ce_p2_knock.h,
 * ce_p2_ign2.h) and are read in place; their rusEFI defaults are ce_p2_knock_defaults and
 * ce_p2_ign2_defaults. Comments marked "rusEFI:" name the C++ they stand for. */
#include <string.h>
#include "ce_knockc.h"
#include "ce_fmath.h"
#include "ce_tab.h"

/* rusEFI: a bin of scaled_channel<uint8_t, 1, 10 / 100> is compared as value * (float(1) / div) */
#define BIN_100 (1.0f / 100.0f)
#define BIN_10  (1.0f / 10.0f)

/* knockGains[cyl].table: the 12 tables are 12 fields */
static const ce_t_S08 *gain_table(const ce_cfg *c, int cyl)
{
    switch (cyl) {
    case 0: return c->knockGains1_table;
    case 1: return c->knockGains2_table;
    case 2: return c->knockGains3_table;
    case 3: return c->knockGains4_table;
    case 4: return c->knockGains5_table;
    case 5: return c->knockGains6_table;
    case 6: return c->knockGains7_table;
    case 7: return c->knockGains8_table;
    case 8: return c->knockGains9_table;
    case 9: return c->knockGains10_table;
    case 10: return c->knockGains11_table;
    default: return c->knockGains12_table;
    }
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

/* rusEFI: interpolate2d(rpm, knockNoiseRpmBins, knockBaseNoise) */
float ce_knockc_threshold(const ce_knockc *k, const ce_cfg *c, const ce_knockc_in *in)
{
    (void)k;
    return ce_curve_u16_s08(c->knockNoiseRpmBins, 1.0f, c->knockBaseNoise, 0.5f, CE_KNOCK_NOISE, in->rpm);
}

/* rusEFI: interpolate3d(maxKnockRetardTable, maxKnockRetardLoadBins, load, maxKnockRetardRpmBins, rpm) */
float ce_knockc_max_retard(const ce_knockc *k, const ce_cfg *c, const ce_knockc_in *in)
{
    (void)k;
    return ce_tab2_u08_u08_u08(c->maxKnockRetardTable, 0.25f, c->maxKnockRetardRpmBins, BIN_100, CE_KNOCK_TABLE,
                               c->maxKnockRetardLoadBins, 1.0f, CE_KNOCK_TABLE, in->rpm, in->load);
}

void ce_knockc_init(ce_knockc *k)
{
    memset(k, 0, sizeof(*k));
    /* start with a threshold higher than any possible knock, to avoid recording
       spurious knocks */
    k->threshold = 100.0f;
    k->get_threshold = ce_knockc_threshold;
    k->get_max_retard = ce_knockc_max_retard;
}

int ce_knockc_bank(const ce_cfg *c, int cyl)
{
    /* rusEFI: a switch over the twelve knockBankCylN bits; 0 for a cylinder beyond 12 */
    switch (cyl) {
    case 0: return CE_B(c, knockBankCyl1);
    case 1: return CE_B(c, knockBankCyl2);
    case 2: return CE_B(c, knockBankCyl3);
    case 3: return CE_B(c, knockBankCyl4);
    case 4: return CE_B(c, knockBankCyl5);
    case 5: return CE_B(c, knockBankCyl6);
    case 6: return CE_B(c, knockBankCyl7);
    case 7: return CE_B(c, knockBankCyl8);
    case 8: return CE_B(c, knockBankCyl9);
    case 9: return CE_B(c, knockBankCyl10);
    case 10: return CE_B(c, knockBankCyl11);
    case 11: return CE_B(c, knockBankCyl12);
    default: return 0;
    }
}

static float clamp_f(float lo, float v, float hi)
{
    /* rusEFI: clampF(min, value, max): NaN gives min */
    if (ce_fisnan(v))
        return lo;
    return v < lo ? lo : (v > hi ? hi : v);
}

p_bool ce_knockc_sensed(ce_knockc *k, const ce_cfg *c, int cyl, float dbv, p_u64 last_knock_us, float base_timing)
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
        retard_fraction = CE_F_knockRetardAggression(c) * 0.01f;          /* percent to ratio */
        retard_amount = dist_to_min * retard_fraction;

        /* the fuel trim: clamped to the configured or the hard-wired 30%, times the
           aggression, as a ratio; the multiplier clamped again */
        trim_fraction = CE_F_knockFuelTrimAggression(c) * 0.01f;
        trim_percent = clamp_f(0.0f, (float)c->knockFuelTrim, CE_KNOCK_MAX_TRIM * 100.0f);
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

void ce_knockc_fast(ce_knockc *k, const ce_cfg *c, const ce_knockc_in *in)
{
    const float period_s = CE_KNOCK_FAST_MS / 1000.0f;
    float apply_retard = CE_F_knockRetardReapplyRate(c) * period_s;
    float apply_fuel = CE_F_knockFuelTrimReapplyRate(c) * 0.01f * period_s;
    float new_retard, new_trim;
    int i;

    /* knock suppression is off at a low throttle position (deceleration): no retard,
       no trim; the thresholds and gains stay as they were */
    if (in->tps < (float)c->knockSuppressMinTps) {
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

    k->threshold = k->get_threshold(k, c, in);
    k->max_retard = k->get_max_retard(k, c, in);

    for (i = 0; i < (int)c->cylinders && i < CE_KNOCK_MAX_CYL; i++) {
        p_s32 g = ce_f2i(ce_tab2_s08_u08_u08(gain_table(c, i), 1.0f, c->knockGainRpmBins, BIN_100, CE_KNOCK_TABLE,
                                             c->knockGainLoadBins, BIN_10, CE_KNOCK_TABLE, in->rpm, in->load));

        /* rusEFI: static_cast<int8_t>(float): out of range is undefined there */
        k->gain[i] = (p_s8)(g < -128 ? -128 : (g > 127 ? 127 : g));
    }
}

int ce_knockc_sampling(const ce_cfg *c, int cyl, float one_degree_us, float *seconds)
{
    /* the sampling angle in time: one degree's time times the window, in seconds */
    *seconds = one_degree_us * (float)c->knockSamplingDuration / 1000000.0f;
    return ce_knockc_bank(c, cyl);
}

/* ------------------------------------------------------------ burst knock */

void ce_burst_init(ce_burst *b)
{
    memset(b, 0, sizeof(*b));
}

/* rusEFI: Timer::getElapsedSeconds: 1 / US_PER_SECOND * the elapsed us, in float */
static float elapsed_s(const ce_burst *b, p_u64 now_us)
{
    p_u64 d = now_us >= b->decay_us ? now_us - b->decay_us : 0u;

    if (d > 4294967295UL)
        d = 4294967295UL;
    return (1.0f / 1000000.0f) * (float)(p_u32)d;
}

void ce_burst_slow(ce_burst *b, const ce_cfg *c, const ce_burst_in *in)
{
    float lookback, retard, decay, elapsed;

    if (!CE_B(c, burstKnockEnabled)) {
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
        /* burstKnockRetardTable[tps rate][rpm] */
        retard = ce_tab2_f32_f32_f32(c->burstKnockRetardTable, 1.0f, c->burstKnockRpmBins, 1.0f, CE_BURST_RPM,
                                     c->burstKnockTpsRateBins, 1.0f, CE_BURST_TPS_RATE, in->rpm, b->tps_rate);
        /* retard only: a negative cell never advances the timing */
        b->latched = retard < 0.0f ? 0.0f : retard;
        b->retard = b->latched;
        b->active = b->latched > 0.0f;
        b->decay_us = in->now_us;                  /* the decay timer starts again */
        b->decay_set = P_TRUE;
    } else if (b->active) {
        /* decay from the last table value and the last sample above the threshold */
        decay = CE_F_burstKnockDecayTime(c);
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
