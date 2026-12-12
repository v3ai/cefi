/* ce_inj.c - staged injection, injector model and injection phase (universal C).
 * Translated from rusEFI firmware/controllers/algo/fuel_math.cpp, algo/engine2.cpp,
 * algo/fuel/injector_model.cpp, engine_cycle/fuel_schedule.cpp, algo/defaults/
 * default_fuel.cpp and algo/engine_configuration_defaults.h at 4185dc5 (rusefi/rusefi),
 * (C) rusEFI contributors, GPL v3.
 * Deviations:
 *  - No engine singleton: sensors, the flow ratio and the dead time are arguments.
 *  - The injector model carries the static flow, the battery/pressure lag table and the
 *    polynomial and Ford small-pulse models; the HPFP compensation and the flow
 *    linearisation table of getInjectionDuration are not carried.
 *  - rusEFI's assertAngleRange fires a firmwareError at |angle| > 10,000,000. cefi
 *    instead treats |angle| > 10000 as "not computable" (false / 0): a cefi deviation
 *    that keeps ce_tw_wrap's loop short (TunerStudio limits the table to +-720 deg).
 *    wrapAngle's NaN gives 0 as in rusEFI after its error.
 *  - Divisions by zero (a zero flow, flow ratio, small-pulse slope or one-degree time) are
 *    guarded: rusEFI relies on IEEE infinity there, which is undefined behaviour in
 *    universal C. A model without a positive flow gives no pulse; the Ford model is
 *    used only with a positive slope and break point (as ce_fuel.c does).
 *  - The secondary injector never gets the polynomial or Ford correction
 *    (InjectorModelSecondary::getNonlinearMode() is INJ_None): see ce_inj_prepare_secondary.
 *  - Each stage's pressure compensation is the caller's flow_ratio. */
#include <string.h>
#include "ce_inj.h"
#include "ce_tab.h"
#include "ce_fuel.h"
#include "ce_fmath.h"
#include "ce_tw.h"

#define ANGLE_LIMIT 10000.0f        /* cefi limit, see the deviations (rusEFI: 1e7) */

void ce_inj_cfg_defaults(ce_inj_cfg *c, p_bool secondary)
{
    /* setBosch02880155868 and engine_configuration_defaults.h: the 2 x 8 lag table */
    static const float batt[CE_INJ_LAG_BATT] = { 6.0f, 8.0f, 10.0f, 11.0f, 12.0f, 13.0f, 14.0f, 15.0f };
    static const float lag[CE_INJ_LAG_PRESS][CE_INJ_LAG_BATT] = {
        { 4.240f, 2.483f, 1.739f, 1.501f, 1.308f, 1.149f, 0.964f, 0.913f },
        { 3.084f, 1.641f, 1.149f, 1.194f, 0.992f, 0.759f, 0.637f, 0.603f }
    };
    int i, j;
    /* the secondary starts as the primary: flow 200 too (default_fuel.cpp sets both
       injectors alike); its non-linear fields are ignored by ce_inj_prepare_secondary */
    (void)secondary;
    c->flow = 200.0f;
    c->flow_as_mass = 0;
    for (j = 0; j < CE_INJ_LAG_BATT; j++) {
        c->batt_bins[j] = batt[j];
    }
    c->press_bins[0] = 206.843f;
    c->press_bins[1] = 413.685f;
    for (i = 0; i < CE_INJ_LAG_PRESS; i++) {
        for (j = 0; j < CE_INJ_LAG_BATT; j++) {
            c->lag[i][j] = lag[i][j];
        }
    }
    c->nl_mode = CE_INJ_NL_NONE;
    c->apply_below_ms = 0.0f;
    for (i = 0; i < 8; i++) {
        c->poly[i] = 0.0f;
    }
    c->ford_small_slope = 0.0f;
    c->ford_break_mg = 0.0f;
}

float ce_inj_lag(const ce_inj_cfg *c, float pressure_kpa, float vbatt)
{
    return ce_pr_interp3d(&c->lag[0][0], c->press_bins, CE_INJ_LAG_PRESS, pressure_kpa,
                          c->batt_bins, CE_INJ_LAG_BATT, vbatt);
}

static void prepare_common(ce_inj_model *m, const ce_inj_cfg *c, float flow_ratio, float deadtime_ms)
{
    /* getBaseFlowRate: g/s; convertToGramsPerSecond(cc/min) = cc * (density / 60) */
    float base = c->flow_as_mass ? c->flow : c->flow * (CE_INJ_FUEL_DENSITY / 60.0f);

    m->mass_flow = flow_ratio * base;
    m->deadtime = deadtime_ms;
    m->small_flow = 0.0f;
    m->small_bp = 0.0f;
    m->small_offset = 0.0f;
    m->nl_mode = CE_INJ_NL_NONE;
}

void ce_inj_prepare(ce_inj_model *m, const ce_inj_cfg *c, float flow_ratio, float deadtime_ms)
{
    prepare_common(m, c, flow_ratio, deadtime_ms);
    m->nl_mode = c->nl_mode;
    if (c->nl_mode == CE_INJ_NL_FORD) {
        float sf = flow_ratio * c->ford_small_slope;
        float bp = 0.001f * c->ford_break_mg;     /* milligrams -> grams */
        /* deviation: rusEFI divides by the flows unguarded (IEEE inf) */
        if (m->mass_flow > 0.0f && sf > 0.0f && bp > 0.0f) {
            m->small_flow = sf;
            m->small_bp = bp;
            m->small_offset = 1000.0f * ((bp / m->mass_flow) - (bp / sf));
        } else {
            m->nl_mode = CE_INJ_NL_NONE;       /* not configured: the linear model */
        }
    }
}

void ce_inj_prepare_secondary(ce_inj_model *m, const ce_inj_cfg *c, float flow_ratio,
                              float deadtime_ms)
{
    /* InjectorModelSecondary: getNonlinearMode() is INJ_None, the small-pulse flow rate
       and break point are 0 ("nonlinear not supported on second bank") */
    prepare_common(m, c, flow_ratio, deadtime_ms);
}

float ce_inj_base_ms(const ce_inj_model *m, const ce_inj_cfg *c, float mass_g)
{
    float base;

    if (!(m->mass_flow > 0.0f)) {
        return 0.0f;                /* deviation: no flow known (rusEFI: inf) */
    }
    base = mass_g / m->mass_flow * 1000.0f;
    switch (m->nl_mode) {
    case CE_INJ_NL_FORD:
        if (mass_g < m->small_bp) {   /* small_flow > 0 by ce_inj_prepare */
            return (mass_g / m->small_flow * 1000.0f) + m->small_offset;
        }
        return base;
    case CE_INJ_NL_POLY:
        return ce_fx_inj_poly(c->poly, c->apply_below_ms, base);
    default:
        return base;
    }
}

float ce_inj_duration(const ce_inj_model *m, const ce_inj_cfg *c, float mass_g)
{
    if (mass_g <= 0.0f) {
        return 0.0f;                /* no mass: skip the injection */
    }
    /* Deviation: with no flow configured rusEFI would add the dead time to a zero base;
       cefi skips the injection (0) instead of a dead-time-only pulse that delivers no fuel */
    if (!(m->mass_flow > 0.0f)) {
        return 0.0f;
    }
    return ce_inj_base_ms(m, c, mass_g) + m->deadtime;
}

float ce_inj_mass_for(const ce_inj_model *m, float duration_ms)
{
    return duration_ms * m->mass_flow * 0.001f;
}

/* ================================================================== staging */



void ce_stage_init(ce_stage *s)
{
    ce_pr_hyst_reset(&s->hyst);
    s->fraction = 0.0f;
}

float ce_stage_fraction(ce_stage *s, const ce_cfg *c, float rpm, float load)
{
    float frac;
    if (!((p_bool)CE_B(c, enableStagedInjection))) {
        return 0.0f;
    }
    frac = 0.01f * ce_tab2_u08_u16_u16(c->injectorStagingTable, 1.0f, c->injectorStagingRpmBins, 1.0f, CE_INJ_STAGE_N,
                                       c->injectorStagingLoadBins, 1.0f, CE_INJ_STAGE_N, rpm, load);
    /* don't allow a very small fraction, with some hysteresis */
    if (!ce_pr_hyst_f(&s->hyst, frac, 0.1f, 0.03f, 0, 0)) {
        return 0.0f;
    }
    if (frac > 0.9f) {
        frac = 0.9f;                /* clamp to 90 % */
    }
    return frac;
}

void ce_stage_split(ce_stage *s, const ce_cfg *c, const ce_inj_model *primary,
                    const ce_inj_cfg *pcfg, const ce_inj_model *secondary,
                    const ce_inj_cfg *scfg, float rpm, float load, float mass_g,
                    float *dur1_ms, float *dur2_ms)
{
    float m2, m1;
    s->fraction = ce_stage_fraction(s, c, rpm, load);
    m2 = mass_g * s->fraction;
    m1 = mass_g - m2;
    *dur1_ms = ce_inj_duration(primary, pcfg, m1);
    /* the secondary model must come from ce_inj_prepare_secondary (linear only) */
    *dur2_ms = ((p_bool)CE_B(c, enableStagedInjection)) ? ce_inj_duration(secondary, scfg, m2) : 0.0f;
}

/* ================================================================== phase */



float ce_injph_offset(const ce_cfg *c, float rpm, float load, float cycle)
{
    float v;
    if (ce_fisnan(rpm) || ce_fisnan(load)) {
        return 0.0f;                /* error already reported */
    }
    v = ce_tab2_s16_u16_u16(c->injectionPhase, 1.0f, c->injPhaseRpmBins, 1.0f, CE_INJ_PHASE_N,
                            c->injPhaseLoadBins, 1.0f, CE_INJ_PHASE_N, rpm, load);
    if (ce_fisnan(v) || v > ANGLE_LIMIT || v < -ANGLE_LIMIT) {
        return 0.0f;                /* "phase map not ready" */
    }
    return ce_tw_wrap(v, cycle);
}

float ce_injph_correction(int mode, float fuel_ms, float one_degree_us)
{
    float duration_angle;
    if (mode == CE_INJ_TIMING_START) {
        return 0.0f;                /* start of injection gets no correction for duration */
    }
    if (!(one_degree_us > 0.0f)) {
        return 0.0f;                /* deviation: rusEFI divides (inf) when rpm is unknown */
    }
    duration_angle = (fuel_ms * 1000.0f) / one_degree_us;
    if (mode == CE_INJ_TIMING_CENTER) {
        return duration_angle * 0.5f;
    }
    return duration_angle;          /* End: advance the opening by the full duration */
}

p_bool ce_injph_angle(int mode, float offset, float fuel_ms, float one_degree_us,
                      float fire_offset, float cycle, float *out, float *cyl_rel)
{
    float corr, opening;
    if (ce_fisnan(one_degree_us) || ce_fisnan(fuel_ms) || ce_fisnan(offset)) {
        return 0;                   /* no RPM yet / the offset map is not ready */
    }
    if (!(one_degree_us > 0.0f)) {
        return 0;                   /* (rusEFI: only NaN; a zero would divide by zero) */
    }
    corr = ce_injph_correction(mode, fuel_ms, one_degree_us);
    if (ce_fisnan(corr) || corr > ANGLE_LIMIT || corr < -ANGLE_LIMIT) {
        return 0;
    }
    opening = offset - corr;
    /* rusEFI's assertAngleRange(openingAngle, "openingAngle_r") before the first wrap: a
       huge or infinite angle would never wrap down */
    if (ce_fisnan(opening) || opening > ANGLE_LIMIT || opening < -ANGLE_LIMIT) {
        return 0;
    }
    opening = ce_tw_wrap(opening, cycle);
    if (cyl_rel != 0) {
        *cyl_rel = opening;         /* the injectionOffset channel */
    }
    /* convert from cylinder-relative to cylinder-1-relative */
    opening += fire_offset;
    if (ce_fisnan(opening) || opening > ANGLE_LIMIT || opening < -ANGLE_LIMIT) {
        return 0;
    }
    *out = ce_tw_wrap(opening, cycle);
    return 1;
}

void ce_injev_init(ce_injev *e)
{
    e->start_angle = 0.0f;
    e->cyl_angle = 0.0f;
    e->has_start = 0;
}

void ce_injev_forget(ce_injev *e)
{
    e->has_start = 0;
}

p_bool ce_injev_update(ce_injev *e, int mode, float offset, float fuel_ms, float one_degree_us,
                       float fire_offset, float cycle, p_bool lock_high_duty)
{
    float a;
    p_bool no_fuel;
    if (!ce_injph_angle(mode, offset, fuel_ms, one_degree_us, fire_offset, cycle, &a, &e->cyl_angle)) {
        return 0;
    }
    /* With no fuel (fuel cut) the angle would be worked out for a pulse of no length, so
       with End or Center timing the first pulse after the cut would end late: keep the
       angle of the last real pulse. */
    no_fuel = fuel_ms < CE_INJ_MIN_MS;
    if (!e->has_start || !(lock_high_duty || no_fuel)) {
        e->start_angle = a;
        e->has_start = 1;
    }
    return 1;
}

void ce_inj_configure_secondary(ce_inj_cfg *v, const ce_cfg *c)
{
    int i, j;

    memset(v, 0, sizeof(*v));
    v->flow = c->injectorSecondary_flow;
    v->flow_as_mass = (p_bool)CE_B(c, injectorFlowAsMassFlow);
    for (i = 0; i < CE_INJ_LAG_BATT; i++)
        v->batt_bins[i] = (float)c->injectorSecondary_battLagCorrBattBins[i] * CE_S_injectorSecondary_battLagCorrBattBins;
    for (i = 0; i < CE_INJ_LAG_PRESS; i++) {
        v->press_bins[i] = (float)c->injectorSecondary_battLagCorrPressBins[i] * 0.1f;
        for (j = 0; j < CE_INJ_LAG_BATT; j++)
            v->lag[i][j] = (float)c->injectorSecondary_battLagCorrTable[i * CE_INJ_LAG_BATT + j] * 0.01f;
    }
    v->nl_mode = CE_INJ_NL_NONE;
}
