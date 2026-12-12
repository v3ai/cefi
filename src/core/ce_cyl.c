/* ce_cyl.c - per-cylinder fuel trims, odd fire, ignition/injection mode helpers and wall
 * wetting per injection (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/algo/fuel_math.cpp          getCylinderFuelTrim, getNumberOfInjections,
 *                                                    getInjectionModeDurationMultiplier
 *   firmware/controllers/algo/engine_cylinder.cpp    OneCylinder::updateCylinderNumber, getAngleOffset
 *   firmware/controllers/engine_cycle/spark_logic.cpp getIgnitionPinForIndex, getNumberOfSparks
 *   firmware/controllers/engine_cycle/fuel_schedule.cpp InjectionEvent::calculateInjectorOutputMask
 *   firmware/controllers/algo/wall_fuel.cpp          WallFuel::adjust (the mass part)
 *
 * Deviations from rusEFI:
 *  - the tables are read through pointers into the tune (signed chars of 0.2 %), expanded
 *    to a 4 x 4 float table on the stack only for the interpolation;
 *  - the board override hook (custom_board_getCylinderFuelTrim) is not ported;
 *  - an invalid mode or cylinder count gives rusEFI's fallback value without firmwareError();
 *  - the odd-fire offset is added to the angle of the cylinder with the given number, as
 *    rusEFI's OneCylinder does, and rounded to centidegrees for cefi's scheduler. */
#include "ce_cyl.h"
#include "ce_engine.h"
#include "ce_prot.h"
#include "ce_fmath.h"

void ce_cyl_defaults(ce_cyl_cfg *c)
{
    int i;

    c->ign_mode = CE_MODE_TUNE;
    c->inj_mode = CE_MODE_TUNE;
    for (i = 0; i < CE_NCYL_MAX; i++)
        c->timing_offset[i] = 0.0f;     /* timing_offset_cylinder: {} */
    c->fuel_trim = (const signed char *)0;
    for (i = 0; i < CE_NCYL_MAX; i++)
        c->fuel_trim_cyl[i] = (const signed char *)0;
    c->fuel_load_bins = (const p_u16 *)0;
    c->fuel_rpm_bins = (const p_u16 *)0;
    c->wall_per_event = 0;
}

/* any per-cylinder trim table */
static p_bool has_trim_cyl(const ce_cyl_cfg *c)
{
    int i;

    for (i = 0; i < CE_NCYL_MAX; i++)
        if (c->fuel_trim_cyl[i] != (const signed char *)0)
            return 1;
    return 0;
}

p_bool ce_cyl_has_trim(const ce_cyl_cfg *c)
{
    return c != (const ce_cyl_cfg *)0 && (c->fuel_trim != (const signed char *)0 || has_trim_cyl(c));
}

void ce_cyl_view(ce_cyl_cfg *v, const ce_cfg *c)
{
    ce_cyl_defaults(v);
    v->timing_offset[0] = c->timing_offset_cylinder1;
    v->timing_offset[1] = c->timing_offset_cylinder2;
    v->timing_offset[2] = c->timing_offset_cylinder3;
    v->timing_offset[3] = c->timing_offset_cylinder4;
    v->timing_offset[4] = c->timing_offset_cylinder5;
    v->timing_offset[5] = c->timing_offset_cylinder6;
    v->timing_offset[6] = c->timing_offset_cylinder7;
    v->timing_offset[7] = c->timing_offset_cylinder8;
    v->timing_offset[8] = c->timing_offset_cylinder9;
    v->timing_offset[9] = c->timing_offset_cylinder10;
    v->timing_offset[10] = c->timing_offset_cylinder11;
    v->timing_offset[11] = c->timing_offset_cylinder12;
    v->fuel_trim_cyl[0] = c->fuelTrims1_table;
    v->fuel_trim_cyl[1] = c->fuelTrims2_table;
    v->fuel_trim_cyl[2] = c->fuelTrims3_table;
    v->fuel_trim_cyl[3] = c->fuelTrims4_table;
    v->fuel_trim_cyl[4] = c->fuelTrims5_table;
    v->fuel_trim_cyl[5] = c->fuelTrims6_table;
    v->fuel_trim_cyl[6] = c->fuelTrims7_table;
    v->fuel_trim_cyl[7] = c->fuelTrims8_table;
    v->fuel_trim_cyl[8] = c->fuelTrims9_table;
    v->fuel_trim_cyl[9] = c->fuelTrims10_table;
    v->fuel_trim_cyl[10] = c->fuelTrims11_table;
    v->fuel_trim_cyl[11] = c->fuelTrims12_table;
    v->fuel_load_bins = c->fuelTrimLoadBins;
    v->fuel_rpm_bins = c->fuelTrimRpmBins;
    v->wall_per_event = (p_bool)CE_B(c, wallWettingPerEvent);
}

/* trim in percent */
static float trim_percent(const ce_cyl_cfg *c, int cyl, float rpm, float load)
{
    float t[CE_CYL_TRIM_N * CE_CYL_TRIM_N], lb[CE_CYL_TRIM_N], rb[CE_CYL_TRIM_N];
    const signed char *raw;
    int i;

    if (c == (const ce_cyl_cfg *)0 || (c->fuel_trim == (const signed char *)0 && !has_trim_cyl(c)) ||
        c->fuel_load_bins == (const p_u16 *)0 || c->fuel_rpm_bins == (const p_u16 *)0 ||
        cyl < 0 || cyl >= CE_NCYL_MAX)
        return 0.0f;
    if (c->fuel_trim_cyl[cyl] != (const signed char *)0)
        raw = c->fuel_trim_cyl[cyl];
    else if (c->fuel_trim != (const signed char *)0)
        raw = c->fuel_trim + cyl * CE_CYL_TRIM_N * CE_CYL_TRIM_N;
    else
        return 0.0f;
    for (i = 0; i < CE_CYL_TRIM_N * CE_CYL_TRIM_N; i++)
        t[i] = (float)raw[i] / 5.0f;    /* int8 autoscale 0.2, as scaled_channel divides */
    for (i = 0; i < CE_CYL_TRIM_N; i++) {
        lb[i] = (float)c->fuel_load_bins[i];
        rb[i] = (float)c->fuel_rpm_bins[i];
    }
    return ce_pr_interp3d(t, lb, CE_CYL_TRIM_N, load, rb, CE_CYL_TRIM_N, rpm);
}

float ce_cyl_fuel_trim(const ce_cyl_cfg *c, int cyl, float rpm, float load)
{
    /* percent +- to a multiplier: 5 % -> 1.05 */
    return (100.0f + trim_percent(c, cyl, rpm, load)) / 100.0f;
}

p_s32 ce_cyl_fuel_trim10(const ce_cyl_cfg *c, int cyl, float rpm, float load)
{
    return ce_f2i_round(trim_percent(c, cyl, rpm, load) * 10.0f);
}

float ce_cyl_angle_offset(const ce_cyl_cfg *c, int ncyl, int index, int cyl, float cycle)
{
    float base, adj = 0.0f;

    if (ncyl < 1 || ncyl > CE_NCYL_MAX || index < 0 || index >= ncyl || cyl < 0 || cyl >= ncyl)
        return 0.0f;                    /* an invalid cylinder has no offset */
    base = cycle * (float)index / (float)ncyl;
    if (c != (const ce_cyl_cfg *)0)
        adj = c->timing_offset[cyl];
    return base + adj;
}

p_s32 ce_cyl_tdc_cdeg(const ce_cyl_cfg *c, int ncyl, int index, int cyl, p_s32 cycle)
{
    p_s32 base, adj = 0;

    if (ncyl < 1 || ncyl > CE_NCYL_MAX || index < 0 || index >= ncyl || cycle < 1)
        return 0;
    base = ((p_s32)index * cycle) / (p_s32)ncyl;      /* the stock layout, in integers */
    if (c != (const ce_cyl_cfg *)0 && cyl >= 0 && cyl < CE_NCYL_MAX)
        adj = ce_f2i_round(c->timing_offset[cyl] * 100.0f);
    return ce_wrap(base + adj, cycle);
}

p_bool ce_cyl_is_odd_fire(const ce_cyl_cfg *c, int ncyl)
{
    int i;

    if (c == (const ce_cyl_cfg *)0)
        return 0;
    for (i = 0; i < ncyl && i < CE_NCYL_MAX; i++)
        if (ce_f2i_round(c->timing_offset[i] * 100.0f) != 0)
            return 1;
    return 0;
}

int ce_cyl_coil_index(int mode, int ncyl, int index)
{
    switch (mode) {
    case CE_IGN_SINGLE:                 /* IM_ONE_COIL */
        return 0;
    case CE_IGN_WASTED:
        if (ncyl <= 1)
            return 0;                   /* no division by zero */
        return index % (ncyl / 2);
    case CE_IGN_COP:                    /* IM_INDIVIDUAL_COILS */
        return index;
    case CE_IGN_TWO:
        return index % 2;
    default:
        return 0;
    }
}

int ce_cyl_sparks(int mode, int ncyl)
{
    switch (mode) {
    case CE_IGN_SINGLE:
        return ncyl;
    case CE_IGN_TWO:
        return ncyl / 2;
    case CE_IGN_COP:
        return 1;
    case CE_IGN_WASTED:
        return 2;
    default:
        return 1;
    }
}

int ce_cyl_injections(int mode, int ncyl)
{
    switch (mode) {
    case CE_INJ_SIMUL:
    case CE_INJ_POINT:
        return ncyl;
    case CE_INJ_BATCH:
        /* one cylinder has no distinct twin: one pulse a cycle (rusEFI #8345) */
        return ncyl == 1 ? 1 : 2;
    case CE_INJ_SEQ:
        return 1;
    default:
        return 1;
    }
}

float ce_cyl_inj_multiplier(int mode, int ncyl)
{
    switch (mode) {
    case CE_INJ_SIMUL:
        if (ncyl == 0)
            return 0.0f;
        return 1.0f / (float)ncyl;
    case CE_INJ_SEQ:
    case CE_INJ_POINT:
        return 1.0f;
    case CE_INJ_BATCH:
        return ncyl == 1 ? 1.0f : 0.5f;
    default:
        return 0.0f;
    }
}

p_u32 ce_cyl_inj_mask(int mode, int ncyl, int own_index, const int *firing)
{
    int own, twin;

    if (ncyl < 1 || ncyl > CE_NCYL_MAX || own_index < 0 || own_index >= ncyl)
        return 0u;
    own = firing[own_index];
    switch (mode) {
    case CE_INJ_SIMUL:
        return ((p_u32)1 << ncyl) - 1u;
    case CE_INJ_POINT:
        return 1u;
    case CE_INJ_BATCH:
        twin = firing[(own_index + ncyl / 2) % ncyl];
        return ((p_u32)1 << own) | ((p_u32)1 << twin);
    case CE_INJ_SEQ:
        return (p_u32)1 << own;
    default:
        return 0u;
    }
}

int ce_cyl_firing_pos(const int *fire, int ncyl, int cyl)
{
    int i;

    for (i = 0; i < ncyl; i++)
        if (fire[i] == cyl)
            return i;
    return 0;
}

void ce_cyl_init(ce_cylst *s)
{
    int i;

    for (i = 0; i < CE_NCYL_MAX; i++) {
        ce_fx_wall_reset(&s->wall[i]);
        s->seen[i] = 0u;
    }
}

float ce_cyl_wall_cmd(const ce_wall *w, int enable, float alpha, float beta, float desired)
{
    float m_cmd;

    if (ce_fisnan(desired) || !enable)
        return desired;
    m_cmd = (desired - (1.0f - alpha) * w->film) / (1.0f - beta);
    if (m_cmd <= 0.0f)
        m_cmd = 0.0f;
    return m_cmd;
}
