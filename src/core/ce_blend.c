/* ce_blend.c - fuel and ignition blend tables, second VE / ignition tables (universal C).
 * Translated from rusEFI firmware/controllers/math/engine_math.h (calculateBlend),
 * algo/airmass/airmass.cpp, algo/ignition/ignition_state.cpp, algo/fuel/fuel_computer.cpp,
 * second_tables.cpp and the blend defaults of algo/defaults/default_{fuel,ignition}.cpp at
 * 4185dc5 (rusefi/rusefi), (C) rusEFI contributors, GPL v3.
 * Deviations:
 *  - No engine singleton and no gppwm: the input is read through a callback, the pin
 *    switch is a flag, the output channels are returned in ce_blend_result / ce_blend_info.
 *  - Tables are float in their final units (rusEFI stores scaled integers), so the
 *    quantisation of the tune is the caller's.
 *  - The page 4 storage (CRC container, flash slot) is not carried: the caller stores
 *    ce_second_tables; the unit tests of that storage (test_second_tables.cpp) have no
 *    counterpart except the defaults.
 *  - A NaN rpm/load is not special-cased (rusEFI warns first); interpolation clamps. */
#include <string.h>
#include "ce_blend.h"
#include "ce_fuel.h"

#define BLEND_PERCENT_TO_RATIO (1.0f / 100.0f)

void ce_blend_table_defaults(ce_blend_table *b)
{
    int i, j;
    for (i = 0; i < CE_BLEND_N; i++) {
        for (j = 0; j < CE_BLEND_N; j++) {
            b->table[i][j] = 0.0f;
        }
    }
    /* setLinearCurve(loadBins, 0, 100, 10), (rpmBins, 0, 7000), blend curves 0..100 */
    ce_pr_linear_curve(b->load_bins, CE_BLEND_N, 0.0f, 100.0f, 10.0f);
    ce_pr_linear_curve(b->rpm_bins, CE_BLEND_N, 0.0f, 7000.0f, 0.01f);
    ce_pr_linear_curve(b->blend_bins, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
    ce_pr_linear_curve(b->blend_values, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
    b->blend_parameter = CE_GPPWM_ZERO;
    b->y_axis_override = CE_GPPWM_ZERO;
}

void ce_blend_table_defaults_target_afr(ce_blend_table *b)
{
    /* default_fuel.cpp sets only the rpm bins and the blend curves for targetAfrBlends:
       the load bins stay 0 (the other tables get 0..100 from ce_blend_table_defaults) */
    int i;
    ce_blend_table_defaults(b);
    for (i = 0; i < CE_BLEND_N; i++) {
        b->load_bins[i] = 0.0f;
    }
}

static ce_blend_result zero_result(void)
{
    ce_blend_result r;
    r.parameter = 0.0f;
    r.bias = 0.0f;
    r.value = 0.0f;
    r.y_axis = 0.0f;
    return r;
}

ce_blend_result ce_blend_calc(const ce_blend_table *b, ce_blend_read_fn rd, void *ctx,
                              float rpm, float load)
{
    ce_blend_result r;
    float v = 0.0f, table_value, factor;

    if (b->blend_parameter == CE_GPPWM_ZERO || rd == 0) {
        return zero_result();
    }
    if (!rd(ctx, b->blend_parameter, &v)) {
        return zero_result();
    }
    if (b->y_axis_override != CE_GPPWM_ZERO) {
        float y = 0.0f;
        /* rusEFI: readGppwmChannel(...).value_or(0) */
        if (!rd(ctx, b->y_axis_override, &y)) {
            y = 0.0f;
        }
        load = y;
    }
    table_value = ce_pr_interp3d(&b->table[0][0], b->load_bins, CE_BLEND_N, load,
                                 b->rpm_bins, CE_BLEND_N, rpm);
    factor = ce_fx_interp(b->blend_bins, b->blend_values, CE_BLEND_FACTOR_N, v);
    r.parameter = v;
    r.bias = factor;
    r.value = BLEND_PERCENT_TO_RATIO * factor * table_value;
    r.y_axis = load;
    return r;
}

/* the flat (non blend_table_s) overload: Value is the raw table lookup */
static ce_blend_result calc_flat(int param, const float *bins, const float *values,
                                 const float *table, const float *load_bins, int nload, float load,
                                 const float *rpm_bins, int nrpm, float rpm,
                                 ce_blend_read_fn rd, void *ctx)
{
    ce_blend_result r;
    float v = 0.0f;
    if (param == CE_GPPWM_ZERO || rd == 0 || !rd(ctx, param, &v)) {
        return zero_result();
    }
    r.parameter = v;
    r.bias = ce_fx_interp(bins, values, CE_BLEND_FACTOR_N, v);
    r.value = ce_pr_interp3d(table, load_bins, nload, load, rpm_bins, nrpm, rpm);
    r.y_axis = load;
    return r;
}

void ce_second_tables_defaults(ce_second_tables *s,
                               const float *ve, const float *ve_load_bins, const float *ve_rpm_bins,
                               int ve_nload, int ve_nrpm,
                               const float *ign, const float *ign_load_bins, const float *ign_rpm_bins,
                               int ign_nload, int ign_nrpm)
{
    int i, j;
    memset(s, 0, sizeof(*s));       /* ZERO_STRUCT */
    for (i = 0; i < ve_nload && i < CE_SECOND_VE_N; i++) {
        for (j = 0; j < ve_nrpm && j < CE_SECOND_VE_N; j++) {
            s->ve_table[i][j] = ve[i * ve_nrpm + j];
        }
        s->ve_load_bins[i] = ve_load_bins[i];
    }
    for (j = 0; j < ve_nrpm && j < CE_SECOND_VE_N; j++) {
        s->ve_rpm_bins[j] = ve_rpm_bins[j];
    }
    ce_pr_linear_curve(s->ve_blend_bins, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
    ce_pr_linear_curve(s->ve_blend_values, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
    for (i = 0; i < ign_nload && i < CE_SECOND_IGN_N; i++) {
        for (j = 0; j < ign_nrpm && j < CE_SECOND_IGN_N; j++) {
            s->ign_table[i][j] = ign[i * ign_nrpm + j];
        }
        s->ign_load_bins[i] = ign_load_bins[i];
    }
    for (j = 0; j < ign_nrpm && j < CE_SECOND_IGN_N; j++) {
        s->ign_rpm_bins[j] = ign_rpm_bins[j];
    }
    ce_pr_linear_curve(s->ign_blend_bins, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
    ce_pr_linear_curve(s->ign_blend_values, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
}

float ce_second_ve(const ce_second_tables *s, ce_blend_read_fn rd, void *ctx, p_bool pin_active,
                   float rpm, float load, float ve, ce_blend_info *info)
{
    p_bool active = 0;
    float param = 0.0f, bias = 0.0f;

    if (pin_active) {
        /* hard switch: the pin overrides everything */
        ve = ce_pr_interp3d(&s->ve_table[0][0], s->ve_load_bins, CE_SECOND_VE_N, load,
                            s->ve_rpm_bins, CE_SECOND_VE_N, rpm);
        active = 1;
    } else {
        ce_blend_result r = calc_flat(s->ve_blend_parameter, s->ve_blend_bins, s->ve_blend_values,
                                      &s->ve_table[0][0], s->ve_load_bins, CE_SECOND_VE_N, load,
                                      s->ve_rpm_bins, CE_SECOND_VE_N, rpm, rd, ctx);
        if (r.bias > 0.0f) {
            ve = ce_fx_interp_clamped(0.0f, ve, 100.0f, r.value, r.bias);
            active = 1;
        }
        param = r.parameter;
        bias = r.bias;
    }
    if (info) {
        info->active = active;
        info->parameter = param;
        info->bias = bias;
    }
    return ve;
}

float ce_second_ign(const ce_second_tables *s, ce_blend_read_fn rd, void *ctx, p_bool pin_active,
                    float rpm, float load, float advance, ce_blend_info *info)
{
    p_bool active = 0;
    float param = 0.0f, bias = 0.0f;

    if (pin_active) {
        advance = ce_pr_interp3d(&s->ign_table[0][0], s->ign_load_bins, CE_SECOND_IGN_N, load,
                                 s->ign_rpm_bins, CE_SECOND_IGN_N, rpm);
        active = 1;
    } else {
        ce_blend_result r = calc_flat(s->ign_blend_parameter, s->ign_blend_bins, s->ign_blend_values,
                                      &s->ign_table[0][0], s->ign_load_bins, CE_SECOND_IGN_N, load,
                                      s->ign_rpm_bins, CE_SECOND_IGN_N, rpm, rd, ctx);
        if (r.bias > 0.0f) {
            advance = ce_fx_interp_clamped(0.0f, advance, 100.0f, r.value, r.bias);
            active = 1;
        }
        param = r.parameter;
        bias = r.bias;
    }
    if (info) {
        info->active = active;
        info->parameter = param;
        info->bias = bias;
    }
    return advance;
}

float ce_ve_blends(const ce_blend_table *b, int n, ce_blend_read_fn rd, void *ctx,
                   float rpm, float load, float ve, ce_blend_result *res)
{
    int i;
    for (i = 0; i < n; i++) {
        ce_blend_result r = ce_blend_calc(&b[i], rd, ctx, rpm, load);
        if (res) {
            res[i] = r;
        }
        /* skip the math when there is nothing to add */
        if (ce_pr_is0(r.value)) {
            continue;
        }
        /* a multiplier, not an adder: +5 means x1.05 */
        ve *= ((100.0f + r.value) * 0.01f);
    }
    return ve;
}

float ce_ign_blends(const ce_blend_table *b, int n, ce_blend_read_fn rd, void *ctx,
                    float rpm, float load, float advance, ce_blend_result *res)
{
    int i;
    for (i = 0; i < n; i++) {
        ce_blend_result r = ce_blend_calc(&b[i], rd, ctx, rpm, load);
        if (res) {
            res[i] = r;
        }
        advance += r.value;
    }
    return advance;
}

float ce_target_lambda_blends(const ce_blend_table *b, int n, ce_blend_read_fn rd, void *ctx,
                              float rpm, float load, float target, ce_blend_result *res)
{
    int i;
    for (i = 0; i < n; i++) {
        ce_blend_result r = ce_blend_calc(&b[i], rd, ctx, rpm, load);
        if (res) {
            res[i] = r;
        }
        target += r.value;
    }
    return target;
}
