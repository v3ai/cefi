/* ce_blend.c - rusEFI's calculateBlend over the tune's blend instances (universal C), see ce_blend.h.
 * Translated from rusEFI firmware/controllers/math/engine_math.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations: no engine singleton and no gppwm: the channel is read through a callback; the tables are read in
 * place (ce_tab) in their stored types, as rusEFI's scaled_channel does. */
#include "ce_blend.h"
#include "ce_tab.h"
#include "ce_fuel.h"
#include "ce_fmath.h"
#include "ce_prot.h"

#define BLEND_PERCENT_TO_RATIO (1.0f / 100.0f)

/* one blend_table_s: its members in the tune */
typedef struct blend_view {
    const ce_t_S16 *table;
    const ce_t_U16 *load, *rpm;
    const ce_t_S16 *bbins;
    const ce_t_U08 *bvals;
    int param, yo;
    float tscale;               /* the table's scale: 0.1, and 0.01 for the target AFR blends */
} blend_view;

#define BV(n) do { \
        v->table = c->n##_table; v->load = c->n##_loadBins; v->rpm = c->n##_rpmBins; \
        v->bbins = c->n##_blendBins; v->bvals = c->n##_blendValues; \
        v->param = (int)c->n##_blendParameter; v->yo = (int)c->n##_yAxisOverride; \
    } while (0)

static int view(const ce_cfg *c, int which, blend_view *v)
{
    v->tscale = 1.0f / 10.0f;                 /* scaled_channel<int16_t, 10, 1> */
    switch (which) {
    case 0: BV(ignBlends1); break;
    case 1: BV(ignBlends2); break;
    case 2: BV(ignBlends3); break;
    case 3: BV(ignBlends4); break;
    case 4: BV(veBlends1); break;
    case 5: BV(veBlends2); break;
    case 6: BV(veBlends3); break;
    case 7: BV(veBlends4); break;
    case 8: BV(boostOpenLoopBlends1); break;
    case 9: BV(boostOpenLoopBlends2); break;
    case 10: BV(boostClosedLoopBlends1); break;
    case 11: BV(boostClosedLoopBlends2); break;
    case 12: BV(targetAfrBlends1); v->tscale = 1.0f / 100.0f; break;
    case 13: BV(targetAfrBlends2); v->tscale = 1.0f / 100.0f; break;
    default: return 0;
    }
    return 1;
}

int ce_blend_parameter(const ce_cfg *c, int which)
{
    blend_view v;

    return view(c, which, &v) ? v.param : CE_GPPWM_ZERO;
}

int ce_blend_yaxis(const ce_cfg *c, int which)
{
    blend_view v;

    return view(c, which, &v) ? v.yo : CE_GPPWM_ZERO;
}

ce_blend_result ce_blend_calc(const ce_cfg *c, int which, float rpm, float load, ce_blend_read_fn rd, void *ctx)
{
    ce_blend_result r;
    blend_view v;
    float p = 0.0f, table_value, factor;

    r.parameter = r.bias = r.value = r.y_axis = 0.0f;
    if (!view(c, which, &v) || v.param == CE_GPPWM_ZERO || rd == 0)
        return r;
    if (!rd(ctx, v.param, &p))
        return r;                               /* the parameter's sensor is invalid: {} */
    if (v.yo != CE_GPPWM_ZERO) {
        float y = 0.0f;

        if (!rd(ctx, v.yo, &y))
            y = 0.0f;                            /* readGppwmChannel(...).value_or(0) */
        load = y;
    }
    /* interpolate3d(table, loadBins, load, rpmBins, rpm): rows follow the load, columns the rpm */
    table_value = ce_tab2_s16_u16_u16(v.table, v.tscale, v.rpm, 1.0f, CE_BLEND_N, v.load, 1.0f, CE_BLEND_N, rpm, load);
    /* interpolate2d(parameter, blendBins x0.1, blendValues x0.5) */
    factor = ce_curve_s16_u08(v.bbins, 10.0f, v.bvals, 0.5f, CE_BLEND_FACTOR_N, p);
    r.parameter = p;
    r.bias = factor;
    r.value = BLEND_PERCENT_TO_RATIO * factor * table_value;
    r.y_axis = load;
    return r;
}

/* the flat second VE table (page 4), rows by load, columns by rpm */
static float second_ve_table(const ce_cfg *c, float load, float rpm)
{
    return ce_tab2_u16_u16_u16(c->secondVeTable, 1.0f / 10.0f, c->secondVeRpmBins, 1.0f, 16, c->secondVeLoadBins, 1.0f, 16,
                               rpm, load);
}

float ce_second_ve(const ce_cfg *c, ce_blend_read_fn rd, void *ctx, p_bool pin_active, float rpm, float load, float ve,
                   ce_blend_info *info)
{
    p_bool active = 0;
    float param = 0.0f, bias = 0.0f;

    if (pin_active) {
        ve = second_ve_table(c, load, rpm);                 /* the pin overrides everything */
        active = 1;
    } else {
        int ch = (int)c->secondVeBlendParameter;
        float value = 0.0f;

        /* calculateBlend, flat overload: Value is the raw table lookup */
        if (ch != CE_GPPWM_ZERO && rd != 0 && rd(ctx, ch, &param)) {
            value = second_ve_table(c, load, rpm);
            bias = ce_curve_s16_u08(c->secondVeBlendBins, 10.0f, c->secondVeBlendValues, 0.5f, CE_BLEND_FACTOR_N, param);
        } else {
            param = 0.0f;
        }
        if (bias > 0.0f) {
            ve = ce_fx_interp_clamped(0.0f, ve, 100.0f, value, bias);
            active = 1;
        }
    }
    if (info != 0) {
        info->active = active;
        info->parameter = param;
        info->bias = bias;
    }
    return ve;
}

float ce_ve_blends(const ce_cfg *c, ce_blend_read_fn rd, void *ctx, float rpm, float load, float ve, ce_blend_result *res)
{
    int i;

    for (i = 0; i < 4; i++) {
        ce_blend_result r = ce_blend_calc(c, CE_BLEND_VE(i), rpm, load, rd, ctx);

        if (res != 0)
            res[i] = r;
        if (ce_pr_is0(r.value))
            continue;                                       /* nothing to add: skip the math */
        ve *= ((100.0f + r.value) * 0.01f);                 /* a multiplier, not an adder: +5 means x1.05 */
    }
    return ve;
}

float ce_target_lambda_blends(const ce_cfg *c, ce_blend_read_fn rd, void *ctx, float rpm, float load, float target,
                              ce_blend_result *res)
{
    int i;

    for (i = 0; i < 2; i++) {
        ce_blend_result r = ce_blend_calc(c, CE_BLEND_AFR(i), rpm, load, rd, ctx);

        if (res != 0)
            res[i] = r;
        target += r.value;
    }
    return target;
}
