/* ce_boostx.c - rusEFI's boost controller (universal C).
 * Translated from rusEFI firmware/controllers/actuators/boost_control.cpp,
 * boost_control.h, boost_control_config.txt and the blend code of
 * firmware/controllers/math/engine_math.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations from rusEFI: the ClosedLoopController template and the expected<> type
 * are plain functions returning 1 (value) or 0 (unexpected); sensors come in through
 * ce_bx_in; the PWM / ETB wastegate output is the returned duty (the caller drives
 * it); the Map3D/Map2D providers are the config arrays; the "without a table"
 * unexpected results (null map pointers) cannot happen here; TunerStudio output
 * channels are the ce_bx fields. */
#include "ce_boostx.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

static float clamp_percent(float v)
{
    return ce_fclamp(v, 0.0f, 100.0f);            /* clampPercentValue; NaN gives 0 */
}

/* scaled_channel<int8_t, 2, 1>: roundf(v * 2) stored in an int8, read back as raw * 0.5.
   rusEFI's cast of an out-of-range float to int8 is undefined behaviour in C++; on its
   targets it wraps (two's complement), which is what wrap = 1 does. */
static float int8_half(float v, int wrap)
{
    p_s32 r;
    p_u32 u;
    if (wrap) {
        /* cefi: the float is bounded first (a huge PID max would overflow the int), then
           the wrap is done in unsigned arithmetic (defined) */
        v = ce_fclamp(v, -1000000.0f, 1000000.0f);
        r = ce_f2i_round(v * 2.0f);
        u = (p_u32)r & 0xFFu;
        r = u > 127u ? (p_s32)u - 256 : (p_s32)u;
    } else {
        v = ce_fclamp(v, -64.0f, 63.5f);          /* the int8 range, in 0.5 steps */
        r = ce_f2i_round(v * 2.0f);
    }
    return (float)r * 0.5f;
}

void ce_bx_defaults(ce_bx_cfg *c)
{
    int i, j;
    static const float rpm_bins[CE_BX_N] = { 650.0f, 800.0f, 1700.0f, 2600.0f, 3500.0f, 4400.0f,
                                             5300.0f, 7000.0f };   /* setRpmTableBin: 800..7000 */
    static const float load_bins[CE_BX_N] = { 0.0f, 14.0f, 29.0f, 43.0f, 57.0f, 71.0f, 86.0f,
                                              100.0f };            /* setLinearCurve(0, 100, 1) */
    c->closed_loop = 0;
    c->enabled = 0;
    c->pin_ok = 0;
    c->safe_duty = 0.0f;
    c->min_cl_map = 0.0f;
    for (i = 0; i < CE_BX_N; i++) {
        c->rpm_bins[i] = rpm_bins[i];
        c->open_load_bins[i] = load_bins[i];
        c->closed_load_bins[i] = load_bins[i];
        for (j = 0; j < CE_BX_N; j++) {
            c->open_tbl[i * CE_BX_N + j] = 0.0f;
            /* closed loop table: every column of a row = that row's load bin. The tune stores
               boostTableClosedLoop as uint8 with scale 2, so it reads back rounded to a
               multiple of 2 (0, 14, 30, 44, 58, 72, 86, 100) */
            c->closed_tbl[i * CE_BX_N + j] = (float)(ce_f2i_round(load_bins[i] * 0.5f) * 2);
        }
    }
    for (i = 0; i < CE_BX_CURVE; i++) {
        c->clt_corr_bins[i] = c->iat_corr_bins[i] = c->clt_add_bins[i] = c->iat_add_bins[i] =
            20.0f + (float)i * 20.0f;             /* initBoostTemperatureCurve: 20, 40 .. 100 */
        c->clt_corr[i] = c->iat_corr[i] = 1.0f;   /* neutral: multiplier 1, adder 0 */
        c->clt_add[i] = c->iat_add[i] = 0.0f;
    }
    for (i = 0; i < CE_BX_BLENDS; i++) {
        ce_blend_zero(&c->open_blend[i]);         /* blendParameter = GPPWM_Zero: off */
        ce_blend_zero(&c->closed_blend[i]);
    }
    for (i = 0; i < CE_BX_GEARS; i++)
        c->gear_adder[i] = 0.0f;
    c->pid.p = 0.5f;                              /* setDefaultBoostParameters */
    c->pid.i = 0.3f;
    c->pid.d = 0.0f;
    c->pid.offset = 0.0f;
    c->pid.max_v = 20.0f;
    c->pid.min_v = -20.0f;
    c->pid.period_ms = 0.0f;
    c->min_rpm = 2000.0f;                         /* BoostController::setDefaultConfiguration */
    c->min_tps = 30.0f;
    c->min_map = 110.0f;
    c->fast_dt = 0.005f;
    c->cl_wrap = 0;                               /* cefi: saturate; rusEFI's int8 wrap (+75 % reads -53 %)
                                                   is cl_wrap = 1, used by the equivalence test */
}

void ce_bx_reset_lua(ce_bx *b)
{
    b->lua_target_add = 0.0f;
    b->lua_target_mult = 1.0f;
    b->lua_open_add = 0.0f;
}

void ce_bx_init(ce_bx *b, const ce_bx_cfg *cfg)
{
    int i;
    b->cfg = cfg;
    ce_fpid_init(&b->pid, &cfg->pid, CE_FPID_PARALLEL);
    ce_bx_reset_lua(b);
    b->should_reset_pid = 0;
    b->is_plant_valid = b->is_not_closed_loop = b->is_tps_invalid = b->is_zero_rpm = 0;
    b->is_below_cl_threshold = b->rpm_too_low = b->tps_too_low = b->map_too_low = 0;
    b->is_boost_controlled = 0;
    b->open_loop_part = b->closed_loop_part = b->control_target = b->output = 0.0f;
    b->open_loop_y_axis = 0.0f;
    for (i = 0; i < CE_BX_BLENDS; i++)
        b->blend_cl_out[i] = b->blend_ol_out[i] = 0.0f;
    b->init_done = 1;
}

void ce_bx_config_changed(ce_bx *b, const ce_fpid_cfg *previous)
{
    if (previous == 0 || !ce_fpid_same(&b->pid, previous))
        b->should_reset_pid = 1;
}

int ce_bx_observe(ce_bx *b, const ce_bx_in *in, float *out)
{
    int ok = in->map_ok;
    float map = in->map;
    if (!ok && !b->cfg->closed_loop) {
        /* in open loop only, operate somewhat even without a valid MAP */
        ok = 1;
        map = 0.0f;
    }
    b->is_plant_valid = ok;
    if (ok)
        *out = map;
    return ok;
}

/* getBoostTemperatureCorrection: valid sensor -> the curve */
static int temp_corr(int ok, float t, const float *bins, const float *vals, float *out)
{
    if (!ok)
        return 0;
    *out = ce_fx_interp(bins, vals, CE_BX_CURVE, t);
    return 1;
}

int ce_bx_setpoint(ce_bx *b, const ce_bx_in *in, float *out)
{
    const ce_bx_cfg *c = b->cfg;
    float target, add;
    int i;

    b->is_not_closed_loop = !c->closed_loop;
    if (b->is_not_closed_loop) {
        b->closed_loop_part = 0.0f;
        *out = 0.0f;
        return 1;
    }
    b->is_tps_invalid = !in->intent_ok;
    if (b->is_tps_invalid)
        return 0;
    target = ce_f3d(c->closed_tbl, c->closed_load_bins, CE_BX_N, in->intent, c->rpm_bins, CE_BX_N,
                    in->rpm);
    for (i = 0; i < CE_BX_BLENDS; i++) {
        ce_blend_res r;
        ce_blend_calc(&c->closed_blend[i], in->rpm, in->intent, in->cl_param_ok[i], in->cl_param[i],
                      in->cl_yo_ok[i], in->cl_yo[i], &r);
        b->blend_cl_out[i] = r.value;
        target += r.value;
    }
    target *= b->lua_target_mult;
    target += b->lua_target_add;
    /* getBoostControlTargetTemperatureAdder: CLT adder, plus the IAT adder */
    {
        int have = 0;
        float sum = 0.0f;
        if (temp_corr(in->clt_ok, in->clt, c->clt_add_bins, c->clt_add, &add)) {
            sum = add;
            have = 1;
        }
        if (temp_corr(in->iat_ok, in->iat, c->iat_add_bins, c->iat_add, &add)) {
            sum = have ? sum + add : add;
            have = 1;
        }
        if (have)
            target += sum;
    }
    *out = target;
    return 1;
}

int ce_bx_open_loop(ce_bx *b, const ce_bx_in *in, float *out)
{
    const ce_bx_cfg *c = b->cfg;
    float open, m, gear_add;
    int i, gi;

    b->is_tps_invalid = !in->ol_ok;
    if (b->is_tps_invalid)
        return 0;
    /* getBoostControlDutyCycleWithTemperatureCorrections */
    open = ce_f3d(c->open_tbl, c->open_load_bins, CE_BX_N, in->ol_axis, c->rpm_bins, CE_BX_N, in->rpm);
    if (temp_corr(in->clt_ok, in->clt, c->clt_corr_bins, c->clt_corr, &m))
        open *= m;
    if (temp_corr(in->iat_ok, in->iat, c->iat_corr_bins, c->iat_corr, &m))
        open *= m;
    open = b->lua_open_add + open;
    b->open_loop_y_axis = in->ol_axis;
    for (i = 0; i < CE_BX_BLENDS; i++) {
        ce_blend_res r;
        ce_blend_calc(&c->open_blend[i], in->rpm, in->ol_axis, in->ol_param_ok[i], in->ol_param[i],
                      in->ol_yo_ok[i], in->ol_yo[i], &r);
        b->blend_ol_out[i] = r.value;
        open += r.value;
    }
    /* gear adder: index gear + 1; cefi clamps the index (rusEFI relies on gear < TCU_GEAR_COUNT) */
    gi = ce_f2i(in->gear) + 1;
    if (gi < 0)
        gi = 0;
    if (gi >= CE_BX_GEARS)
        gi = CE_BX_GEARS - 1;
    gear_add = c->gear_adder[gi];
    open += gear_add;
    b->open_loop_part = open;
    *out = open;
    return 1;
}

int ce_bx_closed_loop(ce_bx *b, const ce_bx_in *in, float target, float map, float *out)
{
    const ce_bx_cfg *c = b->cfg;
    float v;

    /* getClosedLoopImpl */
    b->is_not_closed_loop = !c->closed_loop;
    if (b->is_not_closed_loop) {
        v = 0.0f;
    } else {
        if (b->should_reset_pid) {
            ce_fpid_reset(&b->pid);
            b->should_reset_pid = 0;
        }
        b->is_zero_rpm = !(in->rpm < 0.0f || in->rpm > 0.0f);  /* getOrZero(Rpm) == 0 */
        if (b->is_zero_rpm) {
            ce_fpid_reset(&b->pid);
            v = 0.0f;
        } else {
            b->is_below_cl_threshold = map < c->min_cl_map;
            if (b->is_below_cl_threshold) {
                ce_fpid_reset(&b->pid);
                v = 0.0f;
            } else {
                v = ce_fpid_out(&b->pid, target, map, c->fast_dt);
            }
        }
    }
    /* rusEFI returns the stored output channel boostControllerClosedLoopPart, an int8 with
       resolution 0.5 %: the part is rounded to half a percent, and (rusEFI quirk, pinned
       by its test TestClosedLoopUint8Overflow) a part beyond 63.5 wraps: 75 reads back
       as -53. cl_wrap = 0 saturates instead. */
    v = int8_half(v, c->cl_wrap);
    b->closed_loop_part = v;
    b->control_target = target;
    *out = v;
    return 1;
}

float ce_bx_set_output(ce_bx *b, int valid, float out)
{
    float o;
    /* clampPercentValue for a happier gauge (#6339) */
    o = clamp_percent(valid ? out : b->cfg->safe_duty);
    if (!b->cfg->enabled)
        o = 0.0f;                                 /* not enabled: force 0 % */
    /* boostOutput is an int16 channel with resolution 0.01 %, and is read back from it */
    b->output = (float)ce_f2i_round(o * 100.0f) * (1.0f / 100.0f);
    return b->output;
}

float ce_bx_fast(ce_bx *b, const ce_bx_in *in)
{
    const ce_bx_cfg *c = b->cfg;
    float target, plant, ol, cl;

    if (!b->init_done)
        return 0.0f;
    b->pid.i_term_min = -20.0f;
    b->pid.i_term_max = 20.0f;
    b->rpm_too_low = in->rpm < c->min_rpm;
    b->tps_too_low = in->tps1 < c->min_tps;
    b->map_too_low = (in->map_ok ? in->map : 0.0f) < c->min_map;   /* getOrZero(Map) */
    b->is_boost_controlled = !(b->rpm_too_low || b->tps_too_low || b->map_too_low);
    if (!b->is_boost_controlled)
        return ce_bx_set_output(b, 0, 0.0f);      /* the safe duty */
    /* ClosedLoopController::update */
    if (!ce_bx_setpoint(b, in, &target) || !ce_bx_observe(b, in, &plant) ||
        !ce_bx_open_loop(b, in, &ol) || !ce_bx_closed_loop(b, in, target, plant, &cl))
        return ce_bx_set_output(b, 0, 0.0f);
    return ce_bx_set_output(b, 1, ol + cl);
}
