/* ce_boostx.c - rusEFI's boost controller (universal C).
 * Translated from rusEFI firmware/controllers/actuators/boost_control.cpp,
 * boost_control.h, boost_control_config.txt and the blend code of
 * firmware/controllers/math/engine_math.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations from rusEFI: the ClosedLoopController template and the expected<> type
 * are plain functions returning 1 (value) or 0 (unexpected); sensors come in through
 * ce_bx_in; the PWM / ETB wastegate output is the returned duty (the caller drives
 * it); the Map3D/Map2D providers are the tune's arrays (ce_tab, in place); the "without a table"
 * unexpected results (null map pointers) cannot happen here; TunerStudio output
 * channels are the ce_bx fields. The closed loop part is the int8 output channel with rusEFI's wrap (the
 * ignidle port's cl_wrap setting is gone: rusEFI's behaviour is the only one). */
#include "ce_boostx.h"
#include "ce_fmath.h"
#include "ce_fuel.h"
#include "ce_tab.h"

static float clamp_percent(float v)
{
    return ce_fclamp(v, 0.0f, 100.0f);            /* clampPercentValue; NaN gives 0 */
}

/* scaled_channel<int8_t, 2, 1>: roundf(v * 2) stored in an int8, read back as raw * 0.5.
   rusEFI's cast of an out-of-range float to int8 is undefined behaviour in C++; on its
   targets it wraps (two's complement), which is what this does, in unsigned arithmetic. */
static float int8_half(float v)
{
    p_s32 r;
    p_u32 u;

    /* cefi: the float is bounded first (a huge PID max would overflow the int) */
    v = ce_fclamp(v, -1000000.0f, 1000000.0f);
    r = ce_f2i_round(v * 2.0f);
    u = (p_u32)r & 0xFFu;
    r = u > 127u ? (p_s32)u - 256 : (p_s32)u;
    return (float)r * 0.5f;
}

void ce_bx_reset_lua(ce_bx *b)
{
    b->lua_target_add = 0.0f;
    b->lua_target_mult = 1.0f;
    b->lua_open_add = 0.0f;
}

void ce_bx_init(ce_bx *b, const ce_cfg *c)
{
    int i;
    CE_FPID_VIEW(&b->pid_cfg, c, boostPid);
    ce_fpid_init(&b->pid, &b->pid_cfg, CE_FPID_PARALLEL);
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

void ce_bx_config_changed(ce_bx *b, const ce_cfg *c, const ce_fpid_cfg *previous)
{
    CE_FPID_VIEW(&b->pid_cfg, c, boostPid);
    if (previous == 0 || !ce_fpid_same(&b->pid, previous))
        b->should_reset_pid = 1;
}

int ce_bx_observe(ce_bx *b, const ce_cfg *c, const ce_bx_in *in, float *out)
{
    int ok = in->map_ok;
    float map = in->map;
    if (!ok && !CE_B(c, boostType)) {
        /* in open loop only, operate somewhat even without a valid MAP */
        ok = 1;
        map = 0.0f;
    }
    b->is_plant_valid = ok;
    if (ok)
        *out = map;
    return ok;
}

/* getBoostTemperatureCorrection: valid sensor -> the curve (a five point curve of floats) */
static int temp_corr(int ok, float t, const float *bins, const float *vals, float *out)
{
    if (!ok)
        return 0;
    *out = ce_curve_f32_f32(bins, 1.0f, vals, 1.0f, CE_BX_CURVE, t);
    return 1;
}

int ce_bx_setpoint(ce_bx *b, const ce_cfg *c, const ce_bx_in *in, float *out)
{
    float target, add;
    int i;

    b->is_not_closed_loop = !CE_B(c, boostType);
    if (b->is_not_closed_loop) {
        b->closed_loop_part = 0.0f;
        *out = 0.0f;
        return 1;
    }
    b->is_tps_invalid = !in->intent_ok;
    if (b->is_tps_invalid)
        return 0;
    /* boostTableClosedLoop [load][rpm] */
    target = ce_tab2_u08_u08_u16(c->boostTableClosedLoop, CE_S_boostTableClosedLoop, c->boostRpmBins, CE_BM_boostRpmBins,
                                 CE_BX_N, c->boostClosedLoopLoadBins, 1.0f, CE_BX_N, in->rpm, in->intent);
    for (i = 0; i < CE_BX_BLENDS; i++) {
        ce_blend_result r = ce_blend_calc(c, CE_BLEND_BOOST_CL(i), in->rpm, in->intent, in->rd, in->rd_ctx);

        b->blend_cl_out[i] = r.value;
        target += r.value;
    }
    target *= b->lua_target_mult;
    target += b->lua_target_add;
    /* getBoostControlTargetTemperatureAdder: CLT adder, plus the IAT adder */
    {
        int have = 0;
        float sum = 0.0f;
        if (temp_corr(in->clt_ok, in->clt, c->cltBoostAdderBins, c->cltBoostAdder, &add)) {
            sum = add;
            have = 1;
        }
        if (temp_corr(in->iat_ok, in->iat, c->iatBoostAdderBins, c->iatBoostAdder, &add)) {
            sum = have ? sum + add : add;
            have = 1;
        }
        if (have)
            target += sum;
    }
    *out = target;
    return 1;
}

int ce_bx_open_loop(ce_bx *b, const ce_cfg *c, const ce_bx_in *in, float *out)
{
    float open, m, gear_add;
    int i, gi;

    b->is_tps_invalid = !in->ol_ok;
    if (b->is_tps_invalid)
        return 0;
    /* getBoostControlDutyCycleWithTemperatureCorrections: boostTableOpenLoop [load][rpm] */
    open = ce_tab2_u08_u08_u16(c->boostTableOpenLoop, CE_S_boostTableOpenLoop, c->boostRpmBins, CE_BM_boostRpmBins,
                               CE_BX_N, c->boostOpenLoopLoadBins, 1.0f, CE_BX_N, in->rpm, in->ol_axis);
    if (temp_corr(in->clt_ok, in->clt, c->cltBoostCorrBins, c->cltBoostCorr, &m))
        open *= m;
    if (temp_corr(in->iat_ok, in->iat, c->iatBoostCorrBins, c->iatBoostCorr, &m))
        open *= m;
    open = b->lua_open_add + open;
    b->open_loop_y_axis = in->ol_axis;
    for (i = 0; i < CE_BX_BLENDS; i++) {
        ce_blend_result r = ce_blend_calc(c, CE_BLEND_BOOST_OL(i), in->rpm, in->ol_axis, in->rd, in->rd_ctx);

        b->blend_ol_out[i] = r.value;
        open += r.value;
    }
    /* gear adder: index gear + 1; cefi clamps the index (rusEFI relies on gear < TCU_GEAR_COUNT) */
    gi = ce_f2i(in->gear) + 1;
    if (gi < 0)
        gi = 0;
    if (gi >= CE_BX_GEARS)
        gi = CE_BX_GEARS - 1;
    gear_add = (float)c->gearBasedOpenLoopBoostAdder[gi] * CE_S_gearBasedOpenLoopBoostAdder;
    open += gear_add;
    b->open_loop_part = open;
    *out = open;
    return 1;
}

int ce_bx_closed_loop(ce_bx *b, const ce_cfg *c, const ce_bx_in *in, float target, float map, float *out)
{
    float v;

    CE_FPID_VIEW(&b->pid_cfg, c, boostPid);
    /* getClosedLoopImpl */
    b->is_not_closed_loop = !CE_B(c, boostType);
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
            b->is_below_cl_threshold = map < (float)c->minimumBoostClosedLoopMap;
            if (b->is_below_cl_threshold) {
                ce_fpid_reset(&b->pid);
                v = 0.0f;
            } else {
                v = ce_fpid_out(&b->pid, target, map, CE_BX_FAST_DT);
            }
        }
    }
    /* rusEFI returns the stored output channel boostControllerClosedLoopPart, an int8 with
       resolution 0.5 %: the part is rounded to half a percent, and (rusEFI quirk, pinned
       by its test TestClosedLoopUint8Overflow) a part beyond 63.5 wraps: 75 reads back
       as -53. */
    v = int8_half(v);
    b->closed_loop_part = v;
    b->control_target = target;
    *out = v;
    return 1;
}

float ce_bx_set_output(ce_bx *b, const ce_cfg *c, int valid, float out)
{
    float o;
    /* clampPercentValue for a happier gauge (#6339) */
    o = clamp_percent(valid ? out : (float)c->boostControlSafeDutyCycle);
    if (!CE_B(c, isBoostControlEnabled))
        o = 0.0f;                                 /* not enabled: force 0 % */
    /* boostOutput is an int16 channel with resolution 0.01 %, and is read back from it */
    b->output = (float)ce_f2i_round(o * 100.0f) * (1.0f / 100.0f);
    return b->output;
}

float ce_bx_fast(ce_bx *b, const ce_cfg *c, const ce_bx_in *in)
{
    float target, plant, ol, cl;

    if (!b->init_done)
        return 0.0f;
    b->pid.i_term_min = -20.0f;
    b->pid.i_term_max = 20.0f;
    b->rpm_too_low = in->rpm < (float)c->boostControlMinRpm;
    b->tps_too_low = in->tps1 < (float)c->boostControlMinTps;
    b->map_too_low = (in->map_ok ? in->map : 0.0f) < (float)c->boostControlMinMap;   /* getOrZero(Map) */
    b->is_boost_controlled = !(b->rpm_too_low || b->tps_too_low || b->map_too_low);
    if (!b->is_boost_controlled)
        return ce_bx_set_output(b, c, 0, 0.0f);   /* the safe duty */
    /* ClosedLoopController::update */
    if (!ce_bx_setpoint(b, c, in, &target) || !ce_bx_observe(b, c, in, &plant) ||
        !ce_bx_open_loop(b, c, in, &ol) || !ce_bx_closed_loop(b, c, in, target, plant, &cl))
        return ce_bx_set_output(b, c, 0, 0.0f);
    return ce_bx_set_output(b, c, 1, ol + cl);
}
