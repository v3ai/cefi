/* ce_etb.c - electronic throttle body control (universal C).
 * Translated from rusEFI firmware/controllers/actuators/electronic_throttle.cpp,
 * electronic_throttle_impl.h, dc_motors.cpp (the init path), controllers/closed_loop_controller.h,
 * util/math/error_accumulator.cpp, libfirmware util/include/rusefi/interpolation.h and
 * timer.h, controllers/limp_manager.cpp (the ETB part), init/sensor/init_tps.cpp (initTps)
 * and controllers/algo/defaults/default_base_engine.cpp (the ETB defaults) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Deviations from rusEFI, besides the structure (C structs and functions instead of the
 * C++ classes, the sensor registry and the RTOS thread; see ce_etb.h):
 *  - time is p_u32 microseconds; a timer not reset for 2^31 us is treated as never reset
 *    (rusEFI saturates at 2^32 ticks); elapsed seconds (PID dt, jam timer) saturate at
 *    2^32 / 168 MHz = 25.6 s like the F4 does, so the first closed-loop cycle after init has
 *    dt 25.6 s as in rusEFI (the iTerm limits bound its effect); ce_etb_update ages every timer, so a stale Lua
 *    adjustment cannot come back after 71 minutes;
 *  - NaN: a NaN pedal or target is clamped to the lower limit (closed), where rusEFI's
 *    min/max would pass a NaN on to the motor; ce_dcm_set turns a NaN duty into 0;
 *  - the pedal, trim and traction tables are read as rusEFI's Map3D does, by converting
 *    the stored integers to float for interpolate3d;
 *  - firmwareError / criticalError become the fw_error field / return codes plus the limp
 *    state's fatal flag; except the init_tps calibration errors, which only set
 *    ce_etb_sensors.err[] and make ce_etb_sensors_init return P_TRUE: the integrator
 *    must treat that as fatal (call ce_etb_limp_fatal), as rusEFI's firmwareError does;
 *  - not translated: console output (showStatus, etbinfo), the TunerStudio PID status
 *    posting (the PID state is public), onTransitionEvent, LiveData plumbing, the
 *    antilag/Lua modules themselves (their results come in through ce_etb_env). */
#include <string.h>
#include "ce_etb.h"
#include "ce_fmath.h"

#define ETB_DUTY_LIMIT 0.9f
#define CE_PI 3.14159265358979323846f

/* ============================================================ helpers */

static float clampf(float x, float lo, float hi)
{
    return ce_fclamp(x, lo, hi);
}

static float clamp_pct(float x)
{
    return clampf(x, 0.0f, 100.0f);          /* clampPercentValue */
}

static p_s8 f2s8(float x)
{
    p_s32 v = ce_f2i(x);
    if (v < -128) {
        v = -128;
    }
    if (v > 127) {
        v = 127;
    }
    return (p_s8)v;
}

static p_s16 f2s16_round(float x)
{
    p_s32 v = ce_f2i_round(x);
    if (v < -32768) {
        v = -32768;
    }
    if (v > 32767) {
        v = 32767;
    }
    return (p_s16)v;
}

/* Timer */
static void tmr_reset(ce_etb_tmr *t, p_u32 now)
{
    t->last = now;
    t->set = P_TRUE;
}

static void tmr_age(ce_etb_tmr *t, p_u32 now)
{
    if (t->set && (p_u32)(now - t->last) > 0x7FFFFFFFu) {
        t->set = P_FALSE;
    }
}

/* elapsed microseconds; a timer never reset gives the maximum */
static p_u32 tmr_elapsed_us(const ce_etb_tmr *t, p_u32 now)
{
    if (!t->set) {
        return 0xFFFFFFFFu;
    }
    return (p_u32)(now - t->last);
}

/* Timer::getElapsedNt saturates at UINT32_MAX ticks: 2^32 / 168 MHz = 25565281 us on the
 * F4 (rusEFI's tick is the CPU clock). A never reset timer (or one older than that) reads
 * this, not 2^32 us = 4295 s; so the first PID dt after init is 25.6 s, as on the F4. */
#define TMR_SATURATE_US 25565281u

static float tmr_seconds(const ce_etb_tmr *t, p_u32 now)
{
    p_u32 us = tmr_elapsed_us(t, now);
    if (us > TMR_SATURATE_US) {
        us = TMR_SATURATE_US;
    }
    return 1.0f / 1000000.0f * (float)us;
}

static p_bool tmr_has_elapsed_us(const ce_etb_tmr *t, p_u32 now, float us)
{
    if (us <= 0.0f) {
        return P_TRUE;
    }
    if (!t->set) {
        return P_TRUE;
    }
    if (us >= 4294967295.0f) {
        return P_FALSE;
    }
    return tmr_elapsed_us(t, now) > ce_f2u(us) ? P_TRUE : P_FALSE;
}

static p_bool tmr_has_elapsed_sec(const ce_etb_tmr *t, p_u32 now, float s)
{
    return tmr_has_elapsed_us(t, now, s * 1000.0f * 1000.0f);
}

static p_bool tmr_has_elapsed_ms(const ce_etb_tmr *t, p_u32 now, float ms)
{
    return tmr_has_elapsed_us(t, now, ms * 1000.0f);
}

static float tmr_seconds_and_reset(ce_etb_tmr *t, p_u32 now)
{
    float r = tmr_seconds(t, now);
    tmr_reset(t, now);
    return r;
}

/* ErrorAccumulator */
static float erracc_accumulate(ce_erracc *a, float error)
{
    float rate, n;

    error = ce_fabs(error);
    /* "0 error -> bleeds down at ignore per second; ignore error -> stays; more -> grows" */
    rate = error - a->ignore;
    n = rate * a->dt + a->integral;
    if (n < 0.0f) {
        n = 0.0f;
    }
    a->integral = n;
    return n;
}

static void erracc_reset(ce_erracc *a)
{
    a->integral = 0.0f;
}

/* ============================================================ interpolation */

float ce_etb_interp_clamped(float x1, float y1, float x2, float y2, float x)
{
    float a, b;

    /* "note how we assume order of x1 and x2 here!" */
    if (x <= x1) {
        return y1;
    }
    if (x >= x2) {
        return y2;
    }
    a = (y1 - y2) / (x1 - x2);
    b = y1 - a * x1;
    return a * x + b;
}

/* priv::getBin */
static void get_bin(float value, const float *bins, int n, int *idx, float *frac)
{
    int i;
    float low, high;

    if (ce_fisnan(value) || value <= bins[0]) {
        *idx = 0;
        *frac = 0.0f;
        return;
    }
    if (value >= bins[n - 1]) {
        *idx = n - 2;
        *frac = 1.0f;
        return;
    }
    for (i = 0; i < n - 1; i++) {
        if (bins[i + 1] > value) {
            break;
        }
    }
    low = bins[i];
    high = bins[i + 1];
    *idx = i;
    *frac = (value - low) / (high - low);
}

static float linterp(float low, float high, float frac)
{
    return high * frac + low * (1.0f - frac);
}

float ce_etb_interp2d(float x, const float *bins, const float *values, int n)
{
    int idx;
    float frac;

    get_bin(x, bins, n, &idx, &frac);
    return linterp(values[idx], values[idx + 1], frac);
}

float ce_etb_interp3d(const float *table, int rows, int cols, const float *row_bins,
                      float y, const float *col_bins, float x)
{
    int ri, ci;
    float rf, cf, ll, ul, lr, ur, left, right;

    get_bin(y, row_bins, rows, &ri, &rf);
    get_bin(x, col_bins, cols, &ci, &cf);
    ll = table[ri * cols + ci];
    ul = table[(ri + 1) * cols + ci];
    lr = table[ri * cols + ci + 1];
    ur = table[(ri + 1) * cols + ci + 1];
    left = linterp(ll, ul, rf);
    right = linterp(lr, ur, rf);
    return linterp(left, right, cf);
}

/* pedal -> throttle target: Map3D<..., uint8_t, uint8_t, uint8_t>; rpm bins are x100 */
float ce_etb_pedal_table(const void *vcfg, float rpm, float pedal)
{
    const ce_etb_cfg *c = (const ce_etb_cfg *)vcfg;
    float t[CE_PEDAL_SIZE * CE_PEDAL_RPM_SIZE];
    float rb[CE_PEDAL_SIZE], cb[CE_PEDAL_RPM_SIZE];
    int r, k;

    for (r = 0; r < CE_PEDAL_SIZE; r++) {
        rb[r] = (float)c->pedal_bins[r];
        for (k = 0; k < CE_PEDAL_RPM_SIZE; k++) {
            t[r * CE_PEDAL_RPM_SIZE + k] = (float)c->pedal_table[r][k];
        }
    }
    for (k = 0; k < CE_PEDAL_RPM_SIZE; k++) {
        cb[k] = (float)c->pedal_rpm_bins[k];
    }
    return ce_etb_interp3d(t, CE_PEDAL_SIZE, CE_PEDAL_RPM_SIZE, rb, pedal * 1.0f, cb,
                           rpm * (1.0f / 100.0f)) * 1.0f;
}

/* throttle 2 trim: Map3D<..., int8_t, uint8_t, uint8_t>; table x0.1, rpm bins x100 */
float ce_etb_trim_table(const void *vcfg, float rpm, float target)
{
    const ce_etb_cfg *c = (const ce_etb_cfg *)vcfg;
    float t[CE_ETB2_TRIM_SIZE * CE_ETB2_TRIM_RPM_SIZE];
    float rb[CE_ETB2_TRIM_SIZE], cb[CE_ETB2_TRIM_RPM_SIZE];
    int r, k;

    for (r = 0; r < CE_ETB2_TRIM_SIZE; r++) {
        rb[r] = (float)c->t2_tps_bins[r];
        for (k = 0; k < CE_ETB2_TRIM_RPM_SIZE; k++) {
            t[r * CE_ETB2_TRIM_RPM_SIZE + k] = (float)c->t2_trim[r][k];
        }
    }
    for (k = 0; k < CE_ETB2_TRIM_RPM_SIZE; k++) {
        cb[k] = (float)c->t2_rpm_bins[k];
    }
    return ce_etb_interp3d(t, CE_ETB2_TRIM_SIZE, CE_ETB2_TRIM_RPM_SIZE, rb, target * 1.0f,
                           cb, rpm * (1.0f / 100.0f)) * (1.0f / 10.0f);
}

/* traction control ETB drop: Map3D<SLIP, SPEED, int8_t, uint16_t, uint8_t>, the slip bins x100 */
static float tc_drop_table(const ce_etb_cfg *c, float slip, float speed)
{
    float t[CE_TC_SPEED_SIZE * CE_TC_SLIP_SIZE];
    float rb[CE_TC_SPEED_SIZE], cb[CE_TC_SLIP_SIZE];
    int r, k;

    for (r = 0; r < CE_TC_SPEED_SIZE; r++) {
        rb[r] = (float)c->tc_speed_bins[r];
        for (k = 0; k < CE_TC_SLIP_SIZE; k++) {
            t[r * CE_TC_SLIP_SIZE + k] = (float)c->tc_drop[r][k];
        }
    }
    for (k = 0; k < CE_TC_SLIP_SIZE; k++) {
        cb[k] = (float)c->tc_slip_bins[k];
    }
    return ce_etb_interp3d(t, CE_TC_SPEED_SIZE, CE_TC_SLIP_SIZE, rb, speed * 1.0f, cb,
                           slip * 100.0f) * 1.0f;
}

/* ============================================================ limp (ETB part) */

void ce_etb_limp_init(ce_etb_limp *l)
{
    l->allow_etb = P_TRUE;
    l->etb_reason = CE_LIMP_NONE;
    l->fault_rev_limit = 0x7FFFFFFF;
    l->rev_limit_reason = CE_LIMP_NONE;
    l->fatal = P_FALSE;
}

/* Clearable::clear keeps the first reason */
static void limp_clear_etb(ce_etb_limp *l, int reason)
{
    if (l->allow_etb) {
        l->allow_etb = P_FALSE;
        l->etb_reason = reason;
    }
}

/* "Only allow decreasing the limit: aka uses the limit of the worst fault to yet occur" */
static void limp_fault_rev_limit(ce_etb_limp *l, p_s32 limit, int reason)
{
    if (limit < l->fault_rev_limit) {
        l->fault_rev_limit = limit;
        l->rev_limit_reason = reason;
    }
}

void ce_etb_limp_jammed(ce_etb_limp *l)
{
    limp_clear_etb(l, CE_LIMP_ETB_PROBLEM);
    limp_fault_rev_limit(l, 1500, CE_LIMP_JAM_REVLIM);
}

void ce_etb_limp_fatal(ce_etb_limp *l)
{
    limp_clear_etb(l, CE_LIMP_FATAL);
    l->fatal = P_TRUE;
    limp_fault_rev_limit(l, 0, CE_LIMP_FATAL_REVLIM);
}

p_bool ce_etb_limp_allow(const ce_etb_limp *l, p_bool ignore_jam_protection)
{
    return (l->allow_etb || ignore_jam_protection) ? P_TRUE : P_FALSE;
}

/* ============================================================ controller */

static int function_to_slot(int f)
{
    switch (f) {
    case CE_DC_THROTTLE1: return CE_POS_TPS1;
    case CE_DC_THROTTLE2: return CE_POS_TPS2;
    case CE_DC_IDLE:      return CE_POS_IDLE;
    case CE_DC_WASTEGATE: return CE_POS_WASTEGATE;
    default:              return -1;
    }
}

p_bool ce_etb_is_etb_mode(const ce_etb *e)
{
    return (e->function == CE_DC_THROTTLE1 || e->function == CE_DC_THROTTLE2)
               ? P_TRUE : P_FALSE;
}

void ce_etb_create(ce_etb *e, int index, const ce_etb_cfg *cfg, ce_etb_limp *limp)
{
    memset(e, 0, sizeof(*e));
    e->cfg = cfg;
    e->sens = NULL;
    e->limp = limp;
    e->motor = NULL;
    e->function = CE_DC_NONE;
    e->pos_slot = -1;
    e->pedal_fn = NULL;
    e->pedal_ctx = NULL;
    e->trim_fn = NULL;
    e->trim_ctx = NULL;
    if (index == 1) {
        e->trim_fn = ce_etb_trim_table;     /* EtbController2 */
        e->trim_ctx = cfg;
    }
    e->state = CE_ETBS_UNINITIALIZED;
    e->auto_a = 8.0f;                       /* "set to correct order of magnitude starting points" */
    e->auto_tu = 0.1f;
    e->ac_phase = CE_AC_STOPPED;
    e->pid.par = NULL;
    ce_fpid_init(&e->pid, NULL);
    e->pid.reset_counter = 0;
}

void ce_etb_set_pedal_map(ce_etb *e, ce_etb_map_fn fn, const void *ctx)
{
    e->pedal_fn = fn;
    e->pedal_ctx = ctx;
}

void ce_etb_set_trim_map(ce_etb *e, ce_etb_map_fn fn, const void *ctx)
{
    e->trim_fn = fn;
    e->trim_ctx = ctx;
}

p_bool ce_etb_init(ce_etb *e, const ce_etb_env *env, int function, ce_dcm *motor,
                   const ce_pidcfg *pid, ce_etb_map_fn pedal_fn, const void *pedal_ctx)
{
    e->state = CE_ETBS_IN_INIT;
    if (function == CE_DC_NONE) {
        /* "if not configured, don't init." */
        e->state = CE_ETBS_NOT_ETB;
        e->etbErrorCode = (p_s8)CE_ETBST_NOT_CONFIGURED;
        return P_FALSE;
    }

    e->function = function;
    e->pos_slot = function_to_slot(function);

    /* "If we are a throttle, require redundant TPS sensor" */
    if (ce_etb_is_etb_mode(e)) {
        /* "If no sensor is configured for this throttle, skip initialization." */
        if (!env->pos[e->pos_slot].present) {
            e->etbErrorCode = (p_s8)CE_ETBST_TPS_ERROR;
            return P_FALSE;
        }
        if (!env->board_allows_no_pps && !env->pos[e->pos_slot].redundant) {
            e->etbErrorCode = (p_s8)CE_ETBST_REDUNDANCY;
            return P_FALSE;
        }
    }

    e->motor = motor;
    e->pedal_fn = pedal_fn;
    e->pedal_ctx = pedal_ctx;

    ce_fpid_init(&e->pid, pid);
    if (ce_etb_is_etb_mode(e)) {
        e->pid.i_term_min = (float)e->cfg->iterm_min;
        e->pid.i_term_max = (float)e->cfg->iterm_max;
    } else {
        /* "Some defaults from setDefaultEtbParameters(), find better values for EWG and
         * Idle or add config options" */
        e->pid.i_term_min = -30.0f;
        e->pid.i_term_max = 30.0f;
    }

    /* "Ignore 3% position error before complaining" */
    e->target_err.ignore = 3.0f;
    e->target_err.dt = 1.0f / (float)CE_ETB_LOOP_HZ;
    /* ErrorAccumulator::init sets only the threshold and dt: the integral survives a
     * re-init (ce_etb_create zeroes it); ce_etb_reset clears it as rusEFI's reset() does */

    e->state = CE_ETBS_SUCCESSFUL_INIT;
    return P_TRUE;
}

void ce_etb_reset(ce_etb *e)
{
    e->should_reset_pid = P_TRUE;
    e->etbTpsErrorCounter = 0;
    e->etbPpsErrorCounter = 0;
    e->reset_count++;
}

void ce_etb_set_idle_position(ce_etb *e, float pos)
{
    e->idle_position = pos;
}

void ce_etb_set_wastegate_position(ce_etb *e, float pos)
{
    e->m_wastegatePosition = pos;
}

void ce_etb_set_lua_adjustment(ce_etb *e, const ce_etb_env *env, float adj)
{
    e->luaAdjustment = adj;
    tmr_reset(&e->lua_tmr, env->now_us);
}

/* positive adjustment opens TPS, negative closes TPS */
float ce_etb_get_lua_adjustment(const ce_etb *e, p_u32 now_us)
{
    /* "If the lua position hasn't been set in 0.2 second, don't adjust! This avoids a
     * stuck throttle due to hung/rogue/etc Lua script" */
    if (tmr_seconds(&e->lua_tmr, now_us) > 0.2f) {
        return 0.0f;
    }
    return e->luaAdjustment;
}

p_bool ce_etb_observe(ce_etb *e, const ce_etb_env *env, float *out)
{
    ce_res r;

    if (e->pos_slot < 0) {
        r = ce_res_err(CE_SR_UNKNOWN);   /* Sensor::get(Invalid) */
    } else {
        r = env->pos[e->pos_slot].val;
    }
    e->validPlantPosition = r.ok;
    *out = r.v;
    return r.ok;
}

float ce_etb_sanitized_pedal(const ce_etb_env *env)
{
    /* "If the pedal has failed, just use 0 position. This is safer than disabling
     * throttle control - we can at least push the throttle closed and let the engine
     * idle." */
    float p = env->pedal.val.ok ? env->pedal.val.v : 0.0f;
    return clamp_pct(p);
}

static p_bool setpoint_etb(ce_etb *e, const ce_etb_env *env, float *out)
{
    const ce_etb_cfg *c = e->cfg;
    float pedal, rpm, pre_board, idle_pos, idle_add, target, lim_start, min_pos, max_pos;

    /* "Autotune runs with 50% target position" */
    if (e->is_autotune) {
        *out = 50.0f;
        return P_TRUE;
    }
    /* "If the pedal map hasn't been set, we can't provide a setpoint." */
    if (e->pedal_fn == NULL) {
        e->state = CE_ETBS_NO_PEDAL;
        return P_FALSE;
    }

    pedal = ce_etb_sanitized_pedal(env);
    rpm = env->rpm;

    pre_board = e->pedal_fn(e->pedal_ctx, rpm, pedal);
    e->etbCurrentTarget = env->board_adjust != NULL ? env->board_adjust(pre_board) : pre_board;
    e->boardEtbAdjustment = e->etbCurrentTarget - pre_board;

    idle_pos = clamp_pct(e->idle_position);
    idle_add = 0.01f * c->idle_range * idle_pos;   /* PERCENT_DIV * range * position */

    /* "Interpolate so that the idle adder just 'compresses' the throttle's range upward.
     * [0, 100] -> [idle, 100]" */
    e->targetWithIdlePosition = ce_etb_interp_clamped(0.0f, idle_add, 100.0f, 100.0f,
                                                      e->etbCurrentTarget);

    target = e->targetWithIdlePosition + ce_etb_get_lua_adjustment(e, env->now_us);
    /* "just an additional logging data point" */
    e->adjustedEtbTarget = target;

    /* EFI_ANTILAG_SYSTEM: "The anti-lag state can still reflect the previous cycle when
     * the pedal fails." */
    if (env->antilag_condition && env->pedal.val.ok && env->driver_intent.ok) {
        target += (float)c->als_etb_add;
    }

    e->tcEtbDrop = f2s8(tc_drop_table(c, env->wheel_slip, env->vehicle_speed));

    /* "Apply any adjustment that this throttle alone needs. Clamped to +-10 to prevent
     * anything too wild" */
    e->trim = clampf(e->trim_fn != NULL ? e->trim_fn(e->trim_ctx, rpm, target) : 0.0f,
                     -10.0f, 10.0f);
    target += e->trim + (float)e->tcEtbDrop;

    /* "Clamp before rev limiter to avoid ineffective rev limit due to crazy out of range
     * position target" */
    target = clamp_pct(target);

    /* "Lastly, apply ETB rev limiter" */
    lim_start = (float)c->rev_limit_start;
    if (c->rev_limit_start != 0) {
        float fully_limited = lim_start + (float)c->rev_limit_range;
        float before = target;

        /* "Linearly taper throttle to closed from the limit across the range" */
        target = ce_etb_interp_clamped(lim_start, target, fully_limited, 0.0f, rpm);
        /* "rev limit active if the position was changed by rev limiter" */
        e->etbRevLimitActive = ce_fabs(target - before) > 0.1f;
    } else {
        /* "limiter turned off: nothing is limited" */
        e->etbRevLimitActive = P_FALSE;
    }

    min_pos = (float)c->min_position * (1.0f / 10.0f);
    /* "Keep the throttle just barely off the lower stop, and less than the user-configured
     * maximum. Don't allow max position over 100" */
    max_pos = (float)c->max_position;
    if (max_pos > 100.0f) {
        max_pos = 100.0f;
    }
    target = clampf(target, min_pos, max_pos);
    e->m_adjustedTarget = target;
    *out = target;
    return P_TRUE;
}

p_bool ce_etb_setpoint(ce_etb *e, const ce_etb_env *env, float *out)
{
    switch (e->function) {
    case CE_DC_THROTTLE1:
    case CE_DC_THROTTLE2:
        return setpoint_etb(e, env, out);
    case CE_DC_IDLE:
        /* "VW ETB idle mode uses an ETB only for idle ..., so we directly control the
         * throttle with the idle position." */
        *out = clamp_pct(e->idle_position);
        return P_TRUE;
    case CE_DC_WASTEGATE:
        *out = clamp_pct(e->m_wastegatePosition + ce_etb_get_lua_adjustment(e, env->now_us));
        return P_TRUE;
    default:
        return P_FALSE;
    }
}

float ce_etb_open_loop(ce_etb *e, float target)
{
    const ce_etb_cfg *c = e->cfg;

    /* "Don't apply open loop for idle valve, only real ETB or wastegate" */
    switch (e->function) {
    case CE_DC_THROTTLE1:
    case CE_DC_THROTTLE2:
        e->etbFeedForward = ce_etb_interp2d(target, c->bias_bins, c->bias_values,
                                            CE_ETB_BIAS_LEN);
        break;
    case CE_DC_WASTEGATE: {
        float b[CE_ETB_BIAS_LEN], v[CE_ETB_BIAS_LEN];
        int i;
        for (i = 0; i < CE_ETB_BIAS_LEN; i++) {
            b[i] = (float)c->wg_bias_bins[i];
            v[i] = (float)c->wg_bias_values[i] * (1.0f / 100.0f);  /* scaled_channel 0.01 */
        }
        e->etbFeedForward = ce_etb_interp2d(target, b, v, CE_ETB_BIAS_LEN);
        break;
    }
    default:
        e->etbFeedForward = 0.0f;
        break;
    }
    return e->etbFeedForward;
}

/* Reset when the throttle was not commanded: time then is not jam time. jamDetected is
 * left alone: after a jam the limp manager keeps the throttle disabled, and the indicator
 * has to stay on while the position error remains. */
static void reset_jam_timer(ce_etb *e, p_u32 now)
{
    tmr_reset(&e->jam_tmr, now);
    e->jamTimer = 0.0f;
}

void ce_etb_check_jam(ce_etb *e, const ce_etb_env *env, float setpoint, float obs)
{
    const ce_etb_cfg *c = e->cfg;
    float abs_err = ce_fabs(setpoint - obs);
    float threshold = (float)c->jam_threshold;
    float timeout = (float)c->jam_timeout * (1.0f / 50.0f);     /* x0.02 s */

    if (c->jam_threshold != 0 && c->jam_timeout != 0) {
        if (abs_err > threshold && env->ign_on) {
            if (tmr_has_elapsed_sec(&e->jam_tmr, env->now_us, timeout)) {
                /* rusEFI: "ETB is jammed!" */
                e->jamDetected = P_TRUE;
                ce_etb_limp_jammed(e->limp);
            }
        } else {
            tmr_reset(&e->jam_tmr, env->now_us);
            e->jamDetected = P_FALSE;
        }
        e->jamTimer = tmr_seconds(&e->jam_tmr, env->now_us);
    }
}

/* Åström-Hägglund relay autotune: bang-bang output, measure the oscillation */
static float closed_loop_autotune(ce_etb *e, const ce_etb_env *env, float target, float actual)
{
    p_bool is_positive = actual > target;
    float amplitude = 20.0f;

    /* "End of cycle - record & reset" */
    if (!is_positive && e->last_is_positive) {
        float tu = tmr_seconds_and_reset(&e->cycle_tmr, env->now_us);
        float a = e->max_cycle_tps - e->min_cycle_tps;
        const float alpha = 0.05f;
        float b, den, ku, kp, ki, kd;

        /* "Filter - it's pretty noisy since the ultimate period is not very many loop
         * periods" */
        e->auto_a = alpha * a + (1.0f - alpha) * e->auto_a;
        e->auto_tu = alpha * tu + (1.0f - alpha) * e->auto_tu;

        e->min_cycle_tps = 100.0f;
        e->max_cycle_tps = 0.0f;

        /* "Amplitude of input (duty cycle %)" */
        b = 2.0f * amplitude;
        /* "Ultimate gain per A-H relay tuning rule" (guard: no division by zero) */
        den = CE_PI * e->auto_a;
        ku = den > 0.0f ? 4.0f * b / den : 0.0f;

        /* "somewhere near the 'no overshoot' and 'some overshoot' flavors of
         * Ziegler-Nichols" */
        kp = 0.35f * ku;
        ki = e->auto_tu > 0.0f ? 0.25f * ku / e->auto_tu : 0.0f;
        kd = 0.08f * ku * e->auto_tu;

        /* "Publish to TS state. Every 5 cycles (of the throttle), cycle to the next
         * value" */
        if (env->ts != NULL && env->ts->set != NULL) {
            if (e->autotune_counter >= 5) {
                e->autotune_counter = 0;
                e->autotune_param = (p_u8)((e->autotune_param + 1) % 3);  /* P-I-D */
            }
            e->autotune_counter++;
            switch (e->autotune_param) {
            case 0: env->ts->set(env->ts->ctx, CE_TSCAL_ETB_KP, kp); break;
            case 1: env->ts->set(env->ts->ctx, CE_TSCAL_ETB_KI, ki); break;
            default: env->ts->set(env->ts->ctx, CE_TSCAL_ETB_KD, kd); break;
            }
        }
        /* rusEFI TODO: directly update PID settings in engineConfiguration */
    }
    e->last_is_positive = is_positive;

    /* "Find the min/max of each cycle" */
    if (actual < e->min_cycle_tps) {
        e->min_cycle_tps = actual;
    }
    if (actual > e->max_cycle_tps) {
        e->max_cycle_tps = actual;
    }
    /* "Bang-bang control the output to induce oscillation" */
    return amplitude * (is_positive ? -1.0f : 1.0f);
}

float ce_etb_closed_loop(ce_etb *e, const ce_etb_env *env, float target, float obs)
{
    if (e->pid.par == NULL) {
        return 0.0f;      /* rusEFI would dereference a null pid_s here */
    }
    if (e->should_reset_pid) {
        ce_fpid_reset(&e->pid);
        e->should_reset_pid = P_FALSE;
    }
    if (e->is_autotune) {
        e->state = CE_ETBS_AUTOTUNE;
        erracc_reset(&e->target_err);
        reset_jam_timer(e, env->now_us);
        return closed_loop_autotune(e, env, target, obs);
    } else {
        float dt;

        ce_etb_check_jam(e, env, target, obs);
        e->integralError = erracc_accumulate(&e->target_err, target - obs);
        dt = tmr_seconds_and_reset(&e->cycle_tmr, env->now_us);
        e->m_lastPidDtMs = dt * 1000.0f;
        /* "Normal case - use PID to compute closed loop part" */
        return ce_fpid_out(&e->pid, target, obs, dt);
    }
}

/* The duty channel shows what the motor is driven with, which is 0 while it is disabled */
static void report_duty(ce_etb *e, float duty)
{
    e->duty_pct = duty;
}

void ce_etb_set_output(ce_etb *e, const ce_etb_env *env, p_bool valid, float value)
{
    p_bool enabled;

    if (e->motor == NULL) {
        e->state = CE_ETBS_NO_MOTOR;
        report_duty(e, 0.0f);
        return;
    }
    if (!ce_etb_is_etb_mode(e)) {
        /* "technical debt: non-ETB usages of DC motor are still mixed into ETB controller?
         * limp and pause apply to throttles only, a valid output is required by every
         * actuator" */
        if (valid) {
            e->state = CE_ETBS_NOT_ETB;
            enabled = P_TRUE;
        } else {
            e->state = CE_ETBS_NO_OUTPUT;
            enabled = P_FALSE;
        }
    } else if (!ce_etb_limp_allow(e->limp, env->ignore_jam_protection)) {
        e->state = CE_ETBS_LIMP_PROHIBITED;
        enabled = P_FALSE;
    } else if (e->cfg->pause) {
        e->state = CE_ETBS_PAUSED;
        enabled = P_FALSE;
    } else if (!valid) {
        e->state = CE_ETBS_NO_OUTPUT;
        enabled = P_FALSE;
    } else {
        e->state = CE_ETBS_ACTIVE;
        enabled = P_TRUE;
    }

    ce_dcm_set_batt(e->motor, env->batt_v, env->batt_ok);
    /* "Output to motor only with a valid output; a throttle also has to be allowed and
     * not paused." */
    if (enabled) {
        /* ETB_PERCENT_TO_DUTY: clamps -100% .. 100% to +-0.9 */
        float duty = clampf(0.01f * value, -ETB_DUTY_LIMIT, ETB_DUTY_LIMIT);
        ce_dcm_enable(e->motor);
        ce_dcm_set(e->motor, duty);
        report_duty(e, value);
    } else {
        /* "Otherwise disable the motor." Nothing is driven, whatever was requested. */
        ce_dcm_disable(e->motor, "no-ETB");
        report_duty(e, 0.0f);
        reset_jam_timer(e, env->now_us);
    }
}

/* EtbController::checkStatus: P_TRUE if OK, P_FALSE if the motor should be disabled */
static p_bool check_status(ce_etb *e, const ce_etb_env *env)
{
    int reason = CE_ETBST_NONE;

    if (!ce_etb_is_etb_mode(e)) {
        /* "no validation for h-bridge or idle mode" */
        return P_TRUE;
    }

    /* "Only allow autotune with stopped engine, and on the first throttle" */
    e->is_autotune = (!(env->rpm > 0.0f) && env->auto_tune
                      && e->function == CE_DC_THROTTLE1) ? P_TRUE : P_FALSE;

    if (!e->is_autotune && env->sensors_should_work) {
        p_bool tps_error = !(e->pos_slot >= 0 && env->pos[e->pos_slot].val.ok);
        p_bool pps_error = !env->pedal.val.ok;

        /* "If we have an error that's new, increment the counter" */
        if (tps_error && !e->had_tps_error && e->etbTpsErrorCounter < 0xFFFFu) {
            e->etbTpsErrorCounter++;     /* deviation: saturates instead of wrapping */
        }
        e->had_tps_error = tps_error;
        if (pps_error && !e->had_pps_error && e->etbPpsErrorCounter < 0xFFFFu) {
            e->etbPpsErrorCounter++;
        }
        e->had_pps_error = pps_error;
    } else {
        /* "Either sensors are expected to not work, or autotune is running, so reset the
         * error counter" */
        e->etbTpsErrorCounter = 0;
        e->etbPpsErrorCounter = 0;
    }

    if (e->etbTpsErrorCounter > CE_ETB_INTERMITTENT_LIMIT) {
        reason = CE_ETBST_INTERMITTENT_TPS;
    } else if (e->cfg->disable_when_stopped && !env->engine_moved_recently
               && !env->auto_tune) {
        reason = CE_ETBST_ENGINE_STOPPED;
    } else if (e->etbPpsErrorCounter > CE_ETB_INTERMITTENT_LIMIT) {
        reason = CE_ETBST_INTERMITTENT_PPS;
    } else if (env->lua_disable_etb) {
        reason = CE_ETBST_LUA;
    } else if (!ce_etb_limp_allow(e->limp, env->ignore_jam_protection)) {
        reason = CE_ETBST_JAM_DETECTED;
    } else if (!env->board_allows_no_pps && !env->pedal.redundant) {
        reason = CE_ETBST_REDUNDANCY;
    }
    e->etbErrorCode = (p_s8)reason;
    return reason == CE_ETBST_NONE ? P_TRUE : P_FALSE;
}

/* EtbController::update, with ClosedLoopController::update inlined */
static void base_update(ce_etb *e, const ce_etb_env *env)
{
    p_bool ok;
    float sp = 0.0f, obs = 0.0f, ff, cl, out = 0.0f;

    /* "If we didn't get initialized, fail fast" */
    if (e->motor == NULL) {
        e->state = CE_ETBS_FAIL_FAST;
        return;
    }
    if (!check_status(e, env)) {
        /* "If engine is stopped and so configured, skip the ETB update entirely. This is
         * quieter and pulls less power than leaving it on all the time" */
        ce_dcm_disable(e->motor, "etb status");
        report_duty(e, 0.0f);
        reset_jam_timer(e, env->now_us);
        return;
    }

    /* ClosedLoopController::getOutput: setpoint, plant, open loop, closed loop */
    ok = ce_etb_setpoint(e, env, &sp);
    if (ok) {
        ok = ce_etb_observe(e, env, &obs);
    }
    if (ok) {
        ff = ce_etb_open_loop(e, sp);
        cl = ce_etb_closed_loop(e, env, sp, obs);
        out = ff + cl;
    }
    ce_etb_set_output(e, env, ok, out);

    if (ce_etb_is_etb_mode(e) && !e->validPlantPosition) {
        e->etbErrorCode = (p_s8)CE_ETBST_TPS_ERROR;
    }
}

/* ---- bench test, auto calibration (EtbImpl) ---- */

void ce_etb_bench_start(ce_etb *e, const ce_etb_env *env)
{
    if (e->motor == NULL) {
        return;   /* "ETB bench test: no motor configured" */
    }
    if (e->function != CE_DC_THROTTLE1 && e->function != CE_DC_THROTTLE2) {
        return;   /* "ETB bench test: not a throttle" */
    }
    ce_dcm_set_batt(e->motor, env->batt_v, env->batt_ok);
    ce_dcm_set(e->motor, 0.5f);
    ce_dcm_enable(e->motor);
    tmr_reset(&e->bench_tmr, env->now_us);
    e->bench_active = P_TRUE;
}

void ce_etb_autocal(ce_etb *e, p_bool report_to_ts)
{
    /* "Only auto calibrate throttles" */
    if (e->function == CE_DC_THROTTLE1 || e->function == CE_DC_THROTTLE2
        || e->function == CE_DC_WASTEGATE) {
        e->ac_to_ts = report_to_ts;
        e->ac_phase = CE_AC_START;
    }
}

static int cal_mode_pri_min(int f)
{
    return f == CE_DC_THROTTLE1 ? CE_TSCAL_TPS1_MIN : f == CE_DC_THROTTLE2 ? CE_TSCAL_TPS2_MIN
           : f == CE_DC_WASTEGATE ? CE_TSCAL_EWG_POS_MIN : CE_TSCAL_NONE;
}

static int cal_mode_pri_max(int f)
{
    return f == CE_DC_THROTTLE1 ? CE_TSCAL_TPS1_MAX : f == CE_DC_THROTTLE2 ? CE_TSCAL_TPS2_MAX
           : f == CE_DC_WASTEGATE ? CE_TSCAL_EWG_POS_MAX : CE_TSCAL_NONE;
}

static int cal_mode_sec_min(int f)
{
    return f == CE_DC_THROTTLE1 ? CE_TSCAL_TPS1_SEC_MIN
           : f == CE_DC_THROTTLE2 ? CE_TSCAL_TPS2_SEC_MIN : CE_TSCAL_NONE;
}

static int cal_mode_sec_max(int f)
{
    return f == CE_DC_THROTTLE1 ? CE_TSCAL_TPS1_SEC_MAX
           : f == CE_DC_THROTTLE2 ? CE_TSCAL_TPS2_SEC_MAX : CE_TSCAL_NONE;
}

static void ts_set(const ce_etb_env *env, int mode, float v)
{
    if (env->ts != NULL && env->ts->set != NULL) {
        env->ts->set(env->ts->ctx, mode, v);
    }
}

static p_bool ts_idle(const ce_etb_env *env)
{
    if (env->ts != NULL && env->ts->idle != NULL) {
        return env->ts->idle(env->ts->ctx);
    }
    return P_TRUE;
}

static int do_autocal(ce_etb *e, const ce_etb_env *env, int phase)
{
    int f = e->function;
    const ce_etb_pos *pos = e->pos_slot >= 0 ? &env->pos[e->pos_slot] : NULL;

    /* "Don't allow if engine is running!" */
    if (env->rpm > 0.0f) {
        return CE_AC_STOPPED;       /* "ERROR: Not while RPM" */
    }
    if (e->motor == NULL) {
        return CE_AC_STOPPED;       /* "ERROR: No DC motor" */
    }
    ce_dcm_set_batt(e->motor, env->batt_v, env->batt_ok);
    e->etbErrorCode = (p_s8)CE_ETBST_AUTOCALIBRATE;

    switch (phase) {
    case CE_AC_START:
        /* "Open the throttle" */
        ce_dcm_set(e->motor, 0.5f);
        ce_dcm_enable(e->motor);
        return CE_AC_OPEN;
    case CE_AC_OPEN:
        if (tmr_has_elapsed_ms(&e->ac_tmr, env->now_us, 1000.0f)) {
            /* "Capture open position" */
            e->prim_max = pos != NULL ? pos->raw_pri : 0.0f;
            e->sec_max = (pos != NULL && f != CE_DC_WASTEGATE) ? pos->raw_sec : 0.0f;
            /* "Next: close the throttle" */
            ce_dcm_set(e->motor, -0.5f);
            return CE_AC_CLOSE;
        }
        break;
    case CE_AC_CLOSE:
        if (tmr_has_elapsed_ms(&e->ac_tmr, env->now_us, 1000.0f)) {
            /* "Capture closed position" */
            e->prim_min = pos != NULL ? pos->raw_pri : 0.0f;
            e->sec_min = (pos != NULL && f != CE_DC_WASTEGATE) ? pos->raw_sec : 0.0f;

            /* "Disable the motor, we're done" */
            ce_dcm_disable(e->motor, "autotune");

            /* "Check that the calibrate actually moved the throttle" */
            if (ce_fabs(e->prim_max - e->prim_min) < 0.5f) {
                /* firmwareError: "Auto calibrate failed, check your wiring!" */
                e->fw_error = CE_ETB_ERR_AUTOCAL;
                ce_etb_limp_fatal(e->limp);
                return CE_AC_STOPPED;
            }
            if (!e->ac_to_ts) {
                /* "configuration on ECU side is in ADC, TS sees Volts" */
                ce_etb_senscfg *s = e->sens;
                if (s != NULL) {
                    if (f == CE_DC_THROTTLE1) {
                        s->tps1_min = (p_s16)ce_volts_to_adc10(e->prim_min);
                        s->tps1_max = (p_s16)ce_volts_to_adc10(e->prim_max);
                        s->tps1_sec_min = (p_s16)ce_volts_to_adc10(e->sec_min);
                        s->tps1_sec_max = (p_s16)ce_volts_to_adc10(e->sec_max);
                    } else if (f == CE_DC_THROTTLE2) {
                        s->tps2_min = (p_s16)ce_volts_to_adc10(e->prim_min);
                        s->tps2_max = (p_s16)ce_volts_to_adc10(e->prim_max);
                        s->tps2_sec_min = (p_s16)ce_volts_to_adc10(e->sec_min);
                        s->tps2_sec_max = (p_s16)ce_volts_to_adc10(e->sec_max);
                    } else if (f == CE_DC_WASTEGATE) {
                        s->wg_closed_v = e->prim_min;
                        s->wg_open_v = e->prim_max;
                    }
                }
                return CE_AC_STOPPED;
            }
            /* "Next: start transmitting results" */
            if (env->ts == NULL) {
                return CE_AC_STOPPED;
            }
            ts_set(env, cal_mode_pri_max(f), e->prim_max);
            return CE_AC_TX_PRI_MAX;
        }
        break;
    case CE_AC_TX_PRI_MAX:
        if (ts_idle(env)) {
            ts_set(env, cal_mode_pri_min(f), e->prim_min);
            return CE_AC_TX_PRI_MIN;
        }
        break;
    case CE_AC_TX_PRI_MIN:
        if (ts_idle(env)) {
            ts_set(env, cal_mode_sec_max(f), e->sec_max);
            /* "No secondary sensor?" */
            if (ts_idle(env)) {
                return CE_AC_STOPPED;
            }
            return CE_AC_TX_SEC_MAX;
        }
        break;
    case CE_AC_TX_SEC_MAX:
        if (ts_idle(env)) {
            ts_set(env, cal_mode_sec_min(f), e->sec_min);
            return CE_AC_TX_SEC_MIN;
        }
        break;
    case CE_AC_TX_SEC_MIN:
        if (ts_idle(env)) {
            return CE_AC_STOPPED;   /* "Done!" */
        }
        break;
    default:
        break;
    }
    /* "by default, stay in the same phase" */
    return phase;
}

void ce_etb_update(ce_etb *e, const ce_etb_env *env)
{
    tmr_age(&e->jam_tmr, env->now_us);
    tmr_age(&e->cycle_tmr, env->now_us);
    tmr_age(&e->lua_tmr, env->now_us);
    tmr_age(&e->ac_tmr, env->now_us);
    tmr_age(&e->bench_tmr, env->now_us);

    if (e->bench_active) {
        if (tmr_has_elapsed_ms(&e->bench_tmr, env->now_us, 300.0f)) {
            if (e->motor != NULL) {
                ce_dcm_disable(e->motor, "bench test");
            }
            e->bench_active = P_FALSE;
        }
    } else if (e->ac_phase != CE_AC_STOPPED) {
        int next = do_autocal(e, env, e->ac_phase);

        /* "if we changed phase, reset the phase timer" */
        if (e->ac_phase != next) {
            tmr_reset(&e->ac_tmr, env->now_us);
            e->ac_phase = next;
        }
    } else {
        base_update(e, env);
    }
}

/* ============================================================ the pair */

void ce_etbs_create(ce_etbs *s, const ce_etb_cfg *cfg, ce_etb_senscfg *sens)
{
    int i;

    s->cfg = cfg;
    s->sens = sens;
    ce_etb_limp_init(&s->limp);
    for (i = 0; i < CE_ETB_COUNT; i++) {
        ce_etb_create(&s->e[i], i, cfg, &s->limp);
        s->e[i].sens = sens;
        ce_dcm_init(&s->m[i]);
    }
}

int ce_etbs_init(ce_etbs *s, const ce_etb_env *env, p_bool startup)
{
    int i, ret = CE_ETB_OK;
    p_bool any_etb = P_FALSE;

    for (i = 0; i < CE_ETB_COUNT; i++) {
        int func = s->cfg->funcs[i];
        const ce_pidcfg *pid;
        p_bool configured;

        if (func == CE_DC_NONE) {
            /* "do not touch HW pins if function not selected, this way Lua can use DC
             * motor hardware pins directly" */
            continue;
        }
        if (func == CE_DC_GPIO) {
            /* "The H-bridge GPIO driver owns and initializes this DC hardware slot." */
            continue;
        }
        if (ce_dcm_start(&s->m[i], s->cfg->two_wires, s->cfg->dc_inverted,
                         /* etbFreq is int16_t: rusEFI's maxI(100, f) clamps a negative one */
                         (p_u32)(s->cfg->freq < 0 ? 0 : s->cfg->freq)) != 0) {
            ret = CE_ETB_ERR_FREQ;
            ce_etb_limp_fatal(&s->limp);
        }
        pid = func == CE_DC_WASTEGATE ? &s->cfg->ewg : &s->cfg->etb;
        configured = ce_etb_init(&s->e[i], env, func, &s->m[i], pid, ce_etb_pedal_table,
                                 s->cfg);
        if (startup && configured) {
            ce_etb_reset(&s->e[i]);
        }
        if (configured && ce_etb_is_etb_mode(&s->e[i])) {
            any_etb = P_TRUE;
        }
    }
    /* "It's not valid to have a PPS without any ETBs - check that at least one ETB was
     * enabled along with the pedal" */
    if (!any_etb && env->pedal_primary_present) {
        ret = CE_ETB_ERR_NO_ETB;
        ce_etb_limp_fatal(&s->limp);
    }
    return ret;
}

void ce_etbs_update(ce_etbs *s, const ce_etb_env *env)
{
    int i;
    for (i = 0; i < CE_ETB_COUNT; i++) {
        ce_etb_update(&s->e[i], env);
    }
}

void ce_etbs_config_changed(ce_etbs *s, const ce_etb_env *env, const ce_etb_cfg *prev)
{
    int i;

    for (i = 0; i < CE_ETB_COUNT; i++) {
        if (s->cfg->funcs[i] != prev->funcs[i]) {
            return;
        }
    }
    for (i = 0; i < CE_ETB_COUNT; i++) {
        /* EtbController::onConfigurationChange(&previous->etb) */
        if (s->e[i].motor != NULL && !ce_fpid_is_same(&s->e[i].pid, &prev->etb)) {
            s->e[i].should_reset_pid = P_TRUE;
        }
        ce_etbs_init(s, env, P_FALSE);
    }
}

void ce_etbs_set_idle(ce_etbs *s, float pos)
{
    int i;
    for (i = 0; i < CE_ETB_COUNT; i++) {
        ce_etb_set_idle_position(&s->e[i], pos);
    }
}

void ce_etbs_set_wastegate(ce_etbs *s, float pos)
{
    int i;
    for (i = 0; i < CE_ETB_COUNT; i++) {
        ce_etb_set_wastegate_position(&s->e[i], pos);
    }
}

void ce_etbs_set_lua(ce_etbs *s, const ce_etb_env *env, float adj)
{
    int i;
    for (i = 0; i < CE_ETB_COUNT; i++) {
        /* "try to adjust all ETB" */
        if (s->e[i].function == CE_DC_THROTTLE1 || s->e[i].function == CE_DC_THROTTLE2) {
            ce_etb_set_lua_adjustment(&s->e[i], env, adj);
        }
    }
}

void ce_etbs_set_ewg_lua(ce_etbs *s, const ce_etb_env *env, float adj)
{
    int i;
    for (i = 0; i < CE_ETB_COUNT; i++) {
        if (s->e[i].function == CE_DC_WASTEGATE) {
            ce_etb_set_lua_adjustment(&s->e[i], env, adj);
        }
    }
}

void ce_etbs_autocal(ce_etbs *s, int function, p_bool report_to_ts)
{
    int i;
    for (i = 0; i < CE_ETB_COUNT; i++) {
        if (s->e[i].function == function) {
            ce_etb_autocal(&s->e[i], report_to_ts);
        }
    }
}

void ce_etbs_bench(ce_etbs *s, const ce_etb_env *env, int index)
{
    if (index < 0 || index >= CE_ETB_COUNT) {
        return;   /* "ETB bench test: invalid index" */
    }
    ce_etb_bench_start(&s->e[index], env);
}

int ce_etbs_state(const ce_etbs *s, int index)
{
    if (index < 0 || index >= CE_ETB_COUNT) {
        return CE_ETBST_NOT_CONFIGURED;
    }
    return s->e[index].etbErrorCode;
}

/* "todo: do we still need this blinking weirdness? it was a work-around for TS defect
 * somewhere in 2024" */
void ce_etbs_blink(ce_etbs *s, const ce_etb_env *env, p_bool blink_phase, p_bool auto_tune)
{
    int i;

    if (!env->pedal.present) {
        return;
    }
    for (i = 0; i < CE_ETB_COUNT; i++) {
        p_s8 code = s->e[i].etbErrorCode;
        if (code != 0 && auto_tune) {
            code = (p_s8)CE_ETBST_AUTOTUNE;
        }
        s->e[i].etbErrorCodeBlinker = blink_phase ? (p_s8)0 : code;
    }
}

/* root cause: we have poor usability around DC function and h-bridge stepper */
p_bool ce_etbs_pick_etb_or_stepper(const ce_etbs *s)
{
    int i;

    if (!s->cfg->use_hbridges_for_stepper) {
        return P_TRUE;
    }
    for (i = 0; i < CE_ETB_COUNT; i++) {
        if (s->cfg->funcs[i] != CE_DC_NONE) {
            /* "Cannot use H-bridge for stepper while DC function is selected" */
            return P_FALSE;
        }
    }
    return P_TRUE;
}

/* ============================================================ defaults */

/* efiRound(value, precision), rounding half away from zero like roundf */
static float efi_round(float value, float precision)
{
    float a = (float)ce_f2i_round(value / precision) * precision;
    return a;
}

/* setLinearCurve into an integer array; v is the rounded value */
static float lin_curve(int i, int n, float from, float to, float precision)
{
    /* interpolateMsg(0, from, n - 1, to, i) */
    float a = (from - to) / (0.0f - (float)(n - 1));
    float b = from - a * 0.0f;
    return efi_round(a * (float)i + b, precision);
}

/* setRpmBin(array, size, 800, 7000) into a "x100 rpm" byte array */
static void rpm_bins_x100(p_u8 *array, int size)
{
    int i, step;
    float idle = 800.0f, top = 7000.0f;

    array[0] = (p_u8)ce_f2u((float)ce_f2i_round((idle - 150.0f) / 100.0f));
    step = (int)ce_f2i(efi_round((top - idle) / (float)(size - 2), 50.0f) - 150.0f);
    for (i = 1; i < size - 1; i++) {
        array[i] = (p_u8)ce_f2u((float)ce_f2i_round((idle + (float)(step * (i - 1))) / 100.0f));
    }
    array[size - 1] = (p_u8)ce_f2u((float)ce_f2i_round(top / 100.0f));
}

static const float default_bias_bins[CE_ETB_BIAS_LEN] = {
    0.0f, 1.0f, 2.0f, 4.0f, 7.0f, 98.0f, 99.0f, 100.0f
};
static const float default_bias_values[CE_ETB_BIAS_LEN] = {
    -20.0f, -18.0f, -17.0f, 0.0f, 20.0f, 21.0f, 22.0f, 25.0f
};

static void set_default_bias_curve(ce_etb_cfg *c)
{
    int i;
    for (i = 0; i < CE_ETB_BIAS_LEN; i++) {
        c->bias_bins[i] = default_bias_bins[i];
        c->bias_values[i] = default_bias_values[i];
        /* copyArray into the wastegate curve: int8 bins, x0.01 int16 values */
        c->wg_bias_bins[i] = f2s8(default_bias_bins[i]);
        c->wg_bias_values[i] = f2s16_round(default_bias_values[i] * 100.0f);
    }
}

void ce_etb_defaults(ce_etb_cfg *c)
{
    int r, k;

    memset(c, 0, sizeof(*c));
    /* setDefaultEtbParameters */
    c->idle_range = 15.0f;
    for (r = 0; r < CE_PEDAL_SIZE; r++) {
        c->pedal_bins[r] = (p_u8)ce_f2u(lin_curve(r, CE_PEDAL_SIZE, 0.0f, 100.0f, 1.0f));
    }
    rpm_bins_x100(c->pedal_rpm_bins, CE_PEDAL_RPM_SIZE);
    for (r = 0; r < CE_PEDAL_SIZE; r++) {
        for (k = 0; k < CE_PEDAL_RPM_SIZE; k++) {
            c->pedal_table[r][k] = c->pedal_bins[r];
        }
    }
    /* "Default is to run each throttle off its respective hbridge" */
    c->funcs[0] = CE_DC_THROTTLE1;
    c->funcs[1] = CE_DC_THROTTLE2;
    c->freq = CE_ETB_DEFAULT_PWM_HZ;
    c->etb.p = 1.0f;
    c->etb.i = 10.0f;
    c->etb.d = 0.05f;
    c->etb.offset = 0;
    c->etb.period_ms = 0;        /* "Update rate, unused" */
    c->etb.min_value = -100;
    c->etb.max_value = 100;
    c->iterm_min = -30;
    c->iterm_max = 30;
    c->jam_threshold = 10;
    /* etbJamTimeout stays 0 (rusEFI: commented out), so jam detection is off until the
     * tune sets a timeout */
    set_default_bias_curve(c);
    /* default_base_engine.cpp */
    c->rev_limit_range = 250;
    c->min_position = 10;        /* 1.0 % */
    c->max_position = 100;
    /* traction control bins: setLinearCurve(0.9 .. 1.2, 0.05) and (10 .. 120, 5) */
    for (k = 0; k < CE_TC_SLIP_SIZE; k++) {
        c->tc_slip_bins[k] = (p_u16)ce_f2u((float)ce_f2i_round(
            lin_curve(k, CE_TC_SLIP_SIZE, 0.9f, 1.2f, 0.05f) * 100.0f));
    }
    for (k = 0; k < CE_TC_SPEED_SIZE; k++) {
        c->tc_speed_bins[k] = (p_u8)ce_f2u(lin_curve(k, CE_TC_SPEED_SIZE, 10.0f, 120.0f, 5.0f));
    }
    /* Deviation: rusEFI leaves the throttle 2 trim axes at zero (the table is zero too);
     * sensible axes are set here, the trim stays zero. */
    for (r = 0; r < CE_ETB2_TRIM_SIZE; r++) {
        c->t2_tps_bins[r] = (p_u8)ce_f2u(lin_curve(r, CE_ETB2_TRIM_SIZE, 0.0f, 100.0f, 1.0f));
    }
    rpm_bins_x100(c->t2_rpm_bins, CE_ETB2_TRIM_RPM_SIZE);
}

p_bool ce_etb_senscfg_fix(ce_etb_senscfg *s)
{
    p_bool changed = P_FALSE;

    /* "ppsExpAverageAlpha <= 0 || > 1" (the NaN case is not in rusEFI for pps; a NaN
     * fails both comparisons there; here it is repaired too) */
    if (!(s->pps_alpha > 0.0f && s->pps_alpha <= 1.0f)) {
        s->pps_alpha = 1.0f;
        changed = P_TRUE;
    }
    if (!ce_fisfinite(s->tps_alpha) || s->tps_alpha <= 0.0f || s->tps_alpha > 1.0f) {
        s->tps_alpha = 1.0f;
        changed = P_TRUE;
    }
    if (!ce_fisfinite(s->tps_reset_threshold) || s->tps_reset_threshold < 0.0f) {
        s->tps_reset_threshold = 10.0f;
        changed = P_TRUE;
    }
    if (!ce_fisfinite(s->tps_reset_time_ms) || s->tps_reset_time_ms < 0.0f) {
        s->tps_reset_time_ms = 50.0f;
        changed = P_TRUE;
    }
    return changed;
}

void ce_etb_senscfg_defaults(ce_etb_senscfg *s)
{
    memset(s, 0, sizeof(*s));
    /* engine_configuration.cpp: setTPS1Calibration(adc10(0), adc10(5), adc10(5), adc10(0)) and
     * the same for throttle 2, the idle and wastegate position ranges */
    s->tps1_min = s->tps2_min = (p_s16)ce_volts_to_adc10(0.0f);
    s->tps1_max = s->tps2_max = (p_s16)ce_volts_to_adc10(5.0f);
    s->tps1_sec_min = s->tps2_sec_min = (p_s16)ce_volts_to_adc10(5.0f);
    s->tps1_sec_max = s->tps2_sec_max = (p_s16)ce_volts_to_adc10(0.0f);
    s->idle_min_mv = 0;
    s->idle_max_mv = (p_u16)(CE_PACK_MULT_VOLTAGE * 5.0f);
    s->wg_closed_v = 0.0f;
    s->wg_open_v = 5.0f;
    /* setPPSCalibration(0, 5, 5, 0): voltage, not ADC like with TPS */
    s->pedal_up_v = 0.0f;
    s->pedal_wot_v = 5.0f;
    s->pedal_sec_up_v = 5.0f;
    s->pedal_sec_wot_v = 0.0f;
    s->etb_split = (p_u8)(CE_MAX_TPS_PPS_DISCREPANCY * 10);   /* x0.1 */
    s->tps_alpha = 1.0f;
    /* rusEFI leaves the reset threshold and time at 0 (reset logic off) in the defaults;
     * applyDefaultsOrFixAfterBurn only replaces invalid (negative, NaN) ones by 10 / 50 */
    s->tps_reset_threshold = 0.0f;
    s->tps_reset_time_ms = 0.0f;
    s->pps_alpha = 1.0f;
    s->err_too_low = CE_TPS_PPS_TOO_LOW;
    s->err_too_high = CE_TPS_PPS_TOO_HIGH;
}

/* ---- presets ---- */

static const float bosch_bias_bins[CE_ETB_BIAS_LEN] = {
    0.0f, 1.0f, 5.0f, 7.0f, 14.0f, 65.0f, 66.0f, 100.0f
};
static const float bosch_bias_values[CE_ETB_BIAS_LEN] = {
    -15.0f, -15.0f, -10.0f, 0.0f, 19.0f, 20.0f, 26.0f, 28.0f
};

void ce_etb_set_bosch_vag(ce_etb_cfg *c, ce_etb_senscfg *s)
{
    s->tps1_min = 890;            /* convert 12to10 bit (ADC/4) */
    s->tps1_max = 70;
    s->tps1_sec_min = 102;
    s->tps1_sec_max = 891;
    c->etb.p = 5.12f;
    c->etb.i = 47.0f;
    c->etb.d = 0.088f;
    c->etb.offset = 0;
}

void ce_etb_set_bosch_vnh2sp30(ce_etb_cfg *c)
{
    int i;
    for (i = 0; i < CE_ETB_BIAS_LEN; i++) {
        c->bias_bins[i] = bosch_bias_bins[i];
        c->bias_values[i] = bosch_bias_values[i];
    }
}

void ce_etb_set_toyota_pedal(ce_etb_senscfg *s)
{
    /* setPPSCalibration(0, 4.1, 0.73, 4.9) */
    s->pedal_up_v = 0.0f;
    s->pedal_wot_v = 4.1f;
    s->pedal_sec_up_v = 0.73f;
    s->pedal_sec_wot_v = 4.9f;
}

void ce_etb_set_hitachi(ce_etb_cfg *c, ce_etb_senscfg *s)
{
    static const float hbins[CE_ETB_BIAS_LEN] = {
        0.0f, 19.0f, 21.0f, 22.0f, 23.0f, 25.0f, 30.0f, 100.0f
    };
    static const float hvals[CE_ETB_BIAS_LEN] = {
        -18.0f, -17.0f, -15.0f, 0.0f, 16.0f, 20.0f, 20.0f, 20.0f
    };
    int i;

    ce_etb_set_toyota_pedal(s);
    for (i = 0; i < CE_ETB_BIAS_LEN; i++) {
        c->bias_bins[i] = hbins[i];
        c->bias_values[i] = hvals[i];
    }
    c->etb.p = 2.7999f;
    c->etb.i = 25.5f;
    c->etb.d = 0.053f;
    c->etb.offset = 0;
    c->etb.period_ms = 5;
    c->etb.min_value = -100;
    c->etb.max_value = 100;
    /* Nissan 60mm throttle */
    s->tps1_min = s->tps2_min = 113;
    s->tps1_max = s->tps2_max = 846;
    s->tps1_sec_min = s->tps2_sec_min = 897;
    s->tps1_sec_max = s->tps2_sec_max = 161;
}

/* ============================================================ initTps */

static float half_pct(p_u8 v)
{
    return (float)v * (1.0f / 2.0f);          /* x0.5 */
}

p_bool ce_etb_sensors_init(ce_etb_sensors *x, const ce_etb_senscfg *sc, const ce_etb_chan *ch)
{
    ce_tpscfg p, q;
    float lo = (float)sc->err_too_low, hi = (float)sc->err_too_high;
    float tps_sec = half_pct(sc->tps_sec_max);
    float pps_sec = half_pct(sc->pps_sec_max);
    float split = (float)sc->etb_split * (1.0f / 10.0f);
    int e;

    ce_smartavg_reset(&x->tps1_avg);
    ce_smartavg_reset(&x->tps2_avg);
    ce_expavg_reset(&x->pps_avg);
    for (e = 0; e < 5; e++) {
        x->err[e] = CE_TPSERR_NONE;
    }
    ce_tpspair_init(&x->tps1, CE_TPS_TS_CONVERSION);
    ce_tpspair_init(&x->tps2, CE_TPS_TS_CONVERSION);
    ce_tpspair_init(&x->pedal, 1.0f);
    ce_linunit_init(&x->wastegate, 1.0f);
    ce_linunit_init(&x->idle, CE_PACK_MULT_VOLTAGE);

    /* "don't allow <20% split point" */
    if (tps_sec < 20.0f) {
        tps_sec = 20.0f;
    }
    if (pps_sec < 20.0f) {
        pps_sec = 20.0f;
    }

    p.has_channel = ch->tps1_1; p.closed = (float)sc->tps1_min; p.open = (float)sc->tps1_max;
    p.min = lo; p.max = hi;
    q.has_channel = ch->tps1_2; q.closed = (float)sc->tps1_sec_min;
    q.open = (float)sc->tps1_sec_max; q.min = lo; q.max = hi;
    split = ce_tpspair_setup(&x->tps1, sc->ford_tps, tps_sec, &p, &q, P_FALSE, split,
                             &x->err[0]);

    p.has_channel = ch->tps2_1; p.closed = (float)sc->tps2_min; p.open = (float)sc->tps2_max;
    q.has_channel = ch->tps2_2; q.closed = (float)sc->tps2_sec_min;
    q.open = (float)sc->tps2_sec_max;
    split = ce_tpspair_setup(&x->tps2, sc->ford_tps, tps_sec, &p, &q, P_FALSE, split,
                             &x->err[1]);

    p.has_channel = ch->pedal1; p.closed = sc->pedal_up_v; p.open = sc->pedal_wot_v;
    q.has_channel = ch->pedal2; q.closed = sc->pedal_sec_up_v; q.open = sc->pedal_sec_wot_v;
    (void)ce_tpspair_setup(&x->pedal, sc->ford_pps, pps_sec, &p, &q, sc->allow_identical_pps,
                           split, &x->err[2]);
    x->pedal_has_channel = ch->pedal1;

    /* "TPS-like stuff that isn't actually a TPS" */
    p.has_channel = ch->wastegate; p.closed = sc->wg_closed_v; p.open = sc->wg_open_v;
    (void)ce_linunit_setup(&x->wastegate, &p, &x->err[3]);
    p.has_channel = ch->idle; p.closed = (float)sc->idle_min_mv; p.open = (float)sc->idle_max_mv;
    (void)ce_linunit_setup(&x->idle, &p, &x->err[4]);

    for (e = 0; e < 5; e++) {
        if (x->err[e] != CE_TPSERR_NONE) {
            return P_TRUE;
        }
    }
    return P_FALSE;
}

static void fill_pos(ce_etb_pos *o, ce_res val, p_bool present, p_bool redundant,
                     ce_res raw_pri, ce_res raw_sec)
{
    o->val = val;
    o->present = present;
    o->redundant = redundant;
    o->raw_pri = raw_pri.ok ? raw_pri.v : 0.0f;
    o->raw_sec = raw_sec.ok ? raw_sec.v : 0.0f;
}

void ce_etb_sensors_read(ce_etb_sensors *x, const ce_etb_senscfg *sc, const ce_etb_adc *adc,
                         ce_etb_env *env)
{
    ce_res u, none;
    p_bool red;
    p_u32 now = env->now_us;

    none = ce_res_err(CE_SR_UNKNOWN);

    /* TPS 1 and 2: resolved from the pair, then smoothed */
    u = ce_tpspair_get(&x->tps1, adc->tps1_1, adc->tps1_2, &red);
    fill_pos(&env->pos[CE_POS_TPS1],
             x->tps1.configured ? ce_tps_filter(&x->tps1_avg, u, sc->tps_alpha,
                                                sc->tps_reset_threshold,
                                                sc->tps_reset_time_ms, now) : none,
             x->tps1.configured, red, adc->tps1_1, adc->tps1_2);
    u = ce_tpspair_get(&x->tps2, adc->tps2_1, adc->tps2_2, &red);
    fill_pos(&env->pos[CE_POS_TPS2],
             x->tps2.configured ? ce_tps_filter(&x->tps2_avg, u, sc->tps_alpha,
                                                sc->tps_reset_threshold,
                                                sc->tps_reset_time_ms, now) : none,
             x->tps2.configured, red, adc->tps2_1, adc->tps2_2);

    fill_pos(&env->pos[CE_POS_IDLE], ce_linunit_get(&x->idle, adc->idle), x->idle.present,
             P_FALSE, adc->idle, none);
    fill_pos(&env->pos[CE_POS_WASTEGATE], ce_linunit_get(&x->wastegate, adc->wastegate),
             x->wastegate.present, P_FALSE, adc->wastegate, none);

    /* the pedal: ProxySensor::hasSensor() is Sensor::hasSensor(AcceleratorPedalUnfiltered),
     * false when no pedal pair is configured (the blink codes then return early) */
    u = ce_tpspair_get(&x->pedal, adc->pedal1, adc->pedal2, &red);
    fill_pos(&env->pedal, ce_pps_filter(&x->pps_avg, u, sc->pps_alpha), x->pedal.configured,
             red,
             adc->pedal1, adc->pedal2);
    env->pedal_primary_present = x->pedal.pri.present;
    env->driver_intent = ce_driver_intent(x->pedal_has_channel, env->pedal.val,
                                          env->pos[CE_POS_TPS1].val);
}
