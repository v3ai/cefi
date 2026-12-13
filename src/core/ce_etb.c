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
 *  - the settings are the tune's own fields, read in place on every call (ce_p2_etb.h, the PID as a 28-byte view
 *    of the pid_s members that ce_fpid reads); the tables are read with ce_tab (rusEFI's interpolate3d on the
 *    stored integers, the value scaled once as scaled_channel does, as the Map3D providers are in the other libraries);
 *  - time is p_u32 microseconds; a timer not reset for 2^31 us is treated as never reset
 *    (rusEFI saturates at 2^32 ticks); elapsed seconds (PID dt, jam timer) saturate at
 *    2^32 / 168 MHz = 25.6 s like the F4 does, so the first closed-loop cycle after init has
 *    dt 25.6 s as in rusEFI (the iTerm limits bound its effect); ce_etb_update ages every timer, so a stale Lua
 *    adjustment cannot come back after 71 minutes;
 *  - NaN: a NaN pedal or target is clamped to the lower limit (closed), where rusEFI's
 *    min/max would pass a NaN on to the motor; ce_dcm_set turns a NaN duty into 0;
 *  - firmwareError / criticalError become the fw_error field / return codes plus the limp
 *    state's fatal flag; a bad throttle or pedal calibration (initTps) is reported by the sensor layer
 *    (ce_sensors_start), which the platform must treat as fatal (ce_limp_fatal_error), as rusEFI's firmwareError does;
 *  - the auto calibration writes the new limits through ce_tune_set (rusEFI writes engineConfiguration), with the
 *    5 mV count truncated as convertVoltageTo10bitADC does;
 *  - not translated: console output (showStatus, etbinfo), the TunerStudio PID status
 *    posting (the PID state is public), onTransitionEvent, LiveData plumbing, the
 *    antilag/Lua modules themselves (their results come in through ce_etb_env). */
#include <string.h>
#include "ce_etb.h"
#include "ce_fmath.h"
#include "ce_tab.h"
#include "ce_cfg2.h"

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

/* priv::getBin and interpolate2d on float arrays (the throttle model's constant tables) */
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

/* pedal -> throttle target: Map3D<..., uint8_t, uint8_t, uint8_t>; rpm bins are x100 */
float ce_etb_pedal_table(const void *vcfg, float rpm, float pedal)
{
    const ce_cfg *c = (const ce_cfg *)vcfg;

    return ce_tab2_u08_u08_u08(c->pedalToTpsTable, 1.0f, c->pedalToTpsRpmBins, CE_BM_pedalToTpsRpmBins,
                               CE_PEDAL_RPM_SIZE, c->pedalToTpsPedalBins, 1.0f, CE_PEDAL_SIZE, rpm, pedal);
}

/* throttle 2 trim: Map3D<..., int8_t, uint8_t, uint8_t>; table x0.1, rpm bins x100 */
float ce_etb_trim_table(const void *vcfg, float rpm, float target)
{
    const ce_cfg *c = (const ce_cfg *)vcfg;

    return ce_tab2_s08_u08_u08(c->throttle2TrimTable, CE_S_throttle2TrimTable, c->throttle2TrimRpmBins,
                               CE_BM_throttle2TrimRpmBins, CE_ETB2_TRIM_RPM_SIZE, c->throttle2TrimTpsBins, 1.0f,
                               CE_ETB2_TRIM_SIZE, rpm, target);
}

/* traction control ETB drop: Map3D<SLIP, SPEED, int8_t, uint16_t, uint8_t>, the slip bins x100 */
static float tc_drop_table(const ce_cfg *c, float slip, float speed)
{
    return ce_tab2_s08_u16_u08(c->tractionControlEtbDrop, 1.0f, c->tractionControlSlipBins,
                               CE_BM_tractionControlSlipBins, CE_TC_SLIP_SIZE, c->tractionControlSpeedBins, 1.0f,
                               CE_TC_SPEED_SIZE, slip, speed);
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

void ce_etb_create(ce_etb *e, int index, const ce_cfg *cfg, ce_tune *tune, ce_limp *limp)
{
    memset(e, 0, sizeof(*e));
    e->cfg = cfg;
    e->tune = tune;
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
    ce_fpid_init(&e->pid, NULL, CE_FPID_PARALLEL);     /* no settings until ce_etb_init */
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

/* the PID's settings as the PID reads them: rusEFI's pid_s of the throttle (etb) or of the wastegate (etbWastegatePid) */
static void pid_view(ce_etb *e)
{
    const ce_cfg *c = e->cfg;

    if (e->function == CE_DC_WASTEGATE) {
        CE_FPID_VIEW(&e->view, c, etbWastegatePid);
    } else {
        CE_FPID_VIEW(&e->view, c, etb);
    }
}

p_bool ce_etb_init(ce_etb *e, const ce_etb_env *env, int function, ce_dcm *motor,
                   ce_etb_map_fn pedal_fn, const void *pedal_ctx)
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

    pid_view(e);
    ce_fpid_init(&e->pid, &e->view, CE_FPID_PARALLEL);
    if (ce_etb_is_etb_mode(e)) {
        e->pid.i_term_min = (float)e->cfg->etb_iTermMin;
        e->pid.i_term_max = (float)e->cfg->etb_iTermMax;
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
    ce_sres r;

    if (e->pos_slot < 0) {
        r = ce_sres_bad(CE_SC_UNKNOWN);   /* Sensor::get(Invalid) */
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
    const ce_cfg *c = e->cfg;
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
    idle_add = 0.01f * c->etbIdleThrottleRange * idle_pos;   /* PERCENT_DIV * range * position */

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
        target += (float)c->ALSEtbAdd;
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
    lim_start = (float)c->etbRevLimitStart;
    if (c->etbRevLimitStart != 0) {
        float fully_limited = lim_start + (float)c->etbRevLimitRange;
        float before = target;

        /* "Linearly taper throttle to closed from the limit across the range" */
        target = ce_etb_interp_clamped(lim_start, target, fully_limited, 0.0f, rpm);
        /* "rev limit active if the position was changed by rev limiter" */
        e->etbRevLimitActive = ce_fabs(target - before) > 0.1f;
    } else {
        /* "limiter turned off: nothing is limited" */
        e->etbRevLimitActive = P_FALSE;
    }

    min_pos = CE_F_etbMinimumPosition(c);
    /* "Keep the throttle just barely off the lower stop, and less than the user-configured
     * maximum. Don't allow max position over 100" */
    max_pos = (float)c->etbMaximumPosition;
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
    const ce_cfg *c = e->cfg;

    /* "Don't apply open loop for idle valve, only real ETB or wastegate" */
    switch (e->function) {
    case CE_DC_THROTTLE1:
    case CE_DC_THROTTLE2:
        e->etbFeedForward = ce_curve_f32_f32(c->etbBiasBins, 1.0f, c->etbBiasValues, 1.0f, CE_ETB_BIAS_LEN, target);
        break;
    case CE_DC_WASTEGATE:
        /* the int8 bins, the int16 values x0.01 (scaled_channel) */
        e->etbFeedForward = ce_curve_s08_s16(c->dcWastegateBiasBins, 1.0f, c->dcWastegateBiasValues,
                                             CE_S_dcWastegateBiasValues, CE_ETB_BIAS_LEN, target);
        break;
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
    const ce_cfg *c = e->cfg;
    float abs_err = ce_fabs(setpoint - obs);
    float threshold = (float)c->etbJamDetectThreshold;
    float timeout = CE_F_etbJamTimeout(c);     /* x0.02 s */

    if (c->etbJamDetectThreshold != 0 && c->etbJamTimeout != 0) {
        if (abs_err > threshold && env->ign_on) {
            if (tmr_has_elapsed_sec(&e->jam_tmr, env->now_us, timeout)) {
                /* rusEFI: "ETB is jammed!" */
                e->jamDetected = P_TRUE;
                ce_limp_report_etb_jammed(e->limp);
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
    if (e->pid.cfg == NULL) {
        return 0.0f;      /* rusEFI would dereference a null pid_s here */
    }
    pid_view(e);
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
    } else if (!ce_limp_allow_etb(e->limp, env->ignore_jam_protection)) {
        e->state = CE_ETBS_LIMP_PROHIBITED;
        enabled = P_FALSE;
    } else if (CE_B(e->cfg, pauseEtbControl)) {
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
    } else if (CE_B(e->cfg, disableEtbWhenEngineStopped) && !env->engine_moved_recently
               && !env->auto_tune) {
        reason = CE_ETBST_ENGINE_STOPPED;
    } else if (e->etbPpsErrorCounter > CE_ETB_INTERMITTENT_LIMIT) {
        reason = CE_ETBST_INTERMITTENT_PPS;
    } else if (env->lua_disable_etb) {
        reason = CE_ETBST_LUA;
    } else if (!ce_limp_allow_etb(e->limp, env->ignore_jam_protection)) {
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

/* the tune's field `name` set to v (in the field's units), through the tune's one write path */
static void cal_set_v(ce_etb *e, const ce_etb_env *env, const char *name, float v)
{
    int field;

    if (e->tune == NULL) {
        return;
    }
    field = ce_tune_find(name);
    if (field >= 0) {
        (void)ce_tune_set(e->tune, field, 0, v, env->now_us / 1000u);
    }
}

/* tps_limit_t: convertVoltageTo10bitADC(volts) = (int)(volts / 0.005), the 5 mV count of the field */
static void cal_set(ce_etb *e, const ce_etb_env *env, const char *name, float volts)
{
    cal_set_v(e, env, name, (float)ce_f2i(volts * (1.0f / 0.005f)) * 0.005f);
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
                ce_limp_fatal_error(e->limp);
                return CE_AC_STOPPED;
            }
            if (!e->ac_to_ts) {
                /* "configuration on ECU side is in ADC, TS sees Volts": the 5 mV count, truncated */
                if (f == CE_DC_THROTTLE1) {
                    cal_set(e, env, "tpsMin", e->prim_min);
                    cal_set(e, env, "tpsMax", e->prim_max);
                    cal_set(e, env, "tps1SecondaryMin", e->sec_min);
                    cal_set(e, env, "tps1SecondaryMax", e->sec_max);
                } else if (f == CE_DC_THROTTLE2) {
                    cal_set(e, env, "tps2Min", e->prim_min);
                    cal_set(e, env, "tps2Max", e->prim_max);
                    cal_set(e, env, "tps2SecondaryMin", e->sec_min);
                    cal_set(e, env, "tps2SecondaryMax", e->sec_max);
                } else if (f == CE_DC_WASTEGATE) {
                    cal_set_v(e, env, "wastegatePositionClosedVoltage", e->prim_min);
                    cal_set_v(e, env, "wastegatePositionOpenedVoltage", e->prim_max);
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

void ce_etbs_create(ce_etbs *s, const ce_cfg *cfg, ce_tune *tune, ce_limp *limp)
{
    int i;

    s->cfg = cfg;
    s->tune = tune;
    s->limp = limp;
    for (i = 0; i < CE_ETB_COUNT; i++) {
        ce_etb_create(&s->e[i], i, cfg, tune, limp);
        ce_dcm_init(&s->m[i]);
        s->funcs[i] = CE_DC_NONE;
    }
}

int ce_etbs_init(ce_etbs *s, const ce_etb_env *env, p_bool startup)
{
    int i, ret = CE_ETB_OK;
    p_bool any_etb = P_FALSE;

    for (i = 0; i < CE_ETB_COUNT; i++) {
        int func = CE_ETB_FUNC(s->cfg, i);
        p_bool configured;

        s->funcs[i] = (p_u8)func;
        if (func == CE_DC_NONE) {
            /* "do not touch HW pins if function not selected, this way Lua can use DC
             * motor hardware pins directly" */
            continue;
        }
        if (func == CE_DC_GPIO) {
            /* "The H-bridge GPIO driver owns and initializes this DC hardware slot." */
            continue;
        }
        if (ce_dcm_start(&s->m[i], CE_B(s->cfg, etb_use_two_wires), CE_B(s->cfg, stepperDcInvertedPins),
                         /* etbFreq is int16_t: rusEFI's maxI(100, f) clamps a negative one */
                         (p_u32)(s->cfg->etbFreq < 0 ? 0 : s->cfg->etbFreq)) != 0) {
            ret = CE_ETB_ERR_FREQ;
            ce_limp_fatal_error(s->limp);
        }
        configured = ce_etb_init(&s->e[i], env, func, &s->m[i], ce_etb_pedal_table, s->cfg);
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
        ce_limp_fatal_error(s->limp);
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

/* onConfigurationChangeElectronicThrottleCallback: the tune has changed since ce_etbs_init (or the last call): the PID
   views still hold the settings the controllers ran with, so they are the "previous configuration" */
void ce_etbs_config_changed(ce_etbs *s, const ce_etb_env *env)
{
    int i;

    for (i = 0; i < CE_ETB_COUNT; i++) {
        if (CE_ETB_FUNC(s->cfg, i) != s->funcs[i]) {
            return;
        }
    }
    for (i = 0; i < CE_ETB_COUNT; i++) {
        /* EtbController::onConfigurationChange(&previous->etb) */
        if (s->e[i].motor != NULL) {
            ce_fpid_cfg now;

            if (s->e[i].function == CE_DC_WASTEGATE) {
                CE_FPID_VIEW(&now, s->cfg, etbWastegatePid);
            } else {
                CE_FPID_VIEW(&now, s->cfg, etb);
            }
            if (!ce_fpid_same(&s->e[i].pid, &now)) {
                s->e[i].should_reset_pid = P_TRUE;
            }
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

    if (!CE_B(s->cfg, useHbridgesToDriveIdleStepper)) {
        return P_TRUE;
    }
    for (i = 0; i < CE_ETB_COUNT; i++) {
        if (CE_ETB_FUNC(s->cfg, i) != CE_DC_NONE) {
            /* "Cannot use H-bridge for stepper while DC function is selected" */
            return P_FALSE;
        }
    }
    return P_TRUE;
}

/* ============================================================ the sensors */

static void fill_pos(ce_etb_pos *o, const ce_sreg *r, int type, int primary, int secondary)
{
    o->val = ce_sensor_get(r, type);
    o->present = ce_sensor_has(r, type) ? P_TRUE : P_FALSE;
    o->redundant = ce_sensor_redundant(r, type) ? P_TRUE : P_FALSE;
    o->raw_pri = primary != CE_ST_Invalid ? ce_sensor_raw(r, primary) : 0.0f;
    o->raw_sec = secondary != CE_ST_Invalid ? ce_sensor_raw(r, secondary) : 0.0f;
}

void ce_etb_env_read(ce_etb_env *env, const ce_sreg *r)
{
    ce_sres b;

    fill_pos(&env->pos[CE_POS_TPS1], r, CE_ST_Tps1, CE_ST_Tps1Primary, CE_ST_Tps1Secondary);
    fill_pos(&env->pos[CE_POS_TPS2], r, CE_ST_Tps2, CE_ST_Tps2Primary, CE_ST_Tps2Secondary);
    fill_pos(&env->pos[CE_POS_IDLE], r, CE_ST_IdlePosition, CE_ST_Invalid, CE_ST_Invalid);
    fill_pos(&env->pos[CE_POS_WASTEGATE], r, CE_ST_WastegatePosition, CE_ST_Invalid, CE_ST_Invalid);
    fill_pos(&env->pedal, r, CE_ST_AcceleratorPedal, CE_ST_AcceleratorPedalPrimary, CE_ST_AcceleratorPedalSecondary);
    env->pedal_primary_present = ce_sensor_has(r, CE_ST_AcceleratorPedalPrimary) ? P_TRUE : P_FALSE;
    env->driver_intent = ce_sensor_get(r, CE_ST_DriverThrottleIntent);
    env->vehicle_speed = ce_sensor_or_zero(r, CE_ST_VehicleSpeed);
    env->wheel_slip = ce_sensor_or_zero(r, CE_ST_WheelSlipRatio);
    b = ce_sensor_get(r, CE_ST_BatteryVoltage);
    env->batt_ok = b.ok ? P_TRUE : P_FALSE;
    env->batt_v = b.ok ? b.v : 0.0f;
}
