/* ce_act_misc.c - long term idle trim, advanced VVT mode and the bench test command
 * dispatcher (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/math/closed_loop_idle.cpp, closed_loop_idle.h   LongTermIdleTrim
 *   firmware/controllers/actuators/vvt.cpp (getSetpoint gate, getClosedLoop),
 *       vvt_advanced_engineConfiguration.txt, vvt_advanced_tables.txt,
 *       firmware/controllers/algo/defaults/default_base_engine.cpp (the defaults)
 *   firmware/controllers/bench_test.cpp, bench_test.h                    request layer,
 *       handleBenchCategory, executeTSCommand, processCanEcuControl
 *   firmware/libfirmware/can/can_common.h                                bench CAN ids
 *
 * Deviations from rusEFI: the LTIT does not touch the tune or flash itself (the caller
 * gets the table to write from cea_ltit_check_save, and passes the idle controller's
 * phase and target in); the bench dispatcher only records what to drive (a
 * cea_bench_req): the bench thread that toggles the pin, the ETB / wideband / SD / DFU
 * TS commands and the Lua button handling live with their owners in cefi. */
#include "ce_act.h"
#include "ce_fmath.h"

/* ---- Harley ACR defaults */
void cea_acr_defaults(cea_acr_cfg *c)
{
    c->revolutions = 5;                 /* acrRevolutions */
    c->disable_phase = 0;               /* acrDisablePhase: rusEFI sets none */
    c->pin1_assigned = 0;
    c->pin2_assigned = 0;
}

/* ---- long term idle trim */
void cea_ltit_defaults(cea_ltit_cfg *c)
{
    /* cltIdleCorrBins: setLinearCurve(-40, 140, 10): -40 -10 10 40 60 90 110 140 */
    static const float bins[CEA_LTIT_N] = { -40.0f, -10.0f, 10.0f, 40.0f, 60.0f, 90.0f, 110.0f, 140.0f };
    int i;

    /* rusEFI sets no LTIT default: every field is 0 (a zero EMA alpha learns nothing, a zero
       table is "no valid data" and starts from 100 %) */
    c->enabled = 0;
    c->ema_alpha = 0;
    c->stable_rpm = 0;
    c->stable_time = 0;
    c->correction_rate = 0;
    c->ign_on_delay = 0;
    c->ign_off_save_delay = 0;
    c->clamp_min = 0.0f;
    c->clamp_max = 0.0f;
    c->integrator_threshold = 0.0f;
    for (i = 0; i < CEA_LTIT_N; i++) {
        c->clt_bins[i] = bins[i];
        c->table[i] = 0;
    }
}

static void ltit_defaults_table(cea_ltit *l)
{
    int i;

    for (i = 0; i < CEA_LTIT_N; i++)
        l->helper[i] = 100.0f;
}

void cea_ltit_init(cea_ltit *l)
{
    ltit_defaults_table(l);
    l->initialized = 0;
    l->updated = 0;
    l->stable_idle = 0;
    l->pending_save = 0;
    l->ign_state = 0;
    cea_timer_init(&l->update_timer);
    cea_timer_init(&l->stable_timer);
    cea_timer_init(&l->off_timer);
}

int cea_ltit_has_valid_data(const cea_ltit_cfg *c)
{
    int valid = 0, i;
    float total = 0.0f, avg;

    for (i = 0; i < CEA_LTIT_N; i++) {
        float v = CEA_SC(c->table[i], 10, 1);

        if (v >= 50.0f && v <= 150.0f) {    /* a reasonable range */
            valid++;
            total += v;
        }
    }
    if (valid < CEA_LTIT_N / 2)
        return 0;
    avg = total / (float)valid;
    return avg >= 80.0f && avg <= 120.0f;
}

void cea_ltit_load(cea_ltit *l, const cea_ltit_cfg *c)
{
    int i;

    if (cea_ltit_has_valid_data(c)) {
        for (i = 0; i < CEA_LTIT_N; i++)
            l->helper[i] = CEA_SC(c->table[i], 10, 1);
    } else {
        ltit_defaults_table(l);
    }
    l->initialized = 1;
}

float cea_ltit_factor(const cea_ltit *l, const cea_ltit_cfg *c, float clt)
{
    if (!l->initialized)
        return 1.0f;
    return cea_interp2d(clt, c->clt_bins, l->helper, CEA_LTIT_N) * 0.01f;
}

int cea_ltit_valid_conditions(const cea_ltit *l, const cea_ltit_cfg *c, float idle_integral,
                              p_u32 now_ms)
{
    float a = ce_fabs(idle_integral);

    if (a < c->integrator_threshold)
        return 0;                       /* the PID is not working hard enough */
    if (a > 25.0f)
        return 0;                       /* too high: unstable conditions */
    if (!cea_timer_elapsed_sec(&l->update_timer, now_ms, (float)c->ign_on_delay))
        return 0;
    if (!l->stable_idle)
        return 0;
    return 1;
}

void cea_ltit_ignition(cea_ltit *l, int on, p_u32 now_ms)
{
    l->ign_state = on;
    if (on) {
        cea_timer_reset(&l->update_timer, now_ms);
        cea_timer_reset(&l->stable_timer, now_ms);
        l->stable_idle = 0;
        l->pending_save = 0;
    } else if (l->updated) {
        l->pending_save = 1;            /* save after ignition off */
        cea_timer_reset(&l->off_timer, now_ms);
        l->updated = 0;
    }
}

void cea_ltit_update(cea_ltit *l, const cea_ltit_cfg *c, float rpm, int idling, int closed_loop,
                     float clt, float target_rpm, float idle_integral, p_u32 now_ms)
{
    int idx, di, adj;
    float frac, delta, corr_per_s, corr, alpha, nv, mn, mx, adj_corr, adj_nv;

    if (!c->enabled)
        return;
    if (!l->initialized) {
        cea_ltit_load(l, c);
        return;
    }
    if (!cea_timer_elapsed_sec(&l->update_timer, now_ms, (float)c->ign_on_delay)) {
        cea_timer_reset(&l->stable_timer, now_ms);
        l->stable_idle = 0;
        return;
    }
    if (!idling) {                      /* learn only while idling */
        cea_timer_reset(&l->stable_timer, now_ms);
        l->stable_idle = 0;
        return;
    }
    delta = ce_fabs(rpm - target_rpm);
    if (!(delta < (float)c->stable_rpm)) {
        cea_timer_reset(&l->stable_timer, now_ms);
        l->stable_idle = 0;
        return;
    }
    if (!l->stable_idle && cea_timer_elapsed_sec(&l->stable_timer, now_ms, (float)c->stable_time))
        l->stable_idle = 1;
    if (!l->stable_idle)
        return;
    if (!closed_loop)
        return;
    if (!cea_ltit_valid_conditions(l, c, idle_integral, now_ms))
        return;
    if (!cea_timer_elapsed_sec(&l->update_timer, now_ms, 1.0f))     /* minimum update interval */
        return;
    cea_timer_reset(&l->update_timer, now_ms);

    cea_bin(clt, c->clt_bins, CEA_LTIT_N, &idx, &frac);

    /* correction rate in %/s, at the fixed 50 ms slow callback */
    corr_per_s = idle_integral * (float)c->correction_rate * 0.01f;
    corr = corr_per_s * 0.05f;
    alpha = (float)c->ema_alpha / 255.0f;
    mn = c->clamp_min > 0.0f ? c->clamp_min : 0.0f;
    mx = c->clamp_max > 0.0f ? c->clamp_max : 250.0f;

    /* the primary cell, the largest weight */
    nv = l->helper[idx] * (1.0f + corr);
    nv = alpha * nv + (1.0f - alpha) * l->helper[idx];
    l->helper[idx] = cea_clampf(mn, nv, mx);

    /* the neighbours with 30 % of the correction */
    for (di = -1; di <= 1; di++) {
        if (di == 0)
            continue;
        adj = idx + di;
        if (adj >= 0 && adj < CEA_LTIT_N) {
            adj_corr = corr * 0.3f;
            adj_nv = l->helper[adj] * (1.0f + adj_corr);
            adj_nv = alpha * adj_nv + (1.0f - alpha) * l->helper[adj];
            l->helper[adj] = cea_clampf(mn, adj_nv, mx);
        }
    }
    l->updated = 1;
}

int cea_ltit_check_save(cea_ltit *l, const cea_ltit_cfg *c, p_u16 *out, p_u32 now_ms)
{
    float delay;
    int i;

    if (!(l->pending_save && !l->ign_state))
        return 0;
    delay = (float)c->ign_off_save_delay;
    if (delay <= 0.0f)
        delay = 5.0f;                   /* default 5 seconds */
    if (!cea_timer_elapsed_sec(&l->off_timer, now_ms, delay))
        return 0;
    for (i = 0; i < CEA_LTIT_N; i++) {
        /* static_cast<uint16_t>(float) into the 0.1 % channel: whole % kept */
        p_u32 whole = ce_f2u(l->helper[i]);
        p_s32 raw;

        if (whole > 6553u)
            whole = 6553u;
        raw = ce_f2i_round((float)whole * 10.0f);
        out[i] = (p_u16)raw;
    }
    l->pending_save = 0;
    return 1;
}

void cea_ltit_smooth(cea_ltit *l, const cea_ltit_cfg *c, float intensity)
{
    float temp[CEA_LTIT_N], norm, sum, avg;
    int i, count;

    if (!c->enabled || intensity <= 0.0f || intensity > 100.0f)
        return;
    norm = intensity / 100.0f;
    for (i = 0; i < CEA_LTIT_N; i++) {
        sum = l->helper[i];
        count = 1;
        if (i > 0) {
            sum += l->helper[i - 1];
            count++;
        }
        if (i < CEA_LTIT_N - 1) {
            sum += l->helper[i + 1];
            count++;
        }
        avg = sum / (float)count;
        temp[i] = l->helper[i] * (1.0f - norm) + avg * norm;
    }
    for (i = 0; i < CEA_LTIT_N; i++)
        l->helper[i] = temp[i];
    l->pending_save = 1;
}

/* ---- advanced VVT mode */
/* rusEFI's defaults as constant tables (the config only holds pointers) */
static const float vvt_def_dist[CEA_VVT_ADV_DIST] = {   /* setLinearCurve(-40, 40, 1) */
    -40.0f, -30.0f, -20.0f, -10.0f, 0.0f, 10.0f, 20.0f, 30.0f, 40.0f };
static const float vvt_def_zero_d[CEA_VVT_ADV_DIST] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                                         0.0f, 0.0f };
static const float vvt_def_oil[CEA_VVT_ADV_OILP] = {    /* setLinearCurve(0, 1000, 1) */
    0.0f, 200.0f, 400.0f, 600.0f, 800.0f, 1000.0f };
static const float vvt_def_zero_o[CEA_VVT_ADV_OILP] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

void cea_vvt_adv_defaults(cea_vvt_adv_cfg *c)
{
    c->enabled = 0;
    c->dist_bins = vvt_def_dist;
    c->pfactor = vvt_def_zero_d;
    c->oil_bins = vvt_def_oil;
    c->duty = vvt_def_zero_o;
    c->iterm_min = -1000;
    c->iterm_max = 1000;
}

void cea_vvt_adv_reset(cea_vvt_adv *v)
{
    cea_pid_reset(&v->pid);
    v->target_hyst.on = 0;
    v->distance = 0.0f;
}

void cea_vvt_adv_init(cea_vvt_adv *v)
{
    cea_pid_init(&v->pid);
    v->target_hyst.on = 0;
    v->distance = 0.0f;
    v->target = 0.0f;
    v->output = 0.0f;
}

int cea_vvt_adv_allow(cea_vvt_adv *v, const cea_vvt_adv_cfg *a, int inverted, float target)
{
    int allow = 1;

    /* near the rest position the control is off: no integrator windup against the stop, and
       many VVT systems do not like control there. Not in advanced mode. */
    if (!a->enabled) {
        if (inverted)
            allow = cea_hyst_test(&v->target_hyst, target < -3.0f, target > -1.0f);
        else
            allow = cea_hyst_test(&v->target_hyst, target > 3.0f, target < 1.0f);
    }
    if (allow)
        v->target = target;
    return allow;
}

float cea_vvt_adv_closed_loop(cea_vvt_adv *v, const cea_vvt_adv_cfg *a, const cea_pid_cfg *pid,
                              int inverted, float target, float observation, float oil_pressure)
{
    float dist, ff, pf, dtime, trim, out;
    p_s32 ms;

    v->pid.err_amp = inverted ? -1.0f : 1.0f;
    v->pid.iterm_min = (float)a->iterm_min;
    v->pid.iterm_max = (float)a->iterm_max;

    if (a->enabled) {
        /* the signed error picks P after the direction inversion; the oil pressure duty
           replaces the fixed offset; the PID trim always runs */
        dist = (target - observation) * (inverted ? -1.0f : 1.0f);
        v->distance = dist;
        ff = cea_interp2d(oil_pressure, a->oil_bins, a->duty, CEA_VVT_ADV_OILP);
        pf = cea_interp2d(dist, a->dist_bins, a->pfactor, CEA_VVT_ADV_DIST);
        ms = pid->period_ms;
        if (ms < 5)
            ms = 5;
        dtime = (float)ms * 0.001f;
        trim = cea_pid_unclamped_pf(&v->pid, pid, target, observation, dtime, pf) - (float)pid->offset;
        out = cea_clampf((float)pid->min_value, ff + trim, (float)pid->max_value);
        v->pid.output = out;
        v->output = out;
        return out;
    }
    v->distance = 0.0f;
    out = cea_pid_output_p(&v->pid, pid, target, observation);
    v->output = out;
    return out;
}

/* ---- bench test */
void cea_bench_defaults(cea_bench_cfg *c)
{
    c->on_time_x100 = 400;              /* benchTestOnTime 4 ms */
    c->off_time_x10 = 5000;             /* benchTestOffTime 500 ms */
    c->count = 3;
    c->cylinders = 4;
    c->tcu_solenoids = 6;
    c->lua_outputs = 8;
    c->speedo_freq = 100;
}

void cea_bench_init(cea_bench *b)
{
    int i;

    b->req.pending = 0;
    b->req.pin = CEA_BP_NONE;
    b->req.index = 0;
    b->req.on_ms = b->req.off_ms = 0.0f;
    b->req.count = 0;
    b->req.swap = 0;
    b->cancel = 0;
    for (i = 0; i < 10; i++)
        b->lua_counters[i] = 0;
    b->warnings = 0;
    b->clear_warnings = 0;
    b->ltft_cmd = 0;
    b->idle_bench = 0;
    b->speedo_bench_hz = -1.0f;
    b->x14_cmd = 0;
    b->x14_pending = 0;
    b->wb_pending = 0;
    b->wb_subsystem = b->wb_hw_index = b->wb_value = 0;
    b->wb_file = 0;
    b->dfu_pending = b->reboot_pending = 0;
    b->board_action = 0;
    b->set_engine_type = 0;
    b->stop_engine = 0;
    b->set_default_engine = 0;
    b->dash_alive = 0;
}

/* pinbench(): queue a request for the bench thread */
static void pinbench(cea_bench *b, float on_ms, float off_ms, p_u32 count, int pin, int index, int swap)
{
    b->req.on_ms = on_ms;
    b->req.off_ms = off_ms;
    b->req.count = count;
    b->req.pin = pin;
    b->req.index = index;
    b->req.swap = swap;
    b->req.pending = 1;
}

static void pin_cfg(cea_bench *b, const cea_bench_cfg *c, int pin, int index)
{
    pinbench(b, CEA_SC(c->on_time_x100, 100, 1), CEA_SC(c->off_time_x10, 10, 1), c->count, pin, index, 0);
}

void cea_bench_category(cea_bench *b, const cea_bench_cfg *c, unsigned index)
{
    if (index >= (unsigned)CEA_BENCH_VVT0 && index <= (unsigned)CEA_BENCH_VVT3) {
        pinbench(b, CEA_BENCH_VVT_MS, 100.0f, 1u, CEA_BP_VVT, (int)(index - (unsigned)CEA_BENCH_VVT0), 0);
        return;
    }
    if (index >= (unsigned)CEA_BENCH_AUX0 && index <= (unsigned)CEA_BENCH_AUX7)
        return;                         /* rusEFI: "todo!" */
    if (index >= (unsigned)CEA_BENCH_LUA1 && index <= (unsigned)CEA_BENCH_LUA10) {
        b->lua_counters[index - (unsigned)CEA_BENCH_LUA1]++;
        return;
    }
    switch (index) {
    case CEA_BENCH_LTFT_RESET:
    case CEA_BENCH_LTFT_APPLY:
    case CEA_BENCH_LTFT_POKE:
        b->ltft_cmd = (int)index;
        return;
    case CEA_BENCH_HD_ACR:
        pinbench(b, CEA_BENCH_AC_MS, 100.0f, 1u, CEA_BP_ACR, 0, 0);
        return;
    case CEA_BENCH_HD_ACR2:
        pinbench(b, CEA_BENCH_AC_MS, 100.0f, 1u, CEA_BP_ACR, 1, 0);
        return;
    case CEA_BENCH_HPFP:
        pin_cfg(b, c, CEA_BP_HPFP, 0);
        return;
    case CEA_BENCH_BOOST:
        pin_cfg(b, c, CEA_BP_BOOST, 0);
        return;
    case CEA_BENCH_SPEEDO:
        b->speedo_bench_hz = (float)c->speedo_freq;
        return;
    case CEA_BENCH_FUEL_PUMP:
        pinbench(b, CEA_BENCH_FUEL_PUMP_MS, 100.0f, 1u, CEA_BP_FUEL_PUMP, 0, 0);
        return;
    case CEA_BENCH_MAIN_RELAY:
        pinbench(b, CEA_BENCH_MAIN_RELAY_MS, 100.0f, 1u, CEA_BP_MAIN_RELAY, 0, 1);    /* swapped */
        return;
    case CEA_BENCH_STARTER_ENABLE:
        pinbench(b, CEA_BENCH_STARTER_MS, 100.0f, 1u, CEA_BP_STARTER, 0, 0);
        return;
    case CEA_BENCH_STARTER_DISABLE:
        pinbench(b, CEA_BENCH_STARTER_MS, 100.0f, 1u, CEA_BP_STARTER_DISABLE, 0, 0);
        return;
    case CEA_BENCH_MIL:
        /* blinking for 16 seconds, so one can click and walk around to see the light */
        pinbench(b, 500.0f, 500.0f, 16u, CEA_BP_MIL, 0, 0);
        return;
    case CEA_BENCH_AC:
        pinbench(b, CEA_BENCH_AC_MS, 100.0f, 1u, CEA_BP_AC, 0, 0);
        return;
    case CEA_BENCH_FAN:
        pinbench(b, CEA_BENCH_FAN_MS, 100.0f, 1u, CEA_BP_FAN, 0, 0);
        return;
    case CEA_BENCH_IDLE:
        b->idle_bench = 1;              /* startIdleBench(): the idle controller drives it */
        return;
    case CEA_BENCH_IDLE2:
        pin_cfg(b, c, CEA_BP_IDLE2, 0);
        return;
    case CEA_BENCH_FAN2:
        pinbench(b, 3000.0f, 100.0f, 1u, CEA_BP_FAN2, 0, 0);
        return;
    case CEA_BENCH_CANCEL:
        b->cancel = 1;
        return;
    default:
        /* a bench index this build does not know must not reboot the ECU (#10285) */
        b->warnings++;
        return;
    }
}

void cea_bench_ts(cea_bench *b, const cea_bench_cfg *c, unsigned subsystem, unsigned index,
                  int engine_running)
{
    unsigned hw;

    subsystem &= 0xFFFFu;               /* rusEFI's arguments are uint16_t */
    index &= 0xFFFFu;
    hw = (index >> 8) < 8u ? (index >> 8) : 0xFFu;  /* "Hack until we fix canReWidebandHwIndex" */
    switch (subsystem) {
    case CEA_TS_UNUSED_0:
    case CEA_TS_CLEAR_WARNINGS:
        b->clear_warnings = 1;
        break;
    case CEA_TS_IGNITION:
        if (!engine_running) {
            if (index < 1u || index > c->cylinders)
                break;                  /* "Invalid index" */
            pin_cfg(b, c, CEA_BP_COIL, (int)index);
        }
        break;
    case CEA_TS_INJECTOR:
        if (!engine_running) {
            if (index < 1u || index > c->cylinders)
                break;
            pin_cfg(b, c, CEA_BP_INJECTOR, (int)index);
        }
        break;
    case CEA_TS_SOLENOID:
        if (!engine_running) {
            if (index < 1u || index > c->tcu_solenoids)
                break;
            pinbench(b, 1000.0f, 1000.0f, c->count, CEA_BP_SOLENOID, (int)index, 0);
        }
        break;
    case CEA_TS_LUA_OUTPUT:
        if (!engine_running) {
            if (index < 1u || index > c->lua_outputs)
                break;
            pinbench(b, 4.0f, CEA_SC(c->off_time_x10, 10, 1), c->count, CEA_BP_LUA_OUT, (int)index, 0);
        }
        break;
    case CEA_TS_X14:
        b->x14_cmd = index;             /* ETB, stimulator, SD, wideband: the caller's */
        b->x14_pending = 1;
        break;
    case CEA_TS_WIDEBAND:
        b->wb_subsystem = subsystem;
        b->wb_hw_index = 0xFFu;
        b->wb_value = index & 0xFFu;    /* setWidebandOffset(uint8_t, uint8_t) */
        b->wb_file = 0;
        b->wb_pending = 1;
        break;
    case CEA_TS_WIDEBAND_SET_IDX_BY_ID:
    case CEA_TS_WIDEBAND_SET_SENS_BY_ID:
        b->wb_subsystem = subsystem;
        b->wb_hw_index = hw;
        b->wb_value = index & 0xFFu;
        b->wb_file = 0;
        b->wb_pending = 1;
        break;
    case CEA_TS_WIDEBAND_PING_BY_ID:
        b->wb_subsystem = subsystem;
        b->wb_hw_index = index >> 8;
        b->wb_value = 0;
        b->wb_file = 0;
        b->wb_pending = 1;
        break;
    case CEA_TS_WIDEBAND_FLASH_BY_ID:
    case CEA_TS_WIDEBAND_FLASH_BY_ID_FILE:
        b->wb_subsystem = subsystem;
        b->wb_hw_index = hw;
        b->wb_value = 0;
        b->wb_file = subsystem == CEA_TS_WIDEBAND_FLASH_BY_ID_FILE;
        b->wb_pending = 1;
        break;
    case CEA_TS_WIDEBAND_RESTART:
        b->wb_subsystem = subsystem;
        b->wb_hw_index = 0xFFu;
        b->wb_value = 0;
        b->wb_file = 0;
        b->wb_pending = 1;
        break;
    case CEA_TS_JUMP_DFU:
        b->dfu_pending = 1;
        break;
    case CEA_TS_REBOOT:
        b->reboot_pending = 1;
        break;
    case CEA_TS_BENCH:
        cea_bench_category(b, c, index);
        break;
    case CEA_TS_SET_ENGINE_TYPE:
        b->set_engine_type = index;
        break;
    case CEA_TS_BOARD_ACTION:
        b->board_action = index;
        break;
    case CEA_TS_SET_DEFAULT_ENGINE:
        b->set_default_engine = 1;
        break;
    case CEA_TS_STOP_ENGINE:
        b->stop_engine = 1;
        break;
    default:
        b->warnings++;                  /* "Unexpected bench subsystem" */
        break;
    }
}

int cea_bench_take(cea_bench *b, cea_bench_req *out)
{
    if (!b->req.pending) {
        out->pending = 0;
        out->pin = CEA_BP_NONE;
        out->index = 0;
        out->on_ms = out->off_ms = 0.0f;
        out->count = 0;
        out->swap = 0;
        return 0;
    }
    *out = b->req;
    b->req.pending = 0;
    return 1;
}

int cea_bench_can(cea_bench *b, const cea_bench_cfg *c, p_u32 eid, const unsigned char data[8],
                  int engine_running)
{
    if (data[0] != (unsigned char)CEA_CAN_BENCH_HEADER)
        return 0;
    if (eid == (p_u32)CEA_CAN_DASH_ALIVE_ID) {
        b->dash_alive++;                /* the caller sends ECU_IMAGE_INFO */
        return 0;
    }
    if (eid == (p_u32)CEA_CAN_USER_CONTROL_ID) {
        /* 0x77000C 0x66 reserved subsystem(lsb, msb) index(lsb, msb) */
        unsigned sub = (unsigned)data[2] | ((unsigned)data[3] << 8);
        unsigned idx = (unsigned)data[4] | ((unsigned)data[5] << 8);

        cea_bench_ts(b, c, sub, idx, engine_running);
        return 1;
    }
    return 0;
}
