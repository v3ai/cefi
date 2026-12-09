/* ce_hpfp.c - high pressure fuel pump (GDI) controller (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/engine_cycle/high_pressure_fuel_pump.cpp / .h / .txt
 *      (Scott Smith, (c) 2021: HpfpLobe, HpfpQuantity, HpfpController)
 *   firmware/controllers/algo/defaults/default_base_engine.cpp (setDefaultHPFP,
 *      setGdiDefaults), firmware/config/engines/custom_engine.cpp
 *      (setBoschHDEV_5_injectors: lobe profile) for the defaults
 *   firmware/libfirmware/util: interpolation.h, rusefi_math.cpp (clampF, minF, maxF)
 *   firmware/controllers/trigger/decoders/trigger_structure.cpp (wrapAngle)
 *
 * The float math is rusEFI's, in rusEFI's operation order, so its unit tests give
 * the same numbers (tests/test_hpfp.c). Deviations from rusEFI are marked "cefi:":
 *   - no EngineModule/Sensor/scheduler classes: the inputs arrive in a ce_hpfp_in,
 *     the events leave as ce_hpfp_ev for the platform's angle scheduler;
 *   - the prod-only criticalAssert on the trigger tooth count is left to the caller
 *     (the wheel must have more than cam_lobes * 6 teeth);
 *   - the unused tune fields hpfpPid_iTermMin / iTermMax are not carried. */
#include "ce_hpfp.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

/* ---- rusEFI helpers (libfirmware rusefi_math.cpp) */
static float maxf(float a, float b)
{
    return a > b ? a : b;
}

static float minf(float a, float b)
{
    return a < b ? a : b;
}

/* std::max<float>(a, b) */
static float std_max(float a, float b)
{
    return a < b ? b : a;
}

/* clampF(min, clamp, max) */
static float clampf(float lo, float x, float hi)
{
    return maxf(lo, minf(x, hi));
}

/* interpolate3d: table[row (y)][col (x)], as ce_fuel.c's (kept private there). cefi: the row
   stride is a parameter so a table can be indexed in place. ny and nx must be >= 2. */
float ce_hpfp_interp3s(const float *table, int stride, const float *ybins, int ny, float y,
                      const float *xbins, int nx, float x)
{
    int ri, ci;
    float rf, cf, ll, ul, lr, ur, left, right;

    if (ce_fisnan(y) || y <= ybins[0]) {
        ri = 0;
        rf = 0.0f;
    } else if (y >= ybins[ny - 1]) {
        ri = ny - 2;
        rf = 1.0f;
    } else {
        for (ri = 0; ri < ny - 1; ri++)
            if (ybins[ri + 1] > y)
                break;
        rf = (y - ybins[ri]) / (ybins[ri + 1] - ybins[ri]);
    }
    if (ce_fisnan(x) || x <= xbins[0]) {
        ci = 0;
        cf = 0.0f;
    } else if (x >= xbins[nx - 1]) {
        ci = nx - 2;
        cf = 1.0f;
    } else {
        for (ci = 0; ci < nx - 1; ci++)
            if (xbins[ci + 1] > x)
                break;
        cf = (x - xbins[ci]) / (xbins[ci + 1] - xbins[ci]);
    }
    ll = table[ri * stride + ci];
    ul = table[(ri + 1) * stride + ci];
    lr = table[ri * stride + ci + 1];
    ur = table[(ri + 1) * stride + ci + 1];
    left = ul * rf + ll * (1.0f - rf);
    right = ur * rf + lr * (1.0f - rf);
    return right * cf + left * (1.0f - cf);
}

float ce_hpfp_interp3(const float *table, const float *ybins, int ny, float y, const float *xbins,
                     int nx, float x)
{
    return ce_hpfp_interp3s(table, nx, ybins, ny, y, xbins, nx, x);
}

p_bool ce_hpfp_axes_ok(const float *axis, int n)
{
    int i;

    /* cefi: rusEFI's ensureArrayIsAscending also refuses NaN and infinities */
    for (i = 0; i < n; i++)
        if (!ce_fisfinite(axis[i]))
            return P_FALSE;
    for (i = 1; i < n; i++)
        if (!(axis[i] > axis[i - 1]))
            return P_FALSE;
    return P_TRUE;
}

p_bool ce_hpfp_validate(const ce_hpfp_cfg *c)
{
    int expect;

    if (c->cam_lobes <= 0)
        return P_TRUE;
    expect = 360 / c->cam_lobes;
    /* rusEFI compares the int with the float angle: exact equality, written as two
       comparisons (-Wfloat-equal); NaN fails both */
    {
        float last = c->lobe_angle[CE_HPFP_LOBE_PROFILE_SIZE - 1];

        if (!(last >= (float)expect && last <= (float)expect))
            return P_FALSE;
    }
    return (p_bool)(ce_hpfp_axes_ok(c->comp_rpm, CE_HPFP_COMP_RPM_SIZE) &&
                    ce_hpfp_axes_ok(c->dead_volts, CE_HPFP_DEADTIME_SIZE) &&
                    ce_hpfp_axes_ok(c->lobe_qty, CE_HPFP_LOBE_PROFILE_SIZE) &&
                    ce_hpfp_axes_ok(c->target_rpm, CE_HPFP_TARGET_SIZE) &&
                    ce_hpfp_axes_ok(c->target_load, CE_HPFP_TARGET_SIZE));
}

/* wrapAngle: into [0, cycle). cefi: a NaN or an absurd angle (rusEFI raises a firmware
   error for them) gives 0, and the loops cannot run long. */
static float wrap_angle(float a, float cycle)
{
    if (ce_fisnan(a) || a > 10000000.0f || a < -10000000.0f)
        return 0.0f;
    if (!(cycle > 0.0f))
        return a;
    while (a < 0.0f)
        a += cycle;
    while (a >= cycle)
        a -= cycle;
    return a;
}

/* ---- defaults */

/* setLinearCurve: interpolateMsg line from `from` at 0 to `to` at n-1, efiRound(prec) */
static void lin_curve(float *a, int n, float from, float to, float prec)
{
    int i;
    float slope = (to - from) / (float)(n - 1);

    for (i = 0; i < n; i++) {
        float v = slope * (float)i + from;
        a[i] = (float)ce_f2i_round(v / prec) * prec;
    }
}

void ce_hpfp_defaults(ce_hpfp_cfg *c)
{
    /* Bosch HDEV 5 / three-lobe pump profile (custom_engine.cpp setBoschHDEV_5_injectors) */
    static const float qty[CE_HPFP_LOBE_PROFILE_SIZE] = {
        0.0f, 1.0f, 4.5f, 9.5f, 16.5f, 25.0f, 34.5f, 45.0f,
        55.0f, 65.5f, 75.0f, 83.5f, 90.5f, 95.5f, 99.0f, 100.0f };
    static const float ang3[CE_HPFP_LOBE_PROFILE_SIZE] = {
        0.0f, 7.5f, 16.5f, 24.0f, 32.0f, 40.0f, 48.0f, 56.0f,
        64.0f, 72.0f, 80.0f, 88.0f, 96.0f, 103.5f, 112.5f, 120.0f };
    /* setRpmTableBin for 10 cells (800 .. 7000): 650, 800, 1450, ... 5350, 7000 */
    static const float rpm10[CE_HPFP_TARGET_SIZE] = {
        650.0f, 800.0f, 1450.0f, 2100.0f, 2750.0f, 3400.0f, 4050.0f, 4700.0f, 5350.0f, 7000.0f };
    int i, j;
    float mult;

    c->cam_lobes = 3;               /* setDefaultHPFP (not in the unit tests) */
    c->cam = CE_HPFP_CAM_NONE;
    c->peak_pos = 10;
    c->min_angle = 10;
    c->activation_angle = 30;
    c->pump_volume = 0.290f;
    c->pid_p = 0.01f;
    c->pid_i = 0.0003f;
    c->target_decay = 2000.0f;
    c->cylinders = 4;
    mult = 3.0f / (float)c->cam_lobes;   /* setHpfpLobeProfileAngle(3) */
    for (i = 0; i < CE_HPFP_LOBE_PROFILE_SIZE; i++) {
        c->lobe_qty[i] = qty[i];
        c->lobe_angle[i] = mult * ang3[i];
    }
    /* setLinearCurve(hpfpDeadtimeVoltsBins, 8, 16, 0.5), stored in a uint8: truncated */
    lin_curve(c->dead_volts, CE_HPFP_DEADTIME_SIZE, 8.0f, 16.0f, 0.5f);
    for (i = 0; i < CE_HPFP_DEADTIME_SIZE; i++) {
        c->dead_volts[i] = (float)ce_f2i(c->dead_volts[i]);
        c->dead_ms[i] = 0.0f;
    }
    for (i = 0; i < CE_HPFP_TARGET_SIZE; i++) {
        c->target_rpm[i] = rpm10[i];
        for (j = 0; j < CE_HPFP_TARGET_SIZE; j++)
            c->target[i][j] = 5000.0f;       /* setTable(hpfpTarget, 5000) */
    }
    lin_curve(c->target_load, CE_HPFP_TARGET_SIZE, 0.0f, 180.0f, 1.0f);
    for (i = 0; i < CE_HPFP_COMP_RPM_SIZE; i++)
        c->comp_rpm[i] = rpm10[i];
    lin_curve(c->comp_load, CE_HPFP_COMP_SIZE, 0.005f, 0.120f, 0.001f);
    for (i = 0; i < CE_HPFP_COMP_SIZE; i++)
        for (j = 0; j < CE_HPFP_COMP_RPM_SIZE; j++)
            c->comp[i][j] = 0.0f;
}

void ce_hpfp_init(ce_hpfp *h)
{
    h->requested_pump = 0.0f;
    h->fuel_requested_percent = 0.0f;
    h->fuel_requested_percent_pi = 0.0f;
    h->no_valve = 0;
    h->angle_above_min = 0;
    h->is_active = 0;
    h->valve_state = 0;
    h->pressure_target_kpa = 0.0f;
    h->p_control_percent = 0.0f;
    h->i_control_percent = 0.0f;
    h->next_lobe = 0;
    h->di_next_start = 0.0f;
    h->activation_phase = 0.0f;
    h->deactivation_phase = 0.0f;
    h->deadangle = 0.0f;
    h->lobe_index = 0;
    h->running = 0;
}

p_bool ce_hpfp_is_gdi(const ce_hpfp_cfg *c, p_bool valve_ok)
{
    if (!c->cam_lobes)
        return P_FALSE;
    return valve_ok ? P_TRUE : P_FALSE;      /* EFI_PROD_CODE: enginePins.hpfpValve.isInitialized() */
}

/* ---- HpfpLobe */

float ce_hpfp_next_lobe(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in)
{
    int lobes = c->cam_lobes;
    int next_index;
    float vvt = 0.0f;

    if (!lobes)
        return 0.0f;

    /* which lobe are we on? Insufficient if the number of lobes changed by more than 2x
       at once, but it corrects itself quickly (rusEFI) */
    next_index = h->lobe_index + 1;
    if (next_index >= lobes)
        next_index -= lobes;
    h->lobe_index = next_index;

    if (c->cam != CE_HPFP_CAM_NONE) {
        /* the pump runs in the cam angle domain, half the crank speed on a four stroke */
        int mult = ce_f2i(in->cycle_deg) / 360;
        int cam_index = c->cam - 1;

        /* cefi: a cam setting beyond EX2, or a two stroke cycle of under 360, is not
           divided by zero */
        if (cam_index > 3)
            cam_index = 3;
        if (mult < 1)
            mult = 1;
        vvt = in->vvt[cam_index / 2][cam_index % 2] / (float)mult;
    }

    /* rusEFI: "heh, looks like we assume 4 stroke here?" The 720 and the integer
       division (losing the fraction when 720 is not divisible by the lobe count) are
       rusEFI's; test HPFP.LobeAngleTruncated pins that. */
    return ((float)c->peak_pos + vvt) + (float)((long)next_index * 720L / (long)lobes);
}

/* ---- HpfpQuantity */

float ce_hpfp_fuel_percent(const ce_hpfp_cfg *c, const ce_hpfp_in *in, float rpm)
{
    float per_cycle, per_lobe;

    if (!c->cam_lobes || c->pump_volume <= 0.0f)
        return 0.0f;

    per_cycle = in->injection_mass_g * (1.0f / CE_HPFP_FUEL_DENSITY) * (float)c->cylinders;
    per_lobe = per_cycle / (float)c->cam_lobes;
    return 100.0f * per_lobe / c->pump_volume +
           ce_hpfp_interp3(&c->comp[0][0], c->comp_load, CE_HPFP_COMP_SIZE, per_lobe, c->comp_rpm,
                   CE_HPFP_COMP_RPM_SIZE, rpm);
}

float ce_hpfp_pi(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, float rpm,
                 float calc_fuel_percent)
{
    float load = in->load;
    float possible, err, i_div, i_factor, unclamped;

    possible = h->pressure_target_kpa - (c->target_decay * (CE_HPFP_PERIOD_MS / 1000.0f));
    h->pressure_target_kpa = std_max(possible,
        ce_hpfp_interp3(&c->target[0][0], c->target_load, CE_HPFP_TARGET_SIZE, load, c->target_rpm,
                CE_HPFP_TARGET_SIZE, rpm));

    if (!in->fp_ok)
        return 0.0f;

    err = h->pressure_target_kpa - in->fp_kpa;
    h->p_control_percent = err * c->pid_p;
    i_div = 1000.0f *   /* ms/sec */
            60.0f *     /* sec/min -> ms/min */
            2.0f;       /* rev/cycle -> (rev * ms) / (min * cycle) */
    i_factor = c->pid_i *                   /* % / (kPa * lobe) */
               rpm *                        /* (% * revs) / (kPa * lobe * min) */
               (float)c->cam_lobes *        /* lobes/cycle */
               (CE_HPFP_PERIOD_MS / i_div); /* % / kPa */
    unclamped = h->i_control_percent + err * i_factor;
    /* clamp so that calc_fuel_percent + i_control_percent is within 0 to 100 %: the I
       term can override the fuel calculation over the long term; the P term may drive
       the total beyond for short term errors */
    h->i_control_percent = clampf(-calc_fuel_percent, unclamped, 100.0f - calc_fuel_percent);
    return h->p_control_percent + h->i_control_percent;
}

float ce_hpfp_pump_angle(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, float rpm)
{
    float total;

    if (!c->cam_lobes || c->pump_volume <= 0.0f) {
        h->fuel_requested_percent = 0.0f;
        h->fuel_requested_percent_pi = 0.0f;
        return 0.0f;
    }
    h->fuel_requested_percent = ce_hpfp_fuel_percent(c, in, rpm);
    h->fuel_requested_percent_pi = ce_hpfp_pi(h, c, in, rpm, h->fuel_requested_percent);
    total = h->fuel_requested_percent + h->fuel_requested_percent_pi;
    /* to degrees through the lobe profile */
    return ce_fx_interp(c->lobe_qty, c->lobe_angle, CE_HPFP_LOBE_PROFILE_SIZE, total);
}

void ce_hpfp_reset_quantity(ce_hpfp *h)
{
    h->i_control_percent = 0.0f;
    h->pressure_target_kpa = 0.0f;
}

/* ---- HpfpController */

p_bool ce_hpfp_fast(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, ce_hpfp_ev *ev)
{
    float rpm = in->rpm;

    h->is_active = !(rpm < CE_HPFP_MIN_RPM || !ce_hpfp_is_gdi(c, in->valve_ok) ||
                     c->pump_volume <= 0.0f || !in->valve_ok);
    if (!h->is_active) {
        ce_hpfp_reset_quantity(h);
        h->requested_pump = 0.0f;
        h->deadangle = 0.0f;
        return P_FALSE;
    } else {
        /* the solenoid deadtime, ms to degrees at this rpm */
        float vb = in->vbatt_ok ? in->vbatt : 12.0f;       /* VBAT_FALLBACK_VALUE */
        float deadtime_ms = ce_fx_interp(c->dead_volts, c->dead_ms, CE_HPFP_DEADTIME_SIZE, vb);

        h->deadangle = deadtime_ms * rpm * (360.0f / 60.0f / 1000.0f);
        /* deadtime first, then the pump: a non-zero pump is what makes things happen */
        h->requested_pump = ce_hpfp_pump_angle(h, c, in, rpm);
        if (!h->running) {
            h->running = 1;
            return ce_hpfp_next_event(h, c, in, ev);
        }
    }
    return P_FALSE;
}

p_bool ce_hpfp_next_event(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, ce_hpfp_ev *ev)
{
    float lobe_angle, requested;

    h->no_valve = !in->valve_ok;
    if (h->no_valve) {
        h->running = 0;
        return P_FALSE;
    }
    lobe_angle = ce_hpfp_next_lobe(h, c, in);
    h->next_lobe = h->lobe_index;
    requested = h->requested_pump;

    h->angle_above_min = requested > (float)c->min_angle;
    if (h->angle_above_min) {
        /* rusEFI TODO: some manuals suggest also subtracting the peak time */
        h->di_next_start = wrap_angle(lobe_angle - requested - h->deadangle, in->cycle_deg);
        ev->kind = CE_HPFP_EV_ON;
        ev->absolute = 1;
        ev->angle = h->di_next_start;
        /* the off event is scheduled when the valve turns on */
    } else {
        /* not opening the valve this time, but the off event still schedules the next lobe */
        ev->kind = CE_HPFP_EV_OFF;
        ev->absolute = 1;
        ev->angle = wrap_angle(lobe_angle, in->cycle_deg);
    }
    return P_TRUE;
}

p_bool ce_hpfp_event(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, int kind,
                     float phase, ce_hpfp_ev *next)
{
    if (kind == CE_HPFP_EV_ON) {
        h->valve_state = 1;
        h->activation_phase = phase;
        /* Scheduling the close right after the open means the valve is turned off in a
           known time even if the engine stops. The close needs no precision: the
           solenoid latches itself once the pump pressurises, and holds to the top. */
        next->kind = CE_HPFP_EV_OFF;
        next->absolute = 0;
        next->angle = h->deadangle + (float)c->activation_angle;
        return P_TRUE;
    }
    h->valve_state = 0;
    h->deactivation_phase = phase;
    return ce_hpfp_next_event(h, c, in, next);
}
