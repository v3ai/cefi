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
 *   - the unused tune fields hpfpPid_iTermMin / iTermMax are not carried;
 *   - the settings are the tune's own fields, read in place with ce_tab (rusEFI's interpolate2d and interpolate3d on the
 *     scaled_channel types; a table is not converted to float): a value is the stored count times its scale, a bin is
 *     compared as the input times its multiplier. A tune only promises that every element is within its limits, so the
 *     lookups are total (ce_tab) and the pump's divisions are guarded. */
#include "ce_hpfp.h"
#include "ce_fmath.h"
#include "ce_tab.h"
#include "ce_cfg2.h"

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

/* ensureArrayIsAscending on stored counts: strictly increasing (a stored count is always finite) */
#define CE_ASC(name) static p_bool name##_asc(const ce_cfg *c) \
{ int i; for (i = 1; i < (int)(sizeof(c->name) / sizeof(c->name[0])); i++) if (!(c->name[i] > c->name[i - 1])) return P_FALSE; return P_TRUE; }
CE_ASC(hpfpCompensationRpmBins)
CE_ASC(hpfpDeadtimeVoltsBins)
CE_ASC(hpfpLobeProfileQuantityBins)
CE_ASC(hpfpTargetRpmBins)
CE_ASC(hpfpTargetLoadBins)

p_bool ce_hpfp_validate(const ce_cfg *c)
{
    int expect;
    float last;

    if (c->hpfpCamLobes == 0)
        return P_TRUE;
    expect = 360 / (int)c->hpfpCamLobes;
    /* rusEFI compares the int with the float angle (x0.5): exact equality */
    last = (float)c->hpfpLobeProfileAngle[CE_HPFP_LOBE_PROFILE_SIZE - 1] * CE_S_hpfpLobeProfileAngle;
    if (!(last >= (float)expect && last <= (float)expect))
        return P_FALSE;
    return (p_bool)(hpfpCompensationRpmBins_asc(c) && hpfpDeadtimeVoltsBins_asc(c) &&
                    hpfpLobeProfileQuantityBins_asc(c) && hpfpTargetRpmBins_asc(c) && hpfpTargetLoadBins_asc(c));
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

p_bool ce_hpfp_is_gdi(const ce_cfg *c, p_bool valve_ok)
{
    if (!c->hpfpCamLobes)
        return P_FALSE;
    return valve_ok ? P_TRUE : P_FALSE;      /* EFI_PROD_CODE: enginePins.hpfpValve.isInitialized() */
}

/* ---- HpfpLobe */

float ce_hpfp_next_lobe(ce_hpfp *h, const ce_cfg *c, const ce_hpfp_in *in)
{
    int lobes = (int)c->hpfpCamLobes;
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

    if (c->hpfpCam != CE_HPFP_CAM_NONE) {
        /* the pump runs in the cam angle domain, half the crank speed on a four stroke */
        int mult = ce_f2i(in->cycle_deg) / 360;
        int cam_index = (int)c->hpfpCam - 1;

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
    return ((float)c->hpfpPeakPos + vvt) + (float)((long)next_index * 720L / (long)lobes);
}

/* ---- HpfpQuantity */

float ce_hpfp_fuel_percent(const ce_cfg *c, const ce_hpfp_in *in, float rpm)
{
    float per_cycle, per_lobe, vol = CE_F_hpfpPumpVolume(c);

    if (!c->hpfpCamLobes || vol <= 0.0f)
        return 0.0f;

    per_cycle = in->injection_mass_g * (1.0f / CE_HPFP_FUEL_DENSITY) * (float)c->cylinders;
    per_lobe = per_cycle / (float)c->hpfpCamLobes;
    /* hpfpCompensation [cc/lobe][rpm], % */
    return 100.0f * per_lobe / vol +
           ce_tab2_s08_u08_u16(c->hpfpCompensation, 1.0f, c->hpfpCompensationRpmBins, CE_BM_hpfpCompensationRpmBins,
                               CE_HPFP_COMP_RPM_SIZE, c->hpfpCompensationLoadBins, CE_BM_hpfpCompensationLoadBins,
                               CE_HPFP_COMP_SIZE, rpm, per_lobe);
}

float ce_hpfp_pi(ce_hpfp *h, const ce_cfg *c, const ce_hpfp_in *in, float rpm,
                 float calc_fuel_percent)
{
    float load = in->load;
    float possible, err, i_div, i_factor, unclamped;

    possible = h->pressure_target_kpa - ((float)c->hpfpTargetDecay * (CE_HPFP_PERIOD_MS / 1000.0f));
    /* hpfpTarget [load][rpm], kPa */
    h->pressure_target_kpa = std_max(possible,
        ce_tab2_u16_u08_u16(c->hpfpTarget, 1.0f, c->hpfpTargetRpmBins, CE_BM_hpfpTargetRpmBins, CE_HPFP_TARGET_SIZE,
                            c->hpfpTargetLoadBins, CE_BM_hpfpTargetLoadBins, CE_HPFP_TARGET_SIZE, rpm, load));

    if (!in->fp_ok)
        return 0.0f;

    err = h->pressure_target_kpa - in->fp_kpa;
    h->p_control_percent = err * CE_F_hpfpPidP(c);
    i_div = 1000.0f *   /* ms/sec */
            60.0f *     /* sec/min -> ms/min */
            2.0f;       /* rev/cycle -> (rev * ms) / (min * cycle) */
    i_factor = CE_F_hpfpPidI(c) *           /* % / (kPa * lobe) */
               rpm *                        /* (% * revs) / (kPa * lobe * min) */
               (float)c->hpfpCamLobes *     /* lobes/cycle */
               (CE_HPFP_PERIOD_MS / i_div); /* % / kPa */
    unclamped = h->i_control_percent + err * i_factor;
    /* clamp so that calc_fuel_percent + i_control_percent is within 0 to 100 %: the I
       term can override the fuel calculation over the long term; the P term may drive
       the total beyond for short term errors */
    h->i_control_percent = clampf(-calc_fuel_percent, unclamped, 100.0f - calc_fuel_percent);
    return h->p_control_percent + h->i_control_percent;
}

float ce_hpfp_pump_angle(ce_hpfp *h, const ce_cfg *c, const ce_hpfp_in *in, float rpm)
{
    float total;

    if (!c->hpfpCamLobes || CE_F_hpfpPumpVolume(c) <= 0.0f) {
        h->fuel_requested_percent = 0.0f;
        h->fuel_requested_percent_pi = 0.0f;
        return 0.0f;
    }
    h->fuel_requested_percent = ce_hpfp_fuel_percent(c, in, rpm);
    h->fuel_requested_percent_pi = ce_hpfp_pi(h, c, in, rpm, h->fuel_requested_percent);
    total = h->fuel_requested_percent + h->fuel_requested_percent_pi;
    /* to degrees through the lobe profile */
    return ce_curve_u08_u08(c->hpfpLobeProfileQuantityBins, CE_BM_hpfpLobeProfileQuantityBins, c->hpfpLobeProfileAngle,
                            CE_S_hpfpLobeProfileAngle, CE_HPFP_LOBE_PROFILE_SIZE, total);
}

void ce_hpfp_reset_quantity(ce_hpfp *h)
{
    h->i_control_percent = 0.0f;
    h->pressure_target_kpa = 0.0f;
}

/* ---- HpfpController */

p_bool ce_hpfp_fast(ce_hpfp *h, const ce_cfg *c, const ce_hpfp_in *in, ce_hpfp_ev *ev)
{
    float rpm = in->rpm;

    h->is_active = !(rpm < CE_HPFP_MIN_RPM || !ce_hpfp_is_gdi(c, in->valve_ok) ||
                     CE_F_hpfpPumpVolume(c) <= 0.0f || !in->valve_ok);
    if (!h->is_active) {
        ce_hpfp_reset_quantity(h);
        h->requested_pump = 0.0f;
        h->deadangle = 0.0f;
        return P_FALSE;
    } else {
        /* the solenoid deadtime, ms to degrees at this rpm */
        float vb = in->vbatt_ok ? in->vbatt : 12.0f;       /* VBAT_FALLBACK_VALUE */
        float deadtime_ms = ce_curve_u08_u16(c->hpfpDeadtimeVoltsBins, 1.0f, c->hpfpDeadtimeMS, CE_S_hpfpDeadtimeMS,
                                             CE_HPFP_DEADTIME_SIZE, vb);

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

p_bool ce_hpfp_next_event(ce_hpfp *h, const ce_cfg *c, const ce_hpfp_in *in, ce_hpfp_ev *ev)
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

    h->angle_above_min = requested > (float)c->hpfpMinAngle;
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

p_bool ce_hpfp_event(ce_hpfp *h, const ce_cfg *c, const ce_hpfp_in *in, int kind,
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
        next->angle = h->deadangle + (float)c->hpfpActivationAngle;
        return P_TRUE;
    }
    h->valve_state = 0;
    h->deactivation_phase = phase;
    return ce_hpfp_next_event(h, c, in, next);
}
