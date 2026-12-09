/* ce_dyno.c - DynoView, the virtual dyno (universal C).
 * Translated from rusEFI firmware/controllers/algo/dynoview.cpp and dynoview.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: a plain struct instead of the class; the settings come from ce_dyno_cfg;
 * powf and sqrtf are ce_fpow and ce_fsqrt (docs/PORTING.md), so results differ from
 * rusEFI in the last bits of a float; the clock is a parameter; the DynoPoint members
 * rusEFI leaves uninitialized are zero; abs() on ints is written out; the float-to-int
 * conversions go through ce_f2i/ce_f2u. */
#include "ce_dyno.h"
#include "ce_fmath.h"

#define DYNO_VIEW_TPS_MIN_FOR_RUN       30
#define DYNO_VIEW_RPM_DIFF_SMOOTH       30
#define DYNO_VIEW_LOG_TIME_SMOOTH_SEC   0.05f
#define DYNO_VIEW_TPS_DIFF_TO_RESET_RUN 10
#define DYNO_VIEW_RPM_FALL_TO_RESET_RUN 60

#define STD_ATMOSPHERE 101.32500411216164f     /* controllers/sensors/impl/map.h */
#define C_K_OFFSET 273.15f                      /* controllers/algo/fuel_math.h */

void ce_dyno_defaults(ce_dyno_cfg *c)
{
    c->rpm_step = 100;
    c->sae_temp_c = 20;
    c->sae_baro_kpa = STD_ATMOSPHERE;
    c->sae_humidity = 80;
    c->wheel_dia_inch = 18;
    c->tire_width_mm = 235;
    c->wheel_aspect = 40;
    c->gear_primary = 1.0f;
    c->gear_ratio = 1.0f;
    c->gear_final = 4.2f;
    c->car_mass_kg = 1000;
    c->cargo_mass_kg = 95;
    c->drag_coeff = 0.29f;
    c->frontal_area_m2 = 1.85f;
}

static void clear_point(ce_dyno_point *p)
{
    p->rpm = 0;
    p->time = p->tps = 0.0f;
    p->engine_rps = p->axle_rps = p->v_ms = p->mph = p->distance_m = p->a_ms2 = 0.0f;
    p->force_n = p->force_drag_n = p->force_total_n = 0.0f;
    p->torque_wheel_nm = p->torque_nm = p->torque_lbft = p->hp = 0.0f;
}

void ce_dyno_clear(ce_dyno *d)
{
    int i;
    d->torque_nm = 0.0f;
    d->hp = 0.0f;
    d->air_density = 1.225f;                    /* 15C */
    d->wheel_mm = 0;
    d->sae_baro_corr = d->sae_baro_mmhg = d->sae_temp_corr = d->sae_vapor = d->sae_corr = 0.0f;
    clear_point(&d->pt);
    clear_point(&d->prev);
    d->count = 0;
    d->count_rpm = 0;
    d->prev_rpm = 0;
    for (i = 0; i < CE_DYNO_WINDOW; i++)
        d->tail_hp[i] = d->tail_torque[i] = 0.0f;
    for (i = 0; i < CE_DYNO_WINDOW_RPM; i++)
        d->tail_rpm[i] = 0.0f;
    d->initialized = P_FALSE;
}

/* DynoView::reset */
static void dyno_reset(ce_dyno *d)
{
    d->prev.rpm = -1;
    d->prev.time = -1.0f;
    d->prev.tps = -1.0f;
    d->count = 0;
    d->count_rpm = 0;
    d->torque_nm = 0.0f;
    d->hp = 0.0f;
}

void ce_dyno_init(ce_dyno *d, const ce_dyno_cfg *c)
{
    float t, e;
    if (d->initialized)
        return;
    d->initialized = P_TRUE;

    d->wheel_mm = (p_s32)(ce_f2u((float)c->wheel_dia_inch * 25.4f +
                                 (float)c->tire_width_mm * (float)c->wheel_aspect * 0.01f * 2.0f) &
                          0xFFFFu);                 /* rusEFI: (uint16_t) */

    t = (float)c->sae_temp_c;
    e = ce_fpow(10.0f, (7.5f * t) / (237.3f + t));
    d->sae_vapor = 6.1078f * e * .02953f * ((float)c->sae_humidity / 100.0f);
    d->sae_baro_mmhg = 29.23f * (c->sae_baro_kpa / 100.0f);
    d->sae_baro_corr = 29.23f / (d->sae_baro_mmhg - d->sae_vapor);
    d->sae_temp_corr = ce_fsqrt(((float)c->sae_temp_c + C_K_OFFSET) / 298.0f);
    d->sae_corr = 1.176f * (d->sae_baro_corr * d->sae_temp_corr) - .176f;

    dyno_reset(d);
}

static p_s32 iabs(p_s32 v)
{
    return v < 0 ? -v : v;
}

/* DynoView::move: shift the window by one, newest at index 0 */
static void win_move(int size, float *data)
{
    int i;
    for (i = size - 1; i > 0; --i)
        data[i] = data[i - 1];
}

/* DynoView::accumulate_window: mean of the first `size` entries, summed oldest first */
static float win_mean(int size, const float *data)
{
    float sum = 0.0f;
    int i;
    for (i = 0; i < size; ++i)
        sum += data[size - i - 1];
    return sum / (float)size;
}

p_bool ce_dyno_on_rpm(ce_dyno *d, const ce_dyno_cfg *c, p_s32 rpm, float time, float tps)
{
    ce_dyno_point *pt = &d->pt, *prev = &d->prev;
    float gear;
    int n;

    if (tps < (float)DYNO_VIEW_TPS_MIN_FOR_RUN ||
        prev->tps - tps > (float)DYNO_VIEW_TPS_DIFF_TO_RESET_RUN) {
        dyno_reset(d);
        return P_FALSE;
    }

    if (prev->rpm > 0 && prev->time > 0.0f) {
        if (iabs(rpm - d->prev_rpm) < 1)
            return P_FALSE;
        d->prev_rpm = rpm;

        /* more smoothly */
        if ((time - prev->time) < DYNO_VIEW_LOG_TIME_SMOOTH_SEC)
            return P_FALSE;

        if (iabs(rpm - prev->rpm) < DYNO_VIEW_RPM_DIFF_SMOOTH)
            return P_FALSE;

        win_move(CE_DYNO_WINDOW_RPM, d->tail_rpm);
        d->tail_rpm[0] = (float)rpm;

        d->count_rpm++;
        n = d->count_rpm < CE_DYNO_WINDOW_RPM ? d->count_rpm : CE_DYNO_WINDOW_RPM;
        pt->rpm = ce_f2i(win_mean(n, d->tail_rpm));

        if (pt->rpm + DYNO_VIEW_RPM_FALL_TO_RESET_RUN < prev->rpm) {
            dyno_reset(d);
            return P_FALSE;
        }

        if (iabs(pt->rpm - prev->rpm) < c->rpm_step)
            return P_FALSE;
    } else {
        pt->rpm = rpm;
    }

    pt->time = time;
    pt->tps = tps;

    gear = c->gear_primary * c->gear_ratio * c->gear_final;
    pt->engine_rps = (float)pt->rpm / 60.0f;
    pt->axle_rps = pt->engine_rps / gear;
    pt->v_ms = pt->axle_rps * ((float)d->wheel_mm / 1000.f) * 3.1416f;
    pt->mph = pt->v_ms * 2.2369363f;

    if (prev->rpm > 0 && prev->time > 0.0f) {
        pt->distance_m = ((pt->v_ms + prev->v_ms) / 2.0f) * (pt->time - prev->time);
        pt->a_ms2 = (pt->v_ms - prev->v_ms) / (pt->time - prev->time);
        if (pt->a_ms2 < 0.0f)
            pt->a_ms2 = 0.0f;
        pt->force_n = (float)(c->cargo_mass_kg + c->car_mass_kg) * pt->a_ms2;
        pt->force_drag_n = 0.5f * d->air_density * (pt->v_ms * pt->v_ms) * c->frontal_area_m2 *
                           c->drag_coeff;

        pt->force_drag_n = pt->force_drag_n * d->sae_corr;

        pt->force_total_n = pt->force_n + pt->force_drag_n;
        pt->torque_wheel_nm = pt->force_total_n * (((float)d->wheel_mm / 2.0f) / 1000.0f);
        pt->torque_nm = pt->torque_wheel_nm / gear;
        pt->torque_lbft = pt->torque_nm * 0.737562f;
        pt->hp = pt->torque_lbft * (float)pt->rpm / 5252.0f;

        win_move(CE_DYNO_WINDOW, d->tail_hp);
        win_move(CE_DYNO_WINDOW, d->tail_torque);

        d->tail_torque[0] = pt->torque_nm;
        d->tail_hp[0] = pt->hp;

        if (d->count < CE_DYNO_WINDOW)
            ++d->count;

        n = d->count < CE_DYNO_WINDOW ? d->count : CE_DYNO_WINDOW;
        d->torque_nm = win_mean(n, d->tail_torque);
        d->hp = win_mean(n, d->tail_hp);

        d->prev = d->pt;
        return P_TRUE;
    }

    d->prev = d->pt;
    return P_FALSE;
}

void ce_dyno_update(ce_dyno *d, const ce_dyno_cfg *c, float rpm, float tps, float time_s)
{
    p_s32 int_rpm;
    ce_dyno_init(d, c);
    int_rpm = ce_f2i_round(rpm);                /* efiRound(rpm, 1.0) */
    if (int_rpm > 0)
        (void)ce_dyno_on_rpm(d, c, int_rpm, time_s, tps);
}

p_s32 ce_dyno_hp(const ce_dyno *d)
{
    return ce_f2i(d->hp);
}

p_s32 ce_dyno_torque(const ce_dyno *d)
{
    return ce_f2i(d->torque_nm);
}
