/* ce_dyno.h - DynoView, the virtual dyno: torque and power from the engine's rpm
 * acceleration during a full throttle pull (universal C).
 *
 * Translated from rusEFI firmware/controllers/algo/dynoview.{h,cpp} at 4185dc5. The
 * road load is the car's mass times its acceleration plus the air drag, corrected to
 * SAE standard conditions (the correction only touches the drag, as in rusEFI).
 * The settings are rusEFI's config->dyno* fields; ce_dyno_defaults() is rusEFI's
 * setDynoDefaults().
 */
#ifndef CE_DYNO_H
#define CE_DYNO_H

#include "port.h"

P_BEGIN_DECLS

#define CE_DYNO_WINDOW        7      /* dyno_view_window_size */
#define CE_DYNO_WINDOW_RPM    10     /* dyno_view_window_size_rpm */

typedef struct ce_dyno_cfg {
    p_s32 rpm_step;              /* dynoRpmStep, rpm, 1..250 */
    p_s32 sae_temp_c;            /* dynoSaeTemperatureC, degC, -80..80 */
    p_s32 sae_humidity;          /* dynoSaeRelativeHumidity, %, 0..100 */
    float sae_baro_kpa;          /* dynoSaeBaro, kPa, 30..110 */
    p_s32 wheel_dia_inch;        /* dynoCarWheelDiaInch */
    p_s32 wheel_aspect;          /* dynoCarWheelAspectRatio, % */
    p_s32 tire_width_mm;         /* dynoCarWheelTireWidthMm */
    float gear_primary;          /* dynoCarGearPrimaryReduction */
    float gear_ratio;            /* dynoCarGearRatio */
    float gear_final;            /* dynoCarGearFinalDrive */
    p_s32 car_mass_kg;           /* dynoCarCarMassKg */
    p_s32 cargo_mass_kg;         /* dynoCarCargoMassKg */
    float drag_coeff;            /* dynoCarCoeffOfDrag */
    float frontal_area_m2;       /* dynoCarFrontalAreaM2 */
} ce_dyno_cfg;

/* rusEFI struct DynoPoint */
typedef struct ce_dyno_point {
    p_s32 rpm;
    float time, tps;
    float engine_rps, axle_rps, v_ms, mph, distance_m, a_ms2;
    float force_n, force_drag_n, force_total_n;
    float torque_wheel_nm, torque_nm, torque_lbft, hp;
} ce_dyno_point;

typedef struct ce_dyno {
    float torque_nm;             /* currentTorque */
    float hp;                    /* currentHP */
    float air_density;
    p_s32 wheel_mm;              /* wheelOverallDiameterMm */
    float sae_baro_corr, sae_baro_mmhg, sae_temp_corr, sae_vapor, sae_corr;
    ce_dyno_point pt, prev;
    p_s32 count, count_rpm, prev_rpm;
    float tail_hp[CE_DYNO_WINDOW];
    float tail_torque[CE_DYNO_WINDOW];
    float tail_rpm[CE_DYNO_WINDOW_RPM];
    p_bool initialized;
} ce_dyno;

/* setDynoDefaults */
void ce_dyno_defaults(ce_dyno_cfg *c);
/* the object in its constructed state; the SAE factors are computed on the first update
   (rusEFI DynoView::init) or after ce_dyno_init */
void ce_dyno_clear(ce_dyno *d);
/* DynoView::init: wheel size, SAE correction; then reset. A second call does nothing. */
void ce_dyno_init(ce_dyno *d, const ce_dyno_cfg *c);
/* DynoView::update: call from the slow callback. time_s is seconds since start (rusEFI:
   getTimeNowUs() / 1e6 as float). An rpm below 0.5 is ignored, as rusEFI ignores intRpm 0. */
void ce_dyno_update(ce_dyno *d, const ce_dyno_cfg *c, float rpm, float tps, float time_s);
/* DynoView::onRpm: returns P_TRUE when a new point was added */
p_bool ce_dyno_on_rpm(ce_dyno *d, const ce_dyno_cfg *c, p_s32 rpm, float time_s, float tps);
/* getDynoviewHP / getDynoviewTorque: the current values truncated to int */
p_s32 ce_dyno_hp(const ce_dyno *d);
p_s32 ce_dyno_torque(const ce_dyno *d);

P_END_DECLS

#endif /* CE_DYNO_H */
