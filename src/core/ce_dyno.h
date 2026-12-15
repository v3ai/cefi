/* ce_dyno.h - DynoView, the virtual dyno: torque and power from the engine's rpm
 * acceleration during a full throttle pull (universal C).
 *
 * Translated from rusEFI firmware/controllers/algo/dynoview.{h,cpp} at 4185dc5. The
 * road load is the car's mass times its acceleration plus the air drag, corrected to
 * SAE standard conditions (the correction only touches the drag, as in rusEFI).
 * The settings are the tune's dyno* fields (rusEFI's names, page 2, the misc area), read in
 * place; their factory values are rusEFI's setDynoDefaults(). As in rusEFI the wheel size and
 * the SAE factors are computed once, on the first update after a start: a change of them acts
 * after a restart of the engine core (ce_dyno_clear).
 */
#ifndef CE_DYNO_H
#define CE_DYNO_H

#include "ce_cfg.h"

P_BEGIN_DECLS

#define CE_DYNO_WINDOW        7      /* dyno_view_window_size */
#define CE_DYNO_WINDOW_RPM    10     /* dyno_view_window_size_rpm */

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
    p_u32 last_ms;               /* ce_dyno_slow's last pass */
} ce_dyno;

/* the object in its constructed state; the SAE factors are computed on the first update
   (rusEFI DynoView::init) or after ce_dyno_init */
void ce_dyno_clear(ce_dyno *d);
/* DynoView::init: wheel size, SAE correction; then reset. A second call does nothing. */
void ce_dyno_init(ce_dyno *d, const ce_cfg *c);
/* DynoView::update: call from the slow callback. time_s is seconds since start (rusEFI:
   getTimeNowUs() / 1e6 as float). An rpm below 0.5 is ignored, as rusEFI ignores intRpm 0. A
   tune whose gear ratios multiply to 0 gives no numbers (rusEFI divides by it). */
void ce_dyno_update(ce_dyno *d, const ce_cfg *c, float rpm, float tps, float time_s);
/* DynoView::onRpm: returns P_TRUE when a new point was added */
p_bool ce_dyno_on_rpm(ce_dyno *d, const ce_cfg *c, p_s32 rpm, float time_s, float tps);
/* the same from the engine's main-loop pass: every 50 ms, rusEFI's slow callback period */
#define CE_DYNO_PERIOD_MS 50u
void ce_dyno_slow(ce_dyno *d, const ce_cfg *c, p_u32 ms, float rpm, float tps);
/* getDynoviewHP / getDynoviewTorque: the current values truncated to int */
p_s32 ce_dyno_hp(const ce_dyno *d);
p_s32 ce_dyno_torque(const ce_dyno *d);

P_END_DECLS

#endif /* CE_DYNO_H */
