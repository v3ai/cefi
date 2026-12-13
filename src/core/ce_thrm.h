/* ce_thrm.h - throttle airflow model and modeled-flow idle (universal C library).
 * Translated from rusEFI firmware/controllers/math/throttle_model.cpp/.h/.txt,
 * firmware/controllers/actuators/idle_thread.cpp (the modeledFlowIdle path of
 * getIdlePosition, getIdleTimingAdjustment and init), firmware/util/math/biquad.cpp/.h and
 * firmware/libfirmware/util/src/rusefi_math.cpp (NewtonsMethodSolver, tanf_taylor) at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Throttle model: the effective flow area of the throttle (from a TPS table), the choked /
 * unchoked flow correction, the inverse (throttle position for a wanted flow, by Newton's
 * method) and the part-throttle / WOT blend that estimates the real flow.
 * Modeled-flow idle: the idle controller's valve position is read as a share of the
 * maximum idle airmass; its fast part goes to ignition timing through a high-pass
 * biquad, the rest becomes an airflow and then a valve position through the idle flow
 * table.
 *
 * Settings: the tune's own fields, read in place on every call (ce_p2_etb.h: throttleEstimateEffectiveAreaBins and
 * ...Values; ce_p2_idle2.h: modeledFlowIdle, idleMaximumAirmass, idleFlowEstimateFlow and ...Position, airmassToTimingBins
 * and ...Values; cylindersCount and useIdleTimingPidControl are the engine's and the idle area's, one field each). rusEFI's
 * defaults are in ce_p2_etb_defaults and ce_p2_idle2_defaults. The Biquad and tanf_taylor are the core's (ce_biquad.h,
 * ce_fmath.h).
 *
 * Connecting to the engine:
 *   - ce_thr: ce_thr_init(&m, &cfg); set m.max_flow / m.max_ctx to the speed-density
 *     maximum airflow at a MAP, g/s (rusEFI getMaxAirflowAtMap(map) =
 *     sdAirmass.getAirflow(rpm, map, false)); call ce_thr_slow() at the slow rate
 *     (rusEFI onSlowCallback) or ce_thr_estimate() directly.
 *   - ce_mfi is part of the idle library: ce_idlex's ce_ix_position runs it when modeledFlowIdle is on (a cranking taper of
 *     1, the phase Running counted as coasting for the iac-table choice, closed loop forced with the idle PID reset when the
 *     phase is not Idling, and for every phase but Cranking the final position replaced by ce_mfi_position), and
 *     ce_ix_timing_adjust returns ce_mfi_timing after its phase and soft-entry checks instead of the timing PID. The
 *     result position is what the idle valve / ETB idle position (ce_etb_set_idle_position) gets. The high-pass is designed
 *     for 20 Hz sampling: ce_ix_position is called once per idle tick, at the rate rusEFI's fast callback calls
 *     getIdlePosition, so the timing split stays the same.
 * Single context; no state beyond the structs. */
#ifndef CE_THRM_H
#define CE_THRM_H

#include "ce_cfg.h"
#include "ce_biquad.h"

P_BEGIN_DECLS

#define CE_THR_EST_SIZE 12           /* THR_EST_SIZE */
#define CE_MFI_SIZE 8                /* idleFlowEstimate*, airmassToTiming*: 8 points */
#define CE_THR_C_K_OFFSET 273.15f    /* C_K_OFFSET */
#define CE_THR_STD_ATMOSPHERE 101.32500411216164f   /* STD_ATMOSPHERE, kPa */

/* ------------------------------------------------------------------ helpers */

/* NewtonsMethodSolver::solve: finds x with fx(x) = 0. P_TRUE on convergence (|dx| <=
 * delta_x within max_iter iterations), *out is the result then. */
typedef float (*ce_newton_fn)(const void *ctx, float x);
p_bool ce_newton(ce_newton_fn fx, ce_newton_fn dfx, const void *ctx, float x0, float delta_x,
                 unsigned max_iter, float *out);

/* ------------------------------------------------------------------ throttle model */

/* effective area, g/s, normalised to choked flow, at a TPS % (virtual effectiveArea) */
typedef float (*ce_thr_area_fn)(const void *ctx, float tps);
/* the most the engine can pull through a wide open throttle at a MAP (kPa), g/s */
typedef float (*ce_thr_flow_fn)(const void *ctx, float map);

typedef struct ce_thr {
    const ce_cfg *cfg;               /* the tune, read in place */
    ce_thr_area_fn area;             /* ce_thr_init sets the table one (ThrottleModel) */
    const void *area_ctx;            /* the ce_cfg for the table one */
    ce_thr_flow_fn max_flow;         /* virtual maxEngineFlow; the caller sets it (NULL gives 0) */
    const void *max_ctx;
    /* throttle_model_s */
    p_bool use_wot_model;            /* throttleUseWotModel */
    float crossover_angle;           /* throttleModelCrossoverAngle, % */
    float estimated_flow;            /* throttleEstimatedFlow, g/s */
} ce_thr;

/* throttle_model.txt output channels: bit throttleUseWotModel, int16 throttleModelCrossoverAngle
 * (0.01 %), float throttleEstimatedFlow (g/s) */

void ce_thr_init(ce_thr *m, const ce_cfg *cfg);
/* effectiveArea of ThrottleModel: the table (ctx is the ce_cfg) */
float ce_thr_area_table(const void *ctx, float tps);

/* partThrottleFlow(tps, flowCorrection) */
float ce_thr_part_flow_corr(const ce_thr *m, float tps, float flow_correction);
/* partThrottleFlow(tps, pressureRatio, p_up, iat) */
float ce_thr_part_flow(const ce_thr *m, float tps, float pressure_ratio, float p_up, float iat);
/* throttlePositionForFlow: % of the throttle that gives flow (g/s); 100 when it cannot,
 * 0 when the solver does not converge */
float ce_thr_position_for_flow(const ce_thr *m, float flow, float pressure_ratio, float p_up,
                               float iat);
/* estimateThrottleFlow(tip, tps, map, iat): g/s; sets use_wot_model and crossover_angle */
float ce_thr_estimate(ce_thr *m, float tip, float tps, float map, float iat);
/* estimateThrottleFlow(map, tps) with the sensors. P_FALSE (and *flow untouched) when the
 * IAT or the inlet pressure is missing. */
p_bool ce_thr_estimate_sensors(ce_thr *m, float map, float tps, p_bool iat_ok, float iat,
                               p_bool tip_ok, float tip, float *flow);
/* onSlowCallback: estimated_flow from the sensors, 0 when one is missing; map and tps are
 * getOrZero (pass 0 for a failed one); tip from ce_thr_inlet_pressure */
void ce_thr_slow(ce_thr *m, float map, float tps, p_bool iat_ok, float iat, p_bool tip_ok,
                 float tip);

/* getThrottleInletPressure: the TIP sensor, else the barometer, else standard atmosphere.
 * Returns P_TRUE and *out unless the chosen sensor is present but failed. */
p_bool ce_thr_inlet_pressure(p_bool has_tip, p_bool tip_ok, float tip, p_bool has_baro,
                             p_bool baro_ok, float baro, float *out);
/* getThrottlePressureRatio */
float ce_thr_pressure_ratio(float map, float inlet_pressure);

/* ------------------------------------------------------------------ modeled-flow idle */

typedef struct ce_mfi {
    const ce_cfg *cfg;               /* the tune, read in place */
    ce_biquad hpf;                       /* m_timingHpf */
    float timing;                    /* m_modeledFlowIdleTiming, deg */
    p_u16 target_airmass;            /* idleTargetAirmass, mg */
    float target_flow;               /* idleTargetFlow, kg/h */
} ce_mfi;

/* IdleController::init(): the high-pass at 20 Hz sampling, 1 Hz cutoff, Q 0.54 */
void ce_mfi_init(ce_mfi *m, const ce_cfg *cfg);
/* The modeledFlowIdle part of getIdlePosition for a phase other than Cranking: iac is the
 * position (%) after open loop, closed loop and the 0..100 clamp; idling is "phase ==
 * Idling"; rpm as given to getIdlePosition. Returns the valve position (%). */
float ce_mfi_position(ce_mfi *m, float iac, p_bool idling, float rpm);
/* m_modeledFlowIdleTiming, deg */
float ce_mfi_timing(const ce_mfi *m);

P_END_DECLS

#endif
