/* ce_igx.h - rusEFI's ignition advance and dwell logic as a library (universal C).
 * Translated from rusEFI firmware/controllers/algo/ignition/ignition_state.cpp (and
 * ignition_state.txt), controllers/engine_cycle/rotational_idle.cpp, and the dwell and
 * multispark parts of controllers/engine_cycle/spark_logic.cpp's inputs, at 4185dc5,
 * (C) rusEFI contributors, GPL v3:
 *   - the running advance: main table, second ignition table (pin or blend), 4 ignition
 *     blends, traction-control timing drop and spark skip, antilag timing, the separate
 *     idle table with its TPS blend, launch / flat-shift / nitrous retard, VVL modifier;
 *   - the cranking advance (fixed angle tapering to the running angle, or a table);
 *   - the corrections: IAT (load x IAT table), CLT (load x CLT table), idle timing PID,
 *     DFCO / burst-knock / rolling-launch retards, Lua multiplier and adder;
 *   - per-cylinder trim tables, trailing spark table, spark hardware latency;
 *   - dwell: rpm table x battery-voltage multiplier curve, cranking dwell, duty mode;
 *   - multispark count; rotational idle (skip-fire) patterns.
 * The settings are the tune's, read in place on every call (step 7, tune revision 9): the ign area (ce_p2_ign.h:
 * the cranking and idle curves, the IAT and CLT corrections, the 12 trim tables, the trailing spark, traction
 * control, antilag, launch / nitrous, dwell, multispark, rotational idle), the main table, its axes, the cranking
 * rpm, angle and dwell and the fixed timing mode of page 1 (ign, ign_map, ign_rpm, crank_rpm, crank_advance,
 * crank_dwell, timing_mode, fixed_adv), the second ignition table of page 4, the four ignBlends of the blend
 * area, idlePidDeactivationTpsThreshold of the idle area. Their rusEFI defaults are ce_p2_ign_defaults (every
 * enable bit off; the IAT timing table is non-zero as in rusEFI, where it has no enable bit). The measurements come
 * from a ce_igx_in. cefi's own ignition (ce_engine.c) is unchanged: this library is not wired to the engine. */
#ifndef CE_IGX_H
#define CE_IGX_H

#include "ce_cfg.h"
#include "ce_blend.h"

P_BEGIN_DECLS

#define CE_IGX_N        16           /* IGN_LOAD_COUNT = IGN_RPM_COUNT */
#define CE_IGX_BLENDS   4            /* IGN_BLEND_COUNT */
#define CE_IGX_IAT_T    8            /* IAT_IGN_CORR_TEMP_COUNT */
#define CE_IGX_IAT_L    8            /* IAT_IGN_CORR_LOAD_COUNT */
#define CE_IGX_CLT_T    5            /* CLT_TIMING_TEMP_AXIS_SIZE */
#define CE_IGX_CLT_L    5            /* CLT_TIMING_LOAD_AXIS_SIZE */
#define CE_IGX_IDLE_N   8            /* IDLE_ADVANCE_CURVE_SIZE */
#define CE_IGX_CRANK_N  4            /* CRANKING_ADVANCE_CURVE_SIZE */
#define CE_IGX_DWELL_N  8            /* DWELL_CURVE_SIZE */
#define CE_IGX_TRIM_N   4            /* IGN_TRIM_SIZE */
#define CE_IGX_CYL      12           /* MAX_CYLINDER_COUNT */
#define CE_IGX_TRAIL_N  4            /* TRAILING_SPARK_SIZE = _RPM_SIZE */
#define CE_IGX_TC_N     6            /* TRACTION_CONTROL_ETB_DROP_SLIP_SIZE = _SPEED_SIZE */
#define CE_IGX_ALS_N    4            /* ALS_SIZE = ALS_RPM_SIZE */
#define CE_IGX_RI_ACC   3            /* rotational idle accumulators */

/* RotationalCutMode */
#define CE_RI_SPARK 0
#define CE_RI_FUEL  1
#define CE_RI_BOTH  2

/* the main ignition table's axes are page 1's: ign [load rows][rpm columns], ign_map the load (kPa x0.1, the load
   unit of the table), ign_rpm */

typedef struct ce_igx_in {
    float rpm, load;
    int cranking;                                /* rpmCalculator.isCranking() */
    float min_cranking_rpm;                      /* getMinCrankingRpm() */
    int clt_ok; float clt;
    int iat_ok; float iat;
    float battery_v;                             /* getOrZero(BatteryVoltage) */
    int tps_ok; float tps;                       /* DriverThrottleIntent */
    int idle_idling_or_taper, idle_coasting_adv; /* IdleController */
    float timing_pid_corr;                       /* getIdleTimingAdjustment(instant rpm) */
    float dfco_retard, burst_knock_retard, rolling_launch_retard;   /* positive = retard */
    float vvl_modifier;                          /* VvlController timing modifier */
    float vss, wheel_slip;                       /* VehicleSpeed, WheelSlipRatio */
    int t2_pin_active;                           /* second ignition table input is on */
    ce_blend_read_fn rd; void *rd_ctx;           /* readGppwmChannel: the second table's and the four blends' parameters and y axes */
    float sparks_per_cycle;                      /* getNumberOfSparks(ignition mode) */
    int als_cond; float throttle_intent;         /* antilag condition, DriverThrottleIntent */
    int pre_launch, launch_cond;                 /* launchController.isPreLaunchCondition / isLaunchCondition */
    int flat_shift; float flat_shift_retard;     /* shift torque reduction: condition, getTorqueReductionIgnitionRetard */
    int nitrous_cond;                            /* NitrousController.isNitrousCondition */
    float lua_mult, lua_add;                     /* luaTimingMult / luaTimingAdd */
    float one_degree_us;                         /* rpmCalculator.oneDegreeUs */
    float engine_cycle;                          /* 720 (360 for two-stroke) */
} ce_igx_in;

typedef struct ce_igx {
    /* ignition_state.txt */
    float traction_drop, traction_skip;          /* tractionAdvanceDrop, tractionControlSparkSkip */
    float iat_corr, clt_corr, pid_corr, dfco_retard;
    float base_dwell, dwell_volt_corr, spark_dwell, dwell_angle;
    int second_table_active;
    float second_blend_param, second_blend_bias;
    float blend_param[CE_IGX_BLENDS], blend_bias[CE_IGX_BLENDS], blend_out[CE_IGX_BLENDS], blend_y[CE_IGX_BLENDS];
    int rpm_dot, rpm_idle_dot; float load_dot;   /* table dots for the tuner (-1 = none) */
    /* multispark (engine->engineState.multispark) */
    float ms_delay_us, ms_dwell_us, ms_dwell_ms;
    int ms_count;
    /* rotational idle */
    p_u32 ri_spark_counter, ri_fuel_counter;
    int ri_engaged, ri_too_slow, ri_too_fast, ri_too_low_clt, ri_too_hot, ri_tps_too_high;
} ce_igx;

void ce_igx_init(ce_igx *g);

/* getRunningAdvance(): 0 for a NaN load (rusEFI returns NaN), else 1 and *out */
int   ce_igx_running_advance(ce_igx *g, const ce_cfg *c, const ce_igx_in *in, float *out);
int   ce_igx_cranking_advance(ce_igx *g, const ce_cfg *c, const ce_igx_in *in, float *out);
float ce_igx_clt_correction(const ce_cfg *c, const ce_igx_in *in);
float ce_igx_advance_corrections(ce_igx *g, const ce_cfg *c, const ce_igx_in *in);
/* IgnitionState::getAdvance() / getWrappedAdvance(): degrees before TDC */
float ce_igx_get_advance(ce_igx *g, const ce_cfg *c, const ce_igx_in *in);
float ce_igx_wrapped_advance(ce_igx *g, const ce_cfg *c, const ce_igx_in *in);
/* getCylinderIgnitionTrim(cylinder 0-based) */
float ce_igx_cyl_trim(const ce_cfg *c, int cyl, float rpm, float load);
float ce_igx_trailing_angle(const ce_cfg *c, float rpm, float load, int load_ok);
float ce_igx_hw_latency_angle(const ce_cfg *c, float one_degree_us);
/* getSparkDwell(): ms, 0 when invalid; updateDwell() */
float ce_igx_spark_dwell(ce_igx *g, const ce_cfg *c, const ce_igx_in *in, int cranking);
void  ce_igx_update_dwell(ce_igx *g, const ce_cfg *c, const ce_igx_in *in, int cranking);
/* getMultiSparkCount(rpm): also sets ms_delay_us / ms_dwell_us / ms_dwell_ms */
int   ce_igx_multispark_count(ce_igx *g, const ce_cfg *c, float rpm);

/* rotational idle */
int ce_ri_engage(ce_igx *g, const ce_cfg *c, float clt, float throttle_intent);
int ce_ri_skip_spark(ce_igx *g, const ce_cfg *c, float clt, float throttle_intent);
int ce_ri_skip_fuel(ce_igx *g, const ce_cfg *c, float clt, float throttle_intent);

P_END_DECLS

#endif
