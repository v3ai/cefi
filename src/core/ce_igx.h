/* ce_igx.h - rusEFI's ignition advance and dwell logic as a library (universal C).
 * Translated from rusEFI at 4185dc5 (files named below), (C) rusEFI contributors, GPL v3.
 * Translated from rusEFI firmware/controllers/algo/ignition/ignition_state.cpp (and
 * ignition_state.txt), controllers/engine_cycle/rotational_idle.cpp, and the dwell and
 * multispark parts of controllers/engine_cycle/spark_logic.cpp's inputs at 4185dc5:
 *   - the running advance: main table, second ignition table (pin or blend), 4 ignition
 *     blends, traction-control timing drop and spark skip, antilag timing, the separate
 *     idle table with its TPS blend, launch / flat-shift / nitrous retard, VVL modifier;
 *   - the cranking advance (fixed angle tapering to the running angle, or a table);
 *   - the corrections: IAT (load x IAT table), CLT (load x CLT table), idle timing PID,
 *     DFCO / burst-knock / rolling-launch retards, Lua multiplier and adder;
 *   - per-cylinder trim tables, trailing spark table, spark hardware latency;
 *   - dwell: rpm table x battery-voltage multiplier curve, cranking dwell, duty mode;
 *   - multispark count; rotational idle (skip-fire) patterns.
 * Settings come from a ce_igx_cfg (ce_igx_defaults() = the values of rusEFI's setDefaultIgnition,
 * setDefaultCranking and the idle TPS threshold: tables and axes, dwell curve, multispark
 * numbers, trims, blends; every enable bit OFF. The IAT timing table is non-zero as in
 * rusEFI, where it has no enable bit), the measurements from a ce_igx_in. cefi's own ignition (ce_engine.c)
 * is unchanged: this library has no tune page fields yet. */
#ifndef CE_IGX_H
#define CE_IGX_H

#include "ce_ctlf.h"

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

typedef struct ce_ri_cfg {
    int enabled, cut_mode, auto_engage, auto_engage_clt_enable;
    float max_tps, auto_engage_clt;
    int acc_adder[CE_IGX_RI_ACC], acc_max[CE_IGX_RI_ACC], acc_offset[CE_IGX_RI_ACC];
} ce_ri_cfg;

typedef struct ce_igx_cfg {
    /* timing mode */
    int fixed_timing_mode;                       /* timingMode == TM_FIXED */
    float fixed_timing;                          /* fixedTiming */
    /* main table [load][rpm] */
    float table[CE_IGX_N * CE_IGX_N];
    float load_bins[CE_IGX_N], rpm_bins[CE_IGX_N];
    /* second table (page 4) */
    float t2_table[CE_IGX_N * CE_IGX_N];
    float t2_load_bins[CE_IGX_N], t2_rpm_bins[CE_IGX_N];
    int t2_blend_on;                             /* secondIgnitionBlendParameter != GPPWM_Zero */
    float t2_blend_bins[CE_BLEND_FACTOR], t2_blend_values[CE_BLEND_FACTOR];
    ce_blend_cfg blends[CE_IGX_BLENDS];          /* ignBlends */
    /* cranking */
    int use_separate_cranking;                   /* useSeparateAdvanceForCranking */
    float crank_bins[CE_IGX_CRANK_N], crank_adv[CE_IGX_CRANK_N];
    float cranking_rpm;                          /* cranking.rpm */
    float cranking_angle;                        /* crankingTimingAngle */
    int corrections_for_cranking;                /* useAdvanceCorrectionsForCranking */
    /* idle */
    int use_separate_idle;                       /* useSeparateAdvanceForIdle */
    float idle_bins[CE_IGX_IDLE_N], idle_adv[CE_IGX_IDLE_N];
    float idle_tps_threshold;                    /* idlePidDeactivationTpsThreshold */
    /* corrections */
    float iat_table[CE_IGX_IAT_L * CE_IGX_IAT_T], iat_load_bins[CE_IGX_IAT_L], iat_temp_bins[CE_IGX_IAT_T];
    float clt_table[CE_IGX_CLT_L * CE_IGX_CLT_T], clt_load_bins[CE_IGX_CLT_L], clt_temp_bins[CE_IGX_CLT_T];
    /* per-cylinder trims [cyl][load][rpm]; shared axes */
    float trim[CE_IGX_CYL][CE_IGX_TRIM_N * CE_IGX_TRIM_N];
    float trim_load_bins[CE_IGX_TRIM_N], trim_rpm_bins[CE_IGX_TRIM_N];
    /* trailing spark (rotary) */
    float trail_table[CE_IGX_TRAIL_N * CE_IGX_TRAIL_N];
    float trail_load_bins[CE_IGX_TRAIL_N], trail_rpm_bins[CE_IGX_TRAIL_N];
    float hw_latency_us;                         /* sparkHardwareLatencyCorrection */
    /* traction control (tables [speed][slip]) */
    float tc_timing[CE_IGX_TC_N * CE_IGX_TC_N], tc_skip[CE_IGX_TC_N * CE_IGX_TC_N];
    float tc_slip_bins[CE_IGX_TC_N], tc_speed_bins[CE_IGX_TC_N];
    /* antilag timing table [load = throttle][rpm] */
    float als_table[CE_IGX_ALS_N * CE_IGX_ALS_N];
    float als_load_bins[CE_IGX_ALS_N], als_rpm_bins[CE_IGX_ALS_N];
    /* launch / shift torque reduction / nitrous */
    int launch_enabled, launch_retard_enabled, launch_smooth_retard;
    float launch_timing_retard, launch_rpm, launch_rpm_window, launch_corrections_end_rpm;
    int torque_reduction_enabled, nitrous_enabled;
    float nitrous_retard;
    /* dwell */
    float dwell_rpm_bins[CE_IGX_DWELL_N], dwell_values[CE_IGX_DWELL_N];      /* ms */
    float dwell_volt_bins[CE_IGX_DWELL_N], dwell_volt_values[CE_IGX_DWELL_N];
    float dwell_cranking_ms;                     /* ignitionDwellForCrankingMs */
    int dwell_duty_mode;                         /* dwellDutyModeEnabled */
    float dwell_duty_percent;
    float sparks_per_cycle;                      /* getNumberOfSparks(ignition mode) */
    int two_stroke;
    /* multispark */
    int multispark_enable;
    float multispark_max_rpm, multispark_max_angle, multispark_max_extra;
    float multispark_duration_ms, multispark_dwell_ms;
    ce_ri_cfg rot_idle;
} ce_igx_cfg;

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
    int t2_param_ok; float t2_param;             /* secondIgnitionBlendParameter value */
    int blend_param_ok[CE_IGX_BLENDS]; float blend_param[CE_IGX_BLENDS];
    int blend_yo_ok[CE_IGX_BLENDS]; float blend_yo[CE_IGX_BLENDS];
    int als_cond; float throttle_intent;         /* antilag condition, DriverThrottleIntent */
    int pre_launch, launch_cond;                 /* launchController.isPreLaunchCondition / isLaunchCondition */
    int flat_shift; float flat_shift_retard;     /* shift torque reduction: condition, getTorqueReductionIgnitionRetard */
    int nitrous_cond;                            /* NitrousController.isNitrousCondition */
    float lua_mult, lua_add;                     /* luaTimingMult / luaTimingAdd */
    float one_degree_us;                         /* rpmCalculator.oneDegreeUs */
    float engine_cycle;                          /* 720 (360 for two-stroke) */
} ce_igx_in;

typedef struct ce_igx {
    const ce_igx_cfg *cfg;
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

void ce_igx_defaults(ce_igx_cfg *c);
void ce_igx_init(ce_igx *g, const ce_igx_cfg *cfg);

/* getRunningAdvance(): 0 for a NaN load (rusEFI returns NaN), else 1 and *out */
int   ce_igx_running_advance(ce_igx *g, const ce_igx_in *in, float *out);
int   ce_igx_cranking_advance(ce_igx *g, const ce_igx_in *in, float *out);
float ce_igx_clt_correction(const ce_igx *g, const ce_igx_in *in);
float ce_igx_advance_corrections(ce_igx *g, const ce_igx_in *in);
/* IgnitionState::getAdvance() / getWrappedAdvance(): degrees before TDC */
float ce_igx_get_advance(ce_igx *g, const ce_igx_in *in);
float ce_igx_wrapped_advance(ce_igx *g, const ce_igx_in *in);
/* getCylinderIgnitionTrim(cylinder 0-based) */
float ce_igx_cyl_trim(const ce_igx *g, int cyl, float rpm, float load);
float ce_igx_trailing_angle(const ce_igx *g, float rpm, float load, int load_ok);
float ce_igx_hw_latency_angle(const ce_igx *g, float one_degree_us);
/* getSparkDwell(): ms, 0 when invalid; updateDwell() */
float ce_igx_spark_dwell(ce_igx *g, const ce_igx_in *in, int cranking);
void  ce_igx_update_dwell(ce_igx *g, const ce_igx_in *in, int cranking);
/* getMultiSparkCount(rpm): also sets ms_delay_us / ms_dwell_us / ms_dwell_ms */
int   ce_igx_multispark_count(ce_igx *g, float rpm);

/* rotational idle */
int ce_ri_engage(ce_igx *g, float clt, float throttle_intent);
int ce_ri_skip_spark(ce_igx *g, float clt, float throttle_intent);
int ce_ri_skip_fuel(ce_igx *g, float clt, float throttle_intent);

P_END_DECLS

#endif
