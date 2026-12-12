/* fx_ignidle.h - the float settings structs of the ignidle libraries as they were before the libraries read the tune in
 * place (port-ignidle's ce_igx_cfg, ce_ix_cfg, ce_bx_cfg, ce_vx_cfg, ce_vl_cfg with their rusEFI defaults), kept here as
 * the fixture of the ported rusEFI tests: a test fills the struct in rusEFI's own numbers, fx_*_sync writes them into a
 * ce_cfg (rounded to the field's storage type, as rusEFI stores them), and the wrappers fxw_* call the library on that
 * tune. tests/test_fxdef.c checks that the tune's defaults are these defaults. Test code only. */
#ifndef FX_IGNIDLE_H
#define FX_IGNIDLE_H

#include "ce_cfg.h"
#include "ce_igx.h"
#include "ce_idlex.h"
#include "ce_boostx.h"
#include "ce_vvtx.h"
#include "ce_fpid.h"
#include "ce_thelp.h"
#include "ce_blend.h"

#define CE_BLEND_FACTOR 8            /* BLEND_FACTOR_SIZE */

/* the old blend_table_s as floats */
typedef struct ce_blend_cfg {
    float table[CE_BLEND_N * CE_BLEND_N];
    float load_bins[CE_BLEND_N];
    float rpm_bins[CE_BLEND_N];
    int param_on;
    int yaxis_override;
    float blend_bins[CE_BLEND_FACTOR];
    float blend_values[CE_BLEND_FACTOR];
} ce_blend_cfg;
void ce_blend_zero(ce_blend_cfg *b);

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

typedef struct fx_igx_in {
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
} fx_igx_in;

typedef struct ce_ix_cfg {
    int idle_mode;                               /* idleMode */
    float clt_idle_rpm_bins[CE_IX_CLT], clt_idle_rpm[CE_IX_CLT];     /* cltIdleRpmBins / cltIdleRpm */
    float ac_idle_rpm_target;                    /* acIdleRpmTarget */
    float rpm_upper_limit;                       /* idlePidRpmUpperLimit */
    int return_target_ramp;                      /* idleReturnTargetRamp */
    float return_target_ramp_duration;           /* idleReturnTargetRampDuration, s */
    float crank_bins[CE_IX_CRANK], crank_corr[CE_IX_CRANK];          /* cltCrankingCorrBins / Corr */
    float taper_bins[CE_IX_TAPER], taper_duration[CE_IX_TAPER];      /* afterCrankingIACtaperDuration(Bins), cycles */
    float corr_rpm_bins[CE_IX_CORR_RPM];         /* rpmIdleCorrBins */
    float corr_clt_bins[CE_IX_CORR_CLT];         /* cltIdleCorrBins */
    float corr_table[CE_IX_CORR_RPM * CE_IX_CORR_CLT];   /* cltIdleCorrTable [rpm][clt], % */
    float ac_extra_offset;                       /* acIdleExtraOffset */
    float fan1_extra, fan2_extra;                /* fan1ExtraIdle / fan2ExtraIdle */
    float park_neutral_offset;                   /* idleParkNeutralOffset */
    float als_idle_add;                          /* ALSIdleAdd (antilag) */
    float iac_by_tps_taper;                      /* iacByTpsTaper */
    float tps_threshold;                         /* idlePidDeactivationTpsThreshold */
    float hold_time, decay_time;                 /* iacByTpsHoldTime / iacByTpsDecayTime, s */
    float air_by_rpm_taper;                      /* airByRpmTaper */
    int use_table_for_coasting;                  /* useIacTableForCoasting */
    float coast_bins[CE_IX_CLT], coast_vals[CE_IX_CLT];   /* iacCoastingRpmBins / iacCoasting */
    float max_vss;                               /* maxIdleVss */
    int taper_tables;                            /* useSeparateIdleTablesForCrankingTaper */
    int advance_while_coasting;                  /* useIdleAdvanceWhileCoasting */
    float dead_zone;                             /* idlePidRpmDeadZone */
    float extra_for_low_rpm;                     /* pidExtraForLowRpm, percent */
    int use_cic;                                 /* useCicPidForIdle */
    float antiwindup_freq, deriv_filter_loss;    /* idle_antiwindupFreq / idle_derivativeFilterLoss */
    ce_fpid_cfg rpm_pid;                         /* idleRpmPid */
    float iterm_min, iterm_max;                  /* idlerpmpid_iTermMin / Max */
    int use_mult_table;                          /* useIacPidMultTable */
    float mult_table[CE_IX_MULT * CE_IX_MULT];   /* iacPidMultTable [load][rpm] */
    float mult_load_bins[CE_IX_MULT], mult_rpm_bins[CE_IX_MULT];
    int use_timing_pid;                          /* useIdleTimingPidControl */
    ce_fpid_cfg timing_pid;                      /* idleTimingPid */
    float timing_soft_entry;                     /* idleTimingSoftEntryTime, s */
    float fast_dt;                               /* FAST_CALLBACK_PERIOD_MS / 1000 */
} ce_ix_cfg;

typedef struct ce_bx_cfg {
    int closed_loop;                 /* boostType == CLOSED_LOOP */
    int enabled;                     /* isBoostControlEnabled */
    int pin_ok;                      /* boostControlPin valid (solenoid mode) */
    float safe_duty;                 /* boostControlSafeDutyCycle, % */
    float min_rpm, min_tps, min_map; /* boostControlMinRpm / MinTps / MinMap */
    float min_cl_map;                /* minimumBoostClosedLoopMap */
    float rpm_bins[CE_BX_N];         /* boostRpmBins */
    float open_load_bins[CE_BX_N];   /* boostOpenLoopLoadBins */
    float closed_load_bins[CE_BX_N]; /* boostClosedLoopLoadBins */
    float open_tbl[CE_BX_N * CE_BX_N];    /* boostTableOpenLoop [load][rpm], % */
    float closed_tbl[CE_BX_N * CE_BX_N];  /* boostTableClosedLoop [load][rpm], target */
    float clt_corr_bins[CE_BX_CURVE], clt_corr[CE_BX_CURVE];     /* cltBoostCorr (multiplier) */
    float iat_corr_bins[CE_BX_CURVE], iat_corr[CE_BX_CURVE];
    float clt_add_bins[CE_BX_CURVE], clt_add[CE_BX_CURVE];       /* cltBoostAdder (target adder) */
    float iat_add_bins[CE_BX_CURVE], iat_add[CE_BX_CURVE];
    ce_blend_cfg open_blend[CE_BX_BLENDS];     /* boostOpenLoopBlends */
    ce_blend_cfg closed_blend[CE_BX_BLENDS];   /* boostClosedLoopBlends */
    float gear_adder[CE_BX_GEARS];   /* gearBasedOpenLoopBoostAdder, % (index gear + 1) */
    ce_fpid_cfg pid;                 /* boostPid */
    float fast_dt;                   /* FAST_CALLBACK_PERIOD_MS / 1000: 0.005 on rusEFI */
    int cl_wrap;                     /* 1: the closed loop part wraps like rusEFI's int8 channel
                                        (beyond +-64 %); 0: it saturates. cefi-only setting */
} ce_bx_cfg;

typedef struct fx_bx_in {
    float rpm;
    float tps1;                      /* Tps1 getOrZero (the min-TPS gate) */
    int intent_ok; float intent;     /* DriverThrottleIntent: closed loop setpoint axis */
    int ol_ok; float ol_axis;        /* readGppwmChannel(boostOpenLoopYAxis) */
    int map_ok; float map;           /* manifold pressure, kPa */
    int clt_ok; float clt;
    int iat_ok; float iat;
    float gear;                      /* DetectedGear getOrZero */
    /* blend parameters: readGppwmChannel() of each blend, in order */
    int ol_param_ok[CE_BX_BLENDS]; float ol_param[CE_BX_BLENDS];
    int ol_yo_ok[CE_BX_BLENDS]; float ol_yo[CE_BX_BLENDS];
    int cl_param_ok[CE_BX_BLENDS]; float cl_param[CE_BX_BLENDS];
    int cl_yo_ok[CE_BX_BLENDS]; float cl_yo[CE_BX_BLENDS];
} fx_bx_in;

typedef struct ce_vx_cfg {
    float min_rpm;                   /* vvtControlMinRpm */
    float min_clt;                   /* vvtControlMinClt */
    float activation_delay_ms;       /* vvtActivationDelayMs */
    int invert_intake, invert_exhaust;   /* invertVvtControlIntake / Exhaust */
    int advanced;                    /* vvtAdvancedModeEnabled */
    float itermin_intake, itermax_intake;     /* vvtIntake_iTermMin / Max */
    float itermin_exhaust, itermax_exhaust;   /* vvtExhaust_iTermMin / Max */
    ce_fpid_cfg pid[2];              /* auxPid[cam in bank] */
    float tbl[2][CE_VX_TBL * CE_VX_TBL];      /* vvtTable1/2 [load][rpm], deg */
    float tbl_load[2][CE_VX_TBL];    /* vvtTable1/2LoadBins */
    float tbl_rpm[2][CE_VX_TBL];     /* vvtTable1/2RpmBins */
    float adv_dist_bins[2][CE_VX_DIST], adv_pfactor[2][CE_VX_DIST];   /* [0] intake, [1] exhaust */
    float adv_oil_bins[2][CE_VX_OILP], adv_duty[2][CE_VX_OILP];
} ce_vx_cfg;

typedef struct ce_vl_cfg {
    int enabled;                     /* vvlControlEnabled */
    float fuel_adder_percent;        /* vvlController.fuelAdderPercent */
    float ignition_retard;           /* ignitionRetard, deg */
    float minimum_tps, minimum_clt, maximum_map, maximum_afr;   /* 0 = condition off */
    float activation_rpm, deactivation_rpm, deactivation_rpm_window;
} ce_vl_cfg;

void ce_igx_defaults(ce_igx_cfg *c);
void ce_ix_defaults(ce_ix_cfg *c);
void ce_bx_defaults(ce_bx_cfg *c);
void ce_vx_defaults(ce_vx_cfg *c);
void ce_vl_defaults(ce_vl_cfg *c);

/* write the old struct into the tune (the fields rounded to their storage; fx_inexact counts the values that were not exact) */
extern int fx_inexact;
extern int fx_verbose;
void fx_inexact_begin(void);
int fx_inexact_check(const char *what, const char *const *allowed, int n);
void fx_igx_sync(ce_cfg *c, const ce_igx_cfg *x);
void fx_ix_sync(ce_cfg *c, const ce_ix_cfg *x);
void fx_bx_sync(ce_cfg *c, const ce_bx_cfg *x);
void fx_vx_sync(ce_cfg *c, const ce_vx_cfg *x);
void fx_vl_sync(ce_cfg *c, const ce_vl_cfg *x);

/* the tune the wrappers run on (the factory tune with the structs written over it) */
ce_cfg *fx_tune(void);
void fx_put(ce_cfg *c, const char *name, int k, float v);   /* element k of the field, value in user units, rounded to the storage */

/* the library calls with the old signatures: each writes the bound struct into the tune when it changed, converts the
   input (the old inputs had the blend parameters as arrays; the library reads them through a callback) and calls the
   new function */
void fxw_igx_init(ce_igx *g, const ce_igx_cfg *cfg);
int fxw_igx_running_advance(ce_igx *g, const fx_igx_in *in, float *out);
int fxw_igx_cranking_advance(ce_igx *g, const fx_igx_in *in, float *out);
float fxw_igx_clt_correction(const ce_igx *g, const fx_igx_in *in);
float fxw_igx_advance_corrections(ce_igx *g, const fx_igx_in *in);
float fxw_igx_get_advance(ce_igx *g, const fx_igx_in *in);
float fxw_igx_wrapped_advance(ce_igx *g, const fx_igx_in *in);
float fxw_igx_cyl_trim(const ce_igx *g, int cyl, float rpm, float load);
float fxw_igx_trailing_angle(const ce_igx *g, float rpm, float load, int ok);
float fxw_igx_hw_latency_angle(const ce_igx *g, float one_degree_us);
float fxw_igx_spark_dwell(ce_igx *g, const fx_igx_in *in, int cranking);
void fxw_igx_update_dwell(ce_igx *g, const fx_igx_in *in, int cranking);
int fxw_igx_multispark_count(ce_igx *g, float rpm);
int fxw_ri_engage(ce_igx *g, float clt, float ti);
int fxw_ri_skip_spark(ce_igx *g, float clt, float ti);
int fxw_ri_skip_fuel(ce_igx *g, float clt, float ti);

void fxw_ix_init(ce_ix *x, const ce_ix_cfg *cfg);
void fxw_ix_config_changed(ce_ix *x, const ce_fpid_cfg *previous);
ce_ix_target fxw_ix_get_target(ce_ix *x, float clt);
int fxw_ix_phase(ce_ix *x, float rpm, ce_ix_target t, int tps_ok, float tps, float vss, float taper);
float fxw_ix_taper_fraction(const ce_ix *x, float clt);
float fxw_ix_cranking_open_loop(const ce_ix *x, float clt);
float fxw_ix_running_open_loop(ce_ix *x, int phase, float rpm, float clt, int tps_ok, float tps);
float fxw_ix_open_loop(ce_ix *x, int phase, float rpm, float clt, int tps_ok, float tps, float taper);
float fxw_ix_closed_loop(ce_ix *x, int phase, float tps, float rpm, float target, float load);
float fxw_ix_timing_adjust(ce_ix *x, float rpm, float target_rpm, int phase);
float fxw_ix_timing_adjust_cached(ce_ix *x, float rpm);
int fxw_ix_is_idling_or_taper(const ce_ix *x);
int fxw_ix_is_coasting_advance(const ce_ix *x);
float fxw_ix_position(ce_ix *x, float rpm, float clt, int tps_ok, float tps, float vss, float load);

void fxw_bx_init(ce_bx *b, const ce_bx_cfg *cfg);
void fxw_bx_config_changed(ce_bx *b, const ce_fpid_cfg *previous);
int fxw_bx_observe(ce_bx *b, const fx_bx_in *in, float *out);
int fxw_bx_setpoint(ce_bx *b, const fx_bx_in *in, float *out);
int fxw_bx_open_loop(ce_bx *b, const fx_bx_in *in, float *out);
int fxw_bx_closed_loop(ce_bx *b, const fx_bx_in *in, float target, float map, float *out);
float fxw_bx_set_output(ce_bx *b, int valid, float out);
float fxw_bx_fast(ce_bx *b, const fx_bx_in *in);

void fxw_vx_init(ce_vx *v, const ce_vx_cfg *cfg, int index);
void fxw_vx_config_changed(ce_vx *v, const ce_vx_cfg *previous);
void fxw_vx_fast_gates(ce_vx *v, const ce_vx_in *in);
int fxw_vx_setpoint(ce_vx *v, const ce_vx_in *in, float *out);
float fxw_vx_closed_loop(ce_vx *v, const ce_vx_in *in, float target, float obs);
float fxw_vx_fast(ce_vx *v, const ce_vx_in *in);
void fxw_vl_init(ce_vl *v, const ce_vl_cfg *cfg);
void fxw_vl_slow(ce_vl *v, const ce_vl_in *in);
float fxw_vl_fuel_coefficient(const ce_vl *v);
float fxw_vl_timing_modifier(const ce_vl *v);

#endif
