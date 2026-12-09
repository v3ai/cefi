/* ce_inj.h - staged (secondary) injection and the injection phase / timing mode
 * (universal C).
 * Translated from rusEFI firmware/controllers/algo/fuel_math.cpp (getStage2InjectionFraction,
 * getInjectionOffset), algo/engine2.cpp (the stage split in periodicFastCallback),
 * algo/fuel/injector_model.{h,cpp} (InjectorModelBase/WithConfig/Secondary: flow, dead
 * time, small-pulse model), engine_cycle/fuel_schedule.cpp (getInjectionAngleCorrection,
 * computeInjectionAngle, updateInjectionAngle), algo/defaults/default_fuel.cpp and
 * default_base_engine.cpp at 4185dc5 (rusefi/rusefi), (C) rusEFI contributors, GPL v3.
 * See ce_inj.c for the deviations.
 *
 * A library: settings in the structs below (rusEFI's defaults in the *_defaults
 * functions), live values as arguments. Not wired into ce_engine. */
#ifndef CE_INJ_H
#define CE_INJ_H

#include "ce_prot.h"

P_BEGIN_DECLS

#define CE_INJ_STAGE_N   6      /* INJ_STAGING_COUNT, INJ_STAGING_RPM_SIZE */
#define CE_INJ_LAG_BATT  8      /* VBAT_INJECTOR_CURVE_SIZE */
#define CE_INJ_LAG_PRESS 2      /* VBAT_INJECTOR_CURVE_PRESSURE_SIZE */
#define CE_INJ_PHASE_N   16     /* INJ_PHASE_LOAD_COUNT, INJ_PHASE_RPM_COUNT */
#define CE_INJ_FUEL_DENSITY 0.72f   /* fuelDensity, g/cc */
#define CE_INJ_MIN_MS    0.050f /* MIN_INJECTION_DURATION_MS */

/* InjectionTimingMode (rusEFI enum values) */
#define CE_INJ_TIMING_END    0
#define CE_INJ_TIMING_START  1
#define CE_INJ_TIMING_CENTER 2

/* InjectorNonlinearMode */
#define CE_INJ_NL_NONE  0
#define CE_INJ_NL_POLY  1
#define CE_INJ_NL_FORD  2

/* injector_s plus the settings the injector model reads from engineConfiguration */
typedef struct ce_inj_cfg {
    float flow;                 /* injector.flow / injectorSecondary.flow: cc/min, or g/s */
    p_bool flow_as_mass;        /* injectorFlowAsMassFlow */
    float batt_bins[CE_INJ_LAG_BATT];       /* battLagCorrBattBins, V */
    float press_bins[CE_INJ_LAG_PRESS];     /* battLagCorrPressBins, kPa */
    float lag[CE_INJ_LAG_PRESS][CE_INJ_LAG_BATT];   /* battLagCorrTable, ms */
    int   nl_mode;              /* injectorNonlinearMode (CE_INJ_NL_*) */
    float apply_below_ms;       /* applyNonlinearBelowPulse, ms */
    float poly[8];              /* injectorCorrectionPolynomial */
    float ford_small_slope;     /* fordInjectorSmallPulseSlope, g/s */
    float ford_break_mg;        /* fordInjectorSmallPulseBreakPoint, mg */
} ce_inj_cfg;

/* what prepare() computes */
typedef struct ce_inj_model {
    float mass_flow;            /* m_massFlowRate, g/s */
    float deadtime;             /* m_deadtime, ms */
    float small_flow;           /* m_smallPulseFlowRate */
    float small_bp;             /* m_smallPulseBreakPoint, g */
    float small_offset;         /* m_smallPulseOffset, ms */
    int   nl_mode;              /* the effective CE_INJ_NL_*: NONE for the secondary and for an
                                   unconfigured Ford model */
} ce_inj_model;

/* the factory injector: the cfg defaults to the Bosch 0280155868 lag table, 200 cc/min and no non-linearity;
   the secondary starts the same (default_fuel.cpp); the secondary's nl_mode/poly/ford fields
   are never used (ce_inj_prepare_secondary) */
void ce_inj_cfg_defaults(ce_inj_cfg *c, p_bool secondary);
/* getDeadtime's lookup: battLagCorrTable over pressure and battery voltage */
float ce_inj_lag(const ce_inj_cfg *c, float pressure_kpa, float vbatt);
/* prepare(): flow_ratio = getInjectorFlowRatio() (1 without pressure compensation),
   deadtime_ms = getDeadtime() */
void  ce_inj_prepare(ce_inj_model *m, const ce_inj_cfg *c, float flow_ratio, float deadtime_ms);
/* the secondary injector's prepare(): linear flow and dead time only, whatever the
   nonlinear fields of its cfg say (rusEFI's InjectorModelSecondary). Use it for the
   model given to ce_stage_split. */
void  ce_inj_prepare_secondary(ce_inj_model *m, const ce_inj_cfg *c, float flow_ratio,
                               float deadtime_ms);
/* getBaseDurationImpl, ms; 0 when the flow is not positive */
float ce_inj_base_ms(const ce_inj_model *m, const ce_inj_cfg *c, float mass_g);
/* InjectorModelWithConfig::getInjectionDuration (no HPFP / flow linearisation): 0 for
   no mass or no positive flow (deviation: no dead-time-only pulse), else base + dead
   time, ms */
float ce_inj_duration(const ce_inj_model *m, const ce_inj_cfg *c, float mass_g);
/* getFuelMassForDuration, g */
float ce_inj_mass_for(const ce_inj_model *m, float duration_ms);

/* staging: injectorStagingTable (%) over load x rpm, and the enable bit */
typedef struct ce_stage_cfg {
    p_bool enabled;             /* enableStagedInjection */
    float  table[CE_INJ_STAGE_N][CE_INJ_STAGE_N];   /* injectorStagingTable, % [load][rpm] */
    float  load_bins[CE_INJ_STAGE_N];               /* injectorStagingLoadBins */
    float  rpm_bins[CE_INJ_STAGE_N];                /* injectorStagingRpmBins */
} ce_stage_cfg;
typedef struct ce_stage {
    ce_hyst hyst;               /* stage2Hysteresis */
    float   fraction;           /* injectionStage2Fraction */
} ce_stage;

void ce_stage_cfg_defaults(ce_stage_cfg *c);
void ce_stage_init(ce_stage *s);
/* getStage2InjectionFraction (0..0.9; 0 below 10 % with a 3 % hysteresis) */
/* NOTE: load must be the target-AFR table's Y axis (rusEFI's engine->fuelComputer.afrTableYAxis,
   i.e. after afrOverrideMode), NOT fuelLoad: that is why injectorStagingLoadBins carries
   the afrLoadUnit labels. The same holds for ce_stage_split. */
float ce_stage_fraction(ce_stage *s, const ce_stage_cfg *c, float rpm, float load);
/* the split in periodicFastCallback: stage 1 and stage 2 durations (ms) of the
   untrimmed injection mass; stage 2 is 0 when staging is off */
void ce_stage_split(ce_stage *s, const ce_stage_cfg *c, const ce_inj_model *primary,
                    const ce_inj_cfg *pcfg, const ce_inj_model *secondary,
                    const ce_inj_cfg *scfg, float rpm, float load, float mass_g,
                    float *dur1_ms, float *dur2_ms);

/* injection phase: the table and the timing mode */
typedef struct ce_injph_cfg {
    int   timing_mode;          /* injectionTimingMode (CE_INJ_TIMING_*) */
    float phase[CE_INJ_PHASE_N][CE_INJ_PHASE_N];    /* injectionPhase, deg [load][rpm] */
    float load_bins[CE_INJ_PHASE_N];                /* injPhaseLoadBins */
    float rpm_bins[CE_INJ_PHASE_N];                 /* injPhaseRpmBins */
} ce_injph_cfg;

/* defaults: rusEFI's PORT_INJECTION_OFFSET (-400) everywhere, End timing (enum 0), load
   0..100 and the default rpm axis; the GDI preset uses -200 and Center */
void ce_injph_cfg_defaults(ce_injph_cfg *c);
/* getInjectionOffset: the phase table wrapped into [0, cycle); 0 for NaN or an
   out-of-range angle */
float ce_injph_offset(const ce_injph_cfg *c, float rpm, float load, float cycle);
/* getInjectionAngleCorrection, deg: none for Start, half the pulse for Center, all of it
   for End. one_degree_us = getOneDegreeUs(); 0 when it is not > 0 */
float ce_injph_correction(int mode, float fuel_ms, float one_degree_us);
/* computeInjectionAngle: opening angle in [0, cycle) of one injector. fire_offset is
   getPerCylinderFiringOrderOffset (the cylinder's slot in the firing order plus its
   odd-fire adjustment). Returns false when the angle cannot be computed (NaN inputs,
   rpm not known: one_degree_us NaN or <= 0).
   cyl_rel (may be NULL) receives the angle after the wrap and before the firing-order
   offset (what rusEFI stores in the injectionOffset output channel). */
p_bool ce_injph_angle(int mode, float offset, float fuel_ms, float one_degree_us,
                      float fire_offset, float cycle, float *out, float *cyl_rel);

/* one injection event's start angle (InjectionEvent) */
typedef struct ce_injev {
    float  start_angle;         /* injectionStartAngle */
    float  cyl_angle;           /* injectionOffset channel: the last computed cylinder-relative angle */
    p_bool has_start;           /* m_hasStartAngle */
} ce_injev;
void   ce_injev_init(ce_injev *e);
void   ce_injev_forget(ce_injev *e);        /* forgetStartAngle */
/* updateInjectionAngle: refresh the angle unless the duty cycle is too high
   (lock_high_duty = !shouldUpdateInjectionTiming) or there is no fuel; returns whether an
   angle was computed (false: schedule not ready) */
p_bool ce_injev_update(ce_injev *e, int mode, float offset, float fuel_ms, float one_degree_us,
                       float fire_offset, float cycle, p_bool lock_high_duty);

P_END_DECLS
#endif
