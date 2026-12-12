/* ce_accel.h - fuel transients and cranking: TPS acceleration enrichment (ms and percent
 * adders, fractional "accelerator pump"), the predictive-MAP blend, the flex-fuel
 * transient multiplier, the Lua enrichment request and the cranking fuel with the
 * cycle-count table (universal C).
 * Translated from rusEFI firmware/controllers/algo/accel_enrichment.{h,cpp},
 * algo/tps_accel_state.txt, algo/accel_enrichment.engineConfiguration.txt,
 * algo/flex_transient.h, algo/airmass/speed_density_airmass.cpp (getMap,
 * getPredictiveMap), algo/fuel_math.cpp (getCrankingFuel3, the accel switch of
 * getInjectionMass) and algo/defaults/default_{fuel,cranking,base_engine}.cpp at 4185dc5
 * (rusefi/rusefi), (C) rusEFI contributors, GPL v3. See ce_accel.c for the deviations.
 *
 * A library: the settings are the C structs below, which point at the tune in place (no
 * copies; each pointer is documented with rusEFI's storage type and scale) with rusEFI's
 * defaults in ce_accel_cfg_defaults(); live inputs are passed in ce_accel_in / the
 * arguments, state lives in ce_accel / ce_pmap. Not wired into ce_engine (no tune fields
 * yet: see the report of the port for the list). */
#ifndef CE_ACCEL_H
#define CE_ACCEL_H

#include "ce_prot.h"
#include "ce_cfg.h"

P_BEGIN_DECLS

/* accel_enrichment_mode_e */
#define CE_AE_MODE_MS_ADDER       0
#define CE_AE_MODE_PERCENT_ADDER  1
#define CE_AE_MODE_PREDICTIVE_MAP 2
#define CE_AE_MODE_LUA            3

#define CE_AE_TPS_TABLE    8    /* TPS_TPS_ACCEL_TABLE */
#define CE_AE_CORR_N       4    /* TPS_TPS_ACCEL_CLT_CORR_TABLE */
#define CE_FLEX_CLT_N      8    /* FLEX_TRANSIENT_CLT_SIZE */
#define CE_FLEX_ETH_N      8    /* FLEX_TRANSIENT_ETH_SIZE */
#define CE_CRANK_CURVE_N   8    /* CRANKING_CURVE_SIZE */
#define CE_CRANK_CYCLE_CLT_N 4  /* CRANKING_CYCLE_CLT_SIZE */
#define CE_CRANK_FLEX_N    4    /* CRANKING_FLEX_SIZE */

/* the TPS history (rusEFI's cyclic_buffer<float, CB_MAX_SIZE>: 128 floats = 512 bytes).
   Lookback is at most 5 s (100 samples of 50 ms) and the predictive blend at most 5.1 s
   (103 samples), so a platform short of RAM may lower this to 104. */
#ifndef CE_AE_HIST_MAX
#define CE_AE_HIST_MAX 128
#endif
#define CE_AE_SLOW_PERIOD_MS 50 /* SLOW_CALLBACK_PERIOD_MS: the period of ce_accel_on_new_value */

/* scaled_channel<uint8_t, ...> conversions of the u8 tune fields */
#define CE_AE_SCALE_LOOKBACK 0.05f  /* tpsAccelLookback: <20,1>, s per count */
#define CE_AE_SCALE_MULT     0.02f  /* tpsTspCorrValues, predictiveMapBlendDurationValues,
                                       flexAeMult, flexWwTauMult, flexWwBetaMult, crankingFuelFlexTable */
#define CE_AE_SCALE_RPM      50.0f  /* tpsTspCorrValuesBins, predictiveMapBlendDurationBins: <1,50> */

/* ---------------------------------------------------------------- settings */
typedef struct ce_flex_cfg {
    p_bool         enabled;       /* flexFuelTransientComp */
    const p_s16   *clt_bins;      /* flexTransientCltBins[8], int16, C */
    const p_u8    *eth_bins;      /* flexTransientEthanolBins[8], uint8, % */
} ce_flex_cfg;

typedef struct ce_accel_cfg {
    p_u8   mode;                  /* accelEnrichmentMode (CE_AE_MODE_*) */
    p_u8   lookback;              /* tpsAccelLookback, uint8 raw, x CE_AE_SCALE_LOOKBACK s; 0 = off */
    float  threshold;             /* tpsAccelEnrichmentThreshold, % per sample */
    float  decel_threshold;       /* tpsDecelEnleanmentThreshold */
    float  decel_mult;            /* tpsDecelEnleanmentMultiplier */
    p_s16  fraction_period;       /* tpsAccelFractionPeriod, engine cycles */
    float  fraction_divisor;      /* tpsAccelFractionDivisor */
    float  cranking_rpm;          /* cranking.rpm: no enrichment below it */
    ce_flex_cfg flex;
    const float *tps_table;       /* tpsTpsAccelTable[8][8]: rows = "to" bins, columns = "from" bins */
    const float *tps_from_bins;   /* tpsTpsAccelFromRpmBins[8], % (columns) */
    const float *tps_to_bins;     /* tpsTpsAccelToRpmBins[8], % (rows) */
    const p_u8  *corr_bins;       /* tpsTspCorrValuesBins[4], uint8 raw x 50 rpm */
    const p_u8  *corr_values;     /* tpsTspCorrValues[4], uint8 raw x 0.02 */
    const p_u8  *blend_bins;      /* predictiveMapBlendDurationBins[4], uint8 raw x 50 rpm */
    const p_u8  *blend_values;    /* predictiveMapBlendDurationValues[4], uint8 raw x 0.02 s */
    const p_u8  *flex_ae_mult;    /* flexAeMult[8 ethanol rows][8 clt cols], uint8 raw x 0.02 */
} ce_accel_cfg;

/* rusEFI's defaults (default_fuel.cpp, default_base_engine.cpp, default_cranking.cpp):
   threshold 40, fraction divisor 1, lookback 0 (additive enrichment off), the Mazda NB
   TPS-TPS table with 0..100 step-10 bins, flat 1.0 rpm correction, 1 s blend, neutral
   flex table. The pointers point at read-only tables inside the library. */
void ce_accel_cfg_defaults(ce_accel_cfg *c);

/* The tune's settings as the library's views (step 8, tune revision 12): the accel area (ce_p2_accel.h: rusEFI's names and storage
   types; the F32 tables are read where they are, the u8 and s16 ones too) and page 1's crank_rpm. The views hold pointers into
   the tune and a few scalars (about 90 bytes): rebuild them when the tune changes. */
struct ce_crank_cfg;
void ce_accel_view(ce_accel_cfg *a, struct ce_crank_cfg *k, const ce_cfg *c);

/* ---------------------------------------------------------------- live inputs */
typedef struct ce_accel_in {
    p_u32  now_us;
    float  rpm;                   /* Sensor::getOrZero(Rpm) */
    p_bool running;               /* rpmCalculator.isRunning() (Lua) */
    p_bool dfco_cut;              /* DfcoController::cutFuel() (Lua) */
    p_bool tuning_ve;             /* isTuningVeNow() */
    p_bool flex_sensor;           /* Sensor::hasSensor(FuelEthanolPercent) */
    p_bool eth_ok;                /* the ethanol reading is valid (else 50 %) */
    float  ethanol;
    p_bool clt_ok;                /* the coolant reading is valid (else 90 C) */
    float  clt;
} ce_accel_in;

/* ---------------------------------------------------------------- state: tps_accel_state_s */
typedef struct ce_accel {
    /* output channels (tps_accel_state.txt) */
    float  tps_from, tps_to, delta_tps;
    float  extra_fuel;            /* floatms_t */
    float  value_from_table;
    p_bool is_above_accel_threshold;    /* "Active": use this as the 'accelerating' hook */
    p_bool is_below_decel_threshold;
    p_bool is_time_to_reset_accumulator;
    p_bool is_fractional_enrichment;
    p_bool below_epsilon;
    p_bool too_short;
    float  fractional_inj_fuel;
    float  accumulated_value;
    float  max_extra_per_cycle;
    float  max_extra_per_period;
    float  max_injected_per_period;
    int    cycle_cnt;
    float  lua_accel_fuel;        /* luaAccelFuel, g per cycle */
    float  flex_ae_multiplier;    /* output channel flexAeMultiplier */
    /* internals */
    p_bool event_just_occurred;   /* m_accelEventJustOccurred */
    float  lua_enrichment;        /* m_luaEnrichment */
    ce_tmr lua_timer;             /* m_luaEnrichmentTimer */
    ce_tmr time_since_accel;      /* m_timeSinceAccel */
    int    update_count;          /* onUpdateInvocationCounter */
    float  hist[CE_AE_HIST_MAX];  /* cyclic_buffer<float> */
    int    hist_idx;              /* currentIndex */
    int    hist_size;
    p_u32  hist_count;            /* saturating */
} ce_accel;

/* constructor: resetAE() and a history of 4 */
void  ce_accel_init(ce_accel *a);
/* resetAE (also onEngineStop) */
void  ce_accel_reset(ce_accel *a);
void  ce_accel_reset_fraction(ce_accel *a);
void  ce_accel_reset_lua(ce_accel *a);
/* setLength: clears the history; n < 1 gives 1, n above CE_AE_HIST_MAX is limited */
void  ce_accel_set_length(ce_accel *a, int n);
/* onConfigurationChange: resets the Lua request and resizes the history (lookback / slow
   period, or the longest predictive blend). Returns 0, or 1 when the lookback is shorter
   than one sample (rusEFI prints "Length should be positive" and keeps the old size). */
int   ce_accel_configure(ce_accel *a, const ce_accel_cfg *c);
/* the 50 ms slow callback: push the TPS (Sensor Tps1, 0 when missing) and detect */
void  ce_accel_on_new_value(ce_accel *a, const ce_accel_cfg *c, float tps);
int   ce_accel_max_delta_index(ce_accel *a);
float ce_accel_max_delta(ce_accel *a);
/* true ONCE per acceleration event (latched by on_new_value) */
p_bool ce_accel_event_triggered(ce_accel *a);
/* getTpsEnrichment: floatms_t (ms adder) or fraction (percent adder); may be called
   any number of times per cycle, the detector state does not change */
float ce_accel_tps_enrichment(ce_accel *a, const ce_accel_cfg *c, const ce_accel_in *in);
/* onEngineCycleTps: once per engine cycle (trigger_central.cpp) */
void  ce_accel_on_engine_cycle(ce_accel *a, const ce_accel_cfg *c);
/* getTimeSinceAcell (closed-loop fuel holds off after an event) */
float ce_accel_time_since(const ce_accel *a, p_u32 now_us);
/* Lua: grams per cylinder per cycle, refreshed within 200 ms; false (and reset) when the
   value is negative or not finite */
p_bool ce_accel_set_lua(ce_accel *a, float grams, p_u32 now_us);
float  ce_accel_lua_enrichment(ce_accel *a, const ce_accel_cfg *c, const ce_accel_in *in);

/* The 'is accelerating' hooks (burst knock, the engine state machine, status_loop):
   the detector is above its threshold now / or additive enrichment is being applied. */
p_bool ce_accel_is_accelerating(const ce_accel *a);
p_bool ce_accel_is_active(const ce_accel *a, float tps_enrich);

/* getInjectionMass' accel switch: extra fuel mass per injection. tps_enrich is the
   result of ce_accel_tps_enrichment, lua_enrich of ce_accel_lua_enrichment;
   ms_to_mass converts a duration in ms to mass (InjectorModelPrimary::getFuelMassForDuration).
   *bad_mode is set for an unknown mode (rusEFI: criticalError), the result is then 0. */
typedef float (*ce_ae_ms_fn)(void *ctx, float ms);
float ce_accel_extra_mass(int mode, float injection_fuel_mass, float duration_mult,
                          float tps_enrich, float lua_enrich,
                          ce_ae_ms_fn ms_to_mass, void *ctx, p_bool *bad_mode);

/* ---------------------------------------------------------------- flex transient */
/* getFlexTransientMult(table): CLT (columns) x ethanol (rows) multiplier; 1.0 without
   the compensation, without a flex sensor, or for an all-zero table. table is a
   uint8 [8][8] x 0.02 (flexAeMult, flexWwTauMult, flexWwBetaMult). */
float ce_flex_transient_mult(const ce_flex_cfg *f, const p_u8 *table, p_bool flex_sensor,
                             p_bool clt_ok, float clt, p_bool eth_ok, float ethanol);

/* ---------------------------------------------------------------- predictive MAP */
typedef struct ce_pmap {
    p_bool active;                /* m_isMapPredictionActive */
    p_bool awaiting_release;      /* m_awaitingThrottleRelease */
    float  initial_predicted_map;
    float  tps_peak;
    ce_tmr prediction_timer;
    ce_tmr session_timer;
    /* output channels */
    p_u32  event_over;            /* mapPredEventOver */
    p_u32  timer_reset_cnt;       /* predTimerResetCnt */
    p_bool is_active;             /* isMapPredictionActive */
    float  effective_map;         /* effectiveMap (when post_state) */
    float  fallback_map;          /* fallbackMap (when post_state) */
} ce_pmap;

void  ce_pmap_init(ce_pmap *p);
/* SpeedDensityAirmass::getMap: the MAP the air mass is computed from. map_ok / map is the
   sensor, fallback the MAP estimate from TPS x rpm (m_mapEstimationTable->getValue(rpm,
   tps)), tps Sensor Tps1 (0 when missing). Needs the accel detector (a) and, in the
   predictive mode, a MAP sensor; otherwise it returns the sensor or the fallback. */
float ce_pmap_get_map(ce_pmap *p, ce_accel *a, const ce_accel_cfg *c, p_u32 now_us,
                      float rpm, float tps, p_bool map_ok, float map, float fallback,
                      p_bool post_state);

/* ---------------------------------------------------------------- cranking fuel */
typedef struct ce_crank_cfg {
    p_bool use_running_math;      /* useRunningMathForCranking */
    p_bool flex_cranking;         /* flexCranking */
    const float *cycle_bins;      /* crankingCycleBins[8], cycles since start (columns) */
    const p_s16 *cycle_clt_bins;  /* crankingCycleFuelCltBins[4], int16 C (rows) */
    const float *cycle_fuel;      /* crankingCycleBaseFuel[4][8], mg */
    const float *clt_bins;        /* crankingFuelBins[8], C */
    const float *clt_coef;        /* crankingFuelCoef[8] */
    const p_u8  *flex_bins;       /* crankingFuelFlexBins[4], % ethanol */
    const p_u8  *flex_table;      /* crankingFuelFlexTable[4][8], uint8 raw x 0.02 */
    const float *tps_bins;        /* crankingTpsBins[8], % */
    const float *tps_coef;        /* crankingTpsCoef[8] */
} ce_crank_cfg;

/* rusEFI's defaults (default_cranking.cpp): 27 mg flat cycle table, CLT bins 0..60 step 1,
   cycle bins 1..8, the 8-point coolant curve, TPS coefficient 1 */
void ce_crank_cfg_defaults(ce_crank_cfg *c);

typedef struct ce_crank_out {     /* engineState.crankingFuel */
    float  base_fuel_mg;          /* baseFuel */
    float  clt_coef;              /* coolantTemperatureCoefficient */
    float  tps_coef;              /* tpsCoefficient */
    float  fuel_mg;               /* fuel */
    p_bool warn_zero_mult;        /* "zero cranking coolant multiplier" */
    p_bool warn_zero_fuel;        /* "Cranking fuel value" */
} ce_crank_out;

/* getCrankingFuel3: grams of fuel per cylinder. base_fuel is the running-math base (used
   when use_running_math), rev_counter the engine cycles since start. clt_ok/clt: the
   cycle table reads 0 for a failed sensor, the multipliers 20 C. tps_ok/tps:
   DriverThrottleIntent (a failed one gives a TPS coefficient of 1). */
float ce_crank_fuel3(const ce_crank_cfg *c, ce_crank_out *out, float base_fuel,
                     p_u32 rev_counter, p_bool clt_ok, float clt,
                     p_bool flex_sensor, p_bool eth_ok, float ethanol,
                     p_bool tps_ok, float tps);

P_END_DECLS
#endif
