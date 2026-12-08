/* ce_knockc.h - knock control: per-cylinder knock levels, ignition retard, fuel trim and
 * the burst knock pre-emptive retard (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   controllers/engine_cycle/knock_controller.cpp, knock_logic.h, knock_controller.txt
 *   controllers/modules/burst_knock/burst_knock.{h,cpp}, burst_knock_state.txt
 *   controllers/system/ (peak_detect.h: PeakDetect)
 *   controllers/algo/defaults/default_base_engine.cpp and engine_configuration.cpp
 *       (the knock defaults)
 *
 * What it does (rusEFI's KnockControllerBase): each sensed knock level (dB) of a cylinder
 * is raised by that cylinder's gain (a table over load and rpm) and compared with the
 * threshold curve over rpm. A knock retards the ignition by a share of the way from the
 * cylinder's base timing down to -20 degrees (knockRetardAggression), capped by the
 * maximum retard table over load and rpm, and enriches the fuel (knockFuelTrim); both
 * are given back at the reapply rates every fast callback. Below a throttle position the
 * suppression is off. Two knock sensor channels: a cylinder-to-channel map.
 *
 * A library, nothing global: the engine's facts come in ce_knockc_in, the settings in
 * ce_knockc_cfg (ce_knockc_cfg_defaults: rusEFI's defaults), which is real units as
 * floats; ce_knockc_cfg_load converts the tune's raw fields (ce_knock_tune, the layout
 * of rusEFI's fields, scaled as rusEFI's scaled_channel) into it. The sensing side
 * (ADC, filter, dB) is ce_swknock.
 *
 * Deviations from rusEFI (also at the code):
 *   - m_lastKnockTimer is never reset in rusEFI, so hasKnockRecently is always false;
 *     here it is reset by a knock, which is plainly what it is for;
 *   - the tables are interpolated in real units after conversion; rusEFI interpolates
 *     scaled bins in their raw units (the same up to a float rounding);
 *   - the clock is passed in (p_u64 microseconds); the critical section is the caller's;
 *   - the knock "frequency" check at start-up is ce_swknock_check.
 */
#ifndef CE_KNOCKC_H
#define CE_KNOCKC_H

#include "port.h"

P_BEGIN_DECLS

#define CE_KNOCK_MAX_CYL   12     /* MAX_CYLINDER_COUNT */
#define CE_KNOCK_TABLE     6      /* KNOCK_TABLE_SIZE / KNOCK_TABLE_RPM_SIZE, and the gain table's */
#define CE_KNOCK_NOISE     16     /* ENGINE_NOISE_CURVE_SIZE */
#define CE_KNOCK_PEAK_US   50000  /* PeakDetect timeout, MS2NT(50) */
#define CE_KNOCK_FAST_MS   5.0f   /* FAST_CALLBACK_PERIOD_MS: 200 Hz */
#define CE_KNOCK_MAX_TRIM  0.3f   /* the hard-wired 30% fuel trim limit */

/* ---- the tune: rusEFI's fields as stored (raw), see the report for the page layout */
typedef struct ce_knock_tune {
    p_u8  retard_aggression;      /* knockRetardAggression: %, x10 */
    p_u8  retard_reapply_rate;    /* knockRetardReapplyRate: deg/s, x10 */
    p_u8  fuel_trim_aggression;   /* knockFuelTrimAggression: %, x10 */
    p_u8  fuel_trim_reapply_rate; /* knockFuelTrimReapplyRate: %/s, x10 */
    p_u8  fuel_trim;              /* knockFuelTrim: %, x1 */
    p_u8  suppress_min_tps;       /* knockSuppressMinTps: %, x1 */
    p_u16 bank_mask;              /* knockBankCyl1..12: bit n = cylinder n+1 on channel 2 */
    p_u16 noise_rpm_bins[CE_KNOCK_NOISE];   /* knockNoiseRpmBins: rpm */
    p_s8  base_noise[CE_KNOCK_NOISE];       /* knockBaseNoise: dB, x2 */
    p_u8  gain_load_bins[CE_KNOCK_TABLE];   /* knockGainLoadBins: x1/10 */
    p_u8  gain_rpm_bins[CE_KNOCK_TABLE];    /* knockGainRpmBins: x1/100 */
    p_s8  gains[CE_KNOCK_MAX_CYL][CE_KNOCK_TABLE][CE_KNOCK_TABLE];  /* knockGains[].table: dB, [load][rpm] */
    p_u8  max_retard[CE_KNOCK_TABLE][CE_KNOCK_TABLE];  /* maxKnockRetardTable: deg, x4, [load][rpm] */
    p_u8  max_retard_load_bins[CE_KNOCK_TABLE];        /* maxKnockRetardLoadBins: % */
    p_u8  max_retard_rpm_bins[CE_KNOCK_TABLE];         /* maxKnockRetardRpmBins: x1/100 */
} ce_knock_tune;

/* ---- the settings, real units */
typedef struct ce_knockc_cfg {
    int cylinders;                          /* cylindersCount */
    float retard_aggression;                /* %: share of the way to -20 deg a knock takes */
    float retard_reapply_rate;              /* deg/s */
    float fuel_trim;                        /* %: the most fuel a knock adds (at most 30) */
    float fuel_trim_aggression;             /* % of that a knock adds */
    float fuel_trim_reapply_rate;           /* %/s */
    float suppress_min_tps;                 /* % */
    p_u8 bank[CE_KNOCK_MAX_CYL];            /* knockBankCylN: 0 = channel 1, 1 = channel 2 */
    float noise_rpm_bins[CE_KNOCK_NOISE];
    float base_noise[CE_KNOCK_NOISE];       /* dB */
    float gain_load_bins[CE_KNOCK_TABLE];
    float gain_rpm_bins[CE_KNOCK_TABLE];
    float gains[CE_KNOCK_MAX_CYL][CE_KNOCK_TABLE][CE_KNOCK_TABLE];   /* dB, [load][rpm] */
    float max_retard[CE_KNOCK_TABLE][CE_KNOCK_TABLE];                /* deg, [load][rpm] */
    float max_retard_load_bins[CE_KNOCK_TABLE];
    float max_retard_rpm_bins[CE_KNOCK_TABLE];
    float sampling_duration;                /* knockSamplingDuration: deg of the sampling window */
    float detection_window_start;           /* knockDetectionWindowStart: deg after the spark */
} ce_knockc_cfg;

/* rusEFI's defaults: aggression 20 %, reapply 3 deg/s, no fuel trim, suppression below
   10 % throttle, max retard 2 deg everywhere, gains 0, threshold -20 dB, rpm axes of
   setRpmTableBin, load axes 0..100 */
void ce_knockc_cfg_defaults(ce_knockc_cfg *c, int cylinders);
void ce_knockc_cfg_load(ce_knockc_cfg *c, const ce_knock_tune *t);
/* the tune's own defaults (the same as ce_knockc_cfg_defaults, raw) */
void ce_knock_tune_defaults(ce_knock_tune *t);

/* ---- the controller */

/* rusEFI: PeakDetect<float, MS2NT(50)> */
typedef struct ce_knock_peak {
    float peak;
    p_u64 last_us;
    p_bool have;
} ce_knock_peak;

/* what the engine tells the controller each fast callback */
typedef struct ce_knockc_in {
    float rpm;
    float load;                  /* ignitionLoad */
    float tps;                   /* % (Sensor Tps1, 0 without one) */
    p_u64 now_us;
} ce_knockc_in;

struct ce_knockc;
typedef float (*ce_knockc_value_fn)(const struct ce_knockc *k, const ce_knockc_in *in);

typedef struct ce_knockc {
    ce_knockc_cfg cfg;
    /* knock_controller_s: the output channels */
    float level;                 /* m_knockLevel: all-cylinder peak, dB */
    p_s8 cyl[CE_KNOCK_MAX_CYL];  /* m_knockCyl: per-cylinder peak, dBv */
    float retard;                /* m_knockRetard: deg */
    float threshold;             /* m_knockThreshold */
    p_u32 count;                 /* m_knockCount */
    float max_retard;            /* m_maximumRetard */
    float fuel_trim_mult;        /* m_knockFuelTrimMultiplier: the added share, 0..0.3 */
    p_bool has_knock_recently;   /* hasKnockRecently */
    p_bool has_retard_now;       /* hasKnockRetardNow */
    /* private */
    p_s8 gain[CE_KNOCK_MAX_CYL];
    ce_knock_peak peak_cyl[CE_KNOCK_MAX_CYL];
    ce_knock_peak peak_all;
    p_u64 last_knock_us;
    p_bool knocked;
    /* the two virtual functions of KnockControllerBase: the tables by default, a test
       or a board may put its own */
    ce_knockc_value_fn get_threshold;
    ce_knockc_value_fn get_max_retard;
} ce_knockc;

void ce_knockc_init(ce_knockc *k, const ce_knockc_cfg *cfg);
/* rusEFI: onKnockSenseCompleted: cylinder (0 based) sensed dbv at last_knock_us; base_timing
   is that cylinder's timingAdvance (deg). Returns 1 on knock. */
p_bool ce_knockc_sensed(ce_knockc *k, int cyl, float dbv, p_u64 last_knock_us, float base_timing);
/* rusEFI: onFastCallback (200 Hz) */
void ce_knockc_fast(ce_knockc *k, const ce_knockc_in *in);
/* rusEFI: getKnockRetard (deg to take off), getFuelTrimMultiplier (1 + trim), getKnockCount */
float ce_knockc_retard(const ce_knockc *k);
float ce_knockc_fuel_mult(const ce_knockc *k);
p_u32 ce_knockc_count(const ce_knockc *k);
/* rusEFI: getCylinderKnockBank: the sensor channel (0 or 1) of cylinder n (0 based) */
int ce_knockc_bank(const ce_knockc_cfg *c, int cyl);
/* rusEFI: the table versions of getKnockThreshold / getMaximumRetard */
float ce_knockc_threshold(const ce_knockc *k, const ce_knockc_in *in);
float ce_knockc_max_retard(const ce_knockc *k, const ce_knockc_in *in);
/* rusEFI: startKnockSampling: for a spark of cylinder cyl, the length of the sampling
   window in seconds (one_degree_us * knockSamplingDuration) and its channel, which is
   also returned (the driver's onStartKnockSampling arguments). The window opens
   detection_window_start degrees after the spark (scheduleByAngle). */
int ce_knockc_sampling(const ce_knockc_cfg *c, int cyl, float one_degree_us, float *seconds);

/* ---- burst knock */

#define CE_BURST_RPM       8     /* BURST_KNOCK_RPM_SIZE */
#define CE_BURST_TPS_RATE  8     /* BURST_KNOCK_TPS_RATE_SIZE */

typedef struct ce_burst_cfg {
    p_bool enabled;                         /* burstKnockEnabled */
    float decay_time;                       /* burstKnockDecayTime: s, linear from the last transient */
    float rpm_bins[CE_BURST_RPM];           /* burstKnockRpmBins */
    float tps_rate_bins[CE_BURST_TPS_RATE]; /* burstKnockTpsRateBins: %/s */
    float retard[CE_BURST_TPS_RATE][CE_BURST_RPM];   /* burstKnockRetardTable: deg, [tps rate][rpm] */
} ce_burst_cfg;

/* rusEFI's burst knock defaults: off, 1 s, rpm 800..6400, tps rate 0..1050, table 0 */
void ce_burst_cfg_defaults(ce_burst_cfg *c);

typedef struct ce_burst {
    ce_burst_cfg cfg;
    /* burst_knock_state_s */
    p_bool active;               /* isBurstKnockActive */
    float retard;                /* burstKnockRetard: deg */
    float tps_rate;              /* burstKnockTpsRate: %/s */
    /* private */
    float latched;
    p_u64 decay_us;              /* the decay timer */
    p_bool decay_set;
} ce_burst;

/* what the throttle acceleration enrichment tells it each slow callback */
typedef struct ce_burst_in {
    float delta_tps;             /* TpsAccelEnrichment::deltaTps: the largest jump in its lookback */
    p_bool above_threshold;      /* isAboveAccelThreshold */
    float lookback;              /* tpsAccelLookback, s */
    float rpm;
    p_u64 now_us;
} ce_burst_in;

void ce_burst_init(ce_burst *b, const ce_burst_cfg *cfg);
/* rusEFI: BurstKnock::onSlowCallback */
void ce_burst_slow(ce_burst *b, const ce_burst_in *in);
/* rusEFI: getTimingRetard: degrees to take off the timing (0 when off) */
float ce_burst_retard(const ce_burst *b);

P_END_DECLS

#endif /* CE_KNOCKC_H */
