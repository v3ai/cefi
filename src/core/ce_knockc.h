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
 * A library, nothing global: the engine's facts come in ce_knockc_in, the settings are the tune's
 * (ce_cfg, page 2 area knock: knockRetardAggression ... maxKnockRetardRpmBins, knockGains1..12_table,
 * rusEFI's names, types and scales) and are read in place on every call, as docs/TUNE_LAYOUT.md asks
 * of a library; the defaults are ce_p2_knock_defaults. The sensing side (ADC, filter, dB) is ce_swknock.
 *
 * Deviations from rusEFI (also at the code):
 *   - m_lastKnockTimer is never reset in rusEFI, so hasKnockRecently is always false;
 *     here it is reset by a knock, which is plainly what it is for;
 *   - the tables are read in place by ce_tab, which interpolates scaled bins in their raw units as rusEFI does;
 *   - the clock is passed in (p_u64 microseconds); the critical section is the caller's;
 *   - the knock "frequency" check at start-up is ce_swknock_check.
 */
#ifndef CE_KNOCKC_H
#define CE_KNOCKC_H

#include "port.h"
#include "ce_cfg.h"

P_BEGIN_DECLS

#define CE_KNOCK_PEAK_US   50000  /* PeakDetect timeout, MS2NT(50) */
#define CE_KNOCK_FAST_MS   5.0f   /* FAST_CALLBACK_PERIOD_MS: 200 Hz */
#define CE_KNOCK_MAX_TRIM  0.3f   /* the hard-wired 30% fuel trim limit */
/* CE_KNOCK_MAX_CYL, CE_KNOCK_TABLE and CE_KNOCK_NOISE are in ce_p2_knock.h */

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
typedef float (*ce_knockc_value_fn)(const struct ce_knockc *k, const ce_cfg *c, const ce_knockc_in *in);

typedef struct ce_knockc {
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

void ce_knockc_init(ce_knockc *k);
/* rusEFI: onKnockSenseCompleted: cylinder (0 based) sensed dbv at last_knock_us; base_timing
   is that cylinder's timingAdvance (deg). Returns 1 on knock. */
p_bool ce_knockc_sensed(ce_knockc *k, const ce_cfg *c, int cyl, float dbv, p_u64 last_knock_us, float base_timing);
/* rusEFI: onFastCallback (200 Hz) */
void ce_knockc_fast(ce_knockc *k, const ce_cfg *c, const ce_knockc_in *in);
/* rusEFI: getKnockRetard (deg to take off), getFuelTrimMultiplier (1 + trim), getKnockCount */
float ce_knockc_retard(const ce_knockc *k);
float ce_knockc_fuel_mult(const ce_knockc *k);
p_u32 ce_knockc_count(const ce_knockc *k);
/* rusEFI: getCylinderKnockBank: the sensor channel (0 or 1) of cylinder n (0 based) */
int ce_knockc_bank(const ce_cfg *c, int cyl);
/* rusEFI: the table versions of getKnockThreshold / getMaximumRetard */
float ce_knockc_threshold(const ce_knockc *k, const ce_cfg *c, const ce_knockc_in *in);
float ce_knockc_max_retard(const ce_knockc *k, const ce_cfg *c, const ce_knockc_in *in);
/* rusEFI: startKnockSampling: for a spark of cylinder cyl, the length of the sampling
   window in seconds (one_degree_us * knockSamplingDuration) and its channel, which is
   also returned (the driver's onStartKnockSampling arguments). The window opens
   knockDetectionWindowStart degrees after the spark (scheduleByAngle). */
int ce_knockc_sampling(const ce_cfg *c, int cyl, float one_degree_us, float *seconds);

/* ---- burst knock */

#define CE_BURST_RPM       8     /* BURST_KNOCK_RPM_SIZE */
#define CE_BURST_TPS_RATE  8     /* BURST_KNOCK_TPS_RATE_SIZE */

/* the burst knock's settings are the tune's too (area ign2: burstKnockEnabled, burstKnockDecayTime,
   burstKnockRpmBins, burstKnockTpsRateBins, burstKnockRetardTable); the defaults are ce_p2_ign2_defaults:
   off, 1 s, rpm 800..6400, tps rate 0..1050, table 0 */

typedef struct ce_burst {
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

void ce_burst_init(ce_burst *b);
/* rusEFI: BurstKnock::onSlowCallback */
void ce_burst_slow(ce_burst *b, const ce_cfg *c, const ce_burst_in *in);
/* rusEFI: getTimingRetard: degrees to take off the timing (0 when off) */
float ce_burst_retard(const ce_burst *b);

P_END_DECLS

#endif /* CE_KNOCKC_H */
