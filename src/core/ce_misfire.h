/* ce_misfire.h - tooth-timing misfire detection (universal C).
 * Translated from rusEFI firmware/controllers/algo/misfire_detection.{h,cpp} and
 * misfire_detection_state.txt at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Detects combustion misfires from the crankshaft: the time the crank takes to turn
 * through a window in each cylinder's expansion stroke is compared with an adaptive
 * threshold (a slow average of the healthy windows plus K times their mean deviation).
 * Detection is engine-wide, not by cylinder; a flagged firing counts once enough are
 * flagged within the last firings ("N of M"); at the total set by the tune the
 * malfunction lamp latches (code P0300). Active only at idle, where the combustion
 * torque shows best.
 *
 * A library: the engine's facts (cylinder count, each cylinder's TDC angle, the
 * trigger's events per cycle, whether it idles) come in ce_misfire_eng, the settings in
 * ce_misfire_cfg (ce_misfire_cfg_defaults: rusEFI's, which is all zero: off, with the
 * built-in fallbacks for the filter constants), the codes go to a ce_dtc.
 *
 * Deviations from rusEFI (also at the code): the clock is the edge time passed in (p_u64
 * microseconds); misfireTotalCount is 32 bits where rusEFI's output channel is a uint8_t
 * that wraps at 256 (and so can never reach a threshold above 255); configError() sets
 * a flag (config_error) that the caller reports; the idle test is an argument.
 */
#ifndef CE_MISFIRE_H
#define CE_MISFIRE_H

#include "port.h"
#include "ce_dtc.h"

P_BEGIN_DECLS

#define CE_MISFIRE_MAX_CYL    12
#define CE_MISFIRE_WINDOW_MAX 32     /* MISFIRE_WINDOW_MAX: two cycles of the largest engine */

/* The tune fields of rusEFI (engine_configuration): see the report for their place */
typedef struct ce_misfire_cfg {
    p_bool enabled;              /* misfireDetectionEnabled */
    p_u8  consecutive;           /* misfireConsecutiveCount: flagged firings in the window before one counts */
    p_u8  window_firings;        /* misfireWindowFirings: the window, in firings of all cylinders (1..32) */
    p_u16 count_threshold;       /* misfireCountThreshold: counted misfires before the lamp latches; 0 = never */
    p_u16 settle_cycles;         /* misfireSettleCycles: firings to wait after entering idle */
    float k;                     /* misfireK: threshold = baseline + K * wobble; 0 = 3 */
    float window_start;          /* misfireWindowStart: deg after each cylinder's TDC */
    float window_end;            /* misfireWindowEnd */
    float ema_alpha_decel;       /* misfireEmaAlphaDecel: baseline filter, segment slower; 0 = 0.05 */
    float ema_alpha_accel;       /* misfireEmaAlphaAccel: segment faster; 0 = 0.005 */
    float wobble_alpha_rise;     /* misfireWobbleAlphaRise; 0 = 0.1 */
    float wobble_alpha_fall;     /* misfireWobbleAlphaFall; 0 = 0.01 */
} ce_misfire_cfg;

/* What the engine tells the detector at each trigger tooth */
typedef struct ce_misfire_eng {
    int cylinders;               /* cylindersCount */
    const float *tdc;            /* each cylinder's TDC within the cycle, deg (getAngleOffset) */
    float cycle;                 /* engine cycle, deg (720) */
    int trigger_events;          /* events per cycle of the trigger shape (getLength) */
    p_bool idle;                 /* the idle controller is idling (isIdling) */
} ce_misfire_eng;

typedef struct ce_misfire {
    ce_misfire_cfg cfg;
    ce_dtc *dtc;                 /* where P0300 goes, may be 0 */
    p_u32 rtc;                   /* the RTC time for the code history, 0 = none */

    /* the state struct of rusEFI (misfire_detection_state_s): output channels */
    p_bool active;               /* misfireDetectionActive */
    p_bool latched;              /* misfireLatched: the lamp */
    p_u32 total_count;           /* misfireTotalCount */
    float ema_us;                /* misfireEmaUs: baseline */
    float last_seg_us;           /* misfireLastSegUs */
    float thresh_us;             /* misfireThreshUs */
    float wobble_us;             /* misfireWobbleUs */
    float wobble_thresh_us;      /* misfireWobbleThreshUs */

    p_bool config_error;         /* the window is narrower than a tooth: set once on entry */
    float err_width, err_spacing;

    /* private */
    p_u64 seg_start[CE_MISFIRE_MAX_CYL];
    p_bool seg_active[CE_MISFIRE_MAX_CYL];
    float ema_seg;
    p_bool ema_seeded;
    float ema_wobble;
    p_bool wobble_seeded;
    p_u16 settle_count;
    p_bool window[CE_MISFIRE_WINDOW_MAX];
    p_u8 window_head, window_fill;
    p_bool was_monitoring;
    p_bool window_too_narrow;
    p_u64 now_us;
} ce_misfire;

/* rusEFI's defaults: all zero (off) */
void ce_misfire_cfg_defaults(ce_misfire_cfg *c);
void ce_misfire_init(ce_misfire *m, const ce_misfire_cfg *cfg, ce_dtc *dtc);
/* rusEFI: onEnginePhase: a trigger tooth at edge_us, the engine at currentPhase and the
   next tooth at nextPhase (deg). rpm is not used. */
void ce_misfire_phase(ce_misfire *m, const ce_misfire_eng *e, float rpm, p_u64 edge_us,
                      float current_phase, float next_phase);
/* rusEFI: onEngineStop: drop the baseline, the window and the timers; the count and the
   lamp stay until power off */
void ce_misfire_stop(ce_misfire *m);
/* rusEFI: onSlowCallback: while latched, keeps P0300 in force */
void ce_misfire_slow(ce_misfire *m, p_u64 now_us);

P_END_DECLS

#endif /* CE_MISFIRE_H */
