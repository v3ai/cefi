/* ce_irpm.h - instant RPM, the angular speed at every trigger tooth (universal C).
 * Translated from rusEFI firmware/controllers/trigger/instant_rpm_calculator.{h,cpp}
 * at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * rusEFI stamps every decoded trigger event, and at each one looks back to the event
 * about 90 degrees earlier: the speed there is the angle between them over the time
 * between them. cefi runs it beside its own speed measurement (rev_us): it changes no
 * existing output; ce_trigrf feeds it from every decoded event, and misfire detection
 * and the like can read it.
 *
 * Deviations from rusEFI (marked in ce_irpm.c): times are cefi's own ticks (the caller
 * says how many per microsecond, 1 on the engine), the array sizes are cefi's
 * CE_TW_MAX_PHASE, rpmCalculator's hooks (setSpinningUp, index 0) are the caller's.
 */
#ifndef CE_IRPM_H
#define CE_IRPM_H

#include "port.h"
#include "ce_tw.h"

P_BEGIN_DECLS

#define CE_IRPM_EVENTS  (2 * CE_TW_MAX_PHASE)   /* events in an engine cycle */
#define CE_IRPM_SPIN    120                     /* rusEFI: spinningEvents[120] */
#define CE_IRPM_LOW_RPM 25.0f                   /* rusEFI: RPM_LOW_THRESHOLD */

typedef struct ce_irpm {
    p_u32 tole[CE_IRPM_EVENTS];   /* timeOfLastEvent: the time of each tooth, 0 = none */
    float ival[CE_IRPM_EVENTS];   /* instantRpmValue: the speed measured at each tooth */
    p_u32 spin[CE_IRPM_SPIN];     /* spinningEvents: teeth seen before synchronization */
    int spin_index;               /* spinningEventIndex */
    float prev;                   /* prevInstantRpmValue: the last speed above the floor */
    float rpm;                    /* m_instantRpm: the latest instant RPM */
    float ratio;                  /* m_instantRpmRatio */
    float cmin, cmax;             /* min / max within the engine cycle in progress */
    float range;                  /* m_rpmRangeLastCycle */
    p_u32 last_index;             /* m_lastRangeIndex */
    float ticks_per_us;           /* time units per microsecond (rusEFI: US_TO_NT_MULTIPLIER) */
    float low_rpm;                /* RPM_LOW_THRESHOLD */
} ce_irpm;

/* Clear it all; ticks_per_us: time units per microsecond (cefi's engine: 1; rusEFI's
   unit tests: 100). */
void ce_irpm_init(ce_irpm *r, int ticks_per_us);
/* rusEFI: resetInstantRpm */
void ce_irpm_reset(ce_irpm *r);

/* rusEFI: setLastEventTimeForInstantRpm: a tooth seen before synchronization. */
void ce_irpm_spin_event(ce_irpm *r, p_u32 now, p_bool only_rising);
/* rusEFI: movePreSynchTimestamps; length = events in the cycle (ce_tw_length). */
void ce_irpm_move_presync(ce_irpm *r, int length);
/* rusEFI: offsetIndices: the engine phase moved by offset events (total = shape size
   times the crank divider = events in the cycle). */
void ce_irpm_offset_indices(ce_irpm *r, int total, int offset);

/* rusEFI: updateInstantRpm (calculateInstantRpm): the tooth at `index` of the cycle
   (angles: ce_tw_prepare_angles) happened at `now`. engine_cycle: 720, or 360 for two
   stroke. Returns the instant RPM, which is also in r->rpm. */
float ce_irpm_update(ce_irpm *r, const ce_tw *s, const ce_tw_angles *d, float engine_cycle,
                     p_u32 index, p_u32 now);

/* max minus min instant RPM of the last complete engine cycle (getInstantRpmRange) */
float ce_irpm_range(const ce_irpm *r);

P_END_DECLS

#endif /* CE_IRPM_H */
