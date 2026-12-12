/* ce_irpm.h - instant rpm: the engine speed from the tooth times of the last ~90 degrees,
 * and the spinning-up state that uses it before the engine has a cycle rpm (universal C).
 * Translated from rusEFI firmware/controllers/trigger/instant_rpm_calculator.{h,cpp}
 * (InstantRpmCalculator) and the parts of firmware/controllers/engine_cycle/
 * rpm_calculator.{h,cpp} that drive it (RpmCalculator::setSpinningUp, setStopSpinning,
 * rpmShaftPositionCallback's instant rpm and checkIfSpinning part) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. firmware/controllers/trigger/trigger_central.cpp
 * (syncEnginePhaseAndReport: instantRpm.offsetIndices) is ce_irpm_offset.
 *
 * How it fits: the trigger layer (ce_trigrf.c) calls, for every edge the decoder takes,
 * ce_irpm_proper_state (rusEFI: Engine::OnTriggerStateProperState) and, for every
 * decoded event, ce_irpm_shaft (rusEFI: rpmShaftPositionCallback). ce_irpm_shaft says
 * whether the instant rpm is the engine's rpm now: while spinning up
 * (isFasterEngineSpinUpEnabled: from the first synchronized tooth to the next cycle
 * start) and always with alwaysInstantRpm. The settings come from a ce_irpm_cfg; the tune
 * fields they stand for are listed in the port report (not on the tune page yet).
 *
 * Deviations from rusEFI:
 *   - timeOfLastEvent[] and spinningEvents[] share one array (rusEFI keeps both; the
 *     pre-sync events are only used until the first sync and are moved into place by
 *     the first cycle start, as movePreSynchTimestamps does). rusEFI's instantRpmValue[]
 *     (a float per event, only read for m_instantRpmRatio, which nothing uses) is not
 *     kept. Together this is 1 KB of state, not 5 KB. Shapes with more than CE_IRPM_N
 *     events per engine cycle have no instant rpm (ce_irpm_usable): the engine keeps
 *     cefi's own speed (rev_us) for them.
 *   - time is p_u32 ticks of ticks_per_us per microsecond (cefi: 1, rusEFI: US_TO_NT_MULTIPLIER);
 *     the arithmetic is rusEFI's, in the same float operations.
 *   - the rpm state (STOPPED, SPINNING_UP, CRANKING, RUNNING) is cefi's own (ce_engine);
 *     here only whether the engine is spinning up and whether rusEFI would have called
 *     setSpinningUp is kept (isSpinning, up).
 *   - movePreSynchTimestamps empties the pre-sync events once moved (rusEFI leaves them in
 *     spinningEvents, where a second move, after 2 s without a cycle start, would copy
 *     stale times over the live ones).
 */
#ifndef CE_IRPM_H
#define CE_IRPM_H

#include "ce_tw.h"

P_BEGIN_DECLS

#define CE_IRPM_N     256      /* events per engine cycle the instant rpm supports */
#define CE_IRPM_SPIN  120      /* InstantRpmCalculator::spinningEvents size */
#define CE_IRPM_LOW   25.0f    /* RPM_LOW_THRESHOLD */

/* The settings (rusEFI engineConfiguration fields) */
typedef struct ce_irpm_cfg {
    p_u8 faster_spinup;        /* isFasterEngineSpinUpEnabled: rpm from the teeth seen before sync */
    p_u8 always_instant;       /* alwaysInstantRpm: the rpm is the instant rpm, not the cycle rpm */
} ce_irpm_cfg;

typedef struct ce_irpm {
    p_u32 t[CE_IRPM_N];        /* timeOfLastEvent[]: the time of each event; before the first
                                  sync the first CE_IRPM_SPIN entries are spinningEvents[] */
    int spin_n;                /* spinningEventIndex */
    int have_sync;             /* t[] holds times of synchronized events */
    float prev;                /* prevInstantRpmValue */
    float inst;                /* m_instantRpm */
    float cmin, cmax;          /* m_cycleMinRpm, m_cycleMaxRpm */
    float range;               /* m_rpmRangeLastCycle */
    p_u32 last_idx;            /* m_lastRangeIndex */
    p_u8 spinning;             /* RpmCalculator::isSpinning */
    p_u8 up;                   /* state == SPINNING_UP */
    p_u8 tdc_set;              /* lastTdcTimer has been reset */
    p_u32 tdc_t;               /* lastTdcTimer, ticks */
} ce_irpm;

/* rusEFI's defaults: isFasterEngineSpinUpEnabled and alwaysInstantRpm are off in the engine
   configuration (controllers/algo/defaults/default_cranking.cpp turns the first one on in
   the default tune; cefi keeps its own behaviour until the tune says so) */
void ce_irpm_defaults(ce_irpm_cfg *k);

/* whether a shape of `len` events per engine cycle fits */
int  ce_irpm_usable(int len);

/* InstantRpmCalculator::resetInstantRpm */
void ce_irpm_reset(ce_irpm *s);
/* RpmCalculator::setStopSpinning, and the reset that Engine::onEngineStopped /
   OnTriggerSynchronizationLost do to the instant rpm */
void ce_irpm_stop(ce_irpm *s);
/* PrimaryTriggerDecoder::onTriggerError: the instant rpm is trash, lastTdcTimer.init() */
void ce_irpm_error(ce_irpm *s);

/* The parts, for an engine model with its own rpm state machine (tests/capture):
   setLastEventTimeForInstantRpm: remember a tooth time before the sync */
void ce_irpm_spin_event(ce_irpm *s, const ce_tw *tw, p_u32 now);
/* movePreSynchTimestamps: the pre-sync times go where they belong in the cycle */
void ce_irpm_move_presync(ce_irpm *s, const ce_tw *tw);
/* updateInstantRpm: the instant rpm at the event `index` (returns getInstantRpm). now is
   in ticks of ticks_per_us per microsecond; cycle: the engine cycle, degrees */
float ce_irpm_update(ce_irpm *s, const ce_tw *tw, const ce_tw_angles *fa, p_u32 index,
                     p_u32 now, float ticks_per_us, float cycle);

/* RpmCalculator::setSpinningUp (Engine::OnTriggerStateProperState), after every decoded
   edge; synced is the decoder's shaft_is_synchronized after that edge */
void ce_irpm_proper_state(ce_irpm *s, const ce_irpm_cfg *k, const ce_tw *tw, int synced,
                          p_u32 now);

/* rpmShaftPositionCallback, the instant rpm part: for a decoded event with `index` in the
   engine cycle (triggerIndexForListeners). fa: the event angles, cycle: the engine cycle
   in degrees, ticks_per_s / ticks_per_us: the time base of `now`. Returns 1 if the engine's
   rpm is the instant rpm now, with the rpm in *rpm (0 while it is not known). */
int  ce_irpm_shaft(ce_irpm *s, const ce_irpm_cfg *k, const ce_tw *tw, const ce_tw_angles *fa,
                   p_u32 index, p_u32 now, p_u32 ticks_per_s, float ticks_per_us, float cycle,
                   float *rpm);

/* InstantRpmCalculator::offsetIndices: the event indices move by `offset` in a cycle of
   `total` (size * crank divider) events */
void ce_irpm_offset(ce_irpm *s, int total, int offset);

/* getInstantRpm, getInstantRpmRange (max - min over the last complete engine cycle) */
float ce_irpm_rpm(const ce_irpm *s);
float ce_irpm_range(const ce_irpm *s);

P_END_DECLS

#endif /* CE_IRPM_H */
