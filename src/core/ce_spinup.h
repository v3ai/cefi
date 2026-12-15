/* ce_spinup.h - faster engine spin-up: the engine speed from the instant rpm before the
 * engine has a cycle rpm (universal C).
 * Translated from the parts of rusEFI firmware/controllers/engine_cycle/rpm_calculator.
 * {h,cpp} that drive InstantRpmCalculator (RpmCalculator::setSpinningUp, setStopSpinning,
 * rpmShaftPositionCallback's instant rpm and checkIfSpinning part) and of
 * firmware/controllers/algo/engine.cpp (Engine::OnTriggerStateProperState) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * The instant rpm itself (InstantRpmCalculator) is ce_irpm.{h,c}; this unit holds only the
 * state around it. The trigger layer (ce_trigrf.c) calls ce_spinup_proper_state for every
 * decoded edge (rusEFI: Engine::OnTriggerStateProperState) and ce_spinup_shaft for every
 * decoded event (rpmShaftPositionCallback). ce_spinup_shaft says whether the instant rpm
 * is the engine's rpm now: while spinning up (isFasterEngineSpinUpEnabled: from the first
 * synchronized tooth to the next cycle start) and always with alwaysInstantRpm. The
 * settings are the interrupt's copy of two bits of the tune (page 2, area misc:
 * isFasterEngineSpinUpEnabled and alwaysInstantRpm, live: ce_spinup_tune, ce_engine_slow).
 *
 * Scope: the rusEFI trigger types (CE_TRIG_RUSEFI, ce_trigrf) only. cefi's native decoders
 * (NA CAS, NB, wheel, shape) ignore these settings and keep cefi's own speed.
 *
 * Deviations from rusEFI:
 *   - the rpm state (STOPPED, SPINNING_UP, CRANKING, RUNNING) is cefi's own (ce_engine);
 *     here only whether the engine is spinning up and whether rusEFI would have called
 *     setSpinningUp is kept (isSpinning, up). rusEFI's isStopped() is the caller's
 *     `stopped` argument of ce_spinup_proper_state (cefi: the engine has no speed yet).
 *   - rusEFI skips setRpmValue at event 0 when consumeCyclePeriodDisturbed() is true (an
 *     engine phase resync), which keeps SPINNING_UP one more cycle. cefi has no such
 *     flag: the spin-up always ends at the second event 0 (cefi's own speed takes over).
 *   - the "synced decoder lost sync" path (which the 1 s decoder timeout also takes) calls
 *     ce_spinup_error, which also forgets lastTdcTimer; rusEFI's
 *     OnTriggerSynchronizationLost does not reset lastTdcTimer (only onTriggerError does).
 *     The effect is one more movePreSynchTimestamps at the next event 0 instead of the
 *     "had moved" test.
 *   - after movePreSynchTimestamps cefi resets spin_index to 0 (the pre-sync stamps are
 *     used once); rusEFI keeps spinningEventIndex, so a later !hadRpmRecently at index 0
 *     would copy the old stamps again.
 *   - the first CE_IRPM_SPIN events before synchronization are recorded whether or not
 *     faster spin-up is on (rusEFI: only while SPINNING_UP), so the library's instant rpm
 *     is also right in the first cycle for readers that do not use the spin-up.
 *   - the instant rpm drives the engine speed only while the setting is on: switching
 *     faster_spinup off while spinning up ends the spin-up at once.
 *   - rusEFI's setStopSpinning also zeroes the rpm, so isStopped() is true at once after a
 *     1 s stop and SPINNING_UP starts at the next tooth. Here "stopped" is rev_us == 0,
 *     which only ce_trig_timeout (0.5 s) zeroes: a library user must run ce_trig_timeout
 *     (cefi's ce_engine_stall, every 1 ms) or the spin-up does not restart after a stall.
 *   - the engine integration (ce_engine.c): rusEFI calls periodicFastCallback when the rpm
 *     goes from 0 to nonzero. cefi's targets come from the 1 ms slow loop, the last one run
 *     at rpm 0: at the first tooth with a speed the interrupt makes them cranking ones
 *     (first_speed: the cranking squirt, advance and dwell); what else depends on the rpm
 *     (the injection phase, the per-cylinder trims) follows within 1 ms. The cranking flag is
 *     rusEFI's isCranking(): also true for SPINNING_UP with any rpm. Not cefi's: the hysteresis
 *     of setRpmValue (an engine that has run and drops below cranking.rpm is still RUNNING).
 *   - setRpmValue's MAX_ALLOWED_RPM (30000) is applied: a larger instant rpm gives no
 *     speed (ce_trigrf.c rev_from_rpm).
 */
#ifndef CE_SPINUP_H
#define CE_SPINUP_H

#include "ce_irpm.h"

P_BEGIN_DECLS

/* The settings (rusEFI engineConfiguration fields) */
typedef struct ce_spinup_cfg {
    p_u8 faster_spinup;        /* isFasterEngineSpinUpEnabled: rpm from the teeth seen before sync */
    p_u8 always_instant;       /* alwaysInstantRpm: the rpm is the instant rpm, not the cycle rpm */
} ce_spinup_cfg;

typedef struct ce_spinup {
    p_u8 spinning;             /* RpmCalculator::isSpinning */
    p_u8 up;                   /* state == SPINNING_UP */
    p_u8 tdc_set;              /* lastTdcTimer has been reset */
    p_u32 tdc_t;               /* lastTdcTimer, ticks */
} ce_spinup;

/* both off: the library without a tune (cefi's own speed). The factory tune has rusEFI's
   defaults: isFasterEngineSpinUpEnabled on (default_cranking.cpp), alwaysInstantRpm off */
void ce_spinup_defaults(ce_spinup_cfg *k);

/* whether a shape of `len` events per engine cycle has an instant rpm (ce_irpm fits it) */
int  ce_spinup_usable(int len);

/* RpmCalculator::setStopSpinning, and the reset that Engine::onEngineStopped /
   OnTriggerSynchronizationLost do to the instant rpm */
void ce_spinup_stop(ce_spinup *s, ce_irpm *r);
/* PrimaryTriggerDecoder::onTriggerError: the instant rpm is trash, lastTdcTimer.init() */
void ce_spinup_error(ce_spinup *s, ce_irpm *r);

/* RpmCalculator::setSpinningUp (Engine::OnTriggerStateProperState), after every decoded
   edge; synced is the decoder's shaft_is_synchronized after that edge, stopped is rusEFI's
   isStopped() (cefi: the engine has no speed), only_rising the shape's flag */
void ce_spinup_proper_state(ce_spinup *s, ce_irpm *r, const ce_spinup_cfg *k, int only_rising,
                            int synced, int stopped, p_u32 now);

/* rpmShaftPositionCallback, the instant rpm part: for a decoded event with `index` in the
   engine cycle (triggerIndexForListeners). cycle: the engine cycle in degrees,
   ticks_per_s: the time base of `now` (ce_irpm's ticks_per_us is the per microsecond one).
   Returns 1 if the engine's rpm is the instant rpm now, with the rpm in *rpm (0 while it is
   not known). */
int  ce_spinup_shaft(ce_spinup *s, ce_irpm *r, const ce_spinup_cfg *k, const ce_tw *tw,
                     const ce_tw_angles *fa, p_u32 index, p_u32 now, p_u32 ticks_per_s,
                     float cycle, float *rpm);

P_END_DECLS

#endif /* CE_SPINUP_H */
