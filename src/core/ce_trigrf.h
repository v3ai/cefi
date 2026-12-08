/* ce_trigrf.h - any rusEFI trigger shape on the running engine (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_central.cpp
 * (TriggerCentral::handleShaftSignal, isToothExpectedNow, findNextTriggerToothAngle,
 * applyShapesConfiguration), trigger_decoder.{h,cpp} (PrimaryTriggerDecoder:
 * syncEnginePhase, resetHasFullSync) and engine_cycle/rpm_calculator.cpp
 * (lookupOperationMode) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * CE_TRIG_RUSEFI in ce_trig: the shape of a rusEFI trigger type (ce_tws_init), its sync
 * point found once at set-up (ce_tdec_find_sync, as rusEFI's calculateTriggerSynchPoint),
 * then every edge goes through rusEFI's decoder (ce_tdec_event). Each decoded event is a
 * position for the engine, as each one is a mainTriggerCallback in rusEFI: its angle is
 * the event's angle from the sync point (TriggerFormDetails) minus the shape's
 * tdcPosition, plus cefi's trigger_offset (which is rusEFI's globalTriggerAngleOffset
 * with the sign reversed); the next position is the next event the decoder reports.
 *
 * Sync levels (ce_trig.h):
 *   the shape covers the 720 degree cycle (on the cam)      full sync;
 *   the shape covers one crank turn (crank-speed wheel)     half sync, until the cam
 *       phase is known (ce_trigrf_sync_phase), then full;
 *   the shape repeats within a crank turn (symmetrical crank: NB2, Nissan, ...)
 *       no position until the cam phase is known: rusEFI does not fire these either
 *       (limp_manager.cpp, noFiringUntilVvtSync). ce_cfg_check refuses them until
 *       cefi has the cam phase decoder.
 *
 * Channels: 0 is rusEFI's primary trigger input, 1 its secondary. A shape that does not
 * use the secondary input (needSecondTriggerInput) leaves channel 1 to the cam phase
 * hook in ce_trigrf.c. Times are microseconds: the decoder runs at 1 MHz ticks.
 *
 * Deviations from rusEFI (each also marked where it is in ce_trigrf.c):
 *   - speed: rev_us is measured over about 90 degrees of decoded events (ce_trig_ring,
 *     as cefi's other decoders), not rusEFI's once-per-cycle rpm and instant rpm;
 *   - a stop of 0.5 s (ce_trig_timeout) drops sync, as cefi's other decoders; rusEFI's
 *     decoder drops it after 1 s without an edge, which ce_tdec still does too;
 *   - any loss of sync also forgets the cam phase (rusEFI: on a decoding error and on
 *     a stop);
 *   - the next position is the next reported event (index + 1, + 2 with
 *     useOnlyRisingEdges), not findNextTriggerToothAngle's next event at another
 *     angle, which on two-wheel rising-only shapes can name a fall that is never
 *     reported (TT_FORD_ASPIRE, TT_MAZDA_DOHC_1_4);
 *   - refused by ce_trigrf_check, though rusEFI runs them: two-stroke shapes, shapes
 *     with no single sync edge (isSynchronizationNeeded off with several edges per
 *     cycle: shapeWithoutTdc shapes such as Mazda SOHC 4, Toyota 3 tooth), the
 *     simulation-only 2JZ shape, and shapes that repeat within a crank turn (until the
 *     cam phase decoder exists);
 *   - rusEFI's board hooks, trigger debounce and noise filter (all off by default),
 *     the tooth logger, the wave chart and the TDC mark are left out.
 */
#ifndef CE_TRIGRF_H
#define CE_TRIGRF_H

#include "ce_trig.h"
#include "ce_stim.h"

P_BEGIN_DECLS

/* Set up the rusEFI trigger for CE_TRIG_RUSEFI; call after ce_trig_init. type is the
   rusEFI trigger type (ce_tt.h); on_cam is rusEFI's skippedWheelOnCam (the operation
   mode for the shapes that may sit on either shaft); total and skipped are
   customTotalToothCount and customSkippedToothCount (TT_TOOTHED_WHEEL). Builds the shape
   and finds its sync point: heavy (milliseconds), so never in an interrupt. An unusable
   shape leaves the decoder off (no position ever). Returns 0 if the shape is usable. */
int ce_trig_rusefi(ce_trig *t, int type, int on_cam, int total, int skipped);

/* used by ce_trig.c */
int  ce_trigrf_edge(ce_trig *t, int ch, int lv, p_u32 now);
void ce_trigrf_reset(ce_trig *t);

/* rusEFI PrimaryTriggerDecoder::syncEnginePhase(divider, remainder): the cam phase
   decoder's way in. Moves the crank-turn count until count % divider == remainder and
   marks the engine phase known, so the next position is full sync. Returns the shift,
   cdeg (720 / divider per step). */
p_s32 ce_trigrf_sync_phase(ce_trig *t, int divider, int remainder);

/* Whether the tune's rusEFI trigger can run: 0, or the reason. cylinders 0 skips the
   cylinder-count rule. Builds the shape in its own scratch the first time a set of
   arguments is seen (milliseconds), then answers from memory. */
const char *ce_trigrf_check(int type, int on_cam, int total, int skipped, int cylinders);

/* The edges of a set-up rusEFI trigger over one 720 degree cycle, as the sensors would
   give them, in the engine frame (cdeg after TDC 1, trigger_offset `offset` applied),
   sorted by angle: for the tests, the bench and the stimulator. Returns the number of
   edges, or -1 if the shape is not usable or they do not fit in max. */
int ce_trigrf_edges(const ce_trig *t, p_s32 offset, ce_stim_edge *out, int max);

P_END_DECLS

#endif /* CE_TRIGRF_H */
