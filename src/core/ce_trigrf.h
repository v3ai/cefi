/* ce_trigrf.h - any rusEFI trigger shape on the running engine (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_central.cpp
 * (TriggerCentral::handleShaftSignal, isToothExpectedNow, findNextTriggerToothAngle,
 * applyShapesConfiguration), trigger_decoder.{h,cpp} (resetHasFullSync),
 * limp_manager.cpp (noFiringUntilVvtSync) and engine_cycle/rpm_calculator.cpp
 * (lookupOperationMode) at 4185dc5, (C) rusEFI contributors, GPL v3. The engine phase
 * and the cam inputs are rusEFI's TriggerCentral cam side, translated in ce_tcam.
 *
 * CE_TRIG_RUSEFI in ce_trig: the shape of a rusEFI trigger type (ce_tws_init), its sync
 * point found once at set-up (ce_tdec_find_sync, as rusEFI's calculateTriggerSynchPoint),
 * then every edge goes through rusEFI's decoder and phase bookkeeping (ce_tcam_crank,
 * which runs ce_tdec_event and extends the shape to the 720 degree cycle by the sync
 * counter, as handleShaftSignal does). Each decoded event is a
 * position for the engine, as each one is a mainTriggerCallback in rusEFI: its angle is
 * the event's angle from the sync point (TriggerFormDetails) minus the shape's
 * tdcPosition, plus cefi's trigger_offset (which is rusEFI's globalTriggerAngleOffset
 * with the sign reversed); the next position is the next event the decoder reports.
 *
 * Sync levels (ce_trig.h):
 *   the shape covers the 720 degree cycle (on the cam)      full sync;
 *   the shape covers one crank turn (crank-speed wheel)     half sync, until the cam
 *       gives the engine phase (ce_tcam_phase_synced), then full;
 *   the shape repeats within a crank turn (symmetrical crank: NB2, Nissan, ...), or
 *   one crank turn on an odd cylinder count                no position until the cam
 *       gives the engine phase: rusEFI does not fire the symmetrical ones either
 *       (limp_manager.cpp, noFiringUntilVvtSync). ce_cfg_check refuses them without a
 *       cam input.
 *
 * Channels: 0 is rusEFI's primary trigger input, 1 its secondary. A shape that does not
 * use the secondary input (needSecondTriggerInput) leaves channel 1 to the cam: it is
 * rusEFI's cam input 1 (bank 1 intake, vvt_cam_in1), decoded by ce_tcam with
 * vvt_cam_mode1; cam inputs 2-4 (CE_TCAM_INPUTS in all) have pins of their own and come in
 * through ce_trigrf_cam_edge. Its edges are inverted by trigger_invert
 * bit 1 and then by vvt_cam_inv (rusEFI invertCamVVTSignal): set one of them. Times are
 * microseconds: the decoders run at 1 MHz ticks.
 *
 * Deviations from rusEFI (each also marked where it is in ce_trigrf.c):
 *   - speed: rev_us is measured over about 90 degrees of decoded events (ce_trig_ring,
 *     as cefi's other decoders), not rusEFI's once-per-cycle rpm; rusEFI's instant rpm is
 *     ce_irpm/ce_spinup: it replaces rev_us while spinning up (isFasterEngineSpinUpEnabled) or with
 *     alwaysInstantRpm, see ce_trigrf_spinup_cfg. The cycle rpm that takes over from the
 *     spin-up at the next cycle start is not ported: cefi's rev_us does;
 *   - a stop of 0.5 s (ce_trig_timeout) drops sync, as cefi's other decoders; rusEFI's
 *     decoder drops it after 1 s without an edge, which ce_tdec still does too;
 *     ce_tcam's OnTriggerSynchronizationLost then runs at the next crank edge (the
 *     decoder is reset), so the cam decoders start over after 0.5 s, not 1 s;
 *   - any loss of sync also forgets the engine phase (rusEFI: on a decoding error and
 *     on a stop); the cam gives it again at its next sync tooth;
 *   - ce_tcam's rpm (for the cam position and maxCamPhaseResolveRpm) is 60e6 / rev_us,
 *     set at each cam edge; index_offset (onEnginePhaseResync) rotates ce_irpm's
 *     arrays (offsetIndices). Only rusEFI's cycle-rpm correction after a phase shift
 *     (consumeCyclePeriodDisturbed) has no counterpart: rev_us comes from the travel
 *     between events, which a shift of the turn count does not change;
 *   - a crank-speed shape on an odd cylinder count waits for the cam phase (rusEFI
 *     fires wasted spark on the guessed turn; cefi cannot run it on 360 degree sync);
 *   - the next position is the next reported event (index + 1, + 2 with
 *     useOnlyRisingEdges), not findNextTriggerToothAngle's next event at another
 *     angle, which on two-wheel rising-only shapes can name a fall that is never
 *     reported (one event of the cycle in TT_FORD_ASPIRE, TT_MAZDA_DOHC_1_4,
 *     TT_JEEP_18_2_2_2, TT_JEEP_4_CYL and TT_GM_60_2_2_2);
 *   - two-stroke (ce_tsk_cfg.two_stroke, rusEFI twoStroke): the engine cycle is one crank
 *     turn (360 degrees, getEngineCycle), positions are in [0, 36000) and the sync level
 *     is full at once (the shape's cycle is the engine cycle, getCrankDivider 1). The
 *     shape and the setting must agree: the shapes whose builder takes the operation mode
 *     (TOOTHED_WHEEL, 60_2, 36_1, 36_2, 32_2, NARROW_SINGLE_TOOTH, HALF_MOON,
 *     VVT_TOYOTA_4_1, CUSTOM_1/2) accept it, 3_1_CAM and 36_2_2_2 are refused with it
 *     (they need a shape that runs on one crank turn), as is any four-stroke shape.
 *     Arctic Cat is a two-stroke shape: rusEFI runs it as a two-stroke even with
 *     twoStroke=false (the shape implies the mode), cefi DEVIATES and requires
 *     two_stroke=1. No cam inputs;
 *   - refused by ce_trigrf_check unless ce_tsk_cfg.allow_no_sync is set, though rusEFI
 *     runs them: shapes with no single sync edge (isSynchronizationNeeded off with
 *     several edges per cycle: shapeWithoutTdc shapes such as Mazda SOHC 4, Toyota 3
 *     tooth), and the simulation-only 2JZ shape. The decoder takes the first edge it
 *     sees as the shape's event 0, as rusEFI does, so the position is right only if
 *     that edge is the shape's own first one. A crank-speed shape of this kind runs at
 *     half sync WITHOUT a cam, on a guessed tooth (off by any multiple of 360 / teeth
 *     for an N-0 wheel); a cam only resolves the turn (which 360), not the tooth: that
 *     risk is the opt-in of allow_no_sync. Always refused: shapes that repeat within a crank turn when the tune has
 *     no cam input on cam input 1 that syncs the engine;
 *   - rusEFI's board hooks and trigger debounce (off by default), the tooth logger, the
 *     wave chart and the TDC mark are left out. The noiseless decoder filter is
 *     ce_trignf (t->nf.cfg.enabled, the tune's useNoiselessTriggerDecoder, set when the
 *     engine starts); the gap override is the tune's overrideTriggerGaps and its
 *     gapTrackingLengthOverride / triggerGapOverrideFrom / To (ce_trigrf_gap_override).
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
/* the same with the two-stroke / no-sync settings (ce_tsk_defaults = ce_trig_rusefi) */
int ce_trig_rusefi_tsk(ce_trig *t, int type, int on_cam, int total, int skipped,
                       const ce_tsk_cfg *k);

/* Trigger gap override (rusEFI applyTriggerGapOverride; troubleshooting a new shape in the
   field). The tune's settings, read in place: overrideTriggerGaps (bit), gapTrackingLengthOverride
   (int8_t, 0..18, 0 = none), triggerGapOverrideFrom / To (float[18], ratio 0..20; page 2, area
   misc). ce_trig_rusefi_gaps is ce_trig_rusefi_tsk with the override applied to the shape
   before its sync point is searched (gc = the tune, 0 = no override); ce_trigrf_check_gaps (what
   ce_cfg_check calls) builds the same shape, the override included, and keeps it in its answer
   cache's key; ce_trigrf_check and ce_trigrf_check_tsk know no override. */
struct ce_cfg;
void ce_trigrf_gap_override(ce_tw *s, const struct ce_cfg *c);
int ce_trig_rusefi_gaps(ce_trig *t, int type, int on_cam, int total, int skipped,
                        const ce_tsk_cfg *k, const struct ce_cfg *gc);

/* The cam inputs (k: from ce_tcam_cfg_tune; 0 = none) and the cylinder count, after
   ce_trig_rusefi: sets up ce_tcam (the cam shapes, their sync points: heavy too). The
   engine phase then comes from the cam: t->rf.cam (ce_tcam_sync_phase also moves it,
   as rusEFI's syncEnginePhase). */
void ce_trigrf_cams(ce_trig *t, const ce_tcam_cfg *k, int cylinders);

/* Whether the cam settings give the engine phase on cefi's board: the engine sync cam
   (any of the four inputs, but one the board has: ce_tcam_cfg.board_inputs) connected
   and with a VVT mode, or the MAP cam, which needs no pin. */
int ce_trigrf_has_cam(const ce_tcam_cfg *k);

/* The engine phase of event k of the cycle (0 .. t->rf.len - 1), cdeg after TDC 1 before the
   offset, 0 up to the engine cycle (rusEFI's currentEngineDecodedPhase); and the cdeg from it to
   the next event the decoder reports, over 0 and at most the engine cycle (rusEFI's
   findNextTriggerToothAngle). Both are worked out from the event angles at each edge, as
   rusEFI does: no tables of them are kept (2240 bytes each on the Cortex-M4). */
p_s32 ce_trigrf_phase(const ce_trigrf *r, int k);
p_s32 ce_trigrf_next_gap(const ce_trigrf *r, int k);

/* used by ce_trig.c */
int  ce_trigrf_edge(ce_trig *t, int ch, int lv, p_u32 now);

/* rusEFI: hwHandleVvtCamSignal(bool) for cam input `input` (0..3: bank * 2 + cam), lv = the
   pin level. Input 0 is also what channel 1 gives when the shape does not use it. The
   tune's vvt_cam_inv inversion is applied here; the engine phase, if the cam is the engine
   sync cam, and the cam's VVT position (ce_trigrf_vvt) follow, as in rusEFI. */
void ce_trigrf_cam_edge(ce_trig *t, int input, int lv, p_u32 now);
/* rusEFI: handleVvtCamSignal(front, ..., index): the same after the inversion (the trigger
   emulator plays the signals as the decoder is to see them) */
void ce_trigrf_cam_front(ce_trig *t, int input, int lv, p_u32 now);
/* getVVTPosition of cam input `input`, tenths of a degree in *deg10, as the VVT control
   uses it; returns 1 if the position was updated within the last second
   (isVvtPositionFresh) and 0 if not (then *deg10 is the last or 0). */
int  ce_trigrf_vvt(const ce_trig *t, int input, p_u32 now, p_s32 *deg10);
/* rusEFI: engine->outputChannels.instantMAPValue, for VVT_MAP_V_TWIN: the fast (unfiltered)
   MAP in kPa, set by the engine before each crank edge. */
void ce_trigrf_map(ce_trig *t, float instant_map_kpa);
void ce_trigrf_reset(ce_trig *t);

/* Instant rpm and faster engine spin-up (ce_irpm.h, ce_spinup.h; rusEFI trigger types only): the settings, live (rusEFI reads
   them on every event). With both off (ce_spinup_defaults) the speed is cefi's own, as
   before. With isFasterEngineSpinUpEnabled the first synchronized tooth after a stop
   gives a speed at once (rev_us from the instant rpm over the last ~90 degrees, from
   tooth times taken even before the sync), until the next cycle start; then cefi's own
   speed. With alwaysInstantRpm rev_us is always the instant rpm. */
void  ce_trigrf_spinup_cfg(ce_trig *t, const ce_spinup_cfg *k);
/* getInstantRpm and getInstantRpmRange (0 when the shape has no instant rpm) */
float ce_trigrf_instant_rpm(const ce_trig *t);
float ce_trigrf_instant_range(const ce_trig *t);
/* RpmCalculator::isSpinningUp (state SPINNING_UP) */
int   ce_trigrf_spinning_up(const ce_trig *t);

/* The work space of ce_trigrf_check: the shape and its decoder, built to see whether the
   arguments make a usable trigger (about 3.5 KB). It is not kept: the platform lends it from
   the big buffer (ce_bigbuf.h, CE_BB_TRIGCHECK) for the length of a check. */
typedef struct ce_trigchk_scratch {
    ce_tw s;
    ce_tdec d;
} ce_trigchk_scratch;

/* Whether the tune's rusEFI trigger can run: 0, or the reason. cylinders 0 skips the
   cylinder-count rule; cams (0 = none) are the cam inputs. Builds the shape in `scr` the
   first time a set of arguments is seen (milliseconds), then answers from memory (the
   answer for the last arguments is all that is kept). With scr 0 and arguments not seen
   before it cannot build and returns ce_trigrf_busy; the caller asks again once it has a
   scratch. */
const char *ce_trigrf_check(int type, int on_cam, int total, int skipped, int cylinders,
                            const ce_tcam_cfg *cams, ce_trigchk_scratch *scr);
extern const char ce_trigrf_busy[];   /* the "no scratch yet" answer, compared by address */
/* the same with the two-stroke / no-sync settings (k must not be 0) */
const char *ce_trigrf_check_tsk(int type, int on_cam, int total, int skipped, int cylinders,
                                const ce_tcam_cfg *cams, const ce_tsk_cfg *k,
                                ce_trigchk_scratch *scr);
/* the same with the tune's trigger gap override (gc, may be 0) applied */
const char *ce_trigrf_check_gaps(int type, int on_cam, int total, int skipped, int cylinders,
                                 const ce_tcam_cfg *cams, const ce_tsk_cfg *k,
                                 const struct ce_cfg *gc, ce_trigchk_scratch *scr);

/* The edges of a set-up rusEFI trigger over one engine cycle (720 degrees, 360 on a
   two-stroke), as the sensors would
   give them, in the engine frame (cdeg after TDC 1, trigger_offset `offset` applied),
   sorted by angle: for the tests, the bench and the stimulator. Returns the number of
   edges, or -1 if the shape is not usable or they do not fit in max. */
int ce_trigrf_edges(const ce_trig *t, p_s32 offset, ce_stim_edge *out, int max);

P_END_DECLS

#endif /* CE_TRIGRF_H */
