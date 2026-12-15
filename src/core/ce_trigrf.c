/* ce_trigrf.c - any rusEFI trigger shape on the running engine (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_central.cpp
 * (TriggerCentral::handleShaftSignal, isToothExpectedNow, findNextTriggerToothAngle,
 * applyShapesConfiguration, getCrankDivider), trigger_decoder.{h,cpp}
 * (PrimaryTriggerDecoder::syncEnginePhase, resetHasFullSync), trigger_simulator.cpp
 * (isUsefulSignal), engine_cycle/rpm_calculator.cpp (lookupOperationMode) and
 * limp_manager.cpp (noFiringUntilVvtSync) at 4185dc5, (C) rusEFI contributors, GPL v3.
 * What it does and where it differs from rusEFI: ce_trigrf.h. Comments marked "rusEFI:"
 * name the C++ they stand for. */
#include <string.h>
#include "ce_trigrf.h"
#include "ce_trigtab.h"
#include "ce_cfg.h"
#include "ce_cfg_gen.h"
#include "ce_tws_init.h"
#include "ce_tt.h"
#include "ce_fmath.h"

#define RF_OK        0
#define RF_TYPE      1     /* no such rusEFI trigger type */
#define RF_SHAPE     2     /* the shape has a definition error or cannot sync */
#define RF_TWOSTROKE 3     /* a two-stroke shape, and the tune is not a two-stroke engine */
#define RF_NOREF     4     /* no one place in the shape to sync on */
#define RF_FOURSHAPE 5     /* a two-stroke engine, and the shape is a four-stroke one */

void ce_tsk_tune(ce_tsk_cfg *k, const ce_cfg *c)
{
    k->two_stroke = (p_u8)CE_B(c, twoStroke);
    k->allow_no_sync = (p_u8)CE_B(c, allow_no_sync);
}

void ce_spinup_tune(ce_spinup_cfg *k, const ce_cfg *c)
{
    k->faster_spinup = (p_u8)CE_B(c, isFasterEngineSpinUpEnabled);
    k->always_instant = (p_u8)CE_B(c, alwaysInstantRpm);
}

void ce_tsk_defaults(ce_tsk_cfg *k)
{
    k->two_stroke = 0u;         /* rusEFI: twoStroke = false */
    k->allow_no_sync = 0u;      /* cefi's behaviour so far */
}

static p_s32 cycle_cd(const ce_tw *s)
{
    return s->mode == CE_OM_TWO_STROKE ? CE_REV : CE_CYCLE;
}

/* the edges of one shape cycle the decoder looks at for its sync point (rusEFI:
   TriggerDecoderBase::decodeTriggerEvent's considerEventForGap) */
static int sync_edges(const ce_tw *s)
{
    int i, n = 0, rise;

    for (i = 0; i < ce_tw_size(s); i++) {
        if (s->sig_wheel[i] != CE_TW_PRIMARY && s->only_primary_for_sync)
            continue;
        rise = s->sig_state[i] == CE_TV_RISE;
        if (s->sync_edge == CE_SE_BOTH || (s->sync_edge == CE_SE_FALL ? !rise : rise))
            n++;
    }
    return n;
}

/* the arrays and the count of the gap override fit the shape's gap arrays (RAM_PLAN R3) */
typedef char ce_gapovr_len_[(CE_HI_gapTrackingLengthOverride <= CE_TW_GAPS) ? 1 : -1];
typedef char ce_gapovr_from_[(CE_N_triggerGapOverrideFrom == CE_TW_GAPS) ? 1 : -1];
typedef char ce_gapovr_to_[(CE_N_triggerGapOverrideTo == CE_TW_GAPS) ? 1 : -1];

/* rusEFI: TriggerCentral::applyTriggerGapOverride (only useful while troubleshooting a new
   trigger shape in the field), from the tune */
void ce_trigrf_gap_override(ce_tw *s, const ce_cfg *c)
{
    int i = 0, n;

    if (!CE_B(c, overrideTriggerGaps))
        return;
    /* cefi: clamp the tune value to 0..CE_TW_GAPS (rusEFI relies on the INI maximum and
       a criticalAssert); the decoder loops over gap_len and must not pass the arrays.
       The tune field's limit is 0..18 (CE_HI_gapTrackingLengthOverride). */
    n = c->gapTrackingLengthOverride < 0 ? 0 :
        (c->gapTrackingLengthOverride > CE_TW_GAPS ? CE_TW_GAPS : (int)c->gapTrackingLengthOverride);
    s->gap_len = n;
    /* copy however many the user wants */
    for (; i < n; i++)
        ce_tw_gap3(s, i, c->triggerGapOverrideFrom[i], c->triggerGapOverrideTo[i]);
    /* fill the remainder with the default gaps: rusEFI NaN, here "not checked" (as
       ce_tcam's cam_gap_override) */
    for (; i < CE_TW_GAPS; i++)
        s->ratio_set[i] = P_FALSE;
}

/* rusEFI: applyShapesConfiguration up to calculateTriggerSynchPoint. The sync point
   search runs at 100 ticks per microsecond, as rusEFI's unit tests and the trigger
   export (test_tws.c, trigdump.c) do. */
static int build(ce_tw *s, ce_tdec *d, int type, int on_cam, int total, int skipped,
                 const ce_tsk_cfg *k, const ce_cfg *gc)
{
    int size, om;

    if (type < 0 || type >= CE_TT_COUNT || on_cam < 0 || on_cam > 1)
        return RF_TYPE;
    ce_tw_reset(s);
    /* rusEFI: lookupOperationMode(): twoStroke gives TWO_STROKE, else the skipped wheel
       on the cam or the crank. It feeds the shapes that may sit on either shaft; every
       other shape has its own mode (doesTriggerImplyOperationMode). */
    om = k->two_stroke ? CE_OM_TWO_STROKE : on_cam ? CE_OM_CAM : CE_OM_CRANK;
    ce_tws_init(s, type, om, total, skipped);
    /* rusEFI: applyTriggerGapOverride, before the sync point is searched (from the tune) */
    if (gc != 0)
        ce_trigrf_gap_override(s, gc);
    memset(d, 0, sizeof(*d));
    d->ticks_per_s = 100000000UL;
    d->trigger_type = type;
    if (!s->def_error)
        (void)ce_tdec_find_sync(d, s);
    size = ce_tw_size(s);
    if (s->def_error || size <= 0)
        return RF_SHAPE;
    /* cefi: the engine cycle of the tune and of the shape must agree. rusEFI takes the
       shape's own operation mode (getWheelOperationMode) whatever twoStroke says, and
       would run a four-stroke shape on a two-stroke engine; cefi refuses it. */
    if (s->mode == CE_OM_TWO_STROKE && !k->two_stroke)
        return RF_TWOSTROKE;
    if (s->mode != CE_OM_TWO_STROKE && k->two_stroke)
        return RF_FOURSHAPE;
    /* cefi: a shape without isSynchronizationNeeded takes the first edge it looks at
       as its sync point, which is right only when there is one such edge per shape
       cycle. With more (rusEFI's shapeWithoutTdc shapes: N identical teeth, Mazda SOHC 4,
       Toyota 3 tooth, BMW VANOS) the position is a guess among N: rusEFI runs them (they
       are cam / VVT shapes, or a distributor's), cefi only with allow_no_sync. The 2JZ
       shape is for rusEFI's simulator only: its gap ratio of 2 recurs in the crank teeth;
       with allow_no_sync it runs as rusEFI would run it. */
    if (!k->allow_no_sync &&
        ((!s->sync_needed && sync_edges(s) != 1) || type == CE_TT_2JZ_3_34_SIMULATION_ONLY))
        return RF_NOREF;
    /* rusEFI's eventAngles holds 2 * PWM_PHASE_MAX_COUNT events; every rusEFI shape
       fits, a custom wheel might not */
    if (ce_tw_length(s) > 2 * CE_TW_MAX_PHASE || ce_tw_length(s) % size != 0)
        return RF_SHAPE;
    return RF_OK;
}

int ce_trig_rusefi(ce_trig *t, int type, int on_cam, int total, int skipped)
{
    ce_tsk_cfg k;

    ce_tsk_defaults(&k);
    return ce_trig_rusefi_gaps(t, type, on_cam, total, skipped, &k, 0);
}

int ce_trig_rusefi_tsk(ce_trig *t, int type, int on_cam, int total, int skipped,
                       const ce_tsk_cfg *k)
{
    return ce_trig_rusefi_gaps(t, type, on_cam, total, skipped, k, 0);
}

/* rusEFI: currentEngineDecodedPhase = wrapAngle(eventAngles[index] - tdcPosition()), here
   before the offset and in centidegrees, cefi's unit for angles in the scheduler */
p_s32 ce_trigrf_phase(const ce_trigrf *r, int k)
{
    float a = ce_tw_wrap(r->fa.a[k] - r->s.tdc_position, ce_tw_engine_cycle(r->s.mode));
    p_s32 cd = ce_f2i_round(a * 100.0f);

    return cd >= r->cyc ? cd - r->cyc : cd;
}

/* rusEFI: findNextTriggerToothAngle looks for the next event at another angle.
   cefi: the next event the decoder reports, index + 1, or + 2 with
   useOnlyRisingEdges (rusEFI's nextTriggerEvent; the shape's last reported index
   steps onto the next sync point). The two agree except on a shape with two wheels
   and useOnlyRisingEdges, where rusEFI's next angle can be a fall the decoder never
   reports (TT_FORD_ASPIRE: from the cam tooth at 232.76 deg it names the crank
   fall at 0 instead of the cam tooth at 412.76; the same for one event of the cycle in
   TT_MAZDA_DOHC_1_4, TT_JEEP_18_2_2_2, TT_JEEP_4_CYL and TT_GM_60_2_2_2): the window
   to the next position would then overlap the next one, and cefi's scheduler would fire
   twice. Same angle (one event per cycle): the same event a cycle later.
   ph is the phase of event k. */
static p_s32 gap_after(const ce_trigrf *r, int k, p_s32 ph)
{
    int n = (k + (r->s.only_rising ? 2 : 1)) % r->len;
    p_s32 gap = ce_wrap(ce_trigrf_phase(r, n) - ph, r->cyc);

    return gap != 0 ? gap : r->cyc;
}

p_s32 ce_trigrf_next_gap(const ce_trigrf *r, int k)
{
    return gap_after(r, k, ce_trigrf_phase(r, k));
}

int ce_trig_rusefi_gaps(ce_trig *t, int type, int on_cam, int total, int skipped,
                        const ce_tsk_cfg *k, const ce_cfg *gc)
{
    ce_trigrf *r = &t->rf;

    r->ok = 0;
    r->k = *k;
    if (build(&r->s, &r->d, type, on_cam, total, skipped, k, gc) != RF_OK)
        return -1;
    /* rusEFI: getEngineCycle(operation mode) */
    r->cyc = cycle_cd(&r->s);
    r->size = ce_tw_size(&r->s);
    r->len = ce_tw_length(&r->s);
    /* rusEFI: getCrankDivider(getWheelOperationMode()): 1 for a cam-speed shape, 2 for
       one turn of the crank, 4 / 6 / 10 / 12 / 24 for the symmetrical ones; for every
       four-stroke mode that is the engine cycle's events over the shape's */
    r->div = r->len / r->size;
    /* rusEFI: TriggerFormDetails::prepareEventAngles */
    ce_tw_prepare_angles(&r->s, &r->fa);
    r->expect = 0;
    r->last_nx = 0;
    r->ok = 1;
    ce_trignf_reset(&t->nf);
    /* instant rpm: a fresh state (the settings in r->ik stay) */
    ce_irpm_init(&r->irpm, 1);            /* rusEFI: InstantRpmCalculator, times in cefi's microseconds */
    r->ir_ok = ce_spinup_usable(r->len);
    ce_spinup_stop(&r->sp, &r->irpm);
    r->sp.tdc_set = 0;
    /* no cam inputs until ce_trigrf_cams says otherwise (and the live ticks) */
    ce_trigrf_cams(t, 0, 0);
    return 0;
}

/* rusEFI: tdcPosition() = the shape's tdcPosition + globalTriggerAngleOffset, degrees;
   cefi's trigger_offset is that offset with the sign reversed, in cdeg */
static float tdc_position(const ce_trig *t)
{
    return t->rf.s.tdc_position - (float)t->offset / 100.0f;
}

void ce_trigrf_cams(ce_trig *t, const ce_tcam_cfg *k, int cylinders)
{
    static const ce_tcam_cfg none;        /* all zero: no mode, no input */
    ce_trigrf *r = &t->rf;
    int b, c;

    if (!r->ok)
        return;
    /* the cam shapes' sync points are found at the ticks the primary one was (rusEFI's
       unit tests' 100 per us, build()), then everything runs at cefi's microseconds */
    r->d.ticks_per_s = 100000000UL;
    ce_tcam_init(&r->cam, k ? k : &none, &r->s, &r->d, &r->fa, tdc_position(t));
    r->d.ticks_per_s = 1000000UL;
    r->cam.ticks_per_us = 1.0f;
    for (b = 0; b < CE_TCAM_BANKS; b++)
        for (c = 0; c < CE_TCAM_CAMS; c++) {
            r->cam.vvt[b][c].ticks_per_s = 1000000UL;
            ce_tdec_reset(&r->cam.vvt[b][c]);
        }
    ce_tdec_reset(&r->d);
    r->cam_off = t->offset;
    r->expect = 0;
    /* rusEFI: noFiringUntilVvtSync: a shape that repeats within a crank turn
       (symmetrical crank modes) does not fire before the cam gives the engine phase.
       cefi: nor does a crank-speed shape on an odd cylinder count, which cefi cannot
       run on 360 degree sync (rusEFI fires wasted spark on the guessed turn). */
    r->wait_phase = r->div > 2 || (r->div == 2 && cylinders > 0 && (cylinders & 1));
}

/* cefi: the cam inputs the board has (ce_tcam_cfg.board_inputs, 0 = all) */
static int board_cams(const ce_tcam_cfg *k)
{
    return k->board_inputs > 0 && k->board_inputs < CE_TCAM_INPUTS ? k->board_inputs : CE_TCAM_INPUTS;
}

int ce_trigrf_has_cam(const ce_tcam_cfg *k)
{
    /* the engine sync cam must be connected and have a cam shape. The MAP cam
       (VVT_MAP_V_TWIN) has no pin: the MAP signal is its input. Cam inputs 2-4 need a
       pin of their own on the board (ce_trigrf_cam_edge); input 1 shares the second
       trigger channel. */
    if (k == 0 || k->sync_cam < 0 || k->sync_cam >= CE_TCAM_INPUTS)
        return 0;
    if (k->mode[k->sync_cam % CE_TCAM_CAMS] == CE_VVT_INACTIVE)
        return 0;
    /* cefi: an input the board has no pin for never sees an edge (the MAP cam needs none) */
    if (k->sync_cam >= board_cams(k) && k->mode[k->sync_cam % CE_TCAM_CAMS] != CE_VVT_MAP_V_TWIN)
        return 0;
    return k->present[k->sync_cam] || k->mode[k->sync_cam % CE_TCAM_CAMS] == CE_VVT_MAP_V_TWIN;
}

void ce_trigrf_reset(ce_trig *t)
{
    ce_trigrf *r = &t->rf;

    /* cefi: the engine stopped (0.5 s) or sync was lost. rusEFI:
       PrimaryTriggerDecoder::resetState() and resetHasFullSync(). The next crank edge
       finds the decoder not started, which is ce_tcam's OnTriggerSynchronizationLost:
       the cam decoders start over too. */
    ce_tdec_reset(&r->d);
    ce_tcam_reset_phase(&r->cam);
    r->expect = 0;
    r->map_tdc = 0;
    /* cefi deviation: rusEFI calls resetAccumSignalData only in the TriggerCentral
       constructor and on a trigger configuration change. cefi also resets the filter
       here so periods learned at a different speed before a stall are dropped. */
    ce_trignf_reset(&t->nf);
    /* rusEFI: setStopSpinning and the instant rpm reset (OnTriggerSynchronizationLost) */
    ce_spinup_stop(&r->sp, &r->irpm);
}

void ce_trigrf_spinup_cfg(ce_trig *t, const ce_spinup_cfg *k)
{
    t->rf.ik = *k;
}

float ce_trigrf_instant_rpm(const ce_trig *t)
{
    return t->rf.ir_ok ? t->rf.irpm.rpm : 0.0f;
}

float ce_trigrf_instant_range(const ce_trig *t)
{
    return t->rf.ir_ok ? ce_irpm_range(&t->rf.irpm) : 0.0f;
}

int ce_trigrf_spinning_up(const ce_trig *t)
{
    return t->rf.sp.up ? 1 : 0;
}

/* cefi's speed (rev_us) from an rpm: the nearest microsecond, 0 when the rpm is unknown.
   rusEFI's setRpmValue sets 0 above MAX_ALLOWED_RPM (30000), so a glitch-sized instant rpm
   (alwaysInstantRpm, spinning up) is "no speed" rather than a tiny period */
static p_u32 rev_from_rpm(float rpm)
{
    if (!(rpm > 0.0f) || rpm > 30000.0f)
        return 0u;
    return ce_f2u(60000000.0f / rpm + 0.5f);
}

/* Channel 1 when the crank shape does not use it: rusEFI's cam input 1
   (hwHandleVvtCamSignal), decoded by ce_tcam. When the cam names the crank turn
   (adjustCrankPhase / syncEnginePhase) the decoder's sync counter moves, and the next
   crank event comes out on the right turn at full sync. */
/* rusEFI: the cam side reads Sensor Rpm and oneDegreeUs; cefi's speed is rev_us (one
   float division per cam edge) */
static void cam_rpm(ce_trig *t)
{
    ce_tcam_set_rpm(&t->rf.cam, t->rev_us != 0u ? 60000000.0f / (float)t->rev_us : 0.0f);
}

void ce_trigrf_cam_edge(ce_trig *t, int input, int lv, p_u32 now)
{
    ce_trigrf *r = &t->rf;

    if (!r->ok || input < 0 || input >= CE_TCAM_INPUTS)
        return;
    r->cam_edges++;
    if (!r->cam.cfg.present[input])
        return;                           /* no cam input in the tune */
    cam_rpm(t);
    ce_tcam_cam_edge(&r->cam, input, lv ? P_TRUE : P_FALSE, now);
}

void ce_trigrf_cam_front(ce_trig *t, int input, int lv, p_u32 now)
{
    ce_trigrf *r = &t->rf;

    if (!r->ok || input < 0 || input >= CE_TCAM_INPUTS)
        return;
    r->cam_edges++;
    if (!r->cam.cfg.present[input])
        return;
    cam_rpm(t);
    ce_tcam_cam(&r->cam, input, lv ? CE_TV_RISE : CE_TV_FALL, now);
}

int ce_trigrf_vvt(const ce_trig *t, int input, p_u32 now, p_s32 *deg10)
{
    const ce_trigrf *r = &t->rf;
    int bank, cam;

    if (!r->ok || input < 0 || input >= CE_TCAM_INPUTS)
        return 0;
    bank = input / CE_TCAM_CAMS;
    cam = input % CE_TCAM_CAMS;
    if (deg10 != 0)
        *deg10 = ce_f2i_round(ce_tcam_vvt(&r->cam, bank, cam) * 10.0f);
    return ce_tcam_vvt_fresh(&r->cam, bank, cam, now) ? 1 : 0;
}

void ce_trigrf_map(ce_trig *t, float instant_map_kpa)
{
    ce_trigrf *r = &t->rf;

    if (r->ok)
        r->instant_map = instant_map_kpa;
}

/* rusEFI: decodeMapCam, VVT_MAP_V_TWIN on cam 1: the phase from the MAP signal. The
   speed is cefi's rev_us.
   Deviations: (1) rusEFI emits the cam event through hwHandleVvtCamSignal, which drops it
   during directSelfStimulation: so does this. (2) rusEFI knows its rpm only after the
   second TDC mark (rpmShaftPositionCallback), and a cam phase needs a rpm; cefi's rev_us
   is known from the second edge. The rpm is held at 0 until the second TDC mark here, so
   the first MAP sync does not move the phase before rusEFI's would (test_trigio:
   map_cam_by_magic_point through the decoder, rusEFI's numbers). (3) the MAP is what
   ce_trigrf_map was given: ce_engine gives its slow-loop reading (map10), not rusEFI's
   fast instantMAPValue per tooth: a platform with a fast MAP sample should call
   ce_trigrf_map before every crank edge. (4) rusEFI's cam rpm and the cranking_rpm gate
   come from the Rpm sensor, updated once per engine cycle at index 0; here they come
   from cefi's per-tooth rev_us, so the decoding can stop on a different tooth than in
   rusEFI. (5) map_tdc is cleared when the decoder loses sync after an error (rusEFI's
   rpm falls to 0 with the sync), so the 2nd-TDC rule applies again on re-sync. */
static void map_cam(ce_trig *t, p_u32 now)
{
    ce_trigrf *r = &t->rf;

    float rpm;

    if (r->cam.cfg.mode[0] != CE_VVT_MAP_V_TWIN || r->self_stim)
        return;
    if (t->idx == 0 && r->map_tdc < 2)
        r->map_tdc++;
    rpm = t->rev_us != 0u && r->map_tdc >= 2 ? 60000000.0f / (float)t->rev_us : 0.0f;
    ce_tcam_set_rpm(&r->cam, rpm);
    (void)ce_tcam_map(&r->cam, r->instant_map, rpm, now);
}

/* rusEFI: TriggerCentral::handleShaftSignal (from the board's edge callback,
   handleShaftSignal(signalIndex, isRising, timestamp)) */
int ce_trigrf_edge(ce_trig *t, int ch, int lv, p_u32 now)
{
    ce_trigrf *r = &t->rf;
    p_u32 idx = 0u;
    int was_sync, got;
    int k, sync;
    p_s32 ph;

    if (!r->ok)
        return CE_TRIG_NOTHING;           /* rusEFI: "trigger is mis-configured" */
    if (ch == 1 && !r->s.need_second) {
        ce_trigrf_cam_edge(t, 0, lv, now);   /* rusEFI: cam input 1, not the trigger */
        return CE_TRIG_NOTHING;
    }
    /* rusEFI: useNoiselessTriggerDecoder: the primary edges, both of them, go through the
       noise filter first (ce_trignf.c); a dropped edge is not an error */
    /* rusEFI: TriggerNoiseFilter::noiseFilter returns true at once for T_SECONDARY
       ("currently only primary channel is filtered"): only channel 0 is filtered */
    if (t->nf.cfg.enabled && ch == 0 && !ce_trignf_pass(&t->nf, &r->s, &r->d, lv, now))
        return CE_TRIG_NOTHING;
    /* rusEFI: isUsefulSignal: with useOnlyRisingEdges a fall is not decoded at all.
       trigger_invert has already turned an inverted input's edges round, as rusEFI's
       invertPrimaryTriggerSignal / invertSecondaryTriggerSignal do. */
    if (r->s.only_rising && !lv)
        return CE_TRIG_NOTHING;
    /* rusEFI: isToothExpectedNow: above 1000 rpm an edge less than half a degree after
       the last decoded one is a doubled edge, and ignored (rev_us / 720 us = 0.5 deg) */
    if (r->expect && t->rev_us != 0u && t->rev_us < 60000UL &&
        (p_u64)ce_time_since(now, t->t_tooth) * 720u < (p_u64)t->rev_us) {
        t->noise++;
        return CE_TRIG_NOTHING;
    }
    t->hist[0] = now;                     /* for ce_trig_timeout */
    t->nhist = 1;
    t->teeth++;
    /* the decoder only asks whether the engine turns (rusEFI: Rpm != 0) */
    r->d.rpm = t->rev_us != 0u ? 1.0f : 0.0f;
    /* trigger_offset is live (timing light): ce_tcam's tdcPosition follows it */
    if (t->offset != r->cam_off) {
        r->cam.tdc = tdc_position(t);
        r->cam_off = t->offset;
    }
    /* rusEFI: a decoder that has seen no edge for a second (or ever) calls
       Engine::OnTriggerSynchronizationLost: setStopSpinning and resetInstantRpm */
    if (!r->d.timer_started || now - r->d.last_event_time > r->d.ticks_per_s)
        ce_spinup_stop(&r->sp, &r->irpm);
    was_sync = r->d.synced;
    /* rusEFI: decodeTriggerEvent and the phase part of handleShaftSignal (ce_tcam):
       the event's index in the 720 degree cycle, triggerIndexForListeners */
    got = ce_tcam_crank(&r->cam, (ch ? CE_EV_SECONDARY_FALL : CE_EV_PRIMARY_FALL) + (lv ? 1 : 0),
                        now, &idx);
    if (r->ir_ok) {
        int skip = 0;

        /* rusEFI: onTriggerError (a synced decoder lost sync): the instant rpm is trash.
           Too many teeth returns before OnTriggerStateProperState. Deviation: this path also
           runs for the 1 s decoder timeout, and forgets lastTdcTimer, which rusEFI's
           OnTriggerSynchronizationLost keeps (ce_spinup.h) */
        if (was_sync && !r->d.synced) {
            ce_spinup_error(&r->sp, &r->irpm);
            skip = !(r->d.index < (p_u32)r->size);
        }
        /* rusEFI: Engine::OnTriggerStateProperState = setSpinningUp; isStopped() is cefi's
           "no speed yet" (rev_us 0), so a setting switched on while running does not
           start a spin-up */
        if (!skip)
            ce_spinup_proper_state(&r->sp, &r->irpm, &r->ik, r->s.only_rising ? 1 : 0,
                                   r->d.synced ? 1 : 0, t->rev_us == 0u, now);
    }
    if (!got) {
        /* rusEFI: no position: expectedNextPhase = unexpected; a decoding error
           (onTriggerError) forgets the engine phase, in ce_tcam_crank */
        if (r->expect)
            t->errors++;
        r->expect = 0;
        t->sync = CE_SYNC_NONE;
        t->mt_nr = 0;
        r->map_tdc = 0;                   /* the rpm is unknown again until the 2nd TDC mark */
        return CE_TRIG_NOTHING;
    }
    k = (int)idx;
    if (k < 0 || k >= r->len)
        return CE_TRIG_NOTHING;           /* not reached: ce_tcam keeps idx < length */
    /* cefi: speed from the decoded events (see ce_trigrf.h) */
    ce_trig_ring(t, now, r->expect ? r->last_nx : 0);
    /* rusEFI: syncEnginePhaseAndReport moved the event indices (instantRpm.offsetIndices) */
    if (r->cam.index_offset != 0) {
        if (r->ir_ok)
            ce_irpm_offset_indices(&r->irpm, r->len, r->cam.index_offset);
        r->cam.index_offset = 0;
    }
    /* rusEFI: rpmShaftPositionCallback: the instant rpm (the 90 degrees before this tooth)
       is the engine's rpm while spinning up (isFasterEngineSpinUpEnabled) and with
       alwaysInstantRpm; cefi's speed (rev_us) otherwise. Time is microseconds here */
    if (r->ir_ok) {
        float irpm = 0.0f;

        if (ce_spinup_shaft(&r->sp, &r->irpm, &r->ik, &r->s, &r->fa, idx, now, 1000000UL,
                            ce_tw_engine_cycle(r->s.mode), &irpm))
            t->rev_us = rev_from_rpm(irpm);
    }
    ph = ce_trigrf_phase(r, k);
    r->last_nx = gap_after(r, k, ph);
    r->expect = 1;
    t->t_tooth = now;
    t->idx = k;
    /* rusEFI: hasSynchronizedPhase: always for a cam-speed shape, after the cam's
       syncEnginePhase for the others. Before that a crank-speed shape runs on its
       guessed turn (here: half sync: wasted spark, batch fuel) and a symmetrical one
       does not fire (noFiringUntilVvtSync) */
    if (ce_tcam_phase_synced(&r->cam))
        sync = CE_SYNC_FULL;
    else if (r->wait_phase)
        sync = CE_SYNC_NONE;
    else
        sync = CE_SYNC_HALF;
    if (sync > t->sync)
        t->syncs++;
    t->sync = sync;
    if (sync == CE_SYNC_NONE) {
        map_cam(t, now);
        return CE_TRIG_NOTHING;
    }
    t->period = sync == CE_SYNC_FULL ? r->cyc : CE_REV;
    t->angle = ce_wrap(ph + t->offset, t->period);
    t->next = t->angle + r->last_nx;
    /* rusEFI: decodeMapCam runs after mainTriggerCallback: a phase it finds changes
       the next tooth, not this one */
    map_cam(t, now);
    /* rusEFI: mainTriggerCallback does nothing while rpm is 0 */
    return t->rev_us != 0u ? CE_TRIG_TOOTH : CE_TRIG_NOTHING;
}

/* ---------------------------------------------------------------- tune check */

/* the last two arguments asked about and their answers: the tuner rewrites the page in pieces
   and every piece is checked, so the shape is built only when its arguments are new. Two, the
   least recently asked replaced: the running arguments are asked again by every live edit, so
   they stay in while a restart edit that does not fit (a second entry) comes and goes, and
   checking the running trigger never needs scratch. Only the answer is kept (a few ints); the
   shape itself is built in the caller's scratch (ce_trigchk_scratch, the big buffer's
   CE_BB_TRIGCHECK), which is free again afterwards. */
const char ce_trigrf_busy[] = "the trigger shape is checked when the big buffer is free";
typedef struct chk_ent {
    int have, type, cam, total, skip, st, div, need2;
    p_u8 two_stroke, allow_no_sync;      /* the settings the shape was built with (ce_tsk_cfg) */
    p_u32 gh;                            /* the gap override it was built with (0: none) */
    unsigned long age;
} chk_ent;
static chk_ent chk_c[2];
static unsigned long chk_clock;

const char *ce_trigrf_check(int type, int on_cam, int total, int skipped, int cylinders,
                            const ce_tcam_cfg *cams, ce_trigchk_scratch *scr)
{
    ce_tsk_cfg k;

    ce_tsk_defaults(&k);
    return ce_trigrf_check_tsk(type, on_cam, total, skipped, cylinders, cams, &k, scr);
}

/* a key for the gap override of the tune (0 when it is off), so that the answer cache tells two
   overrides apart: FNV-1a over the length and the ratios' bits */
static p_u32 gap_key(const ce_cfg *gc)
{
    p_u32 h = 2166136261UL, w;
    int i, n;

    if (gc == 0 || !CE_B(gc, overrideTriggerGaps))
        return 0;
    n = gc->gapTrackingLengthOverride < 0 ? 0 :
        (gc->gapTrackingLengthOverride > CE_TW_GAPS ? CE_TW_GAPS : (int)gc->gapTrackingLengthOverride);
    h = (h ^ (p_u32)(n + 1)) * 16777619UL;
    for (i = 0; i < n; i++) {
        memcpy(&w, &gc->triggerGapOverrideFrom[i], sizeof(w));
        h = (h ^ w) * 16777619UL;
        memcpy(&w, &gc->triggerGapOverrideTo[i], sizeof(w));
        h = (h ^ w) * 16777619UL;
    }
    return h != 0 ? h : 1u;
}

const char *ce_trigrf_check_tsk(int type, int on_cam, int total, int skipped, int cylinders,
                                const ce_tcam_cfg *cams, const ce_tsk_cfg *k,
                                ce_trigchk_scratch *scr)
{
    return ce_trigrf_check_gaps(type, on_cam, total, skipped, cylinders, cams, k, 0, scr);
}

const char *ce_trigrf_check_gaps(int type, int on_cam, int total, int skipped, int cylinders,
                                 const ce_tcam_cfg *cams, const ce_tsk_cfg *k,
                                 const ce_cfg *gc, ce_trigchk_scratch *scr)
{
    int cam = ce_trigrf_has_cam(cams);
    int i, hit = -1;
    chk_ent *e;
    int chk_st, chk_div, chk_need2;
    p_u32 gh = gap_key(gc);

    for (i = 0; i < 2; i++)
        if (chk_c[i].have && chk_c[i].type == type && chk_c[i].cam == on_cam &&
            chk_c[i].total == total && chk_c[i].skip == skipped &&
            chk_c[i].two_stroke == k->two_stroke && chk_c[i].allow_no_sync == k->allow_no_sync &&
            chk_c[i].gh == gh)
            hit = i;
    if (hit < 0) {
        if (scr == 0)
            return ce_trigrf_busy;             /* new arguments and nowhere to build: later */
        hit = !chk_c[0].have ? 0 : (!chk_c[1].have ? 1 : (chk_c[0].age < chk_c[1].age ? 0 : 1));
        e = &chk_c[hit];
        e->st = build(&scr->s, &scr->d, type, on_cam, total, skipped, k, gh != 0 ? gc : 0);
        e->div = e->st == RF_OK ? ce_tw_length(&scr->s) / ce_tw_size(&scr->s) : 0;
        e->need2 = e->st == RF_OK && scr->s.need_second;
        e->type = type;
        e->cam = on_cam;
        e->total = total;
        e->skip = skipped;
        e->two_stroke = k->two_stroke;
        e->allow_no_sync = k->allow_no_sync;
        e->gh = gh;
        e->have = 1;
    }
    chk_c[hit].age = ++chk_clock;
    chk_st = chk_c[hit].st;
    chk_div = chk_c[hit].div;
    chk_need2 = chk_c[hit].need2;
    if (chk_st == RF_TYPE)
        return "unknown rusEFI trigger type";
    if (chk_st == RF_SHAPE)
        return "the rusEFI trigger shape cannot be decoded (TT_TOOTHED_WHEEL: check the tooth counts; or the trigger gap override)";
    if (chk_st == RF_TWOSTROKE)
        return "this is a two-stroke trigger shape: set the two-stroke engine setting";
    if (chk_st == RF_FOURSHAPE)
        return "a two-stroke engine needs a trigger shape that runs on one crank turn (TWO_STROKE mode)";
    if (chk_st == RF_NOREF)
        return "this trigger has no single sync tooth (rusEFI: shapeWithoutTdc or simulation only)";
    /* cefi: no cam signal on a two-stroke: its cycle is one crank turn, there is no
       engine phase to find (rusEFI's cam side would run on a 360 degree cycle) */
    if (k->two_stroke && cams != 0) {
        for (i = 0; i < CE_TCAM_INPUTS; i++)
            if (cams->present[i])
                return "a two-stroke engine has no cam input";
        if (cam)
            return "a two-stroke engine has no cam input";
    }
    /* cefi's second trigger channel is the shape's second wheel or cam input 1 (the
       board's cam channel); cam inputs 2-4 have pins of their own */
    if (chk_need2 && cams != 0 && cams->present[0])
        return "this trigger uses the cam channel itself: cam input 1 cannot be connected";
    if (cams != 0) {
        /* cefi: the board's cam inputs (rusEFI has a pin for each): an input past them
           would never see an edge, so the engine would never get its phase */
        for (i = board_cams(cams); i < CE_TCAM_INPUTS; i++)
            if (cams->present[i])
                return "a cam input is connected that this board has no pin for (cam inputs 2-4 need PIN_CAM2..4)";
        for (i = 0; i < CE_TCAM_INPUTS; i++)
            if (cams->present[i] && cams->mode[i % CE_TCAM_CAMS] == CE_VVT_INACTIVE)
                return "a cam input needs a VVT cam mode";
        if (!cam && (cams->present[0] || cams->present[1] || cams->present[2] || cams->present[3]))
            return "the engine sync cam must be connected";
    }
    /* rusEFI: noFiringUntilVvtSync: a shape that repeats within a crank turn runs only
       on the cam's engine phase */
    if (chk_div > 2 && !cam)
        return "this trigger repeats within a crank turn: it needs a cam input (vvt_cam_in1, vvt_cam_mode1)";
    if (chk_div == 2 && cylinders > 0 && (cylinders & 1) && !cam)
        return "an odd cylinder count needs 720-degree sync: a trigger with a cam signal, a cam wheel or a cam input";
    return 0;
}

/* ---------------------------------------------------------------- the signal */

int ce_trigrf_edges(const ce_trig *t, p_s32 offset, ce_stim_edge *out, int max)
{
    const ce_trigrf *r = &t->rf;
    float first, a;
    int j, e, n = 0, k;
    ce_stim_edge x;

    if (!r->ok || r->len > max)
        return -1;
    /* the same angles as rusEFI's prepareEventAngles: from the sync point's angle,
       then the TDC position off (event j of the cycle is shape event j % size in
       crank cycle j / size) */
    first = ce_tw_angle(&r->s, r->s.sync_index);
    for (j = 0; j < r->len; j++) {
        e = j % r->size;
        a = ce_tw_wrap(ce_tw_angle(&r->s, j) - first - r->s.tdc_position, ce_tw_engine_cycle(r->s.mode));
        x.ang = ce_wrap(ce_f2i_round(a * 100.0f) + offset, r->cyc);
        x.ch = ce_tw_wheel(&r->s, e);
        x.lvl = r->s.sig_state[e] == CE_TV_RISE ? 1 : 0;
        for (k = n; k > 0 && out[k - 1].ang > x.ang; k--)
            out[k] = out[k - 1];
        out[k] = x;
        n++;
    }
    return n;
}
