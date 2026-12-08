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
#include "ce_tws_init.h"
#include "ce_tt.h"
#include "ce_fmath.h"

#define RF_OK        0
#define RF_TYPE      1     /* no such rusEFI trigger type */
#define RF_SHAPE     2     /* the shape has a definition error or cannot sync */
#define RF_TWOSTROKE 3     /* cefi runs four-stroke engines only */
#define RF_NOREF     4     /* no one place in the shape to sync on */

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

/* rusEFI: applyShapesConfiguration up to calculateTriggerSynchPoint. The sync point
   search runs at 100 ticks per microsecond, as rusEFI's unit tests and the trigger
   export (test_tws.c, trigdump.c) do. */
static int build(ce_tw *s, ce_tdec *d, int type, int on_cam, int total, int skipped)
{
    int size;

    if (type < 0 || type >= CE_TT_COUNT || on_cam < 0 || on_cam > 1)
        return RF_TYPE;
    ce_tw_reset(s);
    /* rusEFI: lookupOperationMode() (twoStroke is not a cefi setting) */
    ce_tws_init(s, type, on_cam ? CE_OM_CAM : CE_OM_CRANK, total, skipped);
    memset(d, 0, sizeof(*d));
    d->ticks_per_s = 100000000UL;
    d->trigger_type = type;
    if (!s->def_error)
        (void)ce_tdec_find_sync(d, s);
    size = ce_tw_size(s);
    if (s->def_error || size <= 0)
        return RF_SHAPE;
    if (s->mode == CE_OM_TWO_STROKE)
        return RF_TWOSTROKE;
    /* cefi: a shape without isSynchronizationNeeded takes the first edge it looks at
       as its sync point, which is right only when there is one such edge per shape
       cycle. With more (rusEFI's shapeWithoutTdc shapes: N identical teeth, Mazda SOHC 4,
       Toyota 3 tooth, BMW VANOS) the position is a guess among N; rusEFI runs them
       (they are cam / VVT shapes, or a distributor's), cefi does not. The 2JZ shape is
       for rusEFI's simulator only: its gap ratio of 2 recurs in the crank teeth. */
    if ((!s->sync_needed && sync_edges(s) != 1) || type == CE_TT_2JZ_3_34_SIMULATION_ONLY)
        return RF_NOREF;
    /* rusEFI's eventAngles holds 2 * PWM_PHASE_MAX_COUNT events; every rusEFI shape
       fits, a custom wheel might not */
    if (ce_tw_length(s) > 2 * CE_TW_MAX_PHASE || ce_tw_length(s) % size != 0)
        return RF_SHAPE;
    return RF_OK;
}

int ce_trig_rusefi(ce_trig *t, int type, int on_cam, int total, int skipped)
{
    ce_trigrf *r = &t->rf;
    int i, j;
    float a;
    p_s32 cd, gap;

    r->ok = 0;
    if (build(&r->s, &r->d, type, on_cam, total, skipped) != RF_OK)
        return -1;
    r->size = ce_tw_size(&r->s);
    r->len = ce_tw_length(&r->s);
    /* rusEFI: getCrankDivider(getWheelOperationMode()): 1 for a cam-speed shape, 2 for
       one turn of the crank, 4 / 6 / 10 / 12 / 24 for the symmetrical ones; for every
       four-stroke mode that is the engine cycle's events over the shape's */
    r->div = r->len / r->size;
    /* rusEFI: TriggerFormDetails::prepareEventAngles */
    ce_tw_prepare_angles(&r->s, &r->fa);
    /* the engine phase of each event index (rusEFI: currentEngineDecodedPhase =
       wrapAngle(eventAngles[index] - tdcPosition())), in centidegrees, cefi's unit for
       angles in the scheduler; worked out here once rather than on every edge */
    for (i = 0; i < r->len; i++) {
        a = ce_tw_wrap(r->fa.a[i] - r->s.tdc_position, CE_TW_CYCLE);
        cd = ce_f2i_round(a * 100.0f);
        r->ph[i] = cd >= CE_CYCLE ? cd - CE_CYCLE : cd;
    }
    /* rusEFI: findNextTriggerToothAngle looks for the next event at another angle.
       cefi: the next event the decoder reports, index + 1, or + 2 with
       useOnlyRisingEdges (rusEFI's nextTriggerEvent; the shape's last reported index
       steps onto the next sync point). The two agree except on a shape with two wheels
       and useOnlyRisingEdges, where rusEFI's next angle can be a fall the decoder never
       reports (TT_FORD_ASPIRE: from the cam tooth at 232.76 deg it names the crank
       fall at 0 instead of the cam tooth at 412.76): the window to the next position
       would then overlap the next one, and cefi's scheduler would fire twice. Same
       angle (one event per cycle): the same event a cycle later. */
    j = r->s.only_rising ? 2 : 1;
    for (i = 0; i < r->len; i++) {
        gap = ce_wrap(r->ph[(i + j) % r->len] - r->ph[i], CE_CYCLE);
        r->nx[i] = gap != 0 ? gap : CE_CYCLE;
    }
    /* live decoding: cefi's time is in microseconds */
    r->d.ticks_per_s = 1000000UL;
    ce_tdec_reset(&r->d);
    r->phase = 0;
    r->expect = 0;
    r->last_nx = 0;
    r->ok = 1;
    return 0;
}

void ce_trigrf_reset(ce_trig *t)
{
    ce_trigrf *r = &t->rf;

    /* rusEFI: PrimaryTriggerDecoder::resetState() when the engine stops */
    ce_tdec_reset(&r->d);
    r->phase = 0;                         /* rusEFI: resetHasFullSync() */
    r->expect = 0;
}

/* ---- HOOK: the cam phase decoder.
   rusEFI decodes the cam (VVT) inputs in trigger_central.cpp: handleVvtCamSignal feeds a
   VvtTriggerDecoder with the cam shape, and adjustCrankPhase / syncEnginePhaseAndReport
   then pick the crank turn. That logic is translated as a module of its own; it plugs
   in here. It gets every edge of channel 1 that the crank shape does not use (lv: the
   level after the edge, after trigger_invert; now: us; the crank position is in t and
   t->rf) and, once the cam says which turn of the cycle the crank is in, calls
   ce_trigrf_sync_phase(t, t->rf.div, remainder). That upgrades half sync to full at the
   next crank event; until then crank-speed shapes run on half sync (wasted spark,
   batch fuel) and the symmetrical ones not at all. */
static void cam_edge(ce_trig *t, int lv, p_u32 now)
{
    (void)lv;
    (void)now;
    t->rf.cam_edges++;
}

p_s32 ce_trigrf_sync_phase(ce_trig *t, int divider, int remainder)
{
    ce_trigrf *r = &t->rf;
    p_s32 shift = 0;

    /* rusEFI: efiAssert(divider > 1), efiAssert(remainder < divider) */
    if (!r->ok || divider <= 1 || remainder < 0 || remainder >= divider)
        return 0;
    while (r->d.sync_counter % divider != remainder) {
        ce_tdec_inc_sync(&r->d);
        shift += CE_CYCLE / (p_s32)divider;
    }
    /* rusEFI also moves m_lastToothPhaseFromSyncPoint and expectedNextPhase by the
       shift; here the next event's angle comes from its index, which already counts
       the new turn */
    r->phase = 1;
    return shift;
}

/* rusEFI: TriggerCentral::handleShaftSignal (from the board's edge callback,
   handleShaftSignal(signalIndex, isRising, timestamp)) */
int ce_trigrf_edge(ce_trig *t, int ch, int lv, p_u32 now)
{
    ce_trigrf *r = &t->rf;
    p_u32 idx = 0u;
    int k, sync;

    if (!r->ok)
        return CE_TRIG_NOTHING;           /* rusEFI: "trigger is mis-configured" */
    if (ch == 1 && !r->s.need_second) {
        cam_edge(t, lv, now);             /* rusEFI: the cam inputs, not the trigger */
        return CE_TRIG_NOTHING;
    }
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
    if (!ce_tdec_event(&r->d, &r->s, (ch ? CE_EV_SECONDARY_FALL : CE_EV_PRIMARY_FALL) + (lv ? 1 : 0),
                       now, &idx)) {
        /* rusEFI: no position: expectedNextPhase = unexpected; a decoding error
           (onTriggerError) forgets the engine phase. cefi: so does any loss of sync. */
        if (r->expect)
            t->errors++;
        r->expect = 0;
        r->phase = 0;
        t->sync = CE_SYNC_NONE;
        t->mt_nr = 0;
        return CE_TRIG_NOTHING;
    }
    /* rusEFI: crankInternalIndex = getSynchronizationCounter() % crankDivider;
       triggerIndexForListeners = CurrentIndex + crankInternalIndex * getSize() */
    k = (int)idx + (r->d.sync_counter % r->div) * r->size;
    if (k < 0 || k >= r->len)
        return CE_TRIG_NOTHING;           /* not reached: the decoder keeps idx < size */
    /* cefi: speed from the decoded events (see ce_trigrf.h) */
    ce_trig_ring(t, now, r->expect ? r->last_nx : 0);
    r->last_nx = r->nx[k];
    r->expect = 1;
    t->t_tooth = now;
    t->idx = k;
    /* rusEFI: a cam-speed shape needs no disambiguation; a crank-speed one runs on its
       guessed turn (here: half sync) until syncEnginePhase; a symmetrical one does not
       fire before it (noFiringUntilVvtSync) */
    if (r->div == 1 || r->phase)
        sync = CE_SYNC_FULL;
    else if (r->div == 2)
        sync = CE_SYNC_HALF;
    else
        sync = CE_SYNC_NONE;
    if (sync > t->sync)
        t->syncs++;
    t->sync = sync;
    if (sync == CE_SYNC_NONE)
        return CE_TRIG_NOTHING;
    t->period = sync == CE_SYNC_FULL ? CE_CYCLE : CE_REV;
    t->angle = ce_wrap(r->ph[k] + t->offset, t->period);
    t->next = t->angle + r->nx[k];
    /* rusEFI: mainTriggerCallback does nothing while rpm is 0 */
    return t->rev_us != 0u ? CE_TRIG_TOOTH : CE_TRIG_NOTHING;
}

/* ---------------------------------------------------------------- tune check */

/* the last arguments checked and the answer: the tuner rewrites the page in pieces and
   every piece is checked, so the shape is built only when its arguments change */
static ce_tw chk_s;
static ce_tdec chk_d;
static int chk_have, chk_type, chk_cam, chk_total, chk_skip, chk_st, chk_div;

const char *ce_trigrf_check(int type, int on_cam, int total, int skipped, int cylinders)
{
    if (!chk_have || type != chk_type || on_cam != chk_cam || total != chk_total ||
        skipped != chk_skip) {
        chk_st = build(&chk_s, &chk_d, type, on_cam, total, skipped);
        chk_div = chk_st == RF_OK ? ce_tw_length(&chk_s) / ce_tw_size(&chk_s) : 0;
        chk_type = type;
        chk_cam = on_cam;
        chk_total = total;
        chk_skip = skipped;
        chk_have = 1;
    }
    if (chk_st == RF_TYPE)
        return "unknown rusEFI trigger type";
    if (chk_st == RF_SHAPE)
        return "the rusEFI trigger shape cannot be decoded (TT_TOOTHED_WHEEL: check the tooth counts)";
    if (chk_st == RF_TWOSTROKE)
        return "two-stroke trigger shapes are not supported";
    if (chk_st == RF_NOREF)
        return "this trigger has no single sync tooth (rusEFI: shapeWithoutTdc or simulation only)";
    /* HOOK (cam phase decoder): lift this once channel 1 can give the engine phase */
    if (chk_div > 2)
        return "this trigger repeats within a crank turn: it needs the cam phase, not decoded yet";
    if (chk_div == 2 && cylinders > 0 && (cylinders & 1))
        return "an odd cylinder count needs 720-degree sync: a trigger with a cam signal or a cam wheel";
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
        a = ce_tw_wrap(ce_tw_angle(&r->s, j) - first - r->s.tdc_position, CE_TW_CYCLE);
        x.ang = ce_wrap(ce_f2i_round(a * 100.0f) + offset, CE_CYCLE);
        x.ch = ce_tw_wheel(&r->s, e);
        x.lvl = r->s.sig_state[e] == CE_TV_RISE ? 1 : 0;
        for (k = n; k > 0 && out[k - 1].ang > x.ang; k--)
            out[k] = out[k - 1];
        out[k] = x;
        n++;
    }
    return n;
}
