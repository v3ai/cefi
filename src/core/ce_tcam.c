/* ce_tcam.c - engine phase sync from a cam input, VVT cam position (universal C).
 * See ce_tcam.h.
 * Translated from rusEFI firmware/controllers/trigger/trigger_central.cpp,
 * trigger_decoder.{h,cpp}, controllers/algo/engine.cpp, controllers/algo/rusefi_enums.h
 * at 4185dc5, (C) rusEFI contributors, GPL v3. Comments marked "rusEFI:" name the C++
 * they stand for; "Deviation:" marks every change of behaviour.
 *
 * Deviations, in short (each is commented where it happens):
 * - warning() becomes a counter per warning code; criticalError() too (w_honda_k), and
 *   a VVT shape that cannot be built sets shape_error.
 * - VVT_MAP_V_TWIN (cam phase from the MAP signal): decodeMapCam / isMapCamSync are
 *   ce_tcam_map; the tune cannot select the mode until its two settings are on tune
 *   page 2 (ce_cfg_check refuses it). Its expect-phase rule takes the mode for a cam.
 * - getVVTPosition with a bad index returns 0 (rusEFI: NaN).
 * - The board hooks keep rusEFI's defaults: boardIsSpecialVvtDecoder false,
 *   customAdjustCustom 0, getCustomVvtTriggerType a critical error (here: ce_tcam_vvt_type
 *   -1, and ce_cfg_check refuses the mode), skipToothSpecialShape the 2JZ rule.
 * - Unit-test-only fields of rusEFI (currentVVTEventPosition) are always kept.
 */
#include <string.h>
#include "ce_tcam.h"
#include "ce_tt.h"
#include "ce_tws_init.h"
#include "ce_fmath.h"
#include "ce_cfg.h"

int ce_tcam_vvt_type(int vvt_mode)
{
    /* rusEFI: getVvtTriggerType (engine.cpp) */
    switch (vvt_mode) {
    case CE_VVT_CUSTOM_1:
    case CE_VVT_CUSTOM_2:
    case CE_VVT_CUSTOM_3:
    case CE_VVT_CUSTOM_4:
    case CE_VVT_CUSTOM_5:
    case CE_VVT_INACTIVE:
        /* rusEFI: "hold on, what? 'VVT_INACTIVE' means TT_HALF_MOON?!" */
        return CE_TT_HALF_MOON;
    case CE_VVT_TOYOTA_3_TOOTH:      return CE_TT_VVT_TOYOTA_3_TOOTH;
    case CE_VVT_MIATA_NB:            return CE_TT_VVT_MIATA_NB;
    case CE_VVT_BOSCH_QUICK_START:   return CE_TT_VVT_BOSCH_QUICK_START;
    case CE_VVT_HONDA_K_EXHAUST:     return CE_TT_HONDA_K_CAM_4_1;
    case CE_VVT_HONDA_K_INTAKE:
    case CE_VVT_SINGLE_TOOTH:
    case CE_VVT_MAP_V_TWIN:
        return CE_TT_HALF_MOON;
    case CE_VVT_FORD_ST170:          return CE_TT_FORD_ST170;
    case CE_VVT_BARRA_3_PLUS_1:      return CE_TT_VVT_BARRA_3_PLUS_1;
    case CE_VVT_FORD_COYOTE:         return CE_TT_VVT_FORD_COYOTE;
    case CE_VVT_DEV:                 return CE_TT_DEV;
    case CE_VVT_MAZDA_SKYACTIV:      return CE_TT_VVT_MAZDA_SKYACTIV;
    case CE_VVT_MAZDA_L:             return CE_TT_VVT_MAZDA_L;
    case CE_VVT_MITSUBISHI_6G75:     return CE_TT_VVT_MITSUBISHI_6G75;
    case CE_VVT_NISSAN_VQ:           return CE_TT_VVT_NISSAN_VQ35;
    case CE_VVT_TOYOTA_4_1:          return CE_TT_VVT_TOYOTA_4_1;
    case CE_VVT_MITSUBISHI_4G69:     return CE_TT_VVT_MITSUBISHI_4G69;
    case CE_VVT_MITSUBISHI_3A92:     return CE_TT_VVT_MITSUBISHI_3A92;
    case CE_VVT_MITSUBISHI_6G72:     return CE_TT_VVT_MITSU_6G72;
    case CE_VVT_HONDA_CBR_600:       return CE_TT_HONDA_CBR_600;
    case CE_VVT_CHRYSLER_PHASER_V8:  return CE_TT_CHRYSLER_PHASER_v8;
    case CE_VVT_CHRYSLER_PHASER_V6:  return CE_TT_CHRYSLER_PHASER_v6;
    case CE_VVT_TOYOTA_3TOOTH_UZ:    return CE_TT_TOYOTA_3_TOOTH_UZ;
    case CE_VVT_NISSAN_MR:           return CE_TT_NISSAN_MR18_CAM_VVT;
    case CE_VVT_NISSAN_VK56DE:       return CE_TT_NISSAN_VK56DE_CAM;
    case CE_VVT_BMW_VANOS_RELUCTOR:  return CE_TT_BMW_VANOS_RELUCTOR;
    case CE_VVT_MITSUBISHI_4G63:     return CE_TT_MITSU_4G63_CAM;
    case CE_VVT_HR12DDR_IN:          return CE_TT_NISSAN_HR_CAM_IN;
    case CE_VVT_SUBARU_7TOOTH:       return CE_TT_VVT_SUBARU_7_WITHOUT_6;
    default:
        /* rusEFI: getCustomVvtTriggerType, whose default is criticalError + TT_HALF_MOON */
        return -1;
    }
}

p_bool ce_tcam_real_decoder(int m)
{
    /* rusEFI: vvtWithRealDecoder (boardIsSpecialVvtDecoder: false) */
    return m != CE_VVT_INACTIVE
        && m != CE_VVT_TOYOTA_3_TOOTH   /* an unusual 3/0 missed tooth symmetrical wheel */
        && m != CE_VVT_HONDA_K_INTAKE
        && m != CE_VVT_MAP_V_TWIN
        && m != CE_VVT_SINGLE_TOOTH;
}

int ce_tcam_crank_divider(int mode)
{
    /* rusEFI: getCrankDivider */
    switch (mode) {
    case CE_OM_CRANK:        return 2;
    case CE_OM_SYM_CRANK:    return 2 * 2;
    case CE_OM_THREE_TIMES:  return 3 * 2;
    case CE_OM_FIVE_TIMES:   return 5 * 2;
    case CE_OM_SIX_TIMES:    return 6 * 2;
    case CE_OM_TWELVE_TIMES: return 12 * 2;
    default:                 return 1;   /* OM_NONE, cam sensor, two stroke */
    }
}

/* rusEFI: PrimaryTriggerDecoder::resetHasFullSync */
void ce_tcam_reset_phase(ce_tcam *c)
{
    /* If this trigger doesn't need disambiguation, we already have phase sync */
    c->has_phase = !c->needs_disamb;
}

/* rusEFI: the decoder's resetState() (constructor state) for a VVT decoder */
static void reset_vvt(ce_tcam *c, int bank, int cam)
{
    ce_tdec *v = &c->vvt[bank][cam];
    v->ticks_per_s = c->dec->ticks_per_s;
    v->trigger_type = ce_tcam_vvt_type(c->cfg.mode[cam]);
    v->gap_log = 0;
    v->gap_log_set = 0;
    v->gap_log_n = 0;
    ce_tdec_reset(v);
}

/* rusEFI: PrimaryTriggerDecoder::resetState, the parts kept here */
static void reset_primary_phase(ce_tcam *c)
{
    ce_tcam_reset_phase(c);
    c->phase_adjustment = 0u;
}

/* rusEFI: TriggerCentral::applyCamGapOverride, for the first cam's shape */
static void cam_gap_override(ce_tcam *c, ce_tw *s)
{
    int i = 0;
    if (!c->cfg.gap_override)
        return;
    s->gap_len = c->cfg.gap_len;
    for (; i < c->cfg.gap_len && i < CE_TCAM_GAPS; i++) {
        s->ratio_from[i] = c->cfg.gap_from[i];
        s->ratio_to[i] = c->cfg.gap_to[i];
        s->ratio_set[i] = P_TRUE;
    }
    /* fill the remainder with the default gaps: rusEFI NaN, here "not checked" */
    for (; i < CE_TCAM_GAPS; i++) {
        s->ratio_set[i] = P_FALSE;
        s->ratio_to[i] = 0.0f;
    }
}

void ce_tcam_init(ce_tcam *c, const ce_tcam_cfg *cfg, const ce_tw *shape, ce_tdec *dec,
    const ce_tw_angles *angles, float tdc)
{
    int cam, bank;
    p_bool primary_needs, expect;
    ce_tdec init_state;               /* rusEFI: the global initState */

    memset(c, 0, sizeof(*c));
    c->cfg = *cfg;
    c->shape = shape;
    c->dec = dec;
    c->angles = angles;
    c->tdc = tdc;
    c->cycle = ce_tw_engine_cycle(shape->mode);
    c->divider = ce_tcam_crank_divider(shape->mode);
    c->ticks_per_us = (float)dec->ticks_per_s / 1000000.0f;
    if (c->ticks_per_us < 1.0e-6f)
        c->ticks_per_us = 1.0f;

    /* rusEFI: applyShapesConfiguration, after the primary shape */
    primary_needs = ce_tw_needs_disambiguation(shape);
    /* If we already don't need disambiguation, we can expect it (immediately) */
    expect = !primary_needs;
    memset(&init_state, 0, sizeof(init_state));
    init_state.ticks_per_s = dec->ticks_per_s;
    for (cam = 0; cam < CE_TCAM_CAMS; cam++) {
        int mode = c->cfg.mode[cam];
        ce_tw *s = &c->vvt_shape[cam];
        ce_tw_reset(s);
        if (mode == CE_VVT_INACTIVE)
            continue;
        /* rusEFI: initVvtShape */
        if (ce_tcam_vvt_type(mode) < 0) {
            /* Deviation: rusEFI raises a critical error and decodes a half moon */
            c->shape_error = P_TRUE;
            ce_tws_init(s, CE_TT_HALF_MOON, CE_OM_CAM, 0, 0);
        } else {
            ce_tws_init(s, ce_tcam_vvt_type(mode), CE_OM_CAM, 0, 0);
        }
        if (cam == 0)
            cam_gap_override(c, s);   /* at the moment rusEFI only overrides the first cam */
        init_state.trigger_type = ce_tcam_vvt_type(mode);
        (void)ce_tdec_find_sync(&init_state, s);
        if (s->def_error)
            c->shape_error = P_TRUE;  /* Deviation: rusEFI reports it from the shape code */
        for (bank = 0; bank < CE_TCAM_BANKS; bank++) {
            /* [tag:injection_phase_sync] With a cam input, engine phase will be known
               once the cam decodes. With none we run crank-only and must not wait. */
            if (c->cfg.present[bank * CE_TCAM_CAMS + cam])
                expect = P_TRUE;
        }
        /* Deviation: the MAP cam has no pin (rusEFI refuses one in production, its unit
           tests set one only to mark that a cam exists), but it gives the phase too */
        if (mode == CE_VVT_MAP_V_TWIN)
            expect = P_TRUE;
    }
    for (bank = 0; bank < CE_TCAM_BANKS; bank++)
        for (cam = 0; cam < CE_TCAM_CAMS; cam++)
            reset_vvt(c, bank, cam);
    /* rusEFI: triggerState.setNeedsDisambiguation(primaryNeeds, expect) */
    c->needs_disamb = primary_needs;
    c->expect_disamb = expect;
    reset_primary_phase(c);
}

void ce_tcam_set_rpm(ce_tcam *c, float rpm)
{
    int b, k;
    /* rusEFI: RpmCalculator::assignRpmValue */
    if (!(rpm > 0.0f)) {
        c->rpm = 0.0f;
        c->one_deg_us = 0.0f;          /* rusEFI: NAN */
    } else {
        c->rpm = rpm;
        c->one_deg_us = 1000000.0f * 60.0f / 360.0f / rpm;   /* getOneDegreeTimeUs */
    }
    /* the VVT decoders read Sensor Rpm for their too-many-teeth error count */
    for (b = 0; b < CE_TCAM_BANKS; b++)
        for (k = 0; k < CE_TCAM_CAMS; k++)
            c->vvt[b][k].rpm = c->rpm;
}

/* rusEFI: Timer::getElapsedUs: ticks as float, over the ticks per microsecond */
static float elapsed_us(const ce_tcam *c, p_u32 since, p_u32 now)
{
    return (float)(p_u32)(now - since) / c->ticks_per_us;
}

int ce_tcam_phase(const ce_tcam *c, p_u32 now, float *phase)
{
    /* rusEFI: getCurrentEnginePhaseI */
    if (!(c->one_deg_us > 0.0f) || !c->tooth_valid)
        return 0;
    *phase = c->tooth_phase + elapsed_us(c, c->tooth_time, now) / c->one_deg_us;
    return 1;
}

/* rusEFI: PrimaryTriggerDecoder::syncEnginePhase */
static float sync_engine_phase(ce_tcam *c, int divider, int remainder, float engine_cycle)
{
    float total = 0.0f;
    if (divider <= 1 || remainder >= divider)
        return 0.0f;                   /* rusEFI: efiAssert, returns false (0) */
    while (c->dec->sync_counter % divider != remainder) {
        /* we've detected the cam sensor within the wrong crank phase: increase the
           trigger event counter, that adjusts the state of the virtual crank trigger */
        c->dec->sync_counter++;        /* incrementShaftSynchronizationCounter */
        total += engine_cycle / (float)divider;
    }
    /* Allow injection/ignition to happen, we've now fully sync'd the crank */
    c->has_phase = P_TRUE;
    if (total > 0.0f) {
        c->phase_adjustment = (p_u16)ce_f2u(total);
        c->phase_resyncs++;
    }
    return total;
}

float ce_tcam_sync_phase(ce_tcam *c, int divider, int remainder)
{
    /* rusEFI: TriggerCentral::syncEnginePhaseAndReport */
    int old = c->dec->sync_counter, moved;
    float shift = sync_engine_phase(c, divider, remainder, c->cycle);
    /* rusEFI: totalShift != 0; the shift is a sum of positive steps */
    if (shift > 0.0f) {
        moved = c->dec->sync_counter - old;
        c->index_offset += moved * ce_tw_size(c->shape);   /* instantRpm.offsetIndices */
        c->last_shift = shift;          /* the engine moves expectedNextPhase by it */
        c->tooth_phase = ce_tw_wrap(c->tooth_phase - shift, c->cycle);
        /* a parity-changing shift: the next index 0 is not one engine cycle after the
           previous one, so that cycle-rpm sample must be dropped */
        if (moved % c->divider != 0)
            c->cycle_disturbed = P_TRUE;   /* rpmCalculator.onEnginePhaseResync */
    }
    return shift;
}

p_bool ce_tcam_take_disturbed(ce_tcam *c)
{
    p_bool r = c->cycle_disturbed;
    c->cycle_disturbed = P_FALSE;
    return r;
}

/* rusEFI: Engine::OnTriggerSynchronizationLost, the decoder part (the rpm part is the
   engine's: it sees sync_losses change) */
static void sync_lost(ce_tcam *c)
{
    int b, k;
    ce_tdec_reset(c->dec);             /* triggerState.resetState() */
    reset_primary_phase(c);
    for (b = 0; b < CE_TCAM_BANKS; b++)
        for (k = 0; k < CE_TCAM_CAMS; k++)
            reset_vvt(c, b, k);
    c->sync_losses++;
}

/* rusEFI: validateCamVvtCounters */
static void validate_cam_counters(ce_tcam *c)
{
    /* micro-optimized 'synchronizationCounter % 256' */
    int i = (int)((unsigned)c->dec->sync_counter & 0xFFu);
    if (i == 0) {
        c->cam_counter = 0u;
    } else if (i == 0xFE && c->cam_counter < 60u) {
        /* we expect at least 60 CAM/VVT events for each 256 trigger cycles */
        c->w_no_cam++;
    }
}

int ce_tcam_crank(ce_tcam *c, int signal, p_u32 now, p_u32 *index)
{
    ce_tdec *d = c->dec;
    p_bool was;
    p_u32 idx = 0u;
    int r, internal, length;
    p_u32 listener;

    /* rusEFI: decodeTriggerEvent: previousEventTimer.getElapsedSecondsAndReset() > 1
       (a timer never reset counts as long ago) calls the listener's
       OnTriggerSynchronizationLost, which resets the primary and cam decoders before
       this edge is decoded */
    if (!d->timer_started || now - d->last_event_time > d->ticks_per_s)
        sync_lost(c);
    was = d->synced;
    r = ce_tdec_event(d, c->shape, signal, now, &idx);
    /* rusEFI: onTriggerError() runs exactly when a synced decoder drops sync on this
       edge (wrong tooth count at a sync point, or too many teeth) */
    if (was && !d->synced) {
        ce_tcam_reset_phase(c);         /* On trigger error, we've lost full sync */
        c->trigger_errors++;
    }
    if (!r)
        return 0;

    /* rusEFI: handleShaftSignal: a crank-speed shape is extended to the 720 degree cycle
       by the synchronization counter */
    internal = d->sync_counter % c->divider;
    listener = idx + (p_u32)(internal * ce_tw_size(c->shape));
    length = ce_tw_length(c->shape);
    if (length <= 0 || listener >= (p_u32)length)
        listener = 0u;                  /* not reachable with a good shape */
    /* this tooth's angle from the sync point, then from TDC */
    c->tooth_phase = c->angles->a[listener];
    c->decoded_phase = ce_tw_wrap(c->tooth_phase - c->tdc, c->cycle);
    c->tooth_time = now;
    c->tooth_valid = P_TRUE;
    /* rusEFI: rpmShaftPositionCallback, if (HAVE_CAM_INPUT()) at index 0 */
    if (listener == 0u && c->cfg.present[0])
        validate_cam_counters(c);
    if (index)
        *index = listener;
    return 1;
}

/* rusEFI: adjustCrankPhase */
static float adjust_crank_phase(ce_tcam *c, int cam)
{
    float max_rpm = c->cfg.max_resolve_rpm;
    if (max_rpm > 0.0f && c->rpm > max_rpm)
        return 0.0f;                   /* the user stopped resolving phase above this rpm */
    /* Deviation: rusEFI asks the rotation state for the operation mode, which is the
       shape's for every shape it builds (lookupOperationMode feeds the generic wheels) */
    if (c->divider == 1)
        return 0.0f;                   /* no ambiguity */
    switch (c->cfg.mode[cam]) {
    case CE_VVT_MAP_V_TWIN:
    case CE_VVT_MITSUBISHI_4G63:
        return ce_tcam_sync_phase(c, c->divider, 1);
    case CE_VVT_SINGLE_TOOTH:
    case CE_VVT_NISSAN_VQ:
    case CE_VVT_BOSCH_QUICK_START:
    case CE_VVT_BMW_VANOS_RELUCTOR:
    case CE_VVT_MIATA_NB:
    case CE_VVT_TOYOTA_3TOOTH_UZ:
    case CE_VVT_TOYOTA_3_TOOTH:
    case CE_VVT_TOYOTA_4_1:
    case CE_VVT_FORD_COYOTE:
    case CE_VVT_DEV:
    case CE_VVT_FORD_ST170:
    case CE_VVT_BARRA_3_PLUS_1:
    case CE_VVT_NISSAN_MR:
    case CE_VVT_NISSAN_VK56DE:
    case CE_VVT_HR12DDR_IN:
    case CE_VVT_MAZDA_SKYACTIV:
    case CE_VVT_MAZDA_L:
    case CE_VVT_MITSUBISHI_4G69:
    case CE_VVT_MITSUBISHI_3A92:
    case CE_VVT_MITSUBISHI_6G72:
    case CE_VVT_CHRYSLER_PHASER_V8:
    case CE_VVT_CHRYSLER_PHASER_V6:
    case CE_VVT_HONDA_K_EXHAUST:
    case CE_VVT_HONDA_CBR_600:
    case CE_VVT_SUBARU_7TOOTH:
    case CE_VVT_MITSUBISHI_6G75:
        return ce_tcam_sync_phase(c, c->divider, 0);
    case CE_VVT_CUSTOM_25:
    case CE_VVT_CUSTOM_26:
        return 0.0f;                   /* customAdjustCustom: a board hook, default 0 */
    case CE_VVT_HONDA_K_INTAKE:
        /* with 4 evenly spaced tooth we cannot use this wheel for engine sync */
        c->w_honda_k++;                /* rusEFI: criticalError */
        return 0.0f;
    default:                           /* CUSTOM_1..5, INACTIVE: do nothing */
        return 0.0f;
    }
}

/* rusEFI: wrapVvt: into [-period/2, period/2) */
static float wrap_vvt(float pos, int period)
{
    float half = (float)(period / 2);
    while (pos < -half)
        pos += (float)period;
    while (pos >= half)
        pos -= (float)period;
    return pos;
}

/* rusEFI: skipToothSpecialShape: 1 if the tooth is to be ignored */
static p_bool skip_tooth(const ce_tcam *c, int mode, float pos)
{
    if (mode == CE_VVT_TOYOTA_3_TOOTH) {
        int from = c->cfg.pos_2jz - c->cfg.prec_2jz;
        int to = c->cfg.pos_2jz + c->cfg.prec_2jz;
        /* we do not know if we are in sync or out of sync, so look for both */
        if ((pos < (float)from || pos > (float)to) &&
            (pos < (float)(from + 360) || pos > (float)(to + 360)))
            return P_TRUE;
    }
    return P_FALSE;
}

void ce_tcam_cam_edge(ce_tcam *c, int input, p_bool rise, p_u32 now)
{
    /* rusEFI: hwHandleVvtCamSignal(bool) */
    int cam;
    p_bool inv;
    if (input < 0 || input >= CE_TCAM_INPUTS)
        return;
    cam = input % CE_TCAM_CAMS;
    inv = c->cfg.invert[cam];
    ce_tcam_cam(c, input, ((rise ? 1 : 0) ^ (inv ? 1 : 0)) ? CE_TV_RISE : CE_TV_FALL, now);
}

void ce_tcam_cam(ce_tcam *c, int index, int front, p_u32 now)
{
    /* rusEFI: handleVvtCamSignal (hwHandleVvtCamSignal(TriggerValue)'s checks are the
       engine's: no input before the main loop runs, none during self-stimulation) */
    int bank, cam, mode;
    p_bool real, only_rise, important;
    ce_tdec *v;
    const ce_tw *s;
    float phase, pos, vvt;

    if (index < 0 || index >= CE_TCAM_INPUTS)
        return;
    c->level[index] = front == CE_TV_RISE;
    bank = index / CE_TCAM_CAMS;       /* BANK_BY_INDEX */
    cam = index % CE_TCAM_CAMS;        /* CAM_BY_INDEX */
    if (front == CE_TV_RISE)
        c->rise[index]++;
    else
        c->fall[index]++;
    mode = c->cfg.mode[cam];
    if (mode == CE_VVT_INACTIVE)
        c->w_no_mode++;                /* "VVT: event on %d but no mode" */

    s = &c->vvt_shape[cam];
    real = ce_tcam_real_decoder(mode);
    /* Non real decoders only use the rising edge */
    only_rise = !real || s->only_rising;
    important = !only_rise || front == CE_TV_RISE;
    /* rusEFI: logVvtFront (engine sniffer, tooth logger): not translated */
    if (!important)
        return;

    v = &c->vvt[bank][cam];
    /* The cam decoder doesn't need the crank, so feed it every edge, also while the
       crank is unsynchronized: if it missed edges it would lose its own sync, or find a
       false sync point and give the crank the wrong phase. */
    if (real) {
        (void)ce_tdec_event(v, s, front == CE_TV_RISE ? CE_EV_PRIMARY_RISE : CE_EV_PRIMARY_FALL,
                            now, 0);
        /* rusEFI: (uint32_t)NT2US(toothDurations[0]): integer ticks / ticks per us */
        c->vvt_tooth_us[bank][cam] = v->tooth[0] /
            (p_u32)(v->ticks_per_s / 1000000UL ? v->ticks_per_s / 1000000UL : 1UL);
    }

    /* Everything from here on compares the cam against crank position */
    if (!c->dec->synced)
        return;
    c->cam_counter++;                  /* here we count all cams together */
    if (!ce_tcam_phase(c, now, &phase))
        return;                        /* crank sync but no rpm yet */
    /* convert trigger cycle angle into engine cycle angle; negative is expected */
    pos = phase - c->tdc;
    c->vvt_event_pos[bank][cam] = pos;
    c->vvt_cur_pos = pos;
    if (real && v->index != 0u)
        return;                        /* this is not the sync tooth */

    vvt = c->cfg.offset[bank * CE_TCAM_CAMS + cam] - pos;
    c->vvt_tooth_pos[index] = vvt;
    if (skip_tooth(c, mode, pos))
        return;
    if (mode == CE_VVT_HONDA_K_INTAKE)
        vvt = wrap_vvt(vvt, 180);      /* four teeth: wrap each to 720 / 4 */

    /* Only do engine sync using one cam, other cams just provide VVT position */
    if (index == c->cfg.sync_cam) {
        /* rusEFI (EFI_PROD_CODE): criticalError if the sync input has no pin; the
           engine's check (ce_cfg_check) */
        float crank_offset = adjust_crank_phase(c, cam);
        /* vvt was calculated against the wrong crank zero: adjust it as well */
        vvt -= crank_offset;
        vvt = wrap_vvt(vvt, 720);
        if (ce_fabs(phase) < 7.0f) {
            /* we prefer not to have VVT sync right at trigger sync so that we do not have
               a phase detection error if things happen a bit in wrong order (belt flex) */
            c->w_sync_close++;
        }
    } else {
        vvt = wrap_vvt(vvt, 720);
    }

    /* Only record VVT position if we have full engine sync - may be bogus before */
    if (c->has_phase) {
        c->vvt_pos[bank][cam] = vvt;
        c->vvt_pos_time[bank][cam] = now;
        c->vvt_pos_set[bank][cam] = P_TRUE;
    } else {
        c->vvt_pos[bank][cam] = 0.0f;
        c->vvt_pos_set[bank][cam] = P_FALSE;   /* vvtPositionUpdateTimer.init() */
    }
}

/* rusEFI: TriggerCentral::isMapCamSync. The currentPhase is the decoded crank phase, deg
   from TDC; the two halves of the 720 degree cycle are compared, so it is taken mod 360 */
static p_bool map_cam_sync(ce_tcam *c, float instant_map)
{
    float tooth360 = c->decoded_phase;
    p_bool result = P_FALSE;

    while (tooth360 >= 360.0f)
        tooth360 -= 360.0f;
    if (c->map_prev_angle < c->cfg.map_angle && tooth360 > c->cfg.map_angle) {
        /* we are somewhere close to 'mapCamDetectionAnglePosition' */
        float diff = instant_map - c->map_prev_value;   /* against the last time here */
        c->map_prev_value = instant_map;
        if (diff > c->cfg.map_threshold) {
            c->map_syncs++;
            c->map_cycle_count = c->dec->sync_counter - c->map_change_at;
            c->map_change_at = c->dec->sync_counter;
            result = P_TRUE;
        }
        c->map_at_point = instant_map;
        c->map_at_diff = diff;
    }
    c->map_prev_angle = tooth360;
    return result;
}

int ce_tcam_map(ce_tcam *c, float instant_map, float rpm, p_u32 now)
{
    /* rusEFI: decodeMapCam (the TEMP_V_TWIN debug code is left out) */
    c->map_decoding = c->cfg.mode[0] == CE_VVT_MAP_V_TWIN && rpm < c->cfg.cranking_rpm;
    if (!c->map_decoding || !c->tooth_valid)
        return 0;
    if (!map_cam_sync(c, instant_map))
        return 0;
    ce_tcam_cam(c, 0, CE_TV_RISE, now);
    ce_tcam_cam(c, 0, CE_TV_FALL, now);
    return 1;
}

p_bool ce_tcam_phase_synced(const ce_tcam *c)
{
    return c->has_phase;
}

p_bool ce_tcam_expect_phase(const ce_tcam *c)
{
    return c->expect_disamb;
}

float ce_tcam_vvt(const ce_tcam *c, int bank, int cam)
{
    if (bank < 0 || bank >= CE_TCAM_BANKS || cam < 0 || cam >= CE_TCAM_CAMS)
        return 0.0f;                   /* Deviation: rusEFI returns NaN */
    return c->vvt_pos[bank][cam];
}

p_bool ce_tcam_vvt_fresh(const ce_tcam *c, int bank, int cam, p_u32 now)
{
    /* rusEFI: !vvtPositionUpdateTimer.hasElapsedSec(1): elapsed ticks > 1 s */
    if (bank < 0 || bank >= CE_TCAM_BANKS || cam < 0 || cam >= CE_TCAM_CAMS)
        return P_FALSE;
    if (!c->vvt_pos_set[bank][cam])
        return P_FALSE;
    return !(now - c->vvt_pos_time[bank][cam] > c->dec->ticks_per_s);
}

/* ---------------------------------------------------------------- the tune */

void ce_tcam_cfg_tune(ce_tcam_cfg *k, const ce_cfg *t)
{
    memset(k, 0, sizeof(*k));
    k->board_inputs = CE_BOARD_CAM_INPUTS;
    k->mode[0] = t->vvt_cam_mode1;
    k->mode[1] = t->vvt_cam_mode2;
    k->offset[0] = (float)t->vvt_cam_off1 * 0.1f;
    k->offset[1] = (float)t->vvt_cam_off2 * 0.1f;
    k->offset[2] = (float)t->vvt_cam_off3 * 0.1f;
    k->offset[3] = (float)t->vvt_cam_off4 * 0.1f;
    k->sync_cam = t->vvt_cam_sync;
    k->invert[0] = (t->vvt_cam_inv & 1u) != 0u;
    k->invert[1] = (t->vvt_cam_inv & 2u) != 0u;
    k->present[0] = t->vvt_cam_in1 != 0u;
    k->present[1] = t->vvt_cam_in2 != 0u;
    k->present[2] = t->vvt_cam_in3 != 0u;
    k->present[3] = t->vvt_cam_in4 != 0u;
    k->max_resolve_rpm = (float)t->vvt_cam_maxrpm;
    k->pos_2jz = t->vvt_cam_2jz_pos;
    k->prec_2jz = t->vvt_cam_2jz_prec;
    k->gap_override = t->vvt_cam_gap_on != 0u;
    k->gap_len = t->vvt_cam_gap_n;
    k->gap_from[0] = (float)t->vvt_cam_gfrom1 * 0.001f;
    k->gap_from[1] = (float)t->vvt_cam_gfrom2 * 0.001f;
    k->gap_from[2] = (float)t->vvt_cam_gfrom3 * 0.001f;
    k->gap_from[3] = (float)t->vvt_cam_gfrom4 * 0.001f;
    k->gap_to[0] = (float)t->vvt_cam_gto1 * 0.001f;
    k->gap_to[1] = (float)t->vvt_cam_gto2 * 0.001f;
    k->gap_to[2] = (float)t->vvt_cam_gto3 * 0.001f;
    k->gap_to[3] = (float)t->vvt_cam_gto4 * 0.001f;
    /* the MAP cam's settings (mapCamDetectionAnglePosition, mapSyncThreshold) are not
       in the tune yet: rusEFI's defaults (0, 0). cranking.rpm is the tune's. */
    k->map_angle = 0.0f;
    k->map_threshold = 0.0f;
    k->cranking_rpm = (float)t->crank_rpm;
}

/* a mode cefi can run: a cam shape rusEFI builds without a board hook */
static p_bool mode_ok(int m)
{
    if (m < 0 || m >= CE_VVT_COUNT)
        return P_FALSE;
    switch (m) {
    case CE_VVT_MAP_V_TWIN:            /* ce_tcam_map decodes it, but the tune has no
                                          mapCamDetectionAnglePosition yet (tune page 2),
                                          so the tune cannot select it */
    case CE_VVT_CUSTOM_25:             /* board hooks */
    case CE_VVT_CUSTOM_26:
    case CE_VVT_CUSTOM_1:
    case CE_VVT_CUSTOM_2:
    case CE_VVT_CUSTOM_3:
    case CE_VVT_CUSTOM_4:
    case CE_VVT_CUSTOM_5:
        return P_FALSE;
    default:
        return P_TRUE;
    }
}

const char *ce_tcam_check(const ce_cfg *t)
{
    ce_tcam_cfg k;
    int i;
    p_bool any = P_FALSE;

    if (t->vvt_cam_sync > 3u || t->vvt_cam_inv > 3u || t->vvt_cam_gap_on > 1u ||
        t->vvt_cam_in1 > 1u || t->vvt_cam_in2 > 1u || t->vvt_cam_in3 > 1u || t->vvt_cam_in4 > 1u)
        return "a list setting has an invalid value";
    if (!mode_ok(t->vvt_cam_mode1) || !mode_ok(t->vvt_cam_mode2))
        return "VVT cam mode not supported";
    ce_tcam_cfg_tune(&k, t);
    for (i = 0; i < CE_TCAM_INPUTS; i++)
        any = any || k.present[i];
    /* rusEFI: handleVvtCamSignal, criticalError "Selected engine sync input not
       configured" (production builds, at the first cam edge) */
    if (any && !k.present[k.sync_cam])
        return "the engine sync cam input is not connected";
    /* rusEFI: validateTriggerInputs */
    if (!k.present[0] && k.present[2])
        return "bank 2 cam input needs the bank 1 one";
    /* rusEFI: adjustCrankPhase, criticalError for Honda K intake (4 even teeth) */
    if (any && k.mode[k.sync_cam % CE_TCAM_CAMS] == CE_VVT_HONDA_K_INTAKE)
        return "Honda K intake cam cannot sync the engine";
    if (k.gap_override) {
        if (k.gap_len < 1)
            return "VVT gap override needs 1-4 gaps";
        for (i = 0; i < k.gap_len; i++)
            if (k.gap_from[i] > k.gap_to[i])
                return "VVT gap override: from above to";
    }
    return 0;
}
