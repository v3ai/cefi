/* ce_tcam.h - the cam side of the trigger: engine phase (720 degree) sync from a cam
 * input, and VVT cam position decoding (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_central.{h,cpp}
 * (handleVvtCamSignal, hwHandleVvtCamSignal, adjustCrankPhase, syncEnginePhaseAndReport,
 * wrapVvt, skipToothSpecialShape, vvtWithRealDecoder, validateCamVvtCounters,
 * getCurrentEnginePhase, getCrankDivider, applyShapesConfiguration's cam part,
 * applyCamGapOverride, getVVTPosition, isVvtPositionFresh, the phase part of
 * handleShaftSignal), trigger_decoder.{h,cpp} (PrimaryTriggerDecoder: syncEnginePhase,
 * resetHasFullSync, setNeedsDisambiguation, onTriggerError; VvtTriggerDecoder),
 * controllers/algo/rusefi_enums.h (vvt_mode_e), controllers/algo/engine.cpp
 * (getVvtTriggerType, Engine::OnTriggerSynchronizationLost) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * How it fits: the engine owns the primary (crank) shape, its decoder and its event
 * angles (ce_tw, ce_tdec, ce_tw_angles, as the ce_tws_init / ce_tdec_find_sync /
 * ce_tw_prepare_angles calls build them). ce_tcam_init() is told about them and builds
 * the VVT shapes and decoders. Then:
 *
 *   every primary edge the engine accepts (after its own inversion, useful-edge and
 *   noise checks) goes through ce_tcam_crank() INSTEAD of ce_tdec_event(): it decodes
 *   it, keeps the phase bookkeeping, and returns the event index in the 720 degree
 *   engine cycle (rusEFI's triggerIndexForListeners);
 *   ce_tcam_phase_synced() says whether that index is known modulo 720 (full sync:
 *   sequential, coil on plug) or only modulo 360 (half sync: wasted spark, batch);
 *   every cam edge goes to ce_tcam_cam_edge();
 *   the engine's rpm goes to ce_tcam_set_rpm() whenever it changes.
 *
 * Time is the primary decoder's p_u32 ticks (ticks_per_s), as in ce_tdec.
 *
 * Not translated (see ce_tcam.c for the details): the engine sniffer and tooth logger,
 * the TunerStudio output channels (here plain struct fields), warning() (here counters,
 * one per warning code), the board hooks
 * (boardIsSpecialVvtDecoder, customAdjustCustom, getCustomVvtTriggerType,
 * skipToothSpecialShape overrides: all defaults on rusEFI's own boards).
 */
#ifndef CE_TCAM_H
#define CE_TCAM_H

#include "ce_tw.h"
#include "ce_tdec.h"

P_BEGIN_DECLS

struct ce_cfg;

/* rusEFI's BANKS_COUNT and CAMS_PER_BANK (2 and 2 on its main boards and in its unit
   tests): cam input index = bank * CE_TCAM_CAMS + cam */
#define CE_TCAM_BANKS  2
#define CE_TCAM_CAMS   2
#define CE_TCAM_INPUTS (CE_TCAM_BANKS * CE_TCAM_CAMS)
#define CE_TCAM_GAPS   4        /* VVT_TRACKING_LENGTH */

/* vvt_mode_e (rusefi_enums.h), same numbers */
#define CE_VVT_INACTIVE           0
#define CE_VVT_SINGLE_TOOTH       1
#define CE_VVT_TOYOTA_3_TOOTH     2
#define CE_VVT_MIATA_NB           3
#define CE_VVT_MITSUBISHI_4G69    4
#define CE_VVT_BOSCH_QUICK_START  5
#define CE_VVT_TOYOTA_4_1         6
#define CE_VVT_FORD_ST170         7
#define CE_VVT_BARRA_3_PLUS_1     8
#define CE_VVT_NISSAN_VQ          9
#define CE_VVT_HONDA_K_INTAKE     10
#define CE_VVT_NISSAN_MR          11
#define CE_VVT_MITSUBISHI_3A92    12
#define CE_VVT_MAP_V_TWIN         13
#define CE_VVT_CHRYSLER_PHASER_V8 14
#define CE_VVT_MAZDA_SKYACTIV     15
#define CE_VVT_HONDA_K_EXHAUST    16
#define CE_VVT_BMW_VANOS_RELUCTOR 17
#define CE_VVT_MITSUBISHI_4G63    18
#define CE_VVT_FORD_COYOTE        19
#define CE_VVT_MITSUBISHI_6G72    20
#define CE_VVT_HONDA_CBR_600      21
#define CE_VVT_MAZDA_L            22
#define CE_VVT_DEV                23
#define CE_VVT_HR12DDR_IN         24
#define CE_VVT_CUSTOM_25          25
#define CE_VVT_CUSTOM_26          26
#define CE_VVT_TOYOTA_3TOOTH_UZ   27
#define CE_VVT_SUBARU_7TOOTH      28
#define CE_VVT_CUSTOM_1           29
#define CE_VVT_CUSTOM_2           30
#define CE_VVT_MITSUBISHI_6G75    31
#define CE_VVT_CUSTOM_3           32
#define CE_VVT_CUSTOM_4           33
#define CE_VVT_CUSTOM_5           34
#define CE_VVT_NISSAN_VK56DE      35
#define CE_VVT_CHRYSLER_PHASER_V6 36
#define CE_VVT_COUNT              37

/* How many cam inputs the board wires (input 1 is the board's cam channel, inputs 2-4 need
   PIN_CAM2..4 of their own). The build sets it from the board (build.sh passes
   -DCE_BOARD_CAM_INPUTS=n); a board that wires only the cam channel gets 1. A tune that
   needs a cam input the board does not have is refused (ce_trigrf_check). */
#ifndef CE_BOARD_CAM_INPUTS
#define CE_BOARD_CAM_INPUTS 1
#endif

/* The settings rusEFI reads from engineConfiguration for the cam side. */
typedef struct ce_tcam_cfg {
    int board_inputs;                  /* cefi: cam inputs the board has (1..4); 0 = all four
                                          (the library's own default, host tests) */
    int mode[CE_TCAM_CAMS];            /* vvtMode, per cam position (both banks) */
    float offset[CE_TCAM_INPUTS];      /* vvtOffsets, degrees, per input */
    int sync_cam;                      /* engineSyncCam: the input that syncs the engine */
    p_bool invert[CE_TCAM_CAMS];       /* invertCamVVTSignal, invertExhaustCamVVTSignal */
    p_bool present[CE_TCAM_INPUTS];    /* camInputs[i] is assigned to a pin */
    float max_resolve_rpm;             /* maxCamPhaseResolveRpm, 0 = always resolve */
    int pos_2jz, prec_2jz;             /* camDecoder2jzPosition, camDecoder2jzPrecision */
    p_bool gap_override;               /* overrideVvtTriggerGaps (first cam only) */
    int gap_len;                       /* gapVvtTrackingLengthOverride */
    float gap_from[CE_TCAM_GAPS], gap_to[CE_TCAM_GAPS];   /* triggerVVTGapOverride* */
    /* VVT_MAP_V_TWIN (cam phase from the MAP signal, ce_tcam_map) */
    float map_angle;                   /* mapCamDetectionAnglePosition, deg (0..360) */
    float map_threshold;               /* mapSyncThreshold, kPa */
    float cranking_rpm;                /* cranking.rpm: the MAP cam decodes below it only */
} ce_tcam_cfg;

typedef struct ce_tcam {
    ce_tcam_cfg cfg;
    /* the primary trigger, owned by the engine */
    const ce_tw *shape;                /* triggerShape */
    ce_tdec *dec;                      /* triggerState: its sync_counter is the phase */
    const ce_tw_angles *angles;        /* triggerFormDetails */
    float tdc;                         /* tdcPosition(): shape tdc + global offset, deg */
    float cycle;                       /* engine cycle, deg */
    int divider;                       /* getCrankDivider(shape mode) */
    float ticks_per_us;

    /* PrimaryTriggerDecoder's phase state */
    p_bool needs_disamb;               /* m_needsDisambiguation */
    p_bool expect_disamb;              /* m_expectDisambiguation */
    p_bool has_phase;                  /* m_hasSynchronizedPhase */
    p_u16 phase_adjustment;            /* m_phaseAdjustment, deg */
    p_u32 phase_resyncs;               /* phaseResyncCounter */

    /* the last decoded primary tooth (handleShaftSignal) */
    p_bool tooth_valid;
    float tooth_phase;                 /* m_lastToothPhaseFromSyncPoint, deg */
    p_u32 tooth_time;                  /* m_lastToothTimer */
    float decoded_phase;               /* currentEngineDecodedPhase, deg from TDC */
    float rpm;                         /* Sensor Rpm, as the engine last set it */
    float one_deg_us;                  /* rpmCalculator.oneDegreeUs; 0 = unknown (NaN) */

    /* for the engine, after a phase shift or a primary error (it owns these in rusEFI:
       instantRpm.offsetIndices, expectedNextPhase, rpmCalculator.onEnginePhaseResync,
       onTriggerError's instant rpm reset, OnTriggerSynchronizationLost's rpm stop) */
    float last_shift;                  /* totalShift of the last phase move, deg */
    int index_offset;                  /* sum of indexOffset since the engine last took it */
    p_bool cycle_disturbed;            /* a shift changed the crank parity */
    p_u32 trigger_errors;              /* PrimaryTriggerDecoder::onTriggerError calls */
    p_u32 sync_losses;                 /* OnTriggerSynchronizationLost calls (1 s stall) */

    /* the cams */
    ce_tw vvt_shape[CE_TCAM_CAMS];     /* vvtShape */
    ce_tdec vvt[CE_TCAM_BANKS][CE_TCAM_CAMS];   /* vvtState */
    float vvt_pos[CE_TCAM_BANKS][CE_TCAM_CAMS]; /* vvtPosition, deg */
    p_bool vvt_pos_set[CE_TCAM_BANKS][CE_TCAM_CAMS];
    p_u32 vvt_pos_time[CE_TCAM_BANKS][CE_TCAM_CAMS];   /* vvtPositionUpdateTimer */
    float vvt_event_pos[CE_TCAM_BANKS][CE_TCAM_CAMS];  /* currentVVTEventPosition */
    float vvt_cur_pos;                 /* triggerState.vvtCurrentPosition */
    float vvt_tooth_pos[CE_TCAM_INPUTS];  /* triggerState.vvtToothPosition */
    p_u32 vvt_tooth_us[CE_TCAM_BANKS][CE_TCAM_CAMS];   /* vvtToothDurations0 */
    p_u32 rise[CE_TCAM_INPUTS];        /* vvtEventRiseCounter */
    p_u32 fall[CE_TCAM_INPUTS];        /* vvtEventFallCounter */
    p_bool level[CE_TCAM_INPUTS];      /* outputChannels.vvtChannel1..4 */
    p_u32 cam_counter;                 /* vvtCamCounter */

    /* VVT_MAP_V_TWIN: TriggerCentral::mapVvt_*, mapCamPrev* */
    float map_prev_angle;              /* mapCamPrevToothAngle, deg */
    float map_prev_value;              /* mapCamPrevCycleValue, kPa */
    float map_at_point;                /* mapVvt_MAP_AT_SPECIAL_POINT */
    float map_at_diff;                 /* mapVvt_MAP_AT_DIFF */
    int map_cycle_count;               /* mapVvt_MAP_AT_CYCLE_COUNT */
    p_u32 map_syncs;                   /* mapVvt_sync_counter */
    int map_change_at;                 /* prevChangeAtCycle */
    p_bool map_decoding;               /* isDecodingMapCam */

    /* rusEFI warning() calls, by code */
    p_u32 w_no_cam;        /* OBD_Camshaft_Position_Sensor_Circuit_Range_Performance */
    p_u32 w_sync_close;    /* CUSTOM_VVT_SYNC_POSITION: cam sync within 7 deg of crank sync */
    p_u32 w_no_mode;       /* CUSTOM_VVT_MODE_NOT_SELECTED: cam edge, no vvt mode */
    p_u32 w_honda_k;       /* criticalError: Honda K intake used for engine sync */
    p_bool shape_error;    /* a VVT shape could not be built or synced */
} ce_tcam;

/* the settings from the tune (ce_cfg.h vvt_cam_*) */
void ce_tcam_cfg_tune(ce_tcam_cfg *k, const struct ce_cfg *t);
/* the tune's cam settings: 0 if usable, else a short reason (ce_cfg_check calls it) */
const char *ce_tcam_check(const struct ce_cfg *t);

/* the trigger type of a vvt mode (getVvtTriggerType), -1 for the modes rusEFI leaves to a
   board hook (VVT_CUSTOM_25, VVT_CUSTOM_26: rusEFI's default raises a critical error) */
int ce_tcam_vvt_type(int vvt_mode);
/* vvtWithRealDecoder: the mode decodes its own shape (else: every rising edge counts) */
p_bool ce_tcam_real_decoder(int vvt_mode);
/* getCrankDivider: trigger cycles per engine cycle, times 2 for 360 degree shapes */
int ce_tcam_crank_divider(int operation_mode);

/* applyShapesConfiguration, the cam part, and a reset of everything here. shape must
   have its sync point found and angles prepared; tdc is the shape's tdc_position plus
   the user's trigger angle offset (rusEFI tdcPosition()). Sets c->shape_error if a VVT
   shape is unusable. */
void ce_tcam_init(ce_tcam *c, const ce_tcam_cfg *cfg, const ce_tw *shape, ce_tdec *dec,
    const ce_tw_angles *angles, float tdc);

/* The primary decoder step: replaces ce_tdec_event(dec, shape, signal, now, ...).
   signal is CE_EV_*. Returns 1 when the crank position is known, with *index the event
   index in the engine cycle, 0..ce_tw_length(shape)-1 (rusEFI's triggerIndexForListeners;
   0 is the sync point); 0 otherwise. Also does Engine::OnTriggerSynchronizationLost
   (1 s without edges: primary and cam decoders reset, c->sync_losses++), the phase
   reset of PrimaryTriggerDecoder::onTriggerError (c->trigger_errors++), and
   validateCamVvtCounters at index 0. */
int ce_tcam_crank(ce_tcam *c, int signal, p_u32 now, p_u32 *index);

/* hwHandleVvtCamSignal(bool): a cam edge, `rise` = the pin went high; inverted by the
   input's invert setting first */
void ce_tcam_cam_edge(ce_tcam *c, int input, p_bool rise, p_u32 now);
/* handleVvtCamSignal: the same after inversion, front CE_TV_RISE / CE_TV_FALL */
void ce_tcam_cam(ce_tcam *c, int input, int front, p_u32 now);

/* TriggerCentral::decodeMapCam: the engine phase from the MAP signal (VVT_MAP_V_TWIN on
   cam 1, no cam sensor): call after every decoded crank tooth (ce_tcam_crank returned 1)
   with the instant (unfiltered) MAP in kPa; `rpm` is the engine speed. While the engine
   is cranking (rpm below cfg.cranking_rpm), a rise in MAP of more than cfg.map_threshold
   between two passes of cfg.map_angle (mod 360) is a cam event: a rise and a fall on cam
   input 0, which gives the phase as any cam does. Returns 1 if it did. */
int ce_tcam_map(ce_tcam *c, float instant_map, float rpm, p_u32 now);

/* the engine speed (RpmCalculator::assignRpmValue): rpm <= 0 means unknown */
void ce_tcam_set_rpm(ce_tcam *c, float rpm);

/* hasSynchronizedPhase: the engine cycle index is known modulo 720 */
p_bool ce_tcam_phase_synced(const ce_tcam *c);
/* expectDisambiguation: phase is known, or a cam input will tell it */
p_bool ce_tcam_expect_phase(const ce_tcam *c);
/* getVVTPosition, degrees (0 until full sync; rusEFI gives NaN for a bad index, here 0) */
float ce_tcam_vvt(const ce_tcam *c, int bank, int cam);
/* isVvtPositionFresh: updated within the last second */
p_bool ce_tcam_vvt_fresh(const ce_tcam *c, int bank, int cam, p_u32 now);
/* getCurrentEnginePhase: degrees from the primary sync point at `now`; 0 if the speed
   is unknown (rusEFI: unexpected) */
int ce_tcam_phase(const ce_tcam *c, p_u32 now, float *phase);
/* syncEnginePhaseAndReport: make sync_counter % divider == remainder; full sync from
   now on. Returns the shift, degrees. */
float ce_tcam_sync_phase(ce_tcam *c, int divider, int remainder);
/* resetHasFullSync / onTriggerError's phase part */
void ce_tcam_reset_phase(ce_tcam *c);
/* rpmCalculator.consumeCyclePeriodDisturbed: 1 once after a parity-changing shift */
p_bool ce_tcam_take_disturbed(ce_tcam *c);

P_END_DECLS

#endif /* CE_TCAM_H */
