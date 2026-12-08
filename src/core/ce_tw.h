/* ce_tw.h - a trigger waveform: the edges of the crank and cam signals over one cycle
 * (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_structure.{h,cpp}
 * and firmware/controllers/core/state_sequence.{h,cpp} at 4185dc5, (C) rusEFI
 * contributors, GPL v3. The class becomes a struct and functions taking it; float
 * stays float. The edge channel of each event is always recorded (rusEFI keeps it in
 * unit-test builds only and reads "primary" in firmware; see ce_tw_wheel()).
 *
 * A shape is built by an init function (the ce_tw_shapes files, from rusEFI's decoders folder):
 * ce_tw_initialize() with the operation mode and sync edge, then ce_tw_add_*() for
 * every edge in ascending angle order, and the sync gaps. Angles in the add functions
 * are degrees; the waveform keeps them as fractions of the cycle (0..1].
 */
#ifndef CE_TW_H
#define CE_TW_H

#include "port.h"

P_BEGIN_DECLS

/* rusEFI's limits (state_sequence.h, rusefi_config GAP_TRACKING_LENGTH) */
#define CE_TW_MAX_PHASE     280
#define CE_TW_WHEELS        2
#define CE_TW_GAPS          18

/* TriggerValue */
#define CE_TV_FALL 0
#define CE_TV_RISE 1
/* TriggerWheel */
#define CE_TW_PRIMARY   0
#define CE_TW_SECONDARY 1

/* operation_mode_e (rusefi_enums.h), same numbers */
#define CE_OM_NONE        0
#define CE_OM_CRANK       1    /* FOUR_STROKE_CRANK_SENSOR: one turn of the crank */
#define CE_OM_CAM         2    /* FOUR_STROKE_CAM_SENSOR: the whole 720 degree cycle */
#define CE_OM_TWO_STROKE  3
#define CE_OM_SYM_CRANK   4    /* FOUR_STROKE_SYMMETRICAL_CRANK_SENSOR: pattern twice per turn */
#define CE_OM_THREE_TIMES 5
#define CE_OM_TWELVE_TIMES 6
#define CE_OM_SIX_TIMES   7
#define CE_OM_FIVE_TIMES  8

/* SyncEdge (sync_edge.h) */
#define CE_SE_RISE      0      /* sync on rising edges, rise and fall for phase */
#define CE_SE_FALL      1
#define CE_SE_RISE_ONLY 2      /* ignore falling edges altogether */
#define CE_SE_BOTH      3

/* angles, as rusEFI */
#define CE_TW_CYCLE 720.0f

typedef struct ce_tw {
    p_bool sync_needed;            /* isSynchronizationNeeded */
    p_bool second_wheel_cam;       /* isSecondWheelCam */
    int gap_len;                   /* gapTrackingLength */
    p_bool without_tdc;            /* shapeWithoutTdc */
    p_bool need_second;            /* needSecondTriggerInput */
    p_bool def_error;              /* shapeDefinitionError */
    int version;
    float ratio_from[CE_TW_GAPS];  /* synchronizationRatioFrom; see ratio_set */
    float ratio_to[CE_TW_GAPS];
    p_bool ratio_set[CE_TW_GAPS];  /* 0 where rusEFI has NaN in ratio_from: gap not checked */
    int sync_ratio_avg;            /* syncRatioAvg */
    float tdc_position;            /* tdcPosition, degrees */
    p_bool only_primary_for_sync;  /* useOnlyPrimaryForSync */
    int sync_edge;                 /* CE_SE_* */
    p_bool only_rising;            /* useOnlyRisingEdges */
    unsigned expected[CE_TW_WHEELS];        /* expectedEventCount */
    p_u8 sig_wheel[CE_TW_MAX_PHASE];        /* triggerSignalIndeces */
    p_u8 sig_state[CE_TW_MAX_PHASE];        /* triggerSignalStates */
    p_bool known_mode;                      /* knownOperationMode */
    /* the state sequence (MultiChannelStateSequenceWithData) */
    int phase_count;
    int wave_count;
    float switch_time[CE_TW_MAX_PHASE];     /* fraction of the cycle, ascending */
    p_u8 wave[CE_TW_MAX_PHASE];             /* bit per wheel: its level after the event */
    p_bool is_rise[CE_TW_MAX_PHASE];
    int sync_index;                         /* triggerShapeSynchPointIndex */
    float prev_angle;
    int mode;                               /* CE_OM_* */
} ce_tw;

/* TriggerFormDetails: the angle of every event of the engine cycle from the sync point */
typedef struct ce_tw_angles {
    float a[2 * CE_TW_MAX_PHASE];
} ce_tw_angles;

/* TriggerWaveform() + initialize(OM_NONE, Rise) */
void ce_tw_reset(ce_tw *s);
void ce_tw_initialize(ce_tw *s, int mode, int sync_edge);

int   ce_tw_size(const ce_tw *s);           /* getSize: events in the shape */
int   ce_tw_length(const ce_tw *s);         /* getLength: events in an engine cycle */
float ce_tw_cycle_duration(const ce_tw *s); /* getCycleDuration, degrees */
float ce_tw_angle(const ce_tw *s, int index);         /* getAngle */
float ce_tw_switch_angle(const ce_tw *s, int index);  /* getSwitchAngle */
p_bool ce_tw_needs_disambiguation(const ce_tw *s);
int   ce_tw_wheel(const ce_tw *s, int index);         /* getWheel */
unsigned ce_tw_expected(const ce_tw *s, int wheel);   /* getExpectedEventCount */
void  ce_tw_calc_expected(ce_tw *s);                  /* calculateExpectedEventCounts */
int   ce_tw_channel_state(const ce_tw *s, int wheel, int phase);

/* edges: angle as a fraction of the cycle (addEvent), or degrees in the given frame */
void ce_tw_add(ce_tw *s, float fraction, int state, int wheel);
void ce_tw_add720(ce_tw *s, float angle, int state, int wheel);
void ce_tw_add360(ce_tw *s, float angle, int state, int wheel);
void ce_tw_add_angle(ce_tw *s, float angle, int state, int wheel);   /* addEventAngle */
void ce_tw_add_clamped(ce_tw *s, float angle, int state, int wheel, float left, float right);
void ce_tw_tooth_rise_fall(ce_tw *s, float angle, float width, int wheel);
void ce_tw_tooth_fall_rise(ce_tw *s, float angle, float width, int wheel);

/* sync gaps: the ratio of the current tooth's duration to the previous one */
void ce_tw_gap(ce_tw *s, float ratio);                    /* setTriggerSynchronizationGap */
void ce_tw_gap2(ce_tw *s, float from, float to);          /* ...Gap2 */
void ce_tw_gap3(ce_tw *s, int index, float from, float to);
void ce_tw_gap4(ce_tw *s, int index, float ratio);        /* ratio -25 % .. +25 % */
void ce_tw_gap_unset(ce_tw *s, int index, float to);      /* ...Gap3(index, NAN, to) */
void ce_tw_second_gap(ce_tw *s, float ratio);
void ce_tw_second_gap2(ce_tw *s, float from, float to);
void ce_tw_third_gap(ce_tw *s, float ratio);

/* prepareEventAngles; needs sync_index (ce_tdec_find_sync) */
void ce_tw_prepare_angles(const ce_tw *s, ce_tw_angles *d);
int  ce_tw_find_angle_index(const ce_tw *s, const ce_tw_angles *d, float angle);

/* the engine cycle of a mode: 360 for two-stroke, else 720 (getEngineCycle) */
float ce_tw_engine_cycle(int mode);
/* wrapAngle into [0, engine cycle) */
float ce_tw_wrap(float angle, float cycle);

P_END_DECLS

#endif /* CE_TW_H */
