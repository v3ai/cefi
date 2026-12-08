/* ce_tdec.h - the trigger decoder: finds and keeps the position in a trigger waveform
 * from edge times (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_decoder.{h,cpp}
 * (TriggerDecoderBase: decodeTriggerEvent, isSyncPoint, findTriggerZeroEventIndex) and
 * trigger_simulator.cpp, trigger_emulator_algo.cpp (the simulated feed that finds the
 * sync point of a shape) at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Not translated: the board override hooks (custom_board_*: all off on rusEFI's own
 * boards), the tooth logger, the listeners (the engine reacts to the returned result
 * instead), and the per-tooth profile factors (rusEFI uses them only above twice the
 * cranking rpm; here they are 1).
 *
 * Time is p_u32 ticks at ticks_per_s (rusEFI: efitick_t, 100 per microsecond in its
 * unit tests); differences are taken modulo 2^32, so it may wrap.
 */
#ifndef CE_TDEC_H
#define CE_TDEC_H

#include "ce_tw.h"

P_BEGIN_DECLS

/* trigger_event_e */
#define CE_EV_PRIMARY_FALL   0
#define CE_EV_PRIMARY_RISE   1
#define CE_EV_SECONDARY_FALL 2
#define CE_EV_SECONDARY_RISE 3

/* trigger types with their own sync rule (trigger_type_e numbers) */
#define CE_TT_MIATA_VVT 33   /* engine_types.h */

typedef struct ce_tdec {
    p_u32 ticks_per_s;
    int trigger_type;                 /* rusEFI trigger_type_e, for isSyncPoint */
    p_bool synced;                    /* shaft_is_synchronized */
    p_u32 tooth[CE_TW_GAPS + 1];      /* toothDurations: [0] the newest */
    p_u32 prev_time;                  /* toothed_previous_time */
    p_bool first_event;               /* isFirstEvent */
    int prev_signal;
    p_u32 ordering_errors;
    p_u32 total_errors;               /* totalTriggerErrorCounter */
    p_u32 too_many_teeth;             /* tooManyTeethCounter */
    int sync_counter;                 /* synchronizationCounter */
    p_u32 cycle_start;                /* startOfCycleNt */
    p_u32 last_rev;                   /* lastFullRevolutionDurationNt */
    p_u32 event_count[CE_TW_WHEELS];  /* currentCycle.eventCount */
    p_u32 index;                      /* currentCycle.current_index */
    p_u32 total_base;                 /* totalEventCountBase */
    float gap_ratio;                  /* triggerSyncGapRatio */
    p_bool last_sync_clean;
    int counters_error;
    p_u32 last_event_time;            /* previousEventTimer */
    p_bool timer_started;
    float rpm;                        /* for the cranking-only rules; 0 in the sync search */
    /* optional: the gap ratio seen at each event index while synced (rusEFI's unit-test
       gapRatio array); 0 = not recorded */
    float *gap_log;
    p_bool *gap_log_set;
    int gap_log_n;
} ce_tdec;

/* TriggerDecoderBase::resetState */
void ce_tdec_reset(ce_tdec *d);
/* decodeTriggerEvent: returns 1 and the event index (*index) when synced, else 0 */
int ce_tdec_event(ce_tdec *d, const ce_tw *s, int signal, p_u32 now, p_u32 *index);
p_bool ce_tdec_is_sync_point(const ce_tdec *d, const ce_tw *s);
/* incrementShaftSynchronizationCounter (kept below 30000, see ce_tdec.c) */
void ce_tdec_inc_sync(ce_tdec *d);

/* The sync point of a shape (findTriggerZeroEventIndex): feeds the shape's own edges at
   a constant speed until the decoder syncs, checks it stays synced for 6 cycles, and
   stores the index in s->sync_index. Sets s->def_error when the shape cannot sync.
   Uses d for the run (reset first); returns the index or -1. */
int ce_tdec_find_sync(ce_tdec *d, ce_tw *s);

/* the simulated feed (trigger_simulator.cpp): the edge events of shape index i */
#define CE_TDEC_SIM_PERIOD 720000           /* SIMULATION_CYCLE_PERIOD, ticks */
p_u32 ce_tdec_sim_time(const ce_tw *s, int i);
void ce_tdec_sim_feed(ce_tdec *d, const ce_tw *s, int i);

P_END_DECLS

#endif /* CE_TDEC_H */
