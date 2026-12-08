/* ce_tws_init.h - build the trigger shape of a rusEFI trigger type (universal C).
 * Translated from rusEFI TriggerWaveform::initializeTriggerWaveform at 4185dc5, (C) rusEFI
 * contributors, GPL v3. */
#ifndef CE_TWS_INIT_H
#define CE_TWS_INIT_H

#include "ce_tw.h"

P_BEGIN_DECLS

/* Fills s (reset with ce_tw_reset first) with the shape of trigger type `type` (ce_tt.h).
   triggerOperationMode (CE_OM_*) and the custom tooth counts are used by the generic
   wheels (TT_TOOTHED_WHEEL and others built on the missing-tooth wheel). Then checks the
   shape: s->def_error is set if it is not usable. The sync point is found separately
   (ce_tdec_find_sync). */
void ce_tws_init(ce_tw *s, int type, int triggerOperationMode, int customTotalToothCount,
    int customSkippedToothCount);

P_END_DECLS

#endif /* CE_TWS_INIT_H */
