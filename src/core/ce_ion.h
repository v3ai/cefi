/* ce_ion.h - Saab Combustion Detection Module (ion sense) pulse counting (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/hw_layer/cdm_ion_sense.{h,cpp} (CdmState).
 *
 * The module pulses an input once per knock event. The ISR counts the pulses of the current
 * engine cycle; the count of the last complete cycle is what getValue() returns. The cycle
 * is identified by the trigger's synchronization counter (engine revolution counter), which
 * the caller passes in: from the pulse interrupt, call ce_ion_signal(&s, sync_counter);
 * from the loop, ce_ion_value(&s, sync_counter). */
#ifndef CE_ION_H
#define CE_ION_H

#include "port.h"

P_BEGIN_DECLS

typedef struct {
    p_s32 total_events;              /* totalCdmEvents (output channel debugIntField1) */
    p_s32 accumulating_at;           /* accumilatingAtRevolution */
    p_s32 accumulating_value;        /* events of the engine cycle that is not over yet */
    p_s32 current_value;             /* events of the previous complete engine cycle */
    p_s32 current_value_at;          /* currentValueAtIndex */
} ce_ion;

void  ce_ion_init(ce_ion *s);                        /* CdmState() */
void  ce_ion_signal(ce_ion *s, p_s32 revolution);    /* onNewSignal */
void  ce_ion_apply(ce_ion *s, p_s32 revolution);     /* applyAccumulatedData */
p_s32 ce_ion_value(ce_ion *s, p_s32 revolution);     /* getValue */

P_END_DECLS

#endif
