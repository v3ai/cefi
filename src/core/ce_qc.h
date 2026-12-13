/* ce_qc.h - the HW QC output list built at run time (universal C): the outputs the bench
 * fixture (ce_cbench) addresses by ordinal, as an alternative to a board's fixed list.
 * Translated from rusEFI firmware/controllers/can/qc_dynamic_outputs.{cpp,h} at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * The fixed list stays in effect until the first ce_qc_add. From then on the counts and the
 * pin of an ordinal come from this list. DC outputs are not affected. The console commands
 * of rusEFI (qc_outputs_add <pin>, qc_outputs_low_side <n>, qc_outputs_reset, qc_outputs)
 * are the platform's: they call these functions. Deviations: the pin is an int (the
 * platform's pin id, rusEFI's Gpio); there is no thread, so no publish order to keep.
 */
#ifndef CE_QC_H
#define CE_QC_H

#include "port.h"

P_BEGIN_DECLS

#define CE_QC_MAX 8                  /* QC_DYNAMIC_OUTPUTS_MAX */

typedef struct ce_qc {
    int pins[CE_QC_MAX];             /* dynamicOutputs */
    int count;                       /* dynamicCount */
    int low_side;                    /* dynamicLowSideCount: negative = not set, all low side */
    int active;                      /* dynamicActive */
} ce_qc;

void ce_qc_init(ce_qc *q);
/* qcDynamicOutputsActive */
int ce_qc_active(const ce_qc *q);
/* qcDynamicOutputsCount */
int ce_qc_count(const ce_qc *q);
/* qcDynamicLowSideOutputsCount */
int ce_qc_low_side(const ce_qc *q);
/* qcDynamicOutputsAdd: 1, or 0 once the list is full */
int ce_qc_add(ce_qc *q, int pin);
/* qcDynamicOutputsSetLowSideCount: 1, or 0 if count is not in 0 .. the list's count */
int ce_qc_set_low_side(ce_qc *q, int count);
/* qcDynamicOutputsReset */
void ce_qc_reset(ce_qc *q);

/* what getBoardMetaOutputsCount / LowSide / getBoardMetaOutputs return with the dynamic
   list in play: the dynamic list when active, else the board's fixed one (hard_*). The pin
   of ordinal i, or -1 if out of range (rusEFI: criticalError "QC pin index out of range"). */
int ce_qc_meta_count(const ce_qc *q, int hard_count);
int ce_qc_meta_low_side(const ce_qc *q, int hard_low_side);
int ce_qc_meta_pin(const ce_qc *q, const int *hard_pins, int hard_count, int i);

P_END_DECLS

#endif /* CE_QC_H */
