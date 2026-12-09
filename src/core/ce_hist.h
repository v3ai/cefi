/* ce_hist.h - histograms for CPU performance analysis (universal C).
 *
 * Translated from rusEFI firmware/util/histogram.{h,cpp} at 4185dc5. Values go into
 * about 900 buckets whose bounds grow by 5 % each (a "magic curve", exact below 20);
 * a report gives the number of the smallest bucket's samples, the 10 %, 50 % and 90 %
 * points and the largest bound, or the samples themselves when there are 5 or fewer.
 * The bounds are shared by all histograms and live in a ce_hist_ctx the caller owns
 * (about 11 kB); each histogram is a ce_hist (about 3.6 kB).
 */
#ifndef CE_HIST_H
#define CE_HIST_H

#include "port.h"

P_BEGIN_DECLS

#define CE_HIST_BOUND_LENGTH 895       /* BOUND_LENGTH */
#define CE_HIST_SBI_SIZE     1000      /* SBI_SIZE: direct index for small values */
#define CE_HIST_NAME         16

typedef struct ce_hist_ctx {
    p_s64 bounds[CE_HIST_BOUND_LENGTH];
    p_s32 small_index[CE_HIST_SBI_SIZE];
    float conf[3];                     /* confidence_bounds */
    p_bool ready;
} ce_hist_ctx;

typedef struct ce_hist {
    char name[CE_HIST_NAME];
    p_s64 total_value;
    p_s64 total_count;
    p_s32 values[CE_HIST_BOUND_LENGTH];
} ce_hist;

/* initHistogramsModule */
void  ce_hist_ctx_init(ce_hist_ctx *x);
/* histogramGetIndex: the bucket of a value (0 before ce_hist_ctx_init) */
int   ce_hist_index(const ce_hist_ctx *x, p_s64 value);
/* initHistogram; a name longer than 15 characters is cut (rusEFI: firmwareError) and
   P_FALSE is returned */
p_bool ce_hist_init(ce_hist *h, const char *name);
/* hsAdd */
void  ce_hist_add(const ce_hist_ctx *x, ce_hist *h, p_s64 value);
/* hsReport: fills `report` (up to 5 entries) and returns how many; entries above the
   p_s32 range are clamped (rusEFI narrows an int64 to int) */
int   ce_hist_report(const ce_hist_ctx *x, const ce_hist *h, p_s32 *report);

P_END_DECLS

#endif /* CE_HIST_H */
