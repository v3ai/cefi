/* ce_trignf.h - rusEFI's noiseless trigger decoder filter (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_central.{h,cpp}
 * (TriggerNoiseFilter::noiseFilter, resetAccumSignalData; the useNoiselessTriggerDecoder
 * branch of TriggerCentral::handleShaftSignal) at 4185dc5, (C) rusEFI contributors,
 * GPL v3.
 *
 * Instead of trusting single edges, the filter accumulates the period between consecutive
 * edges of the same direction (rise to rise, fall to fall) and passes an edge only when
 * that period is at least 2/3 of the previous normal period of the opposite direction
 * (5/4 is the limit for a period to be remembered as normal). Where the shape expects its sync gap the previous
 * period is stretched by the shape's syncRatioAvg. Both edges of the primary input must
 * reach the filter (rusEFI: useOnlyRisingEdges shapes are filtered only after it).
 *
 * Settings (the tune needs: useNoiselessTriggerDecoder, one bit, default off):
 * ce_trignf_cfg. Only the primary input is filtered, as in rusEFI.
 *
 * Deviations from rusEFI: times are cefi's microseconds (rusEFI: efitick_t, 4 ticks per
 * microsecond on STM32F4, 100 in the unit tests), so the integer divisions in the
 * 2/3 and 5/4 limits round at 1 us instead of at a tick; the "no previous edge" marker
 * is a flag, not an all-ones time. */
#ifndef CE_TRIGNF_H
#define CE_TRIGNF_H

#include "ce_tw.h"
#include "ce_tdec.h"

P_BEGIN_DECLS

typedef struct ce_trignf_cfg {
    p_bool enabled;                 /* rusEFI: useNoiselessTriggerDecoder (default false) */
} ce_trignf_cfg;

typedef struct ce_trignf {
    ce_trignf_cfg cfg;
    p_bool seen[2];                 /* lastSignalTimes is not -1 */
    p_u32 last[2];                  /* lastSignalTimes, [0] fall, [1] rise */
    p_u32 accum[2];                 /* accumSignalPeriods */
    p_u32 prev[2];                  /* accumSignalPrevPeriods */
    p_u32 drops;                    /* triggerNoiseFilterDropCount */
} ce_trignf;

/* rusEFI's defaults: off */
void ce_trignf_defaults(ce_trignf_cfg *c);
/* resetAccumSignalData (keeps the settings and the drop count) */
void ce_trignf_reset(ce_trignf *f);
/* noiseFilter for a primary edge (level 1 = rising, after inversion). P_TRUE: the edge
   passes. d is the primary decoder, s its shape. */
p_bool ce_trignf_pass(ce_trignf *f, const ce_tw *s, const ce_tdec *d, int level, p_u32 now);

P_END_DECLS

#endif /* CE_TRIGNF_H */
