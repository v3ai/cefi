/* ce_prime.h - key-on injector priming pulse decisions (universal C).
 * Translated from rusEFI firmware/controllers/engine_cycle/prime_injection.{h,cpp}
 * (PrimeController::getPrimeDuration, isPrimeInjectionPulseSkipped, onIgnitionStateChanged,
 * onPrimeStart) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * rusEFI behaviour, now cefi's: the pulse is scheduled primingDelay + 100 ms after the
 * key goes on (sensors need time to wake up); when it comes due it is dropped if the
 * engine is turning, if flood clear is active (throttle open), if injection is disabled
 * or cut, or if there is no coolant reading (the prime is looked up on the coolant
 * temperature, a dead sensor gives duration 0); a zero duration is not fired.
 *
 * The tune needs (not on a tune page yet): primingDelay, U08, 0.01 s, 0..2.55, default
 * 0.5 s (rusEFI primingDelay); prime_bins/prime (already on page 1) are cefi's
 * primeBins/primeValues, but prime holds the pulse in ms where rusEFI holds fuel mass in
 * mg and converts it through the injector model.
 *
 * Deviations from rusEFI: the duration is cefi's pulse width (no injector model step);
 * flood clear is cefi's (tps >= flood_tps) instead of isCylinderCleanupEnabled with
 * throttle > 90 %; the key-cycle counter in backup RAM is not used. */
#ifndef CE_PRIME_H
#define CE_PRIME_H

#include "ce_math.h"

P_BEGIN_DECLS

#define CE_PRIME_MIN_DELAY_MS 100u        /* minimumPrimeDelayMs */

typedef struct ce_prime_cfg {
    p_u32 delay_cs;                       /* primingDelay in 0.01 s (default 50) */
} ce_prime_cfg;

void ce_prime_defaults(ce_prime_cfg *c);

/* ms after key-on at which the pulse is due: primingDelay * 1000 + 100 */
p_u32 ce_prime_delay_ms(const ce_prime_cfg *c);

/* getPrimeDuration: pulse width in the curve's unit (cefi: us) from the curve over the
   coolant temperature (0.1 C); 0 when there is no coolant reading or the curve gives
   nothing */
p_u32 ce_prime_duration(p_bool clt_ok, p_s32 clt10, const p_s16 *bins, const p_s16 *vals,
                        int n);

/* onPrimeStart gates: P_TRUE when the pulse must not fire */
p_bool ce_prime_skip(p_bool engine_turning, p_bool flood_clear, p_bool inj_enabled,
                     p_bool injection_allowed);

P_END_DECLS

#endif
