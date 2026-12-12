/* ce_prime.c - key-on injector priming pulse decisions (universal C).
 * Translated from rusEFI firmware/controllers/engine_cycle/prime_injection.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. See ce_prime.h. */
#include "ce_prime.h"
#include "ce_cfg.h"

p_u32 ce_prime_delay_ms(const ce_cfg *c)
{
    /* primingDelay is in 0.01 s (default 50: default_base_engine.cpp 0.5 s) */
    return (p_u32)c->primingDelay * 10u + CE_PRIME_MIN_DELAY_MS;
}

p_u32 ce_prime_duration(p_bool clt_ok, p_s32 clt10, const p_s16 *bins, const p_s16 *vals,
                        int n)
{
    p_s32 v;

    if (!clt_ok)
        return 0u;                        /* dead coolant sensor: skip the prime */
    v = ce_interp1(bins, vals, n, clt10);
    return v > 0 ? (p_u32)v : 0u;
}

p_bool ce_prime_skip(p_bool engine_turning, p_bool flood_clear, p_bool inj_enabled,
                     p_bool injection_allowed)
{
    return engine_turning || flood_clear || !inj_enabled || !injection_allowed;
}
