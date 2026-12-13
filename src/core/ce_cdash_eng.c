/* ce_cdash_eng.c - the dash inputs from a running cefi engine (universal C).
 * Not from rusEFI: rusEFI reads Sensor::getOrZero() and engine->engineState inside each
 * dash function; ce_cdash takes a value struct, and this fills it from ce_engine.
 * Values cefi has no sensor for (oil and fuel pressure, fuel and oil temperature, EGT,
 * pedal, fuel level, gear, brake, launch switch, A/C button) are left at 0, as rusEFI's
 * Sensor::getOrZero() does for a sensor that is not configured. */
#include <string.h>
#include "ce_cdash_i.h"
#include "ce_engine.h"

void ce_cdash_load(ce_cdash_in *in, const ce_engine *e)
{
    float t;

    memset(in, 0, sizeof(*in));
    in->rpm = (float)e->rpm;
    /* Sensor::getOrZero(): a failed CLT reads 0 (the engine's own 80 C fallback is not sent) */
    in->clt = (e->status & CE_ST_CLT_FAIL) == 0 ? (float)e->clt10 / 10.0f : 0.0f;
    in->iat = (float)e->iat10 / 10.0f;
    in->map = (float)e->map10 / 10.0f;
    in->baro = (float)e->baro10 / 10.0f;
    in->tps1 = (float)e->tps10 / 10.0f;
    in->vss = (float)e->speed10 / 10.0f;
    in->vbat = (float)e->vbat / 1000.0f;
    in->ethanol = (float)e->eth;
    in->lambda1 = e->lam_ok ? (float)e->lam_meas / 1000.0f : 0.0f;
    in->target_lambda = (float)e->lam1000 / 1000.0f;
    in->inj_ms = (float)e->squirt_us / 1000.0f;
    /* rusEFI getInjectorDutyCycle(): ms * rpm / 600 (per revolution) times injections per cycle
     * / 2. Sequential full-sync fires once per 720 deg (/1200); batch, simultaneous, cranking
     * and half sync fire every revolution (/600). */
    in->inj_duty = in->inj_ms * in->rpm / (e->inj_spc == 1 ? 1200.0f : 600.0f);
    /* cefi: cdeg BTDC, rusEFI: degrees, negative advance as 720 - x */
    t = (float)e->cur.adv / 100.0f;
    in->timing = t < 0.0f ? t + 720.0f : t;
    in->stft = 1.0f + (float)e->stft10 / 1000.0f;
    in->knock = (float)e->knock_db10 / 10.0f;
    in->trig_errors = (p_u16)(e->trig.errors & 0xFFFFu);
    in->clt_valid = (e->status & CE_ST_CLT_FAIL) == 0;
    in->vbat_valid = 1;
    in->baro_valid = 1;
    in->clutch = (e->din & CE_DIN_CLUTCH) != 0;
    in->launch = e->launch != 0;
    in->ac_on = e->ac != 0;
    in->fan = e->fan != 0;
    in->fan2 = e->fan2 != 0;
    in->now_ms = e->ms;
}
