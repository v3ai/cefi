/* ce_hpsens.c - the high pressure fuel sensor (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/init/sensor/init_fluid_pressure.cpp  initFluidPressure, the SENT GM branch,
 *                                                 sentPressureDecode
 *   firmware/controllers/sensors/converters/linear_func.cpp   LinearFunc
 *   firmware/controllers/sensors/core/functional_sensor_impl.hpp, stored_value_sensor.h
 *                                                 (postRawValue, the timeout)
 *   firmware/libfirmware/sent/include/sent_gm_fuel_sensor.h   SentGmFuelSensor
 *   firmware/controllers/lua/examples/gdi8-pressure-input.lua the 1000 ms CAN sensor
 *
 * The SENT frame decoder itself (pulse timing to nibbles) is not here: this takes the
 * signals it produces. Deviations are marked "cefi:". */
#include "ce_hpsens.h"
#include "ce_fmath.h"

#define BAR2KPA(bar) (100.0f * (bar))

void ce_hpsens_init(ce_hpsens *s, const ce_hpsens_cfg *c)
{
    float in1 = 0.0f, out1 = 0.0f, in2 = 0.0f, out2 = 0.0f, lo = 0.0f, hi = 0.0f;
    float a;

    s->source = c->source;
    s->posted = 0;
    s->code = CE_HPS_TIMEOUT;
    s->value = 0.0f;
    s->raw = 0.0f;
    s->stamp_ms = 0;
    s->timeout_ms = 50U;                  /* MS2NT(50) */
    s->a = 0.0f;
    s->b = 0.0f;
    s->lo = 0.0f;
    s->hi = 0.0f;

    switch (c->source) {
    case CE_HPS_ANALOG:
        /* limit to the greater given pressure (the sensor may be backwards, high voltage
           = low pressure); slightly negative (-5 kPa) is allowed so that the sensor does
           not fail with the engine off */
        in1 = c->v1;
        out1 = c->value1;
        in2 = c->v2;
        out2 = c->value2;
        lo = -5.0f;
        hi = c->value1 > c->value2 ? c->value1 : c->value2;
        break;
    case CE_HPS_SENT_GM:
        /* Sig0 shows about 197..198 at 1 atm (open air) and 282 at 1000 kPa (10 bar),
           Sig1 about 202..203 and 283 */
        in1 = 200.0f;
        out1 = BAR2KPA(1.0f);
        in2 = 283.0f;
        out2 = BAR2KPA(10.0f);
        lo = BAR2KPA(0.0f);
        hi = BAR2KPA(1000.0f);            /* "What is limit of this sensor?" */
        break;
    case CE_HPS_CAN:
        s->timeout_ms = 1000U;            /* sensor : setTimeout(1000) */
        return;
    default:
        return;
    }
    /* LinearFunc::configure: INTERPOLATION_A(in1, out1, in2, out2) */
    if (!(in1 < in2) && !(in1 > in2)) {
        a = 0.0f;                         /* cefi: rusEFI divides by zero (inf/NaN) */
    } else {
        a = (out1 - out2) / (in1 - in2);
    }
    s->a = a;
    s->b = out1 - a * in1;
    s->lo = lo;
    s->hi = hi;
}

void ce_hpsens_post(ce_hpsens *s, float raw, p_u32 now_ms)
{
    float r;

    if (s->source != CE_HPS_ANALOG && s->source != CE_HPS_SENT_GM)
        return;                           /* no function: Configuration, never valid */
    s->raw = raw;
    r = s->a * raw + s->b;
    /* flipped error codes when a < 0, so they say whether the input is high or low */
    if (r > s->hi) {
        s->code = s->a > 0.0f ? CE_HPS_HIGH : CE_HPS_LOW;
        s->posted = 1;
        return;
    }
    if (r < s->lo) {
        s->code = s->a > 0.0f ? CE_HPS_LOW : CE_HPS_HIGH;
        s->posted = 1;
        return;
    }
    s->code = CE_HPS_OK;
    s->value = r;
    s->stamp_ms = now_ms;
    s->posted = 1;
}

void ce_hpsens_post_sent(ce_hpsens *s, p_u32 sig0, p_u32 sig1, p_u32 now_ms)
{
    if (s->source != CE_HPS_SENT_GM)
        return;
    /* this sensor sends two pressure signals: average */
    ce_hpsens_post(s, ((float)sig0 + (float)sig1) / 2.0f, now_ms);
}

void ce_hpsens_post_can(ce_hpsens *s, float kpa, p_u32 now_ms)
{
    if (s->source != CE_HPS_CAN)
        return;
    s->raw = kpa;
    s->value = kpa;
    s->code = CE_HPS_OK;
    s->stamp_ms = now_ms;
    s->posted = 1;
}

int ce_hpsens_get(const ce_hpsens *s, p_u32 now_ms, float *kpa)
{
    if (s->source == CE_HPS_NONE)
        return CE_HPS_NOSENSOR;
    if (!s->posted)
        return CE_HPS_TIMEOUT;
    if (s->code != CE_HPS_OK)
        return s->code;                   /* the real error code, not a timeout */
    /* getTimeNowNt() - m_timeoutPeriod > m_lastUpdate */
    if ((p_u32)(now_ms - s->stamp_ms) > s->timeout_ms)
        return CE_HPS_TIMEOUT;
    *kpa = s->value;
    return CE_HPS_OK;
}

void ce_hpsens_gm_read(const unsigned char nibbles[7], int *stat, int *sig0, int *sig1)
{
    /* Sig0 occupies the first 3 nibbles in MSB..LSB order, Sig1 the next 3 in LSB..MSB */
    *sig0 = ((int)nibbles[1] << 8) | ((int)nibbles[2] << 4) | (int)nibbles[3];
    *sig1 = (int)nibbles[4] | ((int)nibbles[5] << 4) | ((int)nibbles[6] << 8);
    *stat = (int)nibbles[0];
}

long ce_hpsens_gm_pressure(long sig0, long sig1)
{
    /* Signals are close but not identical. Sig0 about 197..198 at 1 atm and 282 at
       1000 kPa (9.86 atm); Sig1 about 202..203 and 283: 84..85 and 80..81 units for
       8.86 atm. Measurements are not ideal, so rusEFI ASSUMES 10 units per atm. In
       0.001 atm. The sum is always even-multiplied by 100, so the division is exact. */
    return ((sig0 - 198L + 10L + sig1 - 202L + 10L) * 100L / 2L);
}
