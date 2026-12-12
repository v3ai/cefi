/* ce_biquad.c - the rusEFI Biquad filter, see ce_biquad.h (universal C). */
#include "ce_biquad.h"
#include "ce_fmath.h"

#define CE_BQ_PI 3.14159265358979323846f

void ce_biquad_reset(ce_biquad *q)
{
    q->z1 = 0.0f;
    q->z2 = 0.0f;
}

void ce_biquad_init(ce_biquad *q)
{
    q->a0 = 1.0f;                 /* "Default to passthru" */
    q->a1 = q->a2 = q->b1 = q->b2 = 0.0f;
    ce_biquad_reset(q);
}

static float get_k(float sampling_hz, float cutoff_hz)
{
    return ce_tanf_taylor(CE_BQ_PI * cutoff_hz / sampling_hz);
}

static float get_norm(float K, float Q)
{
    return 1.0f / (1.0f + K / Q + K * K);
}

/* checkFrequencies: "At very low cutoffs b1 approaches -2 and b2 approaches 1, so float rounding
   dominates their sum and can destabilize the filter"; and see the deviation in ce_biquad.h */
static int check(float sampling_hz, float f, float Q)
{
    return sampling_hz > 0.0f && f > 0.0f && Q > 0.0f && sampling_hz >= 2.5f * f &&
           sampling_hz <= 1000.0f * f;
}

int ce_biquad_bandpass(ce_biquad *q, float sampling_hz, float center_hz, float Q)
{
    float K, norm;

    if (!check(sampling_hz, center_hz, Q))
        return -1;
    K = get_k(sampling_hz, center_hz);
    norm = get_norm(K, Q);
    q->a0 = K / Q * norm;
    q->a1 = 0.0f;
    q->a2 = -q->a0;
    q->b1 = 2.0f * (K * K - 1.0f) * norm;
    q->b2 = (1.0f - K / Q + K * K) * norm;
    return 0;
}

int ce_biquad_lowpass_q(ce_biquad *q, float sampling_hz, float cutoff_hz, float Q)
{
    float K, norm;

    if (!check(sampling_hz, cutoff_hz, Q))
        return -1;
    K = get_k(sampling_hz, cutoff_hz);
    norm = get_norm(K, Q);
    q->b1 = 2.0f * (K * K - 1.0f) * norm;
    q->b2 = (1.0f - K / Q + K * K) * norm;
    /* Normalize DC gain using the feedback coefficients we actually stored. Computing K * K * norm
       independently loses gain as 1 + b1 + b2 approaches zero. */
    q->a0 = (1.0f + q->b1 + q->b2) / 4.0f;
    q->a1 = 2.0f * q->a0;
    q->a2 = q->a0;
    return 0;
}

int ce_biquad_lowpass(ce_biquad *q, float sampling_hz, float cutoff_hz)
{
    return ce_biquad_lowpass_q(q, sampling_hz, cutoff_hz, 0.54f);
}

int ce_biquad_highpass(ce_biquad *q, float sampling_hz, float cutoff_hz, float Q)
{
    float K, norm;

    if (!check(sampling_hz, cutoff_hz, Q))
        return -1;
    K = get_k(sampling_hz, cutoff_hz);
    norm = get_norm(K, Q);
    q->a0 = 1.0f * norm;
    q->a1 = -2.0f * q->a0;
    q->a2 = q->a0;
    q->b1 = 2.0f * (K * K - 1.0f) * norm;
    q->b2 = (1.0f - K / Q + K * K) * norm;
    return 0;
}

float ce_biquad_filter(ce_biquad *q, float in)
{
    float result = in * q->a0 + q->z1;

    q->z1 = in * q->a1 + q->z2 - q->b1 * result;
    q->z2 = in * q->a2 - q->b2 * result;
    return result;
}

void ce_biquad_cook_steady_state(ce_biquad *q, float steady_input)
{
    float Y = steady_input * (q->a0 + q->a1 + q->a2) / (1.0f + q->b1 + q->b2);
    float steady_z2 = steady_input * q->a2 - Y * q->b2;
    float steady_z1 = steady_z2 + steady_input * q->a1 - Y * q->b1;

    q->z1 = steady_z1;
    q->z2 = steady_z2;
}
