/* ce_dsp.c - biquad filter, FFT and windows of rusEFI's software knock (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3, from
 * firmware/util/math/biquad.cpp, firmware/libfirmware/util/src/rusefi_math.cpp
 * (tanf_taylor) and firmware/controllers/sensors/impl/fft/fft.hpp. What changed in the
 * translation: ce_dsp.h. Comments marked "rusEFI:" name the C++ they stand for. */
#include <string.h>
#include "ce_dsp.h"
#include "ce_fmath.h"

#define DSP_PI 3.14159265358979323846f

/* ------------------------------------------------------------ sin, cos, log10 */

/* pi/2 in three parts, so that k * part is exact for the k used: the reduction
   x - k * pi/2 keeps its precision (Cody-Waite) */
#define PIO2_1 1.5703125f
#define PIO2_2 4.837512969970703125e-4f
#define PIO2_3 7.549789948768648e-8f

/* sin and cos of r, |r| <= pi/4 (a little more), Taylor series */
static float sin_poly(float r)
{
    float r2 = r * r;

    /* r - r^3/6 + r^5/120 - r^7/5040 + r^9/362880 - r^11/39916800, Horner in r^2 */
    return r + r * r2 * (-1.0f / 6.0f + r2 * (1.0f / 120.0f + r2 * (-1.0f / 5040.0f +
           r2 * (1.0f / 362880.0f + r2 * (-1.0f / 39916800.0f)))));
}

static float cos_poly(float r)
{
    float r2 = r * r;

    /* 1 - r^2/2 + r^4/24 - r^6/720 + r^8/40320 - r^10/3628800 + r^12/479001600 */
    return 1.0f + r2 * (-0.5f + r2 * (1.0f / 24.0f + r2 * (-1.0f / 720.0f +
           r2 * (1.0f / 40320.0f + r2 * (-1.0f / 3628800.0f + r2 * (1.0f / 479001600.0f))))));
}

/* x = k * pi/2 + r; returns k mod 4 (0..3) and r */
static int reduce(float x, float *r)
{
    p_s32 k = ce_f2i_round(x * 0.636619772367581343f);   /* 2/pi */
    float kf = (float)k;
    p_s32 q = k % 4;

    *r = ((x - kf * PIO2_1) - kf * PIO2_2) - kf * PIO2_3;
    return (int)(q < 0 ? q + 4 : q);
}

float ce_dsp_sinf(float x)
{
    float r;

    if (!ce_fisfinite(x) || x > 1.0e6f || x < -1.0e6f)
        return 0.0f;
    switch (reduce(x, &r)) {
    case 0:  return sin_poly(r);
    case 1:  return cos_poly(r);
    case 2:  return -sin_poly(r);
    default: return -cos_poly(r);
    }
}

float ce_dsp_cosf(float x)
{
    float r;

    if (!ce_fisfinite(x) || x > 1.0e6f || x < -1.0e6f)
        return 0.0f;
    switch (reduce(x, &r)) {
    case 0:  return cos_poly(r);
    case 1:  return -sin_poly(r);
    case 2:  return -cos_poly(r);
    default: return sin_poly(r);
    }
}

float ce_dsp_db10(float x)
{
    if (ce_fisnan(x) || x <= 0.0f)
        return -1.0e30f;
    return ce_flog(x) * 4.34294481903251828f;      /* 10 / ln(10) */
}

float ce_dsp_tanf_taylor(float x)
{
    /* rusEFI: the "normal" tanf pulls in 6 kB of code and tables; this is only
       specified from [0, pi/2 - 0.01), with an error under 0.1% */
    float x2 = x * x;
    float x3 = x2 * x;
    float x4 = x3 * x;
    float x5 = x4 * x;
    float x6 = x5 * x;
    float x8 = x6 * x2;
    float sin_val = x - (x3 / 6.0f) + (x5 / 120.0f);                        /* 3 terms */
    float cos_val = 1.0f - (x2 / 2.0f) + (x4 / 24.0f) - (x6 / 720.0f) + (x8 / 40320.0f);

    return sin_val / cos_val;
}

/* ------------------------------------------------------------ biquad */

void ce_biquad_reset(ce_biquad *b)
{
    b->z1 = 0.0f;
    b->z2 = 0.0f;
}

void ce_biquad_init(ce_biquad *b)
{
    /* the default passes the input through */
    b->a0 = 1.0f;
    b->a1 = 0.0f;
    b->a2 = 0.0f;
    b->b1 = 0.0f;
    b->b2 = 0.0f;
    ce_biquad_reset(b);
}

static float get_k(float sampling, float cutoff)
{
    return ce_dsp_tanf_taylor(DSP_PI * cutoff / sampling);
}

static float get_norm(float k, float q)
{
    return 1.0f / (1.0f + k / q + k * k);
}

/* At very low cutoffs b1 approaches -2 and b2 approaches 1, so float rounding dominates
   their sum and can destabilize the filter. For slower filtering, run the filter at a
   lower sampling rate instead. */
static p_bool check_frequencies(float sampling, float frequency)
{
    return sampling >= 2.5f * frequency && sampling <= 1000.0f * frequency;
}

int ce_biquad_bandpass(ce_biquad *b, float sampling_hz, float center_hz, float q)
{
    float k, norm;

    if (!check_frequencies(sampling_hz, center_hz))
        return -1;                       /* rusEFI: criticalError("Invalid biquad parameters") */
    k = get_k(sampling_hz, center_hz);
    norm = get_norm(k, q);
    b->a0 = k / q * norm;
    b->a1 = 0.0f;
    b->a2 = -b->a0;
    b->b1 = 2.0f * (k * k - 1.0f) * norm;
    b->b2 = (1.0f - k / q + k * k) * norm;
    return 0;
}

int ce_biquad_lowpass(ce_biquad *b, float sampling_hz, float cutoff_hz, float q)
{
    float k, norm;

    if (!check_frequencies(sampling_hz, cutoff_hz))
        return -1;
    k = get_k(sampling_hz, cutoff_hz);
    norm = get_norm(k, q);
    b->b1 = 2.0f * (k * k - 1.0f) * norm;
    b->b2 = (1.0f - k / q + k * k) * norm;
    /* the DC gain is normalized with the feedback coefficients actually stored:
       computing K * K * norm on its own loses gain as 1 + b1 + b2 approaches zero */
    b->a0 = (1.0f + b->b1 + b->b2) / 4.0f;
    b->a1 = 2.0f * b->a0;
    b->a2 = b->a0;
    return 0;
}

int ce_biquad_highpass(ce_biquad *b, float sampling_hz, float cutoff_hz, float q)
{
    float k, norm;

    if (!check_frequencies(sampling_hz, cutoff_hz))
        return -1;
    k = get_k(sampling_hz, cutoff_hz);
    norm = get_norm(k, q);
    b->a0 = 1.0f * norm;
    b->a1 = -2.0f * b->a0;
    b->a2 = b->a0;
    b->b1 = 2.0f * (k * k - 1.0f) * norm;
    b->b2 = (1.0f - k / q + k * k) * norm;
    return 0;
}

float ce_biquad_filter(ce_biquad *b, float input)
{
    float result = input * b->a0 + b->z1;

    /* rusEFI prints the state here when verboseQuad is set; cefi has no console here */
    b->z1 = input * b->a1 + b->z2 - b->b1 * result;
    b->z2 = input * b->a2 - b->b2 * result;
    return result;
}

void ce_biquad_cook_steady(ce_biquad *b, float steady_input)
{
    float y = steady_input * (b->a0 + b->a1 + b->a2) / (1.0f + b->b1 + b->b2);
    float steady_z2 = steady_input * b->a2 - y * b->b2;
    float steady_z1 = steady_z2 + steady_input * b->a1 - y * b->b1;

    b->z1 = steady_z1;
    b->z2 = steady_z2;
}

/* ------------------------------------------------------------ FFT */

static p_bool is_pow(size_t num)
{
    return num != 0u && (num & (num - 1u)) == 0u;
}

static ce_cplx cmul(ce_cplx a, ce_cplx b)
{
    ce_cplx r;

    r.re = a.re * b.re - a.im * b.im;
    r.im = a.re * b.im + a.im * b.re;
    return r;
}

/* rusEFI: rerrange: bit-reversal order */
static void rearrange(ce_cplx *data, size_t num_elements)
{
    size_t target_index = 0u, bit_mask, i;
    ce_cplx buffer;

    for (i = 0u; i < num_elements; ++i) {
        if (target_index > i) {
            buffer = data[target_index];
            data[target_index] = data[i];
            data[i] = buffer;
        }
        bit_mask = num_elements;
        for (;;) {
            bit_mask >>= 1;
            if (!(target_index & bit_mask))
                break;
            target_index &= ~bit_mask;
        }
        target_index |= bit_mask;
    }
}

static p_bool transform(ce_cplx *data, size_t count)
{
    /* all-float on purpose (rusEFI: double sin / cos here once dragged the whole
       double libm into the firmware image) */
    const float local_pi = -DSP_PI;
    size_t i, j, k, next, match;
    float sine, delta;
    ce_cplx mult, factor, product, t;

    for (i = 1u; i < count; i <<= 1) {
        next = i << 1;
        delta = local_pi / (float)i;
        sine = ce_dsp_sinf(0.5f * delta);
        mult.re = -2.0f * sine * sine;
        mult.im = ce_dsp_sinf(delta);
        factor.re = 1.0f;
        factor.im = 0.0f;
        for (j = 0u; j < i; ++j) {
            for (k = j; k < count; k += next) {
                match = k + i;
                product = cmul(data[match], factor);
                data[match].re = data[k].re - product.re;
                data[match].im = data[k].im - product.im;
                data[k].re += product.re;
                data[k].im += product.im;
            }
            t = cmul(mult, factor);
            factor.re = t.re + factor.re;
            factor.im = t.im + factor.im;
        }
    }
    return P_TRUE;
}

static p_bool ffti(ce_cplx *data, size_t size)
{
    if (!is_pow(size))
        return P_FALSE;
    rearrange(data, size);
    return transform(data, size);
}

p_bool ce_fft_adc(const float *w, float ratio, float sensitivity, const p_u16 *data_in,
                  ce_cplx *data_out, size_t n)
{
    size_t i;

    for (i = 0u; i < n; ++i) {
        float voltage = ratio * (float)data_in[i];

        data_out[i].re = sensitivity * voltage * w[i];
        data_out[i].im = 0.0f;
    }
    return ffti(data_out, n);
}

p_bool ce_fft_adc_filtered(ce_biquad *filter, const float *w, float ratio, float sensitivity,
                           const p_u16 *data_in, ce_cplx *data_out, size_t n)
{
    size_t i;

    for (i = 0u; i < n; ++i) {
        float voltage = ratio * (float)data_in[i];
        float filtered = ce_biquad_filter(filter, voltage);

        data_out[i].re = filtered * w[i] * sensitivity;
        data_out[i].im = 0.0f;
    }
    return ffti(data_out, n);
}

p_bool ce_fft(const float *data_in, ce_cplx *data_out, size_t n)
{
    size_t i;

    for (i = 0u; i < n; ++i) {
        data_out[i].re = data_in[i];
        data_out[i].im = 0.0f;
    }
    return ffti(data_out, n);
}

float ce_fft_amplitude(ce_cplx c)
{
    /* rusEFI: fast_sqrt, the "Quake" inverse square root with one refinement through a
       union (relative error up to 1e-4); ce_fsqrt is within a few ulp and has no
       type punning */
    return ce_fsqrt(c.re * c.re + c.im * c.im);
}

/* rusEFI: cosine_window */
static void cosine_window(float *w, unsigned n, const float *coeff, unsigned ncoeff, p_bool sflag)
{
    unsigned i, j, wlength;

    if (n == 1u) {
        w[0] = 1.0f;
        return;
    }
    wlength = sflag ? (n - 1u) : n;
    for (i = 0u; i < n; ++i) {
        float wi = 0.0f;

        for (j = 0u; j < ncoeff; ++j)
            wi += coeff[j] * ce_dsp_cosf((float)(i * j) * 2.0f * DSP_PI / (float)wlength);
        w[i] = wi;
    }
}

void ce_fft_rectwin(float *w, unsigned n)
{
    unsigned i;

    for (i = 0u; i < n; ++i)
        w[i] = 1.0f;
}

void ce_fft_hann(float *w, unsigned n, p_bool symmetric)
{
    static const float coeff[2] = { 0.5f, -0.5f };

    cosine_window(w, n, coeff, 2u, symmetric);
}

void ce_fft_hamming(float *w, unsigned n, p_bool symmetric)
{
    static const float coeff[2] = { 0.54f, -0.46f };

    cosine_window(w, n, coeff, 2u, symmetric);
}

void ce_fft_blackman(float *w, unsigned n, p_bool symmetric)
{
    static const float coeff[3] = { 0.42f, -0.5f, 0.08f };

    cosine_window(w, n, coeff, 3u, symmetric);
}

void ce_fft_blackmanharris(float *w, unsigned n, p_bool symmetric)
{
    static const float coeff[4] = { 0.35875f, -0.48829f, 0.14128f, -0.01168f };

    cosine_window(w, n, coeff, 4u, symmetric);
}
