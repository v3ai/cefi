/* test_dspk.c - biquad filter, FFT and windows (ce_dsp.c).
 *
 * Translated from rusEFI at 4185dc5 (run with rusefi_test --gtest_filter='FftPrecision.*:
 * util.biQuad:Biquad.*': all pass):
 *   unit_tests/tests/util/test_biquad.cpp   util.biQuad, Biquad.LowpassSensorScale,
 *       LowpassDcGain, LowpassSettles, RejectsUnsupportedCutoff (rusEFI: EXPECT_FATAL_ERROR;
 *       here the return value -1), AcceptsCutoffBoundaries
 *   unit_tests/tests/test_fft.cpp           FftPrecision.TransformAgainstDoubleDft,
 *       WindowsAgainstDoubleCosine, FastSqrtAgainstDoubleSqrt (ce_fsqrt takes its place),
 *       WindowedAdcSpectrumAndAmplitude
 * with rusEFI's bounds, unchanged: 2e-6 normalized complex error, 5e-7 window error,
 * 1.1e-4 (rusEFI's fast_sqrt; ce_fsqrt is far inside it), 2e-4 amplitude.
 *
 * The references are double precision: the C library is not linked, so the double sin
 * and cos are written here (Taylor series). rusEFI checks every bin of every size by an
 * O(N^2) DFT; the 1024 point cases here check 16 bins each (all of them for 16 and 64),
 * so that the Cortex-M4 run (double in software) stays quick. */
#include <string.h>
#include "t.h"
#include "ce_dsp.h"
#include "ce_fmath.h"

#define TWO_PI 6.283185307179586476925286766559
#define PI     3.14159265358979323846

/* double sin and cos, Taylor series after reduction to [-pi, pi] */
static double d_cos(double x)
{
    double term = 1.0, sum = 1.0;
    int n;

    while (x > PI)
        x -= TWO_PI;
    while (x < -PI)
        x += TWO_PI;
    for (n = 1; n < 20; n++) {
        term *= -x * x / ((double)(2 * n - 1) * (double)(2 * n));
        sum += term;
    }
    return sum;
}

static double d_sin(double x)
{
    double term, sum;
    int n;

    while (x > PI)
        x -= TWO_PI;
    while (x < -PI)
        x += TWO_PI;
    term = x;
    sum = x;
    for (n = 1; n < 20; n++) {
        term *= -x * x / ((double)(2 * n) * (double)(2 * n + 1));
        sum += term;
    }
    return sum;
}

static double d_abs(double x)
{
    return x < 0.0 ? -x : x;
}

static double d_sqrt(double x)
{
    double r;
    int i;

    if (x <= 0.0)
        return 0.0;
    r = x > 1.0 ? x : 1.0;
    for (i = 0; i < 80; i++)
        r = 0.5 * (r + x / r);
    return r;
}

static long scaled(double err)
{
    return (long)(err * 1.0e12);
}

/* ------------------------------------------------------------ biquad */

static float dc_gain(float fs, float fc, float input, p_bool start_steady)
{
    ce_biquad bq;
    float out = 0.0f;
    int i;

    ce_biquad_init(&bq);
    CHECK(ce_biquad_lowpass(&bq, fs, fc, CE_BIQUAD_Q_DEFAULT) == 0);
    if (start_steady)
        ce_biquad_cook_steady(&bq, input);
    /* long enough to settle even the slowest filter we allow */
    for (i = 0; i < 100000; i++)
        out = ce_biquad_filter(&bq, input);
    return out / input;
}

static void near_f(float got, float want, float tol)
{
    CHECK(ce_fabs(got - want) <= tol);
}

static void biquad_tests(void)
{
    ce_biquad b;
    float filtered = 0.0f, out;
    int i, j;
    static const float inputs[] = { 1.0f, 2.5f, 25.0f, 100.0f, -10.0f };
    static const float bad[] = { 0.0f, 0.1f, 401.0f };
    static const float good[] = { 1.0f, 400.0f };

    /* TEST(util, biQuad): 0.01 means a filter bandwidth of ~1 hz with a ~100 hz sensor */
    ce_biquad_init(&b);
    EQ(ce_biquad_lowpass(&b, 1.0f, 0.01f, CE_BIQUAD_Q_DEFAULT), 0);
    for (i = 0; i < 10000; i++)
        filtered = ce_biquad_filter(&b, 25.0f);
    near_f(filtered, 25.0f, 0.1f);                /* very close, but never actually reaches */
    t_mix_u32((p_u32)ce_f2i_round(filtered * 1000.0f));

    /* TEST(Biquad, LowpassSensorScale) */
    for (i = 0; i < 5; i++)
        for (j = 0; j < 2; j++)
            near_f(dc_gain(1000.0f, 1.0f, inputs[i], j), 1.0f, 1e-3f);

    /* TEST(Biquad, LowpassDcGain): ADC subscription rates, fastest to slowest allowed */
    near_f(dc_gain(500.0f, 200.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    near_f(dc_gain(500.0f, 10.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    near_f(dc_gain(500.0f, 2.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    near_f(dc_gain(500.0f, 0.5f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    near_f(dc_gain(1000.0f, 2.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);   /* H7 boards: twice as fast */
    near_f(dc_gain(1000.0f, 1.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    near_f(dc_gain(1.0f, 0.35f, 2.5f, P_TRUE), 1.0f, 1e-3f);     /* FrequencySensor: per edge */
    near_f(dc_gain(1.0f, 0.001f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    t_mix_u32((p_u32)ce_f2i_round(dc_gain(500.0f, 10.0f, 2.5f, P_TRUE) * 1.0e6f));

    /* TEST(Biquad, LowpassSettles): the slowest filter we allow is the one most likely
       to walk off on its own; a step from 0 stays bounded, a fraction of a percent of
       overshoot at most. rusEFI runs 1e6 samples; the same here. */
    ce_biquad_init(&b);
    EQ(ce_biquad_lowpass(&b, 1000.0f, 1.0f, CE_BIQUAD_Q_DEFAULT), 0);
    for (i = 0; i < 1000000; i++) {
        out = ce_biquad_filter(&b, 1.0f);
        if (out < 0.0f || out > 1.01f) {
            CHECK(out >= 0.0f && out <= 1.01f);
            break;
        }
    }
    near_f(ce_biquad_filter(&b, 1.0f), 1.0f, 1e-3f);

    /* TEST(Biquad, RejectsUnsupportedCutoff) / AcceptsCutoffBoundaries */
    for (i = 0; i < 3; i++) {
        ce_biquad_init(&b);
        EQ(ce_biquad_lowpass(&b, 1000.0f, bad[i], 0.54f), -1);
        EQ(ce_biquad_highpass(&b, 1000.0f, bad[i], 0.54f), -1);
        EQ(ce_biquad_bandpass(&b, 1000.0f, bad[i], 3.0f), -1);
        near_f(b.a0, 1.0f, 0.0f);                     /* still the pass-through */
    }
    for (i = 0; i < 2; i++) {
        EQ(ce_biquad_lowpass(&b, 1000.0f, good[i], 0.54f), 0);
        EQ(ce_biquad_highpass(&b, 1000.0f, good[i], 0.54f), 0);
        EQ(ce_biquad_bandpass(&b, 1000.0f, good[i], 3.0f), 0);
    }
}

/* ------------------------------------------------------------ sin, cos, log */

static void trig_tests(void)
{
    float x, worst_s = 0.0f, worst_c = 0.0f, e;
    int i;

    for (i = -2000; i <= 2000; i++) {
        x = (float)i * 0.01f;
        e = ce_fabs(ce_dsp_sinf(x) - (float)d_sin((double)x));
        if (e > worst_s)
            worst_s = e;
        e = ce_fabs(ce_dsp_cosf(x) - (float)d_cos((double)x));
        if (e > worst_c)
            worst_c = e;
    }
    CHECK(worst_s < 3.0e-7f);
    CHECK(worst_c < 3.0e-7f);
    t_mix_u32((p_u32)scaled((double)worst_s));
    t_mix_u32((p_u32)scaled((double)worst_c));
    near_f(ce_dsp_sinf(1.0e30f), 0.0f, 0.0f);
    near_f(ce_dsp_db10(100.0f), 20.0f, 1e-4f);
    near_f(ce_dsp_db10(1.0f), 0.0f, 1e-5f);
    near_f(ce_dsp_db10(0.01f), -20.0f, 1e-4f);
    CHECK(ce_dsp_db10(0.0f) < -1.0e29f);
}

/* ------------------------------------------------------------ FFT */

#define FFT_SIZE 1024
static ce_cplx OUT[FFT_SIZE];
static float IN[FFT_SIZE];
static double REF[FFT_SIZE];
static double TC[FFT_SIZE], TS[FFT_SIZE];    /* cos and sin of 2 pi m / n */

static void twiddles(size_t n)
{
    size_t m;

    for (m = 0u; m < n; m++) {
        TC[m] = d_cos(TWO_PI * (double)m / (double)n);
        TS[m] = d_sin(TWO_PI * (double)m / (double)n);
    }
}

/* the double DFT bin of REF[0..n-1] (twiddles(n) done): no FFT butterflies, no float
   recurrence */
static void ref_bin(size_t n, size_t bin, double *re, double *im)
{
    size_t i;
    double r = 0.0, q = 0.0;

    for (i = 0u; i < n; i++) {
        size_t m = (bin * i) % n;

        /* exp(-j 2 pi bin i / n) = cos - j sin */
        r += REF[i] * TC[m];
        q -= REF[i] * TS[m];
    }
    *re = r;
    *im = q;
}

/* error against the double DFT, normalized by the input's L1 norm: silent bins still get
   a useful absolute limit */
static void check_spectrum(size_t n, const ce_cplx *actual, const size_t *bins, int nbins, double *max_err)
{
    double scale = 0.0, re, im, e, dr, di;
    size_t i;
    int b;

    for (i = 0u; i < n; i++)
        scale += d_abs(REF[i]);
    CHECK(scale > 0.0);
    for (b = 0; b < nbins; b++) {
        size_t bin = bins ? bins[b] : (size_t)b;

        ref_bin(n, bin, &re, &im);
        dr = (double)actual[bin].re - re;
        di = (double)actual[bin].im - im;
        e = d_sqrt(dr * dr + di * di) / scale;
        CHECK(e < 1.0);
        if (e > *max_err)
            *max_err = e;
    }
}

static const size_t BINS1024[16] = { 0, 1, 2, 3, 5, 100, 113, 217, 255, 256, 257, 511, 512, 513, 900, 1023 };

static double sample(int signal, size_t i, size_t size, p_u32 *noise)
{
    double n = (double)size;

    switch (signal) {
    case 0: return 1.0;
    case 1: return i == size / 3u ? 1.0 : 0.0;
    case 2: return (i % 2u) ? -1.0 : 1.0;
    case 3: return d_sin(TWO_PI * 3.0 * (double)i / n + 0.37);
    case 4: return d_cos(TWO_PI * 5.25 * (double)i / n) + 0.01 * d_sin(TWO_PI * 1.5 * (double)i / n);
    default:
        *noise = *noise * 1664525u + 1013904223u;
        return (double)(*noise >> 8) / 8388608.0 - 1.0;
    }
}

static void transform_precision(void)
{
    static const size_t sizes[3] = { 16, 64, FFT_SIZE };
    static const double amps[3] = { 1e-4, 1.0, 4095.0 };
    double max_err = 0.0;
    int si, signal, ai;
    size_t i;
    p_u32 noise;

    for (si = 0; si < 3; si++) {
        size_t size = sizes[si];

        twiddles(size);
        for (signal = 0; signal < 6; signal++)
            for (ai = 0; ai < 3; ai++) {
                noise = 12345u;
                for (i = 0u; i < size; i++) {
                    IN[i] = (float)(amps[ai] * sample(signal, i, size, &noise));
                    REF[i] = (double)IN[i];       /* the same rounded input: only the transform */
                }
                CHECK(ce_fft(IN, OUT, size));
                if (size == FFT_SIZE)
                    check_spectrum(size, OUT, BINS1024, 16, &max_err);
                else
                    check_spectrum(size, OUT, 0, (int)size, &max_err);
            }
    }
    CHECK(max_err < 2e-6);
    t_mix_u32((p_u32)scaled(max_err));
    /* not a power of two */
    CHECK(!ce_fft(IN, OUT, 24u));
}

static void window_precision(void)
{
    static const double c[4][4] = {
        { 0.5, -0.5, 0.0, 0.0 },
        { 0.54, -0.46, 0.0, 0.0 },
        { 0.42, -0.5, 0.08, 0.0 },
        { 0.35875, -0.48829, 0.14128, -0.01168 }
    };
    static const unsigned sizes[4] = { 1u, 2u, 17u, FFT_SIZE };
    double max_err = 0.0, expected, e;
    int w, si, sym;
    unsigned i, size, j;

    for (w = 0; w < 4; w++)
        for (si = 0; si < 4; si++)
            for (sym = 0; sym < 2; sym++) {
                size = sizes[si];
                switch (w) {
                case 0:  ce_fft_hann(IN, size, sym); break;
                case 1:  ce_fft_hamming(IN, size, sym); break;
                case 2:  ce_fft_blackman(IN, size, sym); break;
                default: ce_fft_blackmanharris(IN, size, sym); break;
                }
                for (i = 0u; i < size; i++) {
                    expected = size == 1u ? 1.0 : 0.0;
                    if (size > 1u)
                        for (j = 0u; j < 4u; j++)
                            expected += c[w][j] * d_cos(TWO_PI * (double)i * (double)j /
                                                        (double)(sym ? size - 1u : size));
                    CHECK(ce_fisfinite(IN[i]));
                    e = d_abs((double)IN[i] - expected);
                    if (e > max_err)
                        max_err = e;
                }
            }
    /* absolute error also protects the near-zero ends of the windows (rusEFI: 5e-7) */
    CHECK(max_err < 5e-7);
    t_mix_u32((p_u32)scaled(max_err));
    ce_fft_rectwin(IN, 4u);
    near_f(IN[3], 1.0f, 0.0f);
}

/* rusEFI's FastSqrtAgainstDoubleSqrt, for ce_fsqrt in the place of fast_sqrt */
static void sqrt_precision(void)
{
    double max_err = 0.0, e, expected;
    int exponent, mantissa, k;
    float input, actual;
    ce_cplx z;

    z.re = 0.0f;
    z.im = 0.0f;
    near_f(ce_fft_amplitude(z), 0.0f, 0.0f);
    /* a dense mantissa sweep across small signals through squared ADC-scale bins;
       negative inputs, subnormals and overflow are outside this amplitude domain */
    for (exponent = -40; exponent <= 48; exponent++)
        for (mantissa = 0; mantissa < 256; mantissa++) {
            input = 1.0f + (float)mantissa / 256.0f;
            for (k = 0; k < exponent; k++)
                input *= 2.0f;
            for (k = 0; k > exponent; k--)
                input *= 0.5f;
            expected = d_sqrt((double)input);
            actual = ce_fsqrt(input);
            CHECK(ce_fisfinite(actual));
            e = d_abs((double)actual / expected - 1.0);
            if (e > max_err)
                max_err = e;
        }
    /* rusEFI's fast_sqrt peaks around 1.006e-4; leave its margin as the limit */
    CHECK(max_err < 1.1e-4);
    CHECK(max_err < 5e-7);                 /* and ce_fsqrt is much closer */
    t_mix_u32((p_u32)scaled(max_err));
}

/* TEST(FftPrecision, WindowedAdcSpectrumAndAmplitude) */
static void adc_spectrum(void)
{
    static float W[FFT_SIZE];
    static p_u16 SAMP[FFT_SIZE];
    static const size_t bins[16] = { 0, 112, 113, 114, 216, 217, 218, 1, 2, 3, 500, 511, 512, 800, 1000, 1023 };
    static const size_t abins[7] = { 0, 112, 113, 114, 216, 217, 218 };
    const float ratio = 3.3f / 4095.0f, sensitivity = 0.75f;
    double max_err = 0.0, max_amp = 0.0, phase, window, re, im, expected, e;
    size_t i;
    int b;

    ce_fft_blackmanharris(W, FFT_SIZE, P_TRUE);
    for (i = 0u; i < FFT_SIZE; i++) {
        /* a strong off-bin component plus a weaker coherent tone, with ADC bias */
        SAMP[i] = (p_u16)(2048.0 + 1500.0 * d_sin(TWO_PI * 113.25 * (double)i / (double)FFT_SIZE) +
                          30.0 * d_cos(TWO_PI * 217.0 * (double)i / (double)FFT_SIZE));
        phase = TWO_PI * (double)i / (double)(FFT_SIZE - 1u);
        window = 0.35875 - 0.48829 * d_cos(phase) + 0.14128 * d_cos(2.0 * phase) -
                 0.01168 * d_cos(3.0 * phase);
        REF[i] = (double)SAMP[i] * (double)ratio * (double)sensitivity * window;
    }
    twiddles(FFT_SIZE);
    CHECK(ce_fft_adc(W, ratio, sensitivity, SAMP, OUT, FFT_SIZE));
    check_spectrum(FFT_SIZE, OUT, bins, 16, &max_err);
    CHECK(max_err < 2e-6);
    t_mix_u32((p_u32)scaled(max_err));

    for (b = 0; b < 7; b++) {
        float actual = ce_fft_amplitude(OUT[abins[b]]);

        ref_bin(FFT_SIZE, abins[b], &re, &im);
        expected = d_sqrt(re * re + im * im);
        CHECK(ce_fisfinite(actual));
        e = d_abs((double)actual / expected - 1.0);
        if (e > max_amp)
            max_amp = e;
    }
    CHECK(max_amp < 2e-4);
    t_mix_u32((p_u32)scaled(max_amp));
    /* the filtered variant: a pass-through filter gives the same spectrum */
    {
        ce_biquad pass;
        static ce_cplx OUT2[FFT_SIZE];

        ce_biquad_init(&pass);
        CHECK(ce_fft_adc_filtered(&pass, W, ratio, sensitivity, SAMP, OUT2, FFT_SIZE));
        for (i = 0u; i < FFT_SIZE; i++)
            if (ce_fabs(OUT2[i].re - OUT[i].re) > 1e-3f || ce_fabs(OUT2[i].im - OUT[i].im) > 1e-3f)
                break;
        EQ(i, FFT_SIZE);
    }
}

void test_dspk(void)
{
    biquad_tests();
    trig_tests();
    transform_precision();
    window_precision();
    sqrt_precision();
    adc_spectrum();
}
