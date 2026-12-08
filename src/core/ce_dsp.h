/* ce_dsp.h - the signal processing of rusEFI's software knock: biquad filter, FFT with
 * windows, and the float sine, cosine and log10 they need (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/util/math/biquad.{h,cpp}                 ce_biquad_*
 *   firmware/libfirmware/util/src/rusefi_math.cpp     tanf_taylor
 *   firmware/controllers/sensors/impl/fft/fft.{h,hpp} ce_fft_*
 *
 * Single precision, + - * / only (docs/PORTING.md): sinf, cosf and log10f of the C
 * library are replaced by ce_dsp_sinf, ce_dsp_cosf and ce_dsp_db10 (Cody-Waite range
 * reduction, Taylor series; within a few units in the last place). std::complex<float>
 * is ce_cplx. Deviations (also at the code): rusEFI's criticalError on a filter
 * frequency outside the stable range is a return value of -1 (the filter is left as it
 * was); fast_sqrt (an inverse square root trick through a union, 1e-4 accurate) is
 * ce_fsqrt, which is exact to a few ulp and has no type punning. */
#ifndef CE_DSP_H
#define CE_DSP_H

#include "port.h"

P_BEGIN_DECLS

/* float sin / cos of x in radians; 0 for NaN, infinities and |x| above 1e6. Accurate up to
   about 1e5 (the arguments here stay below 20). */
float ce_dsp_sinf(float x);
float ce_dsp_cosf(float x);
/* 10 log10 x (decibels of a power) for x > 0, as ln(x) * 10 / ln(10); -1e30 for x <= 0 or
   NaN (log10f gives -inf there; the callers clamp) */
float ce_dsp_db10(float x);
/* rusEFI: tanf_taylor: tan for [0, pi/2 - 0.01), error below 0.1% */
float ce_dsp_tanf_taylor(float x);

/* ------------------------------------------------------------ biquad */

typedef struct ce_biquad {
    float a0, a1, a2, b1, b2;
    float z1, z2;
} ce_biquad;

/* a pass-through */
void ce_biquad_init(ce_biquad *b);
void ce_biquad_reset(ce_biquad *b);
/* the state for a constant input, so there is no step when samples begin */
void ce_biquad_cook_steady(ce_biquad *b, float steady_input);
/* the filter designs return 0, or -1 if the sampling frequency is not between 2.5 and
   1000 times the frequency (rusEFI: criticalError); the filter then stays as it was */
int ce_biquad_bandpass(ce_biquad *b, float sampling_hz, float center_hz, float q);
int ce_biquad_lowpass(ce_biquad *b, float sampling_hz, float cutoff_hz, float q);
int ce_biquad_highpass(ce_biquad *b, float sampling_hz, float cutoff_hz, float q);
/* rusEFI's default Q for the low and high pass: the largest without overshoot in time */
#define CE_BIQUAD_Q_DEFAULT 0.54f
float ce_biquad_filter(ce_biquad *b, float input);

/* ------------------------------------------------------------ FFT */

typedef struct ce_cplx {
    float re, im;
} ce_cplx;

/* In-place radix-2 transforms into out, n a power of two; return 0 if n is not. */
p_bool ce_fft(const float *data_in, ce_cplx *data_out, size_t n);
/* ADC counts to volts (ratio), times sensitivity and the window w, then transformed */
p_bool ce_fft_adc(const float *w, float ratio, float sensitivity, const p_u16 *data_in,
                  ce_cplx *data_out, size_t n);
/* the same through the band-pass filter first */
p_bool ce_fft_adc_filtered(ce_biquad *filter, const float *w, float ratio, float sensitivity,
                           const p_u16 *data_in, ce_cplx *data_out, size_t n);
/* magnitude of a bin (rusEFI: fft::amplitude, with fast_sqrt) */
float ce_fft_amplitude(ce_cplx c);

/* window functions; symmetric: n - 1 as the period (sflag) */
void ce_fft_rectwin(float *w, unsigned n);
void ce_fft_hann(float *w, unsigned n, p_bool symmetric);
void ce_fft_hamming(float *w, unsigned n, p_bool symmetric);
void ce_fft_blackman(float *w, unsigned n, p_bool symmetric);
void ce_fft_blackmanharris(float *w, unsigned n, p_bool symmetric);

P_END_DECLS

#endif /* CE_DSP_H */
