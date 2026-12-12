/* ce_dsp.h - the signal processing of rusEFI's software knock: FFT with windows, and the
 * float sine, cosine and log10 they need (universal C). The biquad filter is ce_biquad.h and
 * tanf_taylor is ce_tanf_taylor (ce_fmath.h), shared with the sensors and Lua.
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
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
#include "ce_biquad.h"

P_BEGIN_DECLS

/* float sin / cos of x in radians; 0 for NaN, infinities and |x| above 1e6. Accurate up to
   about 1e5 (the arguments here stay below 20). */
float ce_dsp_sinf(float x);
float ce_dsp_cosf(float x);
/* 10 log10 x (decibels of a power) for x > 0, as ln(x) * 10 / ln(10); -1e30 for x <= 0 or
   NaN (log10f gives -inf there; the callers clamp) */
float ce_dsp_db10(float x);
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
