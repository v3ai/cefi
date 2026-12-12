/* ce_biquad.h - the rusEFI Biquad filter (universal C).
 * Translated from rusEFI firmware/util/math/biquad.{h,cpp} at 4185dc5, (C) rusEFI contributors, GPL v3.
 * One implementation for the sensors (ce_sens.h), the Lua Biquad class and every later user (the
 * throttle model's high-pass, the ADC low-pass). It uses ce_tanf_taylor (ce_fmath.h), as rusEFI
 * uses tanf_taylor.
 *
 * Deviation (the throttle model's check, kept by every user): a configure call also refuses a
 * sampling rate, a frequency or a Q that is not above 0 (rusEFI accepts 0 and divides 0 by 0, and
 * divides by Q = 0 in K / Q). A refused call returns -1 and leaves the filter unchanged (rusEFI:
 * criticalError). */
#ifndef CE_BIQUAD_H
#define CE_BIQUAD_H

#include "port.h"

P_BEGIN_DECLS

typedef struct ce_biquad {
    float a0, a1, a2, b1, b2, z1, z2;
} ce_biquad;

void  ce_biquad_init(ce_biquad *q);                          /* pass-through, state 0 */
void  ce_biquad_reset(ce_biquad *q);                         /* state 0 */
/* configureLowpass with Q = 0.54 (rusEFI's default, the largest without overshoot); 0 on success, -1
   when the frequencies are not usable: the sampling rate must be 2.5 to 1000 times the cutoff */
int   ce_biquad_lowpass(ce_biquad *q, float sampling_hz, float cutoff_hz);
int   ce_biquad_lowpass_q(ce_biquad *q, float sampling_hz, float cutoff_hz, float Q);
int   ce_biquad_highpass(ce_biquad *q, float sampling_hz, float cutoff_hz, float Q);
int   ce_biquad_bandpass(ce_biquad *q, float sampling_hz, float center_hz, float Q);
float ce_biquad_filter(ce_biquad *q, float in);
/* the state of a filter that has been fed `steady_input` for ever */
void  ce_biquad_cook_steady_state(ce_biquad *q, float steady_input);

P_END_DECLS

#endif /* CE_BIQUAD_H */
