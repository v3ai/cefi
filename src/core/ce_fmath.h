/* ce_fmath.h - single-precision helpers for code translated from rusEFI (universal C).
 *
 * rusEFI does its controller, table and sensor math in float. These helpers let that
 * math be translated while the host build and the Cortex-M4 build stay bit-identical
 * (docs/PORTING.md, "Floating point"):
 *   - every function uses only + - * / and comparisons, which IEEE 754 rounds the same
 *     everywhere, in a fixed order; no C library math (sqrtf, expf, ... are C99 and
 *     differ between C libraries);
 *   - conversions to integers clamp, because an out-of-range conversion is undefined
 *     behaviour, and map NaN to a fixed value.
 * Accuracy: ce_fsqrt, ce_fexp and ce_flog are within a few units in the last place
 * (relative error below 1e-6); they are not always correctly rounded.
 */
#ifndef CE_FMATH_H
#define CE_FMATH_H

#include "port.h"

/* 1 when x is NaN. (x != x is the classic test; this form also passes -Wfloat-equal.) */
p_bool ce_fisnan(float x);
/* 1 when x is neither NaN nor an infinity. */
p_bool ce_fisfinite(float x);

float ce_fabs(float x);
float ce_fmin(float a, float b);            /* NaN in a or b gives the other one */
float ce_fmax(float a, float b);
/* x limited to [lo, hi]; NaN gives lo. */
float ce_fclamp(float x, float lo, float hi);

/* Float to integer, towards zero (as a C cast), clamped to the type's range; NaN gives 0. */
p_s32 ce_f2i(float x);
p_u32 ce_f2u(float x);                       /* negatives give 0 */
/* Same, rounded to nearest, halves away from zero. */
p_s32 ce_f2i_round(float x);

/* rusEFI tanf_taylor (libfirmware rusefi_math.cpp): tan for x in [0, pi/2 - 0.01), error under 0.1%;
   the biquad filters (ce_biquad.h, the sensors and the Lua Biquad class) use it */
float ce_tanf_taylor(float x);

/* Square root. x <= 0 or NaN gives 0; +infinity gives +infinity. */
float ce_fsqrt(float x);
/* e to the x. x below -87 gives 0, above 88 gives exp(88) (about 1.65e38); NaN gives 0. */
float ce_fexp(float x);
/* Natural logarithm. x <= 0 gives -FLT_MAX, NaN gives 0, +infinity gives +infinity. */
float ce_flog(float x);
/* x to the y, for x > 0 (exp(y * log(x))). x <= 0 or NaN gives 0. */
float ce_fpow(float x, float y);

#endif
