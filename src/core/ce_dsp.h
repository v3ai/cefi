/* ce_dsp.h - small numeric helpers from rusEFI: TinyMT32 random numbers, biquad filter,
 * exponential average, CRC-8 (Honda K), tan() Taylor approximation (universal C).
 *
 * Translated from rusEFI at 4185dc5: firmware/util/tinymt32.c/.h, firmware/util/math/
 * biquad.cpp/.h, exp_average.h, crc8hondak.cpp/.h and libfirmware/util/src/rusefi_math.cpp
 * (tanf_taylor), (C) rusEFI contributors, GPL v3. TinyMT: 3-clause BSD, (C) 2011 Mutsuo
 * Saito and Makoto Matsumoto, Hiroshima University and The University of Tokyo.
 * Only + - * / and comparisons on floats, so host and Cortex-M4 results are bit-identical.
 */
#ifndef CE_DSP_H
#define CE_DSP_H

#include "port.h"

P_BEGIN_DECLS

/* ================================================================ TinyMT32 */
typedef struct ce_tinymt {
    p_u32 status[4];
    p_u32 mat1, mat2, tmat;
} ce_tinymt;

/* TinyMT's reference parameter set (the one its published check output uses) */
#define CE_TINYMT_MAT1 0x8f7011eeUL
#define CE_TINYMT_MAT2 0xfc78ff1fUL
#define CE_TINYMT_TMAT 0x3793fdffUL

void ce_tinymt_set_params(ce_tinymt *r, p_u32 mat1, p_u32 mat2, p_u32 tmat);
/* tinymt32_init: the caller sets mat1/mat2/tmat first (ce_tinymt_set_params). NOTE: rusEFI's
   launch control and Lua hooks never set them (a zero-initialised static), so their sequence
   uses zero parameters; ce_tinymt_init_rusefi reproduces exactly that. */
void ce_tinymt_init(ce_tinymt *r, p_u32 seed);
void ce_tinymt_init_by_array(ce_tinymt *r, const p_u32 *init_key, int key_length);
void ce_tinymt_init_rusefi(ce_tinymt *r, p_u32 seed);

p_u32 ce_tinymt_u32(ce_tinymt *r);          /* tinymt32_generate_uint32 */
float ce_tinymt_float(ce_tinymt *r);        /* tinymt32_generate_float: 0 <= r < 1, 24 bits */
/* Deviation: rusEFI builds these three by writing IEEE bits through a union; cefi gets the
   same values arithmetically (1 + m * 2^-23), without type punning. */
float ce_tinymt_float12(ce_tinymt *r);      /* 1 <= r < 2 */
float ce_tinymt_float01(ce_tinymt *r);      /* 0 <= r < 1 */
float ce_tinymt_float_oo(ce_tinymt *r);     /* 0 < r < 1 */
/* tinymt32_generate_floatOC (0 < r <= 1); like rusEFI it advances the state twice */
float ce_tinymt_float_oc(ce_tinymt *r);
/* not translated: tinymt32_generate_32double (no double precision in the core) */

/* ================================================================ biquad filter */
typedef struct ce_biquad {
    float a0, a1, a2, b1, b2;
    float z1, z2;
} ce_biquad;
void  ce_biquad_init(ce_biquad *b);                 /* Biquad(): pass through, state cleared */
void  ce_biquad_reset(ce_biquad *b);
float ce_biquad_filter(ce_biquad *b, float input);
void  ce_biquad_cook_steady_state(ce_biquad *b, float steady_state_input);
/* The configure functions return 1, or 0 where rusEFI raises a critical error (sampling
   frequency not within 2.5x..1000x of the cutoff, NaN included): the coefficients are then
   left unchanged. */
#define CE_BIQUAD_DEFAULT_Q 0.54f               /* rusEFI's default Q */
int ce_biquad_lowpass(ce_biquad *b, float sampling_hz, float cutoff_hz, float q);
int ce_biquad_highpass(ce_biquad *b, float sampling_hz, float cutoff_hz, float q);
int ce_biquad_bandpass(ce_biquad *b, float sampling_hz, float center_hz, float q);

/* tanf_taylor: valid for [0, pi/2 - 0.01), error below 0.1 % */
float ce_ftan_taylor(float x);

/* ================================================================ exponential average */
typedef struct ce_expavg {
    float current, alpha;
} ce_expavg;
void  ce_expavg_reset(ce_expavg *e);                /* current 0, smoothing factor 0.5 */
void  ce_expavg_init(ce_expavg *e, int length);     /* smoothing factor 2 / (length + 1) */
void  ce_expavg_set_alpha(ce_expavg *e, float alpha);
float ce_expavg_average(ce_expavg *e, float value);
/* the first value (current exactly 0) is taken as is */
float ce_expavg_init_or_average(ce_expavg *e, float value);

/* ================================================================ CRC-8, Honda K */
/* poly 0x1d reflected (0xb8), init 0xff, xorout 0xff; the CRC of "123456789" is 0x68 */
p_u8 ce_crc8_hondak(const p_u8 *data, unsigned long len);

P_END_DECLS

#endif /* CE_DSP_H */
