/* ce_tinymt.h - TinyMT32 random numbers from rusEFI (universal C).
 * Translated from rusEFI firmware/util/tinymt32.c/.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * TinyMT: 3-clause BSD, (C) 2011 Mutsuo Saito and Makoto Matsumoto, Hiroshima University and The
 * University of Tokyo. Only integer arithmetic and + - * on floats, so host and Cortex-M4 results
 * are bit-identical. The users: the Lua random() (ce_lua.c); later the launch control and the
 * actuators (the merge playbook, section 4). */
#ifndef CE_TINYMT_H
#define CE_TINYMT_H

#include "port.h"

P_BEGIN_DECLS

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

P_END_DECLS

#endif /* CE_TINYMT_H */
