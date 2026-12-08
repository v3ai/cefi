/* ce_math.h - integer helpers shared by the engine core (universal C).
 *
 * Units used across the core (integers, so a host build and the Cortex-M4 build give
 * bit-identical results; floating point elsewhere only under docs/PORTING.md's rules):
 *   time      p_u32 microseconds, wrapping every 71.6 minutes; compare with ce_time_*
 *   angle     p_s32 centidegrees (1/100 degree) of the 720-degree engine cycle,
 *             0 = top dead centre of cylinder 1 on its compression stroke
 *   pressure  0.1 kPa       temperature  0.1 degC      voltage  mV
 *   percent   0.1 %         lambda       0.001         rpm      1 rpm
 */
#ifndef CE_MATH_H
#define CE_MATH_H

#include "port.h"

#if !P_HAS_64
#  error "cefi needs a 64-bit integer type (gcc, clang and MSVC all provide one)"
#endif

P_BEGIN_DECLS

#define CE_DEG(d)      ((p_s32)((d) * 100L))  /* whole degrees -> centidegrees */
#define CE_CYCLE       ((p_s32)72000L)       /* 720 degrees */
#define CE_REV         ((p_s32)36000L)       /* 360 degrees */

/* a*b/c rounded to nearest (halves away from zero). c must be > 0. Result clamped
   to the p_s32 range. Never uses `/` on a negative operand (C89 leaves its
   rounding to the implementation). */
p_s32 ce_muldiv(p_s32 a, p_s32 b, p_s32 c);
/* Unsigned n/d rounded to nearest, d > 0, result clamped to 0xFFFFFFFF. */
p_u32 ce_udiv_round(p_u64 n, p_u64 d);
/* a*b/c rounded to nearest, as ce_udiv_round(a*b, c) gives, but with a 32-bit division
   when a*b fits 32 bits (the 64-bit one is a library call of over a hundred
   instructions on a Cortex-M4). */
p_u32 ce_mul_div_round(p_u32 a, p_u32 b, p_u32 c);
p_s32 ce_clamp(p_s32 v, p_s32 lo, p_s32 hi);

/* Wrap an angle into [0, period). period > 0. */
p_s32 ce_wrap(p_s32 a, p_s32 period);

/* Time comparisons on the wrapping microsecond clock (valid for spans < 35 min). */
p_bool ce_time_before(p_u32 a, p_u32 b);         /* a strictly before b */
p_u32  ce_time_since(p_u32 now, p_u32 then);     /* now - then, modulo 2^32 */
p_u32  ce_time_age(p_u32 now, p_u32 then);       /* now - then, or 0 if then is after now */

/* Piecewise-linear lookup. xs must ascend; x outside the bins clamps to the ends. */
p_s32 ce_interp1(const p_s16 *xs, const p_s16 *ys, int n, p_s32 x);
/* Bilinear lookup in a table z[row][col] = z[ry * nx + cx], rows indexed by y. */
p_s32 ce_interp2(const p_s16 *xs, int nx, const p_s16 *ys, int ny, const p_s16 *z,
                 p_s32 x, p_s32 y);

/* CRC-32 (IEEE 802.3, reflected, as zlib and the TunerStudio protocol use). Pass
   0 as `crc` to start; feed the result back in to continue. */
p_u32 ce_crc32(p_u32 crc, const unsigned char *p, size_t n);

/* Little-/big-endian access to byte buffers. */
p_u32 ce_rd16le(const unsigned char *p);
p_s32 ce_rd16le_s(const unsigned char *p);
void  ce_wr16le(unsigned char *p, p_u32 v);
p_u32 ce_rd16be(const unsigned char *p);
void  ce_wr16be(unsigned char *p, p_u32 v);

P_END_DECLS

#endif /* CE_MATH_H */
