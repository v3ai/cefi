/* ce_fmath.c - single-precision helpers (universal C). See ce_fmath.h.
 * The exp and log reductions follow the classic fdlibm scheme (ln 2 split in a high
 * part with trailing zero bits and a low part); the polynomials are plain Taylor series,
 * short enough at the reduced ranges for single precision. */
#include <float.h>
#include "ce_fmath.h"

#define LN2_HI 0.693145751953125f    /* 0x3F317200: k * LN2_HI is exact for |k| < 512 */
#define LN2_LO 1.42860677e-6f        /* ln 2 - LN2_HI */
#define INV_LN2 1.44269502f

p_bool ce_fisnan(float x)
{
    return (x <= x) ? P_FALSE : P_TRUE;
}

p_bool ce_fisfinite(float x)
{
    return (x >= -FLT_MAX && x <= FLT_MAX) ? P_TRUE : P_FALSE;
}

float ce_fabs(float x)
{
    return x < 0.0f ? -x : x;
}

float ce_fmin(float a, float b)
{
    if (ce_fisnan(a))
        return b;
    if (ce_fisnan(b))
        return a;
    return b < a ? b : a;
}

float ce_fmax(float a, float b)
{
    if (ce_fisnan(a))
        return b;
    if (ce_fisnan(b))
        return a;
    return b > a ? b : a;
}

float ce_fclamp(float x, float lo, float hi)
{
    if (!(x >= lo))                  /* below, or NaN */
        return lo;
    if (x > hi)
        return hi;
    return x;
}

p_s32 ce_f2i(float x)
{
    if (ce_fisnan(x))
        return 0;
    if (x >= 2147483648.0f)          /* 2^31, exact in float */
        return (p_s32)2147483647L;
    if (x <= -2147483648.0f)
        return (p_s32)(-2147483647L - 1L);
    return (p_s32)x;
}

p_u32 ce_f2u(float x)
{
    if (!(x > 0.0f))                 /* negative, zero or NaN */
        return 0u;
    if (x >= 4294967296.0f)          /* 2^32 */
        return (p_u32)4294967295UL;
    return (p_u32)x;
}

p_s32 ce_f2i_round(float x)
{
    p_s32 t = ce_f2i(x);
    float f;

    if (ce_fisnan(x) || !(x > -2147483648.0f && x < 2147483648.0f))
        return t;
    /* x - t is exact: t is x without its fraction, and floats from 2^23 up have none */
    f = x - (float)t;
    if (f >= 0.5f && t < (p_s32)2147483647L)
        t++;
    else if (f <= -0.5f && t > (p_s32)(-2147483647L - 1L))
        t--;
    return t;
}

float ce_fsqrt(float x)
{
    float m = x, s = 1.0f, y;
    int i;

    if (!(x > 0.0f))
        return 0.0f;
    if (x > FLT_MAX)
        return x;
    /* x = m * 4^n with m in [1, 4); sqrt(x) = sqrt(m) * 2^n. Scaling by 4 is exact. */
    while (m >= 4.0f) {
        m *= 0.25f;
        s *= 2.0f;
    }
    while (m < 1.0f) {
        m *= 4.0f;
        s *= 0.5f;
    }
    /* Newton from above: (1 + m) / 2 >= sqrt(m), relative error at most 1/4,
       then 0.03, 4e-4, 7e-8 and below: five steps leave a margin */
    y = 0.5f * (1.0f + m);
    for (i = 0; i < 5; i++)
        y = 0.5f * (y + m / y);
    return y * s;
}

/* r * 2^k, by exact doublings and halvings */
static float scale2(float r, p_s32 k)
{
    while (k > 0) {
        r *= 2.0f;
        k--;
    }
    while (k < 0) {
        r *= 0.5f;
        k++;
    }
    return r;
}

float ce_fexp(float x)
{
    p_s32 k;
    float r, p;

    if (ce_fisnan(x) || x < -87.0f)
        return 0.0f;
    if (x > 88.0f)
        x = 88.0f;
    /* x = k ln2 + r, |r| <= ln2 / 2 */
    k = ce_f2i_round(x * INV_LN2);
    r = (x - (float)k * LN2_HI) - (float)k * LN2_LO;
    /* exp(r) to degree 7: the next term is below 6e-9 for |r| <= 0.35 */
    p = 1.0f + r * (1.0f + r * (0.5f + r * (0.166666672f + r * (0.0416666679f
        + r * (0.00833333377f + r * (0.00138888892f + r * 0.000198412701f))))));
    return scale2(p, k);
}

float ce_flog(float x)
{
    float m = x, s, s2, t;
    p_s32 e = 0;

    if (ce_fisnan(x))
        return 0.0f;
    if (!(x > 0.0f))
        return -FLT_MAX;
    if (x > FLT_MAX)
        return x;
    /* x = m * 2^e with m in [sqrt(1/2), sqrt(2)) */
    while (m >= 1.41421354f) {
        m *= 0.5f;
        e++;
    }
    while (m < 0.707106769f) {
        m *= 2.0f;
        e--;
    }
    /* log m = 2 atanh(s), s = (m - 1) / (m + 1), |s| <= 0.172: series to s^9 */
    s = (m - 1.0f) / (m + 1.0f);
    s2 = s * s;
    t = 2.0f * s * (1.0f + s2 * (0.333333343f + s2 * (0.200000003f + s2 * (0.142857149f
        + s2 * 0.111111112f))));
    return (float)e * LN2_HI + ((float)e * LN2_LO + t);
}

float ce_fpow(float x, float y)
{
    if (!(x > 0.0f) || ce_fisnan(y))
        return 0.0f;
    return ce_fexp(y * ce_flog(x));
}

float ce_tanf_taylor(float x)
{
    /* This exists because the "normal" tanf pulls in about 6 kB of code and tables. Only specified
       from [0, pi/2 - 0.01). */
    float x2 = x * x;
    float x3 = x2 * x;
    float x4 = x3 * x;
    float x5 = x4 * x;
    float x6 = x5 * x;
    float x8 = x6 * x2;
    float sin_val = x - (x3 / 6.0f) + (x5 / 120.0f);                                      /* 3 terms */
    float cos_val = 1.0f - (x2 / 2.0f) + (x4 / 24.0f) - (x6 / 720.0f) + (x8 / 40320.0f);   /* 5 terms */

    return sin_val / cos_val;
}
