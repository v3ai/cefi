/* test_fmath.c - single-precision helpers (ce_fmath). The results' bits go into the
 * digest, so `./build.sh armtest` also proves the host and the Cortex-M4 FPU give
 * bit-identical floats. */
#include <string.h>
#include "t.h"
#include "ce_fmath.h"

/* float <-> bits; only where float and p_u32 are both 4 bytes (IEEE on every target
   cefi builds for). Elsewhere the bit-level checks are skipped. */
#define BITS_OK (sizeof(float) == 4 && sizeof(p_u32) == 4)

static float from_bits(p_u32 u)
{
    float f = 0.0f;
    if (BITS_OK)
        memcpy(&f, &u, 4);
    return f;
}

static void mix_f(float f)
{
    p_u32 u = 0;
    if (BITS_OK) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

/* |got - want| <= tol * |want| */
static int rel(float got, float want, float tol)
{
    return ce_fabs(got - want) <= tol * ce_fabs(want);
}

#define REL(got, want, tol) t_check(rel((got), (want), (tol)), #got, __FILE__, __LINE__)

static void conversions(void)
{
    float nan_f = from_bits(0x7FC00000UL), inf_f = from_bits(0x7F800000UL);

    EQ(ce_f2i(1.9f), 1);
    EQ(ce_f2i(-1.9f), -1);
    EQ(ce_f2i(3.0e9f), 2147483647L);
    EQ(ce_f2i(-3.0e9f), -2147483647L - 1L);
    EQ(ce_f2i(-2147483648.0f), -2147483647L - 1L);
    EQ(ce_f2i(2147483520.0f), 2147483520L);    /* largest float below 2^31 */
    EQ(ce_f2u(-5.0f), 0);
    EQ(ce_f2u(5.7f), 5);
    CHECK(ce_f2u(5.0e9f) == (p_u32)4294967295UL);
    EQ(ce_f2i_round(2.5f), 3);
    EQ(ce_f2i_round(-2.5f), -3);
    EQ(ce_f2i_round(2.49999976f), 2);
    EQ(ce_f2i_round(0.49999997f), 0);           /* x + 0.5 would round this up to 1 */
    EQ(ce_f2i_round(-0.5f), -1);
    EQ(ce_f2i_round(8388609.0f), 8388609L);     /* above 2^23: already whole */
    EQ(ce_f2i_round(3.0e9f), 2147483647L);
    if (BITS_OK) {
        CHECK(ce_fisnan(nan_f));
        CHECK(!ce_fisnan(inf_f));
        CHECK(!ce_fisfinite(inf_f));
        CHECK(!ce_fisfinite(nan_f));
        CHECK(ce_fisfinite(-3.0e38f));
        EQ(ce_f2i(nan_f), 0);
        EQ(ce_f2u(nan_f), 0);
        EQ(ce_f2i_round(nan_f), 0);
        EQ(ce_f2i(inf_f), 2147483647L);
        EQ(ce_f2i(-inf_f), -2147483647L - 1L);
        EQ(ce_f2i_round(nan_f * 1.0f), 0);
        CHECK(!(ce_fclamp(nan_f, 1.0f, 2.0f) < 1.0f) && !(ce_fclamp(nan_f, 1.0f, 2.0f) > 1.0f));
        CHECK(!(ce_fmin(nan_f, 3.0f) < 3.0f) && !(ce_fmin(nan_f, 3.0f) > 3.0f));
        CHECK(!(ce_fmax(4.0f, nan_f) < 4.0f) && !(ce_fmax(4.0f, nan_f) > 4.0f));
        EQ(ce_f2i(ce_fsqrt(nan_f)), 0);
        EQ(ce_f2i(ce_fexp(nan_f)), 0);
        EQ(ce_f2i(ce_flog(nan_f)), 0);
        CHECK(ce_fsqrt(inf_f) > 3.0e38f);
        CHECK(ce_flog(inf_f) > 3.0e38f);
    }
    EQ(ce_f2i(ce_fclamp(5.0f, 1.0f, 2.0f)), 2);
    EQ(ce_f2i(ce_fclamp(-5.0f, 1.0f, 2.0f)), 1);
    EQ(ce_f2i(ce_fabs(-7.5f) * 2.0f), 15);
    EQ(ce_f2i(ce_fmin(3.0f, -4.0f)), -4);
    EQ(ce_f2i(ce_fmax(3.0f, -4.0f)), 3);
}

static void functions(void)
{
    float x;
    int i, ok;

    /* reference values from double-precision libm */
    REL(ce_fsqrt(2.0f), 1.41421356f, 2.4e-7f);
    REL(ce_fsqrt(1.0e-20f), 1.0e-10f, 2.4e-7f);
    REL(ce_fsqrt(3.0e38f), 1.73205081e19f, 2.4e-7f);
    /* a subnormal input: 1.0e-40f is stored as 9.9999461e-41 */
    REL(ce_fsqrt(1.0e-40f), 9.99997305e-21f, 2.4e-7f);
    EQ(ce_f2i(ce_fsqrt(-4.0f)), 0);
    EQ(ce_f2i(ce_fsqrt(0.0f)), 0);

    REL(ce_fexp(1.0f), 2.71828183f, 3.6e-7f);
    REL(ce_fexp(-1.0f), 0.367879441f, 3.6e-7f);
    REL(ce_fexp(0.5f), 1.64872127f, 3.6e-7f);
    REL(ce_fexp(10.0f), 22026.4658f, 3.6e-7f);
    REL(ce_fexp(-10.0f), 4.53999298e-5f, 3.6e-7f);
    REL(ce_fexp(20.0f), 485165195.0f, 3.6e-7f);
    REL(ce_fexp(-20.0f), 2.06115362e-9f, 3.6e-7f);
    REL(ce_fexp(80.0f), 5.54062238e34f, 3.6e-7f);
    REL(ce_fexp(1000.0f), 1.65163625e38f, 3.6e-7f); /* clamped at exp(88) */
    REL(ce_fexp(0.0f), 1.0f, 1.0e-9f);
    EQ(ce_f2i(ce_fexp(-1000.0f) * 1.0e30f), 0);

    REL(ce_flog(2.0f), 0.693147181f, 3.6e-7f);
    REL(ce_flog(10.0f), 2.30258509f, 3.6e-7f);
    REL(ce_flog(0.5f), -0.693147181f, 3.6e-7f);
    REL(ce_flog(1000.0f), 6.90775528f, 3.6e-7f);
    REL(ce_flog(1.0e-6f), -13.8155106f, 3.6e-7f);
    REL(ce_flog(3.0e38f), 88.5968458f, 3.6e-7f);
    REL(ce_flog(1.5f), 0.405465108f, 3.6e-7f);
    CHECK(ce_fabs(ce_flog(1.0f)) < 1.0e-12f);
    CHECK(ce_flog(0.0f) < -3.0e38f);
    CHECK(ce_flog(-1.0f) < -3.0e38f);

    REL(ce_fpow(2.0f, 10.0f), 1024.0f, 1.2e-6f);
    REL(ce_fpow(10.0f, 0.5f), 3.16227766f, 1.2e-6f);
    REL(ce_fpow(0.5f, 3.0f), 0.125f, 1.2e-6f);
    REL(ce_fpow(3950.0f, -0.25f), 0.12613939f, 1.2e-6f);
    EQ(ce_f2i(ce_fpow(-2.0f, 2.0f)), 0);

    /* identities across the whole range, 1e-30 .. 1e30 */
    ok = 1;
    for (x = 1.0e-30f, i = 0; i < 600; i++, x *= 1.12201845f) {
        float r = ce_fsqrt(x), l = ce_flog(x);
        if (!rel(r * r, x, 6.0e-7f))
            ok = 0;
        /* exp(log x) can be no better than log x rounded: |log x| * 2^-24 more */
        if (l > -87.0f && l < 88.0f && !rel(ce_fexp(l), x, 3.6e-7f + ce_fabs(l) * 6.0e-8f))
            ok = 0;
    }
    CHECK(ok);
    /* exp is monotonic over the range it is used in */
    ok = 1;
    for (x = -20.0f, i = 0; i < 4000; i++, x += 0.01f)
        if (ce_fexp(x + 0.01f) < ce_fexp(x))
            ok = 0;
    CHECK(ok);

    /* the bits of a sweep: host and Cortex-M4 must agree exactly */
    for (i = 0; i < 1000; i++) {
        x = (float)i * 0.37f - 150.0f;
        mix_f(ce_fexp(x * 0.5f));
        mix_f(ce_flog(ce_fabs(x) + 0.001f));
        mix_f(ce_fsqrt(ce_fabs(x)));
        mix_f(ce_fpow(ce_fabs(x) + 1.0f, 0.3f));
        mix_f(x * 1.1f + 0.3f);          /* would differ if a multiply-add were fused */
        t_mix_u32((p_u32)ce_f2i_round(x * 13.7f));
    }
}

void test_fmath(void)
{
    conversions();
    functions();
}
