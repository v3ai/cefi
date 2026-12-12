/* t_f.c - float checks that match googletest's, so rusEFI's EXPECT_FLOAT_EQ / EXPECT_NEAR
 * lines translate one to one. EXPECT_FLOAT_EQ is "within 4 units in the last place";
 * the result's bits go into the digest (host and Cortex-M4 must agree). */
#include <string.h>
#include "t.h"
#include "ce_fmath.h"

#define BITS_OK (sizeof(float) == 4 && sizeof(p_u32) == 4)

static p_u32 bits(float f)
{
    p_u32 u = 0;
    if (BITS_OK)
        memcpy(&u, &f, 4);
    return u;
}

void tf_mix(float f)
{
    if (BITS_OK)
        t_mix_u32(bits(f));
}

/* googletest's FloatingPoint::AlmostEquals: sign-magnitude bits to a biased unsigned */
static p_u32 biased(float f)
{
    p_u32 u = bits(f);
    return (u & 0x80000000UL) ? (~u + 1u) : (u | 0x80000000UL);
}

void tf_eq(float got, float want, const char *what, const char *file, int line)
{
    int ok;
    tf_mix(got);
    if (ce_fisnan(got) || ce_fisnan(want)) {
        ok = 0;
    } else if (BITS_OK) {
        p_u32 a = biased(got), b = biased(want);
        p_u32 d = a >= b ? a - b : b - a;
        ok = d <= 4u;
    } else {
        ok = ce_fabs(got - want) <= 1e-6f * ce_fmax(1.0f, ce_fabs(want));
    }
    t_check(ok, what, file, line);
}

void tf_near(float got, float want, float tol, const char *what, const char *file, int line)
{
    tf_mix(got);
    t_check(!ce_fisnan(got) && ce_fabs(got - want) <= tol, what, file, line);
}
