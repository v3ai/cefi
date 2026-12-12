/* ce_thelp.c - rusEFI's default-axis builders (universal C), see ce_thelp.h. */
#include "ce_thelp.h"
#include "ce_fmath.h"

/* efiRound(value, precision) without a negative zero (fixNegativeZero) */
static float efi_round(float value, float precision)
{
    float r = (float)ce_f2i_round(value / precision) * precision;
    return r + 0.0f;                              /* -0.0f + 0.0f is +0.0f */
}

void ce_set_linear(float *a, int n, float from, float to, float precision)
{
    int i;
    for (i = 0; i < n; i++) {
        /* interpolateMsg("setLinearCurve", 0, from, n - 1, to, i); a single entry is `from` */
        float v = n > 1 ? from + (to - from) * (float)i / (float)(n - 1) : from;
        a[i] = efi_round(v, precision);
    }
}

void ce_set_rpm_bin(float *a, int n, float idle_rpm, float top_rpm)
{
    int i, step;
    if (n < 1)
        return;                                   /* rusEFI only passes n >= 2 */
    a[0] = idle_rpm - 150.0f;                     /* special handling of the first two cells */
    if (n > 2) {
        step = ce_f2i(efi_round((top_rpm - idle_rpm) / (float)(n - 2), 50.0f) - 150.0f);
        for (i = 1; i < n - 1; i++)
            a[i] = idle_rpm + (float)(step * (i - 1));
    }
    a[n - 1] = top_rpm;
}

void ce_set_rpm_table_bin(float *a, int n)
{
    ce_set_rpm_bin(a, n, 800.0f, 7000.0f);        /* DEFAULT_RPM_AXIS_HIGH_VALUE */
}
