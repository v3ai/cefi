/* ce_tab.c - interpolation on the tune's own tables (universal C). See ce_tab.h. */
#include "ce_tab.h"

/* rusEFI's linterp */
static float linterp(float low, float high, float frac)
{
    return high * frac + low * (1.0f - frac);
}

/* The bin of value v (rusEFI priv::getBin): bins[*idx] <= v < bins[*idx + 1] with the
   fraction between them, the first bin below, the last interval at 1.0 above. */
#define CE_DEF_BIN(bn) \
void ce_tab_bin_##bn(const ce_ct_##bn *b, float bm, int n, float v, int *idx, float *frac) \
{ \
    int i; \
    float lo, hi; \
    *idx = 0; \
    *frac = 0.0f; \
    v = v * bm;                                  /* scaled once, as rusEFI does */ \
    if (n < 2 || (!(v < 0.0f) && !(v >= 0.0f))) \
        return;                                  /* too few bins, or NaN */ \
    if (v <= (float)b[0]) \
        return; \
    if (v >= (float)b[n - 1]) { \
        *idx = n - 2; \
        *frac = 1.0f; \
        return; \
    } \
    for (i = 0; i < n - 1; i++) \
        if ((float)b[i + 1] > v) \
            break; \
    if (i >= n - 1) {                            /* only with bins that are NaN */ \
        *idx = n - 2; \
        return; \
    } \
    /* b[i] <= v < b[i + 1], also when the bins do not ascend, so the width is above 0 */ \
    lo = (float)b[i]; \
    hi = (float)b[i + 1]; \
    *idx = i; \
    *frac = (v - lo) / (hi - lo); \
}

CE_DEF_BIN(s08)
CE_DEF_BIN(u08)
CE_DEF_BIN(s16)
CE_DEF_BIN(u16)
CE_DEF_BIN(u32)
CE_DEF_BIN(f32)

/* rusEFI interpolate3d(table[ny][nx], rowBins, y, colBins, x) */
#define CE_DEF_TAB2(zn, xn, yn) \
float ce_tab2_##zn##_##xn##_##yn(const ce_ct_##zn *z, float zs, const ce_ct_##xn *xb, float xm, \
                                 int nx, const ce_ct_##yn *yb, float ym, int ny, float x, float y) \
{ \
    int r, c; \
    float rf, cf, ll, ul, lr, ur; \
    if (nx < 2 || ny < 2) \
        return nx > 0 && ny > 0 ? (float)z[0] * zs : 0.0f; \
    ce_tab_bin_##yn(yb, ym, ny, y, &r, &rf); \
    ce_tab_bin_##xn(xb, xm, nx, x, &c, &cf); \
    ll = (float)z[r * nx + c] * zs; \
    ul = (float)z[(r + 1) * nx + c] * zs; \
    lr = (float)z[r * nx + c + 1] * zs; \
    ur = (float)z[(r + 1) * nx + c + 1] * zs; \
    return linterp(linterp(ll, ul, rf), linterp(lr, ur, rf), cf); \
}

/* rusEFI interpolate2d(value, bins, values) */
#define CE_DEF_CURVE(bn, vn) \
float ce_curve_##bn##_##vn(const ce_ct_##bn *bins, float bm, const ce_ct_##vn *vals, float vs, \
                           int n, float x) \
{ \
    int i; \
    float f; \
    if (n < 2) \
        return n > 0 ? (float)vals[0] * vs : 0.0f; \
    ce_tab_bin_##bn(bins, bm, n, x, &i, &f); \
    return linterp((float)vals[i] * vs, (float)vals[i + 1] * vs, f); \
}

CE_TAB2_ALL(CE_DEF_TAB2)
CE_CURVE_ALL(CE_DEF_CURVE)
