/* test_tab.c - the F32 stored type (ce_f32_from_bits / ce_f32_to_bits / ce_dec_f and the field
 * codec on a float field) and ce_tab, the interpolation on the tune's own tables, against a
 * port of rusEFI's interpolate2d / interpolate3d (firmware/libfirmware/util/include/rusefi/
 * interpolation.h) on float arrays. Results of the table lookups go into the digest, so
 * `./build.sh armtest` also proves the Cortex-M4 FPU agrees with the host. */
#include <float.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_tab.h"
#include "ce_math.h"
#include "ce_ctl.h"
#include "p_util.h"

static p_u32 rng = 777u;

static p_u32 rnd(void)
{
    rng = (p_u32)(rng * 1664525UL + 1013904223UL);
    return rng >> 8;
}

static p_u32 bits_of(float f)
{
    p_u32 u;
    memcpy(&u, &f, 4);
    return u;
}

/* floats are compared by their bits (-Wfloat-equal; and 0.0 and -0.0 differ) */
static int same(float a, float b)
{
    return bits_of(a) == bits_of(b);
}

/* ---------------------------------------------------------------- F32 */

static void check_bits(p_u32 u)
{
    int ok = 0;
    float f = ce_f32_from_bits(u, &ok);

    if (!ok || bits_of(f) != u) {
        t_check(0, "ce_f32_from_bits is the float of the bits", __FILE__, __LINE__);
        return;
    }
    if (ce_f32_to_bits(f) != u)
        t_check(0, "ce_f32_to_bits(from_bits(u)) == u", __FILE__, __LINE__);
    else
        t_check(1, "f32 round trip", __FILE__, __LINE__);
}

/* the decimal parser against the C library's strtod, within one ulp */
static void check_dec(const char *s)
{
    float v = ce_dec_f(s), w = (float)strtod(s, NULL);
    p_u32 a = bits_of(v), b = bits_of(w);
    p_u32 d = a > b ? a - b : b - a;

    if (d > 1u)
        t_check(0, s, __FILE__, __LINE__);
    else
        t_check(1, "ce_dec_f", __FILE__, __LINE__);
}

void test_f32(void)
{
    static const p_u32 mans[] = { 0u, 1u, 2u, 3u, 0x7FFFFFu, 0x400000u, 0x2AAAAAu, 0x555555u,
                                  0x100000u, 0x000001u, 0x7FFFFEu, 0x123456u };
    unsigned e, m, s, k;
    p_u32 u;
    int ok;

    /* every exponent, with the corner mantissas and random ones, both signs */
    for (s = 0; s < 2; s++)
        for (e = 0; e < 255; e++) {
            for (m = 0; m < sizeof(mans) / sizeof(mans[0]); m++)
                check_bits((s << 31) | (e << 23) | mans[m]);
            for (k = 0; k < 20; k++)
                check_bits((s << 31) | (e << 23) | (rnd() & 0x7FFFFFu));
        }
    /* every subnormal that is a single bit, the first few hundred, random ones */
    for (k = 0; k < 23; k++) {
        check_bits(1u << k);
        check_bits(0x80000000u | (1u << k));
    }
    for (k = 1; k < 600; k++) {
        check_bits(k);
        check_bits(0x80000000u | k);
    }
    for (k = 0; k < 3000; k++) {
        check_bits(rnd() & 0x7FFFFFu);
        check_bits(0x007FFFFFu - (rnd() & 0xFFFu));
    }
    /* the extremes */
    EQ(bits_of(ce_f32_from_bits(0x00000001u, &ok)), 1);                 /* 2^-149 */
    CHECK(same(ce_f32_from_bits(0x7F7FFFFFu, &ok), FLT_MAX) && ok);
    CHECK(same(ce_f32_from_bits(0x00800000u, &ok), FLT_MIN) && ok);
    EQ(ce_f32_to_bits(FLT_MAX), 0x7F7FFFFFu);
    EQ(ce_f32_to_bits(-FLT_MAX), 0xFF7FFFFFu);
    EQ(ce_f32_to_bits(1.0f), 0x3F800000u);
    EQ(ce_f32_to_bits(-2.0f), 0xC0000000u);
    EQ(ce_f32_to_bits(0.5f), 0x3F000000u);
    EQ(ce_f32_to_bits(0.0f), 0u);
    EQ(ce_f32_to_bits(-0.0f), 0x80000000u);       /* -0 reads back as -0: no TunerStudio resync */
    /* floats that came out of arithmetic, not from bits */
    for (k = 0; k < 2000; k++) {
        float f = (float)(rnd() & 0xFFFFu) / (float)((rnd() & 0xFFFu) + 1u);
        u = ce_f32_to_bits(f);
        CHECK(u == bits_of(f));
        CHECK(same(ce_f32_from_bits(u, &ok), f) && ok);
    }
    /* NaN and Inf are refused */
    for (s = 0; s < 2; s++) {
        for (k = 0; k < 24; k++) {
            ok = 1;
            (void)ce_f32_from_bits((s << 31) | 0x7F800000u | (k == 0 ? 0u : 1u << (k - 1)), &ok);
            EQ(ok, 0);
        }
    }
    {
        volatile float big = 3.0e38f;       /* an overflow, not a division by zero: the sanitizer run has float-divide-by-zero */
        float inf = big * big, nan = inf - inf;
        EQ(ce_f32_to_bits(nan), 0);
        EQ(ce_f32_to_bits(inf), 0);
        EQ(ce_f32_to_bits(-inf), 0);
    }

    /* limits as the layout writes them */
    check_dec("0");
    check_dec("1");
    check_dec("-1200");
    check_dec("0.005");
    check_dec("0.001");
    check_dec("3.5");
    check_dec("-0.25");
    check_dec("2147483647");
    check_dec("1000000");
    check_dec("65.535");
    check_dec("12345.6789");
    check_dec("0.00001");
    check_dec("100.0");
    CHECK(same(ce_dec_f(""), 0.0f));

    /* the field codec on a float field (the layout has none yet: a synthetic one over the
       storage of a U32 member of a scratch tune) */
    {
        static ce_cfg c;
        ce_field f;
        ce_range r;
        unsigned char b[4];
        float v, nan, inf;
        volatile float big = 3.0e38f;       /* inf and NaN by overflow: the sanitizer run has float-divide-by-zero */

        memset(&f, 0, sizeof(f));
        f.name = "synthetic";
        f.type = "F32";
        f.scale = "1";
        f.lo = "-10";
        f.hi = "1000.5";
        f.page = 1;
        f.member = (p_u16)offsetof(ce_cfg, clt_resistance_1);
        f.ty = CE_T_F32;
        EQ(ce_type_size("F32"), 4);
        EQ(ce_ty_size(CE_T_F32), 4);
        ce_field_range(&f, &r);
        CHECK(r.on && r.f32);
        CHECK(same(r.flo, -10.0f) && same(r.fhi, 1000.5f));
        p_store_u32le(b, ce_f32_to_bits(123.25f));
        ce_field_dec(&c, &f, 0, b);
        CHECK(same(ce_field_getf(&c, &f, 0), 123.25f));
        memset(b, 0, sizeof(b));
        ce_field_enc(&c, &f, 0, b);
        EQ(p_load_u32le(b), ce_f32_to_bits(123.25f));
        CHECK(!ce_range_outside_f(&r, 123.25f));
        CHECK(!ce_range_outside_f(&r, -10.0f) && !ce_range_outside_f(&r, 1000.5f));
        CHECK(ce_range_outside_f(&r, -10.01f) && ce_range_outside_f(&r, 1000.51f));
        inf = big * big;
        nan = inf - inf;
        CHECK(ce_range_outside_f(&r, nan) && ce_range_outside_f(&r, inf));
        /* stored bytes: legal, out of range, NaN, Inf */
        p_store_u32le(b, ce_f32_to_bits(5.0f));
        CHECK(!ce_field_bytes_outside(&f, &r, b));
        p_store_u32le(b, ce_f32_to_bits(2000.0f));
        CHECK(ce_field_bytes_outside(&f, &r, b));
        p_store_u32le(b, 0x7FC00000u);
        CHECK(ce_field_bytes_outside(&f, &r, b));
        p_store_u32le(b, 0xFF800000u);
        CHECK(ce_field_bytes_outside(&f, &r, b));
        /* -0 written by TunerStudio is stored and read back unchanged */
        p_store_u32le(b, 0x80000000u);
        ce_field_dec(&c, &f, 0, b);
        memset(b, 0xAA, sizeof(b));
        ce_field_enc(&c, &f, 0, b);
        EQ(p_load_u32le(b), 0x80000000u);
        /* a page that carries NaN or Inf reads as +-FLT_MAX, which no F32 limit allows */
        p_store_u32le(b, 0x7FC00000u);
        ce_field_dec(&c, &f, 0, b);
        v = ce_field_getf(&c, &f, 0);
        CHECK(same(v, FLT_MAX) && ce_range_outside_f(&r, v));
        p_store_u32le(b, 0xFF800000u);
        ce_field_dec(&c, &f, 0, b);
        v = ce_field_getf(&c, &f, 0);
        CHECK(same(v, -FLT_MAX) && ce_range_outside_f(&r, v));
        /* a real integer field is unaffected */
        CHECK(same(ce_field_getf(&c, &ce_cfg_fields[0], 0), 0.0f));
    }
}

/* ---------------------------------------------------------------- ce_tab */

/* rusEFI's priv::getBin on float bins (copied, in C) */
static void ref_bin(const float *bins, int n, float value, int *idx, float *frac)
{
    int i;
    float low, high;

    *idx = 0;
    *frac = 0.0f;
    if (!(value < 0.0f) && !(value >= 0.0f))
        return;
    if (value <= bins[0])
        return;
    if (value >= bins[n - 1]) {
        *idx = n - 2;
        *frac = 1.0f;
        return;
    }
    for (i = 0; i < n - 1; i++)
        if (bins[i + 1] > value)
            break;
    low = bins[i];
    high = bins[i + 1];
    *idx = i;
    *frac = (value - low) / (high - low);
}

static float ref_lerp(float low, float high, float frac)
{
    return high * frac + low * (1 - frac);
}

static float ref_2d(float value, const float *bins, const float *vals, int n)
{
    int i;
    float f;

    ref_bin(bins, n, value, &i, &f);
    return ref_lerp(vals[i], vals[i + 1], f);
}

static float ref_3d(const float *t, const float *rb, int nr, float y, const float *cb, int nc, float x)
{
    int r, c;
    float rf, cf, ll, ul, lr, ur;

    ref_bin(rb, nr, y, &r, &rf);
    ref_bin(cb, nc, x, &c, &cf);
    ll = t[r * nc + c];
    ul = t[(r + 1) * nc + c];
    lr = t[r * nc + c + 1];
    ur = t[(r + 1) * nc + c + 1];
    return ref_lerp(ref_lerp(ll, ul, rf), ref_lerp(lr, ur, rf), cf);
}

static void mixf(float f)
{
    t_mix_u32(bits_of(f));
}

/* hand-checked values */
static void hand(void)
{
    static const p_u16 xb[] = { 0, 1000, 2000, 4000 };
    static const p_u8 yb[] = { 0, 50, 100 };
    static const p_s16 zs16[] = { 0, 10, 20, 30,  100, 110, 120, 130,  200, 210, 220, 230 };
    static const p_s8 cv[] = { 0, 100, 50 };
    static const p_u8 cb[] = { 0, 10, 20 };
    volatile float big = 3.0e38f;
    float nan = (big * big) - (big * big);

    /* a 4-column (x) by 3-row (y) table */
    CHECK(same(ce_tab2_s16_u16_u08(zs16, 1.0f, xb, 1.0f, 4, yb, 1.0f, 3, 0.0f, 0.0f), 0.0f));
    CHECK(same(ce_tab2_s16_u16_u08(zs16, 1.0f, xb, 1.0f, 4, yb, 1.0f, 3, 500.0f, 0.0f), 5.0f));
    CHECK(same(ce_tab2_s16_u16_u08(zs16, 1.0f, xb, 1.0f, 4, yb, 1.0f, 3, 0.0f, 25.0f), 50.0f));
    CHECK(same(ce_tab2_s16_u16_u08(zs16, 1.0f, xb, 1.0f, 4, yb, 1.0f, 3, 3000.0f, 75.0f), 175.0f));
    /* off scale: the corner cells */
    CHECK(same(ce_tab2_s16_u16_u08(zs16, 1.0f, xb, 1.0f, 4, yb, 1.0f, 3, -5.0f, -5.0f), 0.0f));
    CHECK(same(ce_tab2_s16_u16_u08(zs16, 1.0f, xb, 1.0f, 4, yb, 1.0f, 3, 9999.0f, 200.0f), 230.0f));
    /* NaN: the first cell */
    CHECK(same(ce_tab2_s16_u16_u08(zs16, 1.0f, xb, 1.0f, 4, yb, 1.0f, 3, nan, nan), 0.0f));
    /* scales: bin multipliers (counts per unit), value scales (units per count) */
    CHECK(same(ce_tab2_s16_u16_u08(zs16, 0.5f, xb, 2.0f, 4, yb, 0.5f, 3, 250.0f, 50.0f), 27.5f));
    /* a curve: 0, 100, 50 at 0, 10, 20 */
    CHECK(same(ce_curve_u08_s08(cb, 1.0f, cv, 1.0f, 3, 5.0f), 50.0f));
    CHECK(same(ce_curve_u08_s08(cb, 1.0f, cv, 1.0f, 3, 15.0f), 75.0f));
    CHECK(same(ce_curve_u08_s08(cb, 1.0f, cv, 1.0f, 3, -1.0f), 0.0f));
    CHECK(same(ce_curve_u08_s08(cb, 1.0f, cv, 1.0f, 3, 25.0f), 50.0f));
    CHECK(same(ce_curve_u08_s08(cb, 1.0f, cv, 1.0f, 3, nan), 0.0f));
    CHECK(same(ce_curve_u08_s08(cb, 2.0f, cv, 0.1f, 3, 2.5f), 5.0f));
    /* fewer than 2 bins: the first value, never a read past the table */
    CHECK(same(ce_curve_u08_s08(cb, 1.0f, cv, 1.0f, 1, 5.0f), 0.0f));
    CHECK(same(ce_curve_u08_s08(cb, 1.0f, cv, 1.0f, 0, 5.0f), 0.0f));
    CHECK(same(ce_tab2_s16_u16_u08(zs16, 1.0f, xb, 1.0f, 1, yb, 1.0f, 3, 5.0f, 5.0f), 0.0f));
    /* bins that do not ascend: the lower cell of the first interval above the value */
    {
        static const p_s16 bins[] = { 0, 10, 5, 20 };
        static const p_s16 vals[] = { 0, 100, 200, 300 };
        CHECK(same(ce_curve_s16_s16(bins, 1.0f, vals, 1.0f, 4, 7.0f), 70.0f));
        CHECK(same(ce_curve_s16_s16(bins, 1.0f, vals, 1.0f, 4, 12.0f),
                   ref_lerp(200.0f, 300.0f, (12.0f - 5.0f) / 15.0f)));
    }
    /* equal bins */
    {
        static const p_u8 bins[] = { 5, 5, 5 };
        static const p_u8 vals[] = { 1, 2, 3 };
        CHECK(same(ce_curve_u08_u08(bins, 1.0f, vals, 1.0f, 3, 5.0f), 1.0f));
        CHECK(same(ce_curve_u08_u08(bins, 1.0f, vals, 1.0f, 3, 6.0f), 3.0f));
        CHECK(same(ce_curve_u08_u08(bins, 1.0f, vals, 1.0f, 3, 4.0f), 1.0f));
    }
}

#define NB 16

/* random tables in every stored type, against the reference run on the same values */
#define CMP2(zn, xn, yn, zt, xt, yt, zlo, zspan, blo, bspan, zscale, xm, ym) \
static void cmp2_##zn##_##xn##_##yn(void) \
{ \
    zt z[NB * NB]; \
    xt xb[NB]; \
    yt yb[NB]; \
    float fz[NB * NB], fx[NB], fy[NB]; \
    int it, i, nx, ny; \
    float x, y, got, want; \
    for (it = 0; it < 120; it++) { \
        nx = 2 + (int)(rnd() % (NB - 1u)); \
        ny = 2 + (int)(rnd() % (NB - 1u)); \
        for (i = 0; i < nx * ny; i++) { \
            z[i] = (zt)((zlo) + (long)(rnd() % (zspan))); \
            fz[i] = (float)z[i] * (zscale); \
        } \
        /* ascending bins (the checked case) on most iterations, unsorted on some */ \
        for (i = 0; i < nx; i++) { \
            xb[i] = (xt)((blo) + (long)(it % 5 == 0 ? rnd() % (bspan) : (unsigned long)i * ((bspan) / (unsigned long)nx))); \
            fx[i] = (float)xb[i]; \
        } \
        for (i = 0; i < ny; i++) { \
            yb[i] = (yt)((blo) + (long)(it % 5 == 0 ? rnd() % (bspan) : (unsigned long)i * ((bspan) / (unsigned long)ny))); \
            fy[i] = (float)yb[i]; \
        } \
        for (i = 0; i < 12; i++) { \
            x = (((float)(rnd() % 4000u) / 3999.0f * 1.2f - 0.1f) * (float)(bspan) + (float)(blo)) / (xm); \
            y = (((float)(rnd() % 4000u) / 3999.0f * 1.2f - 0.1f) * (float)(bspan) + (float)(blo)) / (ym); \
            got = ce_tab2_##zn##_##xn##_##yn(z, (zscale), xb, (xm), nx, yb, (ym), ny, x, y); \
            want = ref_3d(fz, fy, ny, y * (ym), fx, nx, x * (xm)); /* scaled_channel: input scaled once, raw bins */ \
            if (!same(got, want)) \
                t_check(0, "ce_tab2_" #zn "_" #xn "_" #yn " = rusEFI interpolate3d", __FILE__, __LINE__); \
            else \
                t_pass++; \
            if (i == 0) \
                mixf(got); \
        } \
    } \
}

CMP2(s16, u16, u08, p_s16, p_u16, p_u8, -3000, 6000UL, 0, 250UL, 0.1f, 0.05f, 1.0f)
CMP2(u16, s16, s08, p_u16, p_s16, p_s8, 0, 60000UL, -100, 200UL, 0.001f, 10.0f, 2.0f)
CMP2(u08, u08, u16, p_u8, p_u8, p_u16, 0, 250UL, 0, 200UL, 0.01f, 1.0f, 100.0f)
CMP2(s08, s08, s16, p_s8, p_s8, p_s16, -100, 200UL, -100, 200UL, 1.0f, 1.0f, 10.0f)
CMP2(f32, f32, f32, float, float, float, -500, 1000UL, 0, 1000UL, 1.0f, 1.0f, 1.0f)
CMP2(u16, u16, u16, p_u16, p_u16, p_u16, 0, 60000UL, 0, 60000UL, 0.01f, (100.0f / 3.0f), 0.001f * 1000.0f)
CMP2(f32, u16, f32, float, p_u16, float, -500, 1000UL, 0, 1000UL, 1.0f, 2.0f, 1.0f)

#define CMPC(bn, vn, bt, vt, vlo, vspan, blo, bspan, bm, vscale) \
static void cmpc_##bn##_##vn(void) \
{ \
    vt v[NB]; \
    bt b[NB]; \
    float fv[NB], fb[NB], x, got, want; \
    int it, i, n; \
    for (it = 0; it < 120; it++) { \
        n = 2 + (int)(rnd() % (NB - 1u)); \
        for (i = 0; i < n; i++) { \
            v[i] = (vt)((vlo) + (long)(rnd() % (vspan))); \
            fv[i] = (float)v[i] * (vscale); \
            b[i] = (bt)((blo) + (long)(it % 4 == 0 ? rnd() % (bspan) : (unsigned long)i * ((bspan) / (unsigned long)n))); \
            fb[i] = (float)b[i]; \
        } \
        for (i = 0; i < 12; i++) { \
            x = (((float)(rnd() % 4000u) / 3999.0f * 1.2f - 0.1f) * (float)(bspan) + (float)(blo)) / (bm); \
            got = ce_curve_##bn##_##vn(b, (bm), v, (vscale), n, x); \
            want = ref_2d(x * (bm), fb, fv, n); \
            if (!same(got, want)) \
                t_check(0, "ce_curve_" #bn "_" #vn " = rusEFI interpolate2d", __FILE__, __LINE__); \
            else \
                t_pass++; \
            if (i == 0) \
                mixf(got); \
        } \
    } \
}

CMPC(s16, u08, p_s16, p_u8, 0, 250UL, -400, 1500UL, 10.0f, 0.5f)
CMPC(u08, s16, p_u8, p_s16, -3000, 6000UL, 0, 250UL, 1.0f, 0.01f)
CMPC(u16, u16, p_u16, p_u16, 0, 60000UL, 0, 60000UL, 2.0f, 0.001f)
CMPC(u16, s08, p_u16, p_s8, -100, 200UL, 0, 60000UL, (float)7 / 3, 0.5f)
CMPC(s08, s08, p_s8, p_s8, -100, 200UL, -100, 200UL, 1.0f, 1.0f)
CMPC(f32, f32, float, float, -500, 1000UL, 0, 1000UL, 1.0f, 1.0f)

/* the tables are total for any bins the tune can hold: every field-range combination at the
   corners, with an input anywhere including NaN and Inf, must give a finite result */
static void total(void)
{
    static const p_s16 corner[] = { -32768, -1, 0, 1, 32767 };
    p_s16 bins[4], vals[4];
    float xs[6], got;
    volatile float big = 3.0e38f;
    int a, b, c, d, i;

    xs[0] = (big * big) - (big * big);
    xs[1] = big * big;
    xs[2] = -(big * big);
    xs[3] = 0.0f;
    xs[4] = 32767.0f;
    xs[5] = -32768.0f;
    for (a = 0; a < 5; a++)
        for (b = 0; b < 5; b++)
            for (c = 0; c < 5; c++)
                for (d = 0; d < 5; d++) {
                    bins[0] = corner[a];
                    bins[1] = corner[b];
                    bins[2] = corner[c];
                    bins[3] = corner[d];
                    vals[0] = corner[d];
                    vals[1] = corner[a];
                    vals[2] = corner[b];
                    vals[3] = corner[c];
                    for (i = 0; i < 6; i++) {
                        got = ce_curve_s16_s16(bins, 2.0f, vals, 2.0f, 4, xs[i]);
                        if (!(got >= -70000.0f && got <= 70000.0f))
                            t_check(0, "ce_curve is finite for any bins", __FILE__, __LINE__);
                        else
                            t_pass++;
                        got = ce_tab2_s16_s16_s16(vals, 1.0f, bins, 1.0f, 2, bins + 2, 1.0f, 2, xs[i], xs[5 - i]);
                        if (!(got >= -70000.0f && got <= 70000.0f))
                            t_check(0, "ce_tab2 is finite for any bins", __FILE__, __LINE__);
                        else
                            t_pass++;
                    }
                }
}

/* the integer interpolators and the PID never extrapolate or overflow on bins that do not ascend */
static void ints(void)
{
    static const p_s16 xs[] = { 0, 1000, 500, 4000 };
    static const p_s16 ys[] = { 0, 100, 200, 300 };
    static const p_s16 z[] = { 0, 1000, 500, 4000,  7, 8, 9, 10,  -3, 5, 6, 7,  100, 200, 300, 400 };
    p_s32 x, y, v;
    ce_pid pid;
    p_s32 out;
    int i;

    for (x = -5000; x <= 9000; x += 250) {
        v = ce_interp1(xs, ys, 4, x);
        CHECK(v >= 0 && v <= 300);
        for (y = -5000; y <= 9000; y += 500) {
            v = ce_interp2(xs, 4, xs, 4, z, x, y);
            CHECK(v >= -3 && v <= 4000);
        }
    }
    /* a derivative step that saturates ce_muldiv must not overflow the sum */
    ce_pid_reset(&pid);
    for (i = 0; i < 6; i++) {
        out = ce_pid_run(&pid, 2147483647L, 2147483647L, 2147483647L, i & 1 ? -2147483647L : 2147483647L,
                         10u, -1000L, 1000L);
        CHECK(out >= -1000 && out <= 1000);
    }
}

void test_tab(void)
{
    ints();
    hand();
    cmp2_s16_u16_u08();
    cmp2_u16_s16_s08();
    cmp2_u08_u08_u16();
    cmp2_s08_s08_s16();
    cmp2_f32_f32_f32();
    cmp2_u16_u16_u16();
    cmp2_f32_u16_f32();
    cmpc_s16_u08();
    cmpc_u08_s16();
    cmpc_u16_u16();
    cmpc_u16_s08();
    cmpc_s08_s08();
    cmpc_f32_f32();
    total();
}
