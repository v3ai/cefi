/* ce_math.c - integer helpers (universal C). */
#include "ce_math.h"
#include "p_util.h"

static p_u64 mag64(p_s64 v, p_bool *neg)
{
    if (v < 0) {
        *neg = (p_bool)!*neg;
        /* -(v + 1) + 1 avoids negating the most negative value */
        return (p_u64)(-(v + 1)) + 1u;
    }
    return (p_u64)v;
}

static p_s32 from_mag(p_u64 m, p_bool neg)
{
    if (neg) {
        if (m > (p_u64)2147483647UL + 1u)
            return (p_s32)(-2147483647L - 1L);
        if (m == (p_u64)2147483647UL + 1u)
            return (p_s32)(-2147483647L - 1L);
        return (p_s32)(-(p_s64)m);
    }
    if (m > (p_u64)2147483647UL)
        return (p_s32)2147483647L;
    return (p_s32)m;
}

p_s32 ce_muldiv(p_s32 a, p_s32 b, p_s32 c)
{
    p_bool neg = P_FALSE;
    p_u64 ma, mb, mc, q;

    if (c <= 0)
        return 0;
    ma = mag64((p_s64)a, &neg);
    mb = mag64((p_s64)b, &neg);
    mc = (p_u64)c;
    /* |a|,|b| <= 2^31 so the product fits in 63 bits */
    q = (ma * mb + mc / 2u) / mc;
    return from_mag(q, neg);
}

static p_s32 sdiv_round64(p_s64 n, p_s64 d)
{
    p_bool neg = P_FALSE;
    p_u64 mn, md;

    mn = mag64(n, &neg);
    md = mag64(d, &neg);
    if (md == 0u)
        return 0;
    return from_mag((mn + md / 2u) / md, neg);
}

p_u32 ce_udiv_round(p_u64 n, p_u64 d)
{
    p_u64 q;

    if (d == 0u)
        return 0xFFFFFFFFUL;
    q = n / d;
    if (n % d >= d - n % d)     /* remainder >= d/2, without overflow */
        q++;
    if (q > (p_u64)0xFFFFFFFFUL)
        return 0xFFFFFFFFUL;
    return (p_u32)q;
}

p_u32 ce_mul_div_round(p_u32 a, p_u32 b, p_u32 c)
{
    p_u32 q, r;

    if (c == 0u)
        return 0xFFFFFFFFUL;
    if (b != 0u && a > (p_u32)0xFFFFFFFFUL / b)
        return ce_udiv_round((p_u64)a * (p_u64)b, (p_u64)c);
    a *= b;                             /* fits 32 bits: no 64-bit division (slow on a Cortex-M) */
    q = a / c;
    r = a % c;
    if (r >= c - r)
        q++;
    return q;
}

p_s32 ce_clamp(p_s32 v, p_s32 lo, p_s32 hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

p_s32 ce_wrap(p_s32 a, p_s32 period)
{
    if (period <= 0)
        return 0;
    /* The scheduler wraps differences of angles that are less than a period apart
       about a hundred times a tooth; those need no division. */
    if (a >= 0) {
        if (a < period)
            return a;
        if (a - period < period)
            return a - period;
        return a % period;
    }
    if (a >= -period)
        return a + period;
    /* a < 0: -(a+1) is >= 0, so `%` only sees non-negative operands */
    return period - 1 - ((-(a + 1)) % period);
}

p_bool ce_time_before(p_u32 a, p_u32 b)
{
    p_u32 d = (p_u32)((b - a) & 0xFFFFFFFFUL);
    return (p_bool)(d != 0u && d < 0x80000000UL);
}

p_u32 ce_time_since(p_u32 now, p_u32 then)
{
    return (p_u32)((now - then) & 0xFFFFFFFFUL);
}

/* index i with xs[i] <= x < xs[i+1], clamped to [0, n-2]; n >= 2 */
static int find_bin(const p_s16 *xs, int n, p_s32 x)
{
    int lo = 0, hi = n - 1;

    if (x <= (p_s32)xs[0])
        return 0;
    if (x >= (p_s32)xs[n - 1])
        return n - 2;
    while (hi - lo > 1) {
        int mid = lo + (hi - lo) / 2;
        if ((p_s32)xs[mid] <= x)
            lo = mid;
        else
            hi = mid;
    }
    return lo;
}

p_s32 ce_interp1(const p_s16 *xs, const p_s16 *ys, int n, p_s32 x)
{
    int i;
    p_s32 x0, x1;

    if (n <= 0)
        return 0;
    if (n == 1)
        return ys[0];
    x = ce_clamp(x, xs[0], xs[n - 1]);
    i = find_bin(xs, n, x);
    x0 = xs[i];
    x1 = xs[i + 1];
    if (x1 <= x0)
        return ys[i];
    x = ce_clamp(x, x0, x1);            /* bins that do not ascend: never extrapolate */
    return (p_s32)ys[i] + ce_muldiv((p_s32)ys[i + 1] - (p_s32)ys[i], x - x0, x1 - x0);
}

p_s32 ce_interp2(const p_s16 *xs, int nx, const p_s16 *ys, int ny, const p_s16 *z,
                 p_s32 x, p_s32 y)
{
    int ix, iy;
    p_s64 x0, x1, y0, y1, dx0, dx1, dy0, dy1, num, den;
    p_s64 z00, z01, z10, z11;

    if (nx < 2 || ny < 2) {
        if (nx >= 2)
            return ce_interp1(xs, z, nx, x);
        if (ny >= 2)
            return ce_interp1(ys, z, ny, y);
        return nx > 0 && ny > 0 ? z[0] : 0;
    }
    x = ce_clamp(x, xs[0], xs[nx - 1]);
    y = ce_clamp(y, ys[0], ys[ny - 1]);
    ix = find_bin(xs, nx, x);
    iy = find_bin(ys, ny, y);
    x0 = xs[ix];
    x1 = xs[ix + 1];
    y0 = ys[iy];
    y1 = ys[iy + 1];
    if (x1 > x0)
        x = ce_clamp(x, (p_s32)x0, (p_s32)x1);   /* bins that do not ascend: never extrapolate */
    if (y1 > y0)
        y = ce_clamp(y, (p_s32)y0, (p_s32)y1);
    z00 = z[iy * nx + ix];
    z01 = z[iy * nx + ix + 1];
    z10 = z[(iy + 1) * nx + ix];
    z11 = z[(iy + 1) * nx + ix + 1];
    if (x1 <= x0) {
        x1 = x0 + 1;
        z01 = z00;
        z11 = z10;
    }
    if (y1 <= y0) {
        y1 = y0 + 1;
        z10 = z00;
        z11 = z01;
    }
    dx0 = (p_s64)x - x0;
    dx1 = x1 - (p_s64)x;
    dy0 = (p_s64)y - y0;
    dy1 = y1 - (p_s64)y;
    /* each term <= 32767 * 65535 * 65535, four of them: < 2^60 */
    num = z00 * dx1 * dy1 + z01 * dx0 * dy1 + z10 * dx1 * dy0 + z11 * dx0 * dy0;
    den = (x1 - x0) * (y1 - y0);
    return sdiv_round64(num, den);
}

p_u32 ce_crc32(p_u32 crc, const unsigned char *p, size_t n)
{
    size_t i;
    int k;

    crc = (p_u32)(~crc & 0xFFFFFFFFUL);
    for (i = 0; i < n; i++) {
        crc ^= (p_u32)p[i];
        for (k = 0; k < 8; k++) {
            if (crc & 1u)
                crc = (crc >> 1) ^ 0xEDB88320UL;
            else
                crc >>= 1;
        }
    }
    return (p_u32)(~crc & 0xFFFFFFFFUL);
}

p_u32 ce_rd16le(const unsigned char *p)
{
    return (p_u32)p[0] | ((p_u32)p[1] << 8);
}

p_s32 ce_rd16le_s(const unsigned char *p)
{
    p_u32 v = ce_rd16le(p);
    if (v >= 0x8000u)
        return (p_s32)v - 65536L;
    return (p_s32)v;
}

void ce_wr16le(unsigned char *p, p_u32 v)
{
    p[0] = (unsigned char)(v & 0xFFu);
    p[1] = (unsigned char)((v >> 8) & 0xFFu);
}

p_u32 ce_rd16be(const unsigned char *p)
{
    return ((p_u32)p[0] << 8) | (p_u32)p[1];
}

void ce_wr16be(unsigned char *p, p_u32 v)
{
    p[0] = (unsigned char)((v >> 8) & 0xFFu);
    p[1] = (unsigned char)(v & 0xFFu);
}

p_u32 ce_time_age(p_u32 now, p_u32 then)
{
    return ce_time_before(now, then) ? 0u : ce_time_since(now, then);
}
