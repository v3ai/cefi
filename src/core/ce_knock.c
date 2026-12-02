/* ce_knock.c - software knock detection (universal C).
 *
 * The platform samples the knock sensor (AC-coupled, biased to mid-scale, amplified
 * on the board) through a window after each cylinder's TDC; the window positions come
 * from the scheduler (CE_OUT_KNOCK1..4). Each window is reduced to the energy at the
 * knock frequency with a Goertzel filter, as 10 log10 of the tone's squared amplitude
 * in ADC counts (0.1 dB units), and compared with the threshold curve over rpm. A
 * knock retards that cylinder by knock_step, up to knock_max; the retard recovers at
 * knock_recover degrees per second. Integer only; no samples are kept.
 */
#include "ce_engine.h"

/* a * b / 2^shift for signed 64-bit values, rounding half away from zero, without
   shifting negative numbers (UNIVERSAL_C.md section 7) */
static p_s64 mul_shr(p_s64 a, p_s64 b, int shift)
{
    int neg = (a < 0) != (b < 0);
    p_u64 ua = a < 0 ? (p_u64)0 - (p_u64)a : (p_u64)a;
    p_u64 ub = b < 0 ? (p_u64)0 - (p_u64)b : (p_u64)b;
    p_u64 m = (ua * ub + ((p_u64)1 << (shift - 1))) >> shift;
    return neg ? -(p_s64)m : (p_s64)m;
}

/* cos(2 pi num / den) in Q14. Quarter-wave reduction, then Taylor series in Q28
   radians on [0, pi/2], with positive terms only. */
p_s32 ce_cos_q14(p_u32 num, p_u32 den)
{
    p_u32 f, r;
    int q;
    p_u64 x, x2, t, c, s;

    if (den == 0u)
        return 16384L;
    f = ce_udiv_round((p_u64)(num % den) * 65536u, (p_u64)den) & 0xFFFFu;   /* turn, Q16 */
    q = (int)(f >> 14);
    r = f & 0x3FFFu;
    x = (p_u64)r * (p_u64)421657428UL / 16384u;          /* r/16384 * pi/2, Q28 */
    x2 = (x * x) >> 28;
    /* cos x = 1 - x^2/2 + x^4/24 - x^6/720 + x^8/40320 */
    c = (p_u64)1 << 28;
    t = x2 / 2u;
    c -= t;
    t = (t * x2 >> 28) / 12u;
    c += t;
    t = (t * x2 >> 28) / 30u;
    c -= t;
    t = (t * x2 >> 28) / 56u;
    c += t;
    /* sin x = x - x^3/6 + x^5/120 - x^7/5040 + x^9/362880 */
    s = x;
    t = (x * x2 >> 28) / 6u;
    s -= t;
    t = (t * x2 >> 28) / 20u;
    s += t;
    t = (t * x2 >> 28) / 42u;
    s -= t;
    t = (t * x2 >> 28) / 72u;
    s += t;
    c = (c + 8192u) >> 14;
    s = (s + 8192u) >> 14;
    switch (q) {
    case 0:  return (p_s32)c;
    case 1:  return -(p_s32)s;
    case 2:  return -(p_s32)c;
    default: return (p_s32)s;
    }
}

/* 100 log10(p), i.e. 10 log10 in 0.1 dB units; 0 for p < 1 */
p_s32 ce_db10(p_u64 p)
{
    int msb = 0, i;
    p_u64 m;
    p_s32 l2;

    if (p < 1u)
        return 0;
    while ((p >> msb) > 1u)
        msb++;
    /* mantissa in [1, 2), Q30 */
    m = msb >= 30 ? p >> (msb - 30) : p << (30 - msb);
    l2 = (p_s32)msb * 256L;
    for (i = 7; i >= 0; i--) {
        m = (m * m) >> 30;
        if (m >= ((p_u64)2 << 30)) {
            m >>= 1;
            l2 += (p_s32)1 << i;
        }
    }
    /* log2 in Q8 -> 100 log10 = log2 * 30.103 */
    return ce_muldiv(l2, 30103L, 256000L);
}

p_s32 ce_goertzel_db10(const p_u16 *x, int n, p_s32 coeff_q14)
{
    p_s64 s0, s1 = 0, s2 = 0, pw;
    p_u32 sum = 0;
    p_s32 mean, v;
    int i;
    p_u64 amp2;

    if (n < 8)
        return 0;
    for (i = 0; i < n; i++)
        sum += x[i];
    mean = (p_s32)(sum / (p_u32)n);
    for (i = 0; i < n; i++) {
        v = (p_s32)x[i] - mean;
        s0 = (p_s64)v + mul_shr(coeff_q14, s1, 14) - s2;
        s2 = s1;
        s1 = s0;
    }
    pw = s1 * s1 + s2 * s2 - mul_shr(coeff_q14, s1, 14) * s2;
    if (pw < 0)
        pw = 0;
    /* a tone of amplitude A gives |X|^2 = (A n / 2)^2: A^2 = 4 |X|^2 / n^2 */
    amp2 = (p_u64)pw * 4u / ((p_u64)n * (p_u64)n);
    return ce_db10(amp2);
}

void ce_knock_window(ce_engine *e, int pos, const p_u16 *samples, int n, p_u32 fs_hz)
{
    const ce_cfg *c = e->cfg;
    p_s32 db, thr;

    if (pos < 0 || pos >= CE_NCYL_MAX || n < 16 || fs_hz == 0u || !c->knock_on)
        return;
    if (e->knock_coeff_hz != c->knock_hz || e->knock_coeff_fs != fs_hz) {
        e->knock_coeff = 2L * ce_cos_q14(c->knock_hz, fs_hz);
        e->knock_coeff_hz = c->knock_hz;
        e->knock_coeff_fs = fs_hz;
    }
    db = ce_goertzel_db10(samples, n, e->knock_coeff);
    e->knock_db10 = db;
    thr = ce_interp1(c->knock_rpm, c->knock_thr, 8, (p_s32)e->rpm);
    if (db > thr) {
        e->knock_ret[pos] = ce_clamp(e->knock_ret[pos] + (p_s32)c->knock_step * (p_s32)10, 0L,
                                     (p_s32)c->knock_max * 10L);
        e->knock_count++;
        e->knock_ms = e->ms ? e->ms : 1u;
    }
}

void ce_knock_slow(ce_engine *e, p_u32 dt)
{
    const ce_cfg *c = e->cfg;
    int i;
    p_s32 dec;

    if (!c->knock_on) {
        for (i = 0; i < CE_NCYL_MAX; i++)
            e->knock_ret[i] = 0;
        e->knock_frac = 0;
        return;
    }
    /* knock_recover is 0.1 deg/s = 1 cdeg per 100 ms per unit */
    e->knock_frac += (p_s32)c->knock_recover * (p_s32)dt;
    dec = e->knock_frac / 100L;
    e->knock_frac -= dec * (p_s32)100;
    if (dec > 0)
        for (i = 0; i < CE_NCYL_MAX; i++)
            e->knock_ret[i] = e->knock_ret[i] > dec ? e->knock_ret[i] - dec : 0;
    if (e->knock_ms != 0u && ce_time_age(e->ms, e->knock_ms) < 1000u)
        e->status |= CE_ST_KNOCK;
}
