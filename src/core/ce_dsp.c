/* ce_dsp.c - TinyMT32, biquad, exponential average, CRC-8 Honda K (universal C).
 * Translated from rusEFI firmware/util/tinymt32.c/.h, firmware/util/math/biquad.cpp/.h,
 * exp_average.h, crc8hondak.cpp and firmware/libfirmware/util/src/rusefi_math.cpp
 * (tanf_taylor) at 4185dc5, (C) rusEFI contributors, GPL v3. TinyMT itself is (C) 2011
 * Mutsuo Saito, Makoto Matsumoto, Hiroshima University and The University of Tokyo
 * (3-clause BSD). Changes: unsigned arithmetic with explicit 32-bit masks instead of the
 * signed conversions of tinymt32_next_state, no union type punning, no criticalError
 * (the biquad configure functions return 0), no verboseQuad print. */
#include "ce_dsp.h"

#define TM_MASK 0x7fffffffUL
#define TM_MIN_LOOP 8u
#define TM_PRE_LOOP 8u

/* every p_u32 result is reduced to 32 bits, in case p_u32 is wider */
#define U32(x) ((p_u32)((x) & 0xFFFFFFFFUL))

static p_u32 ini_func1(p_u32 x)
{
    return U32((x ^ (x >> 27)) * 1664525UL);
}

static p_u32 ini_func2(p_u32 x)
{
    return U32((x ^ (x >> 27)) * 1566083941UL);
}

static void next_state(ce_tinymt *r)
{
    p_u32 x, y, m;

    y = r->status[3];
    x = (r->status[0] & TM_MASK) ^ r->status[1] ^ r->status[2];
    x ^= U32(x << 1);
    y ^= (y >> 1) ^ x;
    r->status[0] = r->status[1];
    r->status[1] = r->status[2];
    r->status[2] = x ^ U32(y << 10);
    r->status[3] = y;
    /* rusEFI: -((int32_t)(y & 1)) & (int32_t)mat; an all-ones mask when the low bit is set */
    m = U32(0UL - (y & 1UL));
    r->status[1] ^= m & r->mat1;
    r->status[2] ^= m & r->mat2;
}

static p_u32 temper(const ce_tinymt *r)
{
    p_u32 t0, t1;

    t0 = r->status[3];
    t1 = U32(r->status[0] + (r->status[2] >> 8));
    t0 ^= t1;
    if ((t1 & 1UL) != 0UL)
        t0 ^= r->tmat;
    return t0;
}

static void period_certification(ce_tinymt *r)
{
    if ((r->status[0] & TM_MASK) == 0UL && r->status[1] == 0UL && r->status[2] == 0UL &&
        r->status[3] == 0UL) {
        r->status[0] = 'T';
        r->status[1] = 'I';
        r->status[2] = 'N';
        r->status[3] = 'Y';
    }
}

void ce_tinymt_set_params(ce_tinymt *r, p_u32 mat1, p_u32 mat2, p_u32 tmat)
{
    r->mat1 = U32(mat1);
    r->mat2 = U32(mat2);
    r->tmat = U32(tmat);
}

void ce_tinymt_init(ce_tinymt *r, p_u32 seed)
{
    unsigned i;

    r->status[0] = U32(seed);
    r->status[1] = r->mat1;
    r->status[2] = r->mat2;
    r->status[3] = r->tmat;
    for (i = 1; i < TM_MIN_LOOP; i++) {
        p_u32 s = r->status[(i - 1u) & 3u];

        r->status[i & 3u] ^= U32((p_u32)i + 1812433253UL * (s ^ (s >> 30)));
    }
    period_certification(r);
    for (i = 0; i < TM_PRE_LOOP; i++)
        next_state(r);
}

void ce_tinymt_init_rusefi(ce_tinymt *r, p_u32 seed)
{
    ce_tinymt_set_params(r, 0UL, 0UL, 0UL);
    ce_tinymt_init(r, seed);
}

void ce_tinymt_init_by_array(ce_tinymt *r, const p_u32 *init_key, int key_length)
{
    const unsigned lag = 1u, mid = 1u, size = 4u;
    unsigned i, j, count, klen;
    p_u32 v;
    p_u32 *st = &r->status[0];

    klen = key_length > 0 ? (unsigned)key_length : 0u;
    st[0] = 0UL;
    st[1] = r->mat1;
    st[2] = r->mat2;
    st[3] = r->tmat;
    if (klen + 1u > TM_MIN_LOOP)
        count = klen + 1u;
    else
        count = TM_MIN_LOOP;
    v = ini_func1(st[0] ^ st[mid % size] ^ st[(size - 1u) % size]);
    st[mid % size] = U32(st[mid % size] + v);
    v = U32(v + klen);
    st[(mid + lag) % size] = U32(st[(mid + lag) % size] + v);
    st[0] = v;
    count--;
    for (i = 1u, j = 0u; (j < count) && (j < klen); j++) {
        v = ini_func1(st[i % size] ^ st[(i + mid) % size] ^ st[(i + size - 1u) % size]);
        st[(i + mid) % size] = U32(st[(i + mid) % size] + v);
        v = U32(v + init_key[j] + i);
        st[(i + mid + lag) % size] = U32(st[(i + mid + lag) % size] + v);
        st[i % size] = v;
        i = (i + 1u) % size;
    }
    for (; j < count; j++) {
        v = ini_func1(st[i % size] ^ st[(i + mid) % size] ^ st[(i + size - 1u) % size]);
        st[(i + mid) % size] = U32(st[(i + mid) % size] + v);
        v = U32(v + i);
        st[(i + mid + lag) % size] = U32(st[(i + mid + lag) % size] + v);
        st[i % size] = v;
        i = (i + 1u) % size;
    }
    for (j = 0u; j < size; j++) {
        v = ini_func2(U32(st[i % size] + st[(i + mid) % size] + st[(i + size - 1u) % size]));
        st[(i + mid) % size] ^= v;
        v = U32(v - i);
        st[(i + mid + lag) % size] ^= v;
        st[i % size] = v;
        i = (i + 1u) % size;
    }
    period_certification(r);
    for (i = 0u; i < TM_PRE_LOOP; i++)
        next_state(r);
}

p_u32 ce_tinymt_u32(ce_tinymt *r)
{
    next_state(r);
    return temper(r);
}

#define TM_2M23 (1.0f / 8388608.0f)

float ce_tinymt_float(ce_tinymt *r)
{
    next_state(r);
    return (float)(temper(r) >> 8) * (1.0f / 16777216.0f);   /* TINYMT32_MUL */
}

/* the 23 mantissa bits of tinymt32_temper_conv (rusEFI ORs them into the exponent of 1.0) */
static p_u32 conv_bits(const ce_tinymt *r)
{
    return temper(r) >> 9;
}

float ce_tinymt_float12(ce_tinymt *r)
{
    next_state(r);
    return 1.0f + (float)conv_bits(r) * TM_2M23;
}

float ce_tinymt_float01(ce_tinymt *r)
{
    next_state(r);
    return (1.0f + (float)conv_bits(r) * TM_2M23) - 1.0f;
}

float ce_tinymt_float_oo(ce_tinymt *r)
{
    next_state(r);
    return (1.0f + (float)(conv_bits(r) | 1UL) * TM_2M23) - 1.0f;
}

float ce_tinymt_float_oc(ce_tinymt *r)
{
    next_state(r);
    return 1.0f - ce_tinymt_float(r);
}

/* ================================================================ tan */
float ce_ftan_taylor(float x)
{
    float x2 = x * x;
    float x3 = x2 * x;
    float x4 = x3 * x;
    float x5 = x4 * x;
    float x6 = x5 * x;
    float x8 = x6 * x2;
    float sin_val = x - (x3 / 6.0f) + (x5 / 120.0f);
    float cos_val = 1.0f - (x2 / 2.0f) + (x4 / 24.0f) - (x6 / 720.0f) + (x8 / 40320.0f);

    return sin_val / cos_val;
}

/* ================================================================ biquad */
void ce_biquad_reset(ce_biquad *b)
{
    b->z1 = b->z2 = 0.0f;
}

void ce_biquad_init(ce_biquad *b)
{
    b->a0 = 1.0f;                       /* pass through */
    b->a1 = b->a2 = b->b1 = b->b2 = 0.0f;
    ce_biquad_reset(b);
}

static float bq_k(float fs, float cutoff)
{
    /* CONST_PI as a float */
    return ce_ftan_taylor(3.14159265f * cutoff / fs);
}

static float bq_norm(float k, float q)
{
    return 1.0f / (1.0f + k / q + k * k);
}

/* "At very low cutoffs b1 approaches -2 and b2 approaches 1, so float rounding dominates
   their sum and can destabilize the filter" (rusEFI) */
static int bq_check(float fs, float f)
{
    return fs >= 2.5f * f && fs <= 1000.0f * f;
}

int ce_biquad_bandpass(ce_biquad *b, float fs, float fc, float q)
{
    float k, norm;

    if (!bq_check(fs, fc))
        return 0;
    k = bq_k(fs, fc);
    norm = bq_norm(k, q);
    b->a0 = k / q * norm;
    b->a1 = 0.0f;
    b->a2 = -b->a0;
    b->b1 = 2.0f * (k * k - 1.0f) * norm;
    b->b2 = (1.0f - k / q + k * k) * norm;
    return 1;
}

int ce_biquad_lowpass(ce_biquad *b, float fs, float fc, float q)
{
    float k, norm;

    if (!bq_check(fs, fc))
        return 0;
    k = bq_k(fs, fc);
    norm = bq_norm(k, q);
    b->b1 = 2.0f * (k * k - 1.0f) * norm;
    b->b2 = (1.0f - k / q + k * k) * norm;
    /* DC gain from the stored feedback coefficients (rusEFI's note on cancellation) */
    b->a0 = (1.0f + b->b1 + b->b2) / 4.0f;
    b->a1 = 2.0f * b->a0;
    b->a2 = b->a0;
    return 1;
}

int ce_biquad_highpass(ce_biquad *b, float fs, float fc, float q)
{
    float k, norm;

    if (!bq_check(fs, fc))
        return 0;
    k = bq_k(fs, fc);
    norm = bq_norm(k, q);
    b->a0 = 1.0f * norm;
    b->a1 = -2.0f * b->a0;
    b->a2 = b->a0;
    b->b1 = 2.0f * (k * k - 1.0f) * norm;
    b->b2 = (1.0f - k / q + k * k) * norm;
    return 1;
}

float ce_biquad_filter(ce_biquad *b, float input)
{
    float result = input * b->a0 + b->z1;

    b->z1 = input * b->a1 + b->z2 - b->b1 * result;
    b->z2 = input * b->a2 - b->b2 * result;
    return result;
}

void ce_biquad_cook_steady_state(ce_biquad *b, float in)
{
    float y = in * (b->a0 + b->a1 + b->a2) / (1.0f + b->b1 + b->b2);
    float steady_z2 = in * b->a2 - y * b->b2;
    float steady_z1 = steady_z2 + in * b->a1 - y * b->b1;

    b->z1 = steady_z1;
    b->z2 = steady_z2;
}

/* ================================================================ exponential average */
void ce_expavg_reset(ce_expavg *e)
{
    e->current = 0.0f;
    e->alpha = 0.5f;
}

void ce_expavg_set_alpha(ce_expavg *e, float alpha)
{
    e->alpha = alpha;
}

void ce_expavg_init(ce_expavg *e, int length)
{
    ce_expavg_set_alpha(e, 2.0f / (float)(length + 1));
}

float ce_expavg_average(ce_expavg *e, float value)
{
    e->current = e->alpha * value + (1.0f - e->alpha) * e->current;
    return e->current;
}

float ce_expavg_init_or_average(ce_expavg *e, float value)
{
    /* rusEFI: current == 0 (written so that -Wfloat-equal passes; NaN is not zero) */
    if (e->current <= 0.0f && e->current >= 0.0f) {
        e->current = value;
        return e->current;
    }
    return ce_expavg_average(e, value);
}

/* ================================================================ CRC-8 Honda K */
p_u8 ce_crc8_hondak(const p_u8 *data, unsigned long len)
{
    unsigned crc = 0xffu;
    unsigned long n;
    unsigned i;

    for (n = 0; n < len; n++) {
        crc ^= data[n];
        for (i = 0; i < 8u; i++)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xb8u) : (crc >> 1);
    }
    return (p_u8)(~crc & 0xffu);
}
