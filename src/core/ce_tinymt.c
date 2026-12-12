/* ce_tinymt.c - TinyMT32 (universal C), see ce_tinymt.h.
 * Translated from rusEFI firmware/util/tinymt32.c/.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * TinyMT itself is (C) 2011 Mutsuo Saito, Makoto Matsumoto, Hiroshima University and The
 * University of Tokyo (3-clause BSD). Changes: unsigned arithmetic with explicit 32-bit masks
 * instead of the signed conversions of tinymt32_next_state, no union type punning. The code is
 * the actuators port's (ce_dsp.c), moved here as the one copy (docs: the merge playbook). */
#include "ce_tinymt.h"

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
