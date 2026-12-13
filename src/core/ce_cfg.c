/* ce_cfg.c - tune page encode/decode (universal C). */
#include <float.h>
#include <string.h>
#include "ce_cfg.h"
#include "ce_cfg_gen.h"
#include "ce_fuel.h"
#include "ce_trigtab.h"
#include "ce_tcam.h"
#include "ce_trigrf.h"
#include "ce_bigbuf.h"
#include "ce_tt.h"
#include "p_util.h"

/* the F32 codec below builds floats by multiplication with powers of two: it needs binary32 */
P_STATIC_ASSERT(FLT_RADIX == 2, flt_radix_2);
P_STATIC_ASSERT(FLT_MANT_DIG == 24, flt_mant_24);
P_STATIC_ASSERT(FLT_MAX_EXP == 128, flt_max_exp_128);
P_STATIC_ASSERT(CE_PAGE_SIZE <= 32767, page1_fits_field_offset);
P_STATIC_ASSERT(CE_PAGE2_SIZE <= 32767, page2_fits_field_offset);
P_STATIC_ASSERT(CE_P4_RECORD_SIZE <= 32767, p4_fits_field_offset);
P_STATIC_ASSERT(FLT_MIN_EXP == -125, flt_min_exp_125);
P_STATIC_ASSERT(sizeof(float) == 4, float_size);

/* the generated limits, used at compile time: the tune cannot hold more cylinders than the
   core's arrays */
P_STATIC_ASSERT(CE_HI_cylinders <= CE_MAXCYL, cylinders_within_array);
P_STATIC_ASSERT(CE_N_firing_order >= CE_MAXCYL, firing_order_array);

#define CE_X_SFIELD(name, type, off, u, sc, lo, hi, dg, opts) \
    { #name, #type, off, 0, 0, u, sc, lo, hi, dg, opts, 0, (p_u16)offsetof(ce_cfg, name), CE_T_##type, 0, 0 },
#define CE_X_AFIELD(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    { #name, #type, off, rows, cols, u, sc, lo, hi, dg, "", 0, (p_u16)offsetof(ce_cfg, name), CE_T_##type, 0, 0 },
#define CE_X_SFIELD2(name, type, off, u, sc, lo, hi, dg, opts) \
    { #name, #type, off, 0, 0, u, sc, lo, hi, dg, opts, 1, (p_u16)offsetof(ce_cfg, name), CE_T_##type, 0, 0 },
#define CE_X_AFIELD2(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    { #name, #type, off, rows, cols, u, sc, lo, hi, dg, "", 1, (p_u16)offsetof(ce_cfg, name), CE_T_##type, 0, 0 },
#define CE_X_SFIELD4(name, type, off, u, sc, lo, hi, dg, opts) \
    { #name, #type, off, 0, 0, u, sc, lo, hi, dg, opts, 3, (p_u16)offsetof(ce_cfg, name), CE_T_##type, 0, 0 },
#define CE_X_AFIELD4(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    { #name, #type, off, rows, cols, u, sc, lo, hi, dg, "", 3, (p_u16)offsetof(ce_cfg, name), CE_T_##type, 0, 0 },
#define CE_X_BFIELD4(name, byte, bit, off, on, since) \
    { #name, "BIT", byte, 0, 0, "", "1", "0", "1", 0, "\"" off "\", \"" on "\"", 3, (p_u16)CE_BI_##name, CE_T_BIT, bit, since },
#define CE_X_BFIELD2(name, byte, bit, off, on, since) \
    { #name, "BIT", byte, 0, 0, "", "1", "0", "1", 0, "\"" off "\", \"" on "\"", 1, (p_u16)CE_BI_##name, CE_T_BIT, bit, since },

/* page 1's fields, then page 2's, then page 4's (scalars, arrays, bits) */
const ce_field ce_cfg_fields[] = {
    CE_CFG_SCALARS(CE_X_SFIELD)
    CE_CFG_ARRAYS(CE_X_AFIELD)
    CE_CFG2_SCALARS(CE_X_SFIELD2)
    CE_CFG2_ARRAYS(CE_X_AFIELD2)
    CE_CFG2_BITS(CE_X_BFIELD2)
    CE_P4_SCALARS(CE_X_SFIELD4)
    CE_P4_ARRAYS(CE_X_AFIELD4)
    CE_P4_BITS(CE_X_BFIELD4)
    { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }
};
const int ce_cfg_nfields = (int)(sizeof(ce_cfg_fields) / sizeof(ce_cfg_fields[0])) - 1;
#define CE_X_COUNT(name, type, off, u, sc, lo, hi, dg, opts) + 1
#define CE_X_ACOUNT(name, type, off, rows, cols, u, sc, lo, hi, dg) + 1
const int ce_cfg_nfields2 = (int)(0
    CE_CFG_SCALARS(CE_X_COUNT) CE_CFG_ARRAYS(CE_X_ACOUNT)
    CE_CFG2_SCALARS(CE_X_COUNT) CE_CFG2_ARRAYS(CE_X_ACOUNT)
#define CE_X_BCOUNT(name, byte, bit, off, on, since) + 1
    CE_CFG2_BITS(CE_X_BCOUNT)
);
const int ce_cfg_nfields1 = (int)(0
    CE_CFG_SCALARS(CE_X_COUNT) CE_CFG_ARRAYS(CE_X_ACOUNT)
);

int ce_cfg_page_size(int page)
{
    return page == 0 ? CE_PAGE_SIZE : (page == 1 ? CE_PAGE2_SIZE : (page == 2 ? CE_PAGE3_SIZE : (page == 3 ? CE_P4_SIZE : 0)));
}

int ce_type_size(const char *type)
{
    if (strcmp(type, "BIT") == 0)
        return 1;
    if (strcmp(type, "U08") == 0 || strcmp(type, "S08") == 0)
        return 1;
    if (strcmp(type, "U16") == 0 || strcmp(type, "S16") == 0)
        return 2;
    if (strcmp(type, "U32") == 0 || strcmp(type, "F32") == 0)
        return 4;
    return 0;
}

/* ---- F32 ---- */

/* v * 2^n, n any: by float multiplications by 2^32, 2^-32, 2 and 0.5, all exact while the
   result stays representable (the callers keep it so) */
static float f_scale(float v, int n)
{
    while (n >= 32) {
        v *= 4294967296.0f;
        n -= 32;
    }
    while (n <= -32) {
        v *= 2.3283064365386963e-10f;       /* 2^-32 */
        n += 32;
    }
    while (n > 0) {
        v *= 2.0f;
        n--;
    }
    while (n < 0) {
        v *= 0.5f;
        n++;
    }
    return v;
}

float ce_f32_from_bits(p_u32 u, int *ok)
{
    int ex = (int)((u >> 23) & 0xFFu);
    p_u32 man = u & 0x7FFFFFu;
    float v;

    *ok = 1;
    if (ex == 255) {
        *ok = 0;                             /* Inf and NaN */
        return 0.0f;
    }
    if (ex == 0) {
        /* zero and subnormals: man * 2^-149 (man < 2^23, so exact) */
        v = f_scale(f_scale((float)man, -75), -74);
    } else {
        v = f_scale((float)(man | 0x800000u), ex - 150);
    }
    return (u & 0x80000000u) != 0u ? -v : v;
}

p_u32 ce_f32_to_bits(float x)
{
    float a = x < 0.0f ? -x : x, t;
    p_u32 sign = x < 0.0f ? 0x80000000u : 0u;
    int e = 0;

    if (!(x < 0.0f) && !(x > 0.0f) && x <= 0.0f)   /* zero: keep its sign, so that what */
    {                                              /* TunerStudio wrote reads back (-0) */
        p_u32 z;                                   /* IEEE binary32 (asserted above): no division */

        memcpy(&z, &x, sizeof z);
        return z != 0u ? 0x80000000u : 0u;
    }
    if (!(a > 0.0f) || !(a <= FLT_MAX))
        return 0u;                           /* NaN, Inf */
    t = a;
    while (t >= 4294967296.0f) {
        t *= 2.3283064365386963e-10f;
        e += 32;
    }
    while (t >= 2.0f) {
        t *= 0.5f;
        e++;
    }
    while (t < 2.3283064365386963e-10f) {
        t *= 4294967296.0f;
        e -= 32;
    }
    while (t < 1.0f) {
        t *= 2.0f;
        e--;
    }
    /* t in [1, 2), a = t * 2^e */
    if (e >= -126)
        return sign | ((p_u32)(e + 127) << 23) | (p_u32)((t - 1.0f) * 8388608.0f);
    return sign | (p_u32)f_scale(a, 149);    /* subnormal: a * 2^149 is an integer below 2^23 */
}

float ce_dec_f(const char *s)
{
    long m = 0;
    int e = 0, neg = 0, frac = 0;       /* value = m / 10^e */
    float v, p = 1.0f;

    if (*s == '-') {
        neg = 1;
        s++;
    }
    for (; *s != '\0'; s++) {
        if (*s == '.') {
            frac = 1;
            continue;
        }
        if (*s < '0' || *s > '9')
            break;
        if (m < 100000000L) {      /* digits beyond float's reach are dropped */
            m = m * 10 + (*s - '0');
            if (frac)
                e++;
        } else if (!frac) {
            e--;
        }
    }
    v = (float)m;
    if (e >= 0) {
        for (; e > 0; e--)
            p *= 10.0f;
        v /= p;
    } else {
        for (; e < 0; e++)
            p *= 10.0f;
        v *= p;
    }
    return neg ? -v : v;
}

/* ---- bits ---- */
void ce_cfg_bit_set(ce_cfg *c, unsigned idx, int v)
{
    if (v)
        c->cbits[idx >> 5] |= 1u << (idx & 31u);
    else
        c->cbits[idx >> 5] &= ~(1u << (idx & 31u));
}

/* ---- per-type readers/writers on the byte page ---- */
static ce_t_U08 rd_U08(const unsigned char *p) { return (ce_t_U08)p[0]; }
static ce_t_S08 rd_S08(const unsigned char *p)
{
    return (ce_t_S08)(p[0] >= 0x80u ? (int)p[0] - 256 : (int)p[0]);
}
static ce_t_U16 rd_U16(const unsigned char *p) { return (ce_t_U16)ce_rd16le(p); }
static ce_t_S16 rd_S16(const unsigned char *p) { return (ce_t_S16)ce_rd16le_s(p); }
static ce_t_U32 rd_U32(const unsigned char *p) { return p_load_u32le(p); }
/* NaN and Inf are no value: they read as +-FLT_MAX, above every F32 field's limit, so the
   range check refuses a page that carries one */
static ce_t_F32 rd_F32(const unsigned char *p)
{
    int ok;
    p_u32 u = p_load_u32le(p);
    float v = ce_f32_from_bits(u, &ok);

    return ok ? v : ((u & 0x80000000u) != 0u ? -FLT_MAX : FLT_MAX);
}

static void wr_U08(unsigned char *p, ce_t_U08 v) { p[0] = (unsigned char)v; }
static void wr_S08(unsigned char *p, ce_t_S08 v)
{
    p[0] = (unsigned char)(v < 0 ? (int)v + 256 : (int)v);
}
static void wr_U16(unsigned char *p, ce_t_U16 v) { ce_wr16le(p, (p_u32)v); }
static void wr_S16(unsigned char *p, ce_t_S16 v)
{
    ce_wr16le(p, v < 0 ? (p_u32)((p_s32)v + 65536L) : (p_u32)v);
}
static void wr_U32(unsigned char *p, ce_t_U32 v) { p_store_u32le(p, v); }
static void wr_F32(unsigned char *p, ce_t_F32 v) { p_store_u32le(p, ce_f32_to_bits(v)); }

#define CE_SIZE_U08 1
#define CE_SIZE_S08 1
#define CE_SIZE_U16 2
#define CE_SIZE_S16 2
#define CE_SIZE_U32 4
#define CE_SIZE_F32 4

#define CE_X_SDEC(name, type, off, u, sc, lo, hi, dg, opts) \
    c->name = rd_##type(page + (off));
#define CE_X_ADEC(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    for (i = 0; i < (rows) * (cols); i++) \
        c->name[i] = rd_##type(page + (off) + i * CE_SIZE_##type);

void ce_cfg_decode(ce_cfg *c, const unsigned char *page)
{
    int i;
    CE_CFG_SCALARS(CE_X_SDEC)
    CE_CFG_ARRAYS(CE_X_ADEC)
}

#define CE_X_BDEC(name, byte, bit, off, on, since) \
    ce_cfg_bit_set(c, CE_BI_##name, (int)((page[(byte)] >> (bit)) & 1u));

void ce_cfg2_decode(ce_cfg *c, const unsigned char *page)
{
    int i;
    CE_CFG2_SCALARS(CE_X_SDEC)
    CE_CFG2_ARRAYS(CE_X_ADEC)
    CE_CFG2_BITS(CE_X_BDEC)
}

#define CE_X_SENC(name, type, off, u, sc, lo, hi, dg, opts) \
    wr_##type(page + (off), c->name);
#define CE_X_AENC(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    for (i = 0; i < (rows) * (cols); i++) \
        wr_##type(page + (off) + i * CE_SIZE_##type, c->name[i]);

void ce_cfg_encode(const ce_cfg *c, unsigned char *page)
{
    int i;
    CE_CFG_SCALARS(CE_X_SENC)
    CE_CFG_ARRAYS(CE_X_AENC)
}

#define CE_X_SZERO(name, type, off, u, sc, lo, hi, dg, opts) \
    c->name = 0;
#define CE_X_AZERO(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    for (i = 0; i < (rows) * (cols); i++) \
        c->name[i] = 0;

#define CE_X_BZERO(name, byte, bit, off, on, since) \
    ce_cfg_bit_set(c, CE_BI_##name, 0);

void ce_cfg2_zero(ce_cfg *c)
{
    int i;
    CE_CFG2_SCALARS(CE_X_SZERO)
    CE_CFG2_ARRAYS(CE_X_AZERO)
    CE_CFG2_BITS(CE_X_BZERO)
}

#define CE_X_SCOPY(name, type, off, u, sc, lo, hi, dg, opts) \
    dst->name = src->name;
#define CE_X_ACOPY(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    for (i = 0; i < (rows) * (cols); i++) \
        dst->name[i] = src->name[i];

#define CE_X_BCOPY(name, byte, bit, off, on, since) \
    ce_cfg_bit_set(dst, CE_BI_##name, CE_B(src, name));

void ce_cfg2_copy(ce_cfg *dst, const ce_cfg *src)
{
    int i;
    CE_CFG2_SCALARS(CE_X_SCOPY)
    CE_CFG2_ARRAYS(CE_X_ACOPY)
    CE_CFG2_BITS(CE_X_BCOPY)
}

/* the bit of a byte of the page is set to the field's value, its neighbours are kept */
#define CE_X_BENC(name, byte, bit, off, on, since) \
    page[(byte)] = (unsigned char)((page[(byte)] & ~(1u << (bit))) | ((unsigned)CE_B(c, name) << (bit)));

void ce_cfg2_encode(const ce_cfg *c, unsigned char *page)
{
    int i;
    CE_CFG2_SCALARS(CE_X_SENC)
    CE_CFG2_ARRAYS(CE_X_AENC)
    CE_CFG2_BITS(CE_X_BENC)
}

/* ---- the tune revision of each field ---- */
#define CE_X_SINCE(name, rev) { #name, rev },
const ce_since_row ce_since_tab[] = {
    CE_CFG_SINCE(CE_X_SINCE)
    CE_CFG2_SINCE(CE_X_SINCE)
    CE_P4_SINCE(CE_X_SINCE)
    { 0, 0 }
};

const ce_translate_row ce_translate_tab[] = {
    { "cylinderBankSelect1", 1 }, { "cylinderBankSelect2", 1 }, { "cylinderBankSelect3", 1 },
    { "cylinderBankSelect4", 1 }, { "cylinderBankSelect5", 1 }, { "cylinderBankSelect6", 1 },
    { "cylinderBankSelect7", 1 }, { "cylinderBankSelect8", 1 }, { "cylinderBankSelect9", 1 },
    { "cylinderBankSelect10", 1 }, { "cylinderBankSelect11", 1 }, { "cylinderBankSelect12", 1 },
    { 0, 0 }
};

int ce_field_translate(const ce_field *f)
{
    int i;

    for (i = 0; ce_translate_tab[i].name != 0; i++)
        if (strcmp(ce_translate_tab[i].name, f->name) == 0)
            return ce_translate_tab[i].translate;
    return 0;
}

int ce_field_since(int field)
{
    const ce_field *f;
    int i;

    if (field < 0 || field >= ce_cfg_nfields)
        return 0;
    f = &ce_cfg_fields[field];
    if (f->ty == CE_T_BIT)
        return f->since;
    for (i = 0; ce_since_tab[i].name != 0; i++)
        if (strcmp(ce_since_tab[i].name, f->name) == 0)
            return ce_since_tab[i].rev;
    return 0;
}

/* The revision of every field in one pass, without searching: an enumerator per field, in the
   order of ce_cfg_fields, gives each name its index at compile time, and one store per row of
   ce_since_tab puts the row's revision there. Used when a record of an older revision is decoded. */
#define CE_FI_S(name, type, off, u, sc, lo, hi, dg, opts) CE_FI_##name,
#define CE_FI_A(name, type, off, rows, cols, u, sc, lo, hi, dg) CE_FI_##name,
#define CE_FI_B(name, byte, bit, off, on, since) CE_FI_##name,
enum {
    CE_CFG_SCALARS(CE_FI_S)
    CE_CFG_ARRAYS(CE_FI_A)
    CE_CFG2_SCALARS(CE_FI_S)
    CE_CFG2_ARRAYS(CE_FI_A)
    CE_CFG2_BITS(CE_FI_B)
    CE_P4_SCALARS(CE_FI_S)
    CE_P4_ARRAYS(CE_FI_A)
    CE_P4_BITS(CE_FI_B)
    CE_FI_COUNT
};
P_STATIC_ASSERT(CE_FI_COUNT <= CE_SINCE_MAXF, since_maxf);

#define CE_X_SET(name, rev) out[CE_FI_##name] = (p_u8)(rev);
/* out[i] = ce_field_since(i) for every field i; returns the number of fields */
int ce_since_fill(p_u8 *out)
{
    int i;

    for (i = 0; i < CE_FI_COUNT; i++)
        out[i] = ce_cfg_fields[i].ty == CE_T_BIT ? ce_cfg_fields[i].since : 0;
    CE_CFG_SINCE(CE_X_SET)
    CE_CFG2_SINCE(CE_X_SET)
    CE_P4_SINCE(CE_X_SET)
    return CE_FI_COUNT;
}

/* the revision stamps (members), written only by the loader and the defaults, and the retired page-1 byte wbo_idx */
static const p_u16 readonly_members[] = {
    (p_u16)offsetof(ce_cfg, tune1_rev),
    (p_u16)offsetof(ce_cfg, tune2_rev),
    (p_u16)offsetof(ce_cfg, tune4_layout),
    (p_u16)offsetof(ce_cfg, tune4_rev),
    (p_u16)offsetof(ce_cfg, wbo_idx),         /* retired at rev 19 (canWbo1_reId): read by the loader's migration only */
    0xFFFFu
};

int ce_field_readonly(int field)
{
    p_u16 m;
    int i;

    if (field < 0 || field >= ce_cfg_nfields || ce_cfg_fields[field].ty == CE_T_BIT)
        return 0;
    m = ce_cfg_fields[field].member;
    for (i = 0; readonly_members[i] != 0xFFFFu; i++)
        if (readonly_members[i] == m)
            return 1;
    return 0;
}

void ce_cfg4_decode(ce_cfg *c, const unsigned char *page)
{
    int i;
    CE_P4_SCALARS(CE_X_SDEC)
    CE_P4_ARRAYS(CE_X_ADEC)
    CE_P4_BITS(CE_X_BDEC)
}

void ce_cfg4_encode(const ce_cfg *c, unsigned char *page)
{
    int i;
    CE_P4_SCALARS(CE_X_SENC)
    CE_P4_ARRAYS(CE_X_AENC)
    CE_P4_BITS(CE_X_BENC)
}

void ce_cfg4_zero(ce_cfg *c)
{
    int i;
    CE_P4_SCALARS(CE_X_SZERO)
    CE_P4_ARRAYS(CE_X_AZERO)
    CE_P4_BITS(CE_X_BZERO)
}

/* every reader/writer is used by some field; keep the unused ones quiet */
static void ce_cfg_unused(void)
{
    P_UNUSED(rd_U08);
    P_UNUSED(rd_S08);
    P_UNUSED(rd_U32);
    P_UNUSED(rd_F32);
    P_UNUSED(wr_F32);
    P_UNUSED(wr_U08);
    P_UNUSED(wr_S08);
    P_UNUSED(wr_U32);
}

static p_bool ascending(const p_s16 *v, int n)
{
    int i;
    for (i = 1; i < n; i++)
        if (v[i] <= v[i - 1])
            return P_FALSE;
    return P_TRUE;
}

static p_bool ascending_u8(const p_u8 *v, int n)
{
    int i;
    for (i = 1; i < n; i++)
        if (v[i] <= v[i - 1])
            return P_FALSE;
    return P_TRUE;
}

#define CHECK_BINS(arr) if (!ascending(c->arr, (int)P_ARRAY_LEN(c->arr))) return #arr " bins must ascend"

void ce_cfg_aux_pins(const ce_cfg *c, p_u8 *pins)
{
    pins[0] = c->pin_iacv;
    pins[1] = c->pin_vvt;
    pins[2] = c->pin_boost;
    pins[3] = c->pin_alt;
    pins[4] = c->pin_fp;
    pins[5] = c->pin_mainrly;
    pins[6] = c->pin_ac;
    pins[7] = c->pin_fan;
    pins[8] = c->pin_cel;
    pins[9] = c->pin_ls7;
}

/* Two jobs on one output: injectors, coils, each auxiliary slot and the tach are
   separate jobs (injectors may share an output with each other, as may coils, for
   wired-together pairs). 0 if none, else the output number. */
static int pin_clash(const ce_cfg *c)
{
    p_u8 owner[33], aux[CE_NAUX_PINS];
    int k, n = c->cylinders > CE_MAXCYL ? CE_MAXCYL : c->cylinders;

    memset(owner, 0, sizeof(owner));
    ce_cfg_aux_pins(c, aux);
#define CLAIM(p, job) do { int p_ = (p), j_ = (job); \
        if (p_ > 32) return p_; \
        if (p_ > 0) { if (owner[p_] && owner[p_] != j_) return p_; owner[p_] = (p_u8)j_; } \
    } while (0)
    for (k = 0; k < n; k++) {
        CLAIM(c->inj_pin[k], 1);
        CLAIM(c->ign_pin[k], 2);
    }
    for (k = 0; k < CE_NAUX_PINS; k++)
        CLAIM(aux[k], 3 + k);
    CLAIM(c->pin_tach, 3 + CE_NAUX_PINS);
#undef CLAIM
    return 0;
}

/* a decimal from the tune layout ("0.1", "-720"): value = *m / 10^*d; 0 if empty */
static int dec(const char *s, p_s64 *m, int *d)
{
    int neg = 0, frac = -1;

    if (*s == '\0')
        return 0;
    if (*s == '-') {
        neg = 1;
        s++;
    }
    *m = 0;
    for (; *s != '\0'; s++) {
        if (*s == '.') {
            frac = 0;
            continue;
        }
        *m = *m * 10 + (*s - '0');
        if (frac >= 0)
            frac++;
    }
    if (neg)
        *m = -*m;
    *d = frac < 0 ? 0 : frac;
    return 1;
}

static p_s64 pow10i(int n)
{
    p_s64 r = 1;
    while (n-- > 0)
        r *= 10;
    return r;
}

/* the limits of one field, as raw values compare: raw * sm / 10^sd in [lo, hi] */
/* number of quoted options in a list field's opts (the trigger types: rusEFI's count) */
static int opt_count(const char *s)
{
    int n = 0, inq = 0;

    if (strcmp(s, CE_OPTS_TT) == 0)
        return CE_TT_COUNT;
    for (; *s != '\0'; s++)
        if (*s == '"') {
            if (!inq)
                n++;
            inq = !inq;
        }
    return n;
}

void ce_field_range(const ce_field *f, ce_range *r)
{
    r->f32 = 0;
    r->flo = r->fhi = 0.0f;
    if (f->ty == CE_T_F32) {
        r->f32 = 1;
        r->on = f->lo[0] != '\0' && f->hi[0] != '\0';
        r->sd = r->ld = r->hd = r->dd = 0;
        r->sm = 1;
        r->lm = r->hm = 0;
        if (r->on) {
            r->flo = ce_dec_f(f->lo);
            r->fhi = ce_dec_f(f->hi);
        }
        return;
    }
    if (f->opts[0] != '\0') {
        /* a list field: its index is 0 .. options-1 (I1 holds for it like for a number) */
        r->on = 1;
        r->sd = r->ld = r->hd = r->dd = 0;
        r->sm = 1;
        r->lm = 0;
        r->hm = opt_count(f->opts) - 1;
        return;
    }
    r->on = dec(f->scale, &r->sm, &r->sd) && dec(f->lo, &r->lm, &r->ld) && dec(f->hi, &r->hm, &r->hd);
    if (r->on) {
        r->dd = r->sd;
        if (r->ld > r->dd)
            r->dd = r->ld;
        if (r->hd > r->dd)
            r->dd = r->hd;
        r->sm *= pow10i(r->dd - r->sd);
        r->lm *= pow10i(r->dd - r->ld);
        r->hm *= pow10i(r->dd - r->hd);
    }
}

int ce_range_outside_f(const ce_range *r, float v)
{
    if (!r->on)
        return !(v >= -FLT_MAX && v <= FLT_MAX);
    return !(v >= r->flo && v <= r->fhi);
}

int ce_field_bytes_outside(const ce_field *f, const ce_range *r, const unsigned char *in)
{
    p_s32 raw;
    int ok;
    float v;

    if (f->ty == CE_T_F32) {
        v = ce_f32_from_bits(p_load_u32le(in), &ok);
        return !ok || ce_range_outside_f(r, v);
    }
    return !ce_field_bytes_raw(f, in, &raw) || ce_range_outside(r, raw);
}

int ce_range_outside(const ce_range *r, p_s32 raw)
{
    p_s64 v = (p_s64)raw * r->sm;
    return r->on && (v < r->lm || v > r->hm);
}

int ce_ty_size(int ty)
{
    return ty == CE_T_U08 || ty == CE_T_S08 || ty == CE_T_BIT ? 1 : (ty == CE_T_U32 || ty == CE_T_F32 ? 4 : 2);
}

int ce_field_count(const ce_field *f)
{
    return f->rows > 0 ? f->rows * f->cols : 1;
}

/* the member offsets of the restart fields (CE_CFG_RESTART, CE_P2_<AREA>_RESTART) */
static const p_u16 restart_members[] = {
#define CE_X_RS(name) (p_u16)offsetof(ce_cfg, name),
    CE_CFG_RESTART(CE_X_RS)
    CE_CFG2_RESTART(CE_X_RS)
    CE_P4_RESTART(CE_X_RS)
#undef CE_X_RS
    0xFFFFu
};

/* the bit numbers (CE_BI_<name>, the member of a BIT field) of the restart bits (CE_P2_<AREA>_RESTART_BITS).
   A restart bit is held as its byte by ce_tune (L-BIT2: the byte holds no other bit). */
static const p_u16 restart_bit_members[] = {
#define CE_X_RSB(name) (p_u16)CE_BI_##name,
    CE_CFG2_RESTART_BITS(CE_X_RSB)
    CE_P4_RESTART_BITS(CE_X_RSB)
#undef CE_X_RSB
    0xFFFFu
};

int ce_field_restart(int field)
{
    p_u16 m;
    int i;

    if (field < 0 || field >= ce_cfg_nfields)
        return 0;
    if (ce_cfg_fields[field].ty == CE_T_BIT) {
        m = ce_cfg_fields[field].member;
        for (i = 0; restart_bit_members[i] != 0xFFFFu; i++)
            if (restart_bit_members[i] == m)
                return 1;
        return 0;
    }
    m = ce_cfg_fields[field].member;
    for (i = 0; restart_members[i] != 0xFFFFu; i++)
        if (restart_members[i] == m)
            return 1;
    return 0;
}

float ce_field_getf(const ce_cfg *c, const ce_field *f, int k)
{
    float v;

    if (f->ty != CE_T_F32)
        return 0.0f;
    memcpy(&v, (const unsigned char *)c + f->member + 4 * k, 4);
    return v;
}

p_s32 ce_field_get(const ce_cfg *c, const ce_field *f, int k)
{
    const unsigned char *b = (const unsigned char *)c + f->member;
    p_u8 u8;
    p_s8 s8;
    p_u16 u16;
    p_s16 s16;
    p_u32 u32;

    switch (f->ty) {
    case CE_T_BIT: return (p_s32)((c->cbits[f->member >> 5] >> (f->member & 31u)) & 1u);
    case CE_T_F32: return 0;
    case CE_T_U08: memcpy(&u8, b + k, 1); return (p_s32)u8;
    case CE_T_S08: memcpy(&s8, b + k, 1); return (p_s32)s8;
    case CE_T_U16: memcpy(&u16, b + 2 * k, 2); return (p_s32)u16;
    case CE_T_S16: memcpy(&s16, b + 2 * k, 2); return (p_s32)s16;
    default:       memcpy(&u32, b + 4 * k, 4); return u32 > 2147483647UL ? -1 : (p_s32)u32;
    }
}

void ce_field_enc(const ce_cfg *c, const ce_field *f, int k, unsigned char *out)
{
    const unsigned char *b = (const unsigned char *)c + f->member;
    p_u8 u8;
    p_s8 s8;
    p_u16 u16;
    p_s16 s16;
    p_u32 u32;
    float f32;

    switch (f->ty) {
    case CE_T_BIT: out[0] = (unsigned char)((unsigned)ce_field_get(c, f, k) << f->bit); break;
    case CE_T_F32: memcpy(&f32, b + 4 * k, 4); wr_F32(out, f32); break;
    case CE_T_U08: memcpy(&u8, b + k, 1); wr_U08(out, u8); break;
    case CE_T_S08: memcpy(&s8, b + k, 1); wr_S08(out, s8); break;
    case CE_T_U16: memcpy(&u16, b + 2 * k, 2); wr_U16(out, u16); break;
    case CE_T_S16: memcpy(&s16, b + 2 * k, 2); wr_S16(out, s16); break;
    default:       memcpy(&u32, b + 4 * k, 4); wr_U32(out, u32); break;
    }
}

void ce_field_dec(ce_cfg *c, const ce_field *f, int k, const unsigned char *in)
{
    unsigned char *b = (unsigned char *)c + f->member;
    p_u8 u8;
    p_s8 s8;
    p_u16 u16;
    p_s16 s16;
    p_u32 u32;
    float f32;

    switch (f->ty) {
    case CE_T_BIT: ce_cfg_bit_set(c, f->member, (int)((in[0] >> f->bit) & 1u)); break;
    case CE_T_F32: f32 = rd_F32(in); memcpy(b + 4 * k, &f32, 4); break;
    case CE_T_U08: u8 = rd_U08(in); memcpy(b + k, &u8, 1); break;
    case CE_T_S08: s8 = rd_S08(in); memcpy(b + k, &s8, 1); break;
    case CE_T_U16: u16 = rd_U16(in); memcpy(b + 2 * k, &u16, 2); break;
    case CE_T_S16: s16 = rd_S16(in); memcpy(b + 2 * k, &s16, 2); break;
    default:       u32 = rd_U32(in); memcpy(b + 4 * k, &u32, 4); break;
    }
}

int ce_field_bytes_raw(const ce_field *f, const unsigned char *in, p_s32 *raw)
{
    switch (f->ty) {
    case CE_T_BIT: *raw = (p_s32)((in[0] >> f->bit) & 1u); return 1;
    case CE_T_F32: *raw = 0; return 0;
    case CE_T_U08: *raw = (p_s32)rd_U08(in); return 1;
    case CE_T_S08: *raw = (p_s32)rd_S08(in); return 1;
    case CE_T_U16: *raw = (p_s32)rd_U16(in); return 1;
    case CE_T_S16: *raw = (p_s32)rd_S16(in); return 1;
    default:
        if (rd_U32(in) > 2147483647UL)
            return 0;
        *raw = (p_s32)rd_U32(in);
        return 1;
    }
}

void ce_field_raw_bytes(const ce_field *f, p_s32 raw, unsigned char *out)
{
    switch (f->ty) {
    case CE_T_BIT: out[0] = (unsigned char)(((unsigned)raw & 1u) << f->bit); break;
    case CE_T_F32: wr_F32(out, (float)raw); break;
    case CE_T_U08: wr_U08(out, (p_u8)raw); break;
    case CE_T_S08: wr_S08(out, (p_s8)raw); break;
    case CE_T_U16: wr_U16(out, (p_u16)raw); break;
    case CE_T_S16: wr_S16(out, (p_s16)raw); break;
    default:       wr_U32(out, (p_u32)raw); break;
    }
}

/* every number in the tune within the limits TunerStudio shows for it: a page written
   by hand or damaged in storage must not reach the engine (a fuel trim of -110 % used
   to wrap to an injector pulse of seconds). One table row per field, from the layout. */
static const char *check_ranges(const ce_cfg *c)
{
    static char why[48];
    ce_range r;
    int i, k, j, n;
    const ce_field *f;

    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        ce_field_range(f, &r);
        if (!r.on && !r.f32)
            continue;
        n = ce_field_count(f);
        for (k = 0; k < n; k++)
            if (r.f32 ? ce_range_outside_f(&r, ce_field_getf(c, f, k))
                      : ce_range_outside(&r, ce_field_get(c, f, k))) {
                const char *tail = " is out of range";
                for (j = 0; f->name[j] != '\0' && j < 30; j++)
                    why[j] = f->name[j];
                for (k = 0; tail[k] != '\0'; k++)
                    why[j++] = tail[k];
                why[j] = '\0';
                return why;
            }
    }
    return 0;
}

const char *ce_cfg_check(const ce_cfg *c)
{
    ce_tsk_cfg k;

    ce_tsk_tune(&k, c);
    return ce_cfg_check_tsk(c, &k);
}

const char *ce_cfg_check_tsk(const ce_cfg *c, const ce_tsk_cfg *tsk)
{
    const char *why;

    ce_cfg_unused();
    why = check_ranges(c);
    if (why != 0)
        return why;
    if (c->trigger_type > CE_TRIG_RUSEFI)
        return "unknown trigger type";
    if (tsk->two_stroke && c->trigger_type != CE_TRIG_RUSEFI)
        return "a two-stroke engine needs a rusEFI trigger shape";
    if (tsk->two_stroke && (c->ign_mode == CE_IGN_WASTED || c->inj_mode != CE_INJ_SEQ))
        return "a two-stroke engine needs coil on plug (or one coil) ignition and sequential injection";
    if (c->trigger_type == CE_TRIG_RUSEFI) {
        const char *m;
        ce_tcam_cfg k;
        /* the shape is built in the big buffer, for the length of this check; with the buffer
           held by someone else only a repeated question is answered (ce_trigrf_busy) */
        int held = ce_bigbuf_owner() == CE_BB_TRIGCHECK;
        ce_bigbuf *bb = ce_bigbuf_take(CE_BB_TRIGCHECK);

        ce_tcam_cfg_tune(&k, c);
        m = ce_trigrf_check_gaps(c->trig_rusefi, c->trig_rf_cam, c->trig_rf_teeth,
                                 c->trig_rf_skip, c->cylinders, &k, tsk, c, bb != 0 ? &bb->chk : 0);
        if (!held)
            ce_bigbuf_give(CE_BB_TRIGCHECK);
        if (m)
            return m;
    }
    if (c->trigger_type == CE_TRIG_SHAPE) {
        const char *m = ce_trigtab_check(ce_trigtab_shape(c->trig_shape), c->cylinders);
        if (m)
            return m;
    }
    if (c->trigger_type == CE_TRIG_WHEEL) {
        if (c->trig_teeth < 3 || c->trig_teeth > 120 || c->trig_missing < 1 || c->trig_missing > 3 ||
            c->trig_teeth - c->trig_missing < 2)
            return "the wheel needs 3-120 teeth, 1-3 missing, and at least 2 present";
        if (c->trig_on_cam > 1 || c->trig_cam > 1)
            return "a list setting has an invalid value";
        if (!c->trig_on_cam && !c->trig_cam && (c->cylinders & 1))
            return "an odd cylinder count needs 720-degree sync: a cam signal or a cam wheel";
    }
    if (c->displacement_cc < 100 || c->inj_flow < 50 || c->fuel_density < 500 || c->stoich < 500)
        return "engine or injector constants out of range";
    if (c->rev_limit <= c->crank_rpm || c->rev_hyst >= c->rev_limit)
        return "rev limit must be above cranking rpm";
    if (c->max_dwell < 1000 || c->max_dwell > 15000)
        return "max dwell must be 1-15 ms";
    if (c->map_v1 <= c->map_v0 || c->tps_v1 == c->tps_v0)
        return "MAP or TPS calibration voltages are equal";
    if (c->vref < 3000 || c->an_div < 1000 || c->vbat_div < 1000)
        return "ADC reference or divider out of range";
    CHECK_BINS(clt_mv);
    CHECK_BINS(iat_mv);
    CHECK_BINS(wue_bins);
    CHECK_BINS(crank_bins);
    CHECK_BINS(dead_bins);
    CHECK_BINS(dwell_bins);
    CHECK_BINS(ve_rpm);
    CHECK_BINS(ve_map);
    CHECK_BINS(ign_rpm);
    CHECK_BINS(ign_map);
    CHECK_BINS(lam_rpm);
    CHECK_BINS(lam_map);
    CHECK_BINS(idle_bins);
    CHECK_BINS(iat_adv_bins);
    CHECK_BINS(clt_adv_bins);
    CHECK_BINS(ase_bins);
    CHECK_BINS(clt_rev_bins);
    CHECK_BINS(ae_bins);
    CHECK_BINS(flex_bins);
    CHECK_BINS(mest_tps);
    CHECK_BINS(mest_rpm);
    CHECK_BINS(boost_rpm);
    CHECK_BINS(boost_tps);
    CHECK_BINS(vvt_rpm);
    CHECK_BINS(vvt_map);
    CHECK_BINS(gp1_rpm);
    CHECK_BINS(gp1_load);
    CHECK_BINS(gp2_rpm);
    CHECK_BINS(gp2_load);
    CHECK_BINS(phase_rpm);
    CHECK_BINS(phase_map);
    CHECK_BINS(knock_rpm);
    CHECK_BINS(prime_bins);
    CHECK_BINS(coast_rpm);
    if (c->load_mode > CE_LOAD_MAF || c->lambda_src > CE_LAM_CAN || c->rev_cut > CE_CUT_BOTH ||
        c->boost_mode > CE_BOOST_CLOSED || c->gp1_axis > CE_AXIS_VSS || c->gp2_axis > CE_AXIS_VSS)
        return "a list setting has an invalid value";
    {
        /* the firing order: each of cylinders 1..n exactly once, then zeros */
        unsigned seen = 0;
        int k, n = c->cylinders;
        if (n < 1 || n > CE_MAXCYL)
            return "cylinders must be 1 to 12";
        for (k = 0; k < CE_MAXCYL; k++) {
            int f = c->firing_order[k];
            if (k < n && (f < 1 || f > n || (seen & (1u << f))))
                return "the firing order must list each cylinder once";
            if (k >= n && f != 0)
                return "the firing order has more entries than cylinders";
            if (k < n)
                seen |= 1u << f;
        }
        if (c->ign_mode > CE_IGN_TWO || c->inj_mode > CE_INJ_POINT)
            return "invalid ignition or injection mode";
        if (c->ign_mode == CE_IGN_WASTED && (n & 1))
            return "wasted spark needs an even number of cylinders";   /* ce_cyl.c can run an odd count: the tune keeps refusing it */
        if (c->ign_mode == CE_IGN_TWO && (n & 1))
            return "two coils need an even number of cylinders";
        if (c->ign_mode == CE_IGN_SINGLE && (72000L % (long)n) != 0)
            return "one coil needs 720 degrees to divide evenly by the cylinder count";
    }
    if (pin_clash(c))
        return "one output is assigned to two jobs (or is above 32)";
    if (c->load_mode == CE_LOAD_MAF && !ascending(c->maf_mv, 16))
        return "maf_mv bins must ascend";
    /* the fuel models translated from rusEFI (ce_fuel.c): their bins only when used */
    if (c->tchg_mode > CE_TCHG_TABLE || c->ww_complex > 1 || c->inj_nl_mode > CE_INJNL_FORD)
        return "a list setting has an invalid value";
    if (c->tchg_mode == CE_TCHG_TABLE && !ascending(c->tchg_bins, 8))
        return "tchg_bins bins must ascend";
    if (c->iat_fuel_on && !ascending(c->iat_fuel_bins, 8))
        return "iat_fuel_bins bins must ascend";
    if (c->ww_complex && (!ascending(c->ww_clt_bins, 8) || !ascending_u8(c->ww_map_bins, 8)))
        return "ww_clt_bins and ww_map_bins bins must ascend";
    if (c->wot_on && !ascending(c->wot_time, 8))
        return "wot_time bins must ascend";
    if (c->ve_idle_on && (!ascending_u8(c->ve_idle_rpm, 4) || !ascending_u8(c->ve_idle_load, 4)))
        return "ve_idle_rpm and ve_idle_load bins must ascend";
    if (c->crank_tps_on && !ascending(c->crank_tps_bins, 8))
        return "crank_tps_bins bins must ascend";
    if (c->baro_corr_on && (!ascending_u8(c->baro_corr_kpa, 4) || !ascending_u8(c->baro_corr_rpm, 4)))
        return "baro_corr_kpa and baro_corr_rpm bins must ascend";
    if (c->lambda_src == CE_LAM_ANALOG && c->lam_v1 == c->lam_v0)
        return "analog lambda calibration voltages are equal";
    if (c->fps_comp && (c->fps_ref < 1000 || c->fps_rail < 1000))
        return "fuel pressure compensation needs reference and rail pressures";
    if (c->fan_off > c->fan_on || c->fan2_off > c->fan2_on)
        return "fan off temperature must be below the on temperature";
    if (c->idle_min > c->idle_max || c->vvt_min > c->vvt_max || c->boost_min > c->boost_max ||
        c->alt_min > c->alt_max)
        return "a controller's minimum is above its maximum";
    if (c->crank_dwell < 1000 || c->crank_dwell > c->max_dwell)
        return "cranking dwell must be 1 ms to the max dwell";
    why = ce_tcam_check(c);
    if (why != 0)
        return why;
    why = ce_cfg2_check(c);
    if (why != 0)
        return why;
    return ce_p4_check(c);
}
