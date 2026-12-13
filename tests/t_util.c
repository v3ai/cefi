/* t_util.c - helpers the tests share: building a tune field by field (ce_test_setf) and a
 * random tune whose every element is within its limits (the fuzz test). */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_tune.h"
#include "p_util.h"

static p_s64 floor_div(p_s64 a, p_s64 b)
{
    p_s64 q = a / b;
    if (a % b != 0 && a < 0)
        q--;
    return q;
}

static p_s64 ceil_div(p_s64 a, p_s64 b)
{
    p_s64 q = a / b;
    if (a % b != 0 && a > 0)
        q++;
    return q;
}

/* the raw counts an integer field may hold: its limits, within what its stored type holds */
static void span(const ce_field *f, const ce_range *r, p_s64 *lo, p_s64 *hi)
{
    switch (f->ty) {
    case CE_T_U08: *lo = 0; *hi = 255; break;
    case CE_T_S08: *lo = -128; *hi = 127; break;
    case CE_T_U16: *lo = 0; *hi = 65535L; break;
    case CE_T_S16: *lo = -32768L; *hi = 32767L; break;
    default: *lo = 0; *hi = 2147483647L; break;
    }
    if (r->on && r->sm > 0) {
        if (ceil_div(r->lm, r->sm) > *lo)
            *lo = ceil_div(r->lm, r->sm);
        if (floor_div(r->hm, r->sm) < *hi)
            *hi = floor_div(r->hm, r->sm);
    }
}

static void put_raw(ce_cfg *c, const ce_field *f, int k, p_s64 raw)
{
    unsigned char e[4];

    ce_field_raw_bytes(f, (p_s32)raw, e);
    ce_field_dec(c, f, k, e);
}

static void put_f32(ce_cfg *c, const ce_field *f, int k, float v)
{
    unsigned char e[4];

    p_store_u32le(e, ce_f32_to_bits(v));
    ce_field_dec(c, f, k, e);
}

int t_setf_try(ce_cfg *c, const char *name, float v, const char **why)
{
    int fi = ce_tune_find(name);
    const ce_field *f;
    ce_range r;
    p_s64 lo, hi, raw;
    float x, d, step;
    int i;

    if (fi < 0) {
        *why = "no such field";
        return 0;
    }
    f = &ce_cfg_fields[fi];
    if (ce_field_count(f) != 1) {
        *why = "not a scalar";
        return 0;
    }
    ce_field_range(f, &r);
    if (f->ty == CE_T_F32) {
        if (ce_range_outside_f(&r, v)) {
            *why = "out of range";
            return 0;
        }
        put_f32(c, f, 0, v);
        return 1;
    }
    /* raw count = v / scale: scale is sm / 10^dd */
    step = (float)r.sm;
    for (i = 0; i < r.dd; i++)
        step /= 10.0f;
    x = v / step;
    raw = (p_s64)(x < 0.0f ? x - 0.5f : x + 0.5f);
    d = x - (float)raw;
    if (d < 0.0f)
        d = -d;
    /* exact at the scale: the value is the count's value to float precision */
    if (d > 0.001f + (x < 0.0f ? -x : x) * 1.0e-6f) {
        *why = "not exact at the field's scale";
        return 0;
    }
    span(f, &r, &lo, &hi);
    if (raw < lo || raw > hi) {
        *why = "out of range";
        return 0;
    }
    put_raw(c, f, 0, raw);
    return 1;
}

void ce_test_setf(ce_cfg *c, const char *name, float v)
{
    const char *why = "";
    char what[96];
    int i, n = 0;

    if (t_setf_try(c, name, v, &why)) {
        t_check(1, "setf", __FILE__, __LINE__);
        return;
    }
    for (i = 0; name[i] != '\0' && n < 40; i++)
        what[n++] = name[i];
    what[n++] = ':';
    what[n++] = ' ';
    for (i = 0; why[i] != '\0' && n < 90; i++)
        what[n++] = why[i];
    what[n] = '\0';
    t_check(0, what, __FILE__, __LINE__);
}

static p_u32 next(p_u32 *s)
{
    *s = (p_u32)(*s * 1664525UL + 1013904223UL);
    return *s >> 8;
}

void t_random_tune(ce_cfg *c, p_u32 *seed)
{
    int i, k, n;
    ce_range r;
    p_s64 lo, hi, raw;
    float a, b, v, u;
    const ce_field *f;

    memset(c, 0, sizeof(*c));
    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        ce_field_range(f, &r);
        n = ce_field_count(f);
        for (k = 0; k < n; k++) {
            if (f->ty == CE_T_F32) {
                a = r.on ? r.flo : -1000.0f;
                b = r.on ? r.fhi : 1000.0f;
                u = (float)(next(seed) & 0xFFFFu) / 65535.0f;
                v = a * (1.0f - u) + b * u;      /* no overflow for wide limits */
                if (v < a || v > b)
                    v = a;
                put_f32(c, f, k, v);
            } else {
                span(f, &r, &lo, &hi);
                /* a quarter of the elements sit on a limit, where the corner cases are */
                switch (next(seed) & 7u) {
                case 0: raw = lo; break;
                case 1: raw = hi; break;
                default: raw = lo + (p_s64)((p_u32)(next(seed)) % (p_u32)(hi - lo + 1)); break;
                }
                put_raw(c, f, k, raw);
            }
        }
    }
    c->tune1_rev = CE_TUNE_REV;          /* the revision stamps are the firmware's, not a tune's */
    c->tune2_rev = CE_TUNE_REV;
    c->wbo_idx = 0;                      /* retired at rev 19: the byte is a gap */
    c->tune4_layout = CE_P4_LAYOUT;
    c->tune4_rev = CE_TUNE_REV;
}
