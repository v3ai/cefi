/* test_gen.c - the layout's own consistency: the generated constants header (ce_cfg_gen.h)
 * against the field table, the per-area byte budgets against CE_CFG_RAM_MAX, the limits of the
 * U32 fields, the scaled-field accessor lists (CE_P2_<AREA>_F) and ce_test_setf. */
#include <float.h>
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_tune.h"
#include "ce_cfg_gen.h"

/* compile-time use of the generated limits (the point of the header) */
P_STATIC_ASSERT(CE_HI_cylinders <= CE_MAXCYL, gen_cylinders);
P_STATIC_ASSERT(CE_N_inj_pin == CE_MAXCYL, gen_inj_pin);
P_STATIC_ASSERT(CE_ROWS_ve == CE_ROWS_ve && CE_N_ve == CE_ROWS_ve * CE_COLS_ve, gen_ve);

static int declared(const ce_field *f)
{
    return ce_ty_size(f->ty) * ce_field_count(f);
}

/* ---------------------------------------------------------------- generated header */

/* a generated float literal (a double constant) is the float the limit string parses to */
static int f32_lit(double lit, float want)
{
    float got = (float)lit;

    return memcmp(&got, &want, sizeof(got)) == 0;
}

static void gen_one(const char *name, int n, int rows, int cols, double lo, double hi, int restart)
{
    int fi = ce_tune_find(name);
    const ce_field *f;
    ce_range r;
    p_s64 l, h;

    if (fi < 0) {
        t_check(0, name, __FILE__, __LINE__);
        return;
    }
    f = &ce_cfg_fields[fi];
    EQ(n, ce_field_count(f));
    EQ(rows, f->rows ? f->rows : 1);
    EQ(cols, f->rows ? f->cols : 1);
    EQ(restart, ce_field_restart(fi));
    ce_field_range(f, &r);
    if (r.on && !r.f32) {
        /* raw * sm in [lm, hm]: the limits as raw counts, clamped to the stored type */
        l = r.lm / r.sm + (r.lm % r.sm > 0 ? 1 : 0);
        h = r.hm / r.sm - (r.hm % r.sm < 0 ? 1 : 0);
        if (f->ty == CE_T_U08 && h > 255)
            h = 255;
        if (f->ty == CE_T_S08 && (l < -128 || h > 127)) {
            l = l < -128 ? -128 : l;
            h = h > 127 ? 127 : h;
        }
        if (f->ty == CE_T_U16 && h > 65535L)
            h = 65535L;
        if ((f->ty == CE_T_S16) && (l < -32768L || h > 32767L)) {
            l = l < -32768L ? -32768L : l;
            h = h > 32767L ? 32767L : h;
        }
        if (f->ty == CE_T_U32 && h > 2147483647L)
            h = 2147483647L;
        CHECK(lo >= (double)l && lo <= (double)l);      /* exact: counts are below 2^53 */
        CHECK(hi >= (double)h && hi <= (double)h);
    } else if (r.on) {
        /* F32: the literals are the limit strings, as the firmware's float parser reads them */
        CHECK(f32_lit(lo, r.flo));
        CHECK(f32_lit(hi, r.fhi));
    }
}

#define GEN_S(name, type, off, u, sc, lo, hi, dg, opts) \
    gen_one(#name, CE_N_##name, CE_ROWS_##name, CE_COLS_##name, (double)(CE_LO_##name), (double)(CE_HI_##name), CE_RESTART_##name);
#define GEN_A(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    gen_one(#name, CE_N_##name, CE_ROWS_##name, CE_COLS_##name, (double)(CE_LO_##name), (double)(CE_HI_##name), CE_RESTART_##name);

static void gen_header(void)
{
    /* every field of both pages has its constants, equal to what the table says */
    CE_CFG_SCALARS(GEN_S)
    CE_CFG_ARRAYS(GEN_A)
    CE_CFG2_SCALARS(GEN_S)
    CE_CFG2_ARRAYS(GEN_A)
    /* the F32 literal path (also the sensors' floats above): fractional, negative, large limits */
    CHECK(f32_lit(-0.5, ce_dec_f("-0.5")) && f32_lit(2.25, ce_dec_f("2.25")));
    CHECK(f32_lit(0.005, ce_dec_f("0.005")) && f32_lit(1000000.0, ce_dec_f("1000000")));
    CHECK(f32_lit(65.535, ce_dec_f("65.535")) && !f32_lit(65.536, ce_dec_f("65.535")));
    EQ(CE_N_ve, 256);
    EQ(CE_HI_cylinders, 12);
    EQ(CE_RESTART_cylinders, 1);
    EQ(CE_RESTART_rev_limit, 0);
}

/* ---------------------------------------------------------------- budgets */

/* the declared bytes of fields i0..i1-1 of the field table: the sizes of the numbers, and the bits of
   the BIT fields counted as bits, rounded up to a byte (the area's, as the budget is) */
static int declared_run(int i0, int i1)
{
    int i, d = 0, nbits = 0;

    for (i = i0; i < i1; i++) {
        if (ce_cfg_fields[i].ty == CE_T_BIT)
            nbits++;
        else
            d += declared(&ce_cfg_fields[i]);
    }
    return d + (nbits + 7) / 8;
}

/* the BIT fields of fields i0..i1-1 */
static int bits_run(int i0, int i1)
{
    int i, n = 0;

    for (i = i0; i < i1; i++)
        if (ce_cfg_fields[i].ty == CE_T_BIT)
            n++;
    return n;
}

/* the declared bytes of one area: its scalars, arrays and bits */
static int area_declared(const ce_p2_area *r)
{
    return declared_run(r->f_first, r->f_end) + declared_run(r->a_first, r->a_end) +
           declared_run(r->b_first, r->b_end);
}

static void budgets(void)
{
    int a, d, p1, p4, sum = 0, tot = 0, nbits = 0, rounded = 0, a_bits_;

    p1 = declared_run(0, ce_cfg_nfields1);
    p4 = declared_run(ce_cfg_nfields2, ce_cfg_nfields);
    for (a = 0; a < CE_P2_NAREAS; a++) {
        const ce_p2_area *r = &ce_p2_areas[a];

        d = area_declared(r);
        tot += d;
        a_bits_ = bits_run(r->f_first, r->f_end) + bits_run(r->a_first, r->a_end) + bits_run(r->b_first, r->b_end);
        nbits += a_bits_;
        rounded += (a_bits_ + 7) / 8;
        sum += r->budget;
        CHECK(r->budget >= 0);
        CHECK(d <= r->budget);                      /* the area stays within its budget */
        CHECK(r->budget <= r->size);                /* and its reservation holds it */
    }
    /* the budgets of every area, with page 1 and page 4 declared and the padding allowance,
       fit the one copy of the tune (the sum rule of docs/TUNE_LAYOUT.md) */
    CHECK(p1 + sum + p4 + CE_CFG_PAD_ALLOW <= CE_CFG_RAM_MAX);
    CHECK(p1 + tot + p4 <= CE_CFG_RAM_MAX);
    CHECK((long)sizeof(ce_cfg) <= (long)CE_CFG_RAM_MAX);
    /* the bits of all the areas share the words of cbits: the area totals count each area's bits
       rounded up to a byte, which can add a byte over what the packed words need */
    CHECK((long)sizeof(ce_cfg) >= (long)(p1 + tot - rounded + (nbits + 7) / 8 + p4));
    /* alignment-ordered members: nothing is lost to padding but a few bytes of the bit words
       and the struct's tail */
    CHECK((long)sizeof(ce_cfg) - (long)(p1 + tot + p4) <= (long)CE_CFG_PAD_ALLOW);
}

/* The BIT fields: unique (byte, bit), inside the page, 0..7, none on page 1; no page-2 or page-4 U08 is
   a 0..1 two-option list (it must be a BIT: lint L-BIT1); a byte that holds a restart bit holds nothing
   else (L-BIT2: ce_tune holds a restart bit as its byte, and a second bit in it would be held with it). */
static void bit_lints(void)
{
    int i, j, nb = 0, bad1 = 0, bad2 = 0, dup = 0, range = 0, o1;
    const ce_field *f, *g;

    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        if (f->ty == CE_T_BIT) {
            nb++;
            if (f->page == 0 || f->bit > 7 || f->offset < 0 || f->offset >= ce_cfg_page_size(f->page))
                range++;
            for (j = 0; j < i; j++) {
                g = &ce_cfg_fields[j];
                if (g->ty == CE_T_BIT && g->page == f->page && g->offset == f->offset && g->bit == f->bit)
                    dup++;
            }
            if (ce_field_restart(i))
                for (j = 0; j < ce_cfg_nfields; j++) {
                    g = &ce_cfg_fields[j];
                    if (j != i && g->page == f->page && g->ty != CE_T_BIT && g->rows == 0 &&
                        g->offset == f->offset)
                        bad2++;
                    if (j != i && g->page == f->page && g->ty == CE_T_BIT && g->offset == f->offset)
                        bad2++;
                }
        } else if (i >= ce_cfg_nfields1 && f->ty == CE_T_U08 && f->rows == 0 && f->opts[0] != '\0') {
            /* two options (four quotes) on a byte: L-BIT1 */
            o1 = 0;
            for (j = 0; f->opts[j] != '\0'; j++)
                if (f->opts[j] == '"')
                    o1++;
            if (o1 == 4)
                bad1++;
        }
    }
    CHECK(nb > 0);
    EQ(range, 0);
    EQ(dup, 0);
    EQ(bad1, 0);
    EQ(bad2, 0);
    EQ(nb, CE_NBITS);
    EQ(CE_NBITW, (CE_NBITS + 31) / 32 + (CE_NBITS % 32 == 0 ? 1 : 0));
}

/* a U32 count above 2147483647 is no value (ce_field_get): no field may allow one, and every
   F32 field has limits that are finite and ordered */
static void limits(void)
{
    int i;
    ce_range r;
    const ce_field *f;

    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        ce_field_range(f, &r);
        if (f->ty == CE_T_U32 && r.on)
            CHECK(r.hm / r.sm <= 2147483647L);
        if (f->ty == CE_T_F32) {
            CHECK(r.on && r.f32);
            CHECK(r.flo <= r.fhi && r.fhi < FLT_MAX && r.flo > -FLT_MAX);
        }
    }
}

/* ---------------------------------------------------------------- accessor lists */

/* a scaled-field accessor's factor equals the field's scale string, within a float's rounding */
static int factor_ok(const char *name, float factor)
{
    int fi = ce_tune_find(name);
    float want, d;

    if (fi < 0)
        return 0;
    want = ce_dec_f(ce_cfg_fields[fi].scale);
    d = factor - want;
    if (d < 0.0f)
        d = -d;
    return d <= want * 1.0e-6f;
}

#define F_CHECK(name, factor) t_check(factor_ok(#name, (factor)), "CE_P2_<AREA>_F: " #name, __FILE__, __LINE__);

/* a list to try the check on: a real field and its scale */
#define FAKE_F(X) X(stoich, 0.01f) X(vref, 0.001f)

static void accessors(void)
{
    CE_CFG2_F(F_CHECK)
    FAKE_F(F_CHECK)
    CHECK(!factor_ok("stoich", 0.02f));
    CHECK(!factor_ok("no_such_field", 1.0f));
}

/* ---------------------------------------------------------------- ce_test_setf */

static void setf(void)
{
    static ce_cfg c;
    const char *why = "";
    int fi;

    memset(&c, 0, sizeof(c));
    ce_test_setf(&c, "rev_limit", 7000.0f);
    EQ(c.rev_limit, 7000);
    ce_test_setf(&c, "stoich", 14.7f);
    EQ(c.stoich, 1470);
    ce_test_setf(&c, "vref", 3.3f);
    EQ(c.vref, 3300);
    ce_test_setf(&c, "stoich", 6.5f);
    EQ(c.stoich, 650);
    /* refused, and nothing is set */
    CHECK(!t_setf_try(&c, "stoich", 21.0f, &why));          /* above its limit */
    EQ(c.stoich, 650);
    CHECK(!t_setf_try(&c, "stoich", 14.705f, &why));        /* not a multiple of 0.01 */
    CHECK(!t_setf_try(&c, "rev_limit", 500.0f, &why));      /* below its limit */
    CHECK(!t_setf_try(&c, "rev_limit", 7000.5f, &why));
    CHECK(!t_setf_try(&c, "ve", 1.0f, &why));               /* an array, not a scalar */
    CHECK(!t_setf_try(&c, "no_such_field", 1.0f, &why));
    EQ(c.rev_limit, 7000);
    /* a random tune stays within every limit */
    {
        p_u32 seed = 99u;
        ce_range r;
        int i, k, bad = 0;
        const ce_field *f;

        t_random_tune(&c, &seed);
        for (i = 0; i < ce_cfg_nfields; i++) {
            f = &ce_cfg_fields[i];
            ce_field_range(f, &r);
            for (k = 0; k < ce_field_count(f); k++)
                if (f->ty == CE_T_F32 ? ce_range_outside_f(&r, ce_field_getf(&c, f, k))
                                      : ce_range_outside(&r, ce_field_get(&c, f, k)))
                    bad++;
        }
        EQ(bad, 0);
    }
    fi = ce_tune_find("rev_limit");
    CHECK(fi >= 0);
}

void test_gen(void)
{
    gen_header();
    budgets();
    bit_lints();
    limits();
    accessors();
    setf();
}
