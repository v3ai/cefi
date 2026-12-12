/* test_bit.c - the BIT field type: one bit of a byte of the page, kept in ce_cfg.cbits. The page
 * codec (encode / decode), the TunerStudio window codec (ce_tune_read / ce_tune_write), ce_tune_set
 * and the stored record all agree on it; an old record's 0 / 1 bytes decode to the same values. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_tune.h"

static ce_cfg c, d;
static ce_tune t;
static unsigned char pg[CE_PAGE2_SIZE], win[16];

/* 1 if field i is a BIT that has its byte to itself (the converted U08 booleans: bit 0 of a byte no other BIT shares) */
static int alone(int i)
{
    int k;

    if (ce_cfg_fields[i].ty != CE_T_BIT || ce_cfg_fields[i].bit != 0)
        return 0;
    for (k = 0; k < ce_cfg_nfields; k++)
        if (k != i && ce_cfg_fields[k].ty == CE_T_BIT && ce_cfg_fields[k].page == ce_cfg_fields[i].page &&
            ce_cfg_fields[k].offset == ce_cfg_fields[i].offset)
            return 0;
    return 1;
}

/* the first BIT field of the table that has its byte to itself (the knock controller's twelve bank bits
   share two bytes, as rusEFI's knockBankCyl1..12 do) */
static int first_bit(void)
{
    int i;

    for (i = 0; i < ce_cfg_nfields; i++)
        if (alone(i))
            return i;
    return -1;
}

static void table(void)
{
    int i, nb = 0, nsens = 0;
    const ce_field *f;

    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        if (f->ty != CE_T_BIT)
            continue;
        nb++;
        EQ(strcmp(f->type, "BIT"), 0);
        EQ(ce_ty_size(f->ty), 1);
        EQ(ce_type_size(f->type), 1);
        EQ(ce_field_count(f), 1);
        CHECK(f->member < CE_NBITS);
        CHECK(f->bit <= 7);
        CHECK(f->opts[0] == '"');                       /* two labels */
        if (strcmp(f->name, "sens_en") == 0 || strcmp(f->name, "clutchDownPin") == 0)
            nsens++;
    }
    EQ(nb, CE_NBITS);
    EQ(nsens, 2);
    CHECK(CE_NBITW * 32 > CE_NBITS);
    /* the generated constants know them */
    EQ(ce_tune_find("sens_en") >= 0, 1);
}

/* the page codec: encode keeps the neighbouring bits of a byte, decode takes only its own bit */
static void codec(void)
{
    int fi = first_bit();
    const ce_field *f = &ce_cfg_fields[fi];
    int off = f->offset;

    memset(&c, 0, sizeof(c));
    memset(pg, 0xFF, sizeof(pg));
    ce_cfg2_encode(&c, pg);
    EQ(pg[off] & (1 << f->bit), 0);                       /* its bit cleared ... */
    EQ(pg[off] | (1 << f->bit), 0xFF);                    /* ... the neighbours kept */
    ce_cfg_bit_set(&c, f->member, 1);
    ce_cfg2_encode(&c, pg);
    EQ(pg[off] & (1 << f->bit), 1 << f->bit);
    memset(&d, 0, sizeof(d));
    memset(pg, 0, sizeof(pg));
    pg[off] = (unsigned char)(0xFE | (1 << f->bit));      /* any other bits of the byte do not count */
    ce_cfg2_decode(&d, pg);
    EQ(ce_field_get(&d, f, 0), 1);
    pg[off] = (unsigned char)(0xFF & ~(1 << f->bit));
    ce_cfg2_decode(&d, pg);
    EQ(ce_field_get(&d, f, 0), 0);
    /* zero and copy */
    ce_cfg_bit_set(&c, f->member, 1);
    ce_cfg2_zero(&c);
    EQ(ce_field_get(&c, f, 0), 0);
    ce_cfg_bit_set(&d, f->member, 1);
    ce_cfg2_copy(&c, &d);
    EQ(ce_field_get(&c, f, 0), 1);
    /* CE_B / CE_SETB on a named field */
    CE_SETB(&c, sens_en, 0);
    EQ(CE_B(&c, sens_en), 0);
    CE_SETB(&c, sens_en, 1);
    EQ(CE_B(&c, sens_en), 1);
    CE_SETB(&c, sens_en, 0);
    EQ(c.cbits[CE_BI_sens_en >> 5] & (1u << (CE_BI_sens_en & 31)), 0);
}

/* TunerStudio: a read gives the byte, a write of the byte (other bits set or not) sets the bit */
static void tune_window(void)
{
    int fi = ce_tune_find("sens_use_map");
    const ce_field *f = &ce_cfg_fields[fi];
    float v;

    ce_cfg_defaults(&c);
    ce_tune_init(&t, &c);
    CE_SETB(&c, sens_use_map, 0);
    ce_tune_read(&t, 1, (size_t)f->offset, win, 1);
    EQ(win[0], 0);
    win[0] = 0xFF;                                         /* the other seven bits are no field: ignored */
    EQ(ce_tune_write(&t, 1, (size_t)f->offset, win, 1, 10u), CE_TS_OK);
    EQ(CE_B(&c, sens_use_map), 1);
    ce_tune_read(&t, 1, (size_t)f->offset, win, 1);
    EQ(win[0], 1);
    EQ(t.hold.nr, 0);                                      /* a bit is always in range: nothing is held */
    win[0] = 0xFE;
    EQ(ce_tune_write(&t, 1, (size_t)f->offset, win, 1, 11u), CE_TS_OK);
    EQ(CE_B(&c, sens_use_map), 0);
    /* a window that covers the byte among its neighbours */
    {
        unsigned char w[8];
        size_t o = (size_t)f->offset - 2u;

        ce_tune_read(&t, 1, o, w, 8);
        w[2] = 1;
        EQ(ce_tune_write(&t, 1, o, w, 8, 12u), CE_TS_OK);
        EQ(CE_B(&c, sens_use_map), 1);
    }
    /* ce_tune_set takes 0 and 1, refuses the rest; get gives them back */
    EQ(ce_tune_set(&t, fi, 0, 0.0f, 13u), CE_TUNE_APPLIED);
    EQ(CE_B(&c, sens_use_map), 0);
    EQ(ce_tune_set(&t, fi, 0, 1.0f, 14u), CE_TUNE_APPLIED);
    EQ(CE_B(&c, sens_use_map), 1);
    EQ(ce_tune_set(&t, fi, 0, 2.0f, 15u), CE_TUNE_REFUSED);
    EQ(ce_tune_set(&t, fi, 0, -1.0f, 15u), CE_TUNE_REFUSED);
    EQ(CE_B(&c, sens_use_map), 1);
    EQ(ce_tune_get(&t, fi, 0, &v), 1);
    CHECK(v > 0.9f && v < 1.1f);
    EQ(ce_tune_get(&t, fi, 1, &v), 0);
    /* live edits count */
    {
        p_u32 lv = t.live_ver;

        EQ(ce_tune_set(&t, fi, 0, 1.0f, 16u), CE_TUNE_APPLIED);     /* same value */
        EQ(t.live_ver, lv);
        EQ(ce_tune_set(&t, fi, 0, 0.0f, 17u), CE_TUNE_APPLIED);
        CHECK(t.live_ver != lv);
    }
}

/* an old record (booleans as bytes 0 / 1) decodes to the same values as a BIT */
static void old_record(void)
{
    static unsigned char r1[CE_PAGE_SIZE], r2[CE_PAGE2_SIZE];
    int i, n = 0, bad = 0;
    const ce_field *f;
    ce_cfg a;

    ce_cfg_defaults(&c);
    ce_cfg_encode(&c, r1);
    memset(r2, 0, sizeof(r2));
    ce_cfg2_encode(&c, r2);
    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        if (alone(i) && !ce_field_restart(i)) {    /* (a restart bit decides what a tune may be: twoStroke) */
            r2[f->offset] = (unsigned char)((n++ & 1) ? 1 : 0);      /* alternate 1, 0 as a U08 would */
        }
    }
    EQ(t_tune_load(&a, r1, CE_PAGE_SIZE, r2, CE_PAGE2_SIZE, 0), 0);
    n = 0;
    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        if (alone(i) && !ce_field_restart(i) && ce_field_get(&a, f, 0) != ((n++ & 1) ? 1 : 0))
            bad++;
    }
    EQ(bad, 0);
}

void test_bit(void)
{
    table();
    codec();
    tune_window();
    old_record();
}
