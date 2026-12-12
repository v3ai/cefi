/* test_p4.c - page 4, the second tables (rusEFI page4_s, src/core/ce_p4_second.{h,c}): defaults copied
 * from the primary tables, the record and its revision stamps, loading beside the other pages (a valid
 * record survives a refused page 1), the restart inputs, and the upgrade / downgrade matrix of the
 * stored formats (docs/TUNE_LAYOUT.md, "Revisions"). */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_tune.h"

static ce_cfg c, d, def;
static unsigned char r1[CE_PAGE_SIZE], r2[CE_PAGE2_SIZE], r4[CE_P4_RECORD_SIZE];

static int load(ce_cfg *out, int have1, int have2, int have4, size_t n4)
{
    ce_rec rec[CE_STORE_NPAGES];

    memset(rec, 0, sizeof(rec));
    if (have1) {
        rec[CE_PG_SET1].p = r1;
        rec[CE_PG_SET1].n = CE_PAGE_SIZE;
    }
    if (have2) {
        rec[CE_PG_SET2].p = r2;
        rec[CE_PG_SET2].n = CE_PAGE2_SIZE;
    }
    if (have4) {
        rec[CE_PG_SECOND].p = r4;
        rec[CE_PG_SECOND].n = n4;
    }
    return ce_tune_load(out, rec, 0);
}

static void records(const ce_cfg *from)
{
    memset(r1, 0, sizeof(r1));
    memset(r2, 0, sizeof(r2));
    memset(r4, 0, sizeof(r4));
    ce_cfg_encode(from, r1);
    ce_cfg2_encode(from, r2);
    ce_cfg4_encode(from, r4);
}

static void defaults(void)
{
    int i;

    ce_cfg_defaults(&c);
    CHECK(ce_cfg_check(&c) == 0);
    /* rusEFI secondTablesSetDefaults: the primary tables and axes are copied */
    for (i = 0; i < 256; i++) {
        EQ(c.secondVeTable[i], c.ve[i]);
        EQ(c.secondIgnitionTable[i], c.ign[i]);
    }
    for (i = 0; i < 16; i++) {
        EQ(c.secondVeRpmBins[i], c.ve_rpm[i]);
        EQ(c.secondIgnitionRpmBins[i], c.ign_rpm[i]);
        EQ(c.secondVeLoadBins[i], (c.ve_map[i] + 5) / 10);      /* 0.1 kPa to kPa, rounded */
        EQ(c.secondIgnitionLoadBins[i], (c.ign_map[i] + 5) / 10);
    }
    /* the blend curves are setLinearCurve(0, 100): blendBins x0.1, blendValues x0.5 */
    EQ(c.secondVeBlendBins[0], 0);
    EQ(c.secondVeBlendBins[3], 429);
    EQ(c.secondVeBlendBins[7], 1000);
    EQ(c.secondVeBlendValues[7], 200);
    EQ(c.secondIgnitionBlendValues[2], 57);
    CHECK(memcmp(c.secondVeBlendBins, c.secondIgnitionBlendBins, sizeof(c.secondVeBlendBins)) == 0);
    /* the torque table is zero (rusEFI ZERO_STRUCT), its axes setRpmTableBin and 0..100 (PARITY D7) */
    EQ(c.torqueTable[0], 0);
    EQ(c.torqueTable[35], 0);
    EQ(c.torqueRpmBins[0], 650);
    EQ(c.torqueRpmBins[1], 800);
    EQ(c.torqueRpmBins[5], 7000);
    EQ(c.torqueLoadBins[0], 0);
    EQ(c.torqueLoadBins[5], 100);
    EQ(c.secondVeTableInput, 0);
    EQ(c.secondIgnitionTableInputMode, 0);
    EQ(c.secondVeBlendParameter, 0);
    EQ(c.tune4_layout, CE_P4_LAYOUT);
    EQ(c.tune4_rev, CE_TUNE_REV);
}

/* the byte layout of page4_s, as rusefi_mre_f4.ini lists it */
static void layout(void)
{
    static const struct { const char *name; int off, n, sz; } want[] = {
        { "secondVeTable", 0, 256, 2 }, { "secondVeLoadBins", 512, 16, 2 }, { "secondVeRpmBins", 544, 16, 2 },
        { "secondVeTableInput", 576, 1, 2 }, { "secondVeTableInputMode", 578, 1, 1 },
        { "secondVeBlendParameter", 579, 1, 1 }, { "secondVeBlendBins", 580, 8, 2 },
        { "secondVeBlendValues", 596, 8, 1 }, { "secondIgnitionTable", 604, 256, 2 },
        { "secondIgnitionLoadBins", 1116, 16, 2 }, { "secondIgnitionRpmBins", 1148, 16, 2 },
        { "secondIgnitionTableInput", 1180, 1, 2 }, { "secondIgnitionTableInputMode", 1182, 1, 1 },
        { "secondIgnitionBlendParameter", 1183, 1, 1 }, { "secondIgnitionBlendBins", 1184, 8, 2 },
        { "secondIgnitionBlendValues", 1200, 8, 1 }, { "torqueTable", 1208, 36, 1 },
        { "torqueRpmBins", 1244, 6, 2 }, { "torqueLoadBins", 1256, 6, 2 },
        { "tune4_layout", 1268, 1, 2 }, { "tune4_rev", 1270, 1, 2 }
    };
    size_t k;
    int fi, end = 0;

    for (k = 0; k < sizeof(want) / sizeof(want[0]); k++) {
        fi = ce_tune_find(want[k].name);
        CHECK(fi >= ce_cfg_nfields2);
        if (fi < 0)
            continue;
        EQ(ce_cfg_fields[fi].page, CE_PG_SECOND);
        EQ(ce_cfg_fields[fi].offset, want[k].off);
        EQ(ce_field_count(&ce_cfg_fields[fi]), want[k].n);
        EQ(ce_ty_size(ce_cfg_fields[fi].ty), want[k].sz);
        if (want[k].off + want[k].n * want[k].sz > end)
            end = want[k].off + want[k].n * want[k].sz;
    }
    EQ(end, CE_P4_RECORD_SIZE);
    EQ(ce_cfg_nfields - ce_cfg_nfields2, (int)(sizeof(want) / sizeof(want[0])));
    EQ(ce_field_readonly(ce_tune_find("tune4_layout")), 1);
    EQ(ce_field_readonly(ce_tune_find("tune4_rev")), 1);
    EQ(ce_field_readonly(ce_tune_find("torqueTable")), 0);
    EQ(ce_field_restart(ce_tune_find("secondVeTableInput")), 1);
    EQ(ce_field_restart(ce_tune_find("secondIgnitionTableInput")), 1);
    EQ(ce_field_restart(ce_tune_find("secondVeBlendParameter")), 0);
}

/* the flash source: the record is the page and its two stamps, whole */
static void source(void)
{
    static ce_tune t;
    ce_tune_src s;
    unsigned char b[CE_P4_RECORD_SIZE];

    ce_cfg_defaults(&c);
    c.secondVeTable[5] = 777;
    c.torqueTable[7] = 12;
    ce_tune_init(&t, &c);
    ce_tune_src_init(&s, &t, 0);
    EQ(s.src.len(s.src.ctx, CE_PG_SECOND), CE_P4_RECORD_SIZE);
    EQ(s.src.len(s.src.ctx, CE_PG_LTFT), 0);
    s.src.read(s.src.ctx, CE_PG_SECOND, 0, b, CE_P4_RECORD_SIZE);
    EQ(b[10], 777 & 0xFF);
    EQ(b[11], 777 >> 8);
    EQ(b[1208 + 7], 12);
    EQ(b[CE_TUNE4_LAYOUT_OFF], CE_P4_LAYOUT);
    EQ(b[CE_TUNE4_REV_OFF], CE_TUNE_REV);
    ce_cfg_defaults(&d);
    ce_cfg4_decode(&d, b);
    EQ(d.secondVeTable[5], 777);
    EQ(d.torqueTable[7], 12);
    /* TunerStudio's page is the first 1268 bytes; it cannot write the stamps */
    {
        unsigned char w[8] = { 9, 9, 9, 9, 9, 9, 9, 9 };

        EQ(ce_tune_write(&t, CE_PG_SECOND, CE_P4_SIZE - 4, w, 8, 10u), CE_TS_OK);
        EQ(c.tune4_layout, CE_P4_LAYOUT);
        EQ(c.tune4_rev, CE_TUNE_REV);
        EQ(c.torqueLoadBins[5], 0x0909);               /* the last 4 bytes of the page were written: within 65000 */
    }
}

/* the two switch inputs are restart fields: held until the engine stops, then applied */
static void restart(void)
{
    static ce_tune t;
    unsigned char w[2];
    int fi = ce_tune_find("secondVeTableInput");

    ce_cfg_defaults(&c);
    ce_tune_init(&t, &c);
    w[0] = 12;
    w[1] = 0;
    EQ(ce_tune_write(&t, CE_PG_SECOND, 576, w, 2, 5u), CE_TS_OK);
    EQ(c.secondVeTableInput, 0);                           /* held */
    EQ(t.hold.nr, 1);
    EQ(ce_tune_tick(&t, 20u, 0), CE_TUNE_IDLE);             /* the engine runs */
    EQ(c.secondVeTableInput, 0);
    EQ(ce_tune_tick(&t, 30u, 1), CE_TUNE_RESTART);          /* stopped: applied */
    EQ(c.secondVeTableInput, 12);
    EQ(t.hold.nr, 0);
    /* a value above the field's limit (511) is held as out of range and the tune is bad */
    w[0] = 0x00;
    w[1] = 0x04;
    EQ(ce_tune_write(&t, CE_PG_SECOND, 576, w, 2, 40u), CE_TS_OK);
    EQ(c.secondVeTableInput, 12);
    EQ(t.hold.nr, 1);
    CHECK(ce_tune_burn_check(&t) != 0);
    EQ(ce_tune_set(&t, fi, 0, 100.0f, 50u), CE_TUNE_HELD);
    w[0] = 12;
    w[1] = 0;
    EQ(ce_tune_write(&t, CE_PG_SECOND, 576, w, 2, 60u), CE_TS_OK);
    EQ(t.hold.nr, 0);
}

/* loading beside the other pages */
static void loading(void)
{
    int fl;

    /* a stored page 4 is used as it is */
    ce_cfg_defaults(&c);
    c.secondVeTable[17] = 321;
    c.secondIgnitionTableInputMode = 2;
    c.torqueTable[3] = 12;
    records(&c);
    ce_cfg_defaults(&d);
    fl = load(&d, 1, 1, 1, CE_P4_RECORD_SIZE);
    EQ(fl, 0);
    EQ(d.secondVeTable[17], 321);
    EQ(d.secondIgnitionTableInputMode, 2);
    EQ(d.torqueTable[3], 12);
    EQ(d.tune4_rev, CE_TUNE_REV);

    /* no page 4: copied from the page 1 that was stored (not the factory one) */
    ce_cfg_defaults(&c);
    c.ve[20] = 555;
    c.ve_map[15] = 3999;                                   /* 399.9 kPa */
    records(&c);
    fl = load(&d, 1, 1, 0, 0);
    EQ(fl, CE_LOAD_P4_DEFAULTS);
    EQ(d.ve[20], 555);
    EQ(d.secondVeTable[20], 555);
    EQ(d.secondVeLoadBins[15], 400);

    /* a stored page 4 of another layout, or a failing value, is refused: its defaults, page 1 and 2 kept */
    ce_cfg_defaults(&c);
    c.rev_limit = 6600;
    c.secondVeTable[9] = 600;
    records(&c);
    r4[CE_TUNE4_LAYOUT_OFF] = 7;
    fl = load(&d, 1, 1, 1, CE_P4_RECORD_SIZE);
    EQ(fl, CE_LOAD_P4_BAD | CE_LOAD_P4_DEFAULTS);
    EQ(d.rev_limit, 6600);
    EQ(d.secondVeTable[9], d.ve[9]);
    r4[CE_TUNE4_LAYOUT_OFF] = CE_P4_LAYOUT;
    r4[CE_TUNE4_REV_OFF] = 0;                              /* an older revision: a field of revision 1 is not read */
    fl = load(&d, 1, 1, 1, CE_P4_RECORD_SIZE);
    EQ(fl, 0);
    EQ(d.secondVeTable[9], d.ve[9]);
    r4[CE_TUNE4_REV_OFF] = CE_TUNE_REV;
    fl = load(&d, 1, 1, 1, CE_P4_RECORD_SIZE);
    EQ(fl, 0);
    EQ(d.secondVeTable[9], 600);
    r4[18] = 0xFF;                                         /* secondVeTable[9] = 0x?? above 999 */
    r4[19] = 0xFF;
    fl = load(&d, 1, 1, 1, CE_P4_RECORD_SIZE);
    EQ(fl, CE_LOAD_P4_BAD | CE_LOAD_P4_DEFAULTS);
    EQ(d.secondVeTable[9], d.ve[9]);
    EQ(d.rev_limit, 6600);
    /* a record longer than ours is not one of ours (a firmware that knows a bigger page 4 wrote it) */
    records(&c);
    fl = load(&d, 1, 1, 1, CE_P4_RECORD_SIZE + 4);
    EQ(fl, CE_LOAD_P4_DEFAULTS);

    /* a refused page 1 does not discard a valid page 4 (rusEFI's loadExtraPages runs after
       loadConfiguration); a refused page 2 neither */
    ce_cfg_defaults(&c);
    c.secondVeTable[1] = 888;
    c.rev_limit = 6600;
    records(&c);
    r1[4092] = 9;                                          /* tune_layout of another layout */
    fl = load(&d, 1, 1, 1, CE_P4_RECORD_SIZE);
    EQ(fl, CE_LOAD_DEFAULTS | CE_LOAD_BAD);
    EQ(d.secondVeTable[1], 888);
    CHECK(d.rev_limit != 6600);
    records(&c);
    r2[8190] = 9;
    fl = load(&d, 1, 1, 1, CE_P4_RECORD_SIZE);
    EQ(fl, CE_LOAD_P2_BAD | CE_LOAD_P2_DEFAULTS);
    EQ(d.secondVeTable[1], 888);
    EQ(d.rev_limit, 6600);
}

/* the stored formats of every firmware that wrote a tune, against this one (RAM_PLAN amendment A,
   section 6.4) */
static void matrix(void)
{
    int fl, i;
    static ce_cfg a;
    ce_rec rec[CE_STORE_NPAGES];

    ce_cfg_defaults(&def);
    /* main: page 1 alone (CEFI) */
    ce_cfg_defaults(&c);
    c.rev_limit = 6100;
    records(&c);
    fl = load(&a, 1, 0, 0, 0);
    EQ(fl, CE_LOAD_P2_DEFAULTS | CE_LOAD_P4_DEFAULTS);
    EQ(a.rev_limit, 6100);
    EQ(CE_B(&a, sens_en), CE_B(&def, sens_en));

    /* rusefi-port: CEF2 of 8192 bytes with the demo_* bytes (8064 - 8091) and no CEF4: the demo bytes are
       not read, the settings-2 fields that are not revision 0 are the factory's */
    records(&c);
    memset(r2 + 8192, 0, sizeof(r2) - 8192);
    for (i = 8064; i < 8092; i++)
        r2[i] = (unsigned char)(0x40 + (i & 7));
    r2[CE_TUNE2_REV_OFF] = 0;
    r2[CE_TUNE2_REV_OFF + 1] = 0;
    for (i = CE_P2_SENS_OFF; i < CE_P2_SENS_OFF + CE_P2_SENS_SIZE; i++)
        r2[i] = 0;
    memset(rec, 0, sizeof(rec));
    rec[0].p = r1;
    rec[0].n = CE_PAGE_SIZE;
    rec[1].p = r2;
    rec[1].n = 8192;
    fl = ce_tune_load(&a, rec, 0);
    EQ(fl, CE_LOAD_P4_DEFAULTS);
    CHECK(ce_cfg_check(&a) == 0);
    EQ(a.rev_limit, 6100);
    EQ(a.vssFilterReciprocal, def.vssFilterReciprocal);
    EQ(a.ignBlends1_blendBins[3], 429);

    /* a CEF2 longer than this firmware's page 2 (a later firmware's): refused, the factory settings-2 */
    records(&c);
    memset(rec, 0, sizeof(rec));
    rec[0].p = r1;
    rec[0].n = CE_PAGE_SIZE;
    rec[1].p = r2;
    rec[1].n = CE_PAGE2_SIZE + 4;
    rec[CE_PG_SECOND].p = r4;
    rec[CE_PG_SECOND].n = CE_P4_RECORD_SIZE;
    fl = ce_tune_load(&a, rec, 0);
    EQ(fl, CE_LOAD_P2_DEFAULTS);
}

void test_p4(void)
{
    defaults();
    layout();
    source();
    restart();
    loading();
    matrix();
}
