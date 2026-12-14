/* test_rev.c - tune revisions (CE_TUNE_REV): the SINCE lists, the read-only revision stamps, and
 * loading a record written by an older (or newer) firmware. A stored page is decoded only for the
 * fields of the revision it was written with; the later fields keep their factory default. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_tune.h"

static unsigned char r1[CE_PAGE_SIZE], r2[CE_PAGE2_SIZE], ref2[CE_PAGE2_SIZE], refm[CE_PAGE2_SIZE], got2[CE_PAGE2_SIZE];
static ce_cfg c, d, def;

/* load page 1 and a page 2 record of n2 bytes */
static int load2(ce_cfg *out, size_t n2)
{
    return t_tune_load(out, r1, CE_PAGE_SIZE, r2, n2, 0);
}

static void since_lists(void)
{
    int i, j, bad = 0, nb = 0, dup = 0, n1 = 0;
    const ce_field *f;

    for (i = 0; i < ce_since_n; i++) {
        j = ce_since_tab[i].field;
        if (j >= ce_cfg_nfields || ce_cfg_fields[j].ty == CE_T_BIT || ce_since_tab[i].rev < 1 ||
            ce_since_tab[i].rev > CE_TUNE_REV)
            bad++;
        for (j = 0; j < i; j++)
            if (ce_since_tab[j].field == ce_since_tab[i].field)
                dup++;
        n1++;
    }
    EQ(bad, 0);
    EQ(dup, 0);
    /* the one-pass fill equals the lookup */
    {
        static p_u8 sn[CE_SINCE_MAXF];
        int wbad = 0;

        EQ(ce_since_fill(sn), ce_cfg_nfields);
        for (i = 0; i < ce_cfg_nfields; i++)
            if (sn[i] != ce_field_since(i))
                wbad++;
        EQ(wbad, 0);
    }
    /* the lists against the field table by name: the table above goes by the enum's order */
    {
#define X_NAMED(name, rev) { #name, rev },
        static const struct { const char *name; int rev; } named[] = {
            CE_CFG_SINCE(X_NAMED)
            CE_CFG2_SINCE(X_NAMED)
            CE_P4_SINCE(X_NAMED)
            { 0, 0 }
        };
#undef X_NAMED
        int nbad = 0;

        for (i = 0; named[i].name != 0; i++) {
            j = ce_tune_find(named[i].name);
            if (j < 0 || ce_field_since(j) != named[i].rev)
                nbad++;
        }
        EQ(nbad, 0);
        EQ(i, ce_since_n);
    }
    CHECK(n1 > 0);
    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        if (f->ty == CE_T_BIT) {
            nb++;
            CHECK(f->since >= 1 && f->since <= CE_TUNE_REV);
        }
        CHECK(ce_field_since(i) <= CE_TUNE_REV);
    }
    EQ(ce_field_since(ce_tune_find("rev_limit")), 0);            /* a page-1 field of the rusefi-port set */
    EQ(ce_field_since(ce_tune_find("tune1_rev")), 1);
    EQ(ce_field_since(ce_tune_find("tune_layout")), 0);
    EQ(ce_field_since(ce_tune_find("map_sensor_type")), 1);      /* a sensor field */
    EQ(ce_field_since(ce_tune_find("sens_en")), 1);              /* a BIT */
    EQ(ce_field_since(-1), 0);
    CHECK(nb > 0);
}

/* the stamps: written by the firmware only */
static void stamps(void)
{
    static ce_tune t;
    unsigned char b[2];
    int f1 = ce_tune_find("tune1_rev"), f2 = ce_tune_find("tune2_rev");

    ce_cfg_defaults(&c);
    EQ(c.tune1_rev, CE_TUNE_REV);
    EQ(c.tune2_rev, CE_TUNE_REV);
    CHECK(f1 >= 0 && f2 >= 0);
    EQ(ce_field_readonly(f1), 1);
    EQ(ce_field_readonly(f2), 1);
    EQ(ce_field_readonly(ce_tune_find("tune_layout")), 0);
    EQ(ce_field_readonly(ce_tune_find("rev_limit")), 0);
    ce_tune_init(&t, &c);
    /* TunerStudio reads them (the page CRC covers the bytes) and cannot change them */
    ce_tune_read(&t, 0, CE_TUNE1_REV_OFF, b, 2);
    EQ(b[0], CE_TUNE_REV);
    EQ(b[1], 0);
    b[0] = 9;
    b[1] = 9;
    EQ(ce_tune_write(&t, 0, CE_TUNE1_REV_OFF, b, 2, 10u), CE_TS_OK);
    EQ(c.tune1_rev, CE_TUNE_REV);
    EQ(ce_tune_write(&t, 1, CE_TUNE2_REV_OFF, b, 2, 11u), CE_TS_OK);
    EQ(c.tune2_rev, CE_TUNE_REV);
    EQ(t.hold.nr, 0);
    EQ(ce_tune_set(&t, f1, 0, 7.0f, 12u), CE_TUNE_REFUSED);
    EQ(ce_tune_set(&t, f2, 0, 7.0f, 12u), CE_TUNE_REFUSED);
    EQ(c.tune1_rev, CE_TUNE_REV);
    /* a burn writes the current revision, whatever was stored */
    ce_cfg_encode(&c, r1);
    EQ(r1[CE_TUNE1_REV_OFF], CE_TUNE_REV);
    ce_cfg2_encode(&c, r2);
    EQ(r2[CE_TUNE2_REV_OFF], CE_TUNE_REV);
}

/* the bytes of page 2 that belong to the sensors area (the sens fields are revision 1) */
static void sens_garbage(unsigned char *p, int fill)
{
    size_t k;

    for (k = (size_t)CE_P2_SENS_OFF; k < (size_t)(CE_P2_SENS_OFF + CE_P2_SENS_SIZE); k++)
        p[k] = (unsigned char)(fill >= 0 ? fill : (int)((k * 37u + 11u) & 0x7Fu));
}

static void old_records(void)
{
    int fl, fi;
    size_t n;

    ce_cfg_defaults(&def);
    ce_cfg_encode(&def, r1);
    ce_cfg2_encode(&def, ref2);
    /* an old settings page beside a stored page 1 takes the fan thresholds from page 1 (rev 21 migration): the
       cefi factory 95 / 90 and 100 / 95 C, not the page-2 defaults 92 / 88 and 95 / 91 */
    d = def;
    d.fanOnTemperature = 95;
    d.fanOffTemperature = 90;
    d.fan2OnTemperature = 100;
    d.fan2OffTemperature = 95;
    ce_cfg2_encode(&d, refm);

    /* the rusefi-port record: 8192 bytes (a CEF2 of 8204), no revision, nothing in the sensor bytes
       but zero: every sensor field loads at its factory default (no zero bias resistor, no zero
       vssFilterReciprocal) */
    memcpy(r2, ref2, sizeof(r2));
    sens_garbage(r2, 0);
    r2[CE_TUNE2_REV_OFF] = 0;
    r2[CE_TUNE2_REV_OFF + 1] = 0;
    memset(r2 + 8192, 0, sizeof(r2) - 8192);
    fl = load2(&c, 8192);
    EQ(fl, 0);
    ce_cfg2_encode(&c, got2);
    CHECK(memcmp(got2, refm, sizeof(got2)) == 0);
    fi = ce_tune_find("vssFilterReciprocal");
    CHECK(ce_field_get(&c, &ce_cfg_fields[fi], 0) != 0);
    fi = ce_tune_find("clt_bias_resistor");
    CHECK(fi >= 0 && ce_field_getf(&c, &ce_cfg_fields[fi], 0) > 1.0f);     /* not 0 ohm */
    EQ(c.tune2_rev, CE_TUNE_REV);

    /* a step-4 record of this tree before 4d: sensor bytes with values, no revision; they are not
       read (the format of a development tree, not a release): the defaults */
    sens_garbage(r2, -1);
    fl = load2(&c, 8192);
    EQ(fl, 0);
    ce_cfg2_encode(&c, got2);
    CHECK(memcmp(got2, refm, sizeof(got2)) == 0);

    /* a record at this revision: the sensor bytes are read */
    memcpy(r2, ref2, sizeof(r2));
    d = def;
    CE_SETB(&d, sens_use_map, 1);
    CE_SETB(&d, sens_use_tps, 1);
    ce_cfg2_encode(&d, r2);
    n = sizeof(r2);
    fl = load2(&c, n);
    EQ(fl, 0);
    EQ(CE_B(&c, sens_use_map), 1);
    EQ(CE_B(&c, sens_use_tps), 1);
    EQ(CE_B(&c, sens_use_clt), CE_B(&def, sens_use_clt));

    /* a record from a newer firmware: the fields this one knows are decoded as stored */
    r2[CE_TUNE2_REV_OFF] = 77;
    fl = load2(&c, n);
    EQ(fl, 0);
    EQ(CE_B(&c, sens_use_map), 1);
    EQ(c.tune2_rev, CE_TUNE_REV);

    /* a refused page 2 resets page 2 only: page 1 stays as stored, whatever else changed */
    ce_cfg_defaults(&d);
    d.rev_limit = 6543;
    ce_cfg_encode(&d, r1);
    ce_cfg2_encode(&def, r2);
    r2[8190] = 99;                                     /* tune2_layout of another layout */
    fl = load2(&c, sizeof(r2));
    EQ(fl, CE_LOAD_P2_BAD | CE_LOAD_P2_DEFAULTS);
    EQ(c.rev_limit, 6543);
    ce_cfg_defaults(&d);
    ce_cfg_encode(&d, r1);
}

/* the retired page-1 byte wbo_idx (rev 19) moves to canWbo1_reId on load, unless the settings page is of this revision */
static void wbo_migration(void)
{
    ce_cfg_defaults(&def);
    ce_cfg_encode(&def, r1);
    ce_cfg2_encode(&def, r2);
    r1[1700] = 3;
    r1[CE_TUNE1_REV_OFF] = 18;                         /* a tune stored before the rusEFI id field */
    r1[CE_TUNE1_REV_OFF + 1] = 0;
    r2[CE_TUNE2_REV_OFF] = 18;
    r2[CE_TUNE2_REV_OFF + 1] = 0;
    (void)load2(&c, sizeof(r2));
    EQ(c.canWbo1_reId, 3);
    EQ(c.wbo_idx, 3);                                  /* kept in RAM until a rev-19 settings page is stored */
    /* a boot that migrated, then a burn of page 1 alone (TunerStudio burns the dirty pages only): the stored
       page 1 is of this revision, the settings page is still the old one */
    ce_cfg_encode(&c, r1);
    EQ(r1[1700], 3);                                   /* the byte survives the page-1 burn */
    (void)load2(&c, sizeof(r2));
    EQ(c.canWbo1_reId, 3);                             /* the next boot migrates again: the id is not lost */
    /* a power cut while the settings page is written leaves the old record: same result */
    (void)load2(&c, sizeof(r2));
    EQ(c.canWbo1_reId, 3);
    /* the settings page burned at last: its id is the one, and the byte is a gap again */
    ce_cfg2_encode(&c, r2);
    (void)load2(&c, sizeof(r2));
    EQ(c.canWbo1_reId, 3);
    EQ(c.wbo_idx, 0);
    ce_cfg_encode(&c, r1);
    EQ(r1[1700], 0);
    /* the id changed in settings-2 and burned there alone: the settings page wins over a stale byte */
    r1[1700] = 3;
    c.canWbo1_reId = 5;
    ce_cfg2_encode(&c, r2);
    (void)load2(&c, sizeof(r2));
    EQ(c.canWbo1_reId, 5);
    r2[CE_TUNE2_REV_OFF] = CE_TUNE_REV;                /* settings page already migrated: its id wins */
    r1[1700] = 3;
    r1[CE_TUNE1_REV_OFF] = 18;
    r2[CE_TUNE2_REV_OFF] = CE_TUNE_REV;
    ce_cfg_defaults(&def);
    ce_cfg2_encode(&def, r2);
    (void)load2(&c, sizeof(r2));
    EQ(c.canWbo1_reId, 0);
    r1[CE_TUNE1_REV_OFF] = CE_TUNE_REV;                /* a page 1 of this revision with a zero byte: a gap */
    r1[1700] = 0;
    r2[CE_TUNE2_REV_OFF] = 18;
    (void)load2(&c, sizeof(r2));
    EQ(c.canWbo1_reId, 0);
    EQ(ce_field_readonly(ce_tune_find("wbo_idx")), 1);
    ce_cfg_defaults(&def);
    ce_cfg_encode(&def, r1);
    ce_cfg2_encode(&def, r2);
}

/* the retired page-1 fan thresholds (0.1 C) move to the page-2 whole-degree fields on load while the settings page is
   older than revision 21, and survive a burn of page 1 alone */
static void fan_migration(void)
{
    ce_cfg_defaults(&def);
    def.fan_on = 855;                                  /* rounds to 86 */
    def.fan_off = 805;                                 /* 81 */
    def.fan2_on = 1300;                                /* 130 */
    def.fan2_off = 0;
    ce_cfg_encode(&def, r1);
    ce_cfg_defaults(&def);
    ce_cfg2_encode(&def, r2);
    r2[CE_TUNE2_REV_OFF] = 20;                         /* a settings page of before the fan fields */
    r2[CE_TUNE2_REV_OFF + 1] = 0;
    (void)load2(&c, sizeof(r2));
    EQ(c.fanOnTemperature, 86);
    EQ(c.fanOffTemperature, 81);
    EQ(c.fan2OnTemperature, 130);
    EQ(c.fan2OffTemperature, 0);
    EQ(c.fan_on, 855);                                 /* kept in RAM */
    /* a burn of page 1 alone, the settings page still the old one: the next boot migrates again */
    ce_cfg_encode(&c, r1);
    (void)load2(&c, sizeof(r2));
    EQ(c.fanOnTemperature, 86);
    EQ(c.fan2OffTemperature, 0);
    /* no settings page at all: the same */
    (void)load2(&c, 0);
    EQ(c.fanOnTemperature, 86);
    /* the settings page burned at last (revision 21 or later): its own values win over page 1 */
    c.fanOnTemperature = 90;
    ce_cfg2_encode(&c, r2);
    (void)load2(&c, sizeof(r2));
    EQ(c.fanOnTemperature, 90);
    EQ(c.fanOffTemperature, 81);
    ce_cfg_defaults(&def);
    ce_cfg_encode(&def, r1);
    ce_cfg2_encode(&def, r2);
}

void test_rev(void)
{
    since_lists();
    stamps();
    old_records();
    wbo_migration();
    fan_migration();
}
