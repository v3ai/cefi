/* test_upgrade.c - the upgrade from the rusefi-port firmware (8641ab5, the release miata-ecus runs): its
 * tune sector as that firmware wrote it (tests/fixtures/rusefi_port_store.h: a factory burn, then a tune
 * with every field away from its default where that firmware's checks allow), read by this firmware the
 * way the F405 platform boots: the two-sector store with the old log in sector 11 (generation 0), the
 * record index, ce_tune_load. Every field of the old firmware is checked by name against the value it
 * stored; every newer field must hold its factory default (or the value a migration gives it). Then the
 * tune is burned as TunerStudio burns it (page 1, settings-2, the second tables) and booted again: the
 * same tune, now in the sequenced sector 10, with the revision of this firmware. */
#include <stdlib.h>
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_tune.h"
#include "ce_store.h"
#include "ce_p4_second.h"
#include "fixtures/rusefi_port_store.h"

#define USZ 65536                     /* a sector big enough for every page of this firmware */
static unsigned char usec[2][USZ];
static ce_cfg uc, uc2, udef, u4;
static ce_tune ut;
static unsigned char ua[CE_PAGE2_SIZE], ub[CE_PAGE2_SIZE];

static int u_erase(void *ctx, int s)
{
    (void)ctx;
    memset(usec[s], 0xFF, USZ);
    return 1;
}

static int u_word(void *ctx, int s, size_t off, p_u32 v)
{
    unsigned char *p = usec[s] + off;

    (void)ctx;
    p[0] &= (unsigned char)v;                 /* flash: a program can only clear bits */
    p[1] &= (unsigned char)(v >> 8);
    p[2] &= (unsigned char)(v >> 16);
    p[3] &= (unsigned char)(v >> 24);
    return 1;
}

static const ce_store2_io uio = { 0, 0, 0, u_erase, u_word, 0 };
static const ce_store2_map umap = { { usec[0], usec[1] }, USZ, 4 };

static int u_boot(ce_cfg *c)
{
    ce_store2_index x;
    ce_rec rec[CE_STORE_NPAGES];
    int i;

    ce_store2_index_build(&umap, &x);
    for (i = 0; i < CE_STORE_NPAGES; i++)
        rec[i].p = ce_store2_index_find(&x, i, &rec[i].n);
    return ce_tune_load(c, rec, 0);
}

/* the old firmware's raw count of element k of field f, from its newest record */
static p_s32 rp_raw(const rp_field *f, int k)
{
    size_t n = 0;
    const unsigned char *p = ce_store_find(rp_store, sizeof(rp_store), f->page, &n);
    int sz = f->type[1] == '0' ? 1 : (f->type[1] == '1' ? 2 : 4);
    p_u32 u;

    if (p == 0 || (size_t)f->offset + (size_t)(f->n * sz) > n)
        return -99999;
    p += f->offset + k * sz;
    u = p[0];
    if (sz > 1)
        u |= (p_u32)p[1] << 8;
    if (sz > 2)
        u |= (p_u32)p[2] << 16 | (p_u32)p[3] << 24;
    if (f->type[0] == 'S' && sz == 1 && u >= 0x80u)
        return (p_s32)u - 256;
    if (f->type[0] == 'S' && sz == 2 && u >= 0x8000u)
        return (p_s32)u - 65536L;
    return (p_s32)u;
}

/* the fields the old firmware had and this one does not keep (tests/tune_fields_retired.txt) */
static int rp_retired(const char *name)
{
    return strcmp(name, "demo_gain") == 0 || strcmp(name, "demo_mode") == 0 || strcmp(name, "demo_bins") == 0 ||
           strcmp(name, "demo_tab") == 0;
}

/* the old firmware's raw count of element 0 of a field, by name */
static p_s32 rp_raw_name(const char *name)
{
    int i;

    for (i = 0; rp_fields[i].name; i++)
        if (strcmp(rp_fields[i].name, name) == 0)
            return rp_raw(&rp_fields[i], 0);
    return -99999;
}

/* every field of the old firmware: the value it stored, in this firmware's units. `burned`: a settings page
   of this firmware is stored, so the retired wbo_idx byte is a gap (0; its id is canWbo1_reId now). Returns the
   mismatches. */
static int rp_compare(const ce_cfg *c, int burned, int *nel)
{
    int i, k, bad = 0;

    *nel = 0;
    for (i = 0; rp_fields[i].name; i++) {
        const rp_field *f = &rp_fields[i];
        int fi = ce_tune_find(f->name);
        const ce_field *g;

        if (fi < 0) {
            if (!rp_retired(f->name)) {
                printf("upgrade: %s is gone\n", f->name);
                bad++;
            }
            continue;
        }
        g = &ce_cfg_fields[fi];
        if (ce_field_count(g) != f->n) {
            printf("upgrade: %s has %d elements, was %d\n", f->name, ce_field_count(g), f->n);
            bad++;
            continue;
        }
        for (k = 0; k < f->n; k++) {
            p_s32 was = rp_raw(f, k), now = ce_field_get(c, g, k);

            (*nel)++;
            if (burned && strcmp(f->name, "wbo_idx") == 0)
                was = 0;
            if (g->ty == CE_T_F32 || strcmp(g->scale, f->scale) != 0) {
                float a = (float)was * (*f->scale ? ce_dec_f(f->scale) : 1.0f);
                float b = g->ty == CE_T_F32 ? ce_field_getf(c, g, k) : (float)now * (*g->scale ? ce_dec_f(g->scale) : 1.0f);
                float tol = g->ty == CE_T_F32 ? 1e-5f + 1e-6f * (a < 0 ? -a : a) : 0.5f * ce_dec_f(g->scale);

                if (a - b > tol || b - a > tol) {
                    printf("upgrade: %s[%d] stored %ld (x %s), now %ld (x %s)\n", f->name, k, (long)was, f->scale,
                           (long)now, g->scale);
                    bad++;
                }
            } else if (was != now) {
                printf("upgrade: %s[%d] stored %ld, now %ld\n", f->name, k, (long)was, (long)now);
                bad++;
            }
        }
    }
    return bad;
}

static int rp_has(const char *name)
{
    int i;

    for (i = 0; rp_fields[i].name; i++)
        if (strcmp(rp_fields[i].name, name) == 0)
            return 1;
    return 0;
}

/* the fields a load migrates from the old firmware's page 1 (ce_tune_load): checked by migrated() */
static int migrated_name(const char *name)
{
    return strcmp(name, "canWbo1_reId") == 0 || strcmp(name, "fanOnTemperature") == 0 ||
           strcmp(name, "fanOffTemperature") == 0 || strcmp(name, "fan2OnTemperature") == 0 ||
           strcmp(name, "fan2OffTemperature") == 0;
}

/* tenths of a degree to whole degrees, half away from zero, in -40 .. 250 (fanOnTemperature's limits) */
static long whole_c(p_s32 t)
{
    long v = t >= 0 ? (t + 5) / 10 : -((-t + 5) / 10);

    return v < -40 ? -40 : v > 250 ? 250 : v;
}

/* the migrations: the wideband id (rev 19) and the fan thresholds (rev 21) from the stored page 1 */
static void migrated(const ce_cfg *c)
{
    EQ(c->canWbo1_reId, rp_raw_name("wbo_idx"));
    CHECK(rp_raw_name("wbo_idx") != 0);                  /* the fixture has an id to migrate */
    EQ(c->fanOnTemperature, whole_c(rp_raw_name("fan_on")));
    EQ(c->fanOffTemperature, whole_c(rp_raw_name("fan_off")));
    EQ(c->fan2OnTemperature, whole_c(rp_raw_name("fan2_on")));
    EQ(c->fan2OffTemperature, whole_c(rp_raw_name("fan2_off")));
}

/* every field this firmware added since: its factory default; page 4 (no record stored) rusEFI's
   secondTablesSetDefaults of the primary tables as loaded. Returns the mismatches. */
static int new_defaults(const ce_cfg *c)
{
    int i, k, bad = 0;

    ce_cfg_defaults(&udef);
    u4 = *c;
    ce_p4_defaults(&u4);
    for (i = 0; i < ce_cfg_nfields; i++) {
        const ce_field *g = &ce_cfg_fields[i];
        const ce_cfg *ref = g->page == CE_PG_SECOND ? &u4 : &udef;

        if (rp_has(g->name) || migrated_name(g->name))
            continue;
        for (k = 0; k < ce_field_count(g); k++)
            if (ce_field_get(c, g, k) != ce_field_get(ref, g, k) ||
                (g->ty == CE_T_F32 && ce_f32_to_bits(ce_field_getf(c, g, k)) != ce_f32_to_bits(ce_field_getf(ref, g, k)))) {
                printf("upgrade: new field %s[%d] = %ld, default %ld\n", g->name, k, (long)ce_field_get(c, g, k),
                       (long)ce_field_get(ref, g, k));
                bad++;
                break;
            }
    }
    return bad;
}

void test_upgrade(void)
{
    int fl, nel, pg, n;
    ce_tune_src src;
    static const int burn[3] = { CE_PG_SET1, CE_PG_SET2, CE_PG_SECOND };

    /* the F405 as the old firmware left it: its log in sector 11 from offset 0, sector 10 blank */
    memset(usec, 0xFF, sizeof(usec));
    memcpy(usec[1], rp_store, sizeof(rp_store));
    EQ(ce_store2_active(&umap), 1);
    EQ(ce_store2_generation(&umap), 0);
    fl = u_boot(&uc);
    EQ(fl, CE_LOAD_P4_DEFAULTS);          /* pages 1 and 2 are the stored ones; no second tables were stored */
    EQ(rp_compare(&uc, 0, &nel), 0);
    EQ(nel, 2064 - 22);                   /* every element but the 22 of the retired demo_* fields */
    migrated(&uc);
    EQ(new_defaults(&uc), 0);
    CHECK(ce_cfg_check(&uc) == 0);

    /* burned as TunerStudio burns it: each page, the engine stopped */
    ce_tune_init(&ut, &uc);
    CHECK(ce_tune_burn_check(&ut) == 0);
    for (pg = 0; pg < 3; pg++) {
        ce_tune_src_init(&src, &ut, 0);
        EQ(ce_store2_save(&umap, &uio, burn[pg], &src.src), 1);
    }
    EQ(ce_store2_active(&umap), 1);       /* appended to the old log: generation 0 still */
    EQ(ce_store2_generation(&umap), 0);
    /* booted again: the same tune, every page the stored one, at this firmware's revision */
    fl = u_boot(&uc2);
    EQ(fl, 0);
    EQ(rp_compare(&uc2, 1, &nel), 0);
    migrated(&uc2);
    EQ(new_defaults(&uc2), 0);
    EQ(uc2.tune1_rev, CE_TUNE_REV);
    EQ(uc2.tune2_rev, CE_TUNE_REV);
    EQ(uc2.tune4_rev, CE_TUNE_REV);
    uc.wbo_idx = 0;                       /* the settings page of this revision holds the id: the byte is a gap */

    /* more burns until the old log is full: compacted into sector 10, the first sequenced generation */
    ce_tune_init(&ut, &uc2);
    for (n = 0; n < 16 && ce_store2_generation(&umap) == 0; n++) {
        ce_tune_src_init(&src, &ut, 0);
        EQ(ce_store2_save(&umap, &uio, CE_PG_SET2, &src.src), 1);
    }
    EQ(ce_store2_active(&umap), 0);
    EQ(ce_store2_generation(&umap), 1);
    fl = u_boot(&uc2);
    EQ(fl, 0);
    EQ(rp_compare(&uc2, 1, &nel), 0);
    migrated(&uc2);
    EQ(new_defaults(&uc2), 0);
    ce_cfg_encode(&uc, ua);
    ce_cfg_encode(&uc2, ub);
    CHECK(memcmp(ua, ub, CE_PAGE_SIZE) == 0);
    ce_cfg2_encode(&uc, ua);
    ce_cfg2_encode(&uc2, ub);
    CHECK(memcmp(ua, ub, CE_PAGE2_SIZE) == 0);
    ce_cfg4_encode(&uc, ua);
    ce_cfg4_encode(&uc2, ub);
    CHECK(memcmp(ua, ub, CE_P4_RECORD_SIZE) == 0);
}
