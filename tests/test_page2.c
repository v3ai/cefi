/* test_page2.c - the second tune page: layout and areas, defaults and checks, loading both
 * pages (old single-page tunes, a corrupt page 2), the flash record log (ce_store.c) on a
 * simulated sector, and the TunerStudio protocol by page. */
#include <stdio.h>
#include <string.h>
#include "ce_version.h"
#include "t.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_store.h"
#include "ce_ts.h"
#include "ce_tune.h"
#include "ce_pagetab.h"
#include "p_util.h"
#include "ts_take.h"

/* The tests of a page-2 scalar, a list and a table used the demo_* fields (deleted at tune revision 1);
   they use the first ignition blend now (a rusEFI blend_table_s at page-2 byte 20480): DG is a scaled
   number (blendBins[3], 0.1 steps, limits +-3200, default 42.9), DM a list (blendParameter, 35 options,
   default Zero), DT a table cell (the 8x8 table, +-100). */
#define DG(c) ((c).ignBlends1_blendBins[3])
#define DM(c) ((c).ignBlends1_blendParameter)
#define DT(c) ((c).ignBlends1_table[27])
#define DG_DEF 429
#define DG_OFF (20480 + 162 + 6)                    /* the byte offset of DG on the page */
#define DG_MAX 32000
#define DM_BAD 35
#define DT_BAD 1001

/* ---------------------------------------------------------------- layout */

/* every page-2 field lies in one area's byte range; with the area table in page order,
   contiguous and covering the whole page */
static void test_layout(void)
{
    int a, i, end, base_end = 0, sz, found;
    int expect = 0, och_end = 128;

    for (a = 0; a < CE_P2_NAREAS; a++) {
        const ce_p2_area *p = &ce_p2_areas[a];
        CHECK(p->size > 0);
        EQ(p->off, expect);                         /* contiguous, in page order */
        expect = p->off + p->size;
        if (p->och_size > 0) {                      /* output channels: 128 up, in order */
            CHECK(p->och_off >= och_end);
            och_end = p->och_off + p->och_size;
        }
        /* the extension past 1024 (CE_OCH_SIZE 1664): ranges of their own, none inside another */
        if (p->och2_size > 0) {
            int b;

            CHECK(p->och2_off >= 1024);
            CHECK(p->och2_off + p->och2_size <= CE_OCH_SIZE);
            for (b = 0; b < CE_P2_NAREAS; b++)
                if (b != a && ce_p2_areas[b].och2_size > 0)
                    CHECK(p->och2_off + p->och2_size <= ce_p2_areas[b].och2_off ||
                          ce_p2_areas[b].och2_off + ce_p2_areas[b].och2_size <= p->och2_off);
        }
    }
    EQ(expect, CE_PAGE2_SIZE);                      /* the areas are all of page 2 */
    CHECK(och_end <= CE_OCH_SIZE);

    for (i = ce_cfg_nfields1; i < ce_cfg_nfields2; i++) {
        const ce_field *f = &ce_cfg_fields[i];
        EQ(f->page, 1);
        sz = ce_type_size(f->type) * (f->rows ? f->rows * f->cols : 1);
        end = f->offset + sz;
        found = 0;
        for (a = 0; a < CE_P2_NAREAS; a++)
            if (f->offset >= ce_p2_areas[a].off && end <= ce_p2_areas[a].off + ce_p2_areas[a].size)
                found++;
        if (found != 1)
            printf("page-2 field %s is not inside one area\n", f->name);
        EQ(found, 1);
    }

    /* output channels: the base list below 128, the rest inside an area's range */
    for (i = 0; i < ce_och_nfields; i++) {
        const ce_och_field *f = &ce_och_fields[i];
        sz = f->type[1] == '0' ? 1 : (f->type[1] == '1' ? 2 : 4);
        if (f->offset < 128) {
            base_end = f->offset + sz;
            CHECK(base_end <= 128);
        } else {
            found = 0;
            for (a = 0; a < CE_P2_NAREAS; a++)
                if ((f->offset >= ce_p2_areas[a].och_off &&
                     f->offset + sz <= ce_p2_areas[a].och_off + ce_p2_areas[a].och_size) ||
                    (ce_p2_areas[a].och2_size > 0 && f->offset >= ce_p2_areas[a].och2_off &&
                     f->offset + sz <= ce_p2_areas[a].och2_off + ce_p2_areas[a].och2_size))
                    found++;
            EQ(found, 1);
        }
    }
    EQ(CE_OCH_SIZE, 1664);

    /* the ranges as docs/TUNE_LAYOUT.md fixes them: the first ten never move (ports are
       written against them), the rest are the areas added for the ports */
    {
        static const struct { const char *id; int off, size, och_off, och_size; } want[] = {
            { "knock", 0, 1024, 128, 48 },       { "ign", 1024, 1280, 176, 48 },
            { "idle", 2304, 1024, 224, 48 },     { "prot", 3328, 1024, 272, 64 },
            { "sens", 4352, 1024, 336, 72 },     { "fuel2", 5376, 1536, 408, 40 },
            { "boost", 6912, 768, 448, 32 },     { "log", 7680, 128, 480, 16 },
            { "misc", 7808, 256, 496, 16 },      { "sys", 8064, 128, 0, 0 },
            { "etb", 8192, 2048, 512, 96 },      { "can", 10240, 768, 608, 64 },
            { "candash", 11008, 512, 672, 64 },  { "chips", 11520, 768, 736, 64 },
            { "lua", 12288, 2304, 800, 64 },     { "boards", 14592, 512, 864, 16 },
            { "gdi", 15104, 768, 880, 48 },      { "vvt", 15872, 1024, 928, 64 },
            { "ign2", 16896, 1024, 0, 0 },       { "idle2", 17920, 512, 0, 0 },
            { "boost2", 18432, 1024, 0, 0 },     { "spare", 19456, 1024, 0, 0 },
            { "blend", 20480, 2816, 0, 0 },      { "accel", 23296, 1024, 0, 0 },
            { "act", 24320, 1024, 0, 0 },        { "tcu", 25344, 768, 0, 0 },
            { "trigio", 26112, 256, 992, 32 },      { "spare2", 26368, 256, 0, 0 }
        };
        EQ(CE_P2_NAREAS, (int)(sizeof(want) / sizeof(want[0])));
        for (a = 0; a < CE_P2_NAREAS; a++) {
            EQ(strcmp(ce_p2_areas[a].id, want[a].id), 0);
            EQ(ce_p2_areas[a].off, want[a].off);
            EQ(ce_p2_areas[a].size, want[a].size);
            EQ(ce_p2_areas[a].och_off, want[a].och_off);
            EQ(ce_p2_areas[a].och_size, want[a].och_size);
        }
        EQ(CE_PAGE2_SIZE, 26624);
        EQ(CE_P2_NAREAS, 28);
        EQ(CE_PAGE3_SIZE, 8192);
        EQ(CE_NPAGES, 6);                               /* the pages TunerStudio knows (rusEFI's ids 0x0000 .. 0x0500) */
        CHECK(sizeof(ce_cfg) <= CE_CFG_RAM_MAX);        /* the one copy must fit the CCM budget */
        EQ(CE_STORE_NPAGES, 5);                         /* CEFI, CEF2 .. CEF5 */
        EQ(CE_TS_NPAGES, CE_NPAGES);
        EQ(CE_P4_SIZE, 1268);                           /* rusEFI sizeof(page4_s) */
        EQ(CE_P4_RECORD_SIZE, 1272);
        CHECK(CE_TS_TXMAX >= CE_TS_BLOCK + 7);          /* a longer response goes out in pieces */
    }
    EQ(ce_cfg_page_size(0), CE_PAGE_SIZE);
    EQ(ce_cfg_page_size(1), CE_PAGE2_SIZE);
    EQ(ce_cfg_page_size(2), CE_PAGE3_SIZE);
    EQ(ce_cfg_page_size(3), CE_P4_SIZE);
    EQ(ce_cfg_page_size(4), 0);
    EQ(ce_cfg_page_size(-1), 0);
}

/* ---------------------------------------------------------------- defaults, check, codec */

int t_tune_load(ce_cfg *c, const unsigned char *r1, size_t n1, const unsigned char *r2, size_t n2,
                void (*board)(ce_cfg *))
{
    static unsigned char r4[CE_P4_RECORD_SIZE];
    static ce_cfg fresh;
    ce_rec rec[CE_STORE_NPAGES];

    /* a stored, valid second-tables record (the factory one), so the flags are those of pages 1 and 2 */
    ce_cfg_defaults(&fresh);
    ce_cfg4_encode(&fresh, r4);
    memset(rec, 0, sizeof(rec));
    rec[0].p = r1;
    rec[0].n = n1;
    rec[1].p = r2;
    rec[1].n = n2;
    rec[CE_PG_SECOND].p = r4;
    rec[CE_PG_SECOND].n = sizeof(r4);
    return ce_tune_load(c, rec, board);
}

int t_load(ce_cfg *c, unsigned char *page, unsigned char *page2, int have, void (*board)(ce_cfg *))
{
    int fl = t_tune_load(c, (have & T_HAVE_P1) ? page : 0, CE_PAGE_SIZE,
                         (have & T_HAVE_P2) ? page2 : 0, CE_PAGE2_SIZE, board);
    memset(page, 0, CE_PAGE_SIZE);
    ce_cfg_encode(c, page);
    memset(page2, 0, CE_PAGE2_SIZE);
    ce_cfg2_encode(c, page2);
    return fl;
}

static unsigned char pg1[CE_PAGE_SIZE], pg2[CE_PAGE2_SIZE];

static void test_defaults(void)
{
    static ce_cfg c, d;
    static unsigned char b[CE_PAGE2_SIZE];

    ce_cfg_defaults(&c);
    CHECK(ce_cfg_check(&c) == 0);
    EQ(c.tune2_layout, CE_CFG2_LAYOUT);
    EQ(DG(c), DG_DEF);
    EQ(c.ignBlends1_blendBins[7], 1000);
    EQ(c.ignBlends1_blendValues[7], 200);
    EQ(c.ignBlends1_loadBins[2], 30);
    EQ(c.veBlends4_rpmBins[5], 5000);
    EQ(c.targetAfrBlends2_blendValues[3], 86);
    EQ(c.boostOpenLoopBlends1_rpmBins[5], 0);       /* the boost blends are zero, as rusEFI's */

    /* the codec: little-endian at the declared offsets, every byte of a field written */
    memset(b, 0xA5, sizeof(b));
    ce_cfg2_encode(&c, b);
    EQ(b[DG_OFF], DG_DEF & 0xFF);
    EQ(b[DG_OFF + 1], DG_DEF >> 8);
    EQ(b[8190], CE_CFG2_LAYOUT);
    EQ(b[8191], 0);
    EQ(b[8188], CE_TUNE_REV);
    EQ(b[20480 + 186], 0xA5);                       /* rusEFI's alignment fill: outside any field, left alone */
    EQ(b[8120], 0xA5);
    ce_cfg2_decode(&d, b);
    EQ(DG(d), DG_DEF);
    CHECK(memcmp(d.ignBlends1_blendValues, c.ignBlends1_blendValues, sizeof(c.ignBlends1_blendValues)) == 0);
    CHECK(memcmp(d.targetAfrBlends2_rpmBins, c.targetAfrBlends2_rpmBins, sizeof(c.targetAfrBlends2_rpmBins)) == 0);
    t_mix(b + 20480, 188);

    /* page 1 and page 2 do not disturb each other */
    memset(pg1, 0, sizeof(pg1));
    ce_cfg_encode(&c, pg1);
    EQ(pg1[0], 1597 & 0xFF);
    memset(b, 0, sizeof(b));
    ce_cfg2_encode(&c, b);
    EQ(b[8190], CE_CFG2_LAYOUT);

    /* the check: a field's limits (+-3200), a list (35 options), a table cell (+-100) */
    d = c;
    DG(d) = (p_s16)(DG_MAX + 1);
    CHECK(ce_cfg_check(&d) != 0);
    DG(d) = (p_s16)(-DG_MAX - 1);
    CHECK(ce_cfg_check(&d) != 0);
    DG(d) = DG_MAX;
    CHECK(ce_cfg_check(&d) == 0);
    DM(d) = DM_BAD;
    CHECK(ce_cfg_check(&d) != 0);
    DM(d) = DM_BAD - 1;
    CHECK(ce_cfg_check(&d) == 0);
    d = c;
    DT(d) = DT_BAD;
    CHECK(ce_cfg_check(&d) != 0);

    /* an area's own check (ce_p2_sens_check) is reached through ce_cfg2_check, which ce_cfg_check
       calls after the generic limits; an_div has a limit (1000 ..), so through ce_cfg_check the
       setting only shows as accepted, and the dispatcher is called on its own for the refusal */
    d = c;
    CE_SETB(&d, sens_en, 1);
    d.an_div = 1000;
    CHECK(ce_cfg_check(&d) == 0);
    CHECK(ce_cfg2_check(&d) == 0);
    d.an_div = 0;
    CHECK(ce_cfg2_check(&d) != 0);
    CHECK(ce_cfg2_check(&d) != 0 && strcmp(ce_cfg2_check(&d), "sens_en needs an_div") == 0);
    CE_SETB(&d, sens_en, 0);
    CHECK(ce_cfg2_check(&d) == 0);
}

/* ---------------------------------------------------------------- loading both pages */

static void board_adj(ce_cfg *c)
{
    c->vref = 3310;
}

static void board_adj2(ce_cfg *c)
{
    c->vref = 3310;
    DG(*c) = 777;                     /* a board's page-2 default */
}


static void test_load(void)
{
    static ce_cfg c, r;
    int fl;

    /* both pages stored and good: both used as they are */
    ce_cfg_defaults(&r);
    r.rev_limit = 6900;
    DG(r) = 1234;
    DM(r) = 1;
    memset(pg1, 0, sizeof(pg1));
    memset(pg2, 0, sizeof(pg2));
    ce_cfg_encode(&r, pg1);
    ce_cfg2_encode(&r, pg2);
    fl = t_load(&c, pg1, pg2, T_HAVE_P1 | T_HAVE_P2, board_adj);
    EQ(fl, 0);
    EQ(c.rev_limit, 6900);
    EQ(DG(c), 1234);
    EQ(DM(c), 1);
    EQ(c.tune2_layout, CE_CFG2_LAYOUT);

    /* an old tune, page 1 alone: it loads; page 2 is the factory page 2, reported */
    memset(pg2, 0xA5, sizeof(pg2));
    fl = t_load(&c, pg1, pg2, T_HAVE_P1, board_adj);
    EQ(fl, CE_LOAD_P2_DEFAULTS);
    EQ(c.rev_limit, 6900);
    EQ(DG(c), DG_DEF);
    EQ(pg2[DG_OFF], DG_DEF & 0xFF);                 /* the buffer holds what runs */
    EQ(pg2[8120], 0);

    /* a corrupt page 2 (its layout number, then a value out of range) must not lose page 1 */
    ce_cfg_defaults(&r);
    r.rev_limit = 6900;
    DG(r) = 1234;
    memset(pg1, 0, sizeof(pg1));
    ce_cfg_encode(&r, pg1);
    memset(pg2, 0, sizeof(pg2));
    ce_cfg2_encode(&r, pg2);
    pg2[8190] = 9;
    fl = t_load(&c, pg1, pg2, T_HAVE_P1 | T_HAVE_P2, board_adj);
    EQ(fl, CE_LOAD_P2_BAD | CE_LOAD_P2_DEFAULTS);
    EQ(c.rev_limit, 6900);
    EQ(DG(c), DG_DEF);
    memset(pg2, 0, sizeof(pg2));
    ce_cfg2_encode(&r, pg2);
    pg2[DG_OFF] = 0xFF;                             /* DG 0x04FF = 1279: fine... */
    pg2[DG_OFF + 1] = 0x7F;                         /* ... 0x7FFF = 32767: out of range */
    fl = t_load(&c, pg1, pg2, T_HAVE_P1 | T_HAVE_P2, board_adj);
    EQ(fl, CE_LOAD_P2_BAD | CE_LOAD_P2_DEFAULTS);
    EQ(c.rev_limit, 6900);
    EQ(DG(c), DG_DEF);
    memset(pg2, 0, sizeof(pg2));                    /* an all-zero page: layout 0 */
    fl = t_load(&c, pg1, pg2, T_HAVE_P1 | T_HAVE_P2, board_adj);
    EQ(fl, CE_LOAD_P2_BAD | CE_LOAD_P2_DEFAULTS);
    EQ(c.rev_limit, 6900);

    /* a refused page 1 (a newer layout) keeps a good page 2 */
    r.tune_layout = CE_CFG_LAYOUT + 1;
    r.year_preset = CE_PRESET_NB1;
    memset(pg1, 0, sizeof(pg1));
    ce_cfg_encode(&r, pg1);
    memset(pg2, 0, sizeof(pg2));
    ce_cfg2_encode(&r, pg2);
    fl = t_load(&c, pg1, pg2, T_HAVE_P1 | T_HAVE_P2, board_adj);
    EQ(fl, CE_LOAD_DEFAULTS | CE_LOAD_BAD | CE_LOAD_PRESET);
    EQ(c.trigger_type, CE_TRIG_NB);
    EQ(DG(c), 1234);
    EQ(c.vref, 3310);

    /* a refused page 1 and a corrupt page 2: page 2 is the factory page 2 as the board
       (and the year preset) left it, not reset past them */
    r.year_preset = 0;
    memset(pg1, 0, sizeof(pg1));
    ce_cfg_encode(&r, pg1);
    pg2[8190] = 9;
    fl = t_load(&c, pg1, pg2, T_HAVE_P1 | T_HAVE_P2, board_adj2);
    EQ(fl, CE_LOAD_DEFAULTS | CE_LOAD_BAD | CE_LOAD_P2_BAD | CE_LOAD_P2_DEFAULTS);
    EQ(DG(c), 777);
    EQ(pg2[DG_OFF], 777 & 0xFF);
    fl = t_load(&c, pg1, pg2, 0, board_adj2);
    EQ(DG(c), 777);
    /* a good page 1 and a corrupt page 2: the factory page 2 as the board makes it */
    ce_cfg_defaults(&r);
    memset(pg1, 0, sizeof(pg1));
    ce_cfg_encode(&r, pg1);
    pg2[8190] = 9;
    fl = t_load(&c, pg1, pg2, T_HAVE_P1 | T_HAVE_P2, board_adj2);
    EQ(fl, CE_LOAD_P2_BAD | CE_LOAD_P2_DEFAULTS);
    EQ(DG(c), 777);
    /* a good page 1 and no page 2 (a tune from before page 2): the board reaches page 2 */
    fl = t_load(&c, pg1, pg2, T_HAVE_P1, board_adj2);
    EQ(fl, CE_LOAD_P2_DEFAULTS);
    EQ(DG(c), 777);
    EQ(pg2[DG_OFF], 777 & 0xFF);
    /* the year preset page 1 names is built into the factory page 2 too (the scratch tune
       is the NB preset) while page 1 stays the stored one */
    r.year_preset = CE_PRESET_NB1;
    memset(pg1, 0, sizeof(pg1));
    ce_cfg_encode(&r, pg1);
    fl = t_load(&c, pg1, pg2, T_HAVE_P1, board_adj2);
    EQ(fl, CE_LOAD_P2_DEFAULTS);
    EQ(c.trigger_type, r.trigger_type);
    EQ(DG(c), 777);
    ce_cfg_defaults(&r);

    /* the year button: both pages are encoded from the preset */
    DG(c) = 55;
    CHECK(ce_cfg_preset(&c, CE_PRESET_NB1));
    EQ(c.trigger_type, CE_TRIG_NB);
    memset(pg2, 0, sizeof(pg2));
    ce_cfg2_encode(&c, pg2);
    EQ(pg2[DG_OFF], DG_DEF & 0xFF);                 /* the preset's page 2, not the stale value */
    EQ(pg2[CE_PAGE2_SIZE - 3], 0);
    CHECK(!ce_cfg_preset(&c, 99));

    /* nothing stored */
    fl = t_load(&c, pg1, pg2, 0, board_adj);
    EQ(fl, CE_LOAD_DEFAULTS | CE_LOAD_P2_DEFAULTS);
    EQ(DG(c), DG_DEF);
    EQ(c.vref, 3310);
    t_mix(pg2 + 20480, 188);
}

/* the signature names the layout TunerStudio matches the .ini against: it must carry
   the page sizes and the output channel block size, so a change cannot leave it stale */
static void test_signature(void)
{
    char want[96], one[40];
    int w, first = 1;

    /* the sizes of the pages the firmware has, in ascending wire-identifier order (the .ini's order) */
    strcpy(want, "p");
    for (w = 0; w < CE_TS_NPAGES; w++)
        if (ce_page_table[w].size != 0u) {
            sprintf(one, "%s%lu", first ? "" : "+", (unsigned long)ce_page_table[w].size);
            strcat(want, one);
            first = 0;
        }
    CHECK(strstr(CE_SIGNATURE, want) != 0);
    EQ(ce_page_count(), 6);
    EQ(ce_page_ordinal(CE_PG_SET1), 0);
    EQ(ce_page_ordinal(CE_PG_SCATTER), 1);
    EQ(ce_page_ordinal(CE_PG_LTFT), 2);
    EQ(ce_page_ordinal(CE_PG_SECOND), 3);
    EQ(ce_page_ordinal(CE_PG_LUA), 4);
    EQ(ce_page_ordinal(CE_PG_SET2), 5);
    for (w = 0; w < CE_TS_NPAGES; w++) {                 /* rusEFI's identifiers, and the permutation of ce_ts.h */
        EQ(ce_page_table[w].wire, (unsigned)(w << 8));
        EQ(ce_ts_pg_of_id[ce_page_table[w].pg], w);
        EQ(CE_TS_PAGE_ID(ce_page_table[w].pg), (unsigned)(w << 8));
    }
    sprintf(want, "och%d", CE_OCH_SIZE);
    CHECK(strstr(CE_SIGNATURE, want) != 0);
    CHECK(strstr(CE_SIGNATURE, CE_VERSION) != 0);
}

/* ---------------------------------------------------------------- the flash record log */

#define SIM_SIZE 65536UL

static unsigned char sim[SIM_SIZE];
static int sim_erases, sim_words, sim_fail_at, sim_bad;

static void sim_begin(void *ctx)
{
    P_UNUSED(ctx);
}

static int sim_erase(void *ctx)
{
    P_UNUSED(ctx);
    memset(sim, 0xFF, sizeof(sim));
    sim_erases++;
    return 1;
}

/* a flash word can only have bits cleared: programming a used word is a bug */
static int sim_word(void *ctx, size_t off, p_u32 v)
{
    p_u32 old;
    P_UNUSED(ctx);
    if (off + 4u > sizeof(sim) || (off & 3u) != 0u) {
        sim_bad++;
        return 0;
    }
    if (sim_fail_at > 0 && ++sim_words >= sim_fail_at)
        return 0;                                   /* power cut */
    old = p_load_u32le(sim + off);
    if ((old & v) != v) {
        sim_bad++;
        return 0;
    }
    p_store_u32le(sim + off, v & old);
    return 1;
}

static ce_store_io sim_io = { 0, sim_begin, 0, sim_erase, sim_word };

/* ce_store_save from arrays and lengths (the tests' pages are plain arrays) */
typedef struct { const unsigned char *const *pages; const size_t *sizes; } arr_src;

static size_t arr_len(void *ctx, int id)
{
    const arr_src *a = (const arr_src *)ctx;
    return a->pages[id] != 0 ? a->sizes[id] : 0u;
}

static void arr_read(void *ctx, int id, size_t off, unsigned char *buf, size_t n)
{
    const arr_src *a = (const arr_src *)ctx;
    memcpy(buf, a->pages[id] + off, n);
}

static int t_store_save(const unsigned char *img, size_t size, const ce_store_io *io, int id,
                        const unsigned char *const *pages, const size_t *sizes)
{
    arr_src a;
    ce_store_src src;
    a.pages = pages;
    a.sizes = sizes;
    src.ctx = &a;
    src.len = arr_len;
    src.read = arr_read;
    return ce_store_save(img, size, io, id, &src);
}

static unsigned char sa[CE_PAGE_SIZE], sb[CE_PAGE2_SIZE], la[CE_PAGE_SIZE], lb[CE_PAGE2_SIZE];
static unsigned char sc[CE_PAGE3_SIZE], lc[CE_PAGE3_SIZE];

/* the store tests below use a page 2 of its old length (8192 bytes, a record of 8204): the
   record log does not care how long a page is, and the arithmetic of the offsets stays
   short. test_store3 stores the full pages. */
#define P2REC 8192

static int save(int id)
{
    const unsigned char *const pages[CE_STORE_NPAGES] = { sa, sb, 0 };
    size_t sizes[CE_STORE_NPAGES] = { 0, 0, 0, 0, 0 };
    sizes[0] = sizeof(sa);
    sizes[1] = P2REC;
    return t_store_save(sim, sizeof(sim), &sim_io, id, pages, sizes);
}

static void fill(unsigned char *p, size_t n, unsigned seed)
{
    size_t i;
    for (i = 0; i < n; i++)
        p[i] = (unsigned char)((i * 7u + seed * 31u + (i >> 8)) & 0xFFu);
}

static int same(const unsigned char *a, const unsigned char *b, size_t n)
{
    return memcmp(a, b, n) == 0;
}

/* put a record in the old format (before page 2): magic, length, page, CRC */
static void old_record(size_t off, const unsigned char *p, size_t n)
{
    p_store_u32le(sim + off, CE_STORE_MAGIC1);
    p_store_u32le(sim + off + 4, (p_u32)n);
    memcpy(sim + off + 8, p, n);
    p_store_u32le(sim + off + 8 + n, ce_crc32(0, p, n));
}

static void test_store(void)
{
    int i, erases;
    size_t at;

    /* an erased sector holds nothing */
    sim_erase(0);
    sim_erases = 0;
    sim_fail_at = 0;
    EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 0);
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 0);
    EQ(ce_store_free(sim, sizeof(sim)), 0);

    /* the 1664-byte CEFI record of firmware before the 4096 page has another layout: it
       is not page 1 (it would decode as garbage) */
    fill(sa, sizeof(sa), 5);
    old_record(0, sa, 1664);
    EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 0);
    sim_erase(0);

    /* a stored tune from before page 2 (what the old firmware wrote, several burns) */
    fill(sa, sizeof(sa), 1);
    old_record(0, sa, sizeof(sa));
    fill(sa, sizeof(sa), 2);
    old_record(4108, sa, sizeof(sa));
    EQ(ce_store_free(sim, sizeof(sim)), 8216);
    memset(la, 0, sizeof(la));
    EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
    CHECK(same(la, sa, sizeof(sa)));                /* the newest */
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 0);   /* no page 2 yet */

    /* burn page 2, then page 1 again: each page's newest record */
    fill(sb, P2REC, 3);
    EQ(save(1), 1);
    fill(sa, sizeof(sa), 4);
    EQ(save(0), 1);
    EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 1);
    CHECK(same(la, sa, sizeof(sa)));
    CHECK(same(lb, sb, P2REC));
    EQ(ce_store_free(sim, sizeof(sim)), 8216 + 8204 + 4108);
    EQ(sim_bad, 0);

    /* a corrupt page-2 record: page 1 is untouched and page 2 falls back to the one
       before it (here none: the load reports nothing) */
    at = 8216;                                      /* the page-2 record */
    sim[at + 8 + 100] ^= 0x10;
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 0);
    EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
    CHECK(same(la, sa, sizeof(sa)));
    sim[at + 8 + 100] ^= 0x10;                      /* repaired */
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 1);

    /* a second page-2 burn, then that one damaged: the older page 2 comes back */
    memcpy(la, sb, 16);
    fill(sb, P2REC, 5);
    EQ(save(1), 1);
    at = 8216 + 8204 + 4108;
    sim[at + 8 + 5000] ^= 0x01;
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 1);
    CHECK(memcmp(lb, la, 16) == 0);                 /* the first burn's bytes */
    EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
    CHECK(same(la, sa, sizeof(sa)));                /* page 1 still the newest of its own */
    sim[at + 8 + 5000] ^= 0x01;
    fill(sb, P2REC, 5);
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 1);
    CHECK(same(lb, sb, P2REC));

    /* a torn write (power cut before the magic): never valid, stepped over, the next burn
       lands after it and wins */
    sim_words = 0;
    sim_fail_at = 600;
    fill(sb, P2REC, 6);
    EQ(save(1), 0);
    sim_fail_at = 0;
    CHECK(ce_store_free(sim, sizeof(sim)) > 8216 + 8204 + 4108 + 8204);
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 1);
    CHECK(!same(lb, sb, P2REC));               /* still the previous burn */
    EQ(save(1), 1);
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 1);
    CHECK(same(lb, sb, P2REC));

    /* a power cut in the middle of the length word (garbage there, the magic blank) is
       walked past word by word */
    at = ce_store_free(sim, sizeof(sim));
    p_store_u32le(sim + at + 4, 0xFFFFFFF0UL);
    EQ(ce_store_free(sim, sizeof(sim)), at + 8);
    sim_words = 0;
    sim_fail_at = 1;                                /* the very first word fails */
    EQ(save(0), 0);
    sim_fail_at = 0;
    sim_words = 0;
    fill(sa, sizeof(sa), 7);
    EQ(save(0), 1);
    EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
    CHECK(same(la, sa, sizeof(sa)));

    /* a shorter page-2 record (an older, smaller page 2) reads with the rest zero; one
       longer than the buffer is not valid */
    sim_erase(0);
    fill(sb, P2REC, 8);
    memset(sim, 0xFF, sizeof(sim));
    p_store_u32le(sim, CE_STORE_MAGIC2);
    p_store_u32le(sim + 4, 4096u);
    memcpy(sim + 8, sb, 4096);
    p_store_u32le(sim + 8 + 4096, ce_crc32(0, sb, 4096));
    memset(lb, 0x55, sizeof(lb));
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 1);
    CHECK(same(lb, sb, 4096));
    EQ(lb[4096], 0);
    EQ(lb[8191], 0);
    EQ(ce_store_load(sim, sizeof(sim), 1, lb, 2048), 0);

    /* bit rot in an older page-2 record whose data looks like the end of the log (eight
       blank bytes on a word boundary) or like a torn record (a blank word, then a small
       length): the walk still steps over it by its length and sees the newer page 1 */
    for (i = 0; i < 2; i++) {
        sim_erase(0);
        fill(sa, sizeof(sa), 40);
        EQ(save(0), 1);
        fill(sb, P2REC, 41);
        if (i == 0) {
            memset(sb + 100, 0xFF, 8);
        } else {
            memset(sb + 100, 0xFF, 4);
            p_store_u32le(sb + 104, 8u);
        }
        EQ(save(1), 1);
        at = 4108;                                  /* the page-2 record */
        sim[at + 8 + 1000] ^= 0x04;                 /* one bit flips */
        fill(sa, sizeof(sa), 42);
        EQ(save(0), 1);                             /* a newer page 1 follows it */
        EQ(ce_store_free(sim, sizeof(sim)), 4108 + 8204 + 4108);
        memset(la, 0, sizeof(la));
        EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
        CHECK(same(la, sa, sizeof(sa)));            /* the newest page 1, not the first */
        EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 0);   /* page 2 is lost */
        fill(sa, sizeof(sa), 43);
        EQ(save(0), 1);                             /* and the next burn works */
        EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
        CHECK(same(la, sa, sizeof(sa)));
        fill(sb, P2REC, 44);
        EQ(save(1), 1);
        EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 1);
        CHECK(same(lb, sb, P2REC));
        EQ(sim_bad, 0);
    }

    /* a blank pair with something programmed after it is not the end of the log */
    sim_erase(0);
    fill(sa, sizeof(sa), 45);
    EQ(save(0), 1);
    p_store_u32le(sim + 5000, 0x12345678UL);
    EQ(ce_store_free(sim, sizeof(sim)), 5004);
    sim_erase(0);

    /* a page that cannot be kept beside this one refuses the save; nothing is erased */
    {
        const unsigned char *const pages[CE_STORE_NPAGES] = { sa, sb, 0 };
        size_t sizes[CE_STORE_NPAGES] = { 0, 0, 0, 0, 0 };
        sizes[0] = sizeof(sa);
        sizes[1] = P2REC;
        sim_erases = 0;
        EQ(t_store_save(sim, 8300, &sim_io, 0, pages, sizes), 1);
        EQ(t_store_save(sim, 8300, &sim_io, 0, pages, sizes), 1);
        EQ(t_store_save(sim, 8300, &sim_io, 0, pages, sizes), 0);   /* full, page 2 too big */
        EQ(sim_erases, 0);
    }
    sim_erase(0);

    /* fill the sector: the erase keeps both pages, whichever was burnt last */
    sim_erase(0);
    sim_erases = 0;
    fill(sa, sizeof(sa), 10);
    fill(sb, P2REC, 11);
    EQ(save(0), 1);
    EQ(save(1), 1);
    erases = 0;
    for (i = 0; i < 12; i++) {
        int before = sim_erases;
        if (i & 1)
            fill(sb, P2REC, 20u + (unsigned)i);
        else
            fill(sa, sizeof(sa), 20u + (unsigned)i);
        EQ(save(i & 1), 1);
        erases += sim_erases - before;
        EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
        EQ(ce_store_load(sim, sizeof(sim), 1, lb, sizeof(lb)), 1);
        CHECK(same(la, sa, sizeof(sa)));
        CHECK(same(lb, sb, P2REC));
    }
    CHECK(erases >= 1);
    EQ(sim_bad, 0);
    t_mix(sim, 64);
    t_mix_u32(ce_crc32(0, sim, sizeof(sim)));

    /* bad arguments */
    {
        const unsigned char *const pages[CE_STORE_NPAGES] = { sa, 0, 0 };
        size_t sizes[CE_STORE_NPAGES] = { 0, 0, 0, 0, 0 };
        sizes[0] = sizeof(sa);
        sizes[1] = 0;
        EQ(t_store_save(sim, sizeof(sim), &sim_io, 1, pages, sizes), 0);
        EQ(t_store_save(sim, sizeof(sim), &sim_io, 2, pages, sizes), 0);
        EQ(ce_store_load(sim, sizeof(sim), 2, la, sizeof(la)), 0);
    }
}

/* all three pages, at their full size and trimmed: page 3 (the Lua script) is a record of
   its own, an erase keeps all the pages, a short record reads back zero-filled */
static unsigned char s3[CE_PAGE2_SIZE];
static int save3(int id, int trim)
{
    const unsigned char *const pages[CE_STORE_NPAGES] = { sa, s3, sc };
    size_t sizes[CE_STORE_NPAGES];
    sizes[0] = sizeof(sa);
    sizes[1] = trim ? ce_store_trim(s3, sizeof(s3)) : sizeof(s3);
    sizes[2] = trim ? ce_store_trim(sc, sizeof(sc)) : sizeof(sc);
    return t_store_save(sim, sizeof(sim), &sim_io, id, pages, sizes);
}

static void test_store3(void)
{
    int i, erases = 0;
    static unsigned char l2[CE_PAGE2_SIZE];

    /* ce_store_trim: whole words, down to the last nonzero word, at least 4 */
    memset(sc, 0, sizeof(sc));
    EQ(ce_store_trim(sc, sizeof(sc)), 4);
    sc[0] = 'x';
    EQ(ce_store_trim(sc, sizeof(sc)), 4);
    sc[4] = 1;
    EQ(ce_store_trim(sc, sizeof(sc)), 8);
    sc[11] = 1;
    EQ(ce_store_trim(sc, sizeof(sc)), 12);
    sc[CE_PAGE3_SIZE - 1] = 1;
    EQ(ce_store_trim(sc, sizeof(sc)), CE_PAGE3_SIZE);
    EQ(ce_store_trim(sc, 7), 4);

    /* the three pages full size: a page-3 record is its own (CEF3), found by its id */
    sim_erase(0);
    sim_erases = 0;
    sim_bad = 0;
    fill(sa, sizeof(sa), 50);
    fill(s3, sizeof(s3), 51);
    fill(sc, sizeof(sc), 52);
    EQ(save3(0, 0), 1);
    EQ(save3(1, 0), 1);
    EQ(save3(2, 0), 1);
    EQ(ce_store_free(sim, sizeof(sim)), 4108 + (CE_PAGE2_SIZE + 12) + (CE_PAGE3_SIZE + 12));
    EQ(p_load_u32le(sim + 4108 + CE_PAGE2_SIZE + 12), CE_STORE_MAGIC3);
    EQ(ce_store_load(sim, sizeof(sim), 2, lc, sizeof(lc)), 1);
    CHECK(same(lc, sc, sizeof(sc)));
    EQ(ce_store_load(sim, sizeof(sim), 1, l2, sizeof(l2)), 1);
    CHECK(same(l2, s3, sizeof(s3)));
    EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
    CHECK(same(la, sa, sizeof(sa)));
    EQ(ce_store_load(sim, sizeof(sim), 3, lc, sizeof(lc)), 0);

    /* a page 3 shorter than its page (a script): zero-filled on load, a longer one is not
       valid, and a damaged newest record falls back to the one before it */
    memset(sc, 0, sizeof(sc));
    memcpy(sc, "print('a')", 11);
    EQ(save3(2, 1), 1);
    memset(lc, 0x55, sizeof(lc));
    EQ(ce_store_load(sim, sizeof(sim), 2, lc, sizeof(lc)), 1);
    CHECK(same(lc, sc, sizeof(sc)));
    EQ(ce_store_load(sim, sizeof(sim), 2, lc, 8), 0);
    EQ(ce_store_load(sim, sizeof(sim), 2, lc, 12), 1);
    EQ(ce_store_free(sim, sizeof(sim)), 4108 + (CE_PAGE2_SIZE + 12) + (CE_PAGE3_SIZE + 12) + 12 + 12);
    sim[ce_store_free(sim, sizeof(sim)) - 8] ^= 0x01;     /* its data */
    EQ(ce_store_load(sim, sizeof(sim), 2, lc, sizeof(lc)), 1);
    CHECK(!same(lc, sc, sizeof(sc)));                     /* the first burn's full page */
    sim[ce_store_free(sim, sizeof(sim)) - 8] ^= 0x01;
    EQ(ce_store_load(sim, sizeof(sim), 2, lc, sizeof(lc)), 1);
    CHECK(same(lc, sc, sizeof(sc)));

    /* a full sector: the erase rewrites the other two pages from the caller's copies,
       whichever page is burnt, and the burn that triggered it lands last */
    sim_erase(0);
    sim_erases = 0;
    fill(sa, sizeof(sa), 60);
    fill(s3, sizeof(s3), 61);
    memset(sc, 0, sizeof(sc));
    memcpy(sc, "function f() end", 17);
    EQ(save3(0, 1), 1);
    EQ(save3(1, 1), 1);
    EQ(save3(2, 1), 1);
    for (i = 0; i < 40; i++) {
        int before = sim_erases;
        if (i % 3 == 0)
            fill(sa, sizeof(sa), 70u + (unsigned)i);
        else if (i % 3 == 1)
            fill(s3, sizeof(s3), 70u + (unsigned)i);
        else
            sc[10] = (unsigned char)('a' + i % 20);
        EQ(save3(i % 3, 1), 1);
        erases += sim_erases - before;
        EQ(ce_store_load(sim, sizeof(sim), 0, la, sizeof(la)), 1);
        EQ(ce_store_load(sim, sizeof(sim), 1, l2, sizeof(l2)), 1);
        EQ(ce_store_load(sim, sizeof(sim), 2, lc, sizeof(lc)), 1);
        CHECK(same(la, sa, sizeof(sa)));
        CHECK(same(l2, s3, sizeof(s3)));
        CHECK(same(lc, sc, sizeof(sc)));
    }
    CHECK(erases >= 1);
    EQ(sim_bad, 0);
    t_mix_u32(ce_crc32(0, sim, sizeof(sim)));

    /* the three pages cannot all be kept beside the one burnt: refused, nothing erased */
    {
        const unsigned char *const pages[CE_STORE_NPAGES] = { sa, s3, sc };
        size_t sizes[CE_STORE_NPAGES];
        sizes[0] = sizeof(sa);
        sizes[1] = sizeof(s3);
        sizes[2] = sizeof(sc);
        sim_erases = 0;
        EQ(t_store_save(sim, CE_PAGE_SIZE + CE_PAGE2_SIZE + CE_PAGE3_SIZE + 3 * 12 - 4, &sim_io, 2, pages, sizes), 0);
        EQ(sim_erases, 0);
    }
}

/* ---------------------------------------------------------------- TunerStudio, by page */

static unsigned char tsp[3][CE_PAGE2_SIZE];
static int ts_chg_page, ts_chg_n, ts_burn_page, ts_burn_n;

static void ts_och(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    size_t i;
    P_UNUSED(ctx);
    for (i = 0; i < n; i++)
        buf[i] = (unsigned char)((off + i) & 0xFFu);
}

static void ts_rd(void *ctx, int pg, size_t off, unsigned char *out, size_t n)
{
    P_UNUSED(ctx);
    memcpy(out, tsp[pg] + off, n);
}

static int ts_wr(void *ctx, int pg, size_t off, const unsigned char *in, size_t n)
{
    P_UNUSED(ctx);
    memcpy(tsp[pg] + off, in, n);
    ts_chg_page = pg;
    ts_chg_n++;
    return CE_TS_OK;
}

static int ts_burn(void *ctx, int pg)
{
    P_UNUSED(ctx);
    ts_burn_page = pg;
    ts_burn_n++;
    return CE_TS_BURN_OK;
}

static size_t frame(unsigned char *buf, const unsigned char *cmd, size_t n)
{
    ce_wr16be(buf, (p_u32)n);
    memcpy(buf + 2, cmd, n);
    p_store_u32be(buf + 2 + n, ce_crc32(0, cmd, n));
    return n + 6;
}

static int reply(ce_ts *s, unsigned char *out, size_t *outn)
{
    static unsigned char rx[CE_OCH_SIZE + 2100];        /* longer than any response */
    size_t len, n;
    if (s->txn < 7)
        return -1;
    n = ts_take(s, rx, sizeof(rx));
    len = (size_t)ce_rd16be(rx);
    if (len + 6 != n)
        return -2;
    if (p_load_u32be(rx + 2 + len) != ce_crc32(0, rx + 2, len))
        return -3;
    if (out) {
        memcpy(out, rx + 3, len - 1);
        *outn = len - 1;
    }
    return rx[2];
}

/* send one command, return its status */
static int ask(ce_ts *s, const unsigned char *cmd, size_t n, unsigned char *out, size_t *outn)
{
    unsigned char buf[400];
    size_t k = frame(buf, cmd, n);
    int i;
    ce_ts_rx(s, buf, k, 1000u);
    for (i = 0; i < 200 && s->txn == 0 && s->k_on; i++)      /* a 'k' is worked on per tick */
        ce_ts_tick(s, 1000u);
    return reply(s, out, outn);
}

/* a read / write / crc command for the wire page identifier id */
static size_t rwid(unsigned char *cmd, int op, unsigned id, unsigned off, unsigned cnt)
{
    cmd[0] = (unsigned char)op;
    ce_wr16le(cmd + 1, id);
    ce_wr16le(cmd + 3, off);
    ce_wr16le(cmd + 5, cnt);
    return 7;
}

/* the same for the internal page index pg (CE_PG_*): its rusEFI identifier is CE_TS_PAGE_ID(pg) */
static size_t rw(unsigned char *cmd, int op, unsigned pg, unsigned off, unsigned cnt)
{
    return rwid(cmd, op, CE_TS_PAGE_ID(pg), off, cnt);
}

static void test_ts_pages(void)
{
    static ce_ts s;
    ce_ts_hooks h;
    unsigned char cmd[300], out[CE_OCH_SIZE + 100];
    size_t n, outn = 0;
    int i;

    memset(&h, 0, sizeof(h));
    h.page_size[ce_ts_pg_of_id[CE_PG_SET1]] = CE_PAGE_SIZE;     /* by wire identifier: 0x0000 */
    h.page_size[ce_ts_pg_of_id[CE_PG_SET2]] = CE_PAGE2_SIZE;    /* 0x0500 */
    h.page_size[ce_ts_pg_of_id[CE_PG_LUA]] = CE_PAGE3_SIZE;     /* 0x0400 */
    h.signature = "cefi test";
    h.och = ts_och;
    h.och_size = CE_OCH_SIZE;                                   /* ochBlockSize */
    h.page_read = ts_rd;
    h.page_write = ts_wr;
    h.burn = ts_burn;
    ce_ts_init(&s, &h);
    memset(tsp, 0, sizeof(tsp));

    /* write 4 bytes at 8000 of page 2 (beyond page 1's end), then at 100 of page 1 */
    n = rw(cmd, 'C', 1, 8000, 4);
    cmd[n] = 9; cmd[n + 1] = 8; cmd[n + 2] = 7; cmd[n + 3] = 6;
    EQ(ask(&s, cmd, n + 4, out, &outn), CE_TS_OK);
    EQ(ts_chg_page, 1);
    EQ(tsp[1][8000], 9);
    EQ(tsp[1][8003], 6);
    EQ(tsp[0][100], 0);
    n = rw(cmd, 'C', 0, 100, 2);
    cmd[n] = 1; cmd[n + 1] = 2;
    EQ(ask(&s, cmd, n + 2, out, &outn), CE_TS_OK);
    EQ(ts_chg_page, 0);
    EQ(ts_chg_n, 2);
    EQ(tsp[0][101], 2);
    EQ(tsp[1][100], 0);                             /* the pages are separate */

    /* read both back */
    n = rw(cmd, 'R', 1, 8000, 4);
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_OK);
    CHECK(outn == 4 && out[0] == 9 && out[3] == 6);
    n = rw(cmd, 'R', 0, 100, 2);
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_OK);
    CHECK(outn == 2 && out[0] == 1 && out[1] == 2);

    /* the CRC of each whole page (CRC of a range of page 2 past page 1's size works) */
    for (i = 0; i < 3; i++) {
        size_t sz = i == 0 ? CE_PAGE_SIZE : (i == 1 ? CE_PAGE2_SIZE : CE_PAGE3_SIZE);
        n = rw(cmd, 'k', (unsigned)i, 0, (unsigned)sz);
        EQ(ask(&s, cmd, n, out, &outn), CE_TS_OK);
        CHECK(outn == 4 && p_load_u32be(out) == ce_crc32(0, tsp[i], sz));
    }
    n = rw(cmd, 'k', 1, 8000, 192);
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_OK);
    CHECK(p_load_u32be(out) == ce_crc32(0, tsp[1] + 8000, 192));
    CHECK(ce_crc32(0, tsp[0], CE_PAGE_SIZE) != ce_crc32(0, tsp[1], CE_PAGE_SIZE));

    /* ranges are per page */
    n = rw(cmd, 'R', 0, 4000, 200);                 /* past the end of page 1 ... */
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_RANGE);
    n = rw(cmd, 'R', 1, 4000, 200);                 /* ... but inside page 2 */
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_OK);
    n = rw(cmd, 'R', 1, CE_PAGE2_SIZE - 100, 200);
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_RANGE);
    n = rw(cmd, 'R', 3, 0, 4);                      /* no page 4 */
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_RANGE);
    n = rw(cmd, 'k', 3, 0, 4);
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_RANGE);

    /* the Lua script text is its own page: rusEFI's TS_PAGE_LUA, wire id bytes 00 04 = 0x0400, 8192 bytes */
    n = rw(cmd, 'C', 2, 0, 12);
    memcpy(cmd + n, "print('hi')\0", 12);
    EQ(ask(&s, cmd, n + 12, out, &outn), CE_TS_OK);
    EQ(ts_chg_page, 2);
    EQ(ts_chg_n, 3);
    EQ(memcmp(tsp[2], "print('hi')", 11), 0);
    EQ(tsp[0][0], 0);
    EQ(tsp[1][0], 0);
    n = rw(cmd, 'R', 2, 5, 5);
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_OK);
    CHECK(outn == 5 && memcmp(out, "('hi'", 5) == 0);
    n = rw(cmd, 'R', 2, CE_PAGE3_SIZE - 4, 8);      /* past the end of page 3 */
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_RANGE);
    n = rw(cmd, 'R', 2, CE_PAGE3_SIZE - 4, 4);
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_OK);
    cmd[0] = 'B';
    cmd[1] = 0;                                     /* the bytes 00 04 */
    cmd[2] = 4;
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_BURN_OK);
    EQ(ts_burn_page, 2);
    ts_burn_n--;
    memset(tsp[2], 0, CE_PAGE3_SIZE);
    ts_chg_n--;
    n = rwid(cmd, 'C', 0x0700u, 0, 1);              /* no such identifier */
    cmd[n] = 1;
    EQ(ask(&s, cmd, n + 1, out, &outn), CE_TS_RANGE);
    EQ(ts_chg_n, 2);

    /* burn by page */
    cmd[0] = 'B';
    ce_wr16le(cmd + 1, CE_TS_PAGE_ID(1));
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_BURN_OK);
    EQ(ts_burn_page, 1);
    ce_wr16le(cmd + 1, CE_TS_PAGE_ID(0));
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_BURN_OK);
    EQ(ts_burn_page, 0);
    EQ(ts_burn_n, 2);
    ce_wr16le(cmd + 1, 2);
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_RANGE);
    ce_wr16le(cmd + 1, 1);                          /* the bytes 01 00 are no page */
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_RANGE);
    ce_wr16le(cmd + 1, 0x0101);
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_RANGE);
    ce_wr16le(cmd + 1, 0x0100);                     /* rusEFI's scatter offsets: this firmware has none */
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_RANGE);
    ce_wr16le(cmd + 1, 0x0200);                     /* the LTFT trims: not yet */
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_RANGE);
    ce_wr16le(cmd + 1, 0x0300);                     /* the second tables: not in this test's hooks */
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_RANGE);
    EQ(ts_burn_n, 2);
    cmd[1] = 0;                                     /* the bytes 00 05, ini "\x00\x05": settings page 2 */
    cmd[2] = 5;
    EQ(ask(&s, cmd, 3, out, &outn), CE_TS_BURN_OK);
    EQ(ts_burn_page, 1);

    /* a page that is not there (page_size 0, no buffer) answers out of range */
    h.page_size[ce_ts_pg_of_id[CE_PG_SET2]] = 0;
    ce_ts_init(&s, &h);
    n = rw(cmd, 'R', 1, 0, 4);
    EQ(ask(&s, cmd, n, out, &outn), CE_TS_RANGE);

    /* the whole output channel block in one read (ochBlockSize = CE_OCH_SIZE) */
    ce_ts_init(&s, &h);
    cmd[0] = 'O';
    ce_wr16le(cmd + 1, 0);
    ce_wr16le(cmd + 3, CE_OCH_SIZE);
    EQ(ask(&s, cmd, 5, out, &outn), CE_TS_OK);
    EQ(outn, CE_OCH_SIZE);
    EQ(out[CE_OCH_SIZE - 1], (CE_OCH_SIZE - 1) & 0xFF);
    ce_wr16le(cmd + 3, CE_OCH_SIZE + 1);
    EQ(ask(&s, cmd, 5, out, &outn), CE_TS_RANGE);
    t_mix(tsp[1] + 8000, 4);
}

/* the engine's channel block: bytes past the list are zero, the page-2 areas' channels
   have somewhere to go */
static void test_och_block(void)
{
    static ce_engine e;
    static ce_cfg c;
    unsigned char b[CE_OCH_SIZE];
    int i;

    ce_cfg_defaults(&c);
    ce_engine_init(&e, &c);
    memset(b, 0xA5, sizeof(b));
    ce_engine_och(&e, b);
    for (i = 128; i < CE_OCH_SIZE; i++)
        if (b[i] != 0)
            break;
    EQ(i, CE_OCH_SIZE);
}

void test_page2(void)
{
    test_layout();
    test_defaults();
    test_load();
    test_signature();
    test_store();
    test_store3();
    test_ts_pages();
    test_och_block();
}
