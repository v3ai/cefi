/* test_store2.c - the tune in two flash sectors, A/B (ce_store2_*, src/core/ce_store.c): appends,
 * the compaction into the spare from flash (nothing of a page in RAM), the sequence words, a log
 * from the one-sector firmware, and a power cut at every word of a compaction. Prints no digest
 * data (nothing here goes through t_mix). */
#include <string.h>
#include "t.h"
#include "ce_store.h"
#include "p_util.h"
#include "ce_bigbuf.h"
#include "ce_page3.h"
#include "ce_ts.h"
#include "ce_tune.h"
#include "ce_tt.h"

#define SSZ 12288                 /* a small sector: compaction comes after a few saves */
#define NP 3

static unsigned char sec[2][SSZ];
static long budget;               /* programmed words / erases that may still happen; <0: no limit */
static int erases;

static int s_erase(void *ctx, int s)
{
    (void)ctx;
    if (budget == 0) {
        memset(sec[s], 0xFF, SSZ / 2);      /* an erase cut short: the first half is blank */
        return 0;
    }
    if (budget > 0)
        budget--;
    memset(sec[s], 0xFF, SSZ);
    erases++;
    return 1;
}

static int s_word(void *ctx, int s, size_t off, p_u32 v)
{
    p_u32 old;

    (void)ctx;
    if (s < 0 || s > 1 || off + 4 > SSZ || (off & 3u) != 0u || budget == 0)
        return 0;
    if (budget > 0)
        budget--;
    old = p_load_u32le(sec[s] + off);
    /* flash only clears bits: a word may not be programmed over something else */
    p_store_u32le(sec[s] + off, old & v);
    return 1;
}

static const ce_store2_io io = { 0, 0, 0, s_erase, s_word, 0 };
static const ce_store2_map map = { { sec[0], sec[1] }, SSZ, 4 };

/* the pages: their lengths and contents (a seed per page, changed to make a new version) */
static unsigned char pg[NP][4096];
static size_t plen[NP] = { 4096, 2048, 3000 };

static void fill(int id, unsigned seed)
{
    size_t i;

    for (i = 0; i < sizeof(pg[id]); i++)
        pg[id][i] = (unsigned char)((i * 7u + seed * 31u + (unsigned)id) | 1u);   /* never zero */
}

static size_t s_len(void *ctx, int id)
{
    (void)ctx;
    return id >= 0 && id < NP ? plen[id] : 0u;     /* the pages past the three of these tests: not kept */
}

static void s_read(void *ctx, int id, size_t off, unsigned char *buf, size_t n)
{
    (void)ctx;
    memcpy(buf, pg[id] + off, n);
}

static const ce_store_src src = { 0, s_len, s_read };

static int save(int id, unsigned seed)
{
    fill(id, seed);
    return ce_store2_save(&map, &io, id, &src);
}

/* the stored page `id` holds version `seed` */
static int has(int id, unsigned seed)
{
    unsigned char want[4096];
    const unsigned char *r;
    size_t n, i;

    r = ce_store2_find(&map, id, &n);
    if (r == 0 || n != plen[id])
        return 0;
    for (i = 0; i < n; i++)
        want[i] = (unsigned char)((i * 7u + seed * 31u + (unsigned)id) | 1u);
    return memcmp(r, want, n) == 0;
}

static void blank(void)
{
    memset(sec, 0xFF, sizeof(sec));
    budget = -1;
    erases = 0;
}

static void t_basic(void)
{
    unsigned char l[4096];
    size_t n;
    int i;

    blank();
    EQ(ce_store2_active(&map), -1);
    EQ(ce_store2_generation(&map), -1);
    EQ(ce_store2_find(&map, 0, &n) == 0, 1);
    EQ(ce_store2_load(&map, 0, l, sizeof(l)), 0);
    /* the first save: sector 0, generation 1, committed last */
    EQ(save(0, 1), 1);
    EQ(ce_store2_active(&map), 0);
    EQ(ce_store2_generation(&map), 1);
    CHECK(p_load_u32le(sec[0]) == 0xCE5E0001UL);
    CHECK(has(0, 1));
    EQ(ce_store2_load(&map, 0, l, 4096), 1);
    EQ(memcmp(l, pg[0], 4096), 0);
    EQ(erases, 0);                              /* the sector was clean: no erase */
    EQ(save(1, 1), 1);
    EQ(save(2, 1), 1);
    CHECK(has(0, 1) && has(1, 1) && has(2, 1));
    EQ(ce_store2_generation(&map), 1);
    /* a new page 2 appends again (4108 + 2060 + 3012 = 9180 of 12284; the next ones fill it) */
    EQ(save(2, 2), 1);
    CHECK(has(2, 2) && has(0, 1) && has(1, 1));
    EQ(ce_store2_generation(&map), 1);
    EQ(erases, 0);
    /* the next does not fit: compaction into sector 1 (erased: it is blank, so no erase), the
       other pages copied from flash, generation 2 */
    EQ(save(2, 3), 1);
    EQ(ce_store2_active(&map), 1);
    EQ(ce_store2_generation(&map), 2);
    CHECK(has(2, 3) && has(0, 1) && has(1, 1));
    EQ(erases, 0);
    /* sector 0 still holds the previous generation, intact */
    CHECK(p_load_u32le(sec[0]) == 0xCE5E0001UL);
    /* more saves of page 3 alone keep pages 1 and 2 (they are copied, not rewritten from RAM) */
    for (i = 4; i < 12; i++) {
        memset(pg[0], 0, sizeof(pg[0]));        /* a page that must not be written again */
        memset(pg[1], 0, sizeof(pg[1]));
        EQ(save(2, (unsigned)i), 1);
        CHECK(has(2, (unsigned)i));
        fill(0, 1);
        fill(1, 1);
        CHECK(has(0, 1) && has(1, 1));
    }
    CHECK(ce_store2_generation(&map) > 2);
    CHECK(erases > 0);
    /* pages that cannot all fit in a sector: refused before anything is erased */
    {
        static const ce_store2_map small = { { sec[0], sec[1] }, 8192, 4 };
        unsigned char a[SSZ], b[SSZ];
        int e;

        blank();
        fill(0, 1);
        fill(1, 1);
        fill(2, 1);
        EQ(ce_store2_save(&small, &io, 0, &src), 1);
        EQ(ce_store2_save(&small, &io, 1, &src), 1);
        e = erases;
        memcpy(a, sec[0], SSZ);
        memcpy(b, sec[1], SSZ);
        EQ(ce_store2_save(&small, &io, 2, &src), 0);
        EQ(erases, e);
        EQ(memcmp(a, sec[0], SSZ), 0);
        EQ(memcmp(b, sec[1], SSZ), 0);
    }
}

/* a log from the firmware with one sector: records from offset 0, no sequence word */
static unsigned char leg[SSZ];
static int l_erase(void *ctx)
{
    (void)ctx;
    memset(leg, 0xFF, sizeof(leg));
    return 1;
}
static int l_word(void *ctx, size_t off, p_u32 v)
{
    (void)ctx;
    p_store_u32le(leg + off, p_load_u32le(leg + off) & v);
    return 1;
}

static void t_legacy(void)
{
    static const ce_store_io lio = { 0, 0, 0, l_erase, l_word };
    size_t n;
    int i;

    memset(leg, 0xFF, sizeof(leg));
    fill(0, 5);
    fill(1, 5);
    fill(2, 5);
    EQ(ce_store_save(leg, sizeof(leg), &lio, 0, &src), 1);
    EQ(ce_store_save(leg, sizeof(leg), &lio, 1, &src), 1);
    EQ(ce_store_save(leg, sizeof(leg), &lio, 2, &src), 1);
    /* it sits in sector 1 (sector 11 on the F405), sector 0 is blank */
    blank();
    memcpy(sec[1], leg, SSZ);
    EQ(ce_store2_active(&map), 1);
    EQ(ce_store2_generation(&map), 0);
    CHECK(has(0, 5) && has(1, 5) && has(2, 5));
    EQ(ce_store2_load(&map, 1, pg[0], 2048), 1);
    /* a save appends to it, as before */
    EQ(save(2, 6), 1);
    EQ(ce_store2_active(&map), 1);
    EQ(ce_store2_generation(&map), 0);
    CHECK(p_load_u32le(sec[1]) != 0xFFFFFFFFUL && (p_load_u32le(sec[1]) & 0xFFFF0000UL) != 0xCE5E0000UL);
    /* then the sector is full: the compaction goes into sector 0, generation 1 */
    EQ(save(2, 7), 1);
    EQ(ce_store2_active(&map), 0);
    EQ(ce_store2_generation(&map), 1);
    CHECK(has(0, 5) && has(1, 5) && has(2, 7));
    /* and the next one into sector 1, erased first (it holds the legacy log) */
    for (i = 8; i < 14; i++)
        EQ(save(2, (unsigned)i), 1);
    CHECK(has(0, 5) && has(1, 5) && has(2, 13));
    CHECK((p_load_u32le(sec[0]) & 0xFFFF0000UL) == 0xCE5E0000UL);
    CHECK((p_load_u32le(sec[1]) & 0xFFFF0000UL) == 0xCE5E0000UL);
    EQ(ce_store2_find(&map, 2, &n) != 0, 1);
    /* garbage in the other sector is neither chosen nor in the way */
    blank();
    memcpy(sec[1], leg, SSZ);
    for (i = 0; i < SSZ; i++)
        sec[0][i] = (unsigned char)(i * 13 + 5);
    EQ(ce_store2_active(&map), 1);
    CHECK(has(0, 5) && has(1, 5) && has(2, 5));
    EQ(save(2, 21), 1);
    EQ(save(2, 22), 1);
    EQ(ce_store2_active(&map), 0);
    CHECK(has(0, 5) && has(1, 5) && has(2, 22));
    /* neither sector is a log: the first save starts in sector 0, erasing it */
    for (i = 0; i < SSZ; i++) {
        sec[0][i] = (unsigned char)(i * 13 + 5);
        sec[1][i] = (unsigned char)(i * 7 + 1);
    }
    EQ(ce_store2_active(&map), -1);
    EQ(save(0, 30), 1);
    EQ(ce_store2_active(&map), 0);
    CHECK(has(0, 30));
}

/* the generation counter wraps: 0 is newer than 0xFFFF */
static void t_wrap(void)
{
    blank();
    EQ(save(0, 1), 1);
    EQ(save(1, 1), 1);
    EQ(save(2, 1), 1);
    p_store_u32le(sec[0], 0xCE5EFFFFUL);        /* as if 65535 compactions had happened */
    EQ(ce_store2_generation(&map), 0xFFFF);
    EQ(save(2, 2), 1);
    EQ(save(2, 3), 1);                          /* full: compaction into sector 1 */
    EQ(ce_store2_active(&map), 1);
    EQ(ce_store2_generation(&map), 0);
    CHECK(has(0, 1) && has(1, 1) && has(2, 3));
    EQ(save(2, 4), 1);
    EQ(save(2, 5), 1);
    EQ(ce_store2_active(&map), 0);
    EQ(ce_store2_generation(&map), 1);
    CHECK(has(0, 1) && has(1, 1) && has(2, 5));
}

/* sector 1 holds a full log of the one-sector firmware: pages 1-3 (version 1), then page 3
   again (version 2) until the next save has no room */
static void legacy_full(void)
{
    static const ce_store_io lio = { 0, 0, 0, l_erase, l_word };
    int id;

    memset(leg, 0xFF, sizeof(leg));
    for (id = 0; id < NP; id++) {
        fill(id, 1);
        EQ(ce_store_save(leg, sizeof(leg), &lio, id, &src), 1);
    }
    fill(2, 2);
    EQ(ce_store_save(leg, sizeof(leg), &lio, 2, &src), 1);
    memcpy(sec[1], leg, SSZ);
    EQ(ce_store_free(leg, SSZ) + CE_STORE_OVERHEAD + plen[2] > SSZ, 1);
}

/* A save with the power cut after every word (and every erase): afterwards the pages not
   being saved are exactly as they were, the saved one is the old or the new, whole; and a
   second save from the cut state works. */
static void legacy_full(void);

static void t_cut(int fill_first)
{
    static unsigned char s0[SSZ], s1[SSZ];
    long total, k, cuts = 0;
    int bad = 0, id, mode2 = 0;

    for (id = 0; id < NP; id++) {
        blank();
        if (fill_first == 2 || mode2) {
            legacy_full();                      /* the upgrade: the first compaction of the old log */
            fill_first = 1;
            mode2 = 1;
        } else {
            EQ(save(0, 1), 1);
            EQ(save(1, 1), 1);
            EQ(save(2, 1), 1);
            if (fill_first)
                EQ(save(2, 2), 1);              /* the next save of page 3 compacts */
        }
        memcpy(s0, sec[0], SSZ);
        memcpy(s1, sec[1], SSZ);
        /* how many words and erases a whole save takes */
        budget = 1000000L;
        fill(id, 9);
        EQ(ce_store2_save(&map, &io, id, &src), 1);
        total = 1000000L - budget;
        for (k = 0; k <= total; k++) {
            unsigned ver = fill_first ? 2u : 1u;
            memcpy(sec[0], s0, SSZ);
            memcpy(sec[1], s1, SSZ);
            budget = k;
            fill(id, 9);
            (void)ce_store2_save(&map, &io, id, &src);
            budget = -1;
            cuts++;
            {
                int p, okp = 1;
                for (p = 0; p < NP; p++) {
                    unsigned old = (p == 2) ? ver : 1u;

                    if (p == id)
                        okp = okp && (has(p, old) || has(p, 9));
                    else
                        okp = okp && has(p, old);
                }
                if (!okp) {
                    bad++;
                    printf("  power cut after %ld of %ld words, page %d: log not consistent\n", k, total, id);
                }
            }
            /* the tune is still usable: another save works and is found */
            if (k % 97 == 0 || k == total) {
                EQ(save(id, 11), 1);
                CHECK(has(id, 11));
            }
        }
    }
    EQ(bad, 0);
    CHECK(cuts > 100);
}

static int stopped_owner;
static int stop_gives = 1;   /* the stop function lets go of the buffer */
static void on_stop(int owner)
{
    stopped_owner = owner;
    if (stop_gives)
        ce_bigbuf_give(owner);
}

/* the big buffer: one owner at a time, a logger can be stopped for the trigger check, the script
   editor cannot, and the check is retried when the buffer is busy */
static void t_bigbuf(void)
{
    static ce_cfg c;
    static ce_tune t;
    ce_bigbuf *b;
    const char *why;
    p_u32 ms = 100;

    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    b = ce_bigbuf_take(CE_BB_TOOTH);
    CHECK(b != 0);
    EQ(ce_bigbuf_owner(), CE_BB_TOOTH);
    CHECK(ce_bigbuf_take(CE_BB_TOOTH) == b);            /* again: the same user */
    CHECK(ce_bigbuf_take(CE_BB_SCOPE) == 0);
    ce_bigbuf_give(CE_BB_SCOPE);                        /* not the owner: no effect */
    EQ(ce_bigbuf_owner(), CE_BB_TOOTH);
    CHECK(ce_bigbuf_steal(CE_BB_TRIGCHECK) == 0);       /* no stop function yet */
    ce_bigbuf_set_stop(on_stop);
    stop_gives = 0;                                     /* a holder that cannot let go: nothing moves */
    CHECK(ce_bigbuf_steal(CE_BB_TRIGCHECK) == 0);
    EQ(ce_bigbuf_owner(), CE_BB_TOOTH);
    stop_gives = 1;
    CHECK(ce_bigbuf_steal(CE_BB_TRIGCHECK) == b);
    EQ(stopped_owner, CE_BB_TOOTH);
    EQ(ce_bigbuf_owner(), CE_BB_TRIGCHECK);
    ce_bigbuf_give(CE_BB_TRIGCHECK);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    CHECK(ce_bigbuf_take(CE_BB_LUA_EDIT) == b);
    stopped_owner = 0;
    CHECK(ce_bigbuf_steal(CE_BB_TRIGCHECK) == 0);       /* the script editor is never stopped */
    EQ(stopped_owner, 0);
    ce_bigbuf_give(CE_BB_LUA_EDIT);
    CHECK(sizeof(ce_bigbuf) >= sizeof(ce_trigchk_scratch));

    /* the trigger check takes the buffer for itself and lets it go */
    ce_cfg_defaults(&c);
    c.trigger_type = CE_TRIG_RUSEFI;
    c.trig_rusefi = CE_TT_TOOTHED_WHEEL;
    c.trig_rf_cam = 0;
    c.trig_rf_teeth = 36;
    c.trig_rf_skip = 1;
    c.cylinders = 4;
    EQ(ce_cfg_check(&c) == 0, 1);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    /* held by the script editor: the same arguments answer from memory, new ones are "busy" */
    CHECK(ce_bigbuf_take(CE_BB_LUA_EDIT) != 0);
    EQ(ce_cfg_check(&c) == 0, 1);
    c.trig_rf_teeth = 60;
    CHECK(ce_cfg_check(&c) == ce_trigrf_busy);
    EQ(ce_bigbuf_owner(), CE_BB_LUA_EDIT);              /* not taken by the check */
    /* the tune: a held trigger edit is not judged bad, it waits */
    ce_tune_init(&t, &c);
    c.trig_rf_teeth = 36;
    EQ(ce_tune_write(&t, 0, 0, (const unsigned char *)"", 0, ms), CE_TS_OK);
    t.dirty = 1;
    t.dirty_ms = ms;
    c.trig_rf_teeth = 60;
    (void)ce_tune_tick(&t, ms + 2u, 0);
    EQ(t.bad, 0);
    EQ(t.dirty, 1);                                     /* asks again */
    ce_bigbuf_give(CE_BB_LUA_EDIT);
    (void)ce_tune_tick(&t, ms + 4u, 0);
    EQ(t.dirty, 0);
    EQ(t.bad, 0);
    why = ce_cfg_check(&c);
    CHECK(why == 0);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    ce_bigbuf_set_stop(0);
}

/* the restart hold meets the editor: the big buffer busy must not look like a passed check */
static void t_restart_busy(void)
{
    static ce_cfg c;
    static ce_tune t;
    p_u32 ms = 1000, v0, a0;
    int f = ce_tune_find("trig_rf_teeth"), i, restarts = 0;

    ce_cfg_defaults(&c);
    c.trigger_type = CE_TRIG_RUSEFI;
    c.trig_rusefi = CE_TT_TOOTHED_WHEEL;
    c.trig_rf_cam = 0;
    c.trig_rf_teeth = 36;
    c.trig_rf_skip = 1;
    c.cylinders = 4;
    EQ(ce_cfg_check(&c) == 0, 1);
    ce_tune_init(&t, &c);
    CHECK(ce_bigbuf_take(CE_BB_LUA_EDIT) != 0);
    EQ(ce_tune_set(&t, f, 0, 40.0f, ms), CE_TUNE_HELD);
    /* the engine runs: the quiet check passes once, the restart value waits */
    for (i = 0; i < 6; i++, ms += 2)
        (void)ce_tune_tick(&t, ms, 0);
    EQ(t.bad, 0);
    EQ(c.trig_rf_teeth, 36);
    /* stopped, the editor open: a second of ticks changes nothing (no ok_ver, no restart) */
    v0 = t.ok_ver;
    a0 = t.act_ver;
    for (i = 0; i < 500; i++, ms += 2)
        restarts += ce_tune_tick(&t, ms, 1) == CE_TUNE_RESTART;
    EQ(restarts, 0);
    CHECK(t.ok_ver == v0);
    CHECK(t.act_ver == a0);
    EQ(t.bad, 0);
    EQ(c.trig_rf_teeth, 36);
    EQ(ce_bigbuf_owner(), CE_BB_LUA_EDIT);
    /* the editor lets go: it applies */
    ce_bigbuf_give(CE_BB_LUA_EDIT);
    for (i = 0; i < 4 && restarts == 0; i++, ms += 2)
        restarts += ce_tune_tick(&t, ms, 1) == CE_TUNE_RESTART;
    EQ(restarts, 1);
    EQ(c.trig_rf_teeth, 40);
    CHECK(t.act_ver == a0 + 1);
    CHECK(t.ok_ver == v0 + 1);
    EQ(t.bad, 0);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
}

/* the firmware's stop function: the tooth logger lets go of the big buffer */
static ce_tlog rtl;
static void rtl_stop(int owner)
{
    if (owner == CE_BB_TOOTH || owner == CE_BB_COMPOSITE)
        (void)ce_tlog_disable(&rtl, rtl.mode);
}

/* a tooth logger is open (TunerStudio's, or the SD writer's) while a trigger setting is edited:
   with the engine stopped the edit still applies and the burn check passes; a reader holding a
   buffer keeps the memory until it returns it */
static void t_logger_restart(void)
{
    static ce_cfg c;
    static ce_tune t;
    p_u32 ms = 1000;
    int f = ce_tune_find("trig_rf_teeth"), i, restarts = 0;
    ce_tl_buf *held;

    ce_cfg_defaults(&c);
    c.trigger_type = CE_TRIG_RUSEFI;
    c.trig_rusefi = CE_TT_TOOTHED_WHEEL;
    c.trig_rf_cam = 0;
    c.trig_rf_teeth = 36;
    c.trig_rf_skip = 1;
    c.cylinders = 4;
    EQ(ce_cfg_check(&c) == 0, 1);
    ce_tune_init(&t, &c);
    ce_tlog_init(&rtl);
    ce_bigbuf_set_stop(rtl_stop);
    EQ(ce_tlog_enable(&rtl, CE_TLM_FULL), 1);
    EQ(ce_bigbuf_owner(), CE_BB_COMPOSITE);
    EQ(ce_tune_set(&t, f, 0, 50.0f, ms), CE_TUNE_HELD);
    for (i = 0; i < 6 && restarts == 0; i++, ms += 2)
        restarts += ce_tune_tick(&t, ms, 1) == CE_TUNE_RESTART;
    EQ(restarts, 1);
    EQ(c.trig_rf_teeth, 50);
    EQ(ce_tlog_is_enabled(&rtl), 0);                    /* the logger was stopped for the check */
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    EQ(ce_tune_burn_check(&t) == 0, 1);

    /* a consumer still holds a buffer (the SD writer between passes): the memory is not reused */
    EQ(ce_tlog_enable(&rtl, CE_TLM_FULL), 1);
    ce_tlog_tdc(&rtl, 2000u);
    ce_tlog_tdc(&rtl, 2100u);
    held = ce_tlog_flush(&rtl);
    CHECK(held != 0);
    EQ(ce_tune_set(&t, f, 0, 44.0f, ms), CE_TUNE_HELD);
    restarts = 0;
    for (i = 0; i < 20; i++, ms += 2)
        restarts += ce_tune_tick(&t, ms, 1) == CE_TUNE_RESTART;
    EQ(restarts, 0);
    EQ(c.trig_rf_teeth, 50);
    EQ(ce_bigbuf_owner(), CE_BB_COMPOSITE);             /* still the logger's: the reader keeps its data */
    CHECK(held->n >= 1u);
    ce_tlog_return(&rtl, held);                         /* the last return gives the memory back */
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    for (i = 0; i < 6 && restarts == 0; i++, ms += 2)
        restarts += ce_tune_tick(&t, ms, 1) == CE_TUNE_RESTART;
    EQ(restarts, 1);
    EQ(c.trig_rf_teeth, 44);
    EQ(ce_tune_burn_check(&t) == 0, 1);

    /* a TunerStudio host that does not read on has only a lent one: the edit does not wait for it */
    {
        p_u32 stamp;

        EQ(ce_tlog_enable(&rtl, CE_TLM_FULL), 1);
        for (i = 0; i < CE_TL_ENTRIES; i++)
            ce_tlog_tdc(&rtl, 3000u + (p_u32)i * 10u);
        held = ce_tlog_lend(&rtl, &stamp);
        CHECK(held != 0);
        EQ(ce_tune_set(&t, f, 0, 52.0f, ms), CE_TUNE_HELD);
        restarts = 0;
        for (i = 0; i < 6 && restarts == 0; i++, ms += 2)
            restarts += ce_tune_tick(&t, ms, 1) == CE_TUNE_RESTART;
        EQ(restarts, 1);
        EQ(c.trig_rf_teeth, 52);
        EQ(ce_tune_burn_check(&t) == 0, 1);
        EQ(ce_tlog_lent(&rtl, stamp), 0);
        ce_tlog_lent_back(&rtl, held, stamp);               /* no effect */
        EQ(ce_bigbuf_owner(), CE_BB_NONE);
    }
    ce_bigbuf_set_stop(0);
    ce_tlog_init(&rtl);
}

/* the trigger check remembers two argument sets: the running one stays in while another comes
   and goes, so checking it never needs the buffer */
static void t_trig_cache(void)
{
    static ce_cfg c;

    ce_cfg_defaults(&c);
    c.trigger_type = CE_TRIG_RUSEFI;
    c.trig_rusefi = CE_TT_TOOTHED_WHEEL;
    c.trig_rf_cam = 0;
    c.trig_rf_skip = 1;
    c.cylinders = 4;
    c.trig_rf_teeth = 36;
    EQ(ce_cfg_check(&c) == 0, 1);
    c.trig_rf_teeth = 44;
    EQ(ce_cfg_check(&c) == 0, 1);
    c.trig_rf_teeth = 36;
    EQ(ce_cfg_check(&c) == 0, 1);
    c.trig_rf_teeth = 52;                               /* replaces 44, the older */
    EQ(ce_cfg_check(&c) == 0, 1);
    CHECK(ce_bigbuf_take(CE_BB_LUA_EDIT) != 0);
    c.trig_rf_teeth = 36;
    EQ(ce_cfg_check(&c) == 0, 1);                       /* running: from memory */
    c.trig_rf_teeth = 52;
    EQ(ce_cfg_check(&c) == 0, 1);
    c.trig_rf_teeth = 44;
    CHECK(ce_cfg_check(&c) == ce_trigrf_busy);
    ce_bigbuf_give(CE_BB_LUA_EDIT);
}

/* the sequence word is not enough: a header half-erased into something that looks newer, and a
   legacy log whose first record was torn */
static void t_sector_pick(void)
{
    unsigned char *o;
    size_t i;
    unsigned last;
    int a;

    blank();
    EQ(save(0, 1), 1);
    EQ(save(1, 1), 1);
    for (i = 1; ce_store2_generation(&map) < 2; i++)
        EQ(save(2, (unsigned)i + 1u), 1);
    last = (unsigned)i;
    a = ce_store2_active(&map);
    o = sec[1 - a];
    EQ(p_load_u32le(o), 0xCE5E0001UL);                  /* the spare holds the previous generation */
    /* its erase was cut: header bits set (generation 3), body bits set (a superset of the old) */
    p_store_u32le(o, 0xCE5E0003UL);
    for (i = 4; i < SSZ; i += 3)
        o[i] |= 0x24;
    EQ(ce_store2_active(&map), a);
    CHECK(has(0, 1) && has(1, 1) && has(2, last));
    EQ(save(2, 90), 1);
    CHECK(has(0, 1) && has(1, 1) && has(2, 90));
    /* all of the body gone, the header newer: the same */
    blank();
    EQ(save(0, 1), 1);
    EQ(save(1, 1), 1);
    for (i = 1; ce_store2_generation(&map) < 2; i++)
        EQ(save(2, (unsigned)i + 1u), 1);
    last = (unsigned)i;
    a = ce_store2_active(&map);
    memset(sec[1 - a] + 4, 0xFF, SSZ - 4);
    p_store_u32le(sec[1 - a], 0xCE5E0007UL);
    EQ(ce_store2_active(&map), a);
    CHECK(has(0, 1) && has(1, 1) && has(2, last));
    /* with no page 1 in either sector the newer generation still wins (nothing to compare) */
    blank();
    EQ(save(2, 1), 1);
    EQ(ce_store2_active(&map), 0);
    /* a legacy log whose first record is torn (blank magic, valid length) is still that log */
    blank();
    memset(leg, 0xFF, sizeof(leg));
    {
        static const ce_store_io lio = { 0, 0, 0, l_erase, l_word };

        fill(0, 5);
        fill(1, 5);
        fill(2, 5);
        EQ(ce_store_save(leg, sizeof(leg), &lio, 0, &src), 1);
        EQ(ce_store_save(leg, sizeof(leg), &lio, 1, &src), 1);
        EQ(ce_store_save(leg, sizeof(leg), &lio, 2, &src), 1);
    }
    p_store_u32le(leg, 0xFFFFFFFFUL);
    memcpy(sec[1], leg, SSZ);
    EQ(ce_store2_active(&map), 1);
    CHECK(has(1, 5) && has(2, 5));
    EQ(save(2, 6), 1);                                  /* appends to it */
    CHECK(has(1, 5) && has(2, 6));
    /* and the other way round: sector 0 holds it, sector 1 a half-written spare (records from
       offset 4, no sequence word): the spare is not a log */
    blank();
    memcpy(sec[0], leg, SSZ);
    memcpy(sec[1] + 4, leg + 4, SSZ / 2);
    p_store_u32le(sec[1], 0xFFFFFFFFUL);
    EQ(ce_store2_active(&map), 0);
}

/* page 3 for TunerStudio (ce_page3.c): from the index, a copy in the big buffer to edit */
static ce_p3 p3;
static int p3_save(void *ctx, int id, const ce_store_src *s)
{
    int ok = ce_store2_save(&map, &io, id, s);

    (void)ctx;
    ce_store2_index_build(&map, &p3.idx);
    return ok;
}

static void t_page3(void)
{
    static ce_cfg c;
    static ce_tune t;
    unsigned char b[256], big[512];
    static const unsigned char txt[] = "print('hi')";
    size_t n, i;
    const unsigned char *r;
    p_u32 ms = 5000;
    int f = ce_tune_find("trig_rf_teeth"), k, restarts = 0;

    ce_cfg_defaults(&c);
    c.trigger_type = CE_TRIG_RUSEFI;
    c.trig_rusefi = CE_TT_TOOTHED_WHEEL;
    c.trig_rf_cam = 0;
    c.trig_rf_teeth = 36;
    c.trig_rf_skip = 1;
    c.cylinders = 4;
    ce_tune_init(&t, &c);
    blank();
    ce_p3_init(&p3);
    ce_store2_index_build(&map, &p3.idx);
    memset(b, 0x55, sizeof(b));
    ce_p3_read(&p3, 0, b, sizeof(b));                   /* nothing stored: zeros */
    for (i = 0; i < sizeof(b); i++)
        CHECK(b[i] == 0);
    EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);             /* nothing edited, nothing stored */
    EQ(ce_store2_active(&map), -1);
    /* another user holds the buffer: the first write is busy */
    CHECK(ce_bigbuf_take(CE_BB_SCOPE) != 0);
    EQ(ce_p3_write(&p3, 0, txt, sizeof(txt)), CE_TS_BUSY);
    ce_bigbuf_give(CE_BB_SCOPE);
    /* the first write takes the buffer; a chunk past the text, the last byte kept zero */
    memset(big, 0xFF, sizeof(big));
    EQ(ce_p3_write(&p3, 0, txt, sizeof(txt)), CE_TS_OK);
    EQ(ce_bigbuf_owner(), CE_BB_LUA_EDIT);
    EQ(ce_p3_write(&p3, CE_PAGE3_SIZE - 256, big, 256), CE_TS_OK);
    ce_p3_read(&p3, CE_PAGE3_SIZE - 256, b, 256);
    CHECK(b[254] == 0xFF && b[255] == 0);
    memset(big, 0, sizeof(big));
    EQ(ce_p3_write(&p3, CE_PAGE3_SIZE - 256, big, 256), CE_TS_OK);
    ce_p3_read(&p3, 0, b, sizeof(b));
    CHECK(memcmp(b, txt, sizeof(txt)) == 0 && b[sizeof(txt)] == 0);
    /* a restart edit waits for the editor (the tune is stopped, the buffer is the script's) */
    EQ(ce_tune_set(&t, f, 0, 60.0f, ms), CE_TUNE_HELD);
    for (k = 0; k < 20; k++, ms += 2)
        restarts += ce_tune_tick(&t, ms, 1) == CE_TUNE_RESTART;
    EQ(restarts, 0);
    CHECK(ce_tune_burn_check(&t) != 0);
    /* TunerStudio burns page 1 first: the script goes to flash and the buffer is free, so the
       tune is checked and the restart value applied */
    EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    for (k = 0; k < 4 && restarts == 0; k++, ms += 2)
        restarts += ce_tune_tick(&t, ms, 1) == CE_TUNE_RESTART;
    EQ(restarts, 1);
    EQ(c.trig_rf_teeth, 60);
    /* a read is a copy from the index: the same with the store's own map gone (the sequence
       word wiped), where a walk finds nothing */
    ce_p3_read(&p3, 0, b, sizeof(b));
    CHECK(memcmp(b, txt, sizeof(txt)) == 0);
    for (i = sizeof(txt); i < sizeof(b); i++)
        CHECK(b[i] == 0);
    n = 0;
    r = ce_store2_find(&map, 2, &n);
    CHECK(r != 0 && r == p3.idx.p[2]);
    p_store_u32le(sec[ce_store2_active(&map)], 0);
    CHECK(ce_store2_find(&map, 2, &n) == 0);
    ce_p3_read(&p3, 0, b, sizeof(b));
    CHECK(memcmp(b, txt, sizeof(txt)) == 0);
    /* past the stored record: zero; the whole page reads */
    ce_p3_read(&p3, CE_PAGE3_SIZE - 256, b, 256);
    for (i = 0; i < 256; i++)
        CHECK(b[i] == 0);
    /* an edit of a stored script starts from it */
    ce_store2_index_build(&map, &p3.idx);
    blank();
    EQ(save(2, 3), 1);
    ce_store2_index_build(&map, &p3.idx);
    EQ(ce_p3_write(&p3, 8, txt, 1), CE_TS_OK);
    ce_p3_read(&p3, 0, b, 16);
    CHECK(memcmp(b, pg[2], 8) == 0 && b[8] == txt[0] && memcmp(b + 9, pg[2] + 9, 7) == 0);
    EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    /* a failed save keeps the edit and the buffer */
    EQ(ce_p3_write(&p3, 0, txt, 1), CE_TS_OK);
    budget = 0;
    EQ(ce_p3_burn(&p3, &t, p3_save, 0), 0);
    budget = -1;
    EQ(ce_bigbuf_owner(), CE_BB_LUA_EDIT);
    EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
    /* a preset's defaults (ce_p3_defaults): the buffer is never held for them */
    {
        const char *txs;
        size_t tl = 99;

        txs = ce_p3_text(&p3, &tl);                      /* a stored script */
        CHECK(txs != 0 && tl > 0);
        CHECK(ce_bigbuf_take(CE_BB_SCOPE) != 0);         /* the buffer is another user's */
        EQ(ce_p3_defaults(&p3), CE_TS_OK);
        EQ(ce_p3_defaults(&p3), CE_TS_OK);               /* a second preset before a burn */
        EQ(ce_bigbuf_owner(), CE_BB_SCOPE);
        ce_bigbuf_give(CE_BB_SCOPE);
        EQ(p3.edit == 0, 1);
        ce_p3_read(&p3, 0, b, sizeof(b));
        for (i = 0; i < sizeof(b); i++)
            CHECK(b[i] == 0);
        txs = ce_p3_text(&p3, &tl);
        CHECK(txs == 0 && tl == 0);
        CHECK(ce_bigbuf_take(CE_BB_SCOPE) != 0);         /* a write needs the buffer: busy, still cleared */
        EQ(ce_p3_write(&p3, 0, txt, 1), CE_TS_BUSY);
        ce_bigbuf_give(CE_BB_SCOPE);
        EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);          /* stores an empty record */
        EQ(ce_bigbuf_owner(), CE_BB_NONE);
        EQ(p3.cleared, 0);
        ce_p3_read(&p3, 0, b, sizeof(b));
        for (i = 0; i < sizeof(b); i++)
            CHECK(b[i] == 0);
        txs = ce_p3_text(&p3, &tl);
        CHECK(tl == 0);
        /* empty or absent: left alone (no record, then the empty one just stored) */
        EQ(ce_p3_defaults(&p3), CE_TS_OK);
        EQ(p3.cleared, 0);
        blank();
        ce_store2_index_build(&map, &p3.idx);
        EQ(ce_p3_defaults(&p3), CE_TS_OK);
        EQ(p3.cleared, 0);
        EQ(ce_bigbuf_owner(), CE_BB_NONE);
        /* an open edit is zeroed in place; the next write after a clear starts from zeros */
        EQ(ce_p3_write(&p3, 0, txt, sizeof(txt)), CE_TS_OK);
        EQ(ce_p3_defaults(&p3), CE_TS_OK);
        txs = ce_p3_text(&p3, &tl);
        CHECK(txs != 0 && tl == 0);
        EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);
        EQ(save(2, 3), 1);
        ce_store2_index_build(&map, &p3.idx);
        EQ(ce_p3_defaults(&p3), CE_TS_OK);
        EQ(p3.cleared, 1);
        EQ(ce_p3_write(&p3, 4, txt, 1), CE_TS_OK);
        ce_p3_read(&p3, 0, b, 8);
        CHECK(b[0] == 0 && b[3] == 0 && b[4] == txt[0] && b[5] == 0);
        EQ(p3.cleared, 0);
        EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);
    }
    /* the resident page (ce_p3_resident: the F7): loaded from the record, edited in place whoever has
       the big buffer, stored by a burn */
    {
        static char ram[CE_PAGE3_SIZE];
        const char *txs;
        size_t tl = 99;

        blank();
        EQ(save(2, 3), 1);
        ce_p3_init(&p3);
        ce_store2_index_build(&map, &p3.idx);
        memset(ram, 0x55, sizeof(ram));
        ce_p3_resident(&p3, ram);
        EQ(ce_p3_pending(&p3), 0);
        ce_p3_read(&p3, 0, b, sizeof(b));
        CHECK(memcmp(b, pg[2], sizeof(b)) == 0);
        EQ(ram[CE_PAGE3_SIZE - 1], 0);
        CHECK(ce_bigbuf_take(CE_BB_SCOPE) != 0);         /* the scope runs: the script is not its business */
        EQ(ce_p3_write(&p3, 0, txt, sizeof(txt)), CE_TS_OK);
        memset(big, 0xFF, sizeof(big));
        EQ(ce_p3_write(&p3, CE_PAGE3_SIZE - 256, big, 256), CE_TS_OK);
        EQ(ce_bigbuf_owner(), CE_BB_SCOPE);
        EQ(ce_p3_pending(&p3), 1);
        ce_p3_read(&p3, CE_PAGE3_SIZE - 256, b, 256);
        CHECK(b[254] == 0xFF && b[255] == 0);            /* the terminator stays */
        txs = ce_p3_text(&p3, &tl);
        CHECK(txs == ram && tl == sizeof(txt) - 1u);
        budget = 0;
        EQ(ce_p3_burn(&p3, &t, p3_save, 0), 0);          /* a failed save: still to burn */
        budget = -1;
        EQ(ce_p3_pending(&p3), 1);
        EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);
        EQ(ce_p3_pending(&p3), 0);
        EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);          /* nothing to store */
        memset(ram, 0x55, sizeof(ram));
        ce_p3_resident(&p3, ram);                        /* the next boot */
        txs = ce_p3_text(&p3, &tl);
        CHECK(txs != 0 && tl == sizeof(txt) - 1u && memcmp(txs, txt, sizeof(txt)) == 0);
        /* a preset: zeros, to burn; a second one changes nothing more */
        EQ(ce_p3_defaults(&p3), CE_TS_OK);
        EQ(ce_p3_pending(&p3), 1);
        (void)ce_p3_text(&p3, &tl);
        EQ(tl, 0);
        EQ(ce_p3_burn(&p3, &t, p3_save, 0), 1);
        EQ(ce_p3_defaults(&p3), CE_TS_OK);
        EQ(ce_p3_pending(&p3), 0);
        EQ(ce_bigbuf_owner(), CE_BB_SCOPE);
        ce_bigbuf_give(CE_BB_SCOPE);
    }
}


/* ---------------------------------------------------------------- the five pages and the id family */

/* five pages (CEFI, CEF2 .. CEF5) of their own sizes, and a record of an id this firmware does not
   know (CEF7) that a compaction carries along */
#define NP5 5
static unsigned char pg5[NP5][1280];
static const size_t plen5[NP5] = { 600, 400, 300, CE_P4_RECORD_SIZE, 200 };

static void fill5(int id, unsigned seed)
{
    size_t i;

    for (i = 0; i < sizeof(pg5[id]); i++)
        pg5[id][i] = (unsigned char)((i * 5u + seed * 29u + (unsigned)id * 3u) | 1u);
}

static size_t len5(void *ctx, int id)
{
    (void)ctx;
    return id >= 0 && id < NP5 ? plen5[id] : 0u;
}

static void read5(void *ctx, int id, size_t off, unsigned char *buf, size_t n)
{
    (void)ctx;
    memcpy(buf, pg5[id] + off, n);
}

static const ce_store_src src5 = { 0, len5, read5 };

static int save5(int id, unsigned seed)
{
    fill5(id, seed);
    return ce_store2_save(&map, &io, id, &src5);
}

static int has5(int id, unsigned seed)
{
    unsigned char want[1280];
    const unsigned char *r;
    size_t n, i;

    r = ce_store2_find(&map, id, &n);
    if (r == 0 || n != plen5[id])
        return 0;
    for (i = 0; i < n; i++)
        want[i] = (unsigned char)((i * 5u + seed * 29u + (unsigned)id * 3u) | 1u);
    return memcmp(r, want, n) == 0;
}

/* append a record of magic `m` (any id of the family) to the active sector's log, programmed as the
   store does, the magic last */
static void put_unknown(p_u32 m, unsigned char fillb, size_t len)
{
    unsigned char b[64];
    int a = ce_store2_active(&map);
    size_t at = ce_store_free(sec[a] + 4, SSZ - 4) + 4, k;

    memset(b, fillb, sizeof(b));
    p_store_u32le(sec[a] + at + 4, (p_u32)len);
    for (k = 0; k < len; k++)
        sec[a][at + 8 + k] = fillb;
    p_store_u32le(sec[a] + at + 8 + len, ce_crc32(0, b, len));
    p_store_u32le(sec[a] + at, m);
}

/* 1 if the active sector holds a valid record of magic m of `len` bytes, all `fillb` */
static int has_unknown(p_u32 m, unsigned char fillb, size_t len)
{
    unsigned char b[64];
    int a = ce_store2_active(&map);
    size_t at = 4, l;

    memset(b, fillb, sizeof(b));
    while (a >= 0 && at + 12 <= SSZ) {
        l = (size_t)p_load_u32le(sec[a] + at + 4);
        if (p_load_u32le(sec[a] + at) == 0xFFFFFFFFUL && l == 0xFFFFFFFFUL)
            return 0;
        if (l > SSZ || (l & 3u) != 0u || at + 12 + l > SSZ) {
            at += 4;
            continue;
        }
        if (p_load_u32le(sec[a] + at) == m && l == len &&
            p_load_u32le(sec[a] + at + 8 + l) == ce_crc32(0, b, len) && memcmp(sec[a] + at + 8, b, len) == 0)
            return 1;
        at += 12 + l;
    }
    return 0;
}

static void t_ids(void)
{
    ce_store2_index x;
    size_t n;
    int i, id, bad = 0;
    long total, k, cuts = 0;
    static unsigned char s0[SSZ], s1[SSZ];

    /* the magic family: CEFI, then CEF2 .. CEF9 are the ids 1 .. 8 */
    CHECK(CE_STORE_MAGIC2 == 0x43454632UL && CE_STORE_MAGIC3 == 0x43454633UL);
    CHECK(CE_STORE_MAGIC4 == 0x43454634UL && CE_STORE_MAGIC5 == 0x43454635UL);
    EQ(CE_STORE_NPAGES, 5);
    EQ(CE_STORE_NIDS, 9);

    /* a CEF4 and a CEF5 round trip, found by id, each in a record of its own length */
    blank();
    for (id = 0; id < NP5; id++)
        EQ(save5(id, 1), 1);
    for (id = 0; id < NP5; id++)
        CHECK(has5(id, 1));
    CHECK(p_load_u32le(sec[0] + 4 + 600 + 12 + 400 + 12 + 300 + 12) == (p_u32)CE_STORE_MAGIC4);
    EQ(save5(3, 2), 1);
    CHECK(has5(3, 2) && has5(0, 1) && has5(4, 1));

    /* the index has the five pages; an id past them is no page */
    ce_store2_index_build(&map, &x);
    for (id = 0; id < NP5; id++)
        CHECK(ce_store2_index_find(&x, id, &n) != 0 && n == plen5[id]);
    CHECK(ce_store2_index_find(&x, 5, &n) == 0);
    CHECK(ce_store2_index_find(&x, 7, &n) == 0);
    EQ((int)(sizeof(x.p) / sizeof(x.p[0])), 5);
    CHECK(ce_store2_find(&map, 7, &n) == 0);
    CHECK(ce_store2_find(&map, 5, &n) == 0);

    /* a record of CEF7 (an id this firmware does not know): it never reaches a reader, the walk steps
       over it, and a compaction carries it into the other sector */
    put_unknown(0x43454637UL, 0x5A, 40);
    CHECK(has_unknown(0x43454637UL, 0x5A, 40));
    CHECK(has5(0, 1) && has5(3, 2));
    ce_store2_index_build(&map, &x);
    CHECK(ce_store2_index_find(&x, 7, &n) == 0);
    for (i = 0; i < 200 && ce_store2_active(&map) == 0; i++)      /* appends until the sector is full */
        EQ(save5(2, 3u + (unsigned)i), 1);
    EQ(ce_store2_active(&map), 1);
    CHECK(has_unknown(0x43454637UL, 0x5A, 40));                   /* carried through the compaction */
    for (id = 0; id < NP5; id++)
        if (id != 2)
            CHECK(has5(id, id == 3 ? 2u : 1u));
    /* and through the next one */
    for (i = 0; i < 200 && ce_store2_active(&map) == 1; i++)
        EQ(save5(2, 100u + (unsigned)i), 1);
    EQ(ce_store2_active(&map), 0);
    CHECK(has_unknown(0x43454637UL, 0x5A, 40));
    /* a newer record of the same unknown id replaces the older one */
    put_unknown(0x43454637UL, 0x33, 40);
    CHECK(has_unknown(0x43454637UL, 0x33, 40));

    /* a power cut at every word of a compaction that carries it: the old sector or the new one, each
       whole, with every page and the unknown record */
    blank();
    for (id = 0; id < NP5; id++)
        EQ(save5(id, 1), 1);
    put_unknown(0x43454637UL, 0x5A, 40);
    for (i = 0; i < 400; i++) {        /* save until the next one would compact */
        memcpy(s0, sec[0], SSZ);
        memcpy(s1, sec[1], SSZ);
        budget = -1;
        EQ(save5(2, 7u + (unsigned)i), 1);
        if (ce_store2_active(&map) == 1) {          /* that save compacted: go back to before it */
            memcpy(sec[0], s0, SSZ);
            memcpy(sec[1], s1, SSZ);
            break;
        }
    }
    CHECK(i < 400);
    memcpy(s0, sec[0], SSZ);
    memcpy(s1, sec[1], SSZ);
    budget = 1000000L;
    fill5(2, 5000);
    EQ(ce_store2_save(&map, &io, 2, &src5), 1);
    total = 1000000L - budget;
    CHECK(total > 100);
    for (k = 0; k <= total; k++) {
        int p, okp = 1;

        memcpy(sec[0], s0, SSZ);
        memcpy(sec[1], s1, SSZ);
        budget = k;
        fill5(2, 5000);
        (void)ce_store2_save(&map, &io, 2, &src5);
        budget = -1;
        cuts++;
        for (p = 0; p < NP5; p++)
            if (p != 2)
                okp = okp && has5(p, 1u);
        okp = okp && ce_store2_find(&map, 2, &n) != 0;
        okp = okp && has_unknown(0x43454637UL, 0x5A, 40);
        if (!okp) {
            bad++;
            printf("  power cut after %ld of %ld words: five-page log not consistent\n", k, total);
        }
    }
    EQ(bad, 0);
    CHECK(cuts > 100);
}

void test_store2(void)
{
    t_bigbuf();                  /* first: it leaves 36 and 60 in the trigger check's memory */
    t_restart_busy();
    t_logger_restart();
    t_trig_cache();
    t_sector_pick();
    t_page3();
    t_basic();
    t_legacy();
    t_wrap();
    t_cut(0);
    t_cut(1);
    t_cut(2);
    t_ids();
}
