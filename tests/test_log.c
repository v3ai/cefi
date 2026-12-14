/* test_log.c - the FAT32 appender and the MLG log writer, on a RAM disk. */
#include <string.h>
#include "t.h"
#include "ce_mlg.h"
#include "p_util.h"

#define NSEC 560u          /* MBR + 32 reserved + 2 x 4 FAT sectors + 500 data + spare */
#define PART 8u

static unsigned char disk[NSEC][512];
static int fail_writes;

static int rd(void *ctx, p_u32 lba, unsigned char *b)
{
    (void)ctx;
    if (lba >= NSEC)
        return -1;
    memcpy(b, disk[lba], 512);
    return 0;
}

static int wr(void *ctx, p_u32 lba, const unsigned char *b)
{
    (void)ctx;
    if (lba >= NSEC || fail_writes)
        return -1;
    memcpy(disk[lba], b, 512);
    return 0;
}

/* FAT32, 1 sector per cluster, behind an MBR (part > 0) or not */
static void mkfs(p_u32 part, int spc)
{
    unsigned char *b;
    p_u32 tot = NSEC - part - 8u, fat0 = part + 32u;

    memset(disk, 0, sizeof(disk));
    if (part) {
        b = disk[0];
        b[446 + 4] = 0x0C;
        p_store_u32le(b + 446 + 8, part);
        p_store_u32le(b + 446 + 12, tot);
        b[510] = 0x55;
        b[511] = 0xAA;
    }
    b = disk[part];
    b[0] = 0xEB;
    b[1] = 0x58;
    b[2] = 0x90;
    memcpy(b + 3, "MSWIN4.1", 8);
    ce_wr16le(b + 11, 512u);
    b[13] = (unsigned char)spc;
    ce_wr16le(b + 14, 32u);
    b[16] = 2;
    b[21] = 0xF8;
    p_store_u32le(b + 32, tot);
    p_store_u32le(b + 36, 4u);                     /* sectors per FAT */
    p_store_u32le(b + 44, 2u);                     /* root directory cluster */
    b[510] = 0x55;
    b[511] = 0xAA;
    /* FAT[0], FAT[1], root = end of chain, in both copies */
    p_store_u32le(disk[fat0] + 0, 0x0FFFFFF8UL);
    p_store_u32le(disk[fat0] + 4, 0x0FFFFFFFUL);
    p_store_u32le(disk[fat0] + 8, 0x0FFFFFFFUL);
    memcpy(disk[fat0 + 4u], disk[fat0], 512);
}

static p_u32 fat_entry(p_u32 part, p_u32 c)
{
    return p_load_u32le(disk[part + 32u + c / 128u] + (c % 128u) * 4u) & 0x0FFFFFFFUL;
}

/* read a whole file back through its directory entry and cluster chain */
static p_u32 read_back(p_u32 part, int spc, const unsigned char *ent, unsigned char *out, p_u32 max)
{
    p_u32 c = (ce_rd16le(ent + 20) << 16) | ce_rd16le(ent + 26), size = p_load_u32le(ent + 28), n = 0;
    p_u32 data0 = part + 32u + 8u;
    int s;

    while (n < size && c >= 2u && c < 0x0FFFFFF8UL) {
        for (s = 0; s < spc && n < size; s++) {
            p_u32 k = size - n < 512u ? size - n : 512u;
            if (n + k > max)
                return 0;
            memcpy(out + n, disk[data0 + (c - 2u) * (p_u32)spc + (p_u32)s], k);
            n += k;
        }
        c = fat_entry(part, c);
    }
    return n;
}

static unsigned char src[3000], back[3000];

static void test_fat(void)
{
    static ce_fat f;
    p_u32 i, root;
    const unsigned char *ent;

    for (i = 0; i < sizeof(src); i++)
        src[i] = (unsigned char)((i * 7u + (i >> 8)) & 0xFFu);

    /* MBR card, one sector per cluster */
    mkfs(PART, 1);
    root = PART + 32u + 8u;
    EQ(ce_fat_mount(&f, rd, wr, 0), CE_FAT_OK);
    EQ(ce_fat_create(&f), CE_FAT_OK);
    EQ(f.num, 1);
    for (i = 0; i < 3000u; i += 100u) {
        EQ(ce_fat_write(&f, src + i, 100u), CE_FAT_OK);
        if (i % 700u == 0u)
            EQ(ce_fat_sync(&f), CE_FAT_OK);       /* partial sectors rewritten later */
    }
    EQ(ce_fat_sync(&f), CE_FAT_OK);
    ent = disk[root];
    CHECK(memcmp(ent, "LOG00001MLG", 11) == 0);
    EQ(p_load_u32le(ent + 28), 3000);
    EQ(read_back(PART, 1, ent, back, sizeof(back)), 3000);
    CHECK(memcmp(src, back, 3000) == 0);
    CHECK(memcmp(disk[PART + 32u], disk[PART + 36u], 512) == 0);   /* FAT copies agree */

    /* the next file numbers on; 20 files outgrow the 16-entry directory cluster */
    for (i = 2; i <= 20u; i++) {
        EQ(ce_fat_create(&f), CE_FAT_OK);
        EQ(ce_fat_write(&f, src, i), CE_FAT_OK);
        EQ(ce_fat_sync(&f), CE_FAT_OK);
    }
    EQ(f.num, 20);
    CHECK(fat_entry(PART, 2u) >= 3u && fat_entry(PART, 2u) < 0x0FFFFFF8UL);   /* root grew */
    EQ(ce_fat_mount(&f, rd, wr, 0), CE_FAT_OK);   /* after a "power cycle" */
    EQ(ce_fat_create(&f), CE_FAT_OK);
    EQ(f.num, 21);

    /* unpartitioned card, 4 sectors per cluster */
    mkfs(0, 4);
    EQ(ce_fat_mount(&f, rd, wr, 0), CE_FAT_OK);
    EQ(ce_fat_create(&f), CE_FAT_OK);
    EQ(ce_fat_write(&f, src, 3000u), CE_FAT_OK);
    EQ(ce_fat_sync(&f), CE_FAT_OK);
    EQ(read_back(0, 4, disk[40], back, sizeof(back)), 3000);
    CHECK(memcmp(src, back, 3000) == 0);

    /* failures */
    memset(disk, 0, sizeof(disk));
    EQ(ce_fat_mount(&f, rd, wr, 0), CE_FAT_ENOFS);
    mkfs(PART, 1);
    EQ(ce_fat_mount(&f, rd, wr, 0), CE_FAT_OK);
    EQ(ce_fat_create(&f), CE_FAT_OK);
    fail_writes = 1;
    EQ(ce_fat_write(&f, src, 600u), CE_FAT_EIO);
    fail_writes = 0;
    t_mix(disk[PART + 32u], 64);

    /* a damaged card: a full root directory whose chain loops on itself, or points past
       the volume, is refused (it used to loop for ever) */
    {
        int d;
        mkfs(0, 1);
        for (d = 0; d < 512; d += 32) {
            memcpy(disk[40] + d, "FILE    TXT", 11);
            disk[40][d + 11] = 0x20;
        }
        p_store_u32le(disk[32] + 8, 2u);                /* FAT[2] = 2: a loop */
        EQ(ce_fat_mount(&f, rd, wr, 0), CE_FAT_OK);
        EQ(ce_fat_create(&f), CE_FAT_ENOFS);
        p_store_u32le(disk[32] + 8, 0x0FFFFFF0UL);     /* past the end of the volume */
        EQ(ce_fat_mount(&f, rd, wr, 0), CE_FAT_OK);
        EQ(ce_fat_create(&f), CE_FAT_ENOFS);
    }
}

static void test_mlg(void)
{
    unsigned char h[CE_MLG_FIELD], och[CE_OCH_SIZE], rec[CE_OCH_SIZE + 8], pc[CE_OCH_SIZE + 8];
    static const int caps[6] = { 4, 5, 7, 89, CE_LOG_PIECE, CE_OCH_SIZE + 8 };
    ce_mlg_rec mr;
    int n, i, k, at, sum = 0;

    EQ(ce_float_bits("1"), 0x3F800000UL);
    EQ(ce_float_bits("0.1"), 0x3DCCCCCDUL);
    EQ(ce_float_bits("0.001"), 0x3A83126FUL);
    EQ(ce_float_bits("-12.5"), 0xC1480000UL);
    EQ(ce_float_bits("0"), 0);
    EQ(ce_float_bits("0.0001"), 0x38D1B717UL);

    EQ(ce_mlg_hdr(-1, h), 24);
    CHECK(memcmp(h, "MLVLG\0\0\2", 8) == 0);
    EQ(p_load_u32be(h + 16), 24 + 89 * ce_och_nfields);
    EQ(ce_rd16be(h + 22), ce_och_nfields);
    EQ(ce_mlg_hdr(0, h), 89);
    EQ(h[0], 2);                                   /* rpm: U16 */
    CHECK(strcmp((const char *)h + 1, "rpm") == 0);
    EQ(ce_mlg_hdr(ce_och_nfields, h), 0);

    memset(och, 0, sizeof(och));
    och[0] = 0xC4;                                 /* rpm 2500, little-endian */
    och[1] = 0x09;
    n = ce_mlg_record(rec, och, 300u, 123450u);
    EQ(n, 4 + ce_mlg_rec_len() + 1);
    EQ(rec[1], 300 & 0xFF);
    EQ(ce_rd16be(rec + 2), 12345);
    EQ(ce_rd16be(rec + 4), 2500);                  /* big-endian in the log */
    for (i = 4; i < n - 1; i++)
        sum += rec[i];
    EQ(rec[n - 1], sum & 0xFF);

    /* in pieces of any size it is the same record */
    for (i = 0; i < CE_OCH_SIZE; i++)
        och[i] = (unsigned char)(i * 7 + (i >> 5));
    n = ce_mlg_record(rec, och, 255u, 0xFFFFFFFFUL);
    for (i = 0; i < 6; i++) {
        int over = 0;

        ce_mlg_rec_begin(&mr, 255u, 0xFFFFFFFFUL);
        at = 0;
        while ((k = ce_mlg_piece(&mr, pc + at, caps[i], och)) > 0 && at + k <= n) {
            over |= k > caps[i];
            at += k;
        }
        CHECK(!over);
        EQ(k, 0);                                  /* to the end, and then no more */
        EQ(at, n);
        CHECK(memcmp(pc, rec, (size_t)n) == 0);
    }
    /* the logger's buffer holds the CSV header line */
    CHECK(ce_tlog_csv_header((char *)pc, CE_LOG_PIECE) > 0);
}

static void test_logger(void)
{
    static ce_cfg c;
    static ce_engine e;
    static ce_log l;
    p_u32 ms;
    const unsigned char *ent;
    p_u32 want;

    ce_cfg_defaults(&c);
    ce_engine_init(&e, &c);
    mkfs(PART, 1);
    CHECK(ce_log_start(&l, &e, rd, wr, 0));
    EQ(e.log_status, CE_LOG_ON);
    for (ms = 0; ms < 2000u; ms += 10u)
        ce_log_poll(&l, &e, ms, ms * 1000u);
    ce_log_stop(&l, &e);
    ent = disk[PART + 40u];
    want = (p_u32)(24 + 89 * ce_och_nfields) + 40u * (p_u32)(ce_mlg_rec_len() + 5);
    EQ(p_load_u32le(ent + 28), want);              /* 40 records at 20 Hz */
    memset(disk, 0, sizeof(disk));
    CHECK(!ce_log_start(&l, &e, rd, wr, 0));
    EQ(e.log_status, CE_LOG_NOFS);
}


/* ---------------------------------------------------------------- a slow card */

/* A block device that answers CE_FAT_BUSY a few times before it completes each transfer,
   and checks the contract: the same request is repeated, and a write buffer does not
   change meanwhile. */
static int req_active, req_op, bad_contract, busy_left;
static p_u32 req_lba, busy_total, lcg_state = 12345u;
static const void *req_buf;
static unsigned char req_copy[512];

static p_u32 lcg(void)
{
    lcg_state = (lcg_state * (p_u32)1103515245UL + (p_u32)12345UL) & (p_u32)0xFFFFFFFFUL;
    return (lcg_state >> 16) & 0x7FFFu;
}

/* 1 while the transfer is still going */
static int slow(int op, p_u32 lba, const void *buf)
{
    if (!req_active) {
        req_active = 1;
        req_op = op;
        req_lba = lba;
        req_buf = buf;
        busy_left = (int)(lcg() % 4u);
        if (op)
            memcpy(req_copy, buf, 512);
    } else if (op != req_op || lba != req_lba || buf != req_buf) {
        bad_contract++;
    }
    if (busy_left > 0) {
        busy_left--;
        busy_total++;
        return 1;
    }
    if (op && memcmp(req_copy, buf, 512) != 0)
        bad_contract++;
    req_active = 0;
    return 0;
}

static int slow_rd(void *ctx, p_u32 lba, unsigned char *b)
{
    return slow(0, lba, b) ? CE_FAT_BUSY : rd(ctx, lba, b);
}

static int slow_wr(void *ctx, p_u32 lba, const unsigned char *b)
{
    return slow(1, lba, b) ? CE_FAT_BUSY : wr(ctx, lba, b);
}

#define SPIN(call) do { int g_ = 0; while ((r = (call)) == CE_FAT_BUSY && ++g_ < 100000) ; } while (0)

/* mount, create, write and sync, many files, on a fresh card; with the slow device each
   call is repeated until it is done */
static int fat_script(int is_slow)
{
    static ce_fat f;
    ce_blk_rd frd = is_slow ? slow_rd : rd;
    ce_blk_wr fwr = is_slow ? slow_wr : wr;
    p_u32 i;
    int r, bad = 0;

    memset(&f, 0, sizeof(f));
    mkfs(PART, 1);
    SPIN(ce_fat_mount(&f, frd, fwr, 0));
    bad += r != CE_FAT_OK;
    for (i = 1; i <= 20u; i++) {
        p_u32 k;
        SPIN(ce_fat_create(&f));
        bad += r != CE_FAT_OK;
        for (k = 0; k < i * 150u; k += 100u) {
            SPIN(ce_fat_write(&f, src + k % 2000u, 100u));
            bad += r != CE_FAT_OK;
            if (k % 700u == 0u) {
                SPIN(ce_fat_sync(&f));
                bad += r != CE_FAT_OK;
            }
        }
        SPIN(ce_fat_sync(&f));
        bad += r != CE_FAT_OK;
    }
    return bad;
}

static unsigned char disk_sync[NSEC][512];

static void test_slow_fat(void)
{
    EQ(fat_script(0), 0);
    memcpy(disk_sync, disk, sizeof(disk));
    EQ(fat_script(1), 0);
    CHECK(memcmp(disk_sync, disk, sizeof(disk)) == 0);   /* the same card, bit for bit */
    EQ(bad_contract, 0);
    CHECK(busy_total > 100u);
}

static void test_slow_logger(void)
{
    static ce_cfg c;
    static ce_engine e;
    static ce_log l;
    static unsigned char out[120000];
    p_u32 ms, size, recs, hdr, k;
    int started;
    const unsigned char *ent;

    ce_cfg_defaults(&c);
    ce_engine_init(&e, &c);
    mkfs(PART, 1);
    memset(&l, 0, sizeof(l));
    busy_total = 0;
    started = ce_log_start(&l, &e, slow_rd, slow_wr, 0);
    CHECK(!ce_log_idle(&l));
    for (ms = 1; ms <= 3000u; ms++) {
        e.rpm = ms * 7u % 8000u;                       /* the engine goes on while the card is busy */
        e.map10 = (p_s32)(ms % 1000u);
        ce_log_poll(&l, &e, ms, ms * 1000u);
        if (ms == 1500u && !started)
            CHECK(l.phase != 0);
    }
    EQ(e.log_status, CE_LOG_ON);
    ce_log_stop(&l, &e);
    for (ms = 3001; ms < 3100u && !ce_log_idle(&l); ms++)
        ce_log_poll(&l, &e, ms, ms * 1000u);
    CHECK(ce_log_idle(&l));
    EQ(e.log_status, CE_LOG_OFF);
    EQ(bad_contract, 0);
    CHECK(busy_total > 20u);
    ent = disk[PART + 40u];
    size = p_load_u32le(ent + 28);
    hdr = (p_u32)(24 + 89 * ce_och_nfields);
    recs = (size - hdr) / (p_u32)(ce_mlg_rec_len() + 5);
    EQ((size - hdr) % (p_u32)(ce_mlg_rec_len() + 5), 0);
    CHECK(recs >= 55u && recs <= 60u);                 /* 20 Hz for 3 s, a few late */
    EQ(read_back(PART, 1, ent, out, sizeof(out)), (long)size);
    for (k = 0; k < recs; k++) {
        const unsigned char *rp = out + hdr + k * (p_u32)(ce_mlg_rec_len() + 5);
        unsigned sum = 0;
        int i;

        EQ(rp[1], (long)(k & 0xFFu));              /* counter */
        for (i = 0; i < ce_mlg_rec_len(); i++)
            sum += rp[4 + i];
        EQ(rp[4 + ce_mlg_rec_len()], sum & 0xFFu);   /* the sum of what was written, also of a record that waited */
    }

    /* a stop asked while the card is still starting waits for the start, then closes */
    mkfs(PART, 1);
    started = ce_log_start(&l, &e, slow_rd, slow_wr, 0);
    ce_log_stop(&l, &e);
    for (ms = 1; ms < 2000u && !ce_log_idle(&l); ms++)
        ce_log_poll(&l, &e, ms, ms * 1000u);
    CHECK(ce_log_idle(&l));
    EQ(e.log_status, CE_LOG_OFF);
    EQ(bad_contract, 0);
    CHECK(memcmp(disk[PART + 40u], "LOG00001MLG", 11) == 0);
    (void)started;
}

void test_log(void)
{
    test_fat();
    test_mlg();
    test_logger();
    test_slow_fat();
    test_slow_logger();
}
