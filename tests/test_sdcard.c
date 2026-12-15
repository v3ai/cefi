/* test_sdcard.c - the SD card file system, manager and writers on a RAM disk.
 *
 * The expected numbers of the format come from running rusEFI's own FatFs (ext/FatFS,
 * ff.c at 4185dc5: f_mkfs with default options, f_mount, f_setlabel "rusEFI logs") on
 * images of the same sizes: the digest of the whole image (xor over the nonzero sectors of
 * crc32(crc32(0, sector number as 4 bytes LE), sector bytes)) must be the same. The
 * 8.3 / long-name entries, the file contents and the directory listings of a long random
 * run were compared with FatFs the same way, and the images checked with fsck.fat, by
 * a scratch program (not part of the build); the cases below are what that run found
 * interesting. rusEFI's own unit test for this area is test_sd_log_file_extension.cpp,
 * and the libc atoi semantics of the index file's number.
 */
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_fs.h"
#include "ce_sdm.h"
#include "ce_sdw.h"
#include "ce_wbsd.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_tune.h"
#include "p_util.h"

/* ---------------------------------------------------------------- a sparse card */

#define SLOTS 560
static struct {
    p_u32 lba;
    unsigned char d[512];
} slot[SLOTS];
static int nslot;
static p_u32 card_secs;
static int busy_every, busy_cnt, req_act, req_op, bad_contract, writes_left, reads_left;
static p_u32 req_lba;
static const void *req_buf;
static p_u32 n_wr, n_rd;

static void card_reset(p_u32 secs)
{
    nslot = 0;
    card_secs = secs;
    busy_every = 0;
    busy_cnt = 0;
    req_act = 0;
    writes_left = -1;
    reads_left = -1;
    n_wr = n_rd = 0;
}

static int find(p_u32 lba)
{
    int i;

    for (i = 0; i < nslot; i++)
        if (slot[i].lba == lba)
            return i;
    return -1;
}

/* the block device contract of ce_fat.h: after BUSY the same call is repeated */
static int busy_gate(int op, p_u32 lba, const void *buf)
{
    if (req_act && (op != req_op || lba != req_lba || buf != req_buf))
        bad_contract++;
    if (!req_act && busy_every && ++busy_cnt % busy_every == 0) {
        req_act = 1;
        req_op = op;
        req_lba = lba;
        req_buf = buf;
        return 1;
    }
    req_act = 0;
    return 0;
}

static int rd(void *ctx, p_u32 lba, unsigned char *b)
{
    int i;

    (void)ctx;
    if (busy_gate(0, lba, b))
        return CE_FAT_BUSY;
    if (lba >= card_secs || reads_left == 0)
        return -1;
    if (reads_left > 0)
        reads_left--;
    n_rd++;
    i = find(lba);
    if (i < 0)
        memset(b, 0, 512);
    else
        memcpy(b, slot[i].d, 512);
    return 0;
}

static int wr(void *ctx, p_u32 lba, const unsigned char *b)
{
    int i, z;

    (void)ctx;
    if (busy_gate(1, lba, b))
        return CE_FAT_BUSY;
    if (lba >= card_secs || writes_left == 0)
        return -1;
    if (writes_left > 0)
        writes_left--;
    n_wr++;
    i = find(lba);
    for (z = 0; z < 512 && b[z] == 0; z++)
        ;
    if (i < 0) {
        if (z == 512)
            return 0;                   /* zeros are what an unwritten sector reads */
        if (nslot >= SLOTS) {
            bad_contract += 1000;       /* the test card is too small for this test */
            return -1;
        }
        i = nslot++;
        slot[i].lba = lba;
    }
    memcpy(slot[i].d, b, 512);
    return 0;
}

static void rd_sec(p_u32 lba, unsigned char *b)
{
    int i = find(lba);

    if (i < 0)
        memset(b, 0, 512);
    else
        memcpy(b, slot[i].d, 512);
}

static void wr_sec(p_u32 lba, const unsigned char *b)
{
    int i = find(lba);

    if (i < 0) {
        i = nslot++;
        slot[i].lba = lba;
    }
    memcpy(slot[i].d, b, 512);
}

/* the image digest of FatFs' mkdig tool */
static p_u32 image_digest(void)
{
    p_u32 dig = 0, c;
    unsigned char l[4];
    int i, z;

    for (i = 0; i < nslot; i++) {
        for (z = 0; z < 512 && slot[i].d[z] == 0; z++)
            ;
        if (z == 512)
            continue;
        p_store_u32le(l, slot[i].lba);
        c = ce_crc32(0, l, 4);
        c = ce_crc32(c, slot[i].d, 512);
        dig ^= c;
    }
    return dig;
}

/* run an operation until it is not busy */
#define DO(r, call) do { (r) = (call); } while ((r) == CE_FS_BUSY)

static unsigned char pat(p_u32 i, unsigned seed)
{
    return (unsigned char)(((i * 7u) + (i >> 8) + seed * 13u) & 0xFFu);
}

static unsigned char big[70000], big2[70000];
static ce_fs_file tmpf;

/* ---------------------------------------------------------------- format and mount */

static void fmt_check(p_u32 secs, int fmt, p_u32 want_digest, int want_fat16, int want_spc)
{
    static ce_fs f;
    int r;

    card_reset(secs);
    memset(&f, 0, sizeof(f));
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, secs, fmt, "rusEFI logs"));
    EQ(r, 0);
    EQ(image_digest(), want_digest);
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(r, 0);
    EQ(f.fat16, want_fat16);
    EQ(f.spc, want_spc);
    EQ(bad_contract, 0);
    t_mix_u32(image_digest());
}

static void test_format(void)
{
    static ce_fs f;
    unsigned char b[512];
    int r;
    ce_fs_info inf;

    /* the digests of rusEFI's FatFs on the same sizes: FAT16 of 8 MB, FAT32 forced, FAT16
       of 150 MB, FAT16 with 32-sector clusters and 65525 of them (1 GB), FAT32 of 2 and 4 GB (FatFs would
       make exFAT of the 8 GB card: not supported here, FAT32 with 64-sector clusters) */
    fmt_check(16000u, CE_FS_FMT_ANY, 0x3a79bb3eUL, 1, 2);
    fmt_check(140000u, CE_FS_FMT_FAT32, 0x41d3c104UL, 0, 2);
    fmt_check(300000u, CE_FS_FMT_ANY, 0x8aa67303UL, 1, 16);
    fmt_check(2097152u, CE_FS_FMT_ANY, 0x75fc7fbdUL, 1, 32);
    fmt_check(4194304u, CE_FS_FMT_ANY, 0xd59c5919UL, 0, 32);
    fmt_check(8388608u, CE_FS_FMT_ANY, 0xd43708d5UL, 0, 64);

    /* too small, and FAT12 sized: refused */
    card_reset(100u);
    memset(&f, 0, sizeof(f));
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 100u, CE_FS_FMT_ANY, 0));
    EQ(r, CE_FS_EPARAM);
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 4000u, CE_FS_FMT_ANY, 0));
    EQ(r, CE_FS_EPARAM);
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "bad*label"));
    EQ(r, CE_FS_EPARAM);

    /* an MBR at sector 0 with one partition from sector 63 that fills the card */
    card_reset(16000u);
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 16000u, CE_FS_FMT_ANY, "rusEFI logs"));
    rd_sec(0, b);
    EQ(b[446 + 4], 0x04);                       /* FAT16 below 32 MB */
    EQ(p_load_u32le(b + 446 + 8), 63);
    EQ(p_load_u32le(b + 446 + 12), 16000 - 63);
    EQ(b[510], 0x55);
    EQ(b[511], 0xAA);
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(r, 0);
    EQ(f.part, 63);
    DO(r, ce_fs_stat(&f, "/", &inf));
    EQ(r, 0);
    EQ(inf.attr & CE_FS_AM_DIR, CE_FS_AM_DIR);
    /* the label entry is not a file */
    DO(r, ce_fs_opendir(&f, ""));
    DO(r, ce_fs_readdir(&f, &inf));
    EQ(r, 0);
    EQ(inf.name[0], 0);
    ce_fs_closedir(&f);

    /* a format that is interrupted leaves no MBR: the last thing written */
    card_reset(16000u);
    writes_left = 3;
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 16000u, CE_FS_FMT_ANY, 0));
    EQ(r, CE_FS_EIO);
    writes_left = -1;
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(r, CE_FS_ENOFS);

    /* no file system, a damaged one */
    card_reset(16000u);
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(r, CE_FS_ENOFS);
    reads_left = 0;
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(r, CE_FS_EIO);
}

/* ---------------------------------------------------------------- files */

static int write_file(ce_fs *f, const char *path, p_u32 n, unsigned seed, p_u32 chunk)
{
    static ce_fs_file fl;
    p_u32 pos = 0, k;
    int r;

    (void)seed;
    memset(&fl, 0, sizeof(fl));
    DO(r, ce_fs_open(f, &fl, path, CE_FS_WRITE));
    if (r)
        return r;
    while (pos < n) {
        k = n - pos < chunk ? n - pos : chunk;
        DO(r, ce_fs_write(f, &fl, big + pos, k));
        if (r)
            return r;
        pos += k;
    }
    DO(r, ce_fs_close(f, &fl));
    return r;
}

static int read_file(ce_fs *f, const char *path, unsigned char *out, p_u32 cap, p_u32 *got)
{
    static ce_fs_file fl;
    int r, r2;

    memset(&fl, 0, sizeof(fl));
    DO(r, ce_fs_open(f, &fl, path, CE_FS_READ));
    if (r)
        return r;
    DO(r, ce_fs_read(f, &fl, out, cap, got));
    DO(r2, ce_fs_close(f, &fl));
    return r ? r : r2;
}

/* the raw directory entry with the 8.3 name (11 characters) in the FAT16 root */
static const unsigned char *raw_entry(const ce_fs *f, const char *sfn11)
{
    static unsigned char sec[512];
    p_u32 s;
    int i;

    for (s = 0; s < f->root_secs; s++) {
        rd_sec(f->root_lba + s, sec);
        for (i = 0; i < 512; i += 32)
            if (memcmp(sec + i, sfn11, 11) == 0 && (sec[i + 11] & 0x3F) != 0x0F)
                return sec + i;
    }
    return 0;
}

static void fill_big(unsigned seed)
{
    p_u32 i;

    for (i = 0; i < sizeof(big); i++)
        big[i] = pat(i, seed);
}

/* list a directory into one string "name:size,name:size,"; sorted by nothing: order is the card's */
static void list(ce_fs *f, const char *dir, char *out, size_t cap)
{
    ce_fs_info inf;
    int r;
    size_t n = 0;
    char num[12];
    int k;
    p_u32 v;

    out[0] = 0;
    DO(r, ce_fs_opendir(f, dir));
    if (r) {
        p_strlcpy(out, "ERR", cap);
        return;
    }
    for (;;) {
        DO(r, ce_fs_readdir(f, &inf));
        if (r || inf.name[0] == 0 || n + 100u > cap)
            break;
        n += p_strlcpy(out + n, inf.name, cap - n);
        out[n++] = (inf.attr & CE_FS_AM_DIR) ? '/' : ':';
        v = inf.size;
        k = 0;
        do {
            num[k++] = (char)('0' + (int)(v % 10u));
            v /= 10u;
        } while (v);
        while (k)
            out[n++] = num[--k];
        out[n++] = ',';
        out[n] = 0;
    }
    ce_fs_closedir(f);
}

static void test_files(int every)
{
    static ce_fs f;
    static char names[400];
    int r;
    p_u32 got, n;
    const unsigned char *e;
    ce_fs_info inf;
    static const p_u32 sizes[] = {0, 1, 100, 511, 512, 513, 1023, 1024, 2047, 5000, 40000, 65000};
    unsigned i;
    char path[40];

    card_reset(20000u);
    busy_every = every;
    memset(&f, 0, sizeof(f));
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "rusEFI logs"));
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(r, 0);
    EQ(f.fat16, 1);

    /* files of every interesting size, written in odd pieces, read back whole */
    fill_big(3);
    for (i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        path[0] = 'f';
        path[1] = (char)('a' + (int)i);
        path[2] = 0;
        EQ(write_file(&f, path, sizes[i], 3, 1u + i * 97u), 0);
    }
    for (i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        path[0] = 'f';
        path[1] = (char)('a' + (int)i);
        path[2] = 0;
        memset(big2, 0xEE, sizeof(big2));
        EQ(read_file(&f, path, big2, sizeof(big2), &got), 0);
        EQ(got, sizes[i]);
        CHECK(memcmp(big, big2, sizes[i]) == 0);
        DO(r, ce_fs_stat(&f, path, &inf));
        EQ(r, 0);
        EQ(inf.size, sizes[i]);
    }
    /* what rusEFI's FatFs lists for the same names, "fa" first (the long file is last) */
    list(&f, "", names, sizeof(names));
    CHECK(strncmp(names, "fa:0,fb:1,fc:100,fd:511,fe:512,", 31) == 0);

    /* a read in pieces and a seek */
    {
        static ce_fs_file fl;
        unsigned char piece[100];
        memset(&fl, 0, sizeof(fl));
        DO(r, ce_fs_open(&f, &fl, "fk", CE_FS_READ));       /* 40000 bytes */
        EQ(r, 0);
        DO(r, ce_fs_read(&f, &fl, piece, 100, &got));
        EQ(got, 100);
        CHECK(memcmp(piece, big, 100) == 0);
        DO(r, ce_fs_seek(&f, &fl, 30000u));
        EQ(r, 0);
        EQ(ce_fs_tell(&fl), 30000);
        DO(r, ce_fs_read(&f, &fl, piece, 100, &got));
        CHECK(memcmp(piece, big + 30000, 100) == 0);
        DO(r, ce_fs_seek(&f, &fl, 4096u));                  /* two clusters of 4 sectors... exactly */
        DO(r, ce_fs_read(&f, &fl, piece, 100, &got));
        CHECK(memcmp(piece, big + 4096, 100) == 0);
        DO(r, ce_fs_seek(&f, &fl, 0u));
        DO(r, ce_fs_read(&f, &fl, piece, 100, &got));
        CHECK(memcmp(piece, big, 100) == 0);
        DO(r, ce_fs_seek(&f, &fl, 999999u));                /* clamped to the size */
        EQ(ce_fs_tell(&fl), 40000);
        DO(r, ce_fs_read(&f, &fl, piece, 100, &got));
        EQ(got, 0);
        DO(r, ce_fs_close(&f, &fl));
        EQ(r, 0);
    }

    /* names: the 8.3 entries rusEFI's files get from FatFs */
    EQ(write_file(&f, "re_10.mlg", 10, 3, 10), 0);
    e = raw_entry(&f, "RE_10   MLG");
    CHECK(e != 0);
    if (e)
        EQ(e[12], 0x18);                                    /* both parts lower case: NT flags */
    EQ(write_file(&f, "re_11.teethbin", 10, 3, 10), 0);
    CHECK(raw_entry(&f, "RE_11~1 TEE") != 0);               /* long name, numbered 8.3 name */
    EQ(write_file(&f, "re_11.teethxyz", 10, 3, 10), 0);
    CHECK(raw_entry(&f, "RE_11~2 TEE") != 0);
    EQ(write_file(&f, "re_12.teeth", 10, 3, 10), 0);
    CHECK(raw_entry(&f, "RE_12~1 TEE") != 0);               /* ".teeth" is five letters too */
    EQ(write_file(&f, "MixedCase.Txt", 10, 3, 10), 0);
    CHECK(raw_entry(&f, "MIXEDC~1TXT") != 0);
    EQ(write_file(&f, "Mixed.Txt", 10, 3, 10), 0);
    CHECK(raw_entry(&f, "MIXED   TXT") != 0);               /* no loss: plain 8.3, long name entries */
    EQ(write_file(&f, "index.txt", 2, 3, 2), 0);
    EQ(write_file(&f, "INDEX.TXT", 3, 3, 3), 0);            /* same file: names are not case sensitive */
    DO(r, ce_fs_stat(&f, "Index.Txt", &inf));
    EQ(inf.size, 3);
    EQ(inf.name[0], 'i');                                   /* the name the file was made with */
    EQ(write_file(&f, "x+y z.dat", 10, 3, 10), 0);
    CHECK(raw_entry(&f, "X_YZ~1  DAT") != 0);
    DO(r, ce_fs_stat(&f, "x+y z.dat", &inf));
    EQ(r, 0);
    CHECK(strcmp(inf.name, "x+y z.dat") == 0);

    /* directories as the DTC writer makes them; an existing one is not an error */
    DO(r, ce_fs_mkdir(&f, "/DTC"));
    EQ(r, 0);
    DO(r, ce_fs_mkdir(&f, "/DTC/"));
    EQ(r, 0);
    DO(r, ce_fs_mkdir(&f, "/DTC/0000"));
    EQ(r, 0);
    DO(r, ce_fs_mkdir(&f, "/DTC/0000/00012_P0300/"));
    EQ(r, 0);
    EQ(write_file(&f, "/DTC/0000/00012_P0300/freeze.mlg", 700, 3, 300), 0);
    EQ(write_file(&f, "/DTC/0000/00012_P0300/trigger.csv", 70, 3, 70), 0);
    list(&f, "/DTC/0000/00012_P0300", names, sizeof(names));
    CHECK(strcmp(names, "freeze.mlg:700,trigger.csv:70,") == 0);
    list(&f, "/DTC/0000", names, sizeof(names));
    CHECK(strcmp(names, "00012_P0300/0,") == 0);
    DO(r, ce_fs_mkdir(&f, "fa"));                           /* a file of that name */
    EQ(r, CE_FS_EEXIST);
    memset(&tmpf, 0, sizeof(tmpf));
    DO(r, ce_fs_open(&f, &tmpf, "/DTC", CE_FS_READ));
    EQ(r, CE_FS_EISDIR);

    /* path errors */
    memset(big2, 0, 8);
    EQ(read_file(&f, "nothing", big2, 10, &got), CE_FS_ENOENT);
    EQ(read_file(&f, "/nowhere/x", big2, 10, &got), CE_FS_ENOENT);
    EQ(read_file(&f, "fa/x", big2, 10, &got), CE_FS_ENOTDIR);
    EQ(write_file(&f, "a*b", 1, 3, 1), CE_FS_ENAME);
    EQ(write_file(&f, "a?b", 1, 3, 1), CE_FS_ENAME);
    EQ(write_file(&f, "", 1, 3, 1), CE_FS_EISDIR);
    EQ(write_file(&f, "/DTC/0000/zz/f.txt", 1, 3, 1), CE_FS_ENOENT);

    /* delete: a file frees its clusters, a directory must be empty, long names go whole */
    DO(r, ce_fs_unlink(&f, "/DTC/0000"));
    EQ(r, CE_FS_ENOTEMPTY);
    DO(r, ce_fs_unlink(&f, "/DTC/0000/00012_P0300/freeze.mlg"));
    EQ(r, 0);
    DO(r, ce_fs_unlink(&f, "/DTC/0000/00012_P0300/trigger.csv"));
    EQ(r, 0);
    DO(r, ce_fs_unlink(&f, "/DTC/0000/00012_P0300"));
    EQ(r, 0);
    DO(r, ce_fs_unlink(&f, "/DTC/0000"));
    EQ(r, 0);
    DO(r, ce_fs_unlink(&f, "/DTC"));
    EQ(r, 0);
    DO(r, ce_fs_unlink(&f, "/DTC"));
    EQ(r, CE_FS_ENOENT);
    DO(r, ce_fs_unlink(&f, "re_11.teethbin"));
    EQ(r, 0);
    EQ(read_file(&f, "re_11.teethbin", big2, 10, &got), CE_FS_ENOENT);
    CHECK(raw_entry(&f, "RE_11~1 TEE") == 0);
    EQ(read_file(&f, "re_11.teethxyz", big2, 10, &got), 0);  /* its neighbour is intact */
    /* a freed number is used again by the next long name */
    EQ(write_file(&f, "re_11.teethfoo", 10, 3, 10), 0);
    CHECK(raw_entry(&f, "RE_11~1 TEE") != 0);

    /* rewriting a file truncates it and gives its clusters back */
    n = f.nclus;
    EQ(write_file(&f, "big.bin", 60000, 3, 4096), 0);
    EQ(write_file(&f, "big.bin", 600, 3, 600), 0);
    EQ(read_file(&f, "big.bin", big2, sizeof(big2), &got), 0);
    EQ(got, 600);
    EQ(f.nclus, n);
    CHECK(memcmp(big, big2, 600) == 0);
    DO(r, ce_fs_unlink(&f, "big.bin"));
    EQ(r, 0);

    EQ(bad_contract, 0);
    DO(r, ce_fs_flush(&f));
    t_mix_u32(image_digest());
    t_mix_u32(n_wr);
}

/* the same run with and without a busy card leaves the same card */
static void test_busy_same(void)
{
    p_u32 d1, d2, w1;

    test_files(0);
    d1 = image_digest();
    w1 = n_wr;
    test_files(3);
    d2 = image_digest();
    EQ(d1, d2);
    EQ(w1, n_wr);                  /* and writes the same number of sectors: a busy card costs no extra */
    test_files(1);
    EQ(d1, image_digest());
    EQ(bad_contract, 0);
}

/* ---------------------------------------------------------------- full directories, damage, errors */

static void test_edges(void)
{
    static ce_fs f;
    static char names[4000];
    char path[32];
    int r, i, made = 0;
    p_u32 got;
    static ce_fs_file fl;

    /* the FAT16 root has 512 entries and cannot grow: long names take several */
    card_reset(20000u);
    memset(&f, 0, sizeof(f));
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 20000u, CE_FS_FMT_ANY, 0));
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    for (i = 0; i < 600; i++) {
        path[0] = 'f';
        path[1] = (char)('0' + i / 100);
        path[2] = (char)('0' + (i / 10) % 10);
        path[3] = (char)('0' + i % 10);
        path[4] = 0;
        memset(&fl, 0, sizeof(fl));
        DO(r, ce_fs_open(&f, &fl, path, CE_FS_WRITE));
        if (r)
            break;
        DO(r, ce_fs_close(&f, &fl));
        made++;
    }
    EQ(made, 512);
    EQ(r, CE_FS_EFULL);
    DO(r, ce_fs_unlink(&f, "f100"));
    EQ(r, 0);
    memset(&fl, 0, sizeof(fl));
    DO(r, ce_fs_open(&f, &fl, "again", CE_FS_WRITE));       /* a deleted slot is reused */
    EQ(r, 0);
    DO(r, ce_fs_close(&f, &fl));

    /* FAT32 with one sector per cluster: the root directory is a chain that grows */
    card_reset(70000u);
    memset(&f, 0, sizeof(f));
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 70000u, CE_FS_FMT_FAT32, "rusEFI logs"));
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(f.fat16, 0);
    EQ(f.spc, 1);
    for (i = 0; i < 60; i++) {
        p_strlcpy(path, "a_long_name_number_", sizeof(path));
        path[19] = (char)('0' + i / 10);
        path[20] = (char)('0' + i % 10);
        path[21] = 0;
        fill_big((unsigned)i);
        EQ(write_file(&f, path, 100u + (p_u32)i, (unsigned)i, 64u), 0);
    }
    for (i = 0; i < 60; i += 7) {
        path[19] = (char)('0' + i / 10);
        path[20] = (char)('0' + i % 10);
        fill_big((unsigned)i);
        EQ(read_file(&f, path, big2, sizeof(big2), &got), 0);
        EQ(got, 100 + i);
        CHECK(memcmp(big, big2, got) == 0);
    }
    list(&f, "/", names, sizeof(names));
    CHECK(strncmp(names, "a_long_name_number_00:100,a_long_name_number_01:101,", 52) == 0);
    EQ(bad_contract, 0);
    t_mix_u32(image_digest());

    /* a card that fails: the error comes back and the next operation works */
    writes_left = 2;
    EQ(write_file(&f, "will.fail", 5000, 3, 5000), CE_FS_EIO);
    writes_left = -1;
    reads_left = 0;
    EQ(read_file(&f, "a_long_name_number_20", big2, 10, &got), CE_FS_EIO);
    reads_left = -1;
    fill_big(20);
    EQ(read_file(&f, "a_long_name_number_20", big2, sizeof(big2), &got), 0);
    EQ(got, 120);

    /* a damaged FAT: a chain that loops, a chain that leaves the volume */
    card_reset(20000u);
    memset(&f, 0, sizeof(f));
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 20000u, CE_FS_FMT_ANY, 0));
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    fill_big(1);
    EQ(write_file(&f, "chain.bin", 30000, 1, 30000), 0);
    {
        unsigned char sec[512];
        p_u32 c1, c2;
        const unsigned char *e = raw_entry(&f, "CHAIN   BIN");
        CHECK(e != 0);
        c1 = ce_rd16le(e + 26);                             /* the first cluster */
        rd_sec(f.fat0 + c1 / 256u, sec);
        c2 = ce_rd16le(sec + (c1 % 256u) * 2u);             /* the second */
        ce_wr16le(sec + (c2 % 256u) * 2u, c1);              /* second -> first: a loop */
        wr_sec(f.fat0 + c2 / 256u, sec);
        ce_fs_unmount(&f);
        DO(r, ce_fs_mount(&f, rd, wr, 0));
        /* reading a looping chain ends with the file's size (no hang), freeing it is refused */
        EQ(read_file(&f, "chain.bin", big2, sizeof(big2), &got), 0);
        EQ(got, 30000);
        memset(&fl, 0, sizeof(fl));
        DO(r, ce_fs_open(&f, &fl, "chain.bin", CE_FS_READ));
        DO(r, ce_fs_seek(&f, &fl, 29999u));
        EQ(r, 0);
        DO(r, ce_fs_unlink(&f, "chain.bin"));
        EQ(r, CE_FS_EBAD);
        /* as FatFs' f_unlink the entry is removed first: the file is gone, its clusters leak */
        EQ(read_file(&f, "chain.bin", big2, sizeof(big2), &got), CE_FS_ENOENT);
        fill_big(1);
        EQ(write_file(&f, "chain.bin", 30000, 1, 30000), 0);
        e = raw_entry(&f, "CHAIN   BIN");
        CHECK(e != 0);
        c1 = ce_rd16le(e + 26);
        rd_sec(f.fat0 + c1 / 256u, sec);
        c2 = ce_rd16le(sec + (c1 % 256u) * 2u);
        ce_wr16le(sec + (c2 % 256u) * 2u, 0xFFF0u);         /* past the end of the volume */
        wr_sec(f.fat0 + c2 / 256u, sec);
        ce_fs_unmount(&f);
        DO(r, ce_fs_mount(&f, rd, wr, 0));
        EQ(read_file(&f, "chain.bin", big2, sizeof(big2), &got), CE_FS_EBAD);
    }
    EQ(bad_contract, 0);
}

/* FatFs' f_findfirst patterns, as the report file code uses them */
static void test_match(void)
{
    CHECK(ce_fs_match("00005_fail_FWerror.txt", "*FWerror*"));
    CHECK(ce_fs_match("00005_fail_FWERROR.txt", "*fwerror*"));
    CHECK(!ce_fs_match("00005_fail_HardFault.txt", "*FWerror*"));
    CHECK(ce_fs_match("last_fail_Watchdog.txt", "*Watchdog*"));
    CHECK(ce_fs_match("abc", "a?c"));
    CHECK(!ce_fs_match("abbc", "a?c"));
    CHECK(ce_fs_match("abbc", "a??c"));
    CHECK(ce_fs_match("abc", "*"));
    CHECK(ce_fs_match("", "*"));
    CHECK(ce_fs_match("re_10.mlg", "re_*.mlg"));
    CHECK(!ce_fs_match("re_10.mlx", "re_*.mlg"));
    CHECK(ce_fs_match("a.b.c", "*.c"));
    CHECK(ce_fs_match("abcabc", "*abc"));
    CHECK(!ce_fs_match("abcabd", "*abc"));
}

/* ---------------------------------------------------------------- the manager */

static int hw_start_calls, hw_start_busy, hw_present = 1, hw_attach, hw_detach, hw_leave_busy;
static int hw_leave_rc, hw_stop_calls;
static p_u32 hw_backup;

static int h_start(void *c)
{
    (void)c;
    hw_start_calls++;
    if (hw_start_busy > 0) {
        hw_start_busy--;
        return CE_FAT_BUSY;
    }
    return hw_present ? 0 : -1;
}
static void h_stop(void *c) { (void)c; hw_stop_calls++; }
static p_u32 h_secs(void *c) { (void)c; return card_secs; }
static void h_attach(void *c) { (void)c; hw_attach++; }
static void h_detach(void *c) { (void)c; hw_detach++; }
static int (*leave_cb)(void);
static int h_leave(void *c)
{
    (void)c;
    if (hw_leave_busy > 0) {
        hw_leave_busy--;
        return CE_FAT_BUSY;
    }
    if (leave_cb)
        return leave_cb();
    return hw_leave_rc;
}
static p_u32 h_bk_load(void *c) { (void)c; return hw_backup; }
static void h_bk_save(void *c, p_u32 v) { (void)c; hw_backup = v; }

static void sdm_setup(ce_sdm *s, const ce_sdm_cfg *cfg)
{
    ce_sdm_hw hw;

    memset(s, 0, sizeof(*s));
    memset(&hw, 0, sizeof(hw));
    hw.rd = rd;
    hw.wr = wr;
    hw.card_start = h_start;
    hw.card_stop = h_stop;
    hw.card_sectors = h_secs;
    hw.msd_attach = h_attach;
    hw.msd_detach = h_detach;
    hw.ecu_leave = h_leave;
    hw.backup_load = h_bk_load;
    hw.backup_save = h_bk_save;
    ce_sdm_init(s, &hw, cfg);
}

/* poll for a while: ms advance 1 per call; returns the clock */
static p_u32 clk;
static void spin(ce_sdm *s, int n, int usb, int ign)
{
    int i;

    for (i = 0; i < n; i++)
        ce_sdm_poll(s, clk++, usb, ign);
}

static void test_sdm(void)
{
    static ce_sdm s;
    static ce_dtc_past past;
    ce_sdm_cfg cfg;
    ce_sdm_out o;
    ce_fs *f;
    int r, i;
    static ce_fs_file fl;
    p_u32 got;
    static const char report_text[] = "reset reason: watchdog\r\nrusEFI v1\r\n";
    static char names[300];

    EQ(CE_SDMODE_FORMAT, 4);
    CHECK(strcmp(ce_sdm_mode_name(CE_SDMODE_ECU), "ECU/logging") == 0);
    CHECK(strcmp(ce_sdm_status_name(CE_SDST_NOT_INSERTED), "NOT_INSERTED") == 0);
    CHECK(strcmp(ce_sdm_status_name(99), "INVALID") == 0);

    /* a card that is formatted, with an old report and a past codes file; the manager boots:
       connect (busy first), mount, past codes, report file, wait a second, unmount, then
       the mode picked from the power state: ECU */
    card_reset(20000u);
    {
        static ce_fs f0;
        memset(&f0, 0, sizeof(f0));
        DO(r, ce_fs_mkfs(&f0, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "rusEFI logs"));
        DO(r, ce_fs_mount(&f0, rd, wr, 0));
        fill_big(0);
        EQ(write_file(&f0, "00004_fail_HardFault.txt", 40, 0, 40), 0);
        EQ(write_file(&f0, "last_fail_Watchdog.txt", 40, 0, 40), 0);
        EQ(write_file(&f0, "keep.txt", 40, 0, 40), 0);
        EQ(write_file(&f0, "past-codes.csv", 18, 0, 18), 0);
        memcpy(big, "300,12345\n101,\n", 15);
        EQ(write_file(&f0, "past-codes.csv", 15, 0, 15), 0);
    }
    ce_dtc_past_init(&past);
    ce_sdm_cfg_defaults(&cfg);
    EQ(cfg.enabled, 1);
    EQ(cfg.logger_mode, CE_SDLM_MLG);
    hw_start_busy = 3;
    hw_start_calls = 0;
    hw_backup = 0;
    sdm_setup(&s, &cfg);
    ce_sdm_set_past(&s, &past);
    ce_sdm_set_report(&s, "00007_fail_FWerror.txt", report_text);
    clk = 1000u;
    EQ(ce_sdm_request(&s, CE_SDMODE_PC), -2);               /* no card yet */
    CHECK(ce_sdm_booting(&s));
    spin(&s, 20, 0, 1);
    EQ(hw_start_calls, 4);
    EQ(s.status, CE_SDST_CONNECTING);
    CHECK(s.present);
    /* the storage manager restores from the card in the second after the first mount */
    for (i = 0; i < 400 && (r = ce_sdm_load(&s, CE_STORE_LTFT, big2, 10)) == CE_STO_NOT_AVAILABLE; i++)
        spin(&s, 1, 0, 1);
    CHECK(ce_sdm_booting(&s));
    EQ(r, CE_STO_NOT_FOUND);                                /* no ltft.bin on this card */
    spin(&s, 1200, 0, 1);
    CHECK(!ce_sdm_booting(&s));
    EQ(s.mode, CE_SDMODE_ECU);
    EQ(s.status, CE_SDST_MOUNTED);
    CHECK(s.has_report);                                    /* HardFault, Watchdog, FWerror files exist */
    EQ(past.count, 2);                                      /* "300,12345" and "101," were merged in */
    ce_sdm_outputs(&s, &o);
    EQ(o.sd_present, 1);
    EQ(o.sd_mode, CE_SDMODE_ECU);
    EQ(o.sd_error, 0);
    EQ(o.sd_status, CE_SDST_MOUNTED);
    EQ((hw_backup >> 24) & 0xFF, 0x5A);
    EQ((hw_backup >> 16) & 0xFF, 0);                        /* no unsafe power-off yet */
    {
        /* the crash report was written */
        ce_fs *g;
        EQ(ce_sdm_take(&s, CE_SDO_USER, &g), 0);
        EQ(read_file(g, "00007_fail_FWerror.txt", big2, sizeof(big2), &got), 0);
        EQ(got, strlen(report_text));
        CHECK(memcmp(big2, report_text, got) == 0);
        EQ(ce_sdm_take(&s, CE_SDO_LOG, &g), CE_FS_BUSY);    /* one client at a time */
        ce_sdm_give(&s, CE_SDO_USER);
        EQ(ce_sdm_take(&s, CE_SDO_LOG, &g), 0);
        ce_sdm_give(&s, CE_SDO_LOG);
    }

    /* a new past code is written to past-codes.csv, the history merged on top */
    CHECK(ce_dtc_past_add(&past, 301, 0));
    spin(&s, 50, 0, 1);
    EQ(ce_sdm_take(&s, CE_SDO_USER, &f), 0);
    EQ(read_file(f, "past-codes.csv", big2, sizeof(big2), &got), 0);
    ce_sdm_give(&s, CE_SDO_USER);
    big2[got] = 0;
    CHECK(strstr((char *)big2, "301,") != 0);
    CHECK(strstr((char *)big2, "300,12345") != 0);

    /* a card that fails while the history is saved: the close error is the writers' failure
       (sdLoggerFinalizationError), the work is kept and done once the card is back */
    CHECK(ce_dtc_past_add(&past, 302, 0));
    writes_left = 0;
    spin(&s, 20, 0, 1);
    writes_left = -1;
    EQ(s.failed, 1);
    ce_sdm_set_failed(&s, 0);
    spin(&s, 1500, 0, 1);
    EQ(ce_sdm_take(&s, CE_SDO_USER, &f), 0);
    EQ(read_file(f, "past-codes.csv", big2, sizeof(big2), &got), 0);
    ce_sdm_give(&s, CE_SDO_USER);
    big2[got] = 0;
    CHECK(strstr((char *)big2, "302,") != 0);

    /* delete reports from TunerStudio */
    EQ(ce_sdm_ts_command(&s, CE_TS_SD_DELETE_REPORTS), 1);
    spin(&s, 200, 0, 1);
    CHECK(!s.rm_reports);
    CHECK(!s.has_report);
    EQ(ce_sdm_take(&s, CE_SDO_USER, &f), 0);
    list(f, "", names, sizeof(names));
    ce_sdm_give(&s, CE_SDO_USER);
    CHECK(strstr(names, "keep.txt:") != 0);
    CHECK(strstr(names, "past-codes.csv:") != 0);
    CHECK(strstr(names, "fail") == 0);

    /* tune backup: ltft.bin is written and read back, others are not supported */
    fill_big(9);
    EQ(ce_sdm_store(&s, 99, big, 10), CE_STO_NOT_SUPPORTED);
    do { r = ce_sdm_store(&s, CE_STORE_LTFT, big, 1000); } while (r == CE_FS_BUSY);
    EQ(r, CE_STO_OK);
    EQ(s.owner, 0);
    memset(big2, 0, sizeof(big2));
    do { r = ce_sdm_load(&s, CE_STORE_LTFT, big2, 1000); } while (r == CE_FS_BUSY);
    EQ(r, CE_STO_OK);
    CHECK(memcmp(big, big2, 1000) == 0);
    do { r = ce_sdm_load(&s, CE_STORE_LUA_PAGE, big2, 1000); } while (r == CE_FS_BUSY);
    EQ(r, CE_STO_NOT_FOUND);
    do { r = ce_sdm_load(&s, CE_STORE_LTFT, big2, 2000); } while (r == CE_FS_BUSY);
    EQ(r, CE_STO_FAILED);                                   /* a short file */
    EQ(strcmp(ce_sdm_store_name(CE_STORE_SECOND_TABLES), "second_tables.bin"), 0);
    EQ(strcmp(ce_sdm_store_name(CE_STORE_LUA_PAGE), "lua_script.bin"), 0);
    /* another client holds the file system: the store waits (busy), it does not fail */
    EQ(ce_sdm_take(&s, CE_SDO_LOG, &f), 0);
    EQ(ce_sdm_store(&s, CE_STORE_LTFT, big, 10), CE_FS_BUSY);
    ce_sdm_give(&s, CE_SDO_LOG);
    do { r = ce_sdm_store(&s, CE_STORE_LTFT, big, 10); } while (r == CE_FS_BUSY);
    EQ(r, CE_STO_OK);

    /* the PC takes the card (USB in, ignition on): the writers are told, the card is
       unmounted, the mass storage attached; back to the ECU when the cable goes */
    hw_leave_busy = 2;
    spin(&s, 20, 1, 1);
    EQ(s.mode, CE_SDMODE_PC);
    EQ(s.status, CE_SDST_MSD);
    EQ(hw_attach, 1);
    EQ(ce_sdm_take(&s, CE_SDO_LOG, &f), CE_FS_ESTATE);
    EQ(ce_sdm_store(&s, CE_STORE_LTFT, big, 10), CE_STO_NOT_AVAILABLE);
    spin(&s, 20, 0, 1);
    EQ(s.mode, CE_SDMODE_ECU);
    EQ(hw_detach, 1);

    /* a request from TunerStudio wins over the power state until power off */
    EQ(ce_sdm_ts_command(&s, CE_TS_SD_UNMOUNT), 1);
    spin(&s, 20, 1, 1);
    EQ(s.mode, CE_SDMODE_UNMOUNT);
    EQ(ce_sdm_ts_command(&s, CE_TS_SD_MOUNT_PC), 1);
    spin(&s, 20, 0, 1);
    EQ(s.mode, CE_SDMODE_PC);
    EQ(ce_sdm_ts_command(&s, CE_TS_SD_MOUNT_ECU), 1);
    spin(&s, 20, 0, 0);
    EQ(s.mode, CE_SDMODE_ECU);
    EQ(ce_sdm_request(&s, CE_SDMODE_IDLE), 0);              /* back to automatic */
    spin(&s, 20, 0, 0);                                     /* no USB, no ignition: power is going */
    EQ(s.mode, CE_SDMODE_UNMOUNT);
    CHECK(ce_sdm_mode(&s) == CE_SDMODE_UNMOUNT);
    EQ(ce_sdm_ts_command(&s, 0x30), 0);
    spin(&s, 20, 0, 1);
    EQ(s.mode, CE_SDMODE_ECU);

    /* alwaysWriteSdCard keeps the card with the ECU while USB is connected */
    s.cfg.always_write = 1;
    spin(&s, 20, 1, 1);
    EQ(s.mode, CE_SDMODE_ECU);
    s.cfg.always_write = 0;

    /* format from TunerStudio: the card ends up empty, labelled, the mode stays Format */
    busy_every = 3;                                         /* a slow card: the format takes passes */
    EQ(ce_sdm_ts_command(&s, CE_TS_SD_FORMAT), 1);
    for (i = 0; i < 20 && !s.formatting; i++)
        spin(&s, 1, 0, 1);
    EQ(s.formatting, 1);                                    /* the format takes more than one pass */
    ce_sdm_outputs(&s, &o);
    EQ(o.sd_formating, 1);
    spin(&s, 300, 0, 1);
    busy_every = 0;
    EQ(s.mode, CE_SDMODE_FORMAT);
    EQ(s.formatting, 0);
    EQ(s.err, 0);
    EQ(ce_sdm_remove_reports(&s), 0);                       /* "SD card should be mounted to ECU" */
    ce_sdm_outputs(&s, &o);
    EQ(o.sd_formating, 0);
    EQ(o.sd_mode, CE_SDMODE_FORMAT);
    EQ(ce_sdm_request(&s, CE_SDMODE_ECU), 0);
    spin(&s, 50, 0, 1);
    EQ(s.mode, CE_SDMODE_ECU);
    EQ(ce_sdm_take(&s, CE_SDO_USER, &f), 0);
    list(f, "", names, sizeof(names));
    ce_sdm_give(&s, CE_SDO_USER);
    EQ(names[0], 0);                                        /* nothing survived the format */
    EQ(bad_contract, 0);

    /* the unmount waits for a writer, then forces it */
    EQ(ce_sdm_take(&s, CE_SDO_LOG, &f), 0);
    EQ(ce_sdm_request(&s, CE_SDMODE_UNMOUNT), 0);
    spin(&s, 500, 0, 1);
    EQ(s.mode, CE_SDMODE_ECU);                              /* still held */
    spin(&s, 800, 0, 1);
    EQ(s.mode, CE_SDMODE_UNMOUNT);
    EQ(s.owner, 0);

    /* a mount that fails: back to idle, the request forgotten, a second's wait */
    ce_fs_unmount(&s.fs);
    EQ(ce_sdm_request(&s, CE_SDMODE_ECU), 0);
    reads_left = 0;
    spin(&s, 5, 0, 1);
    reads_left = -1;
    EQ(s.mode, CE_SDMODE_IDLE);
    EQ(s.err, 1);
    EQ(s.status, CE_SDST_MOUNT_FAILED);
    EQ(s.target_req, 0);
    spin(&s, 1500, 0, 1);
    EQ(s.mode, CE_SDMODE_ECU);
    EQ(s.status, CE_SDST_MOUNTED);

    /* a writer that cannot close its file freezes the manager (a live file is never unmounted) */
    hw_leave_rc = -1;
    EQ(ce_sdm_request(&s, CE_SDMODE_UNMOUNT), 0);
    spin(&s, 5, 0, 1);
    EQ(s.frozen, 1);
    EQ(s.mode, CE_SDMODE_ECU);
    EQ(ce_sdm_take(&s, CE_SDO_LOG, &f), CE_FS_ESTATE);
    hw_leave_rc = 0;

    /* power off with the card mounted is counted in the battery-backed word */
    {
        static ce_sdm s2;
        p_u32 w = hw_backup;
        EQ((w >> 24) & 0xFF, 0x5A);
        sdm_setup(&s2, &cfg);
        spin(&s2, 2, 0, 1);
        EQ(ce_sdm_unsafe_count(&s2), 1);                    /* the last mode was ECU */
        EQ(ce_sdm_backup_word(&s2) >> 24, 0x5A);
    }
    (void)i;
    (void)fl;

    /* no card: the thread dies, the request is refused */
    hw_present = 0;
    hw_backup = 0;
    sdm_setup(&s, &cfg);
    spin(&s, 20, 0, 1);
    EQ(s.status, CE_SDST_NOT_INSERTED);
    EQ(s.present, 0);
    EQ(ce_sdm_request(&s, CE_SDMODE_PC), -2);
    CHECK(hw_stop_calls >= 1);
    hw_present = 1;
    cfg.enabled = 0;
    sdm_setup(&s, &cfg);
    spin(&s, 20, 0, 1);
    EQ(ce_sdm_request(&s, CE_SDMODE_PC), -1);               /* not enabled */
    EQ(s.status, CE_SDST_INIT);
    t_mix_u32(image_digest());
}

/* ---------------------------------------------------------------- the writers */

static void test_atoi(void)
{
    /* the libc atoi that incLogFileName calls: blanks, a sign, digits, the rest ignored;
       saturating where libc is undefined */
    EQ(ce_sdw_atoi("1234567"), 1234567);
    EQ(ce_sdw_atoi("  -1234567890"), -1234567890L);
    EQ(ce_sdw_atoi("  +1234567890"), 1234567890L);
    EQ(ce_sdw_atoi("  -1234567890 "), -1234567890L);
    EQ(ce_sdw_atoi(0), 0);
    EQ(ce_sdw_atoi(""), 0);
    EQ(ce_sdw_atoi("a123"), 0);
    EQ(ce_sdw_atoi("-a123"), 0);
    EQ(ce_sdw_atoi("- 123"), 0);
    EQ(ce_sdw_atoi("+"), 0);
    EQ(ce_sdw_atoi("     "), 0);
    EQ(ce_sdw_atoi("       123"), 123);                   /* any number of blanks */
    EQ(ce_sdw_atoi("      25"), 25);                      /* six blanks: 26 is the next file */
    EQ(ce_sdw_atoi("\t\n\v\f\r 7"), 7);
    EQ(ce_sdw_atoi("2147483647"), 2147483647L);
    EQ(ce_sdw_atoi("2147483648"), 2147483647L);           /* saturates */
    EQ(ce_sdw_atoi("99999999999999999"), 2147483647L);
    EQ(ce_sdw_atoi("-2147483648"), -2147483647L - 1L);
    EQ(ce_sdw_atoi("-2147483649"), -2147483647L - 1L);
    EQ(ce_sdw_atoi("+0"), 0);
    EQ(ce_sdw_atoi("-0"), 0);
    EQ(ce_sdw_atoi("123abc"), 123);
    EQ(ce_sdw_atoi("     42"), 42);
}

static void test_ext(void)
{
    /* test_sd_log_file_extension.cpp */
    CHECK(strcmp(ce_sdw_ext(CE_SDLM_TOOTH_BIN), ".teethbin") == 0);
    CHECK(strcmp(ce_sdw_ext(CE_SDLM_TOOTH_CSV), ".teeth") == 0);
    CHECK(strcmp(ce_sdw_ext(CE_SDLM_TOOTH_CSV), ce_sdw_ext(CE_SDLM_TOOTH_BIN)) != 0);
    CHECK(strcmp(ce_sdw_ext(CE_SDLM_MLG), ".mlg") == 0);
    CHECK(strcmp(ce_sdw_ext(CE_SDLM_DTC), ".mlg") == 0);
}

static void spin_until_ecu(ce_sdm *s)
{
    int i;

    for (i = 0; i < 4000 && (ce_sdm_booting(s) || !ce_sdm_ecu_ready(s)); i++)
        ce_sdm_poll(s, clk++, 0, 1);
}

/* the tooth logger's side, as a test source: three bursts of rows */
static int src_left, src_has;
static int src_has_data(void *c)
{
    (void)c;
    return src_has;
}
static int src_next(void *c, unsigned char *buf, unsigned cap, int first)
{
    (void)c;
    if (src_left <= 0) {
        src_has = 0;
        return 0;
    }
    if (first) {
        memcpy(buf, "Time[s], Phase\r\n", 16);
        return 16;
    }
    src_left--;
    memset(buf, (int)('A' + src_left), cap < 40u ? cap : 40u);
    return (int)(cap < 40u ? cap : 40u);
}

static void test_writers(void)
{
    static ce_sdm s;
    ce_sdm_cfg cfg;
    static ce_sdw_log lg;
    static ce_sdw_tooth tt;
    static ce_sdw_dtc dw;
    static ce_dtcm dm;
    static ce_cfg c;
    static ce_engine e;
    static char names[400];
    ce_sdw_src src;
    ce_fs *f;
    int r, i, k;
    p_u32 got;
    unsigned char hdr[8];

    test_atoi();
    test_ext();

    card_reset(20000u);
    {
        static ce_fs f0;
        memset(&f0, 0, sizeof(f0));
        DO(r, ce_fs_mkfs(&f0, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "rusEFI logs"));
    }
    ce_sdm_cfg_defaults(&cfg);
    sdm_setup(&s, &cfg);
    clk = 5000u;
    spin_until_ecu(&s);
    CHECK(ce_sdm_ecu_ready(&s));

    /* log numbering: the first file of an empty card is re_10 (the index file says 10), the
       next boot opens re_11, with a number that is not a number the file is read as 10 + 1 */
    memset(&lg, 0, sizeof(lg));
    do { r = ce_sdw_log_open(&s, &lg, CE_SDLM_MLG); } while (r == CE_FS_BUSY);
    EQ(r, 0);
    CHECK(strcmp(lg.name, "re_10.mlg") == 0);
    EQ(lg.index, 10);
    CHECK(!ce_sdw_log_full(&lg, 1000u));
    EQ(ce_sdw_log_write(&s, &lg, (const unsigned char *)"MLVLG", 5), 0);
    EQ(ce_sdw_log_sync(&s, &lg), 0);
    EQ(ce_sdw_log_close(&s, &lg), 0);
    EQ(s.owner, 0);
    EQ(ce_sdw_log_write(&s, &lg, (const unsigned char *)"x", 1), CE_FS_ESTATE);   /* closed */
    do { r = ce_sdw_log_open(&s, &lg, CE_SDLM_MLG); } while (r == CE_FS_BUSY);
    CHECK(strcmp(lg.name, "re_11.mlg") == 0);
    EQ(ce_sdw_log_close(&s, &lg), 0);
    ce_sdm_take(&s, CE_SDO_USER, &f);
    EQ(read_file(f, "index.txt", big2, 100, &got), 0);
    EQ(got, 2);
    CHECK(memcmp(big2, "11", 2) == 0);
    memcpy(big, "abc", 3);
    EQ(write_file(f, "index.txt", 3, 0, 3), 0);             /* rubbish: read as the error code, so 10, +1 */
    ce_sdm_give(&s, CE_SDO_USER);
    do { r = ce_sdw_log_open(&s, &lg, CE_SDLM_TOOTH_BIN); } while (r == CE_FS_BUSY);
    CHECK(strcmp(lg.name, "re_11.teethbin") == 0);
    EQ(ce_sdw_log_close(&s, &lg), 0);
    /* libc atoi: six blanks before the number are fine (a safe_atoi would refuse them) */
    ce_sdm_take(&s, CE_SDO_USER, &f);
    memcpy(big, "      25", 8);
    EQ(write_file(f, "index.txt", 8, 0, 8), 0);
    ce_sdm_give(&s, CE_SDO_USER);
    do { r = ce_sdw_log_open(&s, &lg, CE_SDLM_MLG); } while (r == CE_FS_BUSY);
    CHECK(strcmp(lg.name, "re_26.mlg") == 0);
    EQ(ce_sdw_log_close(&s, &lg), 0);
    ce_sdm_take(&s, CE_SDO_USER, &f);
    memcpy(big, "1500", 4);
    EQ(write_file(f, "index.txt", 4, 0, 4), 0);
    ce_sdm_give(&s, CE_SDO_USER);
    do { r = ce_sdw_log_open(&s, &lg, CE_SDLM_TOOTH_CSV); } while (r == CE_FS_BUSY);
    CHECK(strcmp(lg.name, "re_1501.teeth") == 0);
    {
        /* an MLG file takes 32 MB, then the next file */
        static ce_sdw_log lg2;
        memset(&lg2, 0, sizeof(lg2));
        lg2.mode = CE_SDLM_MLG;
        lg2.is_open = 1;
        lg2.file.mode = CE_FS_WRITE;
        lg2.file.size = CE_SDW_MAX_FILE - 100u;
        CHECK(!ce_sdw_log_full(&lg2, 100u));
        CHECK(ce_sdw_log_full(&lg2, 101u));
        lg2.mode = CE_SDLM_TOOTH_BIN;
        CHECK(!ce_sdw_log_full(&lg2, 101u));                /* only MLG files are cut */
    }
    EQ(ce_sdw_log_close(&s, &lg), 0);

    /* no card for the ECU: the writer says so */
    EQ(ce_sdm_request(&s, CE_SDMODE_UNMOUNT), 0);
    spin(&s, 20, 0, 1);
    EQ(ce_sdw_log_open(&s, &lg, CE_SDLM_MLG), CE_FS_ESTATE);
    EQ(ce_sdm_request(&s, CE_SDMODE_ECU), 0);
    spin_until_ecu(&s);

    /* tooth log: a file per burst, header first, then pieces; idle closes the file */
    memset(&tt, 0, sizeof(tt));
    src.ctx = 0;
    src.has_data = src_has_data;
    src.next = src_next;
    src_has = 0;
    EQ(ce_sdw_tooth_poll(&s, &tt, &src, CE_SDLM_TOOTH_CSV), 0);
    for (k = 0; k < 2; k++) {
        src_has = 1;
        src_left = 5;
        for (i = 0; i < 100; i++)
            r = ce_sdw_tooth_poll(&s, &tt, &src, CE_SDLM_TOOTH_CSV);
        EQ(r, 0);
    }
    ce_sdm_take(&s, CE_SDO_USER, &f);
    list(f, "", names, sizeof(names));
    CHECK(strstr(names, "re_1502.teeth:") != 0);
    CHECK(strstr(names, "re_1503.teeth:") != 0);
    EQ(read_file(f, "re_1503.teeth", big2, sizeof(big2), &got), 0);
    EQ(got, 16 + 5 * 40);
    CHECK(memcmp(big2, "Time[s], Phase\r\n", 16) == 0);
    EQ(big2[16], 'E');                                      /* the rows in the order given */
    EQ(big2[16 + 4 * 40], 'A');
    ce_sdm_give(&s, CE_SDO_USER);
    EQ(ce_sdw_tooth_stop(&s, &tt), 0);

    /* DTC freeze frame: directories, freeze.mlg (header and one record), trigger.csv */
    ce_cfg_defaults(&c);
    ce_engine_init(&e, &c);
    memset(&dw, 0, sizeof(dw));
    ce_dtcm_init(&dm, 3u);
    CHECK(ce_dtcm_start(&dm));
    dw.m = &dm;
    EQ(ce_dtcm_event(&dm, "TS", 300, P_U64_C(12345678), 64u), 0);
    EQ(dm.tooth_limit, 32);
    for (i = 0; i < 400; i++)
        r = ce_sdw_dtc_poll(&s, &dw, &e, &src, P_U64_C(12345678) + (p_u64)i * 1000u);
    EQ(dm.state, CE_DTCM_WAIT_BUFFER);                      /* freeze.mlg is written, waiting for the ring */
    ce_sdm_take(&s, CE_SDO_USER, &f);
    list(f, "/DTC/0003/00012_P0300", names, sizeof(names));
    ce_sdm_give(&s, CE_SDO_USER);
    {
        p_u32 want = (p_u32)(24 + 89 * ce_och_nfields) + (p_u32)(ce_mlg_rec_len() + 5);
        char exp[64];

        /* the freeze frame is the header and one record: the size has as many digits as it has (the record holds every channel) */
        sprintf(exp, "freeze.mlg:%lu,", (unsigned long)want);
        CHECK(want >= 1000u);
        CHECK(strcmp(names, exp) == 0);
    }
    ce_sdm_take(&s, CE_SDO_USER, &f);
    EQ(read_file(f, "/DTC/0003/00012_P0300/freeze.mlg", big2, sizeof(big2), &got), 0);
    ce_sdm_give(&s, CE_SDO_USER);
    memcpy(hdr, big2, 8);
    CHECK(memcmp(hdr, "MLVLG\0\0\2", 8) == 0);
    EQ(p_load_u32be(big2 + 16), 24 + 89 * ce_och_nfields);  /* the data starts after the field list */
    {
        /* the record, written in pieces, is the one ce_mlg_record makes of the engine */
        static unsigned char och[CE_OCH_SIZE], rec[CE_OCH_SIZE + 8];
        const unsigned char *got_rec = big2 + 24 + 89 * ce_och_nfields;

        ce_engine_och(&e, och);
        r = ce_mlg_record(rec, och, 0u, (p_u32)ce_rd16be(got_rec + 2) * 10u);
        EQ(got, 24 + 89 * ce_och_nfields + r);
        CHECK(memcmp(got_rec, rec, (size_t)r) == 0);
    }
    t_mix(big2, 24 + 89 * 3);
    /* the ring filled: trigger.csv */
    src_has = 1;
    src_left = 3;
    EQ(ce_dtcm_buffer_filled(&dm, P_U64_C(12400000)), 0);
    for (i = 0; i < 400; i++)
        r = ce_sdw_dtc_poll(&s, &dw, &e, &src, P_U64_C(12400000) + (p_u64)i * 1000u);
    EQ(r, 0);
    EQ(dm.state, CE_DTCM_IDLE);
    EQ(dm.pending, 0);
    ce_sdm_take(&s, CE_SDO_USER, &f);
    EQ(read_file(f, "/DTC/0003/00012_P0300/trigger.csv", big2, sizeof(big2), &got), 0);
    ce_sdm_give(&s, CE_SDO_USER);
    big2[got] = 0;
    CHECK(strncmp((char *)big2, "# this is event logger file created because of reason TS\r\n# event happened at 12.345678 S uptime\r\nTime[s], Phase\r\n", 114) == 0);
    EQ(got, 114 + 3 * 40);
    /* a timeout: the ring never fills, the event is over */
    EQ(ce_dtcm_event(&dm, "later", 0x8001, P_U64_C(20000000), 64u), 0);
    busy_every = 2;                                         /* a slow card, and an engine that goes on */
    for (i = 0; i < 4000; i++) {
        e.rpm = (p_u32)(i % 8000);
        e.ms = (p_u32)i;
        r = ce_sdw_dtc_poll(&s, &dw, &e, &src, P_U64_C(20000000) + (p_u64)i * 1000u);
    }
    busy_every = 0;
    EQ(dm.pending, 0);
    EQ(dm.state, CE_DTCM_IDLE);
    ce_sdm_take(&s, CE_SDO_USER, &f);
    list(f, "/DTC/0003", names, sizeof(names));
    ce_sdm_give(&s, CE_SDO_USER);
    CHECK(strstr(names, "00012_P0300/") != 0);
    ce_sdm_take(&s, CE_SDO_USER, &f);
    EQ(read_file(f, strstr(names, "00020_C0001/") != 0 ? "/DTC/0003/00020_C0001/freeze.mlg"
                                                       : "/DTC/0003/00020_C32769/freeze.mlg",
                 big2, sizeof(big2), &got), 0);
    ce_sdm_give(&s, CE_SDO_USER);
    EQ(got, 24 + 89 * ce_och_nfields + ce_mlg_rec_len() + 5);
    {
        unsigned sum = 0;

        for (k = 0; k < ce_mlg_rec_len(); k++)              /* whole, and its sum is of what was written */
            sum += big2[24 + 89 * ce_och_nfields + 4 + k];
        EQ(big2[got - 1u], sum & 0xFFu);
    }
    CHECK(strstr(names, "00020_C0001/") != 0 || strstr(names, "00020_C32769/") != 0);
    EQ(bad_contract, 0);
    t_mix_u32(image_digest());
}

/* ---------------------------------------------------------------- wideband update from the card */

static int wb_frames, wb_ack_every;
static p_u32 wb_ids[8];
static int wb_dlcs[8];
static unsigned char wb_first_data[8];

/* a wideband that acks every frame (or none when wb_ack_every is 0) */
static void wb_run(ce_sdm *s, ce_wbsd *w, int budget)
{
    ce_can_frame wb_ack;
    int i;

    memset(&wb_ack, 0, sizeof(wb_ack));
    wb_ack.id = CE_WBC_ID_ACK;
    wb_ack.ext = 1;

    for (i = 0; i < budget; i++) {
        ce_sdm_poll(s, clk, 0, 1);
        (void)ce_wbsd_poll(s, w, clk);
        if (w->tx_ready) {
            if (wb_frames < 8) {
                wb_ids[wb_frames] = w->tx.id;
                wb_dlcs[wb_frames] = w->tx.len;
                if (wb_frames == 3)
                    memcpy(wb_first_data, w->tx.d, 8);
            }
            wb_frames++;
            w->tx_ready = 0;
            if (wb_ack_every)
                ce_wbsd_rx(w, &wb_ack, clk);
        }
        clk++;
        if (w->st == 0 && i > 5)
            break;
    }
}

static void test_wbsd(void)
{
    static ce_sdm s;
    static ce_wbsd w;
    ce_sdm_cfg cfg;
    ce_fs *f;
    int r;
    p_u32 i;

    card_reset(20000u);
    {
        static ce_fs f0;
        memset(&f0, 0, sizeof(f0));
        DO(r, ce_fs_mkfs(&f0, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "rusEFI logs"));
        DO(r, ce_fs_mount(&f0, rd, wr, 0));
        DO(r, ce_fs_mkdir(&f0, "fw"));
        DO(r, ce_fs_mkdir(&f0, "fw/wbo"));
        /* a 6 KB bootloader of 0xAA, then 40 bytes of firmware */
        for (i = 0; i < 6144u; i++)
            big[i] = 0xAA;
        for (i = 0; i < 40u; i++)
            big[6144u + i] = (unsigned char)(i + 1u);
        EQ(write_file(&f0, "fw/wbo/wideband_image_with_bl.bin", 6144u + 40u, 0, 500), 0);
    }
    ce_sdm_cfg_defaults(&cfg);
    sdm_setup(&s, &cfg);
    spin_until_ecu(&s);
    memset(&w, 0, sizeof(w));
    wb_frames = 0;
    wb_ack_every = 1;
    ce_wbsd_start(&w, 2);
    wb_run(&s, &w, 4000);
    EQ(w.status, CE_WBC_DONE);
    /* enter (addressed, one data byte), enter, erase, 5 data frames of 8 bytes, reboot */
    EQ(wb_frames, 2 + 1 + 5 + 1);
    EQ(wb_ids[0], 0x0EF00000UL);
    EQ(wb_dlcs[0], 1);
    EQ(wb_ids[1], 0x0EF00000UL);
    EQ(wb_dlcs[1], 0);
    EQ(wb_ids[2], 0x0EF15A5AUL);
    EQ(wb_ids[3], 0x0EF20000UL);
    EQ(wb_dlcs[3], 8);
    EQ(wb_first_data[0], 1);
    EQ(wb_first_data[7], 8);
    EQ(wb_ids[4], 0x0EF20008UL);
    EQ(w.wb.off, 40);
    EQ(s.owner, 0);
    EQ(w.file.mode, 0);

    /* a wideband that does not answer: failed after a second */
    wb_frames = 0;
    wb_ack_every = 0;
    memset(&w, 0, sizeof(w));
    ce_wbsd_start(&w, 0xFF);
    wb_run(&s, &w, 4000);
    EQ(w.status, CE_WBC_FAILED);
    EQ(wb_frames, 1);
    EQ(wb_dlcs[0], 0);                                      /* broadcast: no index byte */
    EQ(w.st, 0);
    EQ(w.file.mode, 0);

    /* no file: nothing happens, the status stays idle */
    ce_sdm_take(&s, CE_SDO_USER, &f);
    DO(r, ce_fs_unlink(f, "fw/wbo/wideband_image_with_bl.bin"));
    ce_sdm_give(&s, CE_SDO_USER);
    memset(&w, 0, sizeof(w));
    wb_frames = 0;
    ce_wbsd_start(&w, 0xFF);
    wb_run(&s, &w, 100);
    EQ(w.status, CE_WBC_IDLE);
    EQ(wb_frames, 0);
    EQ(bad_contract, 0);
}


/* ---------------------------------------------------------------- review fixes */

static int src_bytes;
static ce_sdm *cb_s;
static ce_sdw_log *cb_lg;
static ce_sdw_tooth *cb_tt;
static int cb_calls, cb_err;
/* the ecu_leave hook of a real board: close the writers' files */
static int cb_close(void)
{
    int r1, r2;

    cb_calls++;
    r1 = ce_sdw_log_close(cb_s, cb_lg);
    r2 = ce_sdw_tooth_stop(cb_s, cb_tt);    /* both every pass: each may hold the file system */
    if (r1 == CE_FS_BUSY || r2 == CE_FS_BUSY)
        return CE_FAT_BUSY;
    if (r1 < 0 || r2 < 0)
        cb_err++;
    return 0;
}

static int src2_next(void *c, unsigned char *buf, unsigned cap, int first)
{
    int n = src_next(c, buf, cap, first);

    if (n > 0)
        src_bytes += n;
    return n;
}

/* the files must reach the card when the card is left: how 0 ignition off, 1 USB in, 2 format */
static void leave_case(int how, int every)
{
    static ce_sdm s;
    static ce_sdw_log lg;
    static ce_sdw_tooth tt;
    static ce_fs f2;
    ce_sdm_cfg cfg;
    ce_sdw_src src;
    ce_fs_info info;
    char tname[40];
    int r, i, usb = 0, ign = 1;

    card_reset(20000u);
    memset(&f2, 0, sizeof(f2));
    DO(r, ce_fs_mkfs(&f2, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "rusEFI logs"));
    ce_sdm_cfg_defaults(&cfg);
    sdm_setup(&s, &cfg);
    clk = 5000u;
    hw_leave_busy = 0;
    hw_leave_rc = 0;
    spin_until_ecu(&s);
    memset(&lg, 0, sizeof(lg));
    memset(&tt, 0, sizeof(tt));
    cb_s = &s;
    cb_lg = &lg;
    cb_tt = &tt;
    cb_calls = cb_err = 0;
    leave_cb = cb_close;

    DO(r, ce_sdw_log_open(&s, &lg, CE_SDLM_MLG));
    EQ(r, 0);
    fill_big(5);
    DO(r, ce_sdw_log_write(&s, &lg, big, 2500));
    EQ(r, 0);
    /* a tooth file too, with data that is not on the card yet */
    memset(&src, 0, sizeof(src));
    src.has_data = src_has_data;
    src.next = src2_next;
    src_has = 1;
    src_left = 6;
    src_bytes = 0;
    for (i = 0; i < 4; i++)
        EQ(ce_sdw_tooth_poll(&s, &tt, &src, CE_SDLM_TOOTH_CSV), 1);
    CHECK(tt.log.is_open);
    strcpy(tname, tt.log.name);
    CHECK(src_bytes > 0);

    busy_every = every;
    if (how == 0) {
        ign = 0;
    } else if (how == 1) {
        usb = 1;
    } else {
        EQ(ce_sdm_request(&s, CE_SDMODE_FORMAT), 0);
    }
    spin(&s, 600, usb, ign);
    busy_every = 0;
    req_act = 0;
    CHECK(cb_calls > 0);
    EQ(cb_err, 0);
    EQ(lg.is_open, 0);
    EQ(tt.log.is_open, 0);
    EQ(s.owner, 0);
    EQ(s.failed, 0);
    if (how == 2) {
        EQ(s.mode, CE_SDMODE_FORMAT);
    } else {
        EQ(s.mode, how == 0 ? CE_SDMODE_UNMOUNT : CE_SDMODE_PC);
        /* the card as the PC sees it: the files have what the writers put in them */
        memset(&f2, 0, sizeof(f2));
        DO(r, ce_fs_mount(&f2, rd, wr, 0));
        EQ(r, 0);
        DO(r, ce_fs_stat(&f2, "re_10.mlg", &info));
        EQ(r, 0);
        EQ(info.size, 2500);
        DO(r, ce_fs_stat(&f2, tname, &info));
        EQ(r, 0);
        EQ((int)info.size, src_bytes);
    }
    leave_cb = 0;
}


/* a log file that is being opened (index file steps) when the card is left: how 0 ignition
   off, 1 USB in, 2 format. m calls of log_open leave it busy at some step. */
static int open_steps_seen;
static void leave_open_case(int how, int every, int m)
{
    static ce_sdm s;
    static ce_sdw_log lg;
    static ce_sdw_tooth tt;
    static ce_fs f2;
    ce_sdm_cfg cfg;
    int r, i, usb = 0, ign = 1;

    card_reset(20000u);
    memset(&f2, 0, sizeof(f2));
    DO(r, ce_fs_mkfs(&f2, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "rusEFI logs"));
    ce_sdm_cfg_defaults(&cfg);
    sdm_setup(&s, &cfg);
    clk = 5000u;
    hw_leave_busy = 0;
    hw_leave_rc = 0;
    spin_until_ecu(&s);
    memset(&lg, 0, sizeof(lg));
    memset(&tt, 0, sizeof(tt));
    cb_s = &s;
    cb_lg = &lg;
    cb_tt = &tt;
    cb_calls = cb_err = 0;
    leave_cb = cb_close;

    busy_every = every;
    r = 0;
    for (i = 0; i < m && (i == 0 || r == CE_FS_BUSY); i++)
        r = ce_sdw_log_open(&s, &lg, CE_SDLM_MLG);
    if (r == CE_FS_BUSY && lg.st > 0 && lg.st < 10)
        open_steps_seen |= 1 << lg.st;
    if (how == 0)
        ign = 0;
    else if (how == 1)
        usb = 1;
    else
        EQ(ce_sdm_request(&s, CE_SDMODE_FORMAT), 0);
    spin(&s, 800, usb, ign);
    busy_every = 0;
    req_act = 0;
    CHECK(cb_calls > 0);
    EQ(cb_err, 0);
    EQ(lg.is_open, 0);
    EQ(lg.st, 0);
    EQ(s.owner, 0);
    EQ(s.failed, 0);
    /* back to ECU mode: a new log opens and takes data */
    if (how == 2)
        EQ(ce_sdm_request(&s, CE_SDMODE_ECU), 0);
    for (i = 0; i < 4000 && !ce_sdm_ecu_ready(&s); i++)
        ce_sdm_poll(&s, clk++, 0, 1);
    CHECK(ce_sdm_ecu_ready(&s));
    DO(r, ce_sdw_log_open(&s, &lg, CE_SDLM_MLG));
    EQ(r, 0);
    CHECK(lg.is_open);
    fill_big(5);
    DO(r, ce_sdw_log_write(&s, &lg, big, 700));
    EQ(r, 0);
    DO(r, ce_sdw_log_close(&s, &lg));
    EQ(r, 0);
    EQ(s.owner, 0);
    leave_cb = 0;
}

/* a writer that never gives the file system back does not hold the unmount for ever */
static void leave_stuck(void)
{
    static ce_sdm s;
    static ce_sdw_log lg;
    static ce_sdw_tooth tt;
    static ce_fs f2;
    ce_sdm_cfg cfg;
    ce_fs *f;
    int r;

    card_reset(20000u);
    memset(&f2, 0, sizeof(f2));
    DO(r, ce_fs_mkfs(&f2, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "rusEFI logs"));
    ce_sdm_cfg_defaults(&cfg);
    sdm_setup(&s, &cfg);
    clk = 5000u;
    hw_leave_busy = 0;
    hw_leave_rc = 0;
    spin_until_ecu(&s);
    memset(&lg, 0, sizeof(lg));
    memset(&tt, 0, sizeof(tt));
    cb_s = &s;
    cb_lg = &lg;
    cb_tt = &tt;
    cb_calls = cb_err = 0;
    leave_cb = cb_close;
    DO(r, ce_sdw_log_open(&s, &lg, CE_SDLM_MLG));
    EQ(r, 0);
    EQ(ce_sdm_take(&s, CE_SDO_USER, &f), 0);   /* and never gives it back */
    spin(&s, 500, 0, 0);
    EQ(s.sw, 1);                                /* still waiting for the writers */
    CHECK(!s.failed);
    spin(&s, 700, 0, 0);
    EQ(s.sw, 0);                                /* after CE_SDM_FREE_MS: a failed finalization */
    EQ(s.failed, 1);
    EQ(s.frozen, 1);
    EQ(s.mode, CE_SDMODE_ECU);
    leave_cb = 0;
}

/* a file handle does not outlive its mount */
static void test_stale(void)
{
    static ce_fs f;
    static ce_fs_file fl, fr;
    p_u32 w0, got;
    int r;
    unsigned char b[16];

    card_reset(20000u);
    memset(&f, 0, sizeof(f));
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "x"));
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(r, 0);
    fill_big(3);
    memset(&fl, 0, sizeof(fl));
    memset(&fr, 0, sizeof(fr));
    EQ(write_file(&f, "r.bin", 100, 1, 100), 0);
    DO(r, ce_fs_open(&f, &fl, "w.bin", CE_FS_WRITE));
    EQ(r, 0);
    DO(r, ce_fs_write(&f, &fl, big, 1500));
    EQ(r, 0);
    DO(r, ce_fs_open(&f, &fr, "r.bin", CE_FS_READ));
    EQ(r, 0);
    ce_fs_unmount(&f);
    w0 = n_wr;
    DO(r, ce_fs_write(&f, &fl, big, 10));
    EQ(r, CE_FS_ESTATE);
    DO(r, ce_fs_sync(&f, &fl));
    EQ(r, CE_FS_ESTATE);
    DO(r, ce_fs_read(&f, &fr, b, 16, &got));
    EQ(r, CE_FS_ESTATE);
    DO(r, ce_fs_seek(&f, &fr, 4));
    EQ(r, CE_FS_ESTATE);
    DO(r, ce_fs_close(&f, &fl));
    EQ(r, CE_FS_ESTATE);
    EQ(fl.mode, 0);                                         /* the handle is dropped */
    DO(r, ce_fs_close(&f, &fr));
    EQ(r, CE_FS_ESTATE);
    EQ(fr.mode, 0);
    EQ(n_wr, w0);                                           /* nothing reached the card */
    /* a new mount does not revive an old handle either */
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(r, 0);
    DO(r, ce_fs_open(&f, &fl, "w2.bin", CE_FS_WRITE));
    EQ(r, 0);
    DO(r, ce_fs_write(&f, &fl, big, 10));
    EQ(r, 0);
    ce_fs_unmount(&f);
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    EQ(r, 0);
    w0 = n_wr;
    DO(r, ce_fs_close(&f, &fl));
    EQ(r, CE_FS_ESTATE);
    EQ(n_wr, w0);
}

/* set / clear attribute bits of the directory entry with this 8.3 name (a raw edit) */
static void set_attr_of(const char *sfn11, unsigned char mask, int set)
{
    int i, e;

    for (i = 0; i < nslot; i++)
        for (e = 0; e < 512; e += 32)
            if (memcmp(slot[i].d + e, sfn11, 11) == 0) {
                if (set)
                    slot[i].d[e + 11] = (unsigned char)(slot[i].d[e + 11] | mask);
                else
                    slot[i].d[e + 11] = (unsigned char)(slot[i].d[e + 11] & ~mask);
            }
}

/* read-only entries are refused, and the entry goes before the chain */
static void test_unlink_order(void)
{
    static ce_fs f;
    static ce_fs_info info;
    int r, n, whole = 0;
    p_u32 got;

    card_reset(20000u);
    memset(&f, 0, sizeof(f));
    DO(r, ce_fs_mkfs(&f, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "x"));
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    fill_big(2);
    EQ(write_file(&f, "ro.txt", 700, 2, 700), 0);
    ce_fs_unmount(&f);
    set_attr_of("RO      TXT", 0x01, 1);
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    DO(r, ce_fs_unlink(&f, "ro.txt"));
    EQ(r, CE_FS_EISDIR);                                    /* FR_DENIED */
    ce_fs_unmount(&f);
    set_attr_of("RO      TXT", 0x01, 0);
    DO(r, ce_fs_mount(&f, rd, wr, 0));
    DO(r, ce_fs_unlink(&f, "ro.txt"));
    EQ(r, 0);

    /* power cut after n sector writes of the delete: a file that is still listed has all
       its data (a chain freed under a live entry could be handed to another file) */
    for (n = 0; n < 8; n++) {
        card_reset(20000u);
        memset(&f, 0, sizeof(f));
        DO(r, ce_fs_mkfs(&f, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "x"));
        DO(r, ce_fs_mount(&f, rd, wr, 0));
        fill_big(4);
        EQ(write_file(&f, "big.bin", 20000, 4, 20000), 0);
        DO(r, ce_fs_flush(&f));
        writes_left = n;
        DO(r, ce_fs_unlink(&f, "big.bin"));
        writes_left = -1;
        ce_fs_unmount(&f);
        memset(&f, 0, sizeof(f));
        DO(r, ce_fs_mount(&f, rd, wr, 0));
        EQ(r, 0);
        DO(r, ce_fs_stat(&f, "big.bin", &info));
        if (r == 0) {
            EQ(read_file(&f, "big.bin", big2, sizeof(big2), &got), 0);
            EQ(got, 20000);
            whole++;
        } else {
            EQ(r, CE_FS_ENOENT);
        }
    }
    CHECK(whole > 0);                                       /* the early cuts leave it whole */
    CHECK(whole < 8);
}

/* the window after the first mount: only the tune backup and the DTC writer */
static void test_boot_window(void)
{
    static ce_sdm s;
    static ce_sdw_log lg;
    static ce_fs f0;
    ce_sdm_cfg cfg;
    ce_fs *f;
    int r, i;

    card_reset(20000u);
    memset(&f0, 0, sizeof(f0));
    DO(r, ce_fs_mkfs(&f0, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "rusEFI logs"));
    ce_sdm_cfg_defaults(&cfg);
    sdm_setup(&s, &cfg);
    clk = 5000u;
    leave_cb = 0;
    for (i = 0; i < 4000 && s.ph != 5; i++)
        ce_sdm_poll(&s, clk++, 0, 1);
    EQ(s.ph, 5);                                            /* the second after the mount */
    CHECK(ce_sdm_ecu_ready(&s));
    memset(&lg, 0, sizeof(lg));
    EQ(ce_sdw_log_open(&s, &lg, CE_SDLM_MLG), CE_FS_ESTATE);
    EQ(lg.is_open, 0);
    EQ(ce_sdm_take(&s, CE_SDO_WBO, &f), CE_FS_ESTATE);
    EQ(ce_sdm_take(&s, CE_SDO_USER, &f), CE_FS_ESTATE);
    /* the restore of the tune backup works */
    fill_big(6);
    do { r = ce_sdm_store(&s, CE_STORE_LTFT, big, 600); } while (r == CE_FS_BUSY);
    EQ(r, CE_STO_OK);
    do { r = ce_sdm_load(&s, CE_STORE_LTFT, big2, 600); } while (r == CE_FS_BUSY);
    EQ(r, CE_STO_OK);
    CHECK(memcmp(big, big2, 600) == 0);
    EQ(ce_sdm_take(&s, CE_SDO_DTC, &f), 0);                 /* the DTC writer too */
    /* an owner with an operation going finishes it while the unmount waits; others are out */
    for (i = 0; i < 4000 && s.ph != 6; i++)
        ce_sdm_poll(&s, clk++, 0, 1);
    EQ(s.ph, 6);
    EQ(ce_sdm_ecu_ready(&s), 0);
    EQ(ce_sdm_take(&s, CE_SDO_LOG, &f), CE_FS_ESTATE);
    EQ(ce_sdm_take(&s, CE_SDO_STORE, &f), CE_FS_ESTATE);
    EQ(ce_sdm_take(&s, CE_SDO_DTC, &f), 0);                 /* the owner may go on */
    ce_sdm_poll(&s, clk++, 0, 1);
    EQ(s.ph, 6);                                            /* still waiting for it */
    ce_sdm_give(&s, CE_SDO_DTC);
    for (i = 0; i < 20 && s.ph != 7; i++)
        ce_sdm_poll(&s, clk++, 0, 1);
    EQ(s.ph, 7);
    EQ(ce_sdm_take(&s, CE_SDO_DTC, &f), CE_FS_ESTATE);      /* unmounted: no writer gets it */
    spin_until_ecu(&s);
    EQ(ce_sdm_take(&s, CE_SDO_LOG, &f), 0);
    ce_sdm_give(&s, CE_SDO_LOG);
}

/* a delete that fails leaves the report flag set (errorHandlerCheckReportFiles again) */
static void test_report_recheck(void)
{
    static ce_sdm s;
    static ce_fs f0;
    static ce_fs_info info;
    ce_sdm_cfg cfg;
    ce_fs *f;
    int r, i, e;

    card_reset(20000u);
    memset(&f0, 0, sizeof(f0));
    DO(r, ce_fs_mkfs(&f0, rd, wr, 0, 20000u, CE_FS_FMT_ANY, "rusEFI logs"));
    DO(r, ce_fs_mount(&f0, rd, wr, 0));
    fill_big(1);
    EQ(write_file(&f0, "a_HardFault.txt", 10, 1, 10), 0);
    EQ(write_file(&f0, "b_Watchdog.txt", 10, 1, 10), 0);
    ce_fs_unmount(&f0);
    /* make the first one read-only: its short entry (the long name's entries are 0x0F) */
    for (i = 0; i < nslot; i++)
        for (e = 0; e < 512; e += 32)
            if (memcmp(slot[i].d + e, "A_HARD", 6) == 0 && slot[i].d[e + 11] != 0x0F)
                slot[i].d[e + 11] = (unsigned char)(slot[i].d[e + 11] | 1u);
    ce_sdm_cfg_defaults(&cfg);
    sdm_setup(&s, &cfg);
    leave_cb = 0;
    clk = 5000u;
    spin(&s, 1200, 0, 1);
    CHECK(s.has_report);
    EQ(ce_sdm_ts_command(&s, CE_TS_SD_DELETE_REPORTS), 1);
    spin(&s, 400, 0, 1);
    CHECK(!s.rm_reports);
    CHECK(s.has_report);                                    /* the read-only one is still there */
    EQ(ce_sdm_take(&s, CE_SDO_USER, &f), 0);
    DO(r, ce_fs_stat(f, "b_Watchdog.txt", &info));
    EQ(r, CE_FS_ENOENT);
    DO(r, ce_fs_stat(f, "a_HardFault.txt", &info));
    EQ(r, 0);
    ce_sdm_give(&s, CE_SDO_USER);
}

static void test_review_fixes(void)
{
    int k;

    for (k = 0; k < 3; k++) {
        leave_case(k, 0);
        leave_case(k, 3);
        leave_case(k, 2);
    }
    open_steps_seen = 0;
    for (k = 0; k < 3; k++) {
        int m, e;
        for (e = 1; e <= 4; e++)
            for (m = 1; m <= 14; m++)
                leave_open_case(k, e, m);
    }
    /* the card answers busy only where a sector moves: of the open's steps those are 1 (index
       file lookup) and 7 (closing it, the write-out); the others run to the end within a call */
    EQ(open_steps_seen & 0x82, 0x82);
    leave_stuck();
    test_stale();
    test_unlink_order();
    test_boot_window();
    test_report_recheck();
}

/* the manager's settings are the tune's: isSdCardEnabled, alwaysWriteSdCard and sdLoggerMode (area log) reach s->cfg through
   ce_sdm_configure, the channels reach the output block through ce_engine.sd */
static void test_tune_fields(void)
{
    static ce_cfg c;
    static ce_sdm s;
    static ce_engine e;
    static ce_sdm_out o;
    unsigned char b[CE_OCH_SIZE];
    int i;

    ce_cfg_defaults(&c);
    memset(&s, 0, sizeof(s));
    ce_sdm_configure(&s, &c);
    EQ(s.cfg.enabled, 1);                   /* the factory tune: the card is on (rusEFI's default is off, the boards set it) */
    EQ(s.cfg.always_write, 0);
    EQ(s.cfg.logger_mode, CE_SDLM_MLG);
    CE_SETB(&c, alwaysWriteSdCard, 1);
    CE_SETB(&c, isSdCardEnabled, 0);
    ce_test_setf(&c, "sdLoggerMode", (float)CE_SDLM_TOOTH_CSV);
    ce_sdm_configure(&s, &c);
    EQ(s.cfg.enabled, 0);
    EQ(s.cfg.always_write, 1);
    EQ(s.cfg.logger_mode, CE_SDLM_TOOTH_CSV);
    EQ(ce_field_restart(ce_tune_find("isSdCardEnabled")), 1);

    ce_cfg_defaults(&c);
    ce_engine_init(&e, &c);
    memset(b, 0xA5, sizeof(b));
    ce_engine_och(&e, b);
    for (i = 480; i < 485; i++)
        EQ(b[i], 0);                        /* no manager: zero */
    memset(&o, 0, sizeof(o));
    o.sd_present = 1;
    o.sd_error = 7;
    o.sd_mode = CE_SDMODE_ECU;
    o.sd_active_wr = 1;
    o.sd_status = CE_SDST_MOUNTED;
    e.sd = &o;
    e.sd_wb_status = CE_WBC_BUSY;
    ce_engine_och(&e, b);
    EQ(b[480], 7);
    EQ(b[481], CE_SDMODE_ECU);
    EQ(b[482], CE_SD_FL_PRESENT | CE_SD_FL_ACTIVE_WR);
    EQ(b[483], CE_WBC_BUSY);
    EQ(b[484], CE_SDST_MOUNTED);
    o.sd_active_wr = 0;
    o.sd_mode = CE_SDMODE_PC;                               /* rusEFI's sd_msd */
    ce_engine_och(&e, b);
    EQ(b[482], CE_SD_FL_PRESENT | CE_SD_FL_MSD);
}

/* rusEFI's sdModeSelector, every branch in its order */
static void test_select(void)
{
    EQ(ce_sdm_select(CE_SDMODE_ECU, 1, 1, 0, 1), CE_SDMODE_ECU);    /* a request wins over all */
    EQ(ce_sdm_select(CE_SDMODE_PC, 0, 0, 1, 1), CE_SDMODE_PC);
    EQ(ce_sdm_select(-1, 0, 0, 1, 1), CE_SDMODE_UNMOUNT);
    EQ(ce_sdm_select(-1, 1, 1, 1, 1), CE_SDMODE_ECU);
    EQ(ce_sdm_select(-1, 1, 0, 0, 1), CE_SDMODE_PC);
    EQ(ce_sdm_select(-1, 1, 1, 0, 0), CE_SDMODE_ECU);               /* no mass storage on the board */
    EQ(ce_sdm_select(-1, 0, 1, 0, 1), CE_SDMODE_ECU);
}

void test_sdcard(void)
{
    bad_contract = 0;
    test_tune_fields();
    test_select();
    test_format();
    test_match();
    test_busy_same();
    test_edges();
    test_sdm();
    test_writers();
    test_wbsd();
    test_review_fixes();
    EQ(bad_contract, 0);
}
