/* test_msc.c - USB mass storage: bulk-only transport and SCSI answers (ce_msc), and the
 * read-only FAT12 volume with the .ini (ce_rdisk). The host side is played here: a CBW
 * goes out in one packet, data moves in 64-byte packets, the CSW is read back. There is no
 * rusEFI unit test for mass storage (it is hardware and lib_scsi); the expected answers are
 * the SCSI (SPC-2/SBC-2) and USB MSC bulk-only formats, and the FAT12 volume is
 * additionally checked by fsck.fat in tests/rdisk_test.sh. */
#include <string.h>
#include "t.h"
#include "ce_msc.h"
#include "ce_rdisk.h"
#include "ce_secz.h"
#include "p_util.h"

#define DISK_N 64u

static unsigned char sd[DISK_N][512];
static int sd_busy_every;            /* every n-th call answers busy, 0: never */
static int sd_calls, sd_fail_lba = -1;
static int ini_busy;

static int sd_rd(void *ctx, p_u32 lba, unsigned char *b)
{
    (void)ctx;
    if (sd_busy_every && ++sd_calls % sd_busy_every == 0)
        return CE_FAT_BUSY;
    if (lba >= DISK_N || (long)lba == sd_fail_lba)
        return -1;
    memcpy(b, sd[lba], 512);
    return 0;
}

static int sd_wr(void *ctx, p_u32 lba, const unsigned char *b)
{
    (void)ctx;
    if (sd_busy_every && ++sd_calls % sd_busy_every == 0)
        return CE_FAT_BUSY;
    if (lba >= DISK_N || (long)lba == sd_fail_lba)
        return -1;
    memcpy(sd[lba], b, 512);
    return 0;
}

static int ini_rd(void *ctx, p_u32 lba, unsigned char *b)
{
    if (ini_busy && ++sd_calls % 3 == 0)
        return CE_FAT_BUSY;
    return ce_rdisk_read(ctx, lba, b);
}

typedef struct xres {
    unsigned char data[4096];
    size_t n;                 /* data bytes received */
    int packets, zlp;
    unsigned char csw_status;
    p_u32 residue, tag;
    int csw_ok;
    unsigned stalls;
} xres;

/* one command as the host does it. dir_in: data expected from the device (data_len
   bytes); otherwise out/out_n go to the device. */
static void xfer(ce_msc *m, int lun, const unsigned char *cb, size_t cbn, int dir_in,
                 p_u32 data_len, const unsigned char *out, size_t out_n, xres *r)
{
    unsigned char cbw[31], pkt[64];
    size_t sent = 0, k;
    int guard, n, got_csw = 0, data_done;

    memset(r, 0, sizeof(*r));
    memset(cbw, 0, sizeof(cbw));
    p_store_u32le(cbw, 0x43425355UL);
    p_store_u32le(cbw + 4, 0x1000u + (p_u32)lun);
    p_store_u32le(cbw + 8, data_len);
    cbw[12] = dir_in ? 0x80u : 0u;
    cbw[13] = (unsigned char)lun;
    cbw[14] = (unsigned char)cbn;
    memcpy(cbw + 15, cb, cbn);
    CHECK(ce_msc_out_ready(m));
    ce_msc_out(m, cbw, 31);

    if (!dir_in && data_len > 0u) {
        for (guard = 0; guard < 100000 && sent < out_n; guard++) {
            ce_msc_poll(m);
            if (ce_msc_stall(m) & CE_MSC_STALL_OUT) {
                r->stalls |= CE_MSC_STALL_OUT;
                ce_msc_unstall(m, CE_MSC_STALL_OUT);
                break;
            }
            if (!ce_msc_out_ready(m))
                continue;
            k = out_n - sent;
            if (k > 64u)
                k = 64u;
            ce_msc_out(m, out + sent, k);
            sent += k;
        }
    }
    data_done = !dir_in || data_len == 0u;
    for (guard = 0; guard < 100000 && !got_csw; guard++) {
        ce_msc_poll(m);
        if (ce_msc_stall(m) & CE_MSC_STALL_IN) {
            r->stalls |= CE_MSC_STALL_IN;
            ce_msc_unstall(m, CE_MSC_STALL_IN);
            data_done = 1;
            continue;
        }
        n = ce_msc_in(m, pkt, 64);
        if (n < 0)
            continue;
        if (!data_done) {
            r->packets++;
            memcpy(r->data + r->n, pkt, (size_t)n);
            r->n += (size_t)n;
            if (n == 0)
                r->zlp = 1;
            if (n < 64 || r->n >= data_len)
                data_done = 1;
            continue;
        }
        /* the CSW, 13 bytes, maybe in more than one packet */
        {
            static unsigned char csw[13];
            static size_t have;

            if (have == 0u)
                memset(csw, 0, sizeof(csw));
            memcpy(csw + have, pkt, (size_t)n);
            have += (size_t)n;
            if (have >= 13u) {
                have = 0;
                r->csw_ok = p_load_u32le(csw) == 0x53425355UL;
                r->tag = p_load_u32le(csw + 4);
                r->residue = p_load_u32le(csw + 8);
                r->csw_status = csw[12];
                got_csw = 1;
            }
        }
    }
    CHECK(got_csw);
    CHECK(r->csw_ok);
    t_mix(&r->csw_status, 1);
    t_mix_u32(r->residue);
    t_mix_u32((p_u32)r->n);
    t_mix(r->data, r->n < 64u ? r->n : 64u);
    CHECK(ce_msc_idle(m));
}

static void sense_of(ce_msc *m, int lun, unsigned char *sk, unsigned char *asc)
{
    static const unsigned char rs[6] = { 0x03, 0, 0, 0, 18, 0 };
    xres r;

    xfer(m, lun, rs, 6, 1, 18, 0, 0, &r);
    EQ(r.n, 18);
    EQ(r.data[0], 0x70);
    *sk = r.data[2] & 0x0Fu;
    *asc = r.data[12];
}

static void test_rdisk(ce_rdisk *d)
{
    static const char txt[] = "hello\n";
    static unsigned char big[1300], tiny[1];
    unsigned char s[512], tbuf[512], fat[2][512];
    p_u32 i, c, nfiles = 0;
    unsigned char e[32];

    for (i = 0; i < sizeof(big); i++)
        big[i] = (unsigned char)(i * 7u + 1u);
    ce_rdisk_init(d, "cefi ini", 2026, 12, 8);
    CHECK(ce_rdisk_add(d, "cefi.ini", big, sizeof(big)));
    CHECK(ce_rdisk_add(d, "readme.txt", (const unsigned char *)txt, 6));
    CHECK(ce_rdisk_add(d, "empty", tiny, 0));
    CHECK(!ce_rdisk_add(d, "toolongname.txt", big, 1));
    CHECK(!ce_rdisk_add(d, "a.long", big, 1));
    ce_rdisk_close(d);
    CHECK(ce_rdisk_blocks(d) >= 512u);

    /* boot sector */
    EQ(ce_rdisk_read(d, 0, s), 0);
    EQ(ce_rd16le(s + 11), 512);
    EQ(s[13], 1);
    EQ(ce_rd16le(s + 19), ce_rdisk_blocks(d));
    EQ(s[510], 0x55);
    EQ(s[511], 0xAA);
    CHECK(memcmp(s + 54, "FAT12   ", 8) == 0);
    CHECK(memcmp(s + 43, "CEFI INI   ", 11) == 0);
    EQ(ce_rdisk_read(d, ce_rdisk_blocks(d), s), -1);
    t_mix(s, 0);
    /* an independent FAT12 reader: root directory, then each file's chain */
    {
        p_u32 fatsz;
        unsigned char bs[512];
        p_u32 root0, data0;

        EQ(ce_rdisk_read(d, 0, bs), 0);
        fatsz = ce_rd16le(bs + 22);
        root0 = 1u + 2u * fatsz;
        data0 = root0 + 2u;
        EQ(ce_rdisk_read(d, 1, fat[0]), 0);
        EQ(ce_rdisk_read(d, 1u + fatsz, fat[1]), 0);
        CHECK(memcmp(fat[0], fat[1], 512) == 0);
        EQ(fat[0][0], 0xF8);
        EQ(fat[0][1], 0xFF);
        EQ(fat[0][2], 0xFF);
        EQ(ce_rdisk_read(d, root0, s), 0);
        t_mix(s, 128);
        for (i = 0; i < 4; i++) {
            memcpy(e, s + 32u * i, 32);
            if (e[0] == 0u)
                continue;
            if (e[11] == 0x08u) {
                CHECK(memcmp(e, "CEFI INI   ", 11) == 0);
                continue;
            }
            nfiles++;
            c = ce_rd16le(e + 26);
            if (memcmp(e, "CEFI    INI", 11) == 0) {
                p_u32 len = p_load_u32le(e + 28), got = 0;
                unsigned char sec[512];

                EQ(len, 1300);
                EQ(e[11], 1);
                EQ(ce_rd16le(e + 24), ((2026u - 1980u) << 9) | (12u << 5) | 8u);
                while (c >= 2u && c < 0xFF8u) {
                    unsigned char *f = fat[0];
                    p_u32 g = c / 2u, v;

                    EQ(ce_rdisk_read(d, data0 + c - 2u, sec), 0);
                    CHECK(memcmp(sec, big + got, len - got < 512u ? len - got : 512u) == 0);
                    got += 512u;
                    if (c % 2u == 0u)
                        v = (p_u32)f[3u * g] | (((p_u32)f[3u * g + 1u] & 0x0Fu) << 8);
                    else
                        v = ((p_u32)f[3u * g + 1u] >> 4) | ((p_u32)f[3u * g + 2u] << 4);
                    c = v;
                }
                CHECK(c >= 0xFF8u);
                EQ(got, 1536);
            } else if (memcmp(e, "README  TXT", 11) == 0) {
                EQ(p_load_u32le(e + 28), 6);
                EQ(ce_rdisk_read(d, data0 + c - 2u, tbuf), 0);
                CHECK(memcmp(tbuf, txt, 6) == 0);
            } else {
                CHECK(memcmp(e, "EMPTY      ", 11) == 0);
                EQ(c, 0);
                EQ(p_load_u32le(e + 28), 0);
            }
        }
        EQ(nfiles, 3);
    }
}

static void test_scsi(ce_rdisk *d)
{
    static ce_msc m;
    static xres r;
    unsigned char cb[16], sk, asc, blk[1024];
    static unsigned char exp[1024];
    int pass;
    p_u32 i;

    for (i = 0; i < DISK_N; i++)
        memset(sd[i], (int)(i + 1u), 512);
    ce_msc_init(&m, 2);
    ce_msc_set_lun(&m, 0, "cefi", "INI Drive", "0000001");
    ce_msc_set_lun(&m, 1, "cefi", "SD Card", "0000002");
    EQ(ce_msc_max_lun(&m), 1);
    EQ(m.lun[0].product[15], ' ');

    /* medium-less unit: not ready, then the media change */
    memset(cb, 0, sizeof(cb));
    xfer(&m, 1, cb, 6, 0, 0, 0, 0, &r);                       /* TEST UNIT READY */
    EQ(r.csw_status, 1);
    sense_of(&m, 1, &sk, &asc);
    EQ(sk, 2);
    EQ(asc, 0x3A);
    /* INQUIRY works without a medium */
    memset(cb, 0, sizeof(cb));
    cb[0] = 0x12;
    cb[4] = 36;
    xfer(&m, 1, cb, 6, 1, 36, 0, 0, &r);
    EQ(r.csw_status, 0);
    EQ(r.n, 36);
    EQ(r.data[0], 0);
    EQ(r.data[1], 0x80);
    CHECK(memcmp(r.data + 8, "cefi    ", 8) == 0);
    CHECK(memcmp(r.data + 16, "SD Card         ", 16) == 0);
    /* host asks for more than there is: short packet, residue */
    xfer(&m, 1, cb, 6, 1, 96, 0, 0, &r);
    EQ(r.csw_status, 0);
    EQ(r.n, 36);
    EQ(r.residue, 60);
    EQ(r.zlp, 0);
    /* serial number page */
    cb[1] = 1;
    cb[2] = 0x80;
    cb[4] = 12;
    xfer(&m, 1, cb, 6, 1, 12, 0, 0, &r);
    EQ(r.n, 12);
    CHECK(memcmp(r.data + 4, "0000002 ", 8) == 0);
    cb[2] = 0x55;                                              /* unsupported page */
    xfer(&m, 1, cb, 6, 1, 12, 0, 0, &r);
    EQ(r.csw_status, 1);
    EQ(r.zlp, 1);                                              /* no data: zero-length packet */
    EQ(r.residue, 12);
    memset(cb, 0, sizeof(cb));

    ce_msc_attach(&m, 0, ini_rd, 0, d, ce_rdisk_blocks(d));    /* read only */
    ce_msc_attach(&m, 1, sd_rd, sd_wr, 0, DISK_N);
    xfer(&m, 0, cb, 6, 0, 0, 0, 0, &r);
    EQ(r.csw_status, 1);                                       /* unit attention */
    sense_of(&m, 0, &sk, &asc);
    EQ(sk, 6);
    EQ(asc, 0x28);
    xfer(&m, 0, cb, 6, 0, 0, 0, 0, &r);
    EQ(r.csw_status, 0);
    EQ(r.tag, 0x1000);
    xfer(&m, 1, cb, 6, 0, 0, 0, 0, &r);                       /* the card: unit attention */
    EQ(r.csw_status, 1);
    xfer(&m, 1, cb, 6, 0, 0, 0, 0, &r);
    EQ(r.csw_status, 0);

    /* READ CAPACITY(10), READ FORMAT CAPACITIES, MODE SENSE */
    cb[0] = 0x25;
    xfer(&m, 0, cb, 10, 1, 8, 0, 0, &r);
    EQ(r.n, 8);
    EQ(p_load_u32be(r.data), ce_rdisk_blocks(d) - 1u);
    EQ(p_load_u32be(r.data + 4), 512);
    memset(cb, 0, sizeof(cb));
    cb[0] = 0x23;
    cb[8] = 12;
    xfer(&m, 1, cb, 10, 1, 12, 0, 0, &r);
    EQ(r.n, 12);
    EQ(r.data[3], 8);
    EQ(p_load_u32be(r.data + 4), DISK_N);
    EQ(r.data[8], 2);
    EQ(r.data[10], 2);
    memset(cb, 0, sizeof(cb));
    cb[0] = 0x1A;
    cb[4] = 4;
    xfer(&m, 0, cb, 6, 1, 4, 0, 0, &r);
    EQ(r.data[0], 3);
    EQ(r.data[2], 0x80);                                       /* write protected */
    xfer(&m, 1, cb, 6, 1, 4, 0, 0, &r);
    EQ(r.data[2], 0);
    memset(cb, 0, sizeof(cb));
    cb[0] = 0x5A;
    cb[8] = 8;
    xfer(&m, 0, cb, 10, 1, 8, 0, 0, &r);
    EQ(r.data[1], 6);
    EQ(r.data[3], 0x80);
    memset(cb, 0, sizeof(cb));
    cb[0] = 0x1E;                                              /* PREVENT ALLOW */
    xfer(&m, 0, cb, 6, 0, 0, 0, 0, &r);
    EQ(r.csw_status, 0);

    for (pass = 0; pass < 2; pass++) {
        /* with and without a card that is sometimes busy */
        sd_busy_every = pass ? 3 : 0;
        ini_busy = pass;
        /* READ(10) of the ramdisk: the volume's first three sectors */
        memset(cb, 0, sizeof(cb));
        cb[0] = 0x28;
        cb[5] = 0;
        cb[8] = 2;
        xfer(&m, 0, cb, 10, 1, 1024, 0, 0, &r);
        EQ(r.csw_status, 0);
        EQ(r.n, 1024);
        EQ(r.residue, 0);
        EQ(ce_rdisk_read(d, 0, exp), 0);
        EQ(ce_rdisk_read(d, 1, exp + 512), 0);
        CHECK(memcmp(r.data, exp, 1024) == 0);
        /* READ(10) of the card */
        cb[5] = 7;
        cb[8] = 3;
        xfer(&m, 1, cb, 10, 1, 1536, 0, 0, &r);
        EQ(r.csw_status, 0);
        EQ(r.n, 1536);
        EQ(r.data[0], 8);
        EQ(r.data[512], 9);
        EQ(r.data[1535], 10);
        /* host asks for less than the blocks: data stops, residue 0, the rest is dropped */
        cb[8] = 1;
        xfer(&m, 1, cb, 10, 1, 100, 0, 0, &r);
        EQ(r.n, 100);
        /* WRITE(10) of two blocks to the card */
        for (i = 0; i < 1024u; i++)
            blk[i] = (unsigned char)(i * 3u + (unsigned)pass);
        cb[0] = 0x2A;
        cb[5] = 20;
        cb[8] = 2;
        xfer(&m, 1, cb, 10, 0, 1024, blk, 1024, &r);
        EQ(r.csw_status, 0);
        EQ(r.residue, 0);
        CHECK(memcmp(sd[20], blk, 512) == 0);
        CHECK(memcmp(sd[21], blk + 512, 512) == 0);
        EQ(sd[22][0], 23);
    }
    sd_busy_every = 0;
    ini_busy = 0;

    /* a write to the write-protected ramdisk: failed, data refused (stall), data protect */
    cb[0] = 0x2A;
    cb[5] = 0;
    cb[8] = 1;
    xfer(&m, 0, cb, 10, 0, 512, blk, 512, &r);
    EQ(r.csw_status, 1);
    CHECK(r.stalls & CE_MSC_STALL_OUT);
    EQ(r.residue, 512);
    sense_of(&m, 0, &sk, &asc);
    EQ(sk, 7);
    EQ(asc, 0x27);
    /* read past the end, then the card failing mid-way */
    cb[0] = 0x28;
    cb[5] = 63;
    cb[8] = 2;
    xfer(&m, 1, cb, 10, 1, 1024, 0, 0, &r);
    EQ(r.csw_status, 1);
    EQ(r.n, 0);
    sense_of(&m, 1, &sk, &asc);
    EQ(sk, 5);
    EQ(asc, 0x21);
    sd_fail_lba = 11;
    cb[5] = 10;
    cb[8] = 3;
    xfer(&m, 1, cb, 10, 1, 1536, 0, 0, &r);
    EQ(r.csw_status, 1);
    EQ(r.n, 512);                                              /* block 10 only */
    EQ(r.residue, 1024);
    EQ(r.zlp, 1);                                              /* short on a packet boundary */
    sense_of(&m, 1, &sk, &asc);
    EQ(sk, 3);
    EQ(asc, 0x11);
    sd_fail_lba = -1;
    /* wrong direction: a read the host calls an OUT transfer, and a write called IN */
    cb[0] = 0x28;
    cb[5] = 1;
    cb[8] = 1;
    xfer(&m, 1, cb, 10, 0, 512, blk, 512, &r);
    EQ(r.csw_status, 2);
    CHECK(r.stalls & CE_MSC_STALL_OUT);
    cb[0] = 0x2A;
    xfer(&m, 1, cb, 10, 1, 512, 0, 0, &r);
    EQ(r.csw_status, 2);
    CHECK(r.stalls & CE_MSC_STALL_IN);
    /* a command that needs no data but the host sends none: phase error for a read */
    cb[0] = 0x28;
    xfer(&m, 1, cb, 10, 0, 0, 0, 0, &r);
    EQ(r.csw_status, 2);
    /* an unknown command */
    memset(cb, 0, sizeof(cb));
    cb[0] = 0xA0;
    xfer(&m, 1, cb, 12, 0, 0, 0, 0, &r);
    EQ(r.csw_status, 1);
    sense_of(&m, 1, &sk, &asc);
    EQ(sk, 5);
    EQ(asc, 0x20);

    /* a bad CBW is ignored, a good one still works; Bulk-Only Reset */
    {
        unsigned char bad[31];
        p_u32 before = m.invalid_cbw;

        memset(bad, 0, sizeof(bad));
        ce_msc_out(&m, bad, 31);
        EQ(m.invalid_cbw, before + 1u);
        p_store_u32le(bad, 0x43425355UL);
        bad[13] = 5;                                           /* no such LUN */
        bad[14] = 6;
        ce_msc_out(&m, bad, 31);
        EQ(m.invalid_cbw, before + 2u);
        CHECK(ce_msc_idle(&m));
        memset(cb, 0, sizeof(cb));
        cb[0] = 0x28;
        cb[8] = 1;
        p_store_u32le(bad + 8, 512);
        bad[12] = 0x80;
        bad[13] = 1;
        memcpy(bad + 15, cb, 10);
        ce_msc_out(&m, bad, 31);
        CHECK(!ce_msc_idle(&m));
        CHECK(!ce_msc_out_ready(&m));
        ce_msc_reset(&m);
        CHECK(ce_msc_idle(&m));
        EQ(ce_msc_stall(&m), 0);
    }
    CHECK(m.cmds > 20u);
    t_mix_u32(m.cmds);
    t_mix_u32(m.failed);
}

static void test_rdisk_limit(void)
{
    static ce_rdisk d;
    static unsigned char blob[1];

    /* FAT12 holds 4084 clusters: 4084 sectors of files fit, one byte more does not */
    ce_rdisk_init(&d, "big", 2026, 12, 8);
    CHECK(ce_rdisk_add(&d, "a.bin", blob, 2000u * 512u));
    CHECK(!ce_rdisk_add(&d, "b.bin", blob, 2085u * 512u));     /* 2000 + 2085 > 4084 */
    CHECK(!ce_rdisk_add(&d, "b.bin", blob, 0xFFFFFFFFu));      /* no wrap-around */
    CHECK(ce_rdisk_add(&d, "c.bin", blob, 2084u * 512u));      /* exactly 4084 */
    CHECK(!ce_rdisk_add(&d, "d.bin", blob, 1u));
    CHECK(ce_rdisk_add(&d, "e.bin", blob, 0u));                /* an empty file needs no cluster */
    ce_rdisk_close(&d);
    CHECK(d.clusters <= 4084u);
    CHECK(ce_rdisk_blocks(&d) < 65536u);
    EQ(ce_rdisk_blocks(&d), 1u + 2u * d.fatsz + 2u + 4084u);
    t_mix_u32(ce_rdisk_blocks(&d));
}

/* A packed file (ce_secz) of three sectors, 1100 bytes, with a dictionary of 80: the pieces
   were made with zlib (raw deflate, Z_FIXED, the dictionary as zdict), so ce_secz is checked
   against another implementation of RFC 1951. */
static const unsigned char packed[] = {
        67, 90, 49, 0, 76, 4, 0, 0, 80, 0, 0, 0, 96, 64, 77, 53, 0, 0, 0, 105,
        0, 0, 214, 0, 0, 254, 0, 0, 114, 101, 113, 117, 105, 114, 101, 115, 80, 111, 119, 101,
        114, 67, 121, 99, 108, 101, 32, 61, 32, 102, 105, 101, 108, 100, 32, 61, 32, 98, 105, 116,
        115, 44, 32, 85, 48, 56, 44, 32, 114, 101, 113, 117, 105, 114, 101, 115, 80, 111, 119, 101,
        114, 67, 121, 99, 108, 101, 32, 61, 32, 102, 105, 101, 108, 100, 32, 61, 32, 98, 105, 116,
        115, 44, 32, 85, 48, 56, 44, 32, 3, 2, 176, 168, 129, 129, 1, 170, 132, 129, 142, 66,
        180, 129, 149, 65, 172, 142, 130, 82, 94, 190, 18, 144, 172, 76, 45, 86, 226, 229, 58, 188,
        18, 161, 195, 16, 85, 135, 177, 57, 97, 45, 70, 168, 90, 204, 77, 8, 107, 49, 70, 213,
        98, 104, 104, 72, 88, 143, 9, 154, 30, 19, 11, 194, 122, 76, 209, 244, 88, 152, 18, 214,
        99, 134, 170, 199, 200, 200, 136, 176, 30, 115, 52, 61, 166, 150, 132, 245, 88, 160, 233, 177,
        52, 35, 172, 199, 18, 45, 118, 140, 141, 177, 233, 1, 0, 227, 229, 58, 188, 82, 65, 1,
        34, 99, 96, 104, 128, 42, 105, 108, 110, 160, 163, 16, 109, 96, 101, 16, 171, 163, 160, 148,
        151, 175, 4, 36, 43, 83, 139, 149, 80, 245, 24, 162, 234, 49, 49, 48, 39, 172, 199, 8,
        77, 143, 137, 9, 97, 61, 198, 104, 122, 44, 12, 9, 235, 49, 65, 213, 99, 106, 104, 65,
        88, 143, 41, 154, 30, 83, 83, 194, 122, 204, 208, 244, 88, 26, 17, 214, 99, 142, 170, 199,
        204, 200, 146, 176, 30, 11, 52, 61, 102, 102, 132, 245, 88, 162, 234, 49, 55, 48, 70, 214,
        3, 0, 83, 2, 162, 202, 212, 98, 37, 94, 174, 195, 43, 21, 20, 32, 42, 12, 140, 12,
        80, 21, 153, 155, 24, 232, 40, 68, 27, 88, 25, 196, 2, 85, 231, 229, 99, 215, 99, 168,
        0, 0
};

/* the text that was packed */
static void packed_text(unsigned char *t)
{
    static const char pat[] = "   field000 = bits, U08, ";
    static const char tail[] = ", [0:0], \"no\", \"yes\"\r\n\303\251";
    unsigned i, v, n = 0, k;
    char num[4];

    for (i = 0; i < 26u; i++) {
        for (k = 0; pat[k] != '\0' && n < 1100u; k++)
            t[n++] = (unsigned char)(k == 9u ? '0' + i / 10u : k == 10u ? '0' + i % 10u : (unsigned char)pat[k]);
        v = i * 37u;
        k = 0;
        do
            num[k++] = (char)('0' + v % 10u);
        while ((v /= 10u) != 0u);
        while (k != 0u && n < 1100u)
            t[n++] = (unsigned char)num[--k];
        for (k = 0; tail[k] != '\0' && n < 1100u; k++)
            t[n++] = (unsigned char)tail[k];
    }
    EQ(n, 1100);
}

static void test_packed(void)
{
    static unsigned char txt[1536], bad[sizeof(packed)], guard[512 + 32];
    static ce_rdisk d;
    unsigned char s[512];
    p_u32 zn = (p_u32)sizeof(packed), k, i, bads = 0;
    int r;

    memset(txt, 0, sizeof(txt));
    packed_text(txt);
    EQ(ce_secz_len(packed, zn), 1100);
    EQ(ce_secz_crc(packed), ce_crc32(0, txt, 1100));
    /* any order, the last sector zero filled */
    for (i = 0; i < 6u; i++) {
        k = (5u - i) % 3u;
        memset(s, 0xEE, sizeof(s));
        EQ(ce_secz_read(packed, zn, k, s), k == 2u ? 76 : 512);
        CHECK(memcmp(s, txt + 512u * k, 512) == 0);
    }
    EQ(ce_secz_read(packed, zn, 3, s), -1);
    /* not a whole packed file */
    EQ(ce_secz_len(packed, zn - 1u), 0xFFFFFFFFUL);
    EQ(ce_secz_len(packed, 10), 0xFFFFFFFFUL);
    memcpy(bad, packed, sizeof(bad));
    bad[2] = '2';
    EQ(ce_secz_len(bad, zn), 0xFFFFFFFFUL);

    /* on the volume: the size and the sectors are the file's */
    ce_rdisk_init(&d, "cefi", 2026, 12, 14);
    CHECK(!ce_rdisk_add_packed(&d, "bad.ini", bad, zn));
    CHECK(!ce_rdisk_add_packed(&d, "toolongname.ini", packed, zn));
    EQ(d.nf, 0);
    CHECK(ce_rdisk_add_packed(&d, "cefi.ini", packed, zn));
    CHECK(ce_rdisk_add(&d, "readme.txt", (const unsigned char *)"hi", 2));
    ce_rdisk_close(&d);
    EQ(ce_rdisk_read(&d, d.root0, s), 0);
    EQ(p_load_u32le(s + 32 + 28), 1100);
    for (k = 0; k < 3u; k++) {
        EQ(ce_rdisk_read(&d, d.data0 + k, s), 0);
        CHECK(memcmp(s, txt + 512u * k, 512) == 0);
    }
    EQ(ce_rdisk_read(&d, d.data0 + 3u, s), 0);
    CHECK(s[0] == 'h' && s[1] == 'i' && s[2] == 0);

    /* damage: every byte after the header changed in turn. A read stays inside its buffers
       (the sanitizer build watches the source) and either fails or gives a sector. */
    for (i = CE_SECZ_HEAD; i < zn; i++) {
        memcpy(bad, packed, sizeof(bad));
        bad[i] = (unsigned char)(bad[i] ^ (1u << (i % 8u)) ^ 0x80u);
        for (k = 0; k < 3u; k++) {
            memset(guard, 0xA5, sizeof(guard));
            r = ce_secz_read(bad, zn, k, guard + 16);
            CHECK(r == -1 || r == (k == 2u ? 76 : 512));
            bads += r < 0;
            CHECK(guard[15] == 0xA5 && guard[16 + 512] == 0xA5);
        }
    }
    CHECK(bads > 50u);
    t_mix(txt, 1100);
    t_mix_u32(bads);
}

static void test_card_blocks(void)
{
    unsigned char s[512];

    memset(s, 0, sizeof(s));
    EQ(ce_msc_card_blocks(s), 0);
    s[510] = 0x55;
    s[511] = 0xAA;
    s[446 + 4] = 0x0C;
    p_store_u32le(s + 446 + 8, 8192);
    p_store_u32le(s + 446 + 12, 1000000);
    EQ(ce_msc_card_blocks(s), 1008192);
    s[446 + 16 + 4] = 0x0C;
    p_store_u32le(s + 446 + 16 + 8, 1008192);
    p_store_u32le(s + 446 + 16 + 12, 500);
    EQ(ce_msc_card_blocks(s), 1008692);
    memset(s, 0, sizeof(s));                 /* bare FAT boot sector */
    s[0] = 0xEB;
    ce_wr16le(s + 11, 512);
    p_store_u32le(s + 32, 65536);
    s[510] = 0x55;
    s[511] = 0xAA;
    EQ(ce_msc_card_blocks(s), 65536);
    ce_wr16le(s + 19, 4000);
    EQ(ce_msc_card_blocks(s), 4000);
}


/* ---- a card that enforces ce_fat's busy contract, as the SD driver does: while a request
   is unfinished any call with other arguments fails and changes nothing ---- */
static struct {
    int op;                          /* 0 none, 1 read, 2 write */
    p_u32 lba;
    const void *buf;
    int left;                        /* busy answers still to give */
} sc;
static int sc_rejects, sc_busy_n = 3;

static int sc_xfer(int op, p_u32 lba, unsigned char *rbuf, const unsigned char *wbuf)
{
    const void *buf = op == 1 ? (const void *)rbuf : (const void *)wbuf;

    if (sc.op == 0) {
        sc.op = op;
        sc.lba = lba;
        sc.buf = buf;
        sc.left = sc_busy_n;
    } else if (sc.op != op || sc.lba != lba || sc.buf != buf) {
        sc_rejects++;
        return -1;
    }
    if (sc.left > 0) {
        sc.left--;
        return CE_FAT_BUSY;
    }
    sc.op = 0;
    if (op == 1)
        memcpy(rbuf, sd[lba], 512);
    else
        memcpy(sd[lba], wbuf, 512);
    return 0;
}

static int sc_rd(void *ctx, p_u32 lba, unsigned char *b)
{
    (void)ctx;
    return sc_xfer(1, lba, b, 0);
}

static int sc_wr(void *ctx, p_u32 lba, const unsigned char *b)
{
    (void)ctx;
    return sc_xfer(2, lba, 0, b);
}

static void cbw_send(ce_msc *m, int lun, int in, p_u32 len, const unsigned char *cb, size_t cbn)
{
    unsigned char cbw[31];

    memset(cbw, 0, sizeof(cbw));
    p_store_u32le(cbw, 0x43425355UL);
    p_store_u32le(cbw + 4, 0x2000u);
    p_store_u32le(cbw + 8, len);
    cbw[12] = in ? 0x80u : 0u;
    cbw[13] = (unsigned char)lun;
    cbw[14] = (unsigned char)cbn;
    memcpy(cbw + 15, cb, cbn);
    CHECK(ce_msc_out_ready(m));
    ce_msc_out(m, cbw, 31);
}

/* poll until the card has no request of the unit left; at most 100 polls */
static void settle(ce_msc *m, int lun)
{
    int i;

    for (i = 0; i < 100 && !ce_msc_lun_quiet(m, lun); i++)
        ce_msc_poll(m);
    CHECK(ce_msc_lun_quiet(m, lun));
}

/* card capacities from the CSD register */
static void test_csd(void)
{
    unsigned char c[16];

    /* version 1 (SDSC): C_SIZE 3751, C_SIZE_MULT 7: 2^READ_BL_LEN byte blocks, 512, 1024 (the
       usual 2 GB card: its capacity is twice the 512-byte one's) and 2048 */
    memset(c, 0, sizeof(c));
    c[5] = 0x59;
    c[6] = 3751u >> 10;
    c[7] = (3751u >> 2) & 0xFFu;
    c[8] = (3751u & 3u) << 6;
    c[9] = 3;
    c[10] = 0x80;
    EQ(ce_msc_csd_blocks(c), 3752UL << 9);
    c[5] = 0x5A;
    EQ(ce_msc_csd_blocks(c), 3752UL << 10);
    c[5] = 0x5B;
    EQ(ce_msc_csd_blocks(c), 3752UL << 11);
    c[5] = 0x5C;                                               /* reserved */
    EQ(ce_msc_csd_blocks(c), 0);
    c[5] = 0x58;
    EQ(ce_msc_csd_blocks(c), 0);
    /* version 2: an 8 GB card, C_SIZE 15159; the largest there can be */
    memset(c, 0, sizeof(c));
    c[0] = 0x40;
    c[5] = 0x59;
    c[8] = 15159u >> 8;
    c[9] = 15159u & 0xFFu;
    EQ(ce_msc_csd_blocks(c), 15160UL * 1024UL);
    c[7] = 0xFF;                                               /* the two bits above C_SIZE do not count */
    c[8] = 0xFF;
    c[9] = 0xFE;
    EQ(ce_msc_csd_blocks(c), 0x3FFFFFUL * 1024UL);
    c[9] = 0xFF;
    EQ(ce_msc_csd_blocks(c), 0xFFFFFFFFUL);
    c[0] = 0x80;                                               /* version 3 (SDUC): not known */
    EQ(ce_msc_csd_blocks(c), 0);
}

static void test_pending(void)
{
    static ce_msc m;
    static xres r;
    unsigned char cb[16], blk[512], pkt[64];
    int i, n;

    for (i = 0; i < (int)DISK_N; i++)
        memset(sd[i], i + 1, 512);
    memset(&sc, 0, sizeof(sc));
    sc_rejects = 0;
    ce_msc_init(&m, 2);
    ce_msc_attach(&m, 1, sc_rd, sc_wr, 0, DISK_N);
    memset(cb, 0, sizeof(cb));
    xfer(&m, 1, cb, 6, 0, 0, 0, 0, &r);                       /* the unit attention */
    memset(cb, 0, sizeof(cb));

    /* Bulk-Only Reset in the middle of a READ(10) of block 5 */
    cb[0] = 0x28;
    cb[5] = 5;
    cb[8] = 1;
    cbw_send(&m, 1, 1, 512, cb, 10);
    ce_msc_poll(&m);
    EQ(sc.op, 1);                                              /* the card is busy with it */
    ce_msc_reset(&m);
    CHECK(!ce_msc_lun_quiet(&m, 1));
    CHECK(!ce_msc_idle(&m));
    CHECK(!ce_msc_out_ready(&m));                              /* no new command meanwhile */
    {
        unsigned char cbw[31];
        p_u32 n0 = m.cmds, bad = m.invalid_cbw;

        memset(cbw, 0, sizeof(cbw));                           /* a TEST UNIT READY all the same: */
        p_store_u32le(cbw, 0x43425355UL);
        cbw[13] = 1;
        cbw[14] = 6;
        ce_msc_out(&m, cbw, 31);                               /* refused, the card keeps its buffer */
        EQ(m.cmds, n0);
        EQ(m.invalid_cbw, bad + 1u);
        EQ(sc.op, 1);
        CHECK(!ce_msc_lun_quiet(&m, 1));
    }
    settle(&m, 1);
    EQ(sc.op, 0);
    CHECK(ce_msc_idle(&m));
    cb[5] = 9;
    xfer(&m, 1, cb, 10, 1, 512, 0, 0, &r);                     /* the next one is not refused */
    EQ(r.csw_status, 0);
    EQ(r.data[0], 10);
    EQ(sc_rejects, 0);

    /* reset in the middle of a WRITE(10) of block 6: the block still gets written */
    memset(blk, 0xA5, sizeof(blk));
    cb[0] = 0x2A;
    cb[5] = 6;
    cbw_send(&m, 1, 0, 512, cb, 10);
    for (i = 0; i < 8; i++)
        ce_msc_out(&m, blk + 64 * i, 64);
    EQ(sc.op, 2);
    ce_msc_reset(&m);
    CHECK(!ce_msc_lun_quiet(&m, 1));
    settle(&m, 1);
    EQ(sd[6][0], 0xA5);
    cb[0] = 0x28;
    cb[5] = 7;
    xfer(&m, 1, cb, 10, 1, 512, 0, 0, &r);
    EQ(r.csw_status, 0);
    EQ(sc_rejects, 0);

    /* the medium taken away in the middle of a READ: the request ends first, the command
       fails with "not ready", the unit is quiet only then */
    cb[5] = 5;
    cbw_send(&m, 1, 1, 512, cb, 10);
    ce_msc_poll(&m);
    EQ(sc.op, 1);
    ce_msc_attach(&m, 1, 0, 0, 0, 0);
    CHECK(!ce_msc_lun_quiet(&m, 1));
    CHECK(!ce_msc_idle(&m));
    settle(&m, 1);
    EQ(sc.op, 0);
    for (i = 0, n = -1; i < 10 && n != 13; i++) {              /* a zero-length packet ends the short */
        n = ce_msc_in(&m, pkt, 64);                           /* data phase, then the CSW */
        CHECK(n == -1 || n == 0 || n == 13);
    }
    EQ(n, 13);
    EQ(pkt[12], 1);
    CHECK(ce_msc_idle(&m));
    ce_msc_attach(&m, 1, sc_rd, sc_wr, 0, DISK_N);
    memset(cb, 0, sizeof(cb));
    xfer(&m, 1, cb, 6, 0, 0, 0, 0, &r);                       /* unit attention again */
    cb[0] = 0x28;
    cb[5] = 8;
    cb[8] = 1;
    xfer(&m, 1, cb, 10, 1, 512, 0, 0, &r);
    EQ(r.csw_status, 0);
    EQ(r.data[0], 9);
    EQ(sc_rejects, 0);

    /* the medium taken away in the middle of a WRITE */
    cb[0] = 0x2A;
    cb[5] = 11;
    memset(blk, 0x3C, sizeof(blk));
    cbw_send(&m, 1, 0, 512, cb, 10);
    for (i = 0; i < 8; i++)
        ce_msc_out(&m, blk + 64 * i, 64);
    EQ(sc.op, 2);
    ce_msc_attach(&m, 1, 0, 0, 0, 0);
    CHECK(!ce_msc_lun_quiet(&m, 1));
    settle(&m, 1);
    EQ(sd[11][0], 0x3C);
    for (i = 0, n = -1; i < 10 && n != 13; i++)                /* the write's CSW (nothing was in) */
        n = ce_msc_in(&m, pkt, 64);
    EQ(n, 13);
    CHECK(ce_msc_idle(&m));
    EQ(sc_rejects, 0);
    t_mix_u32((p_u32)sc_rejects);

    /* a reset while the unit is not busy leaves it quiet; the other unit is never held */
    ce_msc_reset(&m);
    CHECK(ce_msc_lun_quiet(&m, 1));
    CHECK(ce_msc_lun_quiet(&m, 0));

    /* BOT case 11: the host sends more than the WRITE takes (1024 bytes for one block):
       one block is written, OUT is stalled, the command passes with the surplus as residue */
    ce_msc_attach(&m, 1, sc_rd, sc_wr, 0, DISK_N);
    memset(cb, 0, sizeof(cb));
    xfer(&m, 1, cb, 6, 0, 0, 0, 0, &r);
    {
        static unsigned char big[1024];

        memset(big, 0x77, sizeof(big));
        cb[0] = 0x2A;
        cb[5] = 12;
        cb[8] = 1;
        xfer(&m, 1, cb, 10, 0, 1024, big, 1024, &r);
        EQ(r.csw_status, 0);
        EQ(r.residue, 512);
        CHECK(r.stalls & CE_MSC_STALL_OUT);
        EQ(sd[12][0], 0x77);
        EQ(sd[13][0], 14);
        /* fewer bytes than the blocks (case 13): phase error, nothing written */
        cb[8] = 2;
        xfer(&m, 1, cb, 10, 0, 512, big, 512, &r);
        EQ(r.csw_status, 2);
        EQ(sd[14][0], 15);
    }
}

void test_msc(void)
{
    static ce_rdisk d;

    test_rdisk(&d);
    test_scsi(&d);
    test_rdisk_limit();
    test_packed();
    test_card_blocks();
    test_csd();
    test_pending();
}
