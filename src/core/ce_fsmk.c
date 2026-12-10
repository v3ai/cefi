/* ce_fsmk.c - format a card as FAT16 or FAT32 (universal C). See ce_fs.h.
 * Translated from rusEFI ext/FatFS/ff.c f_mkfs (with create_partition, the MBR case) and
 * f_setlabel (the volume label entry) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Same layout as FatFs' f_mkfs called as rusEFI does (default options, no work area
 * larger than one cluster): one FAT, 512 root directory entries in FAT16, 32 reserved
 * sectors in FAT32, the volume in one partition that starts at sector 63, cluster size
 * from the same size tables. Deviations: no FAT12 and no exFAT (FatFs would make exFAT
 * of a card of 32 GB and more, and FAT12 of a very small one: here the former is FAT32
 * and the latter is refused); the volume ID comes from the struct's date and time; the
 * work is done a sector at a time, giving control back every CE_FS_MKFS_QUANTUM sectors.
 * The MBR is written last, so a format that is interrupted leaves no valid card.
 */
#include "ce_fs.h"
#include "p_util.h"

#define MAX_FAT12 0xFF5UL
#define MAX_FAT16 0xFFF5UL
#define MAX_FAT32 0x0FFFFFF5UL
#define MK_INVAL  0xFFFFFFFFUL
#define N_SEC_TRACK 63u
#define N_ROOT      512u

static const unsigned char zero512[512] = {0};

typedef struct mk_lay {
    int fat32;
    p_u32 b_vol, sz_vol, pau, sz_rsv, sz_fat, sz_dir, b_fat, b_data, n_clst;
} mk_lay;

static int mk_bio(int r)
{
    if (r == 0)
        return 0;
    return r == CE_FS_BUSY ? CE_FS_BUSY : CE_FS_EIO;
}

/* the volume layout (FatFs f_mkfs, "Create an FAT/FAT32 volume") */
static int mk_layout(p_u32 sectors, int fmt, mk_lay *L)
{
    static const p_u16 cst[] = {1, 4, 16, 64, 256, 512, 0};
    static const p_u16 cst32[] = {1, 2, 4, 8, 16, 32, 0};
    p_u32 sz_au = 0, pau, n, n_clst, sz_fat, sz_rsv, sz_dir, b_fat, b_data;
    int fat32 = fmt == CE_FS_FMT_FAT32, i;

    L->b_vol = 0;
    L->sz_vol = sectors;
    if (L->sz_vol > N_SEC_TRACK) {
        L->b_vol = N_SEC_TRACK;
        L->sz_vol -= L->b_vol;
    }
    if (L->sz_vol < 128u)
        return CE_FS_EPARAM;
    if (L->sz_vol >= 0x4000000UL && fmt != CE_FS_FMT_FAT32)
        fat32 = 1;                      /* FatFs would make exFAT from 0x4000000 sectors (32 GB) */
    for (;;) {
        pau = sz_au;
        if (fat32) {
            if (pau == 0u) {
                n = L->sz_vol / 0x20000UL;
                for (i = 0, pau = 1; cst32[i] && cst32[i] <= n; i++, pau <<= 1)
                    ;
            }
            n_clst = L->sz_vol / pau;
            sz_fat = (n_clst * 4u + 8u + 511u) / 512u;
            sz_rsv = 32;
            sz_dir = 0;
            if (n_clst <= MAX_FAT16 || n_clst > MAX_FAT32)
                return CE_FS_EPARAM;
        } else {
            if (pau == 0u) {
                n = L->sz_vol / 0x1000UL;
                for (i = 0, pau = 1; cst[i] && cst[i] <= n; i++, pau <<= 1)
                    ;
            }
            n_clst = L->sz_vol / pau;
            if (n_clst <= MAX_FAT12)
                return CE_FS_EPARAM;    /* FAT12 */
            n = n_clst * 2u + 4u;
            sz_fat = (n + 511u) / 512u;
            sz_rsv = 1;
            sz_dir = N_ROOT * 32u / 512u;
        }
        b_fat = L->b_vol + sz_rsv;
        b_data = b_fat + sz_fat + sz_dir;
        if (L->sz_vol < b_data + pau * 16u - L->b_vol)
            return CE_FS_EPARAM;
        n_clst = (L->sz_vol - sz_rsv - sz_fat - sz_dir) / pau;
        if (fat32) {
            if (n_clst <= MAX_FAT16) {
                sz_au = pau / 2u;
                if (sz_au == 0u)
                    return CE_FS_EPARAM;
                continue;
            }
        } else {
            if (n_clst > MAX_FAT16) {
                if (sz_au == 0u && pau * 2u <= 64u) {
                    sz_au = pau * 2u;
                    continue;
                }
                fat32 = 1;              /* FM_ANY: switch to FAT32 and retry */
                continue;
            }
            if (n_clst <= MAX_FAT12) {
                sz_au = pau * 2u;
                if (sz_au <= 128u)
                    continue;
                return CE_FS_EPARAM;
            }
        }
        break;
    }
    L->fat32 = fat32;
    L->pau = pau;
    L->sz_rsv = sz_rsv;
    L->sz_fat = sz_fat;
    L->sz_dir = sz_dir;
    L->b_fat = b_fat;
    L->b_data = b_data;
    L->n_clst = n_clst;
    return CE_FS_OK;
}

static void put_str(unsigned char *p, const char *s, int n)
{
    int i;

    for (i = 0; i < n; i++)
        p[i] = (unsigned char)s[i];
}

/* the volume boot record */
static void mk_vbr(const mk_lay *L, p_u32 vsn, unsigned char *b)
{
    int i;

    for (i = 0; i < 512; i++)
        b[i] = 0;
    put_str(b, "\xEB\xFE\x90" "MSDOS5.0", 11);
    ce_wr16le(b + 11, 512u);
    b[13] = (unsigned char)L->pau;
    ce_wr16le(b + 14, L->sz_rsv);
    b[16] = 1;
    ce_wr16le(b + 17, L->fat32 ? 0u : N_ROOT);
    if (L->sz_vol < 0x10000UL)
        ce_wr16le(b + 19, L->sz_vol);
    else
        p_store_u32le(b + 32, L->sz_vol);
    b[21] = 0xF8u;
    ce_wr16le(b + 24, 63u);
    ce_wr16le(b + 26, 255u);
    p_store_u32le(b + 28, L->b_vol);
    if (L->fat32) {
        p_store_u32le(b + 67, vsn);
        p_store_u32le(b + 36, L->sz_fat);
        p_store_u32le(b + 44, 2u);
        ce_wr16le(b + 48, 1u);
        ce_wr16le(b + 50, 6u);
        b[64] = 0x80u;
        b[66] = 0x29u;
        put_str(b + 71, "NO NAME    " "FAT32   ", 19);
    } else {
        p_store_u32le(b + 39, vsn);
        ce_wr16le(b + 22, L->sz_fat);
        b[36] = 0x80u;
        b[38] = 0x29u;
        put_str(b + 43, "NO NAME    " "FAT     ", 19);
    }
    ce_wr16le(b + 510, 0xAA55u);
}

static void mk_fsinfo(const mk_lay *L, unsigned char *b)
{
    int i;

    for (i = 0; i < 512; i++)
        b[i] = 0;
    p_store_u32le(b + 0, 0x41615252UL);
    p_store_u32le(b + 484, 0x61417272UL);
    p_store_u32le(b + 488, L->n_clst - 1u);
    p_store_u32le(b + 492, 2u);
    ce_wr16le(b + 510, 0xAA55u);
}

/* the MBR (create_partition, the MBR branch): one partition from sector 63 to the end */
static void mk_mbr(const mk_lay *L, p_u32 sectors, unsigned char *b)
{
    unsigned char *pte = b + 446;
    unsigned n_hd, n_sc = N_SEC_TRACK, cy, hd, sc, sys;
    p_u32 nxt = N_SEC_TRACK, sz = L->sz_vol, last;
    int i;

    for (i = 0; i < 512; i++)
        b[i] = 0;
    for (n_hd = 8; n_hd != 0u && sectors / n_hd / n_sc > 1024u;) {
        n_hd *= 2u;
        if (n_hd > 255u)
            n_hd = 0;
    }
    if (n_hd == 0u)
        n_hd = 255u;
    if (L->fat32)
        sys = 0x0Cu;
    else if (L->sz_vol >= 0x10000UL)
        sys = 0x06u;
    else
        sys = 0x04u;
    p_store_u32le(pte + 8, nxt);
    p_store_u32le(pte + 12, sz);
    pte[4] = (unsigned char)sys;
    cy = (unsigned)(nxt / n_sc / n_hd);
    hd = (unsigned)(nxt / n_sc % n_hd);
    sc = (unsigned)(nxt % n_sc + 1u);
    pte[1] = (unsigned char)hd;
    pte[2] = (unsigned char)(((cy >> 2) & 0xC0u) | sc);
    pte[3] = (unsigned char)(cy & 0xFFu);
    last = nxt + sz - 1u;
    cy = (unsigned)(last / n_sc / n_hd);
    hd = (unsigned)(last / n_sc % n_hd);
    sc = (unsigned)(last % n_sc + 1u);
    pte[5] = (unsigned char)hd;
    pte[6] = (unsigned char)(((cy >> 2) & 0xC0u) | sc);
    pte[7] = (unsigned char)(cy & 0xFFu);
    ce_wr16le(b + 510, 0xAA55u);
}

/* the volume label as a root directory entry (f_setlabel); 0 or CE_FS_EPARAM */
static int mk_label(const char *label, unsigned char *e)
{
    static const char bad[] = "+.,;=[]/*:<>|\\\"?\x7F";
    int n = 0, i, j;
    unsigned char c;

    for (i = 0; i < 32; i++)
        e[i] = 0;
    for (i = 0; i < 11; i++)
        e[i] = ' ';
    if (label) {
        while ((unsigned char)label[n] >= ' ') {
            c = (unsigned char)label[n];
            if (c >= 'a' && c <= 'z')
                c = (unsigned char)(c - 32u);
            if (c >= 0x80u || n >= 11)
                return CE_FS_EPARAM;
            for (j = 0; bad[j]; j++)
                if ((unsigned char)bad[j] == c)
                    return CE_FS_EPARAM;
            e[n++] = c;
        }
    }
    if (n == 0)
        return 1;                       /* no label */
    e[11] = 0x08u;
    return 0;
}

/* st: 1 boot record, 2 backup, 3 FSInfo backup, 4 FSInfo, 5 FAT, 6 root directory, 7 MBR.
   a_u counts the sectors of a region done. */
int ce_fs_mkfs(ce_fs *f, ce_blk_rd rd, ce_blk_wr wr, void *ctx, p_u32 sectors, int fmt,
               const char *label)
{
    mk_lay L;
    unsigned char *b = f->w;
    p_u32 vsn, nsect, root;
    int r, lab, i;

    if (f->st == 0) {
        f->rd = rd;
        f->wr = wr;
        f->ctx = ctx;
        f->mounted = 0;
        f->gen++;
        f->dir_open = 0;
        f->w_dirty = 0;
        f->w_lba = MK_INVAL;
        f->fb_dirty = 0;
        f->fb_lba = MK_INVAL;
        f->fb_i = 0;
        if (f->date == 0u)
            f->date = (p_u16)((46u << 9) | (1u << 5) | 1u);
        f->a_u = 0;
        f->st = 1;
    }
    r = mk_layout(sectors, fmt, &L);
    if (r == 0) {
        lab = mk_label(label, f->ent);
        if (lab < 0)
            r = lab;
    } else {
        lab = 1;
    }
    if (r) {
        f->st = 0;
        f->a_u = 0;
        return r;
    }
    vsn = L.sz_vol + (((p_u32)f->date << 16) | f->time);
    f->mk_budget = CE_FS_MKFS_QUANTUM;

    if (f->st == 1) {
        mk_vbr(&L, vsn, b);
        r = mk_bio(f->wr(f->ctx, L.b_vol, b));
        if (r)
            goto out;
        f->st = L.fat32 ? 2 : 5;
    }
    if (f->st == 2) {
        mk_vbr(&L, vsn, b);
        r = mk_bio(f->wr(f->ctx, L.b_vol + 6u, b));
        if (r)
            goto out;
        f->st = 3;
    }
    if (f->st == 3) {
        mk_fsinfo(&L, b);
        r = mk_bio(f->wr(f->ctx, L.b_vol + 7u, b));
        if (r)
            goto out;
        f->st = 4;
    }
    if (f->st == 4) {
        mk_fsinfo(&L, b);
        r = mk_bio(f->wr(f->ctx, L.b_vol + 1u, b));
        if (r)
            goto out;
        f->st = 5;
        f->a_u = 0;
    }
    if (f->st == 5) {
        while (f->a_u < L.sz_fat) {
            if (f->a_u == 0u) {
                for (i = 0; i < 512; i++)
                    b[i] = 0;
                p_store_u32le(b, 0xFFFFFFF8UL);
                if (L.fat32) {
                    p_store_u32le(b + 4, 0xFFFFFFFFUL);
                    p_store_u32le(b + 8, 0x0FFFFFFFUL);
                }
                r = mk_bio(f->wr(f->ctx, L.b_fat, b));
            } else {
                r = mk_bio(f->wr(f->ctx, L.b_fat + f->a_u, zero512));
            }
            if (r)
                goto out;
            f->a_u++;
            if (--f->mk_budget <= 0)
                return CE_FS_BUSY;
        }
        f->st = 6;
        f->a_u = 0;
    }
    if (f->st == 6) {
        nsect = L.fat32 ? L.pau : L.sz_dir;
        root = L.fat32 ? L.b_data : L.b_fat + L.sz_fat;      /* FAT16: the fixed root follows the FAT */
        while (f->a_u < nsect) {
            if (f->a_u == 0u) {
                for (i = 0; i < 512; i++)
                    b[i] = (i < 32 && lab == 0) ? f->ent[i] : 0;
                r = mk_bio(f->wr(f->ctx, root + f->a_u, b));
            } else {
                r = mk_bio(f->wr(f->ctx, root + f->a_u, zero512));
            }
            if (r)
                goto out;
            f->a_u++;
            if (--f->mk_budget <= 0)
                return CE_FS_BUSY;
        }
        f->st = 7;
    }
    mk_mbr(&L, sectors, b);
    r = mk_bio(f->wr(f->ctx, 0, b));
    if (r)
        goto out;
    f->st = 0;
    f->a_u = 0;
    return CE_FS_OK;
out:
    if (r != CE_FS_BUSY) {
        f->st = 0;
        f->a_u = 0;
    }
    return r;
}
