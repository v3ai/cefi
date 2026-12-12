/* ce_fs.c - FAT16 / FAT32 file system with split-phase block access (universal C).
 * Translated in part from rusEFI ext/FatFS/ff.c (ChaN's FatFs R0.15: the directory entry
 * and long-name layout of dir_read / dir_register / put_lfn / pick_lfn, create_name,
 * gen_numname, sum_sfn, pattern_match, f_open / f_read / f_write / f_close / f_unlink /
 * f_mkdir / f_opendir / f_readdir) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Deviations from FatFs, all deliberate: no FAT12 and no exFAT; ASCII names only (other
 * characters in a long name on the card read as '?'); names of at most 63 characters;
 * any number of open files and one open directory; the FAT type comes from the cluster count (as in
 * FatFs); one window for directory sectors and one for the FAT instead of FatFs'
 * single sector window; a file's data goes to the card directly from its own sector
 * buffer, a whole file is written sector by sector (no multi-sector transfers); no free
 * cluster count in the FSInfo sector is maintained; the new-name search for a free
 * directory slot extends a directory by one zeroed cluster (FAT32 only). Everything
 * that waits for the card is a short chain of steps; an unfinished one keeps its place
 * in the struct and answers CE_FS_BUSY (see ce_fs.h).
 */
#include "ce_fs.h"
#include "p_util.h"

#define INVAL 0xFFFFFFFFUL
#define EOCV  0x0FFFFFFFUL
#define EEND  (-100)            /* internal: the directory chain ends */

#define SC_NAME 0               /* scan: for f->comp */
#define SC_SFN  1               /* for the 8.3 name f->nsfn */
#define SC_ANY  2               /* for any entry but "." and ".." */

#define NS_LOSS 0x01u           /* FatFs' flags of create_name */
#define NS_LFN  0x02u
#define NS_BODY 0x08u
#define NS_EXT  0x10u

#define FD_NONE 0               /* feed(): nothing (a long-name part, a label) */
#define FD_FREE 1               /* a deleted entry */
#define FD_END  2               /* the end marker */
#define FD_ENT  3               /* a complete entry: f->nm, f->sn, f->ent */

static const unsigned char zero512[512] = {0};
static const unsigned char lfn_ofs[13] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};

static p_u32 rd16(const unsigned char *p)
{
    return ce_rd16le(p);
}

static p_u32 rd32(const unsigned char *p)
{
    return p_load_u32le(p);
}

int ce_fs_fresult(int r)
{
    switch (r) {
    case CE_FS_OK:        return 0;
    case CE_FS_EIO:       return 1;     /* FR_DISK_ERR */
    case CE_FS_EBAD:      return 2;     /* FR_INT_ERR */
    case CE_FS_ENOENT:    return 4;     /* FR_NO_FILE */
    case CE_FS_ENOTDIR:   return 5;     /* FR_NO_PATH */
    case CE_FS_ENAME:     return 6;     /* FR_INVALID_NAME */
    case CE_FS_EFULL:
    case CE_FS_EISDIR:
    case CE_FS_ENOTEMPTY: return 7;     /* FR_DENIED */
    case CE_FS_EEXIST:    return 8;     /* FR_EXIST */
    case CE_FS_EMODE:     return 9;     /* FR_INVALID_OBJECT */
    case CE_FS_ESTATE:    return 12;    /* FR_NOT_ENABLED */
    case CE_FS_ENOFS:     return 13;    /* FR_NO_FILESYSTEM */
    case CE_FS_EPARAM:    return 14;    /* FR_MKFS_ABORTED */
    default:              return 19;    /* FR_INVALID_PARAMETER */
    }
}

/* a block callback's answer as 0, CE_FS_BUSY or CE_FS_EIO */
static int bio(int r)
{
    if (r == 0)
        return 0;
    return r == CE_FS_BUSY ? CE_FS_BUSY : CE_FS_EIO;
}

/* an operation that ended (not busy) leaves no place behind */
static int end_op(ce_fs *f, int r)
{
    if (r != CE_FS_BUSY) {
        f->st = 0;
        f->sub = 0;
        f->a_u = f->b_u = f->c_u = 0;
        f->a_i = 0;
        f->al_st = 0;
        f->al_i = 0;
        f->fc_st = 0;
        f->fc_cnt = 0;
        f->ex_st = 0;
        f->ex_i = 0;
        f->sc_st = 0;
        f->sc_proc = 0;
        f->wk_st = 0;
        f->cr_st = 0;
        f->cr_seq = 0;
        f->cr_k = 0;
    }
    return r;
}

/* ---------------------------------------------------------------- windows */

/* write back the directory window */
static int win_flush(ce_fs *f)
{
    int r;

    if (!f->w_dirty)
        return 0;
    r = bio(f->wr(f->ctx, f->w_lba, f->w));
    if (r == CE_FS_BUSY)
        return r;
    f->w_dirty = 0;
    if (r) {
        f->w_lba = INVAL;
        return r;
    }
    return 0;
}

/* The window holds sector lba. A dirty one is written first. Both steps can be repeated
   after CE_FS_BUSY: a written window is clean, a read one is not yet taken over. */
static int win_get(ce_fs *f, p_u32 lba)
{
    int r;

    if (f->w_lba == lba)
        return 0;
    r = win_flush(f);
    if (r)
        return r;
    f->w_lba = INVAL;
    r = bio(f->rd(f->ctx, lba, f->w));
    if (r)
        return r;
    f->w_lba = lba;
    return 0;
}

static int fat_flush(ce_fs *f)
{
    int r;

    if (!f->fb_dirty)
        return 0;
    while (f->fb_i < f->nfats) {
        r = bio(f->wr(f->ctx, f->fb_lba + (p_u32)f->fb_i * f->fat_sz, f->fb));
        if (r) {
            if (r != CE_FS_BUSY) {
                f->fb_i = 0;
                f->fb_dirty = 0;
                f->fb_lba = INVAL;
            }
            return r;
        }
        f->fb_i++;
    }
    f->fb_i = 0;
    f->fb_dirty = 0;
    return 0;
}

static int fat_load(ce_fs *f, p_u32 clus, int *off)
{
    p_u32 eps = f->fat16 ? 256u : 128u;
    p_u32 lba = f->fat0 + clus / eps;
    int r;

    *off = (int)(clus % eps) * (f->fat16 ? 2 : 4);
    if (lba == f->fb_lba)
        return 0;
    r = fat_flush(f);
    if (r)
        return r;
    f->fb_lba = INVAL;                  /* the buffer is being replaced */
    r = bio(f->rd(f->ctx, lba, f->fb));
    if (r)
        return r;
    f->fb_lba = lba;
    return 0;
}

/* the entry of cluster clus; a FAT16 end of chain reads as 0x0FFFFFFF */
static int fat_get(ce_fs *f, p_u32 clus, p_u32 *v)
{
    int off, r = fat_load(f, clus, &off);
    p_u32 x;

    if (r)
        return r;
    if (f->fat16) {
        x = rd16(f->fb + off);
        *v = x >= 0xFFF8u ? EOCV : (x == 0xFFF7u ? 0x0FFFFFF7UL : x);
    } else {
        *v = rd32(f->fb + off) & 0x0FFFFFFFUL;
    }
    return 0;
}

/* The entry is changed once the sector is loaded and nothing after that can be busy, so
   a call that was busy and is repeated changes it once. */
static int fat_set(ce_fs *f, p_u32 clus, p_u32 v)
{
    int off, r = fat_load(f, clus, &off);

    if (r)
        return r;
    if (f->fat16) {
        ce_wr16le(f->fb + off, v >= 0x0FFFFFF8UL ? 0xFFFFu : (v & 0xFFFFu));
    } else {
        /* the top four bits are reserved: keep them */
        v = (rd32(f->fb + off) & 0xF0000000UL) | (v & 0x0FFFFFFFUL);
        p_store_u32le(f->fb + off, v);
    }
    f->fb_dirty = 1;
    return 0;
}

static int clus_ok(const ce_fs *f, p_u32 c)
{
    return c >= 2u && c < f->nclus + 2u;
}

static p_u32 clus_lba(const ce_fs *f, p_u32 c)
{
    return f->data0 + (c - 2u) * (p_u32)f->spc;
}

/* A free cluster, marked end of chain and linked after `prev` (0: none). al_st: 0 looking
   (al_i clusters tried), 1 marking al_c, 2 linking it after prev, 3 done. */
static int alloc(ce_fs *f, p_u32 prev, p_u32 *out)
{
    p_u32 c, v;
    int r;

    for (;;) {
        if (f->al_st == 0) {
            if (f->al_i >= f->nclus)
                return CE_FS_EFULL;
            c = f->free_hint + f->al_i;
            if (c >= f->nclus + 2u)
                c -= f->nclus;
            r = fat_get(f, c, &v);
            if (r)
                return r;
            if (v != 0u) {
                f->al_i++;
                continue;
            }
            f->al_c = c;
            f->al_st = 1;
        }
        if (f->al_st == 1) {
            r = fat_set(f, f->al_c, EOCV);
            if (r)
                return r;
            f->al_st = prev ? 2 : 3;
        }
        if (f->al_st == 2) {
            r = fat_set(f, prev, f->al_c);
            if (r)
                return r;
            f->al_st = 3;
        }
        f->free_hint = f->al_c + 1u;
        if (f->free_hint >= f->nclus + 2u)
            f->free_hint = 2;
        *out = f->al_c;
        f->al_st = 0;
        f->al_i = 0;
        return 0;
    }
}

/* Free the chain starting at c (nothing when c is not a cluster). fc_st 0 reading the
   next link of fc_c, 1 clearing it. */
static int free_chain(ce_fs *f, p_u32 c)
{
    int r;

    if (f->fc_st == 0 && f->fc_cnt == 0u)
        f->fc_c = c;
    for (;;) {
        if (!clus_ok(f, f->fc_c))
            break;
        if (f->fc_st == 0) {
            r = fat_get(f, f->fc_c, &f->fc_n);
            if (r)
                return r;
            if (f->fc_n == 0u || ++f->fc_cnt > f->nclus)
                return CE_FS_EBAD;       /* a free cluster in a chain, or a loop */
            f->fc_st = 1;
        }
        r = fat_set(f, f->fc_c, 0);
        if (r)
            return r;
        if (f->fc_c < f->free_hint)
            f->free_hint = f->fc_c;
        f->fc_c = f->fc_n;
        f->fc_st = 0;
    }
    f->fc_st = 0;
    f->fc_cnt = 0;
    return 0;
}

/* zero all sectors of cluster c; ex_i counts those done */
static int zero_clus(ce_fs *f, p_u32 c)
{
    p_u32 lba0 = clus_lba(f, c);
    int r;

    /* the data window must not keep stale sectors of what is about to be a directory */
    if (f->w_lba != INVAL && f->w_lba >= lba0 && f->w_lba < lba0 + (p_u32)f->spc) {
        f->w_dirty = 0;
        f->w_lba = INVAL;
    }
    while (f->ex_i < (p_u32)f->spc) {
        r = bio(f->wr(f->ctx, lba0 + f->ex_i, zero512));
        if (r)
            return r;
        f->ex_i++;
    }
    f->ex_i = 0;
    return 0;
}

/* ---------------------------------------------------------------- directory positions */

static void di_first(const ce_fs *f, ce_fs_di *d, p_u32 start)
{
    if (start == 0u && !f->fat16)
        start = f->root;                /* the FAT32 root directory is a cluster chain */
    d->start = start;
    d->clus = start;
    d->sec = 0;
    d->idx = 0;
    d->walked = 0;
    d->lba = start ? clus_lba(f, start) : f->root_lba;
}

/* Step to the next entry. extend: at the end of the chain give the directory a new zeroed
   cluster. Answers EEND at the end (extend: CE_FS_EFULL in the fixed FAT16 root). Nothing
   is changed until the step has everything it needs, so a repeat after BUSY is safe. */
static int di_next(ce_fs *f, ce_fs_di *d, int extend)
{
    p_u32 nx, nsec;
    int r;

    if (d->idx + 1 < 16) {
        d->idx++;
        return 0;
    }
    nsec = d->clus ? (p_u32)f->spc : f->root_secs;
    if (d->sec + 1u < nsec) {
        d->sec++;
        d->idx = 0;
        d->lba++;
        return 0;
    }
    if (d->clus == 0u)
        return extend ? CE_FS_EFULL : EEND;
    if (f->ex_st == 0) {
        r = fat_get(f, d->clus, &nx);
        if (r)
            return r;
        if (clus_ok(f, nx)) {
            if (d->walked + 1u > f->nclus)
                return CE_FS_EBAD;
            d->walked++;
            d->clus = nx;
            d->sec = 0;
            d->idx = 0;
            d->lba = clus_lba(f, nx);
            return 0;
        }
        if (nx < 0x0FFFFFF8UL)
            return CE_FS_EBAD;          /* free, bad or out of the volume */
        if (!extend)
            return EEND;
        f->ex_st = 1;
    }
    if (f->ex_st == 1) {
        r = alloc(f, d->clus, &f->ex_c);
        if (r)
            return r;
        f->ex_i = 0;
        f->ex_st = 2;
    }
    r = zero_clus(f, f->ex_c);
    if (r)
        return r;
    d->walked++;
    d->clus = f->ex_c;
    d->sec = 0;
    d->idx = 0;
    d->lba = clus_lba(f, f->ex_c);
    f->ex_st = 0;
    return 0;
}

/* ---------------------------------------------------------------- names */

static int up(int c)
{
    return (c >= 'a' && c <= 'z') ? c - 32 : c;
}

static int is_lo(int c)
{
    return (c >= 'a' && c <= 'z');
}

static int is_hi(int c)
{
    return (c >= 'A' && c <= 'Z');
}

/* ASCII case-insensitive equality */
static int name_eq(const char *a, const char *b)
{
    while (*a && *b) {
        if (up((unsigned char)*a) != up((unsigned char)*b))
            return 0;
        a++;
        b++;
    }
    return *a == *b;
}

static unsigned char sum_sfn(const unsigned char *e)
{
    unsigned char sum = 0;
    int n;

    for (n = 0; n < 11; n++)
        sum = (unsigned char)(((sum >> 1) | (sum << 7)) + e[n]);
    return sum;
}

/* the 8.3 name of an entry as "name.ext", with NT's lower-case flags applied */
static void sfn_text(const unsigned char *e, char *out)
{
    int i, n = 0, last;
    unsigned char c;

    last = 7;
    while (last >= 0 && e[last] == ' ')
        last--;
    for (i = 0; i <= last; i++) {
        c = e[i];
        if (i == 0 && c == 0x05u)
            c = 0xE5u;
        if ((e[12] & NS_BODY) && c >= 'A' && c <= 'Z')
            c = (unsigned char)(c + 32u);
        out[n++] = c < 128u ? (char)c : '?';
    }
    last = 10;
    while (last >= 8 && e[last] == ' ')
        last--;
    if (last >= 8) {
        out[n++] = '.';
        for (i = 8; i <= last; i++) {
            c = e[i];
            if ((e[12] & NS_EXT) && c >= 'A' && c <= 'Z')
                c = (unsigned char)(c + 32u);
            out[n++] = c < 128u ? (char)c : '?';
        }
    }
    out[n] = 0;
}

/* Take one directory entry in. Long-name parts are collected until the short entry that
   closes the set; that one answers FD_ENT with the name in f->nm (the long name when it
   is whole and its checksum fits, else the 8.3 name), the 8.3 name in f->sn, the entry in
   f->ent, and the first entry of the set in f->grp (f->grp_n entries). d: where e is. */
static int feed(ce_fs *f, const unsigned char *e, const ce_fs_di *d)
{
    unsigned c = e[0];
    unsigned ord;
    int i;
    p_u32 base, ch;

    if (c == 0u)
        return FD_END;
    if (c == 0xE5u) {
        f->lfn_exp = 0;
        f->lfn_have = 0;
        return FD_FREE;
    }
    if ((e[11] & 0x3Fu) == 0x0Fu) {
        ord = c & 0x3Fu;
        if (c & 0x40u) {
            if (ord == 0u || ord > 20u) {
                f->lfn_exp = 0;
                f->lfn_have = 0;
                return FD_NONE;
            }
            f->lfn_exp = (int)ord;
            f->lfn_ck = e[13];
            f->lfn_ovf = 0;
            f->lfn_have = 0;
            for (i = 0; i <= CE_FS_NAME; i++)
                f->lfn[i] = 0;
            f->grp = *d;
            f->grp_n = (int)ord + 1;
        } else if (f->lfn_exp != 0 && (int)ord == f->lfn_exp - 1 && e[13] == f->lfn_ck) {
            f->lfn_exp = (int)ord;
        } else {
            f->lfn_exp = 0;
            f->lfn_have = 0;
            return FD_NONE;
        }
        base = (ord - 1u) * 13u;
        for (i = 0; i < 13; i++) {
            ch = rd16(e + lfn_ofs[i]);
            if (ch == 0u)
                break;
            if (ch == 0xFFFFu)
                continue;
            if (base + (p_u32)i < (p_u32)CE_FS_NAME)
                f->lfn[base + (p_u32)i] = (ch < 128u) ? (char)ch : '?';
            else
                f->lfn_ovf = 1;
        }
        if (ord == 1u) {
            f->lfn_have = 1;
            f->lfn_exp = 0;
        }
        return FD_NONE;
    }
    if (e[11] & 0x08u) {                /* the volume label */
        f->lfn_exp = 0;
        f->lfn_have = 0;
        return FD_NONE;
    }
    sfn_text(e, f->sn);
    if (f->lfn_have && !f->lfn_ovf && sum_sfn(e) == f->lfn_ck) {
        for (i = 0; i <= CE_FS_NAME; i++)
            f->nm[i] = f->lfn[i];
        f->nm[CE_FS_NAME] = 0;
    } else {
        for (i = 0; i < 14; i++)
            f->nm[i] = f->sn[i];
        f->grp = *d;
        f->grp_n = 1;
    }
    f->lfn_have = 0;
    f->lfn_exp = 0;
    for (i = 0; i < 32; i++)
        f->ent[i] = e[i];
    return FD_ENT;
}

/* Look through the directory starting at cluster f->sc_dir (0 root) for the name f->comp
   (SC_NAME), the 8.3 name f->nsfn (SC_SFN) or anything (SC_ANY). sc_need > 0 also looks
   for that many free slots in a row: they start at f->fr, f->fr_ext says the run begins
   after the last entry of a full directory. A hit leaves sc_found, f->ent, f->ent_di
   (its place), f->grp, f->grp_n. sc_st 0 start, 1 running. */
static int scan(ce_fs *f)
{
    int r, k;
    const unsigned char *e;

    if (f->sc_st == 0) {
        di_first(f, &f->di, f->sc_dir);
        f->sc_found = 0;
        f->fr_cnt = 0;
        f->fr_ext = 0;
        f->fr_lock = 0;
        f->lfn_exp = 0;
        f->lfn_have = 0;
        f->sc_proc = 0;
        f->sc_st = 1;
    }
    for (;;) {
        r = win_get(f, f->di.lba);
        if (r)
            return r;
        if (!f->sc_proc) {
            e = f->w + 32 * f->di.idx;
            k = feed(f, e, &f->di);
            if (k == FD_END) {
                if (f->sc_need && !f->fr_lock) {
                    if (f->fr_cnt == 0)
                        f->fr = f->di;
                    f->fr_cnt = f->sc_need;     /* the rest of the directory is free */
                    f->fr_lock = 1;
                }
                break;
            }
            if (k == FD_FREE) {
                if (f->sc_need && !f->fr_lock) {
                    if (f->fr_cnt == 0)
                        f->fr = f->di;
                    if (++f->fr_cnt >= f->sc_need)
                        f->fr_lock = 1;         /* the first run that is long enough */
                }
            } else {
                if (f->sc_need && !f->fr_lock)
                    f->fr_cnt = 0;
                if (k == FD_ENT) {
                    int hit = 0;
                    if (f->sc_mode == SC_NAME)
                        hit = name_eq(f->nm, f->comp) || name_eq(f->sn, f->comp);
                    else if (f->sc_mode == SC_SFN)
                        hit = 1;
                    else
                        hit = !(f->sn[0] == '.' && (f->sn[1] == 0 || (f->sn[1] == '.' && f->sn[2] == 0)));
                    if (hit && f->sc_mode == SC_SFN) {
                        int i;
                        for (i = 0; i < 11; i++)
                            if (f->ent[i] != f->nsfn[i])
                                hit = 0;
                    }
                    if (hit) {
                        f->ent_di = f->di;
                        f->sc_found = 1;
                        f->sc_st = 0;
                        f->sc_proc = 0;
                        return 0;
                    }
                }
            }
            f->sc_proc = 1;
        }
        r = di_next(f, &f->di, 0);
        if (r == EEND) {
            if (f->sc_need && !f->fr_lock) {
                if (f->fr_cnt == 0) {
                    f->fr = f->di;
                    f->fr_ext = 1;
                }
                f->fr_cnt = f->sc_need;
                f->fr_lock = 1;
            }
            break;
        }
        if (r)
            return r;
        f->sc_proc = 0;
    }
    f->sc_st = 0;
    f->sc_proc = 0;
    return 0;
}

/* FatFs' gen_numname: the numbered 8.3 name for sequence seq of the long name lfn */
static void gen_numname(unsigned char *dst, const unsigned char *src, const char *lfn, p_u32 seq)
{
    unsigned char ns[8], c;
    unsigned i, j;

    for (i = 0; i < 11; i++)
        dst[i] = src[i];
    if (seq > 5u) {                     /* many collisions: a hash of the long name */
        p_u32 wc, sreg = seq;
        while (*lfn) {
            wc = (unsigned char)*lfn++;
            for (i = 0; i < 16; i++) {
                sreg = (sreg << 1) + (wc & 1u);
                wc >>= 1;
                if (sreg & 0x10000UL)
                    sreg ^= 0x11021UL;
            }
        }
        seq = sreg & 0xFFFFu;
    }
    i = 7;
    do {
        c = (unsigned char)((seq % 16u) + '0');
        seq /= 16u;
        if (c > '9')
            c = (unsigned char)(c + 7u);
        ns[i--] = c;
    } while (i && seq);
    ns[i] = '~';
    for (j = 0; j < i && dst[j] != ' '; j++)
        ;
    do {
        if (i < 8u) {
            dst[j++] = ns[i++];
        } else {
            dst[j++] = ' ';
        }
    } while (j < 8u);
}

/* FatFs' create_name for the component in f->comp (already without trailing dots and
   spaces): the 8.3 form in f->sfn and the flags in f->wk_nt (NS_*) */
static void make_sfn(ce_fs *f)
{
    unsigned si, di, i, ni, b = 0, cf = 0;
    int wc;
    const char *lfn = f->comp;

    di = 0;
    while (lfn[di])
        di++;
    for (i = 0; i < 11; i++)
        f->sfn[i] = ' ';
    for (si = 0; lfn[si] == ' '; si++)
        ;
    if (si > 0u || lfn[si] == '.')
        cf |= NS_LOSS | NS_LFN;
    while (di > 0u && lfn[di - 1u] != '.')
        di--;
    i = 0;
    ni = 8;
    for (;;) {
        wc = (unsigned char)lfn[si++];
        if (wc == 0)
            break;
        if (wc == ' ' || (wc == '.' && si != di)) {
            cf |= NS_LOSS | NS_LFN;
            continue;
        }
        if (i >= ni || si == di) {
            if (ni == 11) {
                cf |= NS_LOSS | NS_LFN;
                break;
            }
            if (si != di)
                cf |= NS_LOSS | NS_LFN;
            if (si > di)
                break;
            si = di;
            i = 8;
            ni = 11;
            b <<= 2;
            continue;
        }
        if (wc == '+' || wc == ',' || wc == ';' || wc == '=' || wc == '[' || wc == ']') {
            wc = '_';
            cf |= NS_LOSS | NS_LFN;
        } else {
            if (is_hi(wc))
                b |= 2u;
            if (is_lo(wc)) {
                b |= 1u;
                wc -= 32;
            }
        }
        f->sfn[i++] = (unsigned char)wc;
    }
    if (f->sfn[0] == 0xE5u)
        f->sfn[0] = 0x05u;
    if (ni == 8u)
        b <<= 2;
    if ((b & 0x0Cu) == 0x0Cu || (b & 0x03u) == 0x03u)
        cf |= NS_LFN;
    if (!(cf & NS_LFN)) {
        if (b & 0x01u)
            cf |= NS_EXT;
        if (b & 0x04u)
            cf |= NS_BODY;
    }
    f->wk_nt = (unsigned char)cf;
}

/* the next path component into f->comp. Answers 0 (got one; wk_last says if it is the
   last), 1 (no component at all: the root), or a negative error. */
static int wk_parse(ce_fs *f)
{
    const char *p = f->path;
    p_u32 i = f->wk_p;
    unsigned n = 0;
    unsigned char c;

    while (p[i] == '/')
        i++;
    if (p[i] == 0)
        return 1;
    while (p[i] != 0 && p[i] != '/') {
        c = (unsigned char)p[i];
        if (c < 0x20u || c >= 0x7Fu || c == '*' || c == ':' || c == '<' || c == '>' || c == '|' ||
            c == '"' || c == '?' || c == '\\')
            return CE_FS_ENAME;
        if (n >= (unsigned)CE_FS_NAME)
            return CE_FS_ENAME;
        f->comp[n++] = (char)c;
        i++;
    }
    while (n > 0u && (f->comp[n - 1u] == ' ' || f->comp[n - 1u] == '.'))
        n--;                            /* FatFs snips trailing spaces and dots */
    f->comp[n] = 0;
    if (n == 0u)
        return CE_FS_ENAME;
    while (p[i] == '/')
        i++;
    f->wk_p = i;
    f->wk_last = p[i] == 0;
    return 0;
}

static p_u32 ent_clus(const ce_fs *f, const unsigned char *e)
{
    return rd16(e + 26) | (f->fat16 ? 0u : (rd16(e + 20) << 16));
}

/* Resolve f->path. Directories on the way are searched; the last component is searched
   too (sc_found and the rest as scan leaves them), with free slots when wk_create. It
   ends with 0, f->wk_root = 1 for a path with no component, f->wk_dir the directory
   holding the last component. */
static int walk(ce_fs *f)
{
    int r;

    if (f->wk_st == 0) {
        f->wk_p = 0;
        f->wk_dir = 0;
        f->wk_root = 1;
        f->wk_st = 1;
    }
    for (;;) {
        if (f->wk_st == 1) {
            r = wk_parse(f);
            if (r == 1) {
                f->wk_st = 0;
                f->sc_found = 0;
                return 0;
            }
            if (r)
                return r;
            f->wk_root = 0;
            f->sc_dir = f->wk_dir;
            f->sc_mode = SC_NAME;
            f->sc_need = 0;
            f->sc_st = 0;
            if (f->wk_last && f->wk_create) {
                make_sfn(f);
                f->wk_nlfn = 0;
                while (f->comp[f->wk_nlfn])
                    f->wk_nlfn++;
                f->wk_nlfn = (f->wk_nlfn + 12) / 13;
                f->wk_need = (f->wk_nt & NS_LFN) ? f->wk_nlfn + 1 : 1;
                f->sc_need = f->wk_need;
            }
            f->wk_st = 2;
        }
        r = scan(f);
        if (r)
            return r;
        if (!f->wk_last) {
            if (!f->sc_found)
                return CE_FS_ENOENT;
            if (!(f->ent[11] & CE_FS_AM_DIR))
                return CE_FS_ENOTDIR;
            f->wk_dir = ent_clus(f, f->ent);
            f->wk_st = 1;
            continue;
        }
        f->wk_st = 0;
        return 0;
    }
}

/* Write the entry set for f->comp (found absent by walk with wk_create): numbered 8.3
   name when needed, long-name entries, the short entry with attribute attr and first
   cluster first. Leaves f->ent_di at the short entry. cr_st 0 numbering, 1 scanning for
   the name, 2 writing. */
static int ent_create(ce_fs *f, unsigned attr, p_u32 first)
{
    int r, i, nent = f->wk_need;
    unsigned char *e;
    unsigned ord, ci, k;
    unsigned char sum;

    if (f->cr_st == 0) {
        f->cr_seq = 0;
        f->cr_k = 0;
        if (f->wk_nt & NS_LOSS) {
            f->cr_seq = 1;
            gen_numname(f->nsfn, f->sfn, f->comp, 1);
            f->cr_st = 1;
        } else {
            for (i = 0; i < 11; i++)
                f->nsfn[i] = f->sfn[i];
            f->cr_st = 3;
        }
    }
    while (f->cr_st == 1) {
        f->sc_dir = f->wk_dir;
        f->sc_mode = SC_SFN;
        f->sc_need = nent;
        r = scan(f);
        if (r)
            return r;
        if (!f->sc_found) {
            f->cr_st = 3;
            break;
        }
        if (++f->cr_seq >= 100)
            return CE_FS_EFULL;
        gen_numname(f->nsfn, f->sfn, f->comp, (p_u32)f->cr_seq);
    }
    if (f->cr_st == 3) {
        f->di2 = f->fr;
        f->cr_k = 0;
        f->cr_st = f->fr_ext ? 4 : 5;
    }
    if (f->cr_st == 4) {
        r = di_next(f, &f->di2, 1);
        if (r)
            return r == EEND ? CE_FS_EFULL : r;
        f->cr_st = 5;
    }
    sum = sum_sfn(f->nsfn);
    for (;;) {
        r = win_get(f, f->di2.lba);
        if (r)
            return r;
        e = f->w + 32 * f->di2.idx;
        for (i = 0; i < 32; i++)
            e[i] = 0;
        k = (unsigned)f->cr_k;
        if ((f->wk_nt & NS_LFN) && k < (unsigned)f->wk_nlfn) {
            /* a long-name entry, the highest part first (put_lfn) */
            int done = 0;
            ord = (unsigned)f->wk_nlfn - k;
            ci = (ord - 1u) * 13u;
            e[11] = 0x0Fu;
            e[13] = sum;
            for (i = 0; i < 13; i++) {
                p_u32 chr;
                if (done)
                    chr = 0xFFFFu;
                else
                    chr = (unsigned char)f->comp[ci++];
                ce_wr16le(e + lfn_ofs[i], chr);
                if (chr == 0u)
                    done = 1;
            }
            if (done || f->comp[ci] == 0)
                ord |= 0x40u;
            e[0] = (unsigned char)ord;
        } else {
            for (i = 0; i < 11; i++)
                e[i] = f->nsfn[i];
            e[11] = (unsigned char)attr;
            e[12] = (unsigned char)(f->wk_nt & (NS_BODY | NS_EXT));
            ce_wr16le(e + 14, f->time);
            ce_wr16le(e + 16, f->date);          /* the access date stays 0, as in FatFs */
            ce_wr16le(e + 20, (first >> 16) & 0xFFFFu);
            ce_wr16le(e + 22, f->time);
            ce_wr16le(e + 24, f->date);
            ce_wr16le(e + 26, first & 0xFFFFu);
        }
        f->w_dirty = 1;
        if (f->cr_k == nent - 1) {
            f->ent_di = f->di2;
            break;
        }
        r = di_next(f, &f->di2, 1);
        if (r)
            return r == EEND ? CE_FS_EFULL : r;
        f->cr_k++;
    }
    f->cr_st = 0;
    return 0;
}

/* ---------------------------------------------------------------- mount */

static int is_bpb(const unsigned char *b)
{
    return ce_rd16le(b + 11) == 512u && b[13] != 0u && (b[13] & (b[13] - 1u)) == 0u &&
           ce_rd16le(b + 14) != 0u && (b[16] == 1u || b[16] == 2u);
}

/* st: 1 reading sector 0, 2 reading the partition's first sector */
static int mount_step(ce_fs *f)
{
    unsigned char *b = f->w;
    p_u32 rsvd, tot, rent, dsec;
    int r;

    if (f->st == 0) {
        f->mounted = 0;
        f->gen++;
        f->dir_open = 0;
        f->fb_lba = INVAL;
        f->fb_dirty = 0;
        f->fb_i = 0;
        f->w_lba = INVAL;
        f->w_dirty = 0;
        f->st = 1;
    }
    if (f->st == 1) {
        r = bio(f->rd(f->ctx, 0, b));
        if (r)
            return r;
        if (b[510] != 0x55u || b[511] != 0xAAu)
            return CE_FS_ENOFS;
        f->part = 0;
        f->st = 3;
        if (!is_bpb(b)) {
            int i;
            /* MBR: the first FAT16 or FAT32 partition */
            for (i = 0; i < 4; i++) {
                unsigned t = b[446 + 16 * i + 4];
                if (t == 0x04u || t == 0x06u || t == 0x0Eu || t == 0x0Bu || t == 0x0Cu) {
                    f->part = rd32(b + 446 + 16 * i + 8);
                    break;
                }
            }
            if (i == 4 || f->part == 0u)
                return CE_FS_ENOFS;
            f->st = 2;
        }
    }
    if (f->st == 2) {
        r = bio(f->rd(f->ctx, f->part, b));
        if (r)
            return r;
        if (!is_bpb(b) || b[510] != 0x55u || b[511] != 0xAAu)
            return CE_FS_ENOFS;
    }
    f->spc = b[13];
    rsvd = rd16(b + 14);
    f->nfats = b[16];
    rent = rd16(b + 17);
    tot = rd16(b + 19) ? rd16(b + 19) : rd32(b + 32);
    f->fat_sz = rd16(b + 22) ? rd16(b + 22) : rd32(b + 36);
    f->root_secs = (rent * 32u + 511u) / 512u;
    f->fat0 = f->part + rsvd;
    f->root_lba = f->fat0 + (p_u32)f->nfats * f->fat_sz;
    f->data0 = f->root_lba + f->root_secs;
    if (f->fat_sz == 0u || tot <= f->data0 - f->part)
        return CE_FS_ENOFS;
    dsec = tot - (f->data0 - f->part);
    f->nclus = dsec / (p_u32)f->spc;
    if (f->nclus <= 4085u)
        return CE_FS_ENOFS;             /* FAT12: not supported (FatFs' MAX_FAT12) */
    if (f->nclus <= 65525u) {           /* FatFs' MAX_FAT16: one more than the spec allows */
        f->fat16 = 1;
        if (rent == 0u)
            return CE_FS_ENOFS;
        f->root = 0;
        if (f->nclus > f->fat_sz * 256u - 2u)
            f->nclus = f->fat_sz * 256u - 2u;
    } else {
        f->fat16 = 0;
        f->root = rd32(b + 44);
        if (rent != 0u)
            return CE_FS_ENOFS;
        f->root_secs = 0;
        if (f->nclus > f->fat_sz * 128u - 2u)
            f->nclus = f->fat_sz * 128u - 2u;
        if (!clus_ok(f, f->root))
            return CE_FS_ENOFS;
    }
    f->free_hint = 2;
    f->mounted = 1;
    return CE_FS_OK;
}

int ce_fs_mount(ce_fs *f, ce_blk_rd rd, ce_blk_wr wr, void *ctx)
{
    if (f->st == 0) {
        f->rd = rd;
        f->wr = wr;
        f->ctx = ctx;
        if (f->date == 0u)
            f->date = (p_u16)((46u << 9) | (1u << 5) | 1u);        /* 2026-01-01 */
    }
    return end_op(f, mount_step(f));
}

void ce_fs_unmount(ce_fs *f)
{
    f->mounted = 0;
    f->gen++;                           /* handles of this mount are stale from now on */
    f->dir_open = 0;
    f->w_dirty = 0;
    f->w_lba = INVAL;
    f->fb_dirty = 0;
    f->fb_lba = INVAL;
    f->fb_i = 0;
    (void)end_op(f, 0);
}

/* ---------------------------------------------------------------- files */

/* A handle works only on the mount it was opened on: after ce_fs_unmount, ce_fs_mkfs or
   a new mount it must not touch the card (it may belong to the PC by now, or be
   reformatted). Deviation from FatFs, where f_unmount invalidates the open files too. */
static int stale(const ce_fs *f, const ce_fs_file *fl)
{
    return !f->mounted || fl->gen != f->gen;
}

/* Write fbuf at the file's current sector, allocating its cluster when needed (sub 0),
   then writing (sub 1). The cluster is taken over only when the allocation is complete. */
static int put_sector(ce_fs *f)
{
    ce_fs_file *fl = f->fp;
    int r;
    p_u32 c;

    if (f->sub == 0) {
        if (fl->cur == 0u) {
            r = alloc(f, 0, &c);
            if (r)
                return r;
            fl->cur = c;
            fl->first = c;
            fl->sec = 0;
        } else if (fl->sec == f->spc) {
            r = alloc(f, fl->cur, &c);
            if (r)
                return r;
            fl->cur = c;
            fl->sec = 0;
        }
        f->sub = 1;
    }
    r = bio(f->wr(f->ctx, clus_lba(f, fl->cur) + (p_u32)fl->sec, fl->fbuf));
    if (r)
        return r;
    f->sub = 0;
    return 0;
}

static void file_init(ce_fs *f, int mode)
{
    ce_fs_file *fl = f->fp;

    fl->mode = mode;
    fl->gen = f->gen;
    fl->cur = 0;
    fl->sec = 0;
    fl->fill = 0;
    fl->pos = 0;
    fl->elba = f->ent_di.lba;
    fl->eoff = 32 * f->ent_di.idx;
}

/* st: 1 walking, 2 freeing an old file's clusters, 3 clearing its entry, 4 creating */
static int open_step(ce_fs *f, ce_fs_file *fl, const char *path, int mode)
{
    int r;
    unsigned char *e;

    if (!f->mounted)
        return CE_FS_ESTATE;
    if (f->st == 0) {
        if (fl->mode)
            return CE_FS_ESTATE;
        if (mode != CE_FS_READ && mode != CE_FS_WRITE)
            return CE_FS_EPARAM;
        f->fp = fl;
        f->path = path;
        f->wk_create = mode == CE_FS_WRITE;
        f->st = 1;
    }
    if (f->st == 1) {
        r = walk(f);
        if (r)
            return r;
        if (f->wk_root)
            return CE_FS_EISDIR;
        if (f->sc_found) {
            if (f->ent[11] & CE_FS_AM_DIR)
                return CE_FS_EISDIR;
            if (mode == CE_FS_READ) {
                fl->first = ent_clus(f, f->ent);
                fl->size = rd32(f->ent + 28);
                file_init(f, CE_FS_READ);
                return CE_FS_OK;
            }
            f->a_u = ent_clus(f, f->ent);
            f->st = 2;
        } else {
            if (mode == CE_FS_READ)
                return CE_FS_ENOENT;
            f->st = 4;
        }
    }
    if (f->st == 2) {
        r = free_chain(f, f->a_u);
        if (r)
            return r;
        f->st = 3;
    }
    if (f->st == 3) {
        r = win_get(f, f->ent_di.lba);
        if (r)
            return r;
        e = f->w + 32 * f->ent_di.idx;
        ce_wr16le(e + 20, 0);
        ce_wr16le(e + 26, 0);
        p_store_u32le(e + 28, 0);
        f->w_dirty = 1;
        fl->first = 0;
        fl->size = 0;
        file_init(f, CE_FS_WRITE);
        return CE_FS_OK;
    }
    r = ent_create(f, CE_FS_AM_ARC, 0);
    if (r)
        return r;
    fl->first = 0;
    fl->size = 0;
    file_init(f, CE_FS_WRITE);
    return CE_FS_OK;
}

int ce_fs_open(ce_fs *f, ce_fs_file *fl, const char *path, int mode)
{
    return end_op(f, open_step(f, fl, path, mode));
}

static int read_step(ce_fs *f, ce_fs_file *fl, unsigned char *buf, p_u32 n, p_u32 *got)
{
    int r;
    p_u32 off, k, nx, i;

    if (fl->mode != CE_FS_READ || stale(f, fl))
        return CE_FS_ESTATE;
    while (f->a_u < n && fl->pos < fl->size) {
        if (!fl->fill) {
            if (fl->cur == 0u) {
                if (!clus_ok(f, fl->first))
                    return CE_FS_EBAD;
                fl->cur = fl->first;
                fl->sec = 0;
            } else if (fl->sec >= f->spc) {
                r = fat_get(f, fl->cur, &nx);
                if (r)
                    return r;
                if (!clus_ok(f, nx))
                    return CE_FS_EBAD;
                fl->cur = nx;
                fl->sec = 0;
            }
            r = bio(f->rd(f->ctx, clus_lba(f, fl->cur) + (p_u32)fl->sec, fl->fbuf));
            if (r)
                return r;
            fl->fill = 1;
        }
        off = fl->pos % 512u;
        k = 512u - off;
        if (k > n - f->a_u)
            k = n - f->a_u;
        if (k > fl->size - fl->pos)
            k = fl->size - fl->pos;
        for (i = 0; i < k; i++)
            buf[f->a_u + i] = fl->fbuf[off + i];
        fl->pos += k;
        f->a_u += k;
        if (off + k == 512u) {
            fl->sec++;
            fl->fill = 0;
        }
    }
    *got = f->a_u;
    return CE_FS_OK;
}

int ce_fs_read(ce_fs *f, ce_fs_file *fl, unsigned char *buf, p_u32 n, p_u32 *got)
{
    return end_op(f, read_step(f, fl, buf, n, got));
}

/* sub 0: positioning at the start; a_u: clusters still to follow */
static int seek_step(ce_fs *f, ce_fs_file *fl, p_u32 pos)
{
    p_u32 nx, hop;
    int r;

    if (fl->mode != CE_FS_READ || stale(f, fl))
        return CE_FS_ESTATE;
    if (pos > fl->size)
        pos = fl->size;
    if (pos == 0u) {
        fl->cur = 0;
        fl->sec = 0;
        fl->pos = 0;
        fl->fill = 0;
        return CE_FS_OK;
    }
    if (f->st == 0) {
        if (!clus_ok(f, fl->first))
            return CE_FS_EBAD;
        f->b_u = fl->first;
        f->a_u = (pos - 1u) / ((p_u32)f->spc * 512u);       /* clusters to follow */
        f->st = 1;
    }
    hop = f->a_u;
    while (hop > 0u) {
        r = fat_get(f, f->b_u, &nx);
        if (r)
            return r;
        if (!clus_ok(f, nx))
            return CE_FS_EBAD;
        f->b_u = nx;
        f->a_u = --hop;
    }
    fl->cur = f->b_u;
    fl->sec = (int)(((pos - 1u) % ((p_u32)f->spc * 512u)) / 512u);
    if (pos % 512u == 0u)
        fl->sec++;
    fl->pos = pos;
    fl->fill = 0;
    return CE_FS_OK;
}

int ce_fs_seek(ce_fs *f, ce_fs_file *fl, p_u32 pos)
{
    return end_op(f, seek_step(f, fl, pos));
}

static int write_step(ce_fs *f, ce_fs_file *fl, const unsigned char *p, p_u32 n)
{
    int r = CE_FS_OK;

    if (fl->mode != CE_FS_WRITE || stale(f, fl))
        return CE_FS_ESTATE;
    if (f->a_u == 0u && n > 0xFFFFFFFFUL - fl->size)
        return CE_FS_EFULL;            /* a file is at most 4 GB - 1 */
    f->fp = fl;
    for (;;) {
        if (fl->fill == 512) {
            r = put_sector(f);
            if (r)
                break;
            fl->sec++;
            fl->fill = 0;
        }
        if (f->a_u >= n)
            break;
        {
            p_u32 i, k = 512u - (p_u32)fl->fill;
            if (k > n - f->a_u)
                k = n - f->a_u;
            for (i = 0; i < k; i++)
                fl->fbuf[fl->fill + (int)i] = p[f->a_u + i];
            fl->fill += (int)k;
            fl->size += k;
            f->a_u += k;
        }
    }
    return r;
}

int ce_fs_write(ce_fs *f, ce_fs_file *fl, const unsigned char *p, p_u32 n)
{
    return end_op(f, write_step(f, fl, p, n));
}

/* st: 1 writing the partial sector, 2 flushing the FAT, 3 updating the entry, 4 writing it */
static int sync_step(ce_fs *f, ce_fs_file *fl)
{
    int r, i;
    unsigned char *e;

    if (fl->mode != CE_FS_WRITE)
        return fl->mode ? CE_FS_OK : CE_FS_ESTATE;
    if (stale(f, fl))
        return CE_FS_ESTATE;
    if (f->st == 0) {
        f->fp = fl;
        f->st = 1;
    }
    if (f->st == 1) {
        if (fl->fill > 0) {
            for (i = fl->fill; i < 512; i++)
                fl->fbuf[i] = 0;
            r = put_sector(f);          /* rewritten when it fills */
            if (r)
                return r;
        }
        f->st = 2;
    }
    if (f->st == 2) {
        r = fat_flush(f);
        if (r)
            return r;
        f->st = 3;
    }
    if (f->st == 3) {
        r = win_get(f, fl->elba);
        if (r)
            return r;
        e = f->w + fl->eoff;
        ce_wr16le(e + 20, (fl->first >> 16) & 0xFFFFu);
        ce_wr16le(e + 26, fl->first & 0xFFFFu);
        p_store_u32le(e + 28, fl->size);
        ce_wr16le(e + 22, f->time);
        ce_wr16le(e + 24, f->date);
        f->w_dirty = 1;
        f->st = 4;
    }
    return win_flush(f);
}

int ce_fs_sync(ce_fs *f, ce_fs_file *fl)
{
    return end_op(f, sync_step(f, fl));
}

int ce_fs_close(ce_fs *f, ce_fs_file *fl)
{
    int r;

    if (fl->mode && stale(f, fl)) {
        fl->mode = 0;                   /* the mount is gone: drop the handle, write nothing */
        return end_op(f, CE_FS_ESTATE);
    }
    if (fl->mode == CE_FS_READ) {
        fl->mode = 0;
        return CE_FS_OK;
    }
    r = end_op(f, sync_step(f, fl));
    if (r != CE_FS_BUSY)
        fl->mode = 0;       /* closed, or failed: the file is not kept open either way */
    return r;
}

p_u32 ce_fs_size(const ce_fs_file *fl)
{
    return fl->mode ? fl->size : 0u;
}

p_u32 ce_fs_tell(const ce_fs_file *fl)
{
    if (fl->mode == CE_FS_READ)
        return fl->pos;
    return fl->mode ? fl->size : 0u;
}

int ce_fs_flush(ce_fs *f)
{
    int r = win_flush(f);

    if (r)
        return r;
    return fat_flush(f);
}

/* ---------------------------------------------------------------- names and directories */

/* st: 1 walking, 2 checking a directory is empty, 3 marking the entries deleted, 4 writing
   them out, 5 freeing the clusters, 6 writing the FAT. di2/a_i keep the set of entries,
   a_u the cluster. As FatFs' f_unlink the entries go first (dir_remove) and the chain
   after (remove_chain): a power cut in between only leaks clusters, it never leaves a
   live entry that points at free ones. A read-only entry is refused (FR_DENIED). */
static int unlink_step(ce_fs *f, const char *path)
{
    int r;
    unsigned char *e;

    if (!f->mounted)
        return CE_FS_ESTATE;
    if (f->st == 0) {
        f->path = path;
        f->wk_create = 0;
        f->st = 1;
    }
    if (f->st == 1) {
        r = walk(f);
        if (r)
            return r;
        if (f->wk_root)
            return CE_FS_ENAME;
        if (!f->sc_found)
            return CE_FS_ENOENT;
        if (f->ent[11] & CE_FS_AM_RDO)
            return CE_FS_EISDIR;        /* FR_DENIED: read-only */
        f->a_u = ent_clus(f, f->ent);
        f->di2 = f->grp;
        f->a_i = f->grp_n;
        f->b_u = (f->ent[11] & CE_FS_AM_DIR) ? 1u : 0u;
        f->st = f->b_u ? 2 : 3;
        f->sc_st = 0;
        f->cr_k = 0;
    }
    if (f->st == 2) {
        f->sc_dir = f->a_u;
        f->sc_mode = SC_ANY;
        f->sc_need = 0;
        r = scan(f);
        if (r)
            return r;
        if (f->sc_found)
            return CE_FS_ENOTEMPTY;
        f->cr_k = 0;
        f->st = 3;
    }
    if (f->st == 3) {
        for (;;) {
            r = win_get(f, f->di2.lba);
            if (r)
                return r;
            e = f->w + 32 * f->di2.idx;
            e[0] = 0xE5u;
            f->w_dirty = 1;
            if (f->cr_k == f->a_i - 1)
                break;
            r = di_next(f, &f->di2, 0);
            if (r)
                return r == EEND ? CE_FS_EBAD : r;
            f->cr_k++;
        }
        f->st = 4;
    }
    if (f->st == 4) {
        r = win_flush(f);
        if (r)
            return r;
        f->st = 5;
    }
    if (f->st == 5) {
        r = free_chain(f, f->a_u);
        if (r)
            return r;
        f->st = 6;
    }
    return fat_flush(f);
}

int ce_fs_unlink(ce_fs *f, const char *path)
{
    return end_op(f, unlink_step(f, path));
}

/* st: 1 walking, 2 allocating the cluster, 3 clearing it, 4 its "." and ".." entries,
   5 the entry in the parent, 6 writing out */
static int mkdir_step(ce_fs *f, const char *path)
{
    int r, i;
    unsigned char *e;
    p_u32 parent;

    if (!f->mounted)
        return CE_FS_ESTATE;
    if (f->st == 0) {
        f->path = path;
        f->wk_create = 1;
        f->st = 1;
    }
    if (f->st == 1) {
        r = walk(f);
        if (r)
            return r;
        if (f->wk_root)
            return CE_FS_OK;
        if (f->sc_found)
            return (f->ent[11] & CE_FS_AM_DIR) ? CE_FS_OK : CE_FS_EEXIST;
        f->st = 2;
    }
    if (f->st == 2) {
        r = alloc(f, 0, &f->a_u);
        if (r)
            return r;
        f->ex_i = 0;
        f->st = 3;
    }
    if (f->st == 3) {
        r = zero_clus(f, f->a_u);
        if (r)
            return r;
        f->st = 4;
    }
    if (f->st == 4) {
        r = win_get(f, clus_lba(f, f->a_u));
        if (r)
            return r;
        parent = f->wk_dir;
        if (parent == f->root)
            parent = 0;
        for (i = 0; i < 64; i++)
            f->w[i] = 0;
        for (i = 0; i < 11; i++) {
            f->w[i] = ' ';
            f->w[32 + i] = ' ';
        }
        f->w[0] = '.';
        f->w[32] = '.';
        f->w[33] = '.';
        for (i = 0; i < 2; i++) {
            e = f->w + 32 * i;
            e[11] = CE_FS_AM_DIR;
            ce_wr16le(e + 22, f->time);          /* like FatFs: the modified time only */
            ce_wr16le(e + 24, f->date);
            ce_wr16le(e + 20, (((i == 0) ? f->a_u : parent) >> 16) & 0xFFFFu);
            ce_wr16le(e + 26, ((i == 0) ? f->a_u : parent) & 0xFFFFu);
        }
        f->w_dirty = 1;
        f->st = 5;
    }
    if (f->st == 5) {
        r = ent_create(f, CE_FS_AM_DIR, f->a_u);
        if (r)
            return r;
        f->st = 6;
    }
    r = win_flush(f);
    if (r)
        return r;
    return fat_flush(f);
}

int ce_fs_mkdir(ce_fs *f, const char *path)
{
    return end_op(f, mkdir_step(f, path));
}

static void fill_info(const ce_fs *f, ce_fs_info *info)
{
    int i;

    for (i = 0; i <= CE_FS_NAME; i++)
        info->name[i] = f->nm[i];
    info->size = rd32(f->ent + 28);
    info->attr = f->ent[11];
    info->date = (p_u16)rd16(f->ent + 24);
    info->time = (p_u16)rd16(f->ent + 22);
}

static int stat_step(ce_fs *f, const char *path, ce_fs_info *info)
{
    int r;

    if (!f->mounted)
        return CE_FS_ESTATE;
    if (f->st == 0) {
        f->path = path;
        f->wk_create = 0;
        f->st = 1;
    }
    r = walk(f);
    if (r)
        return r;
    if (f->wk_root) {
        info->name[0] = 0;
        info->size = 0;
        info->attr = CE_FS_AM_DIR;
        info->date = f->date;
        info->time = f->time;
        return CE_FS_OK;
    }
    if (!f->sc_found)
        return CE_FS_ENOENT;
    fill_info(f, info);
    return CE_FS_OK;
}

int ce_fs_stat(ce_fs *f, const char *path, ce_fs_info *info)
{
    return end_op(f, stat_step(f, path, info));
}

static int opendir_step(ce_fs *f, const char *path)
{
    int r;

    if (!f->mounted)
        return CE_FS_ESTATE;
    if (f->st == 0) {
        f->path = path;
        f->wk_create = 0;
        f->dir_open = 0;
        f->st = 1;
    }
    r = walk(f);
    if (r)
        return r;
    if (f->wk_root) {
        di_first(f, &f->dr, 0);
    } else {
        if (!f->sc_found)
            return CE_FS_ENOENT;
        if (!(f->ent[11] & CE_FS_AM_DIR))
            return CE_FS_ENOTDIR;
        di_first(f, &f->dr, ent_clus(f, f->ent));
    }
    f->lfn_exp = 0;
    f->lfn_have = 0;
    f->dr_proc = 0;
    f->dir_open = 1;
    return CE_FS_OK;
}

int ce_fs_opendir(ce_fs *f, const char *path)
{
    return end_op(f, opendir_step(f, path));
}

void ce_fs_closedir(ce_fs *f)
{
    f->dir_open = 0;
}

int ce_fs_readdir(ce_fs *f, ce_fs_info *info)
{
    int r, k;

    if (!f->mounted || !f->dir_open)
        return CE_FS_ESTATE;
    info->name[0] = 0;
    info->size = 0;
    info->attr = 0;
    info->date = 0;
    info->time = 0;
    if (f->dir_open == 2)
        return CE_FS_OK;                /* at the end already */
    for (;;) {
        if (f->dr_proc) {
            r = di_next(f, &f->dr, 0);
            if (r == EEND) {
                f->dir_open = 2;
                return CE_FS_OK;
            }
            if (r)
                return r;
            f->dr_proc = 0;
        }
        r = win_get(f, f->dr.lba);
        if (r)
            return r;
        k = feed(f, f->w + 32 * f->dr.idx, &f->dr);
        if (k == FD_END) {
            f->dir_open = 2;
            return CE_FS_OK;
        }
        f->dr_proc = 1;
        if (k == FD_ENT && !(f->sn[0] == '.' && (f->sn[1] == 0 || (f->sn[1] == '.' && f->sn[2] == 0)))) {
            fill_info(f, info);
            return CE_FS_OK;
        }
    }
}

/* FatFs' pattern_match: '?' matches one character, '*' a run of them (4 levels deep) */
static int achar(const char **p)
{
    int c = (unsigned char)**p;

    if (c != 0)
        (*p)++;
    return up(c);
}

static int pat_match(const char *pat, const char *nam, unsigned skip, unsigned recur)
{
    const char *pptr, *nptr;
    int pchr, nchr;
    unsigned sk;

    while ((skip & 0xFFu) != 0u) {
        if (!achar(&nam))
            return 0;
        skip--;
    }
    if (*pat == 0 && skip)
        return 1;
    do {
        pptr = pat;
        nptr = nam;
        for (;;) {
            if (*pptr == '?' || *pptr == '*') {
                if (recur == 0u)
                    return 0;
                sk = 0;
                do {
                    if (*pptr++ == '?')
                        sk++;
                    else
                        sk |= 0x100u;
                } while (*pptr == '?' || *pptr == '*');
                if (pat_match(pptr, nptr, sk, recur - 1u))
                    return 1;
                nchr = (unsigned char)*nptr;
                break;
            }
            pchr = achar(&pptr);
            nchr = achar(&nptr);
            if (pchr != nchr)
                break;
            if (pchr == 0)
                return 1;
        }
        (void)achar(&nam);
    } while (skip && nchr);
    return 0;
}

int ce_fs_match(const char *name, const char *pattern)
{
    return pat_match(pattern, name, 0, 4);
}
