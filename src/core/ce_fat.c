/* ce_fat.c - minimal FAT32 appender (universal C). See ce_fat.h. */
#include "ce_fat.h"
#include "p_util.h"

#define EOC 0x0FFFFFFFUL

static p_u32 rd32(const unsigned char *p)
{
    return p_load_u32le(p);
}

static int is_bpb(const unsigned char *b)
{
    return (b[0] == 0xEBu || b[0] == 0xE9u) && ce_rd16le(b + 11) == 512u && b[13] != 0u &&
           ce_rd16le(b + 22) == 0u && rd32(b + 36) != 0u;
}

/* Every operation is a short chain of block transfers. One that is not finished leaves
   its place in f->st (and the helpers' own places below) and answers CE_FAT_BUSY; the
   next call with the same arguments carries on from there. A helper answering CE_FAT_BUSY
   is passed up unchanged, and any other nonzero answer is an error. */

/* a block callback's answer as 0, CE_FAT_BUSY or CE_FAT_EIO */
static int bio(int r)
{
    if (r == 0)
        return 0;
    return r == CE_FAT_BUSY ? CE_FAT_BUSY : CE_FAT_EIO;
}

/* an operation that ended (not busy) leaves no place behind */
static int finish(ce_fat *f, int r)
{
    if (r != CE_FAT_BUSY) {
        f->st = 0;
        f->fl_i = 0;
        f->al_st = 0;
        f->al_i = 0;
        f->ps = 0;
        f->wpos = 0;
    }
    return r;
}

static int mount_step(ce_fat *f)
{
    unsigned char *b = f->buf;
    p_u32 part, rsvd, tot;
    int r;

    if (f->st == 0) {
        f->mounted = 0;
        f->open = 0;
        f->fat_lba = 0xFFFFFFFFUL;
        f->fat_dirty = 0;
        f->st = 1;
    }
    if (f->st == 1) {
        r = bio(f->rd(f->ctx, 0, b));
        if (r)
            return r;
        if (b[510] != 0x55u || b[511] != 0xAAu)
            return CE_FAT_ENOFS;
        f->mt_part = 0;
        f->st = 3;
        if (!is_bpb(b)) {
            /* MBR: the first FAT32 partition */
            int i;
            for (i = 0; i < 4; i++) {
                unsigned t = b[446 + 16 * i + 4];
                if (t == 0x0Bu || t == 0x0Cu) {
                    f->mt_part = rd32(b + 446 + 16 * i + 8);
                    break;
                }
            }
            if (i == 4)
                return CE_FAT_ENOFS;
            f->st = 2;
        }
    }
    if (f->st == 2) {
        r = bio(f->rd(f->ctx, f->mt_part, b));
        if (r)
            return r;
        if (!is_bpb(b) || b[510] != 0x55u || b[511] != 0xAAu)
            return CE_FAT_ENOFS;
    }
    part = f->mt_part;
    f->spc = b[13];
    rsvd = ce_rd16le(b + 14);
    f->nfats = b[16] ? b[16] : 1;
    tot = ce_rd16le(b + 19) ? ce_rd16le(b + 19) : rd32(b + 32);
    f->fat_sz = rd32(b + 36);
    f->root = rd32(b + 44);
    f->fat0 = part + rsvd;
    f->data0 = f->fat0 + (p_u32)f->nfats * f->fat_sz;
    if (tot <= f->data0 - part)
        return CE_FAT_ENOFS;
    f->nclus = (tot - (f->data0 - part)) / (p_u32)f->spc;
    if (f->nclus > f->fat_sz * 128u - 2u)
        f->nclus = f->fat_sz * 128u - 2u;
    if (f->root < 2u || f->root >= f->nclus + 2u)
        return CE_FAT_ENOFS;
    f->free_hint = 2;
    f->mounted = 1;
    return CE_FAT_OK;
}

int ce_fat_mount(ce_fat *f, ce_blk_rd rd, ce_blk_wr wr, void *ctx)
{
    f->rd = rd;
    f->wr = wr;
    f->ctx = ctx;
    return finish(f, mount_step(f));
}

/* ---------------------------------------------------------------- FAT entries */

static int fat_flush(ce_fat *f)
{
    int r;

    if (!f->fat_dirty)
        return 0;
    while (f->fl_i < f->nfats) {
        r = bio(f->wr(f->ctx, f->fat_lba + (p_u32)f->fl_i * f->fat_sz, f->fat_buf));
        if (r)
            return r;
        f->fl_i++;
    }
    f->fl_i = 0;
    f->fat_dirty = 0;
    return 0;
}

static int fat_load(ce_fat *f, p_u32 clus, int *off)
{
    p_u32 lba = f->fat0 + clus / 128u;
    int r;

    *off = (int)(clus % 128u) * 4;
    if (lba == f->fat_lba)
        return 0;
    r = fat_flush(f);
    if (r)
        return r;
    f->fat_lba = 0xFFFFFFFFUL;          /* the buffer is being replaced */
    r = bio(f->rd(f->ctx, lba, f->fat_buf));
    if (r)
        return r;
    f->fat_lba = lba;
    return 0;
}

static int fat_get(ce_fat *f, p_u32 clus, p_u32 *v)
{
    int off, r = fat_load(f, clus, &off);

    if (r)
        return r;
    *v = rd32(f->fat_buf + off) & 0x0FFFFFFFUL;
    return 0;
}

/* The entry is changed once the sector is loaded and nothing after that can be busy, so
   a call that was busy and is repeated changes it once. */
static int fat_set(ce_fat *f, p_u32 clus, p_u32 v)
{
    int off, r = fat_load(f, clus, &off);

    if (r)
        return r;
    /* the top four bits are reserved: keep them */
    v = (rd32(f->fat_buf + off) & 0xF0000000UL) | (v & 0x0FFFFFFFUL);
    p_store_u32le(f->fat_buf + off, v);
    f->fat_dirty = 1;
    return 0;
}

/* A free cluster, marked end of chain and linked after `prev` (0: none). al_st: 0 looking
   (al_i clusters tried), 1 marking al_c, 2 linking it after prev. */
static int alloc(ce_fat *f, p_u32 prev, p_u32 *out)
{
    p_u32 c, v;
    int r;

    for (;;) {
        if (f->al_st == 0) {
            if (f->al_i >= f->nclus)
                return CE_FAT_EFULL;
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
            r = fat_set(f, f->al_c, EOC);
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
        *out = f->al_c;
        f->al_st = 0;
        f->al_i = 0;
        return 0;
    }
}

static p_u32 clus_lba(const ce_fat *f, p_u32 c)
{
    return f->data0 + (c - 2u) * (p_u32)f->spc;
}

/* ---------------------------------------------------------------- directory */

static int lognum(const unsigned char *e)
{
    int i, n = 0;
    /* any extension counts (LOG00001.MLG, .TTH, .TTB): one number space for all logs */
    if (e[0] != 'L' || e[1] != 'O' || e[2] != 'G' || e[11] == 0x0Fu)
        return -1;
    for (i = 3; i < 8; i++) {
        if (e[i] < '0' || e[i] > '9')
            return -1;
        n = n * 10 + (e[i] - '0');
    }
    return n;
}

/* st: 1 reading directory sector cr_s of cluster cr_c, 2 reading the next cluster of the
   chain, 3 allocating a cluster for a full directory, 4 clearing its sectors, 5 flushing
   the FAT, 6 reading the entry's sector, 7 writing it */
static int create_step(ce_fat *f)
{
    unsigned char *b = f->buf;
    int i, n, r, end;
    p_u32 num, lba;

    if (!f->mounted)
        return CE_FAT_ESTATE;
    if (f->st == 0) {
        f->open = 0;
        f->cr_c = f->root;
        f->cr_walked = 0;
        f->cr_hi = 0;
        f->cr_slot_off = -1;
        f->cr_s = 0;
        f->st = 1;
    }
    /* walk the root directory: the highest LOG number and the first free entry */
    for (;;) {
        if (f->st == 1) {
            end = 0;
            lba = clus_lba(f, f->cr_c) + (p_u32)f->cr_s;
            r = bio(f->rd(f->ctx, lba, b));
            if (r)
                return r;
            for (i = 0; i < 512; i += 32) {
                if (b[i] == 0u) {
                    if (f->cr_slot_off < 0) {
                        f->cr_slot_lba = lba;
                        f->cr_slot_off = i;
                    }
                    end = 1;
                    break;
                }
                if (b[i] == 0xE5u) {
                    if (f->cr_slot_off < 0) {
                        f->cr_slot_lba = lba;
                        f->cr_slot_off = i;
                    }
                    continue;
                }
                n = lognum(b + i);
                if (n > f->cr_hi)
                    f->cr_hi = n;
            }
            f->cr_s++;
            if (end)
                f->st = 6;
            else if (f->cr_s >= f->spc)
                f->st = 2;
        }
        if (f->st == 2) {
            r = fat_get(f, f->cr_c, &f->cr_next);
            if (r)
                return r;
            /* a damaged card: a chain that points past the volume, or loops (longer than
               the volume has clusters) is refused, not followed */
            if (++f->cr_walked > f->nclus ||
                (f->cr_next >= f->nclus + 2u && f->cr_next < 0x0FFFFFF8UL))
                return CE_FAT_ENOFS;
            if (f->cr_next < 2u || f->cr_next >= 0x0FFFFFF8UL) {
                /* the chain ends: use a free entry seen, or give the directory another
                   cluster, zeroed */
                f->st = f->cr_slot_off >= 0 ? 6 : 3;
            } else {
                f->cr_c = f->cr_next;
                f->cr_s = 0;
                f->st = 1;
            }
        }
        if (f->st != 1 && f->st != 2)
            break;
    }
    if (f->st == 3) {
        r = alloc(f, f->cr_c, &f->cr_next);
        if (r)
            return r;
        for (i = 0; i < 512; i++)
            b[i] = 0;
        f->cr_s = 0;
        f->st = 4;
    }
    if (f->st == 4) {
        while (f->cr_s < f->spc) {
            r = bio(f->wr(f->ctx, clus_lba(f, f->cr_next) + (p_u32)f->cr_s, b));
            if (r)
                return r;
            f->cr_s++;
        }
        f->st = 5;
    }
    if (f->st == 5) {
        r = fat_flush(f);
        if (r)
            return r;
        f->cr_slot_lba = clus_lba(f, f->cr_next);
        f->cr_slot_off = 0;
        f->st = 6;
    }
    if (f->st == 6) {
        if (f->cr_hi >= 99999)
            return CE_FAT_EFULL;
        /* the entry: name, archive attribute, a fixed date (no clock), size 0 */
        r = bio(f->rd(f->ctx, f->cr_slot_lba, b));
        if (r)
            return r;
        num = (p_u32)f->cr_hi + 1u;
        for (i = 0; i < 32; i++)
            b[f->cr_slot_off + i] = 0;
        b[f->cr_slot_off + 0] = 'L';
        b[f->cr_slot_off + 1] = 'O';
        b[f->cr_slot_off + 2] = 'G';
        for (i = 7, n = (int)num; i >= 3; i--, n /= 10)
            b[f->cr_slot_off + i] = (unsigned char)('0' + n % 10);
        for (i = 0; i < 3; i++)
            b[f->cr_slot_off + 8 + i] = (unsigned char)(f->ext[i] ? f->ext[i] : "MLG"[i]);
        b[f->cr_slot_off + 11] = 0x20u;
        ce_wr16le(b + f->cr_slot_off + 16, (46u << 9) | (1u << 5) | 1u);    /* 2026-01-01 */
        ce_wr16le(b + f->cr_slot_off + 18, (46u << 9) | (1u << 5) | 1u);
        ce_wr16le(b + f->cr_slot_off + 24, (46u << 9) | (1u << 5) | 1u);
        f->num = num;
        f->st = 7;
    }
    r = bio(f->wr(f->ctx, f->cr_slot_lba, b));
    if (r)
        return r;
    f->dir_lba = f->cr_slot_lba;
    f->dir_off = f->cr_slot_off;
    f->first = 0;
    f->cur = 0;
    f->size = 0;
    f->sec = 0;
    f->fill = 0;
    f->open = 1;
    return CE_FAT_OK;
}

int ce_fat_create(ce_fat *f)
{
    return finish(f, create_step(f));
}

/* ---------------------------------------------------------------- data */

/* Write buf at the file's current sector, allocating its cluster when needed (ps 0), then
   writing (ps 1). The cluster is taken over only when the allocation is complete. */
static int put_sector(ce_fat *f)
{
    int r;
    p_u32 c;

    if (f->ps == 0) {
        if (f->cur == 0u) {
            r = alloc(f, 0, &c);
            if (r)
                return r;
            f->cur = c;
            f->first = c;
            f->sec = 0;
        } else if (f->sec == f->spc) {
            r = alloc(f, f->cur, &c);
            if (r)
                return r;
            f->cur = c;
            f->sec = 0;
        }
        f->ps = 1;
    }
    r = bio(f->wr(f->ctx, clus_lba(f, f->cur) + (p_u32)f->sec, f->buf));
    if (r)
        return r;
    f->ps = 0;
    return 0;
}

int ce_fat_write(ce_fat *f, const unsigned char *p, p_u32 n)
{
    int r = CE_FAT_OK;

    if (!f->open)
        return CE_FAT_ESTATE;
    for (;;) {
        if (f->fill == 512) {
            r = put_sector(f);
            if (r)
                break;
            f->sec++;
            f->fill = 0;
        }
        if (f->wpos >= n)
            break;
        {
            p_u32 i, k = 512u - (p_u32)f->fill;
            if (k > n - f->wpos)
                k = n - f->wpos;
            for (i = 0; i < k; i++)
                f->buf[f->fill + (int)i] = p[f->wpos + i];
            f->fill += (int)k;
            f->size += k;
            f->wpos += k;
        }
    }
    return finish(f, r);
}

/* st: 1 writing the partial sector, 2 flushing the FAT, 3 reading the directory sector,
   4 writing it */
static int sync_step(ce_fat *f)
{
    int r, i;

    if (!f->open)
        return CE_FAT_ESTATE;
    if (f->st == 0)
        f->st = 1;
    if (f->st == 1) {
        if (f->fill > 0) {
            for (i = f->fill; i < 512; i++)
                f->buf[i] = 0;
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
        r = bio(f->rd(f->ctx, f->dir_lba, f->tmp));
        if (r)
            return r;
        ce_wr16le(f->tmp + f->dir_off + 20, (f->first >> 16) & 0xFFFFu);
        ce_wr16le(f->tmp + f->dir_off + 26, f->first & 0xFFFFu);
        p_store_u32le(f->tmp + f->dir_off + 28, f->size);
        f->st = 4;
    }
    r = bio(f->wr(f->ctx, f->dir_lba, f->tmp));
    if (r)
        return r;
    return CE_FAT_OK;
}

int ce_fat_sync(ce_fat *f)
{
    return finish(f, sync_step(f));
}
