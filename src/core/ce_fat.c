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

int ce_fat_mount(ce_fat *f, ce_blk_rd rd, ce_blk_wr wr, void *ctx)
{
    unsigned char *b = f->buf;
    p_u32 part = 0, rsvd, tot;

    f->rd = rd;
    f->wr = wr;
    f->ctx = ctx;
    f->mounted = 0;
    f->open = 0;
    f->fat_lba = 0xFFFFFFFFUL;
    f->fat_dirty = 0;
    if (rd(ctx, 0, b))
        return CE_FAT_EIO;
    if (b[510] != 0x55u || b[511] != 0xAAu)
        return CE_FAT_ENOFS;
    if (!is_bpb(b)) {
        /* MBR: the first FAT32 partition */
        int i;
        for (i = 0; i < 4; i++) {
            unsigned t = b[446 + 16 * i + 4];
            if (t == 0x0Bu || t == 0x0Cu) {
                part = rd32(b + 446 + 16 * i + 8);
                break;
            }
        }
        if (i == 4)
            return CE_FAT_ENOFS;
        if (rd(ctx, part, b))
            return CE_FAT_EIO;
        if (!is_bpb(b) || b[510] != 0x55u || b[511] != 0xAAu)
            return CE_FAT_ENOFS;
    }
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

/* ---------------------------------------------------------------- FAT entries */

static int fat_flush(ce_fat *f)
{
    int i;
    if (!f->fat_dirty)
        return 0;
    for (i = 0; i < f->nfats; i++)
        if (f->wr(f->ctx, f->fat_lba + (p_u32)i * f->fat_sz, f->fat_buf))
            return CE_FAT_EIO;
    f->fat_dirty = 0;
    return 0;
}

static int fat_load(ce_fat *f, p_u32 clus, int *off)
{
    p_u32 lba = f->fat0 + clus / 128u;
    *off = (int)(clus % 128u) * 4;
    if (lba == f->fat_lba)
        return 0;
    if (fat_flush(f))
        return CE_FAT_EIO;
    if (f->rd(f->ctx, lba, f->fat_buf))
        return CE_FAT_EIO;
    f->fat_lba = lba;
    return 0;
}

static int fat_get(ce_fat *f, p_u32 clus, p_u32 *v)
{
    int off;
    if (fat_load(f, clus, &off))
        return CE_FAT_EIO;
    *v = rd32(f->fat_buf + off) & 0x0FFFFFFFUL;
    return 0;
}

static int fat_set(ce_fat *f, p_u32 clus, p_u32 v)
{
    int off;
    if (fat_load(f, clus, &off))
        return CE_FAT_EIO;
    /* the top four bits are reserved: keep them */
    v = (rd32(f->fat_buf + off) & 0xF0000000UL) | (v & 0x0FFFFFFFUL);
    p_store_u32le(f->fat_buf + off, v);
    f->fat_dirty = 1;
    return 0;
}

/* a free cluster, marked end of chain and linked after `prev` (0: none) */
static int alloc(ce_fat *f, p_u32 prev, p_u32 *out)
{
    p_u32 i, c, v;

    for (i = 0; i < f->nclus; i++) {
        c = f->free_hint + i;
        if (c >= f->nclus + 2u)
            c -= f->nclus;
        if (fat_get(f, c, &v))
            return CE_FAT_EIO;
        if (v == 0u) {
            if (fat_set(f, c, EOC))
                return CE_FAT_EIO;
            if (prev && fat_set(f, prev, c))
                return CE_FAT_EIO;
            f->free_hint = c + 1u;
            *out = c;
            return 0;
        }
    }
    return CE_FAT_EFULL;
}

static p_u32 clus_lba(const ce_fat *f, p_u32 c)
{
    return f->data0 + (c - 2u) * (p_u32)f->spc;
}

/* ---------------------------------------------------------------- directory */

static int lognum(const unsigned char *e)
{
    int i, n = 0;
    if (e[0] != 'L' || e[1] != 'O' || e[2] != 'G' || e[8] != 'M' || e[9] != 'L' || e[10] != 'G')
        return -1;
    for (i = 3; i < 8; i++) {
        if (e[i] < '0' || e[i] > '9')
            return -1;
        n = n * 10 + (e[i] - '0');
    }
    return n;
}

int ce_fat_create(ce_fat *f)
{
    unsigned char *b = f->buf;
    p_u32 c = f->root, next, lba = 0, slot_lba = 0, walked = 0;
    int s, i, n, hi = 0, slot_off = -1, end = 0;
    p_u32 num;

    if (!f->mounted)
        return CE_FAT_ESTATE;
    f->open = 0;
    /* walk the root directory: the highest LOG number and the first free entry */
    while (!end) {
        for (s = 0; s < f->spc && !end; s++) {
            lba = clus_lba(f, c) + (p_u32)s;
            if (f->rd(f->ctx, lba, b))
                return CE_FAT_EIO;
            for (i = 0; i < 512; i += 32) {
                if (b[i] == 0u) {
                    if (slot_off < 0) {
                        slot_lba = lba;
                        slot_off = i;
                    }
                    end = 1;
                    break;
                }
                if (b[i] == 0xE5u) {
                    if (slot_off < 0) {
                        slot_lba = lba;
                        slot_off = i;
                    }
                    continue;
                }
                n = lognum(b + i);
                if (n > hi)
                    hi = n;
            }
        }
        if (end)
            break;
        if (fat_get(f, c, &next))
            return CE_FAT_EIO;
        /* a damaged card: a chain that points past the volume, or loops (longer than
           the volume has clusters) is refused, not followed */
        if (++walked > f->nclus || (next >= f->nclus + 2u && next < 0x0FFFFFF8UL))
            return CE_FAT_ENOFS;
        if (next < 2u || next >= 0x0FFFFFF8UL) {
            if (slot_off >= 0)
                break;
            /* directory full: give it another cluster, zeroed */
            if (alloc(f, c, &next))
                return CE_FAT_EFULL;
            for (i = 0; i < 512; i++)
                b[i] = 0;
            for (s = 0; s < f->spc; s++)
                if (f->wr(f->ctx, clus_lba(f, next) + (p_u32)s, b))
                    return CE_FAT_EIO;
            if (fat_flush(f))
                return CE_FAT_EIO;
            slot_lba = clus_lba(f, next);
            slot_off = 0;
            break;
        }
        c = next;
    }
    if (hi >= 99999)
        return CE_FAT_EFULL;
    num = (p_u32)hi + 1u;

    /* the entry: name, archive attribute, a fixed date (no clock), size 0 */
    if (f->rd(f->ctx, slot_lba, b))
        return CE_FAT_EIO;
    for (i = 0; i < 32; i++)
        b[slot_off + i] = 0;
    b[slot_off + 0] = 'L';
    b[slot_off + 1] = 'O';
    b[slot_off + 2] = 'G';
    for (i = 7, n = (int)num; i >= 3; i--, n /= 10)
        b[slot_off + i] = (unsigned char)('0' + n % 10);
    b[slot_off + 8] = 'M';
    b[slot_off + 9] = 'L';
    b[slot_off + 10] = 'G';
    b[slot_off + 11] = 0x20u;
    ce_wr16le(b + slot_off + 16, (46u << 9) | (1u << 5) | 1u);    /* 2026-01-01 */
    ce_wr16le(b + slot_off + 18, (46u << 9) | (1u << 5) | 1u);
    ce_wr16le(b + slot_off + 24, (46u << 9) | (1u << 5) | 1u);
    if (f->wr(f->ctx, slot_lba, b))
        return CE_FAT_EIO;
    f->num = num;
    f->dir_lba = slot_lba;
    f->dir_off = slot_off;
    f->first = 0;
    f->cur = 0;
    f->size = 0;
    f->sec = 0;
    f->fill = 0;
    f->open = 1;
    return CE_FAT_OK;
}

/* ---------------------------------------------------------------- data */

/* write buf at the file's current sector (allocating its cluster when needed) */
static int put_sector(ce_fat *f)
{
    int r;
    if (f->cur == 0u) {
        r = alloc(f, 0, &f->cur);
        if (r)
            return r;
        f->first = f->cur;
        f->sec = 0;
    } else if (f->sec == f->spc) {
        r = alloc(f, f->cur, &f->cur);
        if (r)
            return r;
        f->sec = 0;
    }
    if (f->wr(f->ctx, clus_lba(f, f->cur) + (p_u32)f->sec, f->buf))
        return CE_FAT_EIO;
    return 0;
}

int ce_fat_write(ce_fat *f, const unsigned char *p, p_u32 n)
{
    int r;

    if (!f->open)
        return CE_FAT_ESTATE;
    while (n > 0u) {
        p_u32 k = 512u - (p_u32)f->fill;
        if (k > n)
            k = n;
        {
            p_u32 i;
            for (i = 0; i < k; i++)
                f->buf[f->fill + (int)i] = p[i];
        }
        f->fill += (int)k;
        f->size += k;
        p += k;
        n -= k;
        if (f->fill == 512) {
            r = put_sector(f);
            if (r)
                return r;
            f->sec++;
            f->fill = 0;
        }
    }
    return CE_FAT_OK;
}

int ce_fat_sync(ce_fat *f)
{
    int r, i;
    unsigned char sec[512];

    if (!f->open)
        return CE_FAT_ESTATE;
    if (f->fill > 0) {
        for (i = f->fill; i < 512; i++)
            f->buf[i] = 0;
        r = put_sector(f);              /* rewritten when it fills */
        if (r)
            return r;
    }
    if (fat_flush(f))
        return CE_FAT_EIO;
    if (f->rd(f->ctx, f->dir_lba, sec))
        return CE_FAT_EIO;
    ce_wr16le(sec + f->dir_off + 20, (f->first >> 16) & 0xFFFFu);
    ce_wr16le(sec + f->dir_off + 26, f->first & 0xFFFFu);
    p_store_u32le(sec + f->dir_off + 28, f->size);
    if (f->wr(f->ctx, f->dir_lba, sec))
        return CE_FAT_EIO;
    return CE_FAT_OK;
}
