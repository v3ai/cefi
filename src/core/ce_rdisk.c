/* ce_rdisk.c - a read-only FAT12 volume computed from files in memory (universal C).
 * Replaces rusEFI firmware/hw_layer/mass_storage/ramdisk_image(_compressed).h (a
 * pre-made, zlib-compressed FAT image produced by create_ini_image.sh with zip, 7z and
 * mkfs.fat) and compressed_block_device.cpp (its block-wise inflate, with uzlib), at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Deviation: no image; the sectors are computed,
 * and the .ini is packed sector by sector (ce_secz) instead of as one gzip stream, whose
 * window would need 32 KB of RAM. rusEFI's image holds the .ini inside a zip and some
 * .url files; cefi holds the .ini itself and whatever small files the board adds. */
#include <string.h>
#include "ce_rdisk.h"
#include "ce_secz.h"
#include "p_util.h"

#define SEC 512u
#define ROOT_SECTORS 2u
#define ROOT_ENTRIES 32u

static unsigned char upper(char c)
{
    return (unsigned char)((c >= 'a' && c <= 'z') ? c - 'a' + 'A' : c);
}

void ce_rdisk_init(ce_rdisk *d, const char *label, unsigned year, unsigned month, unsigned day)
{
    size_t i;

    memset(d, 0, sizeof(*d));
    memset(d->label, ' ', sizeof(d->label));
    for (i = 0; i < 11u && label && label[i] != '\0'; i++)
        d->label[i] = upper(label[i]);
    d->serial = 0xCEF10001UL;
    if (year < 1980u)
        year = 1980u;
    if (year > 2107u)
        year = 2107u;
    if (month < 1u || month > 12u)
        month = 1u;
    if (day < 1u || day > 31u)
        day = 1u;
    d->fdate = ((year - 1980u) << 9) | (month << 5) | day;
}

int ce_rdisk_add(ce_rdisk *d, const char *name, const unsigned char *data, p_u32 len)
{
    ce_rdisk_file *f;
    size_t i = 0, k = 0;
    p_u32 used;

    if (d->nf >= CE_RDISK_FILES || !name || !data)
        return 0;
    f = &d->f[d->nf];
    memset(f->name, ' ', 11);
    while (name[i] != '\0' && name[i] != '.') {
        if (k >= 8u)
            return 0;
        f->name[k++] = upper(name[i++]);
    }
    if (k == 0u)
        return 0;
    if (name[i] == '.') {
        i++;
        k = 8;
        while (name[i] != '\0') {
            if (k >= 11u || name[i] == '.')
                return 0;
            f->name[k++] = upper(name[i++]);
        }
    }
    /* FAT12 holds 4084 clusters at most (a volume with more is FAT16 by the cluster count,
       and the total-sectors field is 16 bits): refuse a file that would pass that */
    used = 0u;
    for (k = 0; k < (size_t)d->nf; k++)
        used += d->f[k].len / SEC + ((d->f[k].len % SEC) ? 1u : 0u);
    if (len / SEC + ((len % SEC) ? 1u : 0u) > CE_RDISK_MAXCLUS - used)
        return 0;
    f->data = data;
    f->len = len;
    f->zlen = 0u;
    d->nf++;
    return 1;
}

int ce_rdisk_add_packed(ce_rdisk *d, const char *name, const unsigned char *z, p_u32 zlen)
{
    p_u32 len = z ? ce_secz_len(z, zlen) : 0xFFFFFFFFUL;

    if (len == 0xFFFFFFFFUL || !ce_rdisk_add(d, name, z, len))
        return 0;
    d->f[d->nf - 1].zlen = zlen;
    return 1;
}

void ce_rdisk_close(ce_rdisk *d)
{
    int i;
    p_u32 c = 2u, ncl, fat_bytes;

    for (i = 0; i < d->nf; i++) {
        ce_rdisk_file *f = &d->f[i];

        ncl = f->len / SEC + ((f->len % SEC) ? 1u : 0u);
        f->nclus = ncl;
        f->first = ncl ? c : 0u;
        c += ncl;
    }
    d->clusters = c - 2u;
    /* pad the volume to the minimum size; the FAT size depends on the cluster count and
       the padding on the FAT size. FAT12 holds up to 4084 clusters (1.9 MB here). */
    for (;;) {
        d->fatsz = 1u;
        fat_bytes = ((d->clusters + 2u) * 3u + 1u) / 2u;
        while (d->fatsz * SEC < fat_bytes)
            d->fatsz++;
        d->total = 1u + 2u * d->fatsz + ROOT_SECTORS + d->clusters;
        if (d->total >= CE_RDISK_MINSEC)
            break;
        d->clusters += CE_RDISK_MINSEC - d->total;
    }
    d->root0 = 1u + 2u * d->fatsz;
    d->data0 = d->root0 + ROOT_SECTORS;
}

p_u32 ce_rdisk_blocks(const ce_rdisk *d)
{
    return d->total;
}

/* the FAT entry of cluster c: end of chain, next cluster, or free */
static p_u32 fat_entry(const ce_rdisk *d, p_u32 c)
{
    int i;

    if (c == 0u)
        return 0xFF8u;                         /* media descriptor */
    if (c == 1u)
        return 0xFFFu;
    for (i = 0; i < d->nf; i++) {
        const ce_rdisk_file *f = &d->f[i];

        if (f->nclus != 0u && c >= f->first && c < f->first + f->nclus)
            return c + 1u == f->first + f->nclus ? 0xFFFu : c + 1u;
    }
    return 0u;
}

static void put_fat(const ce_rdisk *d, unsigned char *buf, p_u32 sector)
{
    p_u32 g, pos, byte0 = sector * SEC;
    p_u32 e0, e1;

    /* byte b of the FAT belongs to the 3-byte group b/3 holding entries 2g and 2g+1 */
    for (pos = 0; pos < SEC; pos++) {
        p_u32 b = byte0 + pos;

        g = b / 3u;
        e0 = fat_entry(d, 2u * g);
        e1 = fat_entry(d, 2u * g + 1u);
        switch (b % 3u) {
        case 0u:
            buf[pos] = (unsigned char)(e0 & 0xFFu);
            break;
        case 1u:
            buf[pos] = (unsigned char)(((e0 >> 8) & 0x0Fu) | ((e1 & 0x0Fu) << 4));
            break;
        default:
            buf[pos] = (unsigned char)((e1 >> 4) & 0xFFu);
            break;
        }
    }
}

static void put_dir(const ce_rdisk *d, unsigned char *buf, p_u32 sector)
{
    p_u32 e, idx;

    for (e = 0; e < SEC / 32u; e++) {
        unsigned char *p = buf + 32u * e;

        idx = sector * (SEC / 32u) + e;     /* entry 0 is the label, 1.. the files */
        if (idx == 0u) {
            memcpy(p, d->label, 11);
            p[11] = 0x08u;
            ce_wr16le(p + 22, 0);
            ce_wr16le(p + 24, d->fdate);
        } else if (idx - 1u < (p_u32)d->nf) {
            const ce_rdisk_file *f = &d->f[idx - 1u];

            memcpy(p, f->name, 11);
            p[11] = 0x01u;                  /* read only */
            ce_wr16le(p + 16, d->fdate);    /* created */
            ce_wr16le(p + 18, d->fdate);    /* accessed */
            ce_wr16le(p + 24, d->fdate);    /* written */
            ce_wr16le(p + 26, f->first);
            p_store_u32le(p + 28, f->len);
        }
    }
}

int ce_rdisk_read(void *ctx, p_u32 lba, unsigned char *buf)
{
    const ce_rdisk *d = (const ce_rdisk *)ctx;
    int i;

    memset(buf, 0, SEC);
    if (lba >= d->total)
        return -1;
    if (lba == 0u) {
        buf[0] = 0xEBu;
        buf[1] = 0x3Cu;
        buf[2] = 0x90u;
        memcpy(buf + 3, "CEFI    ", 8);
        ce_wr16le(buf + 11, SEC);
        buf[13] = 1u;                       /* sectors per cluster */
        ce_wr16le(buf + 14, 1u);            /* reserved sectors */
        buf[16] = 2u;                       /* FATs */
        ce_wr16le(buf + 17, ROOT_ENTRIES);
        ce_wr16le(buf + 19, d->total);
        buf[21] = 0xF8u;                    /* fixed disk */
        ce_wr16le(buf + 22, d->fatsz);
        ce_wr16le(buf + 24, 32u);           /* sectors per track, heads: nominal */
        ce_wr16le(buf + 26, 64u);
        buf[36] = 0x80u;
        buf[38] = 0x29u;
        p_store_u32le(buf + 39, d->serial);
        memcpy(buf + 43, d->label, 11);
        memcpy(buf + 54, "FAT12   ", 8);
        buf[510] = 0x55u;
        buf[511] = 0xAAu;
        return 0;
    }
    if (lba < d->root0) {
        put_fat(d, buf, (lba - 1u) % d->fatsz);   /* both FATs are the same */
        return 0;
    }
    if (lba < d->data0) {
        put_dir(d, buf, lba - d->root0);
        return 0;
    }
    {
        p_u32 c = lba - d->data0 + 2u;

        for (i = 0; i < d->nf; i++) {
            const ce_rdisk_file *f = &d->f[i];

            if (f->nclus != 0u && c >= f->first && c < f->first + f->nclus) {
                p_u32 off = (c - f->first) * SEC, n = f->len - off;

                if (f->zlen != 0u)
                    return ce_secz_read(f->data, f->zlen, c - f->first, buf) < 0 ? -1 : 0;
                if (n > SEC)
                    n = SEC;
                memcpy(buf, f->data + off, n);
                break;
            }
        }
    }
    return 0;
}
