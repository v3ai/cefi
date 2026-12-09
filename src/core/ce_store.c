/* ce_store.c - the tune in flash: a log of CRC-checked records (universal C). */
#include <string.h>
#include "ce_store.h"
#include "ce_math.h"
#include "p_util.h"

#define BLANK 0xFFFFFFFFUL

static p_u32 magic_of(int id)
{
    return id == 0 ? (p_u32)CE_STORE_MAGIC1 : (id == 1 ? (p_u32)CE_STORE_MAGIC2 : (p_u32)CE_STORE_MAGIC3);
}

/* 0, 1 or 2 for a record magic, else -1 */
static int id_of(p_u32 m)
{
    if (m == (p_u32)CE_STORE_MAGIC1)
        return 0;
    if (m == (p_u32)CE_STORE_MAGIC2)
        return 1;
    if (m == (p_u32)CE_STORE_MAGIC3)
        return 2;
    return -1;
}

/* 1 if every byte from `a` to the end of the sector is blank (0xFF) */
static int rest_blank(const unsigned char *img, size_t a, size_t size)
{
    for (; a < size; a++)
        if (img[a] != 0xFFu)
            return 0;
    return 1;
}

/* Walk the log: the offset and length of the newest valid record of each page (offset
   `size` if none), and return the offset of the first blank slot. The magic is
   programmed last, so a record with a valid magic and a plausible length was written
   whole: it is stepped over by its length whether or not its CRC matches (bit rot in an
   older record must not make the walk lose its place in the data and miss the newer
   records). Only a record whose CRC matches is remembered. */
static size_t scan(const unsigned char *img, size_t size, size_t last[CE_STORE_NPAGES],
                   size_t len[CE_STORE_NPAGES])
{
    size_t a = 0, l;
    p_u32 m, w;
    int id;

    for (id = 0; id < CE_STORE_NPAGES; id++) {
        last[id] = size;
        len[id] = 0;
    }
    while (a + CE_STORE_HEAD <= size) {
        m = p_load_u32le(img + a);
        w = p_load_u32le(img + a + 4);
        if (m == BLANK && w == BLANK && rest_blank(img, a, size))
            return a;                                 /* the blank end of the log */
        l = (size_t)w;
        id = id_of(m);
        if (w <= size && (l & 3u) == 0u && a + CE_STORE_OVERHEAD + l <= size) {
            if (id >= 0) {
                if (p_load_u32le(img + a + CE_STORE_HEAD + l) ==
                    ce_crc32(0, img + a + CE_STORE_HEAD, l)) {
                    last[id] = a;
                    len[id] = l;
                }
                a += CE_STORE_OVERHEAD + l;
                continue;
            }
            if (m == BLANK && l > 0u) {               /* a torn write: the magic goes last */
                a += CE_STORE_OVERHEAD + l;
                continue;
            }
        }
        a += 4;                                       /* garbage: look word by word */
    }
    return size;
}

int ce_store_load(const unsigned char *img, size_t size, int id, unsigned char *page, size_t n)
{
    size_t last[CE_STORE_NPAGES], len[CE_STORE_NPAGES];

    if (id < 0 || id >= CE_STORE_NPAGES)
        return 0;
    (void)scan(img, size, last, len);
    /* page 1 is exactly its size (an older firmware stored a different, shorter CEFI
       record that must not be read with this layout); a shorter page 2 or 3 is
       zero-filled (page 2 only grows, a field added in free space reads 0; a record
       may also be written without its trailing zeros, see ce_store_trim) */
    if (last[id] >= size || len[id] > n || (id == 0 && len[id] != n))
        return 0;
    memcpy(page, img + last[id] + CE_STORE_HEAD, len[id]);
    memset(page + len[id], 0, n - len[id]);
    return 1;
}

size_t ce_store_trim(const unsigned char *page, size_t n)
{
    n &= ~(size_t)3u;
    while (n > 4u && page[n - 1] == 0u && page[n - 2] == 0u && page[n - 3] == 0u && page[n - 4] == 0u)
        n -= 4u;
    return n;
}

size_t ce_store_free(const unsigned char *img, size_t size)
{
    size_t last[CE_STORE_NPAGES], len[CE_STORE_NPAGES];

    return scan(img, size, last, len);
}

#define CHUNK 256u

size_t ce_store_trim_src(const ce_store_src *src, int id, size_t n)
{
    unsigned char b[CHUNK];
    size_t end, k, take;

    n &= ~(size_t)3u;
    end = n;
    /* the page backwards, a chunk at a time, to its last non-zero word */
    while (end > 4u) {
        take = end % CHUNK;
        if (take == 0u)
            take = CHUNK;
        take = take < end ? take : end;
        src->read(src->ctx, id, end - take, b, take);
        for (k = take; k > 0u; k -= 4u)
            if (b[k - 1] != 0u || b[k - 2] != 0u || b[k - 3] != 0u || b[k - 4] != 0u)
                return end - take + k;
        end -= take;
    }
    return n < 4u ? n : 4u;
}

const unsigned char *ce_store_find(const unsigned char *img, size_t size, int id, size_t *len)
{
    size_t last[CE_STORE_NPAGES], l[CE_STORE_NPAGES];

    if (id < 0 || id >= CE_STORE_NPAGES)
        return 0;
    (void)scan(img, size, last, l);
    if (last[id] >= size)
        return 0;
    *len = l[id];
    return img + last[id] + CE_STORE_HEAD;
}

/* one record at byte offset `off`: length, page, CRC, then the magic */
static int put(const ce_store_io *io, size_t off, int id, const ce_store_src *src, size_t n)
{
    unsigned char b[CHUNK];
    size_t i, k, take;
    p_u32 crc = 0;

    for (i = 0; i < n; i += take) {                   /* pass 1: the CRC */
        take = n - i < CHUNK ? n - i : CHUNK;
        src->read(src->ctx, id, i, b, take);
        crc = ce_crc32(crc, b, take);
    }
    if (!io->word(io->ctx, off + 4, (p_u32)n))
        return 0;
    for (i = 0; i < n; i += take) {                   /* pass 2: the words */
        take = n - i < CHUNK ? n - i : CHUNK;
        src->read(src->ctx, id, i, b, take);
        for (k = 0; k < take; k += 4)
            if (!io->word(io->ctx, off + CE_STORE_HEAD + i + k, p_load_u32le(b + k)))
                return 0;
    }
    if (!io->word(io->ctx, off + CE_STORE_HEAD + n, crc))
        return 0;
    return io->word(io->ctx, off, magic_of(id));      /* last: a torn write stays invalid */
}

int ce_store_save(const unsigned char *img, size_t size, const ce_store_io *io, int id,
                  const ce_store_src *src)
{
    size_t last[CE_STORE_NPAGES], len[CE_STORE_NPAGES], sz[CE_STORE_NPAGES], off, need;
    int o, ok = 1;

    if (id < 0 || id >= CE_STORE_NPAGES)
        return 0;
    for (o = 0; o < CE_STORE_NPAGES; o++) {
        sz[o] = src->len(src->ctx, o);
        if ((sz[o] & 3u) != 0u && (o == id || sz[o] != 0u))
            return 0;
    }
    if (sz[id] == 0u || sz[id] + CE_STORE_OVERHEAD > size)
        return 0;
    if (io->begin)
        io->begin(io->ctx);
    off = scan(img, size, last, len);
    if (off + CE_STORE_OVERHEAD + sz[id] > size) {
        /* full: erase, and write the other pages again from the source (flash is gone
           after the erase). Pages that cannot all be kept refuse the save before anything
           is erased. */
        need = CE_STORE_OVERHEAD + sz[id];
        for (o = 0; o < CE_STORE_NPAGES; o++)
            if (o != id && sz[o] != 0u)
                need += CE_STORE_OVERHEAD + sz[o];
        if (need > size)
            ok = 0;
        if (ok) {
            ok = io->erase(io->ctx);
            off = 0;
            for (o = 0; ok && o < CE_STORE_NPAGES; o++)
                if (o != id && sz[o] != 0u) {
                    ok = put(io, off, o, src, sz[o]);
                    off += CE_STORE_OVERHEAD + sz[o];
                }
        }
    }
    if (ok)
        ok = put(io, off, id, src, sz[id]);
    if (io->end)
        io->end(io->ctx);
    if (ok) {
        (void)scan(img, size, last, len);
        ok = last[id] == off && len[id] == sz[id];   /* read back: this record is valid */
    }
    return ok;
}
