/* ce_store.c - the tune in flash: a log of CRC-checked records (universal C). */
#include <string.h>
#include "ce_store.h"
#include "ce_math.h"
#include "p_util.h"

#define BLANK 0xFFFFFFFFUL

/* CEFI is id 0; "CEF2".."CEF9" are 1..8 */
static p_u32 magic_of(int id)
{
    return id == 0 ? (p_u32)CE_STORE_MAGIC1 : (p_u32)CE_STORE_MAGIC2 + (p_u32)(id - 1);
}

/* 0 .. CE_STORE_NIDS - 1 for a record magic, else -1 */
static int id_of(p_u32 m)
{
    if (m == (p_u32)CE_STORE_MAGIC1)
        return 0;
    if (m >= (p_u32)CE_STORE_MAGIC2 && m < (p_u32)CE_STORE_MAGIC2 + (p_u32)(CE_STORE_NIDS - 1))
        return (int)(m - (p_u32)CE_STORE_MAGIC2) + 1;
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
static size_t scan(const unsigned char *img, size_t size, size_t last[CE_STORE_NIDS],
                   size_t len[CE_STORE_NIDS])
{
    size_t a = 0, l;
    p_u32 m, w;
    int id;

    for (id = 0; id < CE_STORE_NIDS; id++) {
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
    size_t last[CE_STORE_NIDS], len[CE_STORE_NIDS];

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
    size_t last[CE_STORE_NIDS], len[CE_STORE_NIDS];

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
    size_t last[CE_STORE_NIDS], l[CE_STORE_NIDS];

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
    size_t last[CE_STORE_NIDS], len[CE_STORE_NIDS], sz[CE_STORE_NPAGES], off, need;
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

/* ---------------------------------------------------------------- two sectors, A/B */

typedef struct sec_info {
    int ok;               /* a log: a sequence word, or records from offset 0 */
    int seq;              /* it has the sequence word (records from offset 4) */
    unsigned gen;
    size_t base;          /* where the records start */
} sec_info;

/* every byte of sector s blank (the save path only: a pass over the whole sector) */
static int sec_clean(const ce_store2_map *m, int s)
{
    return p_load_u32le(m->sec[s]) == BLANK && rest_blank(m->sec[s], 0, m->size);
}

static void sec_look(const ce_store2_map *m, int s, sec_info *r)
{
    p_u32 w = p_load_u32le(m->sec[s]);

    r->ok = r->seq = 0;
    r->gen = 0;
    r->base = 0;
    if ((w & 0xFFFF0000UL) == (p_u32)CE_STORE2_MARK) {
        r->ok = r->seq = 1;
        r->gen = (unsigned)(w & 0xFFFFu);
        r->base = 4;
    } else if (id_of(w) >= 0) {
        r->ok = 1;                                    /* the log of the first firmware: generation 0 */
    }
}

/* sector s holds a valid record of page 1 (every tune that was stored has one: a compaction
   copies it) */
static int sec_has_p1(const ce_store2_map *m, int s, const sec_info *r)
{
    size_t n;

    return ce_store_find(m->sec[s] + r->base, m->size - r->base, 0, &n) != 0;
}

/* the active sector: a sequenced one beats a legacy one; two sequenced: the newer generation
   (a signed difference of the 16-bit counters); a tie goes to sector 1 (where the legacy log was).
   Two things the sequence word alone does not tell:
   - a legacy log whose first record was torn (blank magic, valid length) has no magic at word 0:
     when neither sector is sequenced, a sector that starts with a blank magic and a plausible
     length and in which a scan finds a valid record is one (a half-written spare, whose first
     word is blank and the second a magic, is not);
   - power cut while the spare is erased: erasing only sets bits, so a half-erased header can
     read 0xCE5Exxxx with a generation that looks newer, over records that are partly erased. The
     chosen sector must hold a valid page 1 unless the other one has one and it has not: then
     the other one is the tune. */
static int sec_active(const ce_store2_map *m, sec_info *ia, sec_info *ib)
{
    unsigned d;
    int a, o, k;
    size_t last[CE_STORE_NIDS], len[CE_STORE_NIDS];
    sec_info *i[2];

    i[0] = ia;
    i[1] = ib;
    sec_look(m, 0, ia);
    sec_look(m, 1, ib);
    if (!ia->seq && !ib->seq)
        for (k = 0; k < 2; k++)
            if (!i[k]->ok && p_load_u32le(m->sec[k]) == BLANK &&
                p_load_u32le(m->sec[k] + 4) != 0u && p_load_u32le(m->sec[k] + 4) <= m->size &&
                (p_load_u32le(m->sec[k] + 4) & 3u) == 0u) {   /* the shape of a torn first record */
                (void)scan(m->sec[k], m->size, last, len);
                for (o = 0; o < CE_STORE_NIDS; o++)
                    if (last[o] < m->size)
                        i[k]->ok = 1;
            }
    if (!ia->ok && !ib->ok)
        return -1;
    if (!ia->ok)
        a = 1;
    else if (!ib->ok)
        a = 0;
    else if (ia->seq != ib->seq)
        a = ia->seq ? 0 : 1;
    else {
        d = (ia->gen - ib->gen) & 0xFFFFu;
        a = (d != 0u && d < 0x8000u) ? 0 : 1;
    }
    if (i[1 - a]->ok && !sec_has_p1(m, a, i[a]) && sec_has_p1(m, 1 - a, i[1 - a]))
        a = 1 - a;
    return a;
}

int ce_store2_active(const ce_store2_map *m)
{
    sec_info a, b;

    return sec_active(m, &a, &b);
}

long ce_store2_generation(const ce_store2_map *m)
{
    sec_info i[2];
    int a = sec_active(m, &i[0], &i[1]);

    return a < 0 ? -1L : (long)i[a].gen;
}

const unsigned char *ce_store2_find(const ce_store2_map *m, int id, size_t *len)
{
    sec_info i[2];
    int a = sec_active(m, &i[0], &i[1]);

    if (a < 0)
        return 0;
    return ce_store_find(m->sec[a] + i[a].base, m->size - i[a].base, id, len);
}

void ce_store2_index_build(const ce_store2_map *m, ce_store2_index *x)
{
    sec_info i[2];
    size_t last[CE_STORE_NIDS], len[CE_STORE_NIDS], room;
    int a = sec_active(m, &i[0], &i[1]), o;

    for (o = 0; o < CE_STORE_NPAGES; o++) {
        x->p[o] = 0;
        x->len[o] = 0;
    }
    if (a < 0)
        return;
    room = m->size - i[a].base;
    (void)scan(m->sec[a] + i[a].base, room, last, len);
    for (o = 0; o < CE_STORE_NPAGES; o++)
        if (last[o] < room) {
            x->p[o] = m->sec[a] + i[a].base + last[o] + CE_STORE_HEAD;
            x->len[o] = len[o];
        }
}

const unsigned char *ce_store2_index_find(const ce_store2_index *x, int id, size_t *len)
{
    if (id < 0 || id >= CE_STORE_NPAGES || x->p[id] == 0)
        return 0;
    *len = x->len[id];
    return x->p[id];
}

int ce_store2_load(const ce_store2_map *m, int id, unsigned char *page, size_t n)
{
    sec_info i[2];
    int a = sec_active(m, &i[0], &i[1]);

    if (a < 0)
        return 0;
    return ce_store_load(m->sec[a] + i[a].base, m->size - i[a].base, id, page, n);
}

/* ce_store_io of one sector's log, over the A/B io: offsets are relative to the records */
typedef struct sec_io {
    const ce_store2_io *io;
    int sec;
    size_t base;
} sec_io;

static int sec_word(void *ctx, size_t off, p_u32 v)
{
    sec_io *s = (sec_io *)ctx;

    return s->io->word(s->io->ctx, s->sec, s->base + off, v);
}

/* one record copied as it is from the mapped log `from` to offset `off` of the spare:
   length, data, CRC, then the magic */
static int copy_rec(const ce_store_io *io, size_t off, const unsigned char *from, size_t len)
{
    size_t k;

    if (!io->word(io->ctx, off + 4, (p_u32)len))
        return 0;
    for (k = 0; k < len + 4u; k += 4)                 /* data and CRC */
        if (!io->word(io->ctx, off + CE_STORE_HEAD + k, p_load_u32le(from + CE_STORE_HEAD + k)))
            return 0;
    return io->word(io->ctx, off, p_load_u32le(from));
}

int ce_store2_save(const ce_store2_map *m, const ce_store2_io *io2, int id, const ce_store_src *src)
{
    sec_info inf[2];
    size_t last[CE_STORE_NIDS], len[CE_STORE_NIDS], sz, off, need, room;
    int a, t, o, ok = 1;
    ce_store_io lio;
    sec_io sio;
    const unsigned char *ra;

    if (id < 0 || id >= CE_STORE_NPAGES)
        return 0;
    sz = src->len(src->ctx, id);
    if (sz == 0u || (sz & 3u) != 0u || sz + CE_STORE_OVERHEAD + 4u > m->size)
        return 0;
    a = sec_active(m, &inf[0], &inf[1]);
    lio.ctx = &sio;
    lio.begin = 0;
    lio.end = 0;
    lio.erase = 0;
    lio.word = sec_word;
    sio.io = io2;
    sio.sec = 0;
    sio.base = 0;
    if (io2->begin)
        io2->begin(io2->ctx);
    ra = 0;
    room = 0;
    if (a >= 0) {
        ra = m->sec[a] + inf[a].base;
        room = m->size - inf[a].base;
        off = scan(ra, room, last, len);
        if (off + CE_STORE_OVERHEAD + sz <= room) {   /* room: append */
            sio.sec = a;
            sio.base = inf[a].base;
            ok = put(&lio, off, id, src, sz);
            if (io2->end)
                io2->end(io2->ctx);
            if (ok) {
                (void)scan(ra, room, last, len);
                ok = last[id] == off && len[id] == sz;
            }
            return ok;
        }
        t = 1 - a;
        need = 4u + CE_STORE_OVERHEAD + sz;
        for (o = 0; o < CE_STORE_NIDS; o++)           /* the pages of ids this firmware does not know too */
            if (o != id && last[o] < room)
                need += CE_STORE_OVERHEAD + len[o];
    } else {
        t = (sec_clean(m, 0) || !sec_clean(m, 1)) ? 0 : 1;
        need = 4u + CE_STORE_OVERHEAD + sz;
    }
    if (need > m->size) {
        if (io2->end)
            io2->end(io2->ctx);
        return 0;                                     /* nothing erased */
    }
    /* compact into the spare t; it is erased unless it already is clean */
    sio.sec = t;
    sio.base = 4;
    if (!sec_clean(m, t))
        ok = io2->erase(io2->ctx, t);
    off = 0;
    for (o = 0; ok && a >= 0 && o < CE_STORE_NIDS; o++)
        if (o != id && last[o] < room) {
            ok = copy_rec(&lio, off, ra + last[o], len[o]);
            off += CE_STORE_OVERHEAD + len[o];
        }
    if (ok)
        ok = put(&lio, off, id, src, sz);
    if (ok)                                           /* the commit */
        ok = io2->word(io2->ctx, t, 0, (p_u32)CE_STORE2_MARK |
                       (a >= 0 ? (p_u32)((inf[a].gen + 1u) & 0xFFFFu) : 1u));
    if (io2->end)
        io2->end(io2->ctx);
    if (ok) {
        ok = ce_store2_active(m) == t;
        if (ok) {
            ra = ce_store2_find(m, id, &need);
            ok = ra != 0 && need == sz;
        }
    }
    return ok;
}
