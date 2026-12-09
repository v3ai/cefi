/* ce_store.h - the tune in flash: a log of CRC-checked records (universal C).
 *
 * The platform gives one erasable sector, read as memory, and two operations: erase the
 * whole sector (to 0xFF bytes) and program one aligned 32-bit word (which can only clear
 * bits). The records are appended one after another:
 *
 *     u32 magic | u32 length | page bytes | u32 CRC-32 of the page bytes   (little-endian)
 *
 * The magic names the page: CE_STORE_MAGIC1 is page 1 (the format that firmware without
 * page 2 wrote, so an old stored tune is still found), CE_STORE_MAGIC2 is page 2, CE_STORE_MAGIC3 is page 3. The
 * newest valid record of each page wins; a record whose CRC fails (or that was torn by a
 * power cut: the magic is programmed last) is skipped, which falls back to the record
 * before it. A record of one page never hides another page's. When the sector is full it
 * is erased and the other pages are written again. A page 2 or 3 record may be shorter
 * than its page (ce_store_trim drops trailing zero words: the rest reads as zero), which
 * is how a short Lua script costs a few hundred bytes of the sector, not 8 KB.
 */
#ifndef CE_STORE_H
#define CE_STORE_H

#include "port.h"

P_BEGIN_DECLS

#define CE_STORE_NPAGES  3
#define CE_STORE_MAGIC1  0x43454649UL   /* page 1 (the magic the first firmware used) */
#define CE_STORE_MAGIC2  0x43454632UL   /* "CEF2": page 2 */
#define CE_STORE_MAGIC3  0x43454633UL   /* "CEF3": page 3 (the Lua script) */
#define CE_STORE_HEAD    8              /* magic, length */
#define CE_STORE_OVERHEAD 12            /* magic, length, CRC */

typedef struct ce_store_io {
    void *ctx;
    /* optional: before and after a series of programming calls (unlock / lock, flush caches) */
    void (*begin)(void *ctx);
    void (*end)(void *ctx);
    /* the whole sector becomes 0xFF; returns 1 if it worked */
    int (*erase)(void *ctx);
    /* program the word at byte offset `off` (a multiple of 4); returns 1 if it worked */
    int (*word)(void *ctx, size_t off, p_u32 v);
} ce_store_io;

/* The newest valid record of page `id` (0, 1 or 2) in the sector image `img` of `size`
   bytes. Copies it into page[0..n) (a shorter record: the rest is zero; a longer one is
   not valid) and returns 1, or returns 0 with page untouched when there is none. */
int ce_store_load(const unsigned char *img, size_t size, int id, unsigned char *page, size_t n);

/* n rounded down to a multiple of 4 and cut before any run of trailing zero words (at
   least 4): the length to store for a page 2 or 3 (never page 1, which is stored whole). */
size_t ce_store_trim(const unsigned char *page, size_t n);

/* Where the next record would go: the byte offset of the first blank slot after the
   records (garbage from a torn write is stepped over), or `size` if there is no room. */
size_t ce_store_free(const unsigned char *img, size_t size);

/* Where a page's bytes come from when a record is written: nothing is copied to RAM first,
   the record is programmed from a 256-byte stack buffer, a chunk at a time.
   len(): the bytes to store for page `id`, a multiple of 4 (0: the page is not kept; its
   next load gives the defaults). Pages 2 and 3 are stored without trailing zero words (see
   ce_store_trim_src), page 1 whole. read(): bytes [off, off+n) of the page, off and n
   multiples of 4. The source must not change during a save (it is read twice: once for the
   length and CRC, once for the words). */
typedef struct ce_store_src {
    void *ctx;
    size_t (*len)(void *ctx, int id);
    void (*read)(void *ctx, int id, size_t off, unsigned char *buf, size_t n);
} ce_store_src;

/* ce_store_trim for a source that cannot be addressed as one array: n, rounded down to a
   multiple of 4 and cut before any run of trailing zero words (at least 4), judged by reading
   the page backwards through src->read (src->len is not called). */
size_t ce_store_trim_src(const ce_store_src *src, int id, size_t n);

/* The newest valid record of page `id` in the mapped sector image: a pointer to its bytes
   and *len their count, or NULL when there is none. The pointer is into img (no copy);
   valid until the next save. */
const unsigned char *ce_store_find(const unsigned char *img, size_t size, int id, size_t *len);

/* Append page `id` (src, len(id) bytes) and read it back; with no room, erase and write the
   other pages first, then this one. Returns 1 if the record is stored and valid. A failed
   erase or program returns 0 (the older records may be gone after an erase).
   Note for the caller: the other pages are rewritten from src, not from flash (flash is gone
   after the erase), so src must give what you want kept, and edits in it that were never
   burned are burned along with it. If the other pages cannot all fit beside this page,
   nothing is erased and 0 is returned. */
int ce_store_save(const unsigned char *img, size_t size, const ce_store_io *io, int id,
                  const ce_store_src *src);

P_END_DECLS

#endif /* CE_STORE_H */
