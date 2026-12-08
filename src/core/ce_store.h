/* ce_store.h - the tune in flash: a log of CRC-checked records (universal C).
 *
 * The platform gives one erasable sector, read as memory, and two operations: erase the
 * whole sector (to 0xFF bytes) and program one aligned 32-bit word (which can only clear
 * bits). The records are appended one after another:
 *
 *     u32 magic | u32 length | page bytes | u32 CRC-32 of the page bytes   (little-endian)
 *
 * The magic names the page: CE_STORE_MAGIC1 is page 1 (the format that firmware without
 * page 2 wrote, so an old stored tune is still found), CE_STORE_MAGIC2 is page 2. The
 * newest valid record of each page wins; a record whose CRC fails (or that was torn by a
 * power cut: the magic is programmed last) is skipped, which falls back to the record
 * before it. A page 2 record never hides page 1 and the other way round. When the
 * sector is full it is erased and both pages are written again.
 */
#ifndef CE_STORE_H
#define CE_STORE_H

#include "port.h"

P_BEGIN_DECLS

#define CE_STORE_NPAGES  2
#define CE_STORE_MAGIC1  0x43454649UL   /* page 1 (the magic the first firmware used) */
#define CE_STORE_MAGIC2  0x43454632UL   /* "CEF2": page 2 */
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

/* The newest valid record of page `id` (0 or 1) in the sector image `img` of `size`
   bytes. Copies it into page[0..n) (a shorter record: the rest is zero; a longer one is
   not valid) and returns 1, or returns 0 with page untouched when there is none. */
int ce_store_load(const unsigned char *img, size_t size, int id, unsigned char *page, size_t n);

/* Where the next record would go: the byte offset of the first blank slot after the
   records (garbage from a torn write is stepped over), or `size` if there is no room. */
size_t ce_store_free(const unsigned char *img, size_t size);

/* Append page `id` (pages[id], sizes[id] bytes) and read it back; with no room, erase and
   write the other page first, then this one. Returns 1 if the record is stored and
   valid. A failed erase or program returns 0 (the older records may be gone after an
   erase).
   Note for the caller: the other page is rewritten from pages[1 - id], the caller's RAM
   copy, not from flash (flash is gone after the erase). Edits in that buffer that were
   never burned are therefore burned along with it, so pass a copy that holds what you
   want kept. A null pages[1 - id] drops the other page (its next load gives the
   defaults). If pages[1 - id] cannot fit beside this page, nothing is erased and 0 is
   returned. */
int ce_store_save(const unsigned char *img, size_t size, const ce_store_io *io, int id,
                  const unsigned char *const *pages, const size_t *sizes);

P_END_DECLS

#endif /* CE_STORE_H */
