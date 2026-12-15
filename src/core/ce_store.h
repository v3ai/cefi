/* ce_store.h - the tune in flash: a log of CRC-checked records (universal C).
 *
 * The platform gives one erasable sector, read as memory, and two operations: erase the
 * whole sector (to 0xFF bytes) and program one aligned 32-bit word (which can only clear
 * bits). The records are appended one after another:
 *
 *     u32 magic | u32 length | page bytes | u32 CRC-32 of the page bytes   (little-endian)
 *
 * The magic names the page: CE_STORE_MAGIC1 is page 1 (the format that firmware without
 * page 2 wrote, so an old stored tune is still found), CE_STORE_MAGIC2 is page 2, CE_STORE_MAGIC3 the
 * Lua script, then the second tables and the LTFT trims (CEF4, CEF5); CEF6..CEF9 are kept for later pages. The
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

/* one stored record as the loader takes it: a pointer into mapped flash (NULL: none) and its bytes */
typedef struct ce_rec {
    const unsigned char *p;
    size_t n;
} ce_rec;

#define CE_STORE_NPAGES  5              /* the pages this firmware keeps (the internal page indices of ce_cfg.h) */
#define CE_STORE_NIDS    9              /* the ids the family names: a firmware keeps the records of ids it does not know */
#define CE_STORE_MAGIC1  0x43454649UL   /* "CEFI": page 1 (the magic the first firmware used), id 0 */
#define CE_STORE_MAGIC2  0x43454632UL   /* "CEF2": page 2, id 1 */
#define CE_STORE_MAGIC3  0x43454633UL   /* "CEF3": the Lua script, id 2 */
#define CE_STORE_MAGIC4  0x43454634UL   /* "CEF4": the second tables (rusEFI page4_s), id 3 */
#define CE_STORE_MAGIC5  0x43454635UL   /* "CEF5": the LTFT trims, id 4 */
/* "CEF2" .. "CEF9" are ids 1 .. 8 (id = magic - 0x43454631): a record of an id past CE_STORE_NPAGES is
   checked, stepped over and carried through a compaction (ce_store2_save), never offered to a reader */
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

/* ---------------------------------------------------------------- two sectors, A/B
 *
 * The F405 (as rusEFI, which keeps two copies of its configuration) keeps the tune in two
 * flash sectors, 10 and 11. Each starts with a sequence word, 0xCE5E0000 | generation, and then
 * the record log above (the same records, magics and CRCs). The sector with the newer
 * generation is the active one; records are appended to it. When it is full, the other sector
 * is erased, the newest valid record of every other page is copied into it from flash (nothing
 * of a page is kept in RAM, so a page that lives only in flash, the Lua script on the F405,
 * survives), the new record is appended, and last the spare's sequence word is programmed with
 * the generation + 1: that is the commit. A power cut at any word before it leaves the old
 * sector as the tune, intact; the half-written spare has no sequence word and is erased the
 * next time it is needed. A log written by firmware without the sequence word (one sector,
 * records from offset 0) is read as generation 0 in whichever sector holds it, and any
 * sequenced sector is newer than it. (A cut inside the erase of the sector that holds the
 * older generation can leave its first word as it was, or turn it into something that looks
 * newer, over partly erased records: the chosen sector must hold a valid page 1, else the other
 * one, if it does, is the tune. A legacy log whose first record was torn is found by scanning.)
 *
 * The saved page comes from `src` (src->len / src->read for page `id` only; the other pages are
 * not asked for). */
#define CE_STORE2_MARK 0xCE5E0000UL

/* Flash programmed in wider words (the STM32H7: 256-bit flash words, each programmed exactly once
 * after an erase, its ECC covering the whole word). With ce_store2_map.fw > 4 every record starts
 * on a flash word and takes whole flash words (the same record, padded with blank bytes: a
 * 4096-byte page 1 takes 4128 bytes, settings-2 26656), the sequence word has a flash word of its
 * own (the records start at offset fw) and every flash word is programmed once, through
 * ce_store2_io.fword. A record's first flash word (magic, length, the first bytes) is still
 * programmed last, so a record cut short reads blank at its start and the walk steps over it a
 * flash word at a time. An append that fails (a flash word that cannot be programmed: a torn one
 * from an earlier power cut that reads blank) compacts into the other sector instead, and a
 * compaction is read back before its sequence word commits it (done once more after an erase, if
 * the spare only looked blank). Reading a torn flash word is the platform's business (the H7 reads
 * the store with bus faults ignored and gets garbage, which no CRC accepts). */
#define CE_STORE_FWMAX 32               /* the widest flash word */

typedef struct ce_store2_map {
    const unsigned char *sec[2];     /* the two sectors, read as memory */
    size_t size;                     /* the size of each */
    size_t fw;                       /* the flash word: 0 or 4 (word-programmable, the F4), up to CE_STORE_FWMAX */
} ce_store2_map;

typedef struct ce_store2_io {
    void *ctx;
    void (*begin)(void *ctx);        /* optional: unlock / lock */
    void (*end)(void *ctx);
    int (*erase)(void *ctx, int sec);                         /* sector sec becomes 0xFF */
    int (*word)(void *ctx, int sec, size_t off, p_u32 v);     /* program the word at off of sector sec (fw <= 4) */
    /* fw > 4: program the flash word at off (a multiple of fw) of sector sec from w[0 .. fw/4) */
    int (*fword)(void *ctx, int sec, size_t off, const p_u32 *w);
} ce_store2_io;

/* the active sector (0 or 1), or -1 when neither has a log */
int ce_store2_active(const ce_store2_map *m);
/* the generation of the active sector (0: a log from before the sequence word), -1 if none */
long ce_store2_generation(const ce_store2_map *m);
/* the newest valid record of page `id`: a pointer into mapped flash (valid until the next save)
   and *len its length, NULL if there is none; and ce_store_load's copy of it */
const unsigned char *ce_store2_find(const ce_store2_map *m, int id, size_t *len);
int ce_store2_load(const ce_store2_map *m, int id, unsigned char *page, size_t n);

/* Where every page's newest record is, found once: ce_store2_find walks the store (CRC of every
   record), which is for boot and after a save, not for each 256-byte chunk TunerStudio reads.
   The platform keeps one of these, rebuilds it after every ce_store2_save (a compaction moves
   all records) and reads page 3 from it: that is O(length), no scan. */
typedef struct ce_store2_index {
    const unsigned char *p[CE_STORE_NPAGES];    /* the record's bytes in mapped flash, or NULL */
    size_t len[CE_STORE_NPAGES];
} ce_store2_index;
void ce_store2_index_build(const ce_store2_map *m, ce_store2_index *x);
const unsigned char *ce_store2_index_find(const ce_store2_index *x, int id, size_t *len);
/* Append page `id` from src; a full sector compacts into the other one as above. Returns 1 when
   the record is stored and reads back valid, 0 on a failed program or erase or when the pages
   cannot all fit (then nothing was erased). */
int ce_store2_save(const ce_store2_map *m, const ce_store2_io *io, int id, const ce_store_src *src);

P_END_DECLS

#endif /* CE_STORE_H */
