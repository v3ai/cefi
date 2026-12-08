/* ce_flash256.h - tune records in a flash that is programmed in 256-bit words, each
 * word once (universal C). The STM32H7's flash is like that: the ECC covers a whole
 * 32-byte flash word, so a word may be programmed only once after an erase and a partial
 * rewrite is an error, which the byte- or word-programmable F4 flash of the older
 * platform is not. The record format is the F4 platform's (u32 magic, u32 length, the
 * page, u32 CRC-32 of the page) padded to whole flash words; records are appended into
 * an erased region and the last valid one wins, the region is erased when full.
 *
 * This file is the logic only. The platform gives the operations (src/plat/stm32h7/
 * flash.c); the host test (tests/test_h7.c) runs it against a model of the flash that
 * fails on every double programming, every unaligned access and every program or read
 * outside the region, and that faults on reading a flash word whose programming was cut
 * short (as the chip does: an ECC error).
 *
 * Power failure. Written in increasing order, a record cut short either fails its CRC
 * (the words before the torn one are whole, the rest blank: the scan skips it and the
 * previous record stays the last valid), or contains a torn flash word, which on the H7
 * faults when read (the CPU resets). The scan therefore keeps a guard in RAM that
 * survives a reset (the platform places it in a no-init word): the address of the slot
 * it is about to read, and a magic that is set while a flash read is in progress. ce_f256_boot
 * uses it: if the CPU reset with the guard set, the scan is tried once more (the reset may
 * have had another cause); if it dies at the same slot again, that slot is torn: the last
 * valid record before it is read, the region erased and that record written back, so
 * the previous tune is kept. Only a torn slot with no valid record before it leaves
 * nothing to keep (the region is erased, the board runs on its defaults). */
#ifndef CE_FLASH256_H
#define CE_FLASH256_H

#include "port.h"

P_BEGIN_DECLS

#define CE_F256_WORD   32u           /* the flash word, bytes */
#define CE_F256_MAGIC  0x43454649UL  /* "CEFI", as the F4 platform's */

/* the RAM words the scan guard lives in (volatile: a reset may interrupt it anywhere) */
#define CE_F256_GUARD_MAGIC 0x5CA11AD0UL
typedef struct ce_f256_guard {
    p_u32 magic;                     /* CE_F256_GUARD_MAGIC while a flash read is in progress */
    p_u32 slot;                      /* the slot address being read (valid when magic is set) */
    p_u32 strike_magic;              /* CE_F256_GUARD_MAGIC: the last start died reading strike_slot */
    p_u32 strike_slot;
} ce_f256_guard;

typedef struct ce_f256_ops {
    void *ctx;
    p_u32 (*rd32)(void *ctx, p_u32 addr);                        /* read a 32-bit word */
    int   (*begin)(void *ctx);                                   /* unlock for writing; 1 ok */
    void  (*end)(void *ctx);                                     /* lock, drop cached copies */
    int   (*erase)(void *ctx);                                   /* the whole region; 1 ok */
    int   (*program)(void *ctx, p_u32 addr, const p_u32 *w);     /* one flash word: 8 x u32 at a
                                                                    32-byte aligned address; 1 ok */
    volatile ce_f256_guard *guard;                               /* the scan guard, 0 for none */
} ce_f256_ops;

/* first start (RAM content undefined): all four guard words to zero */
void ce_f256_guard_init(volatile ce_f256_guard *g);

/* bytes one record of a page of n bytes takes: 12 + n rounded up to whole flash words */
p_u32 ce_f256_rec_size(size_t n);

/* Walk the region [base, base + size) record by record. Returns the address of the first
   free (blank) slot, or of the end of the region if it is full; *last is the address of
   the last valid record, 0 if none. A record is valid if its magic, its length n and the
   CRC of its page agree. A slot whose first two words are both 0xFFFFFFFF is blank; one
   that is not blank but not valid (a torn write) is skipped. n is a multiple of 4. */
p_u32 ce_f256_scan(const ce_f256_ops *o, p_u32 base, p_u32 size, size_t n, p_u32 *last);

/* ce_f256_scan over the slots below limit only (limit is a slot address in the region) */
p_u32 ce_f256_scan_to(const ce_f256_ops *o, p_u32 base, p_u32 size, size_t n, p_u32 limit, p_u32 *last);

/* ce_f256_load for the start of the firmware, with the recovery described above.
   kept is 1 if RAM survived the reset that started this run (the guard words are valid);
   with 0 the guard is initialised. Needs o->guard. */
int ce_f256_boot(const ce_f256_ops *o, p_u32 base, p_u32 size, unsigned char *page, size_t n, int kept);

/* the last valid record's page into page[n]; 1 if there was one */
int ce_f256_load(const ce_f256_ops *o, p_u32 base, p_u32 size, unsigned char *page, size_t n);

/* Append a record (erasing the region first if it has no room), then read it back: 1 if
   that record is now the last valid one. Every flash word is programmed once, in
   increasing address order, the first word (the magic) with the rest of the record, so
   a record cut short by a power failure fails its CRC (or holds a torn word, see above)
   and the previous one stays the last valid. */
int ce_f256_save(const ce_f256_ops *o, p_u32 base, p_u32 size, const unsigned char *page, size_t n);

P_END_DECLS

#endif
