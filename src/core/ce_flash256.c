/* ce_flash256.c - tune records in a flash programmed in 256-bit words (universal C).
 * New code, for the STM32H7 platform (src/plat/stm32h7). The record layout and the
 * scan/append logic are those of the STM32F4 platform's tune storage
 * (src/plat/stm32f4/hw.c: tune_scan, hw_tune_load, hw_tune_save), made independent of the
 * hardware and changed for the one difference of this flash: a flash word is
 * programmed once, so a record is padded to whole 32-byte words and written in a single
 * pass, magic first. The F4 code writes its magic last, which the H7 flash cannot do.
 * Not from rusEFI: rusEFI keeps its settings through its own flash driver
 * (firmware/hw_layer/ports/stm32/flash_int.cpp, which has an H7 path) with a whole-sector
 * erase-and-rewrite. The torn-word recovery (the guard) is cefi's own. */
#include "ce_flash256.h"
#include "ce_math.h"
#include "p_util.h"

p_u32 ce_f256_rec_size(size_t n)
{
    return (p_u32)((12u + n + CE_F256_WORD - 1u) / CE_F256_WORD * CE_F256_WORD);
}

/* CRC-32 of n bytes (a multiple of 4) at addr, read as 32-bit words */
static p_u32 crc_at(const ce_f256_ops *o, p_u32 addr, size_t n)
{
    unsigned char b[CE_F256_WORD];
    p_u32 crc = 0;
    size_t i, k, chunk;

    for (i = 0; i < n; i += chunk) {
        chunk = n - i < CE_F256_WORD ? n - i : CE_F256_WORD;
        for (k = 0; k < chunk; k += 4)
            p_store_u32le(b + k, o->rd32(o->ctx, addr + (p_u32)(i + k)));
        crc = ce_crc32(crc, b, chunk);
    }
    return crc;
}

void ce_f256_guard_init(volatile ce_f256_guard *g)
{
    g->slot = 0;
    g->strike_slot = 0;
    g->strike_magic = 0;
    g->magic = 0;
}

p_u32 ce_f256_scan_to(const ce_f256_ops *o, p_u32 base, p_u32 size, size_t n, p_u32 limit, p_u32 *last)
{
    p_u32 a = base, rec = ce_f256_rec_size(n);

    *last = 0;
    while (rec <= size && a - base <= size - rec && a < limit) {
        p_u32 w0, w1;

        if (o->guard) {                            /* a reset from here on is blamed on this slot */
            o->guard->slot = a;
            o->guard->magic = CE_F256_GUARD_MAGIC;
        }
        w0 = o->rd32(o->ctx, a);
        w1 = o->rd32(o->ctx, a + 4u);

        if (w0 == 0xFFFFFFFFUL && w1 == 0xFFFFFFFFUL)
            break;                                 /* blank slot (a torn record is skipped) */
        if (w0 == CE_F256_MAGIC && w1 == (p_u32)n &&
            o->rd32(o->ctx, a + 8u + (p_u32)n) == crc_at(o, a + 8u, n))
            *last = a;
        a += rec;
    }
    if (o->guard)
        o->guard->magic = 0;                       /* no flash read in progress any more */
    return a;
}

p_u32 ce_f256_scan(const ce_f256_ops *o, p_u32 base, p_u32 size, size_t n, p_u32 *last)
{
    return ce_f256_scan_to(o, base, size, n, base + size, last);
}

int ce_f256_load(const ce_f256_ops *o, p_u32 base, p_u32 size, unsigned char *page, size_t n)
{
    p_u32 last;
    size_t i;

    if (n % 4u)
        return 0;
    (void)ce_f256_scan(o, base, size, n, &last);
    if (!last)
        return 0;
    for (i = 0; i < n; i += 4u)
        p_store_u32le(page + i, o->rd32(o->ctx, last + 8u + (p_u32)i));
    return 1;
}

/* the 32-bit word at byte offset off of the record being written */
static p_u32 rec_word(const unsigned char *page, size_t n, p_u32 crc, size_t off)
{
    if (off == 0u)
        return CE_F256_MAGIC;
    if (off == 4u)
        return (p_u32)n;
    if (off < 8u + n)
        return p_load_u32le(page + (off - 8u));
    if (off == 8u + n)
        return crc;
    return 0xFFFFFFFFUL;                           /* padding up to the flash word */
}

/* write the record of page[n] at a (erasing the region first if force_erase or no room);
   1 if programmed (the caller reads back) */
static int append(const ce_f256_ops *o, p_u32 base, p_u32 size, p_u32 a, int force_erase,
                  const unsigned char *page, size_t n, p_u32 *at)
{
    p_u32 rec = ce_f256_rec_size(n), crc, w[8];
    size_t i, k;
    int ok = 1;

    if (!o->begin(o->ctx))
        return 0;
    if (force_erase || size - (a - base) < rec) {  /* no room: erase, start again at the base */
        ok = o->erase(o->ctx);
        a = base;
    }
    crc = ce_crc32(0, page, n);
    for (i = 0; ok && i < rec; i += CE_F256_WORD) {
        for (k = 0; k < 8u; k++)
            w[k] = rec_word(page, n, crc, i + 4u * k);
        ok = o->program(o->ctx, a + (p_u32)i, w);
    }
    o->end(o->ctx);
    *at = a;
    return ok;
}

int ce_f256_save(const ce_f256_ops *o, p_u32 base, p_u32 size, const unsigned char *page, size_t n)
{
    p_u32 a, last, at;
    int ok;

    if (n % 4u || ce_f256_rec_size(n) > size)
        return 0;
    a = ce_f256_scan(o, base, size, n, &last);
    ok = append(o, base, size, a, 0, page, n, &at);
    if (ok) {
        (void)ce_f256_scan(o, base, size, n, &last);
        ok = last == at;                           /* read back: this record is the valid one */
    }
    return ok;
}

int ce_f256_boot(const ce_f256_ops *o, p_u32 base, p_u32 size, unsigned char *page, size_t n, int kept)
{
    volatile ce_f256_guard *g = o->guard;
    p_u32 last, at, slot;
    size_t i;
    int ok;

    if (!kept) {
        ce_f256_guard_init(g);
    } else if (g->magic == CE_F256_GUARD_MAGIC) {  /* the last run ended inside a flash read */
        slot = g->slot;
        if (g->strike_magic == CE_F256_GUARD_MAGIC && g->strike_slot == slot) {
            /* the second time at the same slot: it is torn. Keep what is before it. */
            ce_f256_guard_init(g);
            if (n % 4u)
                return 0;
            (void)ce_f256_scan_to(o, base, size, n, slot, &last);
            if (!last) {                           /* nothing to keep: a clean region */
                if (o->begin(o->ctx)) {
                    (void)o->erase(o->ctx);
                    o->end(o->ctx);
                }
                return 0;
            }
            for (i = 0; i < n; i += 4u)
                p_store_u32le(page + i, o->rd32(o->ctx, last + 8u + (p_u32)i));
            (void)append(o, base, size, base, 1, page, n, &at);   /* the region holds it again; if that
                                                      failed the page in RAM is still the tune */
            return 1;
        }
        g->strike_slot = slot;                     /* maybe a reset for another reason: once more */
        g->strike_magic = CE_F256_GUARD_MAGIC;
    }
    ok = ce_f256_load(o, base, size, page, n);
    g->strike_magic = 0;                           /* the scan came through */
    return ok;
}
