/* ce_flash256.c - tune records in a flash programmed in 256-bit words (universal C).
 * New code, for the STM32H7 platform (src/plat/stm32h7). The record layout and the
 * scan/append logic are those of the STM32F4 platform's tune storage
 * (src/plat/stm32f4/hw.c: tune_scan, hw_tune_load, hw_tune_save), made independent of the
 * hardware and changed for the one difference of this flash: a flash word is
 * programmed once, so a record is padded to whole 32-byte words and written in a single
 * pass, magic first. The F4 code writes its magic last, which the H7 flash cannot do.
 * Not from rusEFI: rusEFI keeps its settings through ChibiOS's flash driver with a
 * whole-sector erase-and-rewrite (firmware/hw_layer/ports/stm32/flash_int.cpp). */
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

p_u32 ce_f256_scan(const ce_f256_ops *o, p_u32 base, p_u32 size, size_t n, p_u32 *last)
{
    p_u32 a = base, rec = ce_f256_rec_size(n);

    *last = 0;
    while (rec <= size && a - base <= size - rec) {
        p_u32 w0 = o->rd32(o->ctx, a), w1 = o->rd32(o->ctx, a + 4u);

        if (w0 == 0xFFFFFFFFUL && w1 == 0xFFFFFFFFUL)
            break;                                 /* blank slot (a torn record is skipped) */
        if (w0 == CE_F256_MAGIC && w1 == (p_u32)n &&
            o->rd32(o->ctx, a + 8u + (p_u32)n) == crc_at(o, a + 8u, n))
            *last = a;
        a += rec;
    }
    return a;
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

int ce_f256_save(const ce_f256_ops *o, p_u32 base, p_u32 size, const unsigned char *page, size_t n)
{
    p_u32 a, last, rec = ce_f256_rec_size(n), crc, w[8];
    size_t i, k;
    int ok = 1;

    if (n % 4u || rec > size)
        return 0;
    a = ce_f256_scan(o, base, size, n, &last);
    if (!o->begin(o->ctx))
        return 0;
    if (size - (a - base) < rec) {                 /* no room: erase, start again at the base */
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
    if (ok) {
        (void)ce_f256_scan(o, base, size, n, &last);
        ok = last == a;                            /* read back: this record is the valid one */
    }
    return ok;
}
