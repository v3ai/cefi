/* vtcheck.c - build-time check of a Cortex-M firmware image's vector table and size
 * (host tool, standard C library only).
 *
 *   vtcheck limit FLASH_KB TUNE_BYTES
 *       the most code an AT32F435/437 part of FLASH_KB can hold below its tune storage
 *       (ce_at32_tune_region), printed in bytes
 *   vtcheck bin FILE NVEC RAM_BASE RAM_BYTES LIMIT_BYTES ISR_BYTES
 *       FILE (the .bin from objcopy, flash base 0x08000000) must: fit in LIMIT_BYTES; start
 *       with a vector table of 16 + NVEC words (ISR_BYTES, the size of the
 *       .isr_vector section taken from the ELF, must be exactly that); have the initial stack pointer at the top
 *       of RAM; every non-reserved vector a Thumb address (odd) inside the image and past
 *       the table; the reserved core vectors (7..10, 13) zero.
 * Exit 0 when everything holds, 1 with a message on the first failure. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ce_at32.h"

static int fail(const char *msg, unsigned long a, unsigned long b)
{
    fprintf(stderr, "vtcheck: %s (%lu, %lu)\n", msg, a, b);
    return 1;
}

static unsigned long word(const unsigned char *p, unsigned long i)
{
    return (unsigned long)p[4 * i] | ((unsigned long)p[4 * i + 1] << 8) |
           ((unsigned long)p[4 * i + 2] << 16) | ((unsigned long)p[4 * i + 3] << 24);
}

int main(int argc, char **argv)
{
    if (argc == 4 && strcmp(argv[1], "limit") == 0) {
        ce_at32_flash g;
        p_u32 off;
        if (ce_at32_flash_geom((p_u32)strtoul(argv[2], NULL, 0), &g) != 0 ||
            ce_at32_tune_region(&g, (p_u32)strtoul(argv[3], NULL, 0), &off) != 0) {
            fprintf(stderr, "vtcheck: no such flash size or tune size\n");
            return 1;
        }
        printf("%lu\n", (unsigned long)off);
        return 0;
    }
    if (argc == 8 && strcmp(argv[1], "bin") == 0) {
        FILE *f = fopen(argv[2], "rb");
        unsigned long nvec = strtoul(argv[3], NULL, 0), ram = strtoul(argv[4], NULL, 0);
        unsigned long ramsz = strtoul(argv[5], NULL, 0), limit = strtoul(argv[6], NULL, 0);
        unsigned long isr = strtoul(argv[7], NULL, 0);
        unsigned long n, i, words, base = 0x08000000UL;
        unsigned char *buf;

        if (!f)
            return fail("cannot open the image", 0, 0);
        buf = malloc(limit + 8UL);
        if (!buf)
            return fail("out of memory", 0, 0);
        n = (unsigned long)fread(buf, 1, limit + 8UL, f);
        fclose(f);
        if (n > limit)
            return fail("image larger than the code area", n, limit);
        words = 16UL + nvec;
        if (isr != words * 4UL)
            return fail("vector table section is not 16 + NVEC words", isr, words * 4UL);
        if (n < words * 4UL)
            return fail("image shorter than its vector table", n, words * 4UL);
        if (word(buf, 0) != ram + ramsz)
            return fail("initial stack pointer is not the top of RAM", word(buf, 0), ram + ramsz);
        for (i = 1; i < words; i++) {
            unsigned long v = word(buf, i);
            int reserved = i == 7 || i == 8 || i == 9 || i == 10 || i == 13;
            if (reserved) {
                if (v != 0UL)
                    return fail("reserved core vector is not zero", i, v);
                continue;
            }
            if (v == 0UL && i >= 16UL)
                continue;                       /* an interrupt without a handler slot */
            if (!(v & 1UL))
                return fail("vector is not a Thumb address", i, v);
            if (v < base + words * 4UL || v >= base + n)
                return fail("vector outside the image", i, v);
        }
        printf("vtcheck: %lu bytes, %lu vectors, stack top 0x%08lx, reset 0x%08lx, limit %lu\n",
               n, words, word(buf, 0), word(buf, 1), limit);
        free(buf);
        return 0;
    }
    fprintf(stderr, "usage: vtcheck limit FLASH_KB TUNE_BYTES | vtcheck bin FILE NVEC RAM_BASE RAM_BYTES LIMIT\n");
    return 1;
}
