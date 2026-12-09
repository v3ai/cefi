/* bltsum.c - sign an application image for the cefi bootloader (host tool, C89).
 *
 *   bltsum in.bin out.bin     write the image size (offset 0x20) and CRC-32 (offset 0x1C)
 *   bltsum -c file.bin        check a signed image: exit 0 if the bootloader would run it
 *
 * The bootloader (src/plat/blt) starts the application only if the 32 bits at 0x1C of the
 * image are the CRC-32 of the image except the CRC word itself (offsets 0x1C..0x1F; the
 * size word at 0x20 is covered), exactly as rusEFI's OpenBLT build does it (openblt_flash.cpp FlashVerifyChecksum;
 * rusEFI signs with hex2dfu -c). The image is padded with 0xFF to a multiple of 4 first.
 * Uses the bootloader's own code (ce_blt.c), so the two cannot disagree.
 * Translated in part from rusEFI firmware/bootloader/openblt_chibios/openblt_flash.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ce_blt.h"

static unsigned char *slurp(const char *name, size_t *n)
{
    FILE *f = fopen(name, "rb");
    unsigned char *p;
    long len;

    if (!f)
        return 0;
    if (fseek(f, 0, SEEK_END) != 0 || (len = ftell(f)) < 0 || fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        return 0;
    }
    p = (unsigned char *)malloc((size_t)len + 4u);
    if (!p || fread(p, 1, (size_t)len, f) != (size_t)len) {
        fclose(f);
        free(p);
        return 0;
    }
    fclose(f);
    *n = (size_t)len;
    return p;
}

/* the bootloader's check against a memory image */
typedef struct mem { const unsigned char *p; p_u32 n; } mem;

static int mem_read(void *ctx, p_u32 addr, unsigned char *dst, p_u32 len)
{
    const mem *m = (const mem *)ctx;

    if (addr < 0x08008000UL || addr - 0x08008000UL > m->n || len > m->n - (addr - 0x08008000UL))
        return 0;
    memcpy(dst, m->p + (addr - 0x08008000UL), len);
    return 1;
}

static int image_ok(const unsigned char *p, size_t n)
{
    ce_blt b;
    ce_blt_cfg c;
    ce_blt_hw hw;
    mem m;

    ce_blt_cfg_defaults(&c);
    c.app_end = c.app_base + (p_u32)n;
    memset(&hw, 0, sizeof(hw));
    m.p = p;
    m.n = (p_u32)n;
    hw.ctx = &m;
    hw.read = mem_read;
    ce_blt_init(&b, &c, &hw);
    return ce_blt_image_ok(&b);
}

int main(int argc, char **argv)
{
    unsigned char *img;
    size_t n = 0;
    FILE *o;
    p_u32 crc;

    if (argc == 3 && strcmp(argv[1], "-c") == 0) {
        img = slurp(argv[2], &n);
        if (!img) {
            fprintf(stderr, "bltsum: cannot read %s\n", argv[2]);
            return 2;
        }
        if (image_ok(img, n)) {
            printf("bltsum: %s: size %lu, signature ok\n", argv[2], (unsigned long)n);
            return 0;
        }
        printf("bltsum: %s: not a valid signed image\n", argv[2]);
        return 1;
    }
    if (argc != 3) {
        fprintf(stderr, "usage: bltsum in.bin out.bin | bltsum -c file.bin\n");
        return 2;
    }
    img = slurp(argv[1], &n);
    if (!img) {
        fprintf(stderr, "bltsum: cannot read %s\n", argv[1]);
        return 2;
    }
    while (n & 3u)
        img[n++] = 0xFFu;
    if (n < CE_BLT_IMG_MIN || n > 0x100000UL) {
        fprintf(stderr, "bltsum: %s is %lu bytes: not an application image\n", argv[1],
                (unsigned long)n);
        return 2;
    }
    crc = ce_blt_image_sign(img, (p_u32)n);
    o = fopen(argv[2], "wb");
    if (!o || fwrite(img, 1, n, o) != n || fclose(o) != 0) {
        fprintf(stderr, "bltsum: cannot write %s\n", argv[2]);
        return 2;
    }
    printf("bltsum: %s: %lu bytes, crc32 %08lx\n", argv[2], (unsigned long)n, (unsigned long)crc);
    return 0;
}
