/* mkrdisk.c - write the read-only FAT12 volume the USB mass storage exposes (ce_rdisk) to a
 * file, so it can be checked with fsck.fat, loop-mounted, or flashed anywhere an image is
 * wanted:  mkrdisk out.img file...   (each file is stored under its own 8.3 name, or as
 * NAME.EXT=file; a file packed by mksecz is stored as the file it unpacks to).
 * The firmware computes the same sectors on the fly from the files in flash. Host tool (C99,
 * standard library only). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ce_rdisk.h"

static unsigned char *slurp(const char *path, unsigned long *len)
{
    FILE *f = fopen(path, "rb");
    unsigned char *b;
    long n;

    if (!f)
        return 0;
    fseek(f, 0, SEEK_END);
    n = ftell(f);
    fseek(f, 0, SEEK_SET);
    b = malloc((size_t)n + 1u);
    if (b && fread(b, 1, (size_t)n, f) != (size_t)n) {
        free(b);
        b = 0;
    }
    fclose(f);
    *len = (unsigned long)n;
    return b;
}

int main(int argc, char **argv)
{
    static ce_rdisk d;
    unsigned char sec[512];
    FILE *o;
    unsigned long i, len;
    int a;

    if (argc < 3) {
        fprintf(stderr, "usage: mkrdisk out.img file...\n");
        return 2;
    }
    ce_rdisk_init(&d, "CEFI", 2026, 1, 1);
    for (a = 2; a < argc; a++) {
        const char *base = strrchr(argv[a], '/');
        char *eq = strchr(argv[a], '=');
        unsigned char *data = slurp(eq ? eq + 1 : argv[a], &len);

        base = base ? base + 1 : argv[a];
        if (eq) {
            *eq = '\0';
            base = argv[a];
        }
        if (!data || (!ce_rdisk_add_packed(&d, base, data, (p_u32)len) &&
                      !ce_rdisk_add(&d, base, data, (p_u32)len))) {
            fprintf(stderr, "mkrdisk: cannot add %s (8.3 name?)\n", argv[a]);
            return 1;
        }
    }
    ce_rdisk_close(&d);
    o = fopen(argv[1], "wb");
    if (!o)
        return 1;
    for (i = 0; i < ce_rdisk_blocks(&d); i++) {
        if (ce_rdisk_read(&d, (p_u32)i, sec) != 0 || fwrite(sec, 1, 512, o) != 512)
            return 1;
    }
    fclose(o);
    printf("mkrdisk: %s, %lu sectors, files from sector %lu\n", argv[1], (unsigned long)ce_rdisk_blocks(&d),
           (unsigned long)d.data0);
    return 0;
}
