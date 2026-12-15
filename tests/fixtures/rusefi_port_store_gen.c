/* rusefi_port_store_gen.c - makes rusefi_port_store.h (test_upgrade.c). Not part of any build: it is
 * compiled against the sources of the rusefi-port firmware, not this tree's:
 *     mkdir rp && git archive 8641ab5 src | tar -x -C rp
 *     cc -Irp/src/core -o gen tests/fixtures/rusefi_port_store_gen.c rp/src/core/*.c -lm
 *     ./gen tests/fixtures/rusefi_port_store.h
 * (a host tool: double precision and stdio are fine here) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ce_cfg.h"
#include "ce_store.h"

#define SEC 131072
static unsigned char sec[SEC];
static unsigned char p1[CE_PAGE_SIZE], p2[CE_PAGE2_SIZE];
static ce_cfg c, d;

static int io_erase(void *x) { (void)x; memset(sec, 0xFF, sizeof(sec)); return 1; }
static int io_word(void *x, size_t off, p_u32 v)
{
    (void)x;
    sec[off] &= (unsigned char)v; sec[off + 1] &= (unsigned char)(v >> 8);
    sec[off + 2] &= (unsigned char)(v >> 16); sec[off + 3] &= (unsigned char)(v >> 24);
    return 1;
}

static unsigned long rs = 12345;
static unsigned long rnd(void) { rs = rs * 1103515245UL + 12345UL; return (rs >> 8) & 0xFFFFFFUL; }

static int nopts(const char *o)
{
    int n = 0;
    if (!o || !*o) return 0;
    while (*o) { if (*o == '"') n++; o++; }
    return n / 2;
}

static int cmpl(const void *a, const void *b)
{
    long x = *(const long *)a, y = *(const long *)b;
    return x < y ? -1 : x > y;
}

static void put(unsigned char *pg, const ce_field *f, int k, long v)
{
    int sz = ce_type_size(f->type);
    unsigned char *p = pg + f->offset + k * sz;
    unsigned long u = (unsigned long)v;
    p[0] = (unsigned char)u;
    if (sz > 1) p[1] = (unsigned char)(u >> 8);
    if (sz > 2) { p[2] = (unsigned char)(u >> 16); p[3] = (unsigned char)(u >> 24); }
}

static long get(const unsigned char *pg, const ce_field *f, int k)
{
    int sz = ce_type_size(f->type);
    const unsigned char *p = pg + f->offset + k * sz;
    unsigned long u = p[0];
    if (sz > 1) u |= (unsigned long)p[1] << 8;
    if (sz > 2) u |= (unsigned long)p[2] << 16 | (unsigned long)p[3] << 24;
    if (f->type[0] == 'S') {
        if (sz == 1 && u >= 0x80UL) return (long)u - 256;
        if (sz == 2 && u >= 0x8000UL) return (long)u - 65536L;
    }
    return (long)u;
}

static void save(int id)
{
    const unsigned char *pages[2];
    size_t sizes[2];
    ce_store_io io;

    pages[0] = p1; pages[1] = p2; sizes[0] = sizeof(p1); sizes[1] = sizeof(p2);
    memset(&io, 0, sizeof(io));
    io.erase = io_erase;
    io.word = io_word;
    if (!ce_store_save(sec, sizeof(sec), &io, id, pages, sizes)) { fprintf(stderr, "save failed\n"); exit(1); }
}

int main(int argc, char **argv)
{
    int i, k, n, a, pass, changed = 0, elems = 0, nf = 0;
    size_t used;
    FILE *o;
    long v[1024];

    if (argc < 2) return 2;
    memset(sec, 0xFF, sizeof(sec));
    ce_cfg_defaults(&c);
    if (!ce_cfg_preset(&c, CE_PRESET_NB2)) return 1;     /* a 2003-05 car, as one would set it up */
    if (ce_cfg_check(&c)) { fprintf(stderr, "preset fails: %s\n", ce_cfg_check(&c)); return 1; }
    /* the factory burn first: records the newer ones must win over */
    ce_cfg_encode(&c, p1);
    ce_cfg2_encode(&c, p2);
    save(0);
    save(1);
    /* every field: values drawn in its range (an array sorted, so bins stay ascending), kept when the
       tune still passes that firmware's checks */
    for (pass = 0; pass < 6; pass++) {
        for (i = 0; i < ce_cfg_nfields; i++) {
            const ce_field *f = &ce_cfg_fields[i];
            double sc = *f->scale ? atof(f->scale) : 1.0, lo = atof(f->lo) / sc, hi = atof(f->hi) / sc;
            long rlo = (long)(lo + (lo < 0 ? -0.5 : 0.5)), rhi = (long)(hi + (hi < 0 ? -0.5 : 0.5));
            int no = nopts(f->opts);
            unsigned char *pg = f->page ? p2 : p1;
            const char *why;

            n = f->rows ? f->rows * f->cols : 1;
            if (no > 0) { rlo = 0; rhi = no - 1; }
            if (strcmp(f->name, "tune_layout") == 0 || strcmp(f->name, "tune2_layout") == 0)
                continue;
            for (a = 0; a < 8; a++) {
                ce_cfg_encode(&c, p1);
                ce_cfg2_encode(&c, p2);
                for (k = 0; k < n; k++)
                    v[k] = rlo + (long)(rnd() % (unsigned long)(rhi - rlo + 1));
                if (n > 1 && (a & 1) == 0)
                    qsort(v, (size_t)n, sizeof(v[0]), cmpl);
                for (k = 0; k < n; k++)
                    put(pg, f, k, v[k]);
                d = c;
                ce_cfg_decode(&d, p1);
                ce_cfg2_decode(&d, p2);
                why = ce_cfg_check(&d);
                if (!why) { c = d; break; }
            }
        }
    }
    ce_cfg_defaults(&d);
    ce_cfg_encode(&c, p1);
    ce_cfg2_encode(&c, p2);
    {
        static unsigned char q1[CE_PAGE_SIZE], q2[CE_PAGE2_SIZE];
        ce_cfg_encode(&d, q1);
        ce_cfg2_encode(&d, q2);
        for (i = 0; i < ce_cfg_nfields; i++) {
            const ce_field *f = &ce_cfg_fields[i];
            int ch = 0;
            n = f->rows ? f->rows * f->cols : 1;
            for (k = 0; k < n; k++) {
                elems++;
                if (get(f->page ? p2 : p1, f, k) != get(f->page ? q2 : q1, f, k)) { changed++; ch = 1; }
            }
            if (!ch) fprintf(stderr, "unchanged: %s\n", f->name);
            nf += ch;
        }
    }
    fprintf(stderr, "fields %d, changed %d; elements %d, changed %d\n", ce_cfg_nfields, nf, elems, changed);
    if (ce_cfg_check(&c)) return 1;
    save(0);           /* TunerStudio burns page 1, then page 2 */
    save(1);
    used = ce_store_free(sec, sizeof(sec));
    o = fopen(argv[1], "w");
    if (!o) return 1;
    fprintf(o, "/* rusefi_port_store.h - a tune as the rusefi-port firmware (8641ab5) stores it: the used part of its\n"
               " * tune sector (sector 11 on the F405; the rest is blank), written by that firmware's own ce_store_save:\n"
               " * a factory burn of the 2003-05 preset, then pages 1 and 2 of a tune whose every field was set to a\n"
               " * value of its range that still passes that firmware's checks. And that firmware's field table, to\n"
               " * read the records as it did. Made by a generator built against the rusefi-port sources; not edited. */\n");
    fprintf(o, "#define RP_STORE_USED %lu\n", (unsigned long)used);
    fprintf(o, "static const unsigned char rp_store[%lu] = {", (unsigned long)used);
    for (i = 0; i < (int)used; i++)
        fprintf(o, "%s%u,", (i % 24) ? "" : "\n    ", sec[i]);
    fprintf(o, "\n};\n");
    fprintf(o, "typedef struct { const char *name; const char *type; int page, offset, n; const char *scale; } rp_field;\n");
    fprintf(o, "static const rp_field rp_fields[] = {\n");
    for (i = 0; i < ce_cfg_nfields; i++) {
        const ce_field *f = &ce_cfg_fields[i];
        fprintf(o, "    { \"%s\", \"%s\", %d, %d, %d, \"%s\" },\n", f->name, f->type, f->page, f->offset,
                f->rows ? f->rows * f->cols : 1, f->scale);
    }
    fprintf(o, "    { 0, 0, 0, 0, 0, 0 }\n};\n");
    fclose(o);
    fprintf(stderr, "store used %lu bytes\n", (unsigned long)used);
    return 0;
}
