/* mkini.c - writes the TunerStudio .ini from a template and the tune layout.
 *
 * Copies the template (argv[1]) to stdout, replacing these tokens:
 *   @SIGNATURE@  the firmware signature (ce_version.h)
 *   @PAGESIZE@   CE_PAGE_SIZE
 *   @OCHSIZE@    CE_OCH_SIZE
 *   @CONSTANTS@  one line per field of ce_cfg_fields (a whole line by itself)
 *   @SETTINGS@   a dialog field line per scalar (a whole line by itself)
 * The page layout therefore exists in one place only: CE_CFG_SCALARS / CE_CFG_ARRAYS.
 * Universal C (C89). */
#include <stdio.h>
#include <string.h>
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_version.h"

/* number of quoted options in a bit-field option list */
static int count_opts(const char *s)
{
    int n = 0, inq = 0;
    for (; *s; s++)
        if (*s == '"') {
            if (!inq)
                n++;
            inq = !inq;
        }
    return n;
}

static void constants(FILE *o)
{
    int i, bits, n;

    for (i = 0; i < ce_cfg_nfields; i++) {
        const ce_field *f = &ce_cfg_fields[i];
        if (f->rows) {
            fprintf(o, "   %-16s = array, %s, %4d, ", f->name, f->type, f->offset);
            if (f->cols > 1)
                fprintf(o, "[%dx%d]", f->cols, f->rows);
            else
                fprintf(o, "[%d]", f->rows);
            fprintf(o, ", \"%s\", %s, 0, %s, %s, %d\n", f->units, f->scale, f->lo, f->hi,
                    f->digits);
        } else if (f->opts[0]) {
            n = count_opts(f->opts);
            for (bits = 1; (1 << bits) < n; bits++)
                ;
            fprintf(o, "   %-16s = bits, %s, %4d, [0:%d], %s\n", f->name, f->type, f->offset,
                    bits - 1, f->opts);
        } else {
            fprintf(o, "   %-16s = scalar, %s, %4d, \"%s\", %s, 0, %s, %s, %d\n", f->name,
                    f->type, f->offset, f->units, f->scale, f->lo, f->hi, f->digits);
        }
    }
}

static void settings(FILE *o)
{
    int i;
    for (i = 0; i < ce_cfg_nfields; i++)
        if (!ce_cfg_fields[i].rows)
            fprintf(o, "      field = \"%s\", %s\n", ce_cfg_fields[i].name, ce_cfg_fields[i].name);
}

/* writes line, replacing inline tokens; returns 0 on an unknown token */
static int line_out(FILE *o, const char *s, long lineno)
{
    const char *at, *end;
    size_t n;

    while ((at = strchr(s, '@')) != 0 && (end = strchr(at + 1, '@')) != 0) {
        fwrite(s, 1, (size_t)(at - s), o);
        n = (size_t)(end - at - 1);
        if (n == 9 && memcmp(at + 1, "SIGNATURE", n) == 0)
            fputs(CE_SIGNATURE, o);
        else if (n == 8 && memcmp(at + 1, "PAGESIZE", n) == 0)
            fprintf(o, "%d", CE_PAGE_SIZE);
        else if (n == 7 && memcmp(at + 1, "OCHSIZE", n) == 0)
            fprintf(o, "%d", CE_OCH_SIZE);
        else {
            fprintf(stderr, "mkini: line %ld: unknown token\n", lineno);
            return 0;
        }
        s = end + 1;
    }
    fputs(s, o);
    return 1;
}

int main(int argc, char **argv)
{
    char buf[1024];
    FILE *in;
    long lineno = 0;
    int ok = 1;

    if (argc != 2) {
        fputs("usage: mkini template.ini.in > out.ini\n", stderr);
        return 2;
    }
    in = fopen(argv[1], "r");
    if (!in) {
        fprintf(stderr, "mkini: cannot open %s\n", argv[1]);
        return 1;
    }
    while (ok && fgets(buf, (int)sizeof(buf), in)) {
        lineno++;
        if (strncmp(buf, "@CONSTANTS@", 11) == 0)
            constants(stdout);
        else if (strncmp(buf, "@SETTINGS@", 10) == 0)
            settings(stdout);
        else
            ok = line_out(stdout, buf, lineno);
    }
    fclose(in);
    if (fflush(stdout) != 0 || ferror(stdout))
        ok = 0;
    return ok ? 0 : 1;
}
