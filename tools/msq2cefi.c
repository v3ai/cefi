/* msq2cefi.c - converts a TunerStudio .msq saved from rusEFI into a cefi .msq.
 *
 *   msq2cefi [--pullup V] in.msq out.msq      (out.msq "-" writes to stdout)
 *
 * The cefi tune is built on the factory tune (ce_cfg_defaults); every rusEFI constant
 * that has a cefi counterpart is converted into it, clamped to cefi's limits, and the
 * result is written as an .msq by cefi's constant names (ini/cefi.ini). A report on
 * stdout lists what was mapped, what was clamped and what could not be carried over.
 * Exit status: 0 done, 1 unusable input or output, 2 written but cefi's own tune check
 * rejects the result or a setting had to be guessed (the report says which), 64 bad
 * usage.
 *
 * rusEFI names, units and enum labels come from rusEFI's public rusefi_config.txt and
 * tunerstudio.template.ini (github.com/rusefi/rusefi, firmware/integration and
 * firmware/tunerstudio); no rusEFI code is used. MPX4250 / MPX4100 transfer functions are
 * from the NXP data sheets.
 *
 * Tables are resampled by index: a source axis of n points becomes m points at the
 * fractional indices i*(n-1)/(m-1), the values are interpolated (bilinear) in the
 * source's own axis units. Same size means the axes and values are copied unchanged.
 *
 * Host tool: C99, standard library, plus the tune layout from src/core. */
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ce_cfg.h"
#include "ce_version.h"
#include "ce_tt.h"
#include "ce_pagetab.h"
#include "ce_trigrf.h"

#define MAX_FILE   (64L * 1024L * 1024L)
#define MAX_CONST  20000
#define MAX_ATTR   64
#define MAX_VALUES (1L << 20)

#if defined(__GNUC__)
#  define PRINTF_LIKE __attribute__((format(printf, 2, 3)))
#else
#  define PRINTF_LIKE
#endif

/* ================================================================ report */

typedef struct lines {
    char **v;
    int n, cap;
} lines;

static lines r_mapped, r_clamped, r_notes, r_missing, r_skipped;
static const char *guessed;      /* a setting that had to be guessed: exit 2 */

static void add_line(lines *l, const char *s)
{
    if (l->n == l->cap) {
        int nc = l->cap ? l->cap * 2 : 64;
        char **nv = (char **)realloc(l->v, (size_t)nc * sizeof(char *));
        if (!nv)
            return;
        l->v = nv;
        l->cap = nc;
    }
    l->v[l->n] = (char *)malloc(strlen(s) + 1);
    if (l->v[l->n]) {
        strcpy(l->v[l->n], s);
        l->n++;
    }
}

static void rpt(lines *l, const char *fmt, ...) PRINTF_LIKE;
static void rpt(lines *l, const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    add_line(l, buf);
}

static void free_lines(lines *l)
{
    int i;
    for (i = 0; i < l->n; i++)
        free(l->v[i]);
    free(l->v);
    l->v = NULL;
    l->n = l->cap = 0;
}

/* ================================================================ msq reader */

typedef struct kv {
    char *name, *units, *text;
    int rows, cols;              /* 0 when the attribute is absent */
} kv;

static kv *consts;
static int nconst, capconst;

/* Name index over consts: open addressing, linear probing, slot = index + 1 (0 = empty).
   HSLOTS is a power of two more than twice MAX_CONST, so a probe always ends. */
#define HSLOTS 65536
static int hslot[HSLOTS];

static unsigned long hash_name(const char *s)
{
    unsigned long h = 2166136261UL;          /* FNV-1a, kept to 32 bits */
    while (*s) {
        h ^= (unsigned char)*s++;
        h = (h * 16777619UL) & 0xffffffffUL;
    }
    return h;
}

/* The slot holding name, or the empty slot where it would go. */
static int hfind_slot(const char *name)
{
    unsigned long i = hash_name(name) & (HSLOTS - 1);
    while (hslot[i] && strcmp(consts[hslot[i] - 1].name, name))
        i = (i + 1) & (HSLOTS - 1);
    return (int)i;
}
static char sig_in[128];
static int bad_tags;             /* tags that could not be read */

static char *dup_n(const char *s, size_t n)
{
    char *p = (char *)malloc(n + 1);
    if (p) {
        memcpy(p, s, n);
        p[n] = 0;
    }
    return p;
}

/* XML text -> plain text: the five named entities and numeric references */
static char *xml_decode(const char *s, size_t n)
{
    char *o = (char *)malloc(n + 1);
    size_t i = 0, k = 0;
    if (!o)
        return NULL;
    while (i < n) {
        if (s[i] == '&') {
            size_t j = i + 1;
            while (j < n && j - i < 12 && s[j] != ';')
                j++;
            if (j < n && s[j] == ';') {
                size_t len = j - i - 1;
                const char *e = s + i + 1;
                int ch = -1;
                if (len == 3 && !strncmp(e, "amp", 3))
                    ch = '&';
                else if (len == 2 && !strncmp(e, "lt", 2))
                    ch = '<';
                else if (len == 2 && !strncmp(e, "gt", 2))
                    ch = '>';
                else if (len == 4 && !strncmp(e, "quot", 4))
                    ch = '"';
                else if (len == 4 && !strncmp(e, "apos", 4))
                    ch = '\'';
                else if (len >= 2 && e[0] == '#') {
                    char tmp[12];
                    char *end;
                    long v;
                    memcpy(tmp, e + 1, len - 1);
                    tmp[len - 1] = 0;
                    v = (tmp[0] == 'x' || tmp[0] == 'X') ? strtol(tmp + 1, &end, 16)
                                                         : strtol(tmp, &end, 10);
                    if (*end == 0 && v > 0)
                        ch = v < 128 ? (int)v : '?';
                }
                if (ch >= 0) {
                    o[k++] = (char)ch;
                    i = j + 1;
                    continue;
                }
            }
        }
        o[k++] = s[i++];
    }
    o[k] = 0;
    return o;
}

static const char *find_str(const char *p, const char *end, const char *pat)
{
    size_t m = strlen(pat);
    for (; p + m <= end; p++)
        if (*p == pat[0] && !memcmp(p, pat, m))
            return p;
    return NULL;
}

static int is_name_char(int c)
{
    return isalnum(c) || c == '_' || c == ':' || c == '-' || c == '.';
}

typedef struct attr {
    char name[40];
    char *val;
} attr;

/* Reads the attributes of a tag starting after its name. Returns the position after '>'
   (or at the end of the buffer if the tag is cut off); *selfclose is set for "/>". */
static const char *read_attrs(const char *p, const char *end, attr *a, int *na, int *selfclose)
{
    *na = 0;
    *selfclose = 0;
    while (p < end) {
        while (p < end && isspace((unsigned char)*p))
            p++;
        if (p >= end)
            break;
        if (*p == '>')
            return p + 1;
        if (*p == '/') {
            if (p + 1 < end && p[1] == '>') {
                *selfclose = 1;
                return p + 2;
            }
            p++;
            continue;
        }
        if (is_name_char((unsigned char)*p)) {
            const char *s = p;
            size_t len;
            while (p < end && is_name_char((unsigned char)*p))
                p++;
            len = (size_t)(p - s);
            while (p < end && isspace((unsigned char)*p))
                p++;
            if (p < end && *p == '=') {
                char q;
                const char *vs;
                p++;
                while (p < end && isspace((unsigned char)*p))
                    p++;
                if (p < end && (*p == '"' || *p == '\'')) {
                    q = *p++;
                    vs = p;
                    while (p < end && *p != q)
                        p++;
                    if (*na < MAX_ATTR && len < sizeof(a[0].name)) {
                        memcpy(a[*na].name, s, len);
                        a[*na].name[len] = 0;
                        a[*na].val = xml_decode(vs, (size_t)(p - vs));
                        (*na)++;
                    }
                    if (p < end)
                        p++;
                    continue;
                }
            }
            continue;
        }
        p++;                     /* stray character inside a tag */
    }
    return end;
}

static const char *attr_get(const attr *a, int na, const char *name)
{
    int i;
    for (i = 0; i < na; i++)
        if (!strcmp(a[i].name, name))
            return a[i].val ? a[i].val : "";
    return NULL;
}

static int attr_int(const attr *a, int na, const char *name)
{
    const char *s = attr_get(a, na, name);
    char *end;
    long v;
    if (!s)
        return 0;
    v = strtol(s, &end, 10);
    return (end != s && v > 0 && v < 100000L) ? (int)v : 0;
}

static char *trim_copy(const char *s, size_t n)
{
    while (n && isspace((unsigned char)*s)) {
        s++;
        n--;
    }
    while (n && isspace((unsigned char)s[n - 1]))
        n--;
    return xml_decode(s, n);
}

static void add_const(char *name, char *units, char *text, int rows, int cols)
{
    int slot;
    if (!name || !units || !text) {
        free(name);
        free(units);
        free(text);
        return;
    }
    slot = hfind_slot(name);
    if (hslot[slot]) {                       /* the first definition wins */
        free(name);
        free(units);
        free(text);
        return;
    }
    if (nconst >= MAX_CONST) {
        free(name);
        free(units);
        free(text);
        return;
    }
    if (nconst == capconst) {
        int nc = capconst ? capconst * 2 : 1024;
        kv *nk = (kv *)realloc(consts, (size_t)nc * sizeof(kv));
        if (!nk) {
            free(name);
            free(units);
            free(text);
            return;
        }
        consts = nk;
        capconst = nc;
    }
    consts[nconst].name = name;
    consts[nconst].units = units;
    consts[nconst].text = text;
    consts[nconst].rows = rows;
    consts[nconst].cols = cols;
    nconst++;
    hslot[slot] = nconst;
}

/* A tolerant scan: it looks only for <constant> and <versionInfo> elements, so a cut-off
   or garbled file yields whatever was complete and never reads outside the buffer. */
static void parse_msq(const char *b, size_t n)
{
    const char *p = b, *end = b + n;
    attr a[MAX_ATTR];
    int na, sc, i;

    while (p < end) {
        const char *lt = (const char *)memchr(p, '<', (size_t)(end - p));
        const char *ns;
        size_t len;
        if (!lt)
            break;
        p = lt + 1;
        if (p >= end)
            break;
        if (end - p >= 3 && !memcmp(p, "!--", 3)) {
            const char *e = find_str(p, end, "-->");
            p = e ? e + 3 : end;
            continue;
        }
        if (end - p >= 8 && !memcmp(p, "![CDATA[", 8)) {
            const char *e = find_str(p, end, "]]>");
            p = e ? e + 3 : end;
            continue;
        }
        if (*p == '?' || *p == '!' || *p == '/') {
            const char *e = (const char *)memchr(p, '>', (size_t)(end - p));
            p = e ? e + 1 : end;
            continue;
        }
        ns = p;
        while (p < end && is_name_char((unsigned char)*p))
            p++;
        len = (size_t)(p - ns);
        if (len == 0) {
            bad_tags++;
            continue;
        }
        if (len == 8 && !memcmp(ns, "constant", 8)) {
            const char *name, *units;
            const char *tstart, *tend;
            p = read_attrs(p, end, a, &na, &sc);
            name = attr_get(a, na, "name");
            units = attr_get(a, na, "units");
            if (!name || !*name) {
                bad_tags++;
            } else if (sc) {
                add_const(dup_n(name, strlen(name)), dup_n(units ? units : "", units ? strlen(units) : 0),
                          dup_n("", 0), 0, 0);
            } else {
                tstart = p;
                while (p < end && *p != '<')
                    p++;
                tend = p;
                if (p < end && !find_str(p, p + (end - p < 11 ? end - p : 11), "</constant"))
                    bad_tags++;      /* a nested or foreign tag: take the text up to it */
                add_const(dup_n(name, strlen(name)), dup_n(units ? units : "", units ? strlen(units) : 0),
                          trim_copy(tstart, (size_t)(tend - tstart)), attr_int(a, na, "rows"),
                          attr_int(a, na, "cols"));
            }
        } else if (len == 11 && !memcmp(ns, "versionInfo", 11)) {
            const char *s;
            p = read_attrs(p, end, a, &na, &sc);
            s = attr_get(a, na, "signature");
            if (s) {
                strncpy(sig_in, s, sizeof(sig_in) - 1);
                sig_in[sizeof(sig_in) - 1] = 0;
            }
        } else {
            p = read_attrs(p, end, a, &na, &sc);
        }
        for (i = 0; i < na; i++)
            free(a[i].val);
    }
}

static void free_consts(void)
{
    int i;
    for (i = 0; i < nconst; i++) {
        free(consts[i].name);
        free(consts[i].units);
        free(consts[i].text);
    }
    free(consts);
    consts = NULL;
    nconst = capconst = 0;
    memset(hslot, 0, sizeof(hslot));
}

static const kv *find(const char *name)
{
    int s = hfind_slot(name);
    return hslot[s] ? &consts[hslot[s] - 1] : NULL;
}

static int parse_double(const char *s, size_t n, double *out)
{
    char buf[64];
    char *end;
    double v;
    if (n == 0 || n >= sizeof(buf))
        return 0;
    memcpy(buf, s, n);
    buf[n] = 0;
    v = strtod(buf, &end);
    if (*end != 0 || !isfinite(v))
        return 0;
    *out = v;
    return 1;
}

/* a scalar number; 0 if absent or not a number */
static int get_num(const char *name, double *out)
{
    const kv *k = find(name);
    if (!k)
        return 0;
    return parse_double(k->text, strlen(k->text), out);
}

/* a list or table: all values, row by row. 0 if absent or any value is not a number. */
static int get_vec(const char *name, double **out, int *n, int *rows, int *cols, const char **units)
{
    const kv *k = find(name);
    const char *p;
    double *v;
    long cnt = 0, cap = 64;
    if (!k)
        return 0;
    v = (double *)malloc((size_t)cap * sizeof(double));
    if (!v)
        return 0;
    p = k->text;
    while (*p) {
        const char *s;
        while (isspace((unsigned char)*p))
            p++;
        if (!*p)
            break;
        s = p;
        while (*p && !isspace((unsigned char)*p))
            p++;
        if (cnt >= cap) {
            double *nv;
            cap *= 2;
            nv = (double *)realloc(v, (size_t)cap * sizeof(double));
            if (!nv) {
                free(v);
                return 0;
            }
            v = nv;
        }
        if (cnt >= MAX_VALUES || !parse_double(s, (size_t)(p - s), &v[cnt])) {
            free(v);
            return 0;
        }
        cnt++;
    }
    if (cnt == 0) {
        free(v);
        return 0;
    }
    *out = v;
    *n = (int)cnt;
    *rows = k->rows;
    *cols = k->cols;
    if (units)
        *units = k->units;
    return 1;
}

/* an enum or text constant, without its quotes, lower case */
static int get_str(const char *name, char *out, size_t cap)
{
    const kv *k = find(name);
    const char *s;
    size_t n, i;
    if (!k)
        return 0;
    s = k->text;
    n = strlen(s);
    while (n && (s[0] == '"' || isspace((unsigned char)s[0]))) {
        s++;
        n--;
    }
    while (n && (s[n - 1] == '"' || isspace((unsigned char)s[n - 1])))
        n--;
    if (n >= cap)
        n = cap - 1;
    for (i = 0; i < n; i++)
        out[i] = (char)tolower((unsigned char)s[i]);
    out[n] = 0;
    return 1;
}

/* ================================================================ the cefi tune */

/* the tune pages (page 1, page 2, page 4); a field's f->page says which, f->offset is within it */
static unsigned char page[CE_PAGE_SIZE];
static unsigned char page2[CE_PAGE2_SIZE];
static unsigned char page4[CE_P4_RECORD_SIZE];
static ce_trigchk_scratch chk_scr;           /* ce_trigrf_check's work space (the firmware lends the big buffer) */
static unsigned char page3[CE_PAGE3_SIZE];   /* the Lua script text, zero-terminated (not a ce_cfg page) */

static unsigned char *page_of(const ce_field *f)
{
    return f->page == CE_PG_SECOND ? page4 : (f->page ? page2 : page);
}

static const ce_field *field(const char *name)
{
    int i;
    for (i = 0; i < ce_cfg_nfields; i++)
        if (!strcmp(ce_cfg_fields[i].name, name))
            return &ce_cfg_fields[i];
    fprintf(stderr, "msq2cefi: internal error: no cefi field '%s'\n", name);
    exit(70);
}

static int opt_count(const char *s)
{
    int n = 0, inq = 0;
    if (!strcmp(s, CE_OPTS_TT))
        return CE_TT_COUNT;              /* the rusEFI trigger type names */
    for (; *s; s++)
        if (*s == '"') {
            if (!inq)
                n++;
            inq = !inq;
        }
    return n;
}

/* the i-th quoted option of a bit-field list, copied to out */
static int opt_get(const char *s, int idx, char *out, size_t cap)
{
    int n = -1, inq = 0;
    size_t k = 0;
    if (!strcmp(s, CE_OPTS_TT)) {
        const char *nm = idx >= 0 && idx < CE_TT_COUNT ? ce_tt_name(idx) : "";
        if (!nm[0])
            return 0;
        for (; *nm && k + 1 < cap; nm++)
            out[k++] = *nm;
        out[k] = 0;
        return 1;
    }
    for (; *s; s++) {
        if (*s == '"') {
            if (!inq)
                n++;
            else if (n == idx) {
                out[k] = 0;
                return 1;
            }
            inq = !inq;
        } else if (inq && n == idx && k + 1 < cap) {
            out[k++] = *s;
        }
    }
    return 0;
}

static double field_lo(const ce_field *f)
{
    return f->opts[0] ? 0.0 : strtod(f->lo, NULL) + (double)CE_FIELD_TRANSLATE(f);
}

static double field_hi(const ce_field *f)
{
    return f->opts[0] ? (double)(opt_count(f->opts) - 1) : strtod(f->hi, NULL) + (double)CE_FIELD_TRANSLATE(f);
}

static double field_scale(const ce_field *f)
{
    return f->opts[0] ? 1.0 : strtod(f->scale, NULL);
}

static void raw_limits(const char *type, long *lo, long *hi)
{
    if (!strcmp(type, "BIT")) {
        *lo = 0; *hi = 1;
    } else if (!strcmp(type, "U08")) {
        *lo = 0; *hi = 255;
    } else if (!strcmp(type, "S08")) {
        *lo = -128; *hi = 127;
    } else if (!strcmp(type, "U16")) {
        *lo = 0; *hi = 65535L;
    } else if (!strcmp(type, "S16")) {
        *lo = -32768L; *hi = 32767L;
    } else {
        *lo = 0; *hi = 2147483647L;      /* U32, kept to what a 32-bit long holds: no field goes further */
    }
}

static long raw_get(const ce_field *f, int idx)
{
    const unsigned char *p = page_of(f) + f->offset + idx * ce_type_size(f->type);
    unsigned long u;
    long v;
    if (f->ty == CE_T_BIT)
        return (p[0] >> f->bit) & 1;
    if (!strcmp(f->type, "U08"))
        return p[0];
    if (!strcmp(f->type, "S08"))
        return p[0] >= 128 ? (long)p[0] - 256 : (long)p[0];
    if (ce_type_size(f->type) == 4) {
        u = (unsigned long)p[0] | ((unsigned long)p[1] << 8) | ((unsigned long)p[2] << 16) |
            ((unsigned long)p[3] << 24);
        return u > 2147483647UL ? 2147483647L : (long)u;      /* as raw_limits */
    }
    v = (long)p[0] | ((long)p[1] << 8);
    if (!strcmp(f->type, "S16") && v >= 32768L)
        v -= 65536L;
    return v;
}

static void raw_put(const ce_field *f, int idx, long v)
{
    unsigned char *p = page_of(f) + f->offset + idx * ce_type_size(f->type);
    unsigned long u = (unsigned long)v;     /* two's complement, whatever the width */
    int k;
    if (f->ty == CE_T_BIT) {            /* one bit of the byte: its neighbours stay */
        p[0] = (unsigned char)((p[0] & ~(1u << f->bit)) | ((unsigned)(v & 1) << f->bit));
        return;
    }
    for (k = 0; k < ce_type_size(f->type); k++)
        p[k] = (unsigned char)((u >> (8 * k)) & 0xFFu);
}

/* a pin of the controller itself, which rusEFI names ("PC10", "NONE") and cefi numbers: 1 + 16 x port
   (A = 0) + bit, 0 for none. s is lower case (get_str). -1: not such a name. */
static int mcu_pin(const char *s)
{
    int bit;

    if (!strcmp(s, "none"))
        return 0;
    if (s[0] != 'p' || s[1] < 'a' || s[1] > 'i' || !isdigit((unsigned char)s[2]))
        return -1;
    bit = s[2] - '0';
    if (s[3] != 0) {
        if (bit != 1 || !isdigit((unsigned char)s[3]) || s[4] != 0)
            return -1;
        bit = 10 + (s[3] - '0');
    }
    return bit > 15 ? -1 : 1 + 16 * (s[1] - 'a') + bit;
}

/* the fields that hold such a pin: the secondary TunerStudio UART's */
static int is_mcu_pin(const char *name)
{
    return !strcmp(name, "binarySerialTxPin") || !strcmp(name, "binarySerialRxPin");
}

/* An F32 field holds the float itself (rusEFI's float, copied via strtod then (float), no
   rescale); a NaN or Inf already in the page reads as 0. */
static double f32_get(const ce_field *f, int idx)
{
    const unsigned char *p = page_of(f) + f->offset + idx * 4;
    int ok;
    float v = ce_f32_from_bits((unsigned long)p[0] | ((unsigned long)p[1] << 8) |
                               ((unsigned long)p[2] << 16) | ((unsigned long)p[3] << 24), &ok);
    return (double)v;
}

static void f32_put(const ce_field *f, int idx, double user)
{
    unsigned char *p = page_of(f) + f->offset + idx * 4;
    unsigned long u = ce_f32_to_bits((float)user);
    p[0] = (unsigned char)(u & 0xFFu);
    p[1] = (unsigned char)((u >> 8) & 0xFFu);
    p[2] = (unsigned char)((u >> 16) & 0xFFu);
    p[3] = (unsigned char)((u >> 24) & 0xFFu);
}

/* user-unit value of element idx of a field of the tune built so far */
static double user_get(const ce_field *f, int idx)
{
    return f->ty == CE_T_F32 ? f32_get(f, idx) : (double)(raw_get(f, idx) + CE_FIELD_TRANSLATE(f)) * field_scale(f);
}

/* user-unit value of a field of the tune built so far */
static double cur(const char *name, int idx)
{
    return user_get(field(name), idx);
}

/* clamp bookkeeping: one line per field with the first example and a count */
typedef struct clampent {
    char name[40];
    int n;
    char first[200];
} clampent;
static clampent clamps[256];
static int nclamps;

static void note_clamp(const ce_field *f, int idx, double from, double to)
{
    int i;
    char buf[200];
    for (i = 0; i < nclamps; i++)
        if (!strcmp(clamps[i].name, f->name))
            break;
    if (i == nclamps) {
        if (nclamps >= (int)(sizeof(clamps) / sizeof(clamps[0])))
            return;
        strncpy(clamps[i].name, f->name, sizeof(clamps[i].name) - 1);
        clamps[i].name[sizeof(clamps[i].name) - 1] = 0;
        clamps[i].n = 0;
        clamps[i].first[0] = 0;
        nclamps++;
    }
    if (clamps[i].n++ == 0) {
        char slo[32], shi[32];
        const char *lo = f->lo, *hi = f->hi;

        if (CE_FIELD_TRANSLATE(f)) {              /* the limits as the user sees them */
            sprintf(slo, "%g", field_lo(f));
            sprintf(shi, "%g", field_hi(f));
            lo = slo;
            hi = shi;
        }
        if (f->rows)
            snprintf(buf, sizeof(buf), "%s[%d]: %g -> %g (cefi range %s..%s %s)", f->name, idx, from, to,
                     lo, hi, f->units);
        else
            snprintf(buf, sizeof(buf), "%s: %g -> %g (cefi range %s..%s %s)", f->name, from, to, lo,
                     hi, f->units);
        strcpy(clamps[i].first, buf);
    }
}

/* the raw value of `user` in field f, clamped to the field's range */
static long to_raw(const ce_field *f, int idx, double user)
{
    double lo = field_lo(f), hi = field_hi(f), sc = field_scale(f), v = user;
    long rlo, rhi, r;
    raw_limits(f->type, &rlo, &rhi);
    if (v < lo)
        v = lo;
    if (v > hi)
        v = hi;
    if (v != user)
        note_clamp(f, idx, user, v);
    r = (long)floor(v / sc + 0.5) - CE_FIELD_TRANSLATE(f);
    if (r < rlo)
        r = rlo;
    if (r > rhi)
        r = rhi;
    return r;
}

static double store(const char *name, int idx, double user)
{
    const ce_field *f = field(name);
    long r;
    if (f->ty == CE_T_F32) {
        double flo = (double)ce_dec_f(f->lo), fhi = (double)ce_dec_f(f->hi), v = user;
        /* the firmware's own float limits; NaN and Inf are no value: clamped and noted */
        if (!(v >= flo))
            v = flo;                 /* below, or NaN */
        if (!(v <= fhi))
            v = fhi;
        if (!(v == user))            /* also true for a NaN */
            note_clamp(f, idx, user, v);
        f32_put(f, idx, v);
        return f32_get(f, idx);
    }
    r = to_raw(f, idx, user);
    raw_put(f, idx, r);
    return (double)r * field_scale(f);
}

/* strictly ascending bin axis (cefi refuses a tune whose bins do not ascend): values are
   clamped and, where rounding or clamping made neighbours equal, nudged by one step.
   Returns 0 (and writes nothing) if the range cannot hold n distinct steps. */
static int store_bins(const char *name, const double *v, int n)
{
    const ce_field *f = field(name);
    long raw[64], rlo, rhi;
    long lo, hi;
    int i, moved = 0;
    if (n > f->rows * f->cols || n > 64)
        return 0;
    if (f->ty == CE_T_F32) {
        /* float bins: clamped to the limits; they must already ascend (a float has no "next step") */
        double fv[64] = { 0 }, flo = (double)ce_dec_f(f->lo), fhi = (double)ce_dec_f(f->hi);
        for (i = 0; i < n; i++) {
            fv[i] = !(v[i] >= flo) ? flo : v[i];        /* below, or NaN */
            fv[i] = !(fv[i] <= fhi) ? fhi : fv[i];
            if (i > 0 && !((float)fv[i] > (float)fv[i - 1])) {
                /* neighbours equal after clamping: nudge up by the smallest float step that
                   counts, as the integer path does by one raw step */
                double prev = (double)(float)fv[i - 1], step = fabs(prev) * 1.2e-7;
                if (step < 1e-30)
                    step = 1e-30;
                while (!((float)(prev + step) > (float)prev))
                    step *= 2.0;
                fv[i] = prev + step;
                moved++;
            }
        }
        if (n > 0 && (float)fv[n - 1] > (float)fhi)
            return 0;                /* the range cannot hold n distinct steps */
        for (i = 0; i < n; i++)
            f32_put(f, i, fv[i]);
        if (moved)
            rpt(&r_notes, "%s: bins were not distinct after clamping to cefi's range; moved to keep them ascending",
                name);
        return 1;
    }
    for (i = 0; i < n; i++)
        raw[i] = to_raw(f, i, v[i]);
    raw_limits(f->type, &rlo, &rhi);
    lo = (long)ceil(field_lo(f) / field_scale(f) - 1e-9);
    hi = (long)floor(field_hi(f) / field_scale(f) + 1e-9);
    if (lo < rlo)
        lo = rlo;
    if (hi > rhi)
        hi = rhi;
    for (i = 1; i < n; i++)
        if (raw[i] <= raw[i - 1]) {
            raw[i] = raw[i - 1] + 1;
            moved++;
        }
    if (raw[n - 1] > hi) {
        raw[n - 1] = hi;
        for (i = n - 2; i >= 0; i--)
            if (raw[i] >= raw[i + 1])
                raw[i] = raw[i + 1] - 1;
        moved++;
    }
    if (raw[0] < lo)
        return 0;
    for (i = 0; i < n; i++)
        raw_put(f, i, raw[i]);
    if (moved)
        rpt(&r_notes, "%s: bins were not distinct after rounding and clamping to cefi's range; moved to keep them ascending",
            name);
    return 1;
}

/* ================================================================ interpolation */

static int ascending(const double *x, int n)
{
    int i;
    for (i = 1; i < n; i++)
        if (!(x[i] > x[i - 1]))
            return 0;
    return 1;
}

static double interp1(const double *xs, const double *ys, int n, double x)
{
    int i;
    if (n == 1 || x <= xs[0])
        return ys[0];
    if (x >= xs[n - 1])
        return ys[n - 1];
    for (i = 1; i < n; i++)
        if (x <= xs[i])
            return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
    return ys[n - 1];
}

static double interp2(const double *xs, int nx, const double *ys, int ny, const double *z, double x,
                      double y)
{
    double row[512], col[512];
    int i, j;
    if (nx > 512 || ny > 512)
        return z[0];
    for (j = 0; j < ny; j++) {
        for (i = 0; i < nx; i++)
            row[i] = z[j * nx + i];
        col[j] = interp1(xs, row, nx, x);
    }
    return interp1(ys, col, ny, y);
}

/* m points at fractional indices of an n-point axis */
static void index_axis(const double *src, int n, double *dst, int m)
{
    int i;
    for (i = 0; i < m; i++) {
        double t = m > 1 ? (double)i * (double)(n - 1) / (double)(m - 1) : 0.0;
        int k = (int)t;
        double fr = t - (double)k;
        if (k >= n - 1) {
            dst[i] = src[n - 1];
        } else {
            dst[i] = src[k] + (src[k + 1] - src[k]) * fr;
        }
    }
}

/* ================================================================ unit conversions */

enum { AX_NONE, AX_TEMP, AX_PRESS };

static int units_end_f(const char *u)
{
    size_t n = strlen(u);
    while (n && (isspace((unsigned char)u[n - 1])))
        n--;
    return n && (u[n - 1] == 'F' || u[n - 1] == 'f');
}

static void axis_convert(double *v, int n, const char *units, int mode)
{
    int i;
    char low[40];
    size_t k;
    for (k = 0; units[k] && k < sizeof(low) - 1; k++)
        low[k] = (char)tolower((unsigned char)units[k]);
    low[k] = 0;
    if (mode == AX_TEMP && units_end_f(units)) {
        for (i = 0; i < n; i++)
            v[i] = (v[i] - 32.0) / 1.8;
    } else if (mode == AX_PRESS) {
        if (strstr(low, "psi")) {
            for (i = 0; i < n; i++)
                v[i] *= 6.894757;
        } else if (strstr(low, "bar")) {
            for (i = 0; i < n; i++)
                v[i] *= 100.0;
        }
    }
}

/* ================================================================ mapping helpers */

static void mapped(const char *from, const char *to, const char *note)
{
    if (note && *note)
        rpt(&r_mapped, "%-34s -> %-16s %s", from, to, note);
    else
        rpt(&r_mapped, "%-34s -> %s", from, to);
}

static void missing(const char *name)
{
    rpt(&r_missing, "%s", name);
}

/* loads an axis as numbers in common units (deg C, kPa) */
static int load_axis(const char *name, int mode, double **v, int *n)
{
    int rows, cols;
    const char *units = "";
    if (!get_vec(name, v, n, &rows, &cols, &units))
        return 0;
    axis_convert(*v, *n, units, mode);
    if (!ascending(*v, *n)) {
        rpt(&r_skipped, "%s: the bins are not in ascending order; everything that uses them was skipped", name);
        free(*v);
        *v = NULL;
        return 0;
    }
    return 1;
}

/* A 1-D curve: src_x/src_y (same length) -> dst_x/dst_y. With new_axis the destination
   axis is built from the source axis (by index) and stored; otherwise the destination
   axis already in the tune is used and the curve is evaluated at its points. yscale and
   yoff convert the values to cefi's user units. */
static int map_curve(const char *src_x, const char *src_y, const char *dst_x, const char *dst_y,
                     int xmode, int new_axis, double yscale, double yoff, const char *note)
{
    double *x = NULL, *y = NULL, ax[64], ay[64];
    int nx, ny, rows, cols, m, i, ok = 0;
    const ce_field *fy = field(dst_y);

    m = fy->rows;
    if (!get_vec(src_y, &y, &ny, &rows, &cols, NULL)) {
        missing(src_y);
        return 0;
    }
    if (!load_axis(src_x, xmode, &x, &nx)) {
        if (!find(src_x))
            missing(src_x);
        free(y);
        return 0;
    }
    if (nx != ny) {
        rpt(&r_skipped, "%s: %d values but %d bins in %s; skipped", src_y, ny, nx, src_x);
        goto done;
    }
    if (new_axis) {
        index_axis(x, nx, ax, m);
        if (!store_bins(dst_x, ax, m)) {
            rpt(&r_skipped, "%s: the bins do not fit cefi's range for %s; skipped", src_x, dst_x);
            goto done;
        }
    }
    for (i = 0; i < m; i++)
        ay[i] = interp1(x, y, nx, cur(dst_x, i)) * yscale + yoff;
    for (i = 0; i < m; i++)
        store(dst_y, i, ay[i]);
    {
        char from[80], to[80], msg[160];
        snprintf(from, sizeof(from), "%s[%d]", src_y, ny);
        snprintf(to, sizeof(to), "%s[%d]", dst_y, m);
        snprintf(msg, sizeof(msg), "%s%s%s", ny != m ? "resampled" : "", note && *note && ny != m ? "; " : "",
                 note ? note : "");
        mapped(from, to, msg);
    }
    ok = 1;
done:
    free(x);
    free(y);
    return ok;
}

/* A 2-D table. Source rows are the load (y) axis, columns the rpm (x) axis. */
static int map_table(const char *src_z, const char *src_x, const char *src_y, const char *dst_z,
                     const char *dst_x, const char *dst_y, int ymode, double zscale, const char *note)
{
    double *z = NULL, *x = NULL, *y = NULL, *nz = NULL;
    double ax[64], ay[64];
    int nz_n, nx, ny, rows, cols, mx, my, i, j, ok = 0;
    const ce_field *fz = field(dst_z);

    mx = field(dst_x)->rows;
    my = field(dst_y)->rows;
    if (!get_vec(src_z, &z, &nz_n, &rows, &cols, NULL)) {
        missing(src_z);
        return 0;
    }
    if (!load_axis(src_x, AX_NONE, &x, &nx)) {
        if (!find(src_x))
            missing(src_x);
        goto done;
    }
    if (!load_axis(src_y, ymode, &y, &ny)) {
        if (!find(src_y))
            missing(src_y);
        goto done;
    }
    if (rows == 0 || cols == 0 || (long)rows * (long)cols != (long)nz_n) {
        rpt(&r_skipped, "%s: the rows/cols attributes (%d x %d) do not match its %d values; skipped", src_z,
            rows, cols, nz_n);
        goto done;
    }
    if (rows == ny && cols == nx) {
        /* as expected */
    } else if (rows == nx && cols == ny) {
        double *t = (double *)malloc((size_t)nz_n * sizeof(double));
        if (!t)
            goto done;
        for (j = 0; j < rows; j++)
            for (i = 0; i < cols; i++)
                t[i * rows + j] = z[j * cols + i];
        memcpy(z, t, (size_t)nz_n * sizeof(double));
        free(t);
        rpt(&r_notes, "%s: stored with rpm down the rows; transposed", src_z);
    } else {
        rpt(&r_skipped, "%s: %d x %d does not match the %d rpm and %d load bins; skipped", src_z, rows, cols,
            nx, ny);
        goto done;
    }
    nz = (double *)malloc((size_t)(mx * my) * sizeof(double));
    if (!nz)
        goto done;
    index_axis(x, nx, ax, mx);
    index_axis(y, ny, ay, my);
    if (!store_bins(dst_x, ax, mx) || !store_bins(dst_y, ay, my)) {
        rpt(&r_skipped, "%s: the axes do not fit cefi's range; skipped", src_z);
        goto done;
    }
    for (j = 0; j < my; j++)
        for (i = 0; i < mx; i++)
            nz[j * mx + i] = interp2(x, nx, y, ny, z, cur(dst_x, i), cur(dst_y, j)) * zscale;
    for (i = 0; i < mx * my; i++)
        store(dst_z, i, nz[i]);
    (void)fz;
    {
        char from[80], to[80], msg[200];
        snprintf(from, sizeof(from), "%s[%dx%d]", src_z, cols, rows);
        snprintf(to, sizeof(to), "%s[%dx%d]", dst_z, mx, my);
        snprintf(msg, sizeof(msg), "%s%s%s", (nx != mx || ny != my) ? "resampled by interpolation" : "",
                 note && *note && (nx != mx || ny != my) ? "; " : "", note ? note : "");
        mapped(from, to, msg);
    }
    ok = 1;
done:
    free(z);
    free(x);
    free(y);
    free(nz);
    return ok;
}

/* ================================================================ the mapping */

static int has(const char *name)
{
    return find(name) != NULL;
}

/* "1-3-4-2 ..." -> cylinder numbers; returns the count, 0 if it is not a firing order */
static int parse_firing(const char *s, int *out, int max)
{
    int n = 0;
    if (!strncmp(s, "one cylinder", 12)) {
        out[0] = 1;
        return 1;
    }
    while (*s) {
        char *end;
        long v;
        if (!isdigit((unsigned char)*s))
            break;
        v = strtol(s, &end, 10);
        if (v < 1 || v > 12 || n >= max)
            return 0;
        out[n++] = (int)v;
        s = end;
        if (*s == '-' || *s == '_')
            s++;
        else
            break;
    }
    return n;
}

static int is_permutation(const int *v, int n)
{
    unsigned seen = 0;
    int i;
    for (i = 0; i < n; i++) {
        if (v[i] < 1 || v[i] > n || (seen & (1u << v[i])))
            return 0;
        seen |= 1u << v[i];
    }
    return 1;
}

static void map_engine(void)
{
    double v;
    char s[96];
    int fo[16], nfo = 0, ncyl = 4, i;
    int have_fo = 0;

    if (get_str("firingOrder", s, sizeof(s))) {
        nfo = parse_firing(s, fo, 16);
        have_fo = nfo > 0;
        if (!have_fo)
            rpt(&r_skipped, "firingOrder \"%s\" is not a list of cylinder numbers; kept cefi's", s);
    } else {
        missing("firingOrder");
    }
    if (get_num("cylindersCount", &v)) {
        ncyl = (int)store("cylinders", 0, floor(v + 0.5));
        mapped("cylindersCount", "cylinders", "");
    } else {
        missing("cylindersCount");
        if (have_fo) {
            ncyl = (int)store("cylinders", 0, (double)nfo);
            mapped("firingOrder (count)", "cylinders", "cylindersCount is absent");
        }
    }
    if (have_fo && nfo == ncyl && is_permutation(fo, nfo)) {
        for (i = 0; i < CE_MAXCYL; i++)
            store("firing_order", i, i < nfo ? (double)fo[i] : 0.0);
        mapped("firingOrder", "firing_order[12]", "");
    } else if (ncyl == 4) {
        /* cefi's factory order is a real 4-cylinder order (1-3-4-2); keep it rather than
           invent 1-2-3-4 */
        if (have_fo) {
            rpt(&r_notes, "firingOrder lists %d cylinders for a 4-cylinder engine (or repeats one); kept cefi's 1-3-4-2. Check firing_order.",
                nfo);
            guessed = "firing_order";
        }
    } else {
        /* no order fits this cylinder count: one has to be written for the tune to
           pass its check, and it is almost certainly wrong */
        if (have_fo)
            rpt(&r_notes, "firingOrder lists %d cylinders for a %d-cylinder engine (or repeats one); wrote 1-2-3-...-%d. Set firing_order by hand.",
                nfo, ncyl, ncyl);
        else
            rpt(&r_notes, "no usable firing order for %d cylinders; wrote 1-2-3-...-%d. Set firing_order by hand.",
                ncyl, ncyl);
        for (i = 0; i < CE_MAXCYL; i++)
            store("firing_order", i, i < ncyl ? (double)(i + 1) : 0.0);
        guessed = "firing_order";
    }
    if (ncyl > 4)
        rpt(&r_notes, "cylinders 5..%d have no injector or coil output yet (cefi's factory tune assigns outputs 1-8 to four cylinders): set inj_pin and ign_pin for the board",
            ncyl);

    if (get_num("displacement", &v)) {
        store("displacement_cc", 0, v * 1000.0);
        mapped("displacement", "displacement_cc", "litres -> cc");
    } else {
        missing("displacement");
    }

    if (get_str("ignitionMode", s, sizeof(s))) {
        int m = -1;
        if (!strcmp(s, "single coil"))
            m = CE_IGN_SINGLE;
        else if (!strcmp(s, "individual coils"))
            m = CE_IGN_COP;
        else if (!strcmp(s, "wasted spark"))
            m = CE_IGN_WASTED;
        else if (!strcmp(s, "two distributors"))
            m = CE_IGN_TWO;                 /* IM_TWO_COILS: rusEFI's order is single, individual, wasted, two */
        if (m >= 0) {
            store("ign_mode", 0, (double)m);
            mapped("ignitionMode", "ign_mode", "");
        } else {
            rpt(&r_skipped, "ignitionMode \"%s\" has no cefi equivalent; kept cefi's", s);
        }
    } else {
        missing("ignitionMode");
    }
    if (get_str("injectionMode", s, sizeof(s))) {
        int m = -1;
        if (!strcmp(s, "simultaneous"))
            m = CE_INJ_SIMUL;
        else if (!strcmp(s, "sequential"))
            m = CE_INJ_SEQ;
        else if (!strcmp(s, "batch"))
            m = CE_INJ_BATCH;
        else if (!strcmp(s, "single point"))
            m = CE_INJ_POINT;
        if (m >= 0) {
            store("inj_mode", 0, (double)m);
            mapped("injectionMode", "inj_mode", "");
        } else {
            rpt(&r_skipped, "injectionMode \"%s\" has no cefi equivalent; kept cefi's", s);
        }
    } else {
        missing("injectionMode");
    }
    if (get_str("fuelAlgorithm", s, sizeof(s))) {
        int m = -1;
        if (strstr(s, "alpha"))
            m = CE_LOAD_ALPHAN;
        else if (strstr(s, "maf"))
            m = CE_LOAD_MAF;
        else if (strstr(s, "speed"))
            m = CE_LOAD_SD;
        if (m >= 0) {
            store("load_mode", 0, (double)m);
            mapped("fuelAlgorithm", "load_mode", "");
        } else {
            rpt(&r_skipped, "fuelAlgorithm \"%s\" has no cefi equivalent; kept speed density", s);
        }
    } else {
        missing("fuelAlgorithm");
    }
}

/* rusEFI's names of its trigger types in TunerStudio (rusefi_config.txt
   trigger_type_e_enum at 4185dc5), by number: what a rusEFI .msq holds as trigger_type */
static const char *const rusefi_tt_names[CE_TT_COUNT] = {
    "custom toothed wheel", "Ford Aspire", "Dodge Neon 1995", "Miata NA", "INVALID", "GM_7X",
    "Daihatsu 3 cylinder", "Mazda SOHC 4", "60-2", "36-1", "Mercedes Two Segment",
    "Single Tooth", "EZ30", "INVALID", "Dodge Neon 2003 Cam", "Mazda DOHC 1+4", "1+1",
    "INVALID", "Half Moon", "Dodge Ram 1+16", "60-2 Wrong Polarity", "Benelli Tre",
    "Dodge Stratus", "36_2_2_2", "Nissan Primera", "INVALID", "Rover K", "GM 24x 5 degree",
    "Honda CBR 600 Cam", "Nissan K11", "probably broken ChryslerNGC 36-2-2", "3-1 skipped",
    "Dodge Neon 2003 crank", "Miata NB", "INVALID", "INVALID", "Subaru 7+6", "Jeep 18-2-2-2",
    "12crank/24cam", "Ford PIP6", "Jeep XJ 4 cyl", "FiatIAQ_P8", "Mazda Z5", "INVALID",
    "Renix 44-2-2", "Renix 66-2-2-2", "Honda K 12+1", "INVALID", "36-2", "Subaru SVX",
    "Suzuki K6A", "Subaru 7 without 6", "INVALID", "INVALID", "GM 60-2-2-2", "Skoda Favorit",
    "INVALID", "Kawa KX450F", "Nissan VQ35", "INVALID", "Nissan VQ30", "Nissan QR25",
    "INVALID", "Subaru SVX Crank 1", "Subaru SVX Cam VVT", "Ford PIP8", "Suzuki G13B",
    "Honda K 4+1", "Nissan MR18 Crank", "32-2", "36-2-1", "36-2-1-1", "3-0", "INVALID",
    "GM 24x 3 degree", "60-2-2 F3R", "Mitsu 4G63 Crank", "x2 30 Deg camshaft BTDC", "INVALID",
    "INVALID", "6-0", "Daihatsu 4 cylinder", "INVALID", "dev", "Nissan HR", "Arctic Cat",
    "HR12 in", "HONDA J30A2", "trg88", "trg89", "Dodge/Chrysler/Jeep V8 5.7L",
    "Toyota UZ 3 tooth", "Jeep EVD 36-2-2", "Jeep 66-2-2-2", "Subaru 6 tooth Crank",
    "Suzuki G16B", "Viper", "INVALID", "INVALID", "GM LT1 Optispark (8-slot only)",
    "36-2-2 Suzuki", "Nissan VK56DE (36-1-1)", "INVALID", "Chrysler Phaser V6 3.6L"
};

/* rusEFI's names of its VVT (cam input) modes in TunerStudio (rusefi_config.txt
   vvt_mode_e_enum at 4185dc5), by number (ce_tcam.h CE_VVT_*); 25 and 26 are board
   hooks cefi has not got */
static const char *const rusefi_vvt_names[CE_VVT_COUNT] = {
    "Inactive", "Single Tooth", "Toyota 3 Tooth Even/2JZ", "Miata NB2", "Mitsu 4G69",
    "Bosch Quick Start", "4/1", "ST 170", "Ford Barra 3+1", "Nissan VQ", "Honda K Intake",
    "Nissan MR18", "Mitsu 3A92", "Sync by MAP", "not working 7736 Chrysler Phaser V8",
    "Mazda Skyactiv", "Honda K Exhaust", "BMW VANOS Reluctor", "Mitsubishi 4G63",
    "Ford Coyote", "Mitsu 6G72", "Honda 600", "Mazda L", "Dev", "HR12DDR In", "INVALID",
    "INVALID", "Toyota 3 Tooth UZ", "Subaru 3-1-2-1", "INVALID", "INVALID", "Mitsu 6G75",
    "INVALID", "INVALID", "INVALID", "Nissan VK56DE PHASE", "Chrysler Phaser V6"
};

/* the number of a (lower-cased) name in a table of rusEFI names, -1 if none */
static int name_index(const char *const *tab, int n, const char *s)
{
    int i, k;
    for (i = 0; i < n; i++) {
        const char *t = tab[i];
        if (!strcmp(t, "INVALID"))
            continue;
        for (k = 0; t[k] && tolower((unsigned char)t[k]) == (unsigned char)s[k]; k++)
            ;
        if (!t[k] && !s[k])
            return i;
    }
    return -1;
}

/* the rusEFI trigger type number of a (lower-cased) TunerStudio name, -1 if none */
static int rusefi_tt(const char *s)
{
    return name_index(rusefi_tt_names, CE_TT_COUNT, s);
}

/* rusEFI's cam inputs (TriggerCentral's cam side, cefi's ce_tcam / vvt_cam_*): the
   settings ce_tcam_cfg_tune would give. Returns the number of cam inputs connected. */
static int msq_cams(ce_tcam_cfg *k)
{
    static const char *const sync_names[4] = {
        "Intake First Bank", "Exhaust First Bank", "Intake Second Bank", "Exhaust Second Bank"
    };
    char name[48], v[96];
    double x;
    int i, n = 0, m;

    memset(k, 0, sizeof(*k));
    k->board_inputs = CE_BOARD_CAM_INPUTS;      /* the board this tool targets (build.sh BOARD) */
    for (i = 0; i < CE_TCAM_INPUTS; i++) {
        sprintf(name, "camInputs%d", i + 1);
        if (get_str(name, v, sizeof(v)) && v[0] && strcmp(v, "none") != 0 && strcmp(v, "invalid") != 0) {
            n++;
            if (i < CE_BOARD_CAM_INPUTS)
                k->present[i] = P_TRUE;
            else
                rpt(&r_notes, "camInputs%d is connected, but the board has no pin for cam input %d (cam inputs 2-4 need PIN_CAM2..4): dropped.",
                    i + 1, i + 1);
        }
        sprintf(name, "vvtOffsets%d", i + 1);
        if (get_num(name, &x) && x >= -720.0 && x <= 1000.0)
            k->offset[i] = (float)x;
    }
    for (i = 0; i < CE_TCAM_CAMS; i++) {
        sprintf(name, "vvtMode%d", i + 1);
        if (get_str(name, v, sizeof(v))) {
            m = name_index(rusefi_vvt_names, CE_VVT_COUNT, v);
            k->mode[i] = m < 0 ? -1 : m;
        }
    }
    if (get_str("engineSyncCam", v, sizeof(v))) {
        m = name_index(sync_names, 4, v);
        k->sync_cam = m < 0 ? 0 : m;
    }
    k->invert[0] = get_str("invertCamVVTSignal", v, sizeof(v)) && !strcmp(v, "falling");
    k->invert[1] = get_str("invertExhaustCamVVTSignal", v, sizeof(v)) && !strcmp(v, "falling");
    if (get_num("maxCamPhaseResolveRpm", &x) && x >= 0.0 && x <= 12500.0)
        k->max_resolve_rpm = (float)x;
    if (get_num("camDecoder2jzPosition", &x) && x >= 0.0 && x <= 360.0)
        k->pos_2jz = (int)floor(x + 0.5);
    if (get_num("camDecoder2jzPrecision", &x) && x >= 0.0 && x <= 255.0)
        k->prec_2jz = (int)floor(x + 0.5);
    k->gap_override = get_str("overrideVvtTriggerGaps", v, sizeof(v)) && !strcmp(v, "yes");
    if (get_num("gapVvtTrackingLengthOverride", &x) && x >= 0.0 && x <= 4.0)
        k->gap_len = (int)floor(x + 0.5);
    for (i = 0; i < CE_TCAM_GAPS; i++) {
        sprintf(name, "triggerVVTGapOverrideFrom%d", i + 1);
        if (get_num(name, &x) && x >= 0.0 && x <= 20.0)
            k->gap_from[i] = (float)x;
        sprintf(name, "triggerVVTGapOverrideTo%d", i + 1);
        if (get_num(name, &x) && x >= 0.0 && x <= 20.0)
            k->gap_to[i] = (float)x;
    }
    return n;
}

/* the cam inputs into vvt_cam_* */
static void store_cams(const ce_tcam_cfg *k)
{
    static const char *const in[4] = { "vvt_cam_in1", "vvt_cam_in2", "vvt_cam_in3", "vvt_cam_in4" };
    static const char *const off[4] = { "vvt_cam_off1", "vvt_cam_off2", "vvt_cam_off3", "vvt_cam_off4" };
    static const char *const gf[4] = { "vvt_cam_gfrom1", "vvt_cam_gfrom2", "vvt_cam_gfrom3", "vvt_cam_gfrom4" };
    static const char *const gt[4] = { "vvt_cam_gto1", "vvt_cam_gto2", "vvt_cam_gto3", "vvt_cam_gto4" };
    int i;

    store("vvt_cam_mode1", 0, (double)k->mode[0]);
    store("vvt_cam_mode2", 0, (double)k->mode[1]);
    mapped("vvtMode1, vvtMode2", "vvt_cam_mode1, vvt_cam_mode2", rusefi_vvt_names[k->mode[0]]);
    store("vvt_cam_sync", 0, (double)k->sync_cam);
    mapped("engineSyncCam", "vvt_cam_sync", "");
    store("vvt_cam_inv", 0, (double)((k->invert[0] ? 1 : 0) | (k->invert[1] ? 2 : 0)));
    mapped("invertCamVVTSignal, invertExhaustCamVVTSignal", "vvt_cam_inv", "");
    for (i = 0; i < CE_TCAM_INPUTS; i++) {
        store(in[i], 0, k->present[i] ? 1.0 : 0.0);
        store(off[i], 0, (double)k->offset[i]);
    }
    mapped("camInputs1..4", "vvt_cam_in1..4", "connected or not (input 1 is the board's cam channel; 2-4 only on boards with PIN_CAM2..4, else dropped)");
    mapped("vvtOffsets1..4", "vvt_cam_off1..4", "same meaning");
    store("vvt_cam_maxrpm", 0, (double)k->max_resolve_rpm);
    store("vvt_cam_2jz_pos", 0, (double)k->pos_2jz);
    store("vvt_cam_2jz_prec", 0, (double)k->prec_2jz);
    if (has("maxCamPhaseResolveRpm"))
        mapped("maxCamPhaseResolveRpm", "vvt_cam_maxrpm", "");
    if (has("camDecoder2jzPosition"))
        mapped("camDecoder2jzPosition, camDecoder2jzPrecision", "vvt_cam_2jz_pos, vvt_cam_2jz_prec", "");
    store("vvt_cam_gap_on", 0, k->gap_override ? 1.0 : 0.0);
    store("vvt_cam_gap_n", 0, (double)k->gap_len);
    for (i = 0; i < CE_TCAM_GAPS; i++) {
        store(gf[i], 0, (double)k->gap_from[i]);
        store(gt[i], 0, (double)k->gap_to[i]);
    }
    if (k->gap_override)
        mapped("overrideVvtTriggerGaps, gapVvtTrackingLengthOverride, triggerVVTGapOverride*",
               "vvt_cam_gap_*", "cam gap override");
}

static void map_trigger(void)
{
    static ce_trig rt;
    ce_tcam_cfg cams;
    char s[96], vm[64], wc[64];
    double v, tot = 0.0, skp = 0.0;
    int type = -1, teeth = 0, miss = 0, rtype = -1, on_cam = 0, have_counts, ncam, use_cams = 0;
    const char *why, *why_cam = 0;

    if (!get_str("trigger_type", s, sizeof(s))) {
        missing("trigger_type");
        return;
    }
    /* rusEFI skippedWheelOnCam: where a wheel that may be on either shaft is */
    if (get_str("skippedWheelOnCam", wc, sizeof(wc)) && strstr(wc, "cam"))
        on_cam = 1;
    have_counts = get_num("trigger_customTotalToothCount", &tot) &&
                  get_num("trigger_customSkippedToothCount", &skp);
    ncam = msq_cams(&cams);
    if (!get_str("vvtMode1", vm, sizeof(vm)))
        strcpy(vm, "inactive");
    /* cefi's own decoders first: the Miata patterns (with the NB's own cam phase) and
       the missing-tooth wheels */
    if (!strcmp(s, "miata na")) {
        type = CE_TRIG_NA_CAS;
    } else if (!strcmp(s, "miata nb")) {
        type = CE_TRIG_NB;
    } else if (!strcmp(s, "60-2")) {
        type = CE_TRIG_WHEEL; teeth = 60; miss = 2;
    } else if (!strcmp(s, "36-1")) {
        type = CE_TRIG_WHEEL; teeth = 36; miss = 1;
    } else if (!strcmp(s, "36-2")) {
        type = CE_TRIG_WHEEL; teeth = 36; miss = 2;
    } else if (!strcmp(s, "32-2")) {
        type = CE_TRIG_WHEEL; teeth = 32; miss = 2;
    } else if (!strcmp(s, "custom toothed wheel")) {
        /* cefi's wheel: 3-120 places, 1-3 missing, 2 or more teeth; any other count
           goes to rusEFI's decoder below */
        if (have_counts && tot >= 3 && tot <= 120 && skp >= 1 && skp <= 3 && tot - skp >= 2) {
            type = CE_TRIG_WHEEL;
            teeth = (int)floor(tot + 0.5);
            miss = (int)floor(skp + 0.5);
        }
    }
    /* a crank wheel with a cam input cefi's wheel decoder cannot read (only a single
       tooth): the wheel and the cam through rusEFI's decoders */
    if (type == CE_TRIG_WHEEL && !on_cam && ncam > 0 && strcmp(vm, "inactive") != 0 &&
        strcmp(vm, "single tooth") != 0)
        type = -1;
    /* every other rusEFI trigger: the same shape through rusEFI's decoder */
    if (type < 0) {
        rtype = rusefi_tt(s);
        if (rtype < 0) {
            rpt(&r_skipped, "trigger_type \"%s\": not a rusEFI trigger type cefi knows; kept cefi's trigger. Pick the trigger by hand.",
                s);
            return;
        }
        if (!have_counts || !(tot >= 0.0 && tot <= 300.0))
            tot = 0.0;
        if (!have_counts || !(skp >= 0.0 && skp <= 300.0))
            skp = 0.0;
        why = 0;
        /* with the tune's cam inputs, if it has some cefi can take */
        if (ncam > 0) {
            if (cams.mode[0] < 0 || cams.mode[1] < 0)
                why_cam = "a VVT mode cefi does not know";
            else
                why_cam = ce_trigrf_check(rtype, on_cam, (int)floor(tot + 0.5), (int)floor(skp + 0.5), 0, &cams, &chk_scr);
            use_cams = why_cam == 0;
        }
        if (!use_cams)
            why = ce_trigrf_check(rtype, on_cam, (int)floor(tot + 0.5), (int)floor(skp + 0.5), 0, 0, &chk_scr);
        if (why) {
            rpt(&r_skipped, "trigger_type \"%s\" (rusEFI trigger %d, %s): %s%s%s; kept cefi's trigger. Pick the trigger by hand.",
                s, rtype, ce_tt_name(rtype), why, why_cam ? "; with the cam inputs: " : "",
                why_cam ? why_cam : "");
            return;
        }
        type = CE_TRIG_RUSEFI;
    }
    store("trigger_type", 0, (double)type);
    mapped("trigger_type", "trigger_type", s);
    if (type == CE_TRIG_RUSEFI) {
        store("trig_rusefi", 0, (double)rtype);
        store("trig_rf_cam", 0, (double)on_cam);
        store("trig_rf_teeth", 0, floor(tot + 0.5));
        store("trig_rf_skip", 0, floor(skp + 0.5));
        mapped("trigger_type (rusEFI number)", "trig_rusefi", ce_tt_name(rtype));
        if (has("skippedWheelOnCam"))
            mapped("skippedWheelOnCam", "trig_rf_cam", "");
        if (rtype == CE_TT_TOOTHED_WHEEL)
            mapped("trigger_custom*ToothCount", "trig_rf_teeth, trig_rf_skip", "total, skipped");
        if (use_cams) {
            store_cams(&cams);
        } else if (ncam > 0) {
            rpt(&r_skipped, "cam inputs (vvtMode1 \"%s\", camInputs): %s; not carried over",
                vm, why_cam ? why_cam : "");
        }
        ce_trig_init(&rt, CE_TRIG_RUSEFI, 0, 0, 0, 0);
        if (ce_trig_rusefi(&rt, rtype, on_cam, (int)floor(tot + 0.5), (int)floor(skp + 0.5)) == 0 &&
            rt.rf.div == 2 && !use_cams)
            rpt(&r_notes, "trigger_type \"%s\" turns with the crank and no cam input was carried over: it runs on 360-degree sync (wasted spark, batch fuel).",
                s);
    } else if (type == CE_TRIG_WHEEL) {
        store("trig_teeth", 0, (double)teeth);
        store("trig_missing", 0, (double)miss);
        store("trig_on_cam", 0, (double)on_cam);
        mapped("trigger tooth count (name or custom)", "trig_teeth, trig_missing", "total positions, missing");
        if (on_cam)
            mapped("skippedWheelOnCam", "trig_on_cam", "the wheel turns with the cam");
        if (!on_cam && !strcmp(vm, "single tooth")) {
            store("trig_cam", 0, 1.0);
            mapped("vvtMode1 = Single Tooth", "trig_cam", "one-tooth cam on the second input");
        } else {
            store("trig_cam", 0, 0.0);
        }
    }
    if (type == CE_TRIG_WHEEL || type == CE_TRIG_RUSEFI) {
        if (get_num("globalTriggerAngleOffset", &v)) {
            store("trigger_offset", 0, v == 0.0 ? 0.0 : -v);
            mapped("globalTriggerAngleOffset", "trigger_offset", "sign reversed (rusEFI: before TDC is positive)");
            if (type == CE_TRIG_WHEEL)
                rpt(&r_notes, "trigger_offset = %g from globalTriggerAngleOffset = %g: the two programs define the reference tooth and edge differently. Check with a timing light before the engine runs under load.",
                    v == 0.0 ? 0.0 : -v, v);
            else
                rpt(&r_notes, "trigger_offset = %g from globalTriggerAngleOffset = %g: cefi runs rusEFI's own shape and decoder for this trigger, so the offset means the same. Still check with a timing light.",
                    v == 0.0 ? 0.0 : -v, v);
        }
    } else {
        rpt(&r_notes, "trigger_offset was not carried over for the Miata trigger; cefi's own base value stays. Check timing with a timing light.");
    }
    if (has("invertPrimaryTriggerSignal") || has("invertSecondaryTriggerSignal"))
        rpt(&r_notes, "trigger edge polarity (invertPrimaryTriggerSignal etc.) was not carried over: it depends on the sensor and its conditioning circuit. Set trigger_invert on the bench.");
}

static void map_injectors(void)
{
    double flow, dens;
    char s[64];

    if (get_num("injector_flow", &flow) && !(flow > 0.0)) {
        rpt(&r_skipped, "injector_flow %g is not a flow; kept cefi's", flow);
    } else if (get_num("injector_flow", &flow)) {
        dens = cur("fuel_density", 0);
        if (get_str("injectorFlowAsMassFlow", s, sizeof(s)) && (strstr(s, "gram") || strstr(s, "mass"))) {
            flow = flow * 60.0 * 1000.0 / dens;
            mapped("injector_flow", "inj_flow", "g/s -> cc/min at cefi's fuel density");
        } else {
            mapped("injector_flow", "inj_flow", "cc/min");
        }
        store("inj_flow", 0, flow);
    } else {
        missing("injector_flow");
    }

    if (has("injector_battLagCorrBins") && has("injector_battLagCorr")) {
        map_curve("injector_battLagCorrBins", "injector_battLagCorr", "dead_bins", "dead", AX_NONE, 1, 1.0, 0.0,
                  "injector dead time, ms");
    } else if (has("injector_battLagCorrBattBins") && has("injector_battLagCorrTable")) {
        double *bv = NULL, *pb = NULL, *tab = NULL, row[64];
        int nb, np, nt, r, c, k, best = 0;
        double ref = 0.0;
        if (get_vec("injector_battLagCorrBattBins", &bv, &nb, &r, &c, NULL) &&
            get_vec("injector_battLagCorrPressBins", &pb, &np, &r, &c, NULL) &&
            get_vec("injector_battLagCorrTable", &tab, &nt, &r, &c, NULL) && nb <= 64 && nt == nb * np &&
            ascending(bv, nb)) {
            double bestd = 1e30;
            const char *how = "first pressure row";
            if (get_num("fuelReferencePressure", &ref)) {
                for (k = 0; k < np; k++)
                    if (fabs(pb[k] - ref) < bestd) {
                        bestd = fabs(pb[k] - ref);
                        best = k;
                    }
                how = "row nearest fuelReferencePressure";
            }
            for (k = 0; k < nb; k++)
                row[k] = tab[best * nb + k];
            {
                const ce_field *f = field("dead");
                double ax[64];
                int i;
                index_axis(bv, nb, ax, f->rows);
                if (store_bins("dead_bins", ax, f->rows)) {
                    for (i = 0; i < f->rows; i++)
                        store("dead", i, interp1(bv, row, nb, cur("dead_bins", i)));
                    mapped("injector_battLagCorrTable", "dead_bins, dead", how);
                }
            }
        } else {
            rpt(&r_skipped, "injector_battLagCorrTable: could not be read as a pressure x voltage table; dead time kept at cefi's default");
        }
        free(bv);
        free(pb);
        free(tab);
    } else {
        missing("injector_battLagCorr");
    }
}

/* effective axis kind of a table: 0 MAP, 1 TPS, 2 other */
static int axis_kind(const char *override_name)
{
    char s[64];
    if (get_str(override_name, s, sizeof(s))) {
        if (strstr(s, "map"))
            return 0;
        if (strstr(s, "tps"))
            return 1;
    }
    if (get_str("fuelAlgorithm", s, sizeof(s))) {
        if (strstr(s, "alpha"))
            return 1;
        if (strstr(s, "maf"))
            return 2;
    }
    return 0;
}

static void map_tables(void)
{
    int lm = (int)cur("load_mode", 0);
    int cefi_kind = lm == CE_LOAD_ALPHAN ? 1 : (lm == CE_LOAD_MAF ? 2 : 0);
    int k;
    double stoich = cur("stoich", 0);
    double *z = NULL;
    int nz, rows, cols;
    const char *units = "";
    double zs = 1.0;

    /* VE */
    k = axis_kind("veOverrideMode");
    if (k != cefi_kind && has("veTable"))
        rpt(&r_skipped, "veTable: its load axis is %s but cefi's fuel load is %s; table skipped (kept cefi's)",
            k == 0 ? "MAP" : (k == 1 ? "TPS" : "MAF"), cefi_kind == 0 ? "MAP" : (cefi_kind == 1 ? "TPS" : "MAF"));
    else if (k == 2)
        rpt(&r_skipped, "veTable: MAF load axis has no cefi equivalent; skipped");
    else
        map_table("veTable", "veRpmBins", "veLoadBins", "ve", "ve_rpm", "ve_map", k == 0 ? AX_PRESS : AX_NONE, 1.0,
                  "VE %");

    /* ignition */
    k = axis_kind("ignOverrideMode");
    if (k != cefi_kind && has("ignitionTable"))
        rpt(&r_skipped, "ignitionTable: its load axis is %s but cefi's fuel load is %s; table skipped (kept cefi's)",
            k == 0 ? "MAP" : (k == 1 ? "TPS" : "MAF"), cefi_kind == 0 ? "MAP" : (cefi_kind == 1 ? "TPS" : "MAF"));
    else if (k == 2)
        rpt(&r_skipped, "ignitionTable: MAF load axis has no cefi equivalent; skipped");
    else
        map_table("ignitionTable", "ignitionRpmBins", "ignitionLoadBins", "ign", "ign_rpm", "ign_map",
                  k == 0 ? AX_PRESS : AX_NONE, 1.0, "degrees");

    /* lambda / AFR target: rusEFI keeps lambda or AFR depending on the tuner's display
       setting; large values are AFR */
    {
        const char *tname = has("lambdaTable") ? "lambdaTable" : (has("afrTable") ? "afrTable" : NULL);
        const char *xn = has("lambdaTable") ? "lambdaRpmBins" : "afrRpmBins";
        const char *yn = has("lambdaTable") ? "lambdaLoadBins" : "afrLoadBins";
        if (!tname) {
            missing("lambdaTable");
        } else if (get_vec(tname, &z, &nz, &rows, &cols, &units)) {
            double mx = 0.0;
            int i;
            char u[40];
            size_t q;
            for (i = 0; i < nz; i++)
                if (z[i] > mx)
                    mx = z[i];
            for (q = 0; units[q] && q < sizeof(u) - 1; q++)
                u[q] = (char)tolower((unsigned char)units[q]);
            u[q] = 0;
            zs = (strstr(u, "afr") || mx > 2.5) ? 1.0 / stoich : 1.0;
            k = axis_kind("afrOverrideMode");
            if (k != cefi_kind)
                rpt(&r_skipped, "%s: its load axis does not match cefi's fuel load; table skipped (kept cefi's)", tname);
            else
                map_table(tname, xn, yn, "lambda", "lam_rpm", "lam_map", k == 0 ? AX_PRESS : AX_NONE, zs,
                          zs != 1.0 ? "AFR / stoich -> lambda" : "lambda");
            free(z);
        }
    }

    if (get_num("stoichRatioPrimary", &zs)) {
        store("stoich", 0, zs);
        mapped("stoichRatioPrimary", "stoich", "AFR");
    } else {
        missing("stoichRatioPrimary");
    }

    /* MAF transfer function: kg/h per volt -> g/s */
    if (cefi_kind == 2) {
        if (!map_curve("mafDecodingBins", "mafDecoding", "maf_mv", "maf_gs", AX_NONE, 1, 1000.0 / 3600.0, 0.0,
                       "kg/h -> g/s"))
            rpt(&r_skipped, "MAF transfer function (mafDecoding) was not carried over");
    }
}

static void map_fuel_curves(void)
{
    double base, flow, dens, ms_per_unit;
    const kv *bk;
    char u[40];
    size_t q;

    /* warm-up enrichment: a ratio (1.0 = none) -> percent */
    map_curve("cltFuelCorrBins", "cltFuelCorr", "wue_bins", "wue", AX_TEMP, 1, 100.0, 0.0, "ratio -> %");

    /* cranking: base fuel (mg per cylinder per cycle, or ms) times the coolant factor */
    bk = find("cranking_baseFuel");
    if (bk && get_num("cranking_baseFuel", &base)) {
        flow = cur("inj_flow", 0);
        dens = cur("fuel_density", 0);
        for (q = 0; bk->units[q] && q < sizeof(u) - 1; q++)
            u[q] = (char)tolower((unsigned char)bk->units[q]);
        u[q] = 0;
        if (strstr(u, "mg")) {
            ms_per_unit = 60000.0 / (flow * dens);       /* mg -> ms of injector opening */
            map_curve("crankingFuelBins", "crankingFuelCoef", "crank_bins", "crank_pw", AX_TEMP, 1, base * ms_per_unit, 0.0,
                      "cranking_baseFuel mg -> ms at cefi's flow and fuel density");
        } else {
            map_curve("crankingFuelBins", "crankingFuelCoef", "crank_bins", "crank_pw", AX_TEMP, 1, base, 0.0,
                      "cranking_baseFuel ms x coolant factor");
        }
    } else if (has("crankingFuelCoef")) {
        rpt(&r_skipped, "crankingFuelCoef: cranking_baseFuel is absent (this rusEFI version keeps cranking fuel in crankingCycleBaseFuel); cranking pulse kept at cefi's default");
    }
}

static void map_ignition_misc(void)
{
    const char *vb = "dwellVoltageCorrVoltBins", *vv = "dwellVoltageCorrValues";
    double *rb = NULL, *dv = NULL, base, *vbx = NULL, *vvv = NULL;
    int nrb, ndv, nvb, nvv, r, c, i;
    double v;

    if (get_vec("sparkDwellRpmBins", &rb, &nrb, &r, &c, NULL) && get_vec("sparkDwellValues", &dv, &ndv, &r, &c, NULL) &&
        nrb == ndv && ascending(rb, nrb)) {
        const ce_field *f = field("dwell");
        base = interp1(rb, dv, nrb, 2500.0);
        if (get_vec(vb, &vbx, &nvb, &r, &c, NULL) && get_vec(vv, &vvv, &nvv, &r, &c, NULL) && nvb == nvv &&
            ascending(vbx, nvb)) {
            for (i = 0; i < f->rows; i++)
                store("dwell", i, base * interp1(vbx, vvv, nvb, cur("dwell_bins", i)));
            mapped("sparkDwellValues x dwellVoltageCorr*", "dwell[8]",
                   "dwell at 2500 rpm times the battery correction, at cefi's voltage bins");
        } else {
            for (i = 0; i < f->rows; i++)
                store("dwell", i, base);
            mapped("sparkDwellValues", "dwell[8]", "dwell at 2500 rpm, flat over battery voltage");
        }
        rpt(&r_notes, "dwell: rusEFI's dwell varies with rpm and cefi's with battery voltage; the value at 2500 rpm was used (%g ms before the voltage correction). Check against your coil's data sheet.",
            base);
    } else {
        missing("sparkDwellValues");
    }
    free(rb);
    free(dv);
    free(vbx);
    free(vvv);

    if (get_num("ignitionDwellForCrankingMs", &v)) {
        store("crank_dwell", 0, v);
        mapped("ignitionDwellForCrankingMs", "crank_dwell", "ms");
    }
    if (get_num("crankingTimingAngle", &v)) {
        store("crank_advance", 0, v);
        mapped("crankingTimingAngle", "crank_advance", "deg");
    }
    if (has("cltTimingBins") && has("cltTimingExtra"))
        map_curve("cltTimingBins", "cltTimingExtra", "clt_adv_bins", "clt_adv", AX_TEMP, 1, 1.0, 0.0, "deg");
}

/* Steinhart-Hart through three (resistance, temperature) points, then the divider
   voltage at the temperatures of cefi's curve */
static int sh_coeffs(const double *r, const double *t, double *a, double *b, double *c)
{
    double l1 = log(r[0]), l2 = log(r[1]), l3 = log(r[2]);
    double y1 = 1.0 / (t[0] + 273.15), y2 = 1.0 / (t[1] + 273.15), y3 = 1.0 / (t[2] + 273.15);
    double g2, g3;
    if (l1 == l2 || l1 == l3 || l2 == l3 || l1 + l2 + l3 == 0.0)
        return 0;
    g2 = (y2 - y1) / (l2 - l1);
    g3 = (y3 - y1) / (l3 - l1);
    *c = (g3 - g2) / (l3 - l2) / (l1 + l2 + l3);
    *b = g2 - *c * (l1 * l1 + l1 * l2 + l2 * l2);
    *a = y1 - (*b + *c * l1 * l1) * l1;
    return isfinite(*a) && isfinite(*b) && isfinite(*c) && *c != 0.0;
}

static double sh_resistance(double a, double b, double c, double tc)
{
    double x = (a - 1.0 / (tc + 273.15)) / c;
    double y = sqrt(pow(b / (3.0 * c), 3.0) + x * x / 4.0);
    return exp(cbrt(y - x / 2.0) - cbrt(y + x / 2.0));
}

static void map_thermistor(const char *pfx, const char *tname, const char *vname, double pullup)
{
    static const double temps[16] = { 150, 130, 115, 100, 90, 80, 70, 60, 50, 40, 30, 20, 10, 0, -20, -40 };
    char n[64];
    double r[3], t[3], bias, a, b, c, volts[16];
    int i, ok = 1;
    const kv *k;

    for (i = 0; i < 3; i++) {
        snprintf(n, sizeof(n), "%s_resistance_%d", pfx, i + 1);
        if (!get_num(n, &r[i]) || r[i] <= 0.0)
            ok = 0;
        snprintf(n, sizeof(n), "%s_tempC_%d", pfx, i + 1);
        if (!get_num(n, &t[i]))
            ok = 0;
        else if ((k = find(n)) != NULL && units_end_f(k->units))
            t[i] = (t[i] - 32.0) / 1.8;
    }
    snprintf(n, sizeof(n), "%s_bias_resistor", pfx);
    if (!get_num(n, &bias) || bias <= 0.0)
        ok = 0;
    if (!ok) {
        snprintf(n, sizeof(n), "%s_resistance_1..3 / %s_tempC_1..3 / %s_bias_resistor", pfx, pfx, pfx);
        missing(n);
        return;
    }
    if (!sh_coeffs(r, t, &a, &b, &c)) {
        rpt(&r_skipped, "%s thermistor points are degenerate (equal or non-positive resistances); curve kept at cefi's default",
            pfx);
        return;
    }
    for (i = 0; i < 16; i++) {
        double rt = sh_resistance(a, b, c, temps[i]);
        volts[i] = pullup * rt / (rt + bias);
        if (!isfinite(volts[i]))
            volts[i] = 0.0;
    }
    if (!ascending(volts, 16) || !store_bins(vname, volts, 16)) {
        rpt(&r_skipped, "%s thermistor: the computed curve is not usable as 16 ascending voltages; kept cefi's default", pfx);
        return;
    }
    for (i = 0; i < 16; i++)
        store(tname, i, temps[i]);
    snprintf(n, sizeof(n), "%s_resistance/tempC_1..3, bias", pfx);
    {
        char to[48], msg[120];
        snprintf(to, sizeof(to), "%s, %s", vname, tname);
        snprintf(msg, sizeof(msg), "Steinhart-Hart through 3 points, %g ohm pull-up to %g V", bias, pullup);
        mapped(n, to, msg);
    }
}

static void map_sensors(double pullup)
{
    double lo, hi, v0, v1;
    char s[64];
    const kv *k;

    map_thermistor("clt", "clt_t", "clt_mv", pullup);
    map_thermistor("iat", "iat_t", "iat_mv", pullup);

    /* MAP: a straight line from 0 V to 5 V; the fixed sensor types are their data sheets' */
    if (get_str("map_sensor_type", s, sizeof(s))) {
        int ok = 0;
        lo = hi = 0.0;
        if (!strcmp(s, "custom")) {
            ok = get_num("map_sensor_lowValue", &lo) && get_num("map_sensor_highValue", &hi) && lo != hi;
        } else if (!strcmp(s, "mpx4250")) {
            lo = 10.0; hi = 260.0; ok = 1;
        } else if (!strcmp(s, "mpx4100")) {
            lo = 14.33; hi = 108.76; ok = 1;
        }
        if (ok) {
            store("map_v0", 0, 0.0);
            store("map_v1", 0, 5.0);
            store("map_p0", 0, lo);
            store("map_p1", 0, hi);
            mapped("map_sensor_type/lowValue/highValue", "map_v0,v1,p0,p1", s);
            rpt(&r_notes, "MAP calibration: %g kPa at 0 V, %g kPa at 5 V (sensor-side volts).", lo, hi);
        } else {
            rpt(&r_skipped, "map_sensor_type \"%s\": a built-in rusEFI curve with no data in this file; set map_v0/v1 and map_p0/p1 for your sensor", s);
        }
    } else {
        missing("map_sensor_type");
    }

    /* TPS: rusEFI's older files give ADC counts (10 bit, 5 V = 1023), newer ones volts */
    if (get_num("tpsMin", &v0) && get_num("tpsMax", &v1)) {
        int counts = 0;
        if ((k = find("tpsMin")) != NULL) {
            char u[16];
            size_t q;
            for (q = 0; k->units[q] && q < sizeof(u) - 1; q++)
                u[q] = (char)tolower((unsigned char)k->units[q]);
            u[q] = 0;
            counts = strstr(u, "adc") != NULL;
        }
        if (counts) {
            v0 = v0 * 5.0 / 1023.0;
            v1 = v1 * 5.0 / 1023.0;
        }
        if (v0 != v1) {
            store("tps_v0", 0, v0);
            store("tps_v1", 0, v1);
            mapped("tpsMin, tpsMax", "tps_v0, tps_v1", counts ? "ADC counts -> volts (5 V = 1023)" : "volts");
        } else {
            rpt(&r_skipped, "tpsMin equals tpsMax; TPS calibration kept at cefi's default");
        }
    } else {
        missing("tpsMin");
    }
}

static void map_limits_idle(void)
{
    double v;
    char s[64];
    double *x = NULL, *y = NULL;
    int n, ny, r, c, i, any = 0;

    if (get_num("rpmHardLimit", &v)) {
        store("rev_limit", 0, v);
        mapped("rpmHardLimit", "rev_limit", "rpm");
    } else {
        missing("rpmHardLimit");
    }
    if (get_num("rpmHardLimitHyst", &v)) {
        store("rev_hyst", 0, v);
        mapped("rpmHardLimitHyst", "rev_hyst", "rpm");
    }
    if (get_num("cranking_rpm", &v)) {
        store("crank_rpm", 0, v);
        mapped("cranking_rpm", "crank_rpm", "rpm");
    } else {
        missing("cranking_rpm");
    }

    /* coolant rev limit: 0 means "none" in rusEFI; cefi's factory curve is not wanted then */
    if (get_vec("cltRevLimitRpmBins", &x, &n, &r, &c, NULL) && get_vec("cltRevLimitRpm", &y, &ny, &r, &c, NULL) &&
        n == ny) {
        double lim = cur("rev_limit", 0);
        for (i = 0; i < ny; i++) {
            if (y[i] > 0.0)
                any = 1;
        }
        if (any) {
            for (i = 0; i < ny; i++)
                if (y[i] <= 0.0)
                    y[i] = lim;
            if (ascending(x, n)) {
                double ax[64];
                const ce_field *f = field("clt_rev");
                axis_convert(x, n, "", AX_TEMP);
                index_axis(x, n, ax, f->rows);
                if (store_bins("clt_rev_bins", ax, f->rows)) {
                    for (i = 0; i < f->rows; i++)
                        store("clt_rev", i, interp1(x, y, n, cur("clt_rev_bins", i)));
                    mapped("cltRevLimitRpm[4]", "clt_rev[8]", "resampled; 0 (no limit) read as the hard limit");
                }
            }
        } else {
            for (i = 0; i < field("clt_rev")->rows; i++)
                store("clt_rev", i, lim);
            mapped("cltRevLimitRpm (all 0)", "clt_rev[8]", "coolant rev limit off: every point set to the hard limit");
        }
    }
    free(x);
    free(y);

    /* idle */
    if (get_str("idleMode", s, sizeof(s))) {
        store("idle_mode", 0, (strstr(s, "closed") || strstr(s, "auto")) ? 1.0 : 0.0);
        mapped("idleMode", "idle_mode", s);
    }
    if (get_num("idle_solenoidFrequency", &v)) {
        store("idle_hz", 0, v);
        mapped("idle_solenoidFrequency", "idle_hz", "Hz");
    }
    if (get_num("idleRpmPid_pFactor", &v)) {
        store("idle_p", 0, v);
        mapped("idleRpmPid_pFactor", "idle_p", "PID units assumed equal");
    }
    if (get_num("idleRpmPid_iFactor", &v)) {
        store("idle_i", 0, v);
        mapped("idleRpmPid_iFactor", "idle_i", "PID units assumed equal");
    }
    if (get_num("idleRpmPid_dFactor", &v)) {
        store("idle_d", 0, v);
        mapped("idleRpmPid_dFactor", "idle_d", "PID units assumed equal");
    }
    if (get_num("idleRpmPid_minValue", &v)) {
        store("idle_min", 0, v);
        mapped("idleRpmPid_minValue", "idle_min", "% (PID output limit)");
    }
    if (get_num("idleRpmPid_maxValue", &v)) {
        store("idle_max", 0, v);
        mapped("idleRpmPid_maxValue", "idle_max", "% (PID output limit)");
    }
    if (get_num("idlePidRpmUpperLimit", &v)) {
        store("idle_window", 0, v);
        mapped("idlePidRpmUpperLimit", "idle_window", "rpm above target where closed loop works");
    }
    if (get_num("idlePidDeactivationTpsThreshold", &v)) {
        store("idle_tps", 0, v);
        mapped("idlePidDeactivationTpsThreshold", "idle_tps", "%");
    }

    /* idle target by coolant; the open-loop position curve is put on the same bins */
    if (map_curve("cltIdleRpmBins", "cltIdleRpm", "idle_bins", "idle_target", AX_TEMP, 1, 1.0, 0.0, "rpm")) {
        double *cv = NULL, man = 0.0, mx = 0.0;
        int ncv;
        if (get_vec("cltIdleCorr", &cv, &ncv, &r, &c, NULL)) {
            for (i = 0; i < ncv; i++)
                if (cv[i] > mx)
                    mx = cv[i];
            free(cv);
            if (mx <= 10.0) {
                if (get_num("manIdlePosition", &man))
                    map_curve("cltIdleCorrBins", "cltIdleCorr", "idle_bins", "idle_open", AX_TEMP, 0, man, 0.0,
                              "multiplier x manIdlePosition -> %");
                else
                    rpt(&r_skipped, "cltIdleCorr is a multiplier but manIdlePosition is absent; idle_open kept at cefi's default");
            } else {
                map_curve("cltIdleCorrBins", "cltIdleCorr", "idle_bins", "idle_open", AX_TEMP, 0, 1.0, 0.0, "%");
            }
        }
    }

    /* fans and A/C */
    /* the fan thresholds are page-2 constants of rusEFI's names, carried by map_page2 */
    if (get_num("maxAcTps", &v)) {
        store("ac_max_tps", 0, v);
        mapped("maxAcTps", "ac_max_tps", "%");
    }
    if (get_num("maxAcClt", &v)) {
        store("ac_max_clt", 0, v);
        mapped("maxAcClt", "ac_max_clt", "deg C");
    }
}

/* ================================================================ fuel models */

/* a number carried as it is (same units in both) */
static int copy_num(const char *from, const char *to, const char *note)
{
    double v;
    if (!get_num(from, &v))
        return 0;
    store(to, 0, v);
    mapped(from, to, note);
    return 1;
}

/* a bit or list option: 1 if its text contains `word` */
static int opt_is(const char *name, const char *word)
{
    char s[64];
    return get_str(name, s, sizeof(s)) && strstr(s, word) != NULL;
}

/* 1 if any value of the array differs from `v` (a curve that does something) */
static int vec_not_all(const char *name, double v)
{
    double *x = NULL;
    int n, r, c, i, any = 0;
    if (!get_vec(name, &x, &n, &r, &c, NULL))
        return 0;
    for (i = 0; i < n; i++)
        if (fabs(x[i] - v) > 1e-6)
            any = 1;
    free(x);
    return any;
}

static void map_fuel_models(void)
{
    char s[64];
    double v, *p = NULL;
    int n, r, c, i;

    /* charge temperature: rusEFI always uses one; cefi's off (0) is not a rusEFI mode */
    if (get_str("tChargeMode", s, sizeof(s))) {
        int m = strstr(s, "table") ? 3 : (strstr(s, "air") ? 2 : 1);
        store("tchg_mode", 0, (double)m);
        mapped("tChargeMode", "tchg_mode", s);
        copy_num("tChargeMinRpmMinTps", "tchg_k_500_0", "ratio at 500 rpm, closed");
        copy_num("tChargeMinRpmMaxTps", "tchg_k_500_100", "ratio at 500 rpm, open");
        copy_num("tChargeMaxRpmMinTps", "tchg_k_8000_0", "ratio at 8000 rpm, closed");
        copy_num("tChargeMaxRpmMaxTps", "tchg_k_8000_100", "ratio at 8000 rpm, open");
        copy_num("tChargeAirCoefMin", "tchg_coef_min", "ratio");
        copy_num("tChargeAirCoefMax", "tchg_coef_max", "ratio");
        copy_num("tChargeAirFlowMax", "tchg_flow_max", "kg/h");
        copy_num("tChargeAirIncrLimit", "tchg_incr", "deg C/s");
        copy_num("tChargeAirDecrLimit", "tchg_decr", "deg C/s");
        if (has("tchargeBins"))
            map_curve("tchargeBins", "tchargeValues", "tchg_bins", "tchg_vals", AX_NONE, 1, 1.0, 0.0, "ratio");
        if (m == 3 && !has("tchargeValues")) {
            store("tchg_mode", 0, 2.0);
            rpt(&r_notes, "tChargeMode is Table but tchargeValues is absent; cefi uses the air-flow interpolation (tchg_mode 2)");
        }
        rpt(&r_notes, "charge temperature (tCharge*): carried over and on (rusEFI's VE assumes it); tchg_mode off makes cefi use the intake air temperature");
    }

    /* intake-air fuel correction: on only when the curve is not flat 1.0 */
    if (has("iatFuelCorr") && map_curve("iatFuelCorrBins", "iatFuelCorr", "iat_fuel_bins", "iat_fuel", AX_TEMP, 1,
                                        100.0, 0.0, "ratio -> %")) {
        store("iat_fuel_on", 0, vec_not_all("iatFuelCorr", 1.0) ? 1.0 : 0.0);
        mapped("iatFuelCorr (not all 1)", "iat_fuel_on", "");
    }

    /* wall wetting */
    if (copy_num("wwaeTau", "ww_tau", "s") | copy_num("wwaeBeta", "ww_beta", "fraction")) {
        if (cur("ww_tau", 0) < 0.01 || cur("ww_beta", 0) < 0.01)
            rpt(&r_notes, "wall-wetting: tau or beta below 0.01, so the model stays off (as in rusEFI)");
        else
            rpt(&r_notes, "wall-wetting fuel model (wwae*): carried over and on");
    }
    if (get_str("complexWallModel", s, sizeof(s))) {
        store("ww_complex", 0, strstr(s, "advanced") ? 1.0 : 0.0);
        mapped("complexWallModel", "ww_complex", s);
    }
    if (has("wwTauCltValues") && map_curve("wwCltBins", "wwTauCltValues", "ww_clt_bins", "ww_tau_clt", AX_TEMP, 1, 1.0, 0.0, ""))
        (void)map_curve("wwCltBins", "wwBetaCltValues", "ww_clt_bins", "ww_beta_clt", AX_TEMP, 0, 1.0, 0.0, "");
    if (has("wwTauMapValues") && map_curve("wwMapBins", "wwTauMapValues", "ww_map_bins", "ww_tau_map", AX_PRESS, 1, 1.0, 0.0, ""))
        (void)map_curve("wwMapBins", "wwBetaMapValues", "ww_map_bins", "ww_beta_map", AX_PRESS, 0, 1.0, 0.0, "");

    /* injector small-pulse correction */
    if (get_str("injectorNonlinearMode", s, sizeof(s))) {
        store("inj_nl_mode", 0, strstr(s, "ford") ? 2.0 : (strstr(s, "poly") ? 1.0 : 0.0));
        mapped("injectorNonlinearMode", "inj_nl_mode", s);
    }
    copy_num("applyNonlinearBelowPulse", "inj_nl_below", "ms");
    copy_num("fordInjectorSmallPulseSlope", "inj_ford_slope", "g/s");
    copy_num("fordInjectorSmallPulseBreakPoint", "inj_ford_bp", "mg");
    if (get_vec("injectorCorrectionPolynomial", &p, &n, &r, &c, NULL)) {
        static const char *const pn[8] = { "inj_poly0", "inj_poly1", "inj_poly2", "inj_poly3",
                                           "inj_poly4", "inj_poly5", "inj_poly6", "inj_poly7" };
        for (i = 0; i < 8; i++)
            store(pn[i], 0, i < n ? p[i] : 0.0);
        mapped("injectorCorrectionPolynomial[8]", "inj_poly0..7", "ms per ms^i");
        free(p);
        p = NULL;
    }

    /* WOT enrichment: rusEFI applies it only with the engine state machine on */
    if (get_num("smWotTpsThreshold", &v)) {
        store("wot_tps", 0, v);
        mapped("smWotTpsThreshold", "wot_tps", "%");
    }
    if (opt_is("wotEnrichmentEnabled", "enabled")) {
        if (opt_is("useEngineStateMachine", "enabled")) {
            store("wot_on", 0, 1.0);
            mapped("wotEnrichmentEnabled", "wot_on", "");
        } else {
            rpt(&r_notes, "wotEnrichmentEnabled is on but useEngineStateMachine is off, so rusEFI does not apply it; wot_on left off");
        }
    }
    if (has("wotEnrichmentAfrAdder"))
        map_curve("wotEnrichmentTimeBins", "wotEnrichmentAfrAdder", "wot_time", "wot_afr", AX_NONE, 1, 1.0, 0.0, "AFR");

    /* separate idle VE table */
    if (has("idleVeTable") &&
        map_table("idleVeTable", "idleVeRpmBins", "idleVeLoadBins", "ve_idle", "ve_idle_rpm", "ve_idle_load", AX_NONE, 1.0,
                  "%")) {
        if (opt_is("useSeparateVeForIdle", "enabled")) {
            store("ve_idle_on", 0, 1.0);
            mapped("useSeparateVeForIdle", "ve_idle_on", "");
        }
        if (get_str("idleVeOverrideMode", s, sizeof(s)) && strcmp(s, "none") != 0)
            rpt(&r_notes, "idleVeOverrideMode (%s): cefi's idle VE table uses the main load (MAP); check ve_idle_load", s);
    }

    /* cranking fuel multiplier vs TPS: on only when not flat 1.0 */
    if (has("crankingTpsCoef") &&
        map_curve("crankingTpsBins", "crankingTpsCoef", "crank_tps_bins", "crank_tps", AX_NONE, 1, 1.0, 0.0, "ratio") &&
        vec_not_all("crankingTpsCoef", 1.0)) {
        store("crank_tps_on", 0, 1.0);
        mapped("crankingTpsCoef (not all 1)", "crank_tps_on", "");
    }

    /* barometric correction: rusEFI applies it only with a barometric sensor; cefi
       has none and uses the MAP reading with the engine stopped */
    if (has("baroCorrTable") &&
        map_table("baroCorrTable", "baroCorrRpmBins", "baroCorrPressureBins", "baro_corr", "baro_corr_rpm",
                  "baro_corr_kpa", AX_PRESS, 1.0, "ratio") &&
        vec_not_all("baroCorrTable", 1.0)) {
        if (get_str("baroSensor_hwChannel", s, sizeof(s)) && !strstr(s, "none") && !strstr(s, "disabled")) {
            store("baro_corr_on", 0, 1.0);
            mapped("baroCorrTable (not all 1)", "baro_corr_on", "cefi's barometer is the MAP reading with the engine stopped");
        } else {
            rpt(&r_notes, "baroCorrTable: rusEFI applies it only with a barometric sensor, and this tune has none; baro_corr_on left off");
        }
    }
}

/* settings present in the file that cefi has no (or a different) counterpart for */
typedef struct unmapped {
    const char *key;             /* a constant whose presence means the feature is in the file */
    const char *what;
} unmapped;

static const unmapped not_carried[] = {
    { "tpsAccelEnrichmentThreshold", "acceleration enrichment (tpsAccel*): cefi's is a TPS-rate curve, ae_rate/ae_bins/ae_amt; set it by hand" },
    { "ignitionIatCorrTable", "2-D intake-air timing correction: cefi has a 1-D curve (iat_adv); set it by hand" },
    { "ignitionCltCorrTable", "2-D coolant timing correction: cefi has a 1-D curve (clt_adv); set it by hand" },
    { "injectionPhase", "injection timing table (injectionPhase): angle convention differs from cefi's inj_phase; kept cefi's" },
    { "postCrankingFactor", "post-cranking (after-start) enrichment: cefi's ase_bins/ase/ase_time are percent over time; set them by hand" },
    { "launchControlEnabled", "launch control (launch*): set cefi's launch_* by hand" },
    { "multisparkMaxRpm", "multispark: not in cefi" },
    { "etbFunctions", "electronic throttle (etb*, pedal, TPS2): not in cefi (roadmap)" },
    { "idle_stepperStepPin", "stepper idle valve: its settings are carried over, its pins are not (set them by hand), and no board of cefi drives a stepper yet" },
    { "stft_deadband", "closed-loop fuel trim (stft*, ltft*): cefi's stft_* settings are different; set them by hand" },
    { "boostPid_pFactor", "boost control (boost*, turbo*): set cefi's boost_* by hand" },
    { "vvtPins1", "VVT valve control (vvtPins, auxPid*, vvtTable*, vvtControl*): set cefi's vvt_* by hand. The cam inputs themselves (vvtMode, vvtOffsets, camInputs, engineSyncCam) are carried over for triggers that run on rusEFI's decoder (vvt_cam_*); the Miata NB keeps cefi's own cam decoding" },
    { "flexSensorPin", "flex fuel (flex*): set cefi's flex_* by hand" },
    { "knockBandCustom", "knock detection (knock*): set cefi's knock_* by hand" },
    { "canNbcType", "CAN settings (can*, canTx*): set cefi's can_* by hand" },
    { "gppwm1_pin", "general-purpose PWM channels (gppwm*): set cefi's gp1/gp2 by hand" },
    { NULL, NULL }
};

/* ================================================================ page 3 */

/* rusEFI keeps the Lua script text in one string constant (luaScript, 8000 bytes in the default
   config, up to 48000 on some boards, on its own TunerStudio page); cefi keeps it as page 3, a
   zero-terminated text of up to CE_PAGE3_SIZE - 1 bytes. A longer script is not carried
   over (page 3 stays empty and the report warns): a cut script would run without its later functions. A pair of
   quotes around the whole text is dropped. */
static void map_lua_script(void)
{
    const kv *k = find("luaScript");
    const char *t;
    size_t n;

    if (!k)
        return;
    t = k->text;
    n = strlen(t);
    while (n > 0 && isspace((unsigned char)t[n - 1]))
        n--;
    if (n >= 2 && t[0] == '"' && t[n - 1] == '"') {
        t++;
        n -= 2;
    }
    if (n > (size_t)CE_PAGE3_SIZE - 1) {
        /* too long: carry nothing. A cut script that still compiles would run without its
           later functions (a protection or fuel-cut handler), a silent change on the car */
        rpt(&r_notes, "WARNING luaScript: %lu bytes, longer than page 3 (%d): the script was NOT carried over, page 3 is empty",
            (unsigned long)n, CE_PAGE3_SIZE - 1);
        return;
    }
    memcpy(page3, t, n);
    page3[n] = 0;
    if (n)
        rpt(&r_mapped, "%-34s -> %-16s %s", "luaScript", "page 3", "the script text, for the Lua build");
}

/* ================================================================ page 2 */

/* Page-2 fields (src/core/ce_p2_*.h) are stored and written like page 1's: store(name, ...)
   finds any field of either page, so a port maps a rusEFI constant to a page-2 field with
   copy_num / map_curve / store_bins exactly as for page 1. Here: a constant of the input
   that is named like a page-2 field is carried over as it is (a cefi .msq read back, or a
   tune prepared by hand), with the field's limits applied. */
static int p4_carried;                  /* page-4 constants taken from the file */

/* A page-2 constant is stored in the field's own unit (C, km/h, kPa). rusEFI's ini shows the file's unit
   (useMetricOnInterface off gives F, mph, psi), so the values of a constant, scalar or array, are converted
   from the unit the .msq names to the field's: F to C, mph to km/h, psi and bar to kPa. Plain scale factors
   apply to the pressure and speed hysteresis. Nothing is changed when the units agree or are not these. */
static void page2_convert(const ce_field *f, double *v, int n, const char *src)
{
    char dst[40], low[40];
    size_t k;
    int i;

    if (src == NULL || !*src)
        return;
    for (k = 0; f->units[k] && k < sizeof(dst) - 1; k++)
        dst[k] = (char)tolower((unsigned char)f->units[k]);
    dst[k] = 0;
    for (k = 0; src[k] && k < sizeof(low) - 1; k++)
        low[k] = (char)tolower((unsigned char)src[k]);
    low[k] = 0;
    if (!strcmp(dst, "c") || !strcmp(dst, "deg c")) {
        if (units_end_f(src))
            for (i = 0; i < n; i++)
                v[i] = (v[i] - 32.0) / 1.8;
    } else if (!strcmp(dst, "km/h")) {
        if (strstr(low, "mph") || strstr(low, "mi/h"))
            for (i = 0; i < n; i++)
                v[i] *= 1.609344;
    } else if (!strcmp(dst, "kpa")) {
        axis_convert(v, n, src, AX_PRESS);
    }
}

static void map_page2(void)
{
    int i, j;
    char s[128], t[128];
    double x1;

    for (i = ce_cfg_nfields1; i < ce_cfg_nfields; i++) {
        const ce_field *f = &ce_cfg_fields[i];
        double v, *x = NULL;
        int n, r, c;

        if (ce_field_readonly(i))                       /* the revision stamps are never imported */
            continue;
        if (f->rows && !strcmp(f->units, "ASCII")) {
            /* rusEFI's strings (gppwm_note_t, vin_number_t): constants name1 .. nameN, or name; the text is
               kept to the row's length and zero-filled */
            for (r = 0; r < f->rows; r++) {
                const kv *kk;
                const char *tx;
                size_t tn;

                if (f->rows > 1)
                    sprintf(s, "%s%d", f->name, r + 1);
                else
                    sprintf(s, "%s", f->name);
                kk = find(s);
                if (!kk)
                    continue;
                tx = kk->text;
                tn = strlen(tx);
                while (tn > 0 && isspace((unsigned char)tx[tn - 1]))
                    tn--;
                if (tn >= 2 && tx[0] == '"' && tx[tn - 1] == '"') {
                    tx++;
                    tn -= 2;
                }
                for (c = 0; c < f->cols; c++)
                    store(f->name, r * f->cols + c, (size_t)c < tn ? (double)(unsigned char)tx[c] : 0.0);
                mapped(s, f->name, "page 2");
            }
            continue;
        }
        if (f->rows && f->cols <= 1 && !has(f->name)) {
            /* rusEFI writes an array of single values as name1 .. nameN */
            for (r = 0; r < f->rows; r++) {
                sprintf(s, "%s%d", f->name, r + 1);
                if (get_num(s, &v)) {
                    store(f->name, r, v);
                    mapped(s, f->name, "page 2");
                }
            }
            continue;
        }
        if (!has(f->name))
            continue;
        if (f->page == CE_PG_SECOND)
            p4_carried++;
        if (f->rows) {
            const char *vu = "";
            if (!get_vec(f->name, &x, &n, &r, &c, &vu))
                continue;
            if (n > f->rows * f->cols)
                n = f->rows * f->cols;
            page2_convert(f, x, n, vu);
            for (j = 0; j < n; j++)
                store(f->name, j, x[j]);
            free(x);
            mapped(f->name, f->name, f->page == CE_PG_SECOND ? "page 4" : "page 2");
        } else if (f->opts[0]) {
            if (!get_str(f->name, s, sizeof(s)))
                continue;
            if (f->ty == CE_T_BIT && (!strcmp(s, "true") || !strcmp(s, "false"))) {
                store(f->name, 0, s[0] == 't' ? 1.0 : 0.0);        /* a bit also reads true / false */
                mapped(f->name, f->name, f->page == CE_PG_SECOND ? "page 4" : "page 2");
                continue;
            }
            for (j = 0; j < opt_count(f->opts); j++)
                if (opt_get(f->opts, j, t, sizeof(t))) {
                    size_t k;
                    for (k = 0; t[k]; k++)
                        t[k] = (char)tolower((unsigned char)t[k]);
                    if (!strcmp(s, t)) {
                        store(f->name, 0, (double)j);
                        mapped(f->name, f->name, f->page == CE_PG_SECOND ? "page 4" : "page 2");
                        break;
                    }
                }
            if (j == opt_count(f->opts) && f->ty == CE_T_BIT) {
                /* no label matched: a bit also reads the other usual spellings (an older rusEFI wrote
                   "no" / "yes" where the field shows "off" / "on" now, and the other way round) */
                int on = (!strcmp(s, "yes") || !strcmp(s, "on") || !strcmp(s, "enabled")) ? 1
                       : (!strcmp(s, "no") || !strcmp(s, "off") || !strcmp(s, "disabled")) ? 0 : -1;
                if (on >= 0) {
                    store(f->name, 0, (double)on);
                    mapped(f->name, f->name, f->page == CE_PG_SECOND ? "page 4" : "page 2");
                }
            }
        } else if (is_mcu_pin(f->name) && !get_num(f->name, &v)) {
            if (!get_str(f->name, s, sizeof(s)))
                continue;
            j = mcu_pin(s);
            if (j < 0) {
                rpt(&r_notes, "not carried over: %s \"%s\" is not a pin of the controller (PA0 .. PI15 or NONE); it stays %g",
                    f->name, s, cur(f->name, 0));
                continue;
            }
            store(f->name, 0, (double)j);
            mapped(f->name, f->name, j ? "the pin's number, 1 + 16 x port + bit" : "none");
        } else if (get_num(f->name, &v)) {
            const kv *k = find(f->name);
            /* the file's unit to the field's (F, mph, psi, bar) */
            if (k != NULL)
                page2_convert(f, &v, 1, k->units);
            /* rusEFI shows the pedal smoothing alpha in percent */
            if (!strcmp(f->name, "ppsExpAverageAlpha"))
                v /= 100.0;
            store(f->name, 0, v);
            mapped(f->name, f->name, f->page == CE_PG_SECOND ? "page 4" : "page 2");
        }
    }
    /* a cefi .msq written before rev 19 names the wideband id wbo_idx (retired): it is canWbo1_reId now, unless the
       file has that constant (the same rule as the firmware's load migration) */
    if (!has("canWbo1_reId") && get_num("wbo_idx", &x1) && x1 != 0.0) {
        store("canWbo1_reId", 0, x1);
        mapped("wbo_idx", "canWbo1_reId", "page 2");
    }
    /* a cefi .msq written before rev 21 names the fan thresholds fan_on, fan_off, fan2_on, fan2_off (retired, 0.1 C):
       whole degrees in the page-2 constants, unless the file has those (the firmware's load migration does the same) */
    {
        static const char *const old[4] = { "fan_on", "fan_off", "fan2_on", "fan2_off" };
        static const char *const now[4] = { "fanOnTemperature", "fanOffTemperature", "fan2OnTemperature",
                                            "fan2OffTemperature" };
        for (j = 0; j < 4; j++)
            if (!has(now[j]) && get_num(old[j], &x1)) {
                store(now[j], 0, floor(x1 + 0.5));
                mapped(old[j], now[j], "deg C, whole degrees");
            }
    }
    /* rusEFI's per-gear constants gearRatio1..10 are one array here (ratios, 0.01 steps) */
    for (j = 1; j <= 10; j++) {
        sprintf(s, "gearRatio%d", j);
        if (get_num(s, &x1)) {
            store("gearRatio", j - 1, x1);
            mapped(s, "gearRatio", "page 2");
        }
    }
    /* clutchDownPin: the pin is the board's (cefi has the one clutch input); an assigned pin
       means the clutch switch is wired, which is what the gear detector asks */
    if (get_str("clutchDownPin", s, sizeof(s)) && strcmp(s, "none") != 0 && s[0] != 0) {
        store("clutchDownPin", 0, 1.0);
        mapped("clutchDownPin", "clutchDownPin", "assigned: the board's clutch switch");
    }
}

static void report_unmapped(void)
{
    int i, pins = 0;
    for (i = 0; not_carried[i].key; i++)
        if (has(not_carried[i].key))
            rpt(&r_notes, "not carried over: %s", not_carried[i].what);
    for (i = 0; i < nconst; i++) {
        size_t n = strlen(consts[i].name);
        if (n > 3 && !strcmp(consts[i].name + n - 3, "Pin") && consts[i].text[0] != 0 &&
            strcmp(consts[i].text, "\"NONE\"") != 0 && !is_mcu_pin(consts[i].name))
            pins++;
    }
    if (pins)
        rpt(&r_notes, "not carried over: %d output/input pin assignments (*Pin): cefi's outputs and inputs come from the board definition and the tune's out_*/inj_pin/ign_pin; check the Outputs dialogs",
            pins);
}

/* ================================================================ output */

static void xml_out(FILE *o, const char *s)
{
    for (; *s; s++) {
        if (*s == '&')
            fputs("&amp;", o);
        else if (*s == '<')
            fputs("&lt;", o);
        else if (*s == '>')
            fputs("&gt;", o);
        else
            fputc(*s, o);
    }
}

static void write_msq(FILE *o)
{
    int i, j, k, pg, wp, num;
    char opt[128];

    fputs("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n", o);
    fputs("<msq xmlns=\"http://www.msefi.com/:msq\">\n", o);
    fputs("    <bibliography author=\"msq2cefi\" writeDate=\"imported\"/>\n", o);
    fprintf(o, "    <versionInfo fileFormat=\"5.0\" firmwareInfo=\"cefi %s\" nPages=\"%d\" signature=\"%s\"/>\n",
            CE_VERSION, ce_page_count(), CE_SIGNATURE);
    /* the pages of the .ini in its order (ce_pagetab.c); <page number> is the 0-based position in that list */
    for (wp = 0, num = 0; wp < CE_TS_NPAGES; wp++) {
        if (ce_page_table[wp].size == 0u)
            continue;
        pg = ce_page_table[wp].pg;
        fprintf(o, "    <page number=\"%d\" size=\"%lu\">\n", num++, (unsigned long)ce_page_table[wp].size);
        if (pg == CE_PG_LUA) {            /* the Lua script text (a string constant) */
            fputs("        <constant name=\"luaScript\">", o);
            xml_out(o, (const char *)page3);
            fputs("</constant>\n    </page>\n", o);
            continue;
        }
        for (i = 0; i < ce_cfg_nfields; i++) {
            const ce_field *f = &ce_cfg_fields[i];
            if (f->page != pg || ce_field_readonly(i))
                continue;
            if (f->rows && !strcmp(f->units, "ASCII")) {
                /* rusEFI's strings: one constant per row (name1 .. nameN, or name), the text up to the first zero */
                for (j = 0; j < f->rows; j++) {
                    if (f->rows > 1)
                        fprintf(o, "        <constant name=\"%s%d\">", f->name, j + 1);
                    else
                        fprintf(o, "        <constant name=\"%s\">", f->name);
                    for (k = 0; k < f->cols && raw_get(f, j * f->cols + k) > 0; k++) {
                        char ch[2];

                        ch[0] = (char)raw_get(f, j * f->cols + k);
                        ch[1] = 0;
                        xml_out(o, ch);
                    }
                    fputs("</constant>\n", o);
                }
            } else if (f->rows) {
                fprintf(o, "        <constant cols=\"%d\" digits=\"%d\" name=\"%s\" rows=\"%d\" units=\"", f->cols,
                        f->digits, f->name, f->rows);
                xml_out(o, f->units);
                fputs("\">\n", o);
                for (j = 0; j < f->rows; j++) {
                    fputs("         ", o);
                    for (k = 0; k < f->cols; k++)
                        fprintf(o, "%s%.*f", k ? " " : "", f->digits, user_get(f, j * f->cols + k));
                    fputc('\n', o);
                }
                fputs("</constant>\n", o);
            } else if (f->opts[0]) {
                long v = raw_get(f, 0);
                if (!opt_get(f->opts, (int)v, opt, sizeof(opt)))
                    opt[0] = 0;
                fprintf(o, "        <constant name=\"%s\">\"", f->name);
                xml_out(o, opt);
                fputs("\"</constant>\n", o);
            } else {
                fprintf(o, "        <constant digits=\"%d\" name=\"%s\" units=\"", f->digits, f->name);
                xml_out(o, f->units);
                fprintf(o, "\">%.*f</constant>\n", f->digits, user_get(f, 0));
            }
        }
        fputs("    </page>\n", o);
    }
    fputs("</msq>\n", o);
}

/* ================================================================ main */

static void print_list(FILE *o, const char *title, lines *l)
{
    int i;
    if (!l->n)
        return;
    fprintf(o, "\n%s (%d)\n", title, l->n);
    for (i = 0; i < l->n; i++)
        fprintf(o, "  %s\n", l->v[i]);
}

static char *read_file(const char *path, size_t *n)
{
    FILE *f = fopen(path, "rb");
    char *b;
    long len;
    size_t got;
    if (!f)
        return NULL;
    if (fseek(f, 0, SEEK_END) != 0 || (len = ftell(f)) < 0 || len > MAX_FILE || fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        return NULL;
    }
    b = (char *)malloc((size_t)len + 1);
    if (!b) {
        fclose(f);
        return NULL;
    }
    got = fread(b, 1, (size_t)len, f);
    fclose(f);
    b[got] = 0;
    *n = got;
    return b;
}

static void usage(void)
{
    fputs("usage: msq2cefi [--pullup volts] in.msq out.msq\n"
          "  Converts a TunerStudio .msq saved from rusEFI into a cefi .msq (load it with ini/cefi.ini).\n"
          "  out.msq \"-\" writes the tune to stdout and the report to stderr.\n"
          "  --pullup  supply of the CLT/IAT thermistor dividers, volts (default 5.0)\n",
          stderr);
}

int main(int argc, char **argv)
{
    const char *in = NULL, *out = NULL;
    double pullup = 5.0;
    char *buf;
    size_t n = 0;
    int i, status = 0;
    ce_cfg cfg;
    const char *bad;
    FILE *rep, *of;

    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--pullup") && i + 1 < argc) {
            char *end;
            pullup = strtod(argv[++i], &end);
            if (*end || !(pullup > 0.5 && pullup < 24.0)) {
                fprintf(stderr, "msq2cefi: --pullup wants volts between 0.5 and 24\n");
                return 64;
            }
        } else if (!in) {
            in = argv[i];
        } else if (!out) {
            out = argv[i];
        } else {
            usage();
            return 64;
        }
    }
    if (!in || !out) {
        usage();
        return 64;
    }
    if (strcmp(in, out) == 0) {
        fprintf(stderr, "msq2cefi: the output would overwrite the rusEFI tune; give another name\n");
        return 64;
    }
    buf = read_file(in, &n);
    if (!buf) {
        fprintf(stderr, "msq2cefi: cannot read %s (missing, unreadable or over %ld MiB)\n", in, MAX_FILE >> 20);
        return 1;
    }
    parse_msq(buf, n);
    free(buf);
    if (nconst == 0) {
        fprintf(stderr, "msq2cefi: %s has no <constant> elements; it is not a TunerStudio .msq\n", in);
        free_consts();
        return 1;
    }

    ce_cfg_defaults(&cfg);
    memset(page, 0, sizeof(page));
    ce_cfg_encode(&cfg, page);
    memset(page2, 0, sizeof(page2));
    ce_cfg2_encode(&cfg, page2);
    memset(page4, 0, sizeof(page4));
    ce_cfg4_encode(&cfg, page4);

    memset(page3, 0, sizeof(page3));
    map_lua_script();
    map_page2();                 /* first: a port's mapping of the same name (a unit
                                    conversion) then wins over the raw copy */
    map_engine();
    map_trigger();
    map_injectors();
    map_tables();
    map_fuel_curves();
    map_ignition_misc();
    map_sensors(pullup);
    map_limits_idle();
    map_fuel_models();
    report_unmapped();

    ce_cfg_decode(&cfg, page);
    ce_cfg2_decode(&cfg, page2);
    ce_cfg4_decode(&cfg, page4);
    if (p4_carried == 0) {
        /* no second tables in the file: they are copies of the primary tables as imported (rusEFI
           secondTablesSetDefaults), not of the factory tables */
        ce_p4_defaults(&cfg);
        ce_cfg4_encode(&cfg, page4);
    }
    bad = ce_cfg_check(&cfg);

    rep = strcmp(out, "-") ? stdout : stderr;
    fprintf(rep, "msq2cefi: %s (%d constants%s%s) -> %s\n", in, nconst, sig_in[0] ? ", rusEFI " : "", sig_in, out);
    if (bad_tags)
        fprintf(rep, "msq2cefi: %d malformed tag(s) in the input were skipped\n", bad_tags);
    for (i = 0; i < nclamps; i++) {
        char line[260];
        if (clamps[i].n > 1)
            snprintf(line, sizeof(line), "%s (%d values clamped, first shown)", clamps[i].first, clamps[i].n);
        else
            snprintf(line, sizeof(line), "%s", clamps[i].first);
        add_line(&r_clamped, line);
    }
    print_list(rep, "MAPPED (rusEFI -> cefi)", &r_mapped);
    print_list(rep, "CLAMPED to cefi's limits", &r_clamped);
    print_list(rep, "NOT CARRIED OVER (cefi keeps its factory value)", &r_skipped);
    print_list(rep, "NOTES AND SETTINGS WITHOUT A CEFI COUNTERPART", &r_notes);
    print_list(rep, "NOT IN THE INPUT (cefi keeps its factory value)", &r_missing);
    if (bad) {
        fprintf(rep, "\nWARNING: cefi's tune check rejects this tune: %s. cefi will refuse to run it until that is fixed.\n",
                bad);
        status = 2;
    } else {
        fprintf(rep, "\ncefi's tune check accepts the result.\n");
    }
    if (guessed) {
        fprintf(rep, "\nCHECK: %s had to be guessed (see the notes above); set it by hand before running the engine.\n",
                guessed);
        status = 2;
    }

    of = strcmp(out, "-") ? fopen(out, "wb") : stdout;
    if (!of) {
        fprintf(stderr, "msq2cefi: cannot write %s\n", out);
        status = 1;
    } else {
        write_msq(of);
        if (of != stdout && fclose(of) != 0) {
            fprintf(stderr, "msq2cefi: error writing %s\n", out);
            status = 1;
        }
    }
    free_lines(&r_mapped);
    free_lines(&r_clamped);
    free_lines(&r_notes);
    free_lines(&r_missing);
    free_lines(&r_skipped);
    free_consts();
    return status;
}
