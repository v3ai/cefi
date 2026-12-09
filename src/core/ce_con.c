/* ce_con.c - the text console: command registry and the standard commands (universal C).
 * Translated from rusEFI firmware/util/cli_registry.cpp and cli_registry.h,
 * firmware/console/eficonsole.cpp and firmware/controllers/settings.cpp (set, get,
 * showconfig) at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: no function pointer casts (a union of the typed callbacks and one add
 * function per type), every callback gets the console, no static buffers (the registry,
 * the line buffer and the pages live in the ce_con), no ctype (a blank is ' ', '\t' or
 * '\n' like isspace in the C locale), a parameter that is not an integer or a float is
 * refused (rusEFI's libc atoi gives 0), set/get address the tune's named fields instead of
 * rusEFI's generated config struct, and get prints the field's own number of decimals.
 * set also differs from rusEFI's setValue in three ways: an unknown name prints "Invalid
 * Parameter: name" (rusEFI prints nothing), the echoed value uses the field's decimals
 * (rusEFI %f), and the value is clamped to the field's lo/hi limits (rusEFI: none).
 * Fields whose type is not U08/S08/U16/S16/U32 are refused by set/get.
 * Duplicate, upper case and overflow errors count in add_errors where rusEFI raises
 * firmwareError. */
#include <stdarg.h>
#include "ce_con.h"
#include "ce_str.h"
#include "ce_fmath.h"
#include "ce_version.h"
#include "p_util.h"

#define SPACE_CHAR ' '

void ce_con_printf(ce_con *c, const char *fmt, ...)
{
    char line[CE_LOG_LINE];
    va_list ap;
    va_start(ap, fmt);
    (void)ce_vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (c->sink)
        c->sink(c->sink_ctx, line);
    if (c->log)
        ce_log_printf(c->log, "%s", line);
}

void ce_con_init(ce_con *c, ce_log *log, void (*sink)(void *ctx, const char *line),
                 void *sink_ctx)
{
    c->nactions = 0;
    c->add_errors = 0;
    c->npages = 0;
    c->hooks.ctx = NULL;
    c->hooks.reset = NULL;
    c->hooks.bootloader = NULL;
    c->hooks.burn = NULL;
    c->hooks.changed = NULL;
    c->hooks.hard_fault = NULL;
    c->hooks.soft_fault = NULL;
    c->log = log;
    c->sink = sink;
    c->sink_ctx = sink_ctx;
    c->user = NULL;
    c->nan_arg = P_FALSE;
    (void)p_strlcpy(c->banner, "cefi " CE_VERSION, sizeof(c->banner));
    c->buf[0] = '\0';
}

void ce_con_set_hooks(ce_con *c, const ce_con_hooks *h)
{
    c->hooks = *h;
}

p_bool ce_con_add_page(ce_con *c, const char *name, const ce_field *fields,
                       unsigned char *page, size_t size)
{
    ce_con_page *p;
    if (c->npages >= CE_CON_MAX_PAGES)
        return P_FALSE;
    p = &c->pages[c->npages++];
    p->name = name;
    p->fields = fields;
    p->page = page;
    p->size = size;
    return P_TRUE;
}

void ce_con_reset(ce_con *c)
{
    c->nactions = 0;
}

/* ---- registry ---- */
static p_bool add_action(ce_con *c, const char *token, ce_con_type type, ce_con_action **slot)
{
    size_t i;
    int k;
    for (i = 0; token[i] != '\0'; i++) {
        if (token[i] >= 'A' && token[i] <= 'Z') {
            c->add_errors++;                      /* onCliCaseError */
            ce_con_printf(c, "lowerCase expected [%s]", token);
            return P_FALSE;
        }
    }
    for (k = 0; k < c->nactions; k++) {
        if (ce_str_equal(token, c->actions[k].token)) {
            c->add_errors++;                      /* onCliDuplicateError */
            ce_con_printf(c, "Same action twice [%s]", token);
            return P_FALSE;
        }
    }
    if (c->nactions >= CE_CON_MAX_ACTIONS) {
        c->add_errors++;                          /* onCliOverflowError */
        ce_con_printf(c, "Too many console actions");
        return P_FALSE;
    }
    *slot = &c->actions[c->nactions++];
    (*slot)->token = token;
    (*slot)->type = type;
    return P_TRUE;
}

p_bool ce_con_add(ce_con *c, const char *token, ce_con_f0 f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_NONE, &a))
        return P_FALSE;
    a->cb.f0 = f;
    return P_TRUE;
}

p_bool ce_con_add_i(ce_con *c, const char *token, ce_con_fi f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_ONE, &a))
        return P_FALSE;
    a->cb.fi = f;
    return P_TRUE;
}

p_bool ce_con_add_ii(ce_con *c, const char *token, ce_con_fii f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_II, &a))
        return P_FALSE;
    a->cb.fii = f;
    return P_TRUE;
}

p_bool ce_con_add_if(ce_con *c, const char *token, ce_con_fif f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_IF, &a))
        return P_FALSE;
    a->cb.fif = f;
    return P_TRUE;
}

p_bool ce_con_add_f(ce_con *c, const char *token, ce_con_f1 f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_FLOAT, &a))
        return P_FALSE;
    a->cb.f1 = f;
    return P_TRUE;
}

p_bool ce_con_add_nanf(ce_con *c, const char *token, ce_con_f1 f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_FLOAT_NAN, &a))
        return P_FALSE;
    a->cb.f1 = f;
    return P_TRUE;
}

p_bool ce_con_add_ff(ce_con *c, const char *token, ce_con_f2 f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_FF, &a))
        return P_FALSE;
    a->cb.f2 = f;
    return P_TRUE;
}

p_bool ce_con_add_fff(ce_con *c, const char *token, ce_con_f3 f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_FFF, &a))
        return P_FALSE;
    a->cb.f3 = f;
    return P_TRUE;
}

p_bool ce_con_add_ffff(ce_con *c, const char *token, ce_con_f4 f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_FFFF, &a))
        return P_FALSE;
    a->cb.f4 = f;
    return P_TRUE;
}

p_bool ce_con_add_s(ce_con *c, const char *token, ce_con_fs f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_S, &a))
        return P_FALSE;
    a->cb.fs = f;
    return P_TRUE;
}

p_bool ce_con_add_ss(ce_con *c, const char *token, ce_con_fss f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_SS, &a))
        return P_FALSE;
    a->cb.fss = f;
    return P_TRUE;
}

p_bool ce_con_add_sss(ce_con *c, const char *token, ce_con_fsss f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_SSS, &a))
        return P_FALSE;
    a->cb.fsss = f;
    return P_TRUE;
}

p_bool ce_con_add_sssss(ce_con *c, const char *token, ce_con_fsssss f)
{
    ce_con_action *a;
    if (!add_action(c, token, CE_CON_SSSSS, &a))
        return P_FALSE;
    a->cb.fsssss = f;
    return P_TRUE;
}

int ce_con_param_count(ce_con_type t)
{
    switch (t) {
    case CE_CON_NONE:
        return 0;
    case CE_CON_ONE:
    case CE_CON_FLOAT:
    case CE_CON_FLOAT_NAN:
    case CE_CON_S:
        return 1;
    case CE_CON_FF:
    case CE_CON_SS:
    case CE_CON_II:
    case CE_CON_IF:
        return 2;
    case CE_CON_SSS:
    case CE_CON_FFF:
        return 3;
    case CE_CON_FFFF:
        return 4;
    case CE_CON_SSSSS:
        return 5;
    }
    return -1;
}

void ce_con_help(ce_con *c)
{
    int i;
    ce_con_printf(c, "%d actions available", c->nactions);
    for (i = 0; i < c->nactions; i++)
        ce_con_printf(c, "  %s: %d parameters", c->actions[i].token,
                      ce_con_param_count(c->actions[i].type));
    ce_con_printf(c, "For more visit https://wiki.rusefi.com/Dev-Console-Commands");
}

/* ---- parsing ---- */
int ce_con_find_end_of_token(const char *line)
{
    if (line[0] == '"') {
        int v = ce_index_of(line + 1, '"', CE_STR_MAXLEN);
        if (v == -1)
            return -1;                /* no closing quote */
        return v + 2;                 /* the first quote and the symbol after the closing one */
    }
    return ce_index_of(line, SPACE_CHAR, CE_STR_MAXLEN);
}

int ce_con_token_length(const char *msgp)
{
    int result = 0;
    while (*msgp) {
        if (*msgp++ == SPACE_CHAR)
            break;
        result++;
    }
    return result;
}

char *ce_con_unquote(char *line)
{
    if (line[0] == '"') {
        size_t len = ce_strnlen(line, CE_CON_MAX_LINE * 2);
        if (len > 0 && line[len - 1] == '"') {
            line[len - 1] = '\0';
            return line + 1;
        }
    }
    return line;
}

static p_bool is_space(char ch)
{
    return (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r' || ch == '\f' || ch == '\v')
        ? P_TRUE : P_FALSE;
}

/* rusEFI setargs: splits `args` in place; -1 for an unterminated quote */
static int setargs(char *args, char **argv, int max_args)
{
    int count = 0;
    while (is_space(*args)) {
        *args = '\0';
        args++;
    }
    while (*args && count < max_args) {
        argv[count] = args;
        while (*args && !is_space(*args)) {
            if (*args == '"') {
                args++;
                while (*args && *args != '"')
                    args++;
                if (*args == '\0')
                    return -1;
            }
            args++;
        }
        if (*args) {
            *args = '\0';
            args++;
        }
        while (is_space(*args)) {
            *args = '\0';
            args++;
        }
        count++;
    }
    return count;
}

static int get_int(ce_con *c, const char *s, p_s32 *v)
{
    if (ce_atoi(s, v) != CE_ATOI_OK) {
        ce_con_printf(c, "not an integer [%s]", s);
        return -1;
    }
    return 0;
}

static int get_float(ce_con *c, const char *s, float *v, p_bool nan_ok)
{
    p_bool is_nan = P_FALSE;
    if (!ce_atof(s, v, &is_nan)) {
        if (is_nan && nan_ok) {
            c->nan_arg = P_TRUE;
            return 0;
        }
        ce_con_printf(c, "invalid float [%s]", s);
        return -1;
    }
    return 0;
}

static int run_action(ce_con *c, const ce_con_action *a, char **argv)
{
    p_s32 iv[2];
    float fv[4];
    int i, n = ce_con_param_count(a->type);

    switch (a->type) {
    case CE_CON_NONE:
        a->cb.f0(c);
        return 0;
    case CE_CON_S:
        a->cb.fs(c, argv[0]);
        return 0;
    case CE_CON_SS:
        a->cb.fss(c, argv[0], argv[1]);
        return 0;
    case CE_CON_SSS:
        a->cb.fsss(c, argv[0], argv[1], argv[2]);
        return 0;
    case CE_CON_SSSSS:
        a->cb.fsssss(c, argv[0], argv[1], argv[2], argv[3], argv[4]);
        return 0;
    case CE_CON_II:
        for (i = 0; i < 2; i++)
            if (get_int(c, argv[i], &iv[i]) < 0)
                return -1;
        a->cb.fii(c, iv[0], iv[1]);
        return 0;
    case CE_CON_ONE:
        if (get_int(c, argv[0], &iv[0]) < 0)
            return -1;
        a->cb.fi(c, iv[0]);
        return 0;
    case CE_CON_IF:
        if (get_int(c, argv[0], &iv[0]) < 0 || get_float(c, argv[1], &fv[0], P_FALSE) < 0)
            return -1;
        a->cb.fif(c, iv[0], fv[0]);
        return 0;
    case CE_CON_FLOAT_NAN:
        c->nan_arg = P_FALSE;
        if (get_float(c, argv[0], &fv[0], P_TRUE) < 0)
            return -1;
        a->cb.f1(c, fv[0]);
        c->nan_arg = P_FALSE;
        return 0;
    case CE_CON_FLOAT:
    case CE_CON_FF:
    case CE_CON_FFF:
    case CE_CON_FFFF:
        for (i = 0; i < n; i++)
            if (get_float(c, argv[i], &fv[i], P_FALSE) < 0)
                return -1;
        if (a->type == CE_CON_FLOAT)
            a->cb.f1(c, fv[0]);
        else if (a->type == CE_CON_FF)
            a->cb.f2(c, fv[0], fv[1]);
        else if (a->type == CE_CON_FFF)
            a->cb.f3(c, fv[0], fv[1], fv[2]);
        else
            a->cb.f4(c, fv[0], fv[1], fv[2], fv[3]);
        return 0;
    }
    ce_con_printf(c, "Unsupported parameterType %d", (int)a->type);
    return -1;
}

static int handle_internal(ce_con *c, const char *command_line)
{
    char *argv[CE_CON_MAX_ARGS];
    int argc, i;

    (void)p_strlcpy(c->buf, command_line, sizeof(c->buf));
    argc = setargs(c->buf, argv, CE_CON_MAX_ARGS);
    if (argc <= 0) {
        ce_con_printf(c, "invalid input");
        return -1;
    }
    for (i = 0; i < c->nactions; i++) {
        const ce_con_action *a = &c->actions[i];
        if (ce_str_equal(argv[0], a->token)) {
            if ((argc - 1) != ce_con_param_count(a->type)) {
                ce_con_printf(c, "Incorrect argument count %d, expected %d", argc - 1,
                              ce_con_param_count(a->type));
                return -1;
            }
            return run_action(c, a, argv + 1);     /* skip the command name */
        }
    }
    ce_con_printf(c, "unknown command [%s]", command_line);
    return -1;
}

int ce_con_line(ce_con *c, const char *line)
{
    size_t len;
    int ret;
    if (line == NULL)
        return -1;
    len = ce_strnlen(line, CE_CON_MAX_LINE + 1);
    if (len > CE_CON_MAX_LINE) {
        ce_con_printf(c, "Long line?");
        return -1;
    }
    ret = handle_internal(c, line);
    if (ret < 0) {
        ce_con_printf(c, "failed to handle command [%s]", line);
        return -1;
    }
    ce_con_printf(c, "confirmation_%s:%d", line, (int)len);
    return 0;
}

/* ---- set / get on the tune pages ---- */
static long field_raw(const ce_field *f, const unsigned char *p)
{
    if (f->type[0] == 'U' && f->type[2] == '8')
        return (long)p[0];
    if (f->type[0] == 'S' && f->type[2] == '8')
        return (long)(p[0] >= 0x80u ? (int)p[0] - 256 : (int)p[0]);
    if (f->type[0] == 'U' && f->type[2] == '6')
        return (long)ce_rd16le(p);
    if (f->type[0] == 'S')
        return (long)ce_rd16le_s(p);
    return 0L;                                 /* U32 goes through field_rawf */
}

/* the raw value as a float; U32 is converted from the unsigned word (a cast to long is
   implementation-defined from 2^31 on ILP32) */
static float field_rawf(const ce_field *f, const unsigned char *p)
{
    if (f->type[0] == 'U' && f->type[1] == '3')
        return (float)p_load_u32le(p);
    return (float)field_raw(f, p);
}

/* only these five types are decoded; others (S32, F32, ...) are refused rather than
   misread */
static p_bool type_ok(const ce_field *f)
{
    return (ce_str_equal(f->type, "U08") || ce_str_equal(f->type, "S08") ||
            ce_str_equal(f->type, "U16") || ce_str_equal(f->type, "S16") ||
            ce_str_equal(f->type, "U32")) ? P_TRUE : P_FALSE;
}

static float field_scale(const ce_field *f)
{
    float s = 1.0f;
    if (f->scale[0] != '\0' && !ce_atof(f->scale, &s, NULL))
        s = 1.0f;
    if (s > -1e-30f && s < 1e-30f)
        s = 1.0f;                              /* a zero scale would divide by zero */
    return s;
}

/* find "name" or "name[i]" (case insensitive); returns the byte address of the element */
static p_bool find_field(ce_con *c, const char *name, const ce_field **fout, unsigned char **pout,
                         ce_con_page **pgout)
{
    char base[48];
    int idx = -1, br = ce_index_of(name, '[', CE_STR_MAXLEN), i, k;
    size_t blen = br < 0 ? ce_strnlen(name, sizeof(base)) : (size_t)br;

    if (blen == 0 || blen >= sizeof(base))
        return P_FALSE;
    for (i = 0; (size_t)i < blen; i++)
        base[i] = name[i];
    base[blen] = '\0';
    if (br >= 0) {
        p_s32 v;
        const char *num = name + br + 1;
        if (ce_atoi_mode(num, &v, CE_ATOI_ALLOW_ALL) != CE_ATOI_OK || v < 0 ||
            ce_index_of(num, ']', CE_STR_MAXLEN) < 0)
            return P_FALSE;
        idx = (int)v;
    }
    for (k = 0; k < c->npages; k++) {
        const ce_field *f;
        for (f = c->pages[k].fields; f->name != NULL; f++) {
            int sz = ce_type_size(f->type), nel = f->rows * f->cols;
            if (!ce_str_equal_ci(base, f->name))
                continue;
            if (sz <= 0 || !type_ok(f))
                return P_FALSE;
            if (nel == 0 && idx >= 0)
                return P_FALSE;
            if (nel > 0 && (idx < 0 || idx >= nel))
                return P_FALSE;
            if (idx < 0)
                idx = 0;
            if ((size_t)(f->offset + (idx + 1) * sz) > c->pages[k].size)
                return P_FALSE;
            *fout = f;
            *pout = c->pages[k].page + f->offset + idx * sz;
            *pgout = &c->pages[k];
            return P_TRUE;
        }
    }
    return P_FALSE;
}

p_bool ce_con_get_value(ce_con *c, const char *name, float *out)
{
    const ce_field *f;
    unsigned char *p;
    ce_con_page *pg;
    if (!find_field(c, name, &f, &p, &pg))
        return P_FALSE;
    *out = field_rawf(f, p) * field_scale(f);
    return P_TRUE;
}

static void store_raw(const ce_field *f, unsigned char *p, long raw)
{
    if (f->type[2] == '8')
        p[0] = (unsigned char)((unsigned long)raw & 0xFFul);
    else if (f->type[2] == '6')
        ce_wr16le(p, (p_u32)((unsigned long)raw & 0xFFFFul));
    else
        p_store_u32le(p, (p_u32)((unsigned long)raw & 0xFFFFFFFFul));
}

/* Deviation: a U32 field is set only up to 2147483647 (the conversion of the value saturates
   at 2^31-1); get reads the full unsigned range. */
static p_bool raw_range(const ce_field *f, long *lo, long *hi)
{
    switch (f->type[0]) {
    case 'U':
        *lo = 0;
        *hi = f->type[2] == '8' ? 255L : (f->type[2] == '6' ? 65535L : 2147483647L);
        return P_TRUE;
    default:
        *lo = f->type[2] == '8' ? -128L : -32768L;
        *hi = f->type[2] == '8' ? 127L : 32767L;
        return P_TRUE;
    }
}

p_bool ce_con_set_value(ce_con *c, const char *name, float value)
{
    const ce_field *f;
    unsigned char *p;
    ce_con_page *pg;
    long raw, lo, hi;
    float scaled;
    if (!find_field(c, name, &f, &p, &pg))
        return P_FALSE;
    if (ce_fisnan(value))
        return P_FALSE;
    /* Deviation: the field's TunerStudio limits are applied (clamped); rusEFI only has the
       storage type's range. Limits that are not plain numbers are ignored. */
    {
        float lim;
        if (ce_atof(f->lo, &lim, NULL) && value < lim)
            value = lim;
        if (ce_atof(f->hi, &lim, NULL) && value > lim)
            value = lim;
    }
    scaled = value / field_scale(f);
    raw = (long)ce_f2i_round(scaled);
    (void)raw_range(f, &lo, &hi);
    if (raw < lo)
        raw = lo;
    if (raw > hi)
        raw = hi;
    store_raw(f, p, raw);
    if (c->hooks.changed)
        c->hooks.changed(c->hooks.ctx, (size_t)(p - pg->page), (size_t)ce_type_size(f->type));
    return P_TRUE;
}

static void print_value(ce_con *c, const char *label, const char *name, float v, int dec)
{
    char num[24];
    (void)ce_fmt_fixed(num, sizeof(num), v, dec);
    ce_con_printf(c, "%s%s value: %s", label, name, num);
}

static int field_digits(ce_con *c, const char *name)
{
    const ce_field *f;
    unsigned char *p;
    ce_con_page *pg;
    if (find_field(c, name, &f, &p, &pg) && f->digits > 2)
        return f->digits;
    return 2;                                  /* rusEFI: "%.2f" */
}

/* rusEFI getValue */
static void cmd_get(ce_con *c, const char *name)
{
    float v;
    if (ce_con_get_value(c, name, &v))
        print_value(c, "", name, v, field_digits(c, name));
    else
        ce_con_printf(c, "Invalid Parameter: %s", name);
}

/* rusEFI setValue */
static void cmd_set(ce_con *c, const char *name, const char *value)
{
    float v;
    char num[24];
    if (!ce_atof(value, &v, NULL)) {
        ce_con_printf(c, "invalid float [%s]", value);
        return;
    }
    if (ce_con_set_value(c, name, v)) {
        (void)ce_fmt_fixed(num, sizeof(num), v, field_digits(c, name));
        ce_con_printf(c, "Settings: applying [%s][%s]", name, num);
    } else {
        ce_con_printf(c, "Invalid Parameter: %s", name);
    }
}

/* set_whole_timing_map in rusEFI: every element of a table to one value */
static void cmd_set_table(ce_con *c, const char *name, const char *value)
{
    const ce_field *f;
    unsigned char *p;
    ce_con_page *pg;
    float v;
    int i, n;
    if (!ce_atof(value, &v, NULL)) {
        ce_con_printf(c, "invalid float [%s]", value);
        return;
    }
    if (!find_field(c, name, &f, &p, &pg) || f->rows * f->cols == 0) {
        /* find_field wants an index for an array: try element 0 */
        char nm[56];
        (void)ce_snprintf(nm, sizeof(nm), "%s[0]", name);
        if (!find_field(c, nm, &f, &p, &pg) || f->rows * f->cols == 0) {
            ce_con_printf(c, "Invalid Parameter: %s", name);
            return;
        }
    }
    n = f->rows * f->cols;
    for (i = 0; i < n; i++) {
        char nm[56];
        (void)ce_snprintf(nm, sizeof(nm), "%s[%d]", f->name, i);
        (void)ce_con_set_value(c, nm, v);
    }
    ce_con_printf(c, "Settings: applying [%s] to %d values", f->name, n);
}

static void cmd_showconfig(ce_con *c)
{
    int k;
    for (k = 0; k < c->npages; k++) {
        const ce_field *f;
        for (f = c->pages[k].fields; f->name != NULL; f++) {
            char num[24];
            if (f->rows * f->cols != 0 || !type_ok(f) ||
                (size_t)(f->offset + ce_type_size(f->type)) > c->pages[k].size)
                continue;
            (void)ce_fmt_fixed(num, sizeof(num),
                               field_rawf(f, c->pages[k].page + f->offset) * field_scale(f),
                               f->digits);
            ce_con_printf(c, "%s=%s %s", f->name, num, f->units);
        }
    }
}

static void cmd_hello(ce_con *c)
{
    ce_con_printf(c, "%s %s", CE_LOG_HELLO_PREFIX, c->banner);
    ce_con_printf(c, "%s signature %s", CE_LOG_HELLO_PREFIX, CE_SIGNATURE);
}

static void cmd_test(ce_con *c)
{
    (void)c;                                   /* rusEFI: do nothing */
}

static void cmd_echo(ce_con *c, p_s32 value)
{
    ce_con_printf(c, "got value: %ld", (long)value);
}

static void cmd_reset(ce_con *c)
{
    if (c->hooks.reset)
        c->hooks.reset(c->hooks.ctx);
    else
        ce_con_printf(c, "reset: not available");
}

static void cmd_bootloader(ce_con *c)
{
    if (c->hooks.bootloader)
        c->hooks.bootloader(c->hooks.ctx);
    else
        ce_con_printf(c, "bootloader: not available");
}

static void cmd_help(ce_con *c)
{
    ce_con_help(c);
}

static void cmd_writeconfig(ce_con *c)
{
    if (c->hooks.burn == NULL) {
        ce_con_printf(c, "writeconfig: not available");
        return;
    }
    ce_con_printf(c, "writeconfig %s", c->hooks.burn(c->hooks.ctx) == 0 ? "done" : "failed");
}

static void cmd_soft_fault(ce_con *c)
{
    if (c->hooks.soft_fault)
        c->hooks.soft_fault(c->hooks.ctx);
    else
        ce_con_printf(c, "soft_fault: not available");
}

static void cmd_hard_fault(ce_con *c)
{
    if (c->hooks.hard_fault)
        c->hooks.hard_fault(c->hooks.ctx);
    else
        ce_con_printf(c, "hard_fault: not available");
}

void ce_con_add_standard(ce_con *c)
{
    (void)ce_con_add(c, "help", cmd_help);              /* initConsoleLogic */
    (void)ce_con_add(c, "test", cmd_test);              /* eficonsole.cpp */
    (void)ce_con_add_i(c, "echo", cmd_echo);
    (void)ce_con_add(c, "hello", cmd_hello);
    (void)ce_con_add(c, "reset", cmd_reset);
    (void)ce_con_add(c, "bootloader", cmd_bootloader);  /* cefi: DFU, rusEFI has a TS command */
    (void)ce_con_add_ss(c, "set", cmd_set);             /* settings.cpp */
    (void)ce_con_add_s(c, "get", cmd_get);
    (void)ce_con_add_ss(c, "set_table", cmd_set_table);
    (void)ce_con_add(c, "showconfig", cmd_showconfig);
    (void)ce_con_add(c, "writeconfig", cmd_writeconfig);    /* flash_main.cpp */
    (void)ce_con_add(c, "soft_fault", cmd_soft_fault);      /* error_handling.cpp */
    (void)ce_con_add(c, "hard_fault", cmd_hard_fault);
}
