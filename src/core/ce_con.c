/* ce_con.c - the text console: command registry and the standard commands (universal C).
 * Translated from rusEFI firmware/util/cli_registry.cpp and cli_registry.h,
 * firmware/console/eficonsole.cpp and firmware/controllers/settings.cpp (set, get,
 * showconfig) at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: no function pointer casts (a union of the typed callbacks and one add
 * function per type), every callback gets the console, no static buffers (the registry
 * and the line buffer live in the ce_con), no ctype (a blank is ' ', '\t' or '\n' like
 * isspace in the C locale), a parameter that is not an integer or a float is refused
 * (rusEFI's libc atoi gives 0), set/get address the tune's named fields (ce_cfg_fields)
 * instead of rusEFI's generated config struct, and get prints the field's own number of
 * decimals. set also differs from rusEFI's setValue in three ways: an unknown name prints
 * "Invalid Parameter: name" (rusEFI prints nothing), the echoed value uses the field's
 * decimals (rusEFI %f), and the value is clamped to the field's lo/hi limits (rusEFI:
 * none), so a console set is never held as out of range.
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
    char line[CE_LOGC_LINE];
    va_list ap;
    va_start(ap, fmt);
    (void)ce_vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (c->sink)
        c->sink(c->sink_ctx, line);
    if (c->log)
        ce_logc_printf(c->log, "%s", line);
}

void ce_con_init(ce_con *c, ce_logc *log, void (*sink)(void *ctx, const char *line),
                 void *sink_ctx)
{
    c->nactions = 0;
    c->add_errors = 0;
    c->tune = NULL;
    c->ms = 0;
    c->show_at = -1;
    c->hooks.ctx = NULL;
    c->hooks.reset = NULL;
    c->hooks.bootloader = NULL;
    c->hooks.burn = NULL;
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

void ce_con_set_tune(ce_con *c, ce_tune *t)
{
    c->tune = t;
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

/* ---- set / get on the tune ---- */
/* find "name" or "name[i]" (case insensitive): the field's index in ce_cfg_fields and the
   element; -1 if there is none. whole: an array without an index is allowed (element 0). */
static int find_field(const char *name, int *idx, p_bool whole)
{
    char base[48];
    int br = ce_index_of(name, '[', CE_STR_MAXLEN), k;
    size_t blen = br < 0 ? ce_strnlen(name, sizeof(base)) : (size_t)br, i;

    *idx = 0;
    if (blen == 0 || blen >= sizeof(base))
        return -1;
    for (i = 0; i < blen; i++)
        base[i] = name[i];
    base[blen] = '\0';
    if (br >= 0) {
        p_s32 v;
        const char *num = name + br + 1;
        if (ce_atoi_mode(num, &v, CE_ATOI_ALLOW_ALL) != CE_ATOI_OK || v < 0 || v > 32767L ||
            ce_index_of(num, ']', CE_STR_MAXLEN) < 0)
            return -1;
        *idx = (int)v;
    }
    for (k = 0; k < ce_cfg_nfields; k++) {
        const ce_field *f = &ce_cfg_fields[k];
        if (!ce_str_equal_ci(base, f->name))
            continue;
        if ((f->rows > 0) != (br >= 0) && !(whole && f->rows > 0))
            return -1;                         /* an array needs an index, a scalar has none */
        return *idx < ce_field_count(f) ? k : -1;
    }
    return -1;
}

p_bool ce_con_get_value(ce_con *c, const char *name, float *out)
{
    int i, k;
    if (c->tune == NULL)
        return P_FALSE;
    k = find_field(name, &i, P_FALSE);
    return k >= 0 && ce_tune_get(c->tune, k, i, out) ? P_TRUE : P_FALSE;
}

/* Deviation: the field's TunerStudio limits are applied (clamped); rusEFI only has the
   storage type's range. Limits that are not plain numbers are ignored. */
static float clamp_to_field(int k, float value)
{
    const ce_field *f = &ce_cfg_fields[k];
    float lim;
    ce_range r;
    if (ce_atof(f->lo, &lim, NULL) && value < lim)
        value = lim;
    if (ce_atof(f->hi, &lim, NULL) && value > lim)
        value = lim;
    if (f->ty != CE_T_F32 && ce_atof(f->scale, &lim, NULL) && lim > 0.0f) {
        /* a limit between two counts: the count inside it (ce_tune_set rounds to the nearest) */
        p_s32 raw = ce_f2i_round(value / lim);
        ce_field_range(f, &r);
        if (ce_range_outside(&r, raw)) {
            if (!ce_range_outside(&r, raw - 1))
                value = (float)(raw - 1) * lim;
            else if (!ce_range_outside(&r, raw + 1))
                value = (float)(raw + 1) * lim;
        }
    }
    return value;
}

int ce_con_set_value(ce_con *c, const char *name, float value)
{
    int i, k;
    if (c->tune == NULL || ce_fisnan(value))
        return CE_TUNE_REFUSED;
    k = find_field(name, &i, P_FALSE);
    if (k < 0)
        return CE_TUNE_REFUSED;
    return ce_tune_set(c->tune, k, i, clamp_to_field(k, value), c->ms);
}

static int digits_of(int k)
{
    return ce_cfg_fields[k].digits > 2 ? ce_cfg_fields[k].digits : 2;      /* rusEFI: "%.2f" */
}

/* rusEFI getValue */
static void cmd_get(ce_con *c, const char *name)
{
    float v;
    char num[24];
    int i, k = find_field(name, &i, P_FALSE);
    if (c->tune != NULL && k >= 0 && ce_tune_get(c->tune, k, i, &v)) {
        (void)ce_fmt_fixed(num, sizeof(num), v, digits_of(k));
        ce_con_printf(c, "%s value: %s", name, num);
    } else {
        ce_con_printf(c, "Invalid Parameter: %s", name);
    }
}

static void say_held(ce_con *c, const char *name)
{
    ce_con_printf(c, "%s: held, applied when the engine is stopped", name);
}

/* rusEFI setValue */
static void cmd_set(ce_con *c, const char *name, const char *value)
{
    float v;
    char num[24];
    int i, k, r;
    if (!ce_atof(value, &v, NULL)) {
        ce_con_printf(c, "invalid float [%s]", value);
        return;
    }
    r = ce_con_set_value(c, name, v);
    k = find_field(name, &i, P_FALSE);
    if (r == CE_TUNE_REFUSED || k < 0) {
        ce_con_printf(c, "Invalid Parameter: %s", name);
        return;
    }
    (void)ce_fmt_fixed(num, sizeof(num), v, digits_of(k));
    ce_con_printf(c, "Settings: applying [%s][%s]", name, num);
    if (r == CE_TUNE_HELD)
        say_held(c, name);
}

/* set_whole_timing_map in rusEFI: every element of a table to one value */
static void cmd_set_table(ce_con *c, const char *name, const char *value)
{
    const ce_field *f;
    float v;
    int i, k, n, r, held = 0;
    if (!ce_atof(value, &v, NULL)) {
        ce_con_printf(c, "invalid float [%s]", value);
        return;
    }
    k = find_field(name, &i, P_TRUE);
    if (c->tune == NULL || k < 0 || ce_cfg_fields[k].rows == 0) {
        ce_con_printf(c, "Invalid Parameter: %s", name);
        return;
    }
    f = &ce_cfg_fields[k];
    n = ce_field_count(f);
    v = clamp_to_field(k, v);
    for (i = 0; i < n; i++) {
        r = ce_tune_set(c->tune, k, i, v, c->ms);
        if (r == CE_TUNE_REFUSED) {
            ce_con_printf(c, "%s: stopped at element %d", f->name, i);
            return;
        }
        if (r == CE_TUNE_HELD)
            held = 1;
    }
    ce_con_printf(c, "Settings: applying [%s] to %d values", f->name, n);
    if (held)
        say_held(c, f->name);
}

/* the scalars of the tune, a few at a time: the whole list is longer than the log's pool */
void ce_con_poll(ce_con *c)
{
    while (c->show_at >= 0) {
        const ce_field *f;
        char num[24];
        float v;
        if (c->show_at >= ce_cfg_nfields) {
            c->show_at = -1;
            return;
        }
        if (c->log != NULL && c->log->free_n < 8u)
            return;                                    /* some lines are kept for others */
        f = &ce_cfg_fields[c->show_at];
        if (f->rows == 0 && ce_tune_get(c->tune, c->show_at, 0, &v)) {
            (void)ce_fmt_fixed(num, sizeof(num), v, f->digits);
            ce_con_printf(c, "%s=%s %s", f->name, num, f->units);
        }
        c->show_at++;
    }
}

static void cmd_showconfig(ce_con *c)
{
    if (c->tune == NULL)
        return;
    c->show_at = 0;
    ce_con_poll(c);
}

static void cmd_hello(ce_con *c)
{
    ce_con_printf(c, "%s %s", CE_LOGC_HELLO_PREFIX, c->banner);
    ce_con_printf(c, "%s signature %s", CE_LOGC_HELLO_PREFIX, CE_SIGNATURE);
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
