/* ce_con.c - the text console channel (universal C).
 * Translated from rusEFI firmware/util/cli_registry.cpp, util/loggingcentral.cpp and
 * console/eficonsole.cpp at 4185dc5, (C) rusEFI contributors, GPL v3. See ce_con.h for
 * the deviations. */
#include <string.h>
#include "ce_con.h"

void ce_con_init(ce_con *c, const ce_con_cmd *cmds, size_t n, void *ctx)
{
    memset(c, 0, sizeof(*c));
    c->cmds = cmds;
    c->ncmds = n;
    c->ctx = ctx;
}

void ce_con_puts(ce_con *c, const char *line)
{
    size_t len = strlen(line), i, at;

    if (len > CE_CON_LINE)
        len = CE_CON_LINE;                  /* LogLineBuffer is 128 bytes */
    if (c->n + len + 2u > CE_CON_OUT) {
        c->dropped++;                       /* no free line buffer */
        return;
    }
    at = (c->head + c->n) % CE_CON_OUT;
    for (i = 0; i < len; i++, at = (at + 1u) % CE_CON_OUT)
        c->out[at] = (unsigned char)line[i];
    c->out[at] = '\r';
    at = (at + 1u) % CE_CON_OUT;
    c->out[at] = '\n';
    c->n += len + 2u;
}

void ce_con_put_int(ce_con *c, const char *label, long v)
{
    char t[CE_CON_LINE + 24];
    char d[24];
    size_t n = 0, at;
    unsigned long u;

    at = strlen(label);
    if (at > CE_CON_LINE - 24u)
        at = CE_CON_LINE - 24u;
    memcpy(t, label, at);
    t[at++] = ' ';
    if (v < 0) {
        t[at++] = '-';
        u = (unsigned long)(-(v + 1)) + 1u;
    } else {
        u = (unsigned long)v;
    }
    do {
        d[n++] = (char)('0' + (int)(u % 10u));
        u /= 10u;
    } while (u != 0u && n < sizeof(d));
    while (n > 0u)
        t[at++] = d[--n];
    t[at] = 0;
    ce_con_puts(c, t);
}

size_t ce_con_read(ce_con *c, unsigned char *buf, size_t max)
{
    size_t k = c->n < max ? c->n : max, i;

    for (i = 0; i < k; i++)
        buf[i] = c->out[(c->head + i) % CE_CON_OUT];
    c->head = (c->head + k) % CE_CON_OUT;
    c->n -= k;
    return k;
}

long ce_con_atoi(const char *s, int *ok)
{
    long v = 0;
    int neg = 0, digits = 0;

    if (*s == '-' || *s == '+') {
        neg = *s == '-';
        s++;
    }
    for (; *s >= '0' && *s <= '9'; s++) {
        if (v < 100000000L)                 /* saturates, no overflow */
            v = v * 10 + (*s - '0');
        digits++;
    }
    *ok = digits > 0 && *s == 0;
    return neg ? -v : v;
}

static int is_space(char ch)
{
    return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n';
}

/* setargs: cut the line into tokens in place; a quote keeps spaces inside a token.
   Returns the count, -1 on an unterminated quote. */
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
                while (*args && *args != '"')           /* find closing quote */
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

/* the built-ins, as rusEFI registers them */
static int cmd_help(ce_con *c, int argc, char **argv)
{
    size_t i;

    (void)argc;
    (void)argv;
    {
        char t[32];
        size_t k = c->ncmds + 4u;       /* "%d actions available" */

        t[0] = (char)('0' + (int)((k / 10u) % 10u));
        t[1] = (char)('0' + (int)(k % 10u));
        strcpy(t + 2, " actions available");
        ce_con_puts(c, t[0] == '0' ? t + 1 : t);
    }
    ce_con_puts(c, "  help: 0 parameters");
    ce_con_puts(c, "  hello: 0 parameters");
    ce_con_puts(c, "  test: 0 parameters");
    ce_con_puts(c, "  echo: 1 parameters");
    for (i = 0; i < c->ncmds; i++) {
        char t[CE_CON_LINE];
        size_t at = 0;
        const char *p = c->cmds[i].name;
        t[at++] = ' ';
        t[at++] = ' ';
        while (*p && at < sizeof(t) - 20u)
            t[at++] = *p++;
        t[at++] = ':';
        t[at++] = ' ';
        t[at++] = (char)('0' + c->cmds[i].nparams % 10);
        t[at] = 0;
        strcat(t, " parameters");
        ce_con_puts(c, t);
    }
    ce_con_puts(c, "For more visit https://wiki.rusefi.com/Dev-Console-Commands");
    return 0;
}

static int cmd_hello(ce_con *c, int argc, char **argv)
{
    (void)argc;
    (void)argv;
    ce_con_puts(c, "*** cefi, a universal C engine controller; console after rusEFI (GPL v3)");
    return 0;
}

static int cmd_test(ce_con *c, int argc, char **argv)
{
    (void)c;
    (void)argc;
    (void)argv;
    return 0;
}

static int cmd_echo(ce_con *c, int argc, char **argv)
{
    int ok;
    long v;

    (void)argc;
    v = ce_con_atoi(argv[1], &ok);
    if (!ok)
        return -1;
    ce_con_put_int(c, "got value:", v);
    return 0;
}

/* handleConsoleLineInternal then handleConsoleLine's confirmation */
void ce_con_exec(ce_con *c, char *line)
{
    char *argv[CE_CON_MAXARGS];
    char orig[CE_CON_MAXLINE + 1];
    char msg[CE_CON_LINE];
    size_t len = strlen(line), i, k;
    int argc, np = -1, r = -1, found = 0, nb;
    ce_con_fn fn = 0;
    static const struct { const char *name; int np; ce_con_fn fn; } builtin[4] = {
        { "help", 0, cmd_help }, { "hello", 0, cmd_hello }, { "test", 0, cmd_test },
        { "echo", 1, cmd_echo }
    };

    if (len > CE_CON_MAXLINE) {
        ce_con_puts(c, "Long line?");
        return;
    }
    memcpy(orig, line, len + 1u);
    argc = setargs(line, argv, CE_CON_MAXARGS);
    if (argc <= 0) {
        ce_con_puts(c, "invalid input");
        r = -1;
    } else {
        for (i = 0; i < 4u && !found; i++)
            if (strcmp(argv[0], builtin[i].name) == 0) {
                found = 1;
                np = builtin[i].np;
                fn = builtin[i].fn;
            }
        for (i = 0; i < c->ncmds && !found; i++)
            if (strcmp(argv[0], c->cmds[i].name) == 0) {
                found = 1;
                np = c->cmds[i].nparams;
                fn = c->cmds[i].fn;
            }
        if (!found) {
            strcpy(msg, "unknown command [");
            k = strlen(msg);
            for (i = 0; orig[i] && k < sizeof(msg) - 2u; i++)
                msg[k++] = orig[i];
            msg[k++] = ']';
            msg[k] = 0;
            ce_con_puts(c, msg);
        } else if (argc - 1 != np) {
            /* "Incorrect argument count %d, expected %d" (single digits are all that fit) */
            nb = argc - 1;
            strcpy(msg, "Incorrect argument count ");
            k = strlen(msg);
            msg[k++] = (char)('0' + nb % 10);
            msg[k] = 0;
            strcat(msg, ", expected ");
            k = strlen(msg);
            msg[k++] = (char)('0' + np % 10);
            msg[k] = 0;
            ce_con_puts(c, msg);
        } else {
            r = fn(c, argc, argv);
        }
    }
    if (r < 0) {
        c->failed++;
        strcpy(msg, "failed to handle command [");
        k = strlen(msg);
        for (i = 0; orig[i] && k < sizeof(msg) - 2u; i++)
            msg[k++] = orig[i];
        msg[k++] = ']';
        msg[k] = 0;
        ce_con_puts(c, msg);
        return;
    }
    c->handled++;
    strcpy(msg, "confirmation_");
    k = strlen(msg);
    for (i = 0; orig[i] && k < sizeof(msg) - 14u; i++)
        msg[k++] = orig[i];
    msg[k++] = ':';
    msg[k] = 0;
    {
        char d[16];
        size_t n = 0;
        size_t v = len;
        do {
            d[n++] = (char)('0' + (int)(v % 10u));
            v /= 10u;
        } while (v != 0u);
        while (n > 0u)
            msg[k++] = d[--n];
        msg[k] = 0;
    }
    ce_con_puts(c, msg);
}
