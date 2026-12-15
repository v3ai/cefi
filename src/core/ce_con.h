/* ce_con.h - the text console: command registry and the standard commands (universal C).
 *
 * Translated from rusEFI firmware/util/cli_registry.{h,cpp}, console/eficonsole.cpp and
 * controllers/settings.cpp at 4185dc5. A line is "command arg arg ..."; arguments are
 * split at blanks, a "quoted argument" keeps its blanks and its quotes. A command has a
 * fixed parameter type and count (rusEFI action_type_e). After a line is handled the
 * console prints "confirmation_<line>:<length>", which rusEFI's console waits for.
 *
 * Output goes to a sink function (a line at a time) and/or the text log (ce_logc), so the
 * same code serves TunerStudio's text channel (the 'G' and 'E' commands) and the tests.
 *
 * Standard commands (ce_con_add_standard): help, test, echo, hello, set, get, showconfig,
 * writeconfig, reset, bootloader, set_table, soft_fault, hard_fault. `set NAME VALUE`
 * and `get NAME` work on the named fields of the running tune given to ce_con_set_tune
 * (rusEFI: setConfigValueByName / getConfigValueByName), in engineering units, through
 * ce_tune_set: a field that needs the engine stopped is held until it is.
 */
#ifndef CE_CON_H
#define CE_CON_H

#include "ce_tune.h"
#include "ce_logc.h"

P_BEGIN_DECLS

#ifndef CE_CON_MAX_ACTIONS
#define CE_CON_MAX_ACTIONS  128      /* CONSOLE_MAX_ACTIONS is 256 in rusEFI; build.sh sets 48 for the F4 */
#endif
#define CE_CON_MAX_LINE     100      /* MAX_CMD_LINE_LENGTH */
#define CE_CON_MAX_ARGS     10

/* rusEFI action_type_e */
typedef enum {
    CE_CON_NONE,
    CE_CON_ONE,                 /* ONE_PARAMETER: an integer */
    CE_CON_FLOAT_NAN,           /* FLOAT_PARAMETER_NAN_ALLOWED */
    CE_CON_FLOAT,
    CE_CON_S,
    CE_CON_SS,
    CE_CON_SSS,
    CE_CON_SSSSS,
    CE_CON_II,                  /* TWO_INTS_PARAMETER */
    CE_CON_FF,
    CE_CON_FFF,
    CE_CON_FFFF,
    CE_CON_IF
} ce_con_type;

struct ce_con;
typedef void (*ce_con_f0)(struct ce_con *);
typedef void (*ce_con_fi)(struct ce_con *, p_s32);
typedef void (*ce_con_fii)(struct ce_con *, p_s32, p_s32);
typedef void (*ce_con_fif)(struct ce_con *, p_s32, float);
typedef void (*ce_con_f1)(struct ce_con *, float);
typedef void (*ce_con_f2)(struct ce_con *, float, float);
typedef void (*ce_con_f3)(struct ce_con *, float, float, float);
typedef void (*ce_con_f4)(struct ce_con *, float, float, float, float);
typedef void (*ce_con_fs)(struct ce_con *, const char *);
typedef void (*ce_con_fss)(struct ce_con *, const char *, const char *);
typedef void (*ce_con_fsss)(struct ce_con *, const char *, const char *, const char *);
typedef void (*ce_con_fsssss)(struct ce_con *, const char *, const char *, const char *,
                              const char *, const char *);

typedef struct ce_con_action {
    const char *token;
    ce_con_type type;
    union {
        ce_con_f0 f0;
        ce_con_fi fi;
        ce_con_fii fii;
        ce_con_fif fif;
        ce_con_f1 f1;
        ce_con_f2 f2;
        ce_con_f3 f3;
        ce_con_f4 f4;
        ce_con_fs fs;
        ce_con_fss fss;
        ce_con_fsss fsss;
        ce_con_fsssss fsssss;
    } cb;
} ce_con_action;

/* what the platform does for the console; every entry may be NULL */
typedef struct ce_con_hooks {
    void *ctx;
    void (*reset)(void *ctx);                       /* reset */
    void (*bootloader)(void *ctx);                  /* bootloader: reboot into DFU */
    int  (*burn)(void *ctx);                        /* writeconfig: 0 ok */
    void (*hard_fault)(void *ctx);                  /* hard_fault: provoke a fault */
    void (*soft_fault)(void *ctx);                  /* soft_fault: raise a critical error */
} ce_con_hooks;

typedef struct ce_con {
    ce_con_action actions[CE_CON_MAX_ACTIONS];
    int nactions;
    int add_errors;              /* rusEFI: firmwareError for case/duplicate/overflow */
    ce_con_hooks hooks;
    ce_tune *tune;               /* what set and get work on, NULL: nothing */
    p_u32 ms;                    /* the clock for ce_tune_set: the caller sets it before ce_con_line */
    int show_at;                 /* showconfig: the next field to print, -1 when idle */
    ce_logc *log;                 /* NULL: no log output */
    void (*sink)(void *ctx, const char *line);
    void *sink_ctx;
    void *user;                  /* for callbacks of the application */
    p_bool nan_arg;              /* set during a CE_CON_FLOAT_NAN callback: the argument was NaN */
    char banner[64];             /* "cefi 0.3.1": the first line of hello */
    char buf[CE_CON_MAX_LINE + 1];
} ce_con;

void ce_con_init(ce_con *c, ce_logc *log, void (*sink)(void *ctx, const char *line),
                 void *sink_ctx);
void ce_con_set_hooks(ce_con *c, const ce_con_hooks *h);
/* the tune whose fields (ce_cfg_fields, every page) set, get, set_table and showconfig use */
void ce_con_set_tune(ce_con *c, ce_tune *t);

/* one function per action type (rusEFI addConsoleAction, ...I, II, IF, F, NANF, FF, ...);
   they return P_FALSE and count in add_errors for an upper case token, a duplicate or a
   full registry */
p_bool ce_con_add(ce_con *c, const char *token, ce_con_f0 f);
p_bool ce_con_add_i(ce_con *c, const char *token, ce_con_fi f);
p_bool ce_con_add_ii(ce_con *c, const char *token, ce_con_fii f);
p_bool ce_con_add_if(ce_con *c, const char *token, ce_con_fif f);
p_bool ce_con_add_f(ce_con *c, const char *token, ce_con_f1 f);
p_bool ce_con_add_nanf(ce_con *c, const char *token, ce_con_f1 f);
p_bool ce_con_add_ff(ce_con *c, const char *token, ce_con_f2 f);
p_bool ce_con_add_fff(ce_con *c, const char *token, ce_con_f3 f);
p_bool ce_con_add_ffff(ce_con *c, const char *token, ce_con_f4 f);
p_bool ce_con_add_s(ce_con *c, const char *token, ce_con_fs f);
p_bool ce_con_add_ss(ce_con *c, const char *token, ce_con_fss f);
p_bool ce_con_add_sss(ce_con *c, const char *token, ce_con_fsss f);
p_bool ce_con_add_sssss(ce_con *c, const char *token, ce_con_fsssss f);
void ce_con_reset(ce_con *c);                        /* resetConsoleActions */
void ce_con_add_standard(ce_con *c);

/* rusEFI: findEndOfToken, tokenLength, unquote */
int   ce_con_find_end_of_token(const char *line);
int   ce_con_token_length(const char *msgp);
char *ce_con_unquote(char *line);
int   ce_con_param_count(ce_con_type t);             /* -1 for an unknown type */

/* print one line (to the sink and the log) */
void ce_con_printf(ce_con *c, const char *fmt, ...);
/* rusEFI handleConsoleLine; returns 0 when the command ran, -1 otherwise */
int  ce_con_line(ce_con *c, const char *line);
/* the rest of a long listing (showconfig): prints while the log has room; call it before the
   log is read. Does nothing when there is none. */
void ce_con_poll(ce_con *c);
/* rusEFI helpCommand */
void ce_con_help(ce_con *c);

/* set/get by field name (any case, as rusEFI's hash): "name" for a scalar, "name[i]" for an
   element of an array. set clamps to the field's limits and returns ce_tune_set's
   CE_TUNE_APPLIED, CE_TUNE_HELD (a restart field: applied when the engine stops) or
   CE_TUNE_REFUSED (no such field). get gives the live value. */
p_bool ce_con_get_value(ce_con *c, const char *name, float *out);
int ce_con_set_value(ce_con *c, const char *name, float value);

P_END_DECLS

#endif /* CE_CON_H */
