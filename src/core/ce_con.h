/* ce_con.h - the text console channel: a command table, a line interpreter and an output
 * queue that TunerStudio reads with its 'G' command and feeds with 'E' (universal C).
 * Translated from rusEFI firmware/util/cli_registry.cpp (setargs, handleConsoleLine, the
 * "help" command), util/loggingcentral.cpp (the queue of output lines, reduced to one
 * byte ring) and console/eficonsole.cpp ("hello", "echo", "test") at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Deviations: commands are a table the platform hands over (rusEFI registers them with
 * addConsoleAction at run time); handlers get the tokens as strings and parse their own
 * numbers (ce_con_atoi); when the ring is full new lines are dropped and counted, as
 * rusEFI does when it has no free line buffer.
 */
#ifndef CE_CON_H
#define CE_CON_H

#include "ce_math.h"

P_BEGIN_DECLS

#define CE_CON_OUT       2048   /* bytes of queued output (rusEFI: 64 lines of 128) */
#define CE_CON_LINE      128    /* longest line printed */
#define CE_CON_MAXARGS   10
#define CE_CON_MAXLINE   200    /* MAX_CMD_LINE_LENGTH */

struct ce_con;

/* argv[0] is the command, argc the token count including it */
typedef int (*ce_con_fn)(struct ce_con *c, int argc, char **argv);

typedef struct ce_con_cmd {
    const char *name;
    int nparams;            /* parameters the command takes (argc - 1 must equal it) */
    ce_con_fn fn;           /* returns 0 for success, negative for "failed to handle" */
} ce_con_cmd;

typedef struct ce_con {
    unsigned char out[CE_CON_OUT];
    size_t head, n;
    p_u32 dropped, handled, failed;
    const ce_con_cmd *cmds;
    size_t ncmds;
    void *ctx;
} ce_con;

void   ce_con_init(ce_con *c, const ce_con_cmd *cmds, size_t n, void *ctx);
/* one line of output, CRLF added; dropped (and counted) if it does not fit whole */
void   ce_con_puts(ce_con *c, const char *line);
/* "label value" / "label value unit" lines */
void   ce_con_put_int(ce_con *c, const char *label, long v);
/* take up to max bytes of queued output (TS 'G'); returns the count */
size_t ce_con_read(ce_con *c, unsigned char *buf, size_t max);
/* run one command line, which is modified (tokens are cut out of it): handleConsoleLine */
void   ce_con_exec(ce_con *c, char *line);
/* parse a decimal integer (optional sign); *ok = 0 if there is anything else */
long   ce_con_atoi(const char *s, int *ok);
/* the built-in commands: "help", "hello", "test", "echo" (added in ce_con_exec) */

P_END_DECLS

#endif /* CE_CON_H */
