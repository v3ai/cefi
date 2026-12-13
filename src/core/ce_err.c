/* ce_err.c - error handling: critical errors, configuration errors, the fault record kept
 * in backup RAM and its report on the next boot (universal C).
 * Translated from rusEFI firmware/controllers/core/error_handling.cpp and
 * error_handling.h, firmware/hw_layer/backup_ram.h, firmware/hw_layer/ports/stm32/
 * stm32_reset_cause.cpp and the settings write tracking of firmware/controllers/
 * flash_main.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: no ChibiOS (port_extctx is 8 words), the shutdown is a hook, time is a
 * parameter, the hard fault writer takes the stack address as a number next to the
 * pointer (a pointer is not an integer in C), the stack words are printed at sp + 4 * i
 * (rusEFI prints sp - 4 * i, labelling words above sp with addresses below it), the
 * warning/DTC part (warning(), warningTsReport(), the SD report file I/O, OpenBLT counters,
 * the console commands) is left to the modules that own it. */
#include <stdarg.h>
#include "ce_err.h"
#include "ce_str.h"
#include "ce_math.h"

/* ---- names ---- */
int ce_err_reset_cause(p_u32 csr)
{
    /* the order of readMCUResetCause */
    if (csr & (1ul << 25))
        return CE_RESET_BOR;
    if (csr & (1ul << 27))
        return CE_RESET_POR;
    if (csr & (1ul << 28))
        return CE_RESET_SOFT;
    if (csr & (1ul << 29))
        return CE_RESET_IWDG;
    if (csr & (1ul << 30))
        return CE_RESET_WWDG;
    if (csr & (1ul << 31))
        return CE_RESET_ILLEGAL;
    if (csr & (1ul << 26))
        return CE_RESET_NRST_PIN;
    return CE_RESET_UNKNOWN;
}

const char *ce_err_reset_cause_name(int cause)
{
    switch (cause) {
    case CE_RESET_IWDG:
        return "Independent hardware watchdog";
    case CE_RESET_WWDG:
        return "Window watchdog";
    case CE_RESET_SOFT:
        return "NVIC_SystemReset or by debugger";
    case CE_RESET_NRST_PIN:
        return "Reset from NRST pin";
    case CE_RESET_POR:
        return "Power on/power-down reset";
    case CE_RESET_ILLEGAL:
        return "Reset after illegal Stop, Standby or Shutdown mode entry";
    case CE_RESET_BOR:
        return "BOR reset";
    default:
        return "Unknown";
    }
}

const char *ce_err_cookie_name(p_u32 cookie)
{
    switch (cookie) {
    case CE_ERR_COOKIE_NONE:
        return "No error";
    case CE_ERR_COOKIE_FIRMWARE:
        return "firmware";
    case CE_ERR_COOKIE_HARDFAULT:
        return "HardFault";
    case CE_ERR_COOKIE_PANIC:
        return "ChibiOS panic";
    case CE_ERR_COOKIE_REBOOT:
        return "Deliberate reboot";
    }
    return "Unknown";
}

const char *ce_err_reboot_reason_name(p_u32 reason)
{
    switch (reason) {
    case CE_REBOOT_UNKNOWN:
        return "unspecified";
    case CE_REBOOT_COMMAND:
        return "command (TS/console/CAN)";
    case CE_REBOOT_DFU:
        return "jump to DFU bootloader";
    case CE_REBOOT_OPENBLT:
        return "jump to OpenBLT bootloader";
    }
    return "unknown";
}

/* ---- writers (fault context) ---- */
/* strlncpy: copy at most size - 1 characters, always terminate */
static void copy_str(char *dst, const char *src, size_t size)
{
    size_t i = 0;
    if (size == 0)
        return;
    if (src != NULL)
        while (i < size - 1 && src[i] != '\0') {
            dst[i] = src[i];
            i++;
        }
    dst[i] = '\0';
}

/* errorHandlerSaveStack: volatile reads, so the compiler does not turn them into a memcpy */
/* Deviation: `words` limits the copy to what is readable at sp (rusEFI copies the full
   depth: on ChibiOS thread stacks lie in the middle of RAM, here the stack is at the end
   of SRAM and a copy past it is a bus fault). */
static void save_stack(ce_err_state *s, const volatile p_u32 *sp, p_u32 sp_value, size_t words)
{
    size_t i;
    s->sp = sp_value;
    if (sp == NULL)
        return;
    if (words > CE_ERR_STACK_DEPTH)
        words = CE_ERR_STACK_DEPTH;
    for (i = 0; i < words; i++)
        s->stack[i] = sp[i];
}

void ce_err_log_hard_fault(ce_err_backup *b, p_u32 type, p_u32 addr, const volatile p_u32 *sp,
                           p_u32 sp_value, size_t words, p_u32 csfr)
{
    ce_err_state *s;
    size_t i;
    if (b == NULL)
        return;
    s = &b->err;
    if (s->cookie != CE_ERR_COOKIE_NONE)
        return;
    /* everything that needs no access through sp first, and the cookie before the first
       dereference of sp: a corrupted sp faults again right here and the watchdog resets;
       what was written is then still reported */
    s->fault_type = type;
    s->fault_addr = addr;
    s->csfr = csfr;
    s->sp = sp_value;
    for (i = 0; i < CE_ERR_CTX_WORDS; i++)
        s->ctx[i] = 0;
    s->cookie = CE_ERR_COOKIE_HARDFAULT;
    if (sp == NULL)
        return;
    /* deviation: only words that lie inside RAM are read (see save_stack) */
    for (i = 0; i < CE_ERR_CTX_WORDS && i < words; i++)   /* the exception frame: r0-r3, r12, lr, pc, xpsr */
        s->ctx[i] = sp[i];
    save_stack(s, sp, sp_value, words);             /* last: it can be corrupted */
}

void ce_err_log_panic(ce_err_backup *b, const char *msg, const char *file, int line,
                      const volatile p_u32 *sp, p_u32 sp_value, size_t words)
{
    ce_err_state *s;
    if (b == NULL)
        return;
    s = &b->err;
    if (s->cookie != CE_ERR_COOKIE_NONE)
        return;
    copy_str(s->file, file, sizeof(s->file));
    s->line = (p_s32)line;
    copy_str(s->msg, msg, sizeof(s->msg));
    s->cookie = CE_ERR_COOKIE_PANIC;
    save_stack(s, sp, sp_value, words);
}

void ce_err_log_reboot(ce_err_backup *b, p_u32 reason)
{
    if (b == NULL)
        return;
    /* first writer wins: never hide a crash behind a reboot request */
    if (b->err.cookie == CE_ERR_COOKIE_NONE) {
        b->err.reboot_reason = reason;
        b->err.cookie = CE_ERR_COOKIE_REBOOT;       /* last, so a reader sees a consistent reason */
    }
}

/* ---- the state in RAM ---- */
static void zero_state(ce_err_state *s)
{
    size_t i;
    s->cookie = CE_ERR_COOKIE_NONE;
    s->reboot_reason = 0;
    s->msg[0] = '\0';
    s->file[0] = '\0';
    s->line = 0;
    for (i = 0; i < CE_ERR_CTX_WORDS; i++)
        s->ctx[i] = 0;
    s->fault_type = s->fault_addr = s->csfr = s->sp = 0;
    for (i = 0; i < CE_ERR_STACK_DEPTH; i++)
        s->stack[i] = 0;
}

void ce_err_clear(ce_err *e, ce_err_backup *backup)
{
    size_t i;
    e->has_critical = P_FALSE;
    e->critical_msg[0] = '\0';
    e->version_suffix[0] = '\0';
    e->has_config_error = P_FALSE;
    e->config_msg[0] = '\0';
    e->config_seq = 0;
    e->refresh_raised = P_FALSE;
    e->refresh_seq = 0;
    for (i = 0; i < CE_ERR_PRODUCERS; i++) {
        e->producers[i] = NULL;
        e->producer_ctx[i] = NULL;
    }
    e->write_failing = e->write_keeps_failing = P_FALSE;
    e->write_fail_us = 0;
    zero_state(&e->last);
    e->boot_count = 0;
    e->reset_cause = CE_RESET_UNKNOWN;
    e->watchdog_detected = e->watchdog_raised = P_FALSE;
    e->backup = backup;
    e->shutdown = NULL;
    e->shutdown_ctx = NULL;
}

static p_bool known_cookie(p_u32 c)
{
    return (c == CE_ERR_COOKIE_FIRMWARE || c == CE_ERR_COOKIE_HARDFAULT ||
            c == CE_ERR_COOKIE_PANIC || c == CE_ERR_COOKIE_REBOOT) ? P_TRUE : P_FALSE;
}

void ce_err_rethrow(ce_err *e)
{
    if (e->last.cookie == CE_ERR_COOKIE_HARDFAULT)
        ce_err_critical(e, NULL, 0, 0, "Last boot had hard fault type: %lx addr: %lx CSFR: %lx",
                        (unsigned long)e->last.fault_type, (unsigned long)e->last.fault_addr,
                        (unsigned long)e->last.csfr);
}

void ce_err_init(ce_err *e, ce_err_backup *backup, int reset_cause, p_bool rethrow_hard_fault)
{
    e->backup = backup;
    e->reset_cause = reset_cause;
    if (backup != NULL) {
        /* copy the state out of backup RAM and clear it there, so the next boot does not
           report it again and nobody else has to clear it */
        e->last = backup->err;
        /* battery-backed SRAM can be damaged: the strings are printed with %s */
        e->last.msg[CE_ERR_MSG_SIZE - 1] = '\0';
        e->last.file[CE_ERR_MSG_SIZE - 1] = '\0';
        zero_state(&backup->err);
        /* the cookie is random memory on the first power-up: not a report */
        if (!known_cookie(e->last.cookie))
            e->last.cookie = CE_ERR_COOKIE_NONE;
        if (backup->boot_count_cookie != CE_BOOT_COUNT_COOKIE) {
            backup->boot_count_cookie = CE_BOOT_COUNT_COOKIE;
            backup->boot_count = 0;
        }
        e->boot_count = backup->boot_count;
        backup->boot_count++;

        if (rethrow_hard_fault)
            ce_err_rethrow(e);
    }
    /* a watchdog reset is remembered; the critical error is raised later, once the hardware
       is up, so that the SD card report can still be written (rusEFI issue 10174) */
    e->watchdog_detected = (reset_cause == CE_RESET_IWDG || reset_cause == CE_RESET_WWDG)
        ? P_TRUE : P_FALSE;
}

p_bool ce_err_start_from_error(const ce_err *e)
{
    return e->last.cookie != CE_ERR_COOKIE_NONE ? P_TRUE : P_FALSE;
}

p_bool ce_err_last_was_crash(const ce_err *e)
{
    if (e->last.cookie == CE_ERR_COOKIE_HARDFAULT || e->last.cookie == CE_ERR_COOKIE_PANIC
        || e->last.cookie == CE_ERR_COOKIE_FIRMWARE || e->watchdog_detected)
        return P_TRUE;
    return P_FALSE;
}

void ce_err_raise_watchdog(ce_err *e)
{
    if (!e->watchdog_detected)
        return;
    if (e->has_critical)
        return;                     /* another critical error was latched first: that one wins */
    ce_err_critical(e, NULL, 0, 0, "Watchdog Reset detected! Check SD card for report file.");
    e->watchdog_raised = P_TRUE;
}

void ce_err_critical(ce_err *e, const volatile p_u32 *sp, p_u32 sp_value, size_t words,
                     const char *fmt, ...)
{
    va_list ap;
    size_t len;
    if (e->has_critical)
        return;
    e->has_critical = P_TRUE;

    va_start(ap, fmt);
    (void)ce_vsnprintf(e->critical_msg, sizeof(e->critical_msg), fmt, ap);
    va_end(ap);

    len = ce_strnlen(e->critical_msg, sizeof(e->critical_msg));
    if (len + ce_strnlen(e->version_suffix, sizeof(e->version_suffix)) < sizeof(e->critical_msg))
        copy_str(e->critical_msg + len, e->version_suffix, sizeof(e->critical_msg) - len);

    /* evidence first: the stack is copied last, then the shutdown, which can itself fault */
    if (e->backup != NULL && e->backup->err.cookie == CE_ERR_COOKIE_NONE) {
        copy_str(e->backup->err.msg, e->critical_msg, sizeof(e->backup->err.msg));
        e->backup->err.cookie = CE_ERR_COOKIE_FIRMWARE;
        save_stack(&e->backup->err, sp, sp_value, words);
    }
    if (e->shutdown != NULL)
        e->shutdown(e->shutdown_ctx);
}

void ce_err_config_error(ce_err *e, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    (void)ce_vsnprintf(e->config_msg, sizeof(e->config_msg), fmt, ap);
    va_end(ap);
    e->has_config_error = P_TRUE;
    e->config_seq++;
}

void ce_err_config_clear(ce_err *e)
{
    e->has_config_error = P_FALSE;
}

p_bool ce_err_add_producer(ce_err *e, ce_err_producer p, void *ctx)
{
    size_t i;
    for (i = 0; i < CE_ERR_PRODUCERS; i++) {
        if (e->producers[i] == NULL) {
            e->producers[i] = p;
            e->producer_ctx[i] = ctx;
            return P_TRUE;
        }
    }
    return P_FALSE;
}

void ce_err_refresh(ce_err *e)
{
    p_bool active = P_FALSE;
    size_t i;
    for (i = 0; i < CE_ERR_PRODUCERS && !active; i++)
        if (e->producers[i] != NULL)
            active = e->producers[i](e->producer_ctx[i], e);
    if (active) {
        /* the producer has just called ce_err_config_error with its message */
        e->refresh_raised = P_TRUE;
        e->refresh_seq = e->config_seq;
        return;
    }
    if (e->refresh_raised) {
        e->refresh_raised = P_FALSE;
        /* a seq mismatch: a direct caller raised after our condition fired, theirs stays */
        if (e->refresh_seq == e->config_seq)
            ce_err_config_clear(e);
    }
}

/* ---- settings write failures ---- */
#define SETTINGS_WRITE_FAIL_ALERT_US 10000000u      /* 10 s */

void ce_err_reset_write(ce_err *e)
{
    e->write_failing = P_FALSE;
    e->write_keeps_failing = P_FALSE;
}

void ce_err_track_write(ce_err *e, p_bool success, p_u32 now_us)
{
    if (success) {
        ce_err_reset_write(e);
    } else if (!e->write_failing) {
        e->write_failing = P_TRUE;
        e->write_fail_us = now_us;
    } else if (ce_time_since(now_us, e->write_fail_us) > SETTINGS_WRITE_FAIL_ALERT_US) {
        e->write_keeps_failing = P_TRUE;
    }
}

p_bool ce_err_check_write(void *ctx, ce_err *e)
{
    (void)ctx;
    if (e->write_keeps_failing) {
        ce_err_config_error(e, "Settings write keeps failing - your changes are NOT saved to flash");
        return P_TRUE;
    }
    return P_FALSE;
}

/* ---- the report ---- */
static void say(ce_err_line_fn out, void *ctx, const char *fmt, ...)
{
    char line[CE_ERR_MSG_SIZE + 32];
    va_list ap;
    va_start(ap, fmt);
    (void)ce_vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    out(ctx, line);
}

void ce_err_report(const ce_err *e, ce_err_line_fn out, void *ctx)
{
    const ce_err_state *s = &e->last;
    size_t i;

    say(out, ctx, "Reset Cause: %s", ce_err_reset_cause_name(e->reset_cause));
    say(out, ctx, "Power cycle count: %lu", (unsigned long)e->boot_count);
    if (s->cookie == CE_ERR_COOKIE_NONE)
        return;
    say(out, ctx, "Last error type %s", ce_err_cookie_name(s->cookie));
    switch (s->cookie) {
    case CE_ERR_COOKIE_FIRMWARE:
        say(out, ctx, "%s", s->msg);
        break;
    case CE_ERR_COOKIE_HARDFAULT:
        say(out, ctx, "type: 0x%08lx addr: 0x%08lx CSFR: 0x%08lx", (unsigned long)s->fault_type,
            (unsigned long)s->fault_addr, (unsigned long)s->csfr);
        say(out, ctx, "r0  0x%08lx", (unsigned long)s->ctx[0]);
        say(out, ctx, "r1  0x%08lx", (unsigned long)s->ctx[1]);
        say(out, ctx, "r2  0x%08lx", (unsigned long)s->ctx[2]);
        say(out, ctx, "r3  0x%08lx", (unsigned long)s->ctx[3]);
        say(out, ctx, "r12 0x%08lx", (unsigned long)s->ctx[4]);
        say(out, ctx, "lr (thread)  0x%08lx", (unsigned long)s->ctx[5]);
        say(out, ctx, "pc  0x%08lx", (unsigned long)s->ctx[6]);
        say(out, ctx, "xpsr  0x%08lx", (unsigned long)s->ctx[7]);
        break;
    case CE_ERR_COOKIE_PANIC:
        say(out, ctx, "msg %s", s->msg);
        say(out, ctx, "file %s", s->file);
        say(out, ctx, "line %ld", (long)s->line);
        break;
    case CE_ERR_COOKIE_REBOOT:
        say(out, ctx, "Deliberate reboot: %s", ce_err_reboot_reason_name(s->reboot_reason));
        break;
    default:
        break;
    }
    say(out, ctx, "SP 0x%08lx", (unsigned long)s->sp);
    for (i = 0; i < CE_ERR_STACK_DEPTH; i++)
        if (s->stack[i] != 0)
            say(out, ctx, " 0x%08lx: 0x%08lx", (unsigned long)(s->sp + 4u * (p_u32)i),
                (unsigned long)s->stack[i]);
}

p_bool ce_err_report_needed(const ce_err *e)
{
    int c = e->reset_cause;
    if (e->last.cookie != CE_ERR_COOKIE_NONE)
        return P_TRUE;
    /* TODO in rusEFI: should Unknown be reported too? */
    if (c != CE_RESET_NRST_PIN && c != CE_RESET_BOR && c != CE_RESET_POR && c != CE_RESET_UNKNOWN)
        return P_TRUE;
    return P_FALSE;
}

static const char *report_kind(const ce_err *e)
{
    switch (e->last.cookie) {
    case CE_ERR_COOKIE_NONE:
        if (e->reset_cause == CE_RESET_IWDG || e->reset_cause == CE_RESET_WWDG)
            return "Watchdog";          /* the CPU died without running any of our fault paths */
        return "none";
    case CE_ERR_COOKIE_FIRMWARE:
        return "FWerror";
    case CE_ERR_COOKIE_HARDFAULT:
        return "HardFault";
    case CE_ERR_COOKIE_PANIC:
        return "OSpanic";
    case CE_ERR_COOKIE_REBOOT:
        return "Reboot";
    }
    return "unknown";
}

void ce_err_report_name(const ce_err *e, char *name, size_t size)
{
    (void)ce_snprintf(name, size, "%05lu_fail_%s.txt", (unsigned long)e->boot_count,
                      report_kind(e));
}
