/* ce_err.h - error handling: critical errors, configuration errors, the fault record kept
 * in backup RAM and its report on the next boot (universal C).
 *
 * Translated from rusEFI firmware/controllers/core/error_handling.{h,cpp},
 * firmware/hw_layer/backup_ram.h and the logging side of main_hardfault.c at 4185dc5.
 * Three kinds of error, as in rusEFI: a warning (recoverable, rate limited: the DTC
 * manager's job, not here), a configuration error (bad tune: the message shows in
 * TunerStudio, the engine may keep running) and a critical error (firmwareError: latched,
 * the outputs are shut down).
 *
 * The record that survives a reset is a ce_err_backup, which the platform places in
 * backup SRAM (STM32F4: 4 kB at 0x40024000, kept over resets and, with a battery on
 * VBAT, over power-off). Only the fault paths write it, with plain stores: no function
 * of this file allocates or formats in them except ce_err_critical, which rusEFI also
 * runs formatting in. At boot ce_err_init() copies it out, clears it and counts the boot;
 * ce_err_report() then prints what happened (the "report on next boot").
 */
#ifndef CE_ERR_H
#define CE_ERR_H

#include "port.h"

P_BEGIN_DECLS

#define CE_ERR_MSG_SIZE     120    /* CRITICAL_BUFFER_SIZE */
#define CE_ERR_STACK_DEPTH  96     /* ERROR_STACK_DEPTH */
#define CE_ERR_CTX_WORDS    8      /* r0 r1 r2 r3 r12 lr pc xpsr: the exception frame */

/* ErrorCookie: values chosen so that random memory is not taken for a real one */
#define CE_ERR_COOKIE_NONE       0x00000000ul
#define CE_ERR_COOKIE_FIRMWARE   0xcafebabeul
#define CE_ERR_COOKIE_HARDFAULT  0xdeadbeeful
#define CE_ERR_COOKIE_PANIC      0xdeadfa11ul    /* ChibiOS panic: an assert failure here */
#define CE_ERR_COOKIE_REBOOT     0xb007b007ul    /* a deliberate reboot, not a crash */

/* RebootReason */
#define CE_REBOOT_UNKNOWN   0u
#define CE_REBOOT_COMMAND   1u    /* TS / console / CAN reboot request */
#define CE_REBOOT_DFU       2u    /* jump to the DFU bootloader */
#define CE_REBOOT_OPENBLT   3u    /* jump to the OpenBLT bootloader */

#define CE_BOOT_COUNT_COOKIE 0xdeadbeeful

/* backupErrorState */
typedef struct ce_err_state {
    p_u32 cookie;
    p_u32 reboot_reason;           /* valid when cookie is CE_ERR_COOKIE_REBOOT */
    char msg[CE_ERR_MSG_SIZE];
    char file[CE_ERR_MSG_SIZE];
    p_s32 line;
    p_u32 ctx[CE_ERR_CTX_WORDS];   /* FaultCtx */
    p_u32 fault_type;              /* IPSR: 3 HardFault, 4 MemManage, 5 BusFault, 6 UsageFault */
    p_u32 fault_addr;
    p_u32 csfr;                    /* SCB->CFSR in full (rusEFI logs CFSR >> 8 for a HardFault) */
    p_u32 sp;
    p_u32 stack[CE_ERR_STACK_DEPTH];
} ce_err_state;

/* BackupSramData */
typedef struct ce_err_backup {
    p_u32 boot_count;
    p_u32 boot_count_cookie;
    ce_err_state err;
} ce_err_backup;

/* Reset_Cause_t of the reset flags */
#define CE_RESET_UNKNOWN      0
#define CE_RESET_IWDG         1
#define CE_RESET_WWDG         2
#define CE_RESET_SOFT         3
#define CE_RESET_NRST_PIN     4
#define CE_RESET_POR          5
#define CE_RESET_BOR          6
#define CE_RESET_ILLEGAL      7

/* readMCUResetCause on the STM32F4 RCC_CSR value (flags in bits 25..31) */
int ce_err_reset_cause(p_u32 csr);
const char *ce_err_reset_cause_name(int cause);          /* getMCUResetCause(cause) */
const char *ce_err_cookie_name(p_u32 cookie);            /* errorCookieToName */
const char *ce_err_reboot_reason_name(p_u32 reason);     /* rebootReasonToName */

/* ---- the writers: safe in a fault handler (stores only, no calls but the stack copy) ---- */
/* logHardFault: type, address, the stacked frame at sp (>= 8 words), CFSR. First writer
   wins: a record already there is kept. The cookie is set before sp is touched, so a bad sp
   loses the frame but not the report. Deviation: `words` is the number of words readable
   from sp (to the end of RAM); the frame and the stack copy never read beyond it (0: sp is
   only recorded). rusEFI always reads the full depth. */
void ce_err_log_hard_fault(ce_err_backup *b, p_u32 type, p_u32 addr, const volatile p_u32 *sp,
                           p_u32 sp_value, size_t words, p_u32 csfr);
/* chDbgPanic3: an assert/panic with its message, file and line */
void ce_err_log_panic(ce_err_backup *b, const char *msg, const char *file, int line,
                      const volatile p_u32 *sp, p_u32 sp_value, size_t words);
/* logDeliberateReboot: a reboot request; a crash record already stored is kept */
void ce_err_log_reboot(ce_err_backup *b, p_u32 reason);

/* ---- the error state in RAM ---- */
#define CE_ERR_PRODUCERS 4

struct ce_err;
/* a level-triggered configuration error producer: calls ce_err_config_error and returns
   P_TRUE while its condition holds */
typedef p_bool (*ce_err_producer)(void *ctx, struct ce_err *e);

typedef struct ce_err {
    p_bool has_critical;                       /* hasCriticalFirmwareErrorFlag */
    char critical_msg[CE_ERR_MSG_SIZE];        /* criticalErrorMessageBuffer */
    char version_suffix[32];                   /* " <version>@<id>" appended to critical messages */
    p_bool has_config_error;
    char config_msg[CE_ERR_MSG_SIZE];
    p_u32 config_seq;                          /* configErrorSeq */
    p_bool refresh_raised;
    p_u32 refresh_seq;
    ce_err_producer producers[CE_ERR_PRODUCERS];
    void *producer_ctx[CE_ERR_PRODUCERS];
    /* settings write failures, rusEFI flash_main.cpp */
    p_bool write_failing, write_keeps_failing;
    p_u32 write_fail_us;
    /* boot */
    ce_err_state last;                         /* lastBootError: what the previous run left */
    p_u32 boot_count;
    int reset_cause;
    p_bool watchdog_detected, watchdog_raised;
    ce_err_backup *backup;                     /* where the writers store, NULL = nowhere */
    void (*shutdown)(void *ctx);               /* criticalShutdown: fatal LED, outputs off */
    void *shutdown_ctx;
} ce_err;

void ce_err_clear(ce_err *e, ce_err_backup *backup);
/* errorHandlerInit: copy the previous record out of backup RAM and clear it there, count
   the boot (a first power-up, cookie missing, starts at 0), remember a watchdog reset.
   rethrow_hard_fault is the tune's rethrowHardFault: a hard fault of the last run then
   latches a critical error. */
void ce_err_init(ce_err *e, ce_err_backup *backup, int reset_cause, p_bool rethrow_hard_fault);
/* the rethrow alone, for a platform that calls ce_err_init before it has the tune (with
   rethrow_hard_fault 0) */
void ce_err_rethrow(ce_err *e);
/* errorHandlerIsStartFromError */
p_bool ce_err_start_from_error(const ce_err *e);
/* Deviation (cefi): true only if the last run was a crash: hard fault, panic, firmware error
   or a watchdog reset; a deliberate reboot (cookie REBOOT) is not. Drives the warning LED. */
p_bool ce_err_last_was_crash(const ce_err *e);
/* errorHandlerRaiseWatchdogResetError: after the hardware is up, before the SD card report */
void ce_err_raise_watchdog(ce_err *e);

/* firmwareError / criticalError: the first one wins; the message gets the version
   suffix appended when it fits; the record goes to backup RAM (`words` words of the stack from
   sp, as in ce_err_log_hard_fault; sp may be NULL); then the shutdown hook runs. Formatting with ce_snprintf conversions. */
void ce_err_critical(ce_err *e, const volatile p_u32 *sp, p_u32 sp_value, size_t words,
                     const char *fmt, ...);
/* configError / clearConfigErrorMessage / getConfigErrorMessage / hasConfigError */
void ce_err_config_error(ce_err *e, const char *fmt, ...);
void ce_err_config_clear(ce_err *e);
/* refreshConfigErrorState: evaluate the producers in order; the first active one wins and
   its message shows; with none active, a message this evaluation raised is cleared (one a
   direct ce_err_config_error call raised stays). */
void ce_err_refresh(ce_err *e);
p_bool ce_err_add_producer(ce_err *e, ce_err_producer p, void *ctx);

/* trackSettingsWriteResult / resetSettingsWriteFailure / checkSettingsWriteFailure */
void ce_err_track_write(ce_err *e, p_bool success, p_u32 now_us);
void ce_err_reset_write(ce_err *e);
p_bool ce_err_check_write(void *ctx, ce_err *e);       /* a producer */

/* ---- the report ---- */
typedef void (*ce_err_line_fn)(void *ctx, const char *line);
/* errorHandlerShowBootReasonAndErrors / the body of the report file: reset cause, power
   cycle count, last error with registers and the stack words */
void ce_err_report(const ce_err *e, ce_err_line_fn out, void *ctx);
/* errorHandlerWriteReportFile's decisions: is a report file wanted (a cookie, or a reset
   other than pin, BOR, POR or unknown) and how it is named: "00012_fail_HardFault.txt" */
p_bool ce_err_report_needed(const ce_err *e);
void ce_err_report_name(const ce_err *e, char *name, size_t size);

P_END_DECLS

#endif /* CE_ERR_H */
