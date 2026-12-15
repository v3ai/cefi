/* fault.c - the fault record (platform code). The logic is src/core/ce_err.c,
 * translated from rusEFI firmware/controllers/core/error_handling.cpp and
 * firmware/hw_layer/main_hardfault.c at 4185dc5, (C) rusEFI contributors, GPL v3: the handlers
 * stamp the record, every output goes off, the MCU resets; the next boot (hw_fault_init)
 * copies the record out, clears it and counts the boot, and ce_err_report() prints it.
 *
 * The AT32F435's copy of src/plat/stm32f4/fault.c. The AT32 has no backup SRAM: rusEFI's AT32 boards
 * build with EFI_BACKUP_SRAM FALSE and keep no record at all (config/boards/at_start_f435/board.mk,
 * m74_9/board.mk). cefi keeps it in SRAM that the start-up code does not clear (.noinit), so it lasts
 * over a reset, not over power-off; at power-on its cookies are random, which ce_err_init treats as
 * no record (as rusEFI's errorHandlerInit does for a first start). The reset cause is CRM_CTRLSTS,
 * decoded as rusEFI's at32_reset_cause.h (ce_at32_reset_cause). The vectors of HardFault, MemManage,
 * BusFault and UsageFault in startup.c point here. */
#include "at32f435.h"
#include "hw.h"
#include "ce_err.h"
#include "ce_at32.h"

#define RCC_CSR_RMVF   (1u << 24)           /* CRM_CTRLSTS RSTFC: clear the reset flags */
#define MPU_CTRL       REG(0xE000ED94u)
#define SCB_CFSR       REG(0xE000ED28u)
#define SCB_MMFAR      REG(0xE000ED34u)
#define SCB_BFAR       REG(0xE000ED38u)

static ce_err g_err;
static ce_err_backup bkp __attribute__((section(".noinit")));   /* kept over a reset (not cleared at start-up) */
static ce_err_backup *backup(void)
{
    return &bkp;
}

static void shutdown_outputs(void *ctx)
{
    (void)ctx;
    hw_outputs_safe();                      /* criticalShutdown: drivers off, outputs low */
}

/* the reset flags, then clear them so the next reset reads its own (rusEFI readMCUResetCause); behind the
   bootloader too, which leaves them set when it starts the application (docs/BOOTLOADER.md, step 6) */
static uint32_t take_reset_flags(void)
{
    uint32_t csr = RCC_CSR;
    RCC_CSR |= RCC_CSR_RMVF;
    return csr;
}

/* rusEFI's AT32 reset causes (at32_reset_cause.h, ce_at32_reset_cause) as ce_err's */
static int reset_cause(uint32_t csr)
{
    switch (ce_at32_reset_cause((p_u32)csr)) {
    case CE_AT32_RST_POR:
        return CE_RESET_POR;
    case CE_AT32_RST_SOFT:
        return CE_RESET_SOFT;
    case CE_AT32_RST_IWDG:
        return CE_RESET_IWDG;
    case CE_AT32_RST_WWDG:
        return CE_RESET_WWDG;
    case CE_AT32_RST_ILLEGAL:
        return CE_RESET_ILLEGAL;
    case CE_AT32_RST_NRST:
        return CE_RESET_NRST_PIN;
    default:
        return CE_RESET_UNKNOWN;
    }
}

const ce_err *hw_fault_init(void)
{
    uint32_t csr = take_reset_flags();

    ce_err_clear(&g_err, backup());
    g_err.shutdown = shutdown_outputs;
    ce_err_init(&g_err, backup(), reset_cause(csr), P_FALSE);   /* rethrowHardFault: main(), the tune is not loaded yet */
    return &g_err;
}

ce_err *hw_fault_state(void)
{
    return &g_err;
}

/* logDeliberateReboot: call just before a commanded reset or the jump to a bootloader */
void hw_fault_note_reboot(uint32_t reason)
{
    ce_err_log_reboot(backup(), (p_u32)reason);
}

extern uint32_t _estack;

/* the words that can be read from s: to the end of the SRAM, where the one stack (MSP) sits */
static size_t stack_words(uint32_t s)
{
    uint32_t top = (uint32_t)(uintptr_t)&_estack;

    return (s & 3u) == 0u && s >= 0x20000000u && s < top ? (size_t)((top - s) / 4u) : 0u;
}

void hw_fault_critical(const char *msg)
{
    uint32_t sp;

    __asm__ volatile ("mov %0, sp" : "=r" (sp));
    ce_err_critical(&g_err, (const volatile p_u32 *)(uintptr_t)sp, (p_u32)sp, stack_words(sp), "%s", msg);
}

/* The common part, on the stacked frame. Deviation from rusEFI's evidence-first order:
   interrupts off and the outputs safe come first (they only write GPIO registers from
   constant tables, so they cannot fault), because the stack is read next and cefi's stack
   (MSP, no RTOS) sits at the end of SRAM: a copy past _estack is a bus fault inside the
   handler = lockup, with coils and injectors left as they were. Only the words below
   _estack are read. The MPU (hw_mpu_guard's region in the stack margin) is off in a HardFault
   (HFNMIENA is 0) and switched off here for the others, as rusEFI's mpuDisable(). A stack overflow
   into the guard still locks up before this code (the comment there): the watchdog ends it and no
   record is written. CFSR is stored in full (rusEFI logs CFSR >> 8 for a HardFault). */
void hw_fault_c(uint32_t *sp)
{
    uint32_t ipsr, addr, s = (uint32_t)(uintptr_t)sp;

    irq_disable();
    MPU_CTRL = 0;
    hw_outputs_safe();
    __asm__ volatile ("mrs %0, ipsr" : "=r" (ipsr));
    ipsr &= 0x1FFu;
    addr = ipsr == 4u ? SCB_MMFAR : (ipsr == 5u || ipsr == 3u ? SCB_BFAR : 0u);
    ce_err_log_hard_fault(backup(), ipsr, addr, (const volatile p_u32 *)(void *)sp,
                          (p_u32)s, stack_words(s), SCB_CFSR);
    SCB_AIRCR = 0x05FA0004u;                /* SYSRESETREQ */
    for (;;)
        ;
}

/* pick the stack the fault came from (EXC_RETURN bit 2: PSP or MSP) and hand it over */
#define FAULT_TRAMPOLINE(name)                                                   \
    void name(void) __attribute__((naked));                                      \
    void name(void)                                                              \
    {                                                                            \
        __asm__ volatile ("tst lr, #4\n\t"                                       \
                          "ite eq\n\t"                                           \
                          "mrseq r0, msp\n\t"                                    \
                          "mrsne r0, psp\n\t"                                    \
                          "b hw_fault_c\n\t");                                   \
    }

FAULT_TRAMPOLINE(HardFault_Handler)
FAULT_TRAMPOLINE(MemManage_Handler)
FAULT_TRAMPOLINE(BusFault_Handler)
FAULT_TRAMPOLINE(UsageFault_Handler)
