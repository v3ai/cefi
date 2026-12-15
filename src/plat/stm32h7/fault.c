/* fault.c - the fault record in backup SRAM (platform code). The logic is src/core/ce_err.c,
 * translated from rusEFI firmware/controllers/core/error_handling.cpp and
 * firmware/hw_layer/main_hardfault.c at 4185dc5, (C) rusEFI contributors, GPL v3: the handlers
 * stamp the record, every output goes off, the MCU resets; the next boot (hw_fault_init)
 * copies the record out, clears it and counts the boot, and ce_err_report() prints it.
 *
 * The STM32H7's copy of src/plat/stm32f4/fault.c (RM0433): the backup SRAM is 4 kB at 0x38800000
 * in the D3 domain (RCC_AHB4ENR BKPRAMEN), its regulator is PWR_CR2 BREN / BRRDY, and the reset
 * flags are RCC_RSR, which hw_dfu_check (periph.c) takes at reset into hw_reset_rsr. The H7's RAMs
 * carry ECC and are not initialised by hardware: the backup SRAM is read only if its regulator was
 * already on at this start (the backup domain kept power: VDD, or VBAT with a battery), else it is
 * written first, up to the end of its last cache line.
 *
 * The backup SRAM is in the Cortex-M7's SRAM region (0x20000000-0x3FFFFFFF), which the default
 * memory map makes write-back cached, and the H7 runs with the D-cache on: a record left in a dirty
 * line is lost at the reset that follows it. startup.c's MPU region 1 makes the 4 KB non-cacheable,
 * which covers every write from thread mode and the first-start zeroing (no line fill reads its
 * unwritten ECC words). The hard fault handler runs with the MPU off (HFNMIENA 0) and so in the
 * default, cached map: hw_fault_c cleans the record's lines (DCCMVAC) before SYSRESETREQ, and
 * hw_fault_note_reboot does too, whatever context it is called from.
 *
 * The vectors of HardFault, MemManage, BusFault and UsageFault in startup.c point here (weak
 * aliases of Default_Handler there, so an image that does not link this file is unchanged). */
#include "stm32h7.h"
#include "hw.h"
#include "ce_err.h"

#define BKPSRAM_BASE   0x38800000u
#define RCC_BKPRAMEN   (1u << 28)           /* RCC_AHB4ENR */
#define PWR_CR2        REG(PWR_BASE + 0x08u)
#define PWR_CR2_BREN   (1u << 0)            /* backup regulator: keeps the SRAM on VBAT */
#define PWR_CR2_BRRDY  (1u << 16)
#define SCB_CFSR       REG(0xE000ED28u)
#define SCB_MMFAR      REG(0xE000ED34u)
#define SCB_BFAR       REG(0xE000ED38u)

#define RECORD_LINES   ((sizeof(ce_err_backup) + 31u) / 32u)   /* 32-byte D-cache lines */

typedef char fault_record_fits[sizeof(ce_err_backup) <= 4096u ? 1 : -1];  /* must fit the backup SRAM */

static ce_err g_err;
static ce_err_backup *backup(void)
{
    return (ce_err_backup *)(uintptr_t)BKPSRAM_BASE;
}

/* the record out of the D-cache into the SRAM (CMSIS SCB_CleanDCache_by_Addr): needed where the
   default memory map applies (the hard fault handler), harmless where the MPU region does */
static void record_clean(void)
{
    uint32_t n;

    dsb();
    for (n = 0; n < RECORD_LINES; n++)
        SCB_DCCMVAC = BKPSRAM_BASE + n * 32u;
    dsb();
    isb();
}

static void shutdown_outputs(void *ctx)
{
    (void)ctx;
    hw_outputs_safe();                      /* criticalShutdown: drivers off, outputs low */
}

/* RCC_RSR's flags in the F4's RCC_CSR positions, which ce_err_reset_cause reads (rusEFI
   readMCUResetCause): BOR 21 -> 25, PIN 22 -> 26, POR 23 -> 27, SFT 24 -> 28, IWDG1 26 -> 29,
   WWDG1 28 -> 30, LPWR 30 -> 31 */
static uint32_t reset_flags(void)
{
    uint32_t rsr = hw_reset_rsr, csr = 0;

    if (rsr & (1u << 21)) csr |= 1u << 25;
    if (rsr & (1u << 22)) csr |= 1u << 26;
    if (rsr & (1u << 23)) csr |= 1u << 27;
    if (rsr & (1u << 24)) csr |= 1u << 28;
    if (rsr & (1u << 26)) csr |= 1u << 29;
    if (rsr & (1u << 28)) csr |= 1u << 30;
    if (rsr & (1u << 30)) csr |= 1u << 31;
    return csr;
}

const ce_err *hw_fault_init(void)
{
    uint32_t n, kept;

    RCC_AHB4ENR |= RCC_BKPRAMEN;
    (void)RCC_AHB4ENR;
    PWR_CR1 |= 1u << 8;                     /* DBP: write access to the backup domain */
    kept = PWR_CR2 & PWR_CR2_BREN;          /* on from an earlier start: the backup SRAM held its words */
    PWR_CR2 |= PWR_CR2_BREN;
    for (n = 0; !(PWR_CR2 & PWR_CR2_BRRDY) && n < 100000u; n++)
        ;
    if (!kept) {                            /* a new backup domain: write every word once (ECC) */
        volatile uint32_t *w = (volatile uint32_t *)(uintptr_t)BKPSRAM_BASE;

        for (n = 0; n < RECORD_LINES * 8u; n++)
            w[n] = 0u;
        dsb();
    }
    ce_err_clear(&g_err, backup());
    g_err.shutdown = shutdown_outputs;
    ce_err_init(&g_err, backup(), ce_err_reset_cause(reset_flags()), P_FALSE);   /* rethrowHardFault: main(), the tune is not loaded yet */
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
    record_clean();
}

extern uint32_t _estack;

/* the words that can be read from s: to the top of the DTCM, where the one stack (MSP) sits */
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

/* The common part, on the stacked frame, as src/plat/stm32f4/fault.c (its comment has the deviation
   from rusEFI's evidence-first order): interrupts off and the outputs safe first, only the words below
   _estack are read, the stack guard of hw_mpu_guard (region 7) is switched off (rusEFI's mpuDisable();
   the hard fault handler ignores the MPU anyway, HFNMIENA 0). The other regions stay: a fault handler
   at a configurable priority (MemManage, BusFault, UsageFault enabled in SHCSR) runs with the MPU, and
   with it off the backup SRAM would be cached. The record is cleaned out of the D-cache before the
   reset. CFSR is stored in full. */
void hw_fault_c(uint32_t *sp);
void hw_fault_c(uint32_t *sp)
{
    uint32_t ipsr, addr, s = (uint32_t)(uintptr_t)sp;

    irq_disable();
    MPU_RNR = 7u;
    MPU_RASR = 0u;                          /* the stack guard off, the other regions stay */
    dsb();
    isb();
    hw_outputs_safe();
    __asm__ volatile ("mrs %0, ipsr" : "=r" (ipsr));
    ipsr &= 0x1FFu;
    addr = ipsr == 4u ? SCB_MMFAR : (ipsr == 5u || ipsr == 3u ? SCB_BFAR : 0u);
    ce_err_log_hard_fault(backup(), ipsr, addr, (const volatile p_u32 *)(void *)sp,
                          (p_u32)s, stack_words(s), SCB_CFSR);
    record_clean();                         /* the hard fault ran in the default, cached map */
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
