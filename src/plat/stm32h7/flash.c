/* flash.c - the tune in flash on the STM32H743 / H723: records appended in the last sector
 * (128 KB; sector 7 of bank 2 on the H743, sector 7 of the one bank on the H723), the last
 * valid one wins. Platform code (C99). The record
 * logic is the core's ce_flash256.c (tested on the host against a model of this flash);
 * this file is its hardware operations, with the H7's flash rules from ST RM0433
 * chapter 4:
 *
 *  - the flash is programmed in 256-bit (32-byte) flash words, each exactly once (the
 *    ECC covers the whole word): the core pads a record to whole words and writes each
 *    once; here a word is eight 32-bit stores to consecutive addresses with PG set;
 *  - the sector is erased as a whole (the bank register set is picked by TUNE_BANK) and
 *    the H743's code lives in bank 1 and the tune in bank 2, so a burn does not stall the
 *    CPU or the engine interrupts. The H723 has ONE bank: the tune sector is in the same
 *    bank as the code, and any fetch (instruction, literal, vector) that misses the cache
 *    stalls until the erase ends, so fl_wait cannot feed the watchdog in that time. As the
 *    F4 does, the erase there runs with the IWDG stretched to 8 s (hw_wdg_long, only once the
 *    watchdog runs: the boot-time recovery erase happens before hw_wdg_start, with no
 *    watchdog to stretch); the
 *    programming of a word is short and keeps the normal 250 ms;
 *  - the data cache sits in front of the flash: it is invalidated over the sector after
 *    every erase or program, or a read would return the old contents;
 *  - a power loss inside a word's programming can leave it with an ECC error that
 *    faults on read. The scan of the core keeps the address of the slot it reads in
 *    no-init RAM (kept over a software reset) while it reads flash; ce_f256_boot, at the
 *    next start, retries once and, if the same slot kills the CPU again, keeps the last
 *    valid record before it, erases the sector and writes that record back (the
 *    previous tune survives; only with no record before the torn one does the board
 *    boot on defaults). The guard covers the flash reads only, not the erase or the
 *    programming;
 *  - as rusEFI's flash_int.cpp (intFlashWrite, intFlashErase) does, the programmable
 *    voltage detector is armed (PLS level 5) and the supply checked before the erase
 *    and before every flash word; at low voltage the burn fails and nothing more is
 *    written. */
#include "board_cfg.h"
#include "hw.h"
#include "ce_engine.h"
#include "ce_flash256.h"
#include "adc.h"                    /* h7_ram_kept */

#if TUNE_BANK == 1u && !defined(HW_HAS_WDG_LONG)
#error "a tune sector in the code's bank stalls the CPU during the erase: hw_wdg_long is required"
#endif

#if TUNE_BANK == 2u
#define FL_KEYR FLASH_KEYR2
#define FL_CR   FLASH_CR2
#define FL_SR   FLASH_SR2
#define FL_CCR  FLASH_CCR2
#else
#define FL_KEYR FLASH_KEYR1
#define FL_CR   FLASH_CR1
#define FL_SR   FLASH_SR1
#define FL_CCR  FLASH_CCR1
#endif

#define CR_LOCK    (1u << 0)
#define CR_PG      (1u << 1)
#define CR_SER     (1u << 2)
#define CR_PSIZE   (3u << 4)              /* x64 parallelism: the reset value, right at 2.7..3.6 V */
#define CR_START   (1u << 7)
#define SR_BUSY    ((1u << 0) | (1u << 1) | (1u << 2))   /* BSY, WBNE, QW */
#define SR_ERRORS  0x07EE0000u            /* WRPERR PGSERR STRBERR INCERR OPERR RDPERR RDSERR SNECCERR DBECCERR */
#define CCR_ALL    0x0FEF0000u            /* EOP + every error flag */

/* the scan guard (ce_flash256.h): while a flash read is in progress its magic and the
   slot being read are in no-init RAM */
__attribute__((section(".noinit"))) static volatile ce_f256_guard scan_guard;

/* from hw_dfu_check at the first start after power-on (the RAM has never been written) */
void h7_scan_guard_init(void)
{
    ce_f256_guard_init(&scan_guard);
}

/* the programmable voltage detector, as rusEFI's intFlashSetPVD / intFlashGetPVDStatus:
   threshold level 5 (PLS = 0b101, about 2.8 V), enabled; 1 if the supply is above it */
#define PWR_PLS5  (5u << 5)
#define PWR_PVDEN (1u << 4)
#define PVDO      (1u << 4)

static void pvd_arm(void)
{
    uint32_t t;

    PWR_CR1 = (PWR_CR1 & ~(7u << 5)) | PWR_PLS5;
    PWR_CR1 |= PWR_PVDEN;
    for (t = hw_us(); hw_us() - t < 20u; )         /* (not in rusEFI) let the comparator settle */
        ;
}

static int pvd_ok(void)
{
    return (PWR_CSR1 & PVDO) == 0u;
}

/* drop the data cache's copy of the tune sector (a clean line: nothing is written back) */
static void invalidate_tune(void)
{
    uint32_t a;

    dsb();
    for (a = TUNE_ADDR; a < TUNE_ADDR + TUNE_SIZE; a += 32u)
        SCB_DCIMVAC = a;
    dsb();
    SCB_ICIALLU = 0;                               /* and the code cache, should the sector ever hold code */
    dsb();
    isb();
}

static int fl_unlock(void)
{
    pvd_arm();
    if (!pvd_ok())
        return 0;                                  /* low voltage: refuse to burn */
    if (FL_CR & CR_LOCK) {
        FL_KEYR = 0x45670123u;
        FL_KEYR = 0xCDEF89ABu;
    }
    FL_CCR = CCR_ALL;
    return (FL_CR & CR_LOCK) == 0u;
}

/* wait for the operation to finish, feeding the watchdog; 1 on success */
static int fl_wait(uint32_t timeout_us)
{
    uint32_t t0 = hw_us();
    int ok;

    while (FL_SR & SR_BUSY) {
        hw_wdg_feed();
        if (hw_us() - t0 > timeout_us) {
            FL_CCR = CCR_ALL;
            return 0;
        }
    }
    ok = (FL_SR & SR_ERRORS) == 0u;
    FL_CCR = CCR_ALL;
    return ok;
}

static int fl_erase(void)
{
    int ok;

    if (!pvd_ok())
        return 0;
#if TUNE_BANK == 1u
    hw_wdg_long(1);                                /* the CPU stalls for the erase (see the top) */
#endif
    FL_CR = CR_PSIZE | CR_SER | (TUNE_SECTOR << 8);
    FL_CR |= CR_START;
    dsb();
    ok = fl_wait(7000000u);                        /* a 128 KB sector: up to a few seconds (under the 8 s watchdog) */
#if TUNE_BANK == 1u
    hw_wdg_long(0);
#endif
    return ok;
}

/* one flash word: eight 32-bit stores to consecutive addresses, with interrupts held
   off for those few stores (a gap in the write buffer would leave the word unwritten) */
static int fl_program(uint32_t a, const uint32_t *w)
{
    unsigned k;

    if (!pvd_ok())                                 /* as rusEFI: checked before every word */
        return 0;
    FL_CR = CR_PSIZE | CR_PG;
    isb();
    dsb();
    irq_disable();
    for (k = 0; k < 8u; k++)
        *(volatile uint32_t *)(uintptr_t)(a + 4u * k) = w[k];
    irq_enable();
    isb();
    dsb();
    return fl_wait(100000u);
}

/* ---- the core's operations ---- */

static p_u32 op_rd32(void *ctx, p_u32 a)
{
    (void)ctx;
    return (p_u32)*(volatile const uint32_t *)(uintptr_t)a;
}

static int op_begin(void *ctx)
{
    (void)ctx;
    return fl_unlock();
}

static void op_end(void *ctx)
{
    (void)ctx;
    FL_CR = CR_LOCK;
    invalidate_tune();
}

static int op_erase(void *ctx)
{
    int ok;

    (void)ctx;
    ok = fl_erase();
    invalidate_tune();
    return ok;
}

static int op_program(void *ctx, p_u32 a, const p_u32 *w)
{
    uint32_t x[8];                                 /* the core's p_u32 is int, uint32_t is long here */
    unsigned k;

    (void)ctx;
    for (k = 0; k < 8u; k++)
        x[k] = w[k];
    return fl_program(a, x);
}

static const ce_f256_ops ops = { 0, op_rd32, op_begin, op_end, op_erase, op_program, &scan_guard };

int hw_tune_load(uint8_t *page, size_t n)
{
    return ce_f256_boot(&ops, TUNE_ADDR, TUNE_SIZE, page, n, h7_ram_kept());
}

int hw_tune_save(const uint8_t *page, size_t n)
{
    return ce_f256_save(&ops, TUNE_ADDR, TUNE_SIZE, page, n);
}
