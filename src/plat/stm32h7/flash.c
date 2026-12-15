/* flash.c - the tune in flash on the STM32H743 / H723: ce_store.c's record log in two 128 KB
 * sectors, A and B (ce_store.h, "two sectors", with 256-bit flash words). Platform code (C99).
 * The H743 keeps it in sectors 6 and 7 of bank 2, the H723 in sectors 6 and 7 of its one bank.
 * The log is the core's (tested on the host against a model of this flash); this file is its
 * hardware operations, with the H7's flash rules from ST RM0433 chapter 4:
 *
 *  - the flash is programmed in 256-bit (32-byte) flash words, each exactly once (the ECC covers
 *    the whole word): the core pads a record to whole words, writes each once and a record's first
 *    word last (ce_store2_map.fw); here a word is eight 32-bit stores to consecutive addresses
 *    with PG set;
 *  - a sector is erased as a whole (the bank register set is picked by TUNE_BANK). The H743's code
 *    lives in bank 1 and the tune in bank 2, so an erase does not stall the CPU or its interrupts.
 *    The H723 has ONE bank: any fetch (instruction, literal, vector) that misses the cache stalls
 *    until the erase ends, so fl_wait cannot feed the watchdog in that time. As the F4 does, the
 *    erase there runs with the IWDG stretched to 8 s (hw_wdg_long); the programming of a word is
 *    short and keeps the normal 250 ms;
 *  - the data cache sits in front of the flash: it is invalidated over both sectors after every
 *    erase and at the end of a save, or a read would return the old contents;
 *  - a power loss inside a word's programming can leave it with an ECC error, and a read of it is
 *    then a bus fault. The store is scanned (boot, save) with bus faults on data reads ignored
 *    (CCR.BFHFNMIGN, which acts at the priority FAULTMASK gives): the read returns whatever the bus
 *    gives, no CRC accepts it, and the walk steps over the word. Nothing is erased for it and the
 *    tune before it stays. Records are only used through pointers the scan has accepted, so the
 *    ordinary reads of the tune (with faults on) never touch such a word;
 *  - as rusEFI's flash_int.cpp (intFlashWrite, intFlashErase) does, the programmable voltage
 *    detector is armed (PLS level 5) and the supply checked before the erase and before every
 *    flash word; at low voltage the burn fails and nothing more is written. */
#include "board_cfg.h"
#include "hw.h"
#include "ce_engine.h"
#include "ce_store.h"

#if TUNE_BANK == 1u && !defined(HW_HAS_WDG_LONG)
#error "tune sectors in the code's bank stalls the CPU during the erase: hw_wdg_long is required"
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

/* Data bus faults ignored (on) while the store is read, see the top: BFHFNMIGN only acts at the
   priority of a hard fault, which FAULTMASK gives the running code (interrupts wait meanwhile: a
   scan is some milliseconds, at boot or in a burn with the engine stopped). Off again around an
   erase or a word's programming, which take far longer. */
static void store_quiet(int on)
{
    if (on) {
        __asm__ volatile ("cpsid f" ::: "memory");
        SCB_CCR |= 1u << 8;                        /* BFHFNMIGN */
        dsb();
        isb();
    } else {
        dsb();
        SCB_CCR &= ~(1u << 8);
        dsb();
        isb();
        __asm__ volatile ("cpsie f" ::: "memory");
    }
}

/* the programmable voltage detector, as rusEFI's intFlashSetPVD / intFlashGetPVDStatus:
   threshold level 5 (PLS = 0b101, about 2.7 V), enabled; 1 if the supply is above it */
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

/* drop the data cache's copy of the tune sectors (clean lines: nothing is written back) */
static void invalidate_tune(void)
{
    uint32_t a;

    dsb();
    for (a = 0; a < TUNE_SIZE; a += 32u) {
        SCB_DCIMVAC = TUNE_ADDR_A + a;
        SCB_DCIMVAC = TUNE_ADDR_B + a;
    }
    dsb();
    isb();
}

/* the bank unlocked, the supply good, no error flag left over (a scan over a torn word sets
   DBECCERR): an operation may start */
static int fl_ready(void)
{
    if (!pvd_ok() || (FL_CR & CR_LOCK) != 0u)
        return 0;
    FL_CCR = CCR_ALL;
    return 1;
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

/* ---- the core's operations (ce_store2_io): called with store_quiet(1) in effect ---- */

static void tune_begin(void *ctx)
{
    (void)ctx;
    pvd_arm();
    if (FL_CR & CR_LOCK) {
        FL_KEYR = 0x45670123u;
        FL_KEYR = 0xCDEF89ABu;
    }
    FL_CCR = CCR_ALL;
}

static void tune_end(void *ctx)
{
    (void)ctx;
    FL_CR = CR_LOCK;
    invalidate_tune();
}

static int tune_erase(void *ctx, int sec)
{
    int ok = 0;

    (void)ctx;
    store_quiet(0);
    if (fl_ready()) {
#if TUNE_BANK == 1u
        hw_wdg_long(1);                            /* the CPU stalls for the erase (see the top) */
#endif
        FL_CR = CR_PSIZE | CR_SER | ((sec ? TUNE_SECTOR_B : TUNE_SECTOR_A) << 8);
        FL_CR |= CR_START;
        dsb();
        ok = fl_wait(7000000u);                    /* a 128 KB sector: up to a few seconds (under the 8 s watchdog) */
        FL_CR = CR_PSIZE;
#if TUNE_BANK == 1u
        hw_wdg_long(0);
#endif
    }
    invalidate_tune();
    store_quiet(1);
    return ok;
}

/* one flash word: eight 32-bit stores to consecutive addresses, with interrupts held
   off for those few stores (a gap in the write buffer would leave the word unwritten) */
static int tune_fword(void *ctx, int sec, size_t off, const p_u32 *w)
{
    uint32_t a = (sec ? TUNE_ADDR_B : TUNE_ADDR_A) + (uint32_t)off;
    unsigned k;
    int ok = 0;

    (void)ctx;
    store_quiet(0);
    if (fl_ready()) {                              /* as rusEFI: the supply is checked before every word */
        FL_CR = CR_PSIZE | CR_PG;
        isb();
        dsb();
        irq_disable();
        for (k = 0; k < 8u; k++)
            *(volatile uint32_t *)(uintptr_t)(a + 4u * k) = w[k];
        irq_enable();
        isb();
        dsb();
        ok = fl_wait(100000u);
        FL_CR = CR_PSIZE;
    }
    store_quiet(1);
    return ok;
}

static const ce_store2_map tune_map = {
    { (const unsigned char *)(uintptr_t)TUNE_ADDR_A, (const unsigned char *)(uintptr_t)TUNE_ADDR_B },
    TUNE_SIZE, 32                                  /* 256-bit flash words */
};

/* the newest valid record of page pg, as mapped flash (no copy; valid until the next burn), NULL if none */
const uint8_t *hw_tune_map(int pg, size_t *len)
{
    const uint8_t *p;

    store_quiet(1);
    p = ce_store2_find(&tune_map, pg, len);
    store_quiet(0);
    return p;
}

/* where the records are, for ce_page3.h: built at boot and after every hw_tune_save */
void hw_tune_index(ce_store2_index *x)
{
    store_quiet(1);
    ce_store2_index_build(&tune_map, x);
    store_quiet(0);
}

int hw_tune_save(int id, const ce_store_src *src)
{
    ce_store2_io io;
    int ok;

    io.ctx = 0;
    io.begin = tune_begin;
    io.end = tune_end;
    io.erase = tune_erase;
    io.word = 0;                                   /* this flash has no 32-bit word programming */
    io.fword = tune_fword;
    store_quiet(1);
    ok = ce_store2_save(&tune_map, &io, id, src);
    store_quiet(0);
    return ok;
}
