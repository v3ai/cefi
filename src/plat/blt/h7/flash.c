/* flash.c - STM32H743 internal flash for the bootloader: sector erase, 256-bit flash word
 * programming and reads, the ce_bltf_ops of src/core/ce_bltflash.h. The geometry (two banks
 * of 8 x 128 KB, bank relative sector numbers) is src/core/ce_bltgeom.c's; this file has the
 * registers. ST RM0433 chapter 4, as rusEFI's flash_int.cpp does it (intFlashBank: bank 2
 * registers for addresses from FLASH_BANK2_BASE, SNB bank relative; SER, START;
 * the programmable voltage detector armed and checked before the erase and every flash word)
 * and as the tune storage in the H7 platform's flash.c does it (eight 32-bit stores per
 * flash word with PG set, each word exactly once because the ECC covers all 256 bits: the
 * core's ce_blt_nvm buffers the host's packets into whole words, openblt_flash.cpp's
 * FlashBufferedWrite). The data cache sits in front of the flash (the platform's startup.c
 * enables it): the range is invalidated after every erase and program, or the read-back
 * would return the old contents. Platform code (C99).
 * Deviations from rusEFI: PSIZE is x64 (the reset value, as the H7 platform's tune storage
 * uses it), where rusEFI's flash_int.h selects x32 (FLASH_CR_PSIZE_1) for a 2.7 - 3.6 V
 * supply; the bank of an address is the geometry's (ce_bltg_locate().bank), not a constant
 * as in rusEFI's intFlashBank; the PVD gets a settling delay. A 1 MB part with the H743
 * device id (STM32H743xG, two 512 KB banks) is refused: its map differs from the H723's.
 * Depends on: stm32h7.h (FLASH_*, PWR_*, SCB_DCIMVAC, IWDG_KR, DBGMCU_IDCODE), blt_port.h
 * (blt_mcu_us). */
#include <string.h>
#include "stm32h7.h"
#include "blt_port.h"

#define FLASH_SIZE_KB_ADDR 0x1FF1E880u      /* the flash size register, KB */
#define DEVID_H743         0x450u           /* DBGMCU_IDCODE DEV_ID: H742/H743/H750/H753 (0x483: H72x/H73x) */

#define CR_LOCK    (1u << 0)
#define CR_PG      (1u << 1)
#define CR_SER     (1u << 2)
#define CR_PSIZE   (3u << 4)                /* x64: the reset value, as the H7 tune storage (rusEFI: x32) */
#define CR_START   (1u << 7)
#define SR_BUSY    ((1u << 0) | (1u << 1) | (1u << 2))   /* BSY, WBNE, QW */
#define SR_ERRORS  0x07EE0000u              /* WRPERR PGSERR STRBERR INCERR OPERR RDPERR RDSERR SNECCERR DBECCERR */
#define CCR_ALL    0x0FEF0000u              /* EOP + every error flag */

typedef struct fbank {
    volatile uint32_t *keyr, *cr, *sr, *ccr;
} fbank;

static ce_bltgeom hg;                       /* the geometry of this part, set by blt_mcu_geometry */

static fbank bank_of(uint32_t addr)
{
    fbank b;
    ce_bltg_sector sec;

    if (ce_bltg_locate(&hg, addr, &sec) == 0 && sec.bank != 0u) {
        b.keyr = &FLASH_KEYR2; b.cr = &FLASH_CR2; b.sr = &FLASH_SR2; b.ccr = &FLASH_CCR2;
    } else {
        b.keyr = &FLASH_KEYR1; b.cr = &FLASH_CR1; b.sr = &FLASH_SR1; b.ccr = &FLASH_CCR1;
    }
    return b;
}

/* the programmable voltage detector, as rusEFI intFlashSetPVD / intFlashGetPVDStatus:
   level 5 (PLS = 0b101, about 2.8 V), enabled; 1 if the supply is above it */
static void pvd_arm(void)
{
    uint32_t t = blt_mcu_us();

    PWR_CR1 = (PWR_CR1 & ~(7u << 5)) | (5u << 5);
    PWR_CR1 |= 1u << 4;                             /* PVDEN */
    while (blt_mcu_us() - t < 20u)                  /* (not in rusEFI) let the comparator settle */
        ;
}

static int pvd_ok(void)
{
    return (PWR_CSR1 & (1u << 4)) == 0u;            /* PVDO */
}

/* drop the data cache's copy of [a, a + n) (clean lines: nothing is written back), and the
   code cache's, so a following read or fetch sees the flash */
static void invalidate(uint32_t a, uint32_t n)
{
    uint32_t p;

    dsb();
    for (p = a & ~31u; p < a + n; p += 32u)
        SCB_DCIMVAC = p;
    dsb();
    SCB_ICIALLU = 0;
    dsb();
    isb();
}

static int unlock(fbank b)
{
    pvd_arm();
    if (!pvd_ok())
        return 0;                                   /* low voltage: refuse */
    if (*b.cr & CR_LOCK) {
        *b.keyr = 0x45670123u;
        *b.keyr = 0xCDEF89ABu;
    }
    *b.ccr = CCR_ALL;
    return (*b.cr & CR_LOCK) == 0u;
}

/* wait for the operation to finish, feeding the watchdog; 1 on success */
static int wait_done(fbank b, uint32_t timeout_us)
{
    uint32_t t0 = blt_mcu_us();
    int ok;

    dsb();
    while (*b.sr & SR_BUSY) {
        IWDG_KR = 0xAAAAu;
        if (blt_mcu_us() - t0 > timeout_us) {
            *b.ccr = CCR_ALL;
            return 0;
        }
    }
    ok = (*b.sr & SR_ERRORS) == 0u;
    *b.ccr = CCR_ALL;
    return ok;
}

static int f_erase(void *ctx, const ce_bltg_sector *s)
{
    fbank b = bank_of(s->start);
    int ok = unlock(b);

    (void)ctx;
    if (ok) {
        *b.cr = CR_PSIZE | CR_SER | (s->reg << 8);              /* SNB is bank relative */
        *b.cr |= CR_START;
        ok = wait_done(b, 8000000u);                            /* a 128 KB sector: up to a few seconds */
    }
    *b.cr = CR_LOCK;
    invalidate(s->start, s->size);
    return ok;
}

static int f_program(void *ctx, p_u32 addr, const unsigned char *d, p_u32 len)
{
    fbank b = bank_of(addr);
    uint32_t i, k, w[8];
    int ok = unlock(b);

    (void)ctx;
    for (i = 0; ok && i < len; i += 32u) {
        if (bank_of(addr + i).cr != b.cr) {                     /* the range crosses into bank 2 */
            *b.cr = CR_LOCK;
            b = bank_of(addr + i);
            ok = unlock(b);
            if (!ok)
                break;
        }
        if (!pvd_ok()) {                                        /* as rusEFI: checked before every word */
            ok = 0;
            break;
        }
        for (k = 0; k < 8u; k++)
            w[k] = (uint32_t)d[i + 4u * k] | ((uint32_t)d[i + 4u * k + 1u] << 8) |
                   ((uint32_t)d[i + 4u * k + 2u] << 16) | ((uint32_t)d[i + 4u * k + 3u] << 24);
        *b.cr = CR_PSIZE | CR_PG;
        isb();
        dsb();
        for (k = 0; k < 8u; k++)                                /* one flash word: eight stores in a row */
            *(volatile uint32_t *)(uintptr_t)(addr + i + 4u * k) = w[k];
        isb();
        dsb();
        ok = wait_done(b, 100000u);
    }
    *b.cr = CR_LOCK;
    invalidate(addr, len);
    return ok;
}

static int f_read(void *ctx, p_u32 addr, unsigned char *dst, p_u32 len)
{
    (void)ctx;
    memcpy(dst, (const void *)(uintptr_t)addr, len);
    return 1;
}

static void f_feed(void *ctx)
{
    (void)ctx;
    IWDG_KR = 0xAAAAu;
}

void blt_mcu_flash_ops(ce_bltf_ops *o)
{
    o->erase = f_erase;
    o->program = f_program;
    o->read = f_read;
    o->feed = f_feed;
}

/* H743 and relatives: 2 MB in two banks; a 1 MB part (the H723 class) is taken as one bank
   of 8 sectors, as rusEFI does (intFlashBank uses the bank 1 registers unless STM32H743xx).
   An H743xG (DEV_ID 0x450 with 1 MB: two 512 KB banks) is not that map: refused. */
int blt_mcu_geometry(ce_bltgeom *g)
{
    uint32_t kb = *(volatile const uint16_t *)(uintptr_t)FLASH_SIZE_KB_ADDR;
    int r;

    if ((DBGMCU_IDCODE & 0xFFFu) == DEVID_H743 && kb < 1536u)
        return -1;
    r = ce_bltg_init(g, CE_BLTG_H7, kb >= 1536u ? 2048u : 1024u, 0);
    hg = *g;
    return r;
}
