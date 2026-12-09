/* flash.c - STM32F7 internal flash for the bootloader: sector erase, word programming and
 * reads, the ce_bltf_ops of src/core/ce_bltflash.h. The geometry (sector sizes, the dual bank
 * numbering SNB = 0x10 | n) is src/core/ce_bltgeom.c's; this file has the registers. Register
 * use per ST RM0410 (F76x/F77x) and RM0385 (F74x/F75x) chapter 3, as rusEFI's flash_int.cpp
 * does it (PSIZE x32, SER with SNB, PG, STRT; sector number registers as intFlashSectorErase)
 * and the same sequence as the tune storage in the F7 platform's hw.c. Platform code (C99).
 * Depends on: stm32f7.h (FLASH_*, IWDG_KR, FLASHSIZE_KB), src/core/ce_bltgeom.h. */
#include <string.h>
#include "stm32f7.h"
#include "blt_port.h"

#define DBGMCU_IDCODE_ADDR 0xE0042000u
#define DEVID_F76X         0x451u           /* the parts with nDBANK (F76x, F77x) */
#define OPTCR_NDBANK       (1u << 29)

#define SR_BSY   (1u << 16)
#define SR_ERRS  0xF2u                      /* OPERR WRPERR PGAERR PGPERR ERSERR */
#define SR_CLR   0xF3u                      /* + EOP */

static void dsb(void)
{
    __asm__ volatile ("dsb" ::: "memory");
}

/* the ART accelerator may hold stale flash contents after an erase or program */
static void flush_art(void)
{
    uint32_t acr = FLASH_ACR;

    FLASH_ACR = acr & ~(1u << 9);                                /* ARTEN off */
    FLASH_ACR = (acr & ~(1u << 9)) | (1u << 11);                 /* ARTRST */
    FLASH_ACR = acr & ~((1u << 9) | (1u << 11));
    FLASH_ACR = acr;
}

static int wait_done(void)
{
    dsb();                                       /* the store that started it must be done */
    while (FLASH_SR & SR_BSY)
        IWDG_KR = 0xAAAAu;      /* CopService(): a running watchdog must not fire in an erase */
    if (FLASH_SR & SR_ERRS) {
        FLASH_SR = SR_CLR;
        return 0;
    }
    return 1;
}

static void unlock(void)
{
    if (FLASH_CR & (1u << 31)) {
        FLASH_KEYR = 0x45670123u;
        FLASH_KEYR = 0xCDEF89ABu;
    }
    FLASH_SR = SR_CLR;
}

static int f_erase(void *ctx, const ce_bltg_sector *s)
{
    int ok;

    (void)ctx;
    unlock();
    FLASH_CR = (2u << 8) | (s->reg << 3) | (1u << 1);            /* PSIZE x32, SNB, SER */
    FLASH_CR |= 1u << 16;                                        /* STRT */
    ok = wait_done();
    FLASH_CR = 1u << 31;                                         /* LOCK */
    flush_art();
    return ok;
}

static int f_program(void *ctx, p_u32 addr, const unsigned char *d, p_u32 len)
{
    uint32_t i, w;
    int ok = 1;

    (void)ctx;
    unlock();
    for (i = 0; ok && i < len; i += 4u) {
        w = (uint32_t)d[i] | ((uint32_t)d[i + 1u] << 8) | ((uint32_t)d[i + 2u] << 16) |
            ((uint32_t)d[i + 3u] << 24);
        FLASH_CR = (2u << 8) | 1u;                               /* PSIZE x32, PG */
        *(volatile uint32_t *)(uintptr_t)(addr + i) = w;
        ok = wait_done();
    }
    FLASH_CR = 1u << 31;                                         /* LOCK */
    flush_art();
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
    /* o->jump: blt_mcu.c */
}

/* the flash of this device: 1 MB or 2 MB (FLASHSIZE register), dual bank on the F76x/F77x
   with nDBANK cleared (rusEFI isFlashDualBank() reads the option bit alone; on the
   F74x/F75x that bit is not an option, hence the device id) */
int blt_mcu_geometry(ce_bltgeom *g)
{
    uint32_t kb = FLASHSIZE_KB;
    uint32_t id = REG(DBGMCU_IDCODE_ADDR) & 0xFFFu;
    int dual = id == DEVID_F76X && (FLASH_OPTCR & OPTCR_NDBANK) == 0u;

    return ce_bltg_init(g, CE_BLTG_F7, kb >= 1536u ? 2048u : 1024u, dual);
}
