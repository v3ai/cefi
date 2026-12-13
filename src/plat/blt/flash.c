/* flash.c - STM32F405/407/427/429 internal flash for the bootloader: sector erase, word
 * programming with read-back, blank check. The sectors of a 1 MB part: 0-3 16 KB
 * (0x08000000), 4 64 KB (0x08010000), 5-11 128 KB (0x08020000...). Register use per ST
 * RM0090 section 3 (the same as the tune storage in src/plat/stm32f4/hw.c). Platform code
 * (C99). */
#include "stm32f4.h"
#include "flash.h"

#define FLASH_BASE_ADDR 0x08000000u

static uint32_t sector_of(uint32_t addr)
{
    uint32_t off = addr - FLASH_BASE_ADDR;

    if (off < 0x10000u)
        return off / 0x4000u;
    if (off < 0x20000u)
        return 4u;
    return 5u + (off - 0x20000u) / 0x20000u;
}

/* first address of sector s (s = 12 gives the end of the 1 MB) */
static uint32_t sector_start(uint32_t s)
{
    if (s < 4u)
        return FLASH_BASE_ADDR + s * 0x4000u;
    if (s == 4u)
        return FLASH_BASE_ADDR + 0x10000u;
    return FLASH_BASE_ADDR + 0x20000u + (s - 5u) * 0x20000u;
}

/* the ART accelerator may hold stale flash contents after an erase or program */
static void flush_caches(void)
{
    uint32_t acr = FLASH_ACR;

    FLASH_ACR = acr & ~((1u << 9) | (1u << 10));                 /* ICEN, DCEN off */
    FLASH_ACR = (acr & ~((1u << 9) | (1u << 10))) | (1u << 11) | (1u << 12);   /* ICRST DCRST */
    FLASH_ACR = acr & ~((1u << 9) | (1u << 10) | (1u << 11) | (1u << 12));
    FLASH_ACR = acr;
}

static int wait_done(void)
{
    while (FLASH_SR & (1u << 16))                                /* BSY */
        IWDG_KR = 0xAAAAu;      /* CopService(): a running watchdog must not fire in an erase */
    if (FLASH_SR & 0xF2u) {                      /* PGSERR PGPERR PGAERR WRPERR OPERR */
        FLASH_SR = 0xF3u;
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
    FLASH_SR = 0xF3u;
}

int blt_flash_blank(uint32_t addr, uint32_t len)
{
    uint32_t i;

    for (i = 0; i < len; i++) {
        if ((i & 0xFFFu) == 0u)
            IWDG_KR = 0xAAAAu;
        if (*(volatile const uint8_t *)(uintptr_t)(addr + i) != 0xFFu)
            return 0;
    }
    return 1;
}

int blt_flash_erase(uint32_t addr, uint32_t len)
{
    uint32_t s, last;
    int ok = 1;

    if (len == 0u)
        return 1;
    last = sector_of(addr + len - 1u);
    unlock();
    for (s = sector_of(addr); ok && s <= last; s++) {
        FLASH_CR = (2u << 8) | (s << 3) | (1u << 1);             /* PSIZE x32, SNB, SER */
        FLASH_CR |= 1u << 16;                                    /* STRT */
        ok = wait_done();
    }
    FLASH_CR = 1u << 31;                                         /* LOCK */
    flush_caches();
    if (ok)                                          /* verify: the sectors read blank */
        ok = blt_flash_blank(sector_start(sector_of(addr)),
                             sector_start(last + 1u) - sector_start(sector_of(addr)));
    return ok;
}

int blt_flash_write(uint32_t addr, const uint8_t *data, uint32_t len)
{
    uint32_t i, w;
    int ok = 1;

    if ((addr & 3u) || (len & 3u))
        return 0;
    unlock();
    for (i = 0; ok && i < len; i += 4u) {
        w = (uint32_t)data[i] | ((uint32_t)data[i + 1u] << 8) | ((uint32_t)data[i + 2u] << 16) |
            ((uint32_t)data[i + 3u] << 24);
        FLASH_CR = (2u << 8) | 1u;                               /* PSIZE x32, PG */
        *(volatile uint32_t *)(uintptr_t)(addr + i) = w;
        ok = wait_done();
    }
    FLASH_CR = 1u << 31;                                         /* LOCK */
    flush_caches();
    for (i = 0; ok && i < len; i++)                              /* verify by reading back */
        if (*(volatile const uint8_t *)(uintptr_t)(addr + i) != data[i])
            ok = 0;
    return ok;
}
