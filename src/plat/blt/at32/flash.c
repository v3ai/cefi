/* flash.c - AT32F435/437 internal flash for the bootloader: sector erase, word programming and
 * reads, the ce_bltf_ops of src/core/ce_bltflash.h. The geometry (4 KB sectors, or 2 KB on the
 * 256 KB and 1024 KB parts; bank 2 from 2048 KB on the 4032 KB part and from 512 KB on the
 * 1024 KB one) is src/core/ce_bltgeom.c's; this file has the registers: the same sequence as
 * the tune storage in the AT32 platform's hw.c (Artery AT32F435 reference manual, flash
 * chapter: UNLOCK keys, PRGM + a 32-bit store, SECERS + ADDR + ERSTR, OBF busy flag, PRGMERR
 * and EPPERR, the second bank with its own STS2/CTRL2/ADDR2/UNLOCK2). rusEFI has no bootloader
 * for the AT32 (its flash driver is ChibiOS's hal_efl_lld.c for AT32). Platform code (C99).
 * Depends on: at32f435.h (FLASH_*, IWDG_KR, FLASH_SIZE_KB), src/core/ce_bltgeom.h. */
#include <string.h>
#include "at32f435.h"
#include "blt_port.h"

#define FKEY1 0x45670123u
#define FKEY2 0xCDEF89ABu

#define F_OBF    (1u << 0)                 /* busy */
#define F_ERRS   ((1u << 2) | (1u << 4))   /* PRGMERR, EPPERR */
#define F_ODF    (1u << 5)                 /* operation done */
#define C_PRGM   (1u << 0)
#define C_SECERS (1u << 1)
#define C_ERSTR  (1u << 6)
#define C_LOCK   (1u << 7)

typedef struct fbank {
    volatile uint32_t *key, *sts, *ctrl, *addr;
} fbank;

static ce_bltgeom geom;                    /* kept from blt_mcu_geometry: which bank an address is in */

static void dsb(void)
{
    __asm__ volatile ("dsb" ::: "memory");
}

static fbank bank_of(int second)
{
    fbank f;

    if (second) {
        f.key = &FLASH_KEYR2; f.sts = &FLASH_STS2; f.ctrl = &FLASH_CTRL2; f.addr = &FLASH_ADDR2;
    } else {
        f.key = &FLASH_KEYR; f.sts = &FLASH_STS; f.ctrl = &FLASH_CTRL; f.addr = &FLASH_ADDR;
    }
    return f;
}

static int bank_at(uint32_t addr)
{
    ce_bltg_sector s;

    return ce_bltg_locate(&geom, addr, &s) == 0 && s.bank == 1u;
}

static int wait_done(const fbank *f)
{
    dsb();
    while (*f->sts & F_OBF)
        IWDG_KR = 0xAAAAu;      /* CopService(): a running watchdog must not fire in an erase */
    if (*f->sts & F_ERRS) {
        *f->sts = F_ERRS | F_ODF;                  /* write 1 to clear */
        return 0;
    }
    *f->sts = F_ODF;
    return 1;
}

static void unlock(const fbank *f)
{
    *f->key = FKEY1;
    *f->key = FKEY2;
    *f->sts = F_ERRS | F_ODF;
}

static int f_erase(void *ctx, const ce_bltg_sector *s)
{
    fbank f = bank_of(s->bank == 1u);
    int ok;

    (void)ctx;
    unlock(&f);
    *f.ctrl = C_SECERS;
    *f.addr = s->start;
    *f.ctrl = C_SECERS | C_ERSTR;
    ok = wait_done(&f);
    *f.ctrl = C_LOCK;
    return ok;
}

static int f_program(void *ctx, p_u32 addr, const unsigned char *d, p_u32 len)
{
    uint32_t i, w;
    fbank f = bank_of(bank_at(addr));
    int second = bank_at(addr), ok = 1;

    (void)ctx;
    unlock(&f);
    for (i = 0; ok && i < len; i += 4u) {
        if (bank_at(addr + i) != second) {                       /* the range crosses into bank 2 */
            *f.ctrl = C_LOCK;
            second = !second;
            f = bank_of(second);
            unlock(&f);
        }
        w = (uint32_t)d[i] | ((uint32_t)d[i + 1u] << 8) | ((uint32_t)d[i + 2u] << 16) |
            ((uint32_t)d[i + 3u] << 24);
        *f.ctrl = C_PRGM;
        *(volatile uint32_t *)(uintptr_t)(addr + i) = w;
        ok = wait_done(&f);
    }
    *f.ctrl = C_LOCK;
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

/* the flash size comes from the device, so one binary serves every part (256, 448, 1024 and
   4032 KB) */
int blt_mcu_geometry(ce_bltgeom *g)
{
    int r = ce_bltg_init(g, CE_BLTG_AT32, FLASH_SIZE_KB, 0);

    geom = *g;
    return r;
}
