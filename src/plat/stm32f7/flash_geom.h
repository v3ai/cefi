/* flash_geom.h - where the STM32F7 keeps the tune: the last flash sector of the part. Pure
 * function of the flash size, the device ID and the option bytes, in universal C so the
 * host tests (tests/test_f7.c) can check it; hw.c feeds it from the registers.
 * Sector layout of the F7 (ST RM0385 / RM0410, AN4826; rusEFI's mpu_util.cpp
 * flashSectorSize() has the same table):
 *   single bank (F74x/F75x always, F76x/F77x with nDBANK set, the factory state):
 *     sectors 0-3 32 KB, 4 128 KB, 5.. 256 KB; 8 sectors on a 1 MB part, 12 on a 2 MB part
 *   dual bank (F76x/F77x with nDBANK cleared, as rusEFI's tools leave it):
 *     two banks of 16 KB x4, 64 KB, 128 KB x7 (x3 on 1 MB parts), the second bank's
 *     numbers in FLASH_CR.SNB being 0x10 + its index in the bank
 * Deviation from rusEFI, which keeps two copies of its config in the second megabyte (or
 * 128 KB sectors 18/19 on 1 MB dual-bank parts): cefi appends records in one sector,
 * the last one of the device. */
#ifndef F7_FLASH_GEOM_H
#define F7_FLASH_GEOM_H

#include "port.h"

#define F7_FLASH_BASE  ((p_u32)0x08000000UL)
#define F7_DEVID_F76X  0x451u       /* DBGMCU_IDCODE.DEV_ID of the F76x/F77x: the nDBANK parts */
#define F7_OPTCR_NDBANK ((p_u32)0x20000000UL)

typedef struct f7_tune_geom {
    p_u32 addr;      /* first byte of the tune sector */
    p_u32 size;      /* its size in bytes */
    p_u32 snb;       /* the FLASH_CR.SNB value that erases it */
} f7_tune_geom;

/* kb: flash size in KB from the 0x1FF0F442 register (anything of 1536 or more is taken
   as 2 MB, else 1 MB); devid: DBGMCU_IDCODE & 0xFFF; optcr: FLASH_OPTCR */
static void f7_tune_geometry(f7_tune_geom *g, p_u32 kb, p_u32 devid, p_u32 optcr)
{
    p_u32 last;
    int dual;

    kb = kb >= (p_u32)1536 ? (p_u32)2048 : (p_u32)1024;
    last = kb == (p_u32)2048 ? (p_u32)11 : (p_u32)7;      /* index of the last sector in the bank / device */
    dual = devid == (p_u32)F7_DEVID_F76X && (optcr & F7_OPTCR_NDBANK) == 0u;
    if (dual) {
        g->size = (p_u32)0x20000UL;
        g->snb = (p_u32)0x10 | last;
    } else {
        g->size = (p_u32)0x40000UL;
        g->snb = last;
    }
    g->addr = F7_FLASH_BASE + kb * (p_u32)1024 - g->size;
}

#endif
