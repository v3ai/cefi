/* ce_bltgeom.h - flash geometry of the MCUs the cefi bootloader runs on (universal C):
 * the sector map, where the bootloader ends, where the application starts and ends (the
 * tune sector is not the bootloader's), the programming unit and the RAM the application's
 * initial stack pointer may point into. Data and arithmetic only, so the host tests check
 * the tables and the update protocol against a model of each flash; the register code that
 * erases and programs lives in src/plat/blt/<mcu>/flash.c.
 *
 * Supported: STM32F4 (F405/407/427/429: 1 MB, 2 MB; the tune stays in sectors 10 and 11), STM32F7 (F74x/F75x/F76x/F77x:
 * 1 MB, 2 MB, single and dual bank), STM32H7 (H743 2 MB in two banks, H723-class 1 MB in one),
 * Artery AT32F435/437 (256 KB, 448 KB, 1024 KB, 4032 KB).
 *
 * Translated from rusEFI (4185dc5): firmware/bootloader/openblt_chibios/openblt_flash.cpp
 * (FlashGetUserProgOffset: BOARD_BOOTLOADER_SIZE, else 128 KB on the H7 and 32 KB elsewhere;
 * isFlashDualBank), firmware/hw_layer/ports/stm32/stm32f4/STM32F4.ld and stm32f7/STM32F7.ld
 * (bootloader_size, flash_start), firmware/hw_layer/ports/stm32/flash_int.cpp (sector
 * numbering: F7 dual bank SNB 0x10 | index, H7 bank relative SNB) and mpu_util.cpp
 * flashSectorSize(); the AT32 sector sizes from cefi's ce_at32.c (ChibiOS hal_efl_lld.c);
 * (C) rusEFI contributors, GPL v3. rusEFI has no bootloader for the AT32: that one follows
 * the F4/F7 scheme (32 KB, same shared RAM protocol). */
#ifndef CE_BLTGEOM_H
#define CE_BLTGEOM_H

#include "port.h"

P_BEGIN_DECLS

#define CE_BLTG_F4    0
#define CE_BLTG_F7    1
#define CE_BLTG_H7    2
#define CE_BLTG_AT32  3
#define CE_BLTG_NMCU  4

#define CE_BLTG_FLASH_BASE ((p_u32)0x08000000UL)
#define CE_BLTG_MAXRUN 8

/* A run of equal sectors. */
typedef struct ce_bltg_run {
    p_u32 start;        /* address of the run's first sector */
    p_u32 count;
    p_u32 size;         /* bytes per sector */
    p_u32 bank;         /* which register set erases and programs it: 0 or 1 */
    p_u32 reg0;         /* the sector number the erase register takes for the first sector
                           (F4: index, F7 dual bank 0x10 | index in bank 2, H7: index in its
                           bank; AT32 erases by address: its index in the bank, unused) */
} ce_bltg_run;

typedef struct ce_bltg_sector {
    p_u32 index;        /* counted from the start of the flash */
    p_u32 start;
    p_u32 size;
    p_u32 bank;
    p_u32 reg;          /* the erase register's sector number (see ce_bltg_run.reg0) */
} ce_bltg_sector;

typedef struct ce_bltgeom {
    int mcu;
    p_u32 flash_kb;
    p_u32 base, size;           /* the flash */
    p_u32 loader;               /* bytes taken by the bootloader (FlashGetUserProgOffset) */
    p_u32 app_base;             /* FlashGetUserProgBaseAddress() */
    p_u32 app_end;              /* first byte the application may not use: the tune */
    p_u32 tune_addr, tune_size;
    unsigned unit;              /* programming unit in bytes */
    unsigned nrun;
    ce_bltg_run run[CE_BLTG_MAXRUN];
} ce_bltgeom;

/* Build the geometry. flash_kb as the part's flash size (the F7's from 0x1FF0F442 and the
   AT32's from its flash size register: anything else than the sizes above is refused);
   dual_bank: F7 only, 1 when the device is in dual bank mode (F76x/F77x with
   FLASH_OPTCR.nDBANK cleared, rusEFI isFlashDualBank()); the F4's 2 MB parts are always
   two banks. Returns 0, or -1 for an unknown MCU or size. */
int ce_bltg_init(ce_bltgeom *g, int mcu, p_u32 flash_kb, int dual_bank);

p_u32 ce_bltg_nsectors(const ce_bltgeom *g);
/* the sector holding addr; 0, or -1 if addr is outside the flash */
int ce_bltg_locate(const ce_bltgeom *g, p_u32 addr, ce_bltg_sector *s);
/* the sector with this index; 0, or -1 */
int ce_bltg_sector_at(const ce_bltgeom *g, p_u32 index, ce_bltg_sector *s);
/* the span of whole sectors touched by [addr, addr + len): *lo = first byte of the first,
   *hi = first byte after the last. 0, or -1 if the range is empty or leaves the flash. */
int ce_bltg_span(const ce_bltgeom *g, p_u32 addr, p_u32 len, p_u32 *lo, p_u32 *hi);

/* the bootloader and the tune start and end on sector boundaries, the application is at
   least one sector and its base fits a vector table: 1 if so */
int ce_bltg_valid(const ce_bltgeom *g);

/* VTOR alignment (ARMv7-M): the table is aligned to the next power of two of its size in
   bytes, 128 at least. nirq: the device's interrupt count. */
p_u32 ce_bltg_vtor_align(p_u32 nirq);

/* the application's first two vector words (initial SP, reset vector) are plausible: SP
   4-aligned and in the MCU's RAM (the end of a RAM counts), the reset vector odd (Thumb)
   and inside the application area */
int ce_bltg_vt_ok(const ce_bltgeom *g, p_u32 sp, p_u32 pc);

P_END_DECLS

#endif /* CE_BLTGEOM_H */
