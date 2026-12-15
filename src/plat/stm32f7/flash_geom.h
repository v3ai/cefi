/* flash_geom.h - where the STM32F7 keeps the tune: the last two flash sectors of the part, two
 * copies (ce_store.h, "two sectors, A/B"). Pure function of the flash size, the part family and
 * the option bytes, in universal C so the host tests (tests/test_f7.c) can check it; hw.c feeds
 * it from the registers.
 *
 * Translated from rusEFI firmware/hw_layer/ports/stm32/stm32f7/mpu_util.cpp (flashSectorSize,
 * determineDevice, getFlashAddrFirstCopy/SecondCopy) and flash_int.cpp (the bank-2 SNB rule) at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Sector layout of the F7 (ST RM0385 / RM0410, AN4826; rusEFI's flashSectorSize() table):
 *   single bank (F74x/F75x always, F76x/F77x with nDBANK set, the factory state; rusEFI's
 *   option-bytes-f767.json leaves it set too):
 *     sectors 0-3 32 KB, 4 128 KB, 5.. 256 KB; 8 sectors on a 1 MB part, 12 on a 2 MB part
 *   dual bank (F76x/F77x with nDBANK cleared):
 *     two banks of 16 KB x4, 64 KB, 128 KB x7 (x3 on 1 MB parts), the second bank's numbers in
 *     FLASH_CR.SNB being 0x10 + its index in the bank (flash_int.cpp)
 * The tune takes the last two sectors of the device:
 *   2 MB single bank: sectors 10, 11 (256 KB) at 0x08180000 / 0x081C0000 (rusEFI's copies with
 *                     EFI_FLASH_USE_1500_OF_2MB; without it rusEFI uses sectors 8 and 9)
 *   2 MB dual bank:   bank-2 sectors 10, 11 (128 KB) at 0x081C0000 / 0x081E0000 (rusEFI: 12, 14)
 *   1 MB dual bank:   bank-2 sectors 6, 7 (128 KB) at 0x080C0000 / 0x080E0000 (rusEFI's 18, 19)
 *   1 MB single bank: sectors 6, 7 (256 KB) at 0x08080000 / 0x080C0000, only when the code ends
 *                     below 0x08080000 (512 KB: the F746 linker script). rusEFI stops with a
 *                     critical error on this layout ("not enough space for program plus two
 *                     config copies"); with the 768 KB F76x image cefi has no tune storage there.
 *   any other flash size: no tune storage (size 0), as rusEFI's "Unrecognized flash memory
 *                     layout" critical error.
 * Whether the part has the nDBANK bit at all is a build-time fact (the F74x/F75x have another
 * bit there), as in rusEFI, which compiles isDualBank() only for the F76x/F77x. */
#ifndef F7_FLASH_GEOM_H
#define F7_FLASH_GEOM_H

#include "port.h"

#define F7_FLASH_BASE  ((p_u32)0x08000000UL)
#define F7_OPTCR_NDBANK ((p_u32)0x20000000UL)

typedef struct f7_tune_geom {
    p_u32 addr[2];   /* first byte of tune sectors A and B */
    p_u32 size;      /* the size of each; 0: this part has no room for the tune */
    p_u32 snb[2];    /* the FLASH_CR.SNB value that erases each */
} f7_tune_geom;

/* kb: flash size in KB from the 0x1FF0F442 register; ndbank_part: 1 on the F76x/F77x (the parts
   with the nDBANK option bit); optcr: FLASH_OPTCR; code_end: the first address past the image */
static void f7_tune_geometry(f7_tune_geom *g, p_u32 kb, int ndbank_part, p_u32 optcr, p_u32 code_end)
{
    int dual = ndbank_part && (optcr & F7_OPTCR_NDBANK) == 0u;

    g->addr[0] = g->addr[1] = 0;
    g->snb[0] = g->snb[1] = 0;
    g->size = 0;
    if (kb != (p_u32)1024 && kb != (p_u32)2048)
        return;
    if (dual) {
        g->size = (p_u32)0x20000UL;
        g->snb[1] = (p_u32)0x10 | (kb == (p_u32)2048 ? (p_u32)11 : (p_u32)7);
    } else {
        g->size = (p_u32)0x40000UL;
        g->snb[1] = kb == (p_u32)2048 ? (p_u32)11 : (p_u32)7;
    }
    g->snb[0] = g->snb[1] - 1u;
    g->addr[1] = F7_FLASH_BASE + kb * (p_u32)1024 - g->size;
    g->addr[0] = g->addr[1] - g->size;
    if (code_end > g->addr[0]) {                  /* the image reaches the tune: no storage */
        g->addr[0] = g->addr[1] = 0;
        g->snb[0] = g->snb[1] = 0;
        g->size = 0;
    }
}

#endif
