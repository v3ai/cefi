/* board_ram.h - where RAM objects go on the AT32F435/437 (platform code).
 *
 * CE_RAM_CPU  an object only the CPU touches, interrupts included (the F405's CCM, the M7's DTCM)
 * CE_RAM_DMA  an object a DMA controller reads or writes (the ADC buffer, the knock sampling buffer,
 *             the big buffer: the trigger scope's samples)
 *
 * The AT32F435 has one SRAM from 0x20000000 (at32f435.ld: 384 KB, rusEFI's AT32F435ZMxx.ld), no CCM
 * and no data cache: every DMA controller reaches all of it, so both are plain .bss. The names stay,
 * for the shared main.c and the core's ce_bigbuf.c. */
#ifndef BOARD_RAM_H
#define BOARD_RAM_H

#define CE_RAM_CPU /* .bss */
#define CE_RAM_DMA /* .bss */

/* the most RAM a tune may declare here (docs/TUNE_LAYOUT.md "RAM"; the F405's cap is CE_CFG_RAM_MAX): the budget
   link of build.sh grows the tune to it */
#define CE_PLAT_CFG_RAM_MAX 24576

#endif
