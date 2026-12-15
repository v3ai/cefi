/* board_ram.h - where RAM objects go on the STM32H743 / H723 (platform code).
 *
 * CE_RAM_CPU  an object only the CPU touches, interrupts included: the 128 KB DTCM (section .ccm
 *             of stm32h743.ld / stm32h723.ld, so the shared main.c and the budget link name it as on
 *             the F405; NOLOAD there, cleared by startup.c). Zero wait states, not cached; DMA1 and
 *             DMA2 cannot reach it.
 * CE_RAM_DMA  an object a DMA controller reads or writes (the ADC buffer, the knock sampling buffer,
 *             the big buffer: the trigger scope's samples): the first 32 KB of the D2 SRAM (section
 *             .dma), which startup.c's MPU region makes non-cacheable.
 * The rest (.data, .bss) is in the AXI SRAM, which the D-cache covers: it is for the CPU, and a
 * buffer there must not be given to a DMA.
 *
 * The rule, as on the F405: nothing in a CE_RAM_CPU object is ever a DMA source or target; a DMA
 * buffer is its own CE_RAM_DMA static. */
#ifndef BOARD_RAM_H
#define BOARD_RAM_H

#define CE_RAM_CPU __attribute__((section(".ccm")))
#define CE_RAM_DMA __attribute__((section(".dma")))

/* the most RAM a tune may declare here (docs/TUNE_LAYOUT.md "RAM"; the F405's cap is CE_CFG_RAM_MAX): the budget
   link of build.sh grows the tune to it */
#define CE_PLAT_CFG_RAM_MAX 24576

/* the RAM holds the Lua script page at the board's size (BOARD_LUA_SIZE) */
#define CE_PAGE3_RESIDENT 1

#endif
