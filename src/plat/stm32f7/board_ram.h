/* board_ram.h - where RAM objects go on the STM32F7 (platform code).
 *
 * CE_RAM_CPU  an object only the CPU touches, interrupts included: the DTCM (128 KB on the F76x,
 *             64 KB on the F74x; section .ccm of stm32f767.ld / stm32f746.ld, so the shared main.c
 *             and the budget link name it as on the F405; NOLOAD, so main() clears what needs it).
 *             rusEFI's F7 puts its persistent state, the engine and the Lua runtime there too.
 * CE_RAM_DMA  an object a DMA controller reads or writes (the ADC buffer, the knock sampling buffer,
 *             the big buffer): SRAM1, .bss. The D-cache is off (startup.c), so SRAM1 is coherent and
 *             needs no non-cacheable MPU region (rusEFI's NO_CACHE section is that region with the
 *             D-cache on).
 *
 * The rule, as on the F405: nothing in a CE_RAM_CPU object is ever a DMA source or target; a DMA
 * buffer is its own CE_RAM_DMA static. */
#ifndef BOARD_RAM_H
#define BOARD_RAM_H

#define CE_RAM_CPU __attribute__((section(".ccm")))
#define CE_RAM_DMA /* .bss */

/* the most RAM a tune may declare here (docs/TUNE_LAYOUT.md "RAM"; the F405's cap is CE_CFG_RAM_MAX): the budget
   link of build.sh grows the tune to it */
#define CE_PLAT_CFG_RAM_MAX 24576

/* the Lua script page is kept in RAM (main.c page3, SRAM1), BOARD_LUA_SIZE bytes */
#define CE_PAGE3_RESIDENT 1

#endif
