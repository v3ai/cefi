/* board_ram.h - where RAM objects go on the STM32F405/407 (platform code).
 *
 * CE_RAM_CPU  an object only the CPU touches, interrupts included: the 64 KB CCM (section .ccm
 *             of stm32f405vg.ld; NOLOAD, so main() clears what needs it). No DMA can reach it.
 *             rusEFI puts persistentState, the engine and the Lua runtime there.
 * CE_RAM_DMA  an object a DMA controller reads or writes (the ADC buffer, the knock sampling
 *             buffer, the big buffer: the trigger scope's samples): the main SRAM, .bss.
 *
 * The rule: nothing in a CE_RAM_CPU object is ever a DMA source or target; a DMA buffer is its
 * own CE_RAM_DMA static. (The F7 and H7 will define these as DTCM and a non-cacheable SRAM.)
 * The core's ce_bigbuf.c uses CE_RAM_DMA when it is defined; on the F405 DMA is plain SRAM, which
 * is what it gets by default. */
#ifndef BOARD_RAM_H
#define BOARD_RAM_H

#define CE_RAM_CPU __attribute__((section(".ccm")))
#define CE_RAM_DMA /* .bss */

#endif
