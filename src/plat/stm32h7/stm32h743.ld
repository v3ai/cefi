/* stm32h743.ld - STM32H743 (2 MB flash in two 1 MB banks, 128 KB DTCM, 512 KB AXI SRAM,
 * SRAM1..3 in the D2 domain, ITCM 64 KB).
 *
 * Code and constants: flash bank 1 only (0x08000000..0x080FFFFF). The tune sits in the
 * last sector of bank 2 (0x081E0000, board_cfg.h), so a burn never stalls instruction
 * fetch: the two banks read-while-write.
 * Variables, the stack and .noinit: the DTCM (fast, uncached, no DMA access).
 * DMA buffers (section .dma): the first 32 KB of SRAM1, which startup.c's MPU region
 * makes non-cacheable. */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
    DTCM  (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
    SRAM1 (rwx) : ORIGIN = 0x30000000, LENGTH = 32K
}
ENTRY(Reset_Handler)
SECTIONS
{
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : {
        *(.text*)
        *(.rodata*)
        KEEP(*(.init)) KEEP(*(.fini))
        . = ALIGN(4);
    } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH
    _sidata = LOADADDR(.data);
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > DTCM AT > FLASH
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > DTCM
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); } > DTCM      /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(DTCM) + LENGTH(DTCM);
    ASSERT(end + 4096 <= _estack, "less than 4 KB left for the stack")
    .dma (NOLOAD) : { . = ALIGN(32); _sdma = .; *(.dma*) . = ALIGN(32); _edma = .; } > SRAM1
}
