/* stm32h723.ld - STM32H723 (1 MB flash in one bank of eight 128 KB sectors, 128 KB DTCM,
 * 320 KB AXI SRAM, SRAM1 and SRAM2 16 KB each in the D2 domain, ITCM 64 KB; RM0468).
 * Same layout as stm32h743.ld, with the differences of the part:
 *
 * Code and constants: flash sectors 0..6 (0x08000000..0x080DFFFF, 896 KB). The tune sits in
 * sector 7 (0x080E0000, board_cfg.h): the H723 has one bank, so there is no other bank to
 * read from while it is erased, and a burn stalls the CPU (the F4 does the same).
 * Variables, the stack and .noinit: the DTCM (fast, uncached, no DMA access).
 * DMA buffers (section .dma): SRAM1 and SRAM2 together, 32 KB at 0x30000000 (they are
 * contiguous), which startup.c's MPU region makes non-cacheable.
 * rusEFI's linker script for this part (STM32H723xG_ITCM64k_AXI_NC.ld) also places code in
 * the ITCM and a non-cacheable window in the AXI SRAM; cefi does not use either. */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 896K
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
