/* stm32f746.ld - STM32F745/746/756: 1 MB flash, 320 KB SRAM: DTCM 64 KB (0x20000000, not
 * reachable by DMA, unused here), SRAM1 240 KB (0x20010000), SRAM2 16 KB. Everything lives in
 * SRAM1, where DMA2 can reach it. The code may use the first 768 KB; the tune is in the last
 * 256 KB sector (0x080C0000, see hw.c tune_geometry). */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 768K
    RAM   (rwx) : ORIGIN = 0x20010000, LENGTH = 240K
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
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); } > RAM      /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);
    ASSERT(end + 4096 <= _estack, "less than 4 KB left for the stack")
}
