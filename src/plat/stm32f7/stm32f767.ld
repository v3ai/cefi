/* stm32f767.ld - STM32F765/767/769 (and F777/779): 2 MB flash, 512 KB SRAM of which DTCM 128 KB
 * (0x20000000, not reachable by DMA, unused here), SRAM1 368 KB (0x20020000) and SRAM2 16 KB
 * (0x2007C000). Everything lives in SRAM1, where DMA2 (ADC1/ADC3) can reach it. The code may
 * use the first 768 KB; the tune is in the last flash sector (see hw.c tune_geometry), which
 * is at 0x081C0000 or above on a 2 MB part and 0x080C0000 or above on a 1 MB one. */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 768K
    RAM   (rwx) : ORIGIN = 0x20020000, LENGTH = 368K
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
