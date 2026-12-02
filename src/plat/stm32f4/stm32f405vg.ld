/* stm32f405vg.ld - STM32F405VG / F407VG: 1 MB flash, 128 KB SRAM (+64 KB CCM, unused).
 * The code may use sectors 0-10 (896 KB); sector 11 (0x080E0000, 128 KB) holds the tune. */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 896K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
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
