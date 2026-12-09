/* blt.ld - the cefi bootloader on an STM32F405/407: the first 32 KB of flash (sectors 0
 * and 1), all the RAM except the 16 bytes at its start that the application shares with it
 * (.shared, kept across resets). The application starts at 0x08008000
 * (stm32f405vg.ld with HAS_BOOTLOADER). */
MEMORY
{
    FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 32K
    SHARED (rw)  : ORIGIN = 0x20000000, LENGTH = 16
    RAM    (rwx) : ORIGIN = 0x20000010, LENGTH = 128K - 16
}
ENTRY(Reset_Handler)
SECTIONS
{
    .isr_vector : { _isr_vector = .; KEEP(*(.isr_vector)) } > FLASH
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
    .shared (NOLOAD) : { *(.shared*) } > SHARED
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);
    ASSERT(_ebss + 4096 <= _estack, "less than 4 KB left for the stack")   /* _ebss: end is in SHARED here */
}
