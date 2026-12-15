/* blt.ld - the cefi bootloader on an AT32F435/437: the first 32 KB of flash and the 128 KB of
 * SRAM every part has, except the 32 bytes at its start that the application shares with it
 * (.shared, kept across resets). The application starts at 0x08008000 (the platform's linker
 * script with HAS_BOOTLOADER). rusEFI has no bootloader for the AT32; this follows its F4/F7 layout. */
MEMORY
{
    FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 32K
    SHARED (rw)  : ORIGIN = 0x20000000, LENGTH = 32
    RAM    (rwx) : ORIGIN = 0x20000020, LENGTH = 128K - 32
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
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); _enoinit = .; } > RAM
    .shared (NOLOAD) : { *(.shared*) } > SHARED
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);
    ASSERT(_enoinit + 4096 <= _estack, "less than 4 KB left for the stack")   /* end is in SHARED here */
    /* the stack stays within these 4 KB: the application's .noinit ends 4 KB below the same top (its linker script asserts it) */
    ASSERT(_enoinit <= ORIGIN(RAM) + 16K, "the bootloader's data may reach the application's .noinit")   /* kept from 16 KB on: docs/BOOTLOADER.md */
    _eflash = LOADADDR(.data) + SIZEOF(.data);
    ASSERT(_eflash <= 0x08008000, "the bootloader does not fit its 32 KB")
}
