/* blt.ld - the cefi bootloader on an STM32F7: the first 32 KB of flash (rusEFI's STM32F7.ld
 * bootloader_size; sector 0 of a single bank part, sectors 0 and 1 of a dual bank one), the
 * RAM the application uses (SRAM1, where its stack and .bss are) except the 32 bytes at its
 * start that the application shares with it (.shared, kept across resets). The application
 * starts at 0x08008000 (the platform's linker script with HAS_BOOTLOADER). Link with
 * -Wl,--defsym=STM32F746=1 for the F745/746/756 (SRAM1 at 0x20010000, 240 KB). */
ram_org = DEFINED(STM32F746) ? 0x20010000 : 0x20020000;
ram_len = DEFINED(STM32F746) ? 240K : 368K;
MEMORY
{
    FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 32K
    SHARED (rw)  : ORIGIN = ram_org, LENGTH = 32
    RAM    (rwx) : ORIGIN = ram_org + 32, LENGTH = ram_len - 32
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
    /* the stack stays within these 4 KB: the application's .noinit ends 4 KB below the same top (its linker script asserts it) */
    ASSERT(_ebss <= ORIGIN(RAM) + 16K, "the bootloader's data may reach the application's .noinit")   /* kept from 16 KB on: docs/BOOTLOADER.md */
}
