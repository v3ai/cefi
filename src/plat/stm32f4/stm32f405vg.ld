/* stm32f405vg.ld - STM32F405VG / F407VG: 1 MB flash, 128 KB SRAM (+64 KB CCM, unused).
 * The code may use sectors 0-10 (896 KB); sector 11 (0x080E0000, 128 KB) holds the tune.
 *
 * With the bootloader (build.sh BLT=1, the linker symbol HAS_BOOTLOADER, like rusEFI's
 * STM32F4.ld): the application starts after the bootloader's 32 KB (sectors 0 and 1) and
 * the first 16 bytes of RAM are the parameters it shares with the bootloader (.shared,
 * not initialised, not cleared). Without it nothing changes: flash from 0x08000000, all
 * the RAM. */
bl_size    = DEFINED(BLT_SIZE) ? BLT_SIZE : 32K;
flash_off  = DEFINED(HAS_BOOTLOADER) ? bl_size : 0;
shared_len = DEFINED(HAS_BOOTLOADER) ? 16 : 0;
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000 + flash_off, LENGTH = 896K - flash_off
    SHARED (rw) : ORIGIN = 0x20000000, LENGTH = shared_len
    RAM   (rwx) : ORIGIN = 0x20000000 + shared_len, LENGTH = 128K - shared_len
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
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); } > RAM      /* kept across a reset */
    .shared (NOLOAD) : { *(.shared*) } > SHARED                  /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);
    ASSERT(end + 4096 <= _estack, "less than 4 KB left for the stack")
}
