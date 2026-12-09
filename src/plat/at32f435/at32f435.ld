/* at32f435.ld - AT32F435/437: flash at 0x08000000 (256 KB .. 4032 KB by part; the tune
 * storage is the last 128 KB, so the code must end below __code_limit, which build.sh
 * passes in from the board's BOARD_FLASH_KB with -Wl,--defsym=__code_limit=), and the
 * 128 KB of SRAM every part has at 0x20000000 whatever the user system data EOPB0
 * selects (rusEFI's AT32F435ZMxx.ld uses 64 KB + 320 KB, which needs EOPB0 programmed
 * for the extended SRAM; cefi stays within the smallest setting). */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 4032K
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
    _eflash = LOADADDR(.data) + SIZEOF(.data);
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); } > RAM      /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);
    ASSERT(end + 4096 <= _estack, "less than 4 KB left for the stack")
    ASSERT(_eflash <= 0x08000000 + __code_limit, "the code reaches into the tune storage (flash too small for this image)")
}
