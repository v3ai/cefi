/* at32f435.ld - AT32F435/437: flash at 0x08000000 (256 KB .. 4032 KB by part; the tune
 * storage is the last 128 KB, so the code must end below __code_limit, which build.sh
 * passes in from the board's BOARD_FLASH_KB with -Wl,--defsym=__code_limit=), and the
 * 128 KB of SRAM every part has at 0x20000000 whatever the user system data EOPB0
 * selects (rusEFI's AT32F435ZMxx.ld uses 64 KB + 320 KB, which needs EOPB0 programmed
 * for the extended SRAM; cefi stays within the smallest setting). */
/* With the bootloader (BLT=1, the linker symbol HAS_BOOTLOADER): the application starts after the
 * bootloader's 32 KB and the first 32 bytes of RAM are the parameters it shares with the
 * bootloader (.shared, not initialised, not cleared). Without it nothing changes. */
bl_size    = DEFINED(BLT_SIZE) ? BLT_SIZE : 32K;
flash_off  = DEFINED(HAS_BOOTLOADER) ? bl_size : 0;
shared_len = DEFINED(HAS_BOOTLOADER) ? 32 : 0;
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000 + flash_off, LENGTH = 4032K - flash_off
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
    _eflash = LOADADDR(.data) + SIZEOF(.data);
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); _enoinit = .; } > RAM      /* kept across a reset */
    .shared (NOLOAD) : { *(.shared*) } > SHARED                  /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);
    ASSERT(end + 4096 <= _estack, "less than 4 KB left for the stack")
    /* the bootloader (blt.ld) runs its stack from the same _estack: .noinit (the ECC scan guard,
       the kept RAM) must stay clear of its 4 KB, or a reset into the bootloader would clobber it.
       (end is in the SHARED region at this point, so it is _enoinit that counts.) */
    ASSERT(_enoinit + 4096 <= _estack, "the .noinit data is within 4 KB of the stack top the bootloader uses")
    ASSERT(_eflash <= 0x08000000 + __code_limit, "the code reaches into the tune storage (flash too small for this image)")
}
