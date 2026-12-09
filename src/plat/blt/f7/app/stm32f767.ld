/* stm32f767.ld - STM32F765/767/769 (and F777/779): 2 MB flash, 512 KB SRAM of which DTCM 128 KB
 * (0x20000000, not reachable by DMA, unused here), SRAM1 368 KB (0x20020000) and SRAM2 16 KB
 * (0x2007C000). Everything lives in SRAM1, where DMA2 (ADC1/ADC3) can reach it. The code may
 * use the first 768 KB; the tune is in the last flash sector (see hw.c tune_geometry), which
 * is at 0x081C0000 or above on a 2 MB part and 0x080C0000 or above on a 1 MB one. */
/* With the bootloader (BLT=1, the linker symbol HAS_BOOTLOADER, as rusEFI's STM32F7.ld): the
 * application starts after the bootloader's 32 KB and the first 32 bytes of RAM are the
 * parameters it shares with the bootloader (.shared, not initialised, not cleared). Without it
 * nothing changes. */
bl_size    = DEFINED(BLT_SIZE) ? BLT_SIZE : 32K;
flash_off  = DEFINED(HAS_BOOTLOADER) ? bl_size : 0;
shared_len = DEFINED(HAS_BOOTLOADER) ? 32 : 0;
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000 + flash_off, LENGTH = 768K - flash_off
    SHARED (rw) : ORIGIN = 0x20020000, LENGTH = shared_len
    RAM   (rwx) : ORIGIN = 0x20020000 + shared_len, LENGTH = 368K - shared_len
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
}
