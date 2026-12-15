/* blt.ld - the cefi bootloader on an STM32H743: flash sector 0 (128 KB, rusEFI's
 * FlashGetUserProgOffset() for the H7), the DTCM except the 32 bytes at its start that the
 * application shares with it (.shared, kept across resets), and the 32 KB of SRAM1 that
 * startup.c's MPU region makes non-cacheable for the USB and DMA buffers (.dma). The application
 * starts at 0x08020000 (the platform's linker script with HAS_BOOTLOADER). */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
    SHARED (rw) : ORIGIN = 0x20000000, LENGTH = 32
    DTCM  (rwx) : ORIGIN = 0x20000020, LENGTH = 128K - 32
    SRAM1 (rwx) : ORIGIN = 0x30000000, LENGTH = 32K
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
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > DTCM AT > FLASH
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > DTCM
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); _enoinit = .; } > DTCM
    .ccm (NOLOAD) : { . = ALIGN(8); _sccm = .; *(.ccm*) . = ALIGN(8); __ccm_end = .; } > DTCM   /* the platform's startup.c clears it (none here) */
    .shared (NOLOAD) : { *(.shared*) } > SHARED
    end = .;
    _end = .;
    _estack = ORIGIN(DTCM) + LENGTH(DTCM);
    ASSERT(_enoinit + 4096 <= _estack, "less than 4 KB left for the stack")   /* end is in SHARED here */
    /* a size limit only: the application keeps its no-init words in the AXI SRAM (0x24000000, its linker script with
       HAS_BOOTLOADER), which the bootloader never touches, and shares only .shared with it here */
    ASSERT(_enoinit <= ORIGIN(DTCM) + 16K, "the bootloader's data are over 16 KB of the DTCM")
    .dma (NOLOAD) : { . = ALIGN(32); _sdma = .; *(.dma*) . = ALIGN(32); _edma = .; } > SRAM1
}
