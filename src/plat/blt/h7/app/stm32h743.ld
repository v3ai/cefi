/* stm32h743.ld - STM32H743 (2 MB flash in two 1 MB banks, 128 KB DTCM, 512 KB AXI SRAM,
 * SRAM1..3 in the D2 domain, ITCM 64 KB).
 *
 * Code and constants: flash bank 1 only (0x08000000..0x080FFFFF). The tune sits in the
 * last sector of bank 2 (0x081E0000, board_cfg.h), so a burn never stalls instruction
 * fetch: the two banks read-while-write.
 * Variables, the stack and .noinit: the DTCM (fast, uncached, no DMA access).
 * DMA buffers (section .dma): the first 32 KB of SRAM1, which startup.c's MPU region
 * makes non-cacheable. */
/* With the bootloader (BLT=1, the linker symbol HAS_BOOTLOADER): the application starts after the
 * bootloader's 128 KB (sector 0, FlashGetUserProgOffset() of rusEFI on the H7) and the first 32
 * bytes of the DTCM are the parameters it shares with the bootloader (.shared, not initialised,
 * not cleared). Without it nothing changes. */
bl_size    = DEFINED(BLT_SIZE) ? BLT_SIZE : 128K;
flash_off  = DEFINED(HAS_BOOTLOADER) ? bl_size : 0;
shared_len = DEFINED(HAS_BOOTLOADER) ? 32 : 0;
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000 + flash_off, LENGTH = 1024K - flash_off
    SHARED (rw) : ORIGIN = 0x20000000, LENGTH = shared_len
    DTCM  (rwx) : ORIGIN = 0x20000000 + shared_len, LENGTH = 128K - shared_len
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
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); _enoinit = .; } > DTCM      /* kept across a reset */
    .shared (NOLOAD) : { *(.shared*) } > SHARED                  /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(DTCM) + LENGTH(DTCM);
    ASSERT(end + 4096 <= _estack, "less than 4 KB left for the stack")
    /* the bootloader (blt.ld) runs its stack from the same _estack: .noinit (the ECC scan guard,
       the kept RAM) must stay clear of its 4 KB, or a reset into the bootloader would clobber it.
       (end is in the SHARED region at this point, so it is _enoinit that counts.) */
    ASSERT(_enoinit + 4096 <= _estack, "the .noinit data is within 4 KB of the stack top the bootloader uses")
    .dma (NOLOAD) : { . = ALIGN(32); _sdma = .; *(.dma*) . = ALIGN(32); _edma = .; } > SRAM1
}
