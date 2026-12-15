/* stm32h723.ld - STM32H723 (1 MB flash in one bank of eight 128 KB sectors, 128 KB DTCM,
 * 320 KB AXI SRAM, SRAM1 and SRAM2 16 KB each in the D2 domain, ITCM 64 KB; RM0468).
 * Same layout as stm32h743.ld, with the differences of the part:
 *
 * Code and constants: flash sectors 0..5 (0x08000000..0x080BFFFF, 768 KB). The tune sits in
 * sectors 6 and 7 (0x080C0000 and 0x080E0000, board_cfg.h): the H723 has one bank, so there is
 * no other bank to read from while one is erased, and an erase stalls the CPU (the F4 does the
 * same).

 * Placement (board_ram.h; docs/TUNE_LAYOUT.md "RAM"), as the F405's but in the H7's memories:
 *   DTCM  .noinit at its fixed start, section .ccm: the CPU-only objects (CE_RAM_CPU: the tune,
 *         its edit state, the engine, the sensor layer, the Lua runtime), then Lua heap region 1,
 *         the margin with the MPU guard at its bottom, the stack reserve and the stack at the
 *         top. Zero wait states, not cached, no DMA. (ChibiOS's H7 scripts, which rusEFI builds
 *         with, have the stacks in the DTCM and data and bss in the AXI SRAM too.)
 *   AXI   .data, .bss, and the leftover as Lua heap region 0 (cached: CPU only).
 *   SRAM1 and SRAM2 (D2, contiguous): the DMA buffers (CE_RAM_DMA, section .dma), 32 KB which startup.c's MPU
 *         region makes non-cacheable.
 * rusEFI's linker script for this part (STM32H723xG_ITCM64k_AXI_NC.ld) also places code in
 * the ITCM and a non-cacheable window in the AXI SRAM; cefi does not use either. */
/* With the bootloader (build.sh BLT=1, the linker symbol HAS_BOOTLOADER, as the F4's and F7's scripts): the
 * application starts after the bootloader's 128 KB (flash sector 0, rusEFI's FlashGetUserProgOffset() on the
 * H7; src/plat/blt/h7/blt.ld), the first 32 bytes of the DTCM are the parameters it shares with the bootloader
 * (.shared, src/plat/blt/blt_shared.c: not initialised, not cleared), and the 64 no-init bytes move to the
 * start of the AXI SRAM, which the bootloader never uses (its data and stack are in the DTCM). Without it
 * nothing changes. */
bl_size    = DEFINED(BLT_SIZE) ? BLT_SIZE : 128K;
flash_off  = DEFINED(HAS_BOOTLOADER) ? bl_size : 0;
shared_len = DEFINED(HAS_BOOTLOADER) ? 32 : 0;
noinit_at  = DEFINED(HAS_BOOTLOADER) ? 0x24000000 : 0x20000000;
ccm_off    = DEFINED(HAS_BOOTLOADER) ? 32 : 64;      /* .shared, or .noinit, ahead of .ccm */
ram_off    = DEFINED(HAS_BOOTLOADER) ? 64 : 0;       /* .noinit ahead of .data */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000 + flash_off, LENGTH = 768K - flash_off
    SHARED (rw) : ORIGIN = 0x20000000, LENGTH = shared_len
    NOINIT (rw) : ORIGIN = noinit_at, LENGTH = 64
    CCM   (rwx) : ORIGIN = 0x20000000 + ccm_off, LENGTH = 128K - ccm_off   /* the DTCM: the CPU's own RAM */
    RAM   (rwx) : ORIGIN = 0x24000000 + ram_off, LENGTH = 320K - ram_off  /* the AXI SRAM */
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
    .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > FLASH   /* libm (Lua) pulls in the unwinder */
    /* kept across a reset: 64 bytes at a fixed place, so that a new firmware started by a software
       reset finds its words where the old one left them */
    .shared (NOLOAD) : { *(.shared*) } > SHARED                  /* kept across a reset */
    .noinit (NOLOAD) : { _snoinit = .; *(.noinit) *(.noinit.*) . = ALIGN(8); _enoinit = .; } > NOINIT   /* dfu_magic first, where it always was */
    ASSERT(_enoinit <= _snoinit + 64, "the no-init words are over their 64 bytes")
    .ccm (NOLOAD) : { . = ALIGN(8); _sccm = .; *(.ccm*) . = ALIGN(8); __ccm_end = .; } > CCM
    _sidata = LOADADDR(.data);
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(8); _ebss = .; } > RAM
    end = .;
    _end = .;
    .dma (NOLOAD) : { . = ALIGN(32); _sdma = .; *(.dma*) . = ALIGN(32); _edma = .; } > SRAM1
    _estack = ORIGIN(CCM) + LENGTH(CCM);

    /* What is left is the Lua heap, in two regions as on the F405 (rusEFI lua_heap.cpp):
         region 0, AXI:  from `end` to the end of the AXI SRAM;
         region 1, DTCM: from the end of .ccm up to the margin and the stack reserve. */
    PROVIDE(ce_stack_min = 16384);       /* the stack reserve of the F7/H7/AT32: Lua's worst C stack at
                                            LUAI_MAXCCALLS 32 measured 8380 B on the M4, the main loop and
                                            the interrupts' frames, and spare */
    PROVIDE(ce_ram_margin = 4096);       /* never allocated: a stack that overruns its reserve meets
                                            this, then the MPU guard (hw_mpu_guard) at its bottom */
    PROVIDE(ce_lua_heap_min = 0);        /* --defsym from build.sh: the least the two regions must add up to */
    __lua_ram_base = ALIGN(end, 8);
    __lua_ram_end = ORIGIN(RAM) + LENGTH(RAM);
    __stack_guard = (_estack - ce_stack_min - ce_ram_margin) & ~31;   /* 32-aligned: the guard sits here */
    __lua_ccm_base = __ccm_end;
    __lua_ccm_end = __stack_guard;
    ASSERT(__lua_ccm_end >= __lua_ccm_base, "less than the stack reserve and the margin left for the stack")
    /* behind the bootloader: what the application keeps over a reset is out of the bootloader's way (its data from
       the DTCM's start, src/plat/blt/h7/blt.ld, and its stack at the DTCM's top) */
    ASSERT(!DEFINED(HAS_BOOTLOADER) || ADDR(.noinit) >= 0x24000000, "the .noinit data is where the bootloader's data may be")
    ASSERT(((__lua_ram_end - __lua_ram_base) + (__lua_ccm_end - __lua_ccm_base)) >= ce_lua_heap_min,
           "less than ce_lua_heap_min left for the Lua heap")
}
