/* at32f435.ld - AT32F435/437: flash at 0x08000000 (256 KB .. 4032 KB by part; the tune's two copies
 * are the last 2 x 128 KB, so the code must end below __code_limit, which build.sh passes in from the
 * board's BOARD_FLASH_KB with -Wl,--defsym=__code_limit=), and the SRAM at 0x20000000: 384 KB, as
 * rusEFI's AT32F435ZMxx.ld ("default settings", 64 KB + 320 KB).
 * How much SRAM the chip has is set by EOPB0 of the user system data (ce_at32_ram_kb, rusEFI's
 * at32GetRamSizeKb: the more RAM, the less zero-wait flash); 384 KB needs its low three bits to be 2 or
 * less on a 1024 or 4032 KB part. A chip set to less does not start this firmware: the first push
 * faults, and the pins stay inputs (docs/AT32F435.md). */
/* With the bootloader (build.sh BLT=1, the linker symbol HAS_BOOTLOADER; rusEFI has none for the AT32, this is
 * the F4/F7 layout of src/plat/blt/at32/blt.ld): the application starts after the bootloader's 32 KB and the
 * first 32 bytes of the SRAM are the parameters it shares with the bootloader (.shared,
 * src/plat/blt/blt_shared.c: not initialised, not cleared). Without it nothing changes. */
bl_size    = DEFINED(BLT_SIZE) ? BLT_SIZE : 32K;
flash_off  = DEFINED(HAS_BOOTLOADER) ? bl_size : 0;
shared_len = DEFINED(HAS_BOOTLOADER) ? 32 : 0;
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000 + flash_off, LENGTH = 4032K - flash_off
    SHARED (rw) : ORIGIN = 0x20000000, LENGTH = shared_len
    RAM   (rwx) : ORIGIN = 0x20000000 + shared_len, LENGTH = 384K - shared_len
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
    .shared (NOLOAD) : { *(.shared*) } > SHARED                  /* kept across a reset; placed before .data
                                                                    so that `end` below is in RAM */
    _sidata = LOADADDR(.data);
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
    _eflash = LOADADDR(.data) + SIZEOF(.data);
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
    /* behind the bootloader the .noinit data (the fault record) starts no lower than 0x20020000, above all the RAM the
       bootloader uses (src/plat/blt/at32/blt.ld: its data from the start of the SRAM, its stack from 0x20020000 down), so
       a reset through the bootloader keeps it however large .bss grows; the SRAM this skips is Lua heap region 1 */
    __gap_base = .;
    .noinit (DEFINED(HAS_BOOTLOADER) ? MAX(., 0x20020000) : .) (NOLOAD) : { *(.noinit*) . = ALIGN(4); _enoinit = .; } > RAM      /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);

    /* What is left is the Lua heap (docs/TUNE_LAYOUT.md, "RAM"): region 0 from `end` up to the margin and the stack
       reserve; region 1 (the F405's CCM) is the SRAM between .bss and .noinit that a build behind the bootloader skips
       (above), empty otherwise. */
    PROVIDE(ce_stack_min = 16384);       /* the stack reserve (the plan's for the F7, H7 and AT32) */
    PROVIDE(ce_ram_margin = 4096);       /* never allocated: a stack that overruns its reserve meets
                                            this, then the MPU guard (hw_mpu_guard) at its bottom */
    PROVIDE(ce_lua_heap_min = 0);        /* the least the regions must add up to (--defsym, build.sh) */
    __lua_ram_base = ALIGN(end, 8);
    __lua_ram_end = (_estack - ce_stack_min - ce_ram_margin) & ~31;   /* 32-aligned: the guard sits here */
    __lua_ccm_base = ALIGN(__gap_base, 8);
    __lua_ccm_end = MAX(ADDR(.noinit) & ~7, __lua_ccm_base);
    ASSERT(__lua_ram_end >= __lua_ram_base, "less than the stack reserve and the margin left for the stack")
    ASSERT(((__lua_ram_end - __lua_ram_base) + (__lua_ccm_end - __lua_ccm_base)) >= ce_lua_heap_min,
           "less than ce_lua_heap_min left for the Lua heap")
    ASSERT(_eflash <= 0x08000000 + __code_limit, "the code reaches into the tune's flash sectors (flash too small for this image)")
    ASSERT(!DEFINED(HAS_BOOTLOADER) || ADDR(.noinit) >= 0x20020000, "the .noinit data is in the bootloader's RAM")
}
