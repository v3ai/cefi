/* at32f435.ld - AT32F435/437: flash at 0x08000000 (256 KB .. 4032 KB by part; the tune's two copies
 * are the last 2 x 128 KB, so the code must end below __code_limit, which build.sh passes in from the
 * board's BOARD_FLASH_KB with -Wl,--defsym=__code_limit=), and the SRAM at 0x20000000: 384 KB, as
 * rusEFI's AT32F435ZMxx.ld ("default settings", 64 KB + 320 KB).
 * How much SRAM the chip has is set by EOPB0 of the user system data (ce_at32_ram_kb, rusEFI's
 * at32GetRamSizeKb: the more RAM, the less zero-wait flash); 384 KB needs its low three bits to be 2 or
 * less on a 1024 or 4032 KB part. A chip set to less does not start this firmware: the first push
 * faults, and the pins stay inputs (docs/AT32F435.md). */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 4032K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 384K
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
    .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > FLASH   /* libm (Lua) pulls in the unwinder */
    _sidata = LOADADDR(.data);
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
    _eflash = LOADADDR(.data) + SIZEOF(.data);
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); } > RAM      /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);

    /* What is left is the Lua heap (docs/TUNE_LAYOUT.md, "RAM"), one region here: region 0 from `end`
       up to the margin and the stack reserve. Region 1 (the F405's CCM) is empty: there is none. */
    PROVIDE(ce_stack_min = 16384);       /* the stack reserve (the plan's for the F7, H7 and AT32) */
    PROVIDE(ce_ram_margin = 4096);       /* never allocated: a stack that overruns its reserve meets
                                            this, then the MPU guard (hw_mpu_guard) at its bottom */
    PROVIDE(ce_lua_heap_min = 0);        /* the least the regions must add up to (--defsym, build.sh) */
    __lua_ram_base = ALIGN(end, 8);
    __lua_ram_end = (_estack - ce_stack_min - ce_ram_margin) & ~31;   /* 32-aligned: the guard sits here */
    __lua_ccm_base = __lua_ram_end;
    __lua_ccm_end = __lua_ram_end;
    ASSERT(__lua_ram_end >= __lua_ram_base, "less than the stack reserve and the margin left for the stack")
    ASSERT(((__lua_ram_end - __lua_ram_base) + (__lua_ccm_end - __lua_ccm_base)) >= ce_lua_heap_min,
           "less than ce_lua_heap_min left for the Lua heap")
    ASSERT(_eflash <= 0x08000000 + __code_limit, "the code reaches into the tune's flash sectors (flash too small for this image)")
}
