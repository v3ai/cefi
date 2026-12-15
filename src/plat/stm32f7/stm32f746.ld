/* stm32f746.ld - STM32F745/746/756: 1 MB flash (single bank), 320 KB SRAM: DTCM 64 KB
 * (0x20000000), SRAM1 240 KB (0x20010000) and SRAM2 16 KB (0x2004C000, right above SRAM1).
 * The code may use the first 512 KB: the tune takes the last two 256 KB sectors, 6 and 7 at
 * 0x08080000 and 0x080C0000 (flash_geom.h). Placement as stm32f767.ld: CPU-only objects and Lua
 * heap region 1 in the DTCM, everything else in SRAM1+SRAM2, Lua heap region 0 above it.
 * Translated from rusEFI firmware/hw_layer/ports/stm32/stm32f7/STM32F7.ld at 4185dc5 (memory map),
 * (C) rusEFI contributors, GPL v3. */
/* With the bootloader (build.sh BLT=1, the linker symbol HAS_BOOTLOADER, as rusEFI's STM32F7.ld): the
 * application starts after the bootloader's 32 KB and the first 32 bytes of SRAM1 are the parameters it
 * shares with the bootloader (.shared, src/plat/blt/blt_shared.c: not initialised, not cleared). Without it
 * nothing changes. */
bl_size    = DEFINED(BLT_SIZE) ? BLT_SIZE : 32K;
flash_off  = DEFINED(HAS_BOOTLOADER) ? bl_size : 0;
shared_len = DEFINED(HAS_BOOTLOADER) ? 32 : 0;
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000 + flash_off, LENGTH = 512K - flash_off
    SHARED (rw) : ORIGIN = 0x20010000, LENGTH = shared_len
    RAM   (rwx) : ORIGIN = 0x20010000 + shared_len, LENGTH = 256K - shared_len
    CCM   (rwx) : ORIGIN = 0x20000000, LENGTH = 64K     /* the DTCM: the CPU's own RAM */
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
    .ccm (NOLOAD) : { *(.ccm*) . = ALIGN(8); __ccm_end = .; } > CCM
    .shared (NOLOAD) : { *(.shared*) } > SHARED                  /* kept across a reset; placed before .data
                                                                    so that `end` below is in RAM */
    _sidata = LOADADDR(.data);
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
    __text_end = _sidata + SIZEOF(.data);          /* the end of the image in flash (hw.c: the tune sectors lie above it) */
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); _enoinit = .; } > RAM      /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);

    PROVIDE(ce_stack_min = 16384);       /* as stm32f767.ld */
    PROVIDE(ce_ram_margin = 4096);
    PROVIDE(ce_lua_heap_min = 0);        /* --defsym from build.sh */
    __lua_ram_base = ALIGN(end, 8);
    __lua_ram_end = (_estack - ce_stack_min - ce_ram_margin) & ~31;
    __lua_ccm_base = __ccm_end;
    __lua_ccm_end = ORIGIN(CCM) + LENGTH(CCM);
    ASSERT(__lua_ram_end >= __lua_ram_base, "less than the stack reserve and the margin left for the stack")
    ASSERT(((__lua_ram_end - __lua_ram_base) + (__lua_ccm_end - __lua_ccm_base)) >= ce_lua_heap_min,
           "less than ce_lua_heap_min left for the Lua heap")
    ASSERT(__text_end <= ORIGIN(FLASH) + LENGTH(FLASH), "the image is over the code area")
    /* the bootloader (src/plat/blt/f7/blt.ld: SRAM1 240 KB) runs its stack from 0x2004C000 down and its data from the
       start of SRAM1: the .noinit data must stay clear of both, or a reset into the bootloader would clobber it */
    ASSERT(!DEFINED(HAS_BOOTLOADER) || _enoinit + 4096 <= 0x2004C000, "the .noinit data is within 4 KB of the bootloader's stack top")
    ASSERT(!DEFINED(HAS_BOOTLOADER) || ADDR(.noinit) >= ORIGIN(RAM) + 16K, "the .noinit data is where the bootloader's data may be")
}
