/* stm32f405vg.ld - STM32F405VG / F407VG: 1 MB flash, 128 KB SRAM + 64 KB CCM.
 * The code may use sectors 0-9 (768 KB); sectors 10 and 11 (0x080C0000 and 0x080E0000, 128 KB each)
 * hold the tune, two copies (ce_store.h, "two sectors").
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
    FLASH (rx)  : ORIGIN = 0x08000000 + flash_off, LENGTH = 768K - flash_off
    SHARED (rw) : ORIGIN = 0x20000000, LENGTH = shared_len
    RAM   (rwx) : ORIGIN = 0x20000000 + shared_len, LENGTH = 128K - shared_len
    CCM   (rwx) : ORIGIN = 0x10000000, LENGTH = 64K     /* core-coupled RAM: CPU-only (no DMA; interrupts may use it) */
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
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); _enoinit = .; } > RAM      /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);

    /* What is left is the Lua heap, in two regions as in rusEFI (lua_heap.cpp: the CCM leftover,
       then the main heap). Nothing is placed in them here; the Lua port's allocator takes them as
       ce_lua_region (docs/TUNE_LAYOUT.md, "RAM").
         region 0, SRAM: from `end` up to the margin and the stack reserve;
         region 1, CCM:  from the end of .ccm to the end of the CCM. */
    PROVIDE(ce_stack_min = 12288);       /* the stack reserve: Lua's worst C stack at LUAI_MAXCCALLS 32
                                            measured 8380 B, the main loop above it about 1.5 KB, the
                                            interrupts' frames about 1.2 KB, and some spare */
    PROVIDE(ce_ram_margin = 3840);       /* never allocated: a stack that overruns its reserve meets
                                            this, then the MPU guard (hw_mpu_guard) at its bottom */
    PROVIDE(ce_lua_heap_min = 0);        /* the least the two regions must add up to: 0 until the Lua
                                            port is linked (--defsym; CE_LUA_HEAP_MIN is 55296, the
                                            need of an 8270-byte script) */
    __lua_ram_base = ALIGN(end, 8);
    __lua_ram_end = (_estack - ce_stack_min - ce_ram_margin) & ~31;   /* 32-aligned: the guard sits here */
    __lua_ccm_base = __ccm_end;
    __lua_ccm_end = ORIGIN(CCM) + LENGTH(CCM);
    ASSERT(__lua_ram_end >= __lua_ram_base, "less than the stack reserve and the margin left for the stack")
    ASSERT(((__lua_ram_end - __lua_ram_base) + (__lua_ccm_end - __lua_ccm_base)) >= ce_lua_heap_min,
           "less than ce_lua_heap_min left for the Lua heap")
}
