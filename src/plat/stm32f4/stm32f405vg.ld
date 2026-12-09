/* stm32f405vg.ld - STM32F405VG / F407VG: 1 MB flash, 128 KB SRAM (+64 KB CCM: Lua's heap, if built in).
 * The code may use sectors 0-10 (896 KB); sector 11 (0x080E0000, 128 KB) holds the tune. */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 896K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
    CCM   (rwx) : ORIGIN = 0x10000000, LENGTH = 64K     /* core-coupled RAM: CPU-only (no DMA; interrupts may use it) */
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
    .ccm (NOLOAD) : { *(.ccm*) . = ALIGN(4); } > CCM
    _sidata = LOADADDR(.data);
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
    .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(4); } > RAM      /* kept across a reset */
    end = .;
    _end = .;
    _estack = ORIGIN(RAM) + LENGTH(RAM);
    /* the stack reserve: 4 KB; the Lua firmware (build.sh LUA_FW=1) asks for 36 KB with
       --defsym, as Lua's parser and GC recurse on the main stack (src/lua/README.md) */
    PROVIDE(ce_stack_min = 4096);
    ASSERT(end + ce_stack_min <= _estack, "less than the stack reserve left for the stack")
}
