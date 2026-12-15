/* mps2.ld - QEMU mps2-an386 (Cortex-M4): 4 MB code SRAM at 0, 4 MB data SRAM at 0x20000000 (the stack and .data) and the
   16 MB PSRAM at 0x21000000 for .bss: the tests (the SD card and log files on RAM disks, every library on a tune) need more than 4 MB.
   mps2-an500 (Cortex-M7, armtest7) has the same two SRAMs and its PSRAM at 0x60000000: --defsym=ce_psram=0x60000000 */
MEMORY
{
    ROM (rx)  : ORIGIN = 0x00000000, LENGTH = 4M
    RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 4M
    PSRAM (rwx) : ORIGIN = DEFINED(ce_psram) ? ce_psram : 0x21000000, LENGTH = 16M
}
ENTRY(Reset_Handler)
SECTIONS
{
    .text : {
        KEEP(*(.isr_vector))
        *(.text*)
        *(.rodata*)
        KEEP(*(.init)) KEEP(*(.fini))
        . = ALIGN(4);
    } > ROM
    .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > ROM   /* libm (Lua) pulls in the unwinder */
    _sidata = LOADADDR(.data);
    .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > ROM
    end = .;                               /* the C library's heap: from here up to the stack. newlib's _sbrk refuses */
    _end = .;                              /* memory above the stack pointer, so it cannot start behind .bss (PSRAM) */
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > PSRAM
    _estack = ORIGIN(RAM) + LENGTH(RAM);   /* the stack: the top of the 4 MB SRAM */
}
