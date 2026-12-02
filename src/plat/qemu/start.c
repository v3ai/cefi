/* start.c - bare Cortex-M4 start-up for running the test suite in QEMU (mps2-an386)
 * with semihosting. Not universal C: this is the platform part (UNIVERSAL_C.md 11). */
#include <stdlib.h>

extern unsigned long _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern int main(void);
extern void initialise_monitor_handles(void);

void Reset_Handler(void);
void Fault_Handler(void);
void _init(void);
void _fini(void);

/* no C++ constructors here; newlib's init/fini arrays still want these */
void _init(void) {}
void _fini(void) {}

void Reset_Handler(void)
{
    unsigned long *src = &_sidata, *dst = &_sdata;

    while (dst < &_edata)
        *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++)
        *dst = 0;
    initialise_monitor_handles();
    exit(main());
}

void Fault_Handler(void)
{
    exit(99);
}

__attribute__((section(".isr_vector"), used))
static void (*const vectors[16])(void) = {
    (void (*)(void))&_estack,
    Reset_Handler,
    Fault_Handler, Fault_Handler, Fault_Handler, Fault_Handler, Fault_Handler,
    0, 0, 0, 0,
    Fault_Handler, Fault_Handler, 0, Fault_Handler, Fault_Handler
};
