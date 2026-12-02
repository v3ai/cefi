/* startup.c - vector table and reset for the STM32F405/407. Platform code. */
#include "stm32f4.h"
#include "hw.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);

void Reset_Handler(void);
void Default_Handler(void);
void _init(void);
void _fini(void);
void _init(void) {}
void _fini(void) {}

void Reset_Handler(void)
{
    uint32_t *src = &_sidata, *dst = &_sdata;

    /* outputs safe before anything else (they reset as inputs; the driver enable is
       pulled up on the board, so the low sides are off already) */
    hw_outputs_safe();
    hw_dfu_check();                 /* "reboot to DFU" asked for: ST's ROM bootloader */
    while (dst < &_edata)
        *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++)
        *dst = 0;
    SCB_VTOR = 0x08000000u;
    main();
    for (;;)
        ;
}

/* Any fault or unexpected interrupt: every output off, drivers disabled, reset. */
void Default_Handler(void)
{
    irq_disable();
    hw_outputs_safe();
    SCB_AIRCR = 0x05FA0004u;        /* SYSRESETREQ */
    for (;;)
        ;
}

void EXTI9_5_IRQHandler(void);
void TIM2_IRQHandler(void);
void CAN2_RX0_IRQHandler(void);

#define D Default_Handler
/* 16 core vectors + 82 interrupts (RM0090 table 61) */
__attribute__((section(".isr_vector"), used))
static void (*const vectors[16 + 82])(void) = {
    (void (*)(void))&_estack, Reset_Handler,
    D, D, D, D, D, 0, 0, 0, 0, D, D, 0, D, D,
    /* 0..22 */
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    /* 23 EXTI9_5 */ EXTI9_5_IRQHandler,
    /* 24..27 */ D, D, D, D,
    /* 28 TIM2 */ TIM2_IRQHandler,
    /* 29..63 */
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    D, D, D, D, D, D, D, D, D,
    /* 64 CAN2_RX0 */ CAN2_RX0_IRQHandler,
    /* 65..81 */
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D
};
