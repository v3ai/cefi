/* startup.c - vector table and reset for the STM32F7 (F74x/F75x/F76x/F77x). Platform code. */
#include "stm32f7.h"
#include "hw.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack, _isr_vector;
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

    /* the FPU first: the code is built for it (-mfloat-abi=hard). Full access for CP10
       and CP11; lazy stacking of the FP registers in interrupts stays on (reset default). */
    SCB_CPACR |= 0xFu << 20;
    __asm__ volatile ("dsb\n\tisb" ::: "memory");
    /* outputs safe before anything else (they reset as inputs; the driver enable is
       pulled up on the board, so the low sides are off already) */
    hw_outputs_safe();
    hw_dfu_check();                 /* "reboot to DFU" asked for: ST's ROM bootloader */
    while (dst < &_edata)
        *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++)
        *dst = 0;
    /* The instruction cache on (the Cortex-M7 reset state is off): without it code on the
       AXIM flash runs at the 7-wait-state rate. The data cache stays off, deliberately: the
       ADC samples are written by DMA and the output timer and trigger interrupts want
       timing that does not depend on the cache state; rusEFI instead keeps its DMA buffers
       in a non-cached MPU region. */
    SCB_ICIALLU = 0u;
    __asm__ volatile ("dsb\n\tisb" ::: "memory");
    SCB_CCR |= 1u << 17;            /* IC */
    __asm__ volatile ("dsb\n\tisb" ::: "memory");
    SCB_VTOR = (uint32_t)(uintptr_t)&_isr_vector;   /* flash on the AXIM bus, 0x08000000 or after the bootloader:
                                                       the reset value is BOOT_ADD0's address (rusEFI's option
                                                       bytes give 0x00200000, the ITCM alias of the same table) */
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

/* the engine firmware defines these (hw.c, periph.c, fault.c); the bootloader leaves them default */
void SysTick_Handler(void) __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void) __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI4_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN1_RX0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI9_5_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI15_10_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void CAN2_RX0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

#define D Default_Handler
/* 16 core vectors + 110 interrupts (RM0410 table 46: the F76x/F77x have 110, the F74x/F75x
   98; the ones beyond what a part has are never enabled) */
__attribute__((section(".isr_vector"), used))
static void (*const vectors[16 + 110])(void) = {
    (void (*)(void))&_estack, Reset_Handler,
    D, HardFault_Handler, MemManage_Handler, BusFault_Handler, UsageFault_Handler, 0, 0, 0, 0, D, D, 0, D, SysTick_Handler,
    /* 0..5 */ D, D, D, D, D, D,
    /* 6..10 EXTI0..4 */
    EXTI0_IRQHandler, EXTI1_IRQHandler, EXTI2_IRQHandler, EXTI3_IRQHandler, EXTI4_IRQHandler,
    /* 11..19 */ D, D, D, D, D, D, D, D, D,
    /* 20 CAN1_RX0 */ CAN1_RX0_IRQHandler,
    /* 21..22 */ D, D,
    /* 23 EXTI9_5 */ EXTI9_5_IRQHandler,
    /* 24..27 */ D, D, D, D,
    /* 28 TIM2 */ TIM2_IRQHandler,
    /* 29..39 */ D, D, D, D, D, D, D, D, D, D, D,
    /* 40 EXTI15_10 */ EXTI15_10_IRQHandler,
    /* 41..55 */ D, D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    /* 56 DMA2_Stream0 */ DMA2_Stream0_IRQHandler,
    /* 57..63 */ D, D, D, D, D, D, D,
    /* 64 CAN2_RX0 */ CAN2_RX0_IRQHandler,
    /* 65..81 */
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    /* 82..109 */
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D
};
