/* startup.c - vector table and reset for the AT32F435/437. Platform code.
 * A copy of src/plat/stm32f4/startup.c: the interrupt numbers up to 64 are the STM32F4's
 * for the blocks cefi uses (EXTI 6..10, 23, 40, CAN1_RX0 20, TIM2 28, CAN2_RX0 64), but the
 * DMA2 channels are 108..114 (os/hal/ports/AT32/AT32F4xx/at32_registry.h in rusEFI's ChibiOS
 * tree; its at32f435xx.h list ends at 90). The table has 115 interrupts, IRQ 0..114. build.sh checks the table (tools/vtcheck.c).
 *
 * Translated from rusEFI firmware/ChibiOS/os/common/ext/Artery/AT32F4xx/at32f435xx.h (IRQn list) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "at32f435.h"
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
    hw_dfu_check();                 /* DFU is not supported on the AT32: clears the magic */
    while (dst < &_edata)
        *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++)
        *dst = 0;
    SCB_VTOR = (uint32_t)(uintptr_t)&_isr_vector;   /* 0x08000000, or after the bootloader */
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

/* the engine firmware defines these (hw.c, periph.c, fault.c); the stim firmware leaves them default */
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
void DMA2_Channel1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
/* timer input capture for the trigger inputs (icu.c); the STM32 names, the Artery TMRn
   handlers are the same vectors */
void TIM1_BRK_TIM9_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM1_UP_TIM10_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM1_TRG_COM_TIM11_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM1_CC_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM4_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM8_BRK_TIM12_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM8_UP_TIM13_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM8_TRG_COM_TIM14_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM8_CC_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM5_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

#define D Default_Handler
/* 16 core vectors + 115 interrupts (IRQ 0..114) */
__attribute__((section(".isr_vector"), used))
static void (*const vectors[16 + 115])(void) = {
    (void (*)(void))&_estack, Reset_Handler,
    D, HardFault_Handler, MemManage_Handler, BusFault_Handler, UsageFault_Handler, 0, 0, 0, 0, D, D, 0, D, SysTick_Handler,
    /* 0..5 */ D, D, D, D, D, D,
    /* 6..10 EXTI0..4 */
    EXTI0_IRQHandler, EXTI1_IRQHandler, EXTI2_IRQHandler, EXTI3_IRQHandler, EXTI4_IRQHandler,
    /* 11..19 */ D, D, D, D, D, D, D, D, D,
    /* 20 CAN1_RX0 */ CAN1_RX0_IRQHandler,
    /* 21..22 */ D, D,
    /* 23 EXTI9_5 */ EXTI9_5_IRQHandler,
    /* 24..27 TMR1_BRK_TMR9, TMR1_OVF_TMR10, TMR1_TRG_HALL_TMR11, TMR1_CH */
    TIM1_BRK_TIM9_IRQHandler, TIM1_UP_TIM10_IRQHandler, TIM1_TRG_COM_TIM11_IRQHandler,
    TIM1_CC_IRQHandler,
    /* 28 TIM2 */ TIM2_IRQHandler,
    /* 29..30 TIM3, TIM4 */ TIM3_IRQHandler, TIM4_IRQHandler,
    /* 31..39 */ D, D, D, D, D, D, D, D, D,
    /* 40 EXTI15_10 */ EXTI15_10_IRQHandler,
    /* 41..42 */ D, D,
    /* 43..46 TMR8_BRK_TMR12, TMR8_OVF_TMR13, TMR8_TRG_HALL_TMR14, TMR8_CH */
    TIM8_BRK_TIM12_IRQHandler, TIM8_UP_TIM13_IRQHandler, TIM8_TRG_COM_TIM14_IRQHandler,
    TIM8_CC_IRQHandler,
    /* 47..49 */ D, D, D,
    /* 50 TIM5 */ TIM5_IRQHandler,
    /* 51..63 */ D, D, D, D, D, D, D, D, D, D, D, D, D,
    /* 64 CAN2_RX0 */ CAN2_RX0_IRQHandler,
    /* 65..107 */
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    /* 108 DMA2 channel 1 */ DMA2_Channel1_IRQHandler,
    /* 109..114 */ D, D, D, D, D, D
};
