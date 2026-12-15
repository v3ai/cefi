/* startup.c - vector table and reset for the STM32H743 (Cortex-M7). Platform code.
 *
 * Memory use (stm32h743.ld): code in flash bank 1, the CPU-only objects (CE_RAM_CPU) and the
 * stack in the 128 KB DTCM (zero wait states, never cached, not reachable by the DMA used),
 * the other variables and most of the Lua heap in the AXI SRAM, the DMA buffers (CE_RAM_DMA)
 * in SRAM1 at 0x30000000. The caches are on for flash and AXI SRAM; the MPU makes the SRAM1
 * window the DMA buffers live in non-cacheable, so no cache maintenance is needed for
 * DMA, and the backup SRAM (the fault record) too. The only data that is both cached and written behind the CPU's back is the tune's
 * flash sectors, which flash.c invalidates. */
/* The cache invalidation follows ARM CMSIS core_cm7.h (SCB_InvalidateDCache, Apache
 * License 2.0). The MPU window and the vector layout are cefi's own. */
#include "stm32h7.h"
#include "hw.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _sdma, _edma, _sccm, __ccm_end, _estack, _isr_vector;
int main(void);

void Reset_Handler(void);
void Default_Handler(void);
void _init(void);
void _fini(void);
void _init(void) {}
void _fini(void) {}

/* The MPU window of the DMA buffers: SRAM1's first 32 KB, normal memory, shareable,
   neither cached nor buffered (TEX 001, C 0, B 0, S 1), full access, no execute.
   Region 1, the same attributes over the 4 KB backup SRAM: the fault record (fault.c) is
   written just before a reset, and in the default memory map it would be write-back cached
   (0x38800000 is in the SRAM region) and lost with the dirty lines at the reset; nor may a
   line fill read its ECC words before they were written. Everything else keeps the default
   memory map (PRIVDEFENA). The hard fault handler runs without the MPU (HFNMIENA 0): fault.c
   cleans the record's cache lines itself there. */
#define DMA_WINDOW_BASE 0x30000000u
#define DMA_WINDOW_LOG2 15u                     /* 32 KB */
#define BKPSRAM_WINDOW_BASE 0x38800000u
#define BKPSRAM_WINDOW_LOG2 12u                 /* 4 KB */

static void mpu_init(void)
{
    MPU_CTRL = 0;
    dsb();
    MPU_RNR = 0;
    MPU_RBAR = DMA_WINDOW_BASE;
    MPU_RASR = (1u << 28) |                    /* XN */
               (3u << 24) |                    /* AP: read/write */
               (1u << 19) |                    /* TEX 001 */
               (1u << 18) |                    /* S */
               ((DMA_WINDOW_LOG2 - 1u) << 1) | /* SIZE */
               1u;                             /* ENABLE */
    MPU_RNR = 1;
    MPU_RBAR = BKPSRAM_WINDOW_BASE;
    MPU_RASR = (1u << 28) |                    /* XN */
               (3u << 24) |                    /* AP: read/write */
               (1u << 19) |                    /* TEX 001: normal, not cached */
               (1u << 18) |                    /* S */
               ((BKPSRAM_WINDOW_LOG2 - 1u) << 1) |
               1u;
    MPU_CTRL = (1u << 2) | 1u;                 /* PRIVDEFENA, ENABLE */
    dsb();
    isb();
}

/* Both caches: invalidate first (their contents are undefined after reset), then enable.
   The D-cache is invalidated by set/way as in CMSIS SCB_InvalidateDCache. */
static void cache_init(void)
{
    uint32_t ccsidr, sets, ways, wshift;

    SCB_ICIALLU = 0;
    dsb();
    isb();
    SCB_CCR |= 1u << 17;                       /* IC */
    SCB_CSSELR = 0;                            /* level 1 data cache */
    dsb();
    ccsidr = SCB_CCSIDR;
    sets = (ccsidr >> 13) & 0x7FFFu;
    wshift = (uint32_t)__builtin_clz(((ccsidr >> 3) & 0x3FFu) | 1u) & 0x1Fu;
    do {
        ways = (ccsidr >> 3) & 0x3FFu;
        do {
            SCB_DCISW = (sets << 5) | (ways << wshift);
        } while (ways-- != 0u);
    } while (sets-- != 0u);
    dsb();
    SCB_CCR |= 1u << 16;                       /* DC */
    dsb();
    isb();
}

void Reset_Handler(void)
{
    uint32_t *src = &_sidata, *dst = &_sdata;

    /* the FPU first: the code is built for it (-mfloat-abi=hard). Full access for CP10
       and CP11; lazy stacking of the FP registers in interrupts stays on (reset default). */
    SCB_CPACR |= 0xFu << 20;
    dsb();
    isb();
    /* outputs safe before anything else (they reset as inputs; the driver enable is
       pulled up on the board, so the low sides are off already) */
    hw_outputs_safe();
    hw_dfu_check();                 /* "reboot to DFU" asked for: ST's ROM bootloader */
    while (dst < &_edata)
        *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++)
        *dst = 0;
    /* the CPU-only objects: main() clears what it needs to, as on the F4, but the H7's RAM has
       ECC and no word of it may be read before it was written */
    for (dst = &_sccm; dst < &__ccm_end; dst++)
        *dst = 0;
    /* the D2 SRAM clocks (SRAM1..3, RCC_AHB2ENR bits 29..31; the H723 has SRAM1/2) are gated at reset on some
       silicon: on before the first store to SRAM1, as ChibiOS's STM32H7xx hal_lld_init
       (rccEnableSRAM1/2/3) and ST's SystemInit do */
    RCC_AHB2ENR |= RCC_SRAM_EN;                    /* (H723: SRAM1, SRAM2 only) */
    (void)RCC_AHB2ENR;
    for (dst = &_sdma; dst < &_edma; dst++)
        *dst = 0;
    SCB_VTOR = (uint32_t)(uintptr_t)&_isr_vector;   /* 0x08000000, or after the bootloader's 128 KB sector */
    mpu_init();
    cache_init();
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
void FDCAN1_IT0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void FDCAN2_IT0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI9_5_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EXTI15_10_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void DMA2_Stream0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

#define D Default_Handler
/* 16 core vectors + the 150 interrupts of the H743 (RM0433 table 144); every one not
   named runs Default_Handler. The range initialiser is a GCC extension, as the
   alias attribute above; the override warning is the point of it. */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverride-init"
__attribute__((section(".isr_vector"), used))
static void (*const vectors[16 + N_IRQ])(void) = {
    [0 ... 16 + N_IRQ - 1] = D,
    [0] = (void (*)(void))&_estack,
    [1] = Reset_Handler,
    [3] = HardFault_Handler,
    [4] = MemManage_Handler,
    [5] = BusFault_Handler,
    [6] = UsageFault_Handler,
    [7] = 0, [8] = 0, [9] = 0, [10] = 0, [13] = 0,   /* reserved */
    [15] = SysTick_Handler,
    [16 + 6]  = EXTI0_IRQHandler,
    [16 + 7]  = EXTI1_IRQHandler,
    [16 + 8]  = EXTI2_IRQHandler,
    [16 + 9]  = EXTI3_IRQHandler,
    [16 + 10] = EXTI4_IRQHandler,
    [16 + 19] = FDCAN1_IT0_IRQHandler,
    [16 + 20] = FDCAN2_IT0_IRQHandler,
    [16 + 23] = EXTI9_5_IRQHandler,
    [16 + 28] = TIM2_IRQHandler,
    [16 + 40] = EXTI15_10_IRQHandler,
    [16 + 56] = DMA2_Stream0_IRQHandler
};
#pragma GCC diagnostic pop
