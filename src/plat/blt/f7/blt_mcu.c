/* blt_mcu.c - the STM32F7 side of the bootloader loop (blt_port.h): reset cause, timer,
 * watchdog, start of the application, the ST ROM bootloader hand-over and the CAN bit
 * timing. Platform code (C99). The F4 bootloader's main.c with the F7's clock numbers.
 * Depends on the F7 platform's board_cfg.h, stm32f7.h, startup.c (calls hw_outputs_safe and
 * hw_dfu_check, both defined here), clock.c (hw_clock_init) and usb.c. */
#include <string.h>
#include "board_cfg.h"
#include "hw.h"
#include "blt_shared.h"
#include "blt_port.h"
#include "ce_math.h"

#define RCC_AHB1RSTR REG(RCC_BASE + 0x10u)
#define RCC_AHB2RSTR REG(RCC_BASE + 0x14u)
#define RCC_AHB3RSTR REG(RCC_BASE + 0x18u)
#define RCC_APB1RSTR REG(RCC_BASE + 0x20u)
#define RCC_APB2RSTR REG(RCC_BASE + 0x24u)
#define RCC_AHB3ENR  REG(RCC_BASE + 0x38u)
#define SYSMEM_BASE  0x1FF00000u            /* the ST ROM bootloader (AN2606: STM32F74x/F76x) */

#define BLT_GPIO_CLOCKS_ON() do { RCC_AHB1ENR |= 0x1FFu; (void)RCC_AHB1ENR; } while (0)
#define BLT_LED_OFF 0
#include "blt_gpio.h"

const char blt_mcu_name[] = "stm32f7";

static void dsb_isb(void)
{
    __asm__ volatile ("dsb\n\tisb" ::: "memory");
}

/* From Reset_Handler: the application asked for the ST ROM bootloader (DFU), as shared byte 3
   (the application's own "noinit" word moves with every build). The clocks are at their reset
   state here, which is what the ROM code expects. */
void hw_dfu_check(void)
{
    unsigned char v = 0;

    if (!ce_blt_sp_read(blt_shared, CE_BLT_SP_DFU, &v) || v != 1u)
        return;
    (void)ce_blt_sp_write(blt_shared, CE_BLT_SP_DFU, 0u);
    {
        uint32_t sp = *(volatile uint32_t *)(SYSMEM_BASE), pc = *(volatile uint32_t *)(SYSMEM_BASE + 4u);
        /* the ROM's vector table, as rusEFI's stm32f7/dfu_init.h and the platform's own
           hw_dfu_check (periph.c) set it: the VTOR at reset is BOOT_ADD0's, which is this
           bootloader's table, so without it the ROM's USB interrupts would land here */
        SCB_VTOR = SYSMEM_BASE;
        dsb_isb();
        __asm__ volatile ("msr msp, %0\n\tbx %1" :: "r"(sp), "r"(pc));
    }
}

/* stm32_reset_cause.cpp: LPWRRSTF 31, WWDGRSTF 30, IWDGRSTF 29, SFTRSTF 28, PORRSTF 27, PINRSTF 26,
   BORRSTF 25 (RCC_CSR); RMVF 24 clears them */
int blt_mcu_reset_cause(void)
{
    uint32_t csr = RCC_CSR;
    int c = CE_BLT_RST_OTHER;

    if (csr & ((1u << 30) | (1u << 29)))
        c = CE_BLT_RST_WDG;
    else if (csr & (1u << 28))
        c = CE_BLT_RST_SOFT;
    return c;
}

void blt_mcu_reset_flags_clear(void)
{
    RCC_CSR |= 1u << 24;
}

/* TIM2 counts microseconds: the same prescaler as the application's hw.c (108 MHz) */
void blt_mcu_timer_start(void)
{
    RCC_APB1ENR |= 1u << 0;
    (void)RCC_APB1ENR;
    TIM2_CR1 = 0;
    TIM2_PSC = 107u;
    TIM2_ARR = 0xFFFFFFFFu;
    TIM2_EGR = 1u;
    TIM2_SR = 0;
    TIM2_CR1 = 1u;
}

uint32_t blt_mcu_us(void)
{
    return TIM2_CNT;
}

/* usb.c waits with the application's microsecond clock (hw.c); the bootloader's TIM2 is it */
uint32_t hw_us(void)
{
    return TIM2_CNT;
}

/* rusEFI's CopServiceHook() (wdgResetI): a running IWDG is set to its longest period (PR=6: /256,
   RLR=0xFFF: about 26 s). Writing the registers does nothing if the IWDG is not running. */
void blt_mcu_wdg_longest(void)
{
    IWDG_KR = 0x5555u;
    IWDG_PR = 6u;
    IWDG_RLR = 0xFFFu;
    IWDG_KR = 0xAAAAu;
}

void blt_mcu_wdg_feed(void)
{
    IWDG_KR = 0xAAAAu;
}

int blt_mcu_usb_ok(int hse)
{
    return hse;                                   /* USB needs the crystal's accurate 48 MHz */
}

/* CpuStartUserProgram(): put the chip back as reset left it, then enter the application
   through its vector table. Only after its image has been checked (ce_bltf_start). As
   rusEFI's __cpu_deinit the caches are switched off first: the bootloader runs with the
   instruction cache on (port-f7's startup.c turns it on; the data cache is never on there,
   so there is nothing to clean), and the application's startup turns it on again.
   Registers are put back to their documented reset values, not to 0 (RCC_AHB1ENR resets to
   DTCMRAMEN set), and the RSTR writes touch the defined bits only (RM0410 6.3). */
void blt_mcu_jump(void *ctx, p_u32 vtor, p_u32 sp, p_u32 pc)
{
    (void)ctx;
    __asm__ volatile ("cpsid i" ::: "memory");
    dsb_isb();
    SCB_CCR &= ~(1u << 17);                       /* I-cache off, then emptied (CMSIS SCB_DisableICache) */
    SCB_ICIALLU = 0u;
    dsb_isb();
    RCC_CFGR &= ~3u;                              /* SYSCLK = HSI */
    while (((RCC_CFGR >> 2) & 3u) != 0u)
        ;
    RCC_CR &= ~((1u << 24) | (1u << 16));         /* PLL and HSE off */
    RCC_PLLCFGR = 0x24003010u;                    /* reset value */
    RCC_CFGR = 0;
    FLASH_ACR = 0;
    RCC_AHB1RSTR = 0x22E017FFu;                   /* every peripheral back to reset state: */
    RCC_AHB2RSTR = 0x000000F1u;                   /* the defined bits (F74x..F77x) only */
    RCC_AHB3RSTR = 0x00000003u;
    RCC_APB1RSTR = 0xFFFFCBFFu;
    RCC_APB2RSTR = 0x0CF779B3u;
    RCC_AHB1RSTR = 0;
    RCC_AHB2RSTR = 0;
    RCC_AHB3RSTR = 0;
    RCC_APB1RSTR = 0;
    RCC_APB2RSTR = 0;
    RCC_AHB1ENR = 0x00100000u;                    /* reset value: DTCMRAMEN */
    RCC_AHB2ENR = 0;
    RCC_AHB3ENR = 0;
    RCC_APB1ENR = 0;
    RCC_APB2ENR = 0;
    SCB_VTOR = vtor;
    dsb_isb();
    __asm__ volatile ("msr msp, %0\n\tbx %1" :: "r"(sp), "r"(pc));
    for (;;)
        ;
}

/* 54 MHz / 6 = 9 MHz, 18 quanta (1 + 14 + 3): 500 kbit/s, sample point 83 %, as periph.c */
uint32_t blt_bxcan_btr(void)
{
    return (0u << 24) | (2u << 20) | (13u << 16) | 5u;
}

#if BOARD_CAN
void blt_bxcan_pins(void)
{
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX;

    gpio_af(rx, 9u);
    gpio_af(tx, 9u);
}
#else
void blt_bxcan_pins(void) { }
#endif
