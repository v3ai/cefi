/* blt_mcu.c - the STM32H743 side of the bootloader loop (blt_port.h): reset cause, timer,
 * watchdog, start of the application and the ST ROM bootloader hand-over. Platform code (C99).
 * Depends on the H7 platform's board_cfg.h, stm32h7.h, startup.c (calls hw_outputs_safe and
 * hw_dfu_check, both defined here; sets up the MPU window of the DMA buffers and both
 * caches), clock.c (hw_clock_init) and usb.c.
 *
 * Differences from the F4 bootloader that rusEFI's bootloader/stm32_common.cpp notes: the H7
 * needs the USB peripherals' clocks off before another USB user starts (rusEFI clears
 * RCC_AHB1ENR USB1OTGHSEN/USB2OTGFSEN before every reset into a bootloader; here every
 * peripheral is reset and its clock gated before the application starts, and the application
 * does the same before a reset). The caches and the MPU are turned off before the jump. */
#include <string.h>
#include "board_cfg.h"
#include "hw.h"
#include "blt_shared.h"
#include "blt_port.h"
#include "ce_math.h"

/* RCC reset registers (RM0433 RCC_TypeDef; stm32h7.h has the enable registers only) */
#define RCC_PLL2DIVR  REG(RCC_BASE + 0x38u)
#define RCC_AHB3RSTR  REG(RCC_BASE + 0x7Cu)
#define RCC_AHB1RSTR  REG(RCC_BASE + 0x80u)
#define RCC_AHB2RSTR  REG(RCC_BASE + 0x84u)
#define RCC_AHB4RSTR  REG(RCC_BASE + 0x88u)
#define RCC_APB3RSTR  REG(RCC_BASE + 0x8Cu)
#define RCC_APB1LRSTR REG(RCC_BASE + 0x90u)
#define RCC_APB1HRSTR REG(RCC_BASE + 0x94u)
#define RCC_APB2RSTR  REG(RCC_BASE + 0x98u)
#define RCC_APB4RSTR  REG(RCC_BASE + 0x9Cu)
#define RCC_AHB3ENR   REG(RCC_BASE + 0xD4u)
#define RCC_APB3ENR   REG(RCC_BASE + 0xE4u)
#define SYSMEM_BASE   0x1FF09800u           /* the ST ROM bootloader (AN2606: STM32H74x/H75x) */
#define SHARED_BASE   0x20000000u           /* blt.ld: the 32 bytes at the start of the DTCM */

/* RCC_RSR (stm32h7.h: RMVF 16, BORRSTF 21, PORRSTF 23, SFTRSTF 24; IWDG1RSTF 26, WWDG1RSTF 28) */
#define RSR_RMVF  (1u << 16)
#define RSR_BOR   (1u << 21)
#define RSR_POR   (1u << 23)
#define RSR_SFT   (1u << 24)
#define RSR_WDG   ((1u << 26) | (1u << 28))

#define BLT_GPIO_CLOCKS_ON() do { RCC_AHB4ENR |= 0x7FFu; (void)RCC_AHB4ENR; } while (0)
#define BLT_LED_OFF 0
#include "blt_gpio.h"

const char blt_mcu_name[] = "stm32h7";

/* From Reset_Handler, before RAM is set up: after a power-on the RAM has never been written, and
   its ECC makes a read of it a fault: the shared parameters are written first (the H7
   platform's own hw_dfu_check does that for its no-init words). Then the request for the ST
   ROM bootloader (DFU), shared byte 3. */
void hw_dfu_check(void)
{
    unsigned char v = 0;
    unsigned i;

    if (RCC_RSR & (RSR_POR | RSR_BOR))
        for (i = 0; i < 8u; i++)
            REG(SHARED_BASE + 4u * i) = 0;
    if (!ce_blt_sp_read(blt_shared, CE_BLT_SP_DFU, &v) || v != 1u)
        return;
    (void)ce_blt_sp_write(blt_shared, CE_BLT_SP_DFU, 0u);
    {
        uint32_t sp = *(volatile uint32_t *)(SYSMEM_BASE), pc = *(volatile uint32_t *)(SYSMEM_BASE + 4u);
        /* the ROM's vector table, as on the F7 (rusEFI's stm32f7/dfu_init.h; f7/blt_mcu.c): the VTOR at
           reset is BOOT_ADD0's, which is this bootloader's table, so without it the ROM's USB interrupts
           would land here */
        SCB_VTOR = SYSMEM_BASE;
        __asm__ volatile ("dsb\n\tisb" ::: "memory");
        __asm__ volatile ("msr msp, %0\n\tbx %1" :: "r"(sp), "r"(pc));
    }
}

/* The flags stay set for the application. The cause the bootloader acts
   on prefers watchdog, then software (as stm32_reset_cause.cpp), so a stale POR flag in a
   later reset does not change it. */
int blt_mcu_reset_cause(void)
{
    uint32_t rsr = RCC_RSR;
    int c = CE_BLT_RST_OTHER;

    if (rsr & RSR_WDG)
        c = CE_BLT_RST_WDG;
    else if (rsr & RSR_SFT)
        c = CE_BLT_RST_SOFT;
    return c;
}

/* Not with a power-on or brown-out among them: the application's hw_dfu_check reads the same
   register to know whether its RAM has been written since the power came, also when the
   bootloader stays first and starts the application after an update. */
void blt_mcu_reset_flags_clear(void)
{
    if (!(RCC_RSR & (RSR_POR | RSR_BOR)))
        RCC_RSR = RSR_RMVF;
}

/* TIM2 counts microseconds: the same prescaler as the application's hw.c (200 MHz) */
void blt_mcu_timer_start(void)
{
    RCC_APB1LENR |= 1u << 0;
    (void)RCC_APB1LENR;
    TIM2_CR1 = 0;
    TIM2_PSC = 199u;
    TIM2_ARR = 0xFFFFFFFFu;
    TIM2_EGR = 1u;
    TIM2_SR = 0;
    TIM2_CR1 = 1u;
}

uint32_t blt_mcu_us(void)
{
    return TIM2_CNT;
}

/* rusEFI's CopServiceHook(): a running IWDG1 is set to its longest period (PR=6, RLR=0xFFF) */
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

/* CpuStartUserProgram(): the caches and the MPU off (the application's startup.c turns them
   on again), the clocks and the peripherals back as reset left them, then enter the
   application through its vector table. Only after its image has been checked. Registers
   go back to their documented reset values (FLASH_ACR 0x37, RCC_PLLnDIVR 0x01010280), and
   the RSTR writes cover the defined bits of the H743 only (RM0433 8.7): AHB3RSTR bit 31 is
   CPURST, which would reset the core. H723-only peripheral bits are left alone, which is
   harmless: the application initialises what it uses. */
void blt_mcu_jump(void *ctx, p_u32 vtor, p_u32 sp, p_u32 pc)
{
    (void)ctx;
    irq_disable();
    dsb();
    SCB_CCR &= ~(1u << 16);                       /* D-cache off: it holds clean flash lines only */
    dsb();
    SCB_CCR &= ~(1u << 17);                       /* I-cache off, then emptied (CMSIS SCB_DisableICache) */
    SCB_ICIALLU = 0;
    dsb();
    isb();
    MPU_CTRL = 0;
    RCC_CFGR &= ~7u;                              /* SYSCLK = HSI */
    while (((RCC_CFGR >> 3) & 7u) != 0u)
        ;
    RCC_CR &= ~((1u << 24) | (1u << 26) | (1u << 28) | (1u << 16));   /* PLL1..3, HSE off */
    RCC_PLLCKSELR = 0x02020200u;                  /* reset values */
    RCC_PLLCFGR = 0x01FF0000u;
    RCC_PLL1DIVR = 0x01010280u;
    RCC_PLL2DIVR = 0x01010280u;
    RCC_PLL3DIVR = 0x01010280u;
    RCC_D1CFGR = 0;
    RCC_D2CFGR = 0;
    RCC_D3CFGR = 0;
    RCC_D1CCIPR = 0;
    RCC_D2CCIP1R = 0;
    RCC_D2CCIP2R = 0;
    RCC_D3CCIPR = 0;
    FLASH_ACR = 0x37u;                            /* reset value: 7 wait states (SYSCLK is HSI here) */
    RCC_AHB3RSTR = 0x00015031u;                   /* every peripheral back to reset state */
    RCC_AHB1RSTR = 0x0A008023u;
    RCC_AHB2RSTR = 0x00000271u;
    RCC_AHB4RSTR = 0x032807FFu;
    RCC_APB3RSTR = 0x00000008u;
    RCC_APB1LRSTR = 0xE8FFC3FFu;
    RCC_APB1HRSTR = 0x00000136u;
    RCC_APB2RSTR = 0x31D73033u;
    RCC_APB4RSTR = 0x0020DEAAu;
    RCC_AHB3RSTR = 0;
    RCC_AHB1RSTR = 0;
    RCC_AHB2RSTR = 0;
    RCC_AHB4RSTR = 0;
    RCC_APB3RSTR = 0;
    RCC_APB1LRSTR = 0;
    RCC_APB1HRSTR = 0;
    RCC_APB2RSTR = 0;
    RCC_APB4RSTR = 0;
    RCC_AHB3ENR = 0;
    RCC_AHB1ENR = 0;
    RCC_AHB2ENR = 0;
    RCC_AHB4ENR = 0;
    RCC_APB3ENR = 0;
    RCC_APB1LENR = 0;
    RCC_APB1HENR = 0;
    RCC_APB2ENR = 0;
    RCC_APB4ENR = 0;
    SCB_VTOR = vtor;
    dsb();
    isb();
    __asm__ volatile ("msr msp, %0\n\tbx %1" :: "r"(sp), "r"(pc));
    for (;;)
        ;
}

/* FDCAN1/2 on AF9 (the pins of the board, as the application's hw_can_init) */
#if BOARD_CAN
void blt_fdcan_pins(void)
{
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX;

    gpio_af(rx, 9u);
    gpio_af(tx, 9u);
}
#else
void blt_fdcan_pins(void)
{
}
#endif

/* usb.c waits with the application's microsecond clock (hw.c); the bootloader's TIM2 is it */
uint32_t hw_us(void)
{
    return TIM2_CNT;
}
