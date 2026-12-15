/* blt_mcu.c - the AT32F435/437 side of the bootloader loop (blt_port.h): reset cause, timer,
 * watchdog, start of the application and the CAN bit timing. Platform code (C99). rusEFI has no
 * bootloader for the AT32; this is the F4 bootloader's main.c with the Artery clock numbers.
 * Depends on the AT32 platform's board_cfg.h, at32f435.h, startup.c (calls hw_outputs_safe and
 * hw_dfu_check, both defined here), clock.c (hw_clock_init, hw_usb_clock_ok, hw_tmrclk_hz,
 * hw_pclk_hz), usb.c, and src/core/ce_at32.[ch] of the AT32 platform branch (the CAN bit
 * timing: ce_at32_can_btr). */
#include <string.h>
#include "board_cfg.h"
#include "hw.h"
#include "blt_shared.h"
#include "blt_port.h"
#include "ce_at32.h"
#include "ce_math.h"

#define RCC_AHB1RSTR REG(RCC_BASE + 0x10u)
#define RCC_AHB2RSTR REG(RCC_BASE + 0x14u)
#define RCC_AHB3RSTR REG(RCC_BASE + 0x18u)
#define RCC_APB1RSTR REG(RCC_BASE + 0x20u)
#define RCC_APB2RSTR REG(RCC_BASE + 0x24u)
#define RCC_AHB3ENR  REG(RCC_BASE + 0x38u)

#define BLT_GPIO_CLOCKS_ON() do { RCC_AHB1ENR |= 0xFFu; (void)RCC_AHB1ENR; } while (0)
#define BLT_LED_OFF BOARD_LEDS_INVERTED       /* off: high on a board whose LEDs light when low */
#include "blt_gpio.h"

const char blt_mcu_name[] = "at32f435";

/* The AT32 has no DFU entry in cefi (the platform's own hw_dfu_check only clears the
   request): the shared byte is cleared and the request ignored. */
void hw_dfu_check(void)
{
    unsigned char v = 0;

    if (ce_blt_sp_read(blt_shared, CE_BLT_SP_DFU, &v) && v != 0u)
        (void)ce_blt_sp_write(blt_shared, CE_BLT_SP_DFU, 0u);
}

/* CRM_CTRLSTS reset flags (rusEFI at32_reset_cause.h): POR 27, SW 28, WDT 29, WWDT 30, LP 31,
   NRST 26; RSTFC 24 clears them. Bit 25 is not the STM32's BOR. */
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

/* TMR2 counts microseconds (32-bit with PMEN, as the application's hw.c) */
void blt_mcu_timer_start(void)
{
    RCC_APB1ENR |= 1u << 0;
    (void)RCC_APB1ENR;
    TIM2_CR1 = TIM_CR1_PMEN;
    TIM2_PSC = hw_tmrclk_hz() / 1000000u - 1u;
    TIM2_ARR = 0xFFFFFFFFu;
    TIM2_EGR = 1u;
    TIM2_SR = 0;
    TIM2_CR1 = TIM_CR1_PMEN | 1u;
}

uint32_t blt_mcu_us(void)
{
    return TIM2_CNT;
}

/* a running watchdog is set to its longest period (PR=6: /256, RLR=0xFFF: about 26 s) */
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
    (void)hse;
    return hw_usb_clock_ok() && !BOARD_NO_USB;    /* USB needs a 48 MHz clock from the PLL */
}

/* CpuStartUserProgram(): the clocks and the peripherals back as reset left them, then enter
   the application through its vector table. Only after its image has been checked. The
   auto step-down of the system clock (CRM_MISC2 AUTO_STEP_EN) stays on: the switch from the
   288 MHz PLL to HICK needs it. */
void blt_mcu_jump(void *ctx, p_u32 vtor, p_u32 sp, p_u32 pc)
{
    (void)ctx;
    __asm__ volatile ("cpsid i" ::: "memory");
    RCC_CFGR &= ~3u;                              /* SYSCLK = HICK */
    while (((RCC_CFGR >> 2) & 3u) != 0u)
        ;
    RCC_CR &= ~((1u << 24) | (1u << 16));         /* PLL and HEXT off */
    RCC_CFGR = 0;
    RCC_AHB1RSTR = 0xFFFFFFFFu;                   /* every peripheral back to reset state */
    RCC_AHB2RSTR = 0xFFFFFFFFu;
    RCC_AHB3RSTR = 0xFFFFFFFFu;
    RCC_APB1RSTR = 0xFFFFFFFFu;
    RCC_APB2RSTR = 0xFFFFFFFFu;
    RCC_AHB1RSTR = 0;
    RCC_AHB2RSTR = 0;
    RCC_AHB3RSTR = 0;
    RCC_APB1RSTR = 0;
    RCC_APB2RSTR = 0;
    RCC_AHB1ENR = 0;
    RCC_AHB2ENR = 0;
    RCC_AHB3ENR = 0;
    RCC_APB1ENR = 0;
    RCC_APB2ENR = 0;
    SCB_VTOR = vtor;
    __asm__ volatile ("dsb\n\tisb" ::: "memory");
    __asm__ volatile ("msr msp, %0\n\tbx %1" :: "r"(sp), "r"(pc));
    for (;;)
        ;
}

/* the bit timing of the platform's hw_can_init (periph.c): ce_at32_can_btr at PCLK1 */
uint32_t blt_bxcan_btr(void)
{
    p_u32 btr;

    if (ce_at32_can_btr(hw_pclk_hz(), 500000u, &btr) != 0)
        return 0u;
    return btr;
}

#if BOARD_CAN
void blt_bxcan_pins(void)
{
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX;

    gpio_af(rx, 9u);
    gpio_af(tx, 9u);
}
#else
void blt_bxcan_pins(void)
{
}
#endif
