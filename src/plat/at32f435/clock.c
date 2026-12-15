/* clock.c - AT32F435/437 clock set-up: HEXT and the PLL to 288 MHz with the 48 MHz USB
 * clock. Platform code (C99).
 * Follows the sequence of ChibiOS's AT32 hal_lld.c (stm32_clock_init) as rusEFI runs it:
 * PWR clock, LDO to 1.3 V, HEXT, PLL, bus dividers, auto step mode around the switch of
 * SYSCLK to the PLL, then the USB divider. The multiplier and dividers come from
 * ce_at32_pll_plan() (src/core/ce_at32.c, tested on the host) for the crystal named by
 * BOARD_HSE_HZ in board.h; rusEFI's mcuconf.h fixes them for an 8 MHz crystal (/1 x144
 * /4, APB /2, which the plan gives for 8 MHz).
 * Deviations from the STM32F4 clock.c: the crystal is not measured against the
 * internal oscillator (that needs the HEXT to timer-input remap, which rusEFI's AT32
 * tree does not use), so hw_hse_mhz() returns 0 and the board header's value is used;
 * with no crystal the chip stays on its reset clock (HICK 48 MHz / 6) and the caller is
 * told.
 *
 * Translated from rusEFI firmware/ChibiOS/os/hal/ports/AT32/AT32F4xx/hal_lld.c, firmware/hw_layer/ports/at32/at32f4/cfg/mcuconf.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "at32f435.h"
#include "board.h"
#include "hw.h"
#include "ce_at32.h"

static ce_at32_pll plan;
static int usb_ok;
static uint32_t sys_hz = 8000000u, pclk_hz = 8000000u, tmr_hz = 8000000u;

int hw_clock_init(void)
{
    uint32_t n;
    int hse = 1;

    RCC_APB1ENR |= 1u << 28;                       /* PWR */
    (void)RCC_APB1ENR;
    PWR_LDOOV = 1u;                                /* LDO 1.3 V (ChibiOS: PWR_LDOOV_1V3) */
    RCC_CR |= 1u << 16;                            /* HEXTEN */
    for (n = 0; !(RCC_CR & (1u << 17)); n++)       /* HEXTSTBL */
        if (n > 200000u) {
            hse = 0;
            RCC_CR &= ~(1u << 16);
            break;
        }
    if (hse && ce_at32_pll_plan(BOARD_HSE_HZ, CE_AT32_SYSCLK_MAX, &plan) != 0)
        hse = 0;                                   /* the crystal cannot make 288 MHz */
    if (hse) {
        RCC_PLLCFGR = plan.ms | (plan.ns << 6) | (plan.fp << 16) | (1u << 22);   /* PLLRCS = HEXT */
        RCC_CR |= 1u << 24;                        /* PLLEN */
        for (n = 0; !(RCC_CR & (1u << 25)); n++)   /* PLLSTBL */
            if (n > 1000000u) {
                hse = 0;
                break;
            }
    }
    if (!hse) {
        RCC_CR &= ~(1u << 24);
        sys_hz = pclk_hz = tmr_hz = 8000000u;
    } else {
        /* AHB /1, APB1 and APB2 at the plan's divider (PCLK at most 144 MHz) */
        RCC_CFGR = (RCC_CFGR & ~((0xFu << 4) | (7u << 10) | (7u << 13))) |
                   (plan.apb_code << 10) | (plan.apb_code << 13);
        RCC_MISC2 |= 3u << 4;                      /* auto step mode: ramps the clock up */
        RCC_CFGR = (RCC_CFGR & ~3u) | 2u;          /* SCLKSEL = PLL */
        for (n = 0; ((RCC_CFGR >> 2) & 3u) != 2u; n++)
            if (n > 1000000u)
                break;
        RCC_MISC2 &= ~(3u << 4);
        if (((RCC_CFGR >> 2) & 3u) != 2u) {
            hse = 0;
            sys_hz = pclk_hz = tmr_hz = 8000000u;
            /* still on HICK: undo the /2 dividers so PCLK is the 8 MHz reported */
            RCC_CFGR &= ~((7u << 10) | (7u << 13));
        } else {
            sys_hz = plan.sys_hz;
            pclk_hz = plan.apb_hz;
            tmr_hz = plan.tmr_hz;
            if (plan.usb_div != 0xFFu) {           /* PLL clock to 48 MHz */
                RCC_MISC2 = (RCC_MISC2 & ~(0xFu << 12)) | (plan.usb_div << 12);
                usb_ok = 1;
            }                                      /* else no 48 MHz: USB off, not a crystal fault */
        }
    }
    /* cefi uses no 32 kHz crystal, and on some boards PC14 is an output: an LSE left on
       by older firmware owns that pin whatever its GPIO mode, so clear it. */
    PWR_CR |= 1u << 8;                             /* DBP: backup domain write access */
    RCC_BDCR &= ~1u;                               /* LEXTEN = 0 */
    return hse;
}

int hw_usb_clock_ok(void)
{
    return usb_ok;
}

unsigned hw_hse_mhz(void)
{
    return 0u;                                     /* not measured on this chip */
}

uint32_t hw_sysclk_hz(void)
{
    return sys_hz;
}

uint32_t hw_pclk_hz(void)
{
    return pclk_hz;
}

uint32_t hw_tmrclk_hz(void)
{
    return tmr_hz;
}
