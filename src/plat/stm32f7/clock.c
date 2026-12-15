/* clock.c - STM32F7 clock set-up: HSE (measured against HSI) and the PLL to 216 MHz
 * (over-drive) with the 48 MHz USB clock. Platform code (C99). Register use per ST
 * RM0410 / RM0385; the start-up sequence and limits follow ChibiOS's STM32F7xx hal_lld.c
 * (rusEFI's F7 build: PLLN 432, PLLP /2, PLLQ 9, AHB /1, APB1 /4, APB2 /2).
 * Deviation from rusEFI: it starts the PLL from HSI and works the crystal out later
 * (osc_detector); cefi measures the crystal first, as on its F4 port, and sets PLLM to
 * the crystal in MHz so the VCO input is 1 MHz. The crystal frequency to assume if the
 * measurement fails comes from the board.h on the include path (BOARD_HSE_HZ).
 * Translated from rusEFI firmware/hw_layer/ports/stm32/stm32f7/cfg/mcuconf.h and
 * osc_detector.cpp, and ChibiOS os/hal/ports/STM32/STM32F7xx/hal_lld.c, at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "stm32f7.h"
#include "board_cfg.h"   /* board.h, with the pin type its chip tables use */
#include "hw.h"

static unsigned hse_mhz;

/* The crystal against HSI (16 MHz +-1 %): TIM11 input 1 can be HSE / RTCPRE; time 40
   periods of HSE / 31 in HSI clocks (rusEFI's osc_detector does the same). Returns
   the nearest whole MHz, 0 if no capture came. Runs on HSI, before the PLL. */
static unsigned hse_measure(void)
{
    uint32_t n, i, t0 = 0, t1 = 0, counts;
    unsigned mhz = 0;

    RCC_CFGR = (RCC_CFGR & ~(0x1Fu << 16)) | (31u << 16);   /* RTCPRE = 31 */
    RCC_APB2ENR |= 1u << 18;                       /* TIM11 */
    (void)RCC_APB2ENR;
    TIM11_CR1 = 0;
    TIM11_PSC = 0;
    TIM11_ARR = 0xFFFFu;
    TIM11_OR = 2u;                                 /* TI1_RMP = HSE_RTC (TIM11_OR_TI1_RMP_1) */
    TIM11_CCMR1 = 1u;                              /* CC1S: input capture on TI1 */
    TIM11_CCER = 1u;                               /* CC1E */
    TIM11_SR = 0;
    TIM11_CR1 = 1u;
    for (i = 0; i < 42u; i++) {
        for (n = 0; !(TIM11_SR & 2u); n++)
            if (n > 20000u)
                goto done;                         /* no HSE_RTC clock (or no TIM11) */
        t1 = TIM11_CCR1;                           /* reading clears CC1IF */
        if (i == 1u)
            t0 = t1;                               /* the first capture is discarded */
    }
    counts = (t1 - t0) & 0xFFFFu;                  /* 40 periods */
    if (counts != 0u)
        mhz = (unsigned)(((uint64_t)16000000u * 31u * 40u / counts + 500000u) / 1000000u);
done:
    TIM11_CR1 = 0;
    RCC_APB2ENR &= ~(1u << 18);
    RCC_CFGR &= ~(0x1Fu << 16);
    return mhz;
}

#define F7_WAIT 1000000u

int hw_clock_init(void)
{
    uint32_t n, m;
    int hse = 1;

    RCC_APB1ENR |= 1u << 28;                       /* PWR */
    (void)RCC_APB1ENR;
    PWR_CR1 |= 3u << 14;                           /* VOS: scale 1 (over-drive needs it) */
    RCC_CR |= 1u << 16;                            /* HSEON */
    for (n = 0; !(RCC_CR & (1u << 17)); n++)       /* HSERDY: ~50 ms at 16 MHz */
        if (n > 200000u) {
            hse = 0;
            RCC_CR &= ~(1u << 16);
            break;
        }
    m = 16u;                                       /* HSI: PLL input 1 MHz */
    if (hse) {
        hse_mhz = hse_measure();
        if (hse_mhz < 4u || hse_mhz > 26u)
            hse_mhz = 0;                           /* not measured: trust the board header */
        m = hse_mhz ? hse_mhz : BOARD_HSE_HZ / 1000000u;
    }
    /* PLL: input 1 MHz, VCO x432 = 432 MHz, SYSCLK /2 = 216 MHz, USB /9 = 48 MHz */
    RCC_PLLCFGR = (RCC_PLLCFGR & 0xF0BC8000u) | m | (432u << 6) | (0u << 16) |
                  (hse ? (1u << 22) : 0u) | (9u << 24);
    RCC_CR |= 1u << 24;                            /* PLLON */
    for (n = 0; !(RCC_CR & (1u << 25)) && n < F7_WAIT; n++)
        ;
    /* the regulator's voltage scale is applied once the PLL runs (ChibiOS waits for VOSRDY here) */
    for (n = 0; !(PWR_CSR1 & (1u << 14)) && n < F7_WAIT; n++)   /* VOSRDY */
        ;
    /* over-drive: needed above 180 MHz. Switched on while SYSCLK is still HSI
       (RM0410 "Entering Over-drive mode"). If it never comes ready the part is faulty: the
       clock tree is still set up for 216 MHz (every timer and baud divider assumes it), but the
       result is reported like a failed crystal (CE_ST_HSE_FAIL, USB left off). */
    PWR_CR1 |= 1u << 16;                           /* ODEN */
    for (n = 0; !(PWR_CSR1 & (1u << 16)) && n < F7_WAIT; n++)   /* ODRDY */
        ;
    if (!(PWR_CSR1 & (1u << 16)))
        hse = 0;
    PWR_CR1 |= 1u << 17;                           /* ODSWEN */
    for (n = 0; !(PWR_CSR1 & (1u << 17)) && n < F7_WAIT; n++)   /* ODSWRDY */
        ;
    if (!(PWR_CSR1 & (1u << 17)))
        hse = 0;
    /* 216 MHz at 2.7..3.6 V: 7 wait states (ChibiOS STM32_7WS_THRESHOLD), read back before the
       switch as ChibiOS does; ART accelerator and prefetch on (they serve the ITCM flash
       interface; code runs from AXIM, where the I-cache set up in startup.c does the work) */
    FLASH_ACR = 7u | (1u << 8) | (1u << 9);
    for (n = 0; (FLASH_ACR & 0xFu) != 7u && n < F7_WAIT; n++)
        ;
    RCC_CFGR = (RCC_CFGR & ~0xFCF0u) | (5u << 10) | (4u << 13); /* AHB /1, APB1 /4, APB2 /2 */
    RCC_CFGR = (RCC_CFGR & ~3u) | 2u;              /* SYSCLK = PLL */
    for (n = 0; ((RCC_CFGR >> 2) & 3u) != 2u && n < F7_WAIT; n++)
        ;
    /* cefi uses no 32 kHz crystal, and on some boards PC14 is an output: an LSE left on
       by older firmware owns that pin whatever its GPIO mode, so clear it. */
    PWR_CR1 |= 1u << 8;                            /* DBP: backup domain write access */
    RCC_BDCR &= ~1u;                               /* LSEON = 0 */
    return hse;
}

unsigned hw_hse_mhz(void)
{
    return hse_mhz;
}
