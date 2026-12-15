/* clock.c - STM32F405/407/427/429 clock set-up: HSE (measured against HSI) and the
 * PLL to 168 MHz with the 48 MHz USB clock. Shared by the engine firmware and the stim
 * firmware. Platform code (C99). Register use per ST RM0090. The crystal frequency to
 * assume comes from the board.h on the include path (BOARD_HSE_HZ); BOARD_HSE_BYPASS
 * there means the oscillator pin is driven by a clock (Nucleo boards). */
#include "stm32f4.h"
#include "board.h"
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
    TIM11_OR = 2u;                                 /* TI1_RMP = HSE_RTC */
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

int hw_clock_init(void)
{
    uint32_t n, m;
    int hse = 1;

    RCC_APB1ENR |= 1u << 28;                       /* PWR */
    PWR_CR |= 1u << 14;                            /* VOS: scale 1 for 168 MHz */
#ifdef BOARD_HSE_BYPASS
    RCC_CR |= 1u << 18;                            /* HSEBYP: a clock from the ST-LINK, not a crystal */
#endif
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
    /* PLL: input 1 MHz, VCO x336 = 336 MHz, SYSCLK /2 = 168 MHz, USB /7 = 48 MHz */
    RCC_PLLCFGR = (RCC_PLLCFGR & 0xF0BC8000u) | m | (336u << 6) | (0u << 16) |
                  (hse ? (1u << 22) : 0u) | (7u << 24);
    FLASH_ACR = 5u | (1u << 8) | (1u << 9) | (1u << 10);   /* 5 wait states, prefetch, caches */
    RCC_CFGR = (RCC_CFGR & ~0xFCF0u) | (5u << 10) | (4u << 13); /* AHB /1, APB1 /4, APB2 /2 */
    RCC_CR |= 1u << 24;                            /* PLLON */
    for (n = 0; !(RCC_CR & (1u << 25)) && n < 1000000u; n++)
        ;
    RCC_CFGR = (RCC_CFGR & ~3u) | 2u;              /* SYSCLK = PLL */
    for (n = 0; ((RCC_CFGR >> 2) & 3u) != 2u && n < 1000000u; n++)
        ;
    /* cefi uses no 32 kHz crystal, and on some boards PC14 is an output: an LSE left on
       by older firmware owns that pin whatever its GPIO mode (RM0090), so clear it. */
    PWR_CR |= 1u << 8;                             /* DBP: backup domain write access */
    RCC_BDCR &= ~1u;                               /* LSEON = 0 */
    return hse;
}

unsigned hw_hse_mhz(void)
{
    return hse_mhz;
}
