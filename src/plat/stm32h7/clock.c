/* clock.c - STM32H743 clock set-up: HSE (measured against HSI) and PLL1 to a 400 MHz
 * core, 200 MHz AHB, 100 MHz APB buses (200 MHz timers), PLL1_Q 80 MHz for FDCAN and
 * SPI1..3, PLL3_Q 48 MHz for USB, the ADCs on the 64 MHz HSI-derived per_ck. Shared
 * by the engine firmware. Platform code (C99). Register use per ST RM0433; the order
 * (supply, voltage scale, PLLs, flash wait states, dividers, switch) follows ChibiOS's
 * STM32H7xx hal_lld.c as rusEFI builds it, with ChibiOS's constants for 400 MHz at
 * VOS1 (no overdrive). The crystal frequency to assume comes from the board.h on the
 * include path (BOARD_HSE_HZ). Assumes the LDO supply (the reset default), not the
 * H743's SMPS option. */
/* Adapted from ChibiOS (C) Giovanni Di Sirio, Apache License 2.0, as vendored in rusEFI at
 * 4185dc5: os/hal/ports/STM32/STM32H7xx/hal_lld.c (stm32_clock_init, init_pwr) and
 * hal_lld_type1.h (the PLL ranges, STM32_FLASHBITS); the HSE measurement is the F4 code
 * of ../stm32f4/clock.c (rusEFI osc_detector.cpp) moved to the H7 timer. */
#include "stm32h7.h"
#include "board.h"
#include "hw.h"
#include "adc.h"                  /* h7_tim_mhz */
#include "ce_h7.h"                /* the PLL arithmetic: tested on the host */

static unsigned hse_mhz;
static uint32_t tim_mhz = 200u;                  /* the APB1 timer clock */

#define HSI_HZ 64000000u                       /* HSIDIV = /1 after reset */

/* The crystal against HSI: TIM17 input 1 can be the HSE 1 MHz clock (HSE / RTCPRE); time
   40 periods of HSE / 31 in HSI clocks (rusEFI's osc_detector does the same). Returns
   the nearest whole MHz, 0 if no capture came. Runs on HSI, before the PLL, with TIM17
   on the 64 MHz timer clock. TI1SEL = 0b0010 (HSE 1 MHz) is from RM0433's TIM17_TISEL;
   if it were wrong the measure times out or lands outside 4..26 MHz and the board's
   BOARD_HSE_HZ is used. */
#ifndef BOARD_HSE_FIXED                    /* a board with a fixed crystal measures nothing */
static unsigned hse_measure(void)
{
    uint32_t n, i, t0 = 0, t1 = 0, counts;
    unsigned mhz = 0;

    RCC_CFGR = (RCC_CFGR & ~(0x3Fu << 8)) | (31u << 8);   /* RTCPRE = 31 */
    RCC_APB2ENR |= 1u << 18;                       /* TIM17 */
    (void)RCC_APB2ENR;
    TIM17_CR1 = 0;
    TIM17_PSC = 0;
    TIM17_ARR = 0xFFFFu;
    TIM17_TISEL = 2u;                              /* TI1SEL: HSE 1 MHz clock */
    TIM17_CCMR1 = 1u;                              /* CC1S: input capture on TI1 */
    TIM17_CCER = 1u;                               /* CC1E */
    TIM17_SR = 0;
    TIM17_CR1 = 1u;
    for (i = 0; i < 42u; i++) {
        for (n = 0; !(TIM17_SR & 2u); n++)
            if (n > 200000u)
                goto done;                         /* no HSE clock (or no TIM17) */
        t1 = TIM17_CCR1;                           /* reading clears CC1IF */
        if (i == 1u)
            t0 = t1;                               /* the first capture is discarded */
    }
    counts = (t1 - t0) & 0xFFFFu;                  /* 40 periods */
    if (counts != 0u)
        mhz = (unsigned)(((uint64_t)HSI_HZ * 31u * 40u / counts + 500000u) / 1000000u);
done:
    TIM17_CR1 = 0;
    RCC_APB2ENR &= ~(1u << 18);
    RCC_CFGR &= ~(0x3Fu << 8);
    return mhz;
}
#endif

int hw_clock_init(void)
{
    uint32_t n, use3;
    p_u32 in_mhz, m1 = 0, n1 = 0, m3 = 0, n3 = 0, q3;      /* the core's type: uint32_t is long here */
    int hse = 1, pll_ok, usb_ok;

    /* supply and voltage scale: LDO on, USB regulator and its 3.3 V detector on, then
       VOS1 (what 400 MHz needs) and wait until it is reached. ChibiOS writes the LDO
       bit first and the rest after the supply is ready. */
    PWR_CR3 = 1u << 1;                             /* LDOEN */
    for (n = 0; !(PWR_CSR1 & (1u << 13)) && n < 1000000u; n++)   /* ACTVOSRDY */
        ;
    PWR_CR3 = (1u << 1) | (1u << 25) | (1u << 24); /* LDOEN, USBREGEN, USB33DEN */
    PWR_D3CR = (PWR_D3CR & ~(3u << 14)) | (3u << 14);            /* VOS1 */
    for (n = 0; !(PWR_D3CR & (1u << 13)) && n < 1000000u; n++)   /* VOSRDY */
        ;

    RCC_CR |= 1u << 16;                            /* HSEON */
    for (n = 0; !(RCC_CR & (1u << 17)); n++)       /* HSERDY */
        if (n > 400000u) {
            hse = 0;
            RCC_CR &= ~(1u << 16);
            break;
        }
    in_mhz = HSI_HZ / 1000000u;                    /* HSI 64 MHz */
    if (hse) {
        /* BOARD_HSE_FIXED (uaEFI H723, rusEFI: STM32_HSECLK=20000000, auto detect off):
           the crystal is the board's, nothing is measured */
#ifdef BOARD_HSE_FIXED
        hse_mhz = BOARD_HSE_HZ / 1000000u;
#else
        hse_mhz = hse_measure();
#endif
        if (hse_mhz < 4u || hse_mhz > 26u)
            hse_mhz = 0;                           /* not measured: trust the board header */
        in_mhz = hse_mhz ? hse_mhz : BOARD_HSE_HZ / 1000000u;
    }
    /* PLL1: VCO 800 MHz (wide range), P = 2: 400 MHz core; Q = 10: 80 MHz for FDCAN and
       SPI1..3. PLL3: VCO 48 x Q for a 48 MHz USB clock on PLL3_Q (Q picked to fit the
       crystal). Both need a whole-MHz crystal; one that fits no divider pair runs the PLLs
       from the HSI instead (USB then is only as accurate as the HSI). */
    if (hse && (!ce_h7_pll_fit(in_mhz, 800u, &m1, &n1))) {
        RCC_CR &= ~(1u << 16);
        hse = 0;
        in_mhz = HSI_HZ / 1000000u;
    }
    if (!hse)
        (void)ce_h7_pll_fit(in_mhz, 800u, &m1, &n1);     /* 64 MHz: M = 32, N = 400 */
    for (q3 = 4u; q3 <= 16u; q3++)
        if (ce_h7_pll_fit(in_mhz, 48u * q3, &m3, &n3))
            break;
    use3 = q3 <= 16u;                              /* none fits: no USB clock, the rest still runs */
    if (!use3) {
        q3 = 4u;
        m3 = 1u;
        n3 = 4u;
    }

    RCC_PLLCKSELR = (m3 << 20) | (m1 << 4) | (hse ? 2u : 0u);   /* DIVM3, DIVM1, PLLSRC */
    RCC_PLLCFGR = (ce_h7_pll_vcosel(in_mhz, m3) << 9) | (ce_h7_pll_rge(in_mhz, m3) << 10) |   /* PLL3: VCOSEL, RGE */
                  (ce_h7_pll_rge(in_mhz, m1) << 2) |   /* PLL1 (800 MHz: the wide VCO) */
                  (1u << 16) | (1u << 17) | (1u << 23);   /* DIVP1EN, DIVQ1EN, DIVQ3EN */
    RCC_PLL1FRACR = 0;
    RCC_PLL3FRACR = 0;
    RCC_PLL1DIVR = (n1 - 1u) | (1u << 9) | (9u << 16) | (1u << 24);   /* P = 2, Q = 10, R = 2 */
    RCC_PLL3DIVR = (n3 - 1u) | (1u << 9) | ((q3 - 1u) << 16) | (1u << 24);   /* P = 2, Q, R = 2 */
    RCC_CR |= (1u << 24) | (use3 ? (1u << 28) : 0u);   /* PLL1ON, PLL3ON */
    for (n = 0; (RCC_CR & ((1u << 25) | (use3 ? (1u << 29) : 0u))) != ((1u << 25) | (use3 ? (1u << 29) : 0u)) && n < 2000000u; n++)
        ;
    /* Deviation from ChibiOS (which waits without end): a PLL that does not lock is reported (the
       return value: CE_ST_HSE_FAIL, no USB). Without PLL3 the rest runs as usual; without PLL1 the
       core stays on the HSI instead of hanging or running on a dead clock, and the microsecond
       timer is set for that (h7_tim_mhz). */
    pll_ok = (RCC_CR & (1u << 25)) != 0u;
    usb_ok = use3 && (RCC_CR & (1u << 29)) != 0u;

    /* AHB, APB: HCLK = SYSCLK / 2 = 200 MHz, every APB = HCLK / 2 = 100 MHz */
    RCC_D1CFGR = (0u << 8) | (4u << 4) | 8u;       /* D1CPRE /1, D1PPRE /2, HPRE /2 */
    RCC_D2CFGR = (4u << 8) | (4u << 4);            /* D2PPRE2 /2, D2PPRE1 /2 */
    RCC_D3CFGR = 4u << 4;                          /* D3PPRE /2 */
    /* kernel clocks: per_ck = HSI; ADCs on per_ck; FDCAN on PLL1_Q; SPI1..3 on PLL1_Q;
       USB on PLL3_Q; USART3 on its APB clock (reset value) */
    RCC_D1CCIPR &= ~(3u << 28);                    /* CKPERSEL = HSI */
    RCC_D2CCIP1R = (RCC_D2CCIP1R & ~((3u << 28) | (7u << 12))) | (1u << 28);
    RCC_D2CCIP2R = (RCC_D2CCIP2R & ~(3u << 20)) | (2u << 20);
    RCC_D3CCIPR = (RCC_D3CCIPR & ~(3u << 16)) | (2u << 16);
    /* flash: 2 wait states and the high-frequency programming delay for 200 MHz at VOS1
       (ChibiOS: WRHIGHFREQ = 3 always), set before the clock gets faster */
    FLASH_ACR = (3u << 4) | 2u;
    for (n = 0; (FLASH_ACR & 0xFu) != 2u && n < 1000000u; n++)
        ;
    if (pll_ok) {
        RCC_CFGR = (RCC_CFGR & ~7u) | 3u;          /* SYSCLK = PLL1_P */
        for (n = 0; ((RCC_CFGR >> 3) & 7u) != 3u && n < 1000000u; n++)
            ;
        pll_ok = ((RCC_CFGR >> 3) & 7u) == 3u;
    }
    tim_mhz = pll_ok ? 200u : HSI_HZ / 2000000u;   /* SYSCLK / 2 (HCLK) / 2 (APB1) x 2 (timers) */
    /* cefi uses no 32 kHz crystal, and on some boards PC14 is an output: an LSE left on
       by older firmware owns that pin whatever its GPIO mode, so clear it. */
    PWR_CR1 |= 1u << 8;                            /* DBP: backup domain write access */
    RCC_BDCR &= ~1u;                               /* LSEON = 0 */
    return hse && pll_ok && usb_ok;
}

uint32_t h7_tim_mhz(void)
{
    return tim_mhz;
}

unsigned hw_hse_mhz(void)
{
    return hse_mhz;
}
