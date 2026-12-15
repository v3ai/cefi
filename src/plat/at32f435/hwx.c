/* hwx.c - AT32F435 real-time clock and its backup registers. The ERTC is register
 * compatible with the STM32 RTCv2, which is the driver rusEFI runs on this chip
 * (ChibiOS os/hal/ports/AT32/AT32F4xx/platform.mk includes STM32/LLD/RTCv2), so this is
 * src/plat/stm32f4/hwx.c without the option bytes: rusEFI's AT32 port has BOR_Get and
 * BOR_Set as stubs ("TODO: Artery") and no remove_wrp. The arithmetic is in src/core
 * (ce_rtc.c). Platform code (C99).
 *
 * The ERTC runs from the LICK (about 40 kHz, poorly trimmed, so the clock is only as good
 * as that); rusEFI does the same (mcuconf STM32_RTCSEL_LSI). The date is lost with the
 * backup supply; a reset RTC reads 1980-01-01 and hw_rtc_get reports "not set". */
#include "board_cfg.h"
#include "hw.h"
#include "ce_rtc.h"

#ifndef BOARD_RTC_HZ
#define BOARD_RTC_HZ 40000u         /* the LICK */
#endif


/* ---- ERTC (registers as RM0090 chapter 26) ---- */
#define RTC_BASE   0x40002800u
#define RTC_TR     REG(RTC_BASE + 0x00u)
#define RTC_DR     REG(RTC_BASE + 0x04u)
#define RTC_CR     REG(RTC_BASE + 0x08u)
#define RTC_ISR    REG(RTC_BASE + 0x0Cu)
#define RTC_PRER   REG(RTC_BASE + 0x10u)
#define RTC_WPR    REG(RTC_BASE + 0x24u)
#define RTC_BKPR(n) REG(RTC_BASE + 0x50u + 4u * (n))
#define ISR_INIT   (1u << 7)
#define ISR_INITF  (1u << 6)
#define ISR_RSF    (1u << 5)
#define ISR_INITS  (1u << 4)

static int rtc_ready;

static int wait_set(volatile uint32_t *r, uint32_t bits)
{
    uint32_t n;

    for (n = 0; n < 2000000u; n++)
        if (*r & bits)
            return 1;
    return 0;
}

static int rtc_init_mode(void)
{
    RTC_WPR = 0xCAu;
    RTC_WPR = 0x53u;
    RTC_ISR |= ISR_INIT;
    if (wait_set(&RTC_ISR, ISR_INITF))
        return 1;
    RTC_ISR &= ~ISR_INIT;
    RTC_WPR = 0xFFu;
    return 0;
}

static void rtc_exit_mode(void)
{
    RTC_ISR &= ~ISR_INIT;
    RTC_WPR = 0xFFu;
}

int hw_rtc_init(void)
{
    p_u32 prer;

    if (ce_rtc_prer(BOARD_RTC_HZ, &prer) != 0)
        return 0;
    RCC_APB1ENR |= 1u << 28;                       /* PWR */
    (void)RCC_APB1ENR;
    PWR_CR |= 1u << 8;                             /* DBP: the backup domain is writable */
    RCC_CSR |= 1u;                                 /* LICKEN */
    if (!wait_set(&RCC_CSR, 2u))                   /* LICKSTBL */
        return 0;
    if (((RCC_BDCR >> 8) & 3u) != 2u) {            /* the clock source can only be chosen after a reset */
        RCC_BDCR = 1u << 16;                       /* BDRST */
        RCC_BDCR = 0;
        RCC_BDCR = 2u << 8;                        /* ERTCSEL = LICK */
    }
    RCC_BDCR |= 1u << 15;                          /* RTCEN */
    if (RTC_PRER != prer) {                        /* first use: the 1 Hz divider, 24 hour format */
        if (!rtc_init_mode())
            return 0;
        RTC_PRER = prer & 0x7FFFu;                 /* synchronous first, then the asynchronous */
        RTC_PRER = prer;
        RTC_CR &= ~(1u << 6);
        rtc_exit_mode();
    }
    RTC_WPR = 0xCAu;
    RTC_WPR = 0x53u;
    RTC_ISR &= ~ISR_RSF;                           /* wait for the shadow registers to follow */
    if (!wait_set(&RTC_ISR, ISR_RSF)) {
        RTC_WPR = 0xFFu;
        return 0;
    }
    RTC_WPR = 0xFFu;
    rtc_ready = 1;
    return 1;
}

int hw_rtc_get(struct ce_datetime *dt)
{
    p_u32 tr, dr;

    if (!rtc_ready)
        return 0;
    tr = RTC_TR;                                   /* reading TR freezes DR until it is read */
    dr = RTC_DR;
    ce_rtc_decode(tr, dr, dt);
    return (RTC_ISR & ISR_INITS) && ce_rtc_valid(dt);
}

int hw_rtc_set(const struct ce_datetime *dt)
{
    p_u32 tr, dr;

    if (!rtc_ready || !ce_rtc_valid(dt))
        return 0;
    ce_rtc_encode(dt, &tr, &dr);
    if (!rtc_init_mode())
        return 0;
    RTC_TR = tr;
    RTC_DR = dr;
    rtc_exit_mode();
    /* the shadow registers follow 2 RTCCLK after leaving init mode: clear RSF and wait for
       it, as hw_rtc_init does (HAL_RTC_SetTime does the same) */
    RTC_WPR = 0xCAu;
    RTC_WPR = 0x53u;
    RTC_ISR &= ~ISR_RSF;
    if (!wait_set(&RTC_ISR, ISR_RSF)) {
        RTC_WPR = 0xFFu;
        return 0;
    }
    RTC_WPR = 0xFFu;
    return 1;
}

/* ---- backup registers: rusEFI's backupRamLoad/Save on RTC BKP0R..BKP3R ---- */
static unsigned bkp_reg(int idx)
{
    switch (idx) {
    case CE_BKP_MCCSTATUS: return 1u;
    case CE_BKP_ODOMETER:  return 2u;
    case CE_BKP_ODOVALID:  return 3u;
    default:               return 0u;
    }
}

uint32_t hw_bkp_load(int idx)
{
    p_u32 regs[CE_BKP_REGS];
    unsigned i;

    for (i = 0; i < CE_BKP_REGS; i++)
        regs[i] = RTC_BKPR(i);
    return ce_bkp_load(regs, idx);
}

void hw_bkp_save(int idx, uint32_t value)
{
    p_u32 regs[CE_BKP_REGS];
    unsigned i, r = bkp_reg(idx);

    if (idx < 0 || idx >= CE_BKP_NUM)
        return;
    for (i = 0; i < CE_BKP_REGS; i++)
        regs[i] = RTC_BKPR(i);
    ce_bkp_save(regs, idx, value);
    RTC_BKPR(r) = regs[r];
}

