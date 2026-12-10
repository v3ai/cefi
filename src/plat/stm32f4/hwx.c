/* hwx.c - STM32F4 real-time clock and backup registers, option bytes (BOR, write
 * protection). The arithmetic is in src/core (ce_rtc.c, ce_opt.c). Register use per
 * ST RM0090 (RTC, FLASH option bytes). Platform code (C99).
 *
 * The RTC runs from the LSI (about 32 kHz, +-40 %, so the clock is only as good as
 * that): rusEFI's STM32 boards do the same (mcuconf STM32_RTCSEL_LSI), and the LSE pins
 * PC14/PC15 are outputs on some boards here (miata-ecus: PC14 is the fuel pump). The
 * date is lost with VBAT; a reset RTC reads 1980-01-01 and hw_rtc_get reports "not set". */
#include "board_cfg.h"
#include "hw.h"
#include "ce_rtc.h"
#include "ce_opt.h"

#ifndef BOARD_RTC_HZ
#define BOARD_RTC_HZ 32000u         /* the LSI */
#endif
#ifndef BOARD_BOR_LEVEL
#define BOARD_BOR_LEVEL (-1)        /* leave the brown-out level alone (rusEFI sets CE_BOR_LEVEL1) */
#endif

/* ---- RTC (RM0090 chapter 26) ---- */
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
    RCC_CSR |= 1u;                                 /* LSION */
    if (!wait_set(&RCC_CSR, 2u))                   /* LSIRDY */
        return 0;
    if (((RCC_BDCR >> 8) & 3u) != 2u) {            /* the clock source can only be chosen after a reset */
        RCC_BDCR = 1u << 16;                       /* BDRST */
        RCC_BDCR = 0;
        RCC_BDCR = 2u << 8;                        /* RTCSEL = LSI */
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

/* ---- option bytes (RM0090 section 3.7, the programming sequence of 3.7.2) ---- */
#define FLASH_OPTKEYR REG(FLASH_BASE_R + 0x08u)
#define FLASH_OPTCR   REG(FLASH_BASE_R + 0x14u)
#define FLASH_OPTCR1  REG(FLASH_BASE_R + 0x18u)
#define FLASH_BSY     (1u << 16)

static int is_f42x(void)
{
    return (REG(0xE0042000u) & 0xFFFu) == 0x419u;  /* DBGMCU_IDCODE: F42x/F43x */
}

static int flash_idle(void)
{
    uint32_t n;

    for (n = 0; n < 4000000u; n++)
        if (!(FLASH_SR & FLASH_BSY))
            return 1;
    return 0;
}

static int opt_unlock(void)
{
    if (!flash_idle())
        return 0;
    if (FLASH_OPTCR & CE_OPT_OPTLOCK) {
        FLASH_OPTKEYR = 0x08192A3Bu;
        FLASH_OPTKEYR = 0x4C5D6E7Fu;
    }
    return !(FLASH_OPTCR & CE_OPT_OPTLOCK);
}

/* start the programming (OPTSTRT), wait, lock again; the CPU stalls on flash fetches while
   BSY is set, which is why this is done only with the engine stopped */
static int opt_commit(void)
{
    int ok;

    hw_wdg_long(1);                                /* programming time is unspecified */
    FLASH_OPTCR |= CE_OPT_OPTSTRT;
    ok = flash_idle();
    hw_wdg_long(0);
    if (!ok)
        return 0;
    FLASH_OPTCR |= CE_OPT_OPTLOCK;
    return 1;
}

uint32_t hw_opt_read(void)
{
    return FLASH_OPTCR;
}

/* BOR_Set: the HAL writes byte 0 of OPTCR (the user bytes) and sets OPTSTRT; the new level
   is active after the next reset */
int hw_opt_bor_set(unsigned level)
{
    int change;
    uint32_t want = ce_opt_bor_set(FLASH_OPTCR, level, &change);

    if (!change)
        return 1;
    irq_disable();
    if (!opt_unlock()) {
        irq_enable();
        return 0;
    }
    *(volatile uint8_t *)(uintptr_t)(FLASH_BASE_R + 0x14u) = (uint8_t)want;
    change = opt_commit();
    irq_enable();
    return change && ce_opt_bor_get(FLASH_OPTCR) == (level & 3u);
}

/* removeWRP: nWRP bits all ones (halfword at OPTCR+2, and OPTCR1+2 on the F42x/F43x) */
int hw_opt_wrp_remove(void)
{
    int c0, c1 = 0, ok;

    (void)ce_opt_wrp_clear(FLASH_OPTCR, &c0);
    if (is_f42x())
        (void)ce_opt_wrp1_clear(FLASH_OPTCR1, &c1);
    if (!c0 && !c1)
        return 1;
    irq_disable();
    if (!opt_unlock()) {
        irq_enable();
        return 0;
    }
    if (c0)
        *(volatile uint16_t *)(uintptr_t)(FLASH_BASE_R + 0x16u) |= 0x0FFFu;
    if (c1)
        *(volatile uint16_t *)(uintptr_t)(FLASH_BASE_R + 0x1Au) |= 0x0FFFu;
    ok = opt_commit();
    irq_enable();
    return ok;
}

/* called once from main(): rusEFI's baseMCUInit() does BOR_Set(BOR_Level_1) */
int hw_opt_apply(void)
{
#if BOARD_BOR_LEVEL >= 0
    return hw_opt_bor_set((unsigned)BOARD_BOR_LEVEL);
#else
    return 1;
#endif
}
