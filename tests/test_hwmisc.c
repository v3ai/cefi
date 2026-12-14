/* test_hwmisc.c - the platform helpers that have pure parts: the real-time clock
 * (src/core/ce_rtc.c), timer input capture (ce_icu.c) and the option bytes (ce_opt.c).
 * The date test is rusEFI's unit_tests/tests/util/test_datetime.cpp, translated with its
 * expected values (from GNU date -u). */
#include <string.h>
#include "t.h"
#include "ce_rtc.h"
#include "ce_icu.h"
#include "ce_opt.h"
#include "ce_engine.h"

static p_u32 epoch_of(p_u32 year, unsigned month, unsigned day, unsigned hour, unsigned minute,
                      unsigned second)
{
    ce_datetime d;

    d.year = year;
    d.month = (p_u8)month;
    d.day = (p_u8)day;
    d.hour = (p_u8)hour;
    d.minute = (p_u8)minute;
    d.second = (p_u8)second;
    return ce_rtc_epoch(&d);
}

static void t_epoch(void)
{
    /* util.dateTimeToEpochTime */
    EQ(epoch_of(1970, 1, 1, 0, 0, 0), 0);
    EQ(epoch_of(1970, 1, 1, 0, 0, 1), 1);
    EQ(epoch_of(1970, 12, 31, 23, 59, 59), 31535999L);
    EQ(epoch_of(2024, 2, 29, 0, 0, 0), 1709164800L);
    EQ(epoch_of(2000, 2, 29, 0, 0, 0), 951782400L);
    EQ(epoch_of(2000, 3, 1, 0, 0, 0), 951868800L);
    EQ(epoch_of(2023, 2, 28, 0, 0, 0) + 86400u, epoch_of(2023, 3, 1, 0, 0, 0));
    EQ(epoch_of(2024, 2, 28, 0, 0, 0) + 2u * 86400u, epoch_of(2024, 3, 1, 0, 0, 0));
    EQ(epoch_of(2016, 2, 13, 0, 24, 11), 1455323051L);
    EQ(epoch_of(2026, 8, 13, 15, 34, 56), 1786635296L);
    EQ(epoch_of(2026, 8, 13, 0, 0, 0) + 23u * 3600u + 59u * 60u + 59u, epoch_of(2026, 8, 13, 23, 59, 59));
    CHECK(epoch_of(2038, 1, 19, 3, 14, 8) == 2147483648UL);
    CHECK(epoch_of(2100, 1, 1, 0, 0, 0) == 4102444800UL);
    EQ(epoch_of(2100, 2, 28, 0, 0, 0) + 86400u, epoch_of(2100, 3, 1, 0, 0, 0));
    EQ(epoch_of(1969, 12, 31, 0, 0, 0), 0);          /* before 1970: 0 (rusEFI wraps) */
}

static void t_calendar(void)
{
    ce_datetime d, e;
    p_u32 s;
    unsigned wd;

    /* from_epoch inverts epoch over 1970..2105, checked on a coarse and a fine sweep */
    for (s = 0; s < 4294967295UL - 400000000UL; s += 86400UL * 37UL + 12345UL) {
        ce_rtc_from_epoch(s, &d);
        if (ce_rtc_epoch(&d) != s) {
            CHECK(0);
            break;
        }
    }
    for (s = 951782400UL - 100000UL; s < 951782400UL + 200000UL; s += 997UL) {
        ce_rtc_from_epoch(s, &d);
        if (ce_rtc_epoch(&d) != s) {
            CHECK(0);
            break;
        }
    }
    ce_rtc_from_epoch(1786635296UL, &d);
    EQ(d.year, 2026); EQ(d.month, 8); EQ(d.day, 13);
    EQ(d.hour, 15); EQ(d.minute, 34); EQ(d.second, 56);
    ce_rtc_from_epoch(951782400UL, &d);
    EQ(d.year, 2000); EQ(d.month, 2); EQ(d.day, 29);

    /* weekdays: 1970-01-01 Thursday, 2000-01-01 Saturday, 2024-02-29 Thursday, 2026-12-09 Wednesday */
    d.year = 1970; d.month = 1; d.day = 1; d.hour = d.minute = d.second = 0;
    EQ(ce_rtc_weekday(&d), 4);
    d.year = 2000;
    EQ(ce_rtc_weekday(&d), 6);
    d.year = 2024; d.month = 2; d.day = 29;
    EQ(ce_rtc_weekday(&d), 4);
    d.year = 2026; d.month = 12; d.day = 9;
    EQ(ce_rtc_weekday(&d), 3);
    d.year = 2023; d.month = 1; d.day = 1;
    EQ(ce_rtc_weekday(&d), 7);                       /* a Sunday */
    /* weekdays advance by one with each day, over a leap year */
    ce_rtc_from_epoch(epoch_of(2023, 12, 20, 12, 0, 0), &d);
    wd = ce_rtc_weekday(&d);
    for (s = 0; s < 800u; s++) {
        ce_rtc_from_epoch(epoch_of(2023, 12, 20, 12, 0, 0) + s * 86400u, &e);
        if (ce_rtc_weekday(&e) != (wd - 1u + (unsigned)s) % 7u + 1u) {
            CHECK(0);
            break;
        }
    }

    EQ(ce_rtc_days_in_month(2024, 2), 29);
    EQ(ce_rtc_days_in_month(2023, 2), 28);
    EQ(ce_rtc_days_in_month(2100, 2), 28);
    EQ(ce_rtc_days_in_month(2000, 2), 29);
    EQ(ce_rtc_days_in_month(2026, 4), 30);
    EQ(ce_rtc_days_in_month(2026, 12), 31);
    EQ(ce_rtc_days_in_month(2026, 0), 0);
    EQ(ce_rtc_days_in_month(2026, 13), 0);

    d.year = 2026; d.month = 2; d.day = 29; d.hour = 0; d.minute = 0; d.second = 0;
    CHECK(!ce_rtc_valid(&d));
    d.day = 28;
    CHECK(ce_rtc_valid(&d));
    d.year = 1979;
    CHECK(!ce_rtc_valid(&d));
    d.year = 2079;
    CHECK(ce_rtc_valid(&d));
    d.year = 2080;
    CHECK(!ce_rtc_valid(&d));
    d.year = 2026; d.hour = 24;
    CHECK(!ce_rtc_valid(&d));
}

static void t_regs(void)
{
    ce_datetime d, e;
    p_u32 tr, dr;

    /* 2026-12-09 21:19:55 is a Wednesday: TR 0x211955, DR yy 46 (2026-1980), WDU 3, month 12, day 09 */
    d.year = 2026; d.month = 12; d.day = 9; d.hour = 21; d.minute = 19; d.second = 55;
    ce_rtc_encode(&d, &tr, &dr);
    CHECK(tr == 0x00211955UL);
    CHECK(dr == (0x00460000UL | (3UL << 13) | 0x1209UL));
    ce_rtc_decode(tr, dr, &e);
    EQ(e.year, 2026); EQ(e.month, 12); EQ(e.day, 9);
    EQ(e.hour, 21); EQ(e.minute, 19); EQ(e.second, 55);
    t_mix_u32(tr);
    t_mix_u32(dr);
    /* the RTC's reset value: 2000-01-01 00:00:00 reads as 1980-01-01 in ChibiOS's base year */
    ce_rtc_decode(0x0UL, 0x00002101UL, &e);
    EQ(e.year, 1980); EQ(e.month, 1); EQ(e.day, 1);
    /* encode/decode over every day of the range, at odd times */
    {
        p_u32 s;
        int bad = 0;
        for (s = epoch_of(1980, 1, 1, 0, 0, 0); s < epoch_of(2080, 1, 1, 0, 0, 0); s += 86400UL * 3UL + 7919UL) {
            ce_rtc_from_epoch(s, &d);
            ce_rtc_encode(&d, &tr, &dr);
            ce_rtc_decode(tr, dr, &e);
            if (ce_rtc_epoch(&e) != s)
                bad++;
        }
        EQ(bad, 0);
    }
    /* prescalers: LSI 32 kHz and the 40 kHz of the AT32's LICK, LSE 32768 */
    EQ(ce_rtc_prer(32000UL, &tr), 0);
    CHECK(tr == ((127UL << 16) | 249UL));
    EQ(ce_rtc_prer(32768UL, &tr), 0);
    CHECK(tr == ((127UL << 16) | 255UL));
    EQ(ce_rtc_prer(40000UL, &tr), 0);
    CHECK(tr == ((124UL << 16) | 319UL));            /* 125 x 320 */
    EQ(ce_rtc_prer(127UL * 4093UL, &tr), 0);          /* a prime-ish product */
    EQ(ce_rtc_prer(2UL * 4093UL * 997UL, &tr), -1);   /* no async <= 128 gives sync <= 32768 */
}

static void t_rtc_dt(void)
{
    ce_datetime d, e;
    ce_rtc_dt ts;

    d.year = 2026; d.month = 12; d.day = 9; d.hour = 21; d.minute = 19; d.second = 55;
    ce_rtc_from_efi(&d, &ts);
    EQ(ts.year, 46);
    EQ(ts.month, 12);
    EQ(ts.day, 9);
    EQ(ts.millisecond, ((21L * 60 + 19) * 60 + 55) * 1000L);
    EQ(ts.dayofweek, 0);
    ce_rtc_to_efi(&ts, &e);
    EQ(e.year, 2026); EQ(e.month, 12); EQ(e.day, 9);
    EQ(e.hour, 21); EQ(e.minute, 19); EQ(e.second, 55);
    d.year = 1970;
    ce_rtc_from_efi(&d, &ts);
    EQ(ts.year, 0);                                  /* rusEFI wraps */
}

static void t_text(void)
{
    ce_datetime d, e;
    char buf[32];

    d.year = 2022; d.month = 9; d.day = 19; d.hour = 21; d.minute = 19; d.second = 55;
    ce_rtc_date_print(&d, buf);
    CHECK(strcmp(buf, "19 Sep 2022 21:19:55") == 0);
    CHECK(ce_rtc_date_short(&d, buf));
    CHECK(strcmp(buf, "220919_211955") == 0);
    d.year = 2016; d.month = 1; d.day = 2; d.hour = 3; d.minute = 4; d.second = 5;
    CHECK(ce_rtc_date_short(&d, buf));
    CHECK(strcmp(buf, "160102_030405") == 0);
    d.year = 2015;                                   /* outside 2016..2030: not set */
    CHECK(!ce_rtc_date_short(&d, buf));
    CHECK(buf[0] == 0);
    d.year = 2031;
    CHECK(!ce_rtc_date_short(&d, buf));
    d.year = 1980;                                   /* what a reset RTC reads */
    CHECK(!ce_rtc_date_short(&d, buf));

    /* date_set */
    CHECK(ce_rtc_parse_iso("2026-12-09T21:19:55", &e));
    EQ(e.year, 2026); EQ(e.month, 12); EQ(e.day, 9);
    EQ(e.hour, 21); EQ(e.minute, 19); EQ(e.second, 55);
    CHECK(ce_rtc_parse_iso("2024-02-29T00:00:00Z", &e));      /* trailing text is ignored */
    EQ(e.day, 29);
    d = e;
    CHECK(!ce_rtc_parse_iso("2026-02-29T00:00:00", &e));      /* not a leap year */
    CHECK(!ce_rtc_parse_iso("2026-13-01T00:00:00", &e));
    CHECK(!ce_rtc_parse_iso("2026-00-01T00:00:00", &e));
    CHECK(!ce_rtc_parse_iso("2026-01-00T00:00:00", &e));
    CHECK(!ce_rtc_parse_iso("2026-01-01T24:00:00", &e));
    CHECK(!ce_rtc_parse_iso("2026-01-01T00:60:00", &e));
    CHECK(!ce_rtc_parse_iso("2026-01-01T00:00:60", &e));
    CHECK(!ce_rtc_parse_iso("2026-01-01 00:00:00", &e));      /* no T */
    CHECK(!ce_rtc_parse_iso("2026-01-01T00:00", &e));         /* too short */
    CHECK(!ce_rtc_parse_iso("abcd-01-01T00:00:00", &e));
    CHECK(!ce_rtc_parse_iso("", &e));
    EQ(e.day, d.day);                                          /* untouched by the refusals */
}

static void t_bkp(void)
{
    p_u32 r[CE_BKP_REGS];
    int i;

    for (i = 0; i < CE_BKP_REGS; i++)
        r[i] = 0xFFFFFFFFUL;
    /* BKP0R: stepper position in 0..15, ignition counter in 16..23, the rest untouched */
    ce_bkp_save(r, CE_BKP_STEPPER, 0x1234u);
    CHECK(r[0] == 0xFFFF1234UL);
    ce_bkp_save(r, CE_BKP_IGNCOUNT, 0x7Fu);
    CHECK(r[0] == 0xFF7F1234UL);
    ce_bkp_save(r, CE_BKP_STEPPER, 0x1FFFFu);                  /* masked to 16 bits */
    CHECK(r[0] == 0xFF7FFFFFUL);
    ce_bkp_save(r, CE_BKP_IGNCOUNT, 0x1A5u);                   /* masked to 8 bits */
    CHECK(r[0] == 0xFFA5FFFFUL);
    EQ(ce_bkp_load(r, CE_BKP_STEPPER), 0xFFFF);
    EQ(ce_bkp_load(r, CE_BKP_IGNCOUNT), 0xA5);
    ce_bkp_save(r, CE_BKP_MCCSTATUS, 0xCAFE0001UL);
    ce_bkp_save(r, CE_BKP_ODOMETER, 123456UL);
    ce_bkp_save(r, CE_BKP_ODOVALID, ~123456UL & 0xFFFFFFFFUL);
    CHECK(ce_bkp_load(r, CE_BKP_MCCSTATUS) == 0xCAFE0001UL);
    EQ(ce_bkp_load(r, CE_BKP_ODOMETER), 123456);
    CHECK(ce_bkp_load(r, CE_BKP_ODOVALID) == (~123456UL & 0xFFFFFFFFUL));
    CHECK(r[1] == 0xCAFE0001UL && r[2] == 123456UL);
    ce_bkp_save(r, 99, 5u);                                     /* rusEFI: criticalError; here ignored */
    CHECK(r[0] == 0xFFA5FFFFUL);
    EQ(ce_bkp_load(r, 99), 0);
}

static void t_cmd(void)
{
    ce_rtc_cmdst c;
    ce_datetime d;
    p_u32 e = epoch_of(2026, 12, 9, 21, 19, 55);

    ce_rtc_cmd_init(&c);
    EQ(ce_rtc_cmd(&c, 4, 1, &d), 0);                            /* not ours */
    EQ(ce_rtc_cmd(&c, CE_CMD_RTC_LO, 5, &d), -1);               /* low half first: refused */
    EQ(ce_rtc_cmd(&c, CE_CMD_RTC_HI, (unsigned)(e >> 16), &d), 1);
    EQ(ce_rtc_cmd(&c, CE_CMD_RTC_LO, (unsigned)(e & 0xFFFFu), &d), 2);
    EQ(d.year, 2026); EQ(d.month, 12); EQ(d.day, 9);
    EQ(d.hour, 21); EQ(d.minute, 19); EQ(d.second, 55);
    EQ(ce_rtc_cmd(&c, CE_CMD_RTC_LO, 7, &d), -1);               /* the pair is used up */
    /* 1975 and 2100 are outside the RTC's years */
    (void)ce_rtc_cmd(&c, CE_CMD_RTC_HI, (unsigned)(epoch_of(1975, 1, 1, 0, 0, 0) >> 16), &d);
    EQ(ce_rtc_cmd(&c, CE_CMD_RTC_LO, (unsigned)(epoch_of(1975, 1, 1, 0, 0, 0) & 0xFFFFu), &d), -1);
    (void)ce_rtc_cmd(&c, CE_CMD_RTC_HI, (unsigned)(epoch_of(2100, 1, 1, 0, 0, 0) >> 16), &d);
    EQ(ce_rtc_cmd(&c, CE_CMD_RTC_LO, (unsigned)(epoch_of(2100, 1, 1, 0, 0, 0) & 0xFFFFu), &d), -1);
}

/* ---- timer input capture ---- */
static void t_icu(void)
{
    ce_icu_set s;
    ce_icu_pin p, q;

    /* every timer but 6 and 7, then the way the platform sets it up: TIM2 channels 1 and 2 are
       the output queue and the aux PWM */
    ce_icu_set_init(&s, 0x7F3Eu);
    s.used[2] = 3u;
    /* Proteus: crank PC6, cam PE11 */
    EQ(ce_icu_alloc(&s, 2, 6, &p), 0);                           /* TIM3 CH1, AF2 */
    EQ(p.timer, 3); EQ(p.chan, 1); EQ(p.af, 2);
    EQ(ce_icu_alloc(&s, 4, 11, &q), 0);                          /* TIM1 CH2, AF1 */
    EQ(q.timer, 1); EQ(q.chan, 2); EQ(q.af, 1);
    /* PC6 is TIM3 CH1 or TIM8 CH1: the second claim of the pin takes TIM8 (rusEFI: "another
       icu available on this pin") */
    EQ(ce_icu_alloc(&s, 2, 6, &q), 0);
    EQ(q.timer, 8); EQ(q.chan, 1); EQ(q.af, 3);
    CHECK(!ce_icu_available(&s, 2, 6));                          /* both taken now */
    EQ(ce_icu_alloc(&s, 2, 6, &q), -1);
    ce_icu_release(&s, &p);
    CHECK(ce_icu_available(&s, 2, 6));
    /* PC7: TIM3 CH2 - same timer as the crank, another channel */
    EQ(ce_icu_alloc(&s, 2, 7, &q), 0);
    EQ(q.timer, 3); EQ(q.chan, 2);
    /* pins with no timer: PE7 (miata crank, TIM1_ETR), PE8 (TIM1_CH1N), PD5 */
    CHECK(!ce_icu_available(&s, 4, 7));
    CHECK(!ce_icu_available(&s, 4, 8));
    CHECK(!ce_icu_available(&s, 3, 5));
    EQ(ce_icu_alloc(&s, 4, 7, &q), -1);
    /* a timer the platform does not hand out: TIM2 CH1/CH2 are taken, CH3/CH4 are free */
    ce_icu_set_init(&s, 0x7F3Eu);
    s.used[2] = 3u;
    CHECK(ce_icu_available(&s, 0, 0));                           /* PA0: TIM5 CH1 */
    CHECK(!ce_icu_available(&s, 0, 15));                         /* PA15: TIM2 CH1 is taken */
    CHECK(ce_icu_available(&s, 0, 2));                           /* PA2: TIM2 CH3 */
    EQ(ce_icu_alloc(&s, 0, 2, &q), 0);
    EQ(q.timer, 2); EQ(q.chan, 3);                               /* TIM2: the engine clock itself */
    ce_icu_set_init(&s, 0u);
    CHECK(!ce_icu_available(&s, 2, 6));
    /* PB8/PB9: TIM4 CH3/CH4 (rusEFI's table says TIM3, which these pins do not have) */
    ce_icu_set_init(&s, 0x7FFFu);
    EQ(ce_icu_alloc(&s, 1, 8, &q), 0);
    EQ(q.timer, 4); EQ(q.chan, 3);
    EQ(ce_icu_alloc(&s, 1, 9, &q), 0);
    EQ(q.timer, 4); EQ(q.chan, 4);

    /* the timers */
    CHECK(ce_icu_timer_info(6) == 0 && ce_icu_timer_info(7) == 0 && ce_icu_timer_info(0) == 0);
    CHECK(ce_icu_timer_info(15) == 0);
    CHECK(ce_icu_timer_info(2)->bits32 && ce_icu_timer_info(5)->bits32);
    CHECK(!ce_icu_timer_info(3)->bits32);
    EQ(ce_icu_timer_info(1)->irq, 27);
    EQ(ce_icu_timer_info(3)->irq, 29);
    EQ(ce_icu_timer_info(9)->nchan, 2);
    EQ(ce_icu_timer_info(14)->nchan, 1);

    /* stamps: now and the timer's count read back to back, the capture some ticks earlier */
    CHECK(ce_icu_stamp(1000000UL, 5000UL, 4000UL, 0xFFFFUL) == 999000UL);
    /* the 16-bit counter wrapped between the edge and the interrupt */
    CHECK(ce_icu_stamp(1000000UL, 100UL, 65500UL, 0xFFFFUL) == 1000000UL - 136UL);
    /* the clock wrapped too */
    CHECK(ce_icu_stamp(50UL, 120UL, 100UL, 0xFFFFUL) == 30UL);
    /* a 32-bit timer wrapped (36 counts old) and the engine clock wrapped with it */
    CHECK(ce_icu_stamp(10UL, 20UL, 0xFFFFFFF0UL, 0xFFFFFFFFUL) == 0xFFFFFFE6UL);
    CHECK(ce_icu_stamp(7UL, 9UL, 9UL, 0xFFFFUL) == 7UL);          /* captured this very tick */
    /* a capture one count ahead of the counter read (overcapture while the handler ran):
       stamped now, not 65.5 ms ago */
    CHECK(ce_icu_stamp(1000000UL, 5000UL, 5001UL, 0xFFFFUL) == 1000000UL);
    CHECK(ce_icu_stamp(1000000UL, 5UL, 7UL, 0xFFFFFFFFUL) == 1000000UL);
    t_mix_u32(ce_icu_stamp(1000000UL, 100UL, 65500UL, 0xFFFFUL));
    /* prescalers for 1 MHz ticks */
    EQ(ce_icu_psc(84000000UL), 83);
    EQ(ce_icu_psc(168000000UL), 167);
    EQ(ce_icu_psc(144000000UL), 143);
    EQ(ce_icu_psc(0UL), 0);

    /* the choice of method */
    EQ(ce_tin_choose(P_FALSE, CE_TIN_WANT_ICU, P_TRUE), CE_TIN_OFF);
    EQ(ce_tin_choose(P_TRUE, CE_TIN_WANT_EXTI, P_TRUE), CE_TIN_EXTI);
    EQ(ce_tin_choose(P_TRUE, CE_TIN_WANT_ICU, P_TRUE), CE_TIN_ICU);
    EQ(ce_tin_choose(P_TRUE, CE_TIN_WANT_ICU, P_FALSE), CE_TIN_EXTI);
}

/* ---- option bytes ---- */
static void t_opt(void)
{
    ce_opt_info i;
    char buf[48];
    int change;
    p_u32 r;

    /* the reset value of FLASH_OPTCR on an F405/F407: 0x0FFFAAED (RDP level 0, BOR off,
       nothing write protected) */
    ce_opt_decode(0x0FFFAAEDUL, 0UL, 0, &i);
    EQ(i.bor, CE_BOR_OFF);
    EQ(i.rdp, 0xAA);
    EQ(i.rdp_level, 0);
    CHECK(i.nwrp == 0xFFFUL);
    EQ(i.any_wrp, 0);
    EQ(i.wdg_sw, 1);
    EQ(i.nrst_stop, 1);
    EQ(i.nrst_stdby, 1);
    ce_opt_wrp_text(0x0FFFAAEDUL, buf);
    CHECK(strcmp(buf, "OPTCR: 0fffaaed WRP: fff") == 0);
    /* readout protection levels */
    ce_opt_decode(0x0FFFBB00UL, 0UL, 0, &i);
    EQ(i.rdp_level, 1);
    ce_opt_decode(0x0FFFCC00UL, 0UL, 0, &i);
    EQ(i.rdp_level, 2);
    /* sector 0 and sector 14 (OPTCR1) protected */
    ce_opt_decode(0x0FFEAAEDUL, 0x0FFFFFFFUL, 1, &i);
    EQ(i.any_wrp, 1);
    CHECK(i.nwrp == 0xFFEUL);
    ce_opt_decode(0x0FFFAAEDUL, 0x0FFBFFFFUL, 1, &i);
    EQ(i.any_wrp, 1);
    CHECK(i.nwrp1 == 0xFFBUL);
    ce_opt_decode(0x0FFFAAEDUL, 0UL, 0, &i);                    /* no OPTCR1: not protected */
    EQ(i.any_wrp, 0);

    /* BOR_Set(BOR_Level_1): the byte changes, RDP and the rest do not */
    EQ(ce_opt_bor_get(0x0FFFAAEDUL), CE_BOR_OFF);
    r = ce_opt_bor_set(0x0FFFAAEDUL, CE_BOR_LEVEL1, &change);
    EQ(change, 1);
    CHECK(r == 0x0FFFAAE8UL);
    EQ(ce_opt_bor_get(r), CE_BOR_LEVEL1);
    r = ce_opt_bor_set(r, CE_BOR_LEVEL1, &change);              /* already: nothing to program */
    EQ(change, 0);
    CHECK(r == 0x0FFFAAE8UL);
    r = ce_opt_bor_set(r, CE_BOR_LEVEL3, &change);
    EQ(change, 1);
    CHECK(r == 0x0FFFAAE0UL);
    /* OPTSTRT/OPTLOCK of the register read are not carried into the value to program */
    r = ce_opt_bor_set(0x0FFFAAEFUL, CE_BOR_LEVEL2, &change);
    CHECK(r == 0x0FFFAAE4UL);
    EQ(change, 1);
    r = ce_opt_bor_set(0x0FFFAAEDUL, 7u, &change);               /* only 2 bits */
    EQ(ce_opt_bor_get(r), 3);
    EQ(change, 0);
    t_mix_u32(r);

    /* removeWRP */
    r = ce_opt_wrp_clear(0x0F00AAEDUL, &change);
    EQ(change, 1);
    CHECK(r == 0x0FFFAAECUL);
    r = ce_opt_wrp_clear(0x0FFFAAEDUL, &change);
    EQ(change, 0);
    CHECK(r == 0x0FFFAAECUL);
    r = ce_opt_wrp1_clear(0x0F0FFFFFUL, &change);
    EQ(change, 1);
    CHECK(r == 0x0FFFFFFFUL);
    ce_opt_wrp_text(0x0F00AAEDUL, buf);
    CHECK(strcmp(buf, "OPTCR: 0f00aaed WRP: f00") == 0);
}

/* the output channels the platform feeds: rtcUnixEpochTime, internalVref, internalMcuTemperature */
static void t_och(void)
{
    static ce_cfg c;
    static ce_engine e;
    static unsigned char b[CE_OCH_SIZE];

    ce_cfg_defaults(&c);
    ce_engine_init(&e, &c);
    e.rtc_epoch = 1663622395UL;                 /* 2022-09-19 21:19:55 */
    e.mcu_vref_mv = 3287;
    e.mcu_temp = -12;
    ce_engine_och(&e, b);
    CHECK(((p_u32)b[1156] | ((p_u32)b[1157] << 8) | ((p_u32)b[1158] << 16) | ((p_u32)b[1159] << 24)) == 1663622395UL);
    EQ(b[500] | (b[501] << 8), 3287);
    EQ(b[502], 256 - 12);
    e.mcu_vref_mv = -2;
    ce_engine_och(&e, b);
    EQ(b[500] | (b[501] << 8), 0xFFFE);
}

void test_hwmisc(void)
{
    t_och();
    t_epoch();
    t_calendar();
    t_regs();
    t_rtc_dt();
    t_text();
    t_bkp();
    t_cmd();
    t_icu();
    t_opt();
}
