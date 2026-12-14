/* ce_rtc.h - real-time clock arithmetic (universal C): calendar date and time, Unix
 * epoch, the STM32/AT32 RTC's BCD registers, the date text of the console and of log
 * file names, the backup registers' layout, and a TunerStudio command pair that sets
 * the clock. The registers themselves are touched in the platform code
 * (src/plat/<mcu>/rtc.c). See ce_rtc.c for the rusEFI files. */
#ifndef CE_RTC_H
#define CE_RTC_H

#include "port.h"

/* efidatetime_t */
typedef struct ce_datetime {
    p_u32 year;                 /* 4 digits */
    p_u8  month;                /* 1..12 */
    p_u8  day;                  /* 1..31 */
    p_u8  hour, minute, second;
} ce_datetime;

#define CE_RTC_BASE_YEAR 1980u  /* ChibiOS RTC_BASE_YEAR: the year the RTC's 00 means */
#define CE_RTC_LAST_YEAR 2079u  /* the 2 BCD digits end here */

/* UTC date-time to Unix seconds (dateTimeToEpochTime), valid for 1970..2105; 0 before 1970 */
p_u32 ce_rtc_epoch(const ce_datetime *dt);
/* the other way (not in rusEFI); epochs past 2105-02-07 wrap in 32 bits and are not asked for */
void  ce_rtc_from_epoch(p_u32 epoch, ce_datetime *dt);
/* day of week of a date: 1 = Monday ... 7 = Sunday (the RTC's WDU) */
unsigned ce_rtc_weekday(const ce_datetime *dt);
unsigned ce_rtc_days_in_month(p_u32 year, unsigned month);
/* fields in range, day within its month, year within what the RTC stores (1980..2079) */
p_bool ce_rtc_valid(const ce_datetime *dt);

/* ---- the RTC registers (STM32 RTCv2 and the AT32 ERTC, 24 hour format) ---- */
/* TR = hours/minutes/seconds in BCD, DR = year (00..99 since 1980), weekday, month, day */
void   ce_rtc_encode(const ce_datetime *dt, p_u32 *tr, p_u32 *dr);
void   ce_rtc_decode(p_u32 tr, p_u32 dr, ce_datetime *dt);
/* the prescaler pair for an RTC clock of hz (async 1..128 and sync 1..32768 whose
   product is hz, async as large as possible: LSI 32000 gives 128 x 250). PRER holds
   async-1 in bits 16..22 and sync-1 in bits 0..14. Returns 0 and PRER, or -1 if hz cannot
   be divided to 1 Hz. */
int    ce_rtc_prer(p_u32 hz, p_u32 *prer);

/* ---- ChibiOS RTCDateTime conversions (rtc_helper.cpp) ---- */
typedef struct ce_rtc_dt {      /* RTCDateTime */
    p_u32 year;                 /* years since 1980 */
    p_u32 month, day;
    p_u32 dayofweek;
    p_u32 dstflag;
    p_u32 millisecond;          /* since midnight */
} ce_rtc_dt;
void ce_rtc_to_efi(const ce_rtc_dt *ts, ce_datetime *dt);      /* convertRtcDateTimeToEfi */
void ce_rtc_from_efi(const ce_datetime *dt, ce_rtc_dt *ts);    /* convertRtcDateTimeFromEfi */

/* ---- text ---- */
/* "YYMMDD_HHMMSS" and 0 of the clock holds a date in 2016..2030 (the range rusEFI treats
   as set), else dst[0] = 0 and P_FALSE (dateToStringShort); dst has room for 14 bytes */
p_bool ce_rtc_date_short(const ce_datetime *dt, char *dst);
/* "19 Sep 2022 21:19:55" (printRtcDateTime); dst has room for 21 bytes */
void   ce_rtc_date_print(const ce_datetime *dt, char *dst);
/* setDateTime: "YYYY-MM-DDTHH:MM:SS" (the console's date_set, local time); P_FALSE and dt
   untouched if it is not that or not a real date */
p_bool ce_rtc_parse_iso(const char *s, ce_datetime *dt);

/* ---- backup registers (backup_ram.h): four 32-bit registers, packed as rusEFI does ---- */
#define CE_BKP_STEPPER    0     /* BKP0R bits 0..15 */
#define CE_BKP_IGNCOUNT   1     /* BKP0R bits 16..23 */
#define CE_BKP_MCCSTATUS  2     /* BKP1R */
#define CE_BKP_ODOMETER   3     /* BKP2R */
#define CE_BKP_ODOVALID   4     /* BKP3R */
#define CE_BKP_NUM        5
#define CE_BKP_REGS       4     /* registers used */
p_u32 ce_bkp_load(const p_u32 *regs, int idx);              /* 0 for an unknown idx */
void  ce_bkp_save(p_u32 *regs, int idx, p_u32 value);       /* ignored for an unknown idx */

/* ---- setting the clock over TunerStudio's 'Z' command (sub idx, 16 bits each) ---- */
/* idx of CE_CMD_RTC_HI latches the upper half of the Unix time, idx of CE_CMD_RTC_LO the
   lower half and commits. The sub numbers are well clear of ce_engine.h's CE_CMD_* list. */
#define CE_CMD_RTC_HI 0x100
#define CE_CMD_RTC_LO 0x101
typedef struct ce_rtc_cmdst { p_u32 hi; p_u8 have_hi; } ce_rtc_cmdst;
void   ce_rtc_cmd_init(ce_rtc_cmdst *c);
/* 0: not an RTC command; 1: the upper half was latched; 2: committed, *dt is the new time;
   -1: refused (the lower half without an upper half, or a time outside 1980..2079) */
int    ce_rtc_cmd(ce_rtc_cmdst *c, unsigned sub, unsigned idx, ce_datetime *dt);

#endif
