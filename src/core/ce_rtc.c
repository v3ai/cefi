/* ce_rtc.c - real-time clock arithmetic (universal C).
 * Translated from rusEFI firmware/hw_layer/rtc_helper.cpp/.h (date and time
 * conversions, dateToStringShort, printRtcDateTime), firmware/util/efitime.cpp
 * (dateTimeToEpochTime: Howard Hinnant's days_from_civil), firmware/controllers/
 * settings.cpp (setDateTime, the console's date_set) and firmware/hw_layer/ports/stm32/
 * backup_ram.cpp (the packing of the backup registers), at 4185dc5, (C) rusEFI
 * contributors, GPL v3.
 * Changes: signed 32-bit civil-date arithmetic is done unsigned (years before 1970 give
 * epoch 0 instead of a wrapped value); setDateTime checks the digits and the length of
 * the month (rusEFI atoi()s whatever is at the offsets and accepts 31 February); the
 * weekday the RTC stores is the real one (rusEFI writes ChibiOS's "Caturday", 0, which
 * the register does not define); the register BCD coding, the prescaler search and the
 * TunerStudio command pair are new: rusEFI has the ChibiOS RTC driver for the first two
 * and sets the clock from its text console only. */
#include "ce_rtc.h"

static p_u32 days_from_civil(p_u32 y, unsigned m, unsigned d)
{
    p_u32 era, yoe, doy, doe, mp;

    if (m < 1u)
        m = 1u;
    if (m > 12u)
        m = 12u;
    if (d < 1u)
        d = 1u;
    if (m <= 2u)
        y -= 1u;
    era = y / 400u;
    yoe = y - era * 400u;                               /* [0, 399] */
    mp = m > 2u ? m - 3u : m + 9u;
    doy = (153u * mp + 2u) / 5u + d - 1u;               /* [0, 365] */
    doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;     /* [0, 146096] */
    return era * 146097u + doe - 719468u;
}

p_u32 ce_rtc_epoch(const ce_datetime *dt)
{
    p_u32 days;

    if (dt->year < 1970u)
        return 0u;
    days = days_from_civil(dt->year, dt->month, dt->day);
    return days * 86400u + (p_u32)dt->hour * 3600u + (p_u32)dt->minute * 60u + (p_u32)dt->second;
}

void ce_rtc_from_epoch(p_u32 epoch, ce_datetime *dt)
{
    p_u32 z = epoch / 86400u + 719468u;
    p_u32 secs = epoch % 86400u;
    p_u32 era = z / 146097u;
    p_u32 doe = z - era * 146097u;
    p_u32 yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    p_u32 y = yoe + era * 400u;
    p_u32 doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    p_u32 mp = (5u * doy + 2u) / 153u;
    p_u32 d = doy - (153u * mp + 2u) / 5u + 1u;
    p_u32 m = mp < 10u ? mp + 3u : mp - 9u;

    if (m <= 2u)
        y += 1u;
    dt->year = y;
    dt->month = (p_u8)m;
    dt->day = (p_u8)d;
    dt->hour = (p_u8)(secs / 3600u);
    dt->minute = (p_u8)((secs % 3600u) / 60u);
    dt->second = (p_u8)(secs % 60u);
}

unsigned ce_rtc_weekday(const ce_datetime *dt)
{
    p_u32 days = days_from_civil(dt->year < 1970u ? 1970u : dt->year, dt->month, dt->day);

    return (unsigned)((days + 3u) % 7u) + 1u;            /* 1970-01-01 was a Thursday (4) */
}

unsigned ce_rtc_days_in_month(p_u32 year, unsigned month)
{
    static const unsigned char dim[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    p_bool leap = ((year % 4u == 0u && year % 100u != 0u) || year % 400u == 0u) ? P_TRUE : P_FALSE;

    if (month < 1u || month > 12u)
        return 0u;
    return (unsigned)dim[month - 1u] + ((month == 2u && leap) ? 1u : 0u);
}

p_bool ce_rtc_valid(const ce_datetime *dt)
{
    if (dt->year < CE_RTC_BASE_YEAR || dt->year > CE_RTC_LAST_YEAR)
        return P_FALSE;
    if (dt->month < 1u || dt->month > 12u)
        return P_FALSE;
    if (dt->day < 1u || dt->day > ce_rtc_days_in_month(dt->year, dt->month))
        return P_FALSE;
    return (dt->hour <= 23u && dt->minute <= 59u && dt->second <= 59u) ? P_TRUE : P_FALSE;
}

/* ---- registers ---- */
static p_u32 bcd(unsigned v)
{
    return ((p_u32)(v / 10u) << 4) | (p_u32)(v % 10u);
}

void ce_rtc_encode(const ce_datetime *dt, p_u32 *tr, p_u32 *dr)
{
    p_u32 yy = dt->year < CE_RTC_BASE_YEAR ? 0u : dt->year - CE_RTC_BASE_YEAR;

    if (yy > 99u)
        yy = 99u;
    *tr = (bcd(dt->hour) << 16) | (bcd(dt->minute) << 8) | bcd(dt->second);
    *dr = (bcd((unsigned)yy) << 16) | ((p_u32)ce_rtc_weekday(dt) << 13) |
          (bcd(dt->month) << 8) | bcd(dt->day);
}

static unsigned unbcd(p_u32 v)
{
    return (unsigned)(((v >> 4) & 0xFu) * 10u + (v & 0xFu));
}

void ce_rtc_decode(p_u32 tr, p_u32 dr, ce_datetime *dt)
{
    dt->hour = (p_u8)(((tr >> 20) & 3u) * 10u + ((tr >> 16) & 0xFu));
    dt->minute = (p_u8)(((tr >> 12) & 7u) * 10u + ((tr >> 8) & 0xFu));
    dt->second = (p_u8)(((tr >> 4) & 7u) * 10u + (tr & 0xFu));
    dt->year = CE_RTC_BASE_YEAR + (p_u32)unbcd(dr >> 16);
    dt->month = (p_u8)(((dr >> 12) & 1u) * 10u + ((dr >> 8) & 0xFu));
    dt->day = (p_u8)(((dr >> 4) & 3u) * 10u + (dr & 0xFu));
}

int ce_rtc_prer(p_u32 hz, p_u32 *prer)
{
    p_u32 a;

    for (a = 128u; a >= 1u; a--) {
        if (hz % a == 0u && hz / a >= 1u && hz / a <= 32768u) {
            *prer = ((a - 1u) << 16) | (hz / a - 1u);
            return 0;
        }
    }
    return -1;
}

/* ---- ChibiOS RTCDateTime ---- */
void ce_rtc_to_efi(const ce_rtc_dt *ts, ce_datetime *dt)
{
    p_u32 second = ts->millisecond / 1000u;
    p_u32 minute = second / 60u;
    p_u32 hour;

    second -= minute * 60u;
    hour = minute / 60u;
    minute -= hour * 60u;
    dt->year = ts->year + CE_RTC_BASE_YEAR;
    dt->month = (p_u8)ts->month;
    dt->day = (p_u8)ts->day;
    dt->hour = (p_u8)hour;
    dt->minute = (p_u8)minute;
    dt->second = (p_u8)second;
}

void ce_rtc_from_efi(const ce_datetime *dt, ce_rtc_dt *ts)
{
    ts->year = dt->year < CE_RTC_BASE_YEAR ? 0u : dt->year - CE_RTC_BASE_YEAR;
    ts->month = dt->month;
    ts->day = dt->day;
    ts->millisecond = (((p_u32)dt->hour * 60u + dt->minute) * 60u + dt->second) * 1000u;
    ts->dayofweek = 0u;                 /* RTC_DAY_CATURDAY: "unknown" */
    ts->dstflag = 0u;
}

/* ---- text ---- */
static void put2(char *d, unsigned v)
{
    d[0] = (char)('0' + (v / 10u) % 10u);
    d[1] = (char)('0' + v % 10u);
}

p_bool ce_rtc_date_short(const ce_datetime *dt, char *dst)
{
    if (dt->year < 2016u || dt->year > 2030u) {
        dst[0] = 0;
        return P_FALSE;
    }
    put2(dst + 0, (unsigned)(dt->year % 100u));
    put2(dst + 2, dt->month);
    put2(dst + 4, dt->day);
    dst[6] = '_';
    put2(dst + 7, dt->hour);
    put2(dst + 9, dt->minute);
    put2(dst + 11, dt->second);
    dst[13] = 0;
    return P_TRUE;
}

void ce_rtc_date_print(const ce_datetime *dt, char *dst)
{
    static const char mon[12][4] = { "Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                     "Jul", "Aug", "Sep", "Oct", "Nov", "Dec" };
    unsigned m = (dt->month >= 1u && dt->month <= 12u) ? (unsigned)dt->month - 1u : 0u;
    p_u32 y = dt->year % 10000u;

    put2(dst, dt->day);
    dst[2] = ' ';
    dst[3] = mon[m][0];
    dst[4] = mon[m][1];
    dst[5] = mon[m][2];
    dst[6] = ' ';
    put2(dst + 7, (unsigned)(y / 100u));
    put2(dst + 9, (unsigned)(y % 100u));
    dst[11] = ' ';
    put2(dst + 12, dt->hour);
    dst[14] = ':';
    put2(dst + 15, dt->minute);
    dst[17] = ':';
    put2(dst + 18, dt->second);
    dst[20] = 0;
}

static p_bool digits(const char *s, unsigned n, p_u32 *v)
{
    unsigned i;
    p_u32 r = 0u;

    for (i = 0; i < n; i++) {
        if (s[i] < '0' || s[i] > '9')
            return P_FALSE;
        r = r * 10u + (p_u32)(s[i] - '0');
    }
    *v = r;
    return P_TRUE;
}

p_bool ce_rtc_parse_iso(const char *s, ce_datetime *dt)
{
    p_u32 y, mo, d, h, mi, se;
    ce_datetime t;
    unsigned n = 0;

    while (n < 19u && s[n] != 0)
        n++;
    if (n < 19u || s[10] != 'T')
        return P_FALSE;
    if (!digits(s, 4, &y) || !digits(s + 5, 2, &mo) || !digits(s + 8, 2, &d) ||
        !digits(s + 11, 2, &h) || !digits(s + 14, 2, &mi) || !digits(s + 17, 2, &se))
        return P_FALSE;
    t.year = y;
    t.month = (p_u8)mo;
    t.day = (p_u8)d;
    t.hour = (p_u8)h;
    t.minute = (p_u8)mi;
    t.second = (p_u8)se;
    if (mo < 1u || mo > 12u || d < 1u || d > ce_rtc_days_in_month(y, (unsigned)mo) ||
        h > 23u || mi > 59u || se > 59u)
        return P_FALSE;
    *dt = t;
    return P_TRUE;
}

/* ---- backup registers ---- */
p_u32 ce_bkp_load(const p_u32 *regs, int idx)
{
    switch (idx) {
    case CE_BKP_STEPPER:
        return regs[0] & 0xFFFFu;
    case CE_BKP_IGNCOUNT:
        return (regs[0] >> 16) & 0xFFu;
    case CE_BKP_MCCSTATUS:
        return regs[1];
    case CE_BKP_ODOMETER:
        return regs[2];
    case CE_BKP_ODOVALID:
        return regs[3];
    default:
        return 0u;
    }
}

void ce_bkp_save(p_u32 *regs, int idx, p_u32 value)
{
    switch (idx) {
    case CE_BKP_STEPPER:
        regs[0] = (regs[0] & (p_u32)0xFFFF0000UL) | (value & 0xFFFFu);
        break;
    case CE_BKP_IGNCOUNT:
        regs[0] = (regs[0] & (p_u32)0xFF00FFFFUL) | ((value & 0xFFu) << 16);
        break;
    case CE_BKP_MCCSTATUS:
        regs[1] = value;
        break;
    case CE_BKP_ODOMETER:
        regs[2] = value;
        break;
    case CE_BKP_ODOVALID:
        regs[3] = value;
        break;
    default:
        break;
    }
}

/* ---- TunerStudio command pair ---- */
void ce_rtc_cmd_init(ce_rtc_cmdst *c)
{
    c->hi = 0u;
    c->have_hi = 0u;
}

int ce_rtc_cmd(ce_rtc_cmdst *c, unsigned sub, unsigned idx, ce_datetime *dt)
{
    ce_datetime t;
    p_u32 epoch;

    if (sub == CE_CMD_RTC_HI) {
        c->hi = (p_u32)(idx & 0xFFFFu);
        c->have_hi = 1u;
        return 1;
    }
    if (sub != CE_CMD_RTC_LO)
        return 0;
    if (!c->have_hi)
        return -1;
    c->have_hi = 0u;
    epoch = (c->hi << 16) | (p_u32)(idx & 0xFFFFu);
    ce_rtc_from_epoch(epoch, &t);
    if (!ce_rtc_valid(&t))
        return -1;
    *dt = t;
    return 2;
}
