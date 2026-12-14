/* ce_gps.c - NMEA parser and GPS line assembler (universal C).
 * Translated from rusEFI firmware/controllers/algo/nmea.cpp and nmea.h (after
 * wdalmut/libgps, (C) Andrey Belomutskiy, Kot_dnz) and firmware/hw_layer/sensors/
 * gps_uart.cpp at 4185dc5, (C) rusEFI contributors, GPL v3. Deviations: rusEFI's
 * `strchr(p, ',') + 1` dereferences NULL on a message with too few fields and its
 * checksum reads past the end of a message that ends in '*'; here such messages are
 * dropped. (The date/time record starts zeroed as in rusEFI, whose efidatetime_t has {}
 * member initialisers.) Bytes are read as unsigned char. atoff is rusEFI's own (efistringutil.cpp) and is
 * translated with its quirks (see ce_atoff); modff/roundf are done with ce_fmath conversions
 * and are exact for every float (see round_f). Deviation in gps_uart.cpp: it compares
 * GPSdata.time.second against an undeclared `dateTime`, so that code cannot compile in
 * rusEFI; here the comparison is against the RTC value read (on_message). */
#include "ce_gps.h"
#include <string.h>
#include "ce_fmath.h"

static size_t slen(const char *s)
{
    size_t n = 0;
    while (s[n])
        n++;
    return n;
}

static const char *find_char(const char *s, char c)
{
    for (; *s; s++)
        if (*s == c)
            return s;
    return 0;
}

static const char *find_last(const char *s, char c)
{
    const char *r = 0;
    for (; *s; s++)
        if (*s == c)
            r = s;
    return r;
}

static int has_str(const char *s, const char *t)
{
    size_t i, n = slen(t);
    for (; *s; s++) {
        for (i = 0; i < n; i++)
            if (s[i] != t[i])
                break;
        if (i == n)
            return 1;
    }
    return 0;
}

/* hex2int of rusEFI: decimal digits and lower case a-f only */
static long hex2int(const char *a, int len)
{
    int i;
    long val = 0;
    for (i = 0; i < len; i++) {
        /* bytes are read as unsigned char: plain char signedness is implementation-defined
         * and would make a byte >= 0x80 differ between host and target */
        int c = (int)(unsigned char)a[i];
        if (c <= 57)
            val += (long)(c - 48) * (1L << (4 * (len - 1 - i)));
        else
            val += (long)(c - 87) * (1L << (4 * (len - 1 - i)));
    }
    return val;
}

/* Deviation: rusEFI's roundf is exact for every float; here values of magnitude >= 2^23
 * (and infinity) are integers already and NaN stays NaN, so x is returned unchanged
 * outside (-2^23, 2^23); inside, ce_f2i_round (halves away from zero) is exact. The sign of a
 * zero is kept, as roundf and modff keep it. */
static float zero_sign(float r, float x)
{
    return (r > -0.5f && r < 0.5f) ? x * 0.0f : r;
}

static float round_f(float x)
{
    if (!(x > -8388608.0f && x < 8388608.0f))
        return x;
    return zero_sign((float)ce_f2i_round(x), x);
}

/* modff's integer part: x itself when |x| >= 2^23 (fraction 0; NaN propagates) */
static float int_part(float x)
{
    if (!(x > -8388608.0f && x < 8388608.0f))
        return x;
    return zero_sign((float)ce_f2i(x), x);
}

/* deg * 100 as the int multiplication of rusEFI, which wraps modulo 2^32 on the targets
 * it is built for (signed overflow is undefined in C, so it is done unsigned here; atoff
 * can return values up to about 2.2e9, giving deg up to 2.2e7) */
static p_s32 mul100_wrap(p_s32 v)
{
    p_u32 u = (p_u32)v;
    if (v < 0)
        u = 0u - u;
    u *= 100u;
    if (v < 0)
        u = 0u - u;
    if (u >= 0x80000000u)
        return -(p_s32)((0u - u) - 1u) - 1;
    return (p_s32)u;
}

static float gps_deg_dec(float deg_point)
{
    float ddeg = int_part(deg_point);               /* modff's integer part */
    float sec = (deg_point - ddeg) * 60.0f;
    p_s32 deg = ce_f2i(ddeg / 100.0f);
    p_s32 min = ce_f2i(deg_point - (float)mul100_wrap(deg));
    float absdlat = round_f((float)deg * 1000000.0f);
    float absmlat = round_f((float)min * 1000000.0f);
    float absslat = round_f(sec * 1000000.0f);
    return round_f(absdlat + (absmlat / 60.0f) + (absslat / 3600.0f)) / 1000000.0f;
}

/* ddmm.mmmm to decimal degrees; S and W are negative */
static void convert_deg_to_dec(float *latitude, char ns, float *longitude, char we)
{
    float lat = (ns == 'N') ? *latitude : -1.0f * (*latitude);
    float lon = (we == 'E') ? *longitude : -1.0f * (*longitude);
    *latitude = gps_deg_dec(lat);
    *longitude = gps_deg_dec(lon);
}

/* the characters up to the next comma (or the end), at most CE_GPS_MAX_STRING */
static int str_till_comma(const char *a, char *d)
{
    int i = 0;
    int n = (int)slen(a);
    if (n > CE_GPS_MAX_STRING - 1)
        n = CE_GPS_MAX_STRING - 1;
    while (i < n && a[i] != ',') {
        d[i] = a[i];
        i++;
    }
    d[i] = '\0';
    return i;
}

static float nan_f(void)
{
    p_u32 u = 0x7FC00000u;
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

/* is_whitespace of efistringutil.h: space, \f, \n, \r, \t, \v */
static int is_ws(char c)
{
    return c == ' ' || c == '\f' || c == '\n' || c == '\r' || c == '\t' || c == '\v';
}

static int is_dig(char c)
{
    return c >= '0' && c <= '9';
}

#define ATOI_ERROR_CODE (-311223344L)

/* safe_atoi of rusEFI's efistringutil.h (default modes: trailing characters allowed),
 * translated literally: up to 5 leading white space characters, optional sign, leading
 * zeros skipped before the digit count (at most 10 digits after them), computed in
 * negatives so that INT32_MIN is valid. Returns the value, or ATOI_ERROR_CODE. */
static long safe_atoi_(const char *s)
{
    const char *str = s;
    int neg, digits = 0, preceding_zero = 0;
    long result = 0;
    const long min32 = -2147483647L - 1L;       /* INT32_MIN */
    const long max_div10 = min32 / 10L;         /* -214748364 */

    if (*str == '\0')
        return ATOI_ERROR_CODE;
    while (is_ws(*str)) {
        if ((str - s) < 5)
            str++;
        else
            return ATOI_ERROR_CODE;               /* too much leading white space */
    }
    neg = (*str == '-');
    if (*str == '+' || *str == '-') {
        str++;
        if (!is_dig(*str))
            return ATOI_ERROR_CODE;               /* no digit after the sign */
    }
    while (*str == '0') {           /* skip preceding zeros */
        str++;
        digits = 1;
        preceding_zero = 1;
    }
    while (*str != '\0') {
        int digit;
        if (!is_dig(*str)) {
            if (digits)
                break;
            return ATOI_ERROR_CODE;               /* ill-formed string */
        }
        if (digits >= 10 + (preceding_zero ? 1 : 0))
            return ATOI_ERROR_CODE;               /* too many digits for 32 bits */
        digit = *str - '0';
        if (result < max_div10)
            return ATOI_ERROR_CODE;               /* would overflow */
        result *= 10;
        if (result < min32 + digit + (neg ? 0 : 1))
            return ATOI_ERROR_CODE;
        result -= digit;            /* negatives, to support INT32_MIN */
        str++;
        digits++;
    }
    if (!digits && !preceding_zero)
        return ATOI_ERROR_CODE;
    return neg ? result : -result;
}

/* rusEFI's atoff (efistringutil.cpp): integer part + decimals / 10^n as float
 * operations. NaN only for strings over 99 characters or containing 'n' / 'N'. A string
 * safe_atoi rejects does NOT give NaN in rusEFI: atoff tests absI(result) ==
 * ATOI_ERROR_CODE, and ATOI_ERROR_CODE is negative (-311223344), so the test never fires
 * and the error code itself is used as the number (checked against rusEFI's own atoff).
 * Kept as is, like its loss of the sign of a number between -1 and 0 and the adding of
 * the decimals to a negative integer part. */
float ce_atoff(const char *param)
{
    char buf[100];                  /* DEFAULT_MAX_EXPECTED_STRING_LENGTH */
    size_t n = slen(param), i, dot = (size_t)-1;
    long ip, dp;
    float divider = 1.0f;

    if (n > sizeof(buf) - 1)
        return nan_f();
    for (i = 0; i < n; i++) {
        buf[i] = param[i];
        if (param[i] == 'n' || param[i] == 'N')
            return nan_f();
        if (param[i] == '.' && dot == (size_t)-1)
            dot = i;
    }
    buf[n] = '\0';
    if (dot == (size_t)-1)
        return (float)safe_atoi_(buf);
    buf[dot] = '\0';
    ip = safe_atoi_(buf);
    dp = safe_atoi_(buf + dot + 1);
    for (i = 0; i < slen(buf + dot + 1); i++)
        divider = divider * 10.0f;
    return (float)ip + (float)dp / divider;
}

/* newlib's atoi for the satellite and quality fields: strtol, so a number out of range is the limit */
static int atoi_(const char *s)
{
    int v = 0, neg = 0;
    while (*s == ' ' || *s == '\t')
        s++;
    if (*s == '-' || *s == '+') {
        neg = (*s == '-');
        s++;
    }
    for (; *s >= '0' && *s <= '9'; s++) {
        int d = *s - '0';

        if (v < (-2147483647 - 1) / 10 || v * 10 < (-2147483647 - 1) + d)
            return neg ? -2147483647 - 1 : 2147483647;
        v = v * 10 - d;                 /* in negatives: the lowest value has no positive */
    }
    if (neg)
        return v;
    return v < -2147483647 ? 2147483647 : -v;
}

/* the text after the next comma, or 0 */
static const char *next_field(const char *p)
{
    const char *c = find_char(p, ',');
    return c ? c + 1 : 0;
}

static int two(const char *a)
{
    return (a[0] - '0') * 10 + (a[1] - '0');      /* str2int(a, 2) */
}

static void parse_gpgga(const char *p, ce_gps_loc *loc)
{
    char d[CE_GPS_MAX_STRING];

    p = next_field(p);              /* skip the type; time is read from GxRMC */
    if (p) p = next_field(p);       /* skip time */
    if (!p)
        return;
    str_till_comma(p, d);
    if (slen(p) == 0)
        return;                     /* nothing left, empty data */
    loc->latitude = ce_atoff(d);
    p = next_field(p);
    if (!p) return;
    if (p[0] == 'N') loc->lat = 'N';
    else if (p[0] == 'S') loc->lat = 'S';
    else if (p[0] == ',') loc->lat = '\0';
    p = next_field(p);
    if (!p) return;
    str_till_comma(p, d);
    loc->longitude = ce_atoff(d);
    p = next_field(p);
    if (!p) return;
    if (p[0] == 'W') loc->lon = 'W';
    else if (p[0] == 'E') loc->lon = 'E';
    else if (p[0] == ',') loc->lon = '\0';
    p = next_field(p);
    if (!p) return;
    str_till_comma(p, d);
    loc->quality = atoi_(d);
    p = next_field(p);
    if (!p) return;
    str_till_comma(p, d);
    loc->satellites = atoi_(d);
    p = next_field(p);              /* HDOP */
    if (p) p = next_field(p);       /* altitude */
    if (!p)
        return;
    str_till_comma(p, d);
    loc->altitude = ce_atoff(d);
}

static void parse_gprmc(const char *p, ce_gps_loc *loc)
{
    char d[CE_GPS_MAX_STRING];
    ce_gps_time dt;

    dt.year = dt.month = dt.day = dt.hour = dt.minute = dt.second = 0;
    p = next_field(p);              /* time */
    if (!p) return;
    str_till_comma(p, d);
    if (slen(d) > 5) {
        dt.hour = two(d);
        dt.minute = two(d + 2);
        dt.second = two(d + 4);
    }
    p = next_field(p);              /* status */
    if (!p) return;
    str_till_comma(p, d);
    if (d[0] == 'V') {              /* invalid */
        loc->quality = 0;
        return;
    }
    loc->quality = 4;               /* the last received field is VALID */
    p = next_field(p);              /* latitude */
    if (!p) return;
    str_till_comma(p, d);
    loc->latitude = ce_atoff(d);
    p = next_field(p);
    if (!p) return;
    if (p[0] == 'N') loc->lat = 'N';
    else if (p[0] == 'S') loc->lat = 'S';
    else if (p[0] == ',') loc->lat = '\0';
    p = next_field(p);              /* longitude */
    if (!p) return;
    str_till_comma(p, d);
    loc->longitude = ce_atoff(d);
    p = next_field(p);
    if (!p) return;
    if (p[0] == 'W') loc->lon = 'W';
    else if (p[0] == 'E') loc->lon = 'E';
    else if (p[0] == ',') loc->lon = '\0';
    p = next_field(p);              /* speed over ground */
    if (!p) return;
    str_till_comma(p, d);
    loc->speed = ce_atoff(d);
    p = next_field(p);              /* course */
    if (!p) return;
    str_till_comma(p, d);
    loc->course = ce_atoff(d);
    p = next_field(p);              /* date */
    if (!p) return;
    str_till_comma(p, d);
    if (slen(d) > 5) {
        dt.day = two(d);
        dt.month = two(d + 2);
        dt.year = 100 + two(d + 4); /* we receive -2000, the standard waits -1900 */
    }
    if (dt.year > 0)
        loc->time = dt;
}

int ce_nmea_valid_checksum(const char *message)
{
    int sum = 0;
    long checksum;
    const char *star = find_last(message, '*');
    if (!star || star[1] == '\0' || star[2] == '\0')
        return CE_NMEA_CHECKSUM_ERR;
    checksum = hex2int(star + 1, 2);
    for (message++; *message && *message != '*'; message++)
        sum ^= (int)(unsigned char)*message;     /* unsigned view, see hex2int */
    if (sum != checksum)
        return CE_NMEA_CHECKSUM_ERR;
    return 0;
}

int ce_nmea_message_type(const char *message)
{
    int cs = ce_nmea_valid_checksum(message);
    if (cs != 0)
        return cs;
    if (has_str(message, "$GPGGA"))
        return CE_NMEA_GPGGA;
    if (has_str(message, "$GPRMC"))
        return CE_NMEA_GPRMC;
    return CE_NMEA_UNKNOWN;
}

void ce_gps_location(ce_gps_loc *coord, const char *buffer)
{
    coord->type = ce_nmea_message_type(buffer);
    switch (coord->type) {
    case CE_NMEA_GPGGA:
        parse_gpgga(buffer, coord);
        convert_deg_to_dec(&coord->latitude, coord->lat, &coord->longitude, coord->lon);
        break;
    case CE_NMEA_GPRMC:
        parse_gprmc(buffer, coord);
        break;
    default:
        break;      /* unknown message type */
    }
}

void ce_gps_init(ce_gps *g, const ce_gps_hooks *hooks)
{
    unsigned char *p = (unsigned char *)g;
    size_t i;
    for (i = 0; i < sizeof(*g); i++)
        p[i] = 0;
    if (hooks)
        g->hooks = *hooks;
}

static void on_message(ce_gps *g)
{
    ce_gps_location(&g->loc, g->line);
    if (g->loc.quality == 4 && g->loc.time.year > 0) {
        ce_gps_time now;
        now.year = now.month = now.day = now.hour = now.minute = now.second = 0;
        if (g->hooks.get_rtc)
            g->hooks.get_rtc(g->hooks.ctx, &now);
        /* quality 4 (a valid GxRMC), a year, and a second that differs */
        if (g->loc.time.second != now.second && g->hooks.set_rtc)
            g->hooks.set_rtc(g->hooks.ctx, &g->loc.time);
    }
    g->messages++;
}

int ce_gps_feed(ce_gps *g, char c)
{
    int i;
    if (c == 10 || g->count == CE_GPS_MAX_STRING) {     /* LF, or the limit */
        if (g->count >= 1)
            g->line[--g->count] = '\0';                 /* delete the CR */
        on_message(g);
        for (i = 0; i <= CE_GPS_MAX_STRING; i++)
            g->line[i] = '\0';
        g->count = 0;
        return 1;
    }
    g->line[g->count++] = c;
    return 0;
}

float ce_gps_speed(const ce_gps *g)
{
    return g->loc.speed;
}
