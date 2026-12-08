/* ce_gps.c - NMEA parser and GPS line assembler (universal C).
 * Translated from rusEFI firmware/controllers/algo/nmea.cpp and nmea.h (after
 * wdalmut/libgps, (C) Andrey Belomutskiy, Kot_dnz) and firmware/hw_layer/sensors/
 * gps_uart.cpp at 4185dc5, (C) rusEFI contributors, GPL v3. Deviations: rusEFI's
 * `strchr(p, ',') + 1` dereferences NULL on a message with too few fields and its
 * checksum reads past the end of a message that ends in '*'; here such messages are
 * dropped. The date/time record starts zeroed (rusEFI leaves it uninitialised when the
 * time or date field is short). atoff is rusEFI's own (efistringutil.cpp) and is
 * translated with its quirks (see atoff_); modff/roundf are done with ce_fmath conversions. */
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
        if (a[i] <= 57)
            val += (long)(a[i] - 48) * (1L << (4 * (len - 1 - i)));
        else
            val += (long)(a[i] - 87) * (1L << (4 * (len - 1 - i)));
    }
    return val;
}

static float round_f(float x)
{
    return (float)ce_f2i_round(x);
}

static float gps_deg_dec(float deg_point)
{
    float ddeg = (float)ce_f2i(deg_point);          /* modff's integer part */
    float sec = (deg_point - ddeg) * 60.0f;
    int deg = (int)ce_f2i(ddeg / 100.0f);
    int min = (int)ce_f2i(deg_point - (float)(deg * 100));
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

/* safe_atoi of rusEFI's efistringutil.h: 1 and the value, or 0 for an invalid string
 * (empty, no digit, a sign without digit, more than 10 digits, out of range) */
static int safe_atoi_(const char *s, long *out)
{
    int neg = 0, digits = 0, ws = 0;
    long v = 0;
    if (*s == '\0')
        return 0;
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') {
        if (ws >= 5)
            return 0;               /* too much leading white space */
        ws++;
        s++;
    }
    if (*s == '+' || *s == '-') {
        neg = (*s == '-');
        s++;
        if (!(*s >= '0' && *s <= '9'))
            return 0;
    }
    if (!(*s >= '0' && *s <= '9'))
        return 0;
    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (*s - '0');
        digits++;
        if (digits > 10 || v > 2147483647L)
            return 0;               /* too many digits, or overflow */
        s++;
    }
    *out = neg ? -v : v;
    return 1;
}

/* rusEFI's atoff (efistringutil.cpp): integer part + decimals / 10^n as float
 * operations, NaN for anything it cannot read. It loses the sign of a number between
 * -1 and 0 and adds the decimals to a negative integer part: kept as is. */
static float atoff_(const char *param)
{
    char buf[CE_GPS_MAX_STRING];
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
    if (dot == (size_t)-1) {
        if (!safe_atoi_(buf, &ip))
            return nan_f();
        return (float)ip;
    }
    buf[dot] = '\0';
    if (!safe_atoi_(buf, &ip) || !safe_atoi_(buf + dot + 1, &dp))
        return nan_f();
    for (i = 0; i < slen(buf + dot + 1); i++)
        divider = divider * 10.0f;
    return (float)ip + (float)dp / divider;
}

static int atoi_(const char *s)
{
    int v = 0, neg = 0;
    while (*s == ' ' || *s == '\t')
        s++;
    if (*s == '-' || *s == '+') {
        neg = (*s == '-');
        s++;
    }
    while (*s >= '0' && *s <= '9' && v < 100000000) {
        v = v * 10 + (*s - '0');
        s++;
    }
    return neg ? -v : v;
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
    loc->latitude = atoff_(d);
    p = next_field(p);
    if (!p) return;
    if (p[0] == 'N') loc->lat = 'N';
    else if (p[0] == 'S') loc->lat = 'S';
    else if (p[0] == ',') loc->lat = '\0';
    p = next_field(p);
    if (!p) return;
    str_till_comma(p, d);
    loc->longitude = atoff_(d);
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
    loc->altitude = atoff_(d);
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
    loc->latitude = atoff_(d);
    p = next_field(p);
    if (!p) return;
    if (p[0] == 'N') loc->lat = 'N';
    else if (p[0] == 'S') loc->lat = 'S';
    else if (p[0] == ',') loc->lat = '\0';
    p = next_field(p);              /* longitude */
    if (!p) return;
    str_till_comma(p, d);
    loc->longitude = atoff_(d);
    p = next_field(p);
    if (!p) return;
    if (p[0] == 'W') loc->lon = 'W';
    else if (p[0] == 'E') loc->lon = 'E';
    else if (p[0] == ',') loc->lon = '\0';
    p = next_field(p);              /* speed over ground */
    if (!p) return;
    str_till_comma(p, d);
    loc->speed = atoff_(d);
    p = next_field(p);              /* course */
    if (!p) return;
    str_till_comma(p, d);
    loc->course = atoff_(d);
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
        sum ^= *message;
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
