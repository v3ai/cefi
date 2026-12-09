/* ce_str.c - string helpers of the text console (universal C).
 * Translated from rusEFI firmware/libfirmware/util/include/rusefi/efistringutil.h and
 * firmware/libfirmware/util/src/efistringutil.cpp at 4185dc5, (C) rusEFI contributors,
 * GPL v3. Changes: C89 (no templates/constexpr), no ctype (locale), the atoi result
 * through an out parameter plus the error code, atoff returns a flag instead of NaN, and
 * atoff keeps the sign of "-1.5" (rusEFI computes integerPart + decimal / divider, which
 * gives -0.5 and for "-0.5" gives +0.5). ce_snprintf and ce_fmt_fixed are new. */
#include "ce_str.h"
#include "ce_fmath.h"

#define ATOI_MAX_WS 5
#define ATOI_MAX_DIGITS 10

size_t ce_strnlen(const char *s, size_t max)
{
    size_t i = 0;
    if (s == NULL)
        return 0;
    while (i < max && s[i] != '\0')
        i++;
    return i;
}

int ce_index_of(const char *s, char ch, size_t max)
{
    size_t i;
    if (s == NULL)
        return -1;
    for (i = 0; i < max; i++) {
        if (s[i] == '\0')
            return -1;
        if (s[i] == ch)
            return (int)i;
    }
    return -1;
}

char ce_tolower(char c)
{
    return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

p_bool ce_str_equal(const char *a, const char *b)
{
    size_t la = ce_strnlen(a, CE_STR_MAXLEN), lb = ce_strnlen(b, CE_STR_MAXLEN), i;
    if (la != lb)
        return P_FALSE;
    for (i = 0; i < la; i++)
        if (a[i] != b[i])
            return P_FALSE;
    return P_TRUE;
}

p_bool ce_str_equal_ci(const char *a, const char *b)
{
    size_t la = ce_strnlen(a, CE_STR_MAXLEN), lb = ce_strnlen(b, CE_STR_MAXLEN), i;
    if (la != lb)
        return P_FALSE;
    for (i = 0; i < la; i++)
        if (ce_tolower(a[i]) != ce_tolower(b[i]))
            return P_FALSE;
    return P_TRUE;
}

static p_bool is_ws(char c)
{
    return (c == ' ' || c == '\f' || c == '\n' || c == '\r' || c == '\t' || c == '\v')
        ? P_TRUE : P_FALSE;
}

static p_bool is_digit(char c)
{
    return (c >= '0' && c <= '9') ? P_TRUE : P_FALSE;
}

long ce_atoi_mode(const char *string, p_s32 *out, int trailing)
{
    const char *str = string;
    p_bool negative, preceding_zero = P_FALSE;
    int digits = 0;
    p_s32 result = 0;               /* accumulated negative, so INT32_MIN fits */
    const p_s32 min32 = -2147483647L - 1L;
    const p_s32 max_div10 = -214748364L;     /* INT32_MIN / 10, exact */

    *out = 0;
    if (string == NULL || string[0] == '\0')
        return CE_ATOI_BAD_STRING;
    while (is_ws(*str)) {
        if ((str - string) < ATOI_MAX_WS)
            ++str;
        else
            return CE_ATOI_TOO_MUCH_WS;
    }
    negative = (*str == '-') ? P_TRUE : P_FALSE;
    if (*str == '+' || *str == '-') {
        ++str;
        if (!is_digit(*str))
            return CE_ATOI_NO_DIGIT_AFTER_SIGN;
    }
    while (*str == '0') {
        ++str;
        digits = 1;
        preceding_zero = P_TRUE;
    }
    while (*str != '\0') {
        p_s32 digit;
        if (!is_digit(*str)) {
            if (digits)
                break;
            return CE_ATOI_NO_DIGITS;
        }
        if (digits >= (ATOI_MAX_DIGITS + (preceding_zero ? 1 : 0)))
            return CE_ATOI_TOO_MUCH_DIGITS;
        digit = (p_s32)(*str - '0');
        if (result < max_div10)
            return CE_ATOI_OVERFLOW_RANK;
        result *= 10;
        if (result < min32 + digit + (negative ? 0 : 1))
            return CE_ATOI_OVERFLOW_DIGIT;
        result -= digit;
        ++str;
        ++digits;
    }
    if (!digits && !preceding_zero)
        return CE_ATOI_NO_DATA;
    if (trailing == CE_ATOI_ALLOW_WS) {
        while (*str != '\0' && is_ws(*str))
            ++str;
        if (*str != '\0')
            return CE_ATOI_TRAILING_NON_WS;
    } else if (trailing == CE_ATOI_ALLOW_NULL) {
        if (*str != '\0')
            return CE_ATOI_TRAILING;
    }
    *out = negative ? result : -result;
    return CE_ATOI_OK;
}

long ce_atoi(const char *s, p_s32 *out)
{
    return ce_atoi_mode(s, out, CE_ATOI_ALLOW_ALL);
}

p_bool ce_atof(const char *param, float *out, p_bool *is_nan)
{
    char copy[CE_STR_MAXLEN];
    char *string = copy;
    size_t totallen = ce_strnlen(param, CE_STR_MAXLEN + 1);
    int dot, i, decimal_len;
    p_s32 ip, dec;
    p_bool neg;
    float divider, v;

    *out = 0.0f;
    if (is_nan)
        *is_nan = P_FALSE;
    if (totallen > sizeof(copy) - 1)
        return P_FALSE;
    for (i = 0; i <= (int)totallen; i++)
        copy[i] = param[i];
    if (ce_index_of(string, 'n', CE_STR_MAXLEN) != -1 ||
        ce_index_of(string, 'N', CE_STR_MAXLEN) != -1) {
        if (is_nan)
            *is_nan = P_TRUE;
        return P_FALSE;
    }
    dot = ce_index_of(string, '.', CE_STR_MAXLEN);
    if (dot == -1) {
        if (ce_atoi(string, &ip) != CE_ATOI_OK)
            return P_FALSE;
        *out = (float)ip;
        return P_TRUE;
    }
    string[dot] = '\0';
    if (ce_atoi(string, &ip) != CE_ATOI_OK)
        return P_FALSE;
    neg = ce_index_of(string, '-', CE_STR_MAXLEN) != -1 ? P_TRUE : P_FALSE;
    string += dot + 1;
    decimal_len = (int)ce_strnlen(string, CE_STR_MAXLEN);
    if (ce_atoi(string, &dec) != CE_ATOI_OK)
        return P_FALSE;
    divider = 1.0f;
    for (i = 0; i < decimal_len; i++)
        divider = divider * 10.0f;
    v = (float)dec / divider;
    *out = neg ? (float)ip - v : (float)ip + v;
    return P_TRUE;
}

/* ---- snprintf ---- */
typedef struct {
    char *buf;
    size_t size, n;
} sink;

static void put(sink *s, char c)
{
    if (s->size > 0 && s->n < s->size - 1)
        s->buf[s->n] = c;
    s->n++;
}

static void put_num(sink *s, p_u32 mag, unsigned base, p_bool upper, p_bool neg, int width,
                    p_bool left, p_bool zero)
{
    char tmp[12];
    int nd = 0, len, pad;
    const char *digs = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    do {
        tmp[nd++] = digs[mag % base];
        mag /= base;
    } while (mag != 0 && nd < 11);
    len = nd + (neg ? 1 : 0);
    pad = width > len ? width - len : 0;
    if (!left && !zero)
        while (pad-- > 0)
            put(s, ' ');
    if (neg)
        put(s, '-');
    if (!left && zero)
        while (pad-- > 0)
            put(s, '0');
    while (nd > 0)
        put(s, tmp[--nd]);
    if (left)
        while (pad-- > 0)
            put(s, ' ');
}

int ce_vsnprintf(char *buf, size_t size, const char *fmt, va_list ap)
{
    sink s;
    s.buf = buf;
    s.size = size;
    s.n = 0;
    while (*fmt) {
        p_bool left = P_FALSE, zero = P_FALSE, lng = P_FALSE;
        int width = 0;
        if (*fmt != '%') {
            put(&s, *fmt++);
            continue;
        }
        fmt++;
        for (;; fmt++) {
            if (*fmt == '-')
                left = P_TRUE;
            else if (*fmt == '0')
                zero = P_TRUE;
            else
                break;
        }
        while (*fmt >= '0' && *fmt <= '9') {
            if (width < 1000)
                width = width * 10 + (*fmt - '0');
            fmt++;
        }
        if (*fmt == 'l') {
            lng = P_TRUE;
            fmt++;
        }
        switch (*fmt) {
        case 'd':
        case 'i': {
            long v = lng ? va_arg(ap, long) : (long)va_arg(ap, int);
            p_u32 mag = v < 0 ? (p_u32)(-(v + 1)) + 1u : (p_u32)v;
            put_num(&s, mag, 10u, P_FALSE, v < 0 ? P_TRUE : P_FALSE, width, left, zero);
            break;
        }
        case 'u':
        case 'x':
        case 'X': {
            unsigned long v = lng ? va_arg(ap, unsigned long)
                                  : (unsigned long)va_arg(ap, unsigned int);
            put_num(&s, (p_u32)(v & 0xFFFFFFFFul), *fmt == 'u' ? 10u : 16u, *fmt == 'X',
                    P_FALSE, width, left, zero);
            break;
        }
        case 'c':
            put(&s, (char)va_arg(ap, int));
            break;
        case 's': {
            const char *t = va_arg(ap, const char *);
            size_t len, i;
            int pad;
            if (t == NULL)
                t = "(null)";
            len = ce_strnlen(t, 100000u);
            pad = (size_t)width > len ? width - (int)len : 0;
            if (!left)
                while (pad-- > 0)
                    put(&s, ' ');
            for (i = 0; i < len; i++)
                put(&s, t[i]);
            if (left)
                while (pad-- > 0)
                    put(&s, ' ');
            break;
        }
        case '%':
            put(&s, '%');
            break;
        case '\0':
            fmt--;                  /* lone '%' at the end */
            break;
        default:
            put(&s, '%');
            put(&s, *fmt);
            break;
        }
        fmt++;
    }
    if (size > 0)
        buf[s.n < size ? s.n : size - 1] = '\0';
    return (int)s.n;
}

int ce_snprintf(char *buf, size_t size, const char *fmt, ...)
{
    va_list ap;
    int n;
    va_start(ap, fmt);
    n = ce_vsnprintf(buf, size, fmt, ap);
    va_end(ap);
    return n;
}

int ce_fmt_fixed(char *buf, size_t size, float v, int dec)
{
    static const long pow10[7] = { 1L, 10L, 100L, 1000L, 10000L, 100000L, 1000000L };
    long scale, scaled, ip, fp;
    p_bool neg;
    if (dec < 0)
        dec = 0;
    if (dec > 6)
        dec = 6;
    scale = pow10[dec];
    if (ce_fisnan(v))
        return ce_snprintf(buf, size, "nan");
    if (v > 2000000.0f || v < -2000000.0f)
        return ce_snprintf(buf, size, v < 0.0f ? "-big" : "big");
    neg = v < 0.0f ? P_TRUE : P_FALSE;
    /* the integer part and the fraction are formed separately: scaling the whole value by
       10^dec would saturate ce_f2i_round at 2^31 (3000.0 with 6 decimals) */
    {
        float a = neg ? -v : v;
        ip = (long)ce_f2i(a);                    /* |v| <= 2e6, truncated */
        fp = (long)ce_f2i_round((a - (float)ip) * (float)scale);
        if (fp >= scale) {
            ip++;
            fp -= scale;
        }
        scaled = ip * scale + fp;                /* zero test below */
    }
    {
        char tmp[32];
        int k, p = 0;
        long m = fp;
        if (neg && scaled != 0)
            tmp[p++] = '-';
        p += ce_snprintf(tmp + p, sizeof(tmp) - (size_t)p, "%ld", ip);
        if (dec > 0) {
            tmp[p++] = '.';
            for (k = dec - 1; k >= 0; k--) {
                tmp[p + k] = (char)('0' + (int)(m % 10L));
                m /= 10L;
            }
            p += dec;
        }
        tmp[p] = '\0';
        return ce_snprintf(buf, size, "%s", tmp);
    }
}
