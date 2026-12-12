/* ce_lua_fmt.c - bounded number and message formatting for the Lua runtime (universal C).
 * Replaces the C library's printf family in Lua (the interpreter's l_sprintf) and in the
 * runtime's messages. Not translated from rusEFI: rusEFI formats with snprintf (host) and
 * chsnprintf (target); the C89 library has only sprintf, which cannot be bounded, and on
 * the firmware newlib's float printf mallocs from an unbounded heap. These functions
 * never write more than the size given and need no heap, no libm and no C library I/O.
 *
 * ce_lua_fmt_num writes what printf("%.7f") (rusEFI's LUA_NUMBER_FMT) writes for a float,
 * exactly (round half to even on the exact binary value), using only float and integer
 * arithmetic (no double). inf and nan print as "inf", "-inf", "nan". */
#include <stdarg.h>
#include <stddef.h>
#include <string.h>

#include "port.h"
#include "ce_lua_fmt.h"

/* the buffer being filled: never writes at or past index cap, always ends with a NUL */
typedef struct {
    char *p;
    size_t n;     /* characters stored */
    size_t cap;   /* size - 1 */
} fbuf;

static void fb_init(fbuf *b, char *s, size_t sz)
{
    b->p = s;
    b->n = 0U;
    b->cap = (sz > 0U) ? sz - 1U : 0U;
}

static void fb_ch(fbuf *b, char c)
{
    if (b->n < b->cap) {
        b->p[b->n] = c;
        b->n++;
    }
}

static void fb_str(fbuf *b, const char *s, size_t len)
{
    size_t i;

    for (i = 0U; i < len; i++) {
        fb_ch(b, s[i]);
    }
}

static int fb_end(fbuf *b, size_t sz)
{
    if (sz > 0U) {
        b->p[b->n] = '\0';
    }
    return (int)b->n;
}

/* digits of an unsigned long (most significant first) into d, returns the count */
static size_t ul_digits(unsigned long v, unsigned long base, char *d)
{
    char t[40];
    size_t n = 0U, i;

    do {
        t[n] = "0123456789abcdef"[(int)(v % base)];
        n++;
        v /= base;
    } while (v != 0UL);
    for (i = 0U; i < n; i++) {
        d[i] = t[n - 1U - i];
    }
    return n;
}

int ce_lua_fmt_int(char *s, size_t sz, long v)
{
    fbuf b;
    char d[40];
    size_t n;
    unsigned long u;

    fb_init(&b, s, sz);
    if (v < 0) {
        fb_ch(&b, '-');
        u = 0UL - (unsigned long)v;   /* well defined for LONG_MIN too */
    } else {
        u = (unsigned long)v;
    }
    n = ul_digits(u, 10UL, d);
    fb_str(&b, d, n);
    return fb_end(&b, sz);
}

/* decimal digits of m * 2^e (m below 2^24) in base 10000 limbs; 12 limbs hold any float */
#define NLIMB 12

static size_t big_digits(unsigned long m, int e, char *out)
{
    unsigned long limb[NLIMB];
    int i, nl = 0, k;
    size_t n = 0U;
    char t[40];

    for (i = 0; i < NLIMB; i++) {
        limb[i] = 0UL;
    }
    while (m != 0UL) {
        limb[nl] = m % 10000UL;
        m /= 10000UL;
        nl++;
    }
    for (k = 0; k < e; k++) {
        unsigned long carry = 0UL;

        for (i = 0; i < nl; i++) {
            unsigned long v = limb[i] * 2UL + carry;

            limb[i] = v % 10000UL;
            carry = v / 10000UL;
        }
        if (carry != 0UL && nl < NLIMB) {
            limb[nl] = carry;
            nl++;
        }
    }
    for (i = nl - 1; i >= 0; i--) {
        size_t c = ul_digits(limb[i], 10UL, t);
        size_t pad = (i == nl - 1) ? 0U : 4U - c;
        size_t j;

        for (j = 0U; j < pad; j++) {
            out[n] = '0';
            n++;
        }
        for (j = 0U; j < c; j++) {
            out[n] = t[j];
            n++;
        }
    }
    if (n == 0U) {
        out[n] = '0';
        n++;
    }
    return n;
}

int ce_lua_fmt_fixed(char *s, size_t sz, float x, int nd)
{
    fbuf b;
    char ip[48];
    char fr[8];
    size_t nip, j;
    int e = 0, k = 0, i;
    unsigned long m;

    fb_init(&b, s, sz);
    if (!(x <= 0.0f || x >= 0.0f)) {   /* NaN: unordered with everything */
        fb_str(&b, "nan", 3U);
        return fb_end(&b, sz);
    }
    if (x < 0.0f) {
        fb_ch(&b, '-');
        x = -x;
    }
    if (x > 3.4028235e38f) {
        fb_str(&b, "inf", 3U);
        return fb_end(&b, sz);
    }
    for (i = 0; i < nd; i++) {
        fr[i] = '0';
    }
    ip[0] = '0';
    nip = 1U;
    if (x > 0.0f) {
        /* normalise to an integer m in [2^23, 2^24) with value = m * 2^e / 2^k; scaling a
         * float by 2 is exact (the smallest denormal times 2^172 is still finite) */
        while (x >= 16777216.0f) {
            x /= 2.0f;
            e++;
        }
        while (x < 8388608.0f) {
            x *= 2.0f;
            k++;
        }
        m = (unsigned long)x;
        if (k == 0) {
            nip = big_digits(m, e, ip);
        } else {
            /* value = m / 2^k: integer part m >> k, fraction f / 2^k, digits by integer
             * arithmetic (no double: soft-float on the Cortex-M4). For k < 52 the
             * remainder r < 2^k and 10 r fit in 64 bits. From k = 52 the value is below
             * 2^-28, under half a unit of the 8th digit: all digits are 0, no round up. */
            unsigned long f;
            p_u64 r = 0u, p2 = 0u;
            int dig;

            if (k < 24) {
                nip = ul_digits(m >> k, 10UL, ip);
                f = m & ((1UL << k) - 1UL);
            } else {
                f = m;   /* the value is below 2^-0, integer part 0 */
            }
            if (k < 52) {
                p2 = (p_u64)1u << k;
                r = (p_u64)f;
            }
            for (i = 0; i < nd && k < 52; i++) {
                r *= 10u;
                dig = (int)(r >> k);   /* 0..9 */
                r -= (p_u64)dig << k;
                fr[i] = (char)('0' + dig);
            }
            /* round half to even on the exact remainder */
            if (k < 52 && (r * 2u > p2 || (r * 2u == p2 && ((fr[nd - 1] - '0') & 1) != 0))) {
                for (i = nd - 1; i >= 0; i--) {
                    if (fr[i] == '9') {
                        fr[i] = '0';
                    } else {
                        fr[i]++;
                        break;
                    }
                }
                if (i < 0) {   /* carry into the integer part */
                    j = nip;
                    while (j > 0U && ip[j - 1U] == '9') {
                        ip[j - 1U] = '0';
                        j--;
                    }
                    if (j > 0U) {
                        ip[j - 1U]++;
                    } else {
                        for (j = nip; j > 0U; j--) {
                            ip[j] = ip[j - 1U];
                        }
                        ip[0] = '1';
                        nip++;
                    }
                }
            }
        }
    }
    fb_str(&b, ip, nip);
    fb_ch(&b, '.');
    fb_str(&b, fr, (size_t)nd);
    return fb_end(&b, sz);
}

/* a pointer as "0x" and the hex of its bytes in storage order: only an identity for display
 * (Lua prints "table: 0x..."), no pointer-to-integer conversion */
int ce_lua_fmt_ptr(char *s, size_t sz, const void *p)
{
    static const char hex[] = "0123456789abcdef";
    unsigned char raw[sizeof(const void *)];
    fbuf b;
    size_t i;

    fb_init(&b, s, sz);
    memcpy(raw, &p, sizeof(raw));
    fb_str(&b, "0x", 2U);
    for (i = 0U; i < sizeof(raw); i++) {
        fb_ch(&b, hex[raw[i] >> 4]);
        fb_ch(&b, hex[raw[i] & 15U]);
    }
    return fb_end(&b, sz);
}

/* A small snprintf for the runtime's messages: %s and %.Ns, %d, %ld, %x, %lx, %%. Never
 * writes more than sz bytes. Returns the length stored. */
int ce_lua_snprintf(char *s, size_t sz, const char *fmt, ...)
{
    va_list ap;
    fbuf b;
    char d[40];
    size_t n;

    fb_init(&b, s, sz);
    va_start(ap, fmt);
    while (*fmt != '\0') {
        char c = *fmt;

        fmt++;
        if (c != '%') {
            fb_ch(&b, c);
        } else if (*fmt == 's' || (fmt[0] == '.' && fmt[1] >= '0' && fmt[1] <= '9')) {
            size_t lim = (size_t)-1, len = 0U;
            const char *a;

            if (*fmt == '.') {
                lim = 0U;
                fmt++;
                while (*fmt >= '0' && *fmt <= '9') {
                    lim = lim * 10U + (size_t)(*fmt - '0');
                    fmt++;
                }
            }
            if (*fmt == 's') {
                fmt++;
            }
            a = va_arg(ap, const char *);
            if (a == NULL) {
                a = "(null)";
            }
            while (a[len] != '\0' && len < lim) {
                len++;
            }
            fb_str(&b, a, len);
        } else if (*fmt == 'l' && fmt[1] == 'd') {
            n = (size_t)ce_lua_fmt_int(d, sizeof(d), va_arg(ap, long));
            fb_str(&b, d, n);
            fmt += 2;
        } else if (*fmt == 'l' && fmt[1] == 'x') {
            n = ul_digits(va_arg(ap, unsigned long), 16UL, d);
            fb_str(&b, d, n);
            fmt += 2;
        } else if (*fmt == 'd') {
            n = (size_t)ce_lua_fmt_int(d, sizeof(d), (long)va_arg(ap, int));
            fb_str(&b, d, n);
            fmt++;
        } else if (*fmt == 'x') {
            n = ul_digits((unsigned long)va_arg(ap, unsigned int), 16UL, d);
            fb_str(&b, d, n);
            fmt++;
        } else if (*fmt == '%') {
            fb_ch(&b, '%');
            fmt++;
        } else {
            fb_ch(&b, '%');
        }
    }
    va_end(ap);
    return fb_end(&b, sz);
}

int ce_lua_fmt_num(char *s, size_t sz, float x)
{
    return ce_lua_fmt_fixed(s, sz, x, 7);
}
