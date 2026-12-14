/* ce_secz.c - see ce_secz.h (universal C). Written from RFC 1951. */
#include <string.h>
#include "ce_secz.h"
#include "p_util.h"

#define NONE 0xFFFFFFFFUL

static p_u32 rd24(const unsigned char *p)
{
    return (p_u32)p[0] | ((p_u32)p[1] << 8) | ((p_u32)p[2] << 16);
}

static p_u32 sectors(p_u32 len)
{
    return len / CE_SECZ_SECTOR + ((len % CE_SECZ_SECTOR) ? 1u : 0u);
}

p_u32 ce_secz_len(const unsigned char *z, p_u32 zn)
{
    p_u32 len, dn, ns, head;

    if (zn < CE_SECZ_HEAD || z[0] != 0x43u || z[1] != 0x5Au || z[2] != 0x31u || z[3] != 0u)
        return NONE;
    len = p_load_u32le(z + 4);
    dn = p_load_u32le(z + 8);
    ns = sectors(len);
    if (dn > CE_SECZ_MAXDICT || ns > 0xFFFFFFUL)
        return NONE;
    head = CE_SECZ_HEAD + 3u * (ns + 1u) + dn;
    if (head > zn || rd24(z + CE_SECZ_HEAD + 3u * ns) != zn - head)
        return NONE;
    return len;
}

p_u32 ce_secz_crc(const unsigned char *z)
{
    return p_load_u32le(z + 12);
}

/* the bits of a piece, least significant first; zeros after its end (`over` then counts) */
typedef struct bits {
    const unsigned char *p, *end;
    p_u32 acc;
    unsigned n;
    unsigned over;
} bits;

static unsigned get(bits *b, unsigned n)
{
    unsigned v;

    while (b->n < n) {
        if (b->p < b->end)
            b->acc |= (p_u32)*b->p++ << b->n;
        else
            b->over++;
        b->n += 8u;
    }
    v = (unsigned)(b->acc & (((p_u32)1 << n) - 1u));
    b->acc >>= n;
    b->n -= n;
    return v;
}

/* Huffman codes come most significant bit first: append n more bits to v */
static unsigned more(bits *b, unsigned v, unsigned n)
{
    while (n--)
        v = (v << 1) | get(b, 1u);
    return v;
}

/* a literal (0-255), the end (256) or a length symbol, with the fixed codes (RFC 1951 3.2.6) */
static unsigned symbol(bits *b)
{
    unsigned c = more(b, 0u, 7u);

    if (c < 24u)
        return 256u + c;                /* 0000000 - 0010111 */
    c = more(b, c, 1u);
    if (c < 192u)
        return c - 48u;                 /* 00110000 - 10111111 */
    if (c < 200u)
        return 280u + c - 192u;         /* 11000000 - 11000111 */
    return 144u + more(b, c, 1u) - 400u;        /* 110010000 - 111111111 */
}

int ce_secz_read(const unsigned char *z, p_u32 zn, p_u32 k, unsigned char *buf)
{
    static const p_u16 len_base[29] = {
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115,
        131, 163, 195, 227, 258
    };
    static const unsigned char len_extra[29] = {
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
    };
    const unsigned char *dict, *data, *off;
    p_u32 len = p_load_u32le(z + 4), dn = p_load_u32le(z + 8), ns = sectors(len), a, e;
    unsigned want, n = 0, s, m, d, x;
    bits b;

    memset(buf, 0, CE_SECZ_SECTOR);
    if (k >= ns)
        return -1;
    off = z + CE_SECZ_HEAD + 3u * k;
    dict = z + CE_SECZ_HEAD + 3u * (ns + 1u);
    data = dict + dn;
    a = rd24(off);
    e = rd24(off + 3);
    if (a > e || e > zn - (p_u32)(data - z))
        return -1;
    want = len - k * CE_SECZ_SECTOR < CE_SECZ_SECTOR ? (unsigned)(len - k * CE_SECZ_SECTOR)
                                                     : (unsigned)CE_SECZ_SECTOR;
    b.p = data + a;
    b.end = data + e;
    b.acc = 0;
    b.n = 0;
    b.over = 0;
    if (get(&b, 3u) != 3u)              /* the final block, fixed codes */
        return -1;
    for (;;) {
        s = symbol(&b);
        if (b.over > 1u)
            return -1;
        if (s < 256u) {
            if (n >= want)
                return -1;
            buf[n++] = (unsigned char)s;
            continue;
        }
        if (s == 256u)
            break;
        s -= 257u;
        if (s >= 29u)
            return -1;
        m = len_base[s] + get(&b, len_extra[s]);
        d = more(&b, 0u, 5u);
        if (d >= 30u)
            return -1;
        if (d >= 4u) {
            x = d / 2u - 1u;
            d = ((2u + (d & 1u)) << x) + get(&b, x);
        }
        d++;
        if (d > n + dn || m > want - n)
            return -1;
        while (m != 0u) {
            buf[n] = d > n ? dict[dn - (d - n)] : buf[n - d];
            n++;
            m--;
        }
    }
    return n == want ? (int)n : -1;
}
