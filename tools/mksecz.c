/* mksecz.c - pack a file sector by sector for ce_secz (src/core/ce_secz.h has the format):
 *   mksecz in out.z           write the packed file
 *   mksecz -c name in out.c   write it as a C array `name` with its length `name_len`
 * build.sh uses it for the .ini that the USB drive serves. Integer arithmetic only, so every
 * host makes the same bytes; the result is unpacked and compared before it is written. Host
 * tool (C99, standard library only).
 *
 * The dictionary: the file is cut into as many stretches as the dictionary has segments, and
 * from each the segment whose 8-byte strings occur in the most sectors is taken; a string
 * already in the dictionary counts no more. The best segments go last, where the distances are
 * short. Each sector is then coded with the cheapest sequence of literals and matches there is
 * (the fixed codes' costs are known, so a pass from the end finds it). */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ce_math.h"
#include "ce_secz.h"
#include "p_util.h"

#define DICT   8192u        /* the best size for the .ini: more costs more than it saves */
#define SEG    64u
#define GRAM   8u
#define HBITS  20
#define SEC    CE_SECZ_SECTOR

static unsigned char *in;
static size_t in_n;

static void die(const char *what)
{
    fprintf(stderr, "mksecz: %s\n", what);
    exit(1);
}

static void *need(size_t n)
{
    void *p = calloc(n ? n : 1u, 1u);

    if (!p)
        die("out of memory");
    return p;
}

/* ---- the dictionary ---- */

static size_t gram(const unsigned char *p)
{
    uint64_t v = 0;
    unsigned i;

    for (i = 0; i < GRAM; i++)
        v = (v << 8) | p[i];
    return (size_t)((v * 0x9E3779B97F4A7C15u) >> (64 - HBITS));
}

typedef struct seg {
    unsigned long score;
    size_t at;
} seg;

static int by_score(const void *a, const void *b)
{
    const seg *x = a, *y = b;

    if (x->score != y->score)
        return x->score < y->score ? -1 : 1;
    return x->at < y->at ? -1 : x->at > y->at;
}

static size_t make_dict(unsigned char *d)
{
    unsigned long *cnt, s;
    size_t *last, i, j, n, ep, k = 0, h;
    seg *sg;

    if (in_n < 4u * DICT)
        return 0;                       /* not worth one */
    cnt = need(sizeof(*cnt) << HBITS);
    last = need(sizeof(*last) << HBITS);
    for (i = 0; i + GRAM <= in_n; i++) {
        h = gram(in + i);
        if (last[h] != i / SEC + 1u) {  /* once per sector */
            last[h] = i / SEC + 1u;
            cnt[h]++;
        }
    }
    n = DICT / SEG;
    ep = in_n / n;
    sg = need(n * sizeof(*sg));
    for (i = 0; i < n; i++) {
        size_t a = i * ep, top = a + ep;

        if (top > in_n - SEG)
            top = in_n - SEG;
        for (j = a; j < top; j++) {
            size_t q;

            for (s = 0, q = 0; q <= SEG - GRAM; q++)
                s += cnt[gram(in + j + q)];
            if (s > sg[k].score) {
                sg[k].score = s;
                sg[k].at = j;
            }
        }
        if (sg[k].score == 0)
            continue;
        for (j = 0; j <= SEG - GRAM; j++)
            cnt[gram(in + sg[k].at + j)] = 0;
        k++;
    }
    qsort(sg, k, sizeof(*sg), by_score);
    for (i = 0; i < k; i++)
        memcpy(d + i * SEG, in + sg[i].at, SEG);
    free(cnt);
    free(last);
    free(sg);
    return k * SEG;
}

/* ---- one sector ---- */

static unsigned char out[CE_SECZ_SECTOR * 2u];     /* a literal is 9 bits at most */
static size_t out_n;
static unsigned long acc;
static unsigned acc_n;

static void put(unsigned long v, unsigned n)       /* least significant bit first */
{
    acc |= v << acc_n;
    acc_n += n;
    while (acc_n >= 8u) {
        out[out_n++] = (unsigned char)(acc & 0xFFu);
        acc >>= 8;
        acc_n -= 8u;
    }
}

static void put_code(unsigned v, unsigned n)       /* a Huffman code: most significant first */
{
    while (n--)
        put((v >> n) & 1u, 1u);
}

static void put_symbol(unsigned s)
{
    if (s < 144u)
        put_code(48u + s, 8u);
    else if (s < 256u)
        put_code(400u + s - 144u, 9u);
    else if (s < 280u)
        put_code(s - 256u, 7u);
    else
        put_code(192u + s - 280u, 8u);
}

/* the length or distance code of v (RFC 1951 3.2.5), its extra bits and their value */
static unsigned len_code(unsigned m, unsigned *xb, unsigned *xv)
{
    unsigned e = 0;

    *xb = *xv = 0;
    if (m == 258u)
        return 285u;
    if (m < 11u)
        return 254u + m;
    m -= 3u;
    while ((m >> e) >= 8u)
        e++;
    *xb = e;
    *xv = m & ((1u << e) - 1u);
    return 257u + 4u * e + (m >> e);
}

static unsigned dist_code(unsigned d, unsigned *xb, unsigned *xv)
{
    unsigned e = 0;

    *xb = *xv = 0;
    d--;
    if (d < 4u)
        return d;
    while ((d >> e) >= 4u)
        e++;
    *xb = e;
    *xv = d & ((1u << e) - 1u);
    return 2u * e + (d >> e);
}

static unsigned match_cost(unsigned m, unsigned d)
{
    unsigned a, b, v;
    unsigned s = len_code(m, &a, &v);

    (void)dist_code(d, &b, &v);
    return (s < 280u ? 7u : 8u) + a + 5u + b;
}

/* prev[i]: the nearest position before i whose 3 bytes hash like those at i (plus one; 0 none) */
static unsigned head[4096], dhead[4096], prev[CE_SECZ_MAXDICT + CE_SECZ_SECTOR];

static void chain(const unsigned char *w, unsigned from, unsigned to)
{
    unsigned i, h;

    for (i = from; i + 3u <= to; i++) {
        h = (((unsigned)w[i] << 8) ^ ((unsigned)w[i + 1u] << 4) ^ w[i + 2u]) & 4095u;
        prev[i] = head[h];
        head[h] = i + 1u;
    }
}

/* code w[dn..dn+n) with w[0..dn) before it */
static void sector(const unsigned char *w, unsigned dn, unsigned n)
{
    static unsigned cost[CE_SECZ_SECTOR + 1u], ln[CE_SECZ_SECTOR], ds[CE_SECZ_SECTOR];
    unsigned i, d, m, c, cap, far, q, xb, xv;

    memcpy(head, dhead, sizeof(head));
    chain(w, dn < 2u ? 0u : dn - 2u, dn + n);
    cost[n] = 0;
    for (i = n; i-- != 0u; ) {
        const unsigned char *p = w + dn + i;

        cost[i] = cost[i + 1u] + (p[0] < 144u ? 8u : 9u);
        ln[i] = 1u;
        cap = n - i < 258u ? n - i : 258u;
        far = 2u;                       /* the longest match so far: shorter ones are nearer */
        if (cap < 3u)
            continue;
        for (q = prev[dn + i]; q != 0u && far < cap; q = prev[q - 1u]) {
            d = dn + i + 1u - q;
            if (p[far] != p[(long)far - (long)d])
                continue;
            for (m = 0; m < cap && p[m] == p[(long)m - (long)d]; m++)
                ;
            while (far < m) {
                far++;
                c = cost[i + far] + match_cost(far, d);
                if (c < cost[i]) {
                    cost[i] = c;
                    ln[i] = far;
                    ds[i] = d;
                }
            }
        }
    }
    out_n = 0;
    acc = 0;
    acc_n = 0;
    put(3u, 3u);
    for (i = 0; i < n; i += ln[i]) {
        if (ln[i] == 1u) {
            put_symbol(w[dn + i]);
            continue;
        }
        put_symbol(len_code(ln[i], &xb, &xv));
        put(xv, xb);
        put_code(dist_code(ds[i], &xb, &xv), 5u);
        put(xv, xb);
    }
    put_symbol(256u);
    if (acc_n != 0u)
        put(0u, 8u - acc_n);
}

static void wr24(unsigned char *p, size_t v)
{
    p[0] = (unsigned char)(v & 0xFFu);
    p[1] = (unsigned char)((v >> 8) & 0xFFu);
    p[2] = (unsigned char)((v >> 16) & 0xFFu);
}

int main(int argc, char **argv)
{
    static unsigned char w[CE_SECZ_MAXDICT + CE_SECZ_SECTOR];
    const char *name = 0;
    unsigned char *z, *p, *idx, sec[CE_SECZ_SECTOR];
    size_t dn, ns, k, n, zn;
    FILE *f;
    long l;

    if (argc == 5 && strcmp(argv[1], "-c") == 0) {
        name = argv[2];
        argv += 2;
        argc -= 2;
    }
    if (argc != 3) {
        fprintf(stderr, "usage: mksecz [-c array-name] in out\n");
        return 2;
    }
    f = fopen(argv[1], "rb");
    if (!f || fseek(f, 0, SEEK_END) != 0 || (l = ftell(f)) < 0 || fseek(f, 0, SEEK_SET) != 0)
        die("cannot read the input");
    in_n = (size_t)l;
    if (in_n > 8000000u)
        die("the input is too big");
    in = need(in_n);
    if (fread(in, 1, in_n, f) != in_n)
        die("cannot read the input");
    fclose(f);

    dn = make_dict(w);
    chain(w, 0, (unsigned)dn);
    memcpy(dhead, head, sizeof(dhead));
    ns = (in_n + SEC - 1u) / SEC;
    z = need(CE_SECZ_HEAD + 3u * (ns + 1u) + dn + ns * sizeof(out));
    memcpy(z, "CZ1", 4);
    p_store_u32le(z + 4, (p_u32)in_n);
    p_store_u32le(z + 8, (p_u32)dn);
    p_store_u32le(z + 12, ce_crc32(0, in, in_n));
    idx = z + CE_SECZ_HEAD;
    memcpy(idx + 3u * (ns + 1u), w, dn);
    p = idx + 3u * (ns + 1u) + dn;
    zn = 0;
    for (k = 0; k < ns; k++) {
        n = in_n - k * SEC < SEC ? in_n - k * SEC : SEC;
        memcpy(w + dn, in + k * SEC, n);
        sector(w, (unsigned)dn, (unsigned)n);
        wr24(idx + 3u * k, zn);
        memcpy(p + zn, out, out_n);
        zn += out_n;
    }
    wr24(idx + 3u * ns, zn);
    if (zn > 0xFFFFFFu)
        die("the packed file is too big");
    zn += (size_t)(p - z);

    if (ce_secz_len(z, (p_u32)zn) != (p_u32)in_n)
        die("internal error: the header does not check");
    for (k = 0; k < ns; k++) {
        n = in_n - k * SEC < SEC ? in_n - k * SEC : SEC;
        if (ce_secz_read(z, (p_u32)zn, (p_u32)k, sec) != (int)n || memcmp(sec, in + k * SEC, n) != 0)
            die("internal error: a sector does not unpack");
    }

    f = fopen(argv[2], name ? "w" : "wb");
    if (!f)
        die("cannot write the output");
    if (name) {
        fprintf(f, "/* generated by tools/mksecz.c */\nconst unsigned char %s[] = {\n", name);
        for (k = 0; k < zn; k++)
            fprintf(f, "%u,%s", (unsigned)z[k], (k % 20u == 19u || k + 1u == zn) ? "\n" : "");
        fprintf(f, "};\nconst unsigned long %s_len = %luu;\n", name, (unsigned long)zn);
    } else if (fwrite(z, 1, zn, f) != zn) {
        die("cannot write the output");
    }
    if (fclose(f) != 0)
        die("cannot write the output");
    printf("mksecz: %s, %lu bytes, packed %lu\n", argv[1], (unsigned long)in_n, (unsigned long)zn);
    return 0;
}
