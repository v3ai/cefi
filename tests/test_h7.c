/* test_h7.c - the STM32H7 platform's portable parts: PLL dividers, FDCAN bit timing and
 * message elements (ce_h7.c), and the flash tune store (ce_flash256.c) run against a
 * model of the H7 flash that fails on a double program of a 256-bit word.
 *
 * rusEFI has no unit tests for its STM32H7 port (its H7 hardware layer, ports/stm32/
 * stm32h7, is not in the 4185dc5 checkout, and its tests build for the host). The
 * expected values here come from rusEFI's own H7 settings where it has them:
 *   - the FDCAN nominal bit timing words of firmware/hw_layer/ports/stm32/stm32_can.cpp
 *     for the 80 MHz H7 kernel clock (CAN_NBTP_250 / _500 / _1k0), compared but for the
 *     synchronisation jump width: rusEFI writes 4 quanta with a 2-quantum phase buffer 2
 *     (NSJW field 3, bits 31:25), ST's HAL requires SJW <= seg2, so cefi uses 2 there;
 *   - the PLL1 setting of ChibiOS's H743 Nucleo demo (8 MHz crystal: M 4, N 400, P 2),
 *     the configuration rusEFI's H7 builds start from.
 * The rest (the flash model, the message element layout against ChibiOS's FDCANv2 driver)
 * is cefi's own. Results go into the digest. */
#include <string.h>
#include "t.h"
#include "ce_h7.h"
#include "ce_flash256.h"
#include "ce_math.h"
#include "p_util.h"

/* ------------------------------------------------------------ PLL */

static void pll_case(p_u32 in, p_u32 m_want, p_u32 n_want, p_u32 rge_want)
{
    p_u32 m = 0, n = 0;

    CHECK(ce_h7_pll_fit(in, 800UL, &m, &n));
    EQ(m, m_want);
    EQ(n, n_want);
    EQ(ce_h7_pll_rge(in, m), rge_want);
    t_mix_u32(m);
    t_mix_u32(n);
}

static void test_pll(void)
{
    p_u32 in, m, n, q, m3, n3;
    int found;

    pll_case(8UL, 4UL, 400UL, 1UL);        /* ChibiOS H743 Nucleo demo: M 4, N 400 */
    pll_case(12UL, 6UL, 400UL, 1UL);
    pll_case(16UL, 8UL, 400UL, 1UL);
    pll_case(20UL, 10UL, 400UL, 1UL);      /* uaEFI's crystal */
    pll_case(24UL, 12UL, 400UL, 1UL);
    pll_case(64UL, 32UL, 400UL, 1UL);      /* the HSI */
    pll_case(25UL, 13UL, 416UL, 0UL);      /* odd crystal: 25 * 416 / 13 = 800, ref 1.92 MHz */
    pll_case(5UL, 3UL, 480UL, 0UL);
    /* a crystal that cannot make 800 MHz inside the divider ranges */
    CHECK(!ce_h7_pll_fit(7UL, 800UL, &m, &n));
    CHECK(!ce_h7_pll_fit(0UL, 800UL, &m, &n));
    CHECK(!ce_h7_pll_fit(8UL, 3000UL, &m, &n));    /* N would exceed 512 */
    /* every whole-MHz crystal the clock code accepts: an exact setting, the reference in
       range, and a USB clock (PLL3: VCO 48 x Q, Q 4..16) wherever one exists */
    for (in = 4; in <= 26; in++) {
        found = ce_h7_pll_fit(in, 800UL, &m, &n);
        t_mix_u32(found ? m : 0UL);
        if (!found)
            continue;
        CHECK(m >= 1UL && m <= 63UL);
        CHECK(n >= 4UL && n <= 512UL);
        EQ(n * in, 800UL * m);
        CHECK(in >= m && in <= 2UL * m);           /* reference 1..2 MHz */
        for (q = 4; q <= 16UL; q++) {
            if (ce_h7_pll_fit(in, 48UL * q, &m3, &n3)) {
                EQ(n3 * in, 48UL * q * m3);
                CHECK(in >= m3 && in <= 2UL * m3);
                break;
            }
        }
        t_mix_u32(q);
        /* every crystal the F4 boards use has one */
        if (in == 8UL || in == 12UL || in == 16UL || in == 20UL || in == 24UL || in == 25UL)
            CHECK(q <= 16UL);
    }
}

/* ------------------------------------------------------------ FDCAN */

static void nbtp_case(p_u32 bitrate, p_u32 rusefi_word)
{
    p_u32 v = 0, brp, seg1, seg2, sjw;

    CHECK(ce_h7_fdcan_nbtp(80000000UL, bitrate, &v));
    brp = ((v >> 16) & 0x1FFUL) + 1UL;
    seg1 = ((v >> 8) & 0xFFUL) + 1UL;
    seg2 = (v & 0x7FUL) + 1UL;
    sjw = ((v >> 25) & 0x7FUL) + 1UL;
    EQ(80000000UL / (brp * (1UL + seg1 + seg2)), bitrate);
    CHECK(sjw <= seg2 && sjw <= 4UL);
    if (rusefi_word != 0UL) {
        EQ(v & 0x01FFFFFFUL, rusefi_word & 0x01FFFFFFUL);   /* all but the jump width */
        EQ(v >> 25, 1UL);
    }
    t_mix_u32(v);
}

static void test_fdcan_timing(void)
{
    p_u32 v;
    unsigned i;
    static const p_u32 rates[] = { 33333UL, 50000UL, 100000UL, 125000UL, 666666UL, 800000UL };

    nbtp_case(500000UL, 0x06090C01UL);     /* rusEFI CAN_NBTP_500 */
    nbtp_case(250000UL, 0x06130C01UL);     /* rusEFI CAN_NBTP_250 */
    nbtp_case(1000000UL, 0x06040C01UL);    /* rusEFI CAN_NBTP_1k0 */
    for (i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        if (ce_h7_fdcan_nbtp(80000000UL, rates[i], &v)) {
            EQ(80000000UL % (rates[i] * (((v >> 16) & 0x1FFUL) + 1UL)), 0UL);
            t_mix_u32(v);
        } else {
            t_mix_u32(0UL);
        }
    }
    CHECK(!ce_h7_fdcan_nbtp(80000000UL, 0UL, &v));
    CHECK(!ce_h7_fdcan_nbtp(80000000UL, 100000000UL, &v));
    CHECK(!ce_h7_fdcan_nbtp(80000000UL, 7919UL, &v));      /* no whole quanta */
}

static void test_fdcan_element(void)
{
    ce_can_frame f, g;
    p_u32 w[4];
    int i;

    /* a standard frame: the identifier in bits 28:18, XTD clear */
    memset(&f, 0, sizeof(f));
    f.id = 0x123UL;
    f.ext = 0;
    f.len = 3;
    f.d[0] = 0x11;
    f.d[1] = 0x22;
    f.d[2] = 0x33;
    ce_h7_fdcan_pack(&f, w);
    EQ(w[0], 0x123UL << 18);
    EQ(w[1], 3UL << 16);
    EQ(w[2], 0x00332211UL);
    EQ(w[3], 0UL);
    ce_h7_fdcan_unpack(w, &g);
    EQ(g.id, 0x123UL);
    EQ(g.ext, 0);
    EQ(g.len, 3);
    EQ(g.d[2], 0x33);
    /* an extended frame: the 29-bit identifier, XTD (bit 30) set; rusEFI's wideband ECU frame */
    memset(&f, 0, sizeof(f));
    f.id = 0x0EF50000UL;
    f.ext = 1;
    f.len = 8;
    for (i = 0; i < 8; i++)
        f.d[i] = (unsigned char)(0xA0 + i);
    ce_h7_fdcan_pack(&f, w);
    EQ(w[0], 0x40000000UL | 0x0EF50000UL);
    EQ(w[1], 8UL << 16);
    CHECK(w[2] == 0xA3A2A1A0UL);
    CHECK(w[3] == 0xA7A6A5A4UL);
    ce_h7_fdcan_unpack(w, &g);
    EQ(g.id, 0x0EF50000UL);
    EQ(g.ext, 1);
    EQ(g.len, 8);
    EQ(memcmp(g.d, f.d, 8), 0);
    /* a received DLC above 8 (the FD length codes) is a classic frame of 8 */
    w[1] = 0xFUL << 16;
    ce_h7_fdcan_unpack(w, &g);
    EQ(g.len, 8);
    /* the identifier bits above the field are dropped, not smeared into XTD */
    f.id = 0xFFFFFFFFUL;
    f.ext = 0;
    f.len = 0;
    ce_h7_fdcan_pack(&f, w);
    EQ(w[0], 0x7FFUL << 18);
    t_mix_u32(w[0]);
    /* a one-way round trip of every identifier width */
    for (i = 0; i < 29; i++) {
        f.id = (p_u32)(1UL << i);
        f.ext = i >= 11;
        f.len = 1;
        f.d[0] = (unsigned char)i;
        ce_h7_fdcan_pack(&f, w);
        ce_h7_fdcan_unpack(w, &g);
        EQ(g.id, f.id);
        EQ(g.ext, f.ext);
        EQ(g.d[0], i);
    }
}

/* ------------------------------------------------------------ flash store */

#define FSIZE  ((p_u32)4096UL)
#define FBASE  ((p_u32)0x081E0000UL)

static unsigned char fmem[FSIZE];
static unsigned char fprog[FSIZE / CE_F256_WORD];   /* flash word programmed since the erase */
static int f_errors, f_erases, f_programs, f_dead, f_unlocked;
static long f_fail_at;                              /* the program call (0-based) that dies */
static int f_fail_mode;                             /* 0 nothing written, 1 half written + garbage */

static p_u32 m_rd(void *ctx, p_u32 a)
{
    p_u32 o = a - FBASE;
    (void)ctx;
    if (a < FBASE || o + 4UL > FSIZE || (a & 3UL) != 0UL) {
        f_errors++;
        return 0xFFFFFFFFUL;
    }
    return p_load_u32le(fmem + o);
}

static int m_begin(void *ctx)
{
    (void)ctx;
    f_unlocked = 1;
    return 1;
}

static void m_end(void *ctx)
{
    (void)ctx;
    f_unlocked = 0;
}

static int m_erase(void *ctx)
{
    (void)ctx;
    if (!f_unlocked || f_dead) {
        f_errors += f_unlocked ? 0 : 1;
        return 0;
    }
    memset(fmem, 0xFF, sizeof(fmem));
    memset(fprog, 0, sizeof(fprog));
    f_erases++;
    return 1;
}

static int m_program(void *ctx, p_u32 a, const p_u32 *w)
{
    p_u32 o = a - FBASE;
    unsigned k;
    (void)ctx;
    if (!f_unlocked) {
        f_errors++;
        return 0;
    }
    if (f_dead)
        return 0;
    if (a < FBASE || o + CE_F256_WORD > FSIZE || (a & (CE_F256_WORD - 1UL)) != 0UL) {
        f_errors++;                                 /* outside the region or not word aligned */
        return 0;
    }
    if (fprog[o / CE_F256_WORD]) {
        f_errors++;                                 /* a second program of the word: an ECC error on the chip */
        return 0;
    }
    if (f_fail_at >= 0 && (long)f_programs == f_fail_at) {
        f_dead = 1;                                 /* the power goes while this word is written */
        if (f_fail_mode == 1) {
            fprog[o / CE_F256_WORD] = 1;
            for (k = 0; k < 8u; k++)
                p_store_u32le(fmem + o + 4UL * k, k < 3u ? w[k] : 0x5A5A5A5AUL);
        }
        return 0;
    }
    fprog[o / CE_F256_WORD] = 1;
    for (k = 0; k < 8u; k++)
        p_store_u32le(fmem + o + 4UL * k, w[k]);
    f_programs++;
    return 1;
}

static const ce_f256_ops mops = { 0, m_rd, m_begin, m_end, m_erase, m_program };

static void f_reset(void)
{
    memset(fmem, 0xFF, sizeof(fmem));
    memset(fprog, 0, sizeof(fprog));
    f_errors = f_erases = f_programs = f_dead = f_unlocked = 0;
    f_fail_at = -1;
    f_fail_mode = 0;
}

static void fill_page(unsigned char *p, size_t n, int seed)
{
    size_t k;
    for (k = 0; k < n; k++)
        p[k] = (unsigned char)(seed * 7 + (int)k * 3 + (int)(k >> 8));
}

static int save(const unsigned char *p, size_t n)
{
    return ce_f256_save(&mops, FBASE, FSIZE, p, n);
}

static int load_is(const unsigned char *want, size_t n)
{
    static unsigned char got[2048];
    memset(got, 0, sizeof(got));
    if (!ce_f256_load(&mops, FBASE, FSIZE, got, n))
        return 0;
    return memcmp(got, want, n) == 0;
}

static void test_flash_store(void)
{
    static unsigned char a[1024], b[1024], c[1024], d[1024];
    static unsigned char blank[1024];
    unsigned char odd[10] = { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
    p_u32 last, rec, free_slot;
    int i, k, words;

    /* record sizes: 12 bytes of framing, padded to whole 32-byte flash words */
    EQ(ce_f256_rec_size(12), 32);
    EQ(ce_f256_rec_size(20), 32);
    EQ(ce_f256_rec_size(24), 64);
    EQ(ce_f256_rec_size(1024), 1056);
    EQ(ce_f256_rec_size(4096), 4128);

    /* a blank flash has no tune; odd lengths and oversize pages are refused */
    f_reset();
    memset(blank, 0, sizeof(blank));
    CHECK(!ce_f256_load(&mops, FBASE, FSIZE, blank, 1024));
    CHECK(!ce_f256_save(&mops, FBASE, FSIZE, odd, 10));
    CHECK(!ce_f256_load(&mops, FBASE, FSIZE, odd, 10));
    CHECK(!ce_f256_save(&mops, FBASE, FSIZE, blank, 4096));
    EQ(f_errors, 0);
    EQ(f_programs, 0);

    /* saves one after the other: each reads back, the region is erased when full (three
       1056-byte records fit 4096 bytes), no flash word is ever programmed twice */
    f_reset();
    for (i = 0; i < 12; i++) {
        fill_page(a, 1024, i);
        CHECK(save(a, 1024));
        CHECK(load_is(a, 1024));
    }
    EQ(f_errors, 0);
    EQ(f_erases, 3);                                /* before saves 3, 6 and 9 */
    EQ(f_programs, 12 * 33);                        /* 33 flash words a record */
    free_slot = ce_f256_scan(&mops, FBASE, FSIZE, 1024, &last);
    EQ(last, FBASE + 2UL * 1056UL);                 /* the 12th save: the 3rd record after the last erase */
    EQ(free_slot, FBASE + 3UL * 1056UL);
    t_mix_u32((p_u32)f_programs);
    t_mix_u32(ce_crc32(0, fmem, sizeof(fmem)));

    /* small pages: one flash word a record, 128 to a region */
    f_reset();
    for (i = 0; i < 300; i++) {
        fill_page(a, 12, i);
        CHECK(save(a, 12));
        CHECK(load_is(a, 12));
    }
    EQ(f_errors, 0);
    EQ(f_erases, 2);
    EQ(f_programs, 300);
    t_mix_u32(ce_crc32(0, fmem, sizeof(fmem)));

    /* a page of the exact size that leaves 8 bytes of padding is still one record */
    f_reset();
    fill_page(a, 20, 5);
    CHECK(save(a, 20));
    CHECK(load_is(a, 20));
    EQ(ce_f256_rec_size(20), 32);

    /* a power failure at every flash word of a save: the previous tune survives, the
       next save goes behind the torn record, and no word is programmed twice */
    rec = ce_f256_rec_size(1024);
    words = (int)(rec / CE_F256_WORD);
    for (k = 0; k < 2; k++) {
        for (i = 0; i < words; i++) {
            f_reset();
            fill_page(a, 1024, 1);
            fill_page(b, 1024, 2);
            fill_page(c, 1024, 3);
            CHECK(save(a, 1024));
            f_programs = 0;
            f_fail_at = i;
            f_fail_mode = k;
            CHECK(!save(b, 1024));
            f_dead = 0;                             /* power back */
            f_fail_at = -1;
            CHECK(load_is(k == 1 && i == words - 1 ? b : a, 1024));   /* the old tune, not the torn one; a tear in the
                                                           last word, past the CRC, leaves a record that checks out */
            CHECK(save(c, 1024));
            CHECK(load_is(c, 1024));
            EQ(f_errors, 0);
        }
    }
    /* the same with the torn record the last one that fits: the next save erases */
    f_reset();
    fill_page(a, 1024, 1);
    fill_page(b, 1024, 2);
    fill_page(c, 1024, 3);
    fill_page(d, 1024, 4);
    CHECK(save(a, 1024));
    CHECK(save(b, 1024));
    f_programs = 0;
    f_fail_at = 5;
    f_fail_mode = 1;
    CHECK(!save(c, 1024));
    f_dead = 0;
    f_fail_at = -1;
    CHECK(load_is(b, 1024));
    CHECK(save(d, 1024));
    CHECK(load_is(d, 1024));
    EQ(f_errors, 0);
    EQ(f_erases, 1);

    /* a flipped bit in the newest page: its CRC fails, the one before it is the tune */
    f_reset();
    fill_page(a, 1024, 1);
    fill_page(b, 1024, 2);
    CHECK(save(a, 1024));
    CHECK(save(b, 1024));
    CHECK(load_is(b, 1024));
    fmem[1056 + 8 + 100] = 0x00;                    /* a programmed 1 can only turn to 0 (this byte was 58) */
    CHECK(load_is(a, 1024));
    /* a page of another size is not this record */
    CHECK(!ce_f256_load(&mops, FBASE, FSIZE, c, 512));
    EQ(f_errors, 0);
}

void test_h7(void)
{
    test_pll();
    test_fdcan_timing();
    test_fdcan_element();
    test_flash_store();
}
