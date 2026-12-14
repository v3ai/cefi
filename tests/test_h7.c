/* test_h7.c - the STM32H7 platform's portable parts: PLL dividers, FDCAN bit timing and
 * message elements (ce_h7.c), and the tune store in 256-bit flash words (ce_store.c) run
 * against a model of the H7 flash.
 *
 * rusEFI has no unit tests for its STM32H7 port (its H7 hardware layer, ports/stm32/
 * stm32h7, is not in the 4185dc5 checkout, and its tests build for the host). The
 * expected values here come from rusEFI's own H7 settings where it has them:
 *   - the FDCAN nominal bit timing words of firmware/hw_layer/ports/stm32/stm32_can.cpp
 *     for the 80 MHz H7 kernel clock, all nine rates, compared but for the synchronisation
 *     jump width: rusEFI writes 4 quanta (NSJW field 3, bits 31:25) with a phase buffer 2
 *     of as few as 2; CAN (ISO 11898-1) wants SJW <= Phase_Seg2, so cefi uses
 *     min(4, seg2) there.
 * The rest is cefi's own: the PLL settings (a reference nearest 5 MHz, where ChibiOS's H743
 * Nucleo demo has M 4, N 400 for the same 800 MHz VCO), the flash model, the message element
 * layout against ChibiOS's FDCANv2 driver. Results go into the digest. */
#include <string.h>
#include "t.h"
#include "ce_h7.h"
#include "ce_cbus.h"
#include "ce_store.h"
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

    /* the reference nearest 5 MHz of 2..16 MHz (the first version took 1..2 MHz: M 4 for
       the 8 MHz of ChibiOS's Nucleo demo, M 13 for 25 MHz at 1.92 MHz) */
    pll_case(8UL, 2UL, 200UL, 2UL);        /* ref 4 MHz */
    pll_case(12UL, 3UL, 200UL, 2UL);
    pll_case(16UL, 3UL, 150UL, 2UL);       /* 5.33 MHz */
    pll_case(20UL, 4UL, 160UL, 2UL);       /* uaEFI's crystal: 5 MHz */
    pll_case(24UL, 6UL, 200UL, 2UL);
    pll_case(64UL, 12UL, 150UL, 2UL);      /* the HSI */
    pll_case(25UL, 5UL, 160UL, 2UL);       /* 25 * 160 / 5 = 800: ref 5 MHz, not 1.92 */
    pll_case(5UL, 1UL, 160UL, 2UL);
    CHECK(ce_h7_pll_fit(25UL, 192UL, &m, &n));    /* PLL3 of a 25 MHz crystal: 1 MHz reference, medium VCO */
    EQ(m, 25UL);
    EQ(n, 192UL);
    /* RGE code and VCO range */
    EQ(ce_h7_pll_rge(25UL, 13UL), 0UL);    /* 1.92 MHz */
    EQ(ce_h7_pll_rge(8UL, 4UL), 1UL);      /* 2 MHz */
    EQ(ce_h7_pll_rge(8UL, 2UL), 2UL);      /* 4 MHz */
    EQ(ce_h7_pll_rge(16UL, 1UL), 3UL);     /* 16 MHz */
    EQ(ce_h7_pll_vcosel(25UL, 25UL), 1UL); /* a 1 MHz reference: the medium-range VCO */
    EQ(ce_h7_pll_vcosel(25UL, 13UL), 1UL);
    EQ(ce_h7_pll_vcosel(8UL, 4UL), 0UL);   /* 2 MHz and up: the wide-range one */
    EQ(ce_h7_pll_vcosel(8UL, 2UL), 0UL);
    /* a crystal that cannot make 800 MHz inside the divider ranges */
    CHECK(!ce_h7_pll_fit(7UL, 800UL, &m, &n));
    CHECK(!ce_h7_pll_fit(0UL, 800UL, &m, &n));
    CHECK(!ce_h7_pll_fit(8UL, 5000UL, &m, &n));    /* N would exceed 512 */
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
        CHECK(in >= 2UL * m && in <= 16UL * m);    /* reference 2..16 MHz */
        for (q = 4; q <= 16UL; q++) {
            if (ce_h7_pll_fit(in, 48UL * q, &m3, &n3)) {
                EQ(n3 * in, 48UL * q * m3);
                /* 2..16 MHz; only 5 and 25 MHz have no such reference for a VCO of 48 x Q
                   (192 is not a multiple of 25 or 5) and fall back to 1..2 MHz */
                CHECK(in >= m3 && in <= 16UL * m3);
                if (in != 5UL && in != 25UL)
                    CHECK(in >= 2UL * m3);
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
        /* rusEFI's jump width is 4 (NSJW field 3); cefi limits it to seg2 */
        EQ(v >> 25, seg2 - 1UL < 3UL ? seg2 - 1UL : 3UL);
    }
    t_mix_u32(v);
}

static void test_fdcan_timing(void)
{
    p_u32 v;
    unsigned i;
    static const p_u32 rates[] = { 800000UL, 20000UL, 40000UL, 300000UL };

    /* every rate of rusEFI's stm32_can.cpp table (the words as written there; the 666k
       one is CAN_NBTP_H7(7, 8, 12, 2)) */
    nbtp_case(33333UL, 0x06950C01UL);      /* CAN_NBTP_33 */
    nbtp_case(50000UL, 0x061F1F10UL);      /* CAN_NBTP_50 */
    nbtp_case(83333UL, 0x061F1803UL);      /* CAN_NBTP_83 */
    nbtp_case(100000UL, 0x061F1402UL);     /* CAN_NBTP_100: BRP 32, 25 quanta */
    nbtp_case(125000UL, 0x061F0F02UL);     /* CAN_NBTP_125 */
    nbtp_case(250000UL, 0x06130C01UL);     /* CAN_NBTP_250 */
    nbtp_case(500000UL, 0x06090C01UL);     /* CAN_NBTP_500 */
    nbtp_case(666666UL, 0x06070B01UL);     /* CAN_NBTP_666 */
    nbtp_case(1000000UL, 0x06040C01UL);    /* CAN_NBTP_1k0 */
    CHECK(ce_h7_fdcan_nbtp(80000000UL, 100300UL, &v));   /* near one of them: its word (jump width 3 = seg2) */
    EQ(v, 0x041F1402UL);
    CHECK(ce_h7_fdcan_nbtp(80000000UL, 99600UL, &v));
    EQ(v, 0x041F1402UL);
    CHECK(ce_h7_fdcan_nbtp(80000000UL, 500000UL, &v));
    EQ(v, 0x02090C01UL);                   /* rusEFI 0x06090C01 with the jump width 2 (seg2 is 2 quanta) */
    /* a rate not in the table falls back to the search (no rusEFI word to compare) */
    nbtp_case(200000UL, 0UL);
    nbtp_case(400000UL, 0UL);
    for (i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        if (ce_h7_fdcan_nbtp(80000000UL, rates[i], &v)) {
            EQ(80000000UL % (rates[i] * (((v >> 16) & 0x1FFUL) + 1UL)), 0UL);
            t_mix_u32(v);
        } else {
            t_mix_u32(0UL);
        }
    }
    /* every rate the tune can name (can_baudrate_e) is one of them */
    for (i = 0; i <= (unsigned)CE_CB_B1M; i++) {
        CHECK(ce_cb_bps((int)i) != 0UL && ce_h7_fdcan_nbtp(80000000UL, ce_cb_bps((int)i), &v));
        CHECK(80000000UL / ((((v >> 16) & 0x1FFUL) + 1UL) * (((v >> 8) & 0xFFUL) + (v & 0x7FUL) + 3UL)) == ce_cb_bps((int)i));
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

/* The tune store in 256-bit flash words (ce_store.h, ce_store2_map.fw 32; tests/test_store2.c has the
   32-bit one) against a model of the H7's flash: a word is programmed once after an erase, and a power
   cut can leave the word (or a sector half erased) in a state of its own:
     cut 0  the word was not begun
     cut 1  half programmed: it reads garbage (an ECC error; the platform ignores the bus fault)
     cut 2  it reads blank, but is not: programming it fails
   `silent`: programming a word that is not blank reports no error and leaves garbage. */
#define FS 1792u                 /* a small sector: the three pages, and room for one more save of page 2 or 3 */
#define FW 32u
#define FP 3
enum { W_BLANK, W_PROG, W_TORN };

static unsigned char fm[2][FS];
static unsigned char fst[2][FS / FW];
static long f_budget;                               /* operations until the power fails; < 0: no limit */
static int f_dead, f_cut, f_silent, f_errors, f_erases, f_open;

static void f_begin(void *ctx)
{
    (void)ctx;
    f_open = 1;
}

static void f_end(void *ctx)
{
    (void)ctx;
    f_open = 0;
}

/* 1: the operation may run; 0: the power is (or goes) off. *now: it goes off in this operation */
static int f_power(int *now)
{
    *now = 0;
    if (f_dead)
        return 0;
    if (f_budget == 0) {
        f_dead = *now = 1;
        return 0;
    }
    if (f_budget > 0)
        f_budget--;
    return 1;
}

static int f_erase(void *ctx, int s)
{
    int now, on = f_power(&now);

    (void)ctx;
    if (!f_open || s < 0 || s > 1)
        f_errors++;
    if (on || now) {
        memset(fm[s], 0xFF, f_cut == 1 && now ? FS / 2u : FS);
        memset(fst[s], W_BLANK, sizeof(fst[s]));
        if (now)                                    /* cut short: the second half is not erased yet, whatever it reads */
            memset(fst[s] + FS / FW / 2u, W_TORN, FS / FW / 2u);
        f_erases++;
    }
    return on;
}

static int f_fword(void *ctx, int s, size_t off, const p_u32 *w)
{
    int now, on = f_power(&now), k;
    unsigned char *p;

    (void)ctx;
    if (!f_open || s < 0 || s > 1 || off % FW != 0u || off + FW > FS) {
        f_errors++;
        return 0;
    }
    if (!on && (!now || f_cut == 0))
        return 0;
    p = fm[s] + off;
    if (fst[s][off / FW] == W_PROG)
        f_errors++;                                 /* a second programming of the same word: never */
    if (now) {
        if (f_cut == 1)
            for (k = 0; k < 32; k++)
                p[k] = (unsigned char)((w[k / 4] >> (8 * (k % 4))) ^ (k < 16 ? 0x24 : 0xFF));
        fst[s][off / FW] = W_TORN;
        return 0;
    }
    if (fst[s][off / FW] == W_TORN) {
        if (!f_silent)
            return 0;
        for (k = 0; k < 32; k++)
            p[k] = (unsigned char)(0x5A + k);
        return 1;
    }
    for (k = 0; k < 8; k++)
        p_store_u32le(p + 4 * k, w[k]);
    fst[s][off / FW] = W_PROG;
    return 1;
}

static const ce_store2_io fio = { 0, f_begin, f_end, f_erase, 0, f_fword };
static const ce_store2_map fmap = { { fm[0], fm[1] }, FS, FW };

static unsigned char fpg[FP][512];
static const size_t fplen[FP] = { 512, 256, 384 };

static void f_fill(int id, unsigned seed)
{
    size_t i;

    for (i = 0; i < fplen[id]; i++)
        fpg[id][i] = (unsigned char)(i * 7u + seed * 31u + (unsigned)id * 101u + (i >> 5));
}

static size_t f_len(void *ctx, int id)
{
    (void)ctx;
    return fplen[id];
}

static void f_read(void *ctx, int id, size_t off, unsigned char *buf, size_t n)
{
    (void)ctx;
    memcpy(buf, fpg[id] + off, n);
}

static const ce_store_src fsrc = { 0, f_len, f_read };

static int f_save(int id, unsigned seed)
{
    f_fill(id, seed);
    return ce_store2_save(&fmap, &fio, id, &fsrc);
}

static int f_has(int id, unsigned seed)
{
    size_t n = 0;
    const unsigned char *p = ce_store2_find(&fmap, id, &n);

    f_fill(id, seed);
    return p != 0 && n == fplen[id] && memcmp(p, fpg[id], n) == 0;
}

static void f_blank(void)
{
    memset(fm, 0xFF, sizeof(fm));
    memset(fst, W_BLANK, sizeof(fst));
    f_budget = -1;
    f_dead = f_cut = f_silent = f_erases = 0;
}

/* a power cut at every operation of a save of page id, in every way a word can be left: each page is its
   old or (the saved one) its new self, and the next save works */
static void flash_cuts(int full, int id)
{
    static unsigned char m0[2][FS], t0[2][FS / FW];
    long total, k;
    int cut, silent, p, ok, bad = 0;

    f_blank();
    for (p = 0; p < FP; p++)
        EQ(f_save(p, 1), 1);
    if (full)
        EQ(f_save(2, 1), 1);                        /* the next save of any page compacts */
    EQ(f_erases, 0);
    memcpy(m0, fm, sizeof(fm));
    memcpy(t0, fst, sizeof(fst));
    f_budget = 100000L;
    EQ(f_save(id, 9), 1);
    total = 100000L - f_budget;
    CHECK(f_has(id, 9));
    for (cut = 0; cut < 3; cut++)
        for (silent = 0; silent < 2; silent++)
            for (k = 0; k < total; k++) {
                f_blank();
                memcpy(fm, m0, sizeof(fm));
                memcpy(fst, t0, sizeof(fst));
                f_cut = cut;
                f_silent = silent;
                f_budget = k;
                ok = f_save(id, 9) == 0;            /* a save cut short never reports success */
                f_dead = 0;                         /* the power is back */
                f_budget = -1;
                for (p = 0; p < FP; p++)
                    ok = ok && (f_has(p, 1) || (p == id && f_has(p, 9)));
                ok = ok && f_save(id, 11) == 1 && f_has(id, 11);
                for (p = 0; p < FP; p++)
                    ok = ok && (p == id || f_has(p, 1));
                ok = ok && f_save((id + 1) % FP, 12) == 1 && f_has((id + 1) % FP, 12) && f_has(id, 11);
                if (!ok) {
                    bad++;
                    printf("  h7 store: cut %d of kind %d (silent %d), page %d, full %d\n", (int)k, cut, silent, id, full);
                }
            }
    EQ(bad, 0);
}

static void test_flash_store(void)
{
    size_t n = 0;
    const unsigned char *p;
    int i, k;

    /* where the records go: the sequence word has a flash word of its own, every record whole ones
       (12 bytes of framing: 512 + 12 bytes take 544, 256 + 12 take 288) */
    f_blank();
    CHECK(ce_store2_find(&fmap, 0, &n) == 0);
    EQ(ce_store2_active(&fmap), -1);
    EQ(f_save(0, 1), 1);
    EQ(f_save(1, 1), 1);
    EQ(f_save(2, 1), 1);
    EQ(ce_store2_active(&fmap), 0);
    p = ce_store2_find(&fmap, 0, &n);
    CHECK(p == fm[0] + 32 + 8 && n == 512u);
    p = ce_store2_find(&fmap, 1, &n);
    CHECK(p == fm[0] + 32 + 544 + 8 && n == 256u);
    p = ce_store2_find(&fmap, 2, &n);
    CHECK(p == fm[0] + 32 + 544 + 288 + 8 && n == 384u);
    EQ(f_erases, 0);
    /* many saves: the newest of every page stays, the sectors take turns, no word is programmed twice */
    for (i = 2; i < 40; i++) {
        EQ(f_save(i % FP, (unsigned)i), 1);
        for (k = 0; k < FP; k++) {
            int v = i - (i - k + FP) % FP;

            CHECK(f_has(k, v >= 2 ? (unsigned)v : 1u));
        }
    }
    CHECK(f_erases > 5);
    t_mix_u32((p_u32)f_erases);
    for (i = 0; i < FP; i++) {
        flash_cuts(0, i);
        flash_cuts(1, i);
    }
    /* a flash word wider than the store knows, or not of whole 32-bit words, is refused */
    {
        ce_store2_map m = fmap;

        f_blank();
        m.fw = 64;
        EQ(ce_store2_save(&m, &fio, 0, &fsrc), 0);
        m.fw = 10;
        EQ(ce_store2_save(&m, &fio, 0, &fsrc), 0);
    }
    EQ(f_errors, 0);
}

void test_h7(void)
{
    test_pll();
    test_fdcan_timing();
    test_fdcan_element();
    test_flash_store();
}
