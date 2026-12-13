/* test_tle8888.c - the TLE8888 driver against an emulated chip (universal C).
 * rusEFI has no unit test for tle8888.cpp (unit_tests/tests/test_gpio*.cpp cover the gpio
 * chip framework only), so the expected SPI frames below are derived by hand from
 * tle8888.cpp at 4185dc5: the register map of its "SPI communication helpers", the
 * sequences of chip_init(), update_output(), update_status_and_diag(), wd_feed(), and the
 * data bytes computed from the microRusEFI board config (smart_gpio.cpp tle8888_cfg). */
#include <string.h>
#include "t.h"
#include "ce_tle8888.h"
#include "ce_cfg.h"
#include "ce_chipdiag.h"

#define LOGMAX 8192

/* independent of the driver: CMD_W / CMD_R of tle8888.cpp */
#define TW(a, d) ((p_u16)(1u | ((unsigned)(a) << 1) | ((unsigned)(d) << 8)))
#define TR(a)    ((p_u16)((unsigned)(a) << 1))

static const p_u8 resp_tab[16][4] = {
    {0xFF, 0x0F, 0xF0, 0x00}, {0xB0, 0x40, 0xBF, 0x4F}, {0xE9, 0x19, 0xE6, 0x16},
    {0xA6, 0x56, 0xA9, 0x59}, {0x75, 0x85, 0x7A, 0x8A}, {0x3A, 0xCA, 0x35, 0xC5},
    {0x63, 0x93, 0x6C, 0x9C}, {0x2C, 0xDC, 0x23, 0xD3}, {0xD2, 0x22, 0xDD, 0x2D},
    {0x9D, 0x6D, 0x92, 0x62}, {0xC4, 0x34, 0xCB, 0x3B}, {0x8B, 0x7B, 0x84, 0x74},
    {0x58, 0xA8, 0x57, 0xA7}, {0x17, 0xE7, 0x18, 0xE8}, {0x4E, 0xBE, 0x41, 0xB1},
    {0x01, 0xF1, 0x0E, 0xFE}
};

typedef struct {
    p_u32 now;                  /* the test clock, us */
    p_u8 regs[128];
    int sel_valid;
    p_u8 sel;
    p_u16 log[LOGMAX];
    p_u32 logt[LOGMAX];
    int nlog;
    /* watchdogs */
    p_u8 q, respc;
    int wwd_err, fwd_err, tec;
    p_u32 wwd_last;
    int wwd_have;
    int wwd_services, fwd_ok;
    p_u32 wwd_min, wwd_max;
    /* injection */
    int inject_reg;             /* answer once with this register's address */
    /* gpio */
    int gpio[16];
    int gpio_out[16];
    int gpio_sets;
} emu_t;

static emu_t E;

static void zero(void *p, size_t n)
{
    unsigned char *b = (unsigned char *)p;
    size_t i;

    for (i = 0; i < n; i++) {
        b[i] = 0;
    }
}

static p_u8 emu_content(p_u8 reg)
{
    switch (reg) {
    case 0x38: return (p_u8)(E.q | (E.respc << 4));
    case 0x36: return (p_u8)E.wwd_err;
    case 0x37: return (p_u8)E.fwd_err;
    case 0x39: return (p_u8)E.tec;
    default: return E.regs[reg];
    }
}

static p_u16 emu_spi(void *ctx, p_u16 tx)
{
    p_u16 rx = 0;
    p_u8 reg = (p_u8)((tx >> 1) & 0x7f);
    p_u8 d = (p_u8)(tx >> 8);

    (void)ctx;
    if (E.sel_valid) {
        rx = (p_u16)((unsigned)E.sel << 1 | (unsigned)emu_content(E.sel) << 8);
    }
    if (E.inject_reg >= 0) {
        rx = (p_u16)((unsigned)E.inject_reg << 1 | (unsigned)E.regs[E.inject_reg] << 8);
        E.inject_reg = -1;
    }
    if (E.nlog < LOGMAX) {
        E.log[E.nlog] = tx;
        E.logt[E.nlog] = E.now;
        E.nlog++;
    }
    if ((tx & 1u) != 0) {
        if (reg == 0x1a && d == 3) {
            /* software reset: registers to reset values */
            int i;
            for (i = 0; i < 128; i++) {
                if (i < 0x20 || i >= 0x40) {
                    E.regs[i] = 0;
                }
            }
        } else if (reg == 0x15 && d == 3) {
            p_u32 dt = E.now - E.wwd_last;
            if (E.wwd_have) {
                if (dt < 100800u || dt > 113600u) {
                    E.wwd_err++;
                    E.tec++;
                }
                if (dt < E.wwd_min) {
                    E.wwd_min = dt;
                }
                if (dt > E.wwd_max) {
                    E.wwd_max = dt;
                }
            }
            E.wwd_have = 1;
            E.wwd_last = E.now;
            E.wwd_services++;
        } else if (reg == 0x16 || reg == 0x17) {
            p_u8 want = resp_tab[E.q][3 - E.respc];
            if (d == want && ((reg == 0x16 && E.respc != 0) || (reg == 0x17 && E.respc == 0))) {
                E.fwd_ok++;
                if (E.respc == 0) {
                    E.q = (p_u8)((E.q + 1) & 15);
                    E.respc = 3;
                } else {
                    E.respc--;
                }
            } else {
                E.fwd_err++;
                E.tec++;
            }
        } else {
            E.regs[reg] = d;
        }
    }
    E.sel = reg;
    E.sel_valid = 1;
    return rx;
}

static void emu_gpio_out(void *ctx, int id)
{
    (void)ctx;
    E.gpio_out[id] = 1;
}

static void emu_gpio_set(void *ctx, int id, int level)
{
    (void)ctx;
    E.gpio[id] = level;
    E.gpio_sets++;
}

/* the tune the driver reads its four settings from: the factory tune (rusEFI's defaults) */
static ce_cfg T;

static void tune_reset(void)
{
    ce_cfg_defaults(&T);
}

static const ce_tle8888_hw hw = { 0, emu_spi, emu_gpio_out, emu_gpio_set, 0, 0 };

static void emu_reset(void)
{
    int i;
    unsigned char *p = (unsigned char *)&E;
    for (i = 0; i < (int)sizeof(E); i++) {
        p[i] = 0;
    }
    E.q = 5;
    E.respc = 3;
    E.inject_reg = -1;
    E.wwd_min = 0xffffffffu;
}

/* run the driver with a loop of `step_us`, for `us` */
static void run(ce_tle8888 *c, p_u32 us, p_u32 step_us)
{
    p_u32 end = E.now + us;

    while (E.now < end) {
        E.now += step_us;
        ce_tle8888_step(c, E.now);
    }
}

static int log_is(const p_u16 *want, int n, int from)
{
    int i;
    for (i = 0; i < n; i++) {
        if (from + i >= E.nlog || E.log[from + i] != want[i]) {
            printf("  frame %d: got %04x want %04x\n", from + i,
                   from + i < E.nlog ? (unsigned)E.log[from + i] : 0u, (unsigned)want[i]);
            return 0;
        }
    }
    return 1;
}

static int count_frame(p_u16 f, int from)
{
    int i, n = 0;

    for (i = from; i < E.nlog; i++) {
        if (E.log[i] == f) {
            n++;
        }
    }
    return n;
}

/* the first iteration of a microRusEFI style config, all 55 frames */
static void first_iteration(p_u16 *w, int *n)
{
    int k = 0;
    unsigned i;
    /* update_output(): bridge config, CONT0..3, CMD0 */
    w[k++] = TW(0x46, 0x00); w[k++] = TW(0x7b, 0); w[k++] = TW(0x7c, 0);
    w[k++] = TW(0x7d, 0); w[k++] = TW(0x7e, 0); w[k++] = TW(0x01, 0);
    /* wwd_feed() */
    w[k++] = TW(0x15, 0x03);
    /* fwd_feed(): FWDStat1, WDDiag, answer for question 5, respc 3: table[5][0] = 0x3A */
    w[k++] = TR(0x38); w[k++] = TR(0x2e); w[k++] = TW(0x16, 0x3a);
    /* WWDStat, FWDStat0, TECStat x2, then wd_get_status(): WDDiag x2 */
    w[k++] = TR(0x36); w[k++] = TR(0x37); w[k++] = TR(0x39); w[k++] = TR(0x39);
    w[k++] = TR(0x2e); w[k++] = TR(0x2e);
    /* chip_init(): unlock, INCONFIG0..3 (25-1-4 = 20 is unused here: IN9..12 on OUT5, 6,
     * 21, 22 -> 0, 1, 16, 17) */
    w[k++] = TW(0x1e, 0x01);
    w[k++] = TW(0x53, 0); w[k++] = TW(0x54, 1); w[k++] = TW(0x55, 16); w[k++] = TW(0x56, 17);
    w[k++] = TW(0x40, 0xaa); w[k++] = TW(0x41, 0x2a); w[k++] = TW(0x42, 0x00);
    w[k++] = TW(0x43, 0x20); w[k++] = TW(0x44, 0x2a); w[k++] = TW(0x45, 0x2a);
    /* OE = 0x0fffffff, DD = INJ1..4 + OUT5, OUT6 + OUT21, OUT22 = 0x0030003f */
    w[k++] = TW(0x5b, 0xff); w[k++] = TW(0x57, 0x3f);
    w[k++] = TW(0x5c, 0xff); w[k++] = TW(0x58, 0x00);
    w[k++] = TW(0x5d, 0xff); w[k++] = TW(0x59, 0x30);
    w[k++] = TW(0x5e, 0x0f); w[k++] = TW(0x5a, 0x00);
    w[k++] = TW(0x4a, 0x00);        /* VRSCONFIG(1): mode Auto */
    w[k++] = TW(0x1c, 0x02);        /* OE set */
    /* update_output() again */
    w[k++] = TW(0x46, 0x00); w[k++] = TW(0x7b, 0); w[k++] = TW(0x7c, 0);
    w[k++] = TW(0x7d, 0); w[k++] = TW(0x7e, 0); w[k++] = TW(0x01, 0);
    /* update_status_and_diag() */
    for (i = 0x25; i <= 0x29; i++) {
        w[k++] = TR(i);
    }
    w[k++] = TR(0x2a); w[k++] = TR(0x2b); w[k++] = TR(0x2c); w[k++] = TR(0x2d);
    w[k++] = TR(0x34); w[k++] = TR(0x35); w[k++] = TR(0x35);
    *n = k;
}

static void test_frames(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    p_u16 want[80];
    int n, i;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    cfg.burst = 64;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), -1);   /* second init refused */
    EQ(c.drv, CE_TLE8888_WAIT_INIT);

    /* nothing before the first step; then exactly the reset frame */
    EQ(E.nlog, 0);
    run(&c, 1000, 1000);
    EQ(E.nlog, 1);
    EQ(E.log[0], 0x0335);       /* CMD_SR = W(0x1a, 0x03) */
    EQ(c.drv, CE_TLE8888_WAIT_INIT);
    /* the 3 ms wait of chip_reset() */
    run(&c, 1000, 1000);
    EQ(E.nlog, 1);
    EQ(ce_tle8888_next_us(&c, E.now), 2000);    /* reset frame at 1 ms, now 2 ms */
    run(&c, 1000, 1000);
    EQ(E.nlog, 1);
    EQ(c.drv, CE_TLE8888_WAIT_INIT);
    run(&c, 1000, 1000);        /* t = 4 ms: 3 ms since the reset frame at 1 ms */
    EQ(c.drv, CE_TLE8888_READY);

    first_iteration(want, &n);
    EQ(n, 55);
    EQ(E.nlog, 1 + n);
    CHECK(log_is(want, n, 1));
    /* pins: direct gpios low, IGN_EN and INJ_EN high after a good init */
    EQ(E.gpio_out[CE_TLE8888_GPIO_IGN_EN], 1);
    EQ(E.gpio[CE_TLE8888_GPIO_IGN_EN], 1);
    EQ(E.gpio[CE_TLE8888_GPIO_INJ_EN], 1);
    EQ(E.gpio_out[CE_TLE8888_GPIO_RESET], 0);
    EQ(E.gpio_out[CE_TLE8888_GPIO_DIRECT(0)], 1);
    EQ(E.gpio_out[CE_TLE8888_GPIO_DIRECT(4)], 0);       /* IGN1 not wired */
    EQ(E.gpio_out[CE_TLE8888_GPIO_DIRECT(8)], 1);
    EQ(c.init_cnt, 1);
    EQ(c.wd_happy, 1);
    EQ(c.por_cnt + c.wdr_cnt + c.comfe_cnt, 0);
    for (i = 0; i < n; i++) {
        t_mix_u32(want[i]);
    }
    /* the chip's registers as written */
    EQ(E.regs[0x5e], 0x0f);
    EQ(E.regs[0x59], 0x30);
    EQ(E.regs[0x1c], 0x02);
}

/* frames and their order are the same whatever the burst size (bursts under the minimum are
 * raised to it); the watchdog is never violated at any burst */
static void test_burst(void)
{
    static ce_tle8888 c1, c2;
    static p_u16 log1[LOGMAX];
    static p_u32 logt1[LOGMAX];
    static const int bursts[] = {1, 4, 8, 16, 64};
    ce_tle8888_cfg cfg1, cfg2;
    int i, b, n1;

    emu_reset();
    ce_tle8888_defaults(&cfg1);
    tune_reset();
    cfg1.burst = 8;
    EQ(ce_tle8888_init(&c1, &cfg1, &hw, &T, 0), 0);
    run(&c1, 200000, 1000);
    EQ(c1.drv, CE_TLE8888_READY);
    n1 = E.nlog;
    for (i = 0; i < n1; i++) {
        log1[i] = E.log[i];
        logt1[i] = E.logt[i];
    }
    for (b = 0; b < 5; b++) {
        emu_reset();
        ce_tle8888_defaults(&cfg2);
    tune_reset();
        cfg2.burst = (p_u8)bursts[b];
        c2.drv = CE_TLE8888_DISABLED;
        EQ(ce_tle8888_init(&c2, &cfg2, &hw, &T, 0), 0);
        run(&c2, 200000, 1000);
        /* bursts 1..8 all run as 8: the whole 200 ms log is identical. Larger bursts fit
         * more iterations in the same time (more diag frames), so only the init prefix
         * is the same. */
        if (bursts[b] <= CE_TLE8888_MIN_BURST) {
            EQ(E.nlog, n1);
            for (i = 0; i < n1 && i < E.nlog; i++) {
                if (logt1[i] != E.logt[i]) {
                    printf("  burst %d: frame %d at %u, burst 8 at %u\n", bursts[b], i,
                           (unsigned)E.logt[i], (unsigned)logt1[i]);
                }
                EQ(logt1[i], E.logt[i]);
                EQ(log1[i], E.log[i]);
            }
        }
        for (i = 0; i < 56 && i < n1 && i < E.nlog; i++) {
            if (log1[i] != E.log[i]) {
                printf("  burst %d: frame %d differs\n", bursts[b], i);
            }
            EQ(log1[i], E.log[i]);
        }
        EQ(E.wwd_err, 0);
        EQ(c2.wwd_window_viol, 0);
    }
}

/* a jittered loop and re-init storms must never break the window watchdog */
static void jitter_run(p_u32 period, int burst)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    p_u32 end;
    int n = 0;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    cfg.burst = (p_u8)burst;
    c.drv = CE_TLE8888_DISABLED;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    end = 5000000u;
    while (E.now < end) {
        E.now += period;
        if (++n % 50 == 0) {
            ce_tle8888_req_init(&c);
        }
        if (n % 7 == 0) {
            ce_tle8888_write(&c, 13, (n / 7) & 1);  /* SPI output traffic */
        }
        ce_tle8888_step(&c, E.now);
    }
    EQ(E.wwd_err, 0);
    EQ(c.wwd_window_viol, 0);
    EQ(c.wwd_err_cnt, 0);
}

/* Adversarial: the loop period is a deterministic LCG 1000..1199 us, and whenever the WWD
 * deadline is 0..1500 us away a re-init request and an SPI write land on that step, so a
 * heavy iteration (init + output + diag) starts right before the deadline; other steps get
 * random re-init requests and writes. 60 s. */
static void jitter_adversarial(int burst, int verbose, p_u32 seed)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    p_u32 end = 60000000u;
    p_u32 r = seed;
    int hits = 0;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    cfg.burst = (p_u8)burst;
    ce_cfg_bit_set(&T, CE_BI_verboseTLE8888, (verbose != 0));
    c.drv = CE_TLE8888_DISABLED;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    while (E.now < end) {
        p_u32 ahead;

        r = r * 1664525u + 1013904223u;
        E.now += 1000u + ((r >> 16) % 200u);
        ahead = c.wwd_ts - E.now;
        if (c.wwd_have_last && ahead > 0u && ahead < 1500u) {
            ce_tle8888_req_init(&c);
            ce_tle8888_write(&c, 13, (int)((r >> 8) & 1u));
            hits++;
            if (verbose) {
                ce_tle8888_request_dump(&c);
            }
        } else {
            if (((r >> 4) % 40u) == 0u) {
                ce_tle8888_req_init(&c);
            }
            if (((r >> 12) % 3u) == 0u) {
                ce_tle8888_write(&c, 13, (int)((r >> 20) & 1u));
            }
            if (verbose && ((r >> 6) % 100u) == 0u) {
                ce_tle8888_request_dump(&c);
            }
        }
        ce_tle8888_step(&c, E.now);
    }
    CHECK(hits > 400);                  /* the adversarial step really happened */
    CHECK(E.wwd_services > 500);
    EQ(E.wwd_err, 0);
    EQ(c.wwd_window_viol, 0);
    EQ(c.wwd_err_cnt, 0);
    EQ(c.fwd_err_cnt, 0);
    EQ(E.fwd_err, 0);
    if (c.wwd_interval_us > 113600u || E.wwd_max > 113600u) {
        printf("  burst %d verbose %d: longest WWD interval %u\n", burst, verbose,
               (unsigned)E.wwd_max);
    }
}

static void test_wwd_adversarial(void)
{
    jitter_adversarial(0, 0, 1);
    jitter_adversarial(CE_TLE8888_MIN_BURST, 0, 2);
    jitter_adversarial(0, 1, 3);
    jitter_adversarial(CE_TLE8888_MIN_BURST, 1, 4);
    jitter_adversarial(16, 1, 5);
}

static void test_wwd_jitter(void)
{
    jitter_run(1003, 0);
    jitter_run(997, 0);
    jitter_run(1003, 16);
    jitter_run(1000, 4);
    jitter_run(1000, 1);
}

static void test_write_before_init(void)
{
    static ce_tle8888 z;

    EQ(ce_tle8888_write(&z, 3, 1), -1);
}

static void test_watchdog(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;

    /* 1 kHz loop, 2 s */
    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 2000000, 1000);
    EQ(E.wwd_err, 0);
    EQ(E.fwd_err, 0);
    EQ(E.tec, 0);
    CHECK(E.wwd_services >= 18);
    CHECK(E.wwd_services <= 19);
    EQ(E.wwd_min, 107000);          /* WWD_PERIOD_MS: 107 ms ticks */
    EQ(E.wwd_max, 107000);
    EQ(c.wwd_interval_us, 107000);
    EQ(c.wwd_window_viol, 0);
    CHECK(E.fwd_ok >= 95);          /* every 20 ms */
    CHECK(E.q != 5);                /* the chip's question moved on */
    EQ(c.wd_happy, 1);
    EQ(c.wwd_err_cnt, 0);
    EQ(c.fwd_err_cnt, 0);
    EQ(c.init_cnt, 1);              /* never re-inited */
    t_mix_u32((p_u32)E.wwd_services);
    t_mix_u32((p_u32)E.fwd_ok);
    t_mix_u32((p_u32)E.nlog);
    t_mix_u32(E.q);

    /* a 5 ms loop still lands inside the 12.8 ms open window (110 ms) */
    emu_reset();
    EQ(c.drv, CE_TLE8888_READY);
    ce_tle8888_deinit(&c);
    EQ(c.drv, CE_TLE8888_DISABLED);
    cfg.burst = 64;                 /* a slow loop needs the whole iteration at once */
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 2000000, 5000);
    EQ(E.wwd_err, 0);
    EQ(E.fwd_err, 0);
    EQ(E.wwd_min, 110000);
    EQ(c.wwd_window_viol, 0);

    /* a 40 ms stall (a long interrupt or a flash erase) misses the open window: the chip
     * counts it, the driver sees the watchdog unhappy */
    emu_reset();
    ce_tle8888_deinit(&c);
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 538000, 1000);          /* services were at 4, 111, ..., 432, 539 ms */
    EQ(c.wd_happy, 1);
    E.now += 40000;                 /* nothing runs: the 539 ms service is late */
    run(&c, 300000, 1000);
    EQ(E.wwd_err, 1);
    EQ(c.wwd_window_viol, 1);
    EQ(c.wwd_err_cnt, 1);
    EQ(c.tot_err_cnt, 1);
    EQ(c.wd_happy, 0);
    /* and keeps feeding afterwards */
    EQ(E.wwd_err, 1);
    EQ(E.fwd_err, 0);
}

/* watchdog reset flags make the loop body bail out (WDDiag & 0x70) */
static void test_wd_reset(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    int n0, i;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 300000, 1000);
    E.regs[0x2e] = 0x10;            /* reset caused by WWD */
    run(&c, 150000, 1000);
    EQ(c.wd_diag, 0x10);
    n0 = E.nlog;
    run(&c, 50000, 1000);
    CHECK(E.nlog > n0);
    /* after the status check that found the flag the loop body ends: the next frame is
     * the next iteration's output update, never the diagnostics or an init */
    {
        int pairs = 0;
        for (i = n0; i + 2 < E.nlog; i++) {
            if (E.log[i] == TR(0x2e) && E.log[i + 1] == TR(0x2e)) {
                pairs++;
                EQ(E.log[i + 2], TW(0x46, 0));
            }
        }
        CHECK(pairs >= 2);
    }
    E.regs[0x2e] = 0x01;            /* some error in the watchdog handling: carries on */
    run(&c, 150000, 1000);
    EQ(c.wd_diag, 0x01);
    EQ(count_frame(TW(0x1e, 1), n0), 0);
}

static void test_outputs(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    p_u16 want[6];
    int n0;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    cfg.burst = 64;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 100000, 1000);
    n0 = E.nlog;

    /* a direct driven output (INJ1 = OUT1 on IN1) is a gpio write, no SPI */
    EQ(ce_tle8888_write(&c, 0, 1), 0);
    EQ(E.gpio[CE_TLE8888_GPIO_DIRECT(0)], 1);
    EQ(ce_tle8888_write(&c, 0, 0), 0);
    EQ(E.gpio[CE_TLE8888_GPIO_DIRECT(0)], 0);
    /* OUT5 on IN9, OUT22 on IN12 */
    EQ(ce_tle8888_write(&c, 4, 1), 0);
    EQ(E.gpio[CE_TLE8888_GPIO_DIRECT(8)], 1);
    EQ(ce_tle8888_write(&c, 21, 1), 0);
    EQ(E.gpio[CE_TLE8888_GPIO_DIRECT(11)], 1);
    EQ(ce_tle8888_write(&c, 21, 0), 0);
    EQ(ce_tle8888_write(&c, 4, 0), 0);
    /* direct outputs need no SPI wake and no CONT/output frames */
    EQ(c.wake, 0);
    n0 = E.nlog;
    run(&c, 5000, 1000);
    {
        int k, bad = 0;
        for (k = n0; k < E.nlog; k++) {
            p_u8 a = (p_u8)((E.log[k] >> 1) & 0x7fu);   /* register address, if a write */
            if ((E.log[k] & 1u) != 0 && a >= 0x7b && a <= 0x7e && (E.log[k] >> 8) != 0) {
                bad++;
            }
        }
        EQ(bad, 0);
    }

    /* OUT14 (index 13) goes over SPI and wakes the driver */
    n0 = E.nlog;
    EQ(ce_tle8888_write(&c, 13, 1), 0);
    EQ(ce_tle8888_next_us(&c, E.now), 0);
    EQ(ce_tle8888_read(&c, 13), 0);     /* not sent yet */
    run(&c, 1000, 1000);
    want[0] = TW(0x46, 0); want[1] = TW(0x7b, 0); want[2] = TW(0x7c, 0x20);
    want[3] = TW(0x7d, 0); want[4] = TW(0x7e, 0); want[5] = TW(0x01, 0);
    CHECK(log_is(want, 6, n0));
    EQ(ce_tle8888_read(&c, 13), 1);
    EQ(E.regs[0x7c], 0x20);
    /* an IGN pin that is not wired direct (IGN1 = index 24): SPI, CONT3 bit 0 */
    n0 = E.nlog;
    EQ(ce_tle8888_write(&c, 24, 1), 0);
    run(&c, 1000, 1000);
    want[2] = TW(0x7c, 0x20); want[4] = TW(0x7e, 0x01);
    CHECK(log_is(want, 6, n0));

    /* out of range */
    EQ(ce_tle8888_write(&c, CE_TLE8888_OUTPUTS, 1), -1);
    EQ(ce_tle8888_read(&c, CE_TLE8888_SIGNALS), -1);
    EQ(ce_tle8888_set_pad_mode(&c, CE_TLE8888_SIGNALS), -1);

    /* main relay: automatic until someone asks for the pin, then CMD0 = MRSE | MRON */
    n0 = E.nlog;
    EQ(ce_tle8888_set_pad_mode(&c, CE_TLE8888_OUTPUT_MR), 0);
    EQ(ce_tle8888_write(&c, CE_TLE8888_OUTPUT_MR, 1), 0);
    run(&c, 1000, 1000);
    want[0] = TW(0x46, 0); want[1] = TW(0x7b, 0); want[2] = TW(0x7c, 0x20);
    want[3] = TW(0x7d, 0); want[4] = TW(0x7e, 0x11); want[5] = TW(0x01, 0x03);
    CHECK(log_is(want, 6, n0));
    EQ(ce_tle8888_write(&c, CE_TLE8888_OUTPUT_MR, 0), 0);
    n0 = E.nlog;
    run(&c, 1000, 1000);
    want[4] = TW(0x7e, 0x01); want[5] = TW(0x01, 0x01);
    CHECK(log_is(want, 6, n0));
}

static void test_t88_stepper(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    p_u16 want[6];
    int n0;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    ce_cfg_bit_set(&T, CE_BI_useTLE8888_stepper, 1);
    cfg.burst = 64;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 100000, 1000);
    /* OUT21, OUT22 stay on SPI: no direct drive for them; DD = 0x3f only, OE all */
    EQ(E.regs[0x59], 0x00);
    EQ(E.regs[0x5d], 0xff);
    EQ(E.regs[0x57], 0x3f);
    EQ(E.gpio_out[CE_TLE8888_GPIO_DIRECT(10)], 0);
    EQ(E.gpio_out[CE_TLE8888_GPIO_DIRECT(11)], 0);
    /* push-pull bridge outputs always enabled; all low = high-side mode (BRICONFIG 0x55) */
    n0 = E.nlog;
    EQ(ce_tle8888_write(&c, 0, 1), 0);
    EQ(ce_tle8888_write(&c, 13, 0), 0);
    run(&c, 1000, 1000);
    want[0] = TW(0x46, 0x55); want[1] = TW(0x7b, 0); want[2] = TW(0x7c, 0);
    want[3] = TW(0x7d, 0xf0); want[4] = TW(0x7e, 0); want[5] = TW(0x01, 0);
    CHECK(log_is(want, 6, n0));
    /* OUT21 on = low-side: its bit leaves BRICONFIG */
    n0 = E.nlog;
    EQ(ce_tle8888_write(&c, 20, 1), 0);
    run(&c, 1000, 1000);
    want[0] = TW(0x46, 0x54); want[3] = TW(0x7d, 0xf0);
    CHECK(log_is(want, 6, n0));
}

static void test_diag(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    unsigned i;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    E.regs[0x25] = 0xe4;        /* OUT1 ok, OUT2 short to bat, OUT3 open, OUT4 short to gnd */
    E.regs[0x26] = 0x41;        /* OUT5 short to bat; OUT8 (bits 7:6) short to bat */
    E.regs[0x27] = 0x08;        /* OUT10 open */
    E.regs[0x28] = 0x27;        /* OUT13 short to bat?? bits 1:0 = 3 -> gnd; OUT15 (7:6)... */
    E.regs[0x29] = 0x02;        /* OUT17 */
    E.regs[0x2a] = 0x02;        /* PPOV: OUT9 (bit 1) overvoltage */
    E.regs[0x2b] = 0x0e;        /* half bridges: OUT21 ok, OUT22 short to bat, OUT23 open?? */
    E.regs[0x2c] = 0x11;        /* OUT21 overcurrent, OUT21/22 overtemp */
    E.regs[0x2d] = 0xc9;        /* IGN1 short bat, IGN2 ok... */
    E.regs[0x34] = 0x0b;        /* MR, WAKE, KEY */
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    /* no diagnostics yet: driver off */
    EQ(ce_tle8888_get_diag(&c, 0, E.now), CE_PIN_DRIVER_OFF);
    run(&c, 100000, 1000);

    EQ(ce_tle8888_get_diag(&c, 0, E.now), CE_PIN_OK);
    EQ(ce_tle8888_get_diag(&c, 1, E.now), CE_PIN_SHORT_TO_BAT | CE_PIN_DRIVER_OVERTEMP);
    EQ(ce_tle8888_get_diag(&c, 2, E.now), CE_PIN_OPEN);
    EQ(ce_tle8888_get_diag(&c, 3, E.now), CE_PIN_SHORT_TO_GND);
    EQ(ce_tle8888_get_diag(&c, 4, E.now), CE_PIN_SHORT_TO_BAT | CE_PIN_DRIVER_OVERTEMP);
    EQ(ce_tle8888_get_diag(&c, 5, E.now), CE_PIN_OK);
    EQ(ce_tle8888_get_diag(&c, 7, E.now), CE_PIN_SHORT_TO_BAT);      /* OUT8, no overtemp */
    EQ(ce_tle8888_get_diag(&c, 8, E.now), CE_PIN_SHORT_TO_BAT);      /* OUT9: PPOV bit 1 */
    EQ(ce_tle8888_get_diag(&c, 9, E.now), CE_PIN_OPEN);              /* OUT10 */
    EQ(ce_tle8888_get_diag(&c, 12, E.now), CE_PIN_SHORT_TO_GND);     /* OUT13: bits 1:0 = 3 */
    /* 0x28 = 0b00100111: OUT14 = bits 3:2 = 01 (bat + overtemp), OUT15 = bits 5:4 = 10 */
    EQ(ce_tle8888_get_diag(&c, 13, E.now), CE_PIN_SHORT_TO_BAT | CE_PIN_DRIVER_OVERTEMP);
    EQ(ce_tle8888_get_diag(&c, 14, E.now), CE_PIN_OPEN);
    EQ(ce_tle8888_get_diag(&c, 15, E.now), CE_PIN_OK);
    /* half bridges: 0x2b = 0b00001110: OUT21 open, OUT22 short to gnd; 0x2c bit 4 =
     * overtemp for OUT21/22, bit 0 = overcurrent OUT21 */
    EQ(ce_tle8888_get_diag(&c, 20, E.now), CE_PIN_OPEN | CE_PIN_OVERLOAD | CE_PIN_DRIVER_OVERTEMP);
    EQ(ce_tle8888_get_diag(&c, 21, E.now), CE_PIN_SHORT_TO_GND | CE_PIN_DRIVER_OVERTEMP);
    EQ(ce_tle8888_get_diag(&c, 22, E.now), CE_PIN_OK);
    /* 0x2d = 0b11001001 */
    EQ(ce_tle8888_get_diag(&c, 24, E.now), CE_PIN_SHORT_TO_BAT | CE_PIN_DRIVER_OVERTEMP);
    EQ(ce_tle8888_get_diag(&c, 25, E.now), CE_PIN_OPEN);
    EQ(ce_tle8888_get_diag(&c, 27, E.now), CE_PIN_SHORT_TO_GND);
    EQ(ce_tle8888_get_diag(&c, 28, E.now), CE_PIN_OK);               /* MR */
    EQ(ce_tle8888_get_diag(&c, 29, E.now), CE_PIN_OK);               /* KEY */
    EQ(ce_tle8888_get_diag(&c, 31, E.now), CE_PIN_UNKNOWN);
    for (i = 0; i < CE_TLE8888_SIGNALS; i++) {
        t_mix_u32(ce_tle8888_get_diag(&c, i, E.now));
    }
    /* status */
    EQ(ce_tle8888_read(&c, CE_TLE8888_OUTPUT_MR), 1);
    EQ(ce_tle8888_read(&c, CE_TLE8888_INPUT_KEY), 1);
    EQ(ce_tle8888_read(&c, CE_TLE8888_INPUT_WAKE), 1);
    /* 500 ms without an answer */
    EQ(ce_tle8888_get_diag(&c, 0, E.now + 400000), CE_PIN_OK);
    EQ(ce_tle8888_get_diag(&c, 0, E.now + 600000), CE_PIN_DRIVER_OFF);
}

static void test_reinit(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    int n0;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 100000, 1000);
    EQ(c.init_cnt, 1);

    /* power on reset: the chip answers with OpStat0 instead of the register asked */
    E.inject_reg = 0x34;
    run(&c, 100000, 1000);
    EQ(c.por_cnt, 1);
    EQ(c.init_cnt, 2);
    /* watchdog reset: FWDStat1 */
    E.inject_reg = 0x38;
    run(&c, 100000, 1000);
    EQ(c.wdr_cnt, 1);
    EQ(c.init_cnt, 3);
    /* invalid frame: Diag0 */
    E.inject_reg = 0x20;
    run(&c, 100000, 1000);
    EQ(c.comfe_cnt, 1);
    EQ(c.init_cnt, 4);

    /* TS command "reset TLE8888" */
    ce_tle8888_req_init(&c);
    EQ(c.init_req_cnt, 1);
    run(&c, 20000, 1000);
    EQ(c.init_cnt, 5);

    /* the cranking hack: on in rusEFI's defaults (default_cranking.cpp), the tune's flag turns it off */
    ce_cfg_bit_set(&T, CE_BI_useTLE8888_cranking_hack, 0);
    ce_tle8888_cranking_hack(&c, E.now, 1);
    EQ(c.init_req_cnt, 1);
    ce_cfg_bit_set(&T, CE_BI_useTLE8888_cranking_hack, 1);
    ce_tle8888_cranking_hack(&c, E.now, 0);
    EQ(c.init_req_cnt, 1);
    ce_tle8888_cranking_hack(&c, E.now, 1);
    EQ(c.init_req_cnt, 2);
    ce_tle8888_cranking_hack(&c, E.now + 200000, 1);
    EQ(c.init_req_cnt, 2);
    ce_tle8888_cranking_hack(&c, E.now + 301000, 1);
    EQ(c.init_req_cnt, 3);
    run(&c, 20000, 1000);
    n0 = c.init_cnt;
    EQ(n0, 6);
}

static void test_cfg_errors(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;

    /* two inputs on the same output */
    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    cfg.direct_map[1] = 5;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 10000, 1000);
    EQ(c.drv, CE_TLE8888_FAILED);
    EQ(E.nlog, 1);                  /* only the reset frame: no init, nothing enabled */

    /* an output that does not exist (rusEFI shifts by it) */
    emu_reset();
    zero(&c, sizeof(c));
    ce_tle8888_defaults(&cfg);
    tune_reset();
    cfg.direct_map[0] = 200;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 10000, 1000);
    EQ(c.drv, CE_TLE8888_FAILED);

    /* IN9..12 may not map onto an injector or ignition output */
    emu_reset();
    zero(&c, sizeof(c));
    ce_tle8888_defaults(&cfg);
    tune_reset();
    cfg.direct_map[0] = 2;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 10000, 1000);
    EQ(c.drv, CE_TLE8888_FAILED);

    /* a map entry of 0 means "none" (out = -1 skipped) */
    emu_reset();
    zero(&c, sizeof(c));
    ce_tle8888_defaults(&cfg);
    tune_reset();
    cfg.direct_map[0] = 0;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 10000, 1000);
    EQ(c.drv, CE_TLE8888_READY);
    EQ(c.InConfig[0], 20);          /* the non-existent default, 25 - 1 - 4 */

    EQ(ce_tle8888_init(0, &cfg, &hw, &T, 0), -1);
}

static void test_dump(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    int i, n0, reads;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    ce_cfg_bit_set(&T, CE_BI_verboseTLE8888, 1);
    for (i = 0; i < 128; i++) {
        E.regs[i] = (p_u8)(i ^ 0x5a);
    }
    E.regs[0x2e] = 0;               /* WDDiag: no watchdog reset flags */
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 100000, 1000);
    EQ(c.dumped, 1);
    EQ(c.reg_dump[0x31], 0x31 ^ 0x5a);
    EQ(c.reg_dump[0x30], 0x30 ^ 0x5a);
    EQ(c.reg_dump[0x3a], 0x3a ^ 0x5a);
    EQ(c.reg_dump[0x3b], 0x3b ^ 0x5a);
    /* R(0), R(0..0x7e), R(0x7e): 129 read frames in a row after the init */
    reads = 0;
    n0 = -1;
    for (i = 0; i < E.nlog; i++) {
        if (E.log[i] == TR(0) && E.log[i + 1] == TR(0) && E.log[i + 2] == TR(1)) {
            n0 = i;
            break;
        }
    }
    CHECK(n0 > 0);
    if (n0 > 0) {
        for (i = 0; i < 129; i++) {
            if ((E.log[n0 + i] & 1u) == 0) {
                reads++;
            }
        }
        EQ(reads, 129);
        EQ(E.log[n0 + 128], TR(0x7e));
        EQ(E.log[n0 + 127], TR(0x7e));
        EQ(E.log[n0 + 126], TR(0x7d));
        /* then the output update that syncs the pins */
        EQ(E.log[n0 + 129], TW(0x46, 0));
    }
    /* on demand */
    c.dumped = 0;
    ce_tle8888_request_dump(&c);
    run(&c, 50000, 1000);
    EQ(c.dumped, 1);
}

/* review fix (chips-a): a dump that starts in the step where the window watchdog falls due is not dropped (dump_pos was
   decremented from 0 and the dump reported done with no frame sent) */
static void test_dump_at_wwd(void)
{
    static ce_tle8888 c;
    ce_tle8888_cfg cfg;
    int i, bad = 0, k;

    emu_reset();
    ce_tle8888_defaults(&cfg);
    tune_reset();
    for (i = 0; i < 128; i++)
        E.regs[i] = (p_u8)(i ^ 0x5a);
    E.regs[0x2e] = 0;
    EQ(ce_tle8888_init(&c, &cfg, &hw, &T, 0), 0);
    run(&c, 100000, 1000);
    EQ(c.drv, CE_TLE8888_READY);
    for (k = 0; k < 3; k++) {
        /* walk to one step before the WWD is due, ask for the dump there, then step at the deadline */
        while ((p_u32)(c.wwd_ts - E.now) > 1500u) {
            E.now += 500;
            ce_tle8888_step(&c, E.now);
        }
        c.dumped = 0;
        memset(c.reg_dump, 0, sizeof(c.reg_dump));
        E.now = c.wwd_ts - 700u;
        ce_tle8888_request_dump(&c);
        ce_tle8888_step(&c, E.now);
        E.now = c.wwd_ts;
        ce_tle8888_step(&c, E.now);
        run(&c, 60000, 1000);
        EQ(c.dumped, 1);
        EQ(c.dump_pos, 129);
        for (i = 0; i < 0x7e; i++) {
            /* the chip's volatile registers (status, counters) are not compared */
            if (i == 0x2e || (i >= 0x30 && i <= 0x3b))
                continue;
            if (c.reg_dump[i] != E.regs[i])
                bad++;
        }
        EQ(bad, 0);
        EQ(c.wwd_window_viol, 0);
        EQ(c.wwd_err_cnt, 0);
    }
}

void test_tle8888(void)
{
    test_frames();
    test_burst();
    test_wwd_jitter();
    test_wwd_adversarial();
    test_write_before_init();
    test_watchdog();
    test_wd_reset();
    test_outputs();
    test_t88_stepper();
    test_diag();
    test_reinit();
    test_cfg_errors();
    test_dump();
    test_dump_at_wwd();
}
