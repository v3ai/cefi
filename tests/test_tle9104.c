/* test_tle9104.c - the TLE9104 driver against an emulated chip (universal C).
 * rusEFI has no unit test for tle9104.cpp, so the expected frames are derived by hand
 * from tle9104.cpp at 4185dc5: TLE9104_WR_REG / RD_REG, the parity rule (the frame
 * including its parity bit has an odd number of ones) and the sequences of Tle9104::init(),
 * chip_init(), updateDiagState() and updateStatus(). */
#include "t.h"
#include "ce_tle9104.h"
#include "ce_chipdiag.h"

#define LOGMAX 2048

typedef struct {
    p_u32 now;
    p_u8 regs[16];
    p_u8 prev_addr;
    p_u8 id;
    p_u16 log[LOGMAX];
    p_u32 logt[LOGMAX];
    int nlog;
    int corrupt_at;             /* answer to this frame number has a wrong parity, -1 none */
    p_u16 flags;                /* OR-ed into every answer: FAULT_GLOBAL, FAULT_COMM */
    int gpio[8];
    int gpio_out[8];
    /* gpio event log: id, level, time */
    int ev_id[32], ev_level[32];
    p_u32 ev_t[32];
    int nev;
    int en_at_frame;            /* frames sent when EN went high, -1 never */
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

static unsigned ones(unsigned v)
{
    unsigned n = 0;

    while (v != 0) {
        n += v & 1u;
        v >>= 1;
    }
    return n;
}

static p_u16 emu_spi(void *ctx, p_u16 tx)
{
    unsigned addr = (tx >> 8) & 0x0fu;
    unsigned rx;
    int frame = E.nlog;

    (void)ctx;
    if (E.nlog < LOGMAX) {
        E.log[E.nlog] = tx;
        E.logt[E.nlog] = E.now;
        E.nlog++;
    }
    /* the answer: address given in the previous frame and that register's value */
    rx = ((unsigned)E.prev_addr << 8) | E.regs[E.prev_addr] | E.flags;
    /* parity bit so that the whole frame has an odd number of ones */
    rx &= ~0x4000u;
    if ((ones(rx) & 1u) == 0) {
        rx |= 0x4000u;
    }
    if (frame == E.corrupt_at) {
        rx ^= 0x4000u;
    }
    if (ones(tx) & 1u) {
        /* a valid frame (odd parity) is executed */
        if ((tx & 0x8000u) != 0) {
            if (addr == 7) {
                E.regs[7] = (p_u8)(tx & 0x80u);    /* writing the status clears the flags */
            } else if (addr != 8) {
                E.regs[addr] = (p_u8)(tx & 0xffu);
            }
        }
        E.prev_addr = (p_u8)addr;
    }
    return (p_u16)rx;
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
    if (E.nev < 32) {
        E.ev_id[E.nev] = id;
        E.ev_level[E.nev] = level;
        E.ev_t[E.nev] = E.now;
        E.nev++;
    }
    if (id == CE_TLE9104_GPIO_EN && level) {
        E.en_at_frame = E.nlog;
    }
}

static const ce_tle9104_hw hw = { 0, emu_spi, emu_gpio_out, emu_gpio_set };

static void emu_reset(void)
{
    zero(&E, sizeof(E));
    E.id = 0xb1;
    E.regs[8] = 0xb1;
    E.regs[7] = 0x01;           /* power on reset flag */
    E.corrupt_at = -1;
    E.en_at_frame = -1;
}

static void run(ce_tle9104 *c, p_u32 us, int volt)
{
    p_u32 end = E.now + us;

    while (E.now < end) {
        E.now += 1000;
        ce_tle9104_step(c, E.now, volt);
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

static void test_boot(void)
{
    static ce_tle9104 c;
    ce_tle9104_cfg cfg;
    /* by hand: frame | parity << 14, parity = (1 + ones) & 1 */
    static const p_u16 boot[] = {
        0x0800, 0x0800,                         /* read ICVID twice */
        0xc10f,                                 /* CFG = 0x0f: 0x810f has 6 ones */
        0x0400, 0x0400, 0x4500, 0x4500, 0x4600, 0x4600,    /* read DIAG 4, 5, 6 */
        0xc400, 0x8500, 0x8600,                 /* clear them */
        0x0400, 0x0400, 0x4500, 0x4500, 0x4600, 0x4600,
        0xc400, 0x8500, 0x8600,
        0x8780                                  /* GLOBAL_STATUS = 0x80 */
    };
    static const p_u16 poll[] = {
        0x0400, 0x0400, 0x4500, 0x4500, 0x4600, 0x4600, 0xc400, 0x8500, 0x8600,
        0x0700, 0x0700                          /* status, read twice */
    };
    int n = (int)(sizeof(boot) / sizeof(boot[0]));
    int i;

    emu_reset();
    ce_tle9104_defaults(&cfg);
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), -1);
    EQ(c.drv, CE_TLE9104_WAIT_INIT);
    /* outputs off (high) from the start; no EN/RESN pins here */
    for (i = 0; i < 4; i++) {
        EQ(E.gpio[CE_TLE9104_GPIO_DIRECT(i)], 1);
        EQ(E.gpio_out[CE_TLE9104_GPIO_DIRECT(i)], 1);
    }
    EQ(E.gpio_out[CE_TLE9104_GPIO_EN], 0);
    run(&c, 10000, 1);
    EQ(c.drv, CE_TLE9104_READY);
    EQ(c.init_ret, 0);
    EQ(E.nlog, n);
    CHECK(log_is(boot, n, 0));
    EQ(c.id, 0xb1);
    EQ(c.init_req_cnt, 1);
    EQ(E.regs[1], 0x0f);
    EQ(E.regs[7], 0x80);
    EQ(c.spi_cnt, n);
    EQ(c.spi_parity_err_cnt, 0);
    for (i = 0; i < n; i++) {
        t_mix_u32(boot[i]);
    }

    /* the thread polls every 100 ms: diagnostics, then the status */
    run(&c, 90000, 1);              /* t = 100 ms; the boot ended at 1 ms */
    EQ(E.nlog, n);
    run(&c, 2000, 1);
    EQ(E.nlog, n + 11);
    CHECK(log_is(poll, 11, n));
    EQ(c.por_cnt, 0);
    EQ(c.init_req_cnt, 1);
    run(&c, 100000, 1);
    EQ(E.nlog, n + 22);
    EQ((long)(E.logt[n + 11] - E.logt[n]), 100000);
}

static void test_pins(void)
{
    static ce_tle9104 c;
    ce_tle9104_cfg cfg;

    emu_reset();
    ce_tle9104_defaults(&cfg);
    cfg.resn_used = 1;
    cfg.en_used = 1;
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    /* EN low and RESN low at once, outputs off */
    EQ(E.gpio_out[CE_TLE9104_GPIO_EN], 1);
    EQ(E.gpio_out[CE_TLE9104_GPIO_RESN], 1);
    EQ(E.gpio[CE_TLE9104_GPIO_EN], 0);
    EQ(E.gpio[CE_TLE9104_GPIO_RESN], 0);
    EQ(ce_tle9104_next_us(&c, 0), 1000);
    run(&c, 500, 1);
    run(&c, 10000, 1);
    EQ(c.drv, CE_TLE9104_READY);
    /* RESN released after 1 ms, the first frame 1 ms after that, EN only at the end */
    {
        int i, resn_t = -1;
        for (i = 0; i < E.nev; i++) {
            if (E.ev_id[i] == CE_TLE9104_GPIO_RESN && E.ev_level[i] == 1) {
                resn_t = (int)E.ev_t[i];
            }
        }
        EQ(resn_t, 1000);
    }
    EQ(E.logt[0], 2000);
    EQ(E.gpio[CE_TLE9104_GPIO_RESN], 1);
    EQ(E.gpio[CE_TLE9104_GPIO_EN], 1);
    EQ(E.en_at_frame, 22);          /* after the last of the 22 boot frames */
}

static void test_no_chip(void)
{
    static ce_tle9104 c;
    ce_tle9104_cfg cfg;

    emu_reset();
    E.regs[8] = 0xb2;               /* some other chip */
    ce_tle9104_defaults(&cfg);
    cfg.en_used = 1;
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    run(&c, 300000, 1);
    EQ(c.drv, CE_TLE9104_FAILED);
    EQ(c.init_ret, -54);
    EQ(E.nlog, 2);                  /* only the ID read */
    EQ(E.gpio[CE_TLE9104_GPIO_EN], 0);
    EQ(ce_tle9104_next_us(&c, E.now), 0xffffffffu);

    /* a parity error in the answer of the first frame */
    emu_reset();
    zero(&c, sizeof(c));
    E.corrupt_at = 1;               /* the answer to the second ID frame */
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    run(&c, 100000, 1);
    EQ(c.drv, CE_TLE9104_FAILED);
    EQ(c.init_ret, -53);
    EQ(c.spi_parity_err_cnt, 1);
    EQ(E.nlog, 2);
    EQ(E.gpio[CE_TLE9104_GPIO_EN], 0);

    /* and in the middle of chip_init() */
    emu_reset();
    zero(&c, sizeof(c));
    E.corrupt_at = 10;
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    run(&c, 100000, 1);
    EQ(c.drv, CE_TLE9104_FAILED);
    EQ(c.init_ret, -53);
    EQ(E.nlog, 11);
    EQ(E.gpio[CE_TLE9104_GPIO_EN], 0);
}

static void test_poll_faults(void)
{
    static ce_tle9104 c;
    ce_tle9104_cfg cfg;
    int n0;

    emu_reset();
    ce_tle9104_defaults(&cfg);
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    run(&c, 50000, 1);
    EQ(c.drv, CE_TLE9104_READY);

    /* a bad answer in a poll aborts that read only; the status read still follows */
    n0 = E.nlog;
    E.corrupt_at = n0 + 1;          /* answer to the 2nd frame of the first diag read */
    run(&c, 60000, 1);
    EQ(c.spi_parity_err_cnt, 1);
    EQ(c.drv, CE_TLE9104_READY);
    /* the diag read stopped after its 2 frames; the status read (2 frames) still ran */
    EQ(E.nlog - n0, 4);
    EQ(E.log[n0 + 2], 0x0700);
}

static void test_status(void)
{
    static ce_tle9104 c;
    ce_tle9104_cfg cfg;
    int n0;

    emu_reset();
    ce_tle9104_defaults(&cfg);
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    run(&c, 50000, 1);
    EQ(c.init_req_cnt, 1);

    /* power on reset flag set again (supply dip): the status poll re-initialises */
    E.regs[7] = 0x01;
    n0 = E.nlog;
    run(&c, 100000, 1);
    EQ(c.por_cnt, 1);
    EQ(c.wdr_cnt, 0);
    EQ(c.init_req_cnt, 2);
    EQ(E.nlog - n0, 11 + 1 + 18 + 1 + 0);   /* diag 9 + status 2, CFG, 2 x diag, STATUS */
    EQ(E.regs[7], 0x80);
    EQ(E.regs[1], 0x0f);

    /* communication watchdog timeout */
    E.regs[7] = 0x04;
    run(&c, 100000, 1);
    EQ(c.por_cnt, 1);
    EQ(c.wdr_cnt, 1);
    EQ(c.init_req_cnt, 3);
    EQ(E.regs[7], 0x80);

    /* both */
    E.regs[7] = 0x05;
    run(&c, 100000, 1);
    EQ(c.por_cnt, 2);
    EQ(c.wdr_cnt, 2);
    EQ(c.init_req_cnt, 4);

    /* a failed re-init is retried at the next poll */
    E.regs[7] = 0x01;
    E.corrupt_at = E.nlog + 11 + 2;     /* inside chip_init */
    run(&c, 100000, 1);
    EQ(c.init_req_cnt, 5);
    EQ(c.need_init, 1);
    EQ(c.drv, CE_TLE9104_READY);
    run(&c, 100000, 1);
    EQ(c.init_req_cnt, 6);
    EQ(c.need_init, 0);
    EQ(E.regs[7], 0x80);
}

static void test_diag(void)
{
    static ce_tle9104 c;
    ce_tle9104_cfg cfg;
    unsigned pin;

    emu_reset();
    ce_tle9104_defaults(&cfg);
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    run(&c, 50000, 1);
    EQ(ce_tle9104_get_diag(&c, 0), CE_PIN_OK);

    E.regs[4] = (p_u8)(2 | (3 << 3));       /* OUT1 short to bat, OUT2 overtemp + overcurrent */
    E.regs[5] = (p_u8)(4 | (5 << 3));       /* OUT3 overcurrent, OUT4 overtemp */
    E.regs[6] = (p_u8)(2 | (3 << 2) | (2 << 4) | (1 << 6));   /* open, gnd, open, nothing */
    run(&c, 100000, 1);
    EQ(ce_tle9104_get_diag(&c, 0), CE_PIN_SHORT_TO_BAT | CE_PIN_OPEN);
    EQ(ce_tle9104_get_diag(&c, 1),
       CE_PIN_DRIVER_OVERTEMP | CE_PIN_OVERLOAD | CE_PIN_SHORT_TO_GND);
    EQ(ce_tle9104_get_diag(&c, 2), CE_PIN_OVERLOAD | CE_PIN_OPEN);
    EQ(ce_tle9104_get_diag(&c, 3), CE_PIN_DRIVER_OVERTEMP);
    EQ(ce_tle9104_get_diag(&c, 4), CE_PIN_UNKNOWN);
    for (pin = 0; pin < 4; pin++) {
        t_mix_u32(ce_tle9104_get_diag(&c, pin));
    }
    /* the driver cleared the chip's diagnostic registers; the next poll sees no fault */
    EQ(E.regs[4], 0);
    run(&c, 100000, 1);
    for (pin = 0; pin < 4; pin++) {
        EQ(ce_tle9104_get_diag(&c, pin), CE_PIN_OK);
    }
    /* codes 0, 1, 6, 7 are no fault */
    E.regs[4] = (p_u8)(1 | (6 << 3));
    E.regs[5] = (p_u8)(7 | (0 << 3));
    run(&c, 100000, 1);
    for (pin = 0; pin < 4; pin++) {
        EQ(ce_tle9104_get_diag(&c, pin), CE_PIN_OK);
    }
}

static void test_outputs_voltage(void)
{
    static ce_tle9104 c;
    ce_tle9104_cfg cfg;
    int n0;

    emu_reset();
    ce_tle9104_defaults(&cfg);
    cfg.direct_used[2] = 0;
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    EQ(E.gpio_out[CE_TLE9104_GPIO_DIRECT(2)], 0);
    run(&c, 50000, 1);
    /* active low */
    EQ(ce_tle9104_write(&c, 0, 1), 0);
    EQ(E.gpio[CE_TLE9104_GPIO_DIRECT(0)], 0);
    EQ(ce_tle9104_write(&c, 0, 0), 0);
    EQ(E.gpio[CE_TLE9104_GPIO_DIRECT(0)], 1);
    EQ(ce_tle9104_write(&c, 3, 1), 0);
    EQ(E.gpio[CE_TLE9104_GPIO_DIRECT(3)], 0);
    EQ(ce_tle9104_write(&c, 2, 1), -1);     /* not wired */
    EQ(ce_tle9104_write(&c, 4, 1), -1);

    /* no ignition voltage: no polling, tried again every 300 ms */
    n0 = E.nlog;
    run(&c, 700000, 0);
    EQ(E.nlog, n0);
    EQ(c.power_loss_cnt, 0);        /* never had voltage in the loop */
    run(&c, 300000, 1);
    CHECK(E.nlog > n0);
    n0 = E.nlog;
    run(&c, 100000, 0);             /* voltage lost */
    EQ(c.power_loss_cnt, 1);
    run(&c, 1000000, 0);
    EQ(E.nlog, n0);
    EQ(c.drv, CE_TLE9104_READY);    /* (rusEFI's thread would have ended here) */
    run(&c, 400000, 1);
    CHECK(E.nlog > n0);
}

static void test_faults_burst(void)
{
    static ce_tle9104 c;
    ce_tle9104_cfg cfg;

    /* fault flags in the answers are counted */
    emu_reset();
    ce_tle9104_defaults(&cfg);
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    run(&c, 50000, 1);
    EQ(c.fault_cnt, 0);
    E.flags = 0x1000;               /* global fault */
    run(&c, 100000, 1);
    EQ(c.fault_cnt, 11);
    EQ(c.fault_comm_cnt, 0);
    E.flags = 0x3000;
    run(&c, 100000, 1);
    EQ(c.fault_cnt, 22);
    EQ(c.fault_comm_cnt, 11);

    /* one frame per step: same frames, spread over steps */
    emu_reset();
    zero(&c, sizeof(c));
    ce_tle9104_defaults(&cfg);
    cfg.burst = 1;
    EQ(ce_tle9104_init(&c, &cfg, &hw, 0), 0);
    run(&c, 22000, 1);
    EQ(E.nlog, 22);
    EQ(c.drv, CE_TLE9104_READY);
    run(&c, 5000, 1);
    EQ(E.nlog, 22);
}

void test_tle9104(void)
{
    test_boot();
    test_pins();
    test_no_chip();
    test_poll_faults();
    test_status();
    test_diag();
    test_outputs_voltage();
    test_faults_burst();
}
