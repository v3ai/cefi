/* test_chips.c - the smart chip set (ce_chips): the board data to the drivers, the chip enables (EN, RESN, INJ_EN) driven
 * through one pin call, the tune fields of the chips area (defaults, ranges, restart set), the output channels, and a
 * chip written to and stepped from the 1 kHz loop. The drivers' own frames are in test_tle8888.c, test_tle9104.c,
 * test_mc33810.c, test_l9779.c and test_tle6240.c. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_chips.h"
#include "ce_tune.h"
#include "ce_chipdiag.h"

#define IO_LOG 512

typedef struct pev {
    unsigned char kind, inst;
    unsigned which;
    int level;
} pev;

static struct {
    pev pins[IO_LOG];
    unsigned npins;
    unsigned nxfer;
    unsigned outs;                      /* pin_out calls */
    int locks, lockdepth;
    unsigned char xk[IO_LOG], xi[IO_LOG];
    p_u16 xtx[IO_LOG];
    p_u16 reply;                        /* what every frame answers */
    unsigned xcalls;                    /* every io_xfer call, started or not */
    int busy;                           /* xfer reports a busy bus */
    unsigned kcount[8];                 /* frames started per chip kind */
    /* an emulated TLE9104 per instance: it answers only while the shared RESN is high (the board drives it) */
    int t94emu;
    int resn;
    unsigned t94_in_reset;              /* frames a TLE9104 was sent while RESN was low */
    unsigned char t94regs[4][16];
    unsigned char t94prev[4];
    p_u16 t94rx[4];
} L;

static unsigned ones(unsigned v)
{
    unsigned n = 0;

    while (v != 0) {
        n += v & 1u;
        v >>= 1;
    }
    return n;
}

/* the chip's answer to a frame (the register protocol of test_tle9104.c): the register addressed by the previous frame,
   the parity bit making the frame odd; nothing at all while the chip is held in reset */
static p_u16 t94_emulate(unsigned inst, p_u16 tx)
{
    unsigned addr = (tx >> 8) & 0x0fu;
    unsigned rx;

    if (L.resn == 0) {
        L.t94_in_reset++;
        return 0xFFFFu;
    }
    rx = ((unsigned)L.t94prev[inst] << 8) | L.t94regs[inst][L.t94prev[inst]];
    rx &= ~0x4000u;
    if ((ones(rx) & 1u) == 0)
        rx |= 0x4000u;
    if (ones(tx) & 1u) {
        if ((tx & 0x8000u) != 0) {
            if (addr == 7)
                L.t94regs[inst][7] = (unsigned char)(tx & 0x80u);
            else if (addr != 8)
                L.t94regs[inst][addr] = (unsigned char)(tx & 0xffu);
        }
        L.t94prev[inst] = (unsigned char)addr;
    }
    return (p_u16)rx;
}

static int io_xfer(void *ctx, unsigned kind, unsigned inst, p_u16 tx)
{
    P_UNUSED(ctx);
    L.xcalls++;
    if (L.busy)
        return 1;
    if (kind < 8)
        L.kcount[kind]++;
    if (L.t94emu && kind == CE_CHIPS_TLE9104 && inst < 4)
        L.t94rx[inst] = t94_emulate(inst, tx);
    if (L.nxfer < IO_LOG) {
        L.xk[L.nxfer] = (unsigned char)kind;
        L.xi[L.nxfer] = (unsigned char)inst;
        L.xtx[L.nxfer] = tx;
    }
    L.nxfer++;
    return 0;
}

static int io_done(void *ctx, unsigned kind, unsigned inst, p_u16 *rx)
{
    P_UNUSED(ctx);
    if (L.t94emu && kind == CE_CHIPS_TLE9104 && inst < 4)
        *rx = L.t94rx[inst];
    else
        *rx = L.reply;
    return 1;
}

static void io_pin(void *ctx, unsigned kind, unsigned inst, unsigned which, int level)
{
    P_UNUSED(ctx);
    if (kind == CE_CHIPS_TLE9104 && which == CE_CHIPS_PIN_RST)
        L.resn = level;
    if (L.npins < IO_LOG) {
        L.pins[L.npins].kind = (unsigned char)kind;
        L.pins[L.npins].inst = (unsigned char)inst;
        L.pins[L.npins].which = which;
        L.pins[L.npins].level = level;
    }
    L.npins++;
}

static void io_pin_out(void *ctx, unsigned kind, unsigned inst, unsigned which)
{
    P_UNUSED(ctx);
    P_UNUSED(kind);
    P_UNUSED(inst);
    P_UNUSED(which);
    L.outs++;
}

static void io_lock(void *ctx, int begin)
{
    P_UNUSED(ctx);
    if (begin) {
        L.locks++;
        L.lockdepth++;
    } else {
        L.lockdepth--;
    }
}

static const ce_chips_io IO = { 0, io_xfer, io_done, io_pin, io_pin_out, io_lock, 0, 0, 0, 0, 0, 0 };

static ce_cfg T;
static ce_engine E;
static ce_chips S;

static void reset(void)
{
    memset(&L, 0, sizeof(L));
    L.reply = 0xFFFFu;
    L.resn = 0;                         /* held low until the board drives it high */
    {
        unsigned k, r;

        for (k = 0; k < 4; k++)
            for (r = 0; r < 16; r++)
                L.t94regs[k][r] = 0;
        for (k = 0; k < 4; k++) {
            L.t94regs[k][8] = 0xb1;     /* ICVID */
            L.t94regs[k][7] = 0x01;     /* power on reset flag */
        }
    }
    ce_cfg_defaults(&T);
    ce_chips_init(&S, &T, &IO);
}

/* the last level a pin was set to, -1 if never; and how many times */
static int pin_level(unsigned kind, unsigned inst, unsigned which, unsigned *count)
{
    unsigned i, n = 0;
    int v = -1;

    for (i = 0; i < L.npins && i < IO_LOG; i++)
        if (L.pins[i].kind == kind && L.pins[i].inst == inst && L.pins[i].which == which) {
            v = L.pins[i].level;
            n++;
        }
    if (count != 0)
        *count = n;
    return v;
}

static void run(p_u32 from_us, p_u32 to_us, p_u32 step_us)
{
    p_u32 t;

    for (t = from_us; t < to_us; t += step_us)
        ce_chips_step(&S, t, 1, 0);
}

static void test_tune_fields(void)
{
    ce_cfg d;
    int i;

    ce_cfg_defaults(&d);
    /* rusEFI's defaults: mode Auto, the cranking hack on, the MC33810 of mc33810defaults() */
    EQ(d.tle8888mode, 0);
    CHECK(CE_B(&d, useTLE8888_cranking_hack));
    CHECK(!CE_B(&d, verboseTLE8888));
    CHECK(!CE_B(&d, useTLE8888_stepper));
    EQ(d.mc33810maxDwellTimer, 2);
    EQ(d.mc33810Nomi, 22);                              /* 5.5 A in 0.25 A steps */
    EQ(d.mc33810Maxi, 14);
    EQ(d.tle8888_cs, 0);
    EQ(d.mc33810_cs, 0);
    EQ(d.l9779_cs, 0);
    EQ(d.tle6240_cs, 0);
    EQ(d.tle8888spiDevice, 0);
    CHECK(ce_p2_chips_check(&d) == 0);
    /* the storage types are rusEFI's: one byte for the mode, the timer, the currents, the pin modes and the devices,
       two for a pin */
    EQ(ce_cfg_fields[ce_tune_find("tle8888mode")].ty, CE_T_U08);
    EQ(ce_cfg_fields[ce_tune_find("mc33810Nomi")].ty, CE_T_U08);
    EQ(ce_cfg_fields[ce_tune_find("mc33810Maxi")].ty, CE_T_U08);
    EQ(ce_cfg_fields[ce_tune_find("tle8888_cs")].ty, CE_T_U16);
    EQ(ce_cfg_fields[ce_tune_find("l9779_cs")].ty, CE_T_U16);
    EQ(ce_cfg_fields[ce_tune_find("tle6240_csPinMode")].ty, CE_T_U08);
    /* hardware is a restart field, the chip settings are live */
    CHECK(ce_field_restart(ce_tune_find("tle8888_cs")));
    CHECK(ce_field_restart(ce_tune_find("mc33810_csPinMode")));
    CHECK(ce_field_restart(ce_tune_find("l9779spiDevice")));
    CHECK(ce_field_restart(ce_tune_find("tle8888mode")));
    CHECK(!ce_field_restart(ce_tune_find("mc33810Nomi")));
    CHECK(!ce_field_restart(ce_tune_find("verboseTLE8888")));
    /* every one is in the chips area's bytes and under its budget */
    for (i = 0; i < ce_cfg_nfields; i++) {
        const ce_field *f = &ce_cfg_fields[i];

        if (f->page == 1 && f->offset >= CE_P2_CHIPS_OFF && f->offset < CE_P2_CHIPS_OFF + CE_P2_CHIPS_BUDGET)
            CHECK(f->offset + ce_ty_size(f->ty) * ce_field_count(f) <= CE_P2_CHIPS_OFF + CE_P2_CHIPS_BUDGET);
    }
    /* the rusEFI limits (rusefi_config.txt): 3 .. 10.75 A in 0.25 A steps, 6 .. 21 A, the timer's six values */
    {
        const ce_field *f = &ce_cfg_fields[ce_tune_find("mc33810Nomi")];

        CHECK(strcmp(f->lo, "3") == 0 && strcmp(f->hi, "10.75") == 0 && strcmp(f->scale, "0.25") == 0);
        f = &ce_cfg_fields[ce_tune_find("mc33810Maxi")];
        CHECK(strcmp(f->lo, "6") == 0 && strcmp(f->hi, "21") == 0 && strcmp(f->scale, "1") == 0);
        f = &ce_cfg_fields[ce_tune_find("mc33810maxDwellTimer")];
        CHECK(strcmp(f->lo, "0") == 0 && strcmp(f->hi, "5") == 0);
        f = &ce_cfg_fields[ce_tune_find("tle8888spiDevice")];
        CHECK(strcmp(f->hi, "6") == 0);
    }
}

/* four TLE9104 on shared EN and RESN pins (the Hellen 4K-GDI, gold): rusEFI's board code drives TleEn and TleReset high
   before the chips start and the chips never pulse them. Here the first chip that lists the pins makes ce_chips drive both
   high once, as push-pull outputs, before it starts; every chip's direct outputs are driven high (off, the inputs are
   active low). The emulated chips answer only while the shared RESN is high. */
static void test_tle9104_shared_enables(void)
{
    ce_chip_wire w;
    unsigned n;
    int i;

    reset();
    L.t94emu = 1;
    memset(&w, 0, sizeof(w));
    w.kind = CE_CHIPS_TLE9104;
    w.en = 1;
    w.rst = 1;
    w.io = 0x0f;
    for (i = 0; i < 4; i++) {
        w.inst = (p_u8)i;
        EQ(ce_chips_add(&S, &w, 0), 0);
    }
    w.inst = 4;
    EQ(ce_chips_add(&S, &w, 0), -1);                    /* only four */
    w.inst = 1;
    EQ(ce_chips_add(&S, &w, 0), -1);                    /* not twice */
    /* EN and RESN: one push-pull high each, on the first chip, before anything is sent; no chip pulses them */
    EQ(pin_level(CE_CHIPS_TLE9104, 0, CE_CHIPS_PIN_EN, &n), 1);
    EQ(n, 1);
    EQ(pin_level(CE_CHIPS_TLE9104, 0, CE_CHIPS_PIN_RST, &n), 1);
    EQ(n, 1);
    EQ(L.nxfer, 0);
    for (i = 1; i < 4; i++) {
        EQ(pin_level(CE_CHIPS_TLE9104, (unsigned)i, CE_CHIPS_PIN_EN, &n), -1);
        EQ(n, 0);
        EQ(pin_level(CE_CHIPS_TLE9104, (unsigned)i, CE_CHIPS_PIN_RST, &n), -1);
        EQ(n, 0);
    }
    EQ(L.outs, 2 + 16);                                 /* EN and RESN, and the 16 direct outputs */
    for (i = 0; i < 4; i++) {
        unsigned k;

        for (k = 0; k < 4; k++) {
            EQ(pin_level(CE_CHIPS_TLE9104, (unsigned)i, CE_CHIPS_PIN_IO(k), &n), 1);
            EQ(n, 1);
        }
    }
    /* all four chips boot: the ID read answers 0xB1 because RESN was high from the start */
    run(0, 200000, 1000);
    for (i = 0; i < 4; i++)
        EQ(S.tle9104[i].drv, CE_TLE9104_READY);
    EQ(L.t94_in_reset, 0);
    EQ(ce_chips_state(&S) & 0x0cu, 0x08u);              /* the first chip: ready */
    /* the pins were not touched again (no reset pulse, no EN edge from a driver) */
    EQ(pin_level(CE_CHIPS_TLE9104, 0, CE_CHIPS_PIN_EN, &n), 1);
    EQ(n, 1);
    EQ(pin_level(CE_CHIPS_TLE9104, 0, CE_CHIPS_PIN_RST, &n), 1);
    EQ(n, 1);
    EQ(ce_chips_diag(&S, CE_CHIPS_TLE9104, 7, 0, 0), CE_PIN_UNKNOWN);
    EQ(ce_chips_diag(&S, CE_CHIPS_MC33810, 0, 0, 0), CE_PIN_UNKNOWN);
}

/* nothing answers on the bus (0xFFFF): the chips fail, the state channel says so; the pins were still driven once */
static void test_tle9104_no_answer(void)
{
    ce_chip_wire w;
    unsigned n;

    reset();
    memset(&w, 0, sizeof(w));
    w.kind = CE_CHIPS_TLE9104;
    w.en = 1;
    w.rst = 1;
    w.inst = 0;
    EQ(ce_chips_add(&S, &w, 0), 0);
    w.inst = 1;
    EQ(ce_chips_add(&S, &w, 0), 0);
    run(0, 2000000, 1000);
    EQ(S.tle9104[0].drv, CE_TLE9104_FAILED);
    EQ(S.tle9104[1].drv, CE_TLE9104_FAILED);
    EQ(ce_chips_state(&S) & 0x0cu, 0x0cu);
    EQ(pin_level(CE_CHIPS_TLE9104, 0, CE_CHIPS_PIN_EN, &n), 1);   /* a failed chip does not take EN away from the others */
    EQ(n, 1);
}

/* a TLE8888 with IGN_EN and INJ_EN wired (the microRusEFI): the three enable lines are driven low by the driver at its init,
   with the pin set up as an output first */
static void test_tle8888_enables(void)
{
    ce_chip_wire w;
    unsigned n;

    reset();
    memset(&w, 0, sizeof(w));
    w.kind = CE_CHIPS_TLE8888;
    w.en = 1;
    w.aux = 1;
    w.rst = 0;
    w.io = 0x0ff0;                      /* IN5..IN12 wired; IN1..IN4 (the injectors) are the chip's */
    EQ(ce_chips_add(&S, &w, 0), 0);
    EQ(ce_chips_add(&S, &w, 0), -1);                    /* one TLE8888 */
    run(0, 30000, 1000);
    EQ(pin_level(CE_CHIPS_TLE8888, 0, CE_CHIPS_PIN_EN, &n), 0);
    CHECK(n >= 1);
    EQ(pin_level(CE_CHIPS_TLE8888, 0, CE_CHIPS_PIN_AUX, &n), 0);
    CHECK(n >= 1);
    EQ(pin_level(CE_CHIPS_TLE8888, 0, CE_CHIPS_PIN_RST, &n), -1);   /* no reset pin on this board */
    EQ(n, 0);
    CHECK(L.outs > 0);
    EQ(L.xk[0], CE_CHIPS_TLE8888);
    EQ(L.lockdepth, 0);
}

/* an MC33810 and a TLE6240 and an L9779 on the stepped interface: the frames carry the chip's kind and the settings come
   from the tune */
static void test_stepped_chips(void)
{
    ce_chip_wire w;
    unsigned i, found = 0;

    reset();
    L.reply = 0x0d0au;                                  /* the MC33810's SPI check answer: its init reaches the spark frame */
    ce_cfg_bit_set(&T, CE_BI_mc33810Gpgd1Mode, 1);
    T.mc33810maxDwellTimer = CE_MC33810_DWELL_16MS;
    memset(&w, 0, sizeof(w));
    w.kind = CE_CHIPS_MC33810;
    w.en = 1;
    w.io = 0x0f;
    EQ(ce_chips_add(&S, &w, 0), 0);
    EQ(ce_chips_add(&S, &w, 0), -1);
    w.kind = CE_CHIPS_TLE6240;
    w.en = 0;
    w.rst = 1;
    w.io = 0;
    EQ(ce_chips_add(&S, &w, 0), 0);
    w.kind = CE_CHIPS_L9779;
    w.rst = 0;
    EQ(ce_chips_add(&S, &w, 0), 0);
    w.kind = 99;
    EQ(ce_chips_add(&S, &w, 0), -1);
    /* EN (active low) is driven high while the chip is disabled */
    EQ(pin_level(CE_CHIPS_MC33810, 0, CE_CHIPS_PIN_EN, 0), 1);
    run(0, 50000, 1000);
    for (i = 0; i < L.nxfer && i < IO_LOG; i++) {
        if (L.xk[i] == CE_CHIPS_MC33810 && L.xtx[i] == ce_mc33810_cmd_spark(((unsigned)CE_MC33810_DWELL_16MS << 9) |
                                                                           (1u << 8) | (3u << 2) | 1u))
            found = 1;
    }
    /* the settings come from the tune: the 16 ms timer and the Gpgd1 bit are in the spark frame */
    EQ(found, 1);
    CHECK(L.nxfer > 0);
    {
        int seen[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };

        for (i = 0; i < L.nxfer && i < IO_LOG; i++)
            if (L.xk[i] < 8)
                seen[L.xk[i]] = 1;
        CHECK(seen[CE_CHIPS_MC33810]);
        CHECK(seen[CE_CHIPS_TLE6240]);
        CHECK(seen[CE_CHIPS_L9779]);
    }
    /* writes go through the lock hook (the MC33810 and TLE6240 and L9779 read-modify-write their state) */
    L.locks = 0;
    EQ(ce_chips_write(&S, CE_CHIPS_MC33810, 0, 5, 1), 0);
    CHECK(L.locks >= 1);
    EQ(L.lockdepth, 0);
    EQ(ce_chips_write(&S, CE_CHIPS_MC33810, 0, 9, 1), -12);
    EQ(ce_chips_write(&S, CE_CHIPS_TLE6240, 0, 3, 1), 0);
    EQ(ce_chips_write(&S, CE_CHIPS_TLE6240, 0, 16, 1), -1);
    EQ(ce_chips_write(&S, CE_CHIPS_TLE9104, 0, 0, 1), -1);       /* not added */
    ce_chips_reinit(&S, CE_CHIPS_MC33810);
    EQ(S.mc33810.need_init, 1);
}

/* the output channels, from the chips the platform points ce_engine.chips at */
static void test_channels(void)
{
    unsigned char b[CE_OCH_SIZE];
    ce_chip_wire w;

    reset();
    ce_engine_init(&E, &T);
    memset(b, 0, sizeof(b));
    ce_p2_chips_och(&E, b);                             /* no chips: zero */
    EQ(b[736], 0);
    E.chips = &S;
    memset(&w, 0, sizeof(w));
    w.kind = CE_CHIPS_MC33810;
    EQ(ce_chips_add(&S, &w, 0), 0);
    S.mc33810.init_cnt = 0x1234;
    S.mc33810.alive_cnt = 0x56;
    S.mc33810.spi_error_cnt = 70000;                    /* a counter past 16 bits saturates */
    S.mc33810.spark_duration[2] = 1.5f;
    S.mc33810.rst_cnt = 2;
    S.mc33810.ov_cnt = 3;
    memset(b, 0, sizeof(b));
    ce_p2_chips_och(&E, b);
    EQ(b[736], 0x34);                                   /* smartChipRestartCounter: the low byte, as the thread assigns it */
    EQ(b[737], 0x56);
    EQ(b[738] | (b[739] << 8), 0xFFFF);
    {
        p_u32 u = (p_u32)b[748] | ((p_u32)b[749] << 8) | ((p_u32)b[750] << 16) | ((p_u32)b[751] << 24);

        EQ(u, ce_f32_to_bits(1.5f));
    }
    EQ(b[766] | (b[767] << 8), 5);
    EQ(b[756] & 0x30, (S.mc33810.drv_state & 3) << 4);
    /* the engine's channel block carries the same bytes (the area's offsets are in the output channel list) */
    memset(b, 0, sizeof(b));
    ce_engine_och(&E, b);
    EQ(b[737], 0x56);
}

static void test_spkdur_and_wd(void)
{
    ce_chip_wire w;

    reset();
    memset(&w, 0, sizeof(w));
    w.kind = CE_CHIPS_MC33810;
    w.spkdur = 1;
    EQ(ce_chips_add(&S, &w, 0), 0);
    ce_chips_spkdur(&S, 1000, 0);                       /* no coil is waiting: ignored */
    EQ(S.mc33810.coil_state, CE_MC33810_COIL_IDLE);
    ce_chips_wd_isr(&S, 0);                             /* no L9779: nothing */
}

/* the stepped chips count milliseconds: across the wrap of the 32 bit microsecond clock (every 71.6 minutes) their
   periodic frames go on */
static void test_us_wrap(void)
{
    ce_chip_wire w;
    p_u32 t, wrap = 0xFFFFFFFFu - 1999999u;           /* 2 s before the clock wraps */
    unsigned w0[8], w1[8], w2[8], k;
    unsigned base[8];

    reset();
    L.reply = 0x0d0au;
    memset(&w, 0, sizeof(w));
    w.kind = CE_CHIPS_MC33810;
    w.en = 1;
    w.io = 0x0f;
    EQ(ce_chips_add(&S, &w, wrap), 0);
    w.kind = CE_CHIPS_TLE6240;
    w.en = 0;
    w.rst = 0;
    w.io = 0;
    EQ(ce_chips_add(&S, &w, wrap), 0);
    w.kind = CE_CHIPS_L9779;
    EQ(ce_chips_add(&S, &w, wrap), 0);
    t = wrap;
    for (k = 0; k < 8; k++)
        base[k] = L.kcount[k];
    /* the second before the wrap */
    for (; (p_u32)(t - wrap) < 1000000u; t += 1000)
        ce_chips_step(&S, t, 1, 0);
    for (k = 0; k < 8; k++) {
        w0[k] = L.kcount[k] - base[k];
        base[k] = L.kcount[k];
    }
    /* the next two seconds: the clock wraps in the first one */
    for (; (p_u32)(t - wrap) < 3000000u; t += 1000)
        ce_chips_step(&S, t, 1, 0);
    CHECK(t < wrap);                                    /* it did wrap */
    for (k = 0; k < 8; k++) {
        w1[k] = L.kcount[k] - base[k];
        base[k] = L.kcount[k];
    }
    for (; (p_u32)(t - wrap) < 63000000u; t += 1000)
        ce_chips_step(&S, t, 1, 0);
    for (k = 0; k < 8; k++)
        w2[k] = L.kcount[k] - base[k];
    CHECK(w0[CE_CHIPS_MC33810] > 0);
    CHECK(w1[CE_CHIPS_MC33810] > 0);
    CHECK(w2[CE_CHIPS_MC33810] > 0);
    CHECK(w1[CE_CHIPS_MC33810] >= w0[CE_CHIPS_MC33810]);
    /* the counter the L9779 and TLE6240 deadlines run on (these two fail their init against this mock, so their own
       periodic frames are not a witness): one millisecond per 1000 us step, across the wrap too */
    {
        p_u32 ms0, tt;
        int bad = 0;

        reset();
        EQ(ce_chips_add(&S, &w, 0xFFFFFFFFu - 5000u), 0);
        ms0 = S.ms;
        for (tt = 1; tt <= 20; tt++) {
            ce_chips_step(&S, (p_u32)(0xFFFFFFFFu - 5000u + tt * 1000u), 1, 0);
            if ((p_u32)(S.ms - ms0) != tt)
                bad++;
        }
        EQ(bad, 0);
        /* a step that is not a whole millisecond keeps the remainder */
        ce_chips_step(&S, (p_u32)(0xFFFFFFFFu - 5000u + 20000u + 600u), 1, 0);
        ce_chips_step(&S, (p_u32)(0xFFFFFFFFu - 5000u + 20000u + 1200u), 1, 0);
        EQ((p_u32)(S.ms - ms0), 21);
    }
}

/* a stuck bus (xfer always busy): the 1 kHz loop pays one bounded wait per back-off period, not one per step or frame */
static void test_blocking_bound(void)
{
    ce_chip_wire w;
    unsigned before;

    reset();
    memset(&w, 0, sizeof(w));
    w.kind = CE_CHIPS_TLE8888;
    w.en = 1;
    w.aux = 1;
    w.io = 0x0ff0;
    EQ(ce_chips_add(&S, &w, 0), 0);
    w.kind = CE_CHIPS_TLE9104;
    w.en = 0;
    w.aux = 0;
    w.io = 0x0f;
    EQ(ce_chips_add(&S, &w, 0), 0);
    L.busy = 1;
    L.xcalls = 0;
    ce_chips_step(&S, 40000, 1, 0);
    /* one wait of CE_CHIPS_WAIT_TRIES polls, then every other blocking frame of the step answers at once */
    CHECK(L.xcalls <= CE_CHIPS_WAIT_TRIES + 8u);
    EQ(S.blk_timeouts, 1);
    /* the bus is left alone for CE_CHIPS_BACKOFF_MS: the next steps cost no polls at all */
    before = L.xcalls;
    ce_chips_step(&S, 41000, 1, 0);
    ce_chips_step(&S, 42000, 1, 0);
    EQ(L.xcalls - before, 0);
    EQ(L.nxfer, 0);
    /* a second of a stuck bus at 1 kHz: one wait per back-off period (10 or 11), not one per step (1000) */
    L.xcalls = 0;
    run(43000, 1043000, 1000);
    CHECK(L.xcalls <= 11u * (CE_CHIPS_WAIT_TRIES + 8u));
    CHECK(L.xcalls >= 9u * CE_CHIPS_WAIT_TRIES);
    CHECK(S.blk_timeouts >= 10 && S.blk_timeouts <= 12);
    /* the bus frees up: the chips go on */
    L.busy = 0;
    run(1044000, 1300000, 1000);
    CHECK(L.nxfer > 0);
}

void test_chips(void)
{
    test_tune_fields();
    test_tle9104_shared_enables();
    test_tle9104_no_answer();
    test_tle8888_enables();
    test_stepped_chips();
    test_channels();
    test_spkdur_and_wd();
    test_us_wrap();
    test_blocking_bound();
}
