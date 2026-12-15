/* test_basic.c - math, tune layout, fuel model, protocol. */
#include <string.h>
#include "t.h"
#include "ce_math.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_ts.h"
#include "p_util.h"
#include "ts_take.h"

void test_math(void)
{
    static const p_s16 xs[4] = { 0, 10, 20, 40 };
    static const p_s16 ys[4] = { 100, 200, 100, -100 };
    static const p_s16 bx[2] = { 0, 100 };
    static const p_s16 by[2] = { 0, 10 };
    static const p_s16 z[4] = { 0, 1000, 2000, 3000 };   /* z[row y][col x] */
    static const unsigned char check[9] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };

    EQ(ce_muldiv(7, 3, 2), 11);          /* 10.5 rounds away from zero */
    EQ(ce_muldiv(-7, 3, 2), -11);
    EQ(ce_muldiv(-1, 1, 3), 0);
    EQ(ce_muldiv(2147483647L, 2, 2), 2147483647L);
    EQ(ce_wrap(-1, 72000L), 71999L);
    EQ(ce_wrap(72000L, 72000L), 0);
    EQ(ce_wrap(-144001L, 72000L), 71999L);
    /* the no-division paths of ce_wrap against the arithmetic definition */
    {
        p_s32 a, p;
        int bad = 0;

        for (p = 1; p <= 7; p += 3)
            for (a = -5 * p - 3; a <= 5 * p + 3; a++) {
                p_s32 want = a % p;
                if (want < 0)
                    want += p;
                if (ce_wrap(a, p) != want)
                    bad++;
            }
        EQ(bad, 0);
        EQ(ce_wrap(-72000L, 72000L), 0);
        EQ(ce_wrap(143999L, 72000L), 71999L);
        CHECK(ce_wrap(-2147483647L - 1L, 72000L) >= 0 && ce_wrap(-2147483647L - 1L, 72000L) < 72000L);
    }
    /* ce_mul_div_round equals the 64-bit form, with and without 32-bit overflow */
    {
        static const p_u32 v[9] = { 0u, 1u, 7u, 36000u, 119304u, 119305u, 4000000u, 0x7FFFFFFFUL, 0xFFFFFFFFUL };
        int i, j, k, bad = 0;

        for (i = 0; i < 9; i++)
            for (j = 0; j < 9; j++)
                for (k = 1; k < 9; k++)
                    if (ce_mul_div_round(v[i], v[j], v[k]) !=
                        ce_udiv_round((p_u64)v[i] * (p_u64)v[j], (p_u64)v[k]))
                        bad++;
        EQ(bad, 0);
        EQ(ce_mul_div_round(5u, 5u, 0u), (long)0xFFFFFFFFUL);
    }
    CHECK(ce_time_before(0xFFFFFFF0UL, 5u));
    CHECK(!ce_time_before(5u, 0xFFFFFFF0UL));
    CHECK(!ce_time_before(5u, 5u));
    EQ(ce_time_since(5u, 0xFFFFFFFBUL), 10);
    EQ(ce_interp1(xs, ys, 4, -5), 100);
    EQ(ce_interp1(xs, ys, 4, 5), 150);
    EQ(ce_interp1(xs, ys, 4, 15), 150);
    EQ(ce_interp1(xs, ys, 4, 30), 0);
    EQ(ce_interp1(xs, ys, 4, 99), -100);
    EQ(ce_interp2(bx, 2, by, 2, z, 50, 5), 1500);
    EQ(ce_interp2(bx, 2, by, 2, z, 100, 10), 3000);
    EQ(ce_interp2(bx, 2, by, 2, z, -10, 20), 2000);
    EQ(ce_crc32(0, check, 9), (long)0xCBF43926UL);
}

/* a board's adjustment of the factory tune, as BOARD_TUNE_DEFAULTS does */
static void board_adj(ce_cfg *c)
{
    c->vref = 3310;                    /* not the factory 3300 */
}

/* the tune to run at power-up: stored, or factory + board (+ the refused tune's year) */
static void test_cfg_load(void)
{
    static unsigned char page[CE_PAGE_SIZE], ref[CE_PAGE_SIZE], pg2[CE_PAGE2_SIZE];
    static ce_cfg c, r;

    /* nothing stored: factory tune with the board's adjustment, current layout */
    memset(page, 0xA5, sizeof(page));
    EQ(t_load(&c, page, pg2, 0, board_adj), CE_LOAD_DEFAULTS | CE_LOAD_P2_DEFAULTS);
    EQ(c.tune_layout, CE_CFG_LAYOUT);
    EQ(c.year_preset, 0);
    EQ(c.vref, 3310);
    ce_cfg_defaults(&r);
    board_adj(&r);
    memset(ref, 0, sizeof(ref));
    ce_cfg_encode(&r, ref);
    CHECK(memcmp(page, ref, sizeof(page)) == 0);

    /* a good stored tune is used as it is; the year button is remembered */
    ce_cfg_defaults(&r);
    board_adj(&r);
    CHECK(ce_cfg_preset(&r, CE_PRESET_NB1));
    EQ(r.year_preset, CE_PRESET_NB1);
    r.rev_limit = 6900;
    memset(page, 0, sizeof(page));
    ce_cfg_encode(&r, page);
    EQ(t_load(&c, page, pg2, T_HAVE_P1, board_adj), CE_LOAD_P2_DEFAULTS);
    EQ(c.rev_limit, 6900);
    EQ(c.year_preset, CE_PRESET_NB1);

    /* saved before the layout was recorded (0): read as layout 1 */
    r.tune_layout = 0;
    memset(page, 0, sizeof(page));
    ce_cfg_encode(&r, page);
    EQ(t_load(&c, page, pg2, T_HAVE_P1, board_adj), CE_LOAD_P2_DEFAULTS);
    EQ(c.tune_layout, 1);
    EQ(c.rev_limit, 6900);

    /* a newer layout is refused, not misread: factory + board + its car's year */
    r.tune_layout = CE_CFG_LAYOUT + 1;
    r.year_preset = CE_PRESET_NA8_96;
    memset(page, 0, sizeof(page));
    ce_cfg_encode(&r, page);
    EQ(t_load(&c, page, pg2, T_HAVE_P1, board_adj), CE_LOAD_DEFAULTS | CE_LOAD_BAD | CE_LOAD_PRESET | CE_LOAD_P2_DEFAULTS);
    ce_cfg_defaults(&r);
    board_adj(&r);
    CHECK(ce_cfg_preset(&r, CE_PRESET_NA8_96));
    memset(ref, 0, sizeof(ref));
    ce_cfg_encode(&r, ref);
    CHECK(memcmp(page, ref, sizeof(page)) == 0);
    EQ(c.out_vvt, CE_FN_O2H);                      /* 1996-97: the O2 heater */
    EQ(c.vref, 3310);                              /* the board's scaling kept */
    CHECK(ce_cfg_check(&c) == 0);

    /* a tune that fails its checks: the same fallback */
    ce_cfg_defaults(&r);
    CHECK(ce_cfg_preset(&r, CE_PRESET_NB2));
    r.trigger_type = 9;
    memset(page, 0, sizeof(page));
    ce_cfg_encode(&r, page);
    EQ(t_load(&c, page, pg2, T_HAVE_P1, board_adj), CE_LOAD_DEFAULTS | CE_LOAD_BAD | CE_LOAD_PRESET | CE_LOAD_P2_DEFAULTS);
    EQ(c.year_preset, CE_PRESET_NB2);
    EQ(c.vvt_on, 1);
    EQ(c.trigger_type, CE_TRIG_NB);                /* the NB preset's, not the bad 9 */

    /* ... with no year recorded, or a nonsense one: the factory tune and the board */
    r.year_preset = 0;
    memset(page, 0, sizeof(page));
    ce_cfg_encode(&r, page);
    EQ(t_load(&c, page, pg2, T_HAVE_P1, board_adj), CE_LOAD_DEFAULTS | CE_LOAD_BAD | CE_LOAD_P2_DEFAULTS);
    EQ(c.year_preset, 0);
    EQ(c.vref, 3310);
    r.year_preset = 99;
    memset(page, 0, sizeof(page));
    ce_cfg_encode(&r, page);
    EQ(t_load(&c, page, pg2, T_HAVE_P1, 0), CE_LOAD_DEFAULTS | CE_LOAD_BAD | CE_LOAD_P2_DEFAULTS);
    t_mix(page, sizeof(page));
}

void test_cfg(void)
{
    static unsigned char page[CE_PAGE_SIZE], page2[CE_PAGE_SIZE];
    static ce_cfg c, d;
    static unsigned char used[4][CE_PAGE2_SIZE];
    int i, k, size, end, ok = 1, psize;

    test_cfg_load();

    /* every field inside the page, none overlapping */
    memset(used, 0, sizeof(used));
    for (i = 0; i < ce_cfg_nfields; i++) {
        const ce_field *f = &ce_cfg_fields[i];
        size = ce_type_size(f->type) * (f->rows ? f->rows * f->cols : 1);
        end = f->offset + size;
        psize = f->page == CE_PG_SECOND ? CE_P4_RECORD_SIZE : ce_cfg_page_size(f->page);   /* page 4: its record */
        if (size <= 0 || end > psize || (f->page == 0) != (i < ce_cfg_nfields1)) {
            printf("field %s out of the page\n", f->name);
            ok = 0;
            continue;
        }
        if (f->offset % (ce_type_size(f->type)) != 0) {
            printf("field %s misaligned\n", f->name);
            ok = 0;
        }
        for (k = f->offset; k < end; k++) {
            /* bits may share a byte with other bits (2), nothing else shares */
            if (used[f->page][k] && !(f->ty == CE_T_BIT && used[f->page][k] == 2)) {
                printf("field %s overlaps\n", f->name);
                ok = 0;
                break;
            }
            used[f->page][k] = (unsigned char)(f->ty == CE_T_BIT ? 2 : 1);
        }
    }
    CHECK(ok);
    EQ(ce_cfg_nfields1, 356 + 1);                  /* + tune1_rev */
    EQ(ce_cfg_nfields, 356 + 1 + 2 + 190 + 17 + 98 + 35 + 21 + 12 + 21 + 2 + 7 + 64 + 2 + 209 + 101 + 72 + 29 + 27 + 42 + 8 + 57 + 13 + 11 + 14 + 22 + 158 + 94 + 57 + 28 + 18 + 4 + 7 + 20 + 2);   /* wave D spin-up: 2 bits (isFasterEngineSpinUpEnabled, alwaysInstantRpm); step 11a f7boards: 20 bits (the board switches of the alphaX 4chan, 8chan and Gold, bytes 14637 - 14639); step 10d boards: 7 bits (the alphaX board switches: boardUseTempPullUp, boardSelTachPullUp, boardEnHall1/2/34/3/4PullUp); step 10c: 4 fields of the TunerStudio UARTs (the two speeds, the two pins); step 10b console: 18 fields (the 14 dyno* settings, the torque table generator's 3 references, rethrowHardFault); step 10a: 57 fields of drv-io (the four I2C buses, the PCA9685, MC33972 and DRV8860, the idle stepper, the ignition key input) and 28 of drv-sens (the LPS2x, SENT, accelerometer, DAC and MAX3185x pins, adcVcc, the K-line); step 9d tcu: 94 fields (the pins, pin modes and ADC channels of the solenoids, buttons, range selector and shaft sensors, the three solenoid frequencies, the shaft teeth and filters, the two controller modes, tcuEnabled, the shift time, the range bias resistor and pulldown, the solenoid table, the line pressure, converter lock, shift and 3-2 tables and the eleven range state arrays); step 9d actuators: 158 fields (act area 131: fans 2 x 17 with their curves, A/C 8, fuel pump 36, alternator 14, tach and speedometer 5, GPPWM 4 x 10 and the pins; sens 8: the CEL voltage ranges; sys 3: the bench test; idle2 12: the long term idle trim; vvt 4: the Harley ACR); step 9c chips: 22 fields (tle8888mode, useTLE8888_cranking_hack, verboseTLE8888, useTLE8888_stepper, mc33810maxDwellTimer, mc33810Nomi, mc33810Maxi, mc33810Gpgd0..3Mode, mc33810DisableRecoveryMode, the four chip selects, three pin modes and three SPI devices); step 9b candash: 14 fields (canNbcType, canBroadcastUseChannel, the two canWbo entries of three, imuType, msIoBox0_id and _vss, enableAemXSeriesEgt, useSpiImu, widebandOnSecondBus); can2: 11 fields (the sniffer: 9 per-bus bits, canSnifferIncludeBus, canSnifferTxBus); can: 13 fields (the three bit rates, the OEM speed type and scaling, the three listen modes and five more bits: OEM speed, BCM, OBD sensors, read, write); step 9a: etb 42 fields, thrmodel 8 (the area table and the modeled idle), gdi 57 (the pump, the MC33816, the primary injector deadtime and linearization, the SENT sensor settings); step 8 cylfuel: 27 fields (timing_offset_cylinder1..12, fuelTrims1..12_table, the trim axes, wallWettingPerEvent); transient: 29 fields (the accel area: the TPS accel settings and tables, the flex transient, the cranking fuel curves and cycle tables); fuel2: 72 fields (staging 4, injection phase 4, STFT 14 and its 12 cell and 12 bank fields, lambda monitor 11 and 3 deviation arrays, rolling launch 8, the secondary injector 5 and its compensation 2); protfuel: 101 fields (limp 36, launch 12, torque reduction 20, nitrous 10, antilag 9, DFCO 12 and the ETB drop table in the prot area, mc33_t_hold_tot in gdi, 9 LTFT fields in fuel2; the pins stay the hardware layer's); step 7 ignidle: 209 fields (ign 38 arrays 24 scalars 13 bits, idle, boost, vvt); sdcard: isSdCardEnabled, alwaysWriteSdCard; diag: 64 fields (knock 46: 11 scalars, 19 arrays, 16 bits; burst knock 5; misfire 12; warningPeriod); the log area (step 6: tslog, 11 fields and a bit; trigio: 13 in the trigio area, 3 pins in boards, 2 MAP cam fields, 3 in the log area; twostroke: twoStroke and allow_no_sync; enginetests: 3 bits, the gap length, primingDelay and the 2 gap ratio arrays); + tune1_rev; page 2: tune2_rev and tune2_layout, the sensor area (ce_p2_sens.h) with its MAP averaging and gear fields (step 4b), the 14 blend instances, the Lua area (step 5: 32 arrays and scalars, vinNumber, the 2 CAN bits); page 4: the 19 fields of rusEFI page4_s and its two record stamps */
    /* 274 + tune_layout, year_preset + 25 cam inputs (ce_tcam) + 51 fuel-model fields + 4 rusEFI trigger (ce_trigrf) */

    ce_cfg_defaults(&c);
    CHECK(ce_cfg_check(&c) == 0);
    memset(page, 0xA5, sizeof(page));
    ce_cfg_encode(&c, page);
    ce_cfg_decode(&d, page);
    memset(page2, 0xA5, sizeof(page2));
    ce_cfg_encode(&d, page2);
    CHECK(memcmp(page, page2, sizeof(page)) == 0);
    EQ(d.displacement_cc, 1597);
    EQ(d.trigger_offset, 0);
    EQ(d.clt_t[15], -400);
    EQ(d.ve[0], 380);                    /* 50 % * (0.70 + 0.30 * 0.2) = 38.0 % */
    EQ(d.ign[15 * 16 + 15], 195);        /* 30 deg - 0.15 deg/kPa * 70 kPa */
    EQ(page[0], 1597 & 0xFF);
    EQ(page[1], 1597 >> 8);
    EQ(ce_rd16le_s(page + 64 + 2 * 0), 112);   /* clt_mv[0] */
    t_mix(page, sizeof(page));

    d.ve_rpm[3] = d.ve_rpm[2];
    CHECK(ce_cfg_check(&d) != 0);
}

void test_fuel(void)
{
    static ce_cfg c;
    p_u32 us;

    ce_cfg_defaults(&c);
    /* 1597 cc / 4 cyl, 100 kPa, 20 C, VE 100 %, lambda 1, 14.7:1, 212 cc/min, 740 g/L:
       air = 100e3 * 399.25e-6 / (287.05 * 293.2) = 474.4 mg; fuel = 32.27 mg;
       flow = 212 * 0.74 / 60 = 2.6147 mg/ms -> 12.34 ms */
    us = ce_fuel_us(&c, 1000, 1000, 200, 1000);
    NEAR(us, 12343, 15);
    /* scales linearly with VE and MAP, inversely with lambda */
    NEAR(ce_fuel_us(&c, 500, 1000, 200, 1000), (long)us / 2, 2);
    NEAR(ce_fuel_us(&c, 1000, 500, 200, 1000), (long)us / 2, 2);
    NEAR(ce_fuel_us(&c, 1000, 1000, 200, 800), (long)us * 5 / 4, 3);
    t_mix_u32(us);
}

/* ---------------------------------------------------------------- protocol */

static unsigned char ts_page[CE_PAGE_SIZE];
static int ts_changed, ts_burns;

static void ts_och(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    size_t i;
    P_UNUSED(ctx);
    for (i = 0; i < n; i++)
        buf[i] = (unsigned char)((off + i) & 0xFFu);
}

static void ts_rd(void *ctx, int pg, size_t off, unsigned char *out, size_t n)
{
    P_UNUSED(ctx);
    P_UNUSED(pg);
    memcpy(out, ts_page + off, n);
}

static int ts_wr(void *ctx, int pg, size_t off, const unsigned char *in, size_t n)
{
    P_UNUSED(ctx);
    P_UNUSED(pg);
    memcpy(ts_page + off, in, n);
    ts_changed++;
    return CE_TS_OK;
}

static int ts_burn(void *ctx, int pg)
{
    P_UNUSED(ctx);
    P_UNUSED(pg);
    ts_burns++;
    return CE_TS_BURN_OK;
}

static long ts_last_cmd;

static int ts_cmd(void *ctx, unsigned sub, unsigned idx)
{
    P_UNUSED(ctx);
    ts_last_cmd = (long)sub * 65536L + (long)idx;
    return CE_TS_OK;
}

/* frame `cmd` into buf; returns the length */
static size_t frame(unsigned char *buf, const unsigned char *cmd, size_t n)
{
    ce_wr16be(buf, (p_u32)n);
    memcpy(buf + 2, cmd, n);
    p_store_u32be(buf + 2 + n, ce_crc32(0, cmd, n));
    return n + 6;
}

/* checks the response frame; returns its status byte, payload copied to out */
static int reply(ce_ts *s, unsigned char *out, size_t *outn)
{
    static unsigned char rx[CE_OCH_SIZE + 2100];        /* longer than any response */
    size_t len, n;
    if (s->txn < 7)
        return -1;
    n = ts_take(s, rx, sizeof(rx));
    len = (size_t)ce_rd16be(rx);
    if (len + 6 != n)
        return -2;
    if (p_load_u32be(rx + 2 + len) != ce_crc32(0, rx + 2, len))
        return -3;
    if (out) {
        memcpy(out, rx + 3, len - 1);
        *outn = len - 1;
    }
    return rx[2];
}

void test_ts(void)
{
    static ce_ts s;
    ce_ts_hooks h;
    unsigned char buf[400], out[300], cmd[300];
    size_t n, outn = 0, i;
    p_u32 crc;

    memset(&h, 0, sizeof(h));
    h.page_size[0] = CE_PAGE_SIZE;
    h.signature = "cefi test";
    h.och = ts_och;
    h.page_read = ts_rd;
    h.page_write = ts_wr;
    h.burn = ts_burn;
    ce_ts_init(&s, &h);

    /* signature, framed */
    cmd[0] = 'Q';
    n = frame(buf, cmd, 1);
    EQ(ce_ts_rx(&s, buf, n, 1), n);
    EQ(reply(&s, out, &outn), CE_TS_OK);
    CHECK(outn == 9 && memcmp(out, "cefi test", 9) == 0);

    /* plain probe */
    cmd[0] = 'S';
    ce_ts_rx(&s, cmd, 1, 2);
    CHECK(s.txn == 9 && memcmp(s.tx, "cefi test", 9) == 0);
    s.txn = 0;

    /* write 4 bytes at 100, delivered one byte at a time */
    cmd[0] = 'C';
    ce_wr16le(cmd + 1, 0);
    ce_wr16le(cmd + 3, 100);
    ce_wr16le(cmd + 5, 4);
    cmd[7] = 1; cmd[8] = 2; cmd[9] = 3; cmd[10] = 4;
    n = frame(buf, cmd, 11);
    for (i = 0; i < n; i++)
        ce_ts_rx(&s, buf + i, 1, 3);
    EQ(reply(&s, 0, 0), CE_TS_OK);
    EQ(ts_changed, 1);
    EQ(ts_page[102], 3);

    /* read it back */
    cmd[0] = 'R';
    ce_wr16le(cmd + 5, 4);
    n = frame(buf, cmd, 7);
    ce_ts_rx(&s, buf, n, 4);
    EQ(reply(&s, out, &outn), CE_TS_OK);
    CHECK(outn == 4 && out[0] == 1 && out[3] == 4);

    /* CRC of the whole page */
    cmd[0] = 'k';
    ce_wr16le(cmd + 3, 0);
    ce_wr16le(cmd + 5, CE_PAGE_SIZE);
    n = frame(buf, cmd, 7);
    ce_ts_rx(&s, buf, n, 5);
    EQ(s.txn, 0);                        /* worked on 256 bytes per tick */
    for (i = 0; i < 100 && s.txn == 0; i++)
        ce_ts_tick(&s, 5);
    EQ(i, CE_PAGE_SIZE / CE_TS_KCHUNK);
    EQ(reply(&s, out, &outn), CE_TS_OK);
    crc = ce_crc32(0, ts_page, CE_PAGE_SIZE);
    CHECK(outn == 4 && p_load_u32be(out) == crc);

    /* out of range read, unknown command, bad CRC */
    cmd[0] = 'R';
    ce_wr16le(cmd + 3, CE_PAGE_SIZE - 2);
    ce_wr16le(cmd + 5, 4);
    n = frame(buf, cmd, 7);
    ce_ts_rx(&s, buf, n, 6);
    EQ(reply(&s, 0, 0), CE_TS_RANGE);
    cmd[0] = 'z';
    n = frame(buf, cmd, 1);
    ce_ts_rx(&s, buf, n, 7);
    EQ(reply(&s, 0, 0), CE_TS_UNKNOWN);
    /* as rusEFI: an unknown command drops "in sync", and errors are only reported in
       sync, so a good frame comes first (the CRC check itself is unchanged) */
    cmd[0] = 'Q';
    n = frame(buf, cmd, 1);
    ce_ts_rx(&s, buf, n, 7);
    EQ(reply(&s, 0, 0), CE_TS_OK);
    n = frame(buf, cmd, 1);
    buf[n - 1] ^= 1u;
    ce_ts_rx(&s, buf, n, 8);
    EQ(reply(&s, 0, 0), CE_TS_CRC_ERR);

    /* two commands in one chunk: the second waits until the first reply is taken */
    cmd[0] = 'O';
    ce_wr16le(cmd + 1, 10);
    ce_wr16le(cmd + 3, 3);
    n = frame(buf, cmd, 5);
    cmd[0] = 'B';
    ce_wr16le(cmd + 1, 0);
    n += frame(buf + n, cmd, 3);
    i = ce_ts_rx(&s, buf, n, 9);
    EQ(i, n);                            /* both taken; the second waits in rx */
    EQ(reply(&s, out, &outn), CE_TS_OK);
    CHECK(outn == 3 && out[0] == 10 && out[2] == 12);
    ce_ts_rx(&s, 0, 0, 9);               /* nothing new: runs the buffered command */
    EQ(reply(&s, 0, 0), CE_TS_BURN_OK);
    EQ(ts_burns, 1);

    /* partial frame dropped after silence */
    ce_ts_rx(&s, buf, 3, 10);
    ce_ts_tick(&s, 300);
    EQ(s.rxn, 0);

    /* controller command: 'Z' sub idx, big-endian */
    h.command = ts_cmd;
    ce_ts_init(&s, &h);
    cmd[0] = 'Z';
    ce_wr16be(cmd + 1, 3u);
    ce_wr16be(cmd + 3, 0x0102u);
    n = frame(buf, cmd, 5);
    EQ(ce_ts_rx(&s, buf, n, 400), n);
    EQ(reply(&s, 0, 0), CE_TS_OK);
    EQ(ts_last_cmd, 0x00030102L);
    n = frame(buf, cmd, 3);
    ce_ts_rx(&s, buf, n, 401);
    EQ(reply(&s, 0, 0), CE_TS_RANGE);
}
