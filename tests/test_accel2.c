/* test_accel2.c - the accelerometer driver parts beyond the probe/read of test_drv_b.c:
 * the LSM303AGR over I2C with its compass, the bias / sensitivity / full scale setters
 * and the stop functions of the four ChibiOS-Contrib drivers. rusEFI has no tests for
 * any of this (no unit test touches accelerometer.cpp or the drivers), so the frames
 * are checked against the register maps of the drivers (lis2dw12.h, lsm303agr.h,
 * lis302dl.h, lis3dsh.h) and the expected numbers follow their formulas. They were
 * computed by hand and then confirmed bit for bit (frames, raw values, sensitivities,
 * biases) against rusEFI's own ChibiOS-Contrib drivers (4185dc5) compiled on the host
 * with a stub HAL; the only difference found was the compass bias at start (see the
 * deviations in ce_accelerometer.c). Failing bus transfers have no rusEFI counterpart. */
#include <string.h>
#include "t.h"
#include "ce_accelerometer.h"

static p_u32 fbits(float f)
{
    p_u32 u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

/* ---------------- SPI chip emulator: a register file and a log of the frames ---------------- */
typedef struct sp_emu {
    p_u8 regs[256];
    p_u8 mask;                      /* register address mask of the chip's command byte */
    p_u8 log[24][8];
    size_t len[24];
    int n;
    int fail_at;                    /* 1-based frame number (since the last n = 0) that fails */
} sp_emu;

static int sp_xfer(void *c, const p_u8 *tx, p_u8 *rx, size_t n)
{
    sp_emu *e = (sp_emu *)c;
    size_t i;
    unsigned reg;
    if (e->n < 24) {
        for (i = 0; i < n && i < 8; i++)
            e->log[e->n][i] = tx[i];
        e->len[e->n] = n;
        e->n++;
        if (e->fail_at == e->n)
            return -1;
    }
    reg = (unsigned)(tx[0] & e->mask);
    if (tx[0] & 0x80) {
        if (rx)
            for (i = 1; i < n; i++)
                rx[i] = e->regs[(reg + (unsigned)i - 1u) & 0xFFu];
    } else {
        for (i = 1; i < n; i++)
            e->regs[(reg + (unsigned)i - 1u) & 0xFFu] = tx[i];
    }
    return 0;
}

static void sp_setup(sp_emu *e, ce_spi_ops *spi, p_u8 mask, p_u8 who_reg_val)
{
    memset(e, 0, sizeof(*e));
    e->mask = mask;
    e->regs[0x0F] = who_reg_val;
    spi->ctx = e;
    spi->block = sp_xfer;
}

/* ---------------- I2C LSM303AGR emulator: accelerometer 0x19, compass 0x1E ---------------- */
typedef struct i2_emu {
    p_u8 acc[256];
    p_u8 comp[256];
    p_u8 log[16][10];               /* addr, then the bytes sent */
    size_t len[16];
    int n;
    int fail;
    int fail_at;                    /* 1-based transfer number (since the last n = 0) that fails */
    unsigned ptr;
} i2_emu;

static p_u8 *i2_regs(i2_emu *e, p_u8 addr)
{
    return addr == 0x19 ? e->acc : addr == 0x1E ? e->comp : 0;
}

static int i2_write(void *c, p_u8 addr, const p_u8 *tx, size_t n)
{
    i2_emu *e = (i2_emu *)c;
    p_u8 *r = i2_regs(e, addr);
    size_t i;
    if (e->fail || !r)
        return -1;
    if (e->n < 16) {
        e->log[e->n][0] = addr;
        for (i = 0; i < n && i < 9; i++)
            e->log[e->n][i + 1] = tx[i];
        e->len[e->n] = n;
        e->n++;
        if (e->fail_at == e->n)
            return -1;
    }
    for (i = 1; i < n; i++)
        r[((unsigned)(tx[0] & 0x7F) + (unsigned)i - 1u) & 0xFFu] = tx[i];
    return 0;
}

static int i2_write_read(void *c, p_u8 addr, const p_u8 *tx, size_t tn, p_u8 *rx, size_t rn)
{
    i2_emu *e = (i2_emu *)c;
    p_u8 *r = i2_regs(e, addr);
    size_t i;
    if (e->fail || !r || tn != 1)
        return -1;
    if (e->n < 16) {
        e->log[e->n][0] = addr;
        e->log[e->n][1] = tx[0];
        e->len[e->n] = 1;
        e->n++;
        if (e->fail_at == e->n)
            return -1;
    }
    for (i = 0; i < rn; i++)
        rx[i] = r[((unsigned)(tx[0] & 0x7F) + (unsigned)i) & 0xFFu];
    return 0;
}

static void i2_setup(i2_emu *e, ce_i2c_bus *bus)
{
    memset(e, 0, sizeof(*e));
    e->acc[0x0F] = 0x33;
    memset(bus, 0, sizeof(*bus));
    bus->ctx = e;
    bus->op_write = i2_write;
    bus->op_write_read = i2_write_read;
}

static void test_lsm_i2c(void)
{
    i2_emu e;
    ce_i2c_bus bus;
    ce_accm a;
    ce_accm_cfg cfg;
    float mg[3], v[3], bp[3], sp[3];
    long raw[3];

    ce_accm_defaults(&cfg);
    i2_setup(&e, &bus);
    e.acc[0x28] = 0x00; e.acc[0x29] = 0x04;     /* x = 1024 */
    e.acc[0x2A] = 0x00; e.acc[0x2B] = 0xFC;     /* y = -1024 */
    e.acc[0x2C] = 0x10; e.acc[0x2D] = 0x00;     /* z = 16 */
    e.comp[0x68] = 0x64; e.comp[0x69] = 0x00;   /* 100 */
    e.comp[0x6A] = 0x9C; e.comp[0x6B] = 0xFF;   /* -100 */
    e.comp[0x6C] = 0xE8; e.comp[0x6D] = 0x03;   /* 1000 */

    /* WHO_AM_I: write 0x0F | MS (0x8F) to 0x19, repeated start read; then CTRL_REG1_A..4_A
     * as one 4 byte write with MS in the register byte, then CFG_REG_A_M..C_M (3 bytes, MS) */
    EQ(ce_accm_init_i2c(&a, &bus, &cfg), CE_ACCM_LIS2DH12);
    EQ(e.n, 3);
    EQ(e.log[0][0], 0x19); EQ(e.log[0][1], 0x8F); EQ(e.len[0], 1);
    EQ(e.log[1][0], 0x19); EQ(e.len[1], 5);
    EQ(e.log[1][1], 0xA0); EQ(e.log[1][2], 0x47); EQ(e.log[1][3], 0x00);
    EQ(e.log[1][4], 0x00); EQ(e.log[1][5], 0x10);
    EQ(e.log[2][0], 0x1E); EQ(e.len[2], 4);
    EQ(e.log[2][1], 0xE0); EQ(e.log[2][2], 0x08); EQ(e.log[2][3], 0x00); EQ(e.log[2][4], 0x00);
    CHECK(fbits(a.sens[0]) == fbits(0.120f));
    CHECK(fbits(a.comp_sens[2]) == fbits(0.00015f));
    CHECK(fbits(a.fs_g) == fbits(4.0f));
    EQ(a.use_i2c, 1);

    e.n = 0;
    EQ(ce_accm_read_raw(&a, raw), 0);
    EQ(raw[0], 1024); EQ(raw[1], -1024); EQ(raw[2], 16);
    EQ(e.log[0][0], 0x19); EQ(e.log[0][1], 0xA8);
    EQ(ce_accm_read_mg(&a, mg), 0);
    CHECK(fbits(mg[0]) == fbits(1024.0f * 0.120f));
    CHECK(fbits(mg[1]) == fbits(-1024.0f * 0.120f));

    /* the compass: OUTX_L_REG_M 0x68 | MS from 0x1E, 0.00015 per count */
    e.n = 0;
    EQ(ce_accm_comp_read_raw(&a, raw), 0);
    EQ(raw[0], 100); EQ(raw[1], -100); EQ(raw[2], 1000);
    EQ(e.log[0][0], 0x1E); EQ(e.log[0][1], 0xE8);
    EQ(ce_accm_comp_read(&a, v), 0);
    CHECK(fbits(v[0]) == fbits(100.0f * 0.00015f));
    CHECK(fbits(v[1]) == fbits(-100.0f * 0.00015f));
    bp[0] = 0.5f; bp[1] = -0.25f; bp[2] = 0.0f;
    EQ(ce_accm_comp_set_bias(&a, bp), 0);
    sp[0] = 0.001f; sp[1] = 0.002f; sp[2] = 0.003f;
    EQ(ce_accm_comp_set_sensitivity(&a, sp), 0);
    EQ(ce_accm_comp_read(&a, v), 0);
    CHECK(fbits(v[0]) == fbits(100.0f * 0.001f - 0.5f));
    CHECK(fbits(v[1]) == fbits(-100.0f * 0.002f - -0.25f));
    CHECK(fbits(v[2]) == fbits(1000.0f * 0.003f - 0.0f));
    t_mix_u32(fbits(v[1]));
    EQ(ce_accm_comp_reset_bias(&a), 0);
    EQ(ce_accm_comp_reset_sensitivity(&a), 0);
    EQ(ce_accm_comp_read(&a, v), 0);
    CHECK(fbits(v[2]) == fbits(1000.0f * 0.00015f - 0.0f));

    /* set_bias / set_sensitivity / reset: floats on this chip (no int32 truncation) */
    bp[0] = 10.75f; bp[1] = -3.5f; bp[2] = 1.0f;
    EQ(ce_accm_set_bias(&a, bp), 0);
    EQ(ce_accm_read_mg(&a, mg), 0);
    CHECK(fbits(mg[0]) == fbits(1024.0f * 0.120f - 10.75f));
    EQ(ce_accm_reset_bias(&a), 0);
    sp[0] = 0.5f; sp[1] = 0.5f; sp[2] = 0.5f;
    EQ(ce_accm_set_sensitivity(&a, sp), 0);
    EQ(ce_accm_read_mg(&a, mg), 0);
    CHECK(fbits(mg[0]) == fbits(512.0f));
    EQ(ce_accm_reset_sensitivity(&a), 0);
    CHECK(fbits(a.sens[1]) == fbits(0.120f));

    /* set_full_scale: CTRL_REG4_A read (0xA3), FS bits replaced, single byte written without
     * MS (0x23); sensitivity and bias scaled by new / old (16 / 4); the compass full scale
     * (50) is what rusEFI compares with, so the register is rewritten every time */
    EQ(ce_accm_set_bias(&a, bp), 0);
    e.n = 0;
    EQ(ce_accm_set_full_scale(&a, CE_ACCM_FS_16G), 0);
    EQ(e.n, 2);
    EQ(e.log[0][0], 0x19); EQ(e.log[0][1], 0xA3);
    EQ(e.log[1][0], 0x19); EQ(e.len[1], 2); EQ(e.log[1][1], 0x23); EQ(e.log[1][2], 0x30);
    CHECK(fbits(a.fs_g) == fbits(16.0f));
    CHECK(fbits(a.sens[0]) == fbits(0.120f * 4.0f));
    CHECK(fbits(a.bias[0]) == fbits(10.75f * 4.0f));
    EQ(ce_accm_set_full_scale(&a, 0x40u), -1);         /* no such scale */
    {
        /* the read or the write of CTRL_REG4_A fails: the scaling and the register stay, the retry sends both frames */
        p_u8 r4 = e.acc[0x23];
        int f;

        for (f = 1; f <= 2; f++) {
            e.n = 0;
            e.fail_at = f;
            EQ(ce_accm_set_full_scale(&a, CE_ACCM_FS_8G), -1);
            EQ(e.n, f);
            e.fail_at = 0;
            EQ(e.acc[0x23], r4);
            CHECK(fbits(a.fs_g) == fbits(16.0f));
            CHECK(fbits(a.sens[0]) == fbits(0.120f * 4.0f));
            CHECK(fbits(a.bias[0]) == fbits(10.75f * 4.0f));
        }
        e.n = 0;
        EQ(ce_accm_set_full_scale(&a, CE_ACCM_FS_8G), 0);
        EQ(e.n, 2);
        EQ(e.acc[0x23], 0x20);
        CHECK(fbits(a.fs_g) == fbits(8.0f));
    }
    EQ(ce_accm_reset_sensitivity(&a), 0);              /* the configured 4 g, not 16 g */
    CHECK(fbits(a.sens[0]) == fbits(0.120f));

    /* stop: accelerometer CTRL_REG1_A = 0 and compass CFG_REG_A_M = idle, one byte each
     * without MS */
    e.n = 0;
    ce_accm_stop(&a);
    EQ(e.n, 2);
    EQ(e.log[0][0], 0x19); EQ(e.len[0], 2); EQ(e.log[0][1], 0x20); EQ(e.log[0][2], 0x00);
    EQ(e.log[1][0], 0x1E); EQ(e.len[1], 2); EQ(e.log[1][1], 0x60); EQ(e.log[1][2], 0x02);
    EQ(a.type, CE_ACCM_NONE);
    EQ(ce_accm_read_mg(&a, mg), -1);
    EQ(ce_accm_set_bias(&a, bp), -1);
    EQ(ce_accm_comp_read(&a, v), -1);

    /* not found: wrong id, bus error, board without the chip, bad configured full scale */
    i2_setup(&e, &bus);
    e.acc[0x0F] = 0x44;
    EQ(ce_accm_init_i2c(&a, &bus, &cfg), CE_ACCM_NONE);
    EQ(e.n, 1);
    i2_setup(&e, &bus);
    e.fail = 1;
    EQ(ce_accm_init_i2c(&a, &bus, &cfg), CE_ACCM_NONE);
    e.fail = 0;
    cfg.chips = CE_ACCM_CHIP_LIS3DSH;
    EQ(ce_accm_init_i2c(&a, &bus, &cfg), CE_ACCM_NONE);
    EQ(e.n, 0);
    cfg.chips = CE_ACCM_ALL_CHIPS;
    cfg.h12_fs = 0x40u;
    EQ(ce_accm_init_i2c(&a, &bus, &cfg), CE_ACCM_NONE);
    EQ(e.n, 1);                                         /* the probe only, nothing written */
}

/* a failing bus transfer in set_full_scale must leave the chip and the scaling alone */
static void test_fs_bus_fail(void)
{
    static const p_u8 who[3] = { 0x44, 0x3B, 0x3F };
    static const p_u8 cr[3] = { 0x25, 0x20, 0x24 };
    static const p_u8 fs[3] = { CE_ACCM_FS_8G, 0x00u, CE_ACCM_L3D_FS_8G };
    sp_emu e;
    ce_spi_ops spi;
    ce_accm a;
    ce_accm_cfg cfg;
    int k, f;
    float s0, g0, b0;

    ce_accm_defaults(&cfg);
    for (k = 0; k < 3; k++) {
        for (f = 1; f <= 2; f++) {
            p_u8 before;
            sp_setup(&e, &spi, k == 1 ? 0x3F : 0x7F, who[k]);
            EQ(ce_accm_init(&a, &spi, &cfg) != CE_ACCM_NONE, 1);
            before = e.regs[cr[k]];
            s0 = a.sens[0];
            g0 = a.fs_g;
            b0 = a.bias[0];
            e.n = 0;
            e.fail_at = f;
            EQ(ce_accm_set_full_scale(&a, fs[k]), -1);
            e.fail_at = 0;
            CHECK(fbits(a.sens[0]) == fbits(s0));
            CHECK(fbits(a.bias[0]) == fbits(b0));
            CHECK(fbits(a.fs_g) == fbits(g0));  /* the driver still matches the chip */
            if (f == 1) {
                EQ(e.n, 1);                     /* the read failed: nothing written */
                EQ(e.regs[cr[k]], before);
            } else {
                EQ(e.n, 2);                     /* the write frame was sent and failed */
            }
            /* a retry of the same full scale sends the read and the write again */
            e.n = 0;
            EQ(ce_accm_set_full_scale(&a, fs[k]), 0);
            EQ(e.n, 2);
            CHECK(fbits(a.fs_g) != fbits(g0));
            CHECK(fbits(a.sens[0]) != fbits(s0));
            /* and going back to the configured full scale returns to the old one */
            EQ(ce_accm_set_full_scale(&a, k == 0 ? cfg.w12_fs : (k == 1 ? cfg.l302_fs : cfg.l3d_fs)), 0);
            CHECK(fbits(a.fs_g) == fbits(g0));
            CHECK(a.sens[0] > s0 * 0.999f && a.sens[0] < s0 * 1.001f);
        }
    }
}

static void test_spi_setters(void)
{
    sp_emu e;
    ce_spi_ops spi;
    ce_accm a;
    ce_accm_cfg cfg;
    float mg[3], bp[3], sp[3];
    long raw[3];

    ce_accm_defaults(&cfg);

    /* ---- LIS2DW12: bias is an int32_t, set_full_scale reads CTRL_REG6 (0xA5) and writes
     * it back with the command 0x25 ---- */
    sp_setup(&e, &spi, 0x7F, 0x44);
    e.regs[0x28] = 0x64; e.regs[0x29] = 0x00;           /* x = 100 */
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS2DW12);
    bp[0] = 10.75f; bp[1] = -3.75f; bp[2] = 5.0f;
    EQ(ce_accm_set_bias(&a, bp), 0);
    CHECK(fbits(a.bias[0]) == fbits(10.0f));            /* (int32_t) truncates toward zero */
    CHECK(fbits(a.bias[1]) == fbits(-3.0f));
    EQ(ce_accm_read_mg(&a, mg), 0);
    CHECK(fbits(mg[0]) == fbits(100.0f * (0.488f * 0.00980665f) - 10.0f));
    e.n = 0;
    EQ(ce_accm_set_full_scale(&a, CE_ACCM_FS_8G), 0);
    EQ(e.n, 2);
    EQ(e.log[0][0], 0xA5); EQ(e.len[0], 2);
    EQ(e.log[1][0], 0x25); EQ(e.len[1], 2); EQ(e.log[1][1], 0x64);   /* 0x54 with FS 8 g */
    CHECK(fbits(a.fs_g) == fbits(8.0f));
    CHECK(fbits(a.sens[0]) == fbits((0.488f * 0.00980665f) * 2.0f));
    CHECK(fbits(a.bias[0]) == fbits(20.0f));
    CHECK(fbits(a.bias[1]) == fbits(-6.0f));
    e.n = 0;
    EQ(ce_accm_set_full_scale(&a, CE_ACCM_FS_8G), 0);  /* unchanged: no bus traffic */
    EQ(e.n, 0);
    EQ(ce_accm_set_full_scale(&a, 0x01u), -1);
    EQ(ce_accm_reset_sensitivity(&a), 0);               /* configured 4 g */
    CHECK(fbits(a.sens[2]) == fbits(0.488f * 0.00980665f));
    sp[0] = sp[1] = sp[2] = 2.0f;
    EQ(ce_accm_set_sensitivity(&a, sp), 0);
    EQ(ce_accm_read_raw(&a, raw), 0);
    EQ(raw[0], 100);
    bp[0] = 1.0e30f; bp[1] = -1.0e30f; bp[2] = 0.0f;
    EQ(ce_accm_set_bias(&a, bp), 0);                    /* clamped, not undefined */
    CHECK(fbits(a.bias[0]) == fbits(2147483520.0f));
    CHECK(fbits(a.bias[1]) == fbits(-2147483648.0f));
    bp[0] = 2.1e9f; bp[1] = -2.1e9f;                     /* inside the defined range: truncated only */
    EQ(ce_accm_set_bias(&a, bp), 0);
    CHECK(fbits(a.bias[0]) == fbits((float)(long)2.1e9f));
    CHECK(fbits(a.bias[1]) == fbits((float)(long)-2.1e9f));
    e.n = 0;
    ce_accm_stop(&a);                                   /* CTRL_REG1 = 0 */
    EQ(e.n, 1); EQ(e.log[0][0], 0x20); EQ(e.log[0][1], 0x00); EQ(e.len[0], 2);
    EQ(a.type, CE_ACCM_NONE);
    EQ(ce_accm_reset_sensitivity(&a), -1);

    /* configured 2 g: start works, the reset sets the values and then reports the error */
    cfg.w12_fs = CE_ACCM_FS_2G;
    sp_setup(&e, &spi, 0x7F, 0x44);
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS2DW12);
    EQ(e.log[2][6], 0x44);                               /* BW ODR/4 | 2 g | LPF | low noise */
    CHECK(fbits(a.sens[0]) == fbits(0.244f * 0.00980665f));
    a.sens[0] = 0.0f;
    EQ(ce_accm_reset_sensitivity(&a), -1);
    CHECK(fbits(a.sens[0]) == fbits(0.244f * 0.00980665f));
    /* a full scale the driver does not have: nothing is written */
    cfg.w12_fs = 0x40u;
    sp_setup(&e, &spi, 0x7F, 0x44);
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_NONE);
    EQ(e.n, 1);
    ce_accm_defaults(&cfg);

    /* settings from the cfg: 100 Hz, other lower-power mode, calibration pointers */
    {
        static const float cs[3] = { 0.5f, 0.25f, 0.125f };
        static const float cb[3] = { 7.9f, -7.9f, 1.0f };
        cfg.w12_odr = 0x50u; cfg.w12_lp = 0x02u; cfg.w12_res = 0x00u; cfg.w12_bw = 0x80u;
        cfg.w12_fs = CE_ACCM_FS_16G;
        cfg.sens = cs; cfg.bias = cb;
        sp_setup(&e, &spi, 0x7F, 0x44);
        EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS2DW12);
        EQ(e.log[2][1], 0x52); EQ(e.log[2][6], 0xB4);
        CHECK(fbits(a.sens[1]) == fbits(0.25f));
        CHECK(fbits(a.bias[0]) == fbits(7.0f));
        CHECK(fbits(a.bias[1]) == fbits(-7.0f));
        CHECK(fbits(a.fs_g) == fbits(16.0f));
        ce_accm_defaults(&cfg);
    }

    /* ---- LIS302DL: 8 g -> 2 g, CTRL_REG1 read 0xA0, single write 0x20, bias int32 ---- */
    sp_setup(&e, &spi, 0x3F, 0x3B);
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS302DL);
    EQ(e.regs[0x20], 0x67);
    bp[0] = 4.0f; bp[1] = 8.5f; bp[2] = -9.9f;
    EQ(ce_accm_set_bias(&a, bp), 0);
    e.n = 0;
    EQ(ce_accm_set_full_scale(&a, 0x00u), 0);
    EQ(e.n, 2);
    EQ(e.log[0][0], 0xA0);
    EQ(e.log[1][0], 0x20); EQ(e.len[1], 2); EQ(e.log[1][1], 0x47);
    CHECK(fbits(a.sens[0]) == fbits(72.0f * 0.25f));
    CHECK(fbits(a.bias[0]) == fbits(1.0f));
    CHECK(fbits(a.bias[1]) == fbits(2.0f));              /* 8 -> 2.125 -> 2 */
    CHECK(fbits(a.bias[2]) == fbits(-2.0f));             /* -9 -> -2.25 -> -2 */
    EQ(ce_accm_set_full_scale(&a, CE_ACCM_FS_16G), -1);       /* only 2 g and 8 g */
    EQ(ce_accm_reset_sensitivity(&a), 0);               /* configured 8 g */
    CHECK(fbits(a.sens[0]) == fbits(72.0f));
    e.n = 0;
    ce_accm_stop(&a);
    EQ(e.n, 1); EQ(e.log[0][0], 0x20); EQ(e.log[0][1], 0x00);

    /* ---- LIS3DSH: float bias, 4 g -> 8 g, CTRL_REG5 read 0xA4 / write 0x24 ---- */
    sp_setup(&e, &spi, 0x7F, 0x3F);
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS3DSH);
    bp[0] = 1.5f; bp[1] = 2.5f; bp[2] = -0.5f;
    EQ(ce_accm_set_bias(&a, bp), 0);
    CHECK(fbits(a.bias[0]) == fbits(1.5f));
    e.n = 0;
    EQ(ce_accm_set_full_scale(&a, CE_ACCM_L3D_FS_8G), 0);
    EQ(e.n, 2);
    EQ(e.log[0][0], 0xA4);
    EQ(e.log[1][0], 0x24); EQ(e.log[1][1], 0x18);
    CHECK(fbits(a.sens[0]) == fbits(0.12f * 2.0f));
    CHECK(fbits(a.bias[0]) == fbits(3.0f));
    EQ(ce_accm_set_full_scale(&a, CE_ACCM_L3D_FS_6G), 0);
    CHECK(fbits(a.fs_g) == fbits(6.0f));
    CHECK(fbits(a.sens[0]) == fbits(0.12f * 2.0f * (6.0f / 8.0f)));
    EQ(ce_accm_set_full_scale(&a, 0x28u), -1);
    EQ(ce_accm_reset_sensitivity(&a), 0);
    CHECK(fbits(a.sens[0]) == fbits(0.12f));
    t_mix_u32(fbits(a.sens[0]));
    e.n = 0;
    ce_accm_stop(&a);
    EQ(e.n, 1); EQ(e.log[0][0], 0x20); EQ(e.log[0][1], 0x00);

    /* ---- LIS2DH12 over SPI: the setters work, the compass does not exist, stop writes
     * the accelerometer only (MS always set in the SPI command) ---- */
    sp_setup(&e, &spi, 0x3F, 0x33);
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS2DH12);
    EQ(e.n, 3);                                          /* probes 0x8F, 0xCF, the 4 byte write; no compass frame */
    EQ(ce_accm_comp_read_raw(&a, raw), -1);
    EQ(ce_accm_comp_set_bias(&a, bp), -1);
    e.n = 0;
    EQ(ce_accm_set_full_scale(&a, CE_ACCM_FS_2G), 0);
    EQ(e.n, 2);
    EQ(e.log[0][0], 0xE3);                               /* 0x23 | MS | RD */
    EQ(e.log[1][0], 0x63); EQ(e.log[1][1], 0x00);        /* MS set on a single byte write */
    CHECK(fbits(a.sens[0]) == fbits(0.120f * 0.5f));
    EQ(ce_accm_reset_sensitivity(&a), 0);
    CHECK(fbits(a.sens[0]) == fbits(0.120f));
    e.n = 0;
    ce_accm_stop(&a);
    EQ(e.n, 1); EQ(e.log[0][0], 0x60); EQ(e.log[0][1], 0x00);
    EQ(ce_accm_set_full_scale(&a, CE_ACCM_FS_4G), -1);
}

void test_accel2(void)
{
    test_lsm_i2c();
    test_fs_bus_fail();
    test_spi_setters();
}
