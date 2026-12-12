/* ce_accel.c - LIS2DW12, LIS2DH12 (LSM303AGR driver), LIS302DL and LIS3DSH
 * accelerometers (universal C).
 * Translated from rusEFI firmware/hw_layer/sensors/accelerometer.cpp and the
 * ChibiOS-Contrib drivers it uses, firmware/ChibiOS/os/ex/devices/ST/lis2dw12.c/.h and
 * lsm303agr.c/.h (Rocco Marco Guglielmi, GPL v3), lis302dl.c/.h and lis3dsh.c/.h
 * (Stefano Marzo, Giovanni Di Sirio; Apache 2.0 licensed originals), at 4185dc5,
 * (C) rusEFI contributors, GPL v3. The settings are those accelerometer.cpp configures
 * (the defaults of ce_accel_defaults): LIS2DW12 25 Hz / high performance / low-power
 * mode 2 / bandwidth ODR/4 (BW bits 0x40) / 4 g, LIS2DH12 50 Hz / 4 g, LIS302DL 100 Hz /
 * 8 g, LIS3DSH 50 Hz / 4 g. As in accelerometerInit the chips are probed in the order
 * LIS2DW12, LIS2DH12, LIS302DL, LIS3DSH by WHO_AM_I; which of them are built in is a
 * board choice (hellen boards: LIS2DH12; STM32F4 Discovery: LIS302DL, LIS3DSH), here
 * the cfg `chips` mask (default all four).
 *
 * Over I2C only lsm303agr.c has code (lis2dw12.h has a LIS2DW12_USE_I2C switch, but
 * lis2dw12.c, lis302dl.c and lis3dsh.c contain SPI paths only; accelerometer.cpp has
 * "TODO" for I2C), so ce_accel_init_i2c is the LSM303AGR with its compass. The driver
 * API is translated as well: acc_read_raw, set/reset bias, set/reset sensivity,
 * acc_set_full_scale, the compass equivalents, and the four Stop functions.
 *
 * Deviations: 16 bit and 8 bit sign extension by subtraction; the 5/10 ms transient
 * recovery sleeps are the caller's; the SPI read of the LSM303AGR compass (the driver
 * returns MSG_OK without reading, leaving its buffer uninitialised) returns -1; an
 * unsupported full scale in the cfg (an osalDbgAssert only in rusEFI, which then leaves
 * the sensitivity unset) makes init return CE_ACCEL_NONE before any register is written;
 * a failed bus transfer in ce_accel_set_full_scale of the LIS2DW12 / LIS302DL / LIS3DSH
 * returns -1 (read failed: nothing written; write failed: fs_g, sensitivity and bias
 * unchanged, so a retry sends the frames again), rusEFI's SPI cannot fail; the LSM303AGR
 * does the same although rusEFI's lsm303agr.c stores the new full scale before the
 * I2C transfer and is inconsistent after an error; the compass
 * setters (set/reset bias and sensitivity) return -1 in SPI mode, rusEFI returns MSG_OK
 * as they only store values; cfg.comp_bias does not exist in rusEFI (lsm303agrStart
 * never reads config->compbias and keeps the old devp->compbias, zero for a fresh static
 * driver): start sets the compass bias from cfg.comp_bias or to 0; rusEFI's macros
 * lis2dw12AccelerometerSetFullScale / lis302dlAccelerometerSetFullScale call
 * vmt->acc_set_full_scale but those VMTs name it set_full_scale, so they do not compile
 * and the full scale change is reachable only through the VMT; here it is public API;
 * the (int32_t) bias conversions of LIS2DW12 / LIS302DL are clamped to the float range
 * -2^31 .. 2147483520 where (int32_t) is defined (and NaN is 0) instead of being
 * undefined beyond it; a failed bus transfer of the
 * LSM303AGR WHO_AM_I read counts as not found (rusEFI tests an uninitialised byte).
 * Quirks kept: lis2dw12.c's raw value is (lo | hi << 8) in an int32_t, NOT sign
 * extended (negative acceleration reads as 65536 - |counts|) and its sensitivity
 * 0.488 * 0.00980665 per count at 4 g is not milli-g; lsm303agr.c's sensitivity 0.12
 * treats the left-justified 16 bit value like a 12 bit one (the same in rusEFI);
 * lsm303agr.c's acc_set_full_scale compares the new full scale with the COMPASS full
 * scale (50), so it always rewrites the register; lis2dw12.c's reset_sensivity at a
 * configured 2 g sets the sensitivity and then falls into the error branch (returns
 * MSG_RESET); reset_sensivity uses the full scale of the config (the one at start), not
 * the one set later; the LSM303AGR SPI write command always has its MS bit set. */
#include "ce_accel.h"

#define W12_RW 0x80u
#define W12_AD_MASK 0x7Fu
#define W12_WHO 0x0Fu
#define W12_CTRL1 0x20u
#define W12_CTRL2 0x21u
#define W12_CTRL6 0x25u
#define W12_OUT_X_L 0x28u
#define W12_ID 0x44u
#define W12_CR2_IF_ADD_INC 0x04u
#define W12_CR2_BDU 0x08u
#define W12_CR6_FS_MASK 0x30u
#define W12_CR6_FDS_LPF 0x00u
#define W12_CR6_LOW_NOISE 0x04u

#define H12_RD 0x80u
#define H12_MS 0x40u
#define H12_AD_MASK 0x3Fu
#define H12_I2C_MS 0x80u
#define H12_WHO 0x0Fu
#define H12_CTRL1 0x20u
#define H12_CTRL4 0x23u
#define H12_OUT_X_L 0x28u
#define H12_ID 0x33u
#define H12_CR1_XYZ 0x07u
#define H12_CR4_FS_MASK 0x30u
#define H12_SAD_ACC 0x19u
#define H12_SAD_COMP 0x1Eu
#define H12_COMP_CFG_A 0x60u
#define H12_COMP_OUTX_L 0x68u
#define H12_COMP_IDLE 0x02u
#define H12_COMP_FS 50.0f
#define H12_COMP_SENS 0.00015f

#define L302_RW 0x80u
#define L302_MS 0x40u
#define L302_WHO 0x0Fu
#define L302_CTRL1 0x20u
#define L302_OUT_X 0x29u
#define L302_ID 0x3Bu
#define L302_CR1_XYZEN 0x07u
#define L302_CR1_PD 0x40u
#define L302_CR1_FS_MASK 0x20u

#define L3D_RW 0x80u
#define L3D_WHO 0x0Fu
#define L3D_CTRL4 0x20u
#define L3D_CTRL5 0x24u
#define L3D_CTRL6 0x25u
#define L3D_OUT_X_L 0x28u
#define L3D_ID 0x3Fu
#define L3D_CR4_XYZEN 0x07u
#define L3D_CR5_FS_MASK 0x38u
#define L3D_CR6_ADD_INC 0x10u

void ce_accel_defaults(ce_accel_cfg *cfg)
{
    cfg->use_imu = 0;
    cfg->dev = 0;
    cfg->chips = CE_ACCEL_ALL_CHIPS;
    cfg->w12_odr = 0x30u;       /* LIS2DW12_ACC_ODR_25HZ */
    cfg->w12_res = 0x04u;       /* LIS2DW12_ACC_OR_HP */
    cfg->w12_lp = 0x01u;        /* LIS2DW12_ACC_LP_MODE2 */
    cfg->w12_bw = 0x40u;        /* LIS2DW12_ACC_BW_ODR4 */
    cfg->w12_fs = CE_ACCEL_FS_4G;
    cfg->h12_fs = CE_ACCEL_FS_4G;
    cfg->h12_odr = 0x40u;       /* LSM303AGR_ACC_ODR_50Hz */
    cfg->h12_comp_odr = 0x08u;  /* LSM303AGR_COMP_ODR_50HZ */
    cfg->l302_fs = CE_ACCEL_FS_8G;
    cfg->l302_odr = 0x00u;      /* LIS302DL_ACC_ODR_100HZ */
    cfg->l3d_fs = CE_ACCEL_L3D_FS_4G;
    cfg->l3d_odr = 0x50u;       /* LIS3DSH_ACC_ODR_50HZ */
    cfg->sens = 0;
    cfg->bias = 0;
    cfg->comp_sens = 0;
    cfg->comp_bias = 0;
}

/* ---------------- transport ---------------- */

static int rd(ce_accel *a, p_u8 cmd, p_u8 *out, size_t n)
{
    p_u8 tx[8], rx[8];
    size_t i;
    if (n > 7)
        return -1;
    tx[0] = cmd;
    for (i = 1; i <= n; i++)
        tx[i] = 0;
    if (ce_spi_xfer(&a->bus, a->cfg.dev, tx, rx, n + 1) != 0)
        return -1;
    for (i = 0; i < n; i++)
        out[i] = rx[i + 1];
    return 0;
}

static int wr(ce_accel *a, p_u8 cmd, const p_u8 *d, size_t n)
{
    p_u8 tx[8];
    size_t i;
    if (n > 7)
        return -1;
    tx[0] = cmd;
    for (i = 0; i < n; i++)
        tx[i + 1] = d[i];
    return ce_spi_xfer(&a->bus, a->cfg.dev, tx, 0, n + 1);
}

/* lsm303agrReadRegister: I2C (reg | MS, repeated start) or SPI (accelerometer only) */
static int h12_rd(ce_accel *a, p_u8 sad, p_u8 reg, p_u8 *out, size_t n)
{
    if (a->use_i2c) {
        p_u8 c = (p_u8)(reg | H12_I2C_MS);
        return ce_i2c_write_read(&a->i2c, sad, &c, 1, out, n);
    }
    if (sad != H12_SAD_ACC)
        return 0;               /* "SPI mode supports only Accel" */
    return rd(a, (p_u8)((reg & H12_AD_MASK) | H12_MS | H12_RD), out, n);
}

/* lsm303agrWriteRegister: I2C with MS set for more than one byte, or SPI (accelerometer
 * only, MS always set) */
static int h12_wr(ce_accel *a, p_u8 sad, p_u8 reg, const p_u8 *d, size_t n)
{
    if (a->use_i2c) {
        p_u8 tx[1 + 8];
        size_t i;
        if (n > 8)
            return -1;
        tx[0] = reg;
        if (n != 1)
            tx[0] = (p_u8)(tx[0] | H12_I2C_MS);
        for (i = 0; i < n; i++)
            tx[i + 1] = d[i];
        return ce_i2c_write(&a->i2c, sad, tx, n + 1);
    }
    if (sad != H12_SAD_ACC)
        return 0;
    return wr(a, (p_u8)((reg & H12_AD_MASK) | H12_MS), d, n);
}

/* ---------------- full scale and calibration tables ---------------- */

/* the full scale in g and the datasheet sensitivity of a register value; -1 when the
 * driver has no such full scale */
static int fs_lookup(int type, p_u8 fs, float *g, float *sens)
{
    if (type == CE_ACCEL_LIS2DW12) {
        switch (fs) {
        case CE_ACCEL_FS_2G: *g = 2.0f; *sens = 0.244f * 0.00980665f; return 0;
        case CE_ACCEL_FS_4G: *g = 4.0f; *sens = 0.488f * 0.00980665f; return 0;
        case CE_ACCEL_FS_8G: *g = 8.0f; *sens = 0.976f * 0.00980665f; return 0;
        case CE_ACCEL_FS_16G: *g = 16.0f; *sens = 1.952f * 0.00980665f; return 0;
        default: return -1;
        }
    }
    if (type == CE_ACCEL_LIS2DH12) {
        switch (fs) {
        case CE_ACCEL_FS_2G: *g = 2.0f; *sens = 0.060f; return 0;
        case CE_ACCEL_FS_4G: *g = 4.0f; *sens = 0.120f; return 0;
        case CE_ACCEL_FS_8G: *g = 8.0f; *sens = 0.240f; return 0;
        case CE_ACCEL_FS_16G: *g = 16.0f; *sens = 0.750f; return 0;
        default: return -1;
        }
    }
    if (type == CE_ACCEL_LIS302DL) {
        switch (fs) {
        case 0x00u: *g = 2.0f; *sens = 18.0f; return 0;
        case CE_ACCEL_FS_8G: *g = 8.0f; *sens = 72.0f; return 0;
        default: return -1;
        }
    }
    if (type == CE_ACCEL_LIS3DSH) {
        switch (fs) {
        case CE_ACCEL_L3D_FS_2G: *g = 2.0f; *sens = 0.06f; return 0;
        case CE_ACCEL_L3D_FS_4G: *g = 4.0f; *sens = 0.12f; return 0;
        case CE_ACCEL_L3D_FS_6G: *g = 6.0f; *sens = 0.18f; return 0;
        case CE_ACCEL_L3D_FS_8G: *g = 8.0f; *sens = 0.24f; return 0;
        case CE_ACCEL_L3D_FS_16G: *g = 16.0f; *sens = 0.73f; return 0;
        default: return -1;
        }
    }
    return -1;
}

static p_u8 cfg_fs(const ce_accel *a, int type)
{
    switch (type) {
    case CE_ACCEL_LIS2DW12: return a->cfg.w12_fs;
    case CE_ACCEL_LIS2DH12: return a->cfg.h12_fs;
    case CE_ACCEL_LIS302DL: return a->cfg.l302_fs;
    default: return a->cfg.l3d_fs;
    }
}

/* the LIS2DW12 and LIS302DL drivers keep the bias in an int32_t: (int32_t)x, defined here
 * for every float */
static float int_bias(float x)
{
    /* 2147483520 is the largest float below 2^31 and -2^31 is exact: the (int32_t)
     * conversion is defined for every float in between (rusEFI's behaviour), and long
     * holds 32 bits in C89 */
    if (x >= 2147483520.0f)
        return 2147483520.0f;
    if (x <= -2147483648.0f)
        return -2147483648.0f;
    if (x < 2147483520.0f && x > -2147483648.0f)
        return (float)(long)x;
    return 0.0f;                /* NaN */
}

static float cal_bias(const ce_accel *a, float x)
{
    if (a->type == CE_ACCEL_LIS2DW12 || a->type == CE_ACCEL_LIS302DL)
        return int_bias(x);
    return x;
}

/* the "Storing sensitivity / bias" part of every Start */
static void load_cal(ce_accel *a, float sens)
{
    int i;
    for (i = 0; i < 3; i++) {
        a->sens[i] = a->cfg.sens ? a->cfg.sens[i] : sens;
        a->bias[i] = a->cfg.bias ? cal_bias(a, a->cfg.bias[i]) : 0.0f;
    }
}

/* ---------------- start of each chip (WHO_AM_I already matched) ---------------- */

static int start_w12(ce_accel *a)
{
    p_u8 cr[6];
    p_u8 c2 = (p_u8)(W12_CR2_IF_ADD_INC | W12_CR2_BDU);
    float g, sens;

    if (fs_lookup(CE_ACCEL_LIS2DW12, a->cfg.w12_fs, &g, &sens) != 0)
        return CE_ACCEL_NONE;
    /* CTRL_REG1..CTRL_REG6 in one write (write command = reg & 0x7F), address increment
     * (and BDU) first */
    cr[0] = (p_u8)(a->cfg.w12_odr | a->cfg.w12_res | a->cfg.w12_lp);
    cr[1] = c2;
    cr[2] = cr[3] = cr[4] = 0;
    cr[5] = (p_u8)(a->cfg.w12_bw | a->cfg.w12_fs | W12_CR6_FDS_LPF | W12_CR6_LOW_NOISE);
    wr(a, (p_u8)(W12_CTRL2 & W12_AD_MASK), &c2, 1);
    wr(a, (p_u8)(W12_CTRL1 & W12_AD_MASK), cr, 6);
    a->type = CE_ACCEL_LIS2DW12;
    a->fs_g = g;
    load_cal(a, sens);
    return a->type;
}

static int start_h12(ce_accel *a)
{
    p_u8 cr[4];
    int i;
    float g, sens;

    if (fs_lookup(CE_ACCEL_LIS2DH12, a->cfg.h12_fs, &g, &sens) != 0)
        return CE_ACCEL_NONE;
    /* CTRL_REG1_A..CTRL_REG4_A in one write (reg | MS) */
    cr[0] = (p_u8)(H12_CR1_XYZ | a->cfg.h12_odr);
    cr[1] = 0;
    cr[2] = 0;
    cr[3] = a->cfg.h12_fs;
    a->type = CE_ACCEL_LIS2DH12;
    a->fs_g = g;
    load_cal(a, sens);
    h12_wr(a, H12_SAD_ACC, H12_CTRL1, cr, 4);
    /* the compass: CFG_REG_A_M..CFG_REG_C_M (not sent in SPI mode) */
    cr[0] = a->cfg.h12_comp_odr;
    cr[1] = 0;
    cr[2] = 0;
    h12_wr(a, H12_SAD_COMP, H12_COMP_CFG_A, cr, 3);
    a->comp_fs = H12_COMP_FS;
    for (i = 0; i < 3; i++) {
        a->comp_sens[i] = a->cfg.comp_sens ? a->cfg.comp_sens[i] : H12_COMP_SENS;
        a->comp_bias[i] = a->cfg.comp_bias ? a->cfg.comp_bias[i] : 0.0f;
    }
    return a->type;
}

static int start_l302(ce_accel *a)
{
    p_u8 cr[2];
    float g, sens;

    if (fs_lookup(CE_ACCEL_LIS302DL, a->cfg.l302_fs, &g, &sens) != 0)
        return CE_ACCEL_NONE;
    cr[0] = (p_u8)(L302_CR1_XYZEN | L302_CR1_PD | a->cfg.l302_odr | a->cfg.l302_fs);
    cr[1] = 0;
    wr(a, (p_u8)(L302_CTRL1 | L302_MS), cr, 2);    /* two registers: multi-write */
    a->type = CE_ACCEL_LIS302DL;
    a->fs_g = g;
    load_cal(a, sens);
    return a->type;
}

static int start_l3d(ce_accel *a)
{
    p_u8 c;
    float g, sens;

    if (fs_lookup(CE_ACCEL_LIS3DSH, a->cfg.l3d_fs, &g, &sens) != 0)
        return CE_ACCEL_NONE;
    c = (p_u8)(L3D_CR4_XYZEN | a->cfg.l3d_odr);
    wr(a, L3D_CTRL4, &c, 1);
    /* rusEFI's lis3dsh.c ORs the anti-aliasing bits in only under LIS3DSH_USE_ADVANCED
     * (FALSE, no board sets it), so CTRL_REG5 is the full scale alone; no BDU bits in
     * CTRL_REG4/6 either */
    c = a->cfg.l3d_fs;
    wr(a, L3D_CTRL5, &c, 1);
    c = L3D_CR6_ADD_INC;
    wr(a, L3D_CTRL6, &c, 1);
    a->type = CE_ACCEL_LIS3DSH;
    a->fs_g = g;
    load_cal(a, sens);
    return a->type;
}

static void init_state(ce_accel *a, const ce_accel_cfg *cfg)
{
    int i;

    a->cfg = *cfg;
    a->type = CE_ACCEL_NONE;
    a->use_i2c = 0;
    a->i2c.ctx = 0;
    a->i2c.write = 0;
    a->i2c.read = 0;
    a->i2c.write_read = 0;
    a->lat = a->lon = a->vert = 0.0f;
    a->fs_g = 0.0f;
    a->comp_fs = 0.0f;
    for (i = 0; i < 3; i++) {
        a->sens[i] = 0.0f;
        a->bias[i] = 0.0f;
        a->comp_sens[i] = 0.0f;
        a->comp_bias[i] = 0.0f;
    }
}

int ce_accel_init(ce_accel *a, const ce_spi *bus, const ce_accel_cfg *cfg)
{
    p_u8 id = 0;

    a->bus = *bus;
    init_state(a, cfg);

    /* LIS2DW12: lis2dw12Start. WHO_AM_I read as 0x0F | 0x80 */
    if ((a->cfg.chips & CE_ACCEL_CHIP_LIS2DW12) && rd(a, (p_u8)(W12_WHO | W12_RW), &id, 1) == 0 &&
        id == W12_ID)
        return start_w12(a);
    /* LIS2DH12 through lsm303agrStart: WHO_AM_I (0x0F | MS | RD) must be 0x33. The compass
     * writes of that driver are not sent in SPI mode. */
    if ((a->cfg.chips & CE_ACCEL_CHIP_LIS2DH12) &&
        h12_rd(a, H12_SAD_ACC, H12_WHO, &id, 1) == 0 && id == H12_ID)
        return start_h12(a);
    if ((a->cfg.chips & CE_ACCEL_CHIP_LIS302DL) && rd(a, (p_u8)(L302_WHO | L302_RW), &id, 1) == 0 &&
        id == L302_ID)
        return start_l302(a);
    if ((a->cfg.chips & CE_ACCEL_CHIP_LIS3DSH) && rd(a, (p_u8)(L3D_WHO | L3D_RW), &id, 1) == 0 &&
        id == L3D_ID)
        return start_l3d(a);
    return CE_ACCEL_NONE;
}

int ce_accel_init_i2c(ce_accel *a, const ce_i2c *bus, const ce_accel_cfg *cfg)
{
    p_u8 id = 0;

    init_state(a, cfg);
    a->bus.ctx = 0;
    a->bus.xfer = 0;
    a->i2c = *bus;
    a->use_i2c = 1;
    if (!(a->cfg.chips & CE_ACCEL_CHIP_LIS2DH12))
        return CE_ACCEL_NONE;
    if (h12_rd(a, H12_SAD_ACC, H12_WHO, &id, 1) == 0 && id == H12_ID)
        return start_h12(a);
    return CE_ACCEL_NONE;
}

void ce_accel_stop(ce_accel *a)
{
    p_u8 z = 0;

    switch (a->type) {
    case CE_ACCEL_LIS2DW12:
        wr(a, (p_u8)(W12_CTRL1 & W12_AD_MASK), &z, 1);
        break;
    case CE_ACCEL_LIS2DH12:
        /* accelerometer: all axes off, power down; compass: idle (I2C only) */
        h12_wr(a, H12_SAD_ACC, H12_CTRL1, &z, 1);
        z = H12_COMP_IDLE;
        h12_wr(a, H12_SAD_COMP, H12_COMP_CFG_A, &z, 1);
        break;
    case CE_ACCEL_LIS302DL:
        wr(a, L302_CTRL1, &z, 1);
        break;
    case CE_ACCEL_LIS3DSH:
        wr(a, L3D_CTRL4, &z, 1);
        break;
    default:
        break;
    }
    a->type = CE_ACCEL_NONE;
}

/* ---------------- readings ---------------- */

static long s16(const p_u8 *b)
{
    long v = (long)b[0] + ((long)b[1] << 8);
    return v >= 32768L ? v - 65536L : v;                /* int16_t */
}

int ce_accel_read_raw(ce_accel *a, long raw[3])
{
    int i;

    if (a->type == CE_ACCEL_LIS2DW12) {
        p_u8 b[6];
        if (rd(a, (p_u8)(W12_OUT_X_L | W12_RW), b, 6) != 0)
            return -1;
        for (i = 0; i < 3; i++)     /* unsigned 16 bit, as lis2dw12.c (see the header) */
            raw[i] = (long)b[2 * i] + ((long)b[2 * i + 1] << 8);
    } else if (a->type == CE_ACCEL_LIS2DH12) {
        p_u8 b[6];
        if (h12_rd(a, H12_SAD_ACC, H12_OUT_X_L, b, 6) != 0)
            return -1;
        for (i = 0; i < 3; i++)
            raw[i] = s16(&b[2 * i]);
    } else if (a->type == CE_ACCEL_LIS302DL) {
        for (i = 0; i < 3; i++) {
            p_u8 b = 0;
            if (rd(a, (p_u8)((L302_OUT_X + (unsigned)(i * 2)) | L302_RW), &b, 1) != 0)
                return -1;
            raw[i] = b >= 128 ? (long)b - 256L : (long)b;      /* int8_t */
        }
    } else if (a->type == CE_ACCEL_LIS3DSH) {
        p_u8 b[6];
        if (rd(a, (p_u8)(L3D_OUT_X_L | L3D_RW), b, 6) != 0)
            return -1;
        for (i = 0; i < 3; i++)
            raw[i] = s16(&b[2 * i]);
    } else {
        return -1;
    }
    return 0;
}

int ce_accel_read_mg(ce_accel *a, float mg[3])
{
    int i;
    long raw[3];

    if (ce_accel_read_raw(a, raw) != 0)
        return -1;
    for (i = 0; i < 3; i++)
        mg[i] = (float)raw[i] * a->sens[i] - a->bias[i];
    return 0;
}

int ce_accel_poll(ce_accel *a)
{
    float mg[3];
    if (ce_accel_read_mg(a, mg) != 0)
        return -1;
    if (a->cfg.use_imu) {
        /* milli-G to G */
        a->lat = mg[0] / 1000.0f;
        a->lon = mg[1] / 1000.0f;
        a->vert = mg[2] / 1000.0f;
    }
    return 0;
}

/* ---------------- setters ---------------- */

int ce_accel_set_bias(ce_accel *a, const float bp[3])
{
    int i;
    if (a->type == CE_ACCEL_NONE)
        return -1;
    for (i = 0; i < 3; i++)
        a->bias[i] = cal_bias(a, bp[i]);
    return 0;
}

int ce_accel_reset_bias(ce_accel *a)
{
    int i;
    if (a->type == CE_ACCEL_NONE)
        return -1;
    for (i = 0; i < 3; i++)
        a->bias[i] = 0.0f;
    return 0;
}

int ce_accel_set_sensitivity(ce_accel *a, const float sp[3])
{
    int i;
    if (a->type == CE_ACCEL_NONE)
        return -1;
    for (i = 0; i < 3; i++)
        a->sens[i] = sp[i];
    return 0;
}

int ce_accel_reset_sensitivity(ce_accel *a)
{
    float g, sens;
    int i;

    if (a->type == CE_ACCEL_NONE)
        return -1;
    if (fs_lookup(a->type, cfg_fs(a, a->type), &g, &sens) != 0)
        return -1;
    for (i = 0; i < 3; i++)
        a->sens[i] = sens;
    /* lis2dw12.c: `if (2G) ...; if (4G) ... else if ... else error` ends in the error
     * branch at 2 g after the sensitivity was set */
    if (a->type == CE_ACCEL_LIS2DW12 && a->cfg.w12_fs == CE_ACCEL_FS_2G)
        return -1;
    return 0;
}

int ce_accel_set_full_scale(ce_accel *a, p_u8 fs)
{
    float g, sens, scale;
    p_u8 cr = 0;
    int i;

    if (a->type == CE_ACCEL_NONE || fs_lookup(a->type, fs, &g, &sens) != 0)
        return -1;
    if (a->type == CE_ACCEL_LIS2DH12) {
        /* lsm303agr.c compares with compfullscale (50 g): never equal */
        if (!(g < a->comp_fs || g > a->comp_fs))
            return 0;
    } else if (!(g < a->fs_g || g > a->fs_g)) {
        return 0;               /* the same full scale: nothing to do */
    }
    scale = g / a->fs_g;
    if (a->type == CE_ACCEL_LIS2DW12) {
        if (rd(a, (p_u8)(W12_CTRL6 | W12_RW), &cr, 1) != 0)
            return -1;
        cr = (p_u8)((cr & ~W12_CR6_FS_MASK) | fs);
        if (wr(a, (p_u8)(W12_CTRL6 & W12_AD_MASK), &cr, 1) != 0)
            return -1;
    } else if (a->type == CE_ACCEL_LIS2DH12) {
        if (h12_rd(a, H12_SAD_ACC, H12_CTRL4, &cr, 1) != 0)
            return -1;
        cr = (p_u8)((cr & ~H12_CR4_FS_MASK) | fs);
        if (h12_wr(a, H12_SAD_ACC, H12_CTRL4, &cr, 1) != 0)
            return -1;
    } else if (a->type == CE_ACCEL_LIS302DL) {
        if (rd(a, (p_u8)(L302_CTRL1 | L302_RW), &cr, 1) != 0)
            return -1;
        cr = (p_u8)((cr & ~L302_CR1_FS_MASK) | fs);
        if (wr(a, L302_CTRL1, &cr, 1) != 0)
            return -1;
    } else {
        if (rd(a, (p_u8)(L3D_CTRL5 | L3D_RW), &cr, 1) != 0)
            return -1;
        cr = (p_u8)((cr & ~L3D_CR5_FS_MASK) | fs);
        if (wr(a, L3D_CTRL5, &cr, 1) != 0)
            return -1;
    }
    /* Deviation: rusEFI's lsm303agr.c stores the new full scale before the transfer, so
     * after an I2C error the driver and the chip disagree; the SPI chips cannot fail in
     * rusEFI. Here fs_g, sens and bias change only once the write succeeded, so a failed
     * call leaves the driver consistent with the chip and a retry sends the frames. */
    a->fs_g = g;
    for (i = 0; i < 3; i++) {
        a->sens[i] *= scale;
        a->bias[i] = cal_bias(a, a->bias[i] * scale);
    }
    return 0;
}

/* ---------------- compass (LSM303AGR over I2C) ---------------- */

static int comp_ok(const ce_accel *a)
{
    return a->type == CE_ACCEL_LIS2DH12 && a->use_i2c;
}

int ce_accel_comp_read_raw(ce_accel *a, long raw[3])
{
    p_u8 b[6];
    int i;

    if (!comp_ok(a) || h12_rd(a, H12_SAD_COMP, H12_COMP_OUTX_L, b, 6) != 0)
        return -1;
    for (i = 0; i < 3; i++)
        raw[i] = s16(&b[2 * i]);
    return 0;
}

int ce_accel_comp_read(ce_accel *a, float out[3])
{
    long raw[3];
    int i;

    if (ce_accel_comp_read_raw(a, raw) != 0)
        return -1;
    for (i = 0; i < 3; i++)
        out[i] = (float)raw[i] * a->comp_sens[i] - a->comp_bias[i];
    return 0;
}

int ce_accel_comp_set_bias(ce_accel *a, const float bp[3])
{
    int i;
    if (!comp_ok(a))
        return -1;
    for (i = 0; i < 3; i++)
        a->comp_bias[i] = bp[i];
    return 0;
}

int ce_accel_comp_reset_bias(ce_accel *a)
{
    int i;
    if (!comp_ok(a))
        return -1;
    for (i = 0; i < 3; i++)
        a->comp_bias[i] = 0.0f;
    return 0;
}

int ce_accel_comp_set_sensitivity(ce_accel *a, const float sp[3])
{
    int i;
    if (!comp_ok(a))
        return -1;
    for (i = 0; i < 3; i++)
        a->comp_sens[i] = sp[i];
    return 0;
}

int ce_accel_comp_reset_sensitivity(ce_accel *a)
{
    int i;
    if (!comp_ok(a))
        return -1;
    for (i = 0; i < 3; i++)
        a->comp_sens[i] = H12_COMP_SENS;
    return 0;
}
