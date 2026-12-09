/* ce_accel.c - LIS2DW12, LIS2DH12 (LSM303AGR driver), LIS302DL and LIS3DSH
 * accelerometers (universal C).
 * Translated from rusEFI firmware/hw_layer/sensors/accelerometer.cpp and the
 * ChibiOS-Contrib drivers it uses, firmware/ChibiOS/os/ex/devices/ST/lis2dw12.c/.h and
 * lsm303agr.c/.h (Rocco Marco Guglielmi, GPL v3), lis302dl.c/.h and lis3dsh.c/.h
 * (Stefano Marzo, Giovanni Di Sirio; Apache 2.0 licensed originals), at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Only the SPI paths, with the settings
 * accelerometer.cpp configures: LIS2DW12 25 Hz / high performance / low-power mode 2 /
 * bandwidth ODR/4 (BW bits 0x40) / 4 g, LIS2DH12 50 Hz / 4 g, LIS302DL 100 Hz / 8 g,
 * LIS3DSH 50 Hz / 4 g. As in accelerometerInit the chips are probed in the order
 * LIS2DW12, LIS2DH12, LIS302DL, LIS3DSH by WHO_AM_I; which of them are built in is a
 * board choice (hellen boards: LIS2DH12; STM32F4 Discovery: LIS302DL, LIS3DSH), here
 * the cfg `chips` mask (default all four). Deviations: 16 bit and 8 bit sign extension
 * by subtraction; the 5/10 ms transient recovery sleeps are the caller's. Quirks kept:
 * lis2dw12.c's raw value is (lo | hi << 8) in an int32_t, NOT sign extended (negative
 * acceleration reads as 65536 - |counts|) and its sensitivity 0.488 * 0.00980665 per
 * count at 4 g is not milli-g; lsm303agr.c's sensitivity 0.12 treats the left-justified
 * 16 bit value like a 12 bit one (the same in rusEFI). */
#include "ce_accel.h"

#define W12_RW 0x80u
#define W12_AD_MASK 0x7Fu
#define W12_WHO 0x0Fu
#define W12_CTRL1 0x20u
#define W12_CTRL2 0x21u
#define W12_OUT_X_L 0x28u
#define W12_ID 0x44u
#define W12_CR1_ODR_25 0x30u
#define W12_CR1_HP 0x04u
#define W12_CR1_LPMODE2 0x01u
#define W12_CR2_IF_ADD_INC 0x04u
#define W12_CR2_BDU 0x08u
#define W12_CR6_BW_ODR4 0x40u
#define W12_CR6_FS_4G 0x10u
#define W12_CR6_FDS_LPF 0x00u
#define W12_CR6_LOW_NOISE 0x04u

#define H12_RD 0x80u
#define H12_MS 0x40u
#define H12_AD_MASK 0x3Fu
#define H12_WHO 0x0Fu
#define H12_CTRL1 0x20u
#define H12_OUT_X_L 0x28u
#define H12_ID 0x33u
#define H12_CR1_XYZ 0x07u
#define H12_ODR_50 0x40u
#define H12_FS_4G 0x10u

#define L302_RW 0x80u
#define L302_MS 0x40u
#define L302_WHO 0x0Fu
#define L302_CTRL1 0x20u
#define L302_OUT_X 0x29u
#define L302_ID 0x3Bu
#define L302_CR1_XYZEN 0x07u
#define L302_CR1_PD 0x40u
#define L302_FS_8G 0x20u
#define L302_ODR_100 0x00u
#define L302_SENS_8G 72.0f

#define L3D_RW 0x80u
#define L3D_WHO 0x0Fu
#define L3D_CTRL4 0x20u
#define L3D_CTRL5 0x24u
#define L3D_CTRL6 0x25u
#define L3D_OUT_X_L 0x28u
#define L3D_ID 0x3Fu
#define L3D_CR4_XYZEN 0x07u
#define L3D_ODR_50 0x50u
#define L3D_FS_4G 0x08u
#define L3D_CR6_ADD_INC 0x10u
#define L3D_SENS_4G 0.12f

void ce_accel_defaults(ce_accel_cfg *cfg)
{
    cfg->use_imu = 0;
    cfg->dev = 0;
    cfg->chips = CE_ACCEL_ALL_CHIPS;
}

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

int ce_accel_init(ce_accel *a, const ce_spi *bus, const ce_accel_cfg *cfg)
{
    p_u8 id = 0;
    int i;

    a->bus = *bus;
    a->cfg = *cfg;
    a->type = CE_ACCEL_NONE;
    a->lat = a->lon = a->vert = 0.0f;
    for (i = 0; i < 3; i++) {
        a->sens[i] = 0.0f;
        a->bias[i] = 0.0f;
    }

    /* LIS2DW12: lis2dw12Start. WHO_AM_I read as 0x0F | 0x80; then address increment (and
     * BDU) first, then CTRL_REG1..CTRL_REG6 in one write (write command = reg & 0x7F) */
    if ((a->cfg.chips & CE_ACCEL_CHIP_LIS2DW12) && rd(a, (p_u8)(W12_WHO | W12_RW), &id, 1) == 0 &&
        id == W12_ID) {
        p_u8 cr[6];
        p_u8 c2 = (p_u8)(W12_CR2_IF_ADD_INC | W12_CR2_BDU);
        cr[0] = (p_u8)(W12_CR1_ODR_25 | W12_CR1_HP | W12_CR1_LPMODE2);
        cr[1] = c2;
        cr[2] = cr[3] = cr[4] = 0;
        cr[5] = (p_u8)(W12_CR6_BW_ODR4 | W12_CR6_FS_4G | W12_CR6_FDS_LPF | W12_CR6_LOW_NOISE);
        wr(a, (p_u8)(W12_CTRL2 & W12_AD_MASK), &c2, 1);
        wr(a, (p_u8)(W12_CTRL1 & W12_AD_MASK), cr, 6);
        for (i = 0; i < 3; i++)
            a->sens[i] = 0.488f * 0.00980665f;      /* LIS2DW12_ACC_SENS_4G */
        a->type = CE_ACCEL_LIS2DW12;
        return a->type;
    }
    /* LIS2DH12 through lsm303agrStart: WHO_AM_I (0x0F | MS | RD) must be 0x33; then
     * CTRL_REG1_A..CTRL_REG4_A in one write (reg | MS). The compass writes of that driver
     * are not sent in SPI mode. */
    if ((a->cfg.chips & CE_ACCEL_CHIP_LIS2DH12) &&
        rd(a, (p_u8)((H12_WHO & H12_AD_MASK) | H12_MS | H12_RD), &id, 1) == 0 && id == H12_ID) {
        p_u8 cr[4];
        cr[0] = (p_u8)(H12_CR1_XYZ | H12_ODR_50);
        cr[1] = 0;
        cr[2] = 0;
        cr[3] = H12_FS_4G;
        wr(a, (p_u8)((H12_CTRL1 & H12_AD_MASK) | H12_MS), cr, 4);
        for (i = 0; i < 3; i++)
            a->sens[i] = 0.120f;                    /* LSM303AGR_ACC_SENS_4G */
        a->type = CE_ACCEL_LIS2DH12;
        return a->type;
    }
    /* LIS302DL */
    if ((a->cfg.chips & CE_ACCEL_CHIP_LIS302DL) && rd(a, (p_u8)(L302_WHO | L302_RW), &id, 1) == 0 &&
        id == L302_ID) {
        p_u8 cr[2];
        cr[0] = (p_u8)(L302_CR1_XYZEN | L302_CR1_PD | L302_ODR_100 | L302_FS_8G);
        cr[1] = 0;
        wr(a, (p_u8)(L302_CTRL1 | L302_MS), cr, 2);    /* two registers: multi-write */
        for (i = 0; i < 3; i++)
            a->sens[i] = L302_SENS_8G;
        a->type = CE_ACCEL_LIS302DL;
        return a->type;
    }
    /* LIS3DSH */
    if ((a->cfg.chips & CE_ACCEL_CHIP_LIS3DSH) && rd(a, (p_u8)(L3D_WHO | L3D_RW), &id, 1) == 0 &&
        id == L3D_ID) {
        p_u8 c;
        c = (p_u8)(L3D_CR4_XYZEN | L3D_ODR_50);
        wr(a, L3D_CTRL4, &c, 1);
        /* rusEFI's lis3dsh.c ORs the anti-aliasing bits in only under LIS3DSH_USE_ADVANCED
         * (FALSE, no board sets it), so CTRL_REG5 is the full scale alone; no BDU bits in
         * CTRL_REG4/6 either */
        c = L3D_FS_4G;
        wr(a, L3D_CTRL5, &c, 1);
        c = L3D_CR6_ADD_INC;
        wr(a, L3D_CTRL6, &c, 1);
        for (i = 0; i < 3; i++)
            a->sens[i] = L3D_SENS_4G;
        a->type = CE_ACCEL_LIS3DSH;
        return a->type;
    }
    return CE_ACCEL_NONE;
}

int ce_accel_read_mg(ce_accel *a, float mg[3])
{
    int i;
    long raw[3];

    if (a->type == CE_ACCEL_LIS2DW12) {
        p_u8 b[6];
        if (rd(a, (p_u8)(W12_OUT_X_L | W12_RW), b, 6) != 0)
            return -1;
        for (i = 0; i < 3; i++)     /* unsigned 16 bit, as lis2dw12.c (see the header) */
            raw[i] = (long)b[2 * i] + ((long)b[2 * i + 1] << 8);
    } else if (a->type == CE_ACCEL_LIS2DH12) {
        p_u8 b[6];
        if (rd(a, (p_u8)((H12_OUT_X_L & H12_AD_MASK) | H12_MS | H12_RD), b, 6) != 0)
            return -1;
        for (i = 0; i < 3; i++) {
            long v = (long)b[2 * i] + ((long)b[2 * i + 1] << 8);
            raw[i] = v >= 32768L ? v - 65536L : v;             /* int16_t */
        }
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
        for (i = 0; i < 3; i++) {
            long v = (long)b[2 * i] + ((long)b[2 * i + 1] << 8);
            raw[i] = v >= 32768L ? v - 65536L : v;             /* int16_t */
        }
    } else {
        return -1;
    }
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
