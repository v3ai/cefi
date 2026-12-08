/* ce_accel.c - LIS302DL and LIS3DSH accelerometers (universal C).
 * Translated from rusEFI firmware/hw_layer/sensors/accelerometer.cpp and the
 * ChibiOS-Contrib drivers it uses, firmware/ChibiOS/os/ex/devices/ST/lis302dl.c/.h and
 * lis3dsh.c/.h (Stefano Marzo, Giovanni Di Sirio; Apache 2.0 licensed originals), at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Only the SPI paths, the LIS302DL at 8 g /
 * 100 Hz and the LIS3DSH at 4 g / 50 Hz as accelerometer.cpp configures them, are
 * translated. Deviation: 16 bit and 8 bit sign extension by subtraction. */
#include "ce_accel.h"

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
    p_u8 tx[4];
    size_t i;
    if (n > 3)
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

    /* LIS302DL */
    if (rd(a, (p_u8)(L302_WHO | L302_RW), &id, 1) == 0 && id == L302_ID) {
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
    if (rd(a, (p_u8)(L3D_WHO | L3D_RW), &id, 1) == 0 && id == L3D_ID) {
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

    if (a->type == CE_ACCEL_LIS302DL) {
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
