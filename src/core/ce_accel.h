/* ce_accel.h - accelerometers (universal C): LIS2DW12, LIS2DH12 (the LSM303AGR driver; on
 * every Hellen board), LIS302DL and LIS3DSH (STM32F4 Discovery), as rusEFI's
 * accelerometer.cpp uses them through the ChibiOS drivers. SPI for all four, I2C for the
 * LSM303AGR (the only one of the four drivers that has I2C code), with its compass, the
 * bias / sensitivity / full scale setters and the stop functions. The Bosch YRS 3 yaw rate
 * sensor of yaw_rate_sensor.cpp has no code in rusEFI (its init function is empty), so
 * there is nothing to translate. */
#ifndef CE_ACCEL_H
#define CE_ACCEL_H

#include "ce_hwio.h"

P_BEGIN_DECLS

/* the values of rusEFI's AccelType_t */
typedef enum {
    CE_ACCEL_NONE = 0,
    CE_ACCEL_LIS2DW12 = 1,
    CE_ACCEL_LIS2DH12 = 2,
    CE_ACCEL_LIS302DL = 3,
    CE_ACCEL_LIS3DSH = 4
} ce_accel_type;

/* cfg.chips bits: the drivers a board builds in (EFI_ONBOARD_MEMS_*); probed in the order
 * LIS2DW12, LIS2DH12, LIS302DL, LIS3DSH as accelerometer.cpp does */
#define CE_ACCEL_CHIP_LIS2DW12 1u
#define CE_ACCEL_CHIP_LIS2DH12 2u
#define CE_ACCEL_CHIP_LIS302DL 4u
#define CE_ACCEL_CHIP_LIS3DSH 8u
#define CE_ACCEL_ALL_CHIPS 15u

/* Full scale register values (the ChibiOS-Contrib enums). LIS2DW12 and LIS2DH12 (the FS
 * bits of CTRL_REG6 / CTRL_REG4_A): */
#define CE_ACCEL_FS_2G 0x00u
#define CE_ACCEL_FS_4G 0x10u
#define CE_ACCEL_FS_8G 0x20u
#define CE_ACCEL_FS_16G 0x30u
/* LIS3DSH (CTRL_REG5); the LIS302DL has 2 g 0x00 and 8 g 0x20 (CE_ACCEL_FS_8G) only */
#define CE_ACCEL_L3D_FS_2G 0x00u
#define CE_ACCEL_L3D_FS_4G 0x08u
#define CE_ACCEL_L3D_FS_6G 0x10u
#define CE_ACCEL_L3D_FS_8G 0x18u
#define CE_ACCEL_L3D_FS_16G 0x20u

typedef struct ce_accel_cfg {
    p_u8 use_imu;               /* useSpiImu: publish the readings */
    p_u8 dev;                   /* chip select index for the SPI callback (accelerometerCsPin) */
    p_u8 chips;                 /* CE_ACCEL_CHIP_* mask, default all (a board build setting) */
    /* The per-chip register settings accelerometer.cpp configures (their defaults here).
     * LIS2DW12: accodr 25 Hz 0x30, accoutputresolution HP 0x04, acclowpowermode MODE2
     * 0x01, accbadwidthselect ODR/4 0x40, accfullscale 4 g 0x10 */
    p_u8 w12_odr, w12_res, w12_lp, w12_bw, w12_fs;
    /* LIS2DH12 / LSM303AGR: accfullscale 4 g 0x10, accodr 50 Hz 0x40, compodr 50 Hz 0x08 */
    p_u8 h12_fs, h12_odr, h12_comp_odr;
    /* LIS302DL: accfullscale 8 g 0x20, accodr 100 Hz 0x00 */
    p_u8 l302_fs, l302_odr;
    /* LIS3DSH: accfullscale 4 g 0x08, accodr 50 Hz 0x50 */
    p_u8 l3d_fs, l3d_odr;
    /* rusEFI's accsensitivity / accbias / compsensitivity / compbias pointers (three
     * values each, NULL: the datasheet sensitivity and zero bias); read at init only */
    const float *sens;
    const float *bias;
    const float *comp_sens;
    const float *comp_bias;
} ce_accel_cfg;

typedef struct ce_accel {
    ce_spi bus;
    ce_i2c i2c;
    int use_i2c;                /* only the LSM303AGR driver has an I2C path in rusEFI */
    ce_accel_cfg cfg;
    int type;
    float fs_g;                 /* accfullscale: the full scale in g */
    float sens[3];              /* mg per count */
    float bias[3];
    float comp_fs;              /* compfullscale: 50 */
    float comp_sens[3];
    float comp_bias[3];
    float lat, lon, vert;       /* G, engine->sensors.accelerometer */
} ce_accel;

void ce_accel_defaults(ce_accel_cfg *cfg);
/* initAccelerometer: tries each supported chip by its WHO_AM_I and starts the one found;
 * returns the type, or CE_ACCEL_NONE. SPI, all four chips. */
int ce_accel_init(ce_accel *a, const ce_spi *bus, const ce_accel_cfg *cfg);
/* The same over I2C (lsm303agrStart with LSM303AGR_USE_I2C; accelerometer address 0x19,
 * compass 0x1E). Only the LIS2DH12 / LSM303AGR is probed: the other three drivers of
 * rusEFI have no I2C code. Returns CE_ACCEL_LIS2DH12 or CE_ACCEL_NONE. */
int ce_accel_init_i2c(ce_accel *a, const ce_i2c *bus, const ce_accel_cfg *cfg);
/* lis2dw12Stop, lsm303agrStop, lis302dlStop, lis3dshStop: power the chip down */
void ce_accel_stop(ce_accel *a);
/* AccelerometerReadRaw: the counts; 0 or -1 */
int ce_accel_read_raw(ce_accel *a, long raw[3]);
/* "cooked" milli-g for the three axes (value * sensitivity - bias); 0 or -1. */
int ce_accel_read_mg(ce_accel *a, float mg[3]);
/* AccelController::PeriodicTask: reads and, with use_imu, publishes lat/lon/vert in G. */
int ce_accel_poll(ce_accel *a);

/* AccelerometerSetBias / ResetBias / SetSensitivity / ResetSensitivity / SetFullScale.
 * Bias is milli-g, sensitivity milli-g per count, fs a register value as in the cfg.
 * The LIS2DW12 and LIS302DL drivers keep the bias as int32_t (truncated). They return 0, or
 * -1 where the driver returns MSG_RESET (an unknown full scale; also rusEFI's LIS2DW12
 * reset at 2 g, see ce_accel.c). Re-calibrate after a full scale change. */
int ce_accel_set_bias(ce_accel *a, const float bp[3]);
int ce_accel_reset_bias(ce_accel *a);
int ce_accel_set_sensitivity(ce_accel *a, const float sp[3]);
int ce_accel_reset_sensitivity(ce_accel *a);
int ce_accel_set_full_scale(ce_accel *a, p_u8 fs);

/* The LSM303AGR compass (I2C only: the SPI mode of the driver has no compass): raw
 * counts, cooked (value * sensitivity - bias, sensitivity 0.00015) and the setters.
 * -1 when this is not an I2C LIS2DH12. */
int ce_accel_comp_read_raw(ce_accel *a, long raw[3]);
int ce_accel_comp_read(ce_accel *a, float out[3]);
int ce_accel_comp_set_bias(ce_accel *a, const float bp[3]);
int ce_accel_comp_reset_bias(ce_accel *a);
int ce_accel_comp_set_sensitivity(ce_accel *a, const float sp[3]);
int ce_accel_comp_reset_sensitivity(ce_accel *a);

P_END_DECLS

#endif
