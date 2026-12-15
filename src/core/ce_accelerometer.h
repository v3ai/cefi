/* ce_accelerometer.h - accelerometers (universal C): LIS2DW12, LIS2DH12 (the LSM303AGR driver; on
 * every Hellen board), LIS302DL and LIS3DSH (STM32F4 Discovery), as rusEFI's
 * accelerometer.cpp uses them through the ChibiOS drivers. SPI for all four, I2C for the
 * LSM303AGR (the only one of the four drivers that has I2C code), with its compass, the
 * bias / sensitivity / full scale setters and the stop functions. The Bosch YRS 3 yaw rate
 * sensor of yaw_rate_sensor.cpp has no code in rusEFI (its init function is empty), so
 * there is nothing to translate. */
#ifndef CE_ACCELEROMETER_H
#define CE_ACCELEROMETER_H

#include "ce_i2c.h"
#include "ce_spi.h"

P_BEGIN_DECLS

/* the values of rusEFI's AccelType_t */
typedef enum {
    CE_ACCM_NONE = 0,
    CE_ACCM_LIS2DW12 = 1,
    CE_ACCM_LIS2DH12 = 2,
    CE_ACCM_LIS302DL = 3,
    CE_ACCM_LIS3DSH = 4
} ce_accm_type;

/* cfg.chips bits: the drivers a board builds in (EFI_ONBOARD_MEMS_*); probed in the order
 * LIS2DW12, LIS2DH12, LIS302DL, LIS3DSH as accelerometer.cpp does */
#define CE_ACCM_CHIP_LIS2DW12 1u
#define CE_ACCM_CHIP_LIS2DH12 2u
#define CE_ACCM_CHIP_LIS302DL 4u
#define CE_ACCM_CHIP_LIS3DSH 8u
#define CE_ACCM_ALL_CHIPS 15u

/* Full scale register values (the ChibiOS-Contrib enums). LIS2DW12 and LIS2DH12 (the FS
 * bits of CTRL_REG6 / CTRL_REG4_A): */
#define CE_ACCM_FS_2G 0x00u
#define CE_ACCM_FS_4G 0x10u
#define CE_ACCM_FS_8G 0x20u
#define CE_ACCM_FS_16G 0x30u
/* LIS3DSH (CTRL_REG5); the LIS302DL has 2 g 0x00 and 8 g 0x20 (CE_ACCM_FS_8G) only */
#define CE_ACCM_L3D_FS_2G 0x00u
#define CE_ACCM_L3D_FS_4G 0x08u
#define CE_ACCM_L3D_FS_6G 0x10u
#define CE_ACCM_L3D_FS_8G 0x18u
#define CE_ACCM_L3D_FS_16G 0x20u

typedef struct ce_accm_cfg {
    p_u8 chips;                 /* CE_ACCM_CHIP_* mask, default all (a board build setting) */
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
} ce_accm_cfg;

typedef struct ce_accm {
    const ce_spi_ops *bus;
    ce_i2c_bus *i2c;
    int use_i2c;                /* only the LSM303AGR driver has an I2C path in rusEFI */
    ce_accm_cfg cfg;
    int type;
    float fs_g;                 /* accfullscale: the full scale in g */
    float sens[3];              /* mg per count */
    float bias[3];
    float comp_fs;              /* compfullscale: 50 */
    float comp_sens[3];
    float comp_bias[3];
    float lat, lon, vert;       /* G, engine->sensors.accelerometer */
} ce_accm;

void ce_accm_defaults(ce_accm_cfg *cfg);
/* initAccelerometer: tries each supported chip by its WHO_AM_I and starts the one found;
 * returns the type, or CE_ACCM_NONE. SPI, all four chips. */
int ce_accm_init(ce_accm *a, const ce_spi_ops *bus, const ce_accm_cfg *cfg);
/* The same over I2C (lsm303agrStart with LSM303AGR_USE_I2C; accelerometer address 0x19,
 * compass 0x1E). Only the LIS2DH12 / LSM303AGR is probed: the other three drivers of
 * rusEFI have no I2C code. Returns CE_ACCM_LIS2DH12 or CE_ACCM_NONE. */
int ce_accm_init_i2c(ce_accm *a, ce_i2c_bus *bus, const ce_accm_cfg *cfg);
/* lis2dw12Stop, lsm303agrStop, lis302dlStop, lis3dshStop: power the chip down */
void ce_accm_stop(ce_accm *a);
/* AccelerometerReadRaw: the counts; 0 or -1 */
int ce_accm_read_raw(ce_accm *a, long raw[3]);
/* "cooked" milli-g for the three axes (value * sensitivity - bias); 0 or -1. */
int ce_accm_read_mg(ce_accm *a, float mg[3]);
/* AccelController::PeriodicTask (every 20 ms): reads and, with use_imu (the tune's useSpiImu),
 * publishes lat/lon/vert in G. */
int ce_accm_poll(ce_accm *a, int use_imu);

/* AccelerometerSetBias / ResetBias / SetSensitivity / ResetSensitivity / SetFullScale.
 * Bias is milli-g, sensitivity milli-g per count, fs a register value as in the cfg.
 * The LIS2DW12 and LIS302DL drivers keep the bias as int32_t (truncated). They return 0, or
 * -1 where the driver returns MSG_RESET (an unknown full scale; also rusEFI's LIS2DW12
 * reset at 2 g, see ce_accelerometer.c). Re-calibrate after a full scale change. */
int ce_accm_set_bias(ce_accm *a, const float bp[3]);
int ce_accm_reset_bias(ce_accm *a);
int ce_accm_set_sensitivity(ce_accm *a, const float sp[3]);
int ce_accm_reset_sensitivity(ce_accm *a);
int ce_accm_set_full_scale(ce_accm *a, p_u8 fs);

/* The LSM303AGR compass (I2C only: the SPI mode of the driver has no compass): raw
 * counts, cooked (value * sensitivity - bias, sensitivity 0.00015) and the setters.
 * -1 when this is not an I2C LIS2DH12. */
int ce_accm_comp_read_raw(ce_accm *a, long raw[3]);
int ce_accm_comp_read(ce_accm *a, float out[3]);
int ce_accm_comp_set_bias(ce_accm *a, const float bp[3]);
int ce_accm_comp_reset_bias(ce_accm *a);
int ce_accm_comp_set_sensitivity(ce_accm *a, const float sp[3]);
int ce_accm_comp_reset_sensitivity(ce_accm *a);

P_END_DECLS

#endif
