/* ce_accel.h - SPI accelerometers (universal C): LIS2DW12, LIS2DH12 (the LSM303AGR
 * driver; on every Hellen board), LIS302DL and LIS3DSH (STM32F4 Discovery), as rusEFI's
 * accelerometer.cpp uses them through the ChibiOS drivers. The Bosch YRS 3 yaw rate sensor
 * of yaw_rate_sensor.cpp has no code in rusEFI (its init function is empty), so there is
 * nothing to translate. */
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

typedef struct ce_accel_cfg {
    p_u8 use_imu;               /* useSpiImu: publish the readings */
    p_u8 dev;                   /* chip select index for the SPI callback (accelerometerCsPin) */
    p_u8 chips;                 /* CE_ACCEL_CHIP_* mask, default all (a board build setting) */
} ce_accel_cfg;

typedef struct ce_accel {
    ce_spi bus;
    ce_accel_cfg cfg;
    int type;
    float sens[3];              /* mg per count */
    float bias[3];
    float lat, lon, vert;       /* G, engine->sensors.accelerometer */
} ce_accel;

void ce_accel_defaults(ce_accel_cfg *cfg);
/* initAccelerometer: tries each supported chip by its WHO_AM_I and starts the one found;
 * returns the type, or CE_ACCEL_NONE. */
int ce_accel_init(ce_accel *a, const ce_spi *bus, const ce_accel_cfg *cfg);
/* "cooked" milli-g for the three axes (value * sensitivity - bias); 0 or -1. */
int ce_accel_read_mg(ce_accel *a, float mg[3]);
/* AccelController::PeriodicTask: reads and, with use_imu, publishes lat/lon/vert in G. */
int ce_accel_poll(ce_accel *a);

P_END_DECLS

#endif
