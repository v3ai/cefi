/* ce_accelerometer.h - SPI accelerometers (universal C): LIS2DW12, LIS2DH12 (the LSM303AGR
 * driver; on every Hellen board), LIS302DL and LIS3DSH (STM32F4 Discovery), as rusEFI's
 * accelerometer.cpp uses them through the ChibiOS drivers. The Bosch YRS 3 yaw rate sensor
 * of yaw_rate_sensor.cpp has no code in rusEFI (its init function is empty), so there is
 * nothing to translate. */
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

typedef struct ce_accm_cfg {
    p_u8 chips;                 /* CE_ACCM_CHIP_* mask, default all (a board build setting) */
} ce_accm_cfg;

typedef struct ce_accm {
    const ce_spi_ops *bus;
    ce_accm_cfg cfg;
    int type;
    float sens[3];              /* mg per count */
    float bias[3];
    float lat, lon, vert;       /* G, engine->sensors.accelerometer */
} ce_accm;

void ce_accm_defaults(ce_accm_cfg *cfg);
/* initAccelerometer: tries each supported chip by its WHO_AM_I and starts the one found;
 * returns the type, or CE_ACCM_NONE. */
int ce_accm_init(ce_accm *a, const ce_spi_ops *bus, const ce_accm_cfg *cfg);
/* "cooked" milli-g for the three axes (value * sensitivity - bias); 0 or -1. */
int ce_accm_read_mg(ce_accm *a, float mg[3]);
/* AccelController::PeriodicTask (every 20 ms): reads and, with use_imu (the tune's useSpiImu),
 * publishes lat/lon/vert in G. */
int ce_accm_poll(ce_accm *a, int use_imu);

P_END_DECLS

#endif
