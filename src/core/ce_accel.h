/* ce_accel.h - SPI accelerometers (universal C): LIS302DL and LIS3DSH, the MEMS parts of
 * the STM32F4 Discovery boards, as rusEFI's accelerometer.cpp uses them through the
 * ChibiOS-Contrib drivers. The Bosch YRS 3 yaw rate sensor of yaw_rate_sensor.cpp has no
 * code in rusEFI (its init function is empty), so there is nothing to translate. */
#ifndef CE_ACCEL_H
#define CE_ACCEL_H

#include "ce_hwio.h"

P_BEGIN_DECLS

typedef enum { CE_ACCEL_NONE = 0, CE_ACCEL_LIS302DL = 3, CE_ACCEL_LIS3DSH = 4 } ce_accel_type;

typedef struct ce_accel_cfg {
    p_u8 use_imu;               /* useSpiImu: publish the readings */
    p_u8 dev;                   /* chip select index for the SPI callback (accelerometerCsPin) */
    p_u8 lis3dsh_antialias;     /* LIS3DSH_ACC_BW_50HZ (0xC0) as accelerometer.cpp configures it */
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
