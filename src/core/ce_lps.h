/* ce_lps.h - ST LPS22HB / LPS22HH / LPS25HB barometric pressure sensor on I2C (Proteus,
 * uaEFI, hd81) (universal C). */
#ifndef CE_LPS_H
#define CE_LPS_H

#include "ce_i2c.h"

P_BEGIN_DECLS

#define CE_LPS_ADDR 0x5C
#define CE_LPS_ID_LPS22 0xB1u
#define CE_LPS_ID_LPS22HH 0xB3u
#define CE_LPS_ID_LPS25 0xBDu

typedef enum { CE_LPS_TYPE_LPS22 = 0, CE_LPS_TYPE_LPS25 = 1 } ce_lps_type;

typedef struct ce_lps {
    ce_i2c_bus *bus;
    int type;
    int has_init;
    p_u8 who_am_i;               /* identity read by init, 0 if never read or the transfer failed */
    float temperature;           /* chip temperature of the latest read that had one, deg C */
    float pressure_kpa;
    int last_status;             /* result of the latest single register read */
} ce_lps;

/* Identifies the chip and starts it (7 Hz, block data update). 0, or -1 for a missing or
 * unknown chip (hasInit stays 0). */
int ce_lps_init(ce_lps *l, ce_i2c_bus *bus);
/* readPressureKpa: 0 and the value, or -1 (no data yet, or outside 50..120 kPa). */
int ce_lps_read(ce_lps *l, float *kpa);

P_END_DECLS

#endif
