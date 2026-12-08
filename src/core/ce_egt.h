/* ce_egt.h - MAX31855 / MAX31856 / MAX6675 thermocouple converters on SPI (universal C).
 * Up to CE_EGT_CHANNELS chips, one chip select each; the chip type is detected on the
 * first read, as rusEFI's Max3185xRead does. */
#ifndef CE_EGT_H
#define CE_EGT_H

#include "ce_hwio.h"

P_BEGIN_DECLS

#define CE_EGT_CHANNELS 8                /* EGT_CHANNEL_COUNT */
#define CE_EGT_REFRESH_MS 100            /* MAX3185X_REFRESH_TIME */
#define CE_EGT_MAX6675_REFRESH_MS 250    /* MAX6675_REFRESH_TIME */

typedef enum { CE_EGT_UNKNOWN = 0, CE_EGT_MAX31855 = 1, CE_EGT_MAX31856 = 2, CE_EGT_MAX6675 = 3 }
    ce_egt_type;

typedef enum {
    CE_EGT_OK = 0, CE_EGT_OPEN_CIRCUIT = 1, CE_EGT_SHORT_TO_GND = 2, CE_EGT_SHORT_TO_VCC = 3,
    CE_EGT_NO_REPLY = 4, CE_EGT_NOT_ENABLED = 5
} ce_egt_state;

typedef struct ce_egt_cfg {
    p_u8 cs_used[CE_EGT_CHANNELS];       /* max31855_cs[i] is a valid pin */
} ce_egt_cfg;

typedef struct ce_egt {
    ce_spi bus;
    ce_egt_cfg cfg;
    p_u8 types[CE_EGT_CHANNELS];
} ce_egt;

void ce_egt_defaults(ce_egt_cfg *cfg);
/* The SPI callback's `dev` is the channel number. */
void ce_egt_init(ce_egt *e, const ce_spi *bus, const ce_egt_cfg *cfg);
/* getMax3185xEgtValues: temperature and cold junction temperature in degrees C (either
 * pointer may be 0). A NO_REPLY forgets the chip type, so the next call detects again. */
int ce_egt_read(ce_egt *e, int channel, float *temp, float *cold_junction);
/* Pause before the next pass: 250 ms when any chip is a MAX6675, else 100 ms. */
unsigned ce_egt_refresh_ms(const ce_egt *e);
const char *ce_egt_state_name(int state);
const char *ce_egt_type_name(int type);

P_END_DECLS

#endif
