/* ce_xadc.h - external ADC chips: ADS1015 (I2C), ADS7128 (I2C, ADC and GPIO) and
 * MCP3208 (SPI) (universal C). Settings come from the structs below; see
 * ce_ads7128_defaults. */
#ifndef CE_XADC_H
#define CE_XADC_H

#include "ce_i2c.h"
#include "ce_spi.h"

P_BEGIN_DECLS

/* ---- ADS1015 ---- */
#define CE_ADS1015_ADDR 0x48

typedef struct ce_ads1015 {
    ce_i2c_bus *bus;
    int has_init;
} ce_ads1015;

/* Checks the chip is there (its LO_THRESH register holds 0x8000 after reset); 0 or -1. */
int ce_ads1015_init(ce_ads1015 *a, ce_i2c_bus *bus);
/* Volts (+-6.144 V full scale, 12 bits) at input 0..3; -1 on bus error or when the
 * conversion does not finish (rusEFI waits forever). *volts only valid on 0. */
int ce_ads1015_read(ce_ads1015 *a, int channel, float *volts);
int ce_ads1015_read_all(ce_ads1015 *a, float volts[4]);

/* ---- ADS7128 ---- */
#define CE_ADS7128_IOS 8
#define CE_ADS7128_MAX_VALUE 65535L        /* ADS7128_MAX_ADC_VALUE: 16 bit */

typedef enum {
    CE_ADS7128_DISABLED = 0, CE_ADS7128_WAIT_INIT, CE_ADS7128_READY, CE_ADS7128_FAILED
} ce_ads7128_drv_state;

typedef enum {                    /* the iomode_t values rusEFI maps to */
    CE_ADS_PIN_ANALOG = 0, CE_ADS_PIN_INPUT, CE_ADS_PIN_OUT_PUSHPULL, CE_ADS_PIN_OUT_OPENDRAIN
} ce_ads7128_pin_mode;

typedef struct ce_ads7128_cfg {
    p_u8 i2c_addr;                /* ads7128_config i2c_addr; 0 = not present */
    float vref;                   /* ads7128_config vref, volts */
} ce_ads7128_cfg;

typedef struct ce_ads7128 {
    ce_i2c_bus *bus;
    ce_ads7128_cfg cfg;
    p_u8 gpio_mask;               /* IOs in GPIO mode (PIN_CFG) */
    p_u8 gpio_out_mask;           /* GPIO_CFG */
    p_u8 gpio_pp_mask;            /* GPO_DRIVE_CFG */
    p_u8 gpio_out_state;          /* GPO_VALUE */
    p_u8 gpio_in_state;           /* GPI_VALUE */
    p_u8 status;
    int drv_state;
    int need_init;
    int errors;
    int init_cnt;
    int has_samples;
    p_u16 raw[CE_ADS7128_IOS];
} ce_ads7128;

void ce_ads7128_defaults(ce_ads7128_cfg *cfg);
/* ads7128_add + Ads7128::init: 0, -16 for no config/address, -2 without a bus. */
int ce_ads7128_init(ce_ads7128 *c, ce_i2c_bus *bus, const ce_ads7128_cfg *cfg);
/* One pass of rusEFI's driver thread for this chip (every 100 ms): initialises the
 * chip when needed, reads the 8 samples, writes and reads back the GPIOs. */
void ce_ads7128_poll(ce_ads7128 *c);
int ce_ads7128_set_pad_mode(ce_ads7128 *c, unsigned pin, int mode);
int ce_ads7128_write_pad(ce_ads7128 *c, unsigned pin, int value);
int ce_ads7128_read_pad(const ce_ads7128 *c, unsigned pin);
/* Raw 16 bit code and volts of an analog pin; -1 when not ready or the pin is a GPIO. */
int ce_ads7128_read_adc(const ce_ads7128 *c, unsigned pin, p_u16 *raw, float *volts);

/* ---- MCP3208 ---- */
typedef struct ce_mcp3208 {
    const ce_spi_ops *bus;
    int requested;
    int results[8];
    long events, errors;
} ce_mcp3208;

void ce_mcp3208_init(ce_mcp3208 *m, const ce_spi_ops *bus);
/* Builds the 3 byte request of createRequest(). */
void ce_mcp3208_request(int channel, p_u8 tx[3]);
/* One conversion; stores and returns it (0..4095), or -1 on a bus error or a reply the
 * rusEFI check rejects (first byte 0xFF, second byte 111xxxxx). */
int ce_mcp3208_read(ce_mcp3208 *m, int channel);
int ce_mcp3208_value(const ce_mcp3208 *m, int channel);

P_END_DECLS

#endif
