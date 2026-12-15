/* ce_dac.h - the on-chip DAC (two outputs) and the MCP4728 I2C DAC, 20 outputs on five
 * chips (universal C). */
#ifndef CE_DAC_H
#define CE_DAC_H

#include "ce_i2c.h"

P_BEGIN_DECLS

/* ---- on-chip DAC (hw_layer/drivers/dac.cpp) ---- */
#define CE_DAC_OUTPUTS 2

typedef struct ce_dac_cfg {
    p_u8 pin_used[CE_DAC_OUTPUTS];  /* dacOutputPins[i] is a valid pin */
    float vcc;                      /* adcVcc, volts (rusEFI default 3.0; 5 on some boards) */
} ce_dac_cfg;

/* The peripheral: start() brings the DAC driver `driver` up (12 bit, right aligned,
 * initial value 4095 = VCC, as makeDacConfig), put() writes a 12 bit code. */
typedef struct ce_dac_hw {
    void *ctx;
    void (*start)(void *ctx, int driver);
    void (*put)(void *ctx, int driver, unsigned value);
} ce_dac_hw;

typedef struct ce_dac {
    ce_dac_cfg cfg;
    ce_dac_hw hw;
    p_u8 started[CE_DAC_OUTPUTS];
    p_u8 configured[CE_DAC_OUTPUTS];
    float last[CE_DAC_OUTPUTS];
} ce_dac;

void ce_dac_defaults(ce_dac_cfg *cfg);
void ce_dac_reset(ce_dac *d);                        /* rusEFI resetDacForUnitTest */
/* initDac: marks the configured outputs and starts both drivers once if any is used. */
void ce_dac_init(ce_dac *d, const ce_dac_cfg *cfg, const ce_dac_hw *hw);
/* setDacVoltage: clamped to 0..vcc; ignored for an invalid channel or an output that is
 * not configured and started. */
void ce_dac_set_voltage(ce_dac *d, int channel, float voltage);
float ce_dac_last_voltage(const ce_dac *d, int channel);

/* ---- MCP4728 (hw_layer/drivers/mcp4728.cpp) ---- */
#define CE_MCP4728_CHIPS 5
#define CE_MCP4728_CHANNELS (4 * CE_MCP4728_CHIPS)
#define CE_MCP4728_MAX 4095

/* The bit-banged lines address programming needs (rusEFI BitbangI2c + LDAC pin). */
typedef struct ce_mcp4728_pins {
    void *ctx;
    void (*start)(void *ctx);
    void (*stop)(void *ctx);
    void (*send_bit)(void *ctx, int bit);
    int (*read_bit)(void *ctx);               /* SDA level (0 = ACK) */
    void (*sda_high)(void *ctx);
    void (*set_ldac)(void *ctx, int high);
    void (*wait_eeprom)(void *ctx);           /* the 100 ms EEPROM cycle */
    int (*lock)(void *ctx);                   /* 0 = got the bus; unlock follows */
    void (*unlock)(void *ctx);
} ce_mcp4728_pins;

typedef struct ce_mcp4728 {
    ce_i2c_bus *bus;
    ce_mcp4728_pins pins;
    int initialized;
} ce_mcp4728;

/* initPins, minus the pin ownership checks the platform does: always succeeds. `pins`
 * may be 0 when programAddress is not needed. */
int ce_mcp4728_init(ce_mcp4728 *m, ce_i2c_bus *bus, const ce_mcp4728_pins *pins);
/* Channels are 1 based. VDD reference, normal power, gain 1, update immediately. */
int ce_mcp4728_set_value(ce_mcp4728 *m, int channel, int value);
int ce_mcp4728_set_voltage(ce_mcp4728 *m, int channel, float voltage, float vcc);
int ce_mcp4728_set_chip_values(ce_mcp4728 *m, int address, const p_u16 values[4]);
/* One-time EEPROM programming of the chip at factory address 0 to `address` (0..7). */
int ce_mcp4728_program_address(ce_mcp4728 *m, int address);

P_END_DECLS

#endif
