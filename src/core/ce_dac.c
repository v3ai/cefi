/* ce_dac.c - on-chip DAC and MCP4728 (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/dac.cpp, dac.h, mcp4728.cpp and
 * mcp4728.h at 4185dc5, (C) rusEFI contributors, GPL v3. The ChibiOS DAC driver, the
 * pad modes and the bit-banged I2C class are replaced by the callback tables of
 * ce_dac.h; the checks and the frames are unchanged. Deviation: the voltage-to-code
 * conversion goes through ce_f2u (clamped) instead of a bare float-to-int cast. */
#include "ce_dac.h"
#include "ce_fmath.h"

void ce_dac_defaults(ce_dac_cfg *cfg)
{
    cfg->pin_used[0] = 0;
    cfg->pin_used[1] = 0;
    cfg->vcc = 3.0f;                 /* adcVcc default */
}

void ce_dac_reset(ce_dac *d)
{
    int i;
    for (i = 0; i < CE_DAC_OUTPUTS; i++) {
        d->started[i] = 0;
        d->configured[i] = 0;
        d->last[i] = 0.0f;
    }
}

void ce_dac_init(ce_dac *d, const ce_dac_cfg *cfg, const ce_dac_hw *hw)
{
    int i, used = 0;
    d->cfg = *cfg;
    d->hw = *hw;
    for (i = 0; i < CE_DAC_OUTPUTS; i++) {
        d->configured[i] = (p_u8)(cfg->pin_used[i] ? 1 : 0);
        if (d->configured[i])
            used = 1;
    }
    if (used) {
        /* the DAC peripheral changes the pin behaviour whatever the pin mode, so both
         * drivers are started, once */
        for (i = 0; i < CE_DAC_OUTPUTS; i++) {
            if (!d->started[i]) {
                if (d->hw.start)
                    d->hw.start(d->hw.ctx, i);
                d->started[i] = 1;
            }
        }
    }
}

void ce_dac_set_voltage(ce_dac *d, int channel, float voltage)
{
    if (channel < 0 || channel >= CE_DAC_OUTPUTS)
        return;
    /* a retained script must not write to a DAC left unconfigured */
    if (!d->configured[channel] || !d->started[channel])
        return;
    voltage = ce_fclamp(voltage, 0.0f, d->cfg.vcc);
    d->last[channel] = voltage;
    if (d->hw.put)
        d->hw.put(d->hw.ctx, channel, ce_f2u(voltage / d->cfg.vcc * 4095.0f));
}

float ce_dac_last_voltage(const ce_dac *d, int channel)
{
    return (channel >= 0 && channel < CE_DAC_OUTPUTS) ? d->last[channel] : 0.0f;
}

/* ---- MCP4728 ---- */
int ce_mcp4728_init(ce_mcp4728 *m, const ce_i2c *bus, const ce_mcp4728_pins *pins)
{
    size_t i;
    unsigned char *p = (unsigned char *)&m->pins;
    for (i = 0; i < sizeof(m->pins); i++)
        p[i] = 0;
    m->bus = *bus;
    if (pins)
        m->pins = *pins;
    m->initialized = 1;
    return 1;
}

int ce_mcp4728_set_value(ce_mcp4728 *m, int channel, int value)
{
    p_u8 data[3];
    int index;
    if (!m->initialized || channel < 1 || channel > CE_MCP4728_CHANNELS || value < 0 ||
        value > CE_MCP4728_MAX)
        return 0;
    index = channel - 1;
    /* Multi-write: VDD reference, normal power, gain 1, UDAC=0 (update immediately).
     * Unlike fast write, this also replaces any reference/gain restored from EEPROM. */
    data[0] = (p_u8)(0x40 | ((index % 4) << 1));
    data[1] = (p_u8)(value >> 8);
    data[2] = (p_u8)(value & 0xFF);
    return ce_i2c_write(&m->bus, (p_u8)(0x60 + index / 4), data, sizeof(data)) == 0;
}

int ce_mcp4728_set_voltage(ce_mcp4728 *m, int channel, float voltage, float vcc)
{
    float code;
    if (!ce_fisfinite(voltage) || !ce_fisfinite(vcc) || vcc <= 0.0f || voltage < 0.0f ||
        voltage > vcc)
        return 0;
    /* Vout = VDD * code / 4096 */
    code = voltage / vcc * 4096.0f;
    return ce_mcp4728_set_value(m, channel,
                                code >= (float)CE_MCP4728_MAX ? CE_MCP4728_MAX : (int)ce_f2i(code));
}

int ce_mcp4728_set_chip_values(ce_mcp4728 *m, int address, const p_u16 values[4])
{
    p_u8 data[12];
    int i;
    if (!m->initialized || address < 0 || address >= CE_MCP4728_CHIPS)
        return 0;
    for (i = 0; i < 4; i++) {
        if (values[i] > CE_MCP4728_MAX)
            return 0;
        data[3 * i] = (p_u8)(0x40 | (i << 1));
        data[3 * i + 1] = (p_u8)(values[i] >> 8);
        data[3 * i + 2] = (p_u8)(values[i] & 0xFFu);
    }
    return ce_i2c_write(&m->bus, (p_u8)(0x60 + address), data, sizeof(data)) == 0;
}

static int write_byte(ce_mcp4728 *m, unsigned b)
{
    unsigned mask;
    for (mask = 0x80; mask != 0; mask >>= 1)
        m->pins.send_bit(m->pins.ctx, (b & mask) != 0);
    m->pins.sda_high(m->pins.ctx);
    return !m->pins.read_bit(m->pins.ctx);       /* ACK is SDA low */
}

int ce_mcp4728_program_address(ce_mcp4728 *m, int address)
{
    int ack;
    unsigned mask;
    const unsigned command = 0x61;               /* current address 0 */

    if (!m->initialized || address < 0 || address > 7 || !m->pins.send_bit ||
        !m->pins.read_bit || !m->pins.sda_high || !m->pins.start || !m->pins.stop ||
        !m->pins.set_ldac)
        return 0;
    if (m->pins.lock && m->pins.lock(m->pins.ctx) != 0)
        return 0;
    m->pins.set_ldac(m->pins.ctx, 1);
    m->pins.start(m->pins.ctx);
    ack = write_byte(m, 0x60u << 1);             /* factory address 0, write */
    if (ack) {
        for (mask = 0x80; mask != 0; mask >>= 1)
            m->pins.send_bit(m->pins.ctx, (command & mask) != 0);
        /* datasheet figure 5-11: LDAC falls after clock 8, before the ACK clock 9 */
        m->pins.set_ldac(m->pins.ctx, 0);
        m->pins.sda_high(m->pins.ctx);
        ack = !m->pins.read_bit(m->pins.ctx);
    }
    if (ack)
        ack = write_byte(m, (unsigned)(0x62 | (address << 2)));
    if (ack)
        ack = write_byte(m, (unsigned)(0x63 | (address << 2)));
    m->pins.stop(m->pins.ctx);
    /* keep other writers off this bus until the EEPROM cycle finishes */
    if (ack && m->pins.wait_eeprom)
        m->pins.wait_eeprom(m->pins.ctx);
    if (m->pins.unlock)
        m->pins.unlock(m->pins.ctx);
    return ack;
}
