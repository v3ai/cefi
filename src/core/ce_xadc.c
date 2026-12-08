/* ce_xadc.c - external ADC chips (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/adc/ads1015.cpp and .h,
 * ads7128.cpp and .h, mcp3208.cpp and .h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * The ChibiOS thread, semaphore and GPIO-chip registration of ads7128.cpp are gone: the
 * caller runs ce_ads7128_poll() every 100 ms (ADS7128_POLL_INTERVAL_MS) and after a pin
 * change. Deviations: the ADS1015 conversion wait is bounded (rusEFI loops forever);
 * ADS1015 and MCP3208 are `#if 0` (unused) in rusEFI, so their behaviour is a straight
 * translation that no rusEFI test or product has exercised; right shifts of negative
 * numbers are written as floor divisions. */
#include "ce_xadc.h"
#include "ce_hwio.h"

/* ---- ADS1015 ---- */
#define ADS1015_CONV 0u
#define ADS1015_CONFIG 1u
#define ADS1015_LO_THRESH 2u

static int ads1015_read_reg(ce_ads1015 *a, p_u8 reg, p_u16 *v)
{
    p_u8 r[2];
    if (ce_i2c_write(&a->bus, CE_ADS1015_ADDR, &reg, 1) != 0)
        return -1;
    if (!a->bus.read || a->bus.read(a->bus.ctx, CE_ADS1015_ADDR, r, 2) != 0)
        return -1;
    *v = (p_u16)(((p_u32)r[0] << 8) | r[1]);     /* SWAP_UINT16 of the little-endian read */
    return 0;
}

static int ads1015_write_reg(ce_ads1015 *a, p_u8 reg, p_u16 data)
{
    p_u8 pk[3];
    pk[0] = reg;
    pk[1] = (p_u8)(data >> 8);
    pk[2] = (p_u8)(data & 0xFFu);
    return ce_i2c_write(&a->bus, CE_ADS1015_ADDR, pk, 3);
}

int ce_ads1015_init(ce_ads1015 *a, const ce_i2c *bus)
{
    p_u16 lo;
    a->bus = *bus;
    a->has_init = 0;
    /* ADS1015 has no ID register, so read the Lo_thresh register instead */
    if (ads1015_read_reg(a, ADS1015_LO_THRESH, &lo) != 0 || lo != 0x8000u)
        return -1;
    a->has_init = 1;
    return 0;
}

int ce_ads1015_read(ce_ads1015 *a, int channel, float *volts)
{
    p_u16 v;
    int tries;
    long r;

    if (!a->has_init || channel < 0 || channel > 3)
        return -1;
    /* +-6.144 V full scale, fastest sampling, manual conversion start */
    if (ads1015_write_reg(a, ADS1015_CONFIG, (p_u16)(0xC1E0u | ((p_u32)channel << 12))) != 0)
        return -1;
    /* wait for the conversion: bit 15 is clear while it runs */
    for (tries = 0; ; tries++) {
        if (ads1015_read_reg(a, ADS1015_CONFIG, &v) != 0)
            return -1;
        if (v & 0x8000u)
            break;
        if (tries >= 1000)
            return -1;
    }
    if (ads1015_read_reg(a, ADS1015_CONV, &v) != 0)
        return -1;
    /* 12 bits left aligned: sign extend and shift right by 4 (floor) */
    r = (v & 0x8000u) ? (long)v - 65536L : (long)v;
    r = r >= 0 ? r / 16 : -((-r + 15) / 16);
    /* 2048 counts = 6.144 V */
    *volts = (float)r * (6.144f / 2048.0f);
    return 0;
}

int ce_ads1015_read_all(ce_ads1015 *a, float volts[4])
{
    int i;
    for (i = 0; i < 4; i++)
        if (ce_ads1015_read(a, i, &volts[i]) != 0)
            return -1;
    return 0;
}

/* ---- ADS7128 ---- */
#define OPCODE_SINGLE_WRITE 0x08u
#define OPCODE_SINGLE_READ 0x10u
#define OPCODE_BLOCK_WRITE 0x28u
#define OPCODE_BLOCK_READ 0x30u

#define REG_SYSTEM_STATUS 0x00u
#define REG_GENERAL_CFG 0x01u
#define REG_OPMODE_CFG 0x04u
#define REG_PIN_CFG 0x05u
#define REG_GPIO_CFG 0x07u
#define REG_GPO_DRIVE_CFG 0x09u
#define REG_GPO_VALUE 0x0Bu
#define REG_GPI_VALUE 0x0Du
#define REG_SEQUENCE_CFG 0x10u
#define REG_AUTO_SEQ_CH_SEL 0x12u
#define REG_RECENT_LSB_CH0 0xA0u

#define GENERAL_CFG_RST 0x01u
#define GENERAL_CFG_STATS_EN 0x20u
#define OPMODE_CFG_CONV_MODE 0x20u
#define SEQUENCE_CFG_SEQ_MODE 0x01u
#define SEQUENCE_CFG_SEQ_START 0x10u

static int a7_read(ce_ads7128 *c, p_u8 reg, p_u8 *regs, size_t n)
{
    p_u8 cmd[2];
    cmd[0] = (p_u8)(n == 1 ? OPCODE_SINGLE_READ : OPCODE_BLOCK_READ);
    cmd[1] = reg;
    if (ce_i2c_write(&c->bus, c->cfg.i2c_addr, cmd, 2) != 0)
        return -1;
    if (!c->bus.read || c->bus.read(c->bus.ctx, c->cfg.i2c_addr, regs, n) != 0)
        return -2;
    return (int)n;
}

static int a7_write(ce_ads7128 *c, p_u8 reg, const p_u8 *regs, size_t n)
{
    p_u8 cmd[2 + 16];
    size_t i;
    if (n > 16)
        return -1;
    cmd[0] = (p_u8)(n == 1 ? OPCODE_SINGLE_WRITE : OPCODE_BLOCK_WRITE);
    cmd[1] = reg;
    for (i = 0; i < n; i++)
        cmd[2 + i] = regs[i];
    return ce_i2c_write(&c->bus, c->cfg.i2c_addr, cmd, n + 2) == 0 ? (int)n : -1;
}

/* Reset to a defined starting configuration (rusEFI Ads7128::chip_reset, never called
 * by rusEFI's own thread). */
static int a7_reset(ce_ads7128 *c)
{
    p_u8 v = GENERAL_CFG_RST;
    return a7_write(c, REG_GENERAL_CFG, &v, 1) == 1 ? 0 : -1;
}

static int a7_update_gpios(ce_ads7128 *c)
{
    if (a7_write(c, REG_PIN_CFG, &c->gpio_mask, 1) != 1 ||
        a7_write(c, REG_GPIO_CFG, &c->gpio_out_mask, 1) != 1 ||
        a7_write(c, REG_GPO_DRIVE_CFG, &c->gpio_pp_mask, 1) != 1 ||
        a7_write(c, REG_GPO_VALUE, &c->gpio_out_state, 1) != 1)
        return -1;
    if (a7_read(c, REG_GPI_VALUE, &c->gpio_in_state, 1) != 1)
        return -2;
    return 0;
}

static int a7_chip_init(ce_ads7128 *c)
{
    p_u8 v;
    c->init_cnt++;
    if (a7_read(c, REG_SYSTEM_STATUS, &c->status, 1) != 1)       /* ping */
        return -7;
    if (a7_update_gpios(c) != 0)
        return -8;
    v = OPMODE_CFG_CONV_MODE;                                    /* conversion mode: auto */
    if (a7_write(c, REG_OPMODE_CFG, &v, 1) != 1)
        return -9;
    v = GENERAL_CFG_STATS_EN;          /* statistics: min, max and latest output code */
    if (a7_write(c, REG_GENERAL_CFG, &v, 1) != 1)
        return -10;
    v = 0xFF;                                                    /* all channels in the sequence */
    if (a7_write(c, REG_AUTO_SEQ_CH_SEL, &v, 1) != 1)
        return -11;
    v = SEQUENCE_CFG_SEQ_START | SEQUENCE_CFG_SEQ_MODE;          /* auto sequence, start */
    if (a7_write(c, REG_SEQUENCE_CFG, &v, 1) != 1)
        return -12;
    return 0;
}

static int a7_read_inputs(ce_ads7128 *c)
{
    p_u8 raw[2 * CE_ADS7128_IOS];
    int i;
    if (a7_read(c, REG_RECENT_LSB_CH0, raw, sizeof(raw)) != (int)sizeof(raw)) {
        c->has_samples = 0;
        return -1;
    }
    for (i = 0; i < CE_ADS7128_IOS; i++)
        c->raw[i] = (p_u16)(raw[2 * i] | ((p_u32)raw[2 * i + 1] << 8));
    c->has_samples = 1;
    return 0;
}

void ce_ads7128_defaults(ce_ads7128_cfg *cfg)
{
    cfg->i2c_addr = 0;
    cfg->vref = 3.3f;
}

int ce_ads7128_init(ce_ads7128 *c, const ce_i2c *bus, const ce_ads7128_cfg *cfg)
{
    size_t i;
    unsigned char *p = (unsigned char *)c;
    for (i = 0; i < sizeof(*c); i++)
        p[i] = 0;
    if (!cfg || cfg->i2c_addr == 0)
        return -16;
    if (!bus || !bus->write)
        return -2;
    c->bus = *bus;
    c->cfg = *cfg;
    c->need_init = 1;                 /* init from the driver pass */
    c->drv_state = CE_ADS7128_READY;
    (void)a7_reset;                   /* kept as in rusEFI, which never calls it */
    return 0;
}

void ce_ads7128_poll(ce_ads7128 *c)
{
    if (c->need_init) {
        if (a7_chip_init(c) == 0) {
            c->drv_state = CE_ADS7128_READY;
            c->need_init = 0;
        } else {
            c->errors++;
        }
    }
    if (c->cfg.i2c_addr == 0 || c->drv_state == CE_ADS7128_DISABLED ||
        c->drv_state == CE_ADS7128_FAILED) {
        c->need_init = 1;
        return;
    }
    if (a7_read_inputs(c) != 0)
        c->errors++;
    if (a7_update_gpios(c) != 0)
        c->errors++;
}

int ce_ads7128_set_pad_mode(ce_ads7128 *c, unsigned pin, int mode)
{
    p_u8 m;
    if (pin >= CE_ADS7128_IOS)
        return -1;
    m = (p_u8)(1u << pin);
    switch (mode) {
    case CE_ADS_PIN_INPUT:
        c->gpio_mask = (p_u8)(c->gpio_mask | m);
        c->gpio_out_mask = (p_u8)(c->gpio_out_mask & ~m);
        c->gpio_pp_mask = (p_u8)(c->gpio_pp_mask & ~m);
        break;
    case CE_ADS_PIN_OUT_PUSHPULL:
        c->gpio_mask = (p_u8)(c->gpio_mask | m);
        c->gpio_out_mask = (p_u8)(c->gpio_out_mask | m);
        c->gpio_pp_mask = (p_u8)(c->gpio_pp_mask | m);
        break;
    case CE_ADS_PIN_OUT_OPENDRAIN:
        c->gpio_mask = (p_u8)(c->gpio_mask | m);
        c->gpio_out_mask = (p_u8)(c->gpio_out_mask | m);
        c->gpio_pp_mask = (p_u8)(c->gpio_pp_mask & ~m);
        break;
    default:                           /* analog input */
        c->gpio_mask = (p_u8)(c->gpio_mask & ~m);
        break;
    }
    c->has_samples = 0;
    return 0;
}

int ce_ads7128_write_pad(ce_ads7128 *c, unsigned pin, int value)
{
    p_u8 m;
    if (pin >= CE_ADS7128_IOS)
        return -1;
    m = (p_u8)(1u << pin);
    if (value)
        c->gpio_out_state = (p_u8)(c->gpio_out_state | m);
    else
        c->gpio_out_state = (p_u8)(c->gpio_out_state & ~m);
    return 0;
}

int ce_ads7128_read_pad(const ce_ads7128 *c, unsigned pin)
{
    if (pin >= CE_ADS7128_IOS)
        return -1;
    return (c->gpio_in_state & (1u << pin)) ? 1 : 0;
}

int ce_ads7128_read_adc(const ce_ads7128 *c, unsigned pin, p_u16 *raw, float *volts)
{
    if (pin >= CE_ADS7128_IOS || c->cfg.i2c_addr == 0 || c->drv_state != CE_ADS7128_READY ||
        c->need_init || !c->has_samples || (c->gpio_mask & (1u << pin)))
        return -1;
    if (raw)
        *raw = c->raw[pin];
    if (volts)
        *volts = (float)c->raw[pin] * c->cfg.vref / (float)CE_ADS7128_MAX_VALUE;
    return 0;
}

/* ---- MCP3208 ---- */
void ce_mcp3208_init(ce_mcp3208 *m, const ce_spi *bus, int dev)
{
    int i;
    m->bus = *bus;
    m->dev = dev;
    m->requested = 0;
    m->events = 0;
    m->errors = 0;
    for (i = 0; i < 8; i++)
        m->results[i] = 0;
}

void ce_mcp3208_request(int channel, p_u8 tx[3])
{
    tx[0] = (p_u8)(0x06 + (channel >> 2));
    tx[1] = (p_u8)((channel & 3) << 6);
    tx[2] = 0;
}

int ce_mcp3208_read(ce_mcp3208 *m, int channel)
{
    p_u8 tx[3], rx[3];
    if (channel < 0 || channel > 7)
        return -1;
    m->requested = channel;
    ce_mcp3208_request(channel, tx);
    if (ce_spi_xfer(&m->bus, m->dev, tx, rx, 3) != 0) {
        m->errors++;
        return -1;
    }
    m->events++;
    /* rusEFI's reply check */
    if (rx[0] != 255 || (rx[1] & 0xE0) != 0xE0) {
        m->errors++;
        return -1;
    }
    m->results[channel] = (int)((((p_u32)rx[0] << 16) + ((p_u32)rx[1] << 8) + rx[2]) & 0xFFFu);
    return m->results[channel];
}

int ce_mcp3208_value(const ce_mcp3208 *m, int channel)
{
    return (channel >= 0 && channel < 8) ? m->results[channel] : 0;
}
