/* test_drv_a.c - external ADCs (ADS1015, ADS7128, MCP3208), the DACs (on-chip, MCP4728)
 * and the SPI NOR flash (W25Q, SST26F) against emulated chips. The DAC and MCP4728 cases
 * are rusEFI's unit_tests/tests/test_dac.cpp and test_mcp4728.cpp (same values); the
 * others check the exact bus frames rusEFI's drivers send. */
#include <string.h>
#include "t.h"
#include "ce_xadc.h"
#include "ce_dac.h"
#include "ce_sflash.h"

/* ---------------- ADS1015 ---------------- */
typedef struct ads1015_emu {
    p_u16 regs[4];
    p_u8 ptr;
    int channel;
    long counts[4];        /* 12 bit signed result per input */
    int never_ready;
    int fail;
    int config_writes;
    p_u16 last_config;
} ads1015_emu;

static int a1_write(void *c, p_u8 addr, const p_u8 *tx, size_t n)
{
    ads1015_emu *e = (ads1015_emu *)c;
    if (e->fail || addr != 0x48)
        return -1;
    if (n == 1) {
        e->ptr = tx[0];
    } else if (n == 3) {
        e->ptr = tx[0];
        e->regs[tx[0]] = (p_u16)(((p_u32)tx[1] << 8) | tx[2]);
        if (tx[0] == 1) {
            long v;
            e->config_writes++;
            e->last_config = e->regs[1];
            e->channel = (e->regs[1] >> 12) & 3;
            v = e->counts[e->channel] * 16;
            e->regs[0] = (p_u16)(v < 0 ? v + 65536L : v);
        }
    } else {
        return -1;
    }
    return 0;
}

static int a1_read(void *c, p_u8 addr, p_u8 *rx, size_t n)
{
    ads1015_emu *e = (ads1015_emu *)c;
    p_u16 v;
    if (e->fail || addr != 0x48 || n != 2)
        return -1;
    v = e->regs[e->ptr];
    if (e->ptr == 1 && e->never_ready)
        v = (p_u16)(v & 0x7FFFu);
    else if (e->ptr == 1)
        v = (p_u16)(v | 0x8000u);          /* conversion done */
    rx[0] = (p_u8)(v >> 8);
    rx[1] = (p_u8)(v & 0xFF);
    return 0;
}

static void test_ads1015(void)
{
    ads1015_emu e;
    ce_i2c bus;
    ce_ads1015 a;
    float v[4];

    memset(&e, 0, sizeof(e));
    e.regs[2] = 0x8000u;                    /* LO_THRESH after reset */
    e.counts[0] = 2047;
    e.counts[1] = 1024;
    e.counts[2] = -512;
    e.counts[3] = 0;
    memset(&bus, 0, sizeof(bus));
    bus.ctx = &e;
    bus.write = a1_write;
    bus.read = a1_read;

    EQ(ce_ads1015_init(&a, &bus), 0);
    EQ(ce_ads1015_read_all(&a, v), 0);
    NEAR((long)(v[0] * 1000000.0f), 6141000, 2);        /* 2047 * 6.144 / 2048 */
    NEAR((long)(v[1] * 1000.0f), 3072, 1);
    NEAR((long)(v[2] * 1000.0f), -1536, 1);
    NEAR((long)(v[3] * 1000.0f), 0, 1);
    EQ(e.config_writes, 4);
    EQ(e.last_config, 0xC1E0 | (3 << 12));              /* rusEFI's config word */
    EQ(ce_ads1015_read(&a, 4, &v[0]), -1);
    /* a conversion that never finishes: rusEFI would hang, here an error */
    e.never_ready = 1;
    EQ(ce_ads1015_read(&a, 0, &v[0]), -1);
    /* absent or wrong chip */
    e.regs[2] = 0;
    EQ(ce_ads1015_init(&a, &bus), -1);
    e.regs[2] = 0x8000u;
    e.fail = 1;
    EQ(ce_ads1015_init(&a, &bus), -1);
    t_mix_u32((p_u32)(v[1] * 1000.0f));
}

/* ---------------- ADS7128 ---------------- */
typedef struct a7_emu {
    p_u8 regs[256];
    p_u8 rd_reg;
    size_t rd_len;
    int fail;
    int writes;
    p_u8 log[64][3];       /* opcode, reg, first data byte */
    int nlog;
} a7_emu;

static int a7_write_cb(void *c, p_u8 addr, const p_u8 *tx, size_t n)
{
    a7_emu *e = (a7_emu *)c;
    size_t i;
    if (e->fail || addr != 0x10 || n < 2)
        return -1;
    if (e->nlog < 64) {
        e->log[e->nlog][0] = tx[0];
        e->log[e->nlog][1] = tx[1];
        e->log[e->nlog][2] = n > 2 ? tx[2] : 0;
        e->nlog++;
    }
    if (tx[0] == 0x08 || tx[0] == 0x28) {
        for (i = 2; i < n; i++)
            e->regs[(tx[1] + i - 2) & 0xFF] = tx[i];
        e->writes++;
    } else if (tx[0] == 0x10 || tx[0] == 0x30) {
        e->rd_reg = tx[1];
    } else {
        return -1;
    }
    return 0;
}

static int a7_read_cb(void *c, p_u8 addr, p_u8 *rx, size_t n)
{
    a7_emu *e = (a7_emu *)c;
    size_t i;
    if (e->fail || addr != 0x10)
        return -1;
    for (i = 0; i < n; i++)
        rx[i] = e->regs[(e->rd_reg + i) & 0xFF];
    return 0;
}

static void test_ads7128(void)
{
    a7_emu e;
    ce_i2c bus;
    ce_ads7128 c;
    ce_ads7128_cfg cfg;
    p_u16 raw = 0;
    float volts = 0.0f;
    int i;

    memset(&e, 0, sizeof(e));
    memset(&bus, 0, sizeof(bus));
    bus.ctx = &e;
    bus.write = a7_write_cb;
    bus.read = a7_read_cb;
    ce_ads7128_defaults(&cfg);
    EQ(ce_ads7128_init(&c, &bus, &cfg), -16);           /* no address */
    cfg.i2c_addr = 0x10;
    cfg.vref = 5.0f;
    EQ(ce_ads7128_init(&c, &bus, &cfg), 0);
    EQ(ce_ads7128_read_adc(&c, 0, &raw, &volts), -1);   /* nothing read yet */

    /* analog samples: AIN n = n * 0x2000 + 0x80, little endian from 0xA0 */
    for (i = 0; i < 8; i++) {
        e.regs[0xA0 + 2 * i] = 0x80;
        e.regs[0xA0 + 2 * i + 1] = (p_u8)(i * 0x20);
    }
    e.regs[0x0D] = 0x04;                                /* GPI_VALUE: pin 2 high */
    ce_ads7128_set_pad_mode(&c, 1, CE_ADS_PIN_OUT_PUSHPULL);
    ce_ads7128_set_pad_mode(&c, 2, CE_ADS_PIN_INPUT);
    ce_ads7128_set_pad_mode(&c, 3, CE_ADS_PIN_OUT_OPENDRAIN);
    ce_ads7128_write_pad(&c, 1, 1);
    EQ(ce_ads7128_set_pad_mode(&c, 8, CE_ADS_PIN_INPUT), -1);
    EQ(ce_ads7128_write_pad(&c, 8, 1), -1);
    ce_ads7128_poll(&c);
    EQ(c.errors, 0);
    EQ(c.init_cnt, 1);
    /* the init frames, in rusEFI's order */
    EQ(e.log[0][0], 0x10); EQ(e.log[0][1], 0x00);       /* read SYSTEM_STATUS */
    EQ(e.log[1][0], 0x08); EQ(e.log[1][1], 0x05); EQ(e.log[1][2], 0x0E);   /* PIN_CFG */
    EQ(e.log[2][1], 0x07); EQ(e.log[2][2], 0x0A);       /* GPIO_CFG: pins 1 and 3 out */
    EQ(e.log[3][1], 0x09); EQ(e.log[3][2], 0x02);       /* GPO_DRIVE_CFG: pin 1 push-pull */
    EQ(e.log[4][1], 0x0B); EQ(e.log[4][2], 0x02);       /* GPO_VALUE */
    EQ(e.log[5][0], 0x10); EQ(e.log[5][1], 0x0D);       /* read GPI_VALUE */
    EQ(e.log[6][1], 0x04); EQ(e.log[6][2], 0x20);       /* OPMODE_CFG auto */
    EQ(e.log[7][1], 0x01); EQ(e.log[7][2], 0x20);       /* GENERAL_CFG stats */
    EQ(e.log[8][1], 0x12); EQ(e.log[8][2], 0xFF);       /* AUTO_SEQ_CH_SEL */
    EQ(e.log[9][1], 0x10); EQ(e.log[9][2], 0x11);       /* SEQUENCE_CFG start | auto */
    EQ(e.log[10][0], 0x30); EQ(e.log[10][1], 0xA0);     /* block read of the 8 samples */
    EQ(c.drv_state, CE_ADS7128_READY);
    EQ(ce_ads7128_read_pad(&c, 2), 1);
    EQ(ce_ads7128_read_pad(&c, 1), 0);
    EQ(ce_ads7128_read_pad(&c, 9), -1);
    EQ(ce_ads7128_read_adc(&c, 1, &raw, &volts), -1);   /* pin 1 is a GPIO */
    EQ(ce_ads7128_read_adc(&c, 4, &raw, &volts), 0);
    EQ(raw, 0x8080);
    NEAR((long)(volts * 100000.0f), 250977, 3);         /* 0x8080 * 5 / 65535 */
    /* a failing chip: errors count, samples are dropped */
    e.fail = 1;
    ce_ads7128_poll(&c);
    CHECK(c.errors >= 2);
    EQ(ce_ads7128_read_adc(&c, 4, &raw, &volts), -1);
    t_mix_u32(raw);
}

/* ---------------- MCP3208 ---------------- */
typedef struct m3_emu {
    int value[8];
    int bad_first;
    int fail;
    p_u8 last_tx[3];
    int ncalls;
} m3_emu;

static int m3_xfer(void *c, int dev, const p_u8 *tx, p_u8 *rx, size_t n)
{
    m3_emu *e = (m3_emu *)c;
    int ch;
    if (e->fail || n != 3 || dev != 2)
        return -1;
    memcpy(e->last_tx, tx, 3);
    e->ncalls++;
    ch = ((tx[0] & 1) << 2) | (tx[1] >> 6);
    rx[0] = e->bad_first ? 0 : 0xFF;
    rx[1] = (p_u8)(0xE0 | ((e->value[ch] >> 8) & 0x0F));
    rx[2] = (p_u8)(e->value[ch] & 0xFF);
    return 0;
}

static void test_mcp3208(void)
{
    m3_emu e;
    ce_spi bus;
    ce_mcp3208 m;
    p_u8 tx[3];
    int ch;

    memset(&e, 0, sizeof(e));
    for (ch = 0; ch < 8; ch++)
        e.value[ch] = 100 + ch * 500;
    memset(&bus, 0, sizeof(bus));
    bus.ctx = &e;
    bus.xfer = m3_xfer;
    ce_mcp3208_init(&m, &bus, 2);
    for (ch = 0; ch < 8; ch++) {
        ce_mcp3208_request(ch, tx);
        EQ(tx[0], 0x06 + (ch >> 2));
        EQ(tx[1], (ch & 3) << 6);
        EQ(tx[2], 0);
        EQ(ce_mcp3208_read(&m, ch), 100 + ch * 500);
        EQ(ce_mcp3208_value(&m, ch), 100 + ch * 500);
    }
    EQ(ce_mcp3208_read(&m, 8), -1);
    e.bad_first = 1;
    EQ(ce_mcp3208_read(&m, 0), -1);
    EQ(m.errors, 1);
    e.bad_first = 0;
    e.fail = 1;
    EQ(ce_mcp3208_read(&m, 0), -1);
    EQ(m.errors, 2);
    t_mix_u32((p_u32)ce_mcp3208_value(&m, 7));
}

/* ---------------- on-chip DAC (test_dac.cpp) ---------------- */
typedef struct dac_emu {
    int start_count[2], put_count[2], last_channel;
    unsigned last_value;
} dac_emu;

static void dac_start(void *c, int d)
{
    ((dac_emu *)c)->start_count[d]++;
}

static void dac_put(void *c, int d, unsigned v)
{
    dac_emu *e = (dac_emu *)c;
    e->put_count[d]++;
    e->last_channel = d;
    e->last_value = v;
}

static void test_dac(void)
{
    dac_emu e;
    ce_dac d;
    ce_dac_cfg cfg;
    ce_dac_hw hw;

    memset(&hw, 0, sizeof(hw));
    hw.ctx = &e;
    hw.start = dac_start;
    hw.put = dac_put;
    ce_dac_defaults(&cfg);
    cfg.vcc = 5.0f;

    /* RetainedScriptWriteDoesNothingWhenFreshBootHasNoConfiguredOutputs */
    memset(&e, 0, sizeof(e));
    ce_dac_reset(&d);
    ce_dac_init(&d, &cfg, &hw);
    ce_dac_set_voltage(&d, 0, 2.5f);
    EQ(e.start_count[0], 0);
    EQ(e.start_count[1], 0);
    EQ(e.put_count[0], 0);
    EQ(e.put_count[1], 0);

    /* ConfiguredOutputStartsAndClampsVoltage */
    memset(&e, 0, sizeof(e));
    ce_dac_reset(&d);
    cfg.pin_used[0] = 1;
    ce_dac_init(&d, &cfg, &hw);
    ce_dac_set_voltage(&d, 0, 6.0f);
    EQ(e.start_count[0], 1);
    EQ(e.start_count[1], 1);
    EQ(e.put_count[0], 1);
    EQ(e.last_channel, 0);
    EQ(e.last_value, 4095);
    EQ(e.put_count[1], 0);

    /* UnconfiguredChannelStaysDisabledWhenOtherOutputStartsHardware */
    memset(&e, 0, sizeof(e));
    ce_dac_reset(&d);
    ce_dac_init(&d, &cfg, &hw);
    ce_dac_set_voltage(&d, 1, 2.5f);
    ce_dac_set_voltage(&d, 0, 2.5f);
    EQ(e.put_count[0], 1);
    EQ(e.put_count[1], 0);
    EQ(e.last_value, 2047);                         /* 2.5 / 5 * 4095 */
    NEAR((long)(ce_dac_last_voltage(&d, 0) * 100.0f), 250, 0);

    /* RepeatedInitDoesNotRestartHardwareAndClearedOutputRejectsWrites */
    memset(&e, 0, sizeof(e));
    ce_dac_reset(&d);
    ce_dac_init(&d, &cfg, &hw);
    EQ(e.start_count[0], 1);
    EQ(e.start_count[1], 1);
    cfg.pin_used[0] = 0;
    cfg.pin_used[1] = 0;
    ce_dac_init(&d, &cfg, &hw);
    ce_dac_init(&d, &cfg, &hw);
    ce_dac_set_voltage(&d, 0, 2.5f);
    ce_dac_set_voltage(&d, 1, 2.5f);
    EQ(e.start_count[0], 1);
    EQ(e.start_count[1], 1);
    EQ(e.put_count[0], 0);
    EQ(e.put_count[1], 0);

    /* InvalidOutputIndicesAreIgnored */
    memset(&e, 0, sizeof(e));
    ce_dac_reset(&d);
    cfg.pin_used[0] = 1;
    ce_dac_init(&d, &cfg, &hw);
    ce_dac_set_voltage(&d, -1, 2.5f);
    ce_dac_set_voltage(&d, CE_DAC_OUTPUTS, 2.5f);
    EQ(e.put_count[0], 0);
    EQ(e.put_count[1], 0);
}

/* ---------------- MCP4728 (test_mcp4728.cpp) ---------------- */
typedef struct mc_emu {
    p_u8 address;
    p_u8 bytes[16];
    size_t nbytes;
    int result;                     /* i2c write result */
    int writes;
    p_u8 bits[64];
    int nbits;
    int ack_count;
    int nack_at;
    int ldac_falls_after_ack;
    int ldac_falls_after_bits;
    int ldac_high;
    int waited;
    int locked;
    int bad;
} mc_emu;

static int mc_write(void *c, p_u8 addr, const p_u8 *d, size_t n)
{
    mc_emu *e = (mc_emu *)c;
    if (e->result)
        return e->result;
    e->address = addr;
    e->nbytes = n;
    memcpy(e->bytes, d, n);
    e->writes++;
    return 0;
}

static void mc_start(void *c) { (void)c; }
static void mc_stop(void *c) { (void)c; }
static void mc_send_bit(void *c, int b)
{
    mc_emu *e = (mc_emu *)c;
    if (e->nbits < 64)
        e->bits[e->nbits++] = (p_u8)b;
}

static int mc_read_bit(void *c)
{
    mc_emu *e = (mc_emu *)c;
    e->ack_count++;
    if ((e->ldac_high != 0) != (e->ack_count == 1))
        e->bad++;                                  /* LDAC must be high for the first ACK only */
    return e->ack_count == e->nack_at;
}

static void mc_sda_high(void *c) { (void)c; }
static void mc_set_ldac(void *c, int high)
{
    mc_emu *e = (mc_emu *)c;
    e->ldac_high = high;
    if (!high) {
        e->ldac_falls_after_ack = e->ack_count;
        e->ldac_falls_after_bits = e->nbits;
    }
}

static void mc_wait(void *c) { ((mc_emu *)c)->waited = 1; }
static int mc_lock(void *c)
{
    mc_emu *e = (mc_emu *)c;
    if (e->locked)
        e->bad++;
    e->locked = 1;
    return 0;
}

static void mc_unlock(void *c)
{
    mc_emu *e = (mc_emu *)c;
    if (!e->locked)
        e->bad++;
    e->locked = 0;
}

static void mc_setup(mc_emu *e, ce_i2c *bus, ce_mcp4728_pins *pins)
{
    memset(e, 0, sizeof(*e));
    e->ldac_falls_after_ack = -1;
    memset(bus, 0, sizeof(*bus));
    bus->ctx = e;
    bus->write = mc_write;
    memset(pins, 0, sizeof(*pins));
    pins->ctx = e;
    pins->start = mc_start;
    pins->stop = mc_stop;
    pins->send_bit = mc_send_bit;
    pins->read_bit = mc_read_bit;
    pins->sda_high = mc_sda_high;
    pins->set_ldac = mc_set_ldac;
    pins->wait_eeprom = mc_wait;
    pins->lock = mc_lock;
    pins->unlock = mc_unlock;
}

static void test_mcp4728(void)
{
    mc_emu e;
    ce_i2c bus;
    ce_mcp4728_pins pins;
    ce_mcp4728 m;
    int ch, address, byte, i;
    static const p_u16 values[4] = {0, 1, 0x800, 0xfff};
    static const p_u16 bad_values[4] = {0, 1, 2, 4096};
    static const p_u8 four[12] = {0x40, 0, 0, 0x42, 0, 1, 0x44, 8, 0, 0x46, 15, 255};

    /* AllTwentyChannels */
    mc_setup(&e, &bus, &pins);
    EQ(ce_mcp4728_init(&m, &bus, &pins), 1);
    for (ch = 1; ch <= 20; ch++) {
        EQ(ce_mcp4728_set_value(&m, ch, 0xabc), 1);
        EQ(e.address, 0x60 + (ch - 1) / 4);
        EQ(e.nbytes, 3);
        EQ(e.bytes[0], 0x40 | (((ch - 1) % 4) << 1));
        EQ(e.bytes[1], 0x0a);
        EQ(e.bytes[2], 0xbc);
        EQ(e.locked, 0);
    }
    /* FourChannelsAndNack */
    mc_setup(&e, &bus, &pins);
    ce_mcp4728_init(&m, &bus, &pins);
    EQ(ce_mcp4728_set_chip_values(&m, 4, values), 1);
    EQ(e.address, 0x64);
    EQ(e.nbytes, 12);
    EQ(memcmp(e.bytes, four, 12), 0);
    e.result = -1;
    EQ(ce_mcp4728_set_value(&m, 20, 0), 0);
    EQ(ce_mcp4728_set_chip_values(&m, 4, values), 0);
    /* VoltageConversion */
    mc_setup(&e, &bus, &pins);
    ce_mcp4728_init(&m, &bus, &pins);
    EQ(ce_mcp4728_set_voltage(&m, 1, 2.5f, 5.0f), 1);
    EQ(e.bytes[0], 0x40); EQ(e.bytes[1], 8); EQ(e.bytes[2], 0);
    EQ(ce_mcp4728_set_voltage(&m, 1, 0.0f, 5.0f), 1);
    EQ(e.bytes[1], 0); EQ(e.bytes[2], 0);
    EQ(ce_mcp4728_set_voltage(&m, 20, 3.3f, 3.3f), 1);
    EQ(e.bytes[0], 0x46); EQ(e.bytes[1], 15); EQ(e.bytes[2], 255);
    /* RejectsInvalidInputsWithoutTraffic */
    mc_setup(&e, &bus, &pins);
    memset(&m, 0, sizeof(m));                       /* not initialised */
    EQ(ce_mcp4728_set_value(&m, 1, 0), 0);
    EQ(ce_mcp4728_set_chip_values(&m, 0, values), 0);
    EQ(ce_mcp4728_program_address(&m, 1), 0);
    ce_mcp4728_init(&m, &bus, &pins);
    EQ(ce_mcp4728_set_value(&m, 0, 0), 0);
    EQ(ce_mcp4728_set_value(&m, 21, 0), 0);
    EQ(ce_mcp4728_set_value(&m, 1, -1), 0);
    EQ(ce_mcp4728_set_value(&m, 1, 4096), 0);
    EQ(ce_mcp4728_set_chip_values(&m, -1, values), 0);
    EQ(ce_mcp4728_set_chip_values(&m, 5, values), 0);
    EQ(ce_mcp4728_set_chip_values(&m, 0, bad_values), 0);
    EQ(ce_mcp4728_program_address(&m, -1), 0);
    EQ(ce_mcp4728_program_address(&m, 8), 0);
    EQ(ce_mcp4728_set_voltage(&m, 1, -1.0f, 5.0f), 0);
    EQ(ce_mcp4728_set_voltage(&m, 1, 6.0f, 5.0f), 0);
    EQ(ce_mcp4728_set_voltage(&m, 1, 0.0f, 0.0f), 0);
    {
        float zero = 0.0f, nan, inf;
        p_u32 u = 0x7FC00000u;
        memcpy(&nan, &u, 4);
        u = 0x7F800000u;
        memcpy(&inf, &u, 4);
        (void)zero;
        EQ(ce_mcp4728_set_voltage(&m, 1, nan, 5.0f), 0);
        EQ(ce_mcp4728_set_voltage(&m, 1, inf, 5.0f), 0);
        EQ(ce_mcp4728_set_voltage(&m, 1, 1.0f, inf), 0);
    }
    EQ(e.writes, 0);
    EQ(e.ack_count, 0);
    /* AddressProgrammingLatchAndEepromWait */
    for (address = 0; address <= 7; address++) {
        p_u8 expected[4];
        mc_setup(&e, &bus, &pins);
        ce_mcp4728_init(&m, &bus, &pins);
        EQ(ce_mcp4728_program_address(&m, address), 1);
        EQ(e.ack_count, 4);
        EQ(e.ldac_falls_after_ack, 1);
        EQ(e.ldac_falls_after_bits, 16);
        EQ(e.nbits, 32);
        expected[0] = 0xc0;
        expected[1] = 0x61;
        expected[2] = (p_u8)(0x62 | (address << 2));
        expected[3] = (p_u8)(0x63 | (address << 2));
        for (i = 0; i < e.nbits; i++)
            EQ(e.bits[i], (expected[i / 8] & (0x80 >> (i % 8))) != 0);
        EQ(e.waited, 1);
        EQ(e.locked, 0);
        EQ(e.bad, 0);
        t_mix(expected, 4);
    }
    /* AddressProgrammingAbortsOnEachNack */
    for (byte = 1; byte <= 4; byte++) {
        mc_setup(&e, &bus, &pins);
        ce_mcp4728_init(&m, &bus, &pins);
        e.nack_at = byte;
        EQ(ce_mcp4728_program_address(&m, 4), 0);
        EQ(e.ack_count, byte);
        EQ(e.waited, 0);
        EQ(e.locked, 0);
    }
}

/* ---------------- SPI NOR flash ---------------- */
#define FL_SIZE 131072u

typedef struct fl_emu {
    int sst;
    p_u8 mem[FL_SIZE];
    p_u8 jedec[3];
    int wel;
    int busy_polls;             /* status reads that still report busy */
    int busy_after_cmd;         /* how many busy polls follow a program or erase */
    int garbage_ids;            /* JEDEC reads that return 0xFF before the chip answers */
    int stuck_busy;
    int resets;
    int fail;
    p_u8 cfg;                   /* SST config register */
    int unlocked;
    p_u8 sfdp[128];
    int ncmds;
    p_u8 cmds[64];
} fl_emu;

static int fl_xfer(void *c, int dev, const p_u8 *tx, p_u8 *rx, size_t n)
{
    fl_emu *e = (fl_emu *)c;
    size_t i, a;
    p_u8 op;

    if (e->fail || dev != 5 || n < 1)
        return -1;
    op = tx[0];
    if (e->ncmds < 64)
        e->cmds[e->ncmds++] = op;
    if (rx)
        for (i = 0; i < n; i++)
            rx[i] = 0;
    switch (op) {
    case 0x9F:
        for (i = 1; i < n && i < 4; i++) {
            if (rx)
                rx[i] = e->garbage_ids > 0 ? 0xFF : e->jedec[i - 1];
        }
        if (e->garbage_ids > 0)
            e->garbage_ids--;
        break;
    case 0x05:
        if (rx && n > 1) {
            int busy = e->stuck_busy || e->busy_polls > 0;
            rx[1] = busy ? (p_u8)(e->sst ? 0x80 : 0x01) : 0;
            if (e->busy_polls > 0)
                e->busy_polls--;
        }
        break;
    case 0x35:
        if (rx && n > 1)
            rx[1] = e->cfg;
        break;
    case 0x01:
        if (n == 3)
            e->cfg = tx[2];
        break;
    case 0x06:
        e->wel = 1;
        break;
    case 0x98:
        if (e->wel)
            e->unlocked = 1;
        e->wel = 0;
        break;
    case 0x66:
        break;
    case 0x99:
        e->resets++;
        e->busy_polls = 0;
        e->stuck_busy = 0;
        break;
    case 0x5A:
        a = ((size_t)tx[1] << 16) | ((size_t)tx[2] << 8) | tx[3];
        for (i = 5; i < n; i++)
            if (rx)
                rx[i] = (a + i - 5) < sizeof(e->sfdp) ? e->sfdp[a + i - 5] : 0xFF;
        break;
    case 0x03:
        a = ((size_t)tx[1] << 16) | ((size_t)tx[2] << 8) | tx[3];
        for (i = 4; i < n; i++)
            if (rx)
                rx[i] = e->mem[(a + i - 4) % FL_SIZE];
        break;
    case 0x02:
        if (!e->wel)
            break;
        a = ((size_t)tx[1] << 16) | ((size_t)tx[2] << 8) | tx[3];
        for (i = 4; i < n; i++) {
            /* a page wraps inside itself */
            size_t pa = (a & ~(size_t)255) | ((a + i - 4) & 255);
            e->mem[pa % FL_SIZE] = (p_u8)(e->mem[pa % FL_SIZE] & tx[i]);
        }
        e->wel = 0;
        e->busy_polls = e->busy_after_cmd;
        break;
    case 0x20:
        if (!e->wel)
            break;
        a = (((size_t)tx[1] << 16) | ((size_t)tx[2] << 8) | tx[3]) & ~(size_t)4095;
        memset(e->mem + a % FL_SIZE, 0xFF, 4096);
        e->wel = 0;
        e->busy_polls = e->busy_after_cmd;
        break;
    case 0xC7:
        if (!e->wel)
            break;
        memset(e->mem, 0xFF, FL_SIZE);
        e->wel = 0;
        e->busy_polls = e->busy_after_cmd;
        break;
    default:
        return -1;
    }
    return 0;
}

static void fl_setup(fl_emu *e, ce_spi *bus, int sst)
{
    memset(e, 0, sizeof(*e));
    memset(e->mem, 0xFF, FL_SIZE);
    e->sst = sst;
    memset(bus, 0, sizeof(*bus));
    bus->ctx = e;
    bus->xfer = fl_xfer;
    if (sst) {
        e->jedec[0] = 0xBF; e->jedec[1] = 0x26; e->jedec[2] = 0x41;
        e->cfg = 0x80;
        memcpy(e->sfdp, "SFDP", 4);
        e->sfdp[4] = 6; e->sfdp[5] = 1; e->sfdp[6] = 1;          /* rusEFI loops over this count */
        e->sfdp[8] = 0x00; e->sfdp[11] = 0x10;                   /* JEDEC header, 16 dwords */
        e->sfdp[12] = 0x30; e->sfdp[13] = 0; e->sfdp[14] = 0;    /* table at 0x30 */
        /* density in bits minus one: 64 KB = 524288 bits */
        e->sfdp[0x30 + 4] = 0xFF; e->sfdp[0x30 + 5] = 0xFF; e->sfdp[0x30 + 6] = 0x07; e->sfdp[0x30 + 7] = 0;
        e->sfdp[0x30 + 28] = 12; e->sfdp[0x30 + 29] = 0x20;      /* 4 KB sectors, erase opcode 0x20 */
    } else {
        e->jedec[0] = 0xEF; e->jedec[1] = 0x40; e->jedec[2] = 0x11; /* capacity code 0x11: 128 KB */
    }
}

static unsigned long fl_waited_ms;
static void fl_wait(unsigned ms)
{
    fl_waited_ms += ms;
}

static void test_flash(void)
{
    fl_emu *e = (fl_emu *)0;
    static fl_emu emu;
    ce_spi bus;
    ce_sflash f;
    ce_sflash_cfg cfg;
    p_u8 buf[600], rd[600];
    int i;

    e = &emu;
    ce_sflash_defaults(&cfg);
    cfg.dev = 5;

    /* W25Q: ID 0xEF 0x40 0x11 -> 128 KB */
    fl_setup(e, &bus, 0);
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), 0);
    EQ(f.size, 131072);
    EQ(f.sector_size, 4096);
    EQ(f.sectors, 32);
    EQ(e->cmds[0], 0x9F);
    e->jedec[1] = 0x60;                         /* 0x60 is accepted as well */
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), 0);
    /* a capacity code above the white list, a wrong maker: storage unavailable */
    e->jedec[2] = 0x1F;
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), CE_SF_ERR_ID);
    EQ(f.size, 0);
    e->jedec[2] = 0x11;
    e->jedec[0] = 0x01;
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), CE_SF_ERR_ID);
    EQ(e->resets, 4);                           /* 2 retries, each with 66/99, per bad init */
    e->jedec[0] = 0xEF;
    /* a chip left mid-operation: garbage ID, busy; init waits, resets and retries */
    e->resets = 0;
    e->garbage_ids = 1;
    e->busy_polls = 3;
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), 0);
    EQ(e->resets, 1);
    EQ(f.size, 131072);
    e->fail = 1;
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), CE_SF_ERR_BUS);
    e->fail = 0;
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), 0);

    /* program across a page boundary, read back, AND semantics, erase */
    for (i = 0; i < 600; i++)
        buf[i] = (p_u8)(i * 7 + 1);
    e->busy_after_cmd = 2;
    EQ(ce_sflash_program(&f, 200, buf, 600), 0);        /* 200..799: 4 pages */
    EQ(ce_sflash_read(&f, 200, rd, 600), 0);
    EQ(memcmp(buf, rd, 600), 0);
    EQ(e->mem[199], 0xFF);
    EQ(e->mem[800], 0xFF);
    EQ(ce_sflash_program(&f, 200, buf, 4), 0);
    {
        p_u8 z[4] = {0x0F, 0xF0, 0xFF, 0x00};
        EQ(ce_sflash_program(&f, 200, z, 4), 0);
        EQ(e->mem[200], buf[0] & 0x0F);
        EQ(e->mem[203], 0);
    }
    EQ(ce_sflash_verify_erased(&f, 0), CE_SF_ERR_VERIFY);
    EQ(ce_sflash_erase_sector(&f, 0), 0);
    EQ(ce_sflash_verify_erased(&f, 0), 0);
    EQ(e->mem[4096 - 1], 0xFF);
    EQ(ce_sflash_erase_sector(&f, 32), CE_SF_ERR_RANGE);
    EQ(ce_sflash_program(&f, 131066, buf, 10), CE_SF_ERR_RANGE);
    EQ(ce_sflash_read(&f, 131072, rd, 1), CE_SF_ERR_RANGE);
    EQ(ce_sflash_program(&f, 5000, buf, 8), 0);
    EQ(ce_sflash_erase_all(&f), 0);
    EQ(e->mem[5000], 0xFF);
    /* a stuck busy bit times out */
    e->stuck_busy = 1;
    f.cfg.program_ms = 5;
    f.cfg.sector_erase_ms = 7;
    fl_waited_ms = 0;
    EQ(ce_sflash_program(&f, 0, buf, 4), CE_SF_ERR_TIMEOUT);
    EQ(fl_waited_ms, 5);
    fl_waited_ms = 0;
    EQ(ce_sflash_erase_sector(&f, 1), CE_SF_ERR_TIMEOUT);
    EQ(fl_waited_ms, 7);
    EQ(ce_sflash_busy(&f), 1);
    e->stuck_busy = 0;
    /* a missing time base is refused */
    EQ(ce_sflash_init(&f, &bus, &cfg, 0), CE_SF_ERR_NOWAIT);
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), 0);
    /* an erase that stays busy for 2000 status reads (about 2 s) still completes with the
     * default limits, and the start/query pair reports busy with a 1 ms retry */
    EQ(ce_sflash_program(&f, 5000, buf, 8), 0);
    e->busy_after_cmd = 2000;
    EQ(ce_sflash_start_erase_all(&f), 0);
    {
        unsigned ms = 0, polls = 0;
        int q;
        while ((q = ce_sflash_query_erase(&f, &ms)) == 1)
            polls++;
        EQ(q, 0);
        EQ(ms, 1);
        EQ(polls, 2000);
    }
    EQ(e->mem[5000], 0xFF);
    e->busy_after_cmd = 2;
    EQ(ce_sflash_program(&f, 5000, buf, 8), 0);
    e->busy_after_cmd = 2000;
    fl_waited_ms = 0;
    EQ(ce_sflash_erase_all(&f), 0);
    EQ(fl_waited_ms, 2000);
    EQ(e->mem[5000], 0xFF);
    e->busy_after_cmd = 2;
    /* 3-byte addressing: capacities above 16 MB are clamped */
    e->jedec[2] = 0x1A;                         /* W25Q256 */
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), 0);
    EQ(f.size, 16777216);
    e->jedec[2] = 0x11;
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), 0);
    t_mix(e->mem, 512);

    /* SST26F: SFDP geometry, configuration register, global unlock */
    fl_setup(e, &bus, 1);
    ce_sflash_set_type(&cfg, CE_SFLASH_SST26F);
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), 0);
    EQ(f.size, 65536);
    EQ(f.sector_size, 4096);
    EQ(f.sectors, 16);
    EQ(e->cfg, 0x02);                           /* WP and HOLD disabled: bit 1 set, bit 7 clear */
    EQ(e->unlocked, 1);
    EQ(e->jedec[0], 0xBF);
    EQ(f.jedec[1], 0x26);
    /* the command order of snor_device_init */
    EQ(e->cmds[0], 0x9F);
    EQ(e->cmds[1], 0x35);
    EQ(e->cmds[2], 0x01);
    EQ(e->cmds[3], 0x06);
    EQ(e->cmds[4], 0x98);
    EQ(e->cmds[5], 0x5A);
    e->busy_after_cmd = 1;
    EQ(ce_sflash_program(&f, 4090, buf, 300), 0);
    EQ(ce_sflash_read(&f, 4090, rd, 300), 0);
    EQ(memcmp(buf, rd, 300), 0);
    EQ(ce_sflash_erase_sector(&f, 0), 0);
    EQ(ce_sflash_verify_erased(&f, 0), 0);
    EQ(e->mem[4096], buf[6]);                    /* sector 1 untouched */
    e->sfdp[0] = 'X';
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), CE_SF_ERR_SFDP);
    EQ(f.size, 0);
    EQ(ce_sflash_read(&f, 0, rd, 1), CE_SF_ERR_RANGE);
    e->sfdp[0] = 'S';
    e->sfdp[6] = 0;                             /* no parameter header: rusEFI asserts */
    EQ(ce_sflash_init(&f, &bus, &cfg, fl_wait), CE_SF_ERR_SFDP);
    t_mix(e->mem, 512);
}

void test_drv_a(void)
{
    test_ads1015();
    test_ads7128();
    test_mcp3208();
    test_dac();
    test_mcp4728();
    test_flash();
}
