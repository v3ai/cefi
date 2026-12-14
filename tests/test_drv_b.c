/* test_drv_b.c - HIP9011, EGT converters, LPS barometer, NMEA GPS, K-line and the SPI
 * accelerometers against emulated chips. Numbers marked "rusEFI" were produced by
 * running rusEFI's own code (hip9011_logic.cpp functions, nmea.cpp with efistringutil.cpp,
 * crc8hondak.cpp) at 4185dc5 on the same inputs; test_lps25.cpp and test_util.cpp's
 * testGpsParser and test_kline_bytes_aggregator.cpp are translated. */
#include <string.h>
#include "t.h"
#include "ce_hip.h"
#include "ce_egt.h"
#include "ce_lps.h"
#include "ce_gps.h"
#include "ce_kline.h"
#include "ce_accelerometer.h"
#include "ce_crc8.h"

static p_u32 fbits(float f)
{
    p_u32 u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

/* ---------------- HIP9011 ---------------- */
typedef struct hip_emu {
    int adv;
    int echo_ok;                  /* default mode echo works */
    int n71;                      /* consecutive advanced mode commands */
    p_u8 next_reply;
    int integrator;               /* 10 bit value the chip reports */
    p_u8 tx[64];
    int ntx;
    int ints, samples;
    int last_cyl;
    float last_volts;
    p_u32 last_ts;
    int hold;
    int no_adv_support;
} hip_emu;

static int hip_xfer(void *c, const p_u8 *tx, p_u8 *rx, size_t n)
{
    hip_emu *e = (hip_emu *)c;
    p_u8 t;
    if (n != 1)
        return -1;
    t = tx[0];
    if (e->ntx < 64)
        e->tx[e->ntx++] = t;
    if (!e->adv) {
        rx[0] = e->echo_ok ? t : 0;
        if (t == 0x71 && !e->no_adv_support) {
            e->n71++;
            if (e->n71 == 2) {
                e->adv = 1;
                e->next_reply = 0x8E;
            }
        } else {
            e->n71 = 0;
        }
        return 0;
    }
    rx[0] = e->next_reply;
    /* the reply to this command comes with the next one (datasheet table 2) */
    if ((t & 0xE0) == 0x40)
        e->next_reply = (p_u8)(e->integrator & 0xFF);
    else if ((t & 0xFE) == 0xE0)
        e->next_reply = (p_u8)(((e->integrator >> 8) & 3) << 6);
    else if ((t & 0xC0) == 0x00)
        e->next_reply = 0x01;
    else if ((t & 0xC0) == 0x80)
        e->next_reply = 0xE0;
    else if ((t & 0xE0) == 0xC0)
        e->next_reply = 0x71;
    else if (t == 0x71)
        e->next_reply = 0x8E;
    else
        e->next_reply = 0;
    return 0;
}

/* firing order 1-3-4-2 */
static int hip_next(void *c, int prev1)
{
    static const int order[4] = {1, 3, 4, 2};
    int i;
    (void)c;
    for (i = 0; i < 4; i++)
        if (order[i] == prev1)
            return order[(i + 1) % 4];
    return 1;
}

static int hip_chan(void *c, int cyl0)
{
    (void)c;
    return cyl0 & 1;
}

static void hip_hold(void *c, int high)
{
    hip_emu *e = (hip_emu *)c;
    e->hold = high;
    if (high)
        e->ints++;
}

static void hip_sample(void *c, int cyl0, float volts, p_u32 ts)
{
    hip_emu *e = (hip_emu *)c;
    e->samples++;
    e->last_cyl = cyl0;
    e->last_volts = volts;
    e->last_ts = ts;
}

static void hip_setup(hip_emu *e, ce_spi_ops *spi, ce_hip_hw *hw)
{
    memset(e, 0, sizeof(*e));
    e->echo_ok = 1;
    e->integrator = 0x2A5;
    memset(spi, 0, sizeof(*spi));
    spi->ctx = e;
    spi->block = hip_xfer;
    memset(hw, 0, sizeof(*hw));
    hw->ctx = e;
    hw->next_firing_cyl = hip_next;
    hw->cyl_to_channel = hip_chan;
    hw->int_hold = hip_hold;
    hw->on_sample = hip_sample;
}

static void test_hip_logic(void)
{
    /* rusEFI: the lookup tables and indexes of hip9011_logic.cpp */
    static const float bores[14] = {50, 60, 72.5f, 75, 80, 86, 87.5f, 90, 95, 100, 110, 130, 10, 500};
    static const int band[14] = {51, 47, 43, 43, 41, 40, 39, 38, 37, 36, 33, 30, 63, 0};
    static const float gains[10] = {0.05f, 0.111f, 0.12f, 0.5f, 0.99f, 1.0f, 1.2f, 1.99f, 2.0f, 5.0f};
    static const int gain[10] = {63, 63, 62, 29, 15, 14, 11, 1, 0, 0};
    static const float windows[5] = {0, 20, 45, 90, 360};
    static const p_u16 lookup20[32] = {176, 189, 204, 221, 241, 265, 294, 331, 353, 378, 408, 442, 482,
        530, 589, 663, 707, 757, 816, 884, 964, 1061, 1178, 1326, 1414, 1515, 1632, 1768, 1929, 2122,
        2357, 2652};
    static const p_u16 lookup45[32] = {397, 426, 459, 497, 542, 596, 663, 746, 795, 852, 918, 994, 1085,
        1193, 1326, 1492, 1591, 1705, 1836, 1989, 2170, 2387, 2652, 2984, 3183, 3410, 3672, 3978, 4340,
        4774, 5305, 5968};
    static const p_u16 lookup360[32] = {3183, 3410, 3672, 3978, 4340, 4774, 5305, 5968, 6366, 6820, 7345,
        7957, 8681, 9549, 10610, 11936, 12732, 13641, 14691, 15915, 17362, 19098, 21220, 23873, 25464,
        27283, 29382, 31830, 34724, 38197, 42441, 47746};
    static const int rpms[9] = {0, 500, 1000, 3000, 6000, 9000, 12000, 20000, 60000};
    static const int idx[5][9] = {
        {15, 0, 0, 0, 0, 0, 0, 0, 0},
        {31, 19, 11, 0, 0, 0, 0, 0, 0},
        {31, 28, 20, 8, 0, 0, 0, 0, 0},
        {31, 31, 28, 16, 8, 3, 0, 0, 0},
        {31, 31, 31, 31, 24, 19, 16, 10, 0}};
    hip_emu e;
    ce_spi_ops spi;
    ce_hip_hw hw;
    ce_hip_cfg cfg;
    ce_hip h;
    int i, w;

    hip_setup(&e, &spi, &hw);
    ce_hip_defaults(&cfg);
    for (i = 0; i < 14; i++) {
        cfg.cylinder_bore = bores[i];
        ce_hip_setup(&h, &cfg, &hw, &spi);
        EQ(ce_hip_band_index(&h), band[i]);
    }
    for (i = 0; i < 10; i++) {
        cfg.gain = gains[i];
        ce_hip_setup(&h, &cfg, &hw, &spi);
        EQ(ce_hip_gain_index(&h), gain[i]);
    }
    for (w = 0; w < 5; w++) {
        cfg.sampling_duration = windows[w];
        ce_hip_setup(&h, &cfg, &hw, &spi);
        ce_hip_set_angle_window(&h);
        if (w == 1)
            EQ(memcmp(h.rpm_lookup, lookup20, sizeof(lookup20)), 0);
        if (w == 2)
            EQ(memcmp(h.rpm_lookup, lookup45, sizeof(lookup45)), 0);
        if (w == 4)
            EQ(memcmp(h.rpm_lookup, lookup360, sizeof(lookup360)), 0);
        for (i = 0; i < 9; i++)
            EQ(ce_hip_integration_index_by_rpm(&h, (float)rpms[i]), idx[w][i]);
        t_mix_u32((p_u32)h.rpm_lookup[5]);
    }
    EQ(ce_hip_integration_time(3), 55);
    EQ(ce_hip_integration_time(35), 55);        /* index & 0x1f */
    /* a window that overflows rusEFI's uint16 lookup saturates here instead */
    cfg.sampling_duration = 720.0f;
    ce_hip_setup(&h, &cfg, &hw, &spi);
    ce_hip_set_angle_window(&h);
    EQ(h.rpm_lookup[27], 63661);
    EQ(h.rpm_lookup[28], 65535);
    EQ(h.rpm_lookup[31], 65535);
    /* a negative window is 0 */
    cfg.sampling_duration = -5.0f;
    ce_hip_setup(&h, &cfg, &hw, &spi);
    ce_hip_set_angle_window(&h);
    CHECK(!(h.angle_window < 0.0f) && !(h.angle_window > 0.0f));
    EQ(CE_HIP_SET_PRESCALER_CMD(6), 0x4C);
    EQ(CE_HIP_SET_CHANNEL_CMD(1), 0xE1);
    EQ(CE_HIP_SET_GAIN_CMD(14), 0x8E);
    EQ(CE_HIP_SET_INTEGRATOR_CMD(8), 0xC8);
    EQ(CE_HIP_SET_BAND_PASS_CMD(41), 0x29);
}

static void test_hip_default_mode(void)
{
    hip_emu e;
    ce_spi_ops spi;
    ce_hip_hw hw;
    ce_hip_cfg cfg;
    ce_hip h;

    hip_setup(&e, &spi, &hw);
    ce_hip_defaults(&cfg);
    cfg.enabled = 1;
    cfg.cylinder_bore = 80.0f;
    cfg.gain = 1.0f;
    cfg.prescaler = 6;
    cfg.sampling_duration = 45.0f;
    ce_hip_setup(&h, &cfg, &hw, &spi);

    EQ(ce_hip_start(&h), 0);
    EQ(e.ntx, 1);
    EQ(e.tx[0], 0x4C);                          /* prescaler, enables SDO */
    EQ(h.state, CE_HIP_READY_TO_INTEGRATE);
    /* the first pass: settings (gain 14, integrator 8 at 3000 rpm, band 41); no cylinder yet */
    ce_hip_prepare(&h, 3000);
    EQ(e.ntx, 4);
    EQ(e.tx[1], 0x8E);
    EQ(e.tx[2], 0xC8);
    EQ(e.tx[3], 0x29);
    EQ(h.gain_idx, 14);
    EQ(h.integrator_idx, 8);
    EQ(h.band_idx, 41);
    /* unchanged settings send nothing */
    ce_hip_prepare(&h, 3000);
    EQ(e.ntx, 4);
    /* an event of a cylinder that is not expected: no integration, the worker is woken */
    EQ(ce_hip_on_fire_event(&h, 0), 0);
    EQ(h.state, CE_HIP_NOT_READY);
    EQ(ce_hip_process(&h), 0);
    EQ(h.unsync, 0);                            /* expected_cylinder was still -1 */
    ce_hip_prepare(&h, 3000);                   /* next after cylinder 1 is 3: channel 0 */
    EQ(h.expected_cylinder, 2);
    EQ(e.ntx, 5);
    EQ(e.tx[4], 0xE0);
    EQ(h.channel_idx, 0);
    /* the cylinder fires: integrate, then the ADC callbacks */
    EQ(ce_hip_on_fire_event(&h, 2), 1);
    ce_hip_start_integration(&h);
    EQ(h.state, CE_HIP_IS_INTEGRATING);
    EQ(e.hold, 1);
    ce_hip_start_integration(&h);               /* a second start while integrating */
    EQ(h.overrun, 1);
    ce_hip_end_integration(&h, 123456);
    EQ(e.hold, 0);
    EQ(h.state, CE_HIP_WAITING_FOR_ADC_TO_SKIP);
    ce_hip_adc_callback(&h, 1.0f);              /* skipped */
    EQ(h.state, CE_HIP_WAITING_FOR_RESULT_ADC);
    ce_hip_adc_callback(&h, 2.5f);
    EQ(h.raw[0], 511);                          /* 2.5 V * 1023 / 5 */
    EQ(ce_hip_process(&h), 1);
    EQ(e.samples, 1);
    EQ(e.last_cyl, 2);
    EQ(e.last_ts, 123456);
    NEAR((long)(e.last_volts * 10000.0f), 24975, 1);   /* 511 / 1023 * 5 */
    t_mix_u32(fbits(e.last_volts));
    /* an out of sync event is counted */
    ce_hip_prepare(&h, 3000);
    EQ(ce_hip_on_fire_event(&h, 1), 0);
    EQ(h.unsync, 1);
    /* a chip that does not echo: the settings are not marked as loaded */
    hip_setup(&e, &spi, &hw);
    e.echo_ok = 0;
    ce_hip_setup(&h, &cfg, &hw, &spi);
    EQ(ce_hip_start(&h), -1);
    EQ(h.bad_responses, 1);
    ce_hip_handle_settings(&h, 3000);
    EQ(h.gain_idx, 0xFF);
    EQ(h.band_idx, 0xFF);
    /* a disabled chip ignores the ignition callback */
    cfg.enabled = 0;
    ce_hip_setup(&h, &cfg, &hw, &spi);
    EQ(ce_hip_on_fire_event(&h, 0), 0);
    EQ(h.wake, 0);
}

static void test_hip_advanced_mode(void)
{
    hip_emu e;
    ce_spi_ops spi;
    ce_hip_hw hw;
    ce_hip_cfg cfg;
    ce_hip h;
    static const p_u8 start_seq[9] = {0x4C, 0x71, 0x71, 0x71, 0x00, 0x80, 0xC0, 0xC0, 0};

    hip_setup(&e, &spi, &hw);
    ce_hip_defaults(&cfg);
    cfg.enabled = 1;
    cfg.use_advanced_mode = 1;
    cfg.sampling_duration = 45.0f;
    ce_hip_setup(&h, &cfg, &hw, &spi);
    EQ(ce_hip_start(&h), 0);
    EQ(h.adv_mode, 1);
    EQ(e.ntx, 8);
    EQ(memcmp(e.tx, start_seq, 8), 0);
    ce_hip_prepare(&h, 4000);
    EQ(e.ntx, 11);                              /* gain, integrator, band; no channel command */
    EQ(h.channel_idx, 0xFF);
    /* the first event finds no expected cylinder: the worker reads the value, which also
     * sets the channel and the expected cylinder for the next event; no sample yet */
    e.ntx = 0;
    EQ(ce_hip_on_fire_event(&h, 0), 0);
    EQ(ce_hip_process(&h), 0);
    EQ(e.ntx, 3);
    EQ(h.expected_cylinder, 2);
    EQ(h.channel_idx, 0);
    ce_hip_prepare(&h, 4000);
    EQ(ce_hip_on_fire_event(&h, 2), 1);
    ce_hip_start_integration(&h);
    ce_hip_end_integration(&h, 777);
    EQ(h.state, CE_HIP_NOT_READY);
    EQ(h.wake, 1);
    e.ntx = 0;
    EQ(ce_hip_process(&h), 1);
    EQ(e.ntx, 3);
    EQ(e.tx[0], 0x4C);                          /* prescaler: reply is D7..D0 */
    EQ(e.tx[1], 0xE1);                          /* next cylinder 3 is on channel 1 */
    EQ(e.tx[2], 0xE1);                          /* again: reply is D9..D8 */
    EQ(h.raw[1], 0x2A5);
    EQ(e.last_cyl, 2);
    EQ(e.last_ts, 777);
    NEAR((long)(e.last_volts * 10000.0f), 33089, 1);   /* 677 / 1023 * 5 */
    t_mix_u32(fbits(e.last_volts));
    /* polling without a wake: -1, no SPI traffic, no state change */
    {
        int st = h.state, ntx = e.ntx, smp = (int)h.samples;
        EQ(h.wake, 0);
        EQ(ce_hip_process(&h), -1);
        EQ(ce_hip_process(&h), -1);
        EQ(e.ntx, ntx);
        EQ(h.state, st);
        EQ((int)h.samples, smp);
    }
    /* the ADC callback does nothing in this mode */
    ce_hip_adc_callback(&h, 3.0f);
    EQ(h.wake, 0);
    /* a chip that says it entered advanced mode but fails the reply test */
    hip_setup(&e, &spi, &hw);
    e.no_adv_support = 1;
    ce_hip_setup(&h, &cfg, &hw, &spi);
    EQ(ce_hip_start(&h), -1);
    EQ(h.adv_mode, 0);
}

/* ---------------- MAX31855 / 31856 / 6675 ---------------- */
typedef struct egt_emu {
    int type;                       /* 0 none (MISO low), 1 high, 2/3/4 chip types as ce_egt_type + 1 */
    p_u32 pk;                       /* MAX31855 packet, or MAX6675 packet in the low 16 bits */
    p_u8 regs[16];
    int fail;
    int n_calls;
    int last_dev;
} egt_emu;

/* one channel's chip select on the emulated bus */
typedef struct egt_ch {
    egt_emu *e;
    int ch;
} egt_ch;

static int egt_xfer(void *c, const p_u8 *tx, p_u8 *rx, size_t n)
{
    egt_ch *cs = (egt_ch *)c;
    egt_emu *e = cs->e;
    size_t i;
    e->n_calls++;
    e->last_dev = cs->ch;
    if (e->fail)
        return -1;
    for (i = 0; i < n; i++)
        rx[i] = e->type == 1 ? 0xFF : 0;
    if (e->type == CE_EGT_MAX31855 + 1 && n == 4) {
        rx[0] = (p_u8)(e->pk >> 24); rx[1] = (p_u8)(e->pk >> 16);
        rx[2] = (p_u8)(e->pk >> 8); rx[3] = (p_u8)e->pk;
    } else if (e->type == CE_EGT_MAX6675 + 1 && n >= 2) {
        for (i = 0; i + 1 < n; i += 2) {
            rx[i] = (p_u8)(e->pk >> 8);
            rx[i + 1] = (p_u8)e->pk;
        }
    } else if (e->type == CE_EGT_MAX31856 + 1) {
        if (tx[0] & 0x80) {
            for (i = 1; i < n; i++)
                e->regs[((tx[0] & 0x7F) + i - 1) & 15] = tx[i];
        } else {
            for (i = 1; i < n; i++)
                rx[i] = e->regs[((tx[0] & 0x7F) + i - 1) & 15];
        }
    }
    return 0;
}

static p_u32 pk31855(int temp_q, int cj_16, int fault)
{
    return (((p_u32)temp_q & 0x3FFFu) << 18) | (((p_u32)cj_16 & 0xFFFu) << 4) | (fault ? 0x10000u : 0) |
           ((p_u32)fault & 7u);
}

static void test_egt(void)
{
    egt_emu e;
    ce_spi_ops spi[2];
    const ce_spi_ops *bus[CE_EGT_CHANNELS];
    egt_ch cs[2];
    ce_egt egt;
    float t = 0.0f, cj = 0.0f;

    memset(&e, 0, sizeof(e));
    memset(spi, 0, sizeof(spi));
    memset(bus, 0, sizeof(bus));
    cs[0].e = cs[1].e = &e;
    cs[0].ch = 0;
    cs[1].ch = 2;
    spi[0].ctx = &cs[0];
    spi[1].ctx = &cs[1];
    spi[0].block = spi[1].block = egt_xfer;
    bus[0] = &spi[0];
    bus[2] = &spi[1];
    ce_egt_init(&egt, bus);
    EQ(ce_egt_read(&egt, 1, &t, &cj), CE_EGT_NOT_ENABLED);
    EQ(ce_egt_read(&egt, 9, &t, &cj), CE_EGT_NOT_ENABLED);
    /* MISO stuck low or high: no reply, type stays unknown */
    e.type = 0;
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_NO_REPLY);
    e.type = 1;
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_NO_REPLY);
    EQ(egt.types[0], CE_EGT_UNKNOWN);

    /* MAX31855: 1023.75 C counts 4095, cold junction 25.0625 C = 401 */
    e.type = CE_EGT_MAX31855 + 1;
    e.pk = pk31855(4095, 401, 0);
    EQ(ce_egt_read(&egt, 2, &t, &cj), CE_EGT_OK);
    EQ(e.last_dev, 2);
    EQ(egt.types[2], CE_EGT_MAX31855);
    NEAR((long)(t * 100.0f), 102375, 0);
    NEAR((long)(cj * 10000.0f), 250625, 0);
    e.pk = pk31855(-41, -17, 0);                /* -10.25 C, cold junction -1.0625 C */
    EQ(ce_egt_read(&egt, 2, &t, &cj), CE_EGT_OK);
    NEAR((long)(t * 100.0f), -1025, 0);
    NEAR((long)(cj * 10000.0f), -10625, 0);
    e.pk = pk31855(100, 400, 1);
    EQ(ce_egt_read(&egt, 2, &t, &cj), CE_EGT_OPEN_CIRCUIT);
    e.pk = pk31855(100, 400, 2);
    EQ(ce_egt_read(&egt, 2, &t, &cj), CE_EGT_SHORT_TO_GND);
    e.pk = pk31855(100, 400, 4);
    EQ(ce_egt_read(&egt, 2, &t, &cj), CE_EGT_SHORT_TO_VCC);
    EQ(egt.types[2], CE_EGT_MAX31855);
    /* reserved bits set or an all ones/zeros packet: no reply, and the type is forgotten */
    e.pk = pk31855(100, 400, 0) | 0x8u;
    EQ(ce_egt_read(&egt, 2, &t, &cj), CE_EGT_NO_REPLY);
    EQ(egt.types[2], CE_EGT_UNKNOWN);
    t_mix_u32(fbits(t));

    /* MAX31856: 850.5 C = 108864 counts (1/128), cold junction 31.25 C = 2000 (1/64) */
    memset(&e, 0, sizeof(e));
    e.type = CE_EGT_MAX31856 + 1;
    {
        long lt = 108864L, lc = 2000L;
        e.regs[0x0A] = (p_u8)(lc >> 6);
        e.regs[0x0B] = (p_u8)((lc & 0x3F) << 2);
        e.regs[0x0C] = (p_u8)(lt >> 11);
        e.regs[0x0D] = (p_u8)((lt >> 3) & 0xFF);
        e.regs[0x0E] = (p_u8)((lt & 7) << 5);
    }
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_OK);
    EQ(egt.types[0], CE_EGT_MAX31856);
    EQ(e.regs[0], 0xA1);                        /* CR0 as detect() writes it */
    EQ(e.regs[1], 0x23);                        /* CR1 */
    NEAR((long)(t * 100.0f), 85050, 0);
    NEAR((long)(cj * 100.0f), 3125, 0);
    {
        long lt = -1568L + 524288L, lc = -80L + 16384L;     /* -12.25 C, -1.25 C */
        e.regs[0x0A] = (p_u8)(lc >> 6);
        e.regs[0x0B] = (p_u8)((lc & 0x3F) << 2);
        e.regs[0x0C] = (p_u8)(lt >> 11);
        e.regs[0x0D] = (p_u8)((lt >> 3) & 0xFF);
        e.regs[0x0E] = (p_u8)((lt & 7) << 5);
    }
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_OK);
    NEAR((long)(t * 100.0f), -1225, 0);
    NEAR((long)(cj * 100.0f), -125, 0);
    e.regs[0x0F] = 1;
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_OPEN_CIRCUIT);
    e.regs[0x0F] = 2;
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_SHORT_TO_VCC);
    EQ(egt.types[0], CE_EGT_MAX31856);
    e.fail = 1;
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_NO_REPLY);
    EQ(egt.types[0], CE_EGT_UNKNOWN);
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_NO_REPLY);

    /* MAX6675: 500.25 C = 2001 counts << 3; open circuit bit 2; slow refresh */
    memset(&e, 0, sizeof(e));
    e.type = CE_EGT_MAX6675 + 1;
    e.pk = 2001u << 3;
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_OK);
    EQ(egt.types[0], CE_EGT_MAX6675);
    NEAR((long)(t * 100.0f), 50025, 0);
    NEAR((long)(cj * 100.0f), -27315, 0);
    EQ(ce_egt_refresh_ms(&egt), 250);
    e.pk = (2001u << 3) | 4u;
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_OPEN_CIRCUIT);
    e.pk = 0x8000u | (5u << 3);
    EQ(ce_egt_read(&egt, 0, &t, &cj), CE_EGT_NO_REPLY);
    EQ(ce_egt_refresh_ms(&egt), 100);
    EQ(strcmp(ce_egt_state_name(CE_EGT_OPEN_CIRCUIT), "Open"), 0);
    EQ(strcmp(ce_egt_state_name(99), "invalid"), 0);
    EQ(strcmp(ce_egt_type_name(CE_EGT_MAX31856), "max31856"), 0);
}

/* ---------------- LPS25 / LPS22 (test_lps25.cpp) ---------------- */
typedef struct lps_emu {
    p_u8 who;
    int single_reads;
    int raw_temp;
    p_u8 wr[8][2];
    int nwr;
    p_u8 status;
} lps_emu;

static int lps_write(void *c, p_u8 addr, const p_u8 *tx, size_t n)
{
    lps_emu *e = (lps_emu *)c;
    if (addr != 0x5C || n != 2)
        return -1;
    if (e->nwr < 8) {
        e->wr[e->nwr][0] = tx[0];
        e->wr[e->nwr][1] = tx[1];
        e->nwr++;
    }
    return 0;
}

static int lps_read(void *c, p_u8 addr, p_u8 *rx, size_t n)
{
    (void)c; (void)addr; (void)rx; (void)n;
    return -1;                                  /* MSG_RESET */
}

static int lps_wr(void *c, p_u8 addr, const p_u8 *tx, size_t tn, p_u8 *rx, size_t rn)
{
    lps_emu *e = (lps_emu *)c;
    if (addr == 0x5c && tn == 1 && rn == 1) {
        e->single_reads++;
        if (tx[0] != 0x0f)
            return -1;                          /* only the identity register is modelled */
        rx[0] = e->who;
        return 0;
    }
    if (addr == 0x5c && tn == 1 && rn == 6 && tx[0] == 0xa7) {
        rx[0] = e->status;                      /* pressure and temperature available */
        rx[1] = 0x00;
        rx[2] = 0x80;
        rx[3] = 0x3e;                           /* 100 kPa at 40960 counts/kPa */
        rx[4] = (p_u8)(e->raw_temp & 0xff);
        rx[5] = (p_u8)((e->raw_temp >> 8) & 0xff);
        return 0;
    }
    return -1;
}

static void lps_bus(lps_emu *e, ce_i2c_bus *b, p_u8 who)
{
    memset(e, 0, sizeof(*e));
    e->who = who;
    e->status = 0x03;
    memset(b, 0, sizeof(*b));
    b->ctx = e;
    b->op_write = lps_write;
    b->op_read = lps_read;
    b->op_write_read = lps_wr;
}

static void test_lps(void)
{
    lps_emu e;
    ce_i2c_bus bus;
    ce_lps l;
    float kpa = 0.0f;
    int k;
    static const p_u8 lps22ids[2] = {0xb1, 0xb3};

    /* LegacyPinsWorkWithoutSharedBus */
    lps_bus(&e, &bus, 0xbd);
    EQ(ce_lps_init(&l, &bus), 0);
    EQ(l.has_init, 1);
    EQ(e.nwr, 1);
    EQ(e.wr[0][0], 0x20);                       /* CTRL_REG1 of the LPS25 */
    EQ(e.wr[0][1], 0xA6);                       /* PD | 7 Hz | BDU | RESET_AZ */
    EQ(ce_lps_read(&l, &kpa), 0);
    NEAR((long)(kpa * 100.0f), 10000, 1);
    /* Lps22hhIsAccepted */
    lps_bus(&e, &bus, 0xb3);
    EQ(ce_lps_init(&l, &bus), 0);
    EQ(e.wr[0][0], 0x10);                       /* CTRL_REG1 of the LPS22 */
    EQ(e.wr[0][1], 0x26);                       /* no PD bit on LPS22 */
    EQ(ce_lps_read(&l, &kpa), 0);
    NEAR((long)(kpa * 100.0f), 10000, 1);
    /* UnknownChipIsRejected */
    lps_bus(&e, &bus, 0xb4);
    EQ(ce_lps_init(&l, &bus), -1);
    EQ(l.has_init, 0);
    EQ(l.who_am_i, 0xb4);
    EQ(e.nwr, 0);
    EQ(ce_lps_read(&l, &kpa), -1);
    /* a bus that does not answer reads WHO_AM_I as 0 */
    lps_bus(&e, &bus, 0xbd);
    bus.op_write_read = 0;
    EQ(ce_lps_init(&l, &bus), -1);
    EQ(l.who_am_i, 0);
    /* TemperatureFormulaDependsOnChip */
    for (k = 0; k < 2; k++) {
        lps_bus(&e, &bus, lps22ids[k]);
        EQ(ce_lps_init(&l, &bus), 0);
        e.raw_temp = 3333;
        EQ(ce_lps_read(&l, &kpa), 0);
        NEAR((long)(l.temperature * 100.0f), 3333, 1);
        e.raw_temp = -1050;
        EQ(ce_lps_read(&l, &kpa), 0);
        NEAR((long)(l.temperature * 100.0f), -1050, 1);
    }
    lps_bus(&e, &bus, 0xbd);
    EQ(ce_lps_init(&l, &bus), 0);
    e.raw_temp = 0;
    EQ(ce_lps_read(&l, &kpa), 0);
    NEAR((long)(l.temperature * 100.0f), 4250, 1);
    e.raw_temp = -4800;
    EQ(ce_lps_read(&l, &kpa), 0);
    NEAR((long)(l.temperature * 100.0f), 3250, 1);
    /* no pressure data, and pressures outside 50..120 kPa, are rejected */
    e.status = 0x01;
    EQ(ce_lps_read(&l, &kpa), -1);
    e.status = 0x03;
    EQ(ce_lps_read(&l, &kpa), 0);
    t_mix_u32(fbits(l.temperature));
}

/* ---------------- NMEA ---------------- */
typedef struct gps_row {
    const char *msg;
    int type, quality;
    p_u32 lat, lon, speed, alt, course;
    int sats, latc, lonc, year, month, day, hour, min, sec, pad;
} gps_row;

static const gps_row gps_rows[] = {
    {"", 128, 0, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {"$GPRMC,173843,A,3349.896,N,11808.521,W,000.0,360.0,230108,013.4,E*69", 1, 4, 0x45515e56u, 0x46388216u, 0x00000000u, 0x00000000u, 0x43b40000u, 0, 78, 87, 108, 1, 23, 17, 38, 43, 0},
    {"$GPGGA,111609.14,5001.27,N,3613.06,E,3,08,0.0,10.2,M,0.0,M,0.0,0000*70", 2, 3, 0x424815adu, 0x4210dee4u, 0x00000000u, 0x41233333u, 0x43b40000u, 8, 78, 69, 108, 1, 23, 17, 38, 43, 0},
    {"$GPRMC,111609.14,A,5001.27,N,3613.06,E,11.2,0.0,261206,0.0,E*50", 1, 4, 0x459c4a29u, 0x4561d0f6u, 0x41333333u, 0x41233333u, 0x00000000u, 8, 78, 69, 106, 12, 26, 11, 16, 9, 0},
    {"$GPRMC,173843,A,3349.896,N,11808.521,W,000.0,360.0,230108,013.4,E*69", 1, 4, 0x45515e56u, 0x46388216u, 0x00000000u, 0x41233333u, 0x43b40000u, 8, 78, 87, 108, 1, 23, 17, 38, 43, 0},
    {"$GPGGA,092750.000,5321.6802,N,00630.3372,W,1,8,1.03,61.7,M,55.2,M,,*76", 2, 1, 0x42557202u, 0xc0d02e0cu, 0x00000000u, 0x4276cccdu, 0x43b40000u, 8, 78, 87, 108, 1, 23, 17, 38, 43, 0},
    {"$GPRMC,225446,V,4916.45,N,12311.12,W,000.5,054.7,191194,020.3,E*7f", 1, 0, 0x42557202u, 0xc0d02e0cu, 0x00000000u, 0x4276cccdu, 0x43b40000u, 8, 78, 87, 108, 1, 23, 17, 38, 43, 0},
    {"$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6a", 1, 4, 0x4596384eu, 0x448d6000u, 0x41b33333u, 0x4276cccdu, 0x42a8cccdu, 8, 78, 69, 194, 3, 23, 12, 35, 19, 0},
    {"$GPGGA,123519,4807.038,S,01131.000,W,1,08,0.9,-12.5,M,46.9,M,,*53", 2, 1, 0xc240781fu, 0xc1384445u, 0x41b33333u, 0xc1380000u, 0x42a8cccdu, 8, 83, 87, 194, 3, 23, 12, 35, 19, 0},
    {"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47", 2, 1, 0x4240781fu, 0x41384445u, 0x41b33333u, 0x4408599au, 0x42a8cccdu, 8, 78, 69, 194, 3, 23, 12, 35, 19, 0},
    {"$GPRMC,000001,A,0000.000,N,00000.000,E,1.5,2.5,010100,,*1f", 1, 4, 0x00000000u, 0x00000000u, 0x3fc00000u, 0x4408599au, 0x40200000u, 8, 78, 69, 100, 1, 1, 0, 0, 1, 0},
    {"$GNRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*74", 0, 4, 0x00000000u, 0x00000000u, 0x3fc00000u, 0x4408599au, 0x40200000u, 8, 78, 69, 100, 1, 1, 0, 0, 1, 0},
    {"$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*00", 128, 4, 0x00000000u, 0x00000000u, 0x3fc00000u, 0x4408599au, 0x40200000u, 8, 78, 69, 100, 1, 1, 0, 0, 1, 0},
    {"$GPXXX,1,2*00", 128, 4, 0x00000000u, 0x00000000u, 0x3fc00000u, 0x4408599au, 0x40200000u, 8, 78, 69, 100, 1, 1, 0, 0, 1, 0},
    {"$GPGGA,123519,,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*59", 2, 1, 0xca3df4a8u, 0x41384445u, 0x00000000u, 0x4408599au, 0x00000000u, 8, 78, 69, 0, 0, 0, 0, 0, 0, 1},
    {"$GPGGA,123519,abc,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*39", 2, 1, 0xca3df4a8u, 0x41384445u, 0x00000000u, 0x4408599au, 0x00000000u, 8, 78, 69, 0, 0, 0, 0, 0, 0, 0},
    {"$GPGGA,123519,4807.038,N,xyz,E,1,08,0.9,545.4,M,46.9,M,,*10", 2, 1, 0x4240781fu, 0xca3df4a8u, 0x00000000u, 0x4408599au, 0x00000000u, 8, 78, 69, 0, 0, 0, 0, 0, 0, 0},
    {"$GPGGA,123519,4807.038,N,0.00000001,W,1,08,0.9,545.4,M,46.9,M,,*66", 2, 1, 0x4240781fu, 0x80000000u, 0x00000000u, 0x4408599au, 0x00000000u, 8, 78, 87, 0, 0, 0, 0, 0, 0, 0},
    {"$GPGGA,123519,nan,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*38", 2, 1, 0x7fc00000u, 0x41384445u, 0x00000000u, 0x4408599au, 0x00000000u, 8, 78, 69, 0, 0, 0, 0, 0, 0, 0},
    {"$GPGGA,123519,12345678,N,1,E,1,08,0.9,545.4,M,46.9,M,,*4c", 2, 1, 0x47f120a6u, 0x3c88893bu, 0x00000000u, 0x4408599au, 0x00000000u, 8, 78, 69, 0, 0, 0, 0, 0, 0, 0},
    {"$GPGGA,123519,99999999.5,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*42", 2, 1, 0x49742400u, 0x41384445u, 0x00000000u, 0x4408599au, 0x00000000u, 8, 78, 69, 0, 0, 0, 0, 0, 0, 0},
    {"$GPGGA,123519,-99999999.5,S,2000000000,W,1,08,0.9,545.4,M,46.9,M,,*4e", 2, 1, 0x49742400u, 0xcb989680u, 0x00000000u, 0x4408599au, 0x00000000u, 8, 83, 87, 0, 0, 0, 0, 0, 0, 0},
    {"$GPGGA,123519,,N,,E,1,08,0.9,545.4,M,46.9,M,,*75", 2, 1, 0xca3df4a8u, 0xca3df4a8u, 0x00000000u, 0x4408599au, 0x00000000u, 8, 78, 69, 0, 0, 0, 0, 0, 0, 0},
    {"$GPGGA,,,,,,0,00,,,M,,M,,*66", 2, 0, 0x4a3df4a8u, 0x4a3df4a8u, 0x00000000u, 0xcd946722u, 0x00000000u, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47", 2, 1, 0x4240781fu, 0x41384445u, 0x00000000u, 0x4408599au, 0x00000000u, 8, 78, 69, 0, 0, 0, 0, 0, 0, 0}
};

typedef struct rtc_emu {
    ce_gps_time now;
    int sets;
    ce_gps_time last;
} rtc_emu;

static void rtc_get(void *c, ce_gps_time *t)
{
    *t = ((rtc_emu *)c)->now;
}

static void rtc_set(void *c, const ce_gps_time *t)
{
    rtc_emu *r = (rtc_emu *)c;
    r->sets++;
    r->last = *t;
}

static void test_gps(void)
{
    ce_gps_loc loc;
    size_t i;
    ce_gps g;
    ce_gps_hooks hooks;
    rtc_emu rtc;
    const char *line = "$GPRMC,173843,A,3349.896,N,11808.521,W,000.0,360.0,230108,013.4,E*69\r\n";
    const char *p;
    int done = 0;

    memset(&loc, 0, sizeof(loc));
    for (i = 0; i < sizeof(gps_rows) / sizeof(gps_rows[0]); i++) {
        const gps_row *r = &gps_rows[i];
        if (r->pad)                     /* pad = 1: start from a zeroed record (rows from ref_gps2.cpp) */
            memset(&loc, 0, sizeof(loc));
        ce_gps_location(&loc, r->msg);
        EQ(loc.type, r->type);
        EQ(loc.quality, r->quality);
        CHECK(fbits(loc.latitude) == r->lat);
        CHECK(fbits(loc.longitude) == r->lon);
        CHECK(fbits(loc.speed) == r->speed);
        CHECK(fbits(loc.altitude) == r->alt);
        CHECK(fbits(loc.course) == r->course);
        EQ(loc.satellites, r->sats);
        EQ(loc.lat, r->latc);
        EQ(loc.lon, r->lonc);
        EQ(loc.time.year, r->year);
        EQ(loc.time.month, r->month);
        EQ(loc.time.day, r->day);
        EQ(loc.time.hour, r->hour);
        EQ(loc.time.minute, r->min);
        EQ(loc.time.second, r->sec);
        t_mix_u32(fbits(loc.latitude));
        t_mix_u32(fbits(loc.longitude));
    }
    /* testGpsParser's own assertions, in plain numbers (EPS3D = 0.001) */
    memset(&loc, 0, sizeof(loc));
    ce_gps_location(&loc, "$GPGGA,111609.14,5001.27,N,3613.06,E,3,08,0.0,10.2,M,0.0,M,0.0,0000*70");
    NEAR((long)(loc.latitude * 10000.0f), 500212, 1);
    NEAR((long)(loc.longitude * 10000.0f), 362177, 1);
    NEAR((long)(loc.altitude * 10.0f), 102, 0);
    EQ(loc.quality, 3);
    EQ(ce_nmea_valid_checksum("$GPRMC,173843,A,3349.896,N,11808.521,W,000.0,360.0,230108,013.4,E*69"), 0);
    EQ(ce_nmea_valid_checksum("$GPRMC,173843,A,3349.896,N,11808.521,W,000.0,360.0,230108,013.4,E*68"),
       CE_NMEA_CHECKSUM_ERR);
    EQ(ce_nmea_valid_checksum("$GPRMC,1"), CE_NMEA_CHECKSUM_ERR);
    EQ(ce_nmea_valid_checksum("$GPRMC,1*"), CE_NMEA_CHECKSUM_ERR);     /* rusEFI reads past the end */
    EQ(ce_nmea_valid_checksum("$GPRMC,1*4"), CE_NMEA_CHECKSUM_ERR);
    /* a byte >= 0x80 is XORed as unsigned char on every target (checksum 0xce) */
    EQ(ce_nmea_valid_checksum("$GPXXX,\xb0,1*ce"), 0);
    EQ(ce_nmea_valid_checksum("$GPXXX,\xb0,1*cf"), CE_NMEA_CHECKSUM_ERR);
    /* atoff: bit patterns of rusEFI's own atoff (efistringutil.cpp, 4185dc5) */
    {
        static const struct { const char *s; p_u32 bits; } af[] = {
            {"00000000000000000002147483647", 0x4f000000UL}, {"-2147483648", 0xcf000000UL},
            {"2147483647", 0x4f000000UL}, {"2147483648", 0xcd946722UL},
            {"311223344", 0x4d946722UL}, {"-311223344", 0xcd946722UL},
            {"311223344.5", 0x4d946722UL}, {"5.311223344", 0x40a9f58bUL},
            {"0012.0034", 0x41400dedUL}, {"  12", 0x41400000UL},
            {"\f\v12.5", 0x41480000UL}, {"      12", 0xcd946722UL},
            {"12.", 0xcd946722UL}, {".5", 0xcd946722UL}, {"-0.5", 0x3f000000UL},
            {"-3.25", 0xc0300000UL}, {"1e5", 0x3f800000UL}, {"0", 0UL}, {"000", 0UL},
            {"-", 0xcd946722UL}, {"+7.5", 0x40f00000UL}, {"12345678901", 0xcd946722UL},
            {"00012345678901", 0xcd946722UL},
            {"5.00000000000000000002147483647", 0x40a00000UL}, {"1.2.3", 0x3f804189UL},
            {"nan", 0x7fc00000UL}, {"abc", 0xcd946722UL}, {"", 0xcd946722UL},
            {"5.", 0xcd946722UL}, {"10.123456789", 0x4121f9aeUL}, {"49.5", 0x42460000UL},
            {"003", 0x40400000UL}, {"-0", 0UL}, {"  -2147483648.1", 0xcf000000UL}
        };
        size_t k;
        char big[130];
        for (k = 0; k < P_ARRAY_LEN(af); k++)
            EQ(fbits(ce_atoff(af[k].s)), af[k].bits);
        memset(big, '1', 99);
        big[99] = '\0';
        CHECK(fbits(ce_atoff(big)) != 0x7fc00000UL);
        memset(big, '1', 100);
        big[100] = '\0';
        EQ(fbits(ce_atoff(big)), 0x7fc00000UL);
    }
    /* messages that would crash rusEFI (too few fields) are dropped */
    memset(&loc, 0, sizeof(loc));
    ce_gps_location(&loc, "$GPGGA,123519,*5b");
    ce_gps_location(&loc, "$GPRMC,123519,A,4807.038*35");
    EQ(loc.quality == 0 || loc.quality == 4, 1);
    /* the line assembler of the GPS thread and the RTC update */
    memset(&rtc, 0, sizeof(rtc));
    rtc.now.second = 1;
    memset(&hooks, 0, sizeof(hooks));
    hooks.ctx = &rtc;
    hooks.get_rtc = rtc_get;
    hooks.set_rtc = rtc_set;
    ce_gps_init(&g, &hooks);
    for (p = line; *p; p++)
        done += ce_gps_feed(&g, *p);
    EQ(done, 1);
    EQ(g.messages, 1);
    EQ(g.loc.quality, 4);
    EQ(rtc.sets, 1);
    EQ(rtc.last.hour, 17);
    EQ(rtc.last.year, 108);
    NEAR((long)(ce_gps_speed(&g) * 10.0f), 0, 0);
    rtc.now.second = 43;                         /* the same second: no update */
    for (p = line; *p; p++)
        ce_gps_feed(&g, *p);
    EQ(g.messages, 2);
    EQ(rtc.sets, 1);
    /* a line of 256 characters is cut and handled */
    for (i = 0; i < 300; i++)
        ce_gps_feed(&g, 'x');
    EQ(g.messages, 3);
    EQ(g.loc.type, CE_NMEA_CHECKSUM_ERR);
}

/* ---------------- K-line ---------------- */
static int kl_total;

static size_t kl_count_source(void *c, p_u8 *buf, size_t max)
{
    (void)c; (void)max;
    if (kl_total == 0)
        return 0;
    buf[0] = (p_u8)kl_total;
    kl_total--;
    return 1;
}

typedef struct kl_emu {
    p_u8 in[32];
    size_t n_in, pos;
    p_u8 out[32];
    size_t n_out;
    int log_events;
} kl_emu;

static size_t kl_src(void *c, p_u8 *buf, size_t max)
{
    kl_emu *e = (kl_emu *)c;
    size_t n = e->n_in - e->pos;
    size_t i;
    if (n > max)
        n = max;
    for (i = 0; i < n; i++)
        buf[i] = e->in[e->pos + i];
    e->pos += n;
    return n;
}

static int kl_sink(void *c, const p_u8 *buf, size_t n)
{
    kl_emu *e = (kl_emu *)c;
    size_t i;
    for (i = 0; i < n && e->n_out < 32; i++)
        e->out[e->n_out++] = buf[i];
    return 0;
}

static void kl_log(void *c, int ev, int a, int b)
{
    (void)a; (void)b; (void)ev;
    ((kl_emu *)c)->log_events++;
}

static void kl_frame(kl_emu *e, const p_u8 *body, size_t n, p_u8 crc)
{
    memcpy(e->in, body, n);
    e->in[n] = crc;
    e->n_in = n + 1;
    e->pos = 0;
    e->n_out = 0;
}

static void test_kline(void)
{
    /* test_kline_bytes_aggregator.cpp: source */
    p_u8 b[16];
    ce_kline k;
    ce_kline_cfg cfg;
    kl_emu e;
    static const p_u8 d31[8] = {0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38};
    static const p_u8 st1[4] = {0x00, 0x40, 0x06, 0x00};
    static const p_u8 st2[4] = {0x00, 0x60, 0x86, 0x00};
    static const p_u8 o1[6] = {0x02, 0x00, 0x00, 0x69, 0x00, 0x00};
    static const p_u8 o2[6] = {0x82, 0x00, 0x10, 0x69, 0x00, 0x00};
    static const p_u8 o3[6] = {0x02, 0x00, 0x00, 0xBE, 0x00, 0x00};
    static const p_u8 o4[6] = {0x02, 0x00, 0x00, 0x01, 0x00, 0x00};
    size_t got;
    int i;

    kl_total = 11;
    EQ(ce_kline_read_while_gives(kl_count_source, 0, b, sizeof(b)), 11);
    EQ(b[0], 11);
    EQ(b[7], 4);
    /* a full buffer stops the read */
    kl_total = 40;
    EQ(ce_kline_read_while_gives(kl_count_source, 0, b, sizeof(b)), 16);

    /* crc8hondak.cpp, run on the same data */
    EQ(ce_crc8_hondak(d31, 8), 0x17);
    EQ(ce_crc8_hondak(d31, 0), 0x00);
    EQ(ce_crc8_hondak(st1, 4), 0xa3);
    EQ(ce_crc8_hondak(st2, 4), 0xf1);
    EQ(ce_crc8_hondak(o1, 6), 0xde);
    EQ(ce_crc8_hondak(o2, 6), 0x85);
    EQ(ce_crc8_hondak(o3, 6), 0xd6);
    EQ(ce_crc8_hondak(o4, 6), 0x66);

    ce_kline_defaults(&cfg);
    EQ(cfg.baud, 10400);
    cfg.baud = 50;
    ce_kline_init(&k, &cfg);
    EQ(k.cfg.baud, 10400);                      /* under 100 means the default */
    EQ(k.kvalues[0], 2);
    cfg.baud = 9600;
    cfg.do_honda_send = 1;
    cfg.verbose = 1;
    ce_kline_init(&k, &cfg);
    EQ(k.cfg.baud, 9600);
    memset(&e, 0, sizeof(e));
    k.on_log = kl_log;
    k.log_ctx = &e;

    /* a status packet with a good CRC: blower on -> A/C request; it answers with the gauge frame */
    kl_frame(&e, st2, 4, 0xf1);
    got = ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 55.0f, 1);
    EQ(got, 5);
    EQ(k.ac_request, 1);
    EQ(k.last_status1, 0x60);
    EQ(k.total_bytes, 5);
    EQ(e.n_out, 7);
    EQ(memcmp(e.out, o1, 6), 0);                /* 55 + 50 = 105 = 0x69 */
    EQ(e.out[6], 0xde);
    EQ(k.ignore_recent_transmit, 1);
    CHECK(e.log_events >= 3);
    /* the answer is read back on the single wire: not answered, not handled twice */
    kl_frame(&e, o1, 6, 0xde);
    got = ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 55.0f, 1);
    EQ(got, 7);
    EQ(e.n_out, 0);
    EQ(k.ignore_recent_transmit, 0);
    EQ(k.ac_request, 1);
    /* blower off, no headlights: request cleared */
    kl_frame(&e, st1, 4, 0xa3);
    ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 55.0f, 1);
    EQ(k.ac_request, 0);
    /* the 30th answer carries 0x82 / 0x10 */
    k.send_counter = 29;
    k.ignore_recent_transmit = 0;
    kl_frame(&e, st1, 4, 0xa3);
    ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 55.0f, 1);
    EQ(memcmp(e.out, o2, 6), 0);
    EQ(e.out[6], 0x85);
    /* no coolant value: 140 + 50 */
    k.ignore_recent_transmit = 0;
    kl_frame(&e, st1, 4, 0xa3);
    ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 0.0f, 0);
    EQ(e.out[3], 0xBE);
    EQ(e.out[6], 0xd6);
    /* a negative value is held at 1 */
    k.ignore_recent_transmit = 0;
    kl_frame(&e, st1, 4, 0xa3);
    ce_kline_poll(&k, kl_src, &e, kl_sink, &e, -300.0f, 1);
    EQ(e.out[3], 1);
    EQ(e.out[6], 0x66);
    /* a bad CRC is ignored (and the "hack" for a 5 byte status packet with only byte 4 right) */
    k.ac_request = 0;
    k.ignore_recent_transmit = 1;
    kl_frame(&e, st2, 4, 0x00);
    ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 55.0f, 1);
    EQ(k.ac_request, 0);
    memset(&e, 0, sizeof(e));
    e.in[0] = 0x00; e.in[1] = 0x60; e.in[2] = 0x86; e.in[3] = 0x00;
    e.in[4] = ce_crc8_hondak(e.in, 4);
    e.in[5] = 0x55;                              /* junk instead of the real CRC */
    e.n_in = 6;
    ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 55.0f, 1);
    EQ(k.ac_request, 1);
    /* a single byte and silence */
    memset(&e, 0, sizeof(e));
    e.in[0] = 0x42;
    e.n_in = 1;
    EQ(ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 55.0f, 1), 1);
    EQ(ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 55.0f, 1), 0);
    /* a request nibble (1) is only logged */
    kl_frame(&e, st1, 4, 0xa3);
    e.in[0] = 0x01;
    e.in[4] = ce_crc8_hondak(e.in, 4);
    k.ac_request = 0;
    ce_kline_poll(&k, kl_src, &e, kl_sink, &e, 55.0f, 1);
    EQ(k.ac_request, 0);
    for (i = 0; i < 6; i++)
        t_mix(&k.kvalues[i], 1);
}

/* ---------------- accelerometers ---------------- */
typedef struct acc_emu {
    int chip;                       /* 1 LIS302DL, 2 LIS3DSH */
    p_u8 regs[256];
    p_u8 writes[16][8];
    p_u8 rcmd[32];                  /* the command byte of every read */
    int nr;
    size_t wlen[16];
    int nw;
} acc_emu;

static int acc_xfer(void *c, const p_u8 *tx, p_u8 *rx, size_t n)
{
    acc_emu *e = (acc_emu *)c;
    size_t i;
    p_u8 reg;
    if (tx[0] & 0x80) {                         /* read */
        if (e->nr < 32)
            e->rcmd[e->nr++] = tx[0];
        reg = (p_u8)(tx[0] & 0x3F);
        if (e->chip == 2 || e->chip == 3)
            reg = (p_u8)(tx[0] & 0x7F);
        if (rx)
            for (i = 1; i < n; i++)
                rx[i] = e->regs[(reg + i - 1) & 0xFF];
    } else {
        if (e->nw < 16) {
            for (i = 0; i < n && i < 8; i++)
                e->writes[e->nw][i] = tx[i];
            e->wlen[e->nw] = n;
            e->nw++;
        }
    }
    return 0;
}

static void test_accm(void)
{
    acc_emu e;
    ce_spi_ops spi;
    ce_accm a;
    ce_accm_cfg cfg;
    float mg[3];

    memset(&e, 0, sizeof(e));
    memset(&spi, 0, sizeof(spi));
    spi.ctx = &e;
    spi.block = acc_xfer;
    ce_accm_defaults(&cfg);
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_NONE);           /* WHO_AM_I reads 0 */
    EQ(ce_accm_read_mg(&a, mg), -1);
    EQ(ce_accm_poll(&a, 1), -1);

    /* LIS302DL: WHO_AM_I 0x3B, CTRL_REG1/2 written as one multi-write at 0x20|0x40 */
    e.chip = 1;
    e.regs[0x0F] = 0x3B;
    e.regs[0x29] = 18;                          /* x: 18 counts * 72 mg */
    e.regs[0x2B] = 0xF0;                        /* y: -16 */
    e.regs[0x2D] = 14;
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS302DL);
    EQ(e.nw, 1);
    EQ(e.writes[0][0], 0x60);
    EQ(e.writes[0][1], 0x67);                   /* XYZ | PD | 8 g */
    EQ(e.writes[0][2], 0x00);
    EQ(e.wlen[0], 3);
    EQ(ce_accm_read_mg(&a, mg), 0);
    NEAR((long)mg[0], 1296, 0);
    NEAR((long)mg[1], -1152, 0);
    NEAR((long)mg[2], 1008, 0);
    EQ(ce_accm_poll(&a, 1), 0);
    NEAR((long)(a.lat * 1000.0f), 1296, 1);
    NEAR((long)(a.lon * 1000.0f), -1152, 1);
    NEAR((long)(a.vert * 1000.0f), 1008, 1);

    /* LIS3DSH: WHO_AM_I 0x3F, three single register writes, 16 bit axes */
    memset(&e, 0, sizeof(e));
    e.chip = 2;
    e.regs[0x0F] = 0x3F;
    e.regs[0x28] = 0x00; e.regs[0x29] = 0x04;   /* x = 1024 */
    e.regs[0x2A] = 0x00; e.regs[0x2B] = 0xFC;   /* y = -1024 */
    e.regs[0x2C] = 0x10; e.regs[0x2D] = 0x00;   /* z = 16 */
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS3DSH);
    EQ(e.nw, 3);
    EQ(e.writes[0][0], 0x20); EQ(e.writes[0][1], 0x57);          /* CTRL_REG4: XYZ | 50 Hz */
    EQ(e.writes[1][0], 0x24); EQ(e.writes[1][1], 0x08);          /* CTRL_REG5: 4 g only (no ADVANCED antialiasing) */
    EQ(e.writes[2][0], 0x25); EQ(e.writes[2][1], 0x10);          /* CTRL_REG6: address increment */
    EQ(ce_accm_read_mg(&a, mg), 0);
    NEAR((long)(mg[0] * 100.0f), 12288, 1);      /* 1024 * 0.12 mg */
    NEAR((long)(mg[1] * 100.0f), -12288, 1);
    NEAR((long)(mg[2] * 100.0f), 192, 1);
    EQ(ce_accm_poll(&a, 0), 0);
    NEAR((long)(a.lat * 1000.0f), 0, 0);         /* use_imu off: nothing published */
    t_mix_u32(fbits(mg[0]));

    /* LIS2DW12 (lis2dw12.c): probed first; WHO_AM_I 0x44 read with 0x8F; CTRL_REG2 (address
     * increment | BDU) written alone, then CTRL_REG1..6 in one 6 byte write (command =
     * reg & 0x7F): 25 Hz | high performance | low-power mode 2, BDU, BW ODR/4 | 4 g |
     * LPF | low noise. Raw values are NOT sign extended (rusEFI quirk). */
    memset(&e, 0, sizeof(e));
    e.chip = 3;
    e.regs[0x0F] = 0x44;
    e.regs[0x28] = 0x64; e.regs[0x29] = 0x00;   /* x = 100 */
    e.regs[0x2A] = 0xFF; e.regs[0x2B] = 0xFF;   /* y = 65535 (-1 as int16, unsigned in rusEFI) */
    e.regs[0x2C] = 0x00; e.regs[0x2D] = 0x01;   /* z = 256 */
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS2DW12);
    EQ(e.nr, 1);
    EQ(e.rcmd[0], 0x8F);
    EQ(e.nw, 2);
    EQ(e.wlen[0], 2);
    EQ(e.writes[0][0], 0x21); EQ(e.writes[0][1], 0x0C);
    EQ(e.wlen[1], 7);
    EQ(e.writes[1][0], 0x20); EQ(e.writes[1][1], 0x35); EQ(e.writes[1][2], 0x0C);
    EQ(e.writes[1][3], 0x00); EQ(e.writes[1][4], 0x00); EQ(e.writes[1][5], 0x00);
    EQ(e.writes[1][6], 0x54);
    e.nr = 0;
    EQ(ce_accm_read_mg(&a, mg), 0);
    EQ(e.nr, 1);
    EQ(e.rcmd[0], 0xA8);                        /* OUT_X_L | read, 6 bytes */
    CHECK(fbits(a.sens[0]) == fbits(0.488f * 0.00980665f));
    CHECK(fbits(mg[0]) == fbits(100.0f * (0.488f * 0.00980665f)));
    CHECK(fbits(mg[1]) == fbits(65535.0f * (0.488f * 0.00980665f)));
    CHECK(fbits(mg[2]) == fbits(256.0f * (0.488f * 0.00980665f)));
    EQ(ce_accm_poll(&a, 1), 0);
    CHECK(fbits(a.lat) == fbits(mg[0] / 1000.0f));
    t_mix_u32(fbits(mg[1]));

    /* LIS2DH12 (lsm303agr.c, SPI): the LIS2DW12 probe (0x8F) sees 0x33 and fails, then
     * WHO_AM_I with 0x0F | MS | RD = 0xCF; CTRL_REG1_A..4_A written as one 4 byte write at
     * 0x20 | 0x40: XYZ | 50 Hz, 0, 0, 4 g; 16 bit signed axes, 0.12 per count */
    memset(&e, 0, sizeof(e));
    e.chip = 4;
    e.regs[0x0F] = 0x33;
    e.regs[0x28] = 0x00; e.regs[0x29] = 0x04;   /* x = 1024 */
    e.regs[0x2A] = 0x00; e.regs[0x2B] = 0xFC;   /* y = -1024 */
    e.regs[0x2C] = 0x10; e.regs[0x2D] = 0x00;   /* z = 16 */
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS2DH12);
    EQ(e.nr, 2);
    EQ(e.rcmd[0], 0x8F);
    EQ(e.rcmd[1], 0xCF);
    EQ(e.nw, 1);
    EQ(e.wlen[0], 5);
    EQ(e.writes[0][0], 0x60); EQ(e.writes[0][1], 0x47); EQ(e.writes[0][2], 0x00);
    EQ(e.writes[0][3], 0x00); EQ(e.writes[0][4], 0x10);
    e.nr = 0;
    EQ(ce_accm_read_mg(&a, mg), 0);
    EQ(e.nr, 1);
    EQ(e.rcmd[0], 0xE8);                        /* OUT_X_L | MS | RD */
    CHECK(fbits(mg[0]) == fbits(1024.0f * 0.120f));
    CHECK(fbits(mg[1]) == fbits(-1024.0f * 0.120f));
    CHECK(fbits(mg[2]) == fbits(16.0f * 0.120f));
    t_mix_u32(fbits(mg[1]));

    /* the probe order: a LIS302DL answering 0x3B makes all four probes in sequence; the
     * chips mask (a board's EFI_ONBOARD_MEMS_* set) leaves the others out */
    memset(&e, 0, sizeof(e));
    e.chip = 1;
    e.regs[0x0F] = 0x3B;
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_LIS302DL);
    EQ(e.nr, 3);                                /* LIS2DW12 0x8F, LIS2DH12 0xCF, LIS302DL 0x8F */
    EQ(e.rcmd[0], 0x8F);
    EQ(e.rcmd[1], 0xCF);
    EQ(e.rcmd[2], 0x8F);
    memset(&e, 0, sizeof(e));
    e.chip = 4;
    e.regs[0x0F] = 0x33;
    cfg.chips = CE_ACCM_CHIP_LIS302DL | CE_ACCM_CHIP_LIS3DSH;     /* Discovery build: no LIS2DH12 */
    EQ(ce_accm_init(&a, &spi, &cfg), CE_ACCM_NONE);
    EQ(e.nw, 0);
    cfg.chips = CE_ACCM_ALL_CHIPS;
}

void test_drv_b(void)
{
    test_hip_logic();
    test_hip_default_mode();
    test_hip_advanced_mode();
    test_egt();
    test_lps();
    test_gps();
    test_kline();
    test_accm();
}
