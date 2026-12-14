/* test_extdev.c - the external devices on the tune (ce_extdev): what each setting brings up, the sensors they feed, the
 * stepper idle valve from the idle position, the ignition key input, the output channels. The drivers' own frames are in
 * test_drv_a.c, test_drv_b.c, test_sent.c, test_stepper.c, test_spichips.c and test_i2c.c. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_extdev.h"
#include "ce_p2_sens.h"
#include "ce_sensp.h"

typedef struct spidev {
    unsigned what, dev, cs, mode, calls;
    ce_spi_ops ops;
} spidev;

static struct {
    int level[64], mode[64];
    unsigned rises[64];
    spidev spi[3 + CE_EGT_CHANNELS];
    p_u32 pk[CE_EGT_CHANNELS];          /* the MAX31855's word */
    p_u8 acc[256];                      /* the accelerometer's registers */
    ce_i2c_bus bus;
    unsigned i2c_scl, i2c_sda, pca_writes, lps_writes;
    int i2c_speed, i2c_starts;
    ce_dcm w[2];
    unsigned nw[2];
    int pos, saves, dac_started[2];
    unsigned dac[2];
    p_u8 kin[16], kout[16];
    size_t nkin, nkout;
} M;

static ce_extdev X;
static ce_engine E;
static ce_cfg C;
static ce_sensrt RT;
static unsigned char O[CE_OCH_SIZE];
static p_u32 ms;

static int s16(int off)
{
    int v = (int)O[off] | ((int)O[off + 1] << 8);

    return v >= 32768 ? v - 65536 : v;
}

/* ---- the platform ---- */

static int spi_block(void *ctx, const p_u8 *tx, p_u8 *rx, size_t n)
{
    spidev *d = (spidev *)ctx;
    size_t i;

    d->calls++;
    if (rx)
        for (i = 0; i < n; i++)
            rx[i] = 0;
    if (d->what == CE_XD_SPI_ACCM) {
        if ((tx[0] & 0x80) && rx)
            for (i = 1; i < n; i++)
                rx[i] = M.acc[((tx[0] & 0x3Fu) + i - 1u) & 0xFFu];
    } else if (d->what >= 3u && n == 4 && rx) {
        p_u32 pk = M.pk[d->what - 3u];

        rx[0] = (p_u8)(pk >> 24);
        rx[1] = (p_u8)(pk >> 16);
        rx[2] = (p_u8)(pk >> 8);
        rx[3] = (p_u8)pk;
    }
    return 0;
}

static const ce_spi_ops *io_spi(void *ctx, unsigned what, unsigned dev, unsigned cs, unsigned mode)
{
    spidev *d = &M.spi[what];

    P_UNUSED(ctx);
    if (dev > 3u)
        return 0;                       /* a bus the board does not have */
    memset(d, 0, sizeof(*d));
    d->what = what;
    d->dev = dev;
    d->cs = cs;
    d->mode = mode;
    d->ops.ctx = d;
    d->ops.block = spi_block;
    return &d->ops;
}

static int i2_write(void *c, p_u8 addr, const p_u8 *tx, size_t n)
{
    P_UNUSED(c);
    P_UNUSED(tx);
    P_UNUSED(n);
    if (addr == 0x40)
        M.pca_writes++;
    else if (addr == 0x5C)
        M.lps_writes++;
    else
        return -1;
    return 0;
}

static int i2_wr(void *c, p_u8 addr, const p_u8 *tx, size_t tn, p_u8 *rx, size_t rn)
{
    P_UNUSED(c);
    P_UNUSED(tn);
    memset(rx, 0, rn);
    if (addr == 0x40)
        return 0;
    if (addr != 0x5C)
        return -1;
    if (tx[0] == 0x0F)
        rx[0] = 0xBD;                   /* LPS25HB */
    if (rn == 6) {
        rx[0] = 3;
        rx[2] = 0x80;
        rx[3] = 0x3E;                   /* 100 kPa */
    }
    return 0;
}

static ce_i2c_bus *io_i2c(void *ctx, unsigned scl, unsigned sda, int speed)
{
    P_UNUSED(ctx);
    M.i2c_scl = scl;
    M.i2c_sda = sda;
    M.i2c_speed = speed;
    M.i2c_starts++;
    M.bus.op_write = i2_write;
    M.bus.op_write_read = i2_wr;
    return &M.bus;
}

static void io_mode(void *ctx, unsigned pin, int mode)
{
    P_UNUSED(ctx);
    if (pin < 64u)
        M.mode[pin] = mode;
}

static void io_write(void *ctx, unsigned pin, int level)
{
    P_UNUSED(ctx);
    if (pin < 64u) {
        if (level && !M.level[pin])
            M.rises[pin]++;
        M.level[pin] = level;
    }
}

static int io_read(void *ctx, unsigned pin)
{
    P_UNUSED(ctx);
    return pin < 64u ? M.level[pin] : 0;
}

static void io_winding(void *ctx, unsigned i, const ce_dcm *m)
{
    P_UNUSED(ctx);
    M.w[i] = *m;
    M.nw[i]++;
}

static int io_load(void *ctx)
{
    P_UNUSED(ctx);
    return M.pos;
}

static void io_save(void *ctx, int pos)
{
    P_UNUSED(ctx);
    M.pos = pos;
    M.saves++;
}

static void io_dac_start(void *ctx, int drv)
{
    P_UNUSED(ctx);
    M.dac_started[drv] = 1;
}

static void io_dac_put(void *ctx, int drv, unsigned v)
{
    P_UNUSED(ctx);
    M.dac[drv] = v;
}

static size_t io_krx(void *ctx, p_u8 *buf, size_t max)
{
    size_t n = M.nkin < max ? M.nkin : max;

    P_UNUSED(ctx);
    memcpy(buf, M.kin, n);
    M.nkin = 0;
    return n;
}

static int io_ktx(void *ctx, const p_u8 *buf, size_t n)
{
    size_t i;

    P_UNUSED(ctx);
    for (i = 0; i < n && M.nkout < sizeof(M.kout); i++)     /* the frame, then its CRC */
        M.kout[M.nkout++] = buf[i];
    return 0;
}

static ce_xd_io io;

static void io_all(void)
{
    memset(&io, 0, sizeof(io));
    io.spi = io_spi;
    io.i2c = io_i2c;
    io.pin_mode = io_mode;
    io.pin_write = io_write;
    io.pin_read = io_read;
    io.winding = io_winding;
    io.step_load = io_load;
    io.step_save = io_save;
    io.dac_start = io_dac_start;
    io.dac_put = io_dac_put;
    io.kline_rx = io_krx;
    io.kline_tx = io_ktx;
}

static void fresh(void)
{
    memset(&M, 0, sizeof(M));
    memset(&X, 0, sizeof(X));
    memset(&RT, 0, sizeof(RT));
    M.pos = -1;
    ms = 1000;
    io_all();
    ce_cfg_defaults(&C);
}

/* the tune as the platform starts it */
static void start(void)
{
    CHECK(ce_cfg_check(&C) == 0);
    ce_engine_init(&E, &C);
    E.sr = &RT;
    ce_p2_sens_configure(&E, ms * 1000u, 1);
    ce_xd_start(&X, &E, &io);
    E.xd = &X;
    E.vbat = 12500;
}

static void run(int n)
{
    for (; n > 0; n--) {
        ms++;
        if (RT.run)
            ce_sensors_time(&RT.S, ms * 1000u);
        ce_xd_poll(&X, ms, ms * 1000u);
    }
}

static void och(void)
{
    memset(O, 0, sizeof(O));
    ce_p2_boards_och(&E, O);
    ce_p2_chips_och(&E, O);
    ce_p2_candash_och(&E, O);
}

/* ---- */

static void t_nothing(void)
{
    ce_xd_io none;
    int i;

    /* the default tune: no device, no pin touched */
    fresh();
    start();
    run(1000);
    och();
    EQ(ce_xd_state(&X), CE_XD_ST_IGN);          /* 12.5 V, no key input */
    for (i = 0; i < 64; i++)
        EQ(M.mode[i], 0);
    EQ(M.i2c_starts, 0);
    EQ(X.repo.err.count, 0);
    EQ(s16(878), CE_XD_ST_IGN);
    for (i = 774; i < 792; i++)
        EQ(O[i], i >= 784 && i < 788 ? CE_EGT_NOT_ENABLED * 17 : 0);        /* egtChipStates: four bits each */

    /* everything configured on a platform that has nothing: all stays off */
    C.i2c1_sclPin = 1; C.i2c1_sdaPin = 2;
    CE_SETB(&C, i2c1_enabled, 1);
    C.lps25BaroSensorScl = 1; C.lps25BaroSensorSda = 2;
    C.accelerometerCsPin = 3; C.accelerometerSpiDevice = 1;
    C.max31855_cs1 = 4; C.max31855spiDevice = 1;
    C.mc33972_cs = 5; C.mc33972spiDevice = 1;
    C.drv8860_cs = 6; C.drv8860spiDevice = 1;
    C.pca96851_i2c_bus = 1; C.pca96851_i2c_addr = 0x40;
    C.dacOutputPins1 = 7;
    C.ignitionKeyDigitalPin = 8;
    C.idle_stepperStepPin = 9; C.idle_stepperDirectionPin = 10;
    CE_SETB(&C, useStepperIdle, 1);
    CE_SETB(&C, enableKline, 1);
    memset(&none, 0, sizeof(none));
    memset(&X, 0, sizeof(X));
    ce_xd_start(&X, &E, &none);
    run(1000);
    ce_xd_dac(&X, 0, 1.0f);
    EQ(ce_xd_state(&X), CE_XD_ST_IGN);
    CE_SETB(&C, useHbridgesToDriveIdleStepper, 1);
    ce_xd_start(&X, &E, &none);
    run(1000);
    EQ(ce_xd_state(&X), CE_XD_ST_IGN);
}

static void t_sensors(void)
{
    ce_sres r;

    fresh();
    CE_SETB(&C, sens_en, 1);
    C.i2c1_sclPin = 11; C.i2c1_sdaPin = 12; C.i2c1_speed = 1;
    CE_SETB(&C, i2c1_enabled, 1);
    C.lps25BaroSensorScl = 11; C.lps25BaroSensorSda = 12;       /* the pins of bus 1: the bus is shared */
    C.pca96851_i2c_bus = 1; C.pca96851_i2c_addr = 0x40; C.pca96851_pwm_freq = 200;
    C.accelerometerCsPin = 3; C.accelerometerSpiDevice = 2; C.accelerometerCsPinMode = 1;
    C.max31855_cs1 = 4; C.max31855_cs8 = 5; C.max31855spiDevice = 3;
    M.acc[0x0F] = 0x3B;                 /* LIS302DL */
    M.acc[0x29] = 14;
    M.pk[0] = ((p_u32)(500 * 4) << 18) | (25u << 8);
    M.pk[7] = ((p_u32)(801 * 4 + 1) << 18) | (25u << 8);
    start();
    EQ(M.i2c_starts, 1);
    EQ(M.i2c_scl, 11);
    EQ(M.i2c_sda, 12);
    EQ(M.i2c_speed, 1);
    EQ(M.spi[CE_XD_SPI_ACCM].cs, 3);
    EQ(M.spi[CE_XD_SPI_ACCM].dev, 2);
    EQ(M.spi[CE_XD_SPI_ACCM].mode, 1);
    EQ(M.spi[CE_XD_SPI_EGT(7)].cs, 5);
    EQ(X.accm.type, CE_ACCM_LIS302DL);
    CHECK(M.lps_writes > 0);
    run(1);
    CHECK(M.pca_writes > 0);
    och();
    EQ(ce_xd_state(&X) & 0xFFFu, CE_XD_ST_ACCM | CE_XD_ST_LPS | CE_XD_ST_PCA9685 | CE_XD_ST_IGN);
    EQ(ce_xd_state(&X) >> 12, 1);       /* I2C 1 */
    r = ce_sensor_get(&RT.S.reg, CE_ST_BarometricPressure);
    EQ(r.ok, 1);
    NEAR((long)(r.v * 100.0f), 10000, 1);
    r = ce_sensor_get(&RT.S.reg, CE_ST_EGT1);
    EQ(r.ok, 1);
    EQ((long)(r.v * 4.0f), 2000);
    EQ(s16(682), 2000);
    EQ(s16(866), 801 * 4 + 1);
    EQ(O[784] & 15, CE_EGT_OK);
    EQ(O[784] >> 4, CE_EGT_NOT_ENABLED);
    EQ(O[787] >> 4, CE_EGT_OK);
    EQ(ce_sensor_has(&RT.S.reg, CE_ST_EGT1 + 1), 0);

    /* the accelerometer is read every 20 ms; it replaces the CAN IMU only with useSpiImu */
    EQ(s16(694), 0);
    EQ(s16(696), 0);
    EQ(s16(698), 0);
    CE_SETB(&C, useSpiImu, 1);
    {
        unsigned n = M.spi[CE_XD_SPI_ACCM].calls, k;

        run(20);
        k = M.spi[CE_XD_SPI_ACCM].calls - n;
        CHECK(k > 0);
        run(200);
        EQ(M.spi[CE_XD_SPI_ACCM].calls - n, 11 * k);
    }
    och();
    CHECK(s16(694) != 0 || s16(696) != 0 || s16(698) != 0);

    /* an open thermocouple: the value ages out after 750 ms */
    M.pk[0] |= 0x10001u;
    run(700);
    EQ(ce_sensor_get(&RT.S.reg, CE_ST_EGT1).ok, 1);
    run(200);
    EQ(ce_sensor_get(&RT.S.reg, CE_ST_EGT1).ok, 0);
    EQ(ce_sensor_get(&RT.S.reg, CE_ST_EGT1 + 7).ok, 1);
    och();
    EQ(s16(682), 0);
    EQ(O[784] & 15, CE_EGT_OPEN_CIRCUIT);

    /* the sensor layer goes off and on again: the sensors follow */
    CE_SETB(&C, sens_en, 0);
    ce_p2_sens_configure(&E, ms * 1000u, 1);
    run(1);
    CHECK(X.reg == 0);
    CE_SETB(&C, sens_en, 1);
    ce_p2_sens_configure(&E, ms * 1000u, 1);
    run(300);
    EQ(ce_sensor_get(&RT.S.reg, CE_ST_BarometricPressure).ok, 1);

    /* the same start again (a tune change): the old sensors are out, the new in */
    ce_xd_start(&X, &E, &io);
    run(1);
    EQ(ce_sensor_get(&RT.S.reg, CE_ST_BarometricPressure).ok, 1);
    EQ(ce_sensor_has(&RT.S.reg, CE_ST_EGT1 + 7), 1);

    /* an analog barometer has priority, and so have the CAN EGT gauges */
    C.baroSensor_hwChannel = 2;
    CE_SETB(&C, enableAemXSeriesEgt, 1);
    ce_xd_start(&X, &E, &io);
    EQ(X.lps.has_init, 0);
    CHECK(X.egt.bus[0] == 0 && X.egt.bus[7] == 0);
    ce_xd_stop(&X);
    EQ(ce_sensor_has(&RT.S.reg, CE_ST_EGT1), 0);

    /* a chip select on a pin that has a function already is reported; a bus the board does not have: no chip */
    C.max31855_cs1 = 3;
    CE_SETB(&C, enableAemXSeriesEgt, 0);
    ce_xd_start(&X, &E, &io);
    EQ(X.repo.err.count, 1);
    C.accelerometerSpiDevice = 5;
    ce_xd_start(&X, &E, &io);
    EQ(X.repo.err.count, 0);
    EQ(X.accm.type, CE_ACCM_NONE);
}

static void t_stepper(void)
{
    /* step and direction: parks 200 steps (default 3 ms reaction time), then follows the idle position */
    fresh();
    C.idle_stepperStepPin = 20; C.idle_stepperDirectionPin = 21; C.stepperEnablePin = 22;
    CE_SETB(&C, useStepperIdle, 1);
    EQ(C.idleStepperTotalSteps, 200);
    start();
    EQ(X.step_kind, 1);
    EQ(M.level[22], 1);                 /* disabled */
    E.idle_pos10 = 500;
    run(1150);
    EQ(X.step.initial_set, 0);
    run(100);
    EQ(X.step.initial_set, 1);
    run(700);
    EQ(X.step.cur_pos, 100);
    EQ(M.pos, 100);
    EQ(M.rises[20], 200 + 100);
    EQ(M.level[22], 1);
    och();
    EQ(s16(876), 100);
    EQ(s16(780), 100);
    CHECK((ce_xd_state(&X) & (CE_XD_ST_STEP_UP | CE_XD_ST_STEP_POS)) == (CE_XD_ST_STEP_UP | CE_XD_ST_STEP_POS));
    E.idle_pos10 = 250;
    run(400);
    EQ(X.step.cur_pos, 50);
    EQ(M.level[21], 0);

    /* without the forced parking the saved position is taken up again */
    CE_SETB(&C, stepperForceParkingEveryRestart, 0);
    ce_xd_start(&X, &E, &io);
    run(2);
    EQ(X.step.initial_set, 1);
    EQ(X.step.cur_pos, 50);

    /* two H-bridges in full steps: both phases always on, at the bridges' PWM frequency */
    CE_SETB(&C, stepperForceParkingEveryRestart, 1);
    CE_SETB(&C, useHbridgesToDriveIdleStepper, 1);
    C.etbFreq = 800;
    ce_xd_start(&X, &E, &io);
    EQ(X.step_kind, 2);
    run(10);
    EQ(M.w[0].type, CE_DCM_PWM_ENABLE_PIN);
    EQ(M.w[0].hz, 800);
    CHECK(ce_dcm_out(&M.w[0], 1) > 0.5f || ce_dcm_out(&M.w[0], 2) > 0.5f);
    CHECK(ce_dcm_out(&M.w[1], 1) > 0.5f || ce_dcm_out(&M.w[1], 2) > 0.5f);
    run(1500);
    EQ(X.step.cur_pos, 50);
    /* the pins of two-wire bridges, and the raw outputs, carry the PWM themselves */
    CE_SETB(&C, stepper_dc_use_two_wires, 1);
    ce_xd_start(&X, &E, &io);
    run(10);
    EQ(M.w[1].type, CE_DCM_PWM_DIRECTION_PINS);
    CE_SETB(&C, stepper_dc_use_two_wires, 0);
    CE_SETB(&C, useRawOutputToDriveIdleStepper, 1);
    C.stepperNumMicroSteps = 8;
    C.stepperMinDutyCycle = 10;
    C.stepperMaxDutyCycle = 100;
    ce_xd_start(&X, &E, &io);
    EQ(X.step_kind, 3);
    run(10);
    EQ(M.w[0].type, CE_DCM_PWM_DIRECTION_PINS);
    C.stepperMaxDutyCycle = 60;         /* read live */
    run(1);
    EQ(X.sh.hb.cfg.max_duty_pct, 60);
    /* an invalid pin: no stepper */
    CE_SETB(&C, useRawOutputToDriveIdleStepper, 0);
    CE_SETB(&C, useHbridgesToDriveIdleStepper, 0);
    C.idle_stepperStepPin = 0;
    ce_xd_start(&X, &E, &io);
    EQ(X.step_kind, 0);

    /* no 12 V: the stepper waits */
    C.idle_stepperStepPin = 20;
    ce_xd_start(&X, &E, &io);
    E.vbat = 5000;
    M.rises[20] = 0;
    run(2000);
    EQ(M.rises[20], 0);
}

static int sent_frame(int sig0, int sig1)
{
    int n[8], i, r = 0;
    p_u32 m = 0;

    n[0] = 0;
    n[1] = (sig0 >> 8) & 15; n[2] = (sig0 >> 4) & 15; n[3] = sig0 & 15;
    n[4] = sig1 & 15; n[5] = (sig1 >> 4) & 15; n[6] = (sig1 >> 8) & 15;
    n[7] = 0;
    for (i = 0; i < 8; i++)
        m = (m << 4) | (p_u32)n[i];
    n[7] = ce_sent_crc4(m);
    (void)ce_xd_sent(&X, 0, 56u * 252u, 0, ms * 1000u);
    for (i = 0; i < 8; i++)
        r = ce_xd_sent(&X, 0, (p_u32)(12 + n[i]) * 252u, 0, ms * 1000u);
    return r;
}

static void t_sent(void)
{
    ce_sres r;
    int i, ok = 0;

    fresh();
    CE_SETB(&C, sens_en, 1);
    C.sentInputPins1 = 6;
    C.sentEtbType = CE_SENT_ETB_GM1;
    C.EtbSentInput = 1;
    C.FuelHighPressureSentType = CE_SENT_FP_GM;
    C.FuelHighPressureSentInput = 1;
    start();
    EQ(ce_sensor_get(&RT.S.reg, CE_ST_Tps1).ok, 0);
    for (i = 0; i < 12 && !ok; i++)
        ok = sent_frame(3656, 283) == 1;
    EQ(ok, 1);
    EQ(sent_frame(2036, 283) == 1, 1);          /* halfway from 3656 (closed) to 416 (open) */
    run(1);
    r = ce_sensor_get(&RT.S.reg, CE_ST_Tps1Unfiltered);
    EQ(r.ok, 1);
    NEAR((long)(r.v * 100.0f), 5000, 1);
    EQ(ce_sensor_redundant(&RT.S.reg, CE_ST_Tps1), 1);
    /* (2036 + 283) / 2 is far over the pressure sensor's range of 200 .. 283 but under its 1000 bar */
    r = ce_sensor_get(&RT.S.reg, CE_ST_FuelPressureHigh);
    EQ(r.ok, 1);
    NEAR((long)r.v, (long)(100.0f + (1159.5f - 200.0f) / 83.0f * 900.0f), 1);
    och();
    EQ(s16(868), 2036);
    EQ(s16(870), 283);
    EQ((ce_xd_state(&X) & CE_XD_ST_SENT) != 0, 1);
    run(202);
    EQ(ce_sensor_get(&RT.S.reg, CE_ST_Tps1Unfiltered).ok, 0);
    /* a channel the build does not decode */
    EQ(ce_xd_sent(&X, CE_XD_SENT_N, 1000u, 0, 0u), 0);

    /* no SENT throttle: the analog inputs are the throttle again */
    C.sentEtbType = CE_SENT_ETB_NONE;
    ce_p2_sens_configure(&E, ms * 1000u, 0);
    (void)sent_frame(416, 283);
    EQ(ce_sensor_has(&RT.S.reg, CE_ST_Tps1Primary), C.tps1_1AdcChannel != 0);
}

static void t_misc(void)
{
    static const p_u8 st2[5] = {0x00, 0x60, 0x86, 0x00, 0xF1};
    static p_u16 adc[CE_NAN];

    /* the key input: active high with a pull-down here, then inverted; the engine takes it up */
    fresh();
    C.ignitionKeyDigitalPin = 8;
    C.ignitionKeyDigitalPinMode = 2;
    ms = 100000;
    start();
    EQ(X.ign, 0);
    ce_engine_slow(&E, ms, ms * 1000u, adc);
    EQ(E.key_on, 0);
    EQ(E.main_on, 1);                           /* held main_off_delay after the key went off */
    ms += C.main_off_delay;
    ce_engine_slow(&E, ms, ms * 1000u, adc);
    EQ(E.main_on, 0);
    M.level[8] = 1;
    run(1);
    EQ(X.ign, 1);
    ce_engine_slow(&E, ms + 1u, (ms + 1u) * 1000u, adc);
    EQ(E.key_on, 1);
    EQ(E.main_on, 1);
    C.ignitionKeyDigitalPinMode = 6;
    ce_xd_start(&X, &E, &io);
    EQ(X.ign, 0);
    M.level[8] = 0;
    run(1);
    EQ(X.ign, 1);

    /* the DAC: 12 bits of adcVcc, read live; output 2 is not configured */
    C.dacOutputPins1 = 7;
    ce_xd_start(&X, &E, &io);
    EQ(M.dac_started[0], 1);
    EQ(M.dac_started[1], 1);                    /* initDac starts both with either output */
    ce_xd_dac(&X, 0, 1.5f);
    EQ(M.dac[0], 2047);
    ce_xd_dac(&X, 1, 1.5f);
    EQ(M.dac[1], 0);
    C.adcVcc = 6.0f;
    ce_xd_dac(&X, 0, 1.5f);
    EQ(M.dac[0], 1023);

    /* the K-line: the body computer's request, the coolant gauge in the answer */
    CE_SETB(&C, enableKline, 1);
    ce_xd_start(&X, &E, &io);
    EQ(X.kline.cfg.baud, 10400);
    E.clt10 = 550;
    E.status &= ~(p_u32)CE_ST_CLT_FAIL;
    memcpy(M.kin, st2, 5);
    M.nkin = 5;
    run(1);
    EQ(X.kline.ac_request, 1);
    EQ(M.nkout, 7);
    EQ(M.kout[3], 55 + 50);
    E.status |= CE_ST_CLT_FAIL;
    C.hondaKcltGaugeAdder = 20;
    M.nkin = 0;
    run(1);
    M.nkin = 5;
    run(1);
    M.nkin = 5;
    run(1);
    och();
    CHECK(s16(782) >= 10);
    EQ((ce_xd_state(&X) & (CE_XD_ST_KLINE | CE_XD_ST_KAC)) == (CE_XD_ST_KLINE | CE_XD_ST_KAC), 1);

    /* the idle solenoid output is off with a stepper valve */
    fresh();
    start();
    ce_aux_slow(&E, 1u);
    CHECK(E.idle_pos10 > 0);
    EQ(E.aux_duty[CE_AUX_IACV], E.idle_pos10);
    CE_SETB(&C, useStepperIdle, 1);
    ce_aux_slow(&E, 1u);
    EQ(E.aux_duty[CE_AUX_IACV], 0);
    CHECK(E.idle_pos10 > 0);
}

void test_extdev(void)
{
    EQ(CE_XD_PIN(0u), CE_PIN_UNASSIGNED);
    EQ(CE_XD_PIN(1u), CE_PIN_ONCHIP_FIRST);
    EQ(CE_XD_TUNE_PIN(CE_XD_PIN(32u)), 32);
    EQ(CE_XD_TUNE_PIN(CE_PIN_UNASSIGNED), 0);
    t_nothing();
    t_sensors();
    t_stepper();
    t_sent();
    t_misc();
    t_mix(O, sizeof(O));
}
