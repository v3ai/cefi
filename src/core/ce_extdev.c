/* ce_extdev.c - the external devices the tune configures (universal C). See ce_extdev.h.
 * The wiring follows rusEFI's init functions at 4185dc5 ((C) rusEFI contributors, GPL v3): firmware/hw_layer/smart_gpio.cpp,
 * drivers/i2c/i2c.cpp, sensors/accelerometer.cpp, sensors/max3185x.cpp, sensors/lps25.cpp, drivers/sent/sent.cpp, kline.cpp,
 * drivers/dac.cpp, controllers/actuators/idle_hardware.cpp and dc_motors.cpp, controllers/ignition_controller.cpp,
 * init/sensor/init_egt.cpp and init_baro.cpp. */
#include "ce_extdev.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"
#include "ce_math.h"
#include "ce_sensp.h"
#include <string.h>

/* ---- the platform's pins under the repository's numbers ---- */

static void pin_mode(void *ctx, p_u16 pin, int mode)
{
    ce_extdev *x = (ce_extdev *)ctx;

    if (x->io->pin_mode)
        x->io->pin_mode(x->io->ctx, CE_XD_TUNE_PIN(pin), mode);
}

static void pin_write(void *ctx, p_u16 pin, int level)
{
    ce_extdev *x = (ce_extdev *)ctx;

    if (x->io->pin_write)
        x->io->pin_write(x->io->ctx, CE_XD_TUNE_PIN(pin), level);
}

static int pin_read(void *ctx, p_u16 pin)
{
    ce_extdev *x = (ce_extdev *)ctx;

    return x->io->pin_read ? x->io->pin_read(x->io->ctx, CE_XD_TUNE_PIN(pin)) : 0;
}

static ce_i2c_bus *i2c_hw(void *ctx, p_u16 scl, p_u16 sda, int speed)
{
    ce_extdev *x = (ce_extdev *)ctx;
    ce_i2c_bus *b = x->io->i2c(x->io->ctx, CE_XD_TUNE_PIN(scl), CE_XD_TUNE_PIN(sda), speed);

    if (b) {
        /* the bus is found again by its pins (getI2cBus(scl, sda)) */
        b->scl = scl;
        b->sda = sda;
    }
    return b;
}

static int i2c_bb(void *ctx, int index, p_u16 scl, p_u16 sda, ce_i2c_bb_hw *out)
{
    ce_extdev *x = (ce_extdev *)ctx;

    return x->io->i2c_bb(x->io->ctx, index, CE_XD_TUNE_PIN(scl), CE_XD_TUNE_PIN(sda), out);
}

/* the chip on a chip select pin, the pin claimed for it; NULL: not configured, or not there */
static const ce_spi_ops *spi_chip(ce_extdev *x, unsigned what, unsigned dev, p_u16 cs, unsigned mode, const char *name)
{
    const ce_spi_ops *s;

    if (cs == 0u || dev == 0u || x->io->spi == 0)
        return 0;
    s = x->io->spi(x->io->ctx, what, dev, cs, mode);
    if (s)
        (void)ce_pin_mark_used(&x->repo, CE_XD_PIN(cs), name);      /* a pin in use already is reported in repo.err */
    return s;
}

/* ---- the sensor registry ---- */

void ce_xd_stop(ce_extdev *x)
{
    int i;

    if (x->reg == 0)
        return;
    for (i = 0; i < CE_EGT_CHANNELS; i++)
        ce_sens_unregister(x->reg, &x->egt_s[i]);
    ce_sens_unregister(x->reg, &x->baro_s);
    x->reg = 0;
}

/* follow the sensor layer: its registry is there while it runs (sens_en) */
static void attach(ce_extdev *x)
{
    ce_sreg *reg = (x->e->sr != 0 && x->e->sr->run) ? &x->e->sr->S.reg : 0;
    int i;

    if (reg == x->reg)
        return;
    ce_xd_stop(x);
    x->reg = reg;
    if (reg == 0)
        return;
    /* "If there's already another sensor configured, don't configure this one." */
    for (i = 0; i < CE_EGT_CHANNELS; i++)
        if (x->egt.bus[i] && !ce_sensor_has(reg, CE_ST_EGT1 + i))
            (void)ce_sens_register(reg, &x->egt_s[i]);
    if (x->lps.has_init && !ce_sensor_has(reg, CE_ST_BarometricPressure))
        (void)ce_sens_register(reg, &x->baro_s);
}

/* ---- start ---- */

static void start_i2c(ce_extdev *x, const ce_cfg *c)
{
    ce_i2c_cfg *b = &x->i2c.cfg[CE_I2C_BUS_1];

    ce_i2c_mgr_init(&x->i2c, &x->repo);
    x->i2c.ctx = x;
    x->i2c.hw_start = x->io->i2c ? i2c_hw : 0;
    x->i2c.bb_hw = x->io->i2c_bb ? i2c_bb : 0;
    b[0].enabled = CE_B(c, i2c1_enabled);
    b[1].enabled = CE_B(c, i2c2_enabled);
    b[2].enabled = CE_B(c, i2c3_enabled);
    b[3].enabled = CE_B(c, i2c4_enabled);
    b[0].scl = CE_XD_PIN(c->i2c1_sclPin);
    b[0].sda = CE_XD_PIN(c->i2c1_sdaPin);
    b[0].speed = (int)c->i2c1_speed;
    b[1].scl = CE_XD_PIN(c->i2c2_sclPin);
    b[1].sda = CE_XD_PIN(c->i2c2_sdaPin);
    b[1].speed = (int)c->i2c2_speed;
    b[2].scl = CE_XD_PIN(c->i2c3_sclPin);
    b[2].sda = CE_XD_PIN(c->i2c3_sdaPin);
    b[2].speed = (int)c->i2c3_speed;
    b[3].scl = CE_XD_PIN(c->i2c4_sclPin);
    b[3].sda = CE_XD_PIN(c->i2c4_sdaPin);
    b[3].speed = (int)c->i2c4_speed;
    ce_i2c_init_modules(&x->i2c);
}

/* initSmartGpio */
static void start_chips(ce_extdev *x, const ce_cfg *c)
{
    const ce_spi_ops *s;
    ce_pca9685_cfg p;
    ce_i2c_bus *bus;

    s = spi_chip(x, CE_XD_SPI_MC33972, c->mc33972spiDevice, c->mc33972_cs, c->mc33972_csPinMode, "mc33972 CS");
    if (s)
        (void)ce_mc33972_add(&x->mc33972, &x->hub, CE_PIN_MC33972_PIN_1, s);
    /* rusEFI's DRV8860 pins exist only on its Cypress boards, with the numbers the STM32 map gives the MC33972: with both
       chips the DRV8860 takes the TLE6240's range (ce_chips has that chip, not this hub) */
    s = spi_chip(x, CE_XD_SPI_DRV8860, c->drv8860spiDevice, c->drv8860_cs, c->drv8860_csPinMode, "drv8860 CS");
    if (s)
        (void)ce_drv8860_add(&x->drv8860, &x->hub,
                             x->mc33972.added ? CE_PIN_TLE6240_PIN_1 : CE_PIN_MC33972_PIN_1, s);
    /* initPca9685Gpios */
    ce_pca9685_cfg_defaults(&p);
    p.inverted = CE_B(c, pca96851_inverted);
    p.od = CE_B(c, pca96851_od);
    p.i2c_bus = (int)c->pca96851_i2c_bus;
    p.i2c_addr = c->pca96851_i2c_addr;
    p.pwm_freq = c->pca96851_pwm_freq;
    bus = ce_i2c_get_bus(&x->i2c, p.i2c_bus);
    if (bus && ce_pca9685_add(&x->pca9685, &x->hub, CE_PIN_EXTIOCHIP_0_IO_1, &p) > 0)
        ce_pca9685_set_bus(&x->pca9685, bus);
    (void)ce_gpio_init_all(&x->hub);
}

static void start_accm(ce_extdev *x, const ce_cfg *c)
{
    const ce_spi_ops *s = spi_chip(x, CE_XD_SPI_ACCM, c->accelerometerSpiDevice, c->accelerometerCsPin,
                                   c->accelerometerCsPinMode, "accelerometer CS");
    ce_accm_cfg a;

    x->accm.type = CE_ACCM_NONE;
    if (s) {
        ce_accm_defaults(&a);
        (void)ce_accm_init(&x->accm, s, &a);
    }
}

/* initEgt: the MAX3185x unless the CAN gauges are configured */
static void start_egt(ce_extdev *x, const ce_cfg *c)
{
    const ce_spi_ops *bus[CE_EGT_CHANNELS];
    p_u16 cs[CE_EGT_CHANNELS];
    int i;

    cs[0] = c->max31855_cs1;
    cs[1] = c->max31855_cs2;
    cs[2] = c->max31855_cs3;
    cs[3] = c->max31855_cs4;
    cs[4] = c->max31855_cs5;
    cs[5] = c->max31855_cs6;
    cs[6] = c->max31855_cs7;
    cs[7] = c->max31855_cs8;
    for (i = 0; i < CE_EGT_CHANNELS; i++) {
        bus[i] = 0;
        x->egt_state[i] = CE_EGT_NOT_ENABLED;
        if (CE_B(c, enableAemXSeriesEgt))
            continue;
        bus[i] = spi_chip(x, CE_XD_SPI_EGT(i), c->max31855spiDevice, cs[i], CE_OM_DEFAULT, "EGT CS");
        ce_sens_init_stored(&x->egt_s[i], CE_ST_EGT1 + i, 3u * CE_EGT_MAX6675_REFRESH_MS * 1000u);
    }
    ce_egt_init(&x->egt, bus);
}

/* initBaro: the LPS2x unless an analog baro sensor is configured */
static void start_baro(ce_extdev *x, const ce_cfg *c)
{
    ce_i2c_bus *bus;

    if (c->lps25BaroSensorScl == 0u || c->lps25BaroSensorSda == 0u)
        return;
    if (CE_B(c, sens_en) && c->baroSensor_hwChannel != 0u)
        return;
    ce_sens_init_stored(&x->baro_s, CE_ST_BarometricPressure, 1000000u);
    bus = ce_i2c_get_bus_pins(&x->i2c, CE_XD_PIN(c->lps25BaroSensorScl), CE_XD_PIN(c->lps25BaroSensorSda));
    if (bus)
        (void)ce_lps_init(&x->lps, bus);
}

static void start_dac(ce_extdev *x, const ce_cfg *c)
{
    ce_dac_cfg d;
    ce_dac_hw hw;

    ce_dac_reset(&x->dac);
    d.pin_used[0] = (p_u8)(x->io->dac_put && c->dacOutputPins1 != 0u);
    d.pin_used[1] = (p_u8)(x->io->dac_put && c->dacOutputPins2 != 0u);
    d.vcc = c->adcVcc;
    hw.ctx = x->io->ctx;
    hw.start = x->io->dac_start;
    hw.put = x->io->dac_put;
    ce_dac_init(&x->dac, &d, &hw);
}

/* the settings the K-line thread reads live */
static void kline_live(const ce_cfg *c, ce_kline_cfg *k)
{
    k->period_us = (p_u32)(c->kLinePeriodUs > 0 ? c->kLinePeriodUs : 0);
    k->do_honda_send = (p_u8)CE_B(c, kLineDoHondaSend);
    k->verbose = (p_u8)CE_B(c, verboseKLine);
    k->clt_gauge_adder = (float)c->hondaKcltGaugeAdder;
}

/* ---- the idle stepper (idle_hardware.cpp initIdleHardware, dc_motors.cpp initDcMotor) ---- */

static int wind_set(void *ctx, float duty)
{
    struct ce_xd_wind *w = (struct ce_xd_wind *)ctx;
    ce_extdev *x = w->x;
    int fault;

    ce_dcm_set_batt(&x->winding[w->i], (float)x->e->vbat * 0.001f, x->e->vbat > 0);
    fault = ce_dcm_set(&x->winding[w->i], duty);
    x->io->winding(x->io->ctx, w->i, &x->winding[w->i]);
    return fault;
}

static float wind_get(void *ctx)
{
    struct ce_xd_wind *w = (struct ce_xd_wind *)ctx;

    return ce_dcm_get(&w->x->winding[w->i]);
}

static void wind_disable(void *ctx, const char *msg)
{
    struct ce_xd_wind *w = (struct ce_xd_wind *)ctx;

    ce_dcm_disable(&w->x->winding[w->i], msg);
    w->x->io->winding(w->x->io->ctx, w->i, &w->x->winding[w->i]);
}

static void wind_enable(void *ctx)
{
    struct ce_xd_wind *w = (struct ce_xd_wind *)ctx;

    ce_dcm_enable(&w->x->winding[w->i]);
    w->x->io->winding(w->x->io->ctx, w->i, &w->x->winding[w->i]);
}

/* the settings that are read live */
static void step_live(ce_extdev *x, const ce_cfg *c)
{
    x->step.cfg.force_parking_every_restart = CE_B(c, stepperForceParkingEveryRestart);
    x->step.cfg.parking_extra_steps_pct = (int)c->stepperParkingExtraSteps;
    if (x->step_kind >= 2u) {
        x->sh.hb.cfg.min_duty_pct = (int)c->stepperMinDutyCycle;
        x->sh.hb.cfg.max_duty_pct = (int)c->stepperMaxDutyCycle;
    }
}

static void start_stepper(ce_extdev *x, const ce_cfg *c)
{
    ce_stepper_cfg sc;
    ce_stepper_store st;
    ce_stepper_hw *hw;
    unsigned i;

    if (!CE_B(c, useStepperIdle))
        return;
    if (CE_B(c, useRawOutputToDriveIdleStepper) || CE_B(c, useHbridgesToDriveIdleStepper)) {
        int raw = CE_B(c, useRawOutputToDriveIdleStepper);      /* it wins over the H-bridges, as in rusEFI */
        ce_dualhb_cfg hc;

        if (x->io->winding == 0)
            return;
        for (i = 0; i < 2u; i++) {
            x->wind[i].x = x;
            x->wind[i].i = i;
            x->motor[i].ctx = &x->wind[i];
            x->motor[i].set = wind_set;
            x->motor[i].get = wind_get;
            x->motor[i].disable = wind_disable;
            x->motor[i].enable = wind_enable;
            ce_dcm_init(&x->winding[i]);
            if (ce_dcm_start(&x->winding[i], raw || CE_B(c, stepper_dc_use_two_wires), CE_B(c, stepperDcInvertedPins),
                             (p_u32)(c->etbFreq > 0 ? c->etbFreq : 0)) != 0)
                return;
        }
        hc.num_micro_steps = (int)c->stepperNumMicroSteps;
        hc.min_duty_pct = (int)c->stepperMinDutyCycle;
        hc.max_duty_pct = (int)c->stepperMaxDutyCycle;
        if (ce_dualhb_init(&x->sh.hb, &x->motor[0], &x->motor[1], c->idleStepperReactionTime, &hc) != 0)
            return;
        hw = &x->sh.hb.hw;
        x->step_kind = (p_u8)(raw ? 3 : 2);
    } else {
        /* like DRV8825 */
        if (x->io->pin_write == 0 ||
            ce_stepdir_init(&x->sh.sd, &x->repo, CE_XD_PIN(c->idle_stepperStepPin), CE_XD_PIN(c->idle_stepperDirectionPin),
                            (int)c->stepperDirectionPinMode, c->idleStepperReactionTime, CE_XD_PIN(c->stepperEnablePin),
                            (int)c->stepperEnablePinMode) != 0)
            return;
        hw = &x->sh.sd.hw;
        x->step_kind = 1u;
    }
    ce_stepper_cfg_defaults(&sc);
    st.ctx = x->io->ctx;
    st.load = x->io->step_load;
    st.save = x->io->step_save;
    ce_stepper_init(&x->step, hw, (int)c->idleStepperTotalSteps, &sc, &st);
    step_live(x, c);
}

static void poll_ign(ce_extdev *x, const ce_cfg *c)
{
    ce_ign_in in;

    ce_ign_in_defaults(&in);
    if (x->ign_pin)
        in.digital_pin = CE_XD_PIN(c->ignitionKeyDigitalPin);
    in.digital_mode = (int)c->ignitionKeyDigitalPinMode;
    in.has_key_sensor = c->ign_sense != 0u;         /* the key is on the VIGN input */
    in.key_volts = (float)x->e->vign * 0.001f;
    in.batt_volts = (float)x->e->vbat * 0.001f;
    x->ign = (p_u8)(ce_ign_voltage(&x->repo, &in) ? 1 : 0);
}

void ce_xd_start(ce_extdev *x, ce_engine *e, const ce_xd_io *io)
{
    const ce_cfg *c = e->cfg;
    ce_pin_hw hw;
    ce_kline_cfg k;
    unsigned i;

    if (x->e)
        ce_xd_stop(x);
    memset(x, 0, sizeof(*x));
    x->e = e;
    x->io = io;
    ce_gpio_hub_init(&x->hub);
    hw.ctx = x;
    hw.set_mode = pin_mode;
    hw.write = pin_write;
    hw.read = pin_read;
    ce_pinrepo_init(&x->repo, &x->hub, &hw);

    start_i2c(x, c);
    start_chips(x, c);
    start_baro(x, c);
    start_egt(x, c);
    start_accm(x, c);
    start_dac(x, c);
    for (i = 0; i < CE_XD_SENT_N; i++)
        ce_sent_init(&x->sent[i]);
    k.enabled = (p_u8)CE_B(c, enableKline);
    k.baud = c->kLineBaudRate;                  /* under 100: the default (ce_kline_init); kline.cfg.baud is the UART's rate */
    kline_live(c, &k);
    ce_kline_init(&x->kline, &k);
    start_stepper(x, c);
    if (c->ignitionKeyDigitalPin != 0u && io->pin_read) {
        ce_pin_set_pad_mode(&x->repo, "ign key", CE_XD_PIN(c->ignitionKeyDigitalPin),
                            ce_input_pad_mode((int)c->ignitionKeyDigitalPinMode));
        x->ign_pin = 1u;
    }
    poll_ign(x, c);             /* the engine reads the key before the first poll */
    attach(x);
}

/* ---- the loop ---- */

static void poll_stepper(ce_extdev *x, const ce_cfg *c, p_u32 now_us)
{
    const ce_engine *e = x->e;
    ce_stepper_env env;

    if (x->step_kind == 0u)
        return;
    step_live(x, c);
    /* applyIACposition: setTargetPosition(duty * idleStepperTotalSteps) */
    ce_stepper_set_target(&x->step, (float)e->idle_pos10 * 0.001f * (float)c->idleStepperTotalSteps);
    env.ign_voltage = x->ign;
    env.engine_running = e->rpm != 0u && !e->was_cranking;
    env.tps = (x->reg && ce_sensor_has(x->reg, CE_ST_DriverThrottleIntent))
              ? ce_sensor_or_zero(x->reg, CE_ST_DriverThrottleIntent) : (float)e->tps10 * 0.1f;
    (void)ce_stepper_iterate(&x->step, &env, now_us);
}

void ce_xd_poll(ce_extdev *x, p_u32 now_ms, p_u32 now_us)
{
    const ce_cfg *c = x->e->cfg;
    int i;

    if (!x->timed) {
        x->timed = 1u;
        x->t_accm = x->t_egt = x->t_lps = now_ms;
    }
    attach(x);
    poll_ign(x, c);
    if (x->mc33972.added)
        ce_mc33972_poll(&x->mc33972, now_ms);
    if (x->drv8860.added)
        ce_drv8860_poll(&x->drv8860, now_ms);
    ce_pca9685_poll(&x->pca9685, now_ms);
    if (x->accm.type != CE_ACCM_NONE && !ce_time_before(now_ms, x->t_accm)) {
        x->t_accm = now_ms + CE_XD_ACCM_MS;
        (void)ce_accm_poll(&x->accm, CE_B(c, useSpiImu));
    }
    if (!ce_time_before(now_ms, x->t_egt)) {
        for (i = 0; i < CE_EGT_CHANNELS; i++) {
            float v = 0.0f;

            if (x->egt.bus[i] == 0)
                continue;
            x->egt_state[i] = (p_u8)ce_egt_read(&x->egt, i, &v, 0);
            if (x->egt_state[i] == CE_EGT_OK)
                ce_sens_set_valid(&x->egt_s[i], v, now_us);
        }
        x->t_egt = now_ms + ce_egt_refresh_ms(&x->egt);
    }
    if (x->lps.has_init && !ce_time_before(now_ms, x->t_lps)) {
        float kpa;

        x->t_lps = now_ms + CE_XD_LPS_MS;
        if (ce_lps_read(&x->lps, &kpa) == 0)
            ce_sens_set_valid(&x->baro_s, kpa, now_us);
    }
    if (x->kline.cfg.enabled && x->io->kline_rx) {
        kline_live(c, &x->kline.cfg);
        (void)ce_kline_poll(&x->kline, x->io->kline_rx, x->io->ctx, x->io->kline_tx, x->io->ctx,
                            (float)x->e->clt10 * 0.1f, (x->e->status & CE_ST_CLT_FAIL) == 0u);
    }
    poll_stepper(x, c, now_us);
}

int ce_xd_sent(ce_extdev *x, unsigned n, p_u32 clocks, p_u8 flags, p_u32 now_us)
{
    const ce_cfg *c = x->e->cfg;
    ce_sent_cfg s;
    ce_sent_out o;
    int r;

    if (n >= CE_XD_SENT_N)
        return 0;
    r = ce_sent_decode(&x->sent[n], clocks, flags);
    if (r <= 0)
        return r;
    s.etb_type = c->sentEtbType;
    s.etb_input = c->EtbSentInput;
    s.custom_tps_min = c->customSentTpsMin;
    s.custom_tps_max = c->customSentTpsMax;
    s.fp_type = c->FuelHighPressureSentType;
    s.fp_input = c->FuelHighPressureSentInput;
    ce_sent_on_frame(&s, &x->sent[n], n, &o);
    if (n == 0u)
        x->sent_out = o;
    if (x->reg) {
        if (o.tps_valid)
            ce_sensors_sent_tps(&x->e->sr->S, o.tps, now_us);
        if (o.fp_valid)
            ce_sensors_sent_fuel(&x->e->sr->S, o.fp_raw, now_us);
    }
    return r;
}

void ce_xd_dac(ce_extdev *x, int output, float volts)
{
    x->dac.cfg.vcc = x->e->cfg->adcVcc;         /* read live */
    ce_dac_set_voltage(&x->dac, output, volts);
}

p_u32 ce_xd_state(const ce_extdev *x)
{
    p_u32 s = 0;
    int i;

    if (x->accm.type != CE_ACCM_NONE)
        s |= CE_XD_ST_ACCM;
    if (x->lps.has_init)
        s |= CE_XD_ST_LPS;
    if (x->mc33972.added && x->mc33972.state == CE_MC33972_READY)
        s |= CE_XD_ST_MC33972;
    if (x->drv8860.added && x->drv8860.state == CE_DRV8860_READY)
        s |= CE_XD_ST_DRV8860;
    if (x->pca9685.has_cfg && x->pca9685.chip.init_cnt > 0 && !x->pca9685.chip.need_init)
        s |= CE_XD_ST_PCA9685;
    if (x->step_kind != 0u)
        s |= CE_XD_ST_STEP_UP | (x->step.initial_set ? CE_XD_ST_STEP_POS : 0u);
    if (x->kline.cfg.enabled && x->io->kline_rx)
        s |= CE_XD_ST_KLINE;
    if (x->kline.ac_request)
        s |= CE_XD_ST_KAC;
    if (x->sent[0].has_valid)
        s |= CE_XD_ST_SENT;
    if (x->ign)
        s |= CE_XD_ST_IGN;
    if (x->dac.configured[0] || x->dac.configured[1])
        s |= CE_XD_ST_DAC;
    for (i = 0; i < CE_I2C_BUS_COUNT; i++)
        if (x->i2c.buses[CE_I2C_BUS_1 + i])
            s |= CE_XD_ST_I2C(i);
    return s;
}
