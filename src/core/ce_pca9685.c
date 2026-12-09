/* ce_pca9685.c - PCA9685 PWM chip (universal C). See ce_pca9685.h.
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/pca9685.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * Changes: thread/semaphore become ce_pca9685_poll(); the critical sections around the
 * duty/update bookkeeping are not needed here (the platform calls the pin functions and the
 * poll from contexts that do not preempt each other, or wraps them in its own lock);
 * the prescaler stays an integer (as rusEFI's expression is) instead of going through a
 * float and rusEFI's (uint8_t)prescaler - 1, which converts 256.0 (out of range,
 * undefined) before the subtraction: the intended 255 is what is written.
 * update_outputs writes at most CE_PCA9685_PER_POLL channels per call (see there). */
#include "ce_pca9685.h"
#include "ce_math.h"
#include "ce_fmath.h"

static const char *const pin_names[CE_PCA9685_OUTPUTS] = {
    "LED0",  "LED1",  "LED2",  "LED3",  "LED4",  "LED5",  "LED6",  "LED7",
    "LED8",  "LED9",  "LED10", "LED11", "LED12", "LED13", "LED14", "LED15"
};

static int write_reg(ce_pca9685 *p, p_u8 reg, p_u8 value)
{
    p_u8 tx[2];

    tx[0] = reg;
    tx[1] = value;
    return ce_i2c_write(p->i2c, p->cfg.i2c_addr, tx, 2) == CE_I2C_OK ? 0 : -1;
}

static int read_reg(ce_pca9685 *p, p_u8 reg, p_u8 *value)
{
    return ce_i2c_write_read(p->i2c, p->cfg.i2c_addr, &reg, 1, value, 1) == CE_I2C_OK ? 0 : -1;
}

int ce_pca9685_chip_init(ce_pca9685 *p)
{
    p_u8 reg = 0, mode2;

    p->chip.init_cnt++;         /* count attempts */

    /* 0. Ping chip */
    if (read_reg(p, CE_PCA9685_MODE1, &reg) != 0) {
        return -1;
    }
    /* 1. Reset chip: set MODE1 to SLEEP=0 */
    if (write_reg(p, CE_PCA9685_MODE1, CE_PCA9685_MODE1_AI) != 0) {
        return -1;
    }
    /* 2. Set outputs mode */
    mode2 = CE_PCA9685_MODE2_OUTNE_HIZ;
    if (p->cfg.inverted) {
        mode2 = (p_u8)(mode2 | CE_PCA9685_MODE2_INVRT);
    }
    if (!p->cfg.od) {
        mode2 = (p_u8)(mode2 | CE_PCA9685_MODE2_OUTDRV_PP);
    }
    if (write_reg(p, CE_PCA9685_MODE2, mode2) != 0) {
        return -1;
    }
    /* 3. Calculate PWM frequency (else the chip default is used).
     * Suspected rusEFI bug, kept as is: the NXP datasheet blocks PRE_SCALE writes unless
     * SLEEP = 1, but MODE1 was just written with SLEEP = 0 (and the chip is never put to
     * sleep around this write), so pwm_freq probably never takes effect and the chip stays
     * at its default of about 200 Hz. */
    if (p->cfg.pwm_freq) {
        /* rusEFI: INT_CLOCK / DUTY_MAX / pwm_freq is all integer arithmetic (6103 / f),
         * stored in a float, clamped to 1..256 */
        p_u32 prescaler = (p_u32)(CE_PCA9685_INT_CLOCK / CE_PCA9685_DUTY_MAX) /
                          (p_u32)p->cfg.pwm_freq;

        if (prescaler < 1u) {
            prescaler = 1u;
        }
        if (prescaler > 256u) {
            prescaler = 256u;
        }
        if (write_reg(p, CE_PCA9685_PRE_SCALE, (p_u8)(prescaler - 1u)) != 0) {
            return -1;
        }
    }
    p->gpio_need_update = 0xFFFFu;
    return 0;
}

int ce_pca9685_ping(ce_pca9685 *p)
{
    p_u8 reg = 0;

    if (read_reg(p, CE_PCA9685_MODE1, &reg) != 0) {
        return -1;
    }
    /* AI should be 1, sleep should be 0 */
    if ((reg & (CE_PCA9685_MODE1_AI | CE_PCA9685_MODE1_SLEEP)) != CE_PCA9685_MODE1_AI) {
        return -2;      /* chip was reset? */
    }
    return 0;
}

static int update_output(ce_pca9685 *p, unsigned pin, p_u16 duty)
{
    unsigned on, off;
    p_u8 tx[5];

    if (duty == CE_PCA9685_DUTY_OFF) {
        on = 0;                         /* full OFF */
        off = CE_PCA9685_DUTY_MAX;
    } else if (duty == CE_PCA9685_DUTY_ON) {
        on = CE_PCA9685_DUTY_MAX;       /* full ON */
        off = 0;
    } else {
        /* phase shift */
        on = pin * CE_PCA9685_DUTY_MAX / CE_PCA9685_OUTPUTS;
        off = (on + duty) % CE_PCA9685_DUTY_MAX;
    }
    tx[0] = (p_u8)(CE_PCA9685_LED0_ON_L + 4u * pin);
    tx[1] = (p_u8)(on & 0xFFu);
    tx[2] = (p_u8)((on >> 8) & 0x1Fu);      /* [4] = LED full on */
    tx[3] = (p_u8)(off & 0xFFu);
    tx[4] = (p_u8)((off >> 8) & 0x1Fu);     /* [4] = LED full off */
    return ce_i2c_write(p->i2c, p->cfg.i2c_addr, tx, 5) == CE_I2C_OK ? 0 : -1;
}

int ce_pca9685_update_outputs(ce_pca9685 *p)
{
    unsigned pin;
    unsigned done = 0;

    for (pin = 0; pin < CE_PCA9685_OUTPUTS; pin++) {
        if (p->gpio_need_update & (1u << pin)) {
            /* deviation: rusEFI pushes all changed outputs in one go (16 frames, about 3 ms
             * of bit-banged I2C); here at most CE_PCA9685_PER_POLL channels per call, and the
             * rest on the next poll (return 1), so the 1 kHz loop is never stalled */
            p_u16 duty;

            if (done >= CE_PCA9685_PER_POLL) {
                return 1;
            }
            done++;
            duty = p->duties[pin];

            if (update_output(p, pin, duty) == 0) {
                if (duty == p->duties[pin]) {
                    p->gpio_need_update = (p_u16)(p->gpio_need_update & ~(1u << pin));
                }
            } else {
                return -1;
            }
        }
    }
    /* values at chip are up to date... */
    if (p->gpio_need_update == 0) {
        return 0;
    }
    /* some values were updated while we were writing over i2c: need another refresh */
    return 1;
}

static int pc_set_pad_mode(void *ctx, unsigned pin, int mode)
{
    ce_pca9685 *p = (ce_pca9685 *)ctx;

    if (pin >= CE_PCA9685_OUTPUTS) {
        return -1;
    }
    switch (mode) {
    case CE_PAD_OUTPUT_PUSHPULL:
        return p->cfg.od ? -1 : 0;
    case CE_PAD_OUTPUT_OPENDRAIN:
        return p->cfg.od ? 0 : -1;
    default:
        return -1;      /* inputs */
    }
}

static void set_duty(ce_pca9685 *p, unsigned pin, p_u16 duty)
{
    if (p->duties[pin] != duty) {
        p->duties[pin] = duty;
        p->gpio_need_update = (p_u16)(p->gpio_need_update | (1u << pin));
    }
}

static int pc_write_pad(void *ctx, unsigned pin, int value)
{
    if (pin >= CE_PCA9685_OUTPUTS) {
        return -1;
    }
    set_duty((ce_pca9685 *)ctx, pin,
             (p_u16)(value ? CE_PCA9685_DUTY_ON : CE_PCA9685_DUTY_OFF));
    return 0;
}

static int pc_set_pad_pwm(void *ctx, unsigned pin, float frequency, float duty)
{
    p_s32 d;

    (void)frequency;
    if (pin >= CE_PCA9685_OUTPUTS) {
        return -1;
    }
    /* clampI(OFF, (int)(duty * MAX), ON) */
    d = ce_f2i(duty * (float)CE_PCA9685_DUTY_MAX);
    if (d < CE_PCA9685_DUTY_OFF) {
        d = CE_PCA9685_DUTY_OFF;
    }
    if (d > CE_PCA9685_DUTY_ON) {
        d = CE_PCA9685_DUTY_ON;
    }
    set_duty((ce_pca9685 *)ctx, pin, (p_u16)d);
    return 0;
}

static int pc_get_diag(void *ctx, unsigned pin)
{
    ce_pca9685 *p = (ce_pca9685 *)ctx;

    (void)pin;
    return p->chip.need_init ? CE_DIAG_DRIVER_OFF : CE_DIAG_OK;
}

static int pc_init(void *ctx)
{
    ce_pca9685 *p = (ce_pca9685 *)ctx;

    /* rusEFI: getI2cBus(cfg->i2c_bus); the bus should be ready now */
    if (p->i2c == 0) {
        return -2;
    }
    p->chip.need_init = 1;      /* force init from the driver */
    p->timer_set = 0;
    p->more = 0;        /* drop a chunked update in progress: the next poll re-inits */
    return 0;
}

void ce_pca9685_set_bus(ce_pca9685 *p, ce_i2c_bus *bus)
{
    p->i2c = bus;
}

int ce_pca9685_add(ce_pca9685 *p, ce_gpio_hub *hub, p_u16 base, const ce_pca9685_cfg *cfg)
{
    int ret, i;

    if (!cfg || cfg->i2c_bus == CE_I2C_NONE || cfg->i2c_addr == 0x00) {
        return -1;
    }
    if (p->has_cfg) {
        return -13;     /* already initted */
    }
    p->cfg = *cfg;
    p->has_cfg = 1;
    p->chip.ctx = p;
    p->chip.init = pc_init;
    p->chip.set_pad_mode = pc_set_pad_mode;
    p->chip.write_pad = pc_write_pad;
    p->chip.read_pad = 0;
    p->chip.set_pad_pwm = pc_set_pad_pwm;
    p->chip.get_diag = pc_get_diag;
    p->chip.deinit = 0;
    p->chip.debug = 0;
    p->chip.need_init = 0;
    p->chip.init_cnt = 0;
    p->chip.alive_cnt = 0;
    p->errors = 0;
    p->more = 0;
    p->t_next = 0;
    p->timer_set = 0;
    p->chip.status_code = 0;
    p->gpio_need_update = 0;
    for (i = 0; i < CE_PCA9685_OUTPUTS; i++) {
        p->duties[i] = 0;
    }
    ret = ce_gpio_register(hub, base, "pca9685", &p->chip, CE_PCA9685_OUTPUTS);
    if (ret < 0) {
        return ret;
    }
    /* set default pin names, board init code can rewrite */
    (void)ce_gpio_set_pin_names(hub, (p_u16)ret, pin_names);
    return ret;
}

void ce_pca9685_poll(ce_pca9685 *p, p_u32 now_ms)
{
    int ret;

    if (!p->has_cfg || !p->i2c) {
        return;
    }
    if (!p->timer_set) {
        p->t_next = now_ms;         /* first pass at once */
        p->timer_set = 1;
    }
    if (ce_time_before(now_ms, p->t_next)) {
        return;
    }
    p->t_next = now_ms + CE_PCA9685_POLL_MS;

    if (p->more) {
        /* continuing a multi-pass output update: no init/ping, and come back on the next
         * tick (this also resolves rusEFI's TODO to handle update_outputs() == 1) */
        ret = ce_pca9685_update_outputs(p);
        if (ret == 1) {
            p->t_next = now_ms;
            return;
        }
        p->more = 0;
        if (ret < 0) {
            p->chip.need_init = 1;
            p->errors++;
        } else {
            p->chip.alive_cnt++;
        }
        return;
    }
    if (p->chip.need_init) {
        ret = ce_pca9685_chip_init(p);
    } else {
        ret = ce_pca9685_ping(p);       /* check if the chip is still here */
    }
    /* skip the output update if the chip failed to init/ping */
    if (ret == 0) {
        /* rusEFI has a TODO here to handle ret = 1; done: continue on the next tick */
        ret = ce_pca9685_update_outputs(p);
        if (ret == 1) {
            p->chip.need_init = 0;
            p->more = 1;
            p->t_next = now_ms;
            return;
        }
    }
    p->chip.need_init = !(ret >= 0);
    if (ret < 0) {
        p->errors++;
    } else {
        p->chip.alive_cnt++;
    }
}

void ce_pca9685_cfg_defaults(ce_pca9685_cfg *c)
{
    c->inverted = 0;
    c->od = 0;
    c->i2c_bus = 0;
    c->i2c_addr = 0;
    c->pwm_freq = 0;
}
