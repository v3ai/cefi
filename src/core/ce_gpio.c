/* ce_gpio.c - the smart GPIO chip framework (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/core.cpp, gpio_ext.h,
 * protected_gpio.cpp and pin_repository.cpp (pinDiag2string) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * Changes: C structs of function pointers instead of the GpioChip class; the chip table,
 * pin map and PWM slots live in a ce_gpio_hub instead of file statics, so the host tests
 * can have several; criticalError() is counted in hub->err (and its hook) instead of
 * throwing; chip overlap check made exact (see ce_gpio_register). */
#include "ce_gpio.h"
#include "ce_fmath.h"

void ce_drv_error(ce_drv_err *e, int code, const char *msg)
{
    e->count++;
    e->last_code = code;
    e->last_msg = msg;
    if (e->hook) {
        e->hook(e->ctx, code, msg);
    }
}

void ce_gpio_hub_init(ce_gpio_hub *h)
{
    int i;

    for (i = 0; i < CE_GPIO_MAX_CHIPS; i++) {
        h->slots[i].base = CE_PIN_UNASSIGNED;
        h->slots[i].size = 0;
        h->slots[i].chip = 0;
        h->slots[i].name = 0;
        h->slots[i].names = 0;
    }
    for (i = 0; i < CE_GPIO_MAX_PWMS; i++) {
        h->pwms[i].hub = h;
        h->pwms[i].slot = -1;
        h->pwms[i].pin = 0;
        h->pwms[i].frequency = 0.0f;
        h->pwms[i].duty = 0.0f;
    }
    h->onchip_first = CE_PIN_ONCHIP_FIRST;
    h->onchip_last = CE_PIN_ONCHIP_LAST;
    h->last = CE_PIN_LAST;
    h->fatal_init = 0;
    h->in_fault = 0;
    h->err.count = 0;
    h->err.last_code = 0;
    h->err.last_msg = 0;
    h->err.hook = 0;
    h->err.ctx = 0;
}

/* gpiochip_find: the slot whose range holds pin, or NULL */
static ce_gpio_slot *find(const ce_gpio_hub *h, p_u16 pin)
{
    int i;

    for (i = 0; i < CE_GPIO_MAX_CHIPS; i++) {
        const ce_gpio_slot *s = &h->slots[i];
        if (s->base != CE_PIN_UNASSIGNED && pin >= s->base &&
            (size_t)pin < (size_t)s->base + s->size) {
            return (ce_gpio_slot *)s;
        }
    }
    return 0;
}

int ce_gpio_pin_offset(const ce_gpio_hub *h, p_u16 pin)
{
    const ce_gpio_slot *s = find(h, pin);
    return s ? (int)(pin - s->base) : -1;
}

const char *ce_gpio_chip_name(const ce_gpio_hub *h, p_u16 pin)
{
    const ce_gpio_slot *s = find(h, pin);
    return s ? s->name : 0;
}

const char *ce_gpio_pin_name(const ce_gpio_hub *h, p_u16 pin)
{
    const ce_gpio_slot *s = find(h, pin);

    if (s && s->names && s->names[pin - s->base]) {
        return s->names[pin - s->base];
    }
    return 0;
}

int ce_gpio_register(ce_gpio_hub *h, p_u16 base, const char *name, ce_gpio_chip *chip,
                     size_t size)
{
    int i;
    ce_gpio_slot *slot = 0;
    size_t end;

    if (!size) {
        return -100;
    }
    /* outside? (rusEFI: base + size - 1 > BRAIN_PIN_LAST || base <= BRAIN_PIN_ONCHIP_LAST) */
    end = (size_t)base + size;                  /* one past the last pin */
    if (end - 1 > (size_t)h->last || base <= h->onchip_last) {
        return -101;
    }
    /* Overlap with a registered chip. rusEFI tests (base > b && base < b + s) and
     * (base + size > b && base + size < b + s), both strict. That misses a new chip that
     * starts below and ends above an old one (it encloses it), and a new chip with the
     * same base as an old one whose size is at least the old one's (neither base nor end
     * falls strictly inside). A new chip ending exactly at b + s, or starting exactly at
     * b + s, is correctly not flagged. Deviation: exact interval test; -102 when the new
     * base falls inside the old chip (including the same base), -103 when only the new end
     * does or it encloses the old one. */
    for (i = 0; i < CE_GPIO_MAX_CHIPS; i++) {
        const ce_gpio_slot *s = &h->slots[i];
        if (s->base != CE_PIN_UNASSIGNED) {
            size_t sb = s->base, se = sb + s->size;
            if ((size_t)base >= sb && (size_t)base < se) {
                return -102;
            }
            if (end > sb && (size_t)base < se) {
                return -103;
            }
        }
    }
    for (i = 0; i < CE_GPIO_MAX_CHIPS; i++) {
        if (h->slots[i].base == CE_PIN_UNASSIGNED) {
            slot = &h->slots[i];
            break;
        }
    }
    if (!slot) {
        return -104;
    }
    slot->name = name;
    slot->chip = chip;
    slot->base = base;
    slot->size = size;
    slot->names = 0;
    return (int)base;
}

int ce_gpio_unregister(ce_gpio_hub *h, p_u16 base)
{
    ce_gpio_slot *s = find(h, base);

    if (!s) {
        return -105;
    }
    if (s->base != base) {
        return -106;
    }
    /* Deviation (rusEFI bug): an external PWM that points at the freed slot would call
     * through a NULL chip, or drive whatever chip is registered there next; free it. */
    {
        int idx = (int)(s - h->slots);
        int i;

        for (i = 0; i < CE_GPIO_MAX_PWMS; i++) {
            if (h->pwms[i].slot == idx) {
                h->pwms[i].slot = -1;
            }
        }
    }
    s->name = 0;
    s->chip = 0;
    s->base = CE_PIN_UNASSIGNED;
    s->size = 0;
    s->names = 0;
    return 0;
}

int ce_gpio_set_pin_names(ce_gpio_hub *h, p_u16 base, const char *const *names)
{
    ce_gpio_slot *s = find(h, base);

    if (!s) {
        return -113;
    }
    s->names = names;
    return 0;
}

int ce_gpio_init_all(ce_gpio_hub *h)
{
    int i, pins_added = 0;

    for (i = 0; i < CE_GPIO_MAX_CHIPS; i++) {
        ce_gpio_slot *s = &h->slots[i];
        int ret;

        if (s->base == CE_PIN_UNASSIGNED) {
            continue;
        }
        ret = s->chip->init ? s->chip->init(s->chip->ctx) : -1;
        if (ret < 0) {
            if (h->fatal_init) {
                /* rusEFI EFI_PROD_CODE: criticalError("Failed to init chip") */
                ce_drv_error(&h->err, CE_ERR_CHIP_INIT, s->name);
            } else {
                /* unit tests: the chip is dropped */
                s->base = CE_PIN_UNASSIGNED;
            }
        } else {
            pins_added += (int)s->size;
        }
    }
    return pins_added;
}

int ce_gpio_total_pins(const ce_gpio_hub *h)
{
    int i, cnt = 0;

    for (i = 0; i < CE_GPIO_MAX_CHIPS; i++) {
        if (h->slots[i].base != CE_PIN_UNASSIGNED) {
            cnt += (int)h->slots[i].size;
        }
    }
    return cnt;
}

int ce_gpio_set_pad_mode(ce_gpio_hub *h, p_u16 pin, int mode)
{
    ce_gpio_slot *s = find(h, pin);

    if (!s) {
        return -107;
    }
    if (!s->chip->set_pad_mode) {
        return -1;
    }
    return s->chip->set_pad_mode(s->chip->ctx, (unsigned)(pin - s->base), mode);
}

int ce_gpio_write_pad(ce_gpio_hub *h, p_u16 pin, int value)
{
    ce_gpio_slot *s;

    if (h->in_fault) {
        return -130;
    }
    s = find(h, pin);
    if (!s) {
        /* "Failed migration? Time to reset settings? gpiochip not found for pin" */
        ce_drv_error(&h->err, CE_ERR_GPIOCHIP_NOT_FOUND, 0);
        return -108;
    }
    if (!s->chip->write_pad) {
        return -1;
    }
    return s->chip->write_pad(s->chip->ctx, (unsigned)(pin - s->base), value);
}

int ce_gpio_read_pad(ce_gpio_hub *h, p_u16 pin)
{
    ce_gpio_slot *s = find(h, pin);

    if (!s) {
        return -109;
    }
    if (!s->chip->read_pad) {
        return -1;
    }
    return s->chip->read_pad(s->chip->ctx, (unsigned)(pin - s->base));
}

int ce_gpio_get_diag(ce_gpio_hub *h, p_u16 pin)
{
    ce_gpio_slot *s = find(h, pin);

    if (!s) {
        return CE_DIAG_UNKNOWN;
    }
    if (!s->chip->get_diag) {
        return CE_DIAG_OK;
    }
    return s->chip->get_diag(s->chip->ctx, (unsigned)(pin - s->base));
}

/* ---- external PWM ------------------------------------------------------------------ */

static ce_gpio_slot *pwm_slot(const ce_gpio_pwm *p)
{
    /* a slot whose chip was unregistered counts as unused (see ce_gpio_unregister) */
    if (p->slot < 0 || !p->hub->slots[p->slot].chip) {
        return 0;
    }
    return &p->hub->slots[p->slot];
}

static int pwm_call(ce_gpio_slot *s, unsigned pin, float f, float d)
{
    if (!s->chip->set_pad_pwm) {
        return -1;
    }
    return s->chip->set_pad_pwm(s->chip->ctx, pin, f, d);
}

ce_gpio_pwm *ce_gpio_try_init_pwm(ce_gpio_hub *h, const char *msg, p_u16 pin,
                                  float frequency, float duty)
{
    ce_gpio_slot *s = find(h, pin);
    int i;
    unsigned off;

    if (!s) {
        return 0;
    }
    off = (unsigned)(pin - s->base);
    for (i = 0; i < CE_GPIO_MAX_PWMS; i++) {
        ce_gpio_pwm *p = &h->pwms[i];
        if (p->slot < 0) {
            if (pwm_call(s, off, frequency, duty) >= 0) {
                p->slot = (int)(s - h->slots);
                p->pin = off;
                p->frequency = frequency;
                p->duty = duty;
                return p;
            }
            /* not an error: the caller falls back to software PWM */
            return 0;
        }
    }
    ce_drv_error(&h->err, CE_ERR_OUT_OF_PWM, msg);
    return 0;
}

void ce_gpio_pwm_set_duty(ce_gpio_pwm *p, float duty)
{
    ce_gpio_slot *s = pwm_slot(p);

    if (!s) {
        ce_drv_error(&p->hub->err, CE_ERR_PWM_NULL, 0);
        return;
    }
    if (pwm_call(s, p->pin, p->frequency, duty) >= 0) {
        p->duty = duty;
    }
}

p_bool ce_gpio_pwm_set_frequency(ce_gpio_pwm *p, float frequency)
{
    ce_gpio_slot *s = pwm_slot(p);

    if (!s || !ce_fisfinite(frequency) || frequency <= 0.0f) {
        return P_FALSE;
    }
    /* setPadPWM programs both values, so the latest accepted duty is kept; a refused
     * frequency does not replace the one setDuty reuses */
    if (pwm_call(s, p->pin, frequency, p->duty) < 0) {
        return P_FALSE;
    }
    p->frequency = frequency;
    return P_TRUE;
}

/* pinDiag2string: always terminated */
int ce_gpio_diag_string(char *buf, size_t size, int diag)
{
    static const struct { int bit; const char *s; } names[] = {
        { CE_DIAG_DRIVER_OFF, "driver_off " }, { CE_DIAG_OPEN, "open_load " },
        { CE_DIAG_SHORT_TO_GND, "short_to_gnd " }, { CE_DIAG_SHORT_TO_BAT, "short_to_bat " },
        { CE_DIAG_OVERLOAD, "overload " }, { CE_DIAG_DRIVER_OVERTEMP, "overtemp" }
    };
    size_t n = 0, i;
    const char *src;

    if (size == 0) {
        return 0;
    }
    if (diag == CE_DIAG_OK) {
        src = "Ok";
    } else if (diag == CE_DIAG_UNKNOWN) {
        src = "INVALID";
    } else {
        src = 0;
    }
    if (src) {
        while (*src && n + 1 < size) {
            buf[n++] = *src++;
        }
    } else {
        for (i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
            if (diag & names[i].bit) {
                src = names[i].s;
                while (*src && n + 1 < size) {
                    buf[n++] = *src++;
                }
            }
        }
    }
    buf[n] = 0;
    return (int)n;
}

/* ---- protected GPIO ---------------------------------------------------------------- */

static int pg_set_pad_mode(void *ctx, unsigned pin, int mode)
{
    ce_protgpio *pg = (ce_protgpio *)ctx;

    if (pin >= CE_PROTGPIO_CHANNELS) {
        return -1;
    }
    if (!pg->cfg) {
        return -1;      /* no config (rusEFI would dereference m_config) */
    }
    pg->active[pin] = (mode == CE_PAD_OUTPUT_PUSHPULL) ? 1 : 0;
    if (pg->active[pin]) {
        /* OutputPin::initPin sets the pin low before it makes it an output, whatever was asked while it was not one */
        pg->value[pin] = 0;
        if (pg->hw.write)
            pg->hw.write(pg->hw.ctx, pin, 0);
    }
    if (pg->hw.set_output_mode) {
        pg->hw.set_output_mode(pg->hw.ctx, pin, pg->cfg[pin].pin, pg->active[pin]);
    }
    return 0;
}

static int pg_write_pad(void *ctx, unsigned pin, int value)
{
    ce_protgpio *pg = (ce_protgpio *)ctx;

    if (pin >= CE_PROTGPIO_CHANNELS || !pg->cfg) {
        return -1;
    }
    /* TODO in rusEFI too: operate state machine to handle overcurrent */
    pg->value[pin] = value ? 1 : 0;
    if (pg->active[pin] && pg->hw.write) {
        pg->hw.write(pg->hw.ctx, pin, pg->value[pin]);
    }
    return 0;
}

static int pg_read_pad(void *ctx, unsigned pin)
{
    ce_protgpio *pg = (ce_protgpio *)ctx;

    if (pin >= CE_PROTGPIO_CHANNELS) {
        return -1;
    }
    return pg->value[pin];
}

static int pg_get_diag(void *ctx, unsigned pin)
{
    (void)ctx;
    if (pin >= CE_PROTGPIO_CHANNELS) {
        return CE_DIAG_UNKNOWN;
    }
    return CE_DIAG_OK;      /* rusEFI TODO: PIN_OVERLOAD if there's a problem */
}

static int pg_init(void *ctx)
{
    (void)ctx;
    return 0;
}

int ce_protgpio_add(ce_protgpio *pg, ce_gpio_hub *h, p_u16 base, const ce_protgpio_cfg *cfgs,
                    const ce_protgpio_hw *hw)
{
    int i, result;

    pg->chip.ctx = pg;
    pg->chip.init = pg_init;
    pg->chip.set_pad_mode = pg_set_pad_mode;
    pg->chip.write_pad = pg_write_pad;
    pg->chip.read_pad = pg_read_pad;
    pg->chip.set_pad_pwm = 0;
    pg->chip.get_diag = pg_get_diag;
    pg->chip.deinit = 0;
    pg->chip.debug = 0;
    pg->chip.need_init = 0;
    pg->chip.init_cnt = 0;
    pg->chip.alive_cnt = 0;
    pg->chip.status_code = 0;
    pg->cfg = cfgs;
    pg->hw = *hw;
    for (i = 0; i < CE_PROTGPIO_CHANNELS; i++) {
        pg->value[i] = 0;
        pg->active[i] = 0;
    }
    pg->did_init = 0;
    result = ce_gpio_register(h, base, "protected", &pg->chip, CE_PROTGPIO_CHANNELS);
    if (result == (int)base) {
        pg->did_init = 1;
    }
    return result;
}

void ce_protgpio_check(ce_protgpio *pg)
{
    int i;

    if (!pg->did_init || !pg->cfg) {
        return;
    }
    for (i = 0; i < CE_PROTGPIO_CHANNELS; i++) {
        float volts = 0.0f;
        int off = 0;

        if (pg->hw.adc_volts && pg->hw.adc_volts(pg->hw.ctx, pg->cfg[i].sense_channel, &volts)) {
            float amps = volts * pg->cfg[i].amps_per_volt;
            /* TODO in rusEFI too: smarter state machine */
            if (amps > pg->cfg[i].max_amps) {
                off = 1;
            }
        } else {
            off = 1;        /* shutdown if failed to measure current */
        }
        if (off) {
            pg->value[i] = 0;
            if (pg->active[i] && pg->hw.write) {
                pg->hw.write(pg->hw.ctx, (unsigned)i, 0);
            }
        }
    }
}
