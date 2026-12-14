/* ce_hbridge.c - H-bridge as GPIO (universal C). See ce_hbridge.h.
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/hbridge_gpio.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "ce_hbridge.h"
#include "ce_fmath.h"

static ce_dcmotor *get_motor(const ce_hbridge *h, unsigned pin)
{
    return pin < CE_HBRIDGE_COUNT ? h->motors[pin] : 0;
}

static int hb_init(void *ctx)
{
    ce_hbridge *h = (ce_hbridge *)ctx;
    unsigned i;

    for (i = 0; i < CE_HBRIDGE_COUNT; i++) {
        h->motors[i] = 0;
        h->frequency[i] = 0.0f;
        if (h->hw.is_gpio(h->hw.ctx, i)) {
            h->motors[i] = h->hw.init_motor(h->hw.ctx, i);
            if (h->motors[i]) {
                h->motors[i]->disable(h->motors[i]->ctx, "H-bridge GPIO inactive");
            }
        }
    }
    return 0;
}

static int hb_set_pad_mode(void *ctx, unsigned pin, int mode)
{
    ce_hbridge *h = (ce_hbridge *)ctx;
    ce_dcmotor *m = get_motor(h, pin);

    if (!m) {
        if (mode == CE_PAD_OUTPUT_PUSHPULL && h->hw.config_error && pin < CE_HBRIDGE_COUNT) {
            h->hw.config_error(h->hw.ctx, pin);
        }
        return -1;
    }
    if (mode == CE_PAD_OUTPUT_PUSHPULL) {
        m->enable(m->ctx);
    } else {
        m->disable(m->ctx, "H-bridge GPIO inactive");
    }
    return 0;
}

static int hb_write_pad(void *ctx, unsigned pin, int value)
{
    ce_hbridge *h = (ce_hbridge *)ctx;
    ce_dcmotor *m = get_motor(h, pin);

    if (!m) {
        return -1;
    }
    (void)m->set(m->ctx, value ? 1.0f : 0.0f);
    return 0;
}

static int hb_read_pad(void *ctx, unsigned pin)
{
    ce_hbridge *h = (ce_hbridge *)ctx;
    ce_dcmotor *m = get_motor(h, pin);

    return m ? (m->get(m->ctx) > 0.5f ? 1 : 0) : -1;
}

/* PWM output: the requested duty goes straight to the bridge, which already runs its own
 * hardware PWM on the direction/enable pins. The slot is started at etbFreq; the
 * consumer's frequency is programmed into the bridge's timer on the first call (the
 * repeat with the same frequency that setDuty() makes is a no-op here). If the timer
 * cannot do that frequency this fails and the caller falls back to software PWM through
 * writePad(). Timer frequency is shared by every channel of that timer. */
static int hb_set_pad_pwm(void *ctx, unsigned pin, float frequency, float duty)
{
    ce_hbridge *h = (ce_hbridge *)ctx;
    ce_dcmotor *m = get_motor(h, pin);

    if (!m) {
        return -1;
    }
    if (ce_fisnan(frequency))
        return -1;              /* rusEFI would compare it as changed and cast it to an int */
    if (frequency < h->frequency[pin] || frequency > h->frequency[pin]) {
        if (!h->hw.set_frequency(h->hw.ctx, pin, (int)ce_f2i(frequency))) {
            return -1;
        }
        h->frequency[pin] = frequency;
    }
    (void)m->set(m->ctx, duty);
    return 0;
}

void ce_hbridge_setup(ce_hbridge *h, const ce_hbridge_hw *hw)
{
    unsigned i;

    h->chip.ctx = h;
    h->chip.init = hb_init;
    h->chip.set_pad_mode = hb_set_pad_mode;
    h->chip.write_pad = hb_write_pad;
    h->chip.read_pad = hb_read_pad;
    h->chip.set_pad_pwm = hb_set_pad_pwm;
    h->chip.get_diag = 0;
    h->chip.deinit = 0;
    h->chip.debug = 0;
    h->chip.need_init = 0;
    h->chip.init_cnt = 0;
    h->chip.alive_cnt = 0;
    h->chip.status_code = 0;
    h->hw = *hw;
    for (i = 0; i < CE_HBRIDGE_COUNT; i++) {
        h->motors[i] = 0;
        h->frequency[i] = 0.0f;
    }
}

int ce_hbridge_add(ce_hbridge *h, ce_gpio_hub *hub, const ce_hbridge_hw *hw)
{
    ce_hbridge_setup(h, hw);
    return ce_gpio_register(hub, CE_PIN_HBRIDGE_1_OUT, "H-bridge", &h->chip,
                            CE_HBRIDGE_COUNT);
}
