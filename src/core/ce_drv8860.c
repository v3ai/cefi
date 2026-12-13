/* ce_drv8860.c - DRV8860 low-side switch (universal C). See ce_drv8860.h.
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/drv8860.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Thread/semaphore become ce_drv8860_poll(). */
#include "ce_drv8860.h"
#include "ce_math.h"

static const char *const pin_names[CE_DRV8860_OUTPUTS] = {
    "drv8860.OUT1",  "drv8860.OUT2",  "drv8860.OUT3",  "drv8860.OUT4",
    "drv8860.OUT5",  "drv8860.OUT6",  "drv8860.OUT7",  "drv8860.OUT8",
    "drv8860.OUT9",  "drv8860.OUT10", "drv8860.OUT11", "drv8860.OUT12",
    "drv8860.OUT13", "drv8860.OUT14", "drv8860.OUT15", "drv8860.OUT16"
};

void ce_drv8860_update_outputs(ce_drv8860 *d)
{
    p_u16 tx = d->o_state;

    ce_spi_xfer(&d->spi, &tx, 0, 1);
    d->o_state_cached = tx;
}

static int dr_write_pad(void *ctx, unsigned pin, int value)
{
    ce_drv8860 *d = (ce_drv8860 *)ctx;

    if (pin >= CE_DRV8860_OUTPUTS) {
        return -1;
    }
    if (value) {
        d->o_state = (p_u16)(d->o_state | (1u << pin));
    } else {
        d->o_state = (p_u16)(d->o_state & ~(1u << pin));
    }
    d->wake = 1;
    return 0;
}

static int dr_get_diag(void *ctx, unsigned pin)
{
    (void)ctx;
    (void)pin;
    return CE_DIAG_OK;      /* todo in rusEFI: implement diag */
}

static int dr_init(void *ctx)
{
    ce_drv8860 *d = (ce_drv8860 *)ctx;

    ce_drv8860_update_outputs(d);       /* chip_init: upload pin states */
    d->state = CE_DRV8860_READY;
    d->timer_set = 0;
    return 0;
}

int ce_drv8860_add(ce_drv8860 *d, ce_gpio_hub *hub, p_u16 base, const ce_spi_ops *spi)
{
    int ret;

    if (!spi || !spi->exchange || !spi->select || !spi->unselect) {
        return -1;
    }
    if (d->added) {
        return -1;
    }
    d->spi = *spi;
    d->o_state = 0;
    d->o_state_cached = 0;
    d->state = CE_DRV8860_WAIT_INIT;
    d->wake = 0;
    d->timer_set = 0;
    d->t_next = 0;
    d->chip.status_code = 0;
    d->chip.need_init = 0;
    d->chip.init_cnt = 0;
    d->chip.alive_cnt = 0;
    d->chip.ctx = d;
    d->chip.init = dr_init;
    d->chip.set_pad_mode = 0;
    d->chip.write_pad = dr_write_pad;
    d->chip.read_pad = 0;
    d->chip.set_pad_pwm = 0;
    d->chip.get_diag = dr_get_diag;
    d->chip.deinit = 0;
    d->chip.debug = 0;
    d->added = 1;
    ret = ce_gpio_register(hub, base, "drv8860", &d->chip, CE_DRV8860_OUTPUTS);
    if (ret < 0) {
        return ret;
    }
    /* set default pin names, board init code can rewrite */
    (void)ce_gpio_set_pin_names(hub, (p_u16)ret, pin_names);
    return ret;
}

void ce_drv8860_poll(ce_drv8860 *d, p_u32 now_ms)
{
    if (d->state != CE_DRV8860_READY) {
        return;     /* DISABLED, WAIT_INIT (init not called yet) or FAILED */
    }
    if (!d->timer_set) {
        d->t_next = now_ms + CE_DRV8860_POLL_MS;
        d->timer_set = 1;
    }
    if (d->wake || !ce_time_before(now_ms, d->t_next)) {
        d->wake = 0;
        ce_drv8860_update_outputs(d);
        d->t_next = now_ms + CE_DRV8860_POLL_MS;
    }
}
