/* ce_smartgpio.c - chip select pins of the smart GPIO chips (universal C). See
 * ce_smartgpio.h. Translated from rusEFI firmware/hw_layer/smart_gpio.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "ce_smartgpio.h"

void ce_smartcs_start(ce_smartcs *cs, ce_pinrepo *repo, const char *name, p_u16 pin, int mode)
{
    /* A second start without stop keeps the object: zeroing would forget the claim and
     * report the pin as used by itself. A start on a different pin then gets
     * CE_ERR_PIN_REASSIGN from ce_outpin_init (rusEFI: "already assigned, cannot
     * reassign"). The object must be zeroed once, before the first start. */
    if (cs->pin.repo != repo) {
        ce_outpin_zero(&cs->pin, repo);
    }
    (void)ce_outpin_init(&cs->pin, name, pin, mode);
    ce_outpin_set(&cs->pin, 1);
}

void ce_smartcs_stop(ce_smartcs *cs)
{
    /* Deviation: rusEFI's stopSmartCsPins only calls efiSetPadUnused (releases the pin
     * claim, leaves the OutputPin object pointing at the pin); here the OutputPin is
     * deinitialised, which also releases the claim and stops it driving the pin. */
    ce_outpin_deinit(&cs->pin);
}
