/* ce_smartgpio.c - chip select pins of the smart GPIO chips (universal C). See
 * ce_smartgpio.h. Translated from rusEFI firmware/hw_layer/smart_gpio.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "ce_smartgpio.h"

void ce_smartcs_start(ce_smartcs *cs, ce_pinrepo *repo, const char *name, p_u16 pin, int mode)
{
    ce_outpin_zero(&cs->pin, repo);
    (void)ce_outpin_init(&cs->pin, name, pin, mode);
    ce_outpin_set(&cs->pin, 1);
}

void ce_smartcs_stop(ce_smartcs *cs)
{
    ce_outpin_deinit(&cs->pin);
}
