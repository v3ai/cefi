/* ce_smartgpio.h - the chip select pins of the smart GPIO chips (universal C).
 * Translated from rusEFI firmware/hw_layer/smart_gpio.{h,cpp} at 4185dc5, (C) rusEFI
 * contributors, GPL v3: startSmartCsPins() and stopSmartCsPins().
 *
 * What rusEFI's initSmartGpio() does besides that is board glue between the tune and each
 * chip driver (fill the driver's SPI config from the tune's CS pin and SPI device, call the
 * chip's *_add() with the fixed pin base, call gpiochips_init()): in cefi the platform does
 * it with ce_spi_ops, the chip drivers' add functions and ce_gpio_init_all(), in the same
 * order: CS pins first, chips registered, then init. tle8888startup() (the cranking reset
 * hack) belongs to the TLE8888 driver. */
#ifndef CE_SMARTGPIO_H
#define CE_SMARTGPIO_H

#include "ce_pinrepo.h"

P_BEGIN_DECLS

typedef struct ce_smartcs {
    ce_outpin pin;
} ce_smartcs;

/* Precondition: *cs is zeroed (static, or memset) before the first start. A repeated start
 * on the same pin without stop keeps the claim. */
/* initPin(name, pin, mode) and setValue(true): the chip is not selected. Does nothing for
 * an invalid pin (the chip is not on this board) */
void ce_smartcs_start(ce_smartcs *cs, ce_pinrepo *repo, const char *name, p_u16 pin, int mode);
/* efiSetPadUnused: the pin is released */
void ce_smartcs_stop(ce_smartcs *cs);

P_END_DECLS

#endif /* CE_SMARTGPIO_H */
