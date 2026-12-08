/* ce_hbridge.h - "H-bridge as GPIO": the ETB H-bridge channels offered as external GPIO
 * pins, so an output (a solenoid, a fan) can use a spare bridge (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/hbridge_gpio.{h,cpp} at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * The chip has one pin per ETB channel (CE_HBRIDGE_COUNT, rusEFI ETB_COUNT). A channel is
 * used when the tune gives it the "GPIO" DC function. The motor objects and the bridge's
 * hardware frequency come from the ETB code through ce_hbridge_hw. */
#ifndef CE_HBRIDGE_H
#define CE_HBRIDGE_H

#include "ce_gpio.h"
#include "ce_dcmotor.h"

P_BEGIN_DECLS

#define CE_HBRIDGE_COUNT 2      /* ETB_COUNT */

typedef struct ce_hbridge_hw {
    void *ctx;
    /* channel i has the DC function "GPIO" in the tune (etbFunctions[i] == DC_Gpio) */
    int (*is_gpio)(void *ctx, unsigned i);
    /* initDcMotor() for channel i: the motor, NULL if it cannot be created */
    ce_dcmotor *(*init_motor)(void *ctx, unsigned i);
    /* setDcMotorFrequency(i, hz): 1 if the bridge's timer accepted it */
    int (*set_frequency)(void *ctx, unsigned i, int hz);
    /* configError("H-bridge GPIO %d requires DC function GPIO") */
    void (*config_error)(void *ctx, unsigned i);
} ce_hbridge_hw;

typedef struct ce_hbridge {
    ce_gpio_chip chip;
    ce_hbridge_hw hw;
    ce_dcmotor *motors[CE_HBRIDGE_COUNT];
    float frequency[CE_HBRIDGE_COUNT];  /* programmed for the PWM consumer, 0 = none yet */
} ce_hbridge;

/* hbridgeGpio_add: set up the chip and register it on CE_PIN_HBRIDGE_1_OUT.. (2 pins);
 * returns ce_gpio_register()'s result. The hub calls init when the chips are started. */
int ce_hbridge_add(ce_hbridge *h, ce_gpio_hub *hub, const ce_hbridge_hw *hw);
/* the same without registering (rusEFI getHbridgeGpioForUnitTest) */
void ce_hbridge_setup(ce_hbridge *h, const ce_hbridge_hw *hw);

P_END_DECLS

#endif /* CE_HBRIDGE_H */
