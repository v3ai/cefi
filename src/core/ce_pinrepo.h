/* ce_pinrepo.h - the pin repository (which function owns which pin, conflict detection),
 * pad mode helpers and the output pin object (universal C).
 * Translated from rusEFI firmware/hw_layer/pin_repository.{h,cpp},
 * plain_pin_repository.h, io_pins.{h,cpp} (efiSetPadMode, efiSetPadUnused, efiReadPin,
 * efiIsInputPinInverted) and controllers/system/efi_gpio.cpp + efi_output.h (OutputPin,
 * getElectricalValue) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * The repository is an instance (ce_pinrepo), not a global. The on-chip hardware is behind
 * ce_pin_hw (pad mode, write, read); external chip pins go through a ce_gpio_hub. With no
 * ce_pin_hw the repository keeps the electrical level of each pin itself (rusEFI's unit
 * test mockPinStates), readable with ce_pin_read().
 */
#ifndef CE_PINREPO_H
#define CE_PINREPO_H

#include "ce_gpio.h"

P_BEGIN_DECLS

/* pin_output_mode_e */
#define CE_OM_DEFAULT          0
#define CE_OM_INVERTED         1
#define CE_OM_OPENDRAIN        2
#define CE_OM_OPENDRAIN_INVERTED 3

/* pin_input_mode_e */
#define CE_PI_DEFAULT          0
#define CE_PI_PULLUP           1
#define CE_PI_PULLDOWN         2
#define CE_PI_INVERTED_DEFAULT 4
#define CE_PI_INVERTED_PULLUP  5
#define CE_PI_INVERTED_PULLDOWN 6

typedef struct ce_pin_hw {
    void *ctx;
    void (*set_mode)(void *ctx, p_u16 pin, int mode);   /* CE_PAD_*, on-chip pins only */
    void (*write)(void *ctx, p_u16 pin, int electrical);
    int (*read)(void *ctx, p_u16 pin);
} ce_pin_hw;

typedef struct ce_pinrepo {
    const char *used[CE_PIN_TOTAL];     /* owner of each pin, NULL = free (PIN_USED[]) */
    unsigned char mock[CE_PIN_TOTAL];   /* electrical level when there is no ce_pin_hw */
    ce_gpio_hub *hub;                   /* external chips, may be NULL */
    ce_pin_hw hw;
    p_u16 onchip_first, onchip_last, last;
    ce_drv_err err;
} ce_pinrepo;

/* hub may be NULL (no external chips); the pin map is taken from it */
void ce_pinrepo_init(ce_pinrepo *r, ce_gpio_hub *hub, const ce_pin_hw *hw);

p_bool ce_pin_valid(const ce_pinrepo *r, p_u16 pin);        /* isBrainPinValid */
int ce_pin_index(const ce_pinrepo *r, p_u16 pin);           /* brainPin_to_index, -1 if none */
p_bool ce_pin_is_onchip(const ce_pinrepo *r, p_u16 pin);
p_bool ce_pin_is_ext(const ce_pinrepo *r, p_u16 pin);

/* brain_pin_markUsed: returns 1 if the pin cannot be taken (already used, which is
 * also reported through r->err as CE_ERR_PIN_USED, or an invalid index); the first
 * owner is kept */
p_bool ce_pin_mark_used(ce_pinrepo *r, p_u16 pin, const char *msg);
void ce_pin_mark_unused(ce_pinrepo *r, p_u16 pin);
const char *ce_pin_owner(const ce_pinrepo *r, p_u16 pin);   /* getBrainUsedPin / getPinFunction */

/* efiSetPadMode: claims the pin for msg, sets the pad mode if it was free */
void ce_pin_set_pad_mode(ce_pinrepo *r, const char *msg, p_u16 pin, int mode);
/* efiSetPadModeWithoutOwnershipAcquisition */
void ce_pin_set_pad_mode_noclaim(ce_pinrepo *r, p_u16 pin, int mode);
/* efiSetPadUnused: input with pull-up and released */
void ce_pin_set_unused(ce_pinrepo *r, p_u16 pin);
/* efiReadPin: the pin level (external pins: readPad > 0) */
p_bool ce_pin_read(ce_pinrepo *r, p_u16 pin);
p_bool ce_pin_read_mode(ce_pinrepo *r, p_u16 pin, int input_mode);
p_bool ce_input_inverted(int input_mode);                   /* efiIsInputPinInverted */
int ce_input_pad_mode(int input_mode);                      /* getInputMode -> CE_PAD_* */

/* "PA0" for on-chip, "ext:name" or "ext:chip.N" for chip pins, "NONE", "INVALID";
 * hwPhysicalPinName. Returns buf. */
const char *ce_pin_name(const ce_pinrepo *r, char *buf, size_t size, p_u16 pin);

/* OutputPin */
#define CE_OUTPIN_INITIAL (-1)  /* INITIAL_PIN_STATE: not written yet, reads as logic 0 */

typedef struct ce_outpin {
    ce_pinrepo *repo;
    p_u16 pin;                  /* CE_PIN_UNASSIGNED when not initialised */
    int mode;                   /* CE_OM_* */
    int ext;                    /* 1: an external chip pin */
    int claimed;                /* this object holds the pin's ownership entry */
    int logic;                  /* currentLogicValue: CE_OUTPIN_INITIAL, 0 or 1 */
    int toggles;                /* pinToggleCounter */
} ce_outpin;

void ce_outpin_zero(ce_outpin *o, ce_pinrepo *repo);
/* initPin(msg, pin, mode): 0 ok (or nothing to do for an invalid pin), < 0 failed:
 * -1 already on another pin (CE_ERR_PIN_REASSIGN), -2 bad mode (CE_ERR_PIN_MODE),
 * -3 no chip for an external pin (CE_ERR_PIN_NO_CHIP), -4 pin owned by someone else,
 * -5 startup read-back check failed (CE_ERR_HW_VALIDATION; the pin is released again) */
int ce_outpin_init(ce_outpin *o, const char *msg, p_u16 pin, int mode);
void ce_outpin_deinit(ce_outpin *o);
void ce_outpin_set(ce_outpin *o, int logic_value);
p_bool ce_outpin_get(const ce_outpin *o);                   /* getLogicValue */
p_bool ce_outpin_getandset(ce_outpin *o, int logic_value);
void ce_outpin_toggle(ce_outpin *o);
int ce_outpin_diag(const ce_outpin *o);                     /* getDiag */
int ce_outpin_electrical(int logic_value, int mode);        /* getElectricalValue */

P_END_DECLS

#endif /* CE_PINREPO_H */
