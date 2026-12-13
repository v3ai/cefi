/* ce_chipdiag.h - pin diagnostic bits shared by the smart driver chips, the CAN I/O box and the platform's
 * gpio layer (universal C). The one definition of CE_PIN_*: ce_chip.h and ce_cdev.h include it.
 * Translated from rusEFI firmware/controllers/algo/rusefi_enums.h (brain_pin_diag_e) at
 * 4185dc5, (C) rusEFI contributors, GPL v3. The values are rusEFI's; the diagnostic is a
 * bit mask (a pin can report several faults at once). */
#ifndef CE_CHIPDIAG_H
#define CE_CHIPDIAG_H

#define CE_PIN_OK            0x00
#define CE_PIN_OPEN          0x01
#define CE_PIN_SHORT_TO_GND  0x02
#define CE_PIN_SHORT_TO_BAT  0x04
#define CE_PIN_OVERLOAD      0x08
#define CE_PIN_DRIVER_OVERTEMP 0x10
#define CE_PIN_DRIVER_OFF    0x20
#define CE_PIN_UNKNOWN       0x80

#endif
