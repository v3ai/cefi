/* ce_gpio.h - the smart GPIO chip framework: external output/input chips (TLE8888,
 * TLE9104, MC33810, L9779, TLE6240, MC33972, DRV8860, PCA9685, H-bridge as GPIO, ...)
 * registered in a hub, each owning a range of "brain pin" numbers (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/gpio_ext.h, core.cpp,
 * protected_gpio.{h,cpp} at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Interface for chip drivers. rusEFI's GpioChip is a C++ class with virtual methods; here
 * a chip is a ce_gpio_chip: a ctx pointer plus function pointers. Any pointer a chip does
 * not support may be NULL and then behaves as rusEFI's default method (setPadMode,
 * writePad, readPad, setPadPWM: -1; getDiag: PIN_OK; deinit: 0; debug: nothing); only
 * init is required. A driver fills a ce_gpio_chip, then calls ce_gpio_register().
 * Chip drivers do not use threads here: each has a poll function the platform calls from
 * the 1 kHz loop (the rusEFI driver thread body), and talks to its hardware through the
 * small ops structs in ce_spi.h / ce_i2c.h.
 *
 * Concurrency contract (for every chip driver): rusEFI protects the pad functions
 * (writePad, setPadPWM, ...) against its driver thread with critical sections (pca9685,
 * mc33972, tle8888 ...). cefi has no threads, so the contract is: the chip callbacks
 * (set_pad_mode, write_pad, read_pad, set_pad_pwm, get_diag, init, deinit) and the
 * chip's poll function run only in the 1 kHz loop context and never preempt each other.
 * A pin set from an interrupt must go through the platform, which either queues the
 * change for the loop or wraps both the callback and the poll in its own lock; the
 * drivers do read-modify-write their output bookkeeping (DRV8860 o_state, PCA9685
 * duties/gpio_need_update) without any lock, so an unprotected interrupt could lose an
 * update. Likewise a poll function does only short, non-blocking steps (see PORTING.md).
 * Precondition for every chip struct: zeroed (static or memset) before its first add.
 *
 * Pin numbers are rusEFI's brain pins (p_u16): 0 unassigned, 1 invalid, then the on-chip
 * pins from CE_PIN_ONCHIP_FIRST (A0) to CE_PIN_ONCHIP_LAST (K15), then the external chip
 * pins up to CE_PIN_LAST. The ranges are in the hub, defaulting to rusEFI's STM32 values,
 * so a board with a different map can set them before registering chips.
 */
#ifndef CE_GPIO_H
#define CE_GPIO_H

#include "port.h"
#include "ce_chipdiag.h"

P_BEGIN_DECLS

/* ---- pin numbering (rusEFI rusefi_hw_stm32_enums.h) -------------------------------- */
#define CE_PIN_UNASSIGNED     0
#define CE_PIN_INVALID        1
#define CE_PIN_ONCHIP_FIRST   2        /* Gpio::A0 */
#define CE_PIN_ONCHIP_LAST    177      /* Gpio::K15 */
#define CE_PIN_LAST           362      /* Gpio::HBRIDGE_2_OUT */
#define CE_PIN_HBRIDGE_1_OUT  361
#define CE_PIN_HBRIDGE_2_OUT  362
#define CE_PIN_EXTIOCHIP_0_IO_1 345    /* PCA9685's pins in rusEFI */
/* First pin of each external chip's range (rusEFI rusefi_hw_stm32_enums.h), so that all
 * chip drivers share one numbering; the chip's size is what it passes to ce_gpio_register(). */
#define CE_PIN_MC33972_PIN_1    178    /* 22 pins, to 199 */
#define CE_PIN_TLE8888_PIN_1    200    /* 31 pins: 1..28, MR, KEY, WAKE, to 230 */
#define CE_PIN_TLE6240_PIN_1    231    /* 16 pins, to 246 */
#define CE_PIN_L9779_IGN_1      247    /* IGN 1..4, OUT_1..OUT_28, MRD, KEY: to 280 */
#define CE_PIN_CAN_PIN_0        281    /* rusEFI CAN pins, to 288 */
#define CE_PIN_PROTECTED_PIN_0  289    /* to 304 */
#define CE_PIN_MC33810_0_OUT_0  305    /* chip 0: OUT 0..3, GD 0..3 (8 pins), chip 1 at 313 */
#define CE_PIN_MC33810_1_OUT_0  313
#define CE_PIN_TLE9104_0_OUT_0  321    /* 6 chips x 4 outputs, to 344 */
#define CE_PIN_TOTAL          (CE_PIN_LAST - CE_PIN_ONCHIP_FIRST + 1)

/* ---- pad modes. rusEFI passes ChibiOS iomode_t; only these are told apart ----------- */
#define CE_PAD_INPUT            0
#define CE_PAD_INPUT_PULLUP     1
#define CE_PAD_INPUT_PULLDOWN   2
#define CE_PAD_INPUT_ANALOG     3
#define CE_PAD_OUTPUT_PUSHPULL  4
#define CE_PAD_OUTPUT_OPENDRAIN 5

/* ---- brain_pin_diag_e (rusefi_enums.h): a bit mask ---------------------------------- */
#define CE_DIAG_OK             CE_PIN_OK
#define CE_DIAG_OPEN           CE_PIN_OPEN
#define CE_DIAG_SHORT_TO_GND   CE_PIN_SHORT_TO_GND
#define CE_DIAG_SHORT_TO_BAT   CE_PIN_SHORT_TO_BAT
#define CE_DIAG_OVERLOAD       CE_PIN_OVERLOAD
#define CE_DIAG_DRIVER_OVERTEMP CE_PIN_DRIVER_OVERTEMP
#define CE_DIAG_DRIVER_OFF     CE_PIN_DRIVER_OFF
#define CE_DIAG_UNKNOWN        CE_PIN_UNKNOWN

/* ---- errors. rusEFI's criticalError()/configError()/firmwareError() throw or latch a
 * fatal state; here they are counted and given to an optional hook, and the function
 * returns its error code. ---- */
#define CE_ERR_GPIOCHIP_NOT_FOUND 1   /* "gpiochip not found for pin" (critical) */
#define CE_ERR_OUT_OF_PWM         2   /* "Run out of gpiochip PWM devices!" (critical) */
#define CE_ERR_PWM_NULL           3   /* "Attempted to set duty on null external PWM device" */
#define CE_ERR_CHIP_INIT          4   /* "Failed to init chip" (only if fatal_init) */
#define CE_ERR_PIN_USED           5   /* "Pin required by X but is used by Y" */
#define CE_ERR_PIN_REASSIGN       6   /* "outputPin already assigned, cannot reassign" */
#define CE_ERR_PIN_MODE           7   /* "invalid pin_output_mode_e" */
#define CE_ERR_PIN_NO_CHIP        8   /* "no GPIO chip registered for pin" */
#define CE_ERR_HW_VALIDATION      9   /* "HARDWARE VALIDATION FAILED": pin read back high at init */

typedef struct ce_drv_err {
    int count;                  /* errors reported so far */
    int last_code;              /* CE_ERR_*, 0 if none */
    const char *last_msg;       /* the msg the caller gave (owner name, chip name...), or NULL */
    void (*hook)(void *ctx, int code, const char *msg);
    void *ctx;
} ce_drv_err;

void ce_drv_error(ce_drv_err *e, int code, const char *msg);

/* ---- the chip interface ------------------------------------------------------------- */
typedef struct ce_gpio_chip {
    void *ctx;                                  /* passed to every function */
    int (*init)(void *ctx);                     /* required; < 0 = failed */
    /* pin is the pin number within the chip, not a global number */
    int (*set_pad_mode)(void *ctx, unsigned pin, int mode);
    int (*write_pad)(void *ctx, unsigned pin, int value);
    int (*read_pad)(void *ctx, unsigned pin);
    int (*set_pad_pwm)(void *ctx, unsigned pin, float frequency, float duty);
    int (*get_diag)(void *ctx, unsigned pin);   /* CE_DIAG_* */
    int (*deinit)(void *ctx);
    void (*debug)(void *ctx);
    /* chip needs reinitialization due to some critical issue */
    int need_init;
    int init_cnt;
    int alive_cnt;
    int status_code;
} ce_gpio_chip;

#define CE_GPIO_MAX_CHIPS 8     /* rusEFI: BOARD_EXT_GPIOCHIPS, set per board */
#define CE_GPIO_MAX_PWMS  5     /* rusEFI: extPwms[5] */

typedef struct ce_gpio_slot {
    p_u16 base;                 /* CE_PIN_UNASSIGNED = free slot */
    size_t size;
    ce_gpio_chip *chip;
    const char *name;
    const char *const *names;   /* optional name of each pin */
} ce_gpio_slot;

struct ce_gpio_hub;

/* rusEFI external_hardware_pwm / hardware_pwm: PWM through a chip that can do it */
typedef struct ce_gpio_pwm {
    struct ce_gpio_hub *hub;
    int slot;                   /* index in the hub, -1 = unused */
    unsigned pin;               /* within the chip */
    float frequency;
    float duty;
} ce_gpio_pwm;

typedef struct ce_gpio_hub {
    ce_gpio_slot slots[CE_GPIO_MAX_CHIPS];
    ce_gpio_pwm pwms[CE_GPIO_MAX_PWMS];
    p_u16 onchip_first, onchip_last, last;      /* the pin map, defaults rusEFI STM32 */
    int fatal_init;     /* 1: a chip that fails to init is a critical error and stays
                         * registered (rusEFI production); 0: it is unregistered (unit tests) */
    int in_fault;       /* 1: writePad refuses with -130 (rusEFI isInHardFaultHandler) */
    ce_drv_err err;
} ce_gpio_hub;

/* all slots free, pin map = rusEFI's STM32 map, errors cleared (rusEFI resetGpioPwmForUnitTest) */
void ce_gpio_hub_init(ce_gpio_hub *h);

/* Register a chip on pins [base, base + size). Returns base (> 0) or:
 * -100 size 0, -101 outside the external range, -102/-103 overlaps a registered chip
 * (rusEFI: base inside it / end inside it), -104 no free slot. */
int ce_gpio_register(ce_gpio_hub *h, p_u16 base, const char *name, ce_gpio_chip *chip,
                     size_t size);
int ce_gpio_unregister(ce_gpio_hub *h, p_u16 base);     /* -105 not found, -106 not a base */
int ce_gpio_set_pin_names(ce_gpio_hub *h, p_u16 base, const char *const *names); /* -113 */
/* init every registered chip; returns the number of pins of the chips that came up */
int ce_gpio_init_all(ce_gpio_hub *h);
int ce_gpio_total_pins(const ce_gpio_hub *h);

int ce_gpio_pin_offset(const ce_gpio_hub *h, p_u16 pin);        /* -1 (EFI_ERROR_CODE) if none */
const char *ce_gpio_chip_name(const ce_gpio_hub *h, p_u16 pin);
const char *ce_gpio_pin_name(const ce_gpio_hub *h, p_u16 pin);

int ce_gpio_set_pad_mode(ce_gpio_hub *h, p_u16 pin, int mode);  /* -107 no chip */
int ce_gpio_write_pad(ce_gpio_hub *h, p_u16 pin, int value);    /* -108 no chip (critical) */
int ce_gpio_read_pad(ce_gpio_hub *h, p_u16 pin);                /* -109 no chip */
int ce_gpio_get_diag(ce_gpio_hub *h, p_u16 pin);                /* CE_DIAG_UNKNOWN if no chip */

/* Start PWM on a chip pin; NULL if no chip, the chip cannot, or all CE_GPIO_MAX_PWMS used */
ce_gpio_pwm *ce_gpio_try_init_pwm(ce_gpio_hub *h, const char *msg, p_u16 pin,
                                  float frequency, float duty);
void ce_gpio_pwm_set_duty(ce_gpio_pwm *p, float duty);
p_bool ce_gpio_pwm_set_frequency(ce_gpio_pwm *p, float frequency);

/* "ok" / "driver_off open_load ..." as rusEFI's pinDiag2string; returns chars written */
int ce_gpio_diag_string(char *buf, size_t size, int diag);

/* ---- protected GPIO (protected_gpio.cpp): 8 outputs on-chip pins that a current sense
 * shuts off. The platform provides the pin and the ADC through ce_protgpio_hw. ---- */
#define CE_PROTGPIO_CHANNELS 8

typedef struct ce_protgpio_cfg {
    p_u16 pin;                  /* output */
    int sense_channel;          /* ADC channel */
    float amps_per_volt;
    float max_amps;             /* instantaneous trip current */
} ce_protgpio_cfg;

typedef struct ce_protgpio_hw {
    void *ctx;
    /* output pin n (0..7) of pin number pin: claim it as push-pull (1) or release it (0) */
    void (*set_output_mode)(void *ctx, unsigned ch, p_u16 pin, int enable);
    void (*write)(void *ctx, unsigned ch, int value);
    /* raw ADC voltage; returns 0 when there is no valid reading */
    int (*adc_volts)(void *ctx, int sense_channel, float *volts);
} ce_protgpio_hw;

typedef struct ce_protgpio {
    ce_gpio_chip chip;
    const ce_protgpio_cfg *cfg;                 /* CE_PROTGPIO_CHANNELS entries, or NULL */
    ce_protgpio_hw hw;
    int value[CE_PROTGPIO_CHANNELS];            /* logic value of each output */
    int active[CE_PROTGPIO_CHANNELS];           /* configured as an output */
    int did_init;
} ce_protgpio;

/* rusEFI protectedGpio_add: sets configs and registers the chip as "protected"; returns
 * ce_gpio_register()'s result */
int ce_protgpio_add(ce_protgpio *pg, ce_gpio_hub *h, p_u16 base, const ce_protgpio_cfg *cfgs,
                    const ce_protgpio_hw *hw);
/* rusEFI protectedGpio_check, called periodically */
void ce_protgpio_check(ce_protgpio *pg);

P_END_DECLS

#endif /* CE_GPIO_H */
