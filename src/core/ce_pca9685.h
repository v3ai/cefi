/* ce_pca9685.h - PCA9685 16 channel 12 bit PWM controller on I2C, as an external GPIO chip
 * with PWM (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/pca9685.{h,cpp} at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Output pins on/off or PWM with a duty in 1/4096 steps, phase shifted per channel; the
 * frequency is one for the whole chip (cfg.pwm_freq, set at chip init) and the per-pin
 * frequency of setPadPWM is ignored, as in rusEFI. The driver thread (init, then ping
 * every 100 ms, push changed outputs) is ce_pca9685_poll(). I2C frames: register write
 * {reg, value}, burst write {LEDn_ON_L, on_l, on_h, off_l, off_h} (auto-increment),
 * register read as write {reg} then read 1 byte (STOP
 * between on the bit-banged bus, repeated start on hardware I2C). */
#ifndef CE_PCA9685_H
#define CE_PCA9685_H

#include "ce_gpio.h"
#include "ce_i2c.h"

P_BEGIN_DECLS

#define CE_PCA9685_OUTPUTS    16
#define CE_PCA9685_POLL_MS    100
#define CE_PCA9685_PER_POLL   2       /* channels written per poll (short non-blocking steps) */

#define CE_PCA9685_MODE1       0x00
#define CE_PCA9685_MODE2       0x01
#define CE_PCA9685_LED0_ON_L   0x06
#define CE_PCA9685_PRE_SCALE   0xFE

#define CE_PCA9685_DUTY_MAX    4096     /* bit 12 */
#define CE_PCA9685_DUTY_OFF    0
#define CE_PCA9685_DUTY_ON     CE_PCA9685_DUTY_MAX
#define CE_PCA9685_INT_CLOCK   25000000L

#define CE_PCA9685_MODE1_RESTART 0x80
#define CE_PCA9685_MODE1_SLEEP   0x10
#define CE_PCA9685_MODE1_AI      0x20
#define CE_PCA9685_MODE2_OUTNE_HIZ 0x02
#define CE_PCA9685_MODE2_OUTDRV_PP 0x04
#define CE_PCA9685_MODE2_INVRT   0x10

/* pca9685_config_s */
typedef struct ce_pca9685_cfg {
    int inverted;               /* inverted outputs: the active level is 0 */
    int od;                     /* open drain outputs (else push-pull) */
    int i2c_bus;                /* i2c_bus_e, 0 = none */
    p_u8 i2c_addr;              /* 0x08 .. 0x77 */
    p_u16 pwm_freq;             /* Hz for all outputs, 24 .. 1526, 0 = chip default */
} ce_pca9685_cfg;

typedef struct ce_pca9685 {
    ce_gpio_chip chip;
    ce_pca9685_cfg cfg;
    ce_i2c_bus *i2c;
    int has_cfg;
    int errors;
    p_u16 gpio_need_update;     /* one bit per output */
    p_u16 duties[CE_PCA9685_OUTPUTS];
    p_u32 t_next;
    int timer_set;
    int more;                   /* an output update is continuing on the next poll */
} ce_pca9685;

/* rusEFI has no code defaults (all tune fields 0: no bus, address 0, chip default
 * frequency, push-pull, not inverted); ce_pca9685_add refuses this until i2c_bus and
 * i2c_addr are set. */
void ce_pca9685_cfg_defaults(ce_pca9685_cfg *c);

/* pca9685_add(base, index, cfg): -1 for a bad config, -13 if already added, else the
 * registration result (the chip base). The pin names are "LED0".."LED15". */
/* Precondition: *p is zeroed (static, or memset) before the first add; add initialises
 * every field after the has_cfg check. Concurrency: see ce_gpio.h. */
int ce_pca9685_add(ce_pca9685 *p, ce_gpio_hub *hub, p_u16 base, const ce_pca9685_cfg *cfg);
/* The chip's I2C bus: set by the caller before ce_gpio_init_all (rusEFI looks it up with
 * getI2cBus(cfg->i2c_bus) in init). */
void ce_pca9685_set_bus(ce_pca9685 *p, ce_i2c_bus *bus);
/* the driver thread, one pass every CE_PCA9685_POLL_MS (or when woken by an output change) */
void ce_pca9685_poll(ce_pca9685 *p, p_u32 now_ms);

/* the pieces */
int ce_pca9685_chip_init(ce_pca9685 *p);        /* 0 ok, -1 i2c failure */
int ce_pca9685_ping(ce_pca9685 *p);             /* 0 ok, -1 i2c failure, -2 chip was reset */
int ce_pca9685_update_outputs(ce_pca9685 *p);   /* 0 done, 1 more to do (call again), -1 i2c failure; at most CE_PCA9685_PER_POLL channels per call */

P_END_DECLS

#endif /* CE_PCA9685_H */
