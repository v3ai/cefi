/* ce_extdev.h - the external devices the tune configures, as one object (universal C).
 *
 * rusEFI starts each of these from engineConfiguration in its own init function and thread: the smart GPIO chips and the
 * PCA9685 (smart_gpio.cpp, initPca9685Gpios), the I2C buses (initI2cModules), the SPI accelerometer (accelerometer.cpp), the
 * MAX3185x thermocouple converters (init_egt.cpp, max3185x.cpp), the LPS2x barometer (init_baro.cpp, lps25.cpp), the SENT
 * inputs (sent.cpp), the K-line (kline.cpp), the DAC outputs (dac.cpp), the stepper idle valve (idle_hardware.cpp) and the
 * ignition key input (ignition_controller.cpp). Here the drivers (ce_i2c, ce_spi, ce_accelerometer, ce_egt, ce_lps, ce_sent,
 * ce_kline, ce_dac, ce_stepper, ce_pca9685, ce_mc33972, ce_drv8860, ce_debounce) are wired to the tune, to the sensor registry and
 * to the engine in one place:
 *
 *   - the platform supplies ce_xd_io: how to reach a chip on a SPI bus, the I2C units, the pins, the DAC, the serial line;
 *     a call that is NULL means the platform does not have it, and the devices that need it stay off;
 *   - ce_xd_start, with the engine stopped, reads the tune and brings up what it configures. All the pins, buses and modes
 *     are restart fields, so the platform calls it again after a tune change that restarted the engine;
 *     a second call does not stop what the first one started (rusEFI's stopI2cModules and the stepper's and DAC's off
 *     states): the platform releases the I2C units (ce_i2c_stop), turns the stepper's windings and enable pin off and
 *     writes 0 to the DAC outputs before it calls again;
 *   - ce_xd_poll from the 1 kHz loop runs the drivers at rusEFI's periods (the accelerometer 20 ms, the EGT chips 100 or
 *     250 ms, the barometer 250 ms, the chips 100 and 500 ms, the stepper every pass) and publishes the values;
 *   - ce_xd_sent takes the pulse widths the SENT timer captured, from the main loop too (rusEFI's decoder thread).
 *
 * Pins. The tune's pin numbers are cefi's plain ones (0 none, else the board's output or input number), and the calls of
 * ce_xd_io get those. Inside, the pin repository has rusEFI's numbering with the board's pins 1.. as its on-chip pins
 * (CE_XD_PIN), so the ranges of the external chips (ce_gpio.h) stay rusEFI's.
 *
 * Size: one instance on a board that has any of the devices (R7 of the tune plan), in the SRAM; about 4.5 KB on the ARM
 * build, 1.8 KB of it the pin repository. The settings are read in the tune; what is kept is the drivers' own state.
 *
 * Nothing here is interrupt safe: every call is the main loop's. */
#ifndef CE_EXTDEV_H
#define CE_EXTDEV_H

#include "ce_accelerometer.h"
#include "ce_dac.h"
#include "ce_dcm.h"
#include "ce_debounce.h"
#include "ce_drv8860.h"
#include "ce_egt.h"
#include "ce_gpio.h"
#include "ce_i2c.h"
#include "ce_kline.h"
#include "ce_lps.h"
#include "ce_mc33972.h"
#include "ce_pca9685.h"
#include "ce_pinrepo.h"
#include "ce_sens.h"
#include "ce_sent.h"
#include "ce_stepper.h"

P_BEGIN_DECLS

struct ce_engine;

/* the SENT inputs a build decodes (rusEFI SENT_INPUT_COUNT: 1 unless the board says otherwise) */
#ifndef CE_XD_SENT_N
#define CE_XD_SENT_N 1
#endif

/* a tune pin number in the pin repository's numbering, and back */
#define CE_XD_PIN(n) ((p_u16)((n) == 0u ? CE_PIN_UNASSIGNED : (unsigned)(n) + (CE_PIN_ONCHIP_FIRST - 1u)))
#define CE_XD_TUNE_PIN(p) ((p_u16)((p) < CE_PIN_ONCHIP_FIRST ? 0u : (unsigned)(p) - (CE_PIN_ONCHIP_FIRST - 1u)))

/* io->spi(what) */
#define CE_XD_SPI_ACCM    0u
#define CE_XD_SPI_MC33972 1u
#define CE_XD_SPI_DRV8860 2u
#define CE_XD_SPI_EGT(i)  (3u + (unsigned)(i))          /* i: 0 .. CE_EGT_CHANNELS - 1 */

#define CE_XD_ACCM_MS  20u      /* accelerometer.cpp: the "Acc SPI" thread */
#define CE_XD_LPS_MS   250u     /* Lps25Thread::init */

/* ce_xd_state (the channel extDevState) */
#define CE_XD_ST_ACCM     0x0001u       /* an accelerometer answered */
#define CE_XD_ST_LPS      0x0002u       /* a barometer answered */
#define CE_XD_ST_MC33972  0x0004u       /* ready */
#define CE_XD_ST_DRV8860  0x0008u       /* ready */
#define CE_XD_ST_PCA9685  0x0010u       /* ready */
#define CE_XD_ST_STEP_UP  0x0020u       /* the idle stepper is configured */
#define CE_XD_ST_STEP_POS 0x0040u       /* it knows where it is (parked, or restored) */
#define CE_XD_ST_KLINE    0x0080u       /* the K-line is on */
#define CE_XD_ST_KAC      0x0100u       /* the body computer asks for the A/C (kAcRequestState) */
#define CE_XD_ST_SENT     0x0200u       /* SENT input 1 has had a good frame */
#define CE_XD_ST_IGN      0x0400u       /* isIgnVoltage() */
#define CE_XD_ST_DAC      0x0800u       /* a DAC output is configured */
#define CE_XD_ST_I2C(n)   (0x1000u << (unsigned)(n))    /* I2C bus n + 1 is up (n: 0 .. 3) */

/* the platform's side; a NULL member: the platform does not have it. The pin numbers are the tune's */
typedef struct ce_xd_io {
    void *ctx;
    /* the chip `what` on SPI device dev (spi_device_e, 1 = SPI1) with its chip select on pin cs, mode cs_mode
       (pin_output_mode_e): an object that stays valid while the devices run, or NULL. The platform drives the chip select and
       knows the chip's clock, mode and frame (8 bit; MC33972 and DRV8860: see their headers) */
    const ce_spi_ops *(*spi)(void *ctx, unsigned what, unsigned dev, unsigned cs, unsigned cs_mode);
    /* a hardware I2C unit on these pins (CE_I2C_SPEED_*), or NULL: the bit-banged bus is used then */
    ce_i2c_bus *(*i2c)(void *ctx, unsigned scl, unsigned sda, int speed);
    /* the line access of bit-banged bus `index`; 0: none */
    int (*i2c_bb)(void *ctx, int index, unsigned scl, unsigned sda, ce_i2c_bb_hw *out);
    /* the board's pins: CE_PAD_* mode, electrical level */
    void (*pin_mode)(void *ctx, unsigned pin, int mode);
    void (*pin_write)(void *ctx, unsigned pin, int level);
    int (*pin_read)(void *ctx, unsigned pin);
    /* winding i (0, 1) of an H-bridge driven idle stepper: put m's outputs (ce_dcm_out: control, direction 1 and 2, and
       ce_dcm_disable_pin, at m->hz) on the pins of stepperDcIo<i+1> or, with useRawOutputToDriveIdleStepper,
       stepper_raw_output<2i+1>, <2i+2> as directions 1 and 2 */
    void (*winding)(void *ctx, unsigned i, const ce_dcm *m);
    /* the stepper position that survives a restart (backup RAM) */
    int (*step_load)(void *ctx);
    void (*step_save)(void *ctx, int pos);
    /* the on-chip DAC */
    void (*dac_start)(void *ctx, int driver);
    void (*dac_put)(void *ctx, int driver, unsigned value);
    /* the K-line UART at kLineBaudRate: what was received once the line has been idle for kLinePeriodUs (0: nothing yet) */
    size_t (*kline_rx)(void *ctx, p_u8 *buf, size_t max);
    int (*kline_tx)(void *ctx, const p_u8 *buf, size_t n);
} ce_xd_io;

typedef struct ce_extdev {
    struct ce_engine *e;
    const ce_xd_io *io;
    ce_gpio_hub hub;            /* the external GPIO chips */
    ce_pinrepo repo;            /* who owns which pin */
    ce_i2c_mgr i2c;

    ce_mc33972 mc33972;
    ce_drv8860 drv8860;
    ce_pca9685 pca9685;

    ce_accm accm;               /* type CE_ACCM_NONE: none */
    ce_egt egt;
    p_u8 egt_state[CE_EGT_CHANNELS];    /* CE_EGT_* of the last read */
    ce_sens egt_s[CE_EGT_CHANNELS];
    ce_lps lps;
    ce_sens baro_s;             /* Lps25: StoredValueSensor */
    ce_sreg *reg;               /* the registry the sensors above are registered in (the sensor layer's while it runs), NULL: none */

    ce_sent sent[CE_XD_SENT_N];
    ce_sent_out sent_out;       /* what input 1's last frame published */
    ce_kline kline;
    ce_dac dac;

    union {                     /* StepDirectionStepper or DualHBridgeStepper */
        ce_stepdir sd;
        ce_dualhb hb;
    } sh;
    ce_dcm winding[2];
    ce_dcmotor motor[2];
    struct ce_xd_wind {
        struct ce_extdev *x;
        unsigned i;
    } wind[2];
    ce_stepper step;

    p_u8 step_kind;             /* 0 none, 1 step and direction, 2 H-bridges, 3 four raw outputs */
    p_u8 ign;                   /* isIgnVoltage() */
    p_u8 ign_pin;               /* the ignition key has a digital input */
    p_u8 timed;                 /* the timers below are running */
    p_u32 t_accm, t_egt, t_lps;
} ce_extdev;

/* Bring up what the tune of e configures. Precondition: *x is zeroed (static, or memset) before the first call; a later call
   takes the old sensors out of the registry first. The caller then sets e->xd = x: the channels, the key input and the idle stepper work through it. */
void ce_xd_start(ce_extdev *x, struct ce_engine *e, const ce_xd_io *io);
/* take the sensors out of the registry (before the object or the registry goes away) */
void ce_xd_stop(ce_extdev *x);
/* the devices' threads, one slice: from the 1 kHz loop */
void ce_xd_poll(ce_extdev *x, p_u32 now_ms, p_u32 now_us);
/* one SENT pulse of input n (0 based): `clocks` timer clocks between falling edges, flags CE_SENT_FLAG_*; the throttle and
   the fuel pressure go to the sensor layer. Returns ce_sent_decode()'s result */
int ce_xd_sent(ce_extdev *x, unsigned n, p_u32 clocks, p_u8 flags, p_u32 now_us);
/* setDacVoltage (the Lua hook): output 0 or 1 */
void ce_xd_dac(ce_extdev *x, int output, float volts);
/* CE_XD_ST_* */
p_u32 ce_xd_state(const ce_extdev *x);

P_END_DECLS

#endif /* CE_EXTDEV_H */
