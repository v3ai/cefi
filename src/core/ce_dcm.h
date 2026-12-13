/* ce_dcm.h - DC motor / H-bridge layer for the electronic throttle (universal C).
 * Translated from rusEFI firmware/controllers/system/dc_motor.h/.cpp (TwoPinDcMotor),
 * firmware/controllers/actuators/dc_motors.h/.cpp (DcHardware, initDcMotor) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. The TLE9201's SPI diagnosis protocol is ce_tle9201.h.
 *
 * The motor object computes what the three H-bridge pins (enable/control, direction 1,
 * direction 2) and the disable pin must do. It does not touch hardware: the platform
 * reads ce_dcm_out() / ce_dcm_disable_pin() after every ce_dcm_set(), or calls
 * ce_dcm_apply_pwm() to drive three ce_pwm channels (src/core/ce_ctl.h). */
#ifndef CE_DCM_H
#define CE_DCM_H

#include "ce_ctl.h"

P_BEGIN_DECLS

#define CE_DCM_PINS 3          /* 0 enable/control, 1 direction 1, 2 direction 2 */
#define CE_ETB_HW_MAX_HZ 3000  /* ETB_HW_MAX_FREQUENCY */

/* TwoPinDcMotor::ControlType */
#define CE_DCM_PWM_DIRECTION_PINS 0  /* two wire: PWM on both direction pins */
#define CE_DCM_PWM_ENABLE_PIN     1  /* PWM on the enable pin, two binary direction pins */

typedef struct ce_dcm {
    float value;               /* m_value: last duty asked for, -1 .. +1 */
    p_bool configured;         /* configure() was called */
    p_bool started;            /* DcHardware::isStarted: ce_dcm_start runs once only */
    p_bool inverted;           /* m_isInverted */
    int type;                  /* CE_DCM_PWM_* */
    p_bool pwm_pin[CE_DCM_PINS]; /* the pin is driven by PWM (otherwise on/off at 50 %) */
    float duty[CE_DCM_PINS];   /* last setSimplePwmDutyCycle() per pin */
    p_bool disable_level;      /* the disable pin: P_TRUE = bridge disabled */
    p_u32 disable_writes;      /* how often the disable pin was written (rusEFI's test counts it) */
    p_u32 hz;                  /* PWM frequency */
    const char *msg;           /* why it is disabled (NULL = enabled) */
    float batt_v;              /* battery voltage for the duty compensation */
    p_bool batt_ok;
} ce_dcm;

/* TwoPinDcMotor(disablePin): starts disabled ("init") */
void ce_dcm_init(ce_dcm *m);
/* resetDcHardwareForUnitTest: clears the started latch (and the rest, like ce_dcm_init) */
void ce_dcm_reset_for_test(ce_dcm *m);
/* TwoPinDcMotor::configure and setType: which pins are PWM (the others are on/off) */
void ce_dcm_configure(ce_dcm *m, p_bool pwm_enable, p_bool pwm_dir1, p_bool pwm_dir2,
                      p_bool inverted);
void ce_dcm_set_type(ce_dcm *m, int type);
/* DcHardware::start for the motor: pin roles, type, frequency (clamped to >= 100 Hz).
 * Like rusEFI it runs once: after the first call (even a failed one) it returns 0 at once
 * and touches nothing, so a live tune change of pins, type, frequency or inversion is
 * ignored until a restart (rusEFI: "actually implement stop()").
 * Returns 0, or -1 when `hz` is above CE_ETB_HW_MAX_HZ (rusEFI: criticalError,
 * "Electronic throttle frequency too high"); the motor then stays disabled. */
int  ce_dcm_start(ce_dcm *m, p_bool two_wires, p_bool inverted, p_u32 hz);
/* the battery voltage used by the next ce_dcm_set(); not ok = 14 V */
void ce_dcm_set_batt(ce_dcm *m, float volts, p_bool ok);
/* TwoPinDcMotor::set: duty -1 .. +1. Returns P_TRUE on a fault (this motor has no fault
 * detection, always P_FALSE). */
p_bool ce_dcm_set(ce_dcm *m, float duty);
float  ce_dcm_get(const ce_dcm *m);
p_bool ce_dcm_is_open_direction(const ce_dcm *m);
void   ce_dcm_enable(ce_dcm *m);
void   ce_dcm_disable(ce_dcm *m, const char *msg);

/* what the platform must drive on pin 0..2: PWM duty 0..1 for a PWM pin, 0 or 1 for a
 * plain pin (duty above 0.5) */
float  ce_dcm_out(const ce_dcm *m, int pin);
p_bool ce_dcm_disable_pin(const ce_dcm *m);
/* Set three ce_pwm channels from the motor (hz 0 on plain pins). Not the disable pin. */
void   ce_dcm_apply_pwm(const ce_dcm *m, ce_pwm *pwm, int ch_enable, int ch_dir1,
                        int ch_dir2, p_u32 now);

P_END_DECLS

#endif
