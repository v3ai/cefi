/* ce_vrpwm.h - VR conditioner threshold PWM against rpm (universal C).
 * Translated from rusEFI firmware/controllers/sensors/vr_pwm.cpp (updateVrThresholdPwm,
 * setDefaultVrThresholds) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * The variable-reluctance sensor conditioner chips on the Hellen, uaEFI and alphax boards
 * (MAX9924, LM1815, ...) have an adaptive detection threshold that the ECU programs by
 * a filtered PWM output: the sensor's amplitude grows with rpm, so the threshold does
 * too. Each of VR_THRESHOLD_COUNT (2) outputs has a curve of 6 (rpm, volts) points; the
 * volts are the conditioner's threshold voltage, 0 .. 2.5 V. The PWM duty that gives
 * it is worked out here (the PWM runs at 10 kHz, a hardware timer: the platform's).
 *
 *   threshold 0 V   = 3.3 V from the MCU = 100 % duty (of a 3.3 V supply)
 *   threshold 2.5 V = 0 V from the MCU   =   0 % duty
 *
 * Deviation from rusEFI: none in the arithmetic; the pin, the PWM and the 10 kHz start-up
 * are the platform's.
 */
#ifndef CE_VRPWM_H
#define CE_VRPWM_H

#include "port.h"

P_BEGIN_DECLS

#define CE_VR_COUNT        2       /* VR_THRESHOLD_COUNT */
#define CE_VR_POINTS       6       /* the curve length of vr_threshold_s */
#define CE_VR_PWM_HZ       10000   /* startSimplePwmHard's frequency */

struct ce_cfg;

/* The curves are the tune's (page 2, area trigio): vrThreshold1_rpmBins / _values / _pin and the same for 2,
   vr_threshold_s: rpm in steps of 50, volts in steps of 0.01, and the output pin (0 = none: "pin valid" is
   isBrainPinValid). The defaults are rusEFI's setDefaultVrThresholds, ce_p2_trigio_defaults. */

/* updateVrThresholdPwm(rpm, index): the PWM duty (0..1) for output `index` at `rpm`, read from the
   tune in place; supply_v is the board's VR_SUPPLY_VOLTAGE (3.3, 5 on Proteus); -1 when the output has
   no pin (rusEFI returns without touching the PWM) */
float ce_vrpwm_duty(const struct ce_cfg *c, float supply_v, int index, float rpm);

P_END_DECLS

#endif /* CE_VRPWM_H */
