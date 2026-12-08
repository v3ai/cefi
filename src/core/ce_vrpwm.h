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
 * are the platform's, "pin valid" is the `enabled` flag.
 */
#ifndef CE_VRPWM_H
#define CE_VRPWM_H

#include "port.h"

P_BEGIN_DECLS

#define CE_VR_COUNT        2       /* VR_THRESHOLD_COUNT */
#define CE_VR_POINTS       6       /* the curve length of vr_threshold_s */
#define CE_VR_PWM_HZ       10000   /* startSimplePwmHard's frequency */

/* vr_threshold_s: the tune's fields are bytes (rpm in steps of 50, volts in steps of
   0.01 V); here in their units */
typedef struct ce_vr_curve {
    p_bool enabled;                /* the output pin is assigned (isBrainPinValid) */
    float rpm[CE_VR_POINTS];       /* rpmBins, rpm */
    float volts[CE_VR_POINTS];     /* values, volts */
} ce_vr_curve;

typedef struct ce_vrpwm_cfg {
    ce_vr_curve vr[CE_VR_COUNT];   /* vrThreshold[] */
    float supply_v;                /* VR_SUPPLY_VOLTAGE: 3.3, 5 on Proteus */
} ce_vrpwm_cfg;

/* setDefaultVrThresholds (+ the default supply voltage, 3.3 V); no pin is assigned:
   boards enable the outputs they have */
void ce_vrpwm_defaults(ce_vrpwm_cfg *c);
/* the tune's bytes: rpm_bytes * 50 rpm, volt_bytes * 0.01 V */
void ce_vrpwm_set_bytes(ce_vr_curve *v, const p_u8 *rpm_bytes, const p_u8 *volt_bytes);

/* updateVrThresholdPwm(rpm, index): the PWM duty (0..1) for output `index` at `rpm`;
   -1 when the output is not enabled (rusEFI returns without touching the PWM) */
float ce_vrpwm_duty(const ce_vrpwm_cfg *c, int index, float rpm);

P_END_DECLS

#endif /* CE_VRPWM_H */
