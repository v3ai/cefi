/* ce_vrpwm.c - VR conditioner threshold PWM against rpm (universal C). See ce_vrpwm.h.
 * Translated from rusEFI firmware/controllers/sensors/vr_pwm.cpp (updateVrThresholdPwm) at
 * 4185dc5, (C) rusEFI contributors, GPL v3. setDefaultVrThresholds is ce_p2_trigio_defaults. */
#include "ce_vrpwm.h"
#include "ce_cfg.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

float ce_vrpwm_duty(const ce_cfg *c, float supply_v, int index, float rpm)
{
    const ce_t_U08 *rb, *vb;
    float bins[CE_VR_POINTS], vals[CE_VR_POINTS];
    float threshold, input_v;
    int i;

    if (index == 0) {
        if (c->vrThreshold1_pin == 0)
            return -1.0f;
        rb = c->vrThreshold1_rpmBins;
        vb = c->vrThreshold1_values;
    } else if (index == 1) {
        if (c->vrThreshold2_pin == 0)
            return -1.0f;
        rb = c->vrThreshold2_rpmBins;
        vb = c->vrThreshold2_values;
    } else {
        return -1.0f;
    }
    for (i = 0; i < CE_VR_POINTS; i++) {         /* the curve's 6 points, in rpm and volts */
        bins[i] = (float)rb[i] * 50.0f;
        vals[i] = (float)vb[i] * 0.01f;
    }
    threshold = ce_fx_interp(bins, vals, CE_VR_POINTS, rpm);
    /* 0v   threshold voltage = 3.3v output from mcu = 100% duty
       2.5v threshold voltage = 0v   output from mcu = 0% duty */
    input_v = ce_fx_interp_clamped(0.0f, 3.3f, 2.5f, 0.0f, threshold);
    return input_v / supply_v;
}
