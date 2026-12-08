/* ce_vrpwm.c - VR conditioner threshold PWM against rpm (universal C). See ce_vrpwm.h.
 * Translated from rusEFI firmware/controllers/sensors/vr_pwm.cpp and
 * util/containers/table_helper.h (setRpmBin, setLinearCurve) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include <string.h>
#include "ce_vrpwm.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

#define DEFAULT_RPM_AXIS_HIGH_VALUE 7000.0f

/* rusEFI: efiRound(value, precision) = roundf(value / precision) * precision */
static float efi_round(float v, float precision)
{
    float a = (float)ce_f2i_round(v / precision);
    return a * precision;
}

void ce_vrpwm_defaults(ce_vrpwm_cfg *c)
{
    int i, k;
    float step, v;

    memset(c, 0, sizeof(*c));
    c->supply_v = 3.3f;
    for (k = 0; k < CE_VR_COUNT; k++) {
        ce_vr_curve *r = &c->vr[k];
        /* setRpmTableBin: setRpmBin(array, 6, 800, DEFAULT_RPM_AXIS_HIGH_VALUE). The
           first cell is idle - 150; the step is rounded to 50 and loses 150 */
        r->rpm[0] = 800.0f - 150.0f;
        step = efi_round((DEFAULT_RPM_AXIS_HIGH_VALUE - 800.0f) / (float)(CE_VR_POINTS - 2), 50.0f)
               - 150.0f;
        for (i = 1; i < CE_VR_POINTS - 1; i++)
            r->rpm[i] = 800.0f + (float)ce_f2i(step) * (float)(i - 1);
        r->rpm[CE_VR_POINTS - 1] = DEFAULT_RPM_AXIS_HIGH_VALUE;
        /* setLinearCurve(values, 0.6, 1.2, 0.1) */
        for (i = 0; i < CE_VR_POINTS; i++) {
            v = ce_fx_interp_line(0.0f, 0.6f, (float)(CE_VR_POINTS - 1), 1.2f, (float)i);
            r->volts[i] = efi_round(v, 0.1f);
        }
    }
}

void ce_vrpwm_set_bytes(ce_vr_curve *v, const p_u8 *rpm_bytes, const p_u8 *volt_bytes)
{
    int i;
    for (i = 0; i < CE_VR_POINTS; i++) {
        v->rpm[i] = (float)rpm_bytes[i] * 50.0f;
        v->volts[i] = (float)volt_bytes[i] * 0.01f;
    }
}

float ce_vrpwm_duty(const ce_vrpwm_cfg *c, int index, float rpm)
{
    const ce_vr_curve *v;
    float threshold, input_v;

    if (index < 0 || index >= CE_VR_COUNT || !c->vr[index].enabled)
        return -1.0f;
    v = &c->vr[index];
    threshold = ce_fx_interp(v->rpm, v->volts, CE_VR_POINTS, rpm);
    /* 0v   threshold voltage = 3.3v output from mcu = 100% duty
       2.5v threshold voltage = 0v   output from mcu = 0% duty */
    input_v = ce_fx_interp_clamped(0.0f, 3.3f, 2.5f, 0.0f, threshold);
    return input_v / c->supply_v;
}
