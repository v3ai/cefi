/* ce_tcomp.c - the comparator trigger input's adaptive hysteresis (universal C).
 * See ce_tcomp.h. Translated from rusEFI
 * firmware/hw_layer/digital_input/trigger/trigger_input_comp.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include <string.h>
#include "ce_tcomp.h"
#include "ce_cfg.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

#define VOLTAGE_1_BYTE_PACKING_DIV 0.02f
#define MAX_DAC 255.0f                  /* 8-bit DAC */

void ce_tcomp_cfg_default(ce_tcomp_cfg *c)
{
    /* rusEFI's defaults are all 0 (a default tune has no comparator set-up); the values
       below are cefi's choice, a usable set-up, not rusEFI's. adaptive is rusEFI's: off
       (EFI_TRIGGER_COMP_ADAPTIVE_HYSTERESIS is not defined in the boards it ships). */
    memset(c, 0, sizeof(*c));
    c->center_volt = 125u;              /* 2.5 V */
    c->hyst_min = 1u;                   /* 20 mV */
    c->hyst_max = 15u;                  /* 300 mV */
    c->sat_rpm_div50 = 60u;             /* 3000 rpm */
    c->adc_vcc = 3.3f;
    c->shape_size = 116;
    c->adaptive = P_FALSE;
}

void ce_tcomp_cfg_tune(ce_tcomp_cfg *k, const ce_cfg *c)
{
    k->center_volt = (unsigned)c->triggerCompCenterVolt;
    k->hyst_min = (unsigned)c->triggerCompHystMin;
    k->hyst_max = (unsigned)c->triggerCompHystMax;
    k->sat_rpm_div50 = (unsigned)c->triggerCompSensorSatRpm;
}

int ce_tcomp_dac_value(const ce_tcomp_cfg *c, unsigned volt_counts)
{
    /* rusEFI: (int)efiRound(maxDacValue * voltage * VOLTAGE_1_BYTE_PACKING_DIV / adcVcc, 1) */
    if (c->adc_vcc < 0.001f)
        return 0;
    return ce_f2i_round((MAX_DAC * (float)volt_counts * VOLTAGE_1_BYTE_PACKING_DIV) / c->adc_vcc);
}

int ce_tcomp_start(ce_tcomp *c, const ce_tcomp_cfg *cfg, p_u32 now_us)
{
    float sat_rpm, duration_us;

    memset(c, 0, sizeof(*c));
    c->cfg = *cfg;
    c->centered_dac = ce_tcomp_dac_value(cfg, cfg->center_volt);   /* usually 2.5V */
    c->hyst_min = ce_tcomp_dac_value(cfg, cfg->hyst_min);          /* usually ~20mV */
    c->hyst_max = ce_tcomp_dac_value(cfg, cfg->hyst_max);          /* usually ~300mV */
    c->hyst_delta = c->hyst_min;
    /* 20 rpm (60_2) = 1000*60/((2*60)*20) = 25 ms for 1 tooth event */
    sat_rpm = (float)cfg->sat_rpm_div50 * 50.0f;
    c->period_events = cfg->shape_size;                /* = 116 for "60-2" trigger wheel */
    if (sat_rpm > 0.0f && c->period_events > 0) {
        duration_us = (60.0f * 1000000.0f) / sat_rpm / (float)c->period_events;
        c->sat_freq = 1.0f / duration_us;
    } else {
        c->sat_freq = 0.0f;             /* Deviation: rusEFI divides by the rpm */
    }
    /* Deviation: rusEFI's prevNt starts at 0, so its first adaptive update measures since
       boot; here it measures since the start, which is what the code intends */
    c->prev_us = now_us;
    return c->centered_dac;
}

/* We want to interpolate between min and max depending on the signal level (adaptive
   hysteresis). But we don't want to measure the signal amplitude directly, so we
   estimate it by measuring the signal frequency: for VR sensors, the amplitude is
   inversely proportional to the tooth's 'time-width'. We find it by dividing the total
   time by the teeth count, and use the reciprocal value as signal frequency!
   rusEFI: setHysteresis */
static int hysteresis(ce_tcomp *c, int sign, p_u32 now_us)
{
    /* update the hysteresis threshold, but not for every tooth */
    if (c->cfg.adaptive && c->tooth_cnt++ > c->period_events) {
        p_u32 dt = now_us - c->prev_us;
        if (dt != 0u) {                 /* Deviation: rusEFI would divide by zero */
            c->cur_freq = (float)c->tooth_cnt / (float)dt;
            c->hyst_delta = ce_f2i_round(ce_fx_interp_clamped(0.0f, (float)c->hyst_min,
                                c->sat_freq, (float)c->hyst_max, c->cur_freq));
            c->tooth_cnt = 0;
            c->prev_us = now_us;
        }
    }
    return c->centered_dac + c->hyst_delta * sign;
}

int ce_tcomp_edge(ce_tcomp *c, p_bool rising, p_u32 now_us)
{
    /* shift the threshold down a little bit after a rise, up after a fall, to avoid
       false-triggering (threshold hysteresis) */
    return hysteresis(c, rising ? -1 : 1, now_us);
}
