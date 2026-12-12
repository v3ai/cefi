/* ce_tcomp.h - trigger input from a hardware comparator with a DAC threshold: the adaptive
 * hysteresis (universal C).
 * Translated from rusEFI firmware/hw_layer/digital_input/trigger/trigger_input_comp.cpp
 * (setHysteresis, comp_shaft_callback, getDacValue, startTriggerInputPins) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Some boards (rusEFI's kinetis and cypress ports, a VR sensor straight into the
 * MCU's comparator) compare the sensor against a DAC level: the "centre" level plus or
 * minus a hysteresis. After a rising edge the threshold is moved a little down, after a
 * falling edge a little up, so noise on the edge does not trigger twice. A VR sensor's
 * amplitude grows with speed, and so does the noise it can carry: the hysteresis is
 * adaptive: between a minimum and a maximum, in proportion to the tooth frequency
 * (up to the "saturation" rpm where the sensor's amplitude stops growing).
 *
 * The algorithm is hardware independent. The platform programs the DAC with the value
 * returned by ce_tcomp_edge() after each comparator interrupt and feeds the edge to the
 * trigger itself (hwHandleShaftSignal in rusEFI). Time is p_u32 microseconds.
 *
 * Deviations from rusEFI: the tooth frequency is in teeth per microsecond (rusEFI per
 * efitick; the interpolation is between the same two frequencies, scaled alike, so the
 * result is the same); the adaptive hysteresis is a setting here (rusEFI: the
 * EFI_TRIGGER_COMP_ADAPTIVE_HYSTERESIS compile-time option, off in every board it
 * ships); a zero saturation rpm gives the maximum hysteresis (rusEFI divides by it);
 * the DAC and comparator driver calls, and the console print-outs, are the platform's.
 */
#ifndef CE_TCOMP_H
#define CE_TCOMP_H

#include "port.h"

P_BEGIN_DECLS

/* The tune's settings (rusEFI engineConfiguration, uint8_t with 0.02 V steps unless noted) */
typedef struct ce_tcomp_cfg {
    unsigned center_volt;         /* triggerCompCenterVolt, counts of 0.02 V (rusEFI default 0) */
    unsigned hyst_min;            /* triggerCompHystMin, counts of 0.02 V */
    unsigned hyst_max;            /* triggerCompHystMax, counts of 0.02 V */
    unsigned sat_rpm_div50;       /* triggerCompSensorSatRpm, counts of 50 rpm */
    float adc_vcc;                /* adcVcc, volts: the DAC's reference */
    int shape_size;               /* triggerShape.getSize(): edges per trigger cycle (116 for 60-2) */
    p_bool adaptive;              /* EFI_TRIGGER_COMP_ADAPTIVE_HYSTERESIS */
} ce_tcomp_cfg;

struct ce_cfg;
/* the four settings of the tune (triggerCompCenterVolt, triggerCompHystMin, triggerCompHystMax,
   triggerCompSensorSatRpm: bytes of 0.02 V and of 50 rpm, page 2 area trigio); what is not the tune's
   (the DAC reference, the shape's edge count, the adaptive switch) is the board's and keeps its value */
void ce_tcomp_cfg_tune(ce_tcomp_cfg *k, const struct ce_cfg *c);

/* rusEFI's defaults are all 0 (no comparator set-up in a default tune). This gives rusEFI's
   adaptive = off, and, as cefi's own choice (not rusEFI's), a usable set-up: adcVcc 3.3 V,
   centre 2.5 V, hysteresis 20 .. 300 mV, saturation 3000 rpm, 116 events per cycle. */
void ce_tcomp_cfg_default(ce_tcomp_cfg *c);

typedef struct ce_tcomp {
    ce_tcomp_cfg cfg;
    int centered_dac;             /* centeredDacValue */
    int hyst_min, hyst_max;       /* dacHysteresisMin / Max, DAC counts */
    int hyst_delta;               /* dacHysteresisDelta */
    int period_events;            /* hystUpdatePeriodNumEvents */
    int tooth_cnt;                /* toothCnt */
    p_u32 prev_us;                /* prevNt */
    float cur_freq;               /* curVrFreqNt, teeth per us */
    float sat_freq;               /* saturatedVrFreqNt, teeth per us */
} ce_tcomp;

/* getDacValue: the DAC count (8 bit) of a setting in 0.02 V counts */
int ce_tcomp_dac_value(const ce_tcomp_cfg *c, unsigned volt_counts);

/* startTriggerInputPins: works out the DAC levels; returns the first DAC value to
   program (the centre) */
int ce_tcomp_start(ce_tcomp *c, const ce_tcomp_cfg *cfg, p_u32 now_us);
/* comp_shaft_callback: a comparator edge. Returns the DAC value to program: the centre
   minus the hysteresis after a rising edge, plus it after a falling one. */
int ce_tcomp_edge(ce_tcomp *c, p_bool rising, p_u32 now_us);

P_END_DECLS

#endif /* CE_TCOMP_H */
