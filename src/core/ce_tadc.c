/* ce_tadc.c - the ADC-sampled VR trigger input detector (universal C). See ce_tadc.h.
 * Translated from rusEFI firmware/hw_layer/digital_input/trigger/trigger_input_adc.cpp
 * at 4185dc5, (C) rusEFI contributors, GPL v3. Comments marked "rusEFI:" name the C++
 * they stand for. Deviations: see ce_tadc.h. */
#include <string.h>
#include "ce_tadc.h"
#include "ce_fmath.h"

#define INT_LIMIT 1073741824L           /* the integrator's saturation, see ce_tadc.h */

void ce_tadc_cfg_default(ce_tadc_cfg *c)
{
    c->divider = 1.52f;
    c->adc_vcc = 3.3f;
    c->adc_max = 4095.0f;
    c->gpt_freq = 100000UL;
    c->gpt_period = 10UL;
    c->min_per_tooth = 10;
    c->i_term_coef = 1600.0f;
    c->i_term_min = 3.125e-8f;
    c->cooldown = 5;
}

/* rusEFI: triggerVoltsToAdcDivided(volts) =
   static_cast<triggerAdcSample_t>(voltsToAdc(volts) / triggerInputDividerCoefficient) */
static int volts_to_adc_divided(const ce_tadc_cfg *c, float volts)
{
    return (int)ce_f2u((volts * (c->adc_max / c->adc_vcc)) / c->divider);
}

void ce_tadc_reset(ce_tadc *d)
{
    /* rusEFI: TriggerAdcDetector::reset */
    d->switching_cnt = 0;
    d->switching_teeth_cnt = 0;
    /* when the strong signal becomes weak, we want to ignore the increased noise
       so we create a dead-zone between the pos. and neg. thresholds */
    d->zero_threshold = d->min_delta_weak / 2;
    d->i_term = d->cfg.i_term_min;
    d->threshold = (float)d->default_threshold;
    d->weak = P_TRUE;
    d->integral_sum = 0;
    d->cooldown_cnt = 0;
    d->cnt_pos = 0;
    d->cnt_neg = 0;
    d->prev_value = 0;                  /* not set */
    d->prev_stamp = 0u;
}

void ce_tadc_init(ce_tadc *d, const ce_tadc_cfg *cfg, ce_tadc_edge_fn on_edge,
                  ce_tadc_mode_fn on_mode, void *ctx)
{
    int delta;

    memset(d, 0, sizeof(*d));
    d->cfg = *cfg;
    /* deviation: a zero timer frequency or period would divide by zero; fall back to
       rusEFI's defaults (100 kHz, 10 ticks) */
    if (d->cfg.gpt_freq == 0UL)
        d->cfg.gpt_freq = 100000UL;
    if (d->cfg.gpt_period == 0UL)
        d->cfg.gpt_period = 10UL;
    cfg = &d->cfg;
    d->on_edge = on_edge;
    d->on_mode = on_mode;
    d->ctx = ctx;
    d->mode = CE_TADC_NONE;
    /* rusEFI: TriggerAdcDetector::init */
    /* we need to make at least minNumAdcMeasurementsPerTooth for 1 tooth (i.e. between
       two consequent events): for 60-2 wheel, 10 measurements: 500 RPM */
    d->min_stable_us = (p_u32)((1000000UL * (p_u64)(unsigned)cfg->min_per_tooth *
                                cfg->gpt_period) / cfg->gpt_freq);
    /* we assume that the transition occurs somewhere in the middle of the measurement
       period, so we take the half of it */
    d->stamp_correction_us = (p_u32)((1000000UL * (p_u64)cfg->gpt_period / cfg->gpt_freq) / 2u);
    d->analog_to_digital_cnt = 4;
    d->digital_to_analog_cnt = 4;
    /* used to filter out low signals */
    d->min_delta_weak = volts_to_adc_divided(cfg, 0.05f);      /* 50mV */
    /* we need to shift the default threshold even for strong signals because of the
       possible loss of the first tooth (after the sync) */
    d->min_delta_strong = volts_to_adc_divided(cfg, 0.04f);    /* rusEFI's comment says 5mV */
    delta = volts_to_adc_divided(cfg, 0.25f);
    d->default_threshold = volts_to_adc_divided(cfg, 2.5f);    /* VREF1 on Hellen boards */
    d->min_threshold = d->default_threshold - delta;
    d->max_threshold = d->default_threshold + delta;
    /* these thresholds allow to switch from ADC mode to EXTI mode, indicating the
       clamping of the signal; they should exceed the MCU schmitt trigger thresholds
       (usually 0.3*Vdd and 0.7*Vdd) */
    d->switch_low = volts_to_adc_divided(cfg, 1.0f);           /* 0.2*Vdd */
    d->switch_high = volts_to_adc_divided(cfg, 4.0f);          /* 0.8*Vdd */
    d->delta_cnt_low = (int)(cfg->gpt_freq / cfg->gpt_period / 32u);    /* ~1/32 second */
    d->delta_cnt_high = (int)(cfg->gpt_freq / cfg->gpt_period / 4u);    /* ~1/4 second */
    d->mode_switches = 0;
    ce_tadc_reset(d);
}

void ce_tadc_set_mode(ce_tadc *d, int mode)
{
    /* rusEFI: setTriggerAdcMode (the pin mode switch is the platform's on_mode) */
    d->mode = mode;
    d->mode_switches++;
    if (d->on_mode != 0)
        d->on_mode(d->ctx, mode);
}

void ce_tadc_set_weak(ce_tadc *d, p_bool weak)
{
    d->weak = weak;
    if (!d->weak) {
        d->cnt_pos = d->cnt_neg = d->delta_cnt_low;
    } else {
        d->cnt_pos = d->cnt_neg = 0;
    }
}

static void changed(ce_tadc *d, p_u32 stamp, int primary, int rising)
{
    if (d->on_edge != 0)
        d->on_edge(d->ctx, stamp, primary, rising);
}

void ce_tadc_digital(ce_tadc *d, p_u32 stamp, p_bool primary, p_bool rise)
{
    if (d->mode != CE_TADC_EXTI)
        return;
    changed(d, stamp, primary ? 1 : 0, rise ? 1 : 0);
    if (stamp - d->prev_stamp > d->min_stable_us) {
        d->switching_cnt++;
    } else {
        d->switching_cnt = 0;
        d->switching_teeth_cnt = 0;
    }
    if (d->switching_cnt >= d->digital_to_analog_cnt) {
        d->switching_cnt = 0;
        /* we need at least 3 wide teeth to be certain!
           we don't want to confuse them with a sync.gap */
        if (d->switching_teeth_cnt++ > 3) {
            d->switching_teeth_cnt = 0;
            d->prev_value = rise ? 1 : -1;
            ce_tadc_set_mode(d, CE_TADC_ADC);
        }
    }
    d->prev_stamp = stamp;
}

void ce_tadc_analog(ce_tadc *d, p_u32 stamp, unsigned value)
{
    int delta, a_delta;

    if (d->mode != CE_TADC_ADC)
        return;
    /* deviation: (int)value is implementation-defined above INT_MAX; no real ADC exceeds
       16 bits */
    if (value > 65535u)
        value = 65535u;
    /* <1V or >4V? */
    if ((int)value >= d->switch_high || (int)value <= d->switch_low) {
        d->switching_cnt++;
    } else {
        d->switching_cnt = d->switching_cnt - 1 > 0 ? d->switching_cnt - 1 : 0;
    }
    delta = (int)ce_f2i((float)value - d->threshold);
    a_delta = delta < 0 ? -delta : delta;
    if (d->weak) {
        /* todo (rusEFI): detect if the sensor is disconnected (where the signal is
           always near 'ADC_MAX_VALUE') */
        /* filter out low signals (noise) */
        if (delta >= d->min_delta_weak)
            d->cnt_pos++;
        if (delta <= -d->min_delta_weak)
            d->cnt_neg++;
    } else {
        /* we just had a strong signal, let's reset the counter */
        if (delta >= d->min_delta_weak)
            d->cnt_pos = d->delta_cnt_high;
        if (delta <= -d->min_delta_weak)
            d->cnt_neg = d->delta_cnt_high;
        d->cnt_pos--;
        d->cnt_neg--;
        /* we haven't seen the strong signal (pos or neg) for too long, maybe it's lost
           or too weak? */
        if (d->cnt_pos <= 0 || d->cnt_neg <= 0) {
            ce_tadc_reset(d);          /* reset to the weak signal mode */
            return;
        }
    }

    /* the threshold should always correspond to the averaged signal; we use a simple
       I-regulator to move the threshold. Deviation: the sum is saturated (ce_tadc.h). */
    d->integral_sum += delta;
    if (d->integral_sum > INT_LIMIT)
        d->integral_sum = (int)INT_LIMIT;
    if (d->integral_sum < -INT_LIMIT)
        d->integral_sum = (int)-INT_LIMIT;
    d->threshold += (float)d->integral_sum * d->i_term;
    /* limit the threshold for safety */
    d->threshold = ce_fmax(ce_fmin(d->threshold, (float)d->max_threshold), (float)d->min_threshold);

    /* now to the transition part... First, we need a cooldown to pre-filter the
       transition noise */
    if (d->cooldown_cnt-- < 0)
        d->cooldown_cnt = 0;

    /* we need at least 2 different measurements to detect a transition */
    if (d->prev_value == 0) {
        /* we can take the measurement only from outside the dead-zone */
        if (a_delta > d->min_delta_weak) {
            d->prev_value = delta > 0 ? 1 : -1;
        } else {
            return;
        }
    }

    if (d->weak) {
        if (d->cnt_pos >= d->delta_cnt_low && d->cnt_neg >= d->delta_cnt_low) {
            /* ok, now we have a legit strong signal, let's restore the threshold */
            d->weak = P_FALSE;
            d->integral_sum = 0;
            d->zero_threshold = d->min_delta_strong;
        } else {
            return;                    /* we cannot trust the weak signal! */
        }
    }

    if (d->cooldown_cnt <= 0) {
        int transition;
        /* detect the edge */
        if (delta > d->zero_threshold && d->prev_value == -1) {
            transition = 1;            /* a rising transition found! */
        } else if (delta <= -d->zero_threshold && d->prev_value == 1) {
            transition = -1;           /* a falling transition found! */
        } else {
            return;                    /* both are positive/negative/zero: not interested! */
        }
        changed(d, stamp - d->stamp_correction_us, 1, transition == 1);
        /* let's skip some nearest possible measurements:
           the transition cannot be SO fast, but the jitter can! */
        d->cooldown_cnt = d->cfg.cooldown;
        /* it should not accumulate too much */
        d->integral_sum = 0;
        d->prev_value = transition;
    }

    if (d->switching_cnt >= d->analog_to_digital_cnt) {
        d->switching_cnt = 0;
        /* we need at least 3 high-signal teeth to be certain! */
        if (d->switching_teeth_cnt++ > 3) {
            d->switching_teeth_cnt = 0;
            ce_tadc_set_mode(d, CE_TADC_EXTI);
            /* we don't want to loose the signal on return */
            d->cnt_pos = d->delta_cnt_high;
            d->cnt_neg = d->delta_cnt_high;
            /* we want to reset the thresholds on return */
            d->zero_threshold = d->min_delta_strong;
            d->threshold = (float)d->default_threshold;
            /* reset integrator */
            d->i_term = d->cfg.i_term_min;
            d->integral_sum = 0;
            d->cooldown_cnt = 0;
            return;
        }
    } else {
        /* we don't see "big teeth" anymore */
        d->switching_teeth_cnt = 0;
    }
    d->prev_stamp = stamp;
}

int ce_tadc_get_mode(const ce_tadc *d)
{
    return d->mode;
}

float ce_tadc_get_threshold(const ce_tadc *d)
{
    return d->threshold;
}

int ce_tadc_get_mode_cnt(const ce_tadc *d)
{
    return d->mode_switches;
}
