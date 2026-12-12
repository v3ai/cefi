/* ce_tadc.h - trigger input from an ADC-sampled VR sensor: the software comparator
 * (universal C).
 * Translated from rusEFI firmware/hw_layer/digital_input/trigger/trigger_input_adc.{h,cpp}
 * (TriggerAdcDetector) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * A variable-reluctance sensor gives a small signal at cranking speed that a digital
 * input's Schmitt trigger does not see. This detector samples the sensor with the fast
 * ADC, keeps an adaptive threshold at the average of the signal (an integrator) and
 * reports an edge when the signal crosses it. At speed the signal is large and clean:
 * the detector switches the pin to a digital edge interrupt (ADC mode -> EXTI mode)
 * and back when the signal weakens again.
 *
 * The algorithm is hardware independent: the platform feeds it ADC samples
 * (ce_tadc_analog, at 1 / gpt_period_us rate, in ADC mode) and pin edges (ce_tadc_digital,
 * in EXTI mode), and gives it two callbacks: on_edge, which is the trigger input (rusEFI
 * onTriggerChanged -> hwHandleShaftSignal) and on_mode, which switches the pin between
 * analog and edge-interrupt mode (setTriggerAdcMode). Time is p_u32 microseconds.
 *
 * Deviations from rusEFI: the compile-time constants (GPT_FREQ_FAST, GPT_PERIOD_FAST,
 * ADC_MAX_VALUE, adcVcc, the divider coefficient) are in ce_tadc_cfg; the integrator is
 * saturated at +-2^30 (rusEFI's int would overflow, undefined behaviour, after about
 * 5 s at 100 kHz without a transition: far beyond what keeps the threshold in its
 * clamp anyway); the debug LED, the ADC dump buffer and the pin set-up
 * (adcTriggerTurnOnInputPin, getAdcChannelForTrigger) are the platform's.
 */
#ifndef CE_TADC_H
#define CE_TADC_H

#include "port.h"

P_BEGIN_DECLS

/* triggerAdcMode_t */
#define CE_TADC_NONE 0
#define CE_TADC_ADC  1
#define CE_TADC_EXTI 2

/* what rusEFI has as compile-time constants, its engineConfiguration->adcVcc and the
   hard-coded divider; defaults are rusEFI's unit-test build (GPT_FREQ_FAST 100000,
   GPT_PERIOD_FAST 10: one sample per 100 us) */
typedef struct ce_tadc_cfg {
    float divider;                /* triggerInputDividerCoefficient: 1.52 (4.7k||5.1k + 4.7k) */
    float adc_vcc;                /* engineConfiguration->adcVcc, volts: 3.3 */
    float adc_max;                /* ADC_MAX_VALUE: 4095 */
    p_u32 gpt_freq;               /* GPT_FREQ_FAST: 100000 */
    p_u32 gpt_period;             /* GPT_PERIOD_FAST: 10; sample rate = freq / period */
    int min_per_tooth;            /* minNumAdcMeasurementsPerTooth: 10 */
    float i_term_coef;            /* triggerAdcITermCoef: 1600 */
    float i_term_min;             /* triggerAdcITermMin: 3.125e-8 (rpm 25) */
    int cooldown;                 /* transitionCooldown: 5 samples */
} ce_tadc_cfg;

/* rusEFI's values */
void ce_tadc_cfg_default(ce_tadc_cfg *c);

typedef void (*ce_tadc_edge_fn)(void *ctx, p_u32 stamp_us, int primary, int rising);
typedef void (*ce_tadc_mode_fn)(void *ctx, int mode);

typedef struct ce_tadc {
    ce_tadc_cfg cfg;
    ce_tadc_edge_fn on_edge;      /* onTriggerChanged */
    ce_tadc_mode_fn on_mode;      /* setTriggerAdcMode's pin switch; may be 0 */
    void *ctx;

    /* the thresholds, in ADC counts */
    int default_threshold, min_threshold, max_threshold;     /* adcDefaultThreshold, ... */
    int switch_low, switch_high;  /* switchingThresholdLow / High */
    int delta_cnt_low, delta_cnt_high;   /* DELTA_THRESHOLD_CNT_LOW / HIGH */
    p_u32 min_stable_us;          /* minDeltaTimeForStableAdcDetectionNt */
    p_u32 stamp_correction_us;    /* stampCorrectionForAdc */
    int analog_to_digital_cnt, digital_to_analog_cnt;

    int mode;                     /* curAdcMode */
    float threshold;              /* adcThreshold */
    float i_term;                 /* triggerAdcITerm */
    int switching_cnt, switching_teeth_cnt;
    int prev_value;               /* 0 = not set, 1 / -1 = above / below the threshold */
    p_u32 prev_stamp;
    p_bool weak;                  /* isSignalWeak */
    int zero_threshold;
    int min_delta_weak, min_delta_strong;   /* minDeltaThreshold{Weak,Strong}Signal */
    int cnt_pos, cnt_neg;         /* minDeltaThresholdCntPos / Neg */
    int integral_sum;
    int cooldown_cnt;             /* transitionCooldownCnt */
    int mode_switches;            /* modeSwitchCnt */
} ce_tadc;

/* TriggerAdcDetector::init (and reset). The mode starts at CE_TADC_NONE: call
   ce_tadc_set_mode(CE_TADC_ADC) to start, as adcTriggerTurnOnInputPin does. */
void ce_tadc_init(ce_tadc *d, const ce_tadc_cfg *cfg, ce_tadc_edge_fn on_edge,
                  ce_tadc_mode_fn on_mode, void *ctx);
void ce_tadc_reset(ce_tadc *d);
/* setTriggerAdcMode */
void ce_tadc_set_mode(ce_tadc *d, int mode);
/* setWeakSignal: forces the weak / strong signal state (the unit test turns the weak
   signal detector off) */
void ce_tadc_set_weak(ce_tadc *d, p_bool weak);
/* an edge interrupt in EXTI mode (digitalCallback) */
void ce_tadc_digital(ce_tadc *d, p_u32 stamp_us, p_bool primary, p_bool rise);
/* an ADC sample in ADC mode (analogCallback): value in ADC counts, 0..adc_max */
void ce_tadc_analog(ce_tadc *d, p_u32 stamp_us, unsigned value);

/* getTriggerAdcMode / getTriggerAdcThreshold / getTriggerAdcModeCnt */
int   ce_tadc_get_mode(const ce_tadc *d);
float ce_tadc_get_threshold(const ce_tadc *d);
int   ce_tadc_get_mode_cnt(const ce_tadc *d);

P_END_DECLS

#endif /* CE_TADC_H */
