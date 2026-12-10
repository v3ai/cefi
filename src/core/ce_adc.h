/* ce_adc.h - rusEFI's ADC layer as universal C: the logical channel numbering and the
 * STM32 pin/channel map, the slow sample buffer reader, the shared low-priority
 * sampler, the off-chip ADC registry, the raw and scaled voltage getters, sensor
 * subscriptions with a low-pass filter each, and the MCU temperature, Vref and Vbat
 * math. No hardware access: the platform code (src/plat/<mcu>) fills the sample
 * buffers and calls these. See ce_adc.c for the rusEFI files. */
#ifndef CE_ADC_H
#define CE_ADC_H

#include "port.h"

/* ---- logical channels, rusEFI adc_channel_e (rusefi_hw_adc_enums.h) ---- */
#define CE_ADC_NONE         0
#define CE_ADC_N(n)         ((n) + 1)       /* CE_ADC_N(0) = EFI_ADC_0 = 1 ... */
#define CE_ADC_0            CE_ADC_N(0)     /* 0..15: PA0-PA7, PB0-PB1, PC0-PC5 */
#define CE_ADC_16           CE_ADC_N(16)    /* 16..31: the same pins behind an external mux */
#define CE_ADC_32           CE_ADC_N(32)    /* 32..39: PF3-PF10, ADC3 only */
#define CE_ADC_39           CE_ADC_N(39)
#define CE_ADC_40           CE_ADC_N(40)    /* 40..47: external ADC chips */
#define CE_ADC_47           CE_ADC_N(47)
#define CE_ADC_TOTAL        49              /* EFI_ADC_TOTAL_CHANNELS */
#define CE_ADC_ERROR        50
#define CE_ADC_ONCHIP_LAST  CE_ADC_39
#define CE_ADC_OFFCHIP_FIRST CE_ADC_40
#define CE_ADC_MAX_VALUE    4095            /* 12 bit */

p_bool ce_adc_valid(int ch);                /* isAdcChannelValid */
p_bool ce_adc_onchip(int ch);               /* isAdcChannelOnChip */
p_bool ce_adc_offchip(int ch);              /* isAdcChannelOffChip */

/* ---- STM32 pin / channel map (stm32_adc_channel_map.h, stm32_adc.cpp) ---- */
#define CE_ADC_MASK_1 1u                    /* converter bit masks: ADC1, ADC2, ADC3 */
#define CE_ADC_MASK_2 2u
#define CE_ADC_MASK_3 4u
#define CE_ADC_MAP_N  24                    /* entries: 16 common pins + 8 ADC3-only */

/* The position of hw channel ch in the regular sequence of the converter in mask
   (getStm32AdcInternalChannel): the count of earlier map entries that converter
   has; -1 if the channel is not on the converter, mask is 0 or ch is not in the map. */
int ce_adc_stm32_index(unsigned mask, int ch);
/* The hw channel at sequence position idx of one converter (getHwChannelForAdcInput),
   CE_ADC_ERROR if there is none. */
int ce_adc_stm32_channel_at(unsigned mask, unsigned idx);
/* Number of channels a converter has in the sequence. */
unsigned ce_adc_stm32_count(unsigned mask);
/* The pin of a channel: port 0 = A ... 5 = F, bit; 0 on success, -1 if the channel has
   no pin (getAdcChannelBrainPin without the off-chip part). */
int ce_adc_stm32_pin(int ch, unsigned *port, unsigned *bit);
/* The channel of a pin (getAdcChannel): CE_ADC_ERROR if the pin is not an ADC input. */
int ce_adc_stm32_from_pin(unsigned port, unsigned bit);
/* The channel number the SQR registers take for a channel on its pin (0..15 for the
   16 common pins, the ADC3-only PF pins are ADC3 IN4..IN9, IN14, IN15 per RM0090 table
   "ADC3 channels"); -1 for a channel with no pin. */
int ce_adc_hw_input(int ch);

/* ---- slow sample buffer (adc_sample_buffer.h) ---- */
/* One logical channel from a port's slow sample buffer; -1 for a channel the port does
   not sample (index is the channel minus CE_ADC_0, so NONE gives -1). */
int ce_adc_slow_read(const volatile p_u16 *samples, size_t count, int index);
/* readBatch (stm32_adc_v2.cpp): average depth rows of channels DMA samples into out[channel],
   sum / depth truncated. rusEFI: SLOW_ADC_OVERSAMPLE 8 rows of 16 channels (32 with the mux). */
#define CE_ADC_SLOW_OVERSAMPLE 8
void ce_adc_slow_average(const volatile p_u16 *dma, unsigned channels, unsigned depth, p_u16 *out);

/* ---- completion callbacks (adc_callback_utils.h) ---- */
/* A circular conversion calls back at half and at full; only the full one counts. A linear
   one has one callback and is_complete is not asked. */
p_bool ce_adc_cb_process(p_bool circular, p_bool (*is_complete)(void *ctx), void *ctx);

/* ---- shared sampler (adc_shared_sampler.h) ---- */
/* A low-priority linear DMA acquisition sharing a converter with a real-time consumer
   (the slow temperature batch against the knock window). Times are the caller's own
   unit (ms or us ticks) on a wrapping 32-bit clock. All calls from one context or under
   the port's interrupt lock. */
#define CE_ADC_SH_MAXCH    8
#define CE_ADC_SH_MAXDEPTH 16
typedef struct ce_adc_shared {
    p_u16 samples[CE_ADC_SH_MAXCH];
    p_u32 started, completed;
    p_u8  channels, depth, active, valid;
} ce_adc_shared;
/* channels 1..CE_ADC_SH_MAXCH and depth 1..CE_ADC_SH_MAXDEPTH (rusEFI's template
   parameters, with its static_assert on them: out-of-range values are clamped) */
void   ce_adc_shared_init(ce_adc_shared *s, unsigned channels, unsigned depth);
p_bool ce_adc_shared_try_start(ce_adc_shared *s, p_bool driver_ready, p_u32 now);
p_bool ce_adc_shared_active(const ce_adc_shared *s);
p_bool ce_adc_shared_timed_out(const ce_adc_shared *s, p_u32 now, p_u32 timeout);
void   ce_adc_shared_cancel(ce_adc_shared *s);   /* preempted: keeps the last complete batch */
void   ce_adc_shared_fail(ce_adc_shared *s);     /* error: the cache is invalid until the next batch */
/* the DMA buffer is depth rows of channels samples; ignored unless a batch is active */
void   ce_adc_shared_complete(ce_adc_shared *s, const volatile p_u16 *samples, p_u32 now);
/* the batch average of a channel, -1 if none, too old (age >= max_age) or from the future.
   Time is a wrapping 32-bit tick count (rusEFI uses int64): ages are taken modulo 2^32, so a
   stale batch looks fresh again after 2^32 ticks. The caller must therefore count in ms
   (wraps after 49 days, far beyond any knock hold-off) and not in 1 us ticks (71 minutes), or
   call ce_adc_shared_fail on every timeout so that the cache is invalid by then. */
int    ce_adc_shared_read(const ce_adc_shared *s, unsigned channel, p_u32 now, p_u32 max_age);

/* ---- off-chip ADC registry (adc_offchip.h) ---- */
typedef struct ce_adc_sample { int raw; float voltage; } ce_adc_sample;
typedef struct ce_adc_chip {
    /* a cached sample (no bus I/O here, it is called from the sensor loop); 0 on success */
    int (*read)(void *ctx, unsigned channel, ce_adc_sample *out);
    void *ctx;
} ce_adc_chip;
#define CE_ADC_OFF_N (CE_ADC_TOTAL - CE_ADC_OFFCHIP_FIRST)   /* 8 */
typedef struct ce_adc_off {
    const ce_adc_chip *chip[CE_ADC_OFF_N];
    p_u8  channel[CE_ADC_OFF_N];
    p_s16 pin[CE_ADC_OFF_N];                /* -1 = none; the board's own pin numbering */
} ce_adc_off;
void   ce_adc_off_reset(ce_adc_off *o);
p_bool ce_adc_off_can_register(const ce_adc_off *o, int base, unsigned count);
/* count channels from base are chip's channels 0..count-1, pins pin_base + i */
p_bool ce_adc_off_register(ce_adc_off *o, int base, const ce_adc_chip *chip, int pin_base,
                           unsigned count);
p_bool ce_adc_off_read(const ce_adc_off *o, int ch, ce_adc_sample *out);
int    ce_adc_off_pin(const ce_adc_off *o, int ch);   /* -1 if none */

/* ---- voltages (adc_inputs.cpp, adc_math.h) ---- */
typedef struct ce_adc_hub {
    const volatile p_u16 *slow;             /* the port's slow sample buffer */
    size_t slow_count;
    ce_adc_off off;
    float vcc;                              /* adcVcc: the ADC reference, volts */
    float divider;                          /* analogInputDividerCoefficient */
    p_u8  analog_bad;                       /* board's analog health (boardGetAnalogDiagnostic != OK) */
    /* optional boardGetAnalogInputDiagnostic override: 0 good, else bad */
    int (*diag)(void *ctx, int ch, float volts);
    void *diag_ctx;
} ce_adc_hub;
/* rusEFI's defaults for the two settings: vcc 3.0 V, divider 2.0 */
void  ce_adc_hub_defaults(float *vcc, float *divider);
void  ce_adc_hub_init(ce_adc_hub *h, const volatile p_u16 *slow, size_t slow_count,
                      float vcc, float divider);
/* adcRawValueToRawVoltage */
float ce_adc_raw_to_volts(const ce_adc_hub *h, int raw);
/* adcGetRawVoltage: volts at the MCU pin, 0..vcc; 0 (and *volts untouched) if the
   channel has no valid sample */
p_bool ce_adc_raw_volts(const ce_adc_hub *h, int ch, float *volts);
/* adcGetScaledVoltage: the voltage at the ECU connector */
p_bool ce_adc_scaled_volts(const ce_adc_hub *h, int ch, float *volts);
/* getAnalogInputDividerCoefficient (one tune value for every channel) */
float ce_adc_divider(const ce_adc_hub *h, int ch);

/* ---- Vref diagnostics (analogGetVrefDiagnostic): OBD codes 642 (low), 643 (high) ---- */
#define CE_ADC_DTC_VREF_LOW  642
#define CE_ADC_DTC_VREF_HIGH 643
int ce_adc_vref_diag(float vref, float vcc);        /* 0 = fine */

/* ---- subscriptions (adc_subscription.cpp) ---- */
#ifndef CE_ADC_SUBS_MAX
#define CE_ADC_SUBS_MAX 16                  /* ADC_SUBSCRIPTION_COUNT */
#endif
#define CE_ADC_SLOW_RATE 500                /* SLOW_ADC_RATE: the filters' sampling rate, Hz */
/* A second-order low-pass (rusEFI Biquad::configureLowpass, Q 0.54) */
typedef struct ce_adc_lp { float a0, a1, a2, b1, b2, z1, z2; } ce_adc_lp;
/* 0 and the filter is set if the sampling frequency is within 2.5 .. 1000 times the
   cutoff (rusEFI's checkFrequencies), else -1 and the filter is left as a pass-through */
int   ce_adc_lp_config(ce_adc_lp *f, float sampling_hz, float cutoff_hz);
float ce_adc_lp_filter(ce_adc_lp *f, float input);
void  ce_adc_lp_cook(ce_adc_lp *f, float steady_input);   /* Biquad::cookSteadyState */

typedef void (*ce_adc_post_fn)(void *sensor, float volts, p_u32 now);
typedef struct ce_adc_sub {
    void *sensor;                           /* NULL = free entry */
    ce_adc_post_fn post;
    float volts_per_adc_volt;
    float sensor_volts;                     /* before the filter */
    ce_adc_lp filter;
    int channel;
    p_u8 has_updated;
} ce_adc_sub;
typedef struct ce_adc_subs {
    ce_adc_sub e[CE_ADC_SUBS_MAX];
    float rate_hz;
    p_u32 full_errors;                      /* "too many ADC subscriptions" (rusEFI: firmwareError) */
} ce_adc_subs;
void ce_adc_subs_init(ce_adc_subs *s, float rate_hz);   /* rate: CE_ADC_SLOW_RATE */
/* SubscribeSensor: NULL for an invalid channel, a full table or an unusable cutoff; the
   same sensor again re-subscribes (an unchanged channel keeps the entry). volts_per_adc_volt
   0 takes the hub's divider. The caller owns the pin: set it to analog input when this
   returns non-NULL (not for muxed channels 16..31). */
ce_adc_sub *ce_adc_subscribe(ce_adc_subs *s, const ce_adc_hub *h, void *sensor,
                             ce_adc_post_fn post, int channel, float cutoff_hz,
                             float volts_per_adc_volt);
/* UnsubscribeSensor; returns the channel it had (CE_ADC_NONE if it was not subscribed) so
   the caller can release the pin */
int  ce_adc_unsubscribe(ce_adc_subs *s, void *sensor);
/* UnsubscribeSensor(sensor, newChannel): only if the channel changed */
int  ce_adc_unsubscribe_if_changed(ce_adc_subs *s, void *sensor, int new_channel);
void ce_adc_subs_reset_filters(ce_adc_subs *s);          /* ResetFilters */
/* UpdateSubscribers: read every subscribed channel, filter, post */
void ce_adc_subs_update(ce_adc_subs *s, const ce_adc_hub *h, p_u32 now);

/* ---- MCU temperature, Vref and Vbat (stm32_adc_v2.cpp getMcuTemperature etc.) ---- */
#define CE_ADC_MCU_OVS 4                    /* auxSensorOversample */
typedef struct ce_adc_mcu {
    p_u16 temp[CE_ADC_MCU_OVS], vref[CE_ADC_MCU_OVS], vbat[CE_ADC_MCU_OVS];
    p_u8 n, pos;
} ce_adc_mcu;
void  ce_adc_mcu_init(ce_adc_mcu *m);
void  ce_adc_mcu_push(ce_adc_mcu *m, unsigned temp_raw, unsigned vref_raw, unsigned vbat_raw);
float ce_adc_mcu_temp(const ce_adc_mcu *m, float vcc);   /* degrees C; 0 before the first sample */
float ce_adc_mcu_vref(const ce_adc_mcu *m);              /* volts, from the 1.21 V internal reference */
float ce_adc_mcu_vbat(const ce_adc_mcu *m, float vcc, int mult);   /* mult 2 (F40x) or 4 (F42x/F7) */

#endif
