/* ce_hip.h - HIP9011 / TPIC8101 knock signal processor driver (universal C).
 *
 * The chip is configured over SPI (gain, band-pass frequency, integrator time constant,
 * input channel, prescaler) and integrates the knock sensor signal while its INT/HOLD
 * pin is high; the result is read as an analog voltage (default mode) or as a 10 bit
 * number over SPI (advanced mode). This is rusEFI's hip9011_logic (tables and index
 * lookups) and hip9011.cpp (SPI check of the replies, integration state machine,
 * the worker thread) with the ChibiOS parts replaced by callbacks.
 */
#ifndef CE_HIP_H
#define CE_HIP_H

#include "ce_hwio.h"

P_BEGIN_DECLS

#define CE_HIP_ANALOG_OUTPUT_MAX 5.0f
#define CE_HIP_DIGITAL_OUTPUT_MAX 0x03FF       /* 10 bit */
#define CE_HIP_INPUT_CHANNELS 2
#define CE_HIP_INT_LOOKUP 32
#define CE_HIP_GAIN_LOOKUP 64
#define CE_HIP_BAND_LOOKUP 64

typedef enum {
    CE_HIP_NOT_READY = 0, CE_HIP_READY_TO_INTEGRATE, CE_HIP_IS_INTEGRATING,
    CE_HIP_WAITING_FOR_ADC_TO_SKIP, CE_HIP_WAITING_FOR_RESULT_ADC
} ce_hip_state;

/* commands (hip9011_logic.h) */
#define CE_HIP_SET_PRESCALER_CMD(v) (0x40u | (((unsigned)(v) & 0x0Fu) << 1))
#define CE_HIP_SET_CHANNEL_CMD(v) (0xE0u | ((unsigned)(v) & 0x01u))
#define CE_HIP_SET_BAND_PASS_CMD(v) ((unsigned)(v) & 0x3Fu)
#define CE_HIP_SET_GAIN_CMD(v) (0x80u | ((unsigned)(v) & 0x3Fu))
#define CE_HIP_SET_INTEGRATOR_CMD(v) (0xC0u | ((unsigned)(v) & 0x1Fu))
#define CE_HIP_SET_ADVANCED_MODE_CMD 0x71u
#define CE_HIP_SET_BAND_PASS_REP 0x01u
#define CE_HIP_SET_GAIN_REP 0xE0u
#define CE_HIP_SET_INTEGRATOR_REP 0x71u
#define CE_HIP_SET_ADVANCED_MODE_REP 0x8Eu     /* ~0x71 & 0xff */

typedef struct ce_hip_cfg {
    p_u8 enabled;              /* isHip9011Enabled */
    p_u8 use_advanced_mode;    /* useTpicAdvancedMode */
    p_u8 prescaler;            /* hip9011Prescaler, 0..8 (4 MHz .. 24 MHz) */
    float gain;                /* hip9011Gain */
    float cylinder_bore;       /* cylinderBore, mm */
    float window_start;        /* knockDetectionWindowStart, degrees after the fire event */
    float sampling_duration;   /* knockSamplingDuration, degrees (int16 in rusEFI) */
    p_u8 spi_dev;              /* chip select index for the SPI callback */
} ce_hip_cfg;

/* The engine side: next firing cylinder (1 based in, 1 based out; getNextFiringCylinderId),
 * the knock input channel of a cylinder (0 based; getCylinderKnockBank) and the
 * consumer of a finished sample (KnockController::onKnockSenseCompleted). */
typedef struct ce_hip_hw {
    void *ctx;
    int (*next_firing_cyl)(void *ctx, int prev_cyl1);
    int (*cyl_to_channel)(void *ctx, int cyl0);
    void (*int_hold)(void *ctx, int high);
    void (*on_sample)(void *ctx, int cyl0, float volts, p_u32 ts);
} ce_hip_hw;

typedef struct ce_hip {
    ce_hip_cfg cfg;
    ce_hip_hw hw;
    ce_spi spi;
    /* settings loaded to the chip */
    p_u8 integrator_idx, band_idx, prescaler, gain_idx, channel_idx;
    float angle_window;
    int adv_mode;
    volatile int state;        /* ce_hip_state; shared by timer/ADC callbacks and the worker */
    int cylinder, expected_cylinder;
    p_u16 raw[CE_HIP_INPUT_CHANNELS];
    p_u16 rpm_lookup[CE_HIP_INT_LOOKUP];
    p_u32 sample_ts;
    p_u8 rep_mask, rep_value;  /* expected reply to the next command, advanced mode */
    volatile int wake;         /* the worker has something to do (rusEFI: hip_wake_driver semaphore) */
    /* statistics (EFI_HIP_9011_DEBUG) */
    int ok_responses, bad_responses, samples, overrun, unsync;
} ce_hip;

extern const int ce_hip_integrator_us[CE_HIP_INT_LOOKUP];
extern const float ce_hip_gain_table[CE_HIP_GAIN_LOOKUP];   /* in reverse order */
extern const float ce_hip_band_table[CE_HIP_BAND_LOOKUP];   /* kHz */

void ce_hip_defaults(ce_hip_cfg *cfg);
void ce_hip_setup(ce_hip *h, const ce_hip_cfg *cfg, const ce_hip_hw *hw, const ce_spi *spi);

/* ---- hip9011_logic ---- */
float ce_hip_band_khz(float bore_mm);                         /* bore2frequency */
int ce_hip_band_index(const ce_hip *h);
int ce_hip_gain_index(const ce_hip *h);
float ce_hip_rpm_by_window_time(int time_us, float angle_window);
void ce_hip_prepare_rpm_lookup(ce_hip *h);
int ce_hip_integration_index_by_rpm(const ce_hip *h, float rpm);
int ce_hip_integration_time(int index);
void ce_hip_set_angle_window(ce_hip *h);
/* Sends the settings that changed (gain, integrator, band, prescaler). */
void ce_hip_handle_settings(ce_hip *h, int rpm);
int ce_hip_handle_channel(ce_hip *h);
/* Advanced mode: reads the 10 bit integrator value and sets the next channel; <0 on error. */
int ce_hip_read_value_and_handle_channel(ce_hip *h);

/* ---- hip9011.cpp ---- */
/* One SPI byte exchange with the reply check; 0 when the reply is right. */
int ce_hip_send(ce_hip *h, p_u8 tx, p_u8 *rx);
/* hip_init: wakes SDO, switches to advanced mode when configured; 0, or -1 (retry in 10 s). */
int ce_hip_start(ce_hip *h);
/* The ignition callback of the cylinder (0 based) firing now: schedules nothing itself,
 * returns 1 when the integration window of this event should be run. The caller then calls
 * ce_hip_start_integration() at window_start and ce_hip_end_integration() at
 * window_start + sampling_duration. */
int ce_hip_on_fire_event(ce_hip *h, int cyl0);
void ce_hip_start_integration(ce_hip *h);
void ce_hip_end_integration(ce_hip *h, p_u32 now);
/* hipAdcCallback: the fast ADC delivered `volts` (default mode). */
void ce_hip_adc_callback(ce_hip *h, float volts);
/* The worker thread, one pass: settings, channel, then READY. Call after start and then
 * only after a ce_hip_process() that was woken (returned 0 or 1), as rusEFI's thread
 * prepares only after its semaphore fired. Never call it for a -1 (it would run SPI
 * traffic and set READY_TO_INTEGRATE in the middle of an integration). */
void ce_hip_prepare(ce_hip *h, int rpm);
/* The part of the worker after the semaphore: when woken, reads the value (advanced mode)
 * and delivers the sample. Returns 1 when a sample was delivered, 0 when it was woken but
 * delivered none (SPI trouble, out-of-sync event, ...), -1 when it was not woken: then
 * it does nothing at all (no SPI traffic, no state change), so a polling main loop can
 * call it freely. */
int ce_hip_process(ce_hip *h);

/* Calling contexts (rusEFI runs the same split through a semaphore and a worker thread):
 *  - callbacks, short and non-blocking: ce_hip_on_fire_event (ignition/trigger callback),
 *    ce_hip_start_integration and ce_hip_end_integration (scheduler timer callbacks),
 *    ce_hip_adc_callback (ADC end-of-conversion). They touch only `state`, `wake`, the
 *    counters, `raw`, `sample_ts` and the int_hold hook. They must not preempt each
 *    other (run them at one interrupt priority, or with interrupts masked).
 *  - worker (main loop or one thread, never in an interrupt): ce_hip_setup, ce_hip_start,
 *    ce_hip_prepare, ce_hip_process and everything that talks SPI (ce_hip_send,
 *    handle_settings, handle_channel, read_value_and_handle_channel).
 * `state` and `wake` are volatile because both sides write them. As in rusEFI, a
 * fire event that arrives while the worker is preparing sets NOT_READY and the worker's
 * ce_hip_prepare then sets READY_TO_INTEGRATE: the next integration is the only loss.
 * The platform wakes the worker when `wake` is set (the semaphore of hip_wake_driver). */

P_END_DECLS

#endif
