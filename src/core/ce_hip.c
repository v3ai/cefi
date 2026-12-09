/* ce_hip.c - HIP9011 / TPIC8101 knock chip driver (universal C).
 * Translated from rusEFI firmware/hw_layer/sensors/hip9011_logic.cpp and .h (tables,
 * index lookups, settings and channel handling) and hip9011.cpp (SPI reply checks,
 * integration state machine, start-up, worker) at 4185dc5, (C) rusEFI contributors,
 * GPL v3. ChibiOS thread, semaphore, scheduler callbacks and SPI driver are callbacks
 * and flags here (see ce_hip.h). Deviations: lookup tables are float literals (rusEFI's
 * are double literals stored in float arrays, the same values); float to integer
 * conversions are clamped (ce_f2u: with a 720 degree window rusEFI's rpm lookup wraps
 * around in a uint16 conversion, which is undefined behaviour; cefi saturates at 65535);
 * findIndexMsg is translated as is; rusEFI's warnings are not reported. */
#include "ce_hip.h"
#include "ce_fmath.h"

#define PI_F 3.14159265358979323846f

const int ce_hip_integrator_us[CE_HIP_INT_LOOKUP] = {
/* 00 */ 40,  45,  50,  55,  60,  65,  70,  75,
/* 08 */ 80,  90, 100, 110, 120, 130, 140, 150,
/* 16 */160, 180, 200, 220, 240, 260, 280, 300,
/* 24 */320, 360, 400, 440, 480, 520, 560, 600
};

const float ce_hip_gain_table[CE_HIP_GAIN_LOOKUP] = {
/* 00 */0.111f, 0.118f, 0.125f, 0.129f, 0.133f, 0.138f, 0.143f, 0.148f,
/* 08 */0.154f, 0.160f, 0.167f, 0.174f, 0.182f, 0.190f, 0.200f, 0.211f,
/* 16 */0.222f, 0.236f, 0.250f, 0.258f, 0.267f, 0.276f, 0.286f, 0.296f,
/* 24 */0.308f, 0.320f, 0.333f, 0.348f, 0.364f, 0.381f, 0.400f, 0.421f,
/* 32 */0.444f, 0.471f, 0.500f, 0.548f, 0.567f, 0.586f, 0.607f, 0.630f,
/* 40 */0.654f, 0.680f, 0.708f, 0.739f, 0.773f, 0.810f, 0.850f, 0.895f,
/* 48 */0.944f, 1.000f, 1.063f, 1.143f, 1.185f, 1.231f, 1.280f, 1.333f,
/* 56 */1.391f, 1.455f, 1.523f, 1.600f, 1.684f, 1.778f, 1.882f, 2.000f
};

const float ce_hip_band_table[CE_HIP_BAND_LOOKUP] = {
/* 00 */ 1.22f,  1.26f,  1.31f,  1.35f,  1.40f,  1.45f,  1.51f,  1.57f,
/* 08 */ 1.63f,  1.71f,  1.78f,  1.87f,  1.96f,  2.07f,  2.18f,  2.31f,
/* 16 */ 2.46f,  2.54f,  2.62f,  2.71f,  2.81f,  2.92f,  3.03f,  3.15f,
/* 24 */ 3.28f,  3.43f,  3.59f,  3.76f,  3.95f,  4.16f,  4.39f,  4.66f,
/* 32 */ 4.95f,  5.12f,  5.29f,  5.48f,  5.68f,  5.90f,  6.12f,  6.37f,
/* 40 */ 6.64f,  6.94f,  7.27f,  7.63f,  8.02f,  8.46f,  8.95f,  9.50f,
/* 48 */10.12f, 10.46f, 10.83f, 11.22f, 11.65f, 12.10f, 12.60f, 13.14f,
/* 56 */13.72f, 14.36f, 15.07f, 15.84f, 16.71f, 17.67f, 18.76f, 19.98f
};

void ce_hip_defaults(ce_hip_cfg *cfg)
{
    cfg->enabled = 0;
    cfg->use_advanced_mode = 0;
    cfg->prescaler = 6;              /* cefi choice: rusEFI has no such tune field (fixed in hip9011_logic) */
    cfg->gain = 1.0f;                /* cefi choice: rusEFI has no such tune field */
    cfg->cylinder_bore = 87.5f;      /* cylinderBore: engine_configuration.cpp:574 */
    cfg->window_start = 20.0f;       /* knockDetectionWindowStart = 15 + 5, engine_configuration.cpp:324 */
    cfg->sampling_duration = 45.0f;  /* knockSamplingDuration */
    cfg->spi_dev = 0;
}

void ce_hip_setup(ce_hip *h, const ce_hip_cfg *cfg, const ce_hip_hw *hw, const ce_spi *spi)
{
    int i;
    h->cfg = *cfg;
    h->hw = *hw;
    h->spi = *spi;
    h->integrator_idx = 0xFF;
    h->band_idx = 0xFF;
    h->gain_idx = 0xFF;
    h->channel_idx = 0xFF;
    h->prescaler = cfg->prescaler;     /* initHip9011 loads it */
    h->angle_window = -1.0f;
    h->adv_mode = 0;
    h->state = CE_HIP_NOT_READY;
    h->cylinder = -1;
    h->expected_cylinder = -1;
    for (i = 0; i < CE_HIP_INPUT_CHANNELS; i++)
        h->raw[i] = 0;
    for (i = 0; i < CE_HIP_INT_LOOKUP; i++)
        h->rpm_lookup[i] = 0;
    h->sample_ts = 0;
    h->rep_mask = 0;
    h->rep_value = 0;
    h->wake = 0;
    h->ok_responses = h->bad_responses = h->samples = h->overrun = h->unsync = 0;
}

/* bore2frequency: 900 / (pi * bore / 2) */
float ce_hip_band_khz(float bore_mm)
{
    return 900.0f / (PI_F * bore_mm / 2.0f);
}

/* rusEFI's findIndexMsg binary search, for float and for uint16 arrays: -1 when v is
 * below the first entry, else an index with a[i] <= v (the same one rusEFI returns,
 * including its choice among equal entries) */
static int find_index_f(const float *a, int n, float v)
{
    int middle, left = 0, right = n;
    if (ce_fisnan(v))
        return 0;
    if (v < a[0])
        return -1;
    for (;;) {
        middle = (left + right) / 2;
        if (middle == left)
            break;
        if (v < a[middle])
            right = middle;
        else if (v > a[middle])
            left = middle;
        else
            break;
    }
    return middle;
}

static int find_index_u16(const p_u16 *a, int n, p_u16 v)
{
    int middle, left = 0, right = n;
    if (v < a[0])
        return -1;
    for (;;) {
        middle = (left + right) / 2;
        if (middle == left)
            break;
        if (v < a[middle])
            right = middle;
        else if (v > a[middle])
            left = middle;
        else
            break;
    }
    return middle;
}

int ce_hip_band_index(const ce_hip *h)
{
    int i = find_index_f(ce_hip_band_table, CE_HIP_BAND_LOOKUP, ce_hip_band_khz(h->cfg.cylinder_bore));
    if (i < 0)
        i = 0;
    if (i > CE_HIP_BAND_LOOKUP - 1)
        i = CE_HIP_BAND_LOOKUP - 1;
    return i;
}

int ce_hip_gain_index(const ce_hip *h)
{
    int i = find_index_f(ce_hip_gain_table, CE_HIP_GAIN_LOOKUP, h->cfg.gain);
    if (i < 0)
        i = 0;
    if (i > CE_HIP_GAIN_LOOKUP - 1)
        i = CE_HIP_GAIN_LOOKUP - 1;
    return CE_HIP_GAIN_LOOKUP - 1 - i;       /* reverse order */
}

/* 'TC is typically TINT/(2*Pi*VOUT)', Knock Sensor Training TPIC8101, page 24 */
float ce_hip_rpm_by_window_time(int time_us, float angle_window)
{
    /* TINT = TC * 2 * PI * VOUT */
    float integration_us = (float)time_us * 2.0f * PI_F * CE_HIP_ANALOG_OUTPUT_MAX;
    /* rpm = 60 seconds / time; 60000000 because revolutions per minute in us */
    float window_mult = angle_window / 360.0f;
    return (60.0f * 1000.0f * 1000.0f) / integration_us * window_mult;
}

/* the binary search needs increasing order, so the integrator times go in reverse */
void ce_hip_prepare_rpm_lookup(ce_hip *h)
{
    int i;
    for (i = 0; i < CE_HIP_INT_LOOKUP; i++) {
        p_u32 v = ce_f2u(ce_hip_rpm_by_window_time(ce_hip_integrator_us[CE_HIP_INT_LOOKUP - i - 1],
                                                   h->angle_window));
        h->rpm_lookup[i] = (p_u16)(v > 65535u ? 65535u : v);   /* clamp: rusEFI's cast is UB */
    }
}

int ce_hip_integration_index_by_rpm(const ce_hip *h, float rpm)
{
    p_u32 r = ce_f2u(rpm);
    p_u16 v = (p_u16)(r > 65535u ? 65535u : r);
    int found = find_index_u16(h->rpm_lookup, CE_HIP_INT_LOOKUP, v);
    return found == -1 ? CE_HIP_INT_LOOKUP - 1 : CE_HIP_INT_LOOKUP - found - 1;
}

int ce_hip_integration_time(int index)
{
    return ce_hip_integrator_us[index & 0x1F];
}

void ce_hip_set_angle_window(ce_hip *h)
{
    float w = h->cfg.sampling_duration;
    if (w < 0.0f)
        w = 0.0f;                     /* rusEFI warns "invalid knock window" */
    /* float equality is appropriate here: has the value changed */
    if (!(h->angle_window < w) && !(h->angle_window > w))
        return;
    h->angle_window = w;
    ce_hip_prepare_rpm_lookup(h);
}

int ce_hip_send(ce_hip *h, p_u8 tx, p_u8 *rx_ptr)
{
    p_u8 rx = 0;
    int ret;

    if (ce_spi_xfer(&h->spi, h->cfg.spi_dev, &tx, &rx, 1) != 0) {
        h->bad_responses++;
        return -1;
    }
    if (rx_ptr)
        *rx_ptr = rx;
    if (h->adv_mode) {
        ret = ((rx & h->rep_mask) != h->rep_value) ? -1 : 0;
        /* mask and value of the reply to the next command */
        if ((tx & 0xE0u) == CE_HIP_SET_PRESCALER_CMD(0)) {
            h->rep_mask = 0x00; h->rep_value = 0x00;  /* D7..D0 of the integrator output */
        } else if ((tx & 0xFEu) == CE_HIP_SET_CHANNEL_CMD(0)) {
            h->rep_mask = 0x3F; h->rep_value = 0x00;  /* D9..D8 and six zeroes */
        } else if ((tx & 0xC0u) == CE_HIP_SET_BAND_PASS_CMD(0)) {
            h->rep_mask = 0xFF; h->rep_value = (p_u8)CE_HIP_SET_BAND_PASS_REP;
        } else if ((tx & 0xC0u) == CE_HIP_SET_GAIN_CMD(0)) {
            h->rep_mask = 0xFF; h->rep_value = (p_u8)CE_HIP_SET_GAIN_REP;
        } else if ((tx & 0xE0u) == CE_HIP_SET_INTEGRATOR_CMD(0)) {
            h->rep_mask = 0xFF; h->rep_value = (p_u8)CE_HIP_SET_INTEGRATOR_REP;
        } else if (tx == CE_HIP_SET_ADVANCED_MODE_CMD) {
            h->rep_mask = 0xFF; h->rep_value = (p_u8)CE_HIP_SET_ADVANCED_MODE_REP;
        } else {
            h->rep_mask = 0x00; h->rep_value = 0x00;
        }
    } else {
        /* default SPI mode: SDO is the echo of SDI */
        ret = (tx == rx) ? 0 : -1;
    }
    if (ret)
        h->bad_responses++;
    else
        h->ok_responses++;
    return ret;
}

void ce_hip_handle_settings(ce_hip *h, int rpm)
{
    p_u8 new_prescaler, new_integrator, new_gain, new_band;

    ce_hip_set_angle_window(h);
    new_prescaler = h->cfg.prescaler;
    new_integrator = (p_u8)ce_hip_integration_index_by_rpm(h, (float)rpm);
    new_gain = (p_u8)ce_hip_gain_index(h);
    new_band = (p_u8)ce_hip_band_index(h);

    if (h->gain_idx != new_gain && ce_hip_send(h, (p_u8)CE_HIP_SET_GAIN_CMD(new_gain), 0) == 0)
        h->gain_idx = new_gain;
    if (h->integrator_idx != new_integrator &&
        ce_hip_send(h, (p_u8)CE_HIP_SET_INTEGRATOR_CMD(new_integrator), 0) == 0)
        h->integrator_idx = new_integrator;
    if (h->band_idx != new_band && ce_hip_send(h, (p_u8)CE_HIP_SET_BAND_PASS_CMD(new_band), 0) == 0)
        h->band_idx = new_band;
    if (h->prescaler != new_prescaler &&
        ce_hip_send(h, (p_u8)CE_HIP_SET_PRESCALER_CMD(new_prescaler), 0) == 0)
        h->prescaler = new_prescaler;
}

int ce_hip_handle_channel(ce_hip *h)
{
    int next, ret;
    if (h->cylinder < 0)
        return -1;                    /* no callback with a valid cylinder yet */
    /* +1 -1: getNextFiringCylinderId counts cylinders from 1 */
    h->expected_cylinder = h->hw.next_firing_cyl(h->hw.ctx, h->cylinder + 1) - 1;
    next = h->hw.cyl_to_channel(h->hw.ctx, h->expected_cylinder);
    if (next == (int)h->channel_idx)
        return 0;
    ret = ce_hip_send(h, (p_u8)CE_HIP_SET_CHANNEL_CMD(next), 0);
    if (ret)
        return ret;
    h->channel_idx = (p_u8)next;
    return 0;
}

int ce_hip_read_value_and_handle_channel(ce_hip *h)
{
    int next, ret;
    p_u8 rx0 = 0, rx1 = 0;
    if (h->cylinder < 0)
        return -1;
    h->expected_cylinder = h->hw.next_firing_cyl(h->hw.ctx, h->cylinder + 1) - 1;
    next = h->hw.cyl_to_channel(h->hw.ctx, h->expected_cylinder);
    /* use the cached values, handle_settings takes care of updates; the reply to this one
     * is not wanted */
    ret = ce_hip_send(h, (p_u8)CE_HIP_SET_PRESCALER_CMD(h->prescaler), 0);
    if (ret)
        return ret;
    /* the reply to Set Prescaler: D7..D0 of the digital integrator output */
    ret = ce_hip_send(h, (p_u8)CE_HIP_SET_CHANNEL_CMD(next), &rx0);
    if (ret)
        return ret;
    /* the same command again for the reply to the previous one: D9..D8 and six zeroes */
    ret = ce_hip_send(h, (p_u8)CE_HIP_SET_CHANNEL_CMD(next), &rx1);
    if (ret)
        return ret;
    h->channel_idx = (p_u8)next;
    rx1 = (p_u8)((rx1 >> 6) & 0x03u);
    return (int)(rx0 | ((unsigned)rx1 << 8));
}

static int test_adv_mode(ce_hip *h)
{
    int ret;
    p_u8 r0 = 0, r1 = 0, r2 = 0;
    /* a reply is the answer to the previous command (datasheet) */
    ret = ce_hip_send(h, (p_u8)CE_HIP_SET_BAND_PASS_CMD(0), 0);
    if (ret)
        return ret;
    ret = ce_hip_send(h, (p_u8)CE_HIP_SET_GAIN_CMD(0), &r0);
    if (ret)
        return ret;
    ret = ce_hip_send(h, (p_u8)CE_HIP_SET_INTEGRATOR_CMD(0), &r1);
    if (ret)
        return ret;
    ret = ce_hip_send(h, (p_u8)CE_HIP_SET_INTEGRATOR_CMD(0), &r2);
    if (ret)
        return ret;
    /* magic reply bytes, datasheet table 2 */
    if (r0 == CE_HIP_SET_BAND_PASS_REP && r1 == CE_HIP_SET_GAIN_REP && r2 == CE_HIP_SET_INTEGRATOR_REP)
        return 0;
    return -1;
}

int ce_hip_start(ce_hip *h)
{
    int ret;
    /* just to enable SDO */
    ret = ce_hip_send(h, (p_u8)CE_HIP_SET_PRESCALER_CMD(h->prescaler), 0);
    if (ret) {
        /* the chip may be in default or advanced mode here; without advanced mode
         * support this is an error */
        if (!h->cfg.use_advanced_mode)
            return ret;
    }
    if (h->cfg.use_advanced_mode) {
        p_u8 rx = 0;
        ce_hip_send(h, (p_u8)CE_HIP_SET_ADVANCED_MODE_CMD, 0);
        ce_hip_send(h, (p_u8)CE_HIP_SET_ADVANCED_MODE_CMD, 0);
        ce_hip_send(h, (p_u8)CE_HIP_SET_ADVANCED_MODE_CMD, &rx);   /* to get the reply */
        if (rx != CE_HIP_SET_ADVANCED_MODE_REP)
            return -1;                /* a communication problem */
        h->adv_mode = 1;
        ret = test_adv_mode(h);
        if (ret) {
            h->adv_mode = 0;          /* TPIC/HIP does not support advanced mode */
            return -1;
        }
    }
    h->ok_responses = h->bad_responses = h->samples = h->overrun = h->unsync = 0;
    h->state = CE_HIP_READY_TO_INTEGRATE;
    return 0;
}

int ce_hip_on_fire_event(ce_hip *h, int cyl0)
{
    if (!h->cfg.enabled)
        return 0;
    /* READY_TO_INTEGRATE is not checked here: the previous integration may still run, as
     * the next one starts window_start later; start_integration checks the state */
    if (cyl0 == h->expected_cylinder) {
        h->cylinder = cyl0;
        return 1;
    }
    if (h->expected_cylinder >= 0)
        h->unsync++;
    h->cylinder = cyl0;
    h->state = CE_HIP_NOT_READY;      /* skip the integration, prepare the next cylinder */
    h->wake = 1;
    return 0;
}

void ce_hip_start_integration(ce_hip *h)
{
    if (h->state == CE_HIP_READY_TO_INTEGRATE) {
        /* SPI is only allowed while not integrating */
        h->state = CE_HIP_IS_INTEGRATING;
        if (h->hw.int_hold)
            h->hw.int_hold(h->hw.ctx, 1);
    } else {
        h->overrun++;
    }
}

void ce_hip_end_integration(ce_hip *h, p_u32 now)
{
    /* not integrating when an SPI command was pending */
    if (h->state == CE_HIP_IS_INTEGRATING) {
        if (h->hw.int_hold)
            h->hw.int_hold(h->hw.ctx, 0);
        h->sample_ts = now;
        if (h->adv_mode) {
            h->state = CE_HIP_NOT_READY;   /* the value is read over SPI by the worker */
            h->wake = 1;
        } else {
            h->state = CE_HIP_WAITING_FOR_ADC_TO_SKIP;
        }
    }
}

void ce_hip_adc_callback(ce_hip *h, float volts)
{
    if (h->adv_mode)
        return;                       /* read in digital mode */
    if (h->state == CE_HIP_WAITING_FOR_ADC_TO_SKIP) {
        h->state = CE_HIP_WAITING_FOR_RESULT_ADC;
    } else if (h->state == CE_HIP_WAITING_FOR_RESULT_ADC) {
        if (h->channel_idx < CE_HIP_INPUT_CHANNELS) {
            /* normalize to 0..HIP9011_DIGITAL_OUTPUT_MAX */
            p_u32 v = ce_f2u(volts * (float)CE_HIP_DIGITAL_OUTPUT_MAX / CE_HIP_ANALOG_OUTPUT_MAX);
            h->raw[h->channel_idx] = (p_u16)(v > 65535u ? 65535u : v);
        }
        h->state = CE_HIP_NOT_READY;
        h->wake = 1;
    }
}

void ce_hip_prepare(ce_hip *h, int rpm)
{
    ce_hip_handle_settings(h, rpm);
    /* in advanced mode the channel is set while reading the integrator value */
    if (!h->adv_mode)
        ce_hip_handle_channel(h);
    h->state = CE_HIP_READY_TO_INTEGRATE;
}

int ce_hip_process(ce_hip *h)
{
    int raw, idx, correct;
    float normalized, volts;

    if (!h->wake)
        return -1;                    /* not woken: nothing done, nothing to prepare */
    h->wake = 0;
    /* check now, before read_value_and_handle_channel overwrites expected_cylinder */
    correct = (h->cylinder == h->expected_cylinder);
    raw = 0;
    if (h->adv_mode) {
        raw = ce_hip_read_value_and_handle_channel(h);
        if (raw < 0)
            return 0;                 /* SPI communication issue */
    }
    idx = h->channel_idx;
    if (!(idx < CE_HIP_INPUT_CHANNELS))
        return 0;
    if (h->adv_mode)
        h->raw[idx] = (p_u16)raw;
    else
        raw = h->raw[idx];
    /* 10 bit integer to 0..1, then "magic volts" as rusEFI does */
    normalized = (float)raw / (float)CE_HIP_DIGITAL_OUTPUT_MAX;
    volts = normalized * CE_HIP_ANALOG_OUTPUT_MAX;
    if (correct) {
        if (h->hw.on_sample)
            h->hw.on_sample(h->hw.ctx, h->cylinder, volts, h->sample_ts);
        h->samples++;
        return 1;
    }
    return 0;                         /* an out-of-sync event: nothing to do */
}
