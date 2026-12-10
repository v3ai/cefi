/* ce_adc.c - rusEFI's ADC layer (universal C).
 * Translated from rusEFI firmware/hw_layer/adc/adc_sample_buffer.h, adc_callback_utils.h,
 * adc_shared_sampler.h, adc_offchip.cpp/.h, adc_subscription.cpp/.h, adc_inputs.cpp/.h,
 * adc_onchip_slow.cpp, hw_layer/algo/adc_math.h, hw_layer/ports/stm32/
 * stm32_adc_channel_map.h, stm32_adc.cpp, stm32_adc_v2.cpp (MCU temperature, Vref, Vbat)
 * and firmware/util/math/biquad.cpp (low-pass only), at 4185dc5, (C) rusEFI contributors,
 * GPL v3.
 * Changes: C++ templates and classes become structs with runtime sizes (the shared
 * sampler's channels and depth are limited by CE_ADC_SH_MAXCH/DEPTH), std::optional /
 * expected become a return code and an out parameter, time is the caller's wrapping
 * 32-bit tick count instead of int64 (differences are taken modulo 2^32), the sensor
 * object of a subscription is a void pointer with a post callback, pins are port/bit
 * numbers (A = 0) instead of brain_pin_e, the pad-mode and ownership calls rusEFI
 * makes inside SubscribeSensor are left to the caller (they are hardware), a
 * subscription whose cutoff the filter cannot do is refused (rusEFI: criticalAssert),
 * the MCU averages count the samples it really has (rusEFI sums a zero-filled
 * buffer, which reads low for the first three samples) and a Vref of 0 reads as 0
 * (rusEFI divides by zero). */
#include "ce_adc.h"
#include "ce_math.h"

/* ---- channel classes ---- */
p_bool ce_adc_valid(int ch)
{
    return (ch > CE_ADC_NONE && ch < CE_ADC_TOTAL) ? P_TRUE : P_FALSE;
}

p_bool ce_adc_onchip(int ch)
{
    return (ce_adc_valid(ch) && ch <= CE_ADC_ONCHIP_LAST) ? P_TRUE : P_FALSE;
}

p_bool ce_adc_offchip(int ch)
{
    return (ce_adc_valid(ch) && ch > CE_ADC_ONCHIP_LAST) ? P_TRUE : P_FALSE;
}

/* ---- the STM32 map: rusEFI adcChannels[] (stm32_adc_channel_map.h), same order. The
   order is the order of the regular sequence on each converter, which is also the
   converter's own input number: ADC1/2 IN0..15 and ADC3 IN0..15. */
typedef struct {
    p_u8 port, bit, ch, adc;
} map_entry;

static const map_entry amap[CE_ADC_MAP_N] = {
    { 0u, 0u, CE_ADC_N(0),  7u }, { 0u, 1u, CE_ADC_N(1),  7u },
    { 0u, 2u, CE_ADC_N(2),  7u }, { 0u, 3u, CE_ADC_N(3),  7u },
    { 0u, 4u, CE_ADC_N(4),  3u }, { 5u, 6u, CE_ADC_N(32), 4u },
    { 0u, 5u, CE_ADC_N(5),  3u }, { 5u, 7u, CE_ADC_N(33), 4u },
    { 0u, 6u, CE_ADC_N(6),  3u }, { 5u, 8u, CE_ADC_N(34), 4u },
    { 0u, 7u, CE_ADC_N(7),  3u }, { 5u, 9u, CE_ADC_N(35), 4u },
    { 1u, 0u, CE_ADC_N(8),  3u }, { 5u, 10u, CE_ADC_N(36), 4u },
    { 1u, 1u, CE_ADC_N(9),  3u }, { 5u, 3u, CE_ADC_N(37), 4u },
    { 2u, 0u, CE_ADC_N(10), 7u }, { 2u, 1u, CE_ADC_N(11), 7u },
    { 2u, 2u, CE_ADC_N(12), 7u }, { 2u, 3u, CE_ADC_N(13), 7u },
    { 2u, 4u, CE_ADC_N(14), 3u }, { 5u, 4u, CE_ADC_N(38), 4u },
    { 2u, 5u, CE_ADC_N(15), 3u }, { 5u, 5u, CE_ADC_N(39), 4u }
};

int ce_adc_stm32_index(unsigned mask, int ch)
{
    int idx = 0;
    unsigned i;

    if (mask == 0u)
        return -1;
    for (i = 0; i < CE_ADC_MAP_N; i++) {
        if ((int)amap[i].ch == ch)
            return (amap[i].adc & mask) ? idx : -1;
        if (amap[i].adc & mask)
            idx++;
    }
    return -1;
}

int ce_adc_stm32_channel_at(unsigned mask, unsigned idx)
{
    unsigned i, n = 0;

    if (mask == 0u)
        return CE_ADC_ERROR;
    for (i = 0; i < CE_ADC_MAP_N; i++) {
        if (amap[i].adc & mask) {
            if (n == idx)
                return (int)amap[i].ch;
            n++;
        }
    }
    return CE_ADC_ERROR;
}

unsigned ce_adc_stm32_count(unsigned mask)
{
    unsigned i, n = 0;

    for (i = 0; i < CE_ADC_MAP_N; i++)
        if (mask != 0u && (amap[i].adc & mask))
            n++;
    return n;
}

int ce_adc_stm32_pin(int ch, unsigned *port, unsigned *bit)
{
    unsigned i;

    for (i = 0; i < CE_ADC_MAP_N; i++) {
        if ((int)amap[i].ch == ch) {
            *port = amap[i].port;
            *bit = amap[i].bit;
            return 0;
        }
    }
    return -1;
}

int ce_adc_stm32_from_pin(unsigned port, unsigned bit)
{
    unsigned i;

    for (i = 0; i < CE_ADC_MAP_N; i++)
        if (amap[i].port == port && amap[i].bit == bit)
            return (int)amap[i].ch;
    return CE_ADC_ERROR;
}

int ce_adc_hw_input(int ch)
{
    int i = ce_adc_stm32_index(CE_ADC_MASK_1, ch);

    return i >= 0 ? i : ce_adc_stm32_index(CE_ADC_MASK_3, ch);
}

/* ---- slow sample buffer ---- */
int ce_adc_slow_read(const volatile p_u16 *samples, size_t count, int index)
{
    /* the channel enum can describe inputs this port does not sample: -1, the signed
       invalid value adcGetRawVoltage() expects */
    if (index < 0 || (size_t)index >= count)
        return -1;
    return (int)samples[index];
}

/* Translated from rusEFI stm32_adc_v2.cpp readBatch() (the averaging loop) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Deviation: sizes are arguments instead of the globals
 * adcChannelCount and SLOW_ADC_OVERSAMPLE; depth 0 yields zeros instead of dividing by 0. */
void ce_adc_slow_average(const volatile p_u16 *dma, unsigned channels, unsigned depth, p_u16 *out)
{
    unsigned i, j;

    for (i = 0; i < channels; i++) {
        p_u32 sum = 0u;
        for (j = 0; j < depth; j++)
            sum += dma[j * channels + i];
        out[i] = depth ? (p_u16)(sum / depth) : (p_u16)0;
    }
}

/* ---- callbacks ---- */
p_bool ce_adc_cb_process(p_bool circular, p_bool (*is_complete)(void *ctx), void *ctx)
{
    if (!circular)
        return P_TRUE;
    return is_complete(ctx) ? P_TRUE : P_FALSE;
}

/* ---- shared sampler ---- */
void ce_adc_shared_init(ce_adc_shared *s, unsigned channels, unsigned depth)
{
    unsigned i;

    if (channels < 1u)
        channels = 1u;
    if (channels > CE_ADC_SH_MAXCH)
        channels = CE_ADC_SH_MAXCH;
    if (depth < 1u)
        depth = 1u;
    if (depth > CE_ADC_SH_MAXDEPTH)
        depth = CE_ADC_SH_MAXDEPTH;
    for (i = 0; i < CE_ADC_SH_MAXCH; i++)
        s->samples[i] = 0u;
    s->started = 0u;
    s->completed = 0u;
    s->channels = (p_u8)channels;
    s->depth = (p_u8)depth;
    s->active = 0u;
    s->valid = 0u;
}

p_bool ce_adc_shared_try_start(ce_adc_shared *s, p_bool driver_ready, p_u32 now)
{
    if (!driver_ready || s->active)
        return P_FALSE;
    s->started = now;
    s->active = 1u;
    return P_TRUE;
}

p_bool ce_adc_shared_active(const ce_adc_shared *s)
{
    return s->active ? P_TRUE : P_FALSE;
}

p_bool ce_adc_shared_timed_out(const ce_adc_shared *s, p_u32 now, p_u32 timeout)
{
    return (s->active && ce_time_since(now, s->started) >= timeout) ? P_TRUE : P_FALSE;
}

void ce_adc_shared_cancel(ce_adc_shared *s)
{
    s->active = 0u;
}

void ce_adc_shared_fail(ce_adc_shared *s)
{
    s->active = 0u;
    s->valid = 0u;
}

void ce_adc_shared_complete(ce_adc_shared *s, const volatile p_u16 *samples, p_u32 now)
{
    unsigned ch, row;

    if (!s->active)
        return;
    for (ch = 0; ch < s->channels; ch++) {
        p_u32 sum = 0u;
        for (row = 0; row < s->depth; row++)
            sum += samples[row * s->channels + ch];
        s->samples[ch] = (p_u16)(sum / s->depth);
    }
    s->completed = now;
    s->valid = 1u;
    s->active = 0u;
}

int ce_adc_shared_read(const ce_adc_shared *s, unsigned channel, p_u32 now, p_u32 max_age)
{
    if (channel >= s->channels || !s->valid || ce_time_before(now, s->completed) ||
        ce_time_since(now, s->completed) >= max_age)
        return -1;
    return (int)s->samples[channel];
}

/* ---- off-chip registry ---- */
void ce_adc_off_reset(ce_adc_off *o)
{
    unsigned i;

    for (i = 0; i < CE_ADC_OFF_N; i++) {
        o->chip[i] = 0;
        o->channel[i] = 0u;
        o->pin[i] = -1;
    }
}

static int off_slot(int ch)
{
    if (ch < CE_ADC_OFFCHIP_FIRST || ch >= CE_ADC_TOTAL)
        return -1;
    return ch - CE_ADC_OFFCHIP_FIRST;
}

p_bool ce_adc_off_can_register(const ce_adc_off *o, int base, unsigned count)
{
    int slot = off_slot(base);
    unsigned i;

    if (slot < 0 || count == 0u || count > (unsigned)(CE_ADC_TOTAL - base))
        return P_FALSE;
    for (i = 0; i < count; i++)
        if (o->chip[(unsigned)slot + i])
            return P_FALSE;
    return P_TRUE;
}

p_bool ce_adc_off_register(ce_adc_off *o, int base, const ce_adc_chip *chip, int pin_base,
                           unsigned count)
{
    unsigned slot, i;

    if (!ce_adc_off_can_register(o, base, count))
        return P_FALSE;
    /* the pin numbers are stored as 16 bit: refuse what would not fit (no narrowing of an
       out-of-range int, which is implementation-defined) */
    if (pin_base < -1 || count > 32767u || pin_base > 32767 - (int)count + 1)
        return P_FALSE;
    slot = (unsigned)off_slot(base);
    for (i = 0; i < count; i++) {
        o->chip[slot + i] = chip;
        o->channel[slot + i] = (p_u8)i;
        o->pin[slot + i] = (p_s16)(pin_base + (int)i);
    }
    return P_TRUE;
}

p_bool ce_adc_off_read(const ce_adc_off *o, int ch, ce_adc_sample *out)
{
    int slot = off_slot(ch);

    if (slot < 0 || !o->chip[slot])
        return P_FALSE;
    return o->chip[slot]->read(o->chip[slot]->ctx, o->channel[slot], out) == 0 ? P_TRUE : P_FALSE;
}

int ce_adc_off_pin(const ce_adc_off *o, int ch)
{
    int slot = off_slot(ch);

    return slot < 0 ? -1 : (int)o->pin[slot];
}

/* ---- voltages ---- */
void ce_adc_hub_defaults(float *vcc, float *divider)
{
    /* engine_configuration.cpp: adcVcc = 3.0 (line 544), analogInputDividerCoefficient = 2
       (line 581); boards override both (Proteus: 3.3 V, 1.56) */
    *vcc = 3.0f;
    *divider = 2.0f;
}

void ce_adc_hub_init(ce_adc_hub *h, const volatile p_u16 *slow, size_t slow_count,
                     float vcc, float divider)
{
    h->slow = slow;
    h->slow_count = slow_count;
    ce_adc_off_reset(&h->off);
    h->vcc = vcc;
    h->divider = divider;
    h->analog_bad = 0u;
    h->diag = 0;
    h->diag_ctx = 0;
}

float ce_adc_raw_to_volts(const ce_adc_hub *h, int raw)
{
    /* adcRawValueToRawVoltage: adcVcc / ADC_MAX_VALUE * adc, in that order */
    return h->vcc / (float)CE_ADC_MAX_VALUE * (float)raw;
}

float ce_adc_divider(const ce_adc_hub *h, int ch)
{
    (void)ch;
    return h->divider;
}

p_bool ce_adc_raw_volts(const ce_adc_hub *h, int ch, float *volts)
{
    float v;
    int status;

    if (ce_adc_offchip(ch)) {
        ce_adc_sample s;
        if (!ce_adc_off_read(&h->off, ch, &s))
            return P_FALSE;
        v = s.voltage;
    } else {
        int raw = ce_adc_slow_read(h->slow, h->slow_count, ch - CE_ADC_0);
        if (raw < 0)
            return P_FALSE;
        v = ce_adc_raw_to_volts(h, raw);
    }
    if (h->diag) {
        status = h->diag(h->diag_ctx, ch, v);
    } else if (ce_adc_onchip(ch)) {
        /* boardGetAnalogInputDiagnostic default: on-chip inputs share the analog health */
        status = h->analog_bad ? -1 : 0;
    } else {
        status = 0;                     /* outside the chip */
    }
    if (status != 0)
        return P_FALSE;
    *volts = v;
    return P_TRUE;
}

p_bool ce_adc_scaled_volts(const ce_adc_hub *h, int ch, float *volts)
{
    float v;

    if (!ce_adc_raw_volts(h, ch, &v))
        return P_FALSE;
    /* rusEFI then runs boardAdjustVoltage(), a board hook that returns its input
       unless the board overrides it */
    *volts = v * ce_adc_divider(h, ch);
    return P_TRUE;
}

int ce_adc_vref_diag(float vref, float vcc)
{
    /* +/-10 % (rusEFI's own TODO says that is too wide). Deviation: rusEFI compares in
       double against vcc * 1.1 and 0.9; the thresholds are single precision here (float
       rule), so a vref within about 1 ulp of a threshold may classify differently. */
    if (vref > vcc * 1.1f)
        return CE_ADC_DTC_VREF_HIGH;
    if (vref < vcc * 0.9f)
        return CE_ADC_DTC_VREF_LOW;
    return 0;
}

/* ---- the filter: Biquad::configureLowpass with Q 0.54 ---- */
/* tanf_taylor (libfirmware rusefi_math.cpp): valid for [0, pi/2 - 0.01), error < 0.1 % */
static float tan_taylor(float x)
{
    float x2 = x * x;
    float x3 = x2 * x;
    float x4 = x3 * x;
    float x5 = x4 * x;
    float x6 = x5 * x;
    float x8 = x6 * x2;
    float sin_val = x - (x3 / 6.0f) + (x5 / 120.0f);
    float cos_val = 1.0f - (x2 / 2.0f) + (x4 / 24.0f) - (x6 / 720.0f) + (x8 / 40320.0f);

    return sin_val / cos_val;
}

static void lp_passthru(ce_adc_lp *f)
{
    f->a0 = 1.0f;
    f->a1 = f->a2 = f->b1 = f->b2 = 0.0f;
    f->z1 = f->z2 = 0.0f;
}

int ce_adc_lp_config(ce_adc_lp *f, float sampling_hz, float cutoff_hz)
{
    const float q = 0.54f;
    float k, norm;

    /* rusEFI checkFrequencies(): at very low cutoffs b1 approaches -2 and b2 approaches
       1, so float rounding would destabilise the filter */
    if (!(sampling_hz >= 2.5f * cutoff_hz && sampling_hz <= 1000.0f * cutoff_hz &&
          cutoff_hz > 0.0f)) {
        lp_passthru(f);
        return -1;
    }
    k = tan_taylor(3.14159265f * cutoff_hz / sampling_hz);
    norm = 1.0f / (1.0f + k / q + k * k);
    f->b1 = 2.0f * (k * k - 1.0f) * norm;
    f->b2 = (1.0f - k / q + k * k) * norm;
    /* DC gain from the stored feedback coefficients, as rusEFI does */
    f->a0 = (1.0f + f->b1 + f->b2) / 4.0f;
    f->a1 = 2.0f * f->a0;
    f->a2 = f->a0;
    f->z1 = f->z2 = 0.0f;
    return 0;
}

float ce_adc_lp_filter(ce_adc_lp *f, float input)
{
    float result = input * f->a0 + f->z1;

    f->z1 = input * f->a1 + f->z2 - f->b1 * result;
    f->z2 = input * f->a2 - f->b2 * result;
    return result;
}

void ce_adc_lp_cook(ce_adc_lp *f, float x)
{
    float y = x * (f->a0 + f->a1 + f->a2) / (1.0f + f->b1 + f->b2);
    float z2 = x * f->a2 - y * f->b2;

    f->z1 = z2 + x * f->a1 - y * f->b1;
    f->z2 = z2;
}

/* ---- subscriptions ---- */
void ce_adc_subs_init(ce_adc_subs *s, float rate_hz)
{
    unsigned i;

    for (i = 0; i < CE_ADC_SUBS_MAX; i++) {
        ce_adc_sub *e = &s->e[i];
        e->sensor = 0;
        e->post = 0;
        e->volts_per_adc_volt = 0.0f;
        e->sensor_volts = 0.0f;
        lp_passthru(&e->filter);
        e->channel = CE_ADC_NONE;
        e->has_updated = 0u;
    }
    s->rate_hz = rate_hz;
    s->full_errors = 0u;
}

static ce_adc_sub *find_entry(ce_adc_subs *s, void *sensor)
{
    unsigned i;

    for (i = 0; i < CE_ADC_SUBS_MAX; i++)
        if (s->e[i].sensor == sensor)
            return &s->e[i];
    return 0;
}

ce_adc_sub *ce_adc_subscribe(ce_adc_subs *s, const ce_adc_hub *h, void *sensor,
                             ce_adc_post_fn post, int channel, float cutoff_hz,
                             float volts_per_adc_volt)
{
    ce_adc_sub *e;

    if (!sensor || !ce_adc_valid(channel))      /* null channels are not subscribed */
        return 0;
    e = find_entry(s, sensor);
    if (e) {
        if (e->channel == channel)              /* nothing changed */
            return e;
        e->sensor = 0;                          /* no updates while we reconfigure it */
    } else {
        e = find_entry(s, 0);                   /* a free entry */
    }
    if (!e) {
        s->full_errors++;
        return 0;
    }
    if (volts_per_adc_volt > -1e-30f && volts_per_adc_volt < 1e-30f)
        volts_per_adc_volt = ce_adc_divider(h, channel);
    if (ce_adc_lp_config(&e->filter, s->rate_hz, cutoff_hz) != 0) {
        e->channel = CE_ADC_NONE;
        return 0;
    }
    e->volts_per_adc_volt = volts_per_adc_volt;
    e->channel = channel;
    e->post = post;
    e->has_updated = 0u;
    e->sensor_volts = 0.0f;
    e->sensor = sensor;                         /* last: the field that marks the entry in use */
    return e;
}

int ce_adc_unsubscribe(ce_adc_subs *s, void *sensor)
{
    ce_adc_sub *e = sensor ? find_entry(s, sensor) : 0;
    int ch;

    if (!e)
        return CE_ADC_NONE;
    ch = e->channel;
    e->sensor = 0;                              /* first: marks the entry not in use */
    e->volts_per_adc_volt = 0.0f;
    e->channel = CE_ADC_NONE;
    return ch;
}

int ce_adc_unsubscribe_if_changed(ce_adc_subs *s, void *sensor, int new_channel)
{
    ce_adc_sub *e = sensor ? find_entry(s, sensor) : 0;

    if (e && e->channel != new_channel)
        return ce_adc_unsubscribe(s, sensor);
    return CE_ADC_NONE;
}

void ce_adc_subs_reset_filters(ce_adc_subs *s)
{
    unsigned i;

    for (i = 0; i < CE_ADC_SUBS_MAX; i++)
        s->e[i].has_updated = 0u;
}

void ce_adc_subs_update(ce_adc_subs *s, const ce_adc_hub *h, p_u32 now)
{
    unsigned i;

    for (i = 0; i < CE_ADC_SUBS_MAX; i++) {
        ce_adc_sub *e = &s->e[i];
        float mcu_volts, filtered;

        if (!e->sensor)
            continue;
        if (!ce_adc_raw_volts(h, e->channel, &mcu_volts))
            continue;
        e->sensor_volts = mcu_volts * e->volts_per_adc_volt;
        /* the very first update primes the filter as if the value had been there a long
           time: no slow ramp-up after start-up */
        if (!e->has_updated) {
            ce_adc_lp_cook(&e->filter, e->sensor_volts);
            e->has_updated = 1u;
        }
        filtered = ce_adc_lp_filter(&e->filter, e->sensor_volts);
        if (e->post)
            e->post(e->sensor, filtered, now);
    }
}

/* ---- MCU temperature, Vref, Vbat ---- */
void ce_adc_mcu_init(ce_adc_mcu *m)
{
    unsigned i;

    for (i = 0; i < CE_ADC_MCU_OVS; i++)
        m->temp[i] = m->vref[i] = m->vbat[i] = 0u;
    m->n = 0u;
    m->pos = 0u;
}

void ce_adc_mcu_push(ce_adc_mcu *m, unsigned temp_raw, unsigned vref_raw, unsigned vbat_raw)
{
    m->temp[m->pos] = (p_u16)(temp_raw > 65535u ? 65535u : temp_raw);
    m->vref[m->pos] = (p_u16)(vref_raw > 65535u ? 65535u : vref_raw);
    m->vbat[m->pos] = (p_u16)(vbat_raw > 65535u ? 65535u : vbat_raw);
    m->pos = (p_u8)((m->pos + 1u) % CE_ADC_MCU_OVS);
    if (m->n < CE_ADC_MCU_OVS)
        m->n++;
}

static p_u32 sum4(const p_u16 *a)
{
    unsigned i;
    p_u32 s = 0u;

    for (i = 0; i < CE_ADC_MCU_OVS; i++)
        s += a[i];
    return s;
}

float ce_adc_mcu_temp(const ce_adc_mcu *m, float vcc)
{
    float volts, degrees;

    if (m->n == 0u)
        return 0.0f;
    volts = (float)sum4(m->temp) / (float)((p_u32)CE_ADC_MAX_VALUE * m->n);
    volts *= vcc;
    volts -= 0.760f;                    /* the sensor reads 0.76 V at 25 deg C */
    degrees = volts / 0.0025f;          /* 2.5 mV per degree */
    degrees += 25.0f;
    return degrees;
}

float ce_adc_mcu_vref(const ce_adc_mcu *m)
{
    p_u32 sum = sum4(m->vref);

    if (m->n == 0u || sum == 0u)
        return 0.0f;
    /* the internal reference is 1.21 V: sum / (4095 * n) * Vref+ = 1.21 */
    return 1.21f * (float)((p_u32)CE_ADC_MAX_VALUE * m->n) / (float)sum;
}

float ce_adc_mcu_vbat(const ce_adc_mcu *m, float vcc, int mult)
{
    float v;

    if (m->n == 0u)
        return 0.0f;
    v = (float)sum4(m->vbat) * (float)mult / (float)((p_u32)CE_ADC_MAX_VALUE * m->n);
    return v * vcc;
}
