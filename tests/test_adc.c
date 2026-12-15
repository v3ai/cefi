/* test_adc.c - the ADC layer (src/core/ce_adc.c). The first groups are rusEFI's own
 * unit tests, translated: unit_tests/tests/test_adc_callbacks.cpp,
 * test_adc_channel_map.cpp, test_adc_offchip.cpp, test_adc_sample_buffer.cpp,
 * test_adc_shared_sampler.cpp and the Biquad tests of util/test_biquad.cpp, with
 * rusEFI's expected values; then the subscription, voltage and MCU sensor code, which
 * rusEFI covers only through its sensor tests. */
#include "t.h"
#include "ce_adc.h"
#include "ce_fmath.h"

#define FNEAR(a, b, tol) CHECK(ce_fabs((a) - (b)) <= (tol))

/* ---- AdcCallbacks ---- */
static int checked;
static p_bool never_called(void *ctx)
{
    (void)ctx;
    checked = 1;
    return P_FALSE;
}
static p_bool half(void *ctx)
{
    (void)ctx;
    return P_FALSE;
}
static p_bool full(void *ctx)
{
    (void)ctx;
    return P_TRUE;
}

static void t_callbacks(void)
{
    checked = 0;
    CHECK(ce_adc_cb_process(P_FALSE, never_called, 0));     /* LinearCompletionIsAccepted */
    CHECK(!checked);
    CHECK(!ce_adc_cb_process(P_TRUE, half, 0));              /* CircularHalfCompletionIsIgnored */
    CHECK(ce_adc_cb_process(P_TRUE, full, 0));               /* CircularFullCompletionIsAccepted */
}

/* ---- AdcChannelMap ---- */
static void t_map(void)
{
    static const unsigned masks[3] = { 1u, 2u, 4u };
    unsigned m, i;
    int ch;

    /* Adc3OnlyInputs */
    EQ(ce_adc_stm32_index(1u, CE_ADC_N(32)), -1);
    EQ(ce_adc_stm32_index(1u, CE_ADC_N(39)), -1);
    EQ(ce_adc_stm32_index(2u, CE_ADC_N(32)), -1);
    EQ(ce_adc_stm32_index(2u, CE_ADC_N(39)), -1);
    EQ(ce_adc_stm32_index(4u, CE_ADC_N(32)), 4);
    EQ(ce_adc_stm32_index(4u, CE_ADC_N(39)), 15);

    /* AllControllerMembershipsAndSequencePositions: every converter has 16 inputs, in
       map order, and the positions count up without gaps */
    for (m = 0; m < 3u; m++) {
        int expected = 0;
        for (i = 0; i < CE_ADC_MAP_N; i++) {
            int c = ce_adc_stm32_channel_at(0xFFu, i);       /* all converters: the map order */
            if (ce_adc_stm32_index(masks[m], c) >= 0) {
                EQ(ce_adc_stm32_index(masks[m], c), expected);
                expected++;
            }
        }
        EQ(expected, 16);
        EQ(ce_adc_stm32_count(masks[m]), 16);
        EQ(ce_adc_stm32_index(masks[m], CE_ADC_NONE), -1);
        EQ(ce_adc_stm32_index(masks[m], CE_ADC_N(16)), -1);
    }
    EQ(ce_adc_stm32_index(0u, CE_ADC_0), -1);

    /* the sequence and the inverse agree, and a channel's pin maps back to it */
    for (m = 0; m < 3u; m++) {
        for (i = 0; i < 16u; i++) {
            ch = ce_adc_stm32_channel_at(masks[m], i);
            EQ(ce_adc_stm32_index(masks[m], ch), (int)i);
        }
        EQ(ce_adc_stm32_channel_at(masks[m], 16u), CE_ADC_ERROR);
    }
    for (ch = CE_ADC_0; ch <= CE_ADC_39; ch++) {
        unsigned port, bit;
        if (ce_adc_stm32_pin(ch, &port, &bit) == 0) {
            EQ(ce_adc_stm32_from_pin(port, bit), ch);
        } else {
            CHECK(ch >= CE_ADC_16 && ch < CE_ADC_32);        /* only the muxed ones have none */
        }
    }
    {
        unsigned port = 9u, bit = 9u;
        EQ(ce_adc_stm32_pin(CE_ADC_0, &port, &bit), 0);      /* EFI_ADC_0 = PA0 */
        EQ(port, 0);
        EQ(bit, 0);
        EQ(ce_adc_stm32_pin(CE_ADC_N(14), &port, &bit), 0);  /* EFI_ADC_14 = PC4 */
        EQ(port, 2);
        EQ(bit, 4);
        EQ(ce_adc_stm32_pin(CE_ADC_N(39), &port, &bit), 0);  /* EFI_ADC_39 = PF5 */
        EQ(port, 5);
        EQ(bit, 5);
        EQ(ce_adc_stm32_from_pin(3u, 3u), CE_ADC_ERROR);     /* PD3 is not an ADC pin */
    }
    /* what the SQR registers take: PA4 = IN4, PC4 = IN14, PF6 = ADC3 IN4, PF5 = ADC3 IN15 */
    EQ(ce_adc_hw_input(CE_ADC_N(4)), 4);
    EQ(ce_adc_hw_input(CE_ADC_N(14)), 14);
    EQ(ce_adc_hw_input(CE_ADC_N(32)), 4);
    EQ(ce_adc_hw_input(CE_ADC_N(39)), 15);
    EQ(ce_adc_hw_input(CE_ADC_N(20)), -1);

    CHECK(!ce_adc_valid(CE_ADC_NONE));
    CHECK(ce_adc_valid(CE_ADC_0));
    CHECK(ce_adc_valid(CE_ADC_47));
    CHECK(!ce_adc_valid(CE_ADC_TOTAL));
    CHECK(!ce_adc_valid(CE_ADC_ERROR));
    CHECK(ce_adc_onchip(CE_ADC_39) && !ce_adc_offchip(CE_ADC_39));
    CHECK(ce_adc_offchip(CE_ADC_40) && !ce_adc_onchip(CE_ADC_40));
}

/* ---- AdcSampleBuffer ---- */
static void t_buffer(void)
{
    volatile p_u16 memory[40];
    unsigned i;

    for (i = 0; i < 40u; i++)
        memory[i] = 0;
    memory[0] = 123;
    memory[15] = 4095;
    memory[32] = 2310;
    memory[39] = 3210;
    /* UnsupportedAdc3ChannelIsInvalid */
    EQ(ce_adc_slow_read(memory, 16, 0), 123);
    EQ(ce_adc_slow_read(memory, 16, 15), 4095);
    EQ(ce_adc_slow_read(memory, 16, CE_ADC_N(32) - CE_ADC_0), -1);
    EQ(ce_adc_slow_read(memory, 16, CE_ADC_N(39) - CE_ADC_0), -1);
    EQ(ce_adc_slow_read(memory, 16, CE_ADC_NONE - CE_ADC_0), -1);
    EQ(ce_adc_slow_read(memory, 16, 16), -1);
    /* PortSpecificCapacity */
    for (i = 0; i < 40u; i++)
        memory[i] = 0;
    memory[31] = 1023;
    memory[39] = 4095;
    EQ(ce_adc_slow_read(memory, 32, 31), 1023);
    EQ(ce_adc_slow_read(memory, 32, 32), -1);
    EQ(ce_adc_slow_read(memory, 40, 39), 4095);
    EQ(ce_adc_slow_read(memory, 40, 40), -1);
    EQ(ce_adc_slow_read(memory, 0, 0), -1);
}

/* ---- AdcSharedSampler (the template instances <2,2> and <1,2>) ---- */
static void t_shared(void)
{
    ce_adc_shared s;
    p_u16 samples[4];
    p_u32 now;

    /* StartupAndCompleteBatchOnly */
    ce_adc_shared_init(&s, 2, 2);
    samples[0] = 100; samples[1] = 2000; samples[2] = 300; samples[3] = 4000;
    EQ(ce_adc_shared_read(&s, 0, 0, 6), -1);
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 10));
    CHECK(!ce_adc_shared_try_start(&s, P_TRUE, 11));
    EQ(ce_adc_shared_read(&s, 1, 11, 6), -1);
    ce_adc_shared_complete(&s, samples, 12);
    CHECK(!ce_adc_shared_active(&s));
    EQ(ce_adc_shared_read(&s, 0, 12, 6), 200);
    EQ(ce_adc_shared_read(&s, 1, 12, 6), 3000);
    EQ(ce_adc_shared_read(&s, 2, 12, 6), -1);
    EQ(ce_adc_shared_read(&s, 0, 11, 6), -1);
    EQ(ce_adc_shared_read(&s, 0, 17, 6), 200);       /* repeated reads cannot keep a stalled DMA alive */
    EQ(ce_adc_shared_read(&s, 0, 18, 6), -1);

    /* KnockPreemptsPartialTemperatureBatch */
    ce_adc_shared_init(&s, 2, 2);
    samples[0] = 100; samples[1] = 200; samples[2] = 100; samples[3] = 200;
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 0));
    ce_adc_shared_complete(&s, samples, 1);
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 2));
    samples[0] = 4000;                               /* one DMA row overwritten by the knock window */
    samples[1] = 4000;
    ce_adc_shared_cancel(&s);
    CHECK(!ce_adc_shared_active(&s));
    ce_adc_shared_complete(&s, samples, 3);           /* a cancelled batch cannot publish */
    EQ(ce_adc_shared_read(&s, 0, 3, 6), 100);
    EQ(ce_adc_shared_read(&s, 1, 3, 6), 200);
    CHECK(!ce_adc_shared_try_start(&s, P_FALSE, 4));
    EQ(ce_adc_shared_read(&s, 0, 7, 6), -1);
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 8));
    samples[2] = 2000;
    samples[3] = 1000;
    ce_adc_shared_complete(&s, samples, 9);
    EQ(ce_adc_shared_read(&s, 0, 9, 6), 3000);
    EQ(ce_adc_shared_read(&s, 1, 9, 6), 2500);

    /* ErrorAndLostInterruptRecovery */
    ce_adc_shared_init(&s, 1, 2);
    samples[0] = 4095; samples[1] = 4095;
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 0));
    ce_adc_shared_complete(&s, samples, 1);
    EQ(ce_adc_shared_read(&s, 0, 1, 6), 4095);
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 2));
    CHECK(!ce_adc_shared_timed_out(&s, 3, 2));
    CHECK(ce_adc_shared_timed_out(&s, 4, 2));
    ce_adc_shared_cancel(&s);
    ce_adc_shared_fail(&s);
    EQ(ce_adc_shared_read(&s, 0, 4, 6), -1);
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 5));
    ce_adc_shared_fail(&s);
    CHECK(!ce_adc_shared_active(&s));
    ce_adc_shared_complete(&s, samples, 6);
    EQ(ce_adc_shared_read(&s, 0, 6, 6), -1);
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 7));
    ce_adc_shared_complete(&s, samples, 8);
    EQ(ce_adc_shared_read(&s, 0, 8, 6), 4095);

    /* SustainedKnockOwnershipNeverStartsOrRefreshesSlowBatch */
    ce_adc_shared_init(&s, 1, 2);
    samples[0] = 1234; samples[1] = 1234;
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 0));
    ce_adc_shared_complete(&s, samples, 1);
    for (now = 2; now < 100u; now++) {
        CHECK(!ce_adc_shared_try_start(&s, P_FALSE, now));
        EQ(ce_adc_shared_read(&s, 0, now, 6), now < 7u ? 1234 : -1);
    }
    /* the clock wraps: ages are differences */
    ce_adc_shared_init(&s, 1, 2);
    CHECK(ce_adc_shared_try_start(&s, P_TRUE, 0xFFFFFFFEUL));
    CHECK(ce_adc_shared_timed_out(&s, 3, 5));
    ce_adc_shared_complete(&s, samples, 0xFFFFFFFFUL);
    EQ(ce_adc_shared_read(&s, 0, 2, 6), 1234);
    EQ(ce_adc_shared_read(&s, 0, 5, 6), -1);
    /* sizes are clamped, not trusted */
    ce_adc_shared_init(&s, 99, 99);
    EQ(s.channels, CE_ADC_SH_MAXCH);
    EQ(s.depth, CE_ADC_SH_MAXDEPTH);
    ce_adc_shared_init(&s, 0, 0);
    EQ(s.channels, 1);
    EQ(s.depth, 1);
}

/* ---- OffchipAdc ---- */
typedef struct { unsigned last; int valid; int raw; float voltage; } fake_chip;
static int fake_read(void *ctx, unsigned channel, ce_adc_sample *out)
{
    fake_chip *c = (fake_chip *)ctx;

    c->last = channel;
    if (!c->valid)
        return -1;
    out->raw = c->raw;
    out->voltage = c->voltage;
    return 0;
}

static void t_offchip(void)
{
    ce_adc_off o;
    fake_chip a, b;
    ce_adc_chip ca, cb;
    ce_adc_sample s;
    int i;

    a.last = 0; a.valid = 1; a.raw = 32768; a.voltage = 2.5f;
    b = a;
    ca.read = fake_read; ca.ctx = &a;
    cb.read = fake_read; cb.ctx = &b;

    /* UnregisteredAndInvalidChannels */
    ce_adc_off_reset(&o);
    for (i = 0; i <= CE_ADC_ERROR; i++) {
        CHECK(!ce_adc_off_read(&o, i, &s));
        EQ(ce_adc_off_pin(&o, i), -1);
    }

    /* AllEightChannelsAndNativeVoltage (pins: the board's numbering, 100 + i here) */
    ce_adc_off_reset(&o);
    CHECK(ce_adc_off_register(&o, CE_ADC_40, &ca, 100, 8));
    for (i = 0; i < 8; i++) {
        CHECK(ce_adc_off_read(&o, CE_ADC_40 + i, &s));
        EQ(a.last, i);
        EQ(s.raw, 32768);
        FNEAR(s.voltage, 2.5f, 1e-6f);
        EQ(ce_adc_off_pin(&o, CE_ADC_40 + i), 100 + i);
    }
    a.valid = 0;
    CHECK(!ce_adc_off_read(&o, CE_ADC_40, &s));
    a.valid = 1;
    a.raw = 0;
    a.voltage = 0.0f;
    CHECK(ce_adc_off_read(&o, CE_ADC_47, &s));
    FNEAR(s.voltage, 0.0f, 1e-6f);

    /* RejectsInvalidRangesAndOverlapsWithoutPartialRegistration */
    ce_adc_off_reset(&o);
    CHECK(!ce_adc_off_register(&o, CE_ADC_39, &ca, 100, 8));
    CHECK(!ce_adc_off_register(&o, CE_ADC_40, &ca, 100, 0));
    CHECK(!ce_adc_off_register(&o, CE_ADC_40, &ca, -2, 2));       /* pin number outside 16 bit */
    CHECK(!ce_adc_off_register(&o, CE_ADC_40, &ca, 32767, 2));
    CHECK(ce_adc_off_register(&o, CE_ADC_40, &ca, 32760, 8));
    ce_adc_off_reset(&o);
    CHECK(!ce_adc_off_register(&o, CE_ADC_N(41), &ca, 100, 8));
    CHECK(!ce_adc_off_register(&o, CE_ADC_ERROR, &ca, 100, 1));
    CHECK(ce_adc_off_register(&o, CE_ADC_N(44), &ca, 100, 4));
    CHECK(!ce_adc_off_register(&o, CE_ADC_40, &cb, 200, 8));
    CHECK(!ce_adc_off_read(&o, CE_ADC_40, &s));
    CHECK(ce_adc_off_register(&o, CE_ADC_40, &cb, 200, 4));
    b.voltage = 3.3f;
    a.voltage = 2.5f;
    CHECK(ce_adc_off_read(&o, CE_ADC_N(43), &s));
    FNEAR(s.voltage, 3.3f, 1e-6f);
    CHECK(ce_adc_off_read(&o, CE_ADC_47, &s));
    FNEAR(s.voltage, 2.5f, 1e-6f);
}

/* ---- Biquad (lowpass part) ---- */
static float dc_gain(float fs, float fc, float input, int steady)
{
    ce_biquad f;
    float out = 0.0f;
    int i;

    ce_biquad_init(&f);
    CHECK(ce_biquad_lowpass(&f, fs, fc) == 0);
    if (steady)
        ce_biquad_cook_steady_state(&f, input);
    for (i = 0; i < 100000; i++)
        out = ce_biquad_filter(&f, input);
    return out / input;
}

static void t_biquad(void)
{
    static const float inputs[5] = { 1.0f, 2.5f, 25.0f, 100.0f, -10.0f };
    ce_biquad f;
    float filtered = 0.0f, out;
    unsigned i;
    int s, bad;

    /* util.biQuad: ~1 Hz bandwidth on a 1 Hz sensor, 0.01 */
    ce_biquad_init(&f);
    CHECK(ce_biquad_lowpass(&f, 1.0f, 0.01f) == 0);
    for (i = 0; i < 10000u; i++)
        filtered = ce_biquad_filter(&f, 25.0f);
    FNEAR(filtered, 25.0f, 0.1f);
    t_mix_u32((p_u32)ce_f2i(filtered * 1000.0f));

    /* LowpassSensorScale */
    for (i = 0; i < 5u; i++)
        for (s = 0; s < 2; s++)
            FNEAR(dc_gain(1000.0f, 1.0f, inputs[i], s), 1.0f, 1e-3f);
    /* LowpassDcGain */
    FNEAR(dc_gain(500.0f, 200.0f, 2.5f, 1), 1.0f, 1e-3f);
    FNEAR(dc_gain(500.0f, 10.0f, 2.5f, 1), 1.0f, 1e-3f);
    FNEAR(dc_gain(500.0f, 2.0f, 2.5f, 1), 1.0f, 1e-3f);
    FNEAR(dc_gain(500.0f, 0.5f, 2.5f, 1), 1.0f, 1e-3f);
    FNEAR(dc_gain(1000.0f, 2.0f, 2.5f, 1), 1.0f, 1e-3f);
    FNEAR(dc_gain(1000.0f, 1.0f, 2.5f, 1), 1.0f, 1e-3f);
    FNEAR(dc_gain(1.0f, 0.35f, 2.5f, 1), 1.0f, 1e-3f);
    FNEAR(dc_gain(1.0f, 0.001f, 2.5f, 1), 1.0f, 1e-3f);

    /* LowpassSettles: the slowest filter allowed stays bounded and settles */
    ce_biquad_init(&f);
    CHECK(ce_biquad_lowpass(&f, 1000.0f, 1.0f) == 0);
    bad = 0;
    for (i = 0; i < 1000000u; i++) {
        out = ce_biquad_filter(&f, 1.0f);
        if (!(out >= 0.0f && out <= 1.01f))
            bad++;
    }
    EQ(bad, 0);
    FNEAR(ce_biquad_filter(&f, 1.0f), 1.0f, 1e-3f);

    /* RejectsUnsupportedCutoff / AcceptsCutoffBoundaries (rusEFI: a fatal error) */
    CHECK(ce_biquad_lowpass(&f, 1000.0f, 0.0f) != 0);
    CHECK(ce_biquad_lowpass(&f, 1000.0f, 0.1f) != 0);
    CHECK(ce_biquad_lowpass(&f, 1000.0f, 401.0f) != 0);
    CHECK(ce_biquad_lowpass(&f, 1000.0f, 1.0f) == 0);
    CHECK(ce_biquad_lowpass(&f, 1000.0f, 400.0f) == 0);
}

/* ---- the hub, subscriptions ---- */
typedef struct { float last; p_u32 count; p_u32 at; } sink;
static void post(void *sensor, float volts, p_u32 now)
{
    sink *k = (sink *)sensor;

    k->last = volts;
    k->count++;
    k->at = now;
}

static void t_subs(void)
{
    volatile p_u16 slow[16];
    ce_adc_hub h;
    ce_adc_subs subs;
    ce_adc_off dummy_off;
    sink k[CE_ADC_SUBS_MAX + 1];
    ce_adc_sub *e;
    float v;
    unsigned i;
    int j;

    (void)dummy_off;
    for (i = 0; i < 16u; i++)
        slow[i] = 0;
    slow[3] = 2048;                                  /* channel 4 (PA3) */
    slow[5] = 4095;
    {
        float dv, dd;
        ce_adc_hub_defaults(&dv, &dd);               /* rusEFI: adcVcc 3.0, divider 2 */
        FNEAR(dv, 3.0f, 1e-6f);
        FNEAR(dd, 2.0f, 1e-6f);
    }
    ce_adc_hub_init(&h, slow, 16, 3.3f, 1.56f);      /* Proteus: adcVcc 3.3, divider 1.56 */

    /* adcRawValueToRawVoltage and the scaled voltage */
    FNEAR(ce_adc_raw_to_volts(&h, 4095), 3.3f, 1e-5f);
    FNEAR(ce_adc_raw_to_volts(&h, 2048), 1.6504f, 1e-3f);
    CHECK(ce_adc_raw_volts(&h, CE_ADC_N(3), &v));
    FNEAR(v, 1.6504f, 1e-3f);
    CHECK(ce_adc_scaled_volts(&h, CE_ADC_N(3), &v));
    FNEAR(v, 1.6504f * 1.56f, 2e-3f);
    t_mix_u32((p_u32)ce_f2i(v * 1000.0f));
    CHECK(!ce_adc_raw_volts(&h, CE_ADC_N(20), &v));  /* no sample: past the buffer */
    CHECK(!ce_adc_raw_volts(&h, CE_ADC_NONE, &v));
    CHECK(!ce_adc_raw_volts(&h, CE_ADC_40, &v));     /* off-chip, none registered */
    h.analog_bad = 1;                                /* board analog health: on-chip inputs invalid */
    CHECK(!ce_adc_raw_volts(&h, CE_ADC_N(3), &v));
    h.analog_bad = 0;

    /* subscribe: the divider default, the filter primed by the first update */
    ce_adc_subs_init(&subs, (float)CE_ADC_SLOW_RATE);
    k[0].last = 0.0f; k[0].count = 0;
    CHECK(ce_adc_subscribe(&subs, &h, &k[0], post, CE_ADC_NONE, 10.0f, 0.0f) == 0);   /* no channel */
    CHECK(ce_adc_subscribe(&subs, &h, &k[0], post, CE_ADC_TOTAL, 10.0f, 0.0f) == 0);
    CHECK(ce_adc_subscribe(&subs, &h, &k[0], post, CE_ADC_N(3), 0.1f, 0.0f) == 0);    /* cutoff unusable */
    CHECK(subs.e[0].sensor == 0);
    e = ce_adc_subscribe(&subs, &h, &k[0], post, CE_ADC_N(3), 10.0f, 0.0f);
    CHECK(e != 0);
    FNEAR(e->volts_per_adc_volt, 1.56f, 1e-6f);
    CHECK(ce_adc_subscribe(&subs, &h, &k[0], post, CE_ADC_N(3), 10.0f, 0.0f) == e);   /* same: kept */
    ce_adc_subs_update(&subs, &h, 1000u);
    EQ(k[0].count, 1);
    EQ(k[0].at, 1000);
    FNEAR(k[0].last, 1.6504f * 1.56f, 2e-3f);        /* no ramp from zero */
    for (i = 0; i < 50u; i++)
        ce_adc_subs_update(&subs, &h, 1001u + i);
    FNEAR(k[0].last, 1.6504f * 1.56f, 2e-3f);
    /* a step settles to the new value */
    slow[3] = 4095;
    for (i = 0; i < 500u; i++)
        ce_adc_subs_update(&subs, &h, 2000u + i);
    FNEAR(k[0].last, 3.3f * 1.56f, 5e-3f);
    t_mix_u32((p_u32)ce_f2i(k[0].last * 1000.0f));
    /* ResetFilters: primed again at the current value */
    slow[3] = 1024;
    ce_adc_subs_reset_filters(&subs);
    ce_adc_subs_update(&subs, &h, 3000u);
    FNEAR(k[0].last, ce_adc_raw_to_volts(&h, 1024) * 1.56f, 2e-3f);
    /* an invalid sample is skipped, not posted */
    h.analog_bad = 1;
    i = k[0].count;
    ce_adc_subs_update(&subs, &h, 3001u);
    EQ(k[0].count, i);
    h.analog_bad = 0;
    /* explicit volts per adc volt wins; a changed channel re-subscribes */
    e = ce_adc_subscribe(&subs, &h, &k[0], post, CE_ADC_N(5), 5.0f, 2.0f);
    CHECK(e != 0 && e == &subs.e[0]);
    FNEAR(e->volts_per_adc_volt, 2.0f, 1e-6f);
    EQ(e->channel, CE_ADC_N(5));
    /* UnsubscribeSensor(sensor, newChannel): only when the channel differs */
    EQ(ce_adc_unsubscribe_if_changed(&subs, &k[0], CE_ADC_N(5)), CE_ADC_NONE);
    CHECK(subs.e[0].sensor == &k[0]);
    EQ(ce_adc_unsubscribe_if_changed(&subs, &k[0], CE_ADC_N(6)), CE_ADC_N(5));
    CHECK(subs.e[0].sensor == 0);
    EQ(ce_adc_unsubscribe(&subs, &k[0]), CE_ADC_NONE);      /* not subscribed any more */

    /* a full table is an error, and nothing else changes */
    ce_adc_subs_init(&subs, (float)CE_ADC_SLOW_RATE);
    for (j = 0; j < CE_ADC_SUBS_MAX; j++)
        CHECK(ce_adc_subscribe(&subs, &h, &k[j], post, CE_ADC_N(j % 16), 10.0f, 1.0f) != 0);
    CHECK(ce_adc_subscribe(&subs, &h, &k[CE_ADC_SUBS_MAX], post, CE_ADC_N(1), 10.0f, 1.0f) == 0);
    EQ(subs.full_errors, 1);
    EQ(ce_adc_unsubscribe(&subs, &k[4]), CE_ADC_N(4));
    CHECK(ce_adc_subscribe(&subs, &h, &k[CE_ADC_SUBS_MAX], post, CE_ADC_N(1), 10.0f, 1.0f) != 0);

    /* off-chip channels subscribe like any other */
    {
        fake_chip fc;
        ce_adc_chip chip;
        ce_adc_subs s2;
        sink ks;

        fc.last = 0; fc.valid = 1; fc.raw = 1000; fc.voltage = 1.5f;
        chip.read = fake_read; chip.ctx = &fc;
        CHECK(ce_adc_off_register(&h.off, CE_ADC_40, &chip, 50, 4));
        ce_adc_subs_init(&s2, (float)CE_ADC_SLOW_RATE);
        ks.count = 0; ks.last = 0.0f;
        CHECK(ce_adc_subscribe(&s2, &h, &ks, post, CE_ADC_N(41), 20.0f, 0.0f) != 0);
        ce_adc_subs_update(&s2, &h, 5u);
        EQ(ks.count, 1);
        FNEAR(ks.last, 1.5f * 1.56f, 1e-3f);
    }

    /* Vref diagnostics: +/-10 % of adcVcc */
    EQ(ce_adc_vref_diag(3.3f, 3.3f), 0);
    EQ(ce_adc_vref_diag(3.7f, 3.3f), CE_ADC_DTC_VREF_HIGH);
    EQ(ce_adc_vref_diag(2.9f, 3.3f), CE_ADC_DTC_VREF_LOW);
}

/* ---- MCU temperature, Vref, Vbat ---- */
static void t_mcu(void)
{
    ce_adc_mcu m;
    unsigned i;

    ce_adc_mcu_init(&m);
    FNEAR(ce_adc_mcu_temp(&m, 3.3f), 0.0f, 1e-6f);
    FNEAR(ce_adc_mcu_vref(&m), 0.0f, 1e-6f);
    /* 0.76 V on a 3.3 V reference: 25 degrees (0.76 / 3.3 * 4095 = 943.1) */
    for (i = 0; i < 4u; i++)
        ce_adc_mcu_push(&m, 943u, 1500u, 1000u);
    FNEAR(ce_adc_mcu_temp(&m, 3.3f), 25.0f, 0.5f);
    /* the 1.21 V reference at 1500 counts: Vref+ = 1.21 * 4095 / 1500 = 3.303 V */
    FNEAR(ce_adc_mcu_vref(&m), 3.303f, 1e-3f);
    /* Vbat through the /2 (F40x) and /4 (F42x) divider */
    FNEAR(ce_adc_mcu_vbat(&m, 3.3f, 2), 2.0f * 1000.0f / 4095.0f * 3.3f, 1e-3f);
    FNEAR(ce_adc_mcu_vbat(&m, 3.3f, 4), 4.0f * 1000.0f / 4095.0f * 3.3f, 1e-3f);
    t_mix_u32((p_u32)ce_f2i(ce_adc_mcu_temp(&m, 3.3f) * 1000.0f));
    t_mix_u32((p_u32)ce_f2i(ce_adc_mcu_vref(&m) * 1000.0f));
    /* the average covers the last four samples; fewer than four count as what they are */
    ce_adc_mcu_init(&m);
    ce_adc_mcu_push(&m, 1000u, 1500u, 1000u);
    FNEAR(ce_adc_mcu_vref(&m), 3.303f, 1e-3f);
    for (i = 0; i < 4u; i++)
        ce_adc_mcu_push(&m, 2000u, 3000u, 1000u);
    FNEAR(ce_adc_mcu_vref(&m), 1.21f * 4095.0f / 3000.0f, 1e-3f);
}

/* ---- slow averaging (readBatch): 8 rows of 16 channels ---- */
static void t_slow_avg(void)
{
    volatile p_u16 dma[CE_ADC_SLOW_OVERSAMPLE * 16];
    p_u16 out[16];
    unsigned i, j;

    for (j = 0; j < CE_ADC_SLOW_OVERSAMPLE; j++) {
        for (i = 0; i < 16u; i++)
            dma[j * 16u + i] = (p_u16)(i * 100u + j);
        dma[j * 16u + 0u] = (j == 0u) ? 1u : 0u;   /* sum 1 / 8 truncates to 0 */
        dma[j * 16u + 15u] = 4095u;                /* 8 * 4095 = 32760 does not overflow */
    }
    dma[1u * 16u + 1u] = 107u;                     /* channel 1: 100,107,102,103,...,107 */
    ce_adc_slow_average(dma, 16u, CE_ADC_SLOW_OVERSAMPLE, out);
    EQ(out[0], 0);
    /* channel 1: 100 + 107 + 102 + 103 + 104 + 105 + 106 + 107 = 834; 834 / 8 = 104.25 */
    EQ(out[1], 104);
    /* channel i: 800 i + 28 over 8 rows = 100 i + 3 (3.5 truncated) */
    EQ(out[2], 203);
    EQ(out[9], 903);
    EQ(out[14], 1403);
    EQ(out[15], 4095);
    /* depth 1 is the first row itself, depth 0 gives zeros */
    ce_adc_slow_average(dma, 16u, 1u, out);
    EQ(out[1], 100);
    EQ(out[14], 1400);
    ce_adc_slow_average(dma, 4u, 0u, out);
    EQ(out[3], 0);
    for (i = 0; i < 4u; i++)
        t_mix_u32((p_u32)out[i]);
}

void test_adc(void)
{
    t_callbacks();
    t_map();
    t_buffer();
    t_shared();
    t_offchip();
    t_biquad();
    t_subs();
    t_mcu();
    t_slow_avg();
}
