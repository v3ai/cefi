/* ce_swknock.c - the signal side of software knock (universal C).
 * Translated from rusEFI controllers/sensors/impl/software_knock.cpp and
 * controllers/engine_cycle/knock_logic.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * What it is and where it differs from rusEFI: ce_swknock.h. Comments marked "rusEFI:"
 * name the C++ they stand for. */
#include <string.h>
#include "ce_swknock.h"
#include "ce_fmath.h"

#define SW_PI 3.14159265358979323846f

void ce_swknock_hw_defaults(ce_swknock_hw *h)
{
    memset(h, 0, sizeof(*h));
    h->adc_vcc = 3.3f;
    h->sample_rate = 84000000.0f / (4.0f * (84.0f + 12.0f));
}

float ce_swknock_bore_khz(float bore)
{
    return 900.0f / (SW_PI * bore / 2.0f);
}

void ce_swknock_init(ce_swknock *s, const ce_swknock_hw *h, ce_cplx *fft, float *window)
{
    memset(s, 0, sizeof(*s));
    s->hw = *h;
    ce_biquad_init(&s->filter);
    s->fft = fft;
    s->window = window;
}

int ce_swknock_configure(ce_swknock *s, const ce_cfg *c)
{
    float frequency_hz, freq, freq_step = 0.0f;
    unsigned i;
    int min_diff = CE_SWKNOCK_START_HZ, freq_start = 0, diff;

    s->ok = P_FALSE;
    s->frequency_hz = 0.0f;
    s->start_index = 0u;
    s->freq_start = 0u;
    s->freq_step = 0.0f;
    ce_biquad_init(&s->filter);
    if (!CE_B(c, enableSoftwareKnock))
        return 0;

    if (c->knockFrequency > 0.01f) {
        frequency_hz = c->knockFrequency;
    } else {
        if (!(c->cylinderBore > 0.0f))
            return -1;          /* neither a frequency nor a bore: rusEFI divides by zero */
        frequency_hz = 1000.0f * ce_swknock_bore_khz(c->cylinderBore);
        frequency_hz = CE_B(c, knockDetectionUseDoubleFrequency) ? 2.0f * frequency_hz : frequency_hz;
    }
    /* a centre frequency this far below the sample rate cannot be represented by the filter */
    if (ce_fisnan(frequency_hz) || frequency_hz < s->hw.sample_rate / 1000.0f)
        return -1;
    if (ce_biquad_bandpass(&s->filter, s->hw.sample_rate, frequency_hz, 3.0f) != 0)
        return -1;
    s->frequency_hz = frequency_hz;

    if (CE_B(c, enableKnockSpectrogram) && s->fft != 0 && s->window != 0) {
        ce_fft_blackmanharris(s->window, CE_SWKNOCK_FFT, P_TRUE);
        /* the bin nearest 4 kHz is the first shown; the step is the one to the next */
        for (i = 0u; i < CE_SWKNOCK_FFT / 2u; i++) {
            freq = (float)i * s->hw.sample_rate / (float)CE_SWKNOCK_FFT;
            diff = (int)ce_f2i(ce_fabs(freq - (float)CE_SWKNOCK_START_HZ));
            /* the next after the first shown index */
            if (i == s->start_index + 1u)
                freq_step = ce_fabs(freq - (float)freq_start);
            if (diff < min_diff) {
                min_diff = diff;
                s->start_index = i;
                freq_start = ce_f2i(freq);
            }
        }
        s->freq_start = (p_u16)(freq_start < 0 ? 0 : (freq_start > 65535 ? 65535 : freq_start));
        s->freq_step = freq_step;
    }
    s->ok = P_TRUE;
    return 0;
}

unsigned ce_swknock_sample_count(const ce_swknock *s, float seconds)
{
    float n = seconds * s->hw.sample_rate;
    unsigned u;

    /* clampF(100, n, 1800), then 0xFFFFFFFE & the size_t: an even count */
    if (ce_fisnan(n) || n < 100.0f)
        n = 100.0f;
    if (n > (float)CE_SWKNOCK_BUFFER)
        n = (float)CE_SWKNOCK_BUFFER;
    u = (unsigned)ce_f2u(n);
    return u & 0xFFFFFFFEu;
}

float ce_swknock_process(ce_swknock *s, const p_u16 *samples, unsigned count, int adc_bits)
{
    float ratio = s->hw.adc_vcc / (adc_bits >= 16 ? 65535.0f : 4095.0f);
    float sum_sq = 0.0f, volts, filtered, mean, db;
    unsigned i;

    if (count == 0u)
        return -100.0f;
    /* the steady state at vcc / 2, so that there is no step when samples begin */
    ce_biquad_cook_steady_state(&s->filter, s->hw.adc_vcc / 2.0f);
    /* the sum of squares of the filtered signal */
    for (i = 0u; i < count; i++) {
        volts = ratio * (float)samples[i];
        filtered = ce_biquad_filter(&s->filter, volts);
        sum_sq += filtered * filtered;
    }
    mean = sum_sq / (float)count;                 /* the mean of squares, not yet the root */
    db = ce_dsp_db10(mean);                       /* 10 log10: the RMS in dB */
    /* clamped to a reasonable range */
    if (db < -100.0f)
        db = -100.0f;
    if (db > 100.0f)
        db = 100.0f;
    return db;
}

p_u8 ce_swknock_to_db(float voltage)
{
    float db = 20.0f * ce_dsp_db10(voltage * voltage) + 40.0f;   /* 200 log10(v^2) + 40: best scaling for view */

    if (ce_fisnan(db) || db < 0.0f)
        db = 0.0f;
    if (db > 255.0f)
        db = 255.0f;
    return (p_u8)ce_f2u(db);
}

void ce_swknock_spectrum(ce_swknock *s, const ce_cfg *c, const p_u16 *samples, int adc_bits, int channel, int cyl)
{
    float ratio = s->hw.adc_vcc / (adc_bits >= 16 ? 65535.0f : 4095.0f);
    p_u8 i, a, b, cc, d, start;

    if (!CE_B(c, enableKnockSpectrogram) || s->fft == 0 || s->window == 0)
        return;
    if (CE_B(c, enableKnockSpectrogramFilter))
        (void)ce_fft_adc_filtered(&s->filter, s->window, ratio, c->knockSpectrumSensitivity, samples,
                                  s->fft, CE_SWKNOCK_FFT);
    else
        (void)ce_fft_adc(s->window, ratio, c->knockSpectrumSensitivity, samples, s->fft, CE_SWKNOCK_FFT);

    for (i = 0u; i < CE_SWKNOCK_WORDS; ++i) {
        /* rusEFI: uint8_t startIndex = spectrogramStartIndex + (i * 4): it wraps at 256 */
        start = (p_u8)((s->start_index + (unsigned)i * 4u) & 0xFFu);
        a = ce_swknock_to_db(ce_fft_amplitude(s->fft[start]));
        b = ce_swknock_to_db(ce_fft_amplitude(s->fft[start + 1u]));
        cc = ce_swknock_to_db(ce_fft_amplitude(s->fft[start + 2u]));
        d = ce_swknock_to_db(ce_fft_amplitude(s->fft[start + 3u]));
        s->spectrum[i] = ((p_u32)a << 24) | ((p_u32)b << 16) | ((p_u32)cc << 8) | (p_u32)d;
    }
    s->spectrum_chan_cyl = (p_u16)(((unsigned)channel << 8) | ((unsigned)cyl & 0xFFu));
}
