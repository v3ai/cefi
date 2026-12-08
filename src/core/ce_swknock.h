/* ce_swknock.h - the signal side of software knock: a window of ADC samples to a level in
 * dB, and the spectrogram (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   controllers/sensors/impl/software_knock.{h,cpp}   initSoftwareKnock,
 *       processLastKnockEvent, the sample count of onStartKnockSampling, toDb
 *   controllers/engine_cycle/knock_logic.h            bore2frequency
 *
 * rusEFI samples the knock sensor on an ADC into a buffer for a window of crank angle
 * after each spark (DMA, started by the knock controller), then a thread runs this: the
 * samples (in volts, biased to half the ADC supply) go through a band-pass biquad
 * centred on the knock frequency (from the bore, or set; the first or the second
 * harmonic), the mean of their squares in dB is the knock level the controller
 * (ce_knockc) takes. With the spectrogram on, the samples also go through an FFT, and 16
 * words of 4 packed bin levels go to the tuner. The ADC, the DMA and the thread are the
 * platform's (src/plat); a window is processed in one go here, a loop-pass-sized
 * step is ce_swknock_process.
 *
 * Deviations from rusEFI (also at the code): sinf/log10f are ce_dsp's; the biquad's
 * criticalError is a return value; an empty window gives -100 dB (rusEFI divides by
 * zero); the buffers are the caller's.
 */
#ifndef CE_SWKNOCK_H
#define CE_SWKNOCK_H

#include "port.h"
#include "ce_dsp.h"

P_BEGIN_DECLS

#define CE_SWKNOCK_BUFFER   1800   /* sampleBuffer[1800] */
#define CE_SWKNOCK_FFT      1024   /* FFT_SIZE */
#define CE_SWKNOCK_WORDS    16     /* COMPRESSED_SPECTRUM_PROTOCOL_SIZE */
#define CE_SWKNOCK_START_HZ 4000   /* START_SPECTRORGAM_FREQUENCY */

/* the settings; the tune fields of rusEFI named at each */
typedef struct ce_swknock_cfg {
    p_bool enable;                 /* enableSoftwareKnock */
    float frequency;               /* knockFrequency: Hz, used when above 0.01 */
    float bore;                    /* cylinderBore: mm, when knockFrequency is not set */
    p_bool double_frequency;       /* knockDetectionUseDoubleFrequency: second harmonic */
    float adc_vcc;                 /* adcVcc: V (3.3) */
    float sample_rate;             /* the board's KNOCK_SAMPLE_RATE: Hz */
    p_bool spectrogram;            /* enableKnockSpectrogram */
    p_bool spectrogram_filter;     /* enableKnockSpectrogramFilter */
    float spectrum_sensitivity;    /* knockSpectrumSensitivity (1.0 default) */
} ce_swknock_cfg;

/* rusEFI's defaults: off, no set frequency, second harmonic, spectrogram off, sensitivity 1;
   adc_vcc 3.3 and the sample rate of the F4 boards (84 MHz / (4 * (84 + 12))) */
void ce_swknock_cfg_defaults(ce_swknock_cfg *c);

typedef struct ce_swknock {
    ce_swknock_cfg cfg;
    ce_biquad filter;
    float frequency_hz;            /* the band-pass centre */
    p_bool ok;                     /* initialised: the filter is set */
    /* the spectrogram */
    ce_cplx *fft;                  /* CE_SWKNOCK_FFT bins, the caller's */
    float *window;                 /* CE_SWKNOCK_FFT floats, the caller's */
    unsigned start_index;          /* spectrogramStartIndex */
    p_u16 freq_start;              /* m_knockFrequencyStart: Hz of the first shown bin */
    float freq_step;               /* m_knockFrequencyStep: Hz between bins */
    p_u32 spectrum[CE_SWKNOCK_WORDS];   /* m_knockSpectrum: 4 bins of 8 bits each */
    p_u16 spectrum_chan_cyl;       /* m_knockSpectrumChannelCyl: channel << 8 | cylinder */
} ce_swknock;

/* rusEFI: bore2frequency(bore): 900 / (pi * bore / 2); the first harmonic in kHz for a
   bore in mm (78 mm: 7.3456 kHz) */
float ce_swknock_bore_khz(float bore);
/* rusEFI: initSoftwareKnock: the band-pass (Q 3) and, with the spectrogram, the window
   and the first shown bin (the one nearest 4 kHz). fft and window are caller buffers of
   CE_SWKNOCK_FFT entries (0 when the spectrogram is off). Returns 0, or -1 if the knock
   frequency cannot be represented at this sample rate (rusEFI: configError "Invalid knock
   band frequency", or the biquad's criticalError); nothing runs then. A disabled
   knock sensor returns 0 and does nothing. */
int ce_swknock_init(ce_swknock *s, const ce_swknock_cfg *c, ce_cplx *fft, float *window);
/* rusEFI: onStartKnockSampling: the number of samples of a window of `seconds`, an even
   count between 100 and the buffer's */
unsigned ce_swknock_sample_count(const ce_swknock *s, float seconds);
/* rusEFI: processLastKnockEvent without the spectrogram: the level of a window of count
   samples (ADC counts of adc_bits bits) in dB, -100 to 100. The filter starts at its
   steady state for half the supply. */
float ce_swknock_process(ce_swknock *s, const p_u16 *samples, unsigned count, int adc_bits);
/* rusEFI: the spectrogram part of processLastKnockEvent, after ce_swknock_process (the
   filtered variant goes on from the filter's state): fills s->spectrum for the cylinder
   (0 based) on the channel. count must be at least CE_SWKNOCK_FFT. */
void ce_swknock_spectrum(ce_swknock *s, const p_u16 *samples, int adc_bits, int channel, int cyl);
/* rusEFI: toDb: 200 log10(v^2) + 40 of a bin's amplitude, 0..255 */
p_u8 ce_swknock_to_db(float voltage);

P_END_DECLS

#endif /* CE_SWKNOCK_H */
