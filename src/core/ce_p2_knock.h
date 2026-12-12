/* ce_p2_knock.h - tune page 2, area "knock": declarations.
 *
 * Knock control and software knock (diag, tune revision 7): rusEFI's names, types, scales and limits. The libraries
 * (ce_knockc, ce_swknock) read them in place.
 *
 * Page-2 bytes [0, 0 + 1024) and output-channel bytes [128, 128 + 48) and [1024, 1024 + 128) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_knock.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_KNOCK_H
#define CE_P2_KNOCK_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_KNOCK_OFF      0
#define CE_P2_KNOCK_SIZE     1024
#define CE_P2_KNOCK_BUDGET   568   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_KNOCK_OCH_OFF  128
#define CE_P2_KNOCK_OCH_SIZE 48
#define CE_P2_KNOCK_OCH2_OFF  1024   /* and the channel block's extension (CE_OCH_SIZE 1536, docs/TUNE_LAYOUT.md) */
#define CE_P2_KNOCK_OCH2_SIZE 64

#define CE_P2_KNOCK_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(knockBankCyl1, 6, 0, "Channel 1", "Channel 2", 7) X(knockBankCyl2, 6, 1, "Channel 1", "Channel 2", 7) \
 X(knockBankCyl3, 6, 2, "Channel 1", "Channel 2", 7) X(knockBankCyl4, 6, 3, "Channel 1", "Channel 2", 7) \
 X(knockBankCyl5, 6, 4, "Channel 1", "Channel 2", 7) X(knockBankCyl6, 6, 5, "Channel 1", "Channel 2", 7) \
 X(knockBankCyl7, 6, 6, "Channel 1", "Channel 2", 7) X(knockBankCyl8, 6, 7, "Channel 1", "Channel 2", 7) \
 X(knockBankCyl9, 7, 0, "Channel 1", "Channel 2", 7) X(knockBankCyl10, 7, 1, "Channel 1", "Channel 2", 7) \
 X(knockBankCyl11, 7, 2, "Channel 1", "Channel 2", 7) X(knockBankCyl12, 7, 3, "Channel 1", "Channel 2", 7) \
 X(enableSoftwareKnock, 566, 0, "disabled", "enabled", 7) \
 X(knockDetectionUseDoubleFrequency, 566, 1, "first harmonic", "second harmonic", 7) \
 X(enableKnockSpectrogram, 566, 2, "no", "yes", 7) \
 X(enableKnockSpectrogramFilter, 566, 3, "no", "yes", 7)
#define CE_P2_KNOCK_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_KNOCK_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(knockRetardAggression, 7) X(knockRetardReapplyRate, 7) X(knockFuelTrimAggression, 7) \
 X(knockFuelTrimReapplyRate, 7) X(knockFuelTrim, 7) X(knockSuppressMinTps, 7) \
 X(knockNoiseRpmBins, 7) X(knockBaseNoise, 7) X(knockGainLoadBins, 7) X(knockGainRpmBins, 7) \
 CE_KNOCK_GAINS_SINCE(X) \
 X(maxKnockRetardTable, 7) X(maxKnockRetardLoadBins, 7) X(maxKnockRetardRpmBins, 7) \
 X(knockSamplingDuration, 7) X(knockDetectionWindowStart, 7) X(knockFrequency, 7) \
 X(knockSpectrumSensitivity, 7) X(cylinderBore, 7)
#define CE_KNOCK_GAINS_SINCE(X) \
 X(knockGains1_table, 7) X(knockGains2_table, 7) X(knockGains3_table, 7) X(knockGains4_table, 7) \
 X(knockGains5_table, 7) X(knockGains6_table, 7) X(knockGains7_table, 7) X(knockGains8_table, 7) \
 X(knockGains9_table, 7) X(knockGains10_table, 7) X(knockGains11_table, 7) X(knockGains12_table, 7)
/* the knock sense window and the detection frequency (rusEFI: engine_configuration): bytes 0 - 5 are the
   controller's percentages, rates and the throttle limit, 6 - 7 the sensor channel of each cylinder (BITs) */
#define CE_P2_KNOCK_SCALARS(X) \
 X(knockRetardAggression, U08, 0, "%", "0.1", "0", "20", 1, "") \
 X(knockRetardReapplyRate, U08, 1, "deg/s", "0.1", "0", "10", 1, "") \
 X(knockFuelTrimAggression, U08, 2, "%", "0.1", "0", "20", 1, "") \
 X(knockFuelTrimReapplyRate, U08, 3, "1%/s", "0.1", "0", "10", 1, "") \
 X(knockFuelTrim, U08, 4, "%", "1", "0", "30", 1, "") \
 X(knockSuppressMinTps, U08, 5, "%", "1", "0", "100", 1, "") \
 X(knockDetectionWindowStart, F32, 548, "angle", "1", "-1000", "1000", 2, "") \
 X(knockFrequency, F32, 552, "Hz", "1", "0", "20000", 2, "") \
 X(knockSpectrumSensitivity, F32, 556, "sense", "1", "0", "1", 2, "") \
 X(cylinderBore, F32, 560, "mm", "1", "0", "2000", 2, "") \
 X(knockSamplingDuration, S16, 564, "Deg", "1", "0", "720", 0, "")
#define CE_P2_KNOCK_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_KNOCK_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(knockRetardAggression, 0.1f) X(knockRetardReapplyRate, 0.1f) X(knockFuelTrimAggression, 0.1f) \
 X(knockFuelTrimReapplyRate, 0.1f)
/* knockGains[12].table: a 6 x 6 table of dB per cylinder (rows the load, columns the rpm), named as rusEFI's .ini
   writes the flattened struct */
#define CE_KNOCK_GAIN(X, N, O) \
 X(knockGains##N##_table, S08, O, 6, 6, "dB", "1", "-80", "80", 0)
#define CE_P2_KNOCK_ARRAYS(X) \
 X(knockNoiseRpmBins, U16, 8, 16, 1, "RPM", "1", "0", "30000", 0) \
 X(knockBaseNoise, S08, 40, 16, 1, "dB", "0.5", "-64", "10", 1) \
 X(knockGainLoadBins, U08, 56, 6, 1, "", "10", "0", "1000", 0) \
 X(knockGainRpmBins, U08, 62, 6, 1, "RPM", "100", "0", "25000", 0) \
 CE_KNOCK_GAIN(X, 1, 68) CE_KNOCK_GAIN(X, 2, 104) CE_KNOCK_GAIN(X, 3, 140) CE_KNOCK_GAIN(X, 4, 176) \
 CE_KNOCK_GAIN(X, 5, 212) CE_KNOCK_GAIN(X, 6, 248) CE_KNOCK_GAIN(X, 7, 284) CE_KNOCK_GAIN(X, 8, 320) \
 CE_KNOCK_GAIN(X, 9, 356) CE_KNOCK_GAIN(X, 10, 392) CE_KNOCK_GAIN(X, 11, 428) CE_KNOCK_GAIN(X, 12, 464) \
 X(maxKnockRetardTable, U08, 500, 6, 6, "deg", "0.25", "0", "30", 2) \
 X(maxKnockRetardLoadBins, U08, 536, 6, 1, "%", "1", "0", "250", 0) \
 X(maxKnockRetardRpmBins, U08, 542, 6, 1, "RPM", "100", "0", "25000", 0)
/* rusEFI: a scaled_channel<uint8_t, 10, 1> reads as raw * (float(1) / 10) */
#define CE_F_knockRetardAggression(c)     ((float)(c)->knockRetardAggression * (1.0f / 10.0f))
#define CE_F_knockRetardReapplyRate(c)    ((float)(c)->knockRetardReapplyRate * (1.0f / 10.0f))
#define CE_F_knockFuelTrimAggression(c)   ((float)(c)->knockFuelTrimAggression * (1.0f / 10.0f))
#define CE_F_knockFuelTrimReapplyRate(c)  ((float)(c)->knockFuelTrimReapplyRate * (1.0f / 10.0f))
#define CE_KNOCK_TABLE 6          /* KNOCK_TABLE_SIZE and KNOCK_TABLE_RPM_SIZE */
#define CE_KNOCK_NOISE 16         /* ENGINE_NOISE_CURVE_SIZE */
#define CE_KNOCK_MAX_CYL 12       /* MAX_CYLINDER_COUNT */
/* the knock controller's output channels (rusEFI knock_controller_s): 45 bytes in this area's range (bytes 128 - 172, with the two flag
   bits in knockFlags) and the 16 words of the knock spectrum in its extension. */
#define CE_P2_KNOCK_OCH(X) \
 X(m_knockLevel, F32, 128, "dB", "1", 1) \
 X(m_knockRetard, F32, 132, "deg", "1", 2) \
 X(m_knockThreshold, F32, 136, "dB", "1", 1) \
 X(m_maximumRetard, F32, 140, "deg", "1", 2) \
 X(m_knockFuelTrimMultiplier, F32, 144, "multiplier", "1", 3) \
 X(m_knockFrequencyStep, F32, 148, "Hz", "1", 1) \
 X(m_knockCount, U32, 152, "count", "1", 0) \
 X(m_knockFrequencyStart, U16, 156, "Hz", "1", 0) \
 X(m_knockSpectrumChannelCyl, U16, 158, "", "1", 0) \
 X(m_knockCyl1, S08, 160, "dBv", "1", 0) X(m_knockCyl2, S08, 161, "dBv", "1", 0) \
 X(m_knockCyl3, S08, 162, "dBv", "1", 0) X(m_knockCyl4, S08, 163, "dBv", "1", 0) \
 X(m_knockCyl5, S08, 164, "dBv", "1", 0) X(m_knockCyl6, S08, 165, "dBv", "1", 0) \
 X(m_knockCyl7, S08, 166, "dBv", "1", 0) X(m_knockCyl8, S08, 167, "dBv", "1", 0) \
 X(m_knockCyl9, S08, 168, "dBv", "1", 0) X(m_knockCyl10, S08, 169, "dBv", "1", 0) \
 X(m_knockCyl11, S08, 170, "dBv", "1", 0) X(m_knockCyl12, S08, 171, "dBv", "1", 0) \
 X(knockFlags, U08, 172, "", "1", 0) \
 X(m_knockSpectrum1, U32, 1024, "", "1", 0) X(m_knockSpectrum2, U32, 1028, "", "1", 0) \
 X(m_knockSpectrum3, U32, 1032, "", "1", 0) X(m_knockSpectrum4, U32, 1036, "", "1", 0) \
 X(m_knockSpectrum5, U32, 1040, "", "1", 0) X(m_knockSpectrum6, U32, 1044, "", "1", 0) \
 X(m_knockSpectrum7, U32, 1048, "", "1", 0) X(m_knockSpectrum8, U32, 1052, "", "1", 0) \
 X(m_knockSpectrum9, U32, 1056, "", "1", 0) X(m_knockSpectrum10, U32, 1060, "", "1", 0) \
 X(m_knockSpectrum11, U32, 1064, "", "1", 0) X(m_knockSpectrum12, U32, 1068, "", "1", 0) \
 X(m_knockSpectrum13, U32, 1072, "", "1", 0) X(m_knockSpectrum14, U32, 1076, "", "1", 0) \
 X(m_knockSpectrum15, U32, 1080, "", "1", 0) X(m_knockSpectrum16, U32, 1084, "", "1", 0)
/* knockFlags: bit 0 hasKnockRecently, bit 1 hasKnockRetardNow */
#define CE_KNOCK_FL_RECENT 0x01u
#define CE_KNOCK_FL_RETARD 0x02u

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_knock_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_knock_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_knock_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_KNOCK_H */
