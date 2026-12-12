/* ce_logan.h - the logic analyzer inputs: frequency, duty and the engine sniffer feed of
 * up to four digital inputs (universal C).
 * Translated from rusEFI firmware/development/logic_analyzer.{h,cpp} (WaveReader,
 * riseCallback, onFallEvent, waTriggerEventListener, getSignalOnTime, getSignalPeriodMs,
 * getChannelFreqAndDuty, reportLogicAnalyzerToTS) at 4185dc5, (C) rusEFI contributors,
 * GPL v3.
 *
 * rusEFI's "logic analyzer" is a built-in tool: LOGIC_ANALYZER_CHANNEL_COUNT (4) pins
 * (logicAnalyzerPins) are watched on both edges. Each edge goes to the engine sniffer
 * (ce_wchart, names "input1".."input4"), and the pulse widths and periods are measured. To
 * TunerStudio it reports, when the debug mode is "Logic_Analyzer", the duty cycle of each
 * channel in debugFloatField1..4 (percent) and its frequency in debugIntField1..4 (Hz).
 *
 * The platform calls ce_logan_edge() from the input's edge interrupt (with the pin's level
 * after the edge, as rusEFI reads palReadLine) and ce_logan_trigger() for each decoded
 * trigger event (rusEFI's trigger listener: the event at index 0 is the start of an
 * engine cycle). ce_logan_report() fills the report each time the output channels are
 * updated.
 *
 * Deviations from rusEFI: the pin set-up (efiExtiEnablePin, the "waveinfo" console command)
 * is the platform's; `enabled` is rusEFI's `line != 0`; the duty is worked out in float
 * as rusEFI does (high / period, in percent).
 */
#ifndef CE_LOGAN_H
#define CE_LOGAN_H

#include "port.h"
#include "ce_wchart.h"

P_BEGIN_DECLS

#define CE_LOGAN_CHANNELS 4       /* LOGIC_ANALYZER_CHANNEL_COUNT */
#define CE_LOGAN_IDLE_US  4000000UL   /* a signal quiet for 4 s has no on-time */

typedef struct ce_logan_ch {
    p_bool enabled;               /* a pin is assigned (line != 0) */
    p_u32 fall_cnt, rise_cnt;     /* fallEventCounter / riseEventCounter */
    p_u32 revolution;             /* currentRevolutionCounter */
    p_u32 prev_total_on_us;       /* prevTotalOnTimeUs: total ON time during the last engine cycle */
    p_u32 total_on_acc_us;        /* totalOnTimeAccumulatorUs */
    p_u32 last_activity_us;       /* lastActivityTimeUs */
    p_u32 period_event_us;        /* periodEventTimeUs: time of the last fall */
    p_u32 width_event_us;         /* widthEventTimeUs: time of the last rise */
    p_u32 signal_period_us;       /* between two rises */
    p_u32 wave_offset_us;         /* offset from the engine cycle start */
    p_u32 low_us, high_us;        /* last_wave_low_widthUs / last_wave_high_widthUs */
} ce_logan_ch;

typedef struct ce_logan {
    ce_logan_ch ch[CE_LOGAN_CHANNELS];
    p_u32 cycle_us;               /* engineCycleDurationUs */
    p_u32 prev_cycle_us;          /* previousEngineCycleTimeUs */
    ce_wchart *chart;             /* the engine sniffer, or 0 */
} ce_logan;

/* what reportLogicAnalyzerToTS puts in the output channels */
typedef struct ce_logan_report {
    float duty[CE_LOGAN_CHANNELS];   /* debugFloatField1..4: percent */
    int freq[CE_LOGAN_CHANNELS];     /* debugIntField1..4: Hz */
} ce_logan_report;

void ce_logan_init(ce_logan *l, ce_wchart *chart);
/* startLogicAnalyzerPins: which channels have a pin (logicAnalyzerPins[i] valid) */
void ce_logan_enable(ce_logan *l, int channel, p_bool enabled);
/* logicAnalyzerCallback: an edge on channel; level = the pin level now; rev = the
   engine's revolution counter (getRevolutionCounter) */
void ce_logan_edge(ce_logan *l, int channel, p_bool level, p_u32 now_us, p_u32 rev);
/* waTriggerEventListener: a decoded trigger event; index 0 starts an engine cycle */
void ce_logan_trigger(ce_logan *l, p_u32 index, p_u32 now_us);
/* getSignalOnTime: ms the signal was high last time, 0 if it has been quiet for 4 s */
float ce_logan_on_ms(const ce_logan *l, int channel, p_u32 now_us);
/* getSignalPeriodMs */
float ce_logan_period_ms(const ce_logan *l, int channel);
/* reportLogicAnalyzerToTS (getChannelFreqAndDuty for the four channels) */
void ce_logan_report_ts(const ce_logan *l, p_u32 now_us, ce_logan_report *r);

P_END_DECLS

#endif /* CE_LOGAN_H */
