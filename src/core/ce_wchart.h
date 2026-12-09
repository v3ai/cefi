/* ce_wchart.h - the engine sniffer: the wave chart text that TunerStudio's / the rusEFI
 * console's "engine sniffer" tab draws (universal C).
 * Translated from rusEFI firmware/development/engine_sniffer.{h,cpp} (WaveChart,
 * addEngineSniffer*Event, publish, isFull, isStartedTooLongAgo), controllers/trigger/
 * trigger_central.cpp (reportEventToWaveChart), controllers/algo/engine.cpp (the
 * isEngineSnifferEnabled rule), controllers/engine_cycle/rpm_calculator.cpp (the TDC mark's
 * moment) and integration/ts_protocol.txt (the protocol's names) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * The chart is one text line. It starts "wave_chart`" (PROTOCOL_ENGINE_SNIFFER and
 * LOG_DELIMITER), then one record per event "name!msg!time!" and ends with "`":
 *
 *     wave_chart`t1!u_0!0!t1!d_1!12!r!1500!35!c1!u!40!i1!d!51!`
 *
 *   name  the signal: "t1" / "t2" the crank trigger's primary / secondary input, "VVT1" ..
 *         "VVT4" the cam inputs, "input1" .. "input4" the logic analyzer inputs, "r" the
 *         top dead centre mark, or an output's short name ("c1".. coils, "i1".. injectors,
 *         "j1".. second stage injectors, "r1".. trailing coils);
 *   msg   "u" / "d" the signal went up / down; for a trigger input "u_N" / "d_N" with N the
 *         event's index from the sync point; for the TDC mark the rpm;
 *   time  in units of ENGINE_SNIFFER_UNIT_US (10 us) from the first event of the chart.
 *
 * The chart collects until it is full (engineChartSize events, or the buffer), or has run
 * too long (300 rpm gives 20 events per second), is then published (given to the console)
 * and starts over when the console has taken it (free). Collection starts at a TDC mark
 * (startDataCollection) in the simulator only, as in rusEFI.
 *
 * Deviations from rusEFI: the chart's own buffer and the logging central queue are one
 * struct and four functions (ce_wchart_ready / data / free: the platform's console task
 * sends a ready chart as one text line and then frees it); the critical section around the
 * buffer is the caller's (add events from one context, or lock); time is p_u32 microseconds
 * (rusEFI efitick_t, divided to 10 us units the same way); the rpm / sniffer threshold rule
 * is ce_wchart_set_rpm; the console commands "chartsize" and "reset_engine_chart" are
 * ce_wchart_set_size / ce_wchart_reset_in_test_mode.
 */
#ifndef CE_WCHART_H
#define CE_WCHART_H

#include "port.h"

P_BEGIN_DECLS

#define CE_WC_PROTOCOL        "wave_chart"
#define CE_WC_DELIMITER       '`'     /* LOG_DELIMITER */
#define CE_WC_FIELD           '!'     /* CHART_DELIMETER */
#define CE_WC_UNIT_US         10      /* ENGINE_SNIFFER_UNIT_US */
#define CE_WC_UP              "u"     /* PROTOCOL_ES_UP */
#define CE_WC_DOWN            "d"     /* PROTOCOL_ES_DOWN */
#define CE_WC_TDC             "r"     /* TOP_DEAD_CENTER_MESSAGE */
#define CE_WC_CRANK1          "t1"    /* PROTOCOL_CRANK1 */
#define CE_WC_CRANK2          "t2"    /* PROTOCOL_CRANK2 */
#define CE_WC_TAIL_GUARD      35      /* WAVE_LOGGING_TAIL_GUARD: bytes left for the last record */
#ifndef CE_WC_SIZE
#define CE_WC_SIZE            5000    /* WAVE_LOGGING_SIZE in production builds */
#endif
#define CE_WC_DEFAULT_COUNT   300     /* engineChartSize (engine_configuration.cpp) */
#define CE_WC_DEFAULT_RPM_MAX 2500    /* engineSnifferRpmThreshold */

typedef struct ce_wchart {
    char buf[CE_WC_SIZE];
    int used;                         /* bytes in buf (no terminating NUL counted) */
    p_u32 counter;                    /* events in the chart (getSize) */
    p_u32 start_us;                   /* startTimeNt: the first event's time */
    p_bool started;                   /* counter has been 0 since reset: start_us is valid
                                         (rusEFI uses startTimeNt != 0 for this) */
    p_bool collecting;                /* collectingData (simulator only: see add) */
    p_bool published;                 /* handed over, waiting for free() */
    p_bool initialized;
    p_bool enabled;                   /* isEngineSnifferEnabled */
    p_bool simulator;                 /* EFI_SIMULATOR: collect only after a TDC mark */
    p_bool focus_inputs;              /* engineSnifferFocusOnInputs: no outputs in the chart */
    p_u32 size;                       /* engineChartSize, events */
    p_u32 rpm_threshold;              /* engineSnifferRpmThreshold */
    p_u32 pause_until_us;             /* pauseEngineSnifferUntilNt */
    p_bool paused;                    /* a pause is set (pause_until_us valid) */
    p_u32 skip_until_cycle;           /* skipUntilEngineCycle: events before it are dropped */
    p_u32 cycles;                     /* the engine's revolution counter, ce_wchart_set_cycle */
    char tmp[12];                     /* itoa scratch */
} ce_wchart;

/* initWaveChart: the chart starts empty and enabled = P_FALSE. size = engineChartSize. */
void ce_wchart_init(ce_wchart *w, p_u32 size, p_u32 rpm_threshold);
/* WaveChart::reset: empties the chart and writes the header */
void ce_wchart_reset(ce_wchart *w);
/* isEngineSnifferEnabled = rpm < engineSnifferRpmThreshold (Engine::periodicSlowCallback) */
void ce_wchart_set_rpm(ce_wchart *w, float rpm);
/* the revolution counter (getRevolutionCounter), for the skip after a reset */
void ce_wchart_set_cycle(ce_wchart *w, p_u32 revolutions);

/* WaveChart::addEvent3: one record. name and msg are plain text (no '!' or '`'). Dropped
   (nothing appended) when the sniffer is disabled, paused, in its skip window, published,
   full, or (simulator) before the first TDC mark. */
void ce_wchart_add(ce_wchart *w, const char *name, const char *msg, p_u32 now_us);

/* the event wrappers of engine_sniffer.cpp */
void ce_wchart_tdc(ce_wchart *w, int rpm, p_u32 now_us);                  /* addEngineSnifferTdcEvent */
/* addEngineSnifferCrankEvent: wheel 0 / 1, index from the sync point, up = rising */
void ce_wchart_crank(ce_wchart *w, int wheel, int index, p_bool up, p_u32 now_us);
void ce_wchart_vvt(ce_wchart *w, int cam, p_bool up, p_u32 now_us);       /* addEngineSnifferVvtEvent: VVT1..4 */
void ce_wchart_la(ce_wchart *w, int input, p_bool up, p_u32 now_us);      /* ...LogicAnalyzerEvent: input1..4 */
/* addEngineSnifferOutputPinEvent: short name as the output has it ("c1", "i2", ...) */
void ce_wchart_out(ce_wchart *w, const char *short_name, p_bool up, p_u32 now_us);
/* reportEventToWaveChart: signal is trigger_event_e (0 primary fall, 1 primary rise,
   2 secondary fall, 3 secondary rise); opposite adds the opposite event right away
   (shapes that use only rising edges) */
void ce_wchart_trigger(ce_wchart *w, int signal, int index, p_bool opposite, p_u32 now_us);

p_bool ce_wchart_full(const ce_wchart *w);               /* isFull */
p_bool ce_wchart_too_long(const ce_wchart *w, p_u32 now_us);   /* isStartedTooLongAgo */
/* publishIfFull (called from the status loop). Returns P_TRUE once the chart is ready to
   send (it was published now or earlier). A published chart is not touched until free. */
p_bool ce_wchart_publish_if_full(ce_wchart *w, p_u32 now_us);
/* publish: appends the closing delimiter and hands the chart over; if the sniffer is
   disabled the chart is dropped instead */
void ce_wchart_publish(ce_wchart *w);
/* the chart waiting to be sent: its text (NUL terminated) and length, or 0 */
const char *ce_wchart_data(const ce_wchart *w, int *len);
/* WaveChart::free: the console took it */
void ce_wchart_free(ce_wchart *w);

/* setChartSize ("chartsize" console command); sizes under 5 are ignored. Returns the size. */
p_u32 ce_wchart_set_size(ce_wchart *w, int size);
/* the "reset_engine_chart" console command (resetNow): resets the chart, ignores events
   for the next 3 revolutions. rusEFI's Engine::resetEngineSnifferIfInTestMode (functional
   test mode only: a 300 ms pause and a reset) is ce_wchart_pause(w, now, 300). */
void ce_wchart_reset_in_test_mode(ce_wchart *w);
/* pause the sniffer for ms from now (engine.cpp: 300 ms) */
void ce_wchart_pause(ce_wchart *w, p_u32 now_us, p_u32 ms);

P_END_DECLS

#endif /* CE_WCHART_H */
