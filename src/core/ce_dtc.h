/* ce_dtc.h - diagnostic trouble codes: the codes in force, the history, the blink codes
 * of the check engine lamp and the freeze-frame manager (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   controllers/gauges/malfunction_central.{h,cpp}     the codes in force (ce_dtc)
 *   controllers/gauges/past_codes.{h,cpp}              the history (ce_dtc_past)
 *   controllers/modules/malfunction_indicator/...      the blink codes (ce_mil)
 *   controllers/modules/dtc_manager/dtc_manager.{h,cpp} the freeze frame (ce_dtcm)
 *   controllers/core/error_handling.cpp (warningVA)    ce_dtc_warning
 * The codes themselves are ce_obd.h (rusEFI's ObdCode).
 *
 * A library: nothing here reads the engine. The caller owns the state, passes the
 * time (microseconds, 64 bit, so that long periods and the "never happened" state of
 * rusEFI's Timer work) and the settings in a config struct (ce_dtc_cfg with
 * ce_dtc_cfg_defaults). rusEFI's pieces that touch hardware or files (the check engine
 * pin, the SD card) are a state machine here whose steps the platform performs.
 *
 * Deviations from rusEFI (also at the code):
 *   - the clock is passed in, not read; timers are microseconds, not ticks;
 *   - no critical section: the caller serializes (one interrupt level, or the loop);
 *   - warnings take their text preformatted (no printf of the arguments);
 *   - the past-codes history keeps the same CSV, but the RTC is the caller's;
 *   - the bench test of the lamp pin is the argument `bench` of ce_mil_slow.
 */
#ifndef CE_DTC_H
#define CE_DTC_H

#include "port.h"
#include "ce_obd.h"
#include "ce_cfg.h"

P_BEGIN_DECLS

/* ------------------------------------------------------------ settings */

typedef struct ce_dtc_cfg {
    p_s16 warning_period;   /* seconds a warning stays in force (rusEFI: warningPeriod); 3 s at least */
} ce_dtc_cfg;

/* rusEFI's defaults (default_base_engine.cpp: warningPeriod = 10) */
void ce_dtc_cfg_defaults(ce_dtc_cfg *c);

/* ------------------------------------------------------------ the timer */

/* rusEFI's Timer: "has X elapsed since the last reset"; new, it was reset in the far past */
typedef struct ce_dtc_timer {
    p_u64 last;
    p_bool set;
} ce_dtc_timer;

void ce_dtc_timer_init(ce_dtc_timer *t);
void ce_dtc_timer_reset(ce_dtc_timer *t, p_u64 now_us);
/* strictly more than ms since the reset (rusEFI: hasElapsedMs) */
p_bool ce_dtc_timer_elapsed_ms(const ce_dtc_timer *t, p_u64 now_us, float ms);

/* ------------------------------------------------------------ past codes */

#define CE_DTC_PAST_CAP   8      /* PastCodeHistory::Capacity */
#define CE_DTC_CSV_SIZE   160    /* PastCodeHistory::CsvBufferSize */

typedef struct ce_dtc_past_entry {
    p_u16 code;
    p_u32 timestamp;             /* seconds since 1970; 0 = no valid RTC */
} ce_dtc_past_entry;

/* First occurrences, oldest first. */
typedef struct ce_dtc_past {
    ce_dtc_past_entry entries[CE_DTC_PAST_CAP];
    int count;
    p_u32 revision;
    p_u32 saved_revision;
} ce_dtc_past;

void ce_dtc_past_init(ce_dtc_past *h);
p_bool ce_dtc_past_contains(const ce_dtc_past *h, p_u16 code);
/* 1 if the code was new (a full history drops its oldest). */
p_bool ce_dtc_past_add(ce_dtc_past *h, p_u16 code, p_u32 timestamp);
/* Merge the history on disk (CSV) with the codes already seen this boot. A bad file is
   refused (returns 0) without changing anything. */
p_bool ce_dtc_past_load(ce_dtc_past *h, const char *csv, size_t size);
/* 1 and the snapshot if there is something new to save */
p_bool ce_dtc_past_dirty(const ce_dtc_past *h, ce_dtc_past *snapshot);
void ce_dtc_past_mark_saved(ce_dtc_past *h, const ce_dtc_past *snapshot);
/* The CSV text of a snapshot ("code,timestamp\n", "code,\n" for no RTC), NUL ended;
   returns its length (without the NUL). */
size_t ce_dtc_past_format(const ce_dtc_past *snapshot, char *csv);

/* ------------------------------------------------------------ the codes in force */

#define CE_DTC_MAX_STORED 32     /* MAX_STORED_ERROR_CODES_COUNT */
#define CE_DTC_MAX_CODES  10     /* MAX_ERROR_CODES_COUNT: codes in one snapshot */
#define CE_DTC_MSG_SIZE   100    /* rusEFI: CRITICAL_BUFFER_SIZE */

typedef struct ce_dtc_warn {
    ce_dtc_timer last;           /* LastTriggered */
    p_u16 code;                  /* CE_OBD_None = free slot */
} ce_dtc_warn;

typedef struct ce_dtc_set {      /* error_codes_set_s */
    int count;
    p_u16 codes[CE_DTC_MAX_CODES];
} ce_dtc_set;

/* return 1 to include a code (ObdCodeFilter); a null filter includes all */
typedef p_bool (*ce_dtc_filter)(p_u16 code);

/* the DTC manager's hook (rusEFI: DtcTriggerEvent): called when a new warning is raised */
typedef void (*ce_dtc_event_fn)(void *ctx, const char *reason, p_u16 code, p_u64 now_us);

typedef struct ce_dtc {
    ce_dtc_cfg cfg;
    ce_dtc_warn recent[CE_DTC_MAX_STORED];   /* recentWarnings (slots are reused) */
    int nrecent;                             /* its size: slots ever used */
    int warning_counter;
    p_u16 last_code;                         /* lastErrorCode */
    ce_dtc_timer since_last;                 /* timeSinceLastWarning */
    char msg[CE_DTC_MSG_SIZE];               /* text for the tuner */
    int msg_idx;                             /* the slot m_msgWarning points at, -1 none */
    ce_dtc_past past;                        /* the history; kept by clear() */
    p_bool critical;                         /* hasCriticalFirmwareErrorFlag: warnings are ignored */
    ce_dtc_event_fn on_event;                /* freeze frame hook, may be 0 */
    void *on_event_ctx;
} ce_dtc;

void ce_dtc_init(ce_dtc *d, const ce_dtc_cfg *cfg);
/* the tune's warningPeriod (area sys), a derived value: call it when the tune changed */
void ce_dtc_configure(ce_dtc *d, const ce_cfg *c);
/* rusEFI: WarningCodeState::clear (clearWarnings); the history stays */
void ce_dtc_clear(ce_dtc *d);
/* rusEFI: addWarningCode (addError: text 0) */
void ce_dtc_add(ce_dtc *d, p_u16 code, const char *text, p_u64 now_us, p_u32 rtc_epoch);
/* rusEFI: removeErrorCode / removeError */
void ce_dtc_remove(ce_dtc *d, p_u16 code);
/* rusEFI: getErrorCodes (up to CE_DTC_MAX_CODES, in storage order) */
void ce_dtc_get(const ce_dtc *d, ce_dtc_set *out, ce_dtc_filter filter);
p_bool ce_dtc_has(const ce_dtc *d, ce_dtc_filter filter);
/* rusEFI: refresh: drops the codes not seen for the warning period (3 s at least) */
void ce_dtc_refresh(ce_dtc *d, p_u64 now_us);
/* rusEFI: isWarningNow() and isWarningNow(code) */
p_bool ce_dtc_warning_now(const ce_dtc *d, p_u64 now_us);
p_bool ce_dtc_code_now(const ce_dtc *d, p_u16 code, p_u64 now_us);
p_bool ce_dtc_has_message(const ce_dtc *d);
const char *ce_dtc_message(const ce_dtc *d);
/* rusEFI: warning(code, text) (warningVA): returns 1 if the warning was already in force
   (then only its timer is renewed). The tuner text is "Pnnnn: " (or "Cnnnn: " for a
   custom code) and `text` (0 allowed); with report_ts it goes to the tuner. A new one
   calls the freeze frame hook with that text. */
p_bool ce_dtc_warning(ce_dtc *d, p_u16 code, const char *text, p_bool report_ts,
                      p_u64 now_us, p_u32 rtc_epoch);
/* rusEFI: WarningCodeState::refreshTs: the codes for the output channels.
   recent[0..n-1] are the codes in force (n up to the size given), the rest zero.
   Returns the count (output channel warningCounter), last_code its lastErrorCode. */
int ce_dtc_channels(ce_dtc *d, p_u64 now_us, p_u16 *recent, int n, p_u16 *last_code);

/* ------------------------------------------------------------ blink codes */

/* The check engine lamp blinks the codes out. Between the codes and before the first the
   lamp is steady for 5 s and then off for 2 s. A code is blinked digit by digit from the
   most significant one: the digit's number of pulses (a 0 is 1 pulse, a 9 is 10; when the
   board translates the code the digit itself), 400 ms short pulses for the even digit
   places from the right and 1500 ms long ones for the odd, 400 ms apart. */
#define CE_MIL_SHORT_MS   400
#define CE_MIL_LONG_MS    1500
#define CE_MIL_GAP_MS     400
#define CE_MIL_PRELUDE_MS 5000
#define CE_MIL_CODEGAP_MS 2000

/* board hooks: whether a code may be blinked out, and a shorter number to blink for it
   (rusEFI: custom_board_milCodeFilter / custom_board_milCodeTranslator); either may be 0.
   A translated number must have no zero digit in the middle. */
typedef p_u32 (*ce_mil_translate)(p_u16 code);

typedef struct ce_mil_cfg {
    ce_dtc_filter filter;
    ce_mil_translate translate;
} ce_mil_cfg;

#define CE_MIL_IDLE       0
#define CE_MIL_PRELUDE    1
#define CE_MIL_PULSE      2
#define CE_MIL_GAP        3
#define CE_MIL_CODEGAP    4
#define CE_MIL_CODEGAP_LAST 5

#define CE_LAMP_OFF            0
#define CE_LAMP_ON             1
#define CE_LAMP_DIAG_OFF       2
#define CE_LAMP_DIAG_ON        3

typedef struct ce_mil {
    ce_mil_cfg cfg;
    int lamp;                    /* CE_LAMP_*: LampState */
    int phase;                   /* CE_MIL_* */
    p_u16 active_obd;            /* the code being blinked, as stored in the set */
    p_u32 active_code;           /* the number blinked */
    ce_dtc_timer phase_timer;
    int divisor, digit_place, pulses_remaining;
    p_bool was_bench, ignition_on;
} ce_mil;

void ce_mil_init(ce_mil *m, const ce_mil_cfg *cfg);
/* rusEFI: onIgnitionStateChanged */
void ce_mil_ignition(ce_mil *m, p_bool on);
/* rusEFI: onSlowCallback. stopped: the engine is not turning (rpmCalculator.isStopped:
   the lamp is on, as a lamp check). bench: -1 no bench test of the lamp pin, else the
   level the bench test drives it to. Reads the codes from d. */
void ce_mil_slow(ce_mil *m, const ce_dtc *d, p_u64 now_us, p_bool stopped, int bench);
/* the pin level, and the other state of rusEFI's MILController */
p_bool ce_mil_lamp_on(const ce_mil *m);
p_bool ce_mil_diag_on(const ce_mil *m);
p_bool ce_mil_blinking(const ce_mil *m);
p_bool ce_mil_error(const ce_mil *m);

/* ------------------------------------------------------------ freeze frame */

/* rusEFI's DtcManager is a thread on the SD card: when a DTC is raised it writes an MLG
   freeze frame of the engine's state, then, once the tooth logger's ring has filled
   half way after the event, the tooth log as CSV (events before and after), into
   /DTC/<iteration>/<seconds>_<P|C><code>/{freeze.mlg,trigger.csv}. Here it is a state
   machine: ce_dtcm_event takes the event, ce_dtcm_step says what to do next, the
   platform does it and reports back. */
#define CE_DTCM_REASON_SIZE 32
#define CE_DTCM_PATH_SIZE   64
#define CE_DTCM_WAIT_MS     3000      /* wait for the tooth ring to fill */

#define CE_DTCM_IDLE        0
#define CE_DTCM_WRITE_MLG   1         /* action: make the directories, write freeze.mlg */
#define CE_DTCM_WAIT_BUFFER 2         /* state: waiting for the tooth ring */
#define CE_DTCM_WRITE_CSV   3         /* action: write trigger.csv from the ring */
#define CE_DTCM_TIMEOUT     4         /* the ring did not fill in time: nothing more to write */

typedef struct ce_dtcm {
    p_bool started;
    p_bool pending;               /* an event is being handled (m_pending) */
    p_bool trigger;               /* m_dtcTrigger semaphore */
    p_bool buffer_ready;          /* m_circularBufferReady semaphore */
    int state;
    char reason[CE_DTCM_REASON_SIZE];
    p_u16 code;
    p_u64 trigger_us;             /* m_dtcTriggerTimestamp */
    p_u64 wait_start_us;
    p_u32 iteration;              /* session number of the directory */
    p_u32 tooth_limit;            /* ToothLoggerSetLimit asked for by the last event, entries (0 none) */
} ce_dtcm;

void ce_dtcm_init(ce_dtcm *m, p_u32 iteration);
/* rusEFI: moduleStart / moduleStop (DtcManagerStart / Stop); start returns 1 */
p_bool ce_dtcm_start(ce_dtcm *m);
void ce_dtcm_stop(ce_dtcm *m);
/* rusEFI: onEvent (DtcTriggerEvent): 0 taken, -1 not started, -2 one is pending already.
   tooth_entries: size of the tooth logger ring; the limit asked for is half of it. */
int ce_dtcm_event(ce_dtcm *m, const char *reason, p_u16 code, p_u64 now_us, p_u32 tooth_entries);
/* rusEFI: onToothBufferFilled (DtcToothLoggerFilled): 0, or -1 when not started or no event */
int ce_dtcm_buffer_filled(ce_dtcm *m, p_u64 now_us);
/* What to do now: CE_DTCM_IDLE (nothing), CE_DTCM_WRITE_MLG, CE_DTCM_WRITE_CSV,
   CE_DTCM_TIMEOUT (once; the event is over) or CE_DTCM_WAIT_BUFFER. Call it every pass. */
int ce_dtcm_step(ce_dtcm *m, p_u64 now_us);
/* the platform reports that the freeze frame is written (or failed): go on waiting */
void ce_dtcm_mlg_done(ce_dtcm *m, p_u64 now_us);
/* the tooth log is written (or failed): the event is over */
void ce_dtcm_csv_done(ce_dtcm *m);
/* The directory of the current event, "/DTC/0001/00012_P0300/" (with the closing
   slash), and the files in it: kind 0 = freeze.mlg, 1 = trigger.csv. NUL ended; returns
   the length, 0 if it did not fit in size. */
size_t ce_dtcm_dir(const ce_dtcm *m, char *out, size_t size);
size_t ce_dtcm_file(const ce_dtcm *m, int kind, char *out, size_t size);
/* the first line of the CSV: "# this is event logger file created because of reason ..." */
size_t ce_dtcm_csv_comment(const ce_dtcm *m, char *out, size_t size);

P_END_DECLS

#endif /* CE_DTC_H */
