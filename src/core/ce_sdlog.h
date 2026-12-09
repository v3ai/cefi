/* ce_sdlog.h - SD card log control: logger modes, file extension and the conditional
 * start/stop of logging (universal C).
 *
 * Translated from rusEFI firmware/controllers/algo/rusefi_enums.h (SDLoggerMode),
 * firmware/hw_layer/sd_log_file_extension.h, the mode switching of
 * firmware/hw_layer/mmc_card.cpp (sdLoggerStart / sdLoggerStop) and
 * firmware/controllers/modules/sd_log_trigger/sd_log_trigger.{h,cpp} at 4185dc5.
 *
 * The file writing, the tooth logger and the DTC freeze frame writer are not here: the
 * mode manager calls start/stop hooks that the platform maps to them.
 */
#ifndef CE_SDLOG_H
#define CE_SDLOG_H

#include "port.h"

P_BEGIN_DECLS

/* SDLoggerMode */
#define CE_SDLOG_NONE      0
#define CE_SDLOG_MLG       1     /* MLG v2 log of the output channels */
#define CE_SDLOG_TOOTH_BIN 2     /* raw composite tooth log records */
#define CE_SDLOG_TOOTH_CSV 3     /* CSV tooth log */
#define CE_SDLOG_DTC       4     /* DTC freeze frame: one MLG frame + short CSV trigger log per DTC */

#define CE_SDLOG_DOT_MLG        ".mlg"
#define CE_SDLOG_DOT_TEETH_CSV  ".teeth"
#define CE_SDLOG_DOT_TEETH_BIN  ".teethbin"

/* getSdLogFileExtension */
const char *ce_sdlog_extension(int mode);

/* the mode manager (mmc_card.cpp's sdLoggerMode, sdLoggerStart, sdLoggerStop) */
typedef struct ce_sdlog_hooks {
    void *ctx;
    /* open/enable what the mode needs (tooth logger, DTC manager); may be NULL */
    void (*start)(void *ctx, int mode);
    /* close the file and disable the logger; returns P_FALSE when the file could not be
       finalized (the logger then stays as it is); may be NULL */
    p_bool (*stop)(void *ctx, int mode);
} ce_sdlog_hooks;

typedef struct ce_sdlog {
    ce_sdlog_hooks h;
    int mode;                    /* the running mode, CE_SDLOG_NONE when none */
    p_bool finalization_failed;  /* sdLoggerFinalizationFailed: nothing starts or stops after it */
    p_bool init_done, failed;    /* sdLoggerInitDone, sdLoggerFailed: reset on a mode change */
} ce_sdlog;

void   ce_sdlog_init(ce_sdlog *s, const ce_sdlog_hooks *h);
p_bool ce_sdlog_stop(ce_sdlog *s);                  /* sdLoggerStop */
/* sdLoggerStart: make `wanted` (the tune's sdLoggerMode) the running mode, stopping the
   old one first; P_FALSE when that failed */
p_bool ce_sdlog_start(ce_sdlog *s, int wanted);

/* ---- SdLogTrigger ---- */
/* sd_log_state_e */
#define CE_SDLOG_ST_DISABLED       0
#define CE_SDLOG_ST_SUPPRESSED     1
#define CE_SDLOG_ST_FAILED         2
#define CE_SDLOG_ST_UNCONDITIONAL  3   /* logging, conditional trigger disabled */
#define CE_SDLOG_ST_ACTIVE         4
#define CE_SDLOG_ST_STOP_DELAY     5
#define CE_SDLOG_ST_WAIT_RPM       6
#define CE_SDLOG_ST_WAIT_COND      7
#define CE_SDLOG_ST_BUTTON_OFF     8

/* the tune fields, rusEFI names in the comments */
typedef struct ce_sdtrig_cfg {
    p_bool conditional;          /* sdCardConditionalLogging */
    p_u32 start_rpm;             /* sdLogStartRpm, rpm, uint16 */
    p_u32 stop_rpm;              /* sdLogStopRpm, rpm, uint16 */
    p_u32 stop_delay_s;          /* sdLogStopDelay, s, uint8 */
    p_u32 min_tps;               /* sdLogMinTps, %, uint8, 0 = ignore */
    p_u32 min_map;               /* sdLogMinMap, kPa, uint16, 0 = ignore */
    p_u32 min_vss;               /* sdLogMinVss, kph, uint8, 0 = ignore */
    p_bool button_pin_valid;     /* isBrainPinValid(sdLogTriggerPin) */
} ce_sdtrig_cfg;

typedef struct ce_sdtrig {
    p_bool logging;              /* m_logging */
    int state;                   /* m_state */
    p_u32 stop_timer_us;         /* m_stopTimer: last reset */
    p_bool stop_timer_set;       /* P_FALSE = never reset: long elapsed (Timer::init) */
    p_bool last_button;          /* m_lastButtonLevel */
} ce_sdtrig;

/* rusEFI defaults: start 800 rpm, stop 700 rpm, stop delay 30 s, conditional off */
void ce_sdtrig_defaults(ce_sdtrig_cfg *c);
void ce_sdtrig_init(ce_sdtrig *t);
/* onSlowCallback. button: the debounced level of the toggle pin (only read when the
   config says the pin is valid); now_us wraps like the engine clock. */
void ce_sdtrig_slow(ce_sdtrig *t, const ce_sdtrig_cfg *c, float rpm, float tps, float map_kpa,
                    float vss_kph, p_bool button, p_u32 now_us);
/* shouldLog */
p_bool ce_sdtrig_should_log(const ce_sdtrig *t);

P_END_DECLS

#endif /* CE_SDLOG_H */
