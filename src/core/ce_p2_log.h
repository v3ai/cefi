/* ce_p2_log.h - tune page 2, area "tooth and composite logger": declarations.
 *
 * Page-2 bytes [7680, 7680 + 128) and output-channel bytes [480, 480 + 16) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_log.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_LOG_H
#define CE_P2_LOG_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_LOG_OFF      7680
#define CE_P2_LOG_SIZE     128
#define CE_P2_LOG_BUDGET   48   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_LOG_OCH_OFF  480
#define CE_P2_LOG_OCH_SIZE 16
#define CE_P2_LOG_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_LOG_OCH2_SIZE 0

/* The SD log and the tooth logger (tslog, revision 3): rusEFI's names, types and limits
   (rusefi_config.txt at 4185dc5); read in place by ce_mlg (ce_logopt_configure) and ce_tlog_slow. The
   engine sniffer's chart size and focus switch and rusEFI's debugMode (45 = the logic analyzer's values in the
   debug output channels, DBG_LOGIC_ANALYZER; the .ini's names would be 668 characters, over the 509 that C90 string
   literals may have, so it shows the number) are trigio's (tune revision 4). */
#define CE_P2_LOG_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(sdCardConditionalLogging, 7698, 0, "disabled", "enabled", 3) \
 X(engineSnifferFocusOnInputs, 7704, 0, "no", "yes", 4) \
 X(isSdCardEnabled, 7707, 0, "disabled", "enabled", 8) \
 X(alwaysWriteSdCard, 7708, 0, "no", "yes", 8)
/* the SD card manager (sdcard, tune revision 8): isSdCardEnabled starts the card at boot (a restart bit: its byte is its own),
   alwaysWriteSdCard keeps the log files open while the card is ejected from the PC side. ce_sdm_configure copies them with
   sdLoggerMode into the manager's three-integer cache. */
#define CE_P2_LOG_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */ \
 X(isSdCardEnabled)
#define CE_P2_LOG_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(sdLoggerMode, 3) X(sdCardLogFrequency, 3) X(sdLogStartRpm, 3) X(sdLogStopRpm, 3) \
 X(sdLogMinMap, 3) X(sdLogTriggerPin, 3) X(engineSnifferRpmThreshold, 3) X(sdLogStopDelay, 3) \
 X(sdLogMinTps, 3) X(sdLogMinVss, 3) X(sdLogTriggerPinMode, 3) \
 X(engineChartSize, 4) X(debugMode, 4)
/* sdLoggerMode 0 is rusEFI's default; cefi's factory value is 1 (Full MLG), the log was always on when
   the card is there and sd_log is set (PARITY). The toggle button's pin is the board's input number
   (0 none), its mode rusEFI's pin_input_mode_e: pins change the hardware, restart fields. */
#define CE_P2_LOG_SCALARS(X) \
 X(sdLoggerMode, U08, 7680, "", "1", "0", "4", 0, "\"Off\", \"Full MLG\", \"Trigger bin\", \"Trigger CSV\", \"DTC Freeze Frame\"") \
 X(sdCardLogFrequency, U16, 7682, "hz", "1", "1", "250", 0, "") \
 X(sdLogStartRpm, U16, 7684, "rpm", "1", "0", "30000", 0, "") \
 X(sdLogStopRpm, U16, 7686, "rpm", "1", "0", "30000", 0, "") \
 X(sdLogMinMap, U16, 7688, "kPa", "1", "0", "1000", 0, "") \
 X(sdLogTriggerPin, U16, 7690, "", "1", "0", "32", 0, "") \
 X(engineSnifferRpmThreshold, U16, 7692, "RPM", "1", "0", "30000", 0, "") \
 X(sdLogStopDelay, U08, 7694, "sec", "1", "0", "255", 0, "") \
 X(sdLogMinTps, U08, 7695, "%", "1", "0", "100", 0, "") \
 X(sdLogMinVss, U08, 7696, "kph", "1", "0", "255", 0, "") \
 X(sdLogTriggerPinMode, U08, 7697, "", "1", "0", "2", 0, "\"DEFAULT\", \"PULLUP\", \"PULLDOWN\"") \
 X(engineChartSize, U32, 7700, "count", "1", "0", "300", 0, "") \
 X(debugMode, U08, 7706, "", "1", "0", "48", 0, "")
#define CE_P2_LOG_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(sdLogTriggerPin) X(sdLogTriggerPinMode)
#define CE_P2_LOG_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_LOG_ARRAYS(X)
/* the SD manager's channels (rusEFI output_channels.txt sd_error, sdCardMode, canReWidebandCmdStatus and the sd_* bits; sdStatus is
   cefi's console number; sdLoggingState is the log trigger's CE_SDL_* state, rusEFI's sd_log_state_e): the platform points ce_engine.sd at what ce_sdm_outputs fills (0: no manager, all zero) */
#define CE_P2_LOG_OCH(X) \
 X(sd_error, U08, 480, "", "1", 0) \
 X(sdCardMode, U08, 481, "", "1", 0) \
 X(sdFlags, U08, 482, "", "1", 0) \
 X(canReWidebandCmdStatus, U08, 483, "", "1", 0) \
 X(sd_status, U08, 484, "", "1", 0) \
 X(sdLoggingState, U08, 485, "code", "1", 0)
#define CE_SD_FL_PRESENT   0x01u
#define CE_SD_FL_FORMATING 0x02u
#define CE_SD_FL_ACTIVE_WR 0x04u
#define CE_SD_FL_ACTIVE_RD 0x08u
#define CE_SD_FL_MSD       0x10u    /* rusEFI sd_msd: the PC has the card (mode PC) */

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_log_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_log_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_log_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_LOG_H */
