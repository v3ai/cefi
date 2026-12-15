/* ce_p2_sys.h - tune page 2, area "system": declarations.
 *
 * Page-2 bytes [8064, 8064 + 128) and output-channel bytes [0, 0 + 0) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_sys.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_SYS_H
#define CE_P2_SYS_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_SYS_OFF      8064
#define CE_P2_SYS_SIZE     128
#define CE_P2_SYS_BUDGET   80   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_SYS_OCH_OFF  0
#define CE_P2_SYS_OCH_SIZE 0
#define CE_P2_SYS_OCH2_OFF  1136   /* the channel block's extension (CE_OCH_SIZE 1536, docs/TUNE_LAYOUT.md) */
#define CE_P2_SYS_OCH2_SIZE 24

/* tune2_layout (offset 8190) never moves; bump CE_CFG2_LAYOUT (ce_cfg2.h) when a page-2
   field moves or changes meaning. tune2_rev (8188) is the revision stamp (read-only, ce_cfg.h).
   Bytes 8064-8091 held the demo_* fields of the first page-2 firmware (rusefi-port): the fields are
   deleted, the bytes stay unused for good, since an older firmware reads them as the old fields
   (docs/TUNE_LAYOUT.md, "Revisions"). */
/* rethrowHardFault (console, tune revision 25): rusEFI's; a hard fault of the last run is a critical error of
   this one (ce_err). Read once, at the start. */
/* TunerStudio over the UARTs (tsuart, tune revision 26): rusEFI's names, types, limits and defaults.
   uartConsoleSerialSpeed is the primary UART's speed, tunerStudioSerialSpeed the secondary's and what a
   Bluetooth module is set to; 0 means the default. The two pins are the secondary UART's, as 1 + 16 x port
   (A = 0) + bit (PC10 = 43), 0 for no secondary UART: they are the controller's own pins, not the board's
   output numbers, since a UART works only on the pins that carry it. */
/* The two-stroke engine and the no-sync shapes (twostroke, tune revision 5): rusEFI's twoStroke (bit), and
   allow_no_sync, cefi's own opt-in for the shapes with no single sync tooth (rusEFI always runs them: its
   first edge is the sync point). Both rebuild the trigger: restart BITs, each in a byte of its own. */
#define CE_P2_SYS_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(twoStroke, 8092, 0, "Four Stroke", "Two Stroke", 5) \
 X(allow_no_sync, 8093, 0, "refuse", "allow", 5) \
 X(rethrowHardFault, 8107, 0, "no", "yes", 25)
#define CE_P2_SYS_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */ \
 X(twoStroke) X(allow_no_sync)
#define CE_P2_SYS_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(tune2_rev, 1) X(warningPeriod, 7) \
 X(benchTestOnTime, 21) \
 X(benchTestOffTime, 21) \
 X(benchTestCount, 21) \
 X(ignitionKeyDigitalPin, 23) X(ignitionKeyDigitalPinMode, 23) \
 X(uartConsoleSerialSpeed, 26) X(tunerStudioSerialSpeed, 26) X(binarySerialTxPin, 26) X(binarySerialRxPin, 26)
#define CE_P2_SYS_SCALARS(X) \
 X(warningPeriod, S16, 8094, "seconds", "1", "0", "60", 0, "") \
 X(tune2_rev,       U16, 8188, "",      "1",     "0",    "65535", 0, "") \
 X(tune2_layout,    U16, 8190, "",      "1",     "0",    "65535", 0, "") \
 X(benchTestOnTime, U16, 8096, "ms", "0.01", "1", "500", 2, "") \
 X(benchTestOffTime, U16, 8098, "ms", "0.1", "5", "2000", 1, "") \
 X(benchTestCount, U32, 8100, "", "1", "1", "10000000", 0, "") \
 X(ignitionKeyDigitalPin, U16, 8104, "", "1", "0", "32", 0, "") \
 X(ignitionKeyDigitalPinMode, U08, 8106, "", "1", "0", "6", 0, "\"DEFAULT\", \"PULLUP\", \"PULLDOWN\", \"INVALID\", \"DEFAULT inverted\", \"PULLUP inverted\", \"PULLDOWN inverted\"") \
 X(uartConsoleSerialSpeed, U32, 8108, "BPs", "1", "0", "1000000", 0, "") \
 X(tunerStudioSerialSpeed, U32, 8112, "BPs", "1", "0", "1000000", 0, "") \
 X(binarySerialTxPin, U16, 8116, "", "1", "0", "144", 0, "") \
 X(binarySerialRxPin, U16, 8118, "", "1", "0", "144", 0, "")
#define CE_P2_SYS_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(ignitionKeyDigitalPin) X(ignitionKeyDigitalPinMode) \
 X(uartConsoleSerialSpeed) X(tunerStudioSerialSpeed) X(binarySerialTxPin) X(binarySerialRxPin)
#define CE_P2_SYS_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(benchTestOnTime, 0.01f) \
 X(benchTestOffTime, 0.1f)
#define CE_P2_SYS_ARRAYS(X)
/* the warning store (rusEFI warningCounter, lastErrorCode and recentErrorCode[8], ce_dtc): the channel block's extension */
#define CE_F_benchTestOnTime(c) ((float)(c)->benchTestOnTime * 0.01f)
#define CE_F_benchTestOffTime(c) ((float)(c)->benchTestOffTime * 0.1f)
#define CE_P2_SYS_OCH(X) \
 X(warningCounter, U16, 1136, "count", "1", 0) \
 X(lastErrorCode, U16, 1138, "error", "1", 0) \
 X(recentErrorCode1, U16, 1140, "error", "1", 0) X(recentErrorCode2, U16, 1142, "error", "1", 0) \
 X(recentErrorCode3, U16, 1144, "error", "1", 0) X(recentErrorCode4, U16, 1146, "error", "1", 0) \
 X(recentErrorCode5, U16, 1148, "error", "1", 0) X(recentErrorCode6, U16, 1150, "error", "1", 0) \
 X(recentErrorCode7, U16, 1152, "error", "1", 0) X(recentErrorCode8, U16, 1154, "error", "1", 0) \
 X(errorFlags, U08, 1156, "", "1", 0) X(resetCause, U08, 1157, "", "1", 0) X(bootCount, U16, 1158, "count", "1", 0)
/* errorFlags (ce_err, 0 without it): hasCriticalError is rusEFI's; lastRunCrashed, resetCause (CE_RESET_*) and
   bootCount are cefi's (rusEFI prints them to its console) */
#define CE_ERRF_CRITICAL 0x01u
#define CE_ERRF_CRASHED  0x02u

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_sys_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_sys_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_sys_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_SYS_H */
