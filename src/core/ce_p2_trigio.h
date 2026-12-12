/* ce_p2_trigio.h - tune page 2, area "trigio": declarations.
 * The trigger emulator, VR and comparator, scope settings.
 *
 * Page-2 bytes [26112, 26112 + 256) are reserved for this
 * area, with no output channels (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_trigio.c. Booleans are BIT rows, a field new since the last
 * release goes in the SINCE list with the CE_TUNE_REV that adds it.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Bit:     X(name, byte, bit, "off label", "on label", since)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_TRIGIO_H
#define CE_P2_TRIGIO_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_TRIGIO_OFF      26112
#define CE_P2_TRIGIO_SIZE     256
#define CE_P2_TRIGIO_BUDGET   40   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_TRIGIO_OCH_OFF  992    /* the 32 bytes the plan left unassigned (docs/TUNE_LAYOUT.md, "Output channels") */
#define CE_P2_TRIGIO_OCH_SIZE 32
#define CE_P2_TRIGIO_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_TRIGIO_OCH2_SIZE 0

/* The trigger emulator, the comparator and the VR threshold PWM (tune revision 4, trigio): rusEFI's names,
   types and limits (rusefi_config.txt at 4185dc5). The libraries (ce_temu, ce_tcomp, ce_vrpwm, ce_wchart,
   ce_logan) read them in place; the pins are the board's output numbers (0 none), hardware: restart fields. */
#define CE_P2_TRIGIO_SCALARS(X) \
 X(triggerSimulatorRpm, U16, 26112, "RPM", "1", "0", "30000", 0, "") \
 X(triggerCompCenterVolt, U08, 26117, "V", "0.02", "0", "5.1", 2, "") \
 X(triggerCompHystMin, U08, 26118, "V", "0.02", "0", "5.1", 2, "") \
 X(triggerCompHystMax, U08, 26119, "V", "0.02", "0", "5.1", 2, "") \
 X(triggerCompSensorSatRpm, U08, 26120, "RPM", "50", "0", "12000", 0, "") \
 X(vrThreshold1_pin, U16, 26134, "", "1", "0", "32", 0, "") \
 X(vrThreshold2_pin, U16, 26148, "", "1", "0", "32", 0, "")
/* camSimulatorPinMode is rusEFI's pin_output_mode_e: one bit (default, open drain) */
#define CE_P2_TRIGIO_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(camSimulatorPinMode, 26116, 0, "default", "open drain", 4)
#define CE_P2_TRIGIO_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */ \
 X(camSimulatorPinMode)
#define CE_P2_TRIGIO_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(triggerSimulatorRpm, 4) X(triggerSimulatorPinModes, 4) \
 X(triggerCompCenterVolt, 4) X(triggerCompHystMin, 4) X(triggerCompHystMax, 4) \
 X(triggerCompSensorSatRpm, 4) X(vrThreshold1_rpmBins, 4) X(vrThreshold1_values, 4) \
 X(vrThreshold1_pin, 4) X(vrThreshold2_rpmBins, 4) X(vrThreshold2_values, 4) X(vrThreshold2_pin, 4)
#define CE_P2_TRIGIO_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(triggerSimulatorPinModes) X(triggerCompCenterVolt) X(triggerCompHystMin) \
 X(triggerCompHystMax) X(triggerCompSensorSatRpm) X(vrThreshold1_pin) X(vrThreshold2_pin)
#define CE_P2_TRIGIO_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(triggerCompCenterVolt, 0.02f) X(triggerCompHystMin, 0.02f) X(triggerCompHystMax, 0.02f) \
 X(triggerCompSensorSatRpm, 50.0f)
/* vrThreshold[2] (vr_threshold_s): the curve is 6 points of rpm in steps of 50 and volts in steps of 0.01 */
#define CE_P2_TRIGIO_ARRAYS(X) \
 X(triggerSimulatorPinModes, U08, 26114, 2, 1, "", "1", "0", "1", 0) \
 X(vrThreshold1_rpmBins, U08, 26122, 6, 1, "rpm", "50", "0", "12000", 0) \
 X(vrThreshold1_values, U08, 26128, 6, 1, "volts", "0.01", "0", "2.5", 2) \
 X(vrThreshold2_rpmBins, U08, 26136, 6, 1, "rpm", "50", "0", "12000", 0) \
 X(vrThreshold2_values, U08, 26142, 6, 1, "volts", "0.01", "0", "2.5", 2)
/* the cam channels, the VVT of the other three cams, the MAP cam's counters; the flags byte holds
   vvtChannel1..4 (the cams' input levels, bits 0..3) and triggerScopeReady (bit 4, the platform's: ORed in
   when the trigger scope has a buffer, CE_TRIGIO_SCOPE_READY) */
#define CE_P2_TRIGIO_OCH(X) \
 X(vvtPositionB1E, S16, 992, "deg", "0.1", 1) \
 X(vvtPositionB2I, S16, 994, "deg", "0.1", 1) \
 X(vvtPositionB2E, S16, 996, "deg", "0.1", 1) \
 X(vvtCamCounter, U16, 998, "", "1", 0) \
 X(mapVvt_MAP_AT_SPECIAL_POINT, S16, 1000, "kPa", "0.1", 1) \
 X(mapVvt_MAP_AT_DIFF, S16, 1002, "kPa", "0.1", 1) \
 X(mapVvt_MAP_AT_CYCLE_COUNT, S08, 1004, "distance", "1", 0) \
 X(mapVvt_sync_counter, U08, 1005, "counter", "1", 0) \
 X(trigioFlags, U08, 1006, "", "1", 0)
#define CE_TRIGIO_SCOPE_READY 0x10u

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_trigio_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_trigio_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_trigio_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_TRIGIO_H */
