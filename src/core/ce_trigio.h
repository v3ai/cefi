/* ce_trigio.h - the trigger input / output settings, from the tune (universal C).
 *
 * The libraries ce_tcam (the MAP cam), ce_temu (the trigger emulator), ce_tadc (ADC-sampled
 * VR input), ce_tcomp (comparator VR input), ce_vrpwm (VR threshold PWM), ce_wchart (the engine
 * sniffer), ce_tscope (the trigger scope) and ce_logan (the logic analyzer) read their settings
 * from the tune (page 2: areas trigio, boards, vvt and log, rusEFI's names, types and limits;
 * docs/TUNE_LAYOUT.md): the trigger emulator's speed, pins and pin modes, the comparator's four
 * bytes, the two VR threshold curves, the engine sniffer's chart size and threshold, the logic
 * analyzer's pins, the MAP cam's angle and threshold, debugMode. Nothing here keeps a copy of
 * them: the functions take the tune.
 *
 * Defaults and ranges are rusEFI's engine_configuration.cpp / rusefi_config.txt at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 */
#ifndef CE_TRIGIO_H
#define CE_TRIGIO_H

#include "ce_tcam.h"
#include "ce_tadc.h"
#include "ce_tcomp.h"
#include "ce_vrpwm.h"
#include "ce_wchart.h"
#include "ce_temu.h"
#include "ce_logan.h"

P_BEGIN_DECLS

struct ce_cfg;

/* Sets up the emulator's speed (triggerSimulatorRpm) and the engine sniffer (engineChartSize,
   engineSnifferRpmThreshold, engineSnifferFocusOnInputs) from the tune. The MAP cam's two
   settings reach ce_tcam through ce_tcam_cfg_tune. */
void ce_trigio_apply(ce_temu *m, ce_wchart *w, const struct ce_cfg *c);

/* debugMode 45 (DBG_LOGIC_ANALYZER): the logic analyzer's values go to the debug output channels */
#define CE_DEBUG_LOGIC_ANALYZER 45

P_END_DECLS

#endif /* CE_TRIGIO_H */
