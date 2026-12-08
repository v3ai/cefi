/* ce_trigio.h - the settings of the trigger input / output infrastructure that are not in the
 * tune page yet (universal C).
 *
 * The libraries ce_tcam (the MAP cam), ce_temu (the trigger emulator), ce_tadc (ADC-sampled
 * VR input), ce_tcomp (comparator VR input), ce_vrpwm (VR threshold PWM), ce_wchart (the engine
 * sniffer), ce_tscope (the trigger scope) and ce_logan (the logic analyzer) take their
 * settings from C structs, each in its header. ce_cfg.h's tune page is full, so none of the
 * settings below is a tune field yet: ce_trigio_cfg gathers them with rusEFI's defaults
 * (ce_trigio_defaults), ready to be filled from a second tune page. The list of the fields
 * a tune page has to carry (rusEFI's name, type, units) is in the report of the commit that
 * added these files and in the comment at each field here.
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

typedef struct ce_trigio_cfg {
    /* trigger emulator */
    p_u16 sim_rpm;                 /* triggerSimulatorRpm, rpm 0..30000: DEFAULT_SELT_STIM_RPM 1200 */
    p_u8 sim_pin_mode[2];          /* triggerSimulatorPinModes[2]: output pin mode (0 default) */
    p_u8 cam_sim_pin_mode;         /* camSimulatorPinMode */
    /* (the pins triggerSimulatorPins[2] and camSimulatorPin are board pins: 0 = none) */
    p_u8 sim_pin[2];               /* board output numbers, 0 = none */
    p_u8 cam_sim_pin;
    /* the MAP cam */
    float map_cam_angle;           /* mapCamDetectionAnglePosition, deg 0..360: default 0 */
    p_u8 map_sync_threshold;       /* mapSyncThreshold, kPa 0..50: default 0 */
    /* the comparator input */
    ce_tcomp_cfg comp;             /* triggerCompCenterVolt, triggerCompHystMin / Max, triggerCompSensorSatRpm */
    /* the VR threshold PWM */
    ce_vrpwm_cfg vr;               /* vrThreshold[2]: rpmBins[6], values[6], pin */
    /* the engine sniffer */
    p_u32 chart_size;              /* engineChartSize, events 0..300 (400 in a test build): default 300 */
    p_u16 sniffer_rpm_max;         /* engineSnifferRpmThreshold, rpm: default 2500 */
    p_bool focus_inputs;           /* engineSnifferFocusOnInputs: default off */
    p_bool show_logic_levels;      /* displayLogicLevelsInEngineSniffer: default off */
    /* the logic analyzer */
    p_u8 la_pin[CE_LOGAN_CHANNELS];      /* logicAnalyzerPins[4]: board input numbers, 0 = none */
    /* debug */
    p_u8 debug_mode;               /* debugMode: 45 = Logic_Analyzer (DBG_LOGIC_ANALYZER) */
} ce_trigio_cfg;

/* rusEFI's defaults: setDefaultEngineConfiguration (triggerSimulatorRpm 1200,
   engineSnifferRpmThreshold 2500, engineChartSize 300) and setDefaultVrThresholds, the
   rest zero */
void ce_trigio_defaults(ce_trigio_cfg *c);
/* Puts the MAP cam's two settings into the cam settings of the engine's trigger (the
   other cam settings come from ce_tcam_cfg_tune). */
void ce_trigio_apply_cam(ce_tcam_cfg *k, const ce_trigio_cfg *c);
/* Sets up the emulator's speed and the sniffer from the settings */
void ce_trigio_apply(ce_temu *m, ce_wchart *w, const ce_trigio_cfg *c);

P_END_DECLS

#endif /* CE_TRIGIO_H */
