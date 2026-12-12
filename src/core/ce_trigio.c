/* ce_trigio.c - the trigger input / output settings from the tune (universal C). See
 * ce_trigio.h. Values from rusEFI controllers/algo/engine_configuration.cpp
 * (startSimulatedTriggerSignal: setTriggerEmulatorRPM(triggerSimulatorRpm), initWaveChart) at
 * 4185dc5, (C) rusEFI contributors, GPL v3. */
#include "ce_trigio.h"
#include "ce_cfg.h"

void ce_trigio_apply(ce_temu *m, ce_wchart *w, const ce_cfg *c)
{
    /* the speed the emulator starts at (startSimulatedTriggerSignal:
       setTriggerEmulatorRPM(engineConfiguration->triggerSimulatorRpm)) */
    m->rpm = (int)c->triggerSimulatorRpm;
    ce_wchart_init(w, (p_u32)c->engineChartSize, (p_u32)c->engineSnifferRpmThreshold);
    w->focus_inputs = CE_B(c, engineSnifferFocusOnInputs) ? P_TRUE : P_FALSE;
}
