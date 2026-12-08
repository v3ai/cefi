/* ce_trigio.c - defaults of the trigger input / output settings (universal C). See
 * ce_trigio.h. Values from rusEFI controllers/algo/engine_configuration.cpp
 * (setDefaultEngineConfiguration: triggerSimulatorRpm, engineSnifferRpmThreshold,
 * engineChartSize), controllers/sensors/vr_pwm.cpp (setDefaultVrThresholds),
 * integration/rusefi_config.txt at 4185dc5, (C) rusEFI contributors, GPL v3. */
#include <string.h>
#include "ce_trigio.h"

#define DEFAULT_SELT_STIM_RPM 1200

void ce_trigio_defaults(ce_trigio_cfg *c)
{
    memset(c, 0, sizeof(*c));
    c->sim_rpm = DEFAULT_SELT_STIM_RPM;
    c->map_cam_angle = 0.0f;
    c->map_sync_threshold = 0u;
    ce_tcomp_cfg_default(&c->comp);
    ce_vrpwm_defaults(&c->vr);
    c->chart_size = (p_u32)CE_WC_DEFAULT_COUNT;
    c->sniffer_rpm_max = (p_u16)CE_WC_DEFAULT_RPM_MAX;
}

void ce_trigio_apply_cam(ce_tcam_cfg *k, const ce_trigio_cfg *c)
{
    k->map_angle = c->map_cam_angle;
    k->map_threshold = (float)c->map_sync_threshold;
}

void ce_trigio_apply(ce_temu *m, ce_wchart *w, const ce_trigio_cfg *c)
{
    /* the speed the emulator starts at (startSimulatedTriggerSignal:
       setTriggerEmulatorRPM(engineConfiguration->triggerSimulatorRpm)) */
    m->rpm = (int)c->sim_rpm;
    ce_wchart_init(w, c->chart_size, (p_u32)c->sniffer_rpm_max);
    w->focus_inputs = c->focus_inputs;
}
