/* fx_gdi.h - the settings structs of the GDI libraries as they were before they read the tune in place (port-gdi's
 * ce_hpfp_cfg, ce_gdi_cfg, ce_gdi_flow_cfg and ce_gdi_lag_cfg with their rusEFI defaults), kept here as the fixture of the
 * ported rusEFI tests: a test fills the struct in rusEFI's own numbers, fx_*_sync writes them into a ce_cfg rounded to the
 * field's storage (as rusEFI stores them), and the wrappers in the test files call the library on that tune. Test code only. */
#ifndef FX_GDI_H
#define FX_GDI_H

#include "ce_cfg.h"
#include "ce_hpfp.h"
#include "ce_gdi.h"

typedef struct ce_hpfp_cfg {
    int   cam_lobes;                   /* hpfpCamLobes */
    int   cam;                         /* hpfpCam, CE_HPFP_CAM_* */
    int   peak_pos;                    /* hpfpPeakPos, deg */
    int   min_angle;                   /* hpfpMinAngle, deg */
    int   activation_angle;            /* hpfpActivationAngle, deg */
    float pump_volume;                 /* hpfpPumpVolume, cc per lobe */
    float pid_p;                       /* hpfpPidP, %/kPa */
    float pid_i;                       /* hpfpPidI, %/kPa/lobe */
    float target_decay;                /* hpfpTargetDecay, kPa/s */
    int   cylinders;                   /* cylindersCount */
    float lobe_qty[CE_HPFP_LOBE_PROFILE_SIZE];     /* hpfpLobeProfileQuantityBins, % of stroke */
    float lobe_angle[CE_HPFP_LOBE_PROFILE_SIZE];   /* hpfpLobeProfileAngle, deg */
    float dead_volts[CE_HPFP_DEADTIME_SIZE];       /* hpfpDeadtimeVoltsBins */
    float dead_ms[CE_HPFP_DEADTIME_SIZE];          /* hpfpDeadtimeMS */
    float target[CE_HPFP_TARGET_SIZE][CE_HPFP_TARGET_SIZE];  /* hpfpTarget [load][rpm], kPa */
    float target_load[CE_HPFP_TARGET_SIZE];        /* hpfpTargetLoadBins */
    float target_rpm[CE_HPFP_TARGET_SIZE];         /* hpfpTargetRpmBins */
    float comp[CE_HPFP_COMP_SIZE][CE_HPFP_COMP_RPM_SIZE];    /* hpfpCompensation [cc/lobe][rpm], % */
    float comp_load[CE_HPFP_COMP_SIZE];            /* hpfpCompensationLoadBins, cc/lobe */
    float comp_rpm[CE_HPFP_COMP_RPM_SIZE];         /* hpfpCompensationRpmBins */
} ce_hpfp_cfg;

typedef struct ce_gdi_cfg {
    int   external_module;      /* externalRusEfiGdiModule */
    int   hvolt;                /* mc33_hvolt, V */
    int   i_boost, i_peak, i_hold;                       /* mc33_i_*, mA */
    int   t_min_boost, t_max_boost, t_peak_off, t_peak_tot, t_bypass, t_hold_off, t_hold_tot;   /* mc33_t_*, us */
    float hpfp_i_peak;          /* mc33_hpfp_i_peak, A */
    float hpfp_i_hold;          /* mc33_hpfp_i_hold, A */
    int   hpfp_i_hold_off;      /* mc33_hpfp_i_hold_off, us */
    int   hpfp_max_hold;        /* mc33_hpfp_max_hold, ms */
} ce_gdi_cfg;

typedef struct ce_gdi_flow_cfg {
    float mc[CE_GDI_MC_SIZE][CE_GDI_MC_SIZE];       /* hpfpFuelMassCompensation [bar][mg] */
    float mc_mass_mg[CE_GDI_MC_SIZE];               /* hpfpFuelMassCompensationFuelMass */
    float mc_bar[CE_GDI_MC_SIZE];                   /* hpfpFuelMassCompensationFuelPressure */
    float lin[CE_GDI_LIN_SIZE][CE_GDI_LIN_SIZE];    /* injectorFlowLinearization [bar][mg], ms */
    float lin_mass_mg[CE_GDI_LIN_SIZE];             /* injectorFlowLinearizationFuelMassBins */
    float lin_bar[CE_GDI_LIN_SIZE];                 /* injectorFlowLinearizationPressureBins */
} ce_gdi_flow_cfg;

typedef struct ce_gdi_lag_cfg {
    float press_kpa[CE_GDI_LAG_PRESS];              /* battLagCorrPressBins */
    float batt_v[CE_GDI_LAG_BATT];                  /* battLagCorrBattBins */
    float ms[CE_GDI_LAG_PRESS][CE_GDI_LAG_BATT];    /* battLagCorrTable [pressure][vbatt] */
    int   abs_for_lag;                              /* useAbsolutePressureForLagTime */
} ce_gdi_lag_cfg;

/* port-gdi's defaults */
void ce_hpfp_defaults(ce_hpfp_cfg *c);
void ce_gdi_defaults(ce_gdi_cfg *c);
void ce_gdi_flow_defaults(ce_gdi_flow_cfg *c);
void ce_gdi_lag_defaults(ce_gdi_lag_cfg *c);

/* write a fixture into the tune, rounded to the stored type and scale of each field (rusEFI's scaled_channel stores
   roundf(value / scale)); a value past the type's range is clamped */
void fx_hpfp_sync(ce_cfg *t, const ce_hpfp_cfg *c);
void fx_gdi_sync(ce_cfg *t, const ce_gdi_cfg *c);
void fx_flow_sync(ce_cfg *t, const ce_gdi_flow_cfg *f);
/* the lag tables and the absolute-pressure bit (the reference pressure is the caller's: t->fuelReferencePressure) */
void fx_lag_sync(ce_cfg *t, const ce_gdi_lag_cfg *l);

#endif
