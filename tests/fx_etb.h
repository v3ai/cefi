/* fx_etb.h - the settings structs of the electronic throttle library as they were before it read the tune in place
 * (port-etb's ce_etb_cfg, the calibration part of its ce_etb_senscfg and the float PID's pid_s), kept here as the
 * fixture of the ported rusEFI tests: a test fills the struct in rusEFI's own numbers, fx_etb_sync writes them into a
 * ce_cfg (as rusEFI stores them), and the wrappers in test_etb.c call the library on that tune. fx_etb_back reads the
 * limits the auto calibration wrote through ce_tune_set back into the struct. Test code only. */
#ifndef FX_ETB_H
#define FX_ETB_H

#include "ce_cfg.h"
#include "ce_etb.h"

typedef struct ce_pidcfg {           /* rusEFI pid_s */
    float p, i, d;
    p_s16 offset, period_ms, min_value, max_value;
} ce_pidcfg;

typedef struct ce_etb_cfg {
    p_u8  funcs[CE_ETB_COUNT];        /* etbFunctions: CE_DC_* */
    ce_pidcfg etb;                    /* etb (pid_s) */
    ce_pidcfg ewg;                    /* etbWastegatePid */
    p_s16 iterm_min, iterm_max;       /* etb_iTermMin, etb_iTermMax */
    float idle_range;                 /* etbIdleThrottleRange, % */
    p_u16 rev_limit_start;            /* etbRevLimitStart, rpm, 0 = off */
    p_u16 rev_limit_range;            /* etbRevLimitRange, rpm */
    p_u8  min_position;               /* etbMinimumPosition, x0.1 % */
    p_u8  max_position;               /* etbMaximumPosition, % */
    p_u8  jam_threshold;              /* etbJamDetectThreshold, %, 0 = off */
    p_u8  jam_timeout;                /* etbJamTimeout, x0.02 s, 0 = off */
    p_bool disable_when_stopped;      /* disableEtbWhenEngineStopped */
    p_bool pause;                     /* pauseEtbControl */
    p_s32 als_etb_add;                /* ALSEtbAdd, % */
    p_s16 freq;                       /* etbFreq, Hz */
    p_bool two_wires;                 /* etb_use_two_wires */
    p_bool dc_inverted;               /* stepperDcInvertedPins */
    p_bool use_hbridges_for_stepper;  /* useHbridgesToDriveIdleStepper */
    float bias_bins[CE_ETB_BIAS_LEN];     /* etbBiasBins, % */
    float bias_values[CE_ETB_BIAS_LEN];   /* etbBiasValues, % duty */
    p_s8  wg_bias_bins[CE_ETB_BIAS_LEN];  /* dcWastegateBiasBins, % */
    p_s16 wg_bias_values[CE_ETB_BIAS_LEN];/* dcWastegateBiasValues, x0.01 % duty */
    p_u8  pedal_table[CE_PEDAL_SIZE][CE_PEDAL_RPM_SIZE]; /* pedalToTpsTable [pedal][rpm], % */
    p_u8  pedal_bins[CE_PEDAL_SIZE];      /* pedalToTpsPedalBins, % */
    p_u8  pedal_rpm_bins[CE_PEDAL_RPM_SIZE]; /* pedalToTpsRpmBins, x100 rpm */
    p_s8  t2_trim[CE_ETB2_TRIM_SIZE][CE_ETB2_TRIM_RPM_SIZE]; /* throttle2TrimTable, x0.1 % */
    p_u8  t2_tps_bins[CE_ETB2_TRIM_SIZE]; /* throttle2TrimTpsBins, % */
    p_u8  t2_rpm_bins[CE_ETB2_TRIM_RPM_SIZE]; /* throttle2TrimRpmBins, x100 rpm */
    p_s8  tc_drop[CE_TC_SPEED_SIZE][CE_TC_SLIP_SIZE]; /* tractionControlEtbDrop [speed][slip], % */
    p_u16 tc_slip_bins[CE_TC_SLIP_SIZE];  /* tractionControlSlipBins, x0.01 */
    p_u8  tc_speed_bins[CE_TC_SPEED_SIZE];/* tractionControlSpeedBins */
} ce_etb_cfg;

/* the calibration the auto calibration writes (tps_limit_t, 5 mV counts; volts for the wastegate) */
typedef struct ce_etb_senscfg {
    p_s16 tps1_min, tps1_max;
    p_s16 tps1_sec_min, tps1_sec_max;
    p_s16 tps2_min, tps2_max;
    p_s16 tps2_sec_min, tps2_sec_max;
    float wg_closed_v, wg_open_v;
} ce_etb_senscfg;

/* port-etb's defaults (setDefaultEtbParameters, setDefaultEtbBiasCurve, the base engine's ETB lines), and the sensor
   calibration defaults of engine_configuration.cpp that the auto calibration test starts from */
void fx_etb_defaults(ce_etb_cfg *c);
void fx_etb_senscfg_defaults(ce_etb_senscfg *s);
/* write the fixture into the tune, as the rusEFI storage types hold it */
void fx_etb_sync(ce_cfg *t, const ce_etb_cfg *c, const ce_etb_senscfg *s);
/* the calibration of the tune back into the fixture */
void fx_etb_back(const ce_cfg *t, ce_etb_senscfg *s);

#endif
