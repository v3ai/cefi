/* ce_dfco.h - deceleration fuel cut-off (DFCO) with the overrun and decel modes, the
 * VSS and gear conditions, the entry delay and the timing retard ramp, translated from
 * rusEFI (universal C).
 * Translated from rusEFI firmware/controllers/algo/fuel/dfco.{h,cpp} at 4185dc5
 * (rusefi/rusefi), (C) rusEFI contributors, GPL v3. See ce_dfco.c for the deviations.
 *
 * A library: settings in ce_dfco_cfg (rusEFI's defaults in ce_dfco_cfg_defaults), live
 * values and the engine state machine's flags in ce_dfco_in. Not wired into ce_engine
 * (cefi's own DFCO keeps running). */
#ifndef CE_DFCO_H
#define CE_DFCO_H

#include "ce_prot.h"

P_BEGIN_DECLS

/* dfco_fuel_cut_mode_e */
#define CE_DFCO_OVERRUN 0
#define CE_DFCO_DECEL   1
#define CE_DFCO_BOTH    2

typedef struct ce_dfco_cfg {
    p_bool enabled;             /* coastingFuelCutEnabled */
    int    mode;                /* dfcoFuelCutMode */
    p_bool requires_gear;       /* coastingFuelCutRequiresGear */
    float  clt;                 /* coastingFuelCutClt, degC: no DFCO at or below */
    float  map;                 /* coastingFuelCutMap, kPa: no DFCO above (+-1 hysteresis) */
    float  tps;                 /* coastingFuelCutTps, %: DFCO below */
    float  rpm_high, rpm_low;   /* coastingFuelCutRpmHigh / Low */
    float  vss_high, vss_low;   /* coastingFuelCutVssHigh / Low */
    float  delay;               /* dfcoDelay, s; 0 = cut immediately */
    float  retard_deg;          /* dfcoRetardDeg, 0..30 */
    float  retard_ramp_in;      /* dfcoRetardRampInTime, s */
    float  sm_decel_rate;       /* smDecelRateThreshold, rpm/s; 0 = no rate fallback */
} ce_dfco_cfg;

typedef struct ce_dfco_in {
    p_u32  now_us;
    float  rpm;                 /* getOrZero */
    float  vss;                 /* getOrZero(VehicleSpeed) */
    float  gear;                /* getOrZero(DetectedGear) */
    p_bool tps_valid; float tps;        /* DriverThrottleIntent */
    p_bool clt_valid; float clt;
    p_bool has_map;             /* Sensor::hasSensor(Map) */
    p_bool map_valid; float map;
    p_bool has_vss;             /* Sensor::hasSensor(VehicleSpeed) */
    p_bool tuning_ve_now;       /* checkIfTuningVeNow() */
    p_bool lua_disable;         /* lua.disableDecelerationFuelCutOff */
    /* the engine state machine */
    p_bool sm_enabled;          /* isEnabled() */
    p_bool sm_decelerating, sm_upshifting, sm_downshifting;
    float  sm_last_rpm_rate;    /* getLastRpmRate() */
} ce_dfco_in;

typedef struct ce_dfco {
    p_bool is_dfco;
    ce_hyst map_hyst;
    ce_tmr since_cut, since_no_cut;
} ce_dfco;

void  ce_dfco_cfg_defaults(ce_dfco_cfg *c);
void  ce_dfco_init(ce_dfco *d);
/* DfcoController::update; call before cut_fuel */
void  ce_dfco_update(ce_dfco *d, const ce_dfco_cfg *c, const ce_dfco_in *in);
/* true if fuel should be cut (the entry delay has passed) */
p_bool ce_dfco_cut_fuel(const ce_dfco *d, const ce_dfco_cfg *c, p_u32 now_us);
/* degrees of timing to retard because of DFCO (positive removes timing) */
float ce_dfco_timing_retard(const ce_dfco *d, const ce_dfco_cfg *c, p_u32 now_us);
float ce_dfco_time_since_cut(const ce_dfco *d, p_u32 now_us);

P_END_DECLS
#endif
