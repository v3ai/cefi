/* ce_gear.h - detected gear from the engine rpm to vehicle speed ratio (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/modules/gear_detector/gear_detector.{h,cpp} and
 *   gear_detector_engineConfiguration.txt, controllers/algo/defaults/default_base_engine.cpp
 *   (transmissionSlipMinVss default).
 *
 * The detector compares engine rpm (or input shaft rpm) with the driveshaft rpm, from the
 * vehicle speed with the wheel revolutions per km and the final drive, or from the output
 * shaft speed, and picks the configured gear ratio it is closest to (geometric mean between
 * two gears as the limit). It publishes the gear as the DetectedGear sensor and, with an
 * output shaft speed, the clutch/converter slip in percent.
 *
 * Settings: ce_gear_cfg. The gear ratio table is read in place from the tune in rusEFI's own
 * storage format (uint16, 0.01 steps), nothing is copied. Deviations: "cefi:" in ce_gear.c. */
#ifndef CE_GEAR_H
#define CE_GEAR_H

#include "ce_sens.h"

P_BEGIN_DECLS

#define CE_GEAR_MAX 10               /* TCU_GEAR_COUNT */

/* init errors (rusEFI criticalError); the first one is returned, ce_gear.errors counts all */
#define CE_GEAR_OK          0
#define CE_GEAR_E_COUNT     1        /* "too many gears" */
#define CE_GEAR_E_RATIO     2        /* "Expecting positive gear ratio for #n" */
#define CE_GEAR_E_ORDER     3        /* "Invalid gear ordering near gear #n" (not fatal) */

typedef struct {
    p_u8 total_gears;                /* totalGearsCount; 0: no gears (only neutral) */
    const p_u16 *gear_ratio;         /* gearRatio[], ratio * 100 (uint16 autoscale 0.01) */
    float rev_per_km;                /* driveWheelRevPerKm */
    p_u16 final_ratio;               /* finalGearRatio, * 100 */
    p_u8 use_oss;                    /* gearDetectionUseOutputShaftSpeed */
    p_u8 rpm_src_iss;                /* gearDetectionRpmSourceIsInputShaftSpeed */
    p_u8 slip_enabled;               /* transmissionSlipDetectionEnabled */
    p_u8 slip_src_iss;               /* transmissionSlipRpmSourceIsInputShaftSpeed */
    p_u8 slip_min_vss;               /* transmissionSlipMinVss, km/h; 0 is 5 (rusEFI's fixup) */
    p_u8 clutch_down_pin;            /* clutchDownPin is assigned (isBrainPinValid) */
    p_u8 clutch_up_pin;              /* clutchUpPin is assigned */
} ce_gear_cfg;

/* rusEFI's defaults: no gears, 1000 revs/km, final drive 1, VSS speed source, slip off, 5 km/h */
void ce_gear_defaults(ce_gear_cfg *c);

typedef struct {
    const ce_gear_cfg *cfg;
    ce_sreg *reg;
    ce_sens sens;                    /* the DetectedGear sensor (registered when gears are set) */
    float thresholds[CE_GEAR_MAX];   /* between gear i and i+1 */
    float ratio;                     /* getGearboxRatio */
    float slip_percent;              /* getSlipPercent: output channel transmissionSlipPercent */
    p_u8 slip_valid;                 /* isSlipValid: transmissionSlipValid */
    p_u8 gear;                       /* m_currentGear: detectedGear */
    p_u8 inited;                     /* isInitialized */
    int errors;
} ce_gear;

/* the constructor; reg is where the DetectedGear sensor registers and the inputs are read */
void ce_gear_init(ce_gear *G, const ce_gear_cfg *cfg, ce_sreg *reg);
/* initGearDetector (also onConfigurationChange): returns CE_GEAR_* */
int  ce_gear_configure(ce_gear *G);
/* onSlowCallback. clutch_down: the clutch-down switch is active; clutch_up: the clutch-up
   switch reads up (engineState.clutchDownState / clutchUpState); now_us for the sensor. */
void ce_gear_update(ce_gear *G, p_u32 now_us, int clutch_down, int clutch_up);
/* determineGearFromRatio: 0 neutral, 1 first, ... */
int   ce_gear_from_ratio(const ce_gear *G, float ratio);
float ce_gear_rpm_in_gear(const ce_gear *G, int gear);       /* getRpmInGear */

P_END_DECLS

#endif
