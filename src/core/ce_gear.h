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
 * Settings are read from the tune where they are (const ce_cfg *): totalGearsCount,
 * gearRatio[] (uint16, 0.01 steps, rusEFI's own storage), finalGearRatio, driveWheelRevPerKm,
 * the speed and rpm source selectors and the slip settings (area "sens" of
 * docs/TUNE_LAYOUT.md). The only derived state is the threshold between each two gears,
 * rebuilt by ce_gear_configure when the tune changed. The clutch switches are not tune fields
 * here: cefi's clutch input is a board input, the caller passes its state (below).
 * Deviations: "cefi:" in ce_gear.c. */
#ifndef CE_GEAR_H
#define CE_GEAR_H

#include "ce_sens.h"

P_BEGIN_DECLS

struct ce_cfg;

#define CE_GEAR_MAX 10               /* TCU_GEAR_COUNT */

/* init errors (rusEFI criticalError); the first one is returned, ce_gear.errors counts all */
#define CE_GEAR_OK          0
#define CE_GEAR_E_COUNT     1        /* "too many gears" */
#define CE_GEAR_E_RATIO     2        /* "Expecting positive gear ratio for #n" */
#define CE_GEAR_E_ORDER     3        /* "Invalid gear ordering near gear #n" (not fatal) */

typedef struct {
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
void ce_gear_init(ce_gear *G, ce_sreg *reg);
/* initGearDetector (also onConfigurationChange): returns CE_GEAR_* */
int  ce_gear_configure(ce_gear *G, const struct ce_cfg *c);
/* onSlowCallback. clutch_down / clutch_up are the switch states of rusEFI's engineState
   (clutchDownState: the pedal is down; clutchUpState: the pedal reads up) when the board has
   that switch (rusEFI: its pin is assigned), and -1 when it does not; now_us is for the sensor. */
void ce_gear_update(ce_gear *G, const struct ce_cfg *c, p_u32 now_us, int clutch_down,
                    int clutch_up);
/* determineGearFromRatio: 0 neutral, 1 first, ... */
int   ce_gear_from_ratio(const ce_gear *G, const struct ce_cfg *c, float ratio);
float ce_gear_rpm_in_gear(const ce_gear *G, const struct ce_cfg *c, int gear);   /* getRpmInGear */

P_END_DECLS

#endif
