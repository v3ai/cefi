/* ce_tws_chrysler.h - Chrysler, Dodge and Jeep trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_chrysler.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. */
#ifndef CE_TWS_CHRYSLER_H
#define CE_TWS_CHRYSLER_H

#include "ce_tw.h"

P_BEGIN_DECLS

#define CE_TWS_CHRYSLER_NGC4_GAP 1
#define CE_TWS_CHRYSLER_NGC6_GAP 1.5f

void ce_tws_configureNeon1995TriggerWaveformOnlyCrank(ce_tw *s); /* TT_DODGE_NEON_1995 */

void ce_tws_configureNeon2003TriggerWaveformCam(ce_tw *s);       /* TT_DODGE_NEON_2003_CAM */
void ce_tws_configureNeon2003TriggerWaveformCrank(ce_tw *s);     /* TT_DODGE_NEON_2003_CRANK */
void ce_tws_initDodgeRam(ce_tw *s);                              /* TT_DODGE_RAM */

void ce_tws_configureDodgeStratusTriggerWaveform(ce_tw *s);      /* TT_DODGE_STRATUS */

void ce_tws_initJeep18_2_2_2(ce_tw *s);                          /* TT_JEEP_18_2_2_2 */
void ce_tws_initJeep_XJ_4cyl_2500(ce_tw *s);                     /* TT_JEEP_4_CYL */

void ce_tws_configureChryslerNGC_36_2_2(ce_tw *s);               /* TT_CHRYSLER_NGC_36_2_2 */
void ce_tws_configureJeepEVD_36_2_2(ce_tw *s);                   /* TT_JEEP_EVD_36_2_2 */

void ce_tws_configureChryslerPhaserV6(ce_tw *s);                 /* TT_CHRYSLER_PHASER_v6 */
void ce_tws_configureChryslerPhaserV8(ce_tw *s);                 /* TT_CHRYSLER_PHASER_v8 */

P_END_DECLS

#endif /* CE_TWS_CHRYSLER_H */
