/* ce_tws.h - trigger shapes: rusEFI's waveform init functions (universal C).
 * Translated from the headers in rusEFI firmware/controllers/trigger/decoders at 4185dc5, (C) rusEFI
 * contributors, GPL v3. Every function keeps rusEFI's name, prefixed ce_tws_, and fills
 * a ce_tw (ce_tw.h). One file per rusEFI decoder file: ce_tws_<make>.c. */
#ifndef CE_TWS_H
#define CE_TWS_H

#include "ce_tw.h"

P_BEGIN_DECLS

/* trigger_universal.h */
#define CE_TWS_NO_LEFT_FILTER  (-1.0f)
#define CE_TWS_NO_RIGHT_FILTER 1000.0f

void ce_tws_addSkippedToothTriggerEvents(int wheel, ce_tw *s, int totalTeethCount,
    int skippedCount, float toothWidthPercentage, float offset, float engineCycle,
    float filterLeft, float filterRight);
void ce_tws_initializeSkippedToothTrigger(ce_tw *s, int totalTeethCount, int skippedCount,
    int operationMode, int syncEdge);
void ce_tws_configure3_1_cam(ce_tw *s);                    /* TT_3_1_CAM */
void ce_tws_configureOnePlusOne(ce_tw *s);
void ce_tws_configureQuickStartSenderWheel(ce_tw *s);      /* TT_VVT_BOSCH_QUICK_START */
void ce_tws_configureKawaKX450F(ce_tw *s);                 /* TT_KAWA_KX450F */
void ce_tws_configure3ToothCrank(ce_tw *s);                /* TT_3_TOOTH_CRANK */
void ce_tws_configure6ToothCrank(ce_tw *s);                /* TT_6_TOOTH_CRANK */
void ce_tws_configure12ToothCrank(ce_tw *s);               /* TT_12_TOOTH_CRANK */

/* trigger_structure.cpp initializeRiseOnlyTrigger: one rising tooth of width w (degrees)
   at each angle; rusEFI's default mode is CE_OM_CAM. The W form takes a width per tooth. */
void ce_tws_initializeRiseOnlyTrigger(ce_tw *s, float w, const float angles[], int count,
    int mode);
void ce_tws_initializeRiseOnlyTriggerW(ce_tw *s, const float w[], const float angles[],
    int count, int mode);

P_END_DECLS

#endif /* CE_TWS_H */
