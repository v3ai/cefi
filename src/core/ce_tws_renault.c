/* ce_tws_renault.c - Renault F3R 60-2-2 crank wheel (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_renault.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order.
 * Deviation: rusEFI's two EFI_UNIT_TEST criticalAssertVoid checks of the phase count
 * become checks that set def_error and return (they hold for this shape). */
#include "ce_tws.h"
#include "ce_tws_renault.h"

/* Renault F3R */
void ce_tws_initialize60_2_2_Renault_F(ce_tw *s)
{
    int totalTeethCount = 60;
    float engineCycle = CE_TW_CYCLE;
    float toothWidth = 0.5f;
    float oneTooth;
    int skipped;
    float specialPosition;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    oneTooth = engineCycle / (float)totalTeethCount;

    skipped = 3; /* yes, from this perspective only three are skipped */

    /* remaining 56 teeth while filtering four out */
    ce_tws_addSkippedToothTriggerEvents(CE_TW_PRIMARY, s, totalTeethCount, skipped, toothWidth,
        /*offset*/0.0f, engineCycle, CE_TWS_NO_LEFT_FILTER, 719.0f);

    if (s->phase_count != (totalTeethCount - skipped) * 2 - 1) { /* "Tooth count 60-3" */
        s->def_error = P_TRUE;
        return;
    }

    specialPosition = 58.0f * oneTooth;

    /* single twice-the-width tooth
     * we have that weird API where last FALL is added as 720, all while we do not really
     * care about FALL fronts :( */
    ce_tws_addSkippedToothTriggerEvents(CE_TW_PRIMARY, s, totalTeethCount, 0, toothWidth,
        /*offset*/0.0f, engineCycle, specialPosition - 1.0f, specialPosition - 1.0f + oneTooth);

    if (s->phase_count != (totalTeethCount - skipped) * 2 + 1) { /* "Tooth count 60-2-2" */
        s->def_error = P_TRUE;
        return;
    }

    ce_tw_add(s, 1.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_gap(s, 0.5f);
    ce_tw_second_gap(s, 1.0f);
    ce_tw_third_gap(s, 2.0f);
}
