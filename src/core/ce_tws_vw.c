/* ce_tws_vw.c - VW 60-2 with the last tooth moved (wrong polarity), Skoda Favorit
 * (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_vw.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order: every int converts to
 * float at the point C++ converts it. */
#include "ce_tws.h"
#include "ce_tws_vw.h"

void ce_tws_setSkodaFavorit(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE);

    ce_tw_add360(s, 133.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 177.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add360(s, 180.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 183.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add360(s, 313.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 360.0f, CE_TV_FALL, CE_TW_PRIMARY);

    s->tdc_position = (float)(180 + 47);
    ce_tw_gap3(s, 0, 2.0f, 4.0f);
}

void ce_tws_setVwConfiguration(ce_tw *s)
{
    int totalTeethCount = 60;
    int skippedCount = 2;
    float engineCycle = CE_TW_CYCLE;
    float toothWidth = 0.5f;
    float angleDown;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    ce_tws_addSkippedToothTriggerEvents(CE_TW_PRIMARY, s, 60, 2, toothWidth, 0.0f, engineCycle,
        CE_TWS_NO_LEFT_FILTER, 690.0f);

    angleDown = engineCycle / (float)totalTeethCount
        * ((float)(totalTeethCount - skippedCount - 1) + (1.0f - toothWidth));
    ce_tw_add_clamped(s, 0.0f + angleDown + 12.0f, CE_TV_RISE, CE_TW_PRIMARY,
        CE_TWS_NO_LEFT_FILTER, CE_TWS_NO_RIGHT_FILTER);
    ce_tw_add_clamped(s, 0.0f + engineCycle, CE_TV_FALL, CE_TW_PRIMARY,
        CE_TWS_NO_LEFT_FILTER, CE_TWS_NO_RIGHT_FILTER);

    ce_tw_gap2(s, 1.6f, 4.0f);
    /* this gap is not required to synch on perfect signal but is needed to handle to reject
     * cranking transition noise */
    ce_tw_second_gap(s, 1.0f);
    ce_tw_third_gap(s, 1.0f);
}
