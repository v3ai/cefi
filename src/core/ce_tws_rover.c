/* ce_tws_rover.c - Rover K-series crank wheel (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_rover.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_; addEvent720's default wheel (primary) is passed explicitly. */
#include "ce_tws.h"
#include "ce_tws_rover.h"

/* https://en.wikipedia.org/wiki/Rover_K-series_engine */
void ce_tws_initializeRoverK(ce_tw *s)
{
    float tooth = 20.0f;
    float base;
    int i;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    ce_tw_gap(s, 2.0f);
    /* wow that's odd */
    ce_tw_second_gap2(s, 0.0001f, 100000.0f);
    ce_tw_third_gap(s, 2.0f);

    base = 0.0f;

    for (i = 0; i < 2; i++) {
        ce_tw_add720(s, base + tooth / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, base + tooth, CE_TV_FALL, CE_TW_PRIMARY);
        base += tooth;
    }
    base += tooth;
    for (i = 0; i < 2; i++) {
        ce_tw_add720(s, base + tooth / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, base + tooth, CE_TV_FALL, CE_TW_PRIMARY);
        base += tooth;
    }
    base += tooth;
    for (i = 0; i < 14; i++) {
        ce_tw_add720(s, base + tooth / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, base + tooth, CE_TV_FALL, CE_TW_PRIMARY);
        base += tooth;
    }
    base += tooth;
    for (i = 0; i < 3; i++) {
        ce_tw_add720(s, base + tooth / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, base + tooth, CE_TV_FALL, CE_TW_PRIMARY);
        base += tooth;
    }
    base += tooth;
    for (i = 0; i < 11; i++) {
        ce_tw_add720(s, base + tooth / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, base + tooth, CE_TV_FALL, CE_TW_PRIMARY);
        base += tooth;
    }
}
