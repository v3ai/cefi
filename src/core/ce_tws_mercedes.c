/* ce_tws_mercedes.c - Mercedes two segment crank wheel (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_mercedes.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_; addToothRiseFall's default width (10) and wheel (primary) are passed
 * explicitly. */
#include "ce_tws.h"
#include "ce_tws_mercedes.h"

void ce_tws_setMercedesTwoSegment(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE);

    ce_tw_tooth_rise_fall(s, 180.0f, 10.0f, CE_TW_PRIMARY);

    ce_tw_tooth_rise_fall(s, 227.0f, 10.0f, CE_TW_PRIMARY);

    ce_tw_tooth_rise_fall(s, 360.0f, 10.0f, CE_TW_PRIMARY);

    ce_tw_gap(s, 1.35f);
    ce_tw_second_gap(s, 2.84f);
    ce_tw_third_gap(s, 0.26f);
}
