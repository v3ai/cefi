/* ce_tws_bmw.c - BMW VANOS cam reluctor, three teeth (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_bmw.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. */
#include "ce_tws.h"
#include "ce_tws_bmw.h"

void ce_tws_initializeVvtVanosReluctor(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_FALL);

    s->without_tdc = P_TRUE;

    /* SyncEdge::Fall tracks fall-to-fall durations 155/90/115, ratios 0.58/1.28/1.35:
     * sync on the unique short-after-long 0.58 gap, the other two are too close to each other */
    ce_tw_gap2(s, 0.4f, 0.8f);

    /* cam-degree teeth (19.5, 44), (109.5, 199), (219.5, 289) measured from a real N52
     * capture (unit_tests/tests/trigger/resources/real-bmw-e90.teeth, TEST(realBmwE90, realCams)),
     * rotated by +71 so the last edge lands at cycle end */
    ce_tw_add360(s, 90.5f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 115.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add360(s, 180.5f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 270.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add360(s, 290.5f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 360.0f, CE_TV_FALL, CE_TW_PRIMARY);
}
