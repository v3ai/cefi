/* ce_tws_renix.c - Renix (AMC/Jeep) trigger shapes: 44-2-2, 66-2-2-2 and the Jeep
 * 66-2-2-2 (universal C). https://en.wikipedia.org/wiki/Renix
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_renix.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order. JeepRenix66_2_2 has external
 * linkage in rusEFI but no header declaration and no caller outside this file: it is
 * static here, and its size_t parameters are int. */
#include "ce_tws.h"
#include "ce_tws_renix.h"

static void commonRenix(ce_tw *s)
{
    /* 44-2-2 is symmetrical so we only need to define one half (180 crank degrees).
     * The half consists of 22 evenly spaced tooth slots out of which two are
     * missing. Real-world recordings (see unit_tests .../renix_44_2_2.csv) show
     * that the two missing teeth are NOT adjacent: they sit at slot 0 and slot 2,
     * i.e. the wheel produces two consecutive ~2x gaps separated by a single
     * regular tooth followed by 18 regular teeth. */
    const int slotCount = 22;
    const float slot = ce_tw_cycle_duration(s) / (float)slotCount; /* hint: slot = 8.181818 degrees */
    int i;
    float slotStart;

    for (i = 0; i < slotCount; i++) {
        /* the two missing teeth, one slot apart */
        if (i == 0 || i == 2) {
            continue;
        }

        slotStart = (float)i * slot;
        ce_tw_add_angle(s, slotStart + slot / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
        if (i == slotCount - 1) {
            /* float math error accumulates at this point so we have to spell out 180 */
            ce_tw_add_angle(s, ce_tw_cycle_duration(s), CE_TV_FALL, CE_TW_PRIMARY);
        } else {
            ce_tw_add_angle(s, slotStart + slot, CE_TV_FALL, CE_TW_PRIMARY);
        }
    }

    /* Sync on the tooth at slot 1: it follows the missing slot 0 (a 2x gap),
     * while the preceding tooth (slot 21 of the previous cycle) was a regular
     * tooth - so this/last = 2.0 and last/prev = 1.0.
     * Ideal gap ratios for the 44-2-2 pattern are:
     * 1.0 - 2.0 - 1.0 - 0.5
     * But due to timing artifacts first gap may be significantly shorter than 2x
     * throwing everything off.
     * So we use a more relaxed range for the first gap ratio. */
    ce_tw_gap3(s, /*gapIndex*/0, 1.25f, 2.5f);
    ce_tw_gap3(s, /*gapIndex*/1, 0.75f, 1.25f);
}

/* TT_RENIX_44_2_2 */
void ce_tws_initializeRenix44_2_2(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_SYM_CRANK, CE_SE_RISE_ONLY);
    commonRenix(s);
}

/* TT_RENIX_66_2_2_2 */
void ce_tws_initializeRenix66_2_2(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_THREE_TIMES, CE_SE_RISE_ONLY);
    commonRenix(s);
}

/* basically like the "normal" renix 22-2 pattern -> 66-2-2-2, except without the extra random tooth there in the middle.
 * this is copied from vq35 36-2-2-2 pattern. */
static void JeepRenix66_2_2(ce_tw *s, int halfCylinderCount, int totalWheel, int missing)
{
    float toothAngle = 360.0f / (float)totalWheel;

    int patternTeeth = totalWheel / halfCylinderCount;
    int toothCount = patternTeeth - missing;

    float currentAngle = (float)missing * toothAngle;
    int i;

    for (i = 0; i < toothCount; i++) {
        currentAngle += toothAngle;
        ce_tw_add_angle(s, currentAngle - (toothAngle / 2.0f), CE_TV_RISE, CE_TW_PRIMARY);
        if (i == toothCount - 1) { /* last event at 120 */
            ce_tw_add_angle(s, ce_tw_cycle_duration(s), CE_TV_FALL, CE_TW_PRIMARY);
        } else {
            ce_tw_add_angle(s, currentAngle, CE_TV_FALL, CE_TW_PRIMARY);
        }
    }
}

/* TT_JEEPRENIX_66_2_2_2 */
void ce_tws_initializeJeepRenix66_2_2(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_THREE_TIMES, CE_SE_RISE_ONLY);

    /* 6 cylinder = 66 tooth wheel, missing 2 teeth in 3 spots */
    JeepRenix66_2_2(s, 3, 66, 2);
    ce_tw_gap3(s, /*gapIndex*/0, 0.2f, 0.5f);
    ce_tw_gap3(s, /*gapIndex*/1, 2.0f, 4.0f);
    ce_tw_gap3(s, /*gapIndex*/2, 0.6f, 1.4f);
}
