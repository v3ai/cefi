/* ce_tws_misc.c - miscellaneous trigger shapes: Fiat IAW P8, Tri-Tach, Daihatsu 3 and 4
 * cylinder, Barra 3+1 cam, Benelli, 60 degree single tooth, Arctic Cat (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_misc.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order. rusEFI's
 * TWO_STROKE_CYCLE_DURATION (360) is written 360.0f. */
#include "ce_tws.h"
#include "ce_tws_misc.h"

/* TT_FIAT_IAW_P8 */
void ce_tws_configureFiatIAQ_P8(ce_tw *s)
{
    int width;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE);

    width = 60;
    s->tdc_position = (float)width;

    ce_tw_add720(s, (float)width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 180.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, (float)(180 + width), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 720.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_gap(s, 3.0f);
}

/* TT_TRI_TACH */
void ce_tws_configureTriTach(ce_tw *s)
{
    float toothWidth, engineCycle, offset, angleDown, angleUp;
    int totalTeethCount;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    s->sync_needed = P_FALSE;

    toothWidth = 0.5f;

    engineCycle = CE_TW_CYCLE;

    totalTeethCount = 135;
    offset = 0.0f;

    angleDown = engineCycle / (float)totalTeethCount * (0.0f + (1.0f - toothWidth));
    angleUp = engineCycle / (float)totalTeethCount * (float)(0 + 1);
    ce_tw_add_clamped(s, offset + angleDown, CE_TV_RISE, CE_TW_PRIMARY,
        CE_TWS_NO_LEFT_FILTER, CE_TWS_NO_RIGHT_FILTER);
    ce_tw_add_clamped(s, offset + angleDown + 0.1f, CE_TV_RISE, CE_TW_SECONDARY,
        CE_TWS_NO_LEFT_FILTER, CE_TWS_NO_RIGHT_FILTER);
    ce_tw_add_clamped(s, offset + angleUp, CE_TV_FALL, CE_TW_PRIMARY,
        CE_TWS_NO_LEFT_FILTER, CE_TWS_NO_RIGHT_FILTER);
    ce_tw_add_clamped(s, offset + angleUp + 0.1f, CE_TV_FALL, CE_TW_SECONDARY,
        CE_TWS_NO_LEFT_FILTER, CE_TWS_NO_RIGHT_FILTER);

    ce_tws_addSkippedToothTriggerEvents(CE_TW_SECONDARY, s, totalTeethCount, /* skipped */ 0,
        toothWidth, offset, engineCycle,
        1.0f * CE_TW_CYCLE / 135.0f,
        CE_TWS_NO_RIGHT_FILTER);
}

static void daihatsu(ce_tw *s, int count)
{
    int width, i;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    s->tdc_position = (float)(720 - 30);

    width = 10;

    ce_tw_add_angle(s, (float)(30 - width), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 30.0f, CE_TV_FALL, CE_TW_PRIMARY);

    for (i = 1; i <= count; i++) {
        ce_tw_add_angle(s, ce_tw_cycle_duration(s) / (float)count * (float)i - (float)width,
            CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, ce_tw_cycle_duration(s) / (float)count * (float)i,
            CE_TV_FALL, CE_TW_PRIMARY);
    }
}

void ce_tws_configureDaihatsu3cyl(ce_tw *s)
{
    daihatsu(s, 3);
    ce_tw_gap(s, 0.125f);
}

void ce_tws_configureDaihatsu4cyl(ce_tw *s)
{
    daihatsu(s, 4);
    ce_tw_gap(s, 0.17f);
}

void ce_tws_configureBarra3plus1cam(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    /* This wheel has four teeth
     * two short gaps, and two long gaps
     * short = 60 deg
     * long = 120 deg */

    {
        int offset = 60;
        int w = 5;

        ce_tw_tooth_rise_fall(s, (float)offset, (float)w, CE_TW_PRIMARY);

        /* short gap 60 deg */
        ce_tw_tooth_rise_fall(s, (float)(offset + 60), (float)w, CE_TW_PRIMARY);

        /* long gap 120 deg */
        ce_tw_tooth_rise_fall(s, (float)(offset + 180), (float)w, CE_TW_PRIMARY);
        /* long gap 120 deg */
        ce_tw_tooth_rise_fall(s, (float)(offset + 300), (float)w, CE_TW_PRIMARY);

        /* short gap, 60 deg back to zero/720 */
    }

    /* sync tooth is the zero tooth, the first short gap after two long gaps */
    ce_tw_gap3(s, 0, 1.6f, 2.4f);
    /* previous gap should be 1.0 */
    ce_tw_gap3(s, 1, 0.8f, 1.2f);
}

void ce_tws_configureBenelli(ce_tw *s)
{
    const float magic = 15.0f;
    float angle;
    int i;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    angle = 3.0f * magic;

    ce_tw_add360(s, angle / 2.0f /* 22.5 */, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, angle /*     45   */, CE_TV_FALL, CE_TW_PRIMARY);

    for (i = 0; i < 24 - 3; i++) {
        angle += magic / 2.0f;
        ce_tw_add360(s, angle, CE_TV_RISE, CE_TW_PRIMARY);

        angle += magic / 2.0f;
        ce_tw_add360(s, angle, CE_TV_FALL, CE_TW_PRIMARY);
    }
}

void ce_tws_configure60degSingleTooth(ce_tw *s)
{
    /* @todo
     * My approach was to utilize ::Both especially for single
     * tooth and manual kikstarter, to be ready on both sides of blind.
     * But unfortuneally, my experiments show me the Trigger can't
     * become syncronized by 'last' and folowed 'first' events only.
     * Also I observe phase-aligment mehanism is trying to consume a
     * longer side of trigger as latest before TDC.
     * I wish to setup SyncEdge::Both for my TT_60DEG_TOOTH after
     * this case of scenario become work well. For now, ::Rise work
     * well for my 60 degree trigger and both edges phase sync work
     * as mush as expected for my engine startup. */

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE);

    ce_tw_add360(s, 300.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 360.0f, CE_TV_FALL, CE_TW_PRIMARY);

    s->tdc_position = 60.0f;

    s->sync_needed = P_FALSE;
    s->only_primary_for_sync = P_TRUE;
}

void ce_tws_configureArcticCat(ce_tw *s)
{
    int totalTeethCount, c, gapIndex;
    float engineCycle, toothWidth;

    ce_tw_initialize(s, CE_OM_TWO_STROKE, CE_SE_RISE);

    totalTeethCount = 24;
    engineCycle = 360.0f;   /* TWO_STROKE_CYCLE_DURATION */
    toothWidth = 0.5f;

    ce_tws_addSkippedToothTriggerEvents(CE_TW_PRIMARY, s, totalTeethCount, 0, toothWidth,
        /*offset*/0.0f, engineCycle,
        /*from*/ (float)(30 + 1), /* to */ (float)(195 + 1));

    ce_tws_addSkippedToothTriggerEvents(CE_TW_PRIMARY, s, totalTeethCount, 0, toothWidth,
        /*offset*/0.0f, engineCycle,
        /*from*/ (float)(210 + 1), /* to */ CE_TWS_NO_RIGHT_FILTER);

    ce_tw_gap(s, 2.0f);
    c = 9;
    for (gapIndex = 1; gapIndex <= c; gapIndex++) {
        ce_tw_gap3(s, gapIndex, 0.75f, 1.25f);
    }
}
