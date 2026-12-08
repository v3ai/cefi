/* ce_tws_universal.c - generic trigger shapes: missing-tooth wheels, 1+1, 3+1 cam,
 * Kawasaki KX450F, Bosch quick start, symmetrical 3/6/12 tooth crank (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_universal.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order (360 / count is an integer
 * division there too), so the angles round identically. */
#include "ce_tws.h"

void ce_tws_addSkippedToothTriggerEvents(int wheel, ce_tw *s, int totalTeethCount,
    int skippedCount, float toothWidthPercentage, float offset, float engineCycle,
    float filterLeft, float filterRight)
{
    float oneTooth, angleDown, angleUp;
    int i;

    if (totalTeethCount <= 0 || skippedCount < 0 || !(toothWidthPercentage < 1.0f)) {
        s->def_error = P_TRUE;
        return;
    }
    oneTooth = engineCycle / (float)totalTeethCount;
    for (i = 0; i < totalTeethCount - skippedCount - 1; i++) {
        angleDown = oneTooth * ((float)i + (1.0f - toothWidthPercentage));
        angleUp = oneTooth * (float)(i + 1);
        ce_tw_add_clamped(s, offset + angleDown, CE_TV_RISE, wheel, filterLeft, filterRight);
        ce_tw_add_clamped(s, offset + angleUp, CE_TV_FALL, wheel, filterLeft, filterRight);
    }
    angleDown = oneTooth * ((float)(totalTeethCount - skippedCount - 1) + (1.0f - toothWidthPercentage));
    ce_tw_add_clamped(s, offset + angleDown, CE_TV_RISE, wheel, filterLeft, filterRight);
    /* the last event at exactly the cycle end, to avoid a rounding error */
    ce_tw_add_clamped(s, offset + engineCycle, CE_TV_FALL, wheel, filterLeft, filterRight);
}

void ce_tws_initializeSkippedToothTrigger(ce_tw *s, int totalTeethCount, int skippedCount,
    int operationMode, int syncEdge)
{
    if (totalTeethCount <= 0) {
        s->def_error = P_TRUE;
        return;
    }
    ce_tw_initialize(s, operationMode, syncEdge);
    s->known_mode = P_FALSE;
    ce_tw_gap(s, (float)(skippedCount + 1));
    if (totalTeethCount > 6 && skippedCount > 0)
        ce_tw_second_gap(s, 1.0f);   /* rejects cranking transition and high-rev noise */
    s->without_tdc = totalTeethCount > 1 && skippedCount == 0;
    s->sync_needed = totalTeethCount > 2 && skippedCount != 0;
    ce_tws_addSkippedToothTriggerEvents(CE_TW_PRIMARY, s, totalTeethCount, skippedCount, 0.5f,
        0.0f, ce_tw_engine_cycle(operationMode), CE_TWS_NO_LEFT_FILTER, CE_TWS_NO_RIGHT_FILTER);
}

void ce_tws_configureOnePlusOne(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE);
    ce_tw_add360(s, 90.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 180.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 270.0f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add360(s, 360.0f, CE_TV_FALL, CE_TW_SECONDARY);
    s->second_wheel_cam = P_TRUE;
    s->sync_needed = P_FALSE;
    s->only_primary_for_sync = P_TRUE;
}

void ce_tws_configure3_1_cam(ce_tw *s)
{
    const float crankW = (float)(360 / 3 / 2);
    const int crank = CE_TW_SECONDARY;
    float a;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    ce_tw_add720(s, 10.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 50.0f, CE_TV_FALL, CE_TW_PRIMARY);
    a = 2.0f * crankW;
    /* #1/3 */
    ce_tw_add720(s, a += crankW, CE_TV_RISE, crank);
    ce_tw_add720(s, a += crankW, CE_TV_FALL, crank);
    /* #2/3 */
    ce_tw_add720(s, a += crankW, CE_TV_RISE, crank);
    ce_tw_add720(s, a += crankW, CE_TV_FALL, crank);
    /* #3/3 is missing */
    a += crankW;
    a += crankW;
    /* second turn #1/3 */
    ce_tw_add720(s, a += crankW, CE_TV_RISE, crank);
    ce_tw_add720(s, a += crankW, CE_TV_FALL, crank);
    /* second turn #2/3 */
    ce_tw_add720(s, a += crankW, CE_TV_RISE, crank);
    ce_tw_add720(s, a += crankW, CE_TV_FALL, crank);
    s->sync_needed = P_FALSE;
}

/* https://rusefi.com/forum/viewtopic.php?f=5&t=1977 */
void ce_tws_configureKawaKX450F(ce_tw *s)
{
    float engineCycle = CE_TW_CYCLE;
    float toothWidth = 3.0f / 20.0f;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE);
    ce_tw_gap(s, 2.28f);
    ce_tws_addSkippedToothTriggerEvents(CE_TW_PRIMARY, s, 18, 0, toothWidth, 0.0f, engineCycle,
        CE_TWS_NO_LEFT_FILTER, (float)(720 - 39));
    ce_tw_tooth_rise_fall(s, 360.0f, 10.80f, CE_TW_PRIMARY);
}

/* TT_VVT_BOSCH_QUICK_START */
void ce_tws_configureQuickStartSenderWheel(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_FALL);
    /* sync not too close to the crank sync point */
    ce_tw_gap(s, 0.645f);
    ce_tw_second_gap(s, 1.556f);
    ce_tw_tooth_rise_fall(s, 90.0f, 70.0f, CE_TW_PRIMARY);
    ce_tw_tooth_rise_fall(s, 130.0f, 20.0f, CE_TW_PRIMARY);
    ce_tw_tooth_rise_fall(s, 220.0f, 20.0f, CE_TW_PRIMARY);
    ce_tw_tooth_rise_fall(s, 360.0f, 70.0f, CE_TW_PRIMARY);
}

static void commonSymmetrical(ce_tw *s, int count, float gapFrom, float gapTo)
{
    float width;
    int i;

    s->without_tdc = P_TRUE;
    for (i = 0; i < 2; i++)          /* sync after 2 good teeth */
        ce_tw_gap3(s, i, gapFrom, gapTo);
    width = (float)(360 / count);
    /* a single tooth with 50 % duty cycle */
    ce_tw_add_angle(s, width / 2.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add_angle(s, width, CE_TV_RISE, CE_TW_PRIMARY);
}

/* Honda 24+1 (on crank primary, single tooth cam), AEM 24+1 CAS wheel */
void ce_tws_configure12ToothCrank(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_TWELVE_TIMES, CE_SE_RISE_ONLY);
    commonSymmetrical(s, 12, 0.2f, 3.4f);
}

void ce_tws_configure3ToothCrank(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_THREE_TIMES, CE_SE_RISE_ONLY);
    commonSymmetrical(s, 3, 0.5f, 1.4f);
}

void ce_tws_configure6ToothCrank(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_SIX_TIMES, CE_SE_RISE_ONLY);
    commonSymmetrical(s, 6, 0.7f, 1.4f);
}

/* trigger_structure.cpp initializeRiseOnlyTrigger(s, float w, angles, count, mode) */
void ce_tws_initializeRiseOnlyTrigger(ce_tw *s, float w, const float angles[], int count,
    int mode)
{
    int i;

    ce_tw_initialize(s, mode, CE_SE_RISE_ONLY);
    for (i = 0; i < count; i++)
        ce_tw_tooth_rise_fall(s, angles[i], w, CE_TW_PRIMARY);
}

/* the overload with one width per tooth */
void ce_tws_initializeRiseOnlyTriggerW(ce_tw *s, const float w[], const float angles[],
    int count, int mode)
{
    int i;

    ce_tw_initialize(s, mode, CE_SE_RISE_ONLY);
    for (i = 0; i < count; i++)
        ce_tw_tooth_rise_fall(s, angles[i], w[i], CE_TW_PRIMARY);
}
