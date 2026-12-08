/* ce_tws_nissan.c - Nissan trigger shapes: K11, SR20VE, VQ/MR/HR cams, VQ35, MR18, QR25,
 * VK56DE and HR cranks, VQ30 cam (universal C).
 * https://rusefi.com/forum/viewtopic.php?f=3&t=1194&start=150#p27784
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_nissan.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order (360 / 36 is an integer
 * division there too). makeNissanPattern and initialize_one_of_36_2_2 have external
 * linkage in rusEFI but no header declaration and no caller outside this file: they are
 * static here, and their size_t parameters are int. rusEFI's initializeRiseOnlyTrigger
 * is ce_tws_initializeRiseOnlyTrigger (ce_tws_universal.c), with the default operation
 * mode passed. */
#include "ce_tws.h"
#include "ce_tws_nissan.h"

void ce_tws_initializeNissanK11(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE);

    ce_tw_add720(s, 110.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 180.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 190.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 200.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 290.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 360.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 470.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 540.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 650.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 720.0f, CE_TV_FALL, CE_TW_PRIMARY);

    s->tdc_position = 10.0f;
    ce_tw_gap3(s, /*gapIndex*/0, 0.40f, 0.50f);
}

/* 8,2,2,2 Nissan pattern */
void ce_tws_initializeNissanSR20VE_4(ce_tw *s)
{
    float width;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_BOTH);

    s->tdc_position = 630.0f;

    ce_tw_gap2(s, 9.67f * 0.75f, 16.0f);

    width = 4.0f;

    ce_tw_add720(s, (float)(1 * 180) - 4.0f * width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, (float)(1 * 180), CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, (float)(2 * 180) - width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, (float)(2 * 180), CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, (float)(3 * 180) - width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, (float)(3 * 180), CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, (float)(4 * 180) - width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, (float)(4 * 180), CE_TV_FALL, CE_TW_PRIMARY);
}

void ce_tws_initializeNissanVQvvt(ce_tw *s)
{
    static const float angles[] = { 20.0f, 80.0f, 100.0f, 140.0f, 160.0f, 260.0f };
    float offsetAngles[sizeof angles / sizeof angles[0]];
    int offset = 360 - 260;
    int i;

    for (i = 0; i < (int)(sizeof angles / sizeof angles[0]); i++) {
        offsetAngles[i] = angles[i] + (float)offset;
    }

    ce_tws_initializeRiseOnlyTrigger(s, 10.0f, offsetAngles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CAM);

    ce_tw_gap2(s, 4.0f, 6.0f);
    ce_tw_second_gap2(s, 0.35f, 0.7f);
}

static void makeNissanPattern(ce_tw *s, int halfCylinderCount, int totalWheel, int missing)
{
    float toothAngle = 360.0f / (float)totalWheel;

    int patternTeeth = totalWheel / halfCylinderCount;
    int toothCount = patternTeeth - missing;

    float currentAngle = (float)missing * toothAngle;
    int i;

    for (i = 0; i < toothCount; i++) {
        currentAngle += toothAngle;
        ce_tw_add_angle(s, currentAngle - 5.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, currentAngle, CE_TV_FALL, CE_TW_PRIMARY);
    }
}

void ce_tws_initializeNissanVQ35crank(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_THREE_TIMES, CE_SE_RISE_ONLY);

    s->tdc_position = 675.0f;

    /* 6 cylinder = 36 tooth wheel, missing 2 teeth in 3 spots */
    makeNissanPattern(s, 3, 36, 2);
    ce_tw_gap3(s, /*gapIndex*/0, 0.2f, 0.5f);
    ce_tw_gap3(s, /*gapIndex*/1, 2.0f, 4.0f);
    ce_tw_gap3(s, /*gapIndex*/2, 0.6f, 1.4f);
}

void ce_tws_initializeNissanMR18crank(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_SYM_CRANK, CE_SE_RISE_ONLY);

    s->tdc_position = 80.0f;

    /* 4 cylinder = 36 tooth wheel, missing 2 teeth in 2 spots */
    makeNissanPattern(s, 2, 36, 2);
    ce_tw_gap(s, 0.33f);
}

void ce_tws_initializeNissanVK56DEcrank(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_SYM_CRANK, CE_SE_RISE_ONLY);

    /* Two groups of 17 teeth: one missing tooth every 180 crank degrees.
     * Physical TDC offset and cam phase must be established on the engine. */
    makeNissanPattern(s, 2, 36, 1);
    /* Sync on the second rise after the gap: 10/20, preceded by 20/10. */
    ce_tw_gap2(s, 0.4f, 0.6f);
    ce_tw_second_gap2(s, 1.6f, 2.4f);
}

void ce_tws_initializeNissanVK56DEcam(ce_tw *s)
{
    /* PHASE sensor, not the separate intake valve timing sensors.
     * Nominal geometry inferred from Matt Wallace's VK56DE scope screenshots:
     * https://rotkee.com/en/wavebase/good-timing-ckp-cmp-signal-nissan-titan-2003-2015?system=51
     * Groups 1, 3, 4, 2 start 180 crank degrees apart. Each group begins
     * with a 20-degree pulse; subsequent 10-degree pulses start at +35,
     * +61 and +87 degrees. Physical TDC reference is not established. */
    static const int counts[] = { 1, 3, 4, 2 };
    int group, tooth;
    float base, rise;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    for (group = 0; group < (int)(sizeof counts / sizeof counts[0]); group++) {
        base = (float)(135 + 180 * group);
        ce_tw_add720(s, base, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, base + 20.0f, CE_TV_FALL, CE_TW_PRIMARY);
        for (tooth = 1; tooth < counts[group]; tooth++) {
            rise = base + 35.0f + (float)(26 * (tooth - 1));
            ce_tw_add720(s, rise, CE_TV_RISE, CE_TW_PRIMARY);
            ce_tw_add720(s, rise + 10.0f, CE_TV_FALL, CE_TW_PRIMARY);
        }
    }

    /* First rise of the single-pulse group: 145/35, preceded by 35/93. */
    ce_tw_gap2(s, 3.5f, 4.8f);
    ce_tw_second_gap2(s, 0.32f, 0.42f);
}

void ce_tws_initializeNissanQR25crank(ce_tw *s)
{
    float currentAngle;
    int i;

    ce_tw_initialize(s, CE_OM_SYM_CRANK, CE_SE_RISE_ONLY);
    ce_tw_gap(s, 0.33f);
    ce_tw_second_gap(s, 3.0f);

    s->tdc_position = 585.0f;

    currentAngle = 20.0f;
    for (i = 0; i < 16; i++) {
        currentAngle += 10.0f;
        ce_tw_add_angle(s, currentAngle - 5.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, currentAngle, CE_TV_FALL, CE_TW_PRIMARY);
    }
}

static void addvq30tooth(ce_tw *s, float angle)
{
    ce_tw_add360(s, angle - 4.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, angle, CE_TV_FALL, CE_TW_PRIMARY);
}

/* yes, this is CAM shaft shape NOT crank shaft shape!
 * we will add crank shape once Pavel makes progress */
void ce_tws_initializeNissanVQ30cam(ce_tw *s)
{
    int x;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    s->tdc_position = 120.0f;

    x = 360 + 52;

    addvq30tooth(s, (float)(x - (360 - 9 * 0)));
    addvq30tooth(s, (float)(x - (360 - 9 * 1)));
    addvq30tooth(s, (float)(x - (360 - 9 * 2)));

    addvq30tooth(s, (float)(x - (252 + 9 * 5)));
    addvq30tooth(s, (float)(x - (252 + 9 * 4)));
    addvq30tooth(s, (float)(x - (252 + 9 * 3)));
    addvq30tooth(s, (float)(x - (252 + 9 * 2)));
    addvq30tooth(s, (float)(x - (252 + 9 * 1)));
    addvq30tooth(s, (float)(x - (252 + 9 * 0)));

    addvq30tooth(s, (float)(x - (236        )));

    addvq30tooth(s, (float)(x - (152 + 9 * 3)));
    addvq30tooth(s, (float)(x - (152 + 9 * 2)));
    addvq30tooth(s, (float)(x - (152 + 9 * 1)));
    addvq30tooth(s, (float)(x - (152 + 9 * 0)));

    addvq30tooth(s, (float)(x - (85 + 9 * 4)));
    addvq30tooth(s, (float)(x - (85 + 9 * 3)));
    addvq30tooth(s, (float)(x - (85 + 9 * 2)));
    addvq30tooth(s, (float)(x - (85 + 9 * 1)));
    addvq30tooth(s, (float)(x - (85 + 9 * 0)));

    addvq30tooth(s, (float)(x - (52 + 9 * 1)));
    addvq30tooth(s, (float)(x - (52 + 9 * 0)));

    ce_tw_gap4(s, /*gapIndex*/0, 5.78f);
    ce_tw_gap4(s, /*gapIndex*/1, 0.38f);
    ce_tw_gap4(s, /*gapIndex*/2, 2.67f);
}

void ce_tws_initializeNissanMRvvt(ce_tw *s)
{
    int x, toothSpacing;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    s->tdc_position = 0.0f;

    x = 73;

    /* All "groups" start every 90 degrees of cam rotation
     * The groups have 1, 3, 4, 2 teeth each (which is the firing order?) */

    /* Teeth within a group are spaced 17 cam degrees apart */
    toothSpacing = 17;

    /* "1" */
    addvq30tooth(s, (float)(x + 0));   /* <-- sync point here */

    /* "3" */
    addvq30tooth(s, (float)(x + 90 + 0 * toothSpacing));
    addvq30tooth(s, (float)(x + 90 + 1 * toothSpacing));
    addvq30tooth(s, (float)(x + 90 + 2 * toothSpacing));

    /* "4" */
    addvq30tooth(s, (float)(x + 180 + 0 * toothSpacing));
    addvq30tooth(s, (float)(x + 180 + 1 * toothSpacing));
    addvq30tooth(s, (float)(x + 180 + 2 * toothSpacing));
    addvq30tooth(s, (float)(x + 180 + 3 * toothSpacing));

    /* "2" */
    addvq30tooth(s, (float)(x + 270 + 0 * toothSpacing));
    addvq30tooth(s, (float)(x + 270 + 1 * toothSpacing));

    /* nominal gap 4.31 */
    ce_tw_gap2(s, 3.8f, 5.0f);

    /* nominal gap 0.44 */
    ce_tw_second_gap2(s, 0.3f, 0.55f);
}

static void initialize_one_of_36_2_2(ce_tw *s, int firstCount, int secondCount)
{
    float narrow, wide, base;
    int i;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    narrow = (float)(360 / 36);
    wide = narrow * 3.0f;

    base = 0.0f;

    for (i = 0; i < firstCount; i++) {
        ce_tw_tooth_fall_rise(s, base + narrow, narrow / 2.0f, CE_TW_PRIMARY);
        base += narrow;
    }

    ce_tw_tooth_fall_rise(s, base + wide, wide / 2.0f, CE_TW_PRIMARY);
    base += wide;

    for (i = 0; i < secondCount; i++) {
        ce_tw_tooth_fall_rise(s, base + narrow, narrow / 2.0f, CE_TW_PRIMARY);
        base += narrow;
    }

    ce_tw_tooth_fall_rise(s, 360.0f, narrow / 2.0f, CE_TW_PRIMARY);
}

void ce_tws_initializeNissanHRcrank(ce_tw *s)
{
    int count, i;

    initialize_one_of_36_2_2(s, 9, 21);

    count = 9;

    s->tdc_position = (float)(155 + 360);

    ce_tw_gap3(s, /*gapIndex*/0, 1.7f, 5.0f);
    for (i = 1; i < count; i++) {
        ce_tw_gap3(s, /*gapIndex*/i, 0.6f, 1.5f);
    }
    ce_tw_gap3(s, /*gapIndex*/count, 0.1f, 0.5f);
}

void ce_tws_initializeNissanHRvvtIn(ce_tw *s)
{
    static const float angles[] = { 120.0f, 120.0f + 22.0f, 240.0f, 360.0f };
    ce_tws_initializeRiseOnlyTrigger(s, 10.0f, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CAM);

    ce_tw_gap3(s, /*gapIndex*/0, 0.1f, 0.3f);
}
