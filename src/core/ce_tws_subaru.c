/* ce_tws_subaru.c - Subaru shapes: 36-2-2-2 (also Nissan and Mazda), EZ30, 7+6 crank and
 * cam, 7 cam teeth only, 7+6 crank only, SVX (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_subaru.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_; addToothFallRise's wheel (primary) is passed explicitly. Float expressions
 * keep rusEFI's types and order: 360 / 36 is an integer division, and every int
 * converts to float at the point C++ converts it.
 * Deviations: the static initializeSubaru7_6(s, withCrankWheel) overload keeps its
 * name, which no longer collides with the public ce_tws_initializeSubaru7_6.
 * initializeSubaru_SVX's cam_offset is a double expression in C++ ((10.0 + 30.0 + 30.0 +
 * 30.0) - 90.0, narrowed to float); here it is float, exactly 10 either way. Its
 * SVX_CRANK_2 branch, disabled in rusEFI, is left out. */
#include "ce_tws.h"
#include "ce_tws_subaru.h"

/* trigger_structure.h */
#define TRIGGER_GAP_DEVIATION 0.25f
#define TRIGGER_GAP_DEVIATION_LOW (1.0f - TRIGGER_GAP_DEVIATION)
#define TRIGGER_GAP_DEVIATION_HIGH (1.0f + TRIGGER_GAP_DEVIATION)

void ce_tws_initialize_one_of_36_2_2_2(ce_tw *s, int firstCount, int secondCount)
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

    /* depending on firstCount + secondCount we might have a gap here */

    ce_tw_tooth_fall_rise(s, 360.0f - wide, narrow / 2.0f, CE_TW_PRIMARY);
    ce_tw_tooth_fall_rise(s, 360.0f, narrow / 2.0f, CE_TW_PRIMARY);
}

/*
 * This trigger is also used by Nissan and Mazda
 * https://rusefi.com/forum/viewtopic.php?f=2&t=1932
 */
void ce_tws_initialize36_2_2_2(ce_tw *s)
{
    ce_tws_initialize_one_of_36_2_2_2(s, 12, 15);

    /* usually used on crank but placed on 'cam' on '2-stroke' rotary
     * this 'knownOperationMode' does not matter for trigger decoding only matters for .ini
     * code generation and trigger images (EFI_UNIT_TEST) */
    s->known_mode = P_FALSE;

    /* 36/2/2/2 data from https://rusefi.com/online/view.php?log=1287
     * todo: probably should be unified with EZ30 below? */
    ce_tw_gap3(s, /*gapIndex*/0, 0.25f, 0.5f);
    ce_tw_gap3(s, /*gapIndex*/1, 0.7f, 1.7f);
    ce_tw_gap3(s, /*gapIndex*/2, 2.25f, 4.2f);
}

void ce_tws_initializeSubaruEZ30(ce_tw *s)
{
    ce_tws_initialize_one_of_36_2_2_2(s, 18, 9);

    s->tdc_position = 240.0f;

    ce_tw_gap3(s, /*gapIndex*/0, 0.25f, 0.5f);
    ce_tw_gap3(s, /*gapIndex*/1, 0.7f, 1.5f);
    ce_tw_gap3(s, /*gapIndex*/2, 2.0f, 4.0f);
}

static void initializeSubaru7_6(ce_tw *s, p_bool withCrankWheel)
{
    float width;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    /* To make trigger decoder happy last event should be exactly at 720
     * This code generates two trigger patterns: crank+cam (7+6) and
     * cam only (7-6).
     * So last event should be CAM event
     * Crank: --------||-|---||-|-----||-|---||-|
     * Cam:   -|-|-|------|------!-|------|------
     * '!' pulse is selected as event at 720
     * So next event is the first one on following description
     * '!' pulse happens 20 degrees ATDC #2 (third in order)
     * or 180 + 180 + 20. So we have */
    s->tdc_position = (float)(160 + 360);

    width = 5.0f;

    /* 97 degrees BTDC, but we have 20 degrees shift:
     * 180 - 97 - 20 = 63 */
#define SUBARU76_CRANK_PULSE0(cycle) \
    ce_tw_add720(s, (float)((180 * (cycle)) + 63) - width, CE_TV_RISE, CE_TW_SECONDARY); \
    ce_tw_add720(s, (float)((180 * (cycle)) + 63), CE_TV_FALL, CE_TW_SECONDARY)
    /* 65 degrees BTDC, but we have 20 degrees shift:
     * 180 - 65 - 20 = 95 */
#define SUBARU76_CRANK_PULSE1(cycle) \
    ce_tw_add720(s, (float)((180 * (cycle)) + 95) - width, CE_TV_RISE, CE_TW_SECONDARY); \
    ce_tw_add720(s, (float)((180 * (cycle)) + 95), CE_TV_FALL, CE_TW_SECONDARY)
    /* 10 degrees BTDC, but we have 20 degrees shift:
     * 180 - 10 - 20 = 150 */
#define SUBARU76_CRANK_PULSE2(cycle) \
    ce_tw_add720(s, (float)((180 * (cycle)) + 150) - width, CE_TV_RISE, CE_TW_SECONDARY); \
    ce_tw_add720(s, (float)((180 * (cycle)) + 150), CE_TV_FALL, CE_TW_SECONDARY)

#define SUBARU76_CAM_PULSE(cycle, offset) \
    ce_tw_add720(s, (float)((180 * (cycle)) + (offset)) - width, CE_TV_RISE, CE_TW_PRIMARY); \
    ce_tw_add720(s, (float)((180 * (cycle)) + (offset)), CE_TV_FALL, CE_TW_PRIMARY)

    /* (TDC#2 + 20) + 15 */
    SUBARU76_CAM_PULSE(0, +15);

    if (withCrankWheel) {
        SUBARU76_CRANK_PULSE0(0);
        SUBARU76_CRANK_PULSE1(0);
        SUBARU76_CRANK_PULSE2(0);
    }

    /* (TDC#4 + 20) */
    SUBARU76_CAM_PULSE(1, 0);

    if (withCrankWheel) {
        SUBARU76_CRANK_PULSE0(1);
        SUBARU76_CRANK_PULSE1(1);
        SUBARU76_CRANK_PULSE2(1);
    }

    /* (TDC#1 + 20) - 15 */
    SUBARU76_CAM_PULSE(2, -15);

    /* (TDC#1 + 20) */
    SUBARU76_CAM_PULSE(2, 0);

    /* (TDC#1 + 20) + 15 */
    SUBARU76_CAM_PULSE(2, +15);

    if (withCrankWheel) {
        SUBARU76_CRANK_PULSE0(2);
        SUBARU76_CRANK_PULSE1(2);
        SUBARU76_CRANK_PULSE2(2);
    }

    /* (TDC#3 + 20) */
    SUBARU76_CAM_PULSE(3, 0);

    if (withCrankWheel) {
        SUBARU76_CRANK_PULSE0(3);
        SUBARU76_CRANK_PULSE1(3);
        SUBARU76_CRANK_PULSE2(3);
    }

    /* (TDC#2 + 20) */
    SUBARU76_CAM_PULSE(4, 0);

#undef SUBARU76_CRANK_PULSE0
#undef SUBARU76_CRANK_PULSE1
#undef SUBARU76_CRANK_PULSE2
#undef SUBARU76_CAM_PULSE

    /* why is this trigger gap wider than average? */
    ce_tw_gap3(s, /*index*/0, 6.53f * TRIGGER_GAP_DEVIATION_LOW, 15.0f);
    ce_tw_gap3(s, /*index*/1, 0.3f, 1.0f * TRIGGER_GAP_DEVIATION_HIGH);
    ce_tw_gap3(s, /*index*/2, 0.08f, 0.3f);

    s->only_primary_for_sync = withCrankWheel;
}

void ce_tws_initializeSubaru7_6(ce_tw *s)
{
    initializeSubaru7_6(s, P_TRUE);
}

void ce_tws_initializeSubaru7_6_camOnly(ce_tw *s)
{
    const float width = 1.0f;
    const float offset = (float)(720 - (3 * 180 + 20));

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    s->tdc_position = 180.0f + offset;

#define SUBARU76_CAMONLY_PULSE(cyl, subtooth) \
    ce_tw_add_angle(s, offset + (float)(180 * (cyl)) + 20.0f + (float)(15 * (subtooth)) - width, \
        CE_TV_RISE, CE_TW_PRIMARY); \
    ce_tw_add_angle(s, offset + (float)(180 * (cyl)) + 20.0f + (float)(15 * (subtooth)), \
        CE_TV_FALL, CE_TW_PRIMARY)

    /* CYL1
     * 5, 20, 35 */
    SUBARU76_CAMONLY_PULSE(0, -1);
    SUBARU76_CAMONLY_PULSE(0,  0);
    SUBARU76_CAMONLY_PULSE(0, +1);

    /* CYL3
     * 200 */
    SUBARU76_CAMONLY_PULSE(1,  0);

    /* CYL2
     * 380, 395 */
    SUBARU76_CAMONLY_PULSE(2,  0);
    SUBARU76_CAMONLY_PULSE(2, +1);

    /* CYL4
     * 560 */
    SUBARU76_CAMONLY_PULSE(3,  0);

#undef SUBARU76_CAMONLY_PULSE

    /* Tooths positions, deltas and gap ratios
     *  (5,  20,  35, 200, 380, 395, 560) 725...
     *      (15,  15, 165, 180,  15, 165, 165)  15...
     * K:  0.09,   1,  11,1.09,0.08,  11,   1)0.09
     *
     * Gaps: 1, 0.09, 1, 11 at 560 */

    ce_tw_gap3(s, /*index*/0, 6.53f * TRIGGER_GAP_DEVIATION_LOW, 15.0f);
    ce_tw_gap3(s, /*index*/1, 0.3f, 1.0f * TRIGGER_GAP_DEVIATION_HIGH);
    ce_tw_gap3(s, /*index*/2, 0.08f, 0.3f);
}

void ce_tws_initializeSubaruOnly7(ce_tw *s)
{
    ce_tws_initializeSubaru7_6_camOnly(s);
}

void ce_tws_initializeSubaru7_6_crankOnly(ce_tw *s)
{
    const float width = 1.0f;
    const float offset = 10.0f;

    /*
     * Note how we use 0..180 range while defining FOUR_STROKE_SYMMETRICAL_CRANK_SENSOR trigger
     * Note that only half of the physical wheel is defined here!
     */
    ce_tw_initialize(s, CE_OM_SYM_CRANK, CE_SE_RISE_ONLY);

    s->tdc_position = 65.0f;

    /* BTDC: 97, 65, 10
     * Distances: 93, 32, 55 */
    ce_tw_add_angle(s, 180.0f + offset - 97.0f - width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 180.0f + offset - 97.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add_angle(s, 180.0f + offset - 65.0f - width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 180.0f + offset - 65.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add_angle(s, 180.0f + offset - 10.0f - width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 180.0f + offset - 10.0f, CE_TV_FALL, CE_TW_PRIMARY);

    /* Nominal gaps:
     * 55 / 32 = 1.7187
     * 93 / 55 = 1.6909
     * 32 / 93 = 0.344 */
    ce_tw_gap2(s, 0.172f, 0.688f);
}

/*
 * Falling edges showed only:
 *              6       3       2       5       4       1
 * Cr #1 |-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|-|
 * Cr #2 ---|-|-|---|-|-----|-------|-|-|---|-|-----|-------
 * Cam   -|-------------------------------------------------
 *
 * Cr #1 last falling edge BTDC: 10
 * Cr #2 single tooth's falling edge BTDC #1, #2: (55 + 1)
 * There is no details about gap betweent Cr #2 tooths in 2 and 3 groups.
 * Looking at timing diagram it is same as for Cr #1 = 30 degrees.
 * So:
 * Cr #2 two tooth group BTDC #3, #4: (55 + 1), (55 + 1 - 30)
 * Cr #2 three tooth group BTDC #5, #6: (55 + 1), (55 + 1 - 30), (55 + 1 - 60) - last event actually after DTC
 * Again there is no details about Cam tooth position, looking at
 * diagrams it is about 30 degrees after #1 TDC
 * Cam single tooth falling edge BTDC #6: (120 - 30) = 90
 */
void ce_tws_initializeSubaru_SVX(ce_tw *s)
{
    int n;
    /* we should use only falling edges */
    float width = 5.0f;

    float offset = 10.0f; /* to make last event @ 720 */

    /* cam falling edge offset from preceding Cr #1 falling edge
     * (C++: a double expression, exactly 10, narrowed to float) */
    float cam_offset = (10.0f + 30.0f + 30.0f + 30.0f) - 90.0f;

    /* T_CHANNEL_3 currently not supported, to keep trigger decode happy
     * set cam second as primary, so logic will be able to sync
     * Crank angle sensor #1 = TriggerWheel:: T_SECONDARY
     * Crank andle sensor #2 = T_CHANNEL_3 - not supported yet
     * Cam angle sensor = T_PRIMARY */
#define SVX_CRANK_1 CE_TW_SECONDARY
#define SVX_CAM     CE_TW_PRIMARY

#define CRANK_1_FALL(n) (20.0f + offset + 30.0f * (float)(n))
#define CRANK_1_RISE(n) (CRANK_1_FALL(n) - width)

#define SUBARU_SVX_CRANK1_PULSE(n) \
    ce_tw_add_angle(s, CRANK_1_RISE(n), CE_TV_RISE, SVX_CRANK_1); \
    ce_tw_add_angle(s, CRANK_1_FALL(n), CE_TV_FALL, SVX_CRANK_1)

#define SUBARU_SVX_CAM_PULSE(n) \
    ce_tw_add720(s, CRANK_1_RISE(n) + cam_offset, CE_TV_RISE, SVX_CAM); \
    ce_tw_add720(s, CRANK_1_FALL(n) + cam_offset, CE_TV_FALL, SVX_CAM)

    /* Cr #2 (SVX_CRANK_2) is not supported: its pulses add nothing */
#define SUBARU_SVX_CRANK2_PULSE(n) (void)(n)

    /* we should use only falling edges
     * TODO: this trigger needs to be converted to SyncEdge::RiseOnly, so invert all rise/fall events!
     * see https://github.com/rusefi/rusefi/issues/4624 */
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_FALL);
    s->sync_needed = P_FALSE;
    s->only_primary_for_sync = P_TRUE;

    /* counting Crank #1 tooths, should reach 23 at the end */
    n = 0;
    /******  0  *****/
    SUBARU_SVX_CRANK1_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - one 1/1 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    /* +10 - TDC #1 */
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
            /* cam - one */
            SUBARU_SVX_CAM_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - three - 1/3 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - three - 2/3 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    /* +10 - TDC #6 */
        /* crank #2 - three - 3/3 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - two - 1/2 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - two - 2/2 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    /* +10 - TDC #3 */

    /****** 360 *****/
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - one - 1/1 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    /* +10 - TDC #2 */
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - three - 1/3 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - three - 2/3 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    /* +10 - TDC #5 */
        /* crank #2 - three - 3/3 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - two - 1/2 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
        /* crank #2 - two - 2/2 */
        SUBARU_SVX_CRANK2_PULSE(n);
    n++;
    SUBARU_SVX_CRANK1_PULSE(n);
    /* +10 - TDC #4 */
    /****** 720 *****/

    /* from sichronization point, which is Cam falling */
    s->tdc_position = (float)(720 - 30);

#undef SVX_CRANK_1
#undef SVX_CAM
#undef CRANK_1_FALL
#undef CRANK_1_RISE
#undef SUBARU_SVX_CRANK1_PULSE
#undef SUBARU_SVX_CRANK2_PULSE
#undef SUBARU_SVX_CAM_PULSE
}
