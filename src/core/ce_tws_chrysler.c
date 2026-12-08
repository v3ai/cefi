/* ce_tws_chrysler.c - Chrysler, Dodge and Jeep shapes: Neon 1995 crank, Neon 2003 cam and
 * crank, Dodge Ram, Stratus, Jeep 18-2-2-2 and XJ 4 cylinder, NGC 36-2-2, Jeep EVD
 * 36-2-2, Phaser V6 and V8 cams (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_chrysler.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_; default arguments (wheel primary) are passed explicitly. Float expressions
 * keep rusEFI's types and order: every int converts to float at the point C++ converts
 * it (534 - 720 + off is an int subtraction, then a float addition).
 * Deviation: configureDodgeStratusTriggerWaveform's CHRYSLER_NGC6_GAP - 0.25 is a double
 * expression in C++ (1.5 - 0.25, narrowed to float); here it is float. Both are exactly
 * 1.25, so the result is the same. */
#include "ce_tws.h"
#include "ce_tws_chrysler.h"

void ce_tws_initDodgeRam(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE);

    s->sync_needed = P_FALSE;

    ce_tws_addSkippedToothTriggerEvents(CE_TW_SECONDARY, s, 8, 0, 0.06f, -25.0f, 360.0f, 0.0f,
        720.0f);

    ce_tw_add720(s, 360.0f, CE_TV_RISE, CE_TW_PRIMARY);

    ce_tws_addSkippedToothTriggerEvents(CE_TW_SECONDARY, s, 8, 0, 0.06f, (float)(360 - 25),
        360.0f, 0.0f, 720.0f);

    ce_tw_add720(s, 720.0f, CE_TV_FALL, CE_TW_PRIMARY);
}

void ce_tws_configureNeon2003TriggerWaveformCrank(ce_tw *s)
{
    int i;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    /* real Neon SRT4 crank wheel: 30 teeth + 2 gaps per 360 degrees
     * 16 teeth, then larger gap, 14 teeth, then smaller gap
     * each tooth is 10 degrees (5 high, 5 low)
     * total: 16*10 + 30 + 14*10 + 30 = 360
     * sync on the gap using gap ratio checks for all teeth in the window
     * index 0: the gap itself, ratio ~3.0 */
    ce_tw_gap3(s, /*gapIndex*/0, /*from*/2.0f, 4.0f);
    /* indices 1-13: normal teeth before the gap, ratio ~1.0 */
    for (i = 1; i <= 13; i++) {
        ce_tw_gap3(s, /*gapIndex*/i, /*from*/0.75f, 1.25f);
    }
    /* TODO: how come we are not able to define shape with non-1 gap at the end? Do not care
     * to keep same sync point
     * index 14: from correct gap this is a normal tooth (~1.0), disambiguate from wrong gap
     * (~0.29) */
    ce_tw_gap3(s, /*gapIndex*/14, /*from*/0.5f, 1.5f);

    /* 16 teeth: 5 to 160 degrees */
    ce_tw_add360(s, 5.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 10.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 15.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 20.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 25.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 30.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 35.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 40.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 45.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 50.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 55.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 60.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 65.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 70.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 75.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 80.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 85.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 90.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 95.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 100.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 105.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 110.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 115.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 120.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 125.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 130.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 135.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 140.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 145.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 150.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 155.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 160.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 165.0f, CE_TV_FALL, CE_TW_PRIMARY);
    /* gap 30 degrees (missing 3 teeth) */
    /* 14 teeth: 195 to 325 degrees */
    ce_tw_add360(s, 195.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 200.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 205.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 210.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 215.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 220.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 225.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 230.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 235.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 240.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 245.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 250.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 255.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 260.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 265.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 270.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 275.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 280.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 285.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 290.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 295.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 300.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 305.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 310.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 315.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 320.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 325.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 330.0f, CE_TV_FALL, CE_TW_PRIMARY);
    /* gap 30 degrees (missing 3 teeth) back to start */
    ce_tw_add360(s, 360.0f, CE_TV_RISE, CE_TW_PRIMARY);
}

void ce_tws_configureNeon2003TriggerWaveformCam(ce_tw *s)
{
    /* todo: move sync point so that two channel does not have false trigger issues */
    p_bool useOnlyPrimary = P_TRUE;
    float EPS_ANGLE;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE);

    s->tdc_position = 496.0f;

    /*
     * ratio sequence is:
     * gap=2.17/1.46
     * gap=0.33/2.17
     * gap=1.06/0.33
     * gap=2.73/1.06
     * gap=0.47/2.73
     * gap=0.71/0.47
     * gap=1.43/0.71
     */

    /* these values only work well for 'useFronOnly' mode!!! */
    ce_tw_gap2(s, 0.75f, 1.5f);
    ce_tw_gap3(s, 1, 0.65f, 1.25f);

    EPS_ANGLE = 0.3f;

    if (useOnlyPrimary) {
        ce_tw_add720(s, 144.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, 180.0f, CE_TV_FALL, CE_TW_PRIMARY);

        ce_tw_add720(s, 216.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, 252.0f, CE_TV_FALL, CE_TW_PRIMARY);

        ce_tw_add720(s, 288.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, 324.0f, CE_TV_FALL, CE_TW_PRIMARY);

        ce_tw_add720(s, 360.0f, CE_TV_RISE, CE_TW_PRIMARY); /* width = 144 */
        ce_tw_add720(s, 504.0f, CE_TV_FALL, CE_TW_PRIMARY); /* width = 36 */
        ce_tw_add720(s, 540.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, 576.0f, CE_TV_FALL, CE_TW_PRIMARY);
        ce_tw_add720(s, 612.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, 648.0f, CE_TV_FALL, CE_TW_PRIMARY);
        ce_tw_add720(s, 684.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, 720.0f, CE_TV_FALL, CE_TW_PRIMARY);

    } else {
        /*
         * 7 primary (four narrow + one wide + two narrow)
         * 64 secondary (one wide + 15 narrow + 16 narrow + one wide + 15 narrow + 16 narrow)
         */

        s->only_primary_for_sync = P_TRUE;

        ce_tw_add720(s, 25.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 30.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 35.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 40.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 45.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 50.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 55.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 60.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 65.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 70.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 75.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 80.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 85.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 90.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 95.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 100.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 105.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 110.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 115.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 120.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 125.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 130.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 135.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 140.0f, CE_TV_RISE, CE_TW_SECONDARY);

        ce_tw_add720(s, 144.0f, CE_TV_RISE, CE_TW_PRIMARY);

        ce_tw_add720(s, 145.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 150.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 155.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 160.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 165.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 170.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 175.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 180.0f - EPS_ANGLE, CE_TV_RISE, CE_TW_SECONDARY);

        ce_tw_add720(s, 180.0f, CE_TV_FALL, CE_TW_PRIMARY);

        ce_tw_add720(s, 185.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 210.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 215.0f, CE_TV_FALL, CE_TW_SECONDARY);

        ce_tw_add720(s, 216.0f, CE_TV_RISE, CE_TW_PRIMARY);

        ce_tw_add720(s, 220.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 225.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 230.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 235.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 240.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 245.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 250.0f, CE_TV_RISE, CE_TW_SECONDARY);

        ce_tw_add720(s, 252.0f, CE_TV_FALL, CE_TW_PRIMARY);

        ce_tw_add720(s, 255.0f, CE_TV_FALL, CE_TW_SECONDARY);

        ce_tw_add720(s, 260.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 265.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 270.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 275.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 280.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 285.0f, CE_TV_FALL, CE_TW_SECONDARY);

        ce_tw_add720(s, 288.0f, CE_TV_RISE, CE_TW_PRIMARY);

        ce_tw_add720(s, 290.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 295.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 300.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 305.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 310.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 315.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 320.0f, CE_TV_RISE, CE_TW_SECONDARY);

        ce_tw_add720(s, 324.0f, CE_TV_FALL, CE_TW_PRIMARY);

        ce_tw_add720(s, 325.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 330.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 335.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 340.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 345.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 350.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 355.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 360.0f - EPS_ANGLE, CE_TV_RISE, CE_TW_SECONDARY);

        ce_tw_add720(s, 360.0f, CE_TV_RISE, CE_TW_PRIMARY);

        ce_tw_add720(s, 385.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 390.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 395.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 400.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 405.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 410.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 415.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 420.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 425.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 430.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 435.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 440.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 445.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 450.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 455.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 460.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 465.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 470.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 475.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 480.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 485.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 490.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 495.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 500.0f, CE_TV_RISE, CE_TW_SECONDARY);

        ce_tw_add720(s, 504.0f, CE_TV_FALL, CE_TW_PRIMARY);

        ce_tw_add720(s, 505.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 510.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 515.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 520.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 525.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 530.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 535.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 540.0f - EPS_ANGLE, CE_TV_RISE, CE_TW_SECONDARY);

        ce_tw_add720(s, 540.0f, CE_TV_RISE, CE_TW_PRIMARY);

        ce_tw_add720(s, 545.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 570.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 575.0f, CE_TV_FALL, CE_TW_SECONDARY);

        ce_tw_add720(s, 576.0f, CE_TV_FALL, CE_TW_PRIMARY);
        ce_tw_add720(s, 580.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 585.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 590.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 595.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 600.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 605.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 610.0f, CE_TV_RISE, CE_TW_SECONDARY);

        ce_tw_add720(s, 612.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, 615.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 620.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 625.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 630.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 635.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 640.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 645.0f, CE_TV_FALL, CE_TW_SECONDARY);

        ce_tw_add720(s, 648.0f, CE_TV_FALL, CE_TW_PRIMARY);
        ce_tw_add720(s, 650.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 655.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 660.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 665.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 670.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 675.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 680.0f, CE_TV_RISE, CE_TW_SECONDARY);

        ce_tw_add720(s, 684.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, 685.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 690.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 695.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 700.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 705.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 710.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 715.0f, CE_TV_FALL, CE_TW_SECONDARY);
        ce_tw_add720(s, 720.0f - EPS_ANGLE, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, 720.0f, CE_TV_FALL, CE_TW_PRIMARY);
    }
}

void ce_tws_configureDodgeStratusTriggerWaveform(ce_tw *s)
{
    float w, g, base, angle;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    s->tdc_position = 150.0f;

    w = 7.0f;
    g = 20.0f;
    /* C++: CHRYSLER_NGC6_GAP - 0.25 is computed in double; exactly 1.25 either way */
    ce_tw_gap2(s, CE_TWS_CHRYSLER_NGC6_GAP - 0.25f,
        CE_TWS_CHRYSLER_NGC6_GAP + 0.4f);

    base = 0.0f;
    /* 2 teeth */
    angle = base + 120.0f - w;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);
    angle += g;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);

    base += 120.0f;
    /* 3 teeth */
    angle = base + 120.0f - w;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);
    angle += g;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);
    angle += g;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);

    base += 120.0f;
    /* 2 teeth */
    angle = base + 120.0f - w;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);
    angle += g;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);

    base += 120.0f;
    /* just one */
    angle = base + 120.0f - w;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);

    base += 120.0f;
    /* 3 teeth */
    angle = base + 120.0f - w;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);
    angle += g;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);
    angle += g;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);

    base += 120.0f;
    /* just one again */
    angle = base + 120.0f - w;
    ce_tw_add720(s, angle, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, angle + w, CE_TV_FALL, CE_TW_PRIMARY);
}

void ce_tws_configureNeon1995TriggerWaveformOnlyCrank(ce_tw *s)
{
    int base;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE);

    /* Nominal gap 3.25 */
    ce_tw_gap3(s, 0, 1.6f, 4.5f);

    /* Nominal gap 1.0 */
    ce_tw_gap3(s, 1, 0.5f, 1.5f);
    ce_tw_gap3(s, 2, 0.5f, 1.5f);

    /* Nominal gap 0.168 */
    ce_tw_gap3(s, 3, 0.1f, 0.3f);

    s->tdc_position = 279.0f;

    /* voodoo magic - we always need 720 at the end */
    base = 59;

    ce_tw_add360(s, (float)(base + 0), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 60), CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 75), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 82), CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 96), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 102), CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 116), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 122), CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add360(s, (float)(base + 235), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 242), CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 255), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 261), CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 275), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 281), CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 295), CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)(base + 301), CE_TV_FALL, CE_TW_PRIMARY);
}

void ce_tws_initJeep18_2_2_2(ce_tw *s)
{
    float off;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    s->sync_needed = P_FALSE;
    s->tdc_position = 581.0f;

    off = 212.0f;

    ce_tw_add720(s, (float)(534 - 720) + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(536 - 720) + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(554 - 720) + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(556 - 720) + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(574 - 720) + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(576 - 720) + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(594 - 720) + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(596 - 720) + off, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, (float)(654 - 720) + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(656 - 720) + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(674 - 720) + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(676 - 720) + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(694 - 720) + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(696 - 720) + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(714 - 720) + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(716 - 720) + off, CE_TV_FALL, CE_TW_SECONDARY);


    ce_tw_add720(s, 54.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 56.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 74.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 76.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 94.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 96.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 114.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 116.0f + off, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 148.0f + off, CE_TV_RISE, CE_TW_PRIMARY); /* 360 */

    ce_tw_add720(s, 174.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 176.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 194.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 196.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 214.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 216.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 234.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 236.0f + off, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 294.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 296.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 314.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 316.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 334.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 336.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 354.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 356.0f + off, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 414.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 416.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 434.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 436.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 454.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 456.0f + off, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 474.0f + off, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 476.0f + off, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 508.0f + off, CE_TV_FALL, CE_TW_PRIMARY); /* 720 */
}

static void add4cylblock(int off, ce_tw *s)
{
    ce_tw_add720(s, (float)(114 + off), CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(114 + off + 2), CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, (float)(134 + off), CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(134 + off + 2), CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, (float)(154 + off), CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(154 + off + 2), CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, (float)(174 + off), CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, (float)(174 + off + 2), CE_TV_FALL, CE_TW_SECONDARY);
}

/* TT_JEEP_4_CYL */
void ce_tws_initJeep_XJ_4cyl_2500(ce_tw *s)
{
    int offset;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    s->sync_needed = P_FALSE;
    s->tdc_position = (float)(720 - 236);

    offset = 124;

    add4cylblock(offset - 180, s);
    add4cylblock(offset, s);

    ce_tw_add720(s, (float)(236 + offset), CE_TV_RISE, CE_TW_PRIMARY); /* 360 */

    add4cylblock(offset + 180, s);
    add4cylblock(offset + 360, s);

    ce_tw_add720(s, (float)(596 + offset), CE_TV_FALL, CE_TW_PRIMARY); /* 720 */
}

void ce_tws_configureChryslerNGC_36_2_2(ce_tw *s)
{
    float wide, narrow, base;
    int i;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    wide = (float)(30 * 2);
    narrow = (float)(10 * 2);

    ce_tw_gap(s, 3.5f);
    for (i = 1; i < 15; i++) {
        ce_tw_gap4(s, /*gapIndex*/i, 1.0f);
    }
    ce_tw_gap4(s, /*gapIndex*/15, 0.4f);

    base = 0.0f;

    for (i = 0; i < 14; i++) {
        ce_tw_add_angle(s, base + narrow / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, base + narrow, CE_TV_FALL, CE_TW_PRIMARY);
        base += narrow;
    }

    ce_tw_add_angle(s, base + narrow / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
    base += narrow / 2.0f;
    ce_tw_add_angle(s, base + wide, CE_TV_FALL, CE_TW_PRIMARY);
    base += wide;

    for (i = 0; i < 16; i++) {
        ce_tw_add_angle(s, base + narrow / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, base + narrow, CE_TV_FALL, CE_TW_PRIMARY);
        base += narrow;
    }

    /* one small tooth at the end of the engine cycle */
    ce_tw_add_angle(s, ce_tw_cycle_duration(s) - narrow / 2.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, ce_tw_cycle_duration(s), CE_TV_FALL, CE_TW_PRIMARY);
}

void ce_tws_configureJeepEVD_36_2_2(ce_tw *s)
{
    float wide, narrow, base;
    int i;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    wide = (float)(15 * 2);
    narrow = (float)(5 * 2);

    /* Last falling edge before big gap */
    s->tdc_position = 13.5f * narrow;

    ce_tw_gap3(s, /*gapIndex*/0, 0.2f, 0.6f);
    ce_tw_gap3(s, /*gapIndex*/1, 2.2f, 3.8f);

    for (i = 2; i < 17; i++) {
        ce_tw_gap3(s, /*gapIndex*/i, 0.7f, 1.6f);
    }

    /* Starting with big gap */
    base = wide - narrow / 2.0f;

    for (i = 0; i < 16; i++) {
        ce_tw_add_angle(s, base, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, base + narrow / 2.0f, CE_TV_FALL, CE_TW_PRIMARY);
        base += narrow;
    }

    /* Big tooth */
    ce_tw_add_angle(s, base, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, base + wide - narrow / 2.0f, CE_TV_FALL, CE_TW_PRIMARY);
    base += wide;

    for (i = 0; i < 15; i++) {
        ce_tw_add_angle(s, base, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, base + narrow / 2.0f, CE_TV_FALL, CE_TW_PRIMARY);
        base += narrow;
    }
}

void ce_tws_configureChryslerPhaserV6(ce_tw *s)
{
    static const float edges[] = { 19.0f, 40.0f, 118.0f, 139.0f, 238.0f, 358.0f, 379.0f,
        400.0f, 478.0f, 598.0f, 619.0f, 718.0f };
    int i;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    for (i = 0; i < (int)(sizeof(edges) / sizeof(edges[0])); i++) {
        float edge = edges[i];
        ce_tw_add720(s, edge, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, edge + 2.0f, CE_TV_FALL, CE_TW_PRIMARY);
    }
    /* The 21, 99, 120 degree interval sequence ends at 358 crank degrees. */
    ce_tw_gap3(s, 0, 1.05f, 1.4f);
    ce_tw_gap3(s, 1, 4.0f, 5.4f);
}

void ce_tws_configureChryslerPhaserV8(ce_tw *s)
{
    /* best-effort angles from engine logs
     * Definitely not exact, but close enough for testing purposes */
    static const float angles[] = {
        35.0f, 45.6f, 80.2f, 124.4f, 135.0f, 145.4f, 169.2f, 213.8f, 257.8f, 268.0f, 302.2f,
        313.4f, 324.6f, 349.4f, 360.0f
    };
    int width = 5;
    int i;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    for (i = 0; i < (int)(sizeof(angles) / sizeof(angles[0])); i++) {
        ce_tw_tooth_rise_fall(s, angles[i], (float)width, CE_TW_PRIMARY);
    }

    ce_tw_gap3(s, 0, 2.5f, 3.5f);
    ce_tw_gap3(s, 1, 0.25f, 0.4f);
}
