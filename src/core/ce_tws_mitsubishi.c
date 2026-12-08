/* ce_tws_mitsubishi.c - Mitsubishi trigger shapes: 4G63 cam and crank, 36-2-1-1, 36-2-1
 * (4B11), 6G72, 3A92, 4G69 and 6G75 cams, and the Ford Aspire (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_mitsubishi.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order (720 / count is an integer
 * division there too). rusEFI's initializeRiseOnlyTrigger is
 * ce_tws_initializeRiseOnlyTrigger (ce_tws_universal.c), with the default operation mode
 * passed.
 * initializeMitsubishi4gSymmetricalCrank sets known_mode as rusEFI's unit-test build does. */
#include "ce_tws.h"
#include "ce_tws_mitsubishi.h"

void ce_tws_configureFordAspireTriggerWaveform(ce_tw *s)
{
    float x, y;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    s->sync_needed = P_FALSE;
    s->second_wheel_cam = P_TRUE;

    x = 121.90f;
    y = 110.86f;

    ce_tw_add720(s, x + y - 180.0f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, x, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, x + y, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, x + 180.0f, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 360.0f, CE_TV_RISE, CE_TW_PRIMARY);

    ce_tw_add720(s, x + 180.0f + y, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, x + 360.0f, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, x + 360.0f + y, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, x + 540.0f, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 720.0f, CE_TV_FALL, CE_TW_PRIMARY);
}

void ce_tws_initializeMitsubishi4gSymmetricalCrank(ce_tw *s)
{
    ce_tws_initializeSkippedToothTrigger(s, /* reality 2 * symmetrical 0.5 */ 1,
        0, CE_OM_SYM_CRANK, CE_SE_RISE_ONLY);
    /* EFI_UNIT_TEST: this is always placed on crank, overriding 'initializeSkippedToothTrigger' value */
    s->known_mode = P_TRUE;
}

/* https://github.com/rusefi/rusefi/issues/5593 */
void ce_tws_initializeVvt6G72(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_BOTH);

    /* happy ratio 0.548387 @ 0
     * happy ratio 0.941176 @ 1
     * happy ratio 0.500000 @ 2
     * happy ratio 3.750002 @ 3
     * happy ratio 0.266667 @ 4
     * happy ratio 3.250000 @ 5
     * happy ratio 0.307692 @ 6
     * happy ratio 3.875000 @ 7 */

    /* real working ranges for all of the engine states */
    ce_tw_gap3(s, 0, 1.3f, 3.2f);
    ce_tw_gap3(s, 1, 0.3f, 0.66f);
    ce_tw_gap3(s, 2, 1.3f, 3.2f);
    ce_tw_gap3(s, 3, 0.3f, 0.66f);
    ce_tw_gap3(s, 4, 1.3f, 3.2f);

    ce_tw_add360(s, 52.5f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 82.5f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 112.5f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 177.5f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 207.5f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 262.5f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, 292.5f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add360(s, 360.0f, CE_TV_RISE, CE_TW_PRIMARY);
}

void ce_tws_initializeMitsubishi4g63Cam(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_BOTH);

    /* nominal gap 0.5 */
    ce_tw_second_gap2(s, 0.2f, 0.95f);

    /* nominal gap 3.0 */
    ce_tw_gap2(s, 2.0f, 5.0f);

    /* 131 deg before #1 TDC
     * 49 deg after #1 TDC */
    ce_tw_tooth_rise_fall(s, 225.0f, /*width*/90.0f, CE_TW_PRIMARY);

    /* 131 deg before #4 TDC
     * 41 deg before #4 TDC */
    ce_tw_tooth_rise_fall(s, 360.0f, /*width*/45.0f, CE_TW_PRIMARY);
}

void ce_tws_initialize36_2_1_1(ce_tw *s)
{
    const float WIDE_TOOTH_WIDTH  = 8.5f;
    const float WIDE_TOOTH_OFFSET = 6.5f;
    const float TOOTH_WIDTH = 5.0f;
    const float GAP_WIDTH   = 5.0f;
    float offset;
    int i;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);
    s->tdc_position = 90.0f;

    offset = WIDE_TOOTH_WIDTH;

    /* First tooth after the gap is wide
     * we can't have an event at 0, so we wrap the first rise event around to the end of the cycle */
    ce_tw_add360(s, offset, CE_TV_FALL, CE_TW_PRIMARY);
    offset += GAP_WIDTH;

    /* Then we have 10 regular teeth */
    for (i = 0; i < 10; i++) {
        ce_tw_add360(s, offset, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add360(s, offset + TOOTH_WIDTH, CE_TV_FALL, CE_TW_PRIMARY);
        offset += TOOTH_WIDTH + GAP_WIDTH;
    }

    /* Then a gap followed by a wide tooth */
    offset += WIDE_TOOTH_OFFSET;
    ce_tw_add360(s, offset, CE_TV_RISE, CE_TW_PRIMARY);
    offset += WIDE_TOOTH_WIDTH;
    ce_tw_add360(s, offset, CE_TV_FALL, CE_TW_PRIMARY);
    offset += GAP_WIDTH;

    for (i = 0; i < 10; i++) {
        ce_tw_add360(s, offset, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add360(s, offset + TOOTH_WIDTH, CE_TV_FALL, CE_TW_PRIMARY);
        offset += TOOTH_WIDTH + GAP_WIDTH;
    }

    /* Then another gap followed by a wide tooth */
    offset += WIDE_TOOTH_OFFSET;
    ce_tw_add360(s, offset, CE_TV_RISE, CE_TW_PRIMARY);
    offset += WIDE_TOOTH_WIDTH;
    ce_tw_add360(s, offset, CE_TV_FALL, CE_TW_PRIMARY);
    offset += GAP_WIDTH;

    for (i = 0; i < 9; i++) {
        ce_tw_add360(s, offset, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add360(s, offset + TOOTH_WIDTH, CE_TV_FALL, CE_TW_PRIMARY);
        offset += TOOTH_WIDTH + GAP_WIDTH;
    }

    offset += TOOTH_WIDTH + GAP_WIDTH + WIDE_TOOTH_OFFSET; /* gap before the last tooth */
    /* Finally, the last tooth is wide and we wrap it around to the beginning of the cycle
     * offset should be exactly 360 at this point */
    ce_tw_add360(s, offset, CE_TV_RISE, CE_TW_PRIMARY);

    /* Looking at real captures:
     * wide gap normal   1.0 - 2.6 - 0.5
     * wide gap crank    1.0 - 1.7 - 0.4
     * narrow gap normal 1.0 - 1.65- 0.8
     * narrow gap crank  0.8 - 1.0 - 0.7 */

    ce_tw_gap3(s, 0, 0.3f, 0.6f);
    ce_tw_gap3(s, 1, 1.7f, 3.6f);
    ce_tw_gap3(s, 2, 0.8f, 1.2f);
}

/* Mitsubishi 4B11
 * https://wiki.rusefi.com/All-Supported-Triggers#36-2-1 */
void ce_tws_initialize36_2_1(ce_tw *s)
{
    int totalTeethCount;
    float engineCycle, toothWidth, oneTooth, offset;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);
    s->tdc_position = 90.0f;
    totalTeethCount = 36;

    engineCycle = CE_TW_CYCLE;
    toothWidth = 0.5f;

    oneTooth = (float)(720 / totalTeethCount);

    offset = (float)(36 - 16 - 2 - 17) * oneTooth;

    ce_tws_addSkippedToothTriggerEvents(CE_TW_PRIMARY, s, totalTeethCount, 0, toothWidth,
        /*offset*/offset, engineCycle,
        CE_TWS_NO_LEFT_FILTER, offset + 16.0f * oneTooth + 1.0f);

    offset += (float)(16 + 2) * oneTooth;

    ce_tws_addSkippedToothTriggerEvents(CE_TW_PRIMARY, s, totalTeethCount, 0, toothWidth,
        /*offset*/offset, engineCycle,
        CE_TWS_NO_LEFT_FILTER, offset + 17.0f * oneTooth + 1.0f);

    ce_tw_gap(s, 3.0f);
    ce_tw_second_gap(s, 1.0f); /* redundancy */
}

void ce_tws_initializeVvt3A92(ce_tw *s)
{
    static const float angles[] = { 120.0f, 132.0f, 240.0f, 360.0f };
    ce_tws_initializeRiseOnlyTrigger(s, 5.0f, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CRANK);

    ce_tw_gap(s, 9.0f);
    ce_tw_second_gap(s, 0.11f); /* redundancy */
}

void ce_tws_initializeMitsubishi4G69Cam(ce_tw *s)
{
    static const float angles[] = { 90.0f, 160.0f, 180.0f, 250.0f, 270.0f, 360.0f };
    ce_tws_initializeRiseOnlyTrigger(s, 5.0f, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CAM);

    ce_tw_gap(s, 1.0f);
    ce_tw_second_gap(s, 4.5f);
}

void ce_tws_initializeMitsubishi6G75Cam(ce_tw *s)
{
    /* tooth/gap info: (75, 45, 60, 22.5, 75, 22.5, 60)
     * rusEFI sums these in double at compile time; every partial sum is exact in float. */
    static const float angles[] = {
        75.0f,
        75.0f + 45.0f,
        75.0f + 45.0f + 60.0f,
        75.0f + 45.0f + 60.0f + 22.5f,
        75.0f + 45.0f + 60.0f + 22.5f + 75.0f,
        75.0f + 45.0f + 60.0f + 22.5f + 75.0f + 22.5f,
        75.0f + 45.0f + 60.0f + 22.5f + 75.0f + 22.5f + 60.0f
    };

    ce_tws_initializeRiseOnlyTrigger(s, 5.0f, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CAM);

    ce_tw_gap(s, 2.66f);
}
