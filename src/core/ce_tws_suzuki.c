/* ce_tws_suzuki.c - Suzuki trigger shapes: 36-2-2 crank, G13B, G16B and K6A cams
 * (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_suzuki.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order. rusEFI's
 * initializeRiseOnlyTrigger is ce_tws_initializeRiseOnlyTrigger (ce_tws_universal.c),
 * with the default operation mode passed. */
#include "ce_tws.h"
#include "ce_tws_suzuki.h"

/* Contributor-supplied waveform, reported working on an engine
 * Two groups of 10 and 22 teeth, with two missing teeth between them.
 * The requested 75-degree TDC baseline is unverified: see rusEFI docs/triggers/suzuki-36-2-2.md. */
void ce_tws_configureSuzuki36_2_2(ce_tw *s)
{
    float base;
    int i;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);
    s->tdc_position = 75.0f;

    /* Sync on the second rising edge after the gap following the 22-tooth group.
     * The longer history rejects the otherwise identical gap after 10 teeth. */
    ce_tw_gap3(s, /*gapIndex*/0, 0.2f, 0.6f);
    ce_tw_gap3(s, /*gapIndex*/1, 2.2f, 3.8f);
    for (i = 2; i < 13; i++) {
        ce_tw_gap3(s, /*gapIndex*/i, 0.7f, 1.6f);
    }

    base = 25.0f;
    for (i = 0; i < 10; i++) {
        ce_tw_add_angle(s, base, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, base + 5.0f, CE_TV_FALL, CE_TW_PRIMARY);
        base += 10.0f;
    }

    base += 20.0f;
    for (i = 0; i < 22; i++) {
        ce_tw_add_angle(s, base, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, base + 5.0f, CE_TV_FALL, CE_TW_PRIMARY);
        base += 10.0f;
    }
}

void ce_tws_initializeSuzukiG13B(ce_tw *s)
{
    float w, specialTooth;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    w = 5.0f;
    specialTooth = 20.0f;

    ce_tw_add720(s, 180.0f - w, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 180.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 2.0f * specialTooth + 180.0f - w, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 2.0f * specialTooth + 180.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 360.0f - w, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 360.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 540.0f - w, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 540.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 720.0f - w, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 720.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_gap(s, 0.22f);
    ce_tw_second_gap(s, 1.0f);
}

void ce_tws_initializeSuzukiG16B(ce_tw *s)
{
    static const float angles[] = { 35.0f, 50.0f, 90.0f, 125.0f, 165.0f, 180.0f, 215.0f,
        270.0f, 305.0f, 345.0f, 360.0f };
    ce_tws_initializeRiseOnlyTrigger(s, 5.0f, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CAM);

    /* Set sync gap based on largest gap between teeth
     * Calculate gaps: 15,40,35,40,15,35,55,35,40,15,35 (degrees)
     * Largest is 55 deg between 180-235, one before is 35 deg
     * Ratio largest/previous 1.57 */
    ce_tw_gap(s, 1.57f);
}

/* K6A non-VVT distributor, also used on EA21R Cappuccino: a single VR pickup with
 * 10 teeth per cam revolution in a 4-3-3 arrangement. Groups start 120 cam degrees apart.
 * Only the rising edges carry the pattern. Rising edge positions within a group,
 * measured from EA21R cranking captures (see #7080 and test_real_suzuki_k6a.cpp):
 *   three-tooth groups: 0, 15, 43
 *   four-tooth group: 0, 15, 43.5, 57.5 */
void ce_tws_initializeSuzukiK6A(ce_tw *s)
{
    /* Falling edge angles. Each rising edge is 5 degrees earlier. */
    static const float angles[] = { 15.0f, 43.0f, 120.0f, 135.0f, 163.5f, 177.5f, 240.0f,
        255.0f, 283.0f, 360.0f };
    ce_tws_initializeRiseOnlyTrigger(s, 5.0f, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CAM);

    /* Sync on the first tooth after the four-tooth group: a 62.5 degree gap after a 14 degree gap.
     * Nominal ratio 4.46. Measured 3.95 to 4.57 while cranking. The largest other ratio is 77/28 = 2.75. */
    ce_tw_gap3(s, /*gapIndex*/0, 3.3f, 6.0f);
    /* Previous gap: 14 degrees after 28.5. Nominal ratio 0.49. Measured 0.48 to 0.55. */
    ce_tw_gap3(s, /*gapIndex*/1, 0.3f, 0.8f);
}
