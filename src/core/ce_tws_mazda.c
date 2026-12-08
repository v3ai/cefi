/* ce_tws_mazda.c - Mazda trigger shapes: Miata NA, NB1/NB2 crank and cam, Protege
 * SOHC and DOHC 1.4, Skyactiv and L cams (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_mazda.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order. rusEFI's
 * initializeRiseOnlyTrigger is ce_tws_initializeRiseOnlyTrigger (ce_tws_universal.c; the
 * widths-array overload is ...TriggerW), with the default operation mode passed. */
#include "ce_tws.h"
#include "ce_tws_mazda.h"

#define NB_CRANK_MAGIC 70

void ce_tws_initializeMazdaMiataNaShape(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_BOTH);
    s->second_wheel_cam = P_TRUE;

    /* nominal gap is 0.325 */
    ce_tw_gap2(s, 0.1f, 0.5f);
    /* nominal gap is ~1.52 */
    ce_tw_second_gap2(s, 0.5f, 2.3f);

    s->tdc_position = 5.181f;

    /* http://rusefi.com/forum/viewtopic.php?f=3&t=729&p=12983#p12983 */
    ce_tw_add720(s, 52.960405f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 122.635956f, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 216.897031f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 232.640068f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 288.819688f, CE_TV_FALL, CE_TW_PRIMARY);   /* <-- This edge is the sync point */
    ce_tw_add720(s, 302.646323f, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 412.448056f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 482.816719f, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 577.035495f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 592.878113f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 662.899708f, CE_TV_FALL, CE_TW_SECONDARY);
    ce_tw_add720(s, 720.0f, CE_TV_FALL, CE_TW_PRIMARY);
    s->only_primary_for_sync = P_TRUE;
}

/* TT_MIATA_VVT */
void ce_tws_initializeMazdaMiataNb2Crank(ce_tw *s)
{
    /* Note how we use 0..180 range while defining FOUR_STROKE_SYMMETRICAL_CRANK_SENSOR trigger
     * Note that only half of the physical wheel is defined here! */
    ce_tw_initialize(s, CE_OM_SYM_CRANK, CE_SE_RISE_ONLY);

    s->tdc_position = (float)(60 + 655);

    /* Nominal gap 70/110 = 0.636 */
    ce_tw_gap2(s, 0.35f, 1.15f);
    /* Nominal gap 110/70 = 1.571 */
    ce_tw_second_gap2(s, 0.8f, 1.8f);

    /* todo: NB2 fronts are inverted comparing to NB1, life is not perfect :( */
    ce_tw_add_angle(s, 180.0f - (float)NB_CRANK_MAGIC - 4.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 180.0f - (float)NB_CRANK_MAGIC, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 180.0f - 4.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 180.0f, CE_TV_RISE, CE_TW_PRIMARY);
}

static void addNBCrankTooth(ce_tw *s, float angle)
{
    ce_tw_tooth_rise_fall(s, angle / 2.0f + 2.0f, 2.0f, CE_TW_SECONDARY);
}

static void initializeMazdaMiataNb1ShapeWithOffset(ce_tw *s, float offset)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_FALL);
    ce_tw_gap3(s, 0, 0.065f, 0.17f);
    s->only_primary_for_sync = P_TRUE;

    s->tdc_position = 276.0f;

    /* cam sensor is primary, crank sensor is secondary */
    ce_tw_add720(s, 20.0f, CE_TV_FALL, CE_TW_PRIMARY);

    addNBCrankTooth(s, offset + 66.0f);
    addNBCrankTooth(s, offset + 66.0f + (float)NB_CRANK_MAGIC);
    addNBCrankTooth(s, offset + 66.0f + 180.0f);
    addNBCrankTooth(s, offset + 66.0f + 180.0f + (float)NB_CRANK_MAGIC);

    ce_tw_add720(s, 340.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 360.0f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 380.0f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add720(s, 400.0f, CE_TV_FALL, CE_TW_PRIMARY);

    addNBCrankTooth(s, offset + 66.0f + 360.0f);
    addNBCrankTooth(s, offset + 66.0f + 360.0f + (float)NB_CRANK_MAGIC);
    addNBCrankTooth(s, offset + 66.0f + 540.0f);
    addNBCrankTooth(s, offset + 66.0f + 540.0f + (float)NB_CRANK_MAGIC);

    ce_tw_add720(s, 720.0f, CE_TV_RISE, CE_TW_PRIMARY);
}

void ce_tws_initializeMazdaMiataVVtTestShape(ce_tw *s)
{
    initializeMazdaMiataNb1ShapeWithOffset(s, -22.0f);
}

void ce_tws_configureMazdaProtegeSOHC(ce_tw *s)
{
    float z, a;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_BOTH);

    z = 0.093f;
    a = 90.0f;
    ce_tw_tooth_rise_fall(s, a, z * 360.0f, CE_TW_PRIMARY);

    a += 90.0f;
    ce_tw_tooth_rise_fall(s, a, z * 360.0f, CE_TW_PRIMARY);
    a += 90.0f;
    ce_tw_tooth_rise_fall(s, a, z * 360.0f, CE_TW_PRIMARY);
    a += 90.0f;
    ce_tw_tooth_rise_fall(s, a, z * 360.0f, CE_TW_PRIMARY);

    s->sync_needed = P_FALSE;
    s->without_tdc = P_TRUE;
}

void ce_tws_configureMazdaProtegeLx(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    s->second_wheel_cam = P_TRUE;
    /* based on https://svn.code.sf.net/p/rusefi/code/trunk/misc/logs/1993_escort_gt/MAIN_rfi_report_2015-02-01%2017_39.csv */
    ce_tw_add720(s, 95.329254f, CE_TV_RISE, CE_TW_PRIMARY);

    ce_tw_add720(s, 95.329254f + 14.876692f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 178.022811f, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 95.329254f + 137.119154f, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add720(s, 95.329254f + 192.378308f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 356.885672f, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 95.329254f + 373.060597f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 538.832438f, CE_TV_FALL, CE_TW_SECONDARY);

    ce_tw_add720(s, 720.0f - 69.32097f, CE_TV_RISE, CE_TW_SECONDARY);
    ce_tw_add720(s, 720.0f, CE_TV_FALL, CE_TW_SECONDARY);

    s->tdc_position = 137.119154f;
    s->sync_needed = P_FALSE;
}

void ce_tws_initializeMazdaMiataVVtCamShape(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    /* Nominal gap is 8.92 */
    ce_tw_gap2(s, 6.0f, 20.0f);
    /* Nominal gap is 0.128 */
    ce_tw_second_gap2(s, 0.04f, 0.2f);

    ce_tw_add720(s, 325.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add720(s, 360.0f, CE_TV_RISE, CE_TW_PRIMARY);

    ce_tw_add720(s, 641.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add720(s, 679.0f, CE_TV_RISE, CE_TW_PRIMARY);

    ce_tw_add720(s, 700.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add720(s, 720.0f, CE_TV_RISE, CE_TW_PRIMARY);
}

/* https://rusefi.com/forum/viewtopic.php?f=17&t=2417
 * Cam pattern for intake/exhaust on all Skyactiv-G (and maybe -D/-X) */
void ce_tws_initializeMazdaSkyactivCam(ce_tw *s)
{
    static const float angles[] = { 70.0f, 90.0f, 160.0f, 180.0f, 270.0f, 360.0f };
    static const float widths[] = { 20.0f, 10.0f, 20.0f, 10.0f, 20.0f, 20.0f };
    ce_tws_initializeRiseOnlyTriggerW(s, widths, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CAM);

    ce_tw_gap(s, 0.43f);
    ce_tw_second_gap(s, 0.78f);
    ce_tw_third_gap(s, 1.12f);  /* 3rd gap is not required but let's have it for some resiliency */
}

void ce_tws_initializeMazdaLCam(ce_tw *s)
{
    static const float angles[] = { 60.0f, 90.0f, 150.0f, 180.0f, 270.0f, 360.0f };
    ce_tws_initializeRiseOnlyTrigger(s, 10.0f, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CAM);

    ce_tw_gap3(s, 0, 0.32f, 0.8f);
    ce_tw_gap3(s, 1, 1.5f, 2.5f);
    ce_tw_gap3(s, 2, 0.32f, 0.8f);
}
