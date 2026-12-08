/* ce_tws_ford.c - Ford shapes: Coyote VVT cam, TFI PIP 6 and 8 cylinder, ST170 cam
 * (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_ford.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_; addEventAngle's default wheel (primary) is passed explicitly. Float
 * expressions keep rusEFI's types and order: every int converts to float at the point
 * C++ converts it.
 * Deviations: configureFordPip's count is int, not size_t (only 6 and 8 are passed, the
 * conversion to float is exact either way). rusEFI's initializeRiseOnlyTrigger
 * is ce_tws_initializeRiseOnlyTrigger (ce_tws_universal.c), with the default operation
 * mode passed. */
#include "ce_tws.h"
#include "ce_tws_ford.h"

/*
 * based on https://fordsix.com/threads/understanding-standard-and-signature-pip-thick-film-ignition.81515/
 * based on https://www.w8ji.com/distributor_stabbing.htm
 */
static void configureFordPip(ce_tw *s, int count)
{
    float oneCylinder;
    int i;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE);

    s->tdc_position = 662.5f;

    ce_tw_gap(s, 0.66f);
    ce_tw_second_gap(s, 1.25f);
    /* sensor is mounted on distributor but trigger shape is defined in engine cycle angles */
    oneCylinder = ce_tw_cycle_duration(s) / (float)count;

    ce_tw_add_angle(s, oneCylinder * 0.75f, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, oneCylinder, CE_TV_FALL, CE_TW_PRIMARY);

    for (i = 2; i <= count; i++) {
        ce_tw_add_angle(s, oneCylinder * ((float)i - 0.5f), CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add_angle(s, oneCylinder * (float)i, CE_TV_FALL, CE_TW_PRIMARY);
    }
}

void ce_tws_configureFordPip6(ce_tw *s)
{
    configureFordPip(s, 6);
}

void ce_tws_configureFordPip8(ce_tw *s)
{
    configureFordPip(s, 8);
}

void ce_tws_configureFordST170(ce_tw *s)
{
    int width = 10;
    float total;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    total = ce_tw_cycle_duration(s) / 8.0f;

    ce_tw_add_angle(s, 1.0f * total - (float)width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 1.0f * total, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add_angle(s, 2.0f * total - (float)width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 2.0f * total, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add_angle(s, 4.0f * total - (float)width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 4.0f * total, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add_angle(s, 6.0f * total - (float)width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 6.0f * total, CE_TV_FALL, CE_TW_PRIMARY);

    ce_tw_add_angle(s, 8.0f * total - (float)width, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add_angle(s, 8.0f * total, CE_TV_FALL, CE_TW_PRIMARY);
}

void ce_tws_configureFordCoyote(ce_tw *s)
{
    static const float angles[] = { 45.0f, 90.0f, (float)(180 - 30), 180.0f, (float)(270 - 30),
        270.0f, 360.0f };
    ce_tws_initializeRiseOnlyTrigger(s, 10.0f, angles, (int)(sizeof(angles) / sizeof(angles[0])),
        CE_OM_CAM);

    ce_tw_gap(s, 3.0f);
    ce_tw_second_gap(s, 0.5f);
}
