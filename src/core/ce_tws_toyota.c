/* ce_tws_toyota.c - Toyota trigger shapes: 2JZ-GE 3+34 (simulation only) and UZ 3 tooth
 * cam (universal C). https://thedeltaecho.wordpress.com/2010/03/14/2jz-ge-cam-crank-signals/
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_toyota.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order (720 / 6 and 720 / 36 / 2
 * are integer divisions there too). rusEFI's initializeRiseOnlyTrigger
 * is ce_tws_initializeRiseOnlyTrigger (ce_tws_universal.c), with the default operation
 * mode passed. */
#include "ce_tws.h"
#include "ce_tws_toyota.h"

/* https://rusefi.com/forum/viewtopic.php?f=5&t=1720 */
void ce_tws_initialize2jzGE3_34_simulation_shape(ce_tw *s)
{
    float camD, crankDelta, camAngle, crankAngle;
    int i;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE);

    camD = (float)(720 / 6); /* 120 */

    crankDelta = (float)(720 / 36 / 2); /* 10 */

    camAngle = 1.0f;
    crankAngle = 2.0f * crankDelta; /* skipping two teeth */

    for (i = 0; i < 10; i++) {
        ce_tw_add720(s, crankAngle + 5.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, crankAngle + crankDelta, CE_TV_FALL, CE_TW_SECONDARY); /* 120 */
        crankAngle += 10.0f;
    } /* 2 + 10 */

    camAngle += camD;
    ce_tw_add720(s, camAngle, CE_TV_RISE, CE_TW_PRIMARY); /* 120 */
    ce_tw_add720(s, camAngle + 3.0f, CE_TV_FALL, CE_TW_PRIMARY);

    for (i = 0; i < 12; i++) {
        ce_tw_add720(s, crankAngle + 5.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, crankAngle + crankDelta, CE_TV_FALL, CE_TW_SECONDARY); /* 120 */
        crankAngle += 10.0f;
    } /* 2 + 22 */

    camAngle += camD;

    for (i = 0; i < 12; i++) {
        ce_tw_add720(s, crankAngle + 5.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, crankAngle + crankDelta, CE_TV_FALL, CE_TW_SECONDARY); /* 120 */
        crankAngle += crankDelta;
    } /* 2 + 34 */

    camAngle += camD;
    ce_tw_add720(s, camAngle, CE_TV_RISE, CE_TW_PRIMARY); /* 360 */
    ce_tw_add720(s, camAngle + 3.0f, CE_TV_FALL, CE_TW_PRIMARY);

    crankAngle += 20.0f; /* skipping two teeth one more time */
    for (i = 0; i < 10; i++) {
        ce_tw_add720(s, crankAngle + 5.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, crankAngle + crankDelta, CE_TV_FALL, CE_TW_SECONDARY); /* 120 */
        crankAngle += crankDelta;
    } /* 2 + 10 */

    camAngle += camD;

    for (i = 0; i < 12; i++) {
        ce_tw_add720(s, crankAngle + 5.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, crankAngle + crankDelta, CE_TV_FALL, CE_TW_SECONDARY); /* 120 */
        crankAngle += crankDelta;
    } /* 2 + 22 */

    camAngle += camD;
    ce_tw_add720(s, camAngle, CE_TV_RISE, CE_TW_PRIMARY); /* 600 */
    ce_tw_add720(s, camAngle + 3.0f, CE_TV_FALL, CE_TW_PRIMARY);

    for (i = 0; i < 12; i++) {
        ce_tw_add720(s, crankAngle + 5.0f, CE_TV_RISE, CE_TW_SECONDARY);
        ce_tw_add720(s, crankAngle + crankDelta, CE_TV_FALL, CE_TW_SECONDARY); /* 120 */
        crankAngle += 10.0f;
    } /* 2 + 32 */
    camAngle += camD;

    s->without_tdc = P_TRUE;
    s->sync_needed = P_FALSE;
}

void ce_tws_initializeUzCam(ce_tw *s)
{
    static const float angles[] = { 135.0f, 270.0f, 360.0f };
    ce_tws_initializeRiseOnlyTrigger(s, 5.0f, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CAM);

    ce_tw_gap4(s, /*gapIndex*/0, 1.5f);
    ce_tw_gap4(s, /*gapIndex*/1, 0.67f);
}
