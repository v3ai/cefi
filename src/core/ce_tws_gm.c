/* ce_tws_gm.c - GM trigger shapes: 60-2-2-2 (Daewoo F8CV distributor), 7X, LS 24x
 * (5 and 3 degree) and LT1 Optispark (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_gm.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order (GM_60_W / 2 is an integer
 * division there too). gm_tooth_pair's static_cast<int> of a float is ce_f2i() (same
 * result for these small positive angles). rusEFI's initializeRiseOnlyTrigger
 * is ce_tws_initializeRiseOnlyTrigger (ce_tws_universal.c), with the default operation
 * mode passed. */
#include "ce_tws.h"
#include "ce_tws_gm.h"
#include "ce_fmath.h"

#define GM_60_W 6

static float addTooth(float offset, ce_tw *s)
{
    ce_tw_tooth_rise_fall(s, offset + (float)(GM_60_W / 2), (float)(GM_60_W / 2),
        CE_TW_SECONDARY);
    return offset + (float)GM_60_W;
}

/* https://github.com/rusefi/rusefi/issues/2264
 * GM/Daewoo Distributor on the F8CV */
void ce_tws_configureGm60_2_2_2(ce_tw *s)
{
    float offset;
    int i;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);
    s->sync_needed = P_FALSE;
    s->second_wheel_cam = P_TRUE;

    offset = 1.0f;

    for (i = 0; i < 12; i++) {
        offset = addTooth(offset, s);
    }

    offset += (float)(2 * GM_60_W);

    for (i = 0; i < 18; i++) {
        offset = addTooth(offset, s);
    }

    offset += (float)(2 * GM_60_W);

    for (i = 0; i < 18; i++) {
        offset = addTooth(offset, s);
    }

    offset += (float)(2 * GM_60_W);

    for (i = 0; i < 5; i++) {
        offset = addTooth(offset, s);
    }

    ce_tw_add360(s, (float)(360 - GM_60_W), CE_TV_RISE, CE_TW_PRIMARY);

    offset = addTooth(offset, s);

    ce_tw_add360(s, 360.0f, CE_TV_FALL, CE_TW_PRIMARY);
}

void ce_tws_configureGmTriggerWaveform(ce_tw *s)
{
    static const float angles[] = { 60.0f, 120.0f, 180.0f, 240.0f, 300.0f, 350.0f, 360.0f };
    ce_tws_initializeRiseOnlyTrigger(s, 5.0f, angles, (int)(sizeof angles / sizeof angles[0]),
        CE_OM_CRANK);

    ce_tw_gap(s, 6.0f);
}

static int gm_tooth_pair(float startAngle, p_bool isShortLong, ce_tw *s, float shortToothWidth)
{
    int window = (int)ce_f2i(isShortLong ? shortToothWidth : (15.0f - shortToothWidth));
    int end = (int)ce_f2i(startAngle + 15.0f);

    ce_tw_add360(s, startAngle + (float)window, CE_TV_RISE, CE_TW_PRIMARY);
    ce_tw_add360(s, (float)end, CE_TV_FALL, CE_TW_PRIMARY);

    return end;
}

/* TT_GM_24x_5 and TT_GM_24x_3
 * https://www.mediafire.com/?40mfgeoe4ctti
 * http://www.ls1gto.com/forums/archive/index.php/t-190549.htm
 * http://www.ls2.com/forums/showthread.php/834483-LS-Timing-Reluctor-Wheels-Explained
 *
 * based on data in https://rusefi.com/forum/viewtopic.php?f=3&t=936&p=30303#p30285 */
static void initGmLS24(ce_tw *s, float shortToothWidth)
{
    p_u32 code;
    int angle, i;
    p_bool bit;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE);

    /*
     * Okay, here's how this magic works:
     * The GM 24x crank wheel has 48 edges.  There is
     * a falling edge every 15 degrees (1/24 revolution).
     * After every falling edge, a rising edge occurs either
     * 5 or 10 (= 15 - 5) degrees later.  The code 0x0A33BE
     * encodes the pattern of which type of gap occurs in the
     * pattern.  Starting from the LSB, each bit left is the
     * next gap in sequence as the crank turns.  A 0 indicates
     * long-short (late rising edge), while a 1 indicates
     * short-long (early rising edge).
     *
     * The first few bits read are 0xE (LSB first!) = 0 - 1 - 1 - 1, so the pattern
     * looks like this:
     * ___     _   ___   ___     _
     *    |___| |_|   |_|   |___| |_ etc
     *
     *    |  0  |  1  |  1  |  0  |
     *
     *     ___ = 10 degrees, _ = 5 deg
     *
     * There is a falling edge at angle=0=720, and this is position
     * is #1 (and #6) TDC.  If there's a falling edge on the cam
     * sensor, it's #1 end compression stroke (fire this plug!)
     * and #6 end exhaust stroke.  If rising, it's exhaust #1,
     * compression #6.
     */

    code = 0x0A33BEUL;

    angle = 0;

    for (i = 0; i < 24; i++) {
        bit = (code & 0x000001UL) != 0;
        code = code >> 1;

        angle = gm_tooth_pair((float)angle, bit, s, shortToothWidth);
    }
}

/* TT_GM_24x_5 */
void ce_tws_initGmLS24_5deg(ce_tw *s)
{
    initGmLS24(s, 5.0f);

    /* This is tooth #20, at 310 degrees ATDC #1 */
    ce_tw_gap(s, 2.0f);
    ce_tw_second_gap(s, 0.5f);
    ce_tw_third_gap(s, 2.0f);

    s->tdc_position = 50.0f;
}

/* TT_GM_24x_3 */
void ce_tws_initGmLS24_3deg(ce_tw *s)
{
    initGmLS24(s, 3.0f);

    /* This is tooth #20, at 312 degrees ATDC #1 */
    ce_tw_gap(s, 4.0f);
    ce_tw_second_gap(s, 0.25f);
    ce_tw_third_gap(s, 4.0f);

    s->tdc_position = 48.0f;
}

/* GM Gen II LT1 Optispark low-resolution track only. The 360-slot track is unused.
 * Geometry: speeduino/Ardu-Stim, wheel_defs.h, optispark_lt1 (720 samples/cycle).
 * https://github.com/speeduino/Ardu-Stim/blob/51f624a9ae369035211952862befe099c2b93a58/ardustim/ardustim/wheel_defs.h
 * The eight rising edges are 90 crank degrees apart. Pulse widths alternate
 * 14, 4, 24, 4, 34, 4, 44, 4 crank degrees, identifying a complete 720-degree cycle.
 * This reference waveform does not establish cylinder #1 TDC: calibrate the
 * trigger offset on the engine. See rusEFI docs/triggers/gm-lt1-optispark-8.md. */
void ce_tws_initializeGmLt1Optispark8(ce_tw *s)
{
    static const float widths[] = { 14.0f, 4.0f, 24.0f, 4.0f, 34.0f, 4.0f, 44.0f, 4.0f };
    int i;
    float rise;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_BOTH);

    for (i = 0; i < (int)(sizeof widths / sizeof widths[0]); i++) {
        rise = (float)(86 + 90 * i);
        ce_tw_add720(s, rise, CE_TV_RISE, CE_TW_PRIMARY);
        ce_tw_add720(s, rise + widths[i], CE_TV_FALL, CE_TW_PRIMARY);
    }

    /* Sync at the end of the 14-degree pulse (100 degrees in this waveform).
     * Also check 86/4 and 4/46. The third ratio rejects reverse rotation,
     * whose 14/76 and 76/4 ratios would otherwise fit the first two windows. */
    ce_tw_gap2(s, 0.12f, 0.21f);
    ce_tw_second_gap2(s, 16.0f, 27.0f);
    ce_tw_gap3(s, 2, 0.065f, 0.11f);
}
