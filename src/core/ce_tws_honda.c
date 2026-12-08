/* ce_tws_honda.c - Honda trigger shapes: CBR600, K 12+1 crank, K 4+1 exhaust cam,
 * J30A2 24-1-1 crank (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_honda.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Function names are rusEFI's, prefixed
 * ce_tws_. Float expressions keep rusEFI's types and order (360 / count is an integer
 * division there too). initialize_one_of_24_2_2 has external linkage in rusEFI but no
 * header declaration and no caller outside this file: it is static here. */
#include "ce_tws.h"
#include "ce_tws_honda.h"

void ce_tws_configureHondaCbr600(ce_tw *s)
{
    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    s->tdc_position = 0.0f; /* todo: hard-code TDC position once we know it */
    ce_tw_gap2(s, /*from*/3.9f, /*to*/8.0f);

    ce_tw_add720(s, 350.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add720(s, 360.0f, CE_TV_RISE, CE_TW_PRIMARY);

    ce_tw_add720(s, 650.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add720(s, 660.0f, CE_TV_RISE, CE_TW_PRIMARY);

    ce_tw_add720(s, 710.0f, CE_TV_FALL, CE_TW_PRIMARY);
    ce_tw_add720(s, 720.0f, CE_TV_RISE, CE_TW_PRIMARY);
}

/* TT_HONDA_K_CRANK_12_1 */
void ce_tws_configureHondaK_12_1(ce_tw *s)
{
    int count, width, i;
    float tooth;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    /* nominal gap 0.33 */
    ce_tw_second_gap2(s, 0.2f, 0.7f);
    /* nominal gap 2.0 */
    ce_tw_gap2(s, 1.1f, 2.4f);

    count = 12;
    tooth = (float)(360 / count); /* hint: tooth = 30 */

    /* for VR we only handle rises so width does not matter much */
    width = 4;

    /* Extra "+1" tooth happens 1/3 of the way between first two teeth */
    ce_tw_tooth_rise_fall(s, tooth / 3.0f, (float)width, CE_TW_PRIMARY);

    for (i = 1; i <= count; i++) {
        ce_tw_tooth_rise_fall(s, tooth * (float)i, (float)width, CE_TW_PRIMARY);
    }
}

/* Exhaust cam shaft, not variable on Honda K
 * 2003 Honda Element */
void ce_tws_configureHondaK_4_1(ce_tw *s)
{
    float end;
    int w;

    ce_tw_initialize(s, CE_OM_CAM, CE_SE_RISE_ONLY);

    ce_tw_gap3(s, /*gapIndex*/0, 1.5f, 4.5f);   /* nominal 2.27 */
    ce_tw_gap3(s, /*gapIndex*/1, 0.1f, 0.5f);   /* nominal 0.28 */

    end = 70.5f;
    w = 15;
    ce_tw_tooth_rise_fall(s, end + (float)(90 * 0), (float)w, CE_TW_PRIMARY);
    ce_tw_tooth_rise_fall(s, end + (float)(90 * 1), (float)w, CE_TW_PRIMARY);
    ce_tw_tooth_rise_fall(s, end + (float)(90 * 2), (float)w, CE_TW_PRIMARY);
    ce_tw_tooth_rise_fall(s, end + (float)(90 * 3), (float)w, CE_TW_PRIMARY);

    ce_tw_tooth_rise_fall(s, 360.0f, 7.0f, CE_TW_PRIMARY);
}

static void initialize_one_of_24_2_2(ce_tw *s, int firstCount, int secondCount)
{
    float narrow, wide, base;
    int i;

    ce_tw_initialize(s, CE_OM_CRANK, CE_SE_RISE_ONLY);

    narrow = (float)(360 / 24);
    wide = narrow * 2.0f;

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

void ce_tws_configureHondaJ30A2_24_1_1(ce_tw *s)
{
    int count, i;

    initialize_one_of_24_2_2(s, 6, 14);

    count = 6;

    s->tdc_position = 0.0f;

    ce_tw_gap3(s, /*gapIndex*/0, 1.6f, 4.0f);
    for (i = 1; i < count; i++) {
        ce_tw_gap3(s, /*gapIndex*/i, 0.65f, 1.4f);
    }
    ce_tw_gap3(s, /*gapIndex*/count, 0.2f, 0.55f);
}
