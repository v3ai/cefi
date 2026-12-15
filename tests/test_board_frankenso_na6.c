/* test_board_frankenso_na6.c - the Frankenso (NA6 harness) board header: factory tune and
 * pin map. Expected pins are rusEFI's (custom_engine.cpp setFrankensoConfiguration). */
#include <string.h>
#include "board_check.h"
#include "../src/boards/frankenso-na6/board.h"
#include "board_check_post.h"

void test_board_frankenso_na6(void)
{
    static const pin outs[] = BOARD_OUTS;
    static ce_cfg c;
    static unsigned char page[CE_PAGE_SIZE];

    BOARD_CHECK();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    /* injectionPins B9, E2, B8, B7; ignitionPins E14, C7, C9, E10; fuel pump E4, main relay
       D7, idle C13, fan E5 */
    {
        static const pin b9 = { GPIOB, 9 }, e4 = { GPIOE, 4 }, e14 = { GPIOE, 14 };
        CHECK(same_pin(outs[c.inj_pin[0] - 1], b9));
        CHECK(same_pin(outs[c.ign_pin[0] - 1], e14));
        CHECK(same_pin(outs[c.pin_fp - 1], e4));
    }
    EQ(c.year_preset, CE_PRESET_NA6);
    {
        /* the 2700 ohm NTC curve and the GM 3 bar MAP (engine type 41) survive the preset */
        static const p_s16 ntc[16] = { 93, 142, 201, 289, 373, 486, 638, 840, 1108, 1455,
                                       1886, 2392, 2942, 3486, 4348, 4792 };
        BOARD_CHECK_CAL(&c, ntc, 631, 400, 4914, 3040);
        EQ(c.tps_v0, 500);
        EQ(c.tps_v1, 3250);
    }
    EQ(c.vbat_div, 8600);
    EQ(c.vref, 3000);
    FLT_EQ(c.adcVcc, 3.0f);           /* rusEFI's default (the Frankenso sets none) */
    memset(page, 0, sizeof(page));
    ce_cfg_encode(&c, page);
    t_mix(page, sizeof(page));
}
