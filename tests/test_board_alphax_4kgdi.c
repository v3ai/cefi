/* test_board_alphax_4kgdi.c - the alphaX 4K-GDI board header: factory tune, pin map, chip wiring */
#include "board_check7.h"
#include "../src/boards/alphax-4k-gdi/board.h"
#include "board_check7_post.h"

void test_board_alphax_4kgdi(void)
{
    static ce_cfg c;
    static const board_chip chips[] = BOARD_CHIPS;

    BOARD7_CHECK();
    /* rusEFI never writes the temp pull-up pin (USB1ID = PA10): it stays low. The MC33816
       (no driver yet) is held in reset: DRIVEN LS_7, RSTB LS_8. High: EN and RESN of the TLE9104s (UART8 RX / TX) */
    {
        static const pin lo_[] = BOARD_SAFE_LOW;
        static const pin hi_[] = BOARD_INIT_HIGH;
        EQ(N7(lo_), 4);
        EQ(lo_[2].bit, 13);
        EQ(lo_[3].bit, 14);
        EQ(N7(hi_), 2);
        EQ(hi_[0].port, GPIOE);
        EQ(hi_[0].bit, 0);
        EQ(hi_[1].bit, 1);
        EQ(lo_[1].port, GPIOA);
        EQ(lo_[1].bit, 10);
    }
    /* ADC_MUX_PIN PF2 is driven low from reset (hellen-common-mega144/176.mk) */
    {
        static const pin mux_[] = BOARD_SAFE_LOW;
        EQ(mux_[0].port, GPIOF);
        EQ(mux_[0].bit, 2);
    }
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    /* rusEFI: injectors LS_1..4, ignition IGN_1..4, main relay / fuel pump / fan on the second
       TLE9104 (OUT_0..2), VVT on the third, 4 TLE9104 + 1 MC33816 */
    EQ(c.inj_pin[0], 1);
    EQ(c.inj_pin[3], 4);
    EQ(c.ign_pin[0], 7);
    EQ(c.pin_mainrly, 15);
    EQ(c.pin_fp, 16);
    EQ(c.pin_fan, 17);
    EQ(c.pin_vvt, 19);
    EQ(c.an_div, 2000);
    EQ(c.vbat_div, 5853);
    EQ(N7(chips), 5);
    EQ(chips[4].kind, CHIP_MC33816);
    CHECK(BOARD_NAME[0] == 'a' && BOARD_NAME[10] == 'g');
}
