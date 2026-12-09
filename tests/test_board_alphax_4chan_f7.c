/* test_board_alphax_4chan_f7.c - the alphaX 4chan (F7) board header */
#include "board_check7.h"
#include "../src/boards/alphax-4chan-f7/board.h"
#include "board_check7_post.h"

void test_board_alphax_4chan_f7(void)
{
    static ce_cfg c;
    static const pin outs[] = BOARD_OUTS;

    BOARD7_CHECK();
    /* rusEFI's default pull states: only the temp pull-up (OUT_IO4 = PG5) is driven high */
    {
        static const pin hi_[] = BOARD_INIT_HIGH;
        static const pin lo_[] = BOARD_SAFE_LOW;
        EQ(N7(hi_), 1);
        EQ(hi_[0].port, GPIOG);
        EQ(hi_[0].bit, 5);
        EQ(N7(lo_), 10);                    /* mux + crank P/N, tach, 2-step, cam VR, cam, D3..D5 */
    }
    /* ADC_MUX_PIN PF2 is driven low from reset (hellen-common-mega144/176.mk) */
    {
        static const pin mux_[] = BOARD_SAFE_LOW;
        EQ(mux_[0].port, GPIOF);
        EQ(mux_[0].bit, 2);
    }
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    /* the same output numbers as the F4 build of the PCB (hellen-alphax-4chan) */
    EQ(N7(outs), 25);
    EQ(c.inj_pin[0], 1);
    EQ(c.inj_pin[3], 4);
    EQ(c.ign_pin[0], 7);
    EQ(c.ign_pin[3], 10);
    EQ(c.pin_fp, 13);
    EQ(c.pin_mainrly, 14);
    EQ(c.pin_fan, 15);
    EQ(c.pin_tach, 16);
    EQ(c.pin_vvt, 17);
    EQ(c.pin_boost, 18);
    EQ(c.ign_mode, CE_IGN_COP);
    /* the on-board MPXH6400 and the Hellen analog front end */
    EQ(c.map_p1, 4000);
    EQ(c.an_div, 2000);
    EQ(c.vbat_div, 5853);
    EQ(BOARD_STATIC_ID, 0xF000u + 10u);
    EQ(BOARD_LEDS_INVERTED, 1);
}
