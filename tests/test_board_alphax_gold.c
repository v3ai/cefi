/* test_board_alphax_gold.c - the alphaX Gold board header: factory tune, pin map, chip wiring */
#include "board_check7.h"
#include "../src/boards/alphax-gold/board.h"
#include "board_check7_post.h"

void test_board_alphax_gold(void)
{
    static ce_cfg c;
    static const board_chip chips[] = BOARD_CHIPS;
    static const board_smart_out sm[] = BOARD_SMART_OUTS;
    int i;

    BOARD7_CHECK();
    /* rusEFI's default pull states: temp (GP_IO3 = PG10) and Hall 2 (OUT_IO11 = PG2) high */
    {
        static const pin hi_[] = BOARD_INIT_HIGH;
        static const pin lo_[] = BOARD_SAFE_LOW;
        EQ(N7(hi_), 2);
        EQ(hi_[0].port, GPIOG);
        EQ(hi_[0].bit, 10);
        EQ(hi_[1].port, GPIOG);
        EQ(hi_[1].bit, 2);
        EQ(N7(lo_), 9);                     /* mux + knock 1/2, tach select, Hall 1/3/4/5/6 */
    }
    /* ADC_MUX_PIN PF2 is driven low from reset (hellen-common-mega144/176.mk) */
    {
        static const pin mux_[] = BOARD_SAFE_LOW;
        EQ(mux_[0].port, GPIOF);
        EQ(mux_[0].bit, 2);
    }
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    /* rusEFI: 8 cylinders 1-8-7-2-6-5-4-3; injectors 5..8 are TLE9104 #1 OUT_3..OUT_0 */
    EQ(c.cylinders, 8);
    EQ(c.firing_order[1], 8);
    EQ(c.inj_pin[0], 1);
    EQ(c.inj_pin[3], 4);
    EQ(c.inj_pin[4], 8);
    EQ(c.inj_pin[7], 5);
    EQ(c.ign_pin[0], 17);
    EQ(c.ign_pin[7], 24);
    EQ(c.pin_mainrly, 16);
    EQ(c.pin_tach, 12);
    EQ(N7(chips), 4);
    EQ(N7(sm), 16);
    /* the four TLE9104 selects are the SPI3 pins */
    for (i = 0; i < 4; i++)
        EQ(chips[i].kind, CHIP_TLE9104);
    EQ(chips[0].cs.port, GPIOC);
    EQ(chips[0].cs.bit, 10);
    EQ(chips[3].cs.port, GPIOA);
    EQ(chips[3].cs.bit, 15);
    EQ(BOARD_STATIC_ID, 0xF000u + 54u);
}
