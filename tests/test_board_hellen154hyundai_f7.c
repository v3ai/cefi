/* test_board_hellen154hyundai_f7.c - the Hellen 154 Hyundai (F7) board header */
#include "board_check7.h"
#include "../src/boards/hellen154hyundai-f7/board.h"
#include "board_check7_post.h"

void test_board_hellen154hyundai_f7(void)
{
    static ce_cfg c;
    static const board_chip chips[] = BOARD_CHIPS;

    BOARD7_CHECK();
    /* ADC_MUX_PIN PF2 is driven low from reset (hellen-common-mega144/176.mk) */
    {
        static const pin mux_[] = BOARD_SAFE_LOW;
        EQ(mux_[0].port, GPIOF);
        EQ(mux_[0].bit, 2);
    }
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    EQ(c.inj_pin[0], 1);
    EQ(c.ign_pin[0], 13);
    EQ(c.ign_pin[3], 16);
    EQ(c.pin_fp, 10);
    EQ(c.pin_fan, 8);
    EQ(c.pin_mainrly, 9);
    EQ(c.pin_cel, 17);
    EQ(N7(chips), 1);
    EQ(chips[0].kind, CHIP_MC33810);
    EQ(chips[0].spi, 3);
    /* chip select PD13, enable PG9 */
    EQ(chips[0].cs.port, GPIOD);
    EQ(chips[0].cs.bit, 13);
    EQ(chips[0].en.port, GPIOG);
    EQ(chips[0].en.bit, 9);
}
