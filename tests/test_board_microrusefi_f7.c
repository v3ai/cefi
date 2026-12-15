/* test_board_microrusefi_f7.c - the microRusEFI (F7) board header */
#include "board_check7.h"
#include "../src/boards/microrusefi-f7/board.h"
#include "board_check7_post.h"

void test_board_microrusefi_f7(void)
{
    static ce_cfg c;
    static const pin outs[] = BOARD_OUTS;

    BOARD7_CHECK();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    EQ(N7(outs), 14);
    EQ(c.inj_pin[3], 4);
    EQ(c.ign_pin[0], 5);
    EQ(c.pin_iacv, 9);
    EQ(c.pin_fp, 11);
    EQ(c.pin_fan, 12);
    EQ(c.inj_mode, CE_INJ_SIMUL);
    EQ(c.vbat_div, 8232);
    EQ(c.an_div, 1680);
    EQ(c.tle8888spiDevice, 1);           /* SPI_DEVICE_1, as the F4 build */
    /* output 13 is the TLE8888's GP out 3, which has no MCU pin */
    EQ(outs[12].port, 0);
    EQ(BOARD_CAN, 2);
}
