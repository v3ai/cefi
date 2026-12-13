/* test_board_uaefi_pro.c - the uaEFI PRO (F7, MM100) board header */
#include "board_check7.h"
#include "../src/boards/uaefi-pro/board.h"
#include "board_check7_post.h"

void test_board_uaefi_pro(void)
{
    static ce_cfg c;
    static const pin outs[] = BOARD_OUTS;

    BOARD7_CHECK();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    /* the same output numbers as the F4 uaEFI */
    EQ(N7(outs), 18);
    EQ(c.inj_pin[0], 1);
    EQ(c.inj_pin[5], 6);
    EQ(c.ign_pin[0], 7);
    EQ(c.ign_pin[5], 12);
    EQ(c.pin_fp, 13);
    EQ(c.pin_mainrly, 14);
    EQ(c.pin_fan, 15);
    EQ(c.knock_on, 1);
    EQ(c.tps_v1, 3250);
    EQ(c.vbat_div, 5853);
    EQ(BOARD_STATIC_ID, 302u);
}
