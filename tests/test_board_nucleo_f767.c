/* test_board_nucleo_f767.c - the NUCLEO-F767ZI board header */
#include "board_check7.h"
#include "../src/boards/nucleo-f767/board.h"
#include "board_check7_post.h"

void test_board_nucleo_f767(void)
{
    static ce_cfg c;

    BOARD7_CHECK();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    EQ(c.inj_pin[3], 4);
    EQ(c.ign_pin[3], 8);
    EQ(c.an_div, 1000);
    EQ(BOARD_STATIC_ID, 0xF000u + 31u);
}
