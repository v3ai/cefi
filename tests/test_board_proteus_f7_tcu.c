/* test_board_proteus_f7_tcu.c - the Proteus F7 TCU build: the Proteus pin map under its own name.
   Uses the board_check.h helpers of the F4 Proteus test (every Proteus pin is an MCU pin). */
#include "board_check.h"
#include "../src/boards/proteus-f7-tcu/board.h"
/* the engine presets refused on this board (board_check_post.h): the Proteus F4's list (test_board_proteus.c), the same pins */
#define BOARD_ETYPE_REFUSED { 1, 7, 8, 40, 63, 77, 90, 98 }
#include "board_check_post.h"

void test_board_proteus_f7_tcu(void)
{
    static ce_cfg c;

    BOARD_CHECK();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    EQ(c.inj_pin[0], 1);
    EQ(c.ign_pin[11], 28);
    EQ(c.vbat_div, 9200);
    CHECK(BOARD_NAME[0] == 'p' && BOARD_NAME[11] == 't' && BOARD_NAME[13] == 'u');
}
