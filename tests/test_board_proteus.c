/* test_board_proteus.c - the Proteus (F4) board header: factory tune and pin map */
#include "board_check.h"
#include "../src/boards/proteus-f4/board.h"
#include "board_check_post.h"

void test_board_proteus(void)
{
    BOARD_CHECK();
    {
        /* the factory tune puts cylinder n on low side n and ignition n */
        static ce_cfg c;
        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        EQ(c.inj_pin[0], 1);
        EQ(c.ign_pin[0], 17);
        EQ(c.ign_pin[11], 28);
        EQ(c.pin_mainrly, 12);
        EQ(c.vbat_div, 9200);
    }
}
