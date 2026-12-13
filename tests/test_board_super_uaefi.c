/* test_board_super_uaefi.c - the super-uaEFI (F7, MM100) board header */
#include "board_check7.h"
#include "../src/boards/super-uaefi/board.h"
#include "board_check7_post.h"

void test_board_super_uaefi(void)
{
    static ce_cfg c;

    BOARD7_CHECK();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    /* six injectors and six coils; fuel pump LS4, main relay LS5_HOT, fan LS6_HOT */
    EQ(c.inj_pin[5], 6);
    EQ(c.ign_pin[0], 15);
    EQ(c.ign_pin[5], 20);
    EQ(c.pin_fp, 12);
    EQ(c.pin_mainrly, 13);
    EQ(c.pin_fan, 14);
    /* no running LED on this board (its pin is output 21) */
    EQ(BOARD_STATIC_ID, 0xF000u + 65u);
}
