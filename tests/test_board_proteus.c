/* test_board_proteus.c - the Proteus (F4) board header: factory tune and pin map */
#include "board_check.h"
#include "ce_icu.h"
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
        {
            /* both digital inputs could use timer capture: PC6 TIM3_CH1, PE11 TIM1_CH2 */
            ce_icu_set s;
            ce_icu_pin ip;
            ce_icu_set_init(&s, 0x773Eu);
            s.used[2] = 3u;
            EQ(ce_icu_alloc(&s, 2u, 6u, &ip), 0);
            EQ(ip.timer, 3);
            EQ(ce_icu_alloc(&s, 4u, 11u, &ip), 0);
            EQ(ip.timer, 1);
            EQ(ip.chan, 2);
        }
    }
}
