/* test_board_miata.c - the miata-ecus board header: factory tune and pin map */
#include "board_check.h"
#include "../src/boards/miata-ecus/board.h"
#include "board_check_post.h"
#include "../src/core/ce_etype.h"

static void nop(ce_cfg *b)
{
    (void)b;
}

/* the board's loaded thermistor front end: 4262 mV behind 2302 ohm */
static void ntc_front_end(void)
{
    static const int ids[4] = { 10, 34, 41, 80 };
    ce_cfg c, f;
    int k, i;

    EQ(BOARD_NTC_PULLUP, 2302);
    EQ(BOARD_NTC_VSUP_MV, 4262);
    ce_cfg_defaults(&f);
    for (k = 0; k < 4; k++) {
        ce_cfg_defaults(&c);
        CHECK(ce_etype_apply(&c, ids[k], nop, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.clt_mv[14], 3730);
        EQ(c.clt_mv[9], 1420);
        EQ(c.clt_mv[5], 534);
        EQ(c.iat_mv[14], 3730);
        EQ(c.iat_mv[9], 1420);
        EQ(c.iat_mv[5], 534);
        for (i = 0; i < 16; i++) {
            long d = (long)c.clt_mv[i] - (long)f.clt_mv[i];
            long e = (long)c.iat_mv[i] - (long)f.iat_mv[i];
            CHECK(d >= -12 && d <= 12);
            CHECK(e >= -12 && e <= 12);
        }
    }
}

void test_board_miata(void)
{
    BOARD_CHECK();
    ntc_front_end();
}
