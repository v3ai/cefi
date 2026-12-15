/* test_board_m74.c - the m74_9 board header (Itelma M74.9, AT32F435 with an L9779):
 * factory tune and pin map against rusEFI's board_configuration.cpp */
#include "board_check.h"
#include "ce_at32.h"
#include "../src/boards/m74_9/board.h"
#include "board_check_post.h"

void test_board_m74(void)
{
    static const pin outs[] = BOARD_OUTS;
    static const pin safe[] = BOARD_SAFE_LOW;
    static const pin crank = PIN_CRANK, cam = PIN_CAM;
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX;
    static ce_cfg c;
    ce_at32_flash g;
    p_u32 off;
    int i, j;

    BOARD_CHECK();
    EQ(N_OF(outs), 11);                    /* L9779_DIRECT_DRIVE_MASK 0x7ff: eleven direct pins */
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    EQ(c.inj_pin[0], 1);
    EQ(c.inj_pin[3], 4);
    EQ(c.ign_pin[0], 5);
    EQ(c.ign_pin[3], 8);
    EQ(c.pin_tach, 0);
    /* l9779_cfg.direct_gpio: IGN1..4 PF12..PF15 are outputs 5..8, IN1..IN4 PE8..PE11 outputs 1..4 */
    for (i = 0; i < 4; i++) {
        CHECK(outs[4 + i].port == GPIOF && outs[4 + i].bit == (unsigned)(12 + i));
        CHECK(outs[i].port == GPIOE && outs[i].bit == (unsigned)(8 + i));
    }
    CHECK(outs[8].port == GPIOG && outs[8].bit == 5u);
    CHECK(outs[10].port == GPIOG && outs[10].bit == 7u);
    /* triggerInputPins[0] PF8, camInputs[0] PB9, CAN PG0 / PG1 */
    CHECK(crank.port == GPIOF && crank.bit == 8u);
    CHECK(cam.port == GPIOB && cam.bit == 9u);
    CHECK(rx.port == GPIOG && rx.bit == 0u && tx.port == GPIOG && tx.bit == 1u);
    /* the throttle bridge pins held low are none of the other pins */
    EQ(N_OF(safe), 3);
    for (i = 0; i < N_OF(safe); i++) {
        for (j = 0; j < N_OF(outs); j++)
            CHECK(!same_pin(safe[i], outs[j]));
        CHECK(!same_pin(safe[i], crank));
        CHECK(!same_pin(safe[i], cam));
    }
    EQ(BOARD_NO_USB, 1);
    EQ(ce_at32_flash_geom(BOARD_FLASH_KB, &g), 0);
    EQ(ce_at32_tune_region(&g, 0x40000u, &off), 0);
    EQ(off, 0x3B0000u);
}
