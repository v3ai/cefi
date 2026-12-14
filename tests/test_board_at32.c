/* test_board_at32.c - the at_start_f435 board header: factory tune and pin map, and its
 * flash size against the platform's tune region */
#include "board_check.h"
#include "ce_at32.h"
#include "../src/boards/at_start_f435/board.h"
#include "board_check_post.h"

void test_board_at32(void)
{
    static const pin outs[] = BOARD_OUTS;
    static const pin others[] = { PIN_CRANK, PIN_CAM, PIN_CAN_RX, PIN_CAN_TX };
    /* pins the ChibiOS AT_START_F435 board.h gives a fixed job: USB, SWD, LEDs, crystal */
    static const pin reserved[] = {
        { GPIOA, 11 }, { GPIOA, 12 }, { GPIOA, 13 }, { GPIOA, 14 }, { GPIOD, 13 }, { GPIOD, 14 },
        { GPIOD, 15 }, { GPIOH, 0 }, { GPIOH, 1 }, { GPIOC, 14 }, { GPIOC, 15 }
    };
    static const pin led_run = PIN_LED_RUN, led_comm = PIN_LED_COMM, led_err = PIN_LED_ERR;
    ce_at32_flash g;
    p_u32 off;
    int i, j;

    BOARD_CHECK();
    EQ(N_OF(outs), 12);
    for (i = 0; i < N_OF(reserved); i++) {
        for (j = 0; j < N_OF(outs); j++)
            CHECK(!same_pin(reserved[i], outs[j]));
        for (j = 0; j < N_OF(others); j++)
            CHECK(!same_pin(reserved[i], others[j]));
    }
    /* rusEFI: comms LED PD15, running LED PD14, error LED PD13, inverted */
    CHECK(led_run.port == GPIOD && led_run.bit == 14u);
    CHECK(led_comm.port == GPIOD && led_comm.bit == 15u);
    CHECK(led_err.port == GPIOD && led_err.bit == 13u);
    EQ(BOARD_LEDS_INVERTED, 1);
    /* the AT32F435ZMT7: 4032 KB, tune in the last 2 x 128 KB of bank 2 */
    EQ(ce_at32_flash_geom(BOARD_FLASH_KB, &g), 0);
    EQ(ce_at32_tune_region(&g, 0x40000u, &off), 0);
    EQ(off, 0x3B0000u);
}
