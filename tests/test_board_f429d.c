/* test_board_f429d.c - the f429-discovery board header: factory tune and pin map, and
 * that no engine pin is a pin the Discovery's LCD, SDRAM, MEMS, USB or LEDs use */
#include "board_check.h"
#include "../src/boards/f429-discovery/board.h"
#include "board_check_post.h"

void test_board_f429d(void)
{
    static const pin outs[] = BOARD_OUTS;
    static const pin others[] = { PIN_CRANK, PIN_CAM };
    /* named pins of ChibiOS ST_STM32F429I_DISCOVERY board.h that engine pins must not take
       (a sample of each group: SDRAM address/data, LCD, MEMS, USB HS, LEDs, SWD) */
    static const pin reserved[] = {
        { GPIOB, 14 }, { GPIOB, 15 }, { GPIOG, 13 }, { GPIOG, 14 }, { GPIOA, 13 }, { GPIOA, 14 },
        { GPIOF, 0 }, { GPIOG, 8 }, { GPIOE, 7 }, { GPIOD, 0 }, { GPIOC, 6 }, { GPIOA, 3 },
        { GPIOA, 1 }, { GPIOC, 1 }, { GPIOC, 2 }
    };
    static const pin led_run = PIN_LED_RUN, led_err = PIN_LED_ERR;
    static ce_cfg c;
    int i, j;

    BOARD_CHECK();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    EQ(N_OF(outs), 12);
    for (i = 0; i < N_OF(reserved); i++) {
        for (j = 0; j < N_OF(outs); j++)
            CHECK(!same_pin(reserved[i], outs[j]));
        for (j = 0; j < N_OF(others); j++)
            CHECK(!same_pin(reserved[i], others[j]));
    }
    CHECK(led_run.port == GPIOG && led_run.bit == 13u);
    CHECK(led_err.port == GPIOG && led_err.bit == 14u);
    EQ(BOARD_USB_HS, 1);
}
