/* test_board_nucleo.c - the nucleo_f429 board header: factory tune and pin map, and
 * that no engine pin is one of the pins rusEFI reserves on that board (Ethernet RMII,
 * LEDs, USB, ST-LINK UART) */
#include "board_check.h"
#include "../src/boards/nucleo_f429/board.h"
#include "board_check_post.h"

void test_board_nucleo(void)
{
    static const pin outs[] = BOARD_OUTS;
    static const pin others[] = { PIN_CRANK, PIN_CAM, PIN_CAN_RX, PIN_CAN_TX };
    /* rusEFI nucleo_f429_preHalInit Ethernet pins, ChibiOS board.h USB and ST-LINK pins */
    static const pin reserved[] = {
        { GPIOG, 11 }, { GPIOG, 13 }, { GPIOB, 13 }, { GPIOC, 4 }, { GPIOC, 5 }, { GPIOA, 7 },
        { GPIOA, 2 }, { GPIOC, 1 }, { GPIOA, 1 }, { GPIOA, 11 }, { GPIOA, 12 },
        { GPIOD, 8 }, { GPIOD, 9 }, { GPIOA, 13 }, { GPIOA, 14 }
    };
    static const pin led_run = PIN_LED_RUN, led_comm = PIN_LED_COMM, led_err = PIN_LED_ERR;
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
    /* rusEFI: running LED PB0, comms LED PB7, error LED PB14; bypassed 8 MHz clock */
    CHECK(led_run.port == GPIOB && led_run.bit == 0u);
    CHECK(led_comm.port == GPIOB && led_comm.bit == 7u);
    CHECK(led_err.port == GPIOB && led_err.bit == 14u);
    EQ(BOARD_HSE_BYPASS, 1);
}
