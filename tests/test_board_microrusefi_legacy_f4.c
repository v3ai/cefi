/* test_board_microrusefi_legacy_f4.c - the microRusEFI legacy F4 board (mre-legacy_f4): the
 * same factory tune and pin map as mre_f4, with the W25Q settings flash on SPI2 instead of the
 * SD card. Expected values: rusEFI microrusefi/board_configuration.cpp, board_storage.cpp,
 * meta-info-mre-legacy_f4.env (BOARD_HAS_EXT_FLASH). */
#include "board_check.h"
#include "../src/boards/microrusefi-legacy-f4/board.h"
#include "board_check_post.h"
#include "board_check_smart.h"

void test_board_microrusefi_legacy_f4(void)
{
    static const pin outs[] = BOARD_OUTS;
    static const pin shigh[] = BOARD_SAFE_HIGH;
    static const pin ihigh[] = BOARD_INIT_HIGH;
    static ce_cfg c;
    int k;

    BOARD_CHECK();
    BOARD_CHECK_WIRING();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    EQ(N_OF(outs), 24);
    for (k = 0; k < 4; k++) {
        EQ(c.inj_pin[k], 1 + k);
        EQ(c.ign_pin[k], 5 + k);
    }
    EQ(c.pin_iacv, 9);
    EQ(c.pin_fp, 11);
    EQ(c.pin_fan, 12);
    EQ(c.an_div, 1680);
    EQ(c.vbat_div, 8232);
    EQ(BOARD_CAN, 2);
    EQ(BOARD_STATIC_ID, 0xF000u + 28u);
    /* no SD card: SPI2 carries the flash, CS PE15 held high with the TLE8888 CS PD5 from reset;
       boardInitMfs drives WP (PB10) and HOLD (PB11) high */
#if defined(BOARD_SD_SPI) && BOARD_SD_SPI
    CHECK(0);
#endif
    EQ(N_OF(shigh), 2);
    EQ(shigh[0].port, GPIOD);
    EQ(shigh[0].bit, 5);
    EQ(shigh[1].port, GPIOE);
    EQ(shigh[1].bit, 15);
    EQ(N_OF(ihigh), 2);
    EQ(ihigh[0].port, GPIOB);
    EQ(ihigh[0].bit, 10);
    EQ(ihigh[1].port, GPIOB);
    EQ(ihigh[1].bit, 11);
}
