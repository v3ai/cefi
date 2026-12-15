/* test_board_microrusefi_legacy_f4.c - the microRusEFI legacy F4 board (mre-legacy_f4): the
 * same factory tune and pin map as mre_f4, with the W25Q settings flash on SPI2 instead of the
 * SD card. Expected values: rusEFI microrusefi/board_configuration.cpp, board_storage.cpp,
 * meta-info-mre-legacy_f4.env (BOARD_HAS_EXT_FLASH). */
#include "board_check.h"
#include "../src/boards/microrusefi-legacy-f4/board.h"
/* the engine presets refused on this board (board_check_post.h): Sachs: the board injects simultaneously, a two-stroke needs sequential injection */
#define BOARD_ETYPE_REFUSED { 1, 7, 8, 29, 77, 90, 98 }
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
    /* the board data through the platform's wire builder (CHIP_WIRE_FILL) to the driver, as rusEFI's smart_gpio.cpp
       tle8888_cfg: IN1..IN4 drive OUT1..OUT4 and the remappable IN9..IN12 (PE10..PE7, the board's io[4..7], the driver's
       inputs 8..11) are mapped to OUT5, OUT6, OUT21, OUT22; IN5..IN8 (ignition) are not wired (BOARD_CHECK_WIRING ran it) */
    EQ(CHIP_IO_INPUT(CHIP_TLE8888, 4), 8u);
    EQ(CHIP_INPUT_IO(CHIP_TLE8888, 11), 7);
    EQ(CHIP_INPUT_IO(CHIP_TLE8888, 5), -1);
    EQ(bw_chips.tle8888.drv, CE_TLE8888_READY);
    EQ(bw_chips.tle8888.o_direct_mask, 0x30003Fu);
    EQ(bw_chips.tle8888.InConfig[0], 0);
    EQ(bw_chips.tle8888.InConfig[1], 1);
    EQ(bw_chips.tle8888.InConfig[2], 16);
    EQ(bw_chips.tle8888.InConfig[3], 17);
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
