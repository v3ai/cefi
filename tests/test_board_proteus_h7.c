/* test_board_proteus_h7.c - the Proteus-on-H743 board header: factory tune, pin map, and
 * that every ADC channel number names the pin the Proteus F4 header uses for the same
 * function (the H7's channel numbers differ from the F4's); the wiring data of the ETB
 * bridges, second CAN, SPI5, I2C and the second knock input */
#define BOARD_ADC_MAX 19u
#include "board_check.h"
#include "../src/boards/proteus-h7/board.h"
/* the engine presets refused on this board, as on the Proteus F4 (test_board_proteus.c): the BMW M73s' twelve injectors
   on outputs 1-12, where the board has its fuel pump, fan and main relay */
#define BOARD_ETYPE_REFUSED { 1, 7, 8, 40, 63, 77, 90, 98 }
#include "board_check_post.h"
#include "board_check_wiring.h"
#include "../src/plat/stm32h7/adc_pin.h"

void test_board_proteus_h7(void)
{
    static const pin adc1[] = H743_ADC1_PINS;
    static const pin adc3[] = H743_ADC3_PINS;
    static const pin outs[] = BOARD_OUTS;
    /* the analog inputs of the Proteus F4 header, in CE_AN_* order: VBAT, VIGN (PA7),
       TPS PC1, MAP PC0, CLT PB0, IAT PC5, AFR PA5, AUX1 PC2, AUX2 PC3, AUX3 PA0 */
    static const pin want[10] = {
        { GPIOA, 7 }, { GPIOA, 7 }, { GPIOC, 1 }, { GPIOC, 0 }, { GPIOB, 0 },
        { GPIOC, 5 }, { GPIOA, 5 }, { GPIOC, 2 }, { GPIOC, 3 }, { GPIOA, 0 }
    };
    static const unsigned char adc[] = BOARD_ADC_CH;
    static const pin knock = PIN_KNOCK, knock2 = PIN_KNOCK2;
    int i, j;

    BOARD_CHECK();
    BOARD_WIRING_CHECK();
    BOARD_EXTI_CHECK();
    EQ(N_OF(adc), 10);
    EQ(N_OF(adc1), 20);
    EQ(N_OF(adc3), 17);
    for (i = 0; i < 10; i++) {
        CHECK(adc[i] >= 2u && adc[i] < 20u);        /* INP0/INP1 are not GPIO pads */
        CHECK(same_pin(adc1[adc[i]], want[i]));
        for (j = 0; j < N_OF(outs); j++)
            CHECK(!same_pin(adc1[adc[i]], outs[j]));
    }
    /* the knock inputs are their ADC3 channels' pins (rusEFI knock_config.h: 9 and 4 on H7) */
    CHECK(same_pin(adc3[BOARD_KNOCK_CH], knock));
    CHECK(same_pin(adc3[BOARD_KNOCK2_CH], knock2));
    /* the SD card, the CAN buses, SPI5 and the barometer's I2C carry their signals there */
    {
        static const pin sck = PIN_SD_SCK, miso = PIN_SD_MISO, mosi = PIN_SD_MOSI;
        static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX, rx2 = PIN_CAN2_RX, tx2 = PIN_CAN2_TX;
        static const pin s5k = PIN_SPI5_SCK, s5i = PIN_SPI5_MISO, s5o = PIN_SPI5_MOSI;
        static const pin scl = PIN_I2C_SCL, sda = PIN_I2C_SDA;
        CHECK(sig_ok(SIGN(SPI, BOARD_SD_SPI, SCK), sck));
        CHECK(sig_ok(SIGN(SPI, BOARD_SD_SPI, MISO), miso));
        CHECK(sig_ok(SIGN(SPI, BOARD_SD_SPI, MOSI), mosi));
        CHECK(sig_ok(SIGN(CAN, BOARD_CAN, RX), rx));
        CHECK(sig_ok(SIGN(CAN, BOARD_CAN, TX), tx));
        CHECK(sig_ok("CAN2_RX", rx2));
        CHECK(sig_ok("CAN2_TX", tx2));
        CHECK(sig_ok("SPI5_SCK", s5k));
        CHECK(sig_ok("SPI5_MISO", s5i));
        CHECK(sig_ok("SPI5_MOSI", s5o));
        CHECK(sig_ok(SIGN(I2C, BOARD_I2C, SCL), scl));
        CHECK(sig_ok(SIGN(I2C, BOARD_I2C, SDA), sda));
        CHECK(!sig_ok("I2C1_SCL", scl));   /* not the other instance */
        CHECK(!sig_ok("I2C1_SDA", sda));
    }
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
