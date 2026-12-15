/* test_board_hellen81.c - the Hellen81 (STM32H743) board header: factory tune (rusEFI's
 * hellen81_boardDefaultConfiguration), the 30 outputs on the pins of main.yaml, every
 * ADC channel number on the pin hellen_meta.h names, SD on SPI2 and CAN1 on pins that carry
 * those signals, the stepper H-bridge pins as wiring data, LEDs */
#define BOARD_ADC_MAX 19u
#include "board_check.h"
#include "ce_math.h"
#include "../src/boards/hellen81/board.h"
#include "board_check_post.h"
#include "board_check_wiring.h"
#include "../src/plat/stm32h7/adc_pin.h"

void test_board_hellen81(void)
{
    static const pin adc1[] = H743_ADC1_PINS;
    static const pin outs[] = BOARD_OUTS;
    /* hellen_meta.h: VBATT EFI_ADC_5 = PA5, TPS EFI_ADC_4 = PA4, MAP1 EFI_ADC_10 = PC0, CLT
       EFI_ADC_12 = PC2, IAT EFI_ADC_13 = PC3, AFR EFI_ADC_0 = PA0, MAP2 PC1, MAP3 PA2, PPS PA3 */
    static const pin want[10] = {
        { GPIOA, 5 }, { GPIOA, 5 }, { GPIOA, 4 }, { GPIOC, 0 }, { GPIOC, 2 },
        { GPIOC, 3 }, { GPIOA, 0 }, { GPIOC, 1 }, { GPIOA, 2 }, { GPIOA, 3 }
    };
    static const unsigned char adc[] = BOARD_ADC_CH;
    /* the 30 outputs against hellen81/board_configuration.cpp and connectors/main.yaml */
    static const pin mm[30] = {
        { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 },        /* INJ1..4 */
        { GPIOD, 9 }, { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 },       /* INJ5..8 */
        { GPIOI, 8 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 },          /* IGN1..4 */
        { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 9 }, { GPIOE, 6 },          /* IGN5..8 */
        { GPIOG, 2 }, { GPIOD, 12 }, { GPIOI, 2 }, { GPIOD, 14 },        /* pump fan main tach */
        { GPIOH, 15 }, { GPIOG, 4 }, { GPIOD, 15 }, { GPIOG, 3 }, { GPIOA, 9 },
        { GPIOH, 14 }, { GPIOI, 1 }, { GPIOI, 0 }, { GPIOD, 13 }, { GPIOH, 13 }
    };
    static const pin step[4] = { { GPIOC, 6 }, { GPIOC, 7 }, { GPIOC, 8 }, { GPIOC, 9 } };
    static const pin sck = PIN_SD_SCK, miso = PIN_SD_MISO, mosi = PIN_SD_MOSI;
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX;
    static const pin crank = PIN_CRANK, cam = PIN_CAM, vss = PIN_VSS;
    static const pin lc = PIN_LED_COMM, lw = PIN_LED_WARN, le = PIN_LED_ERR;
    static const pin wiring[] = BOARD_WIRING_PINS;
    int i, j;

    BOARD_CHECK();
    BOARD_WIRING_CHECK();
    BOARD_EXTI_CHECK();
    EQ(N_OF(outs), 30);
    EQ(N_OF(adc), 10);
    for (i = 0; i < 30; i++)
        CHECK(same_pin(outs[i], mm[i]));
    for (i = 0; i < 10; i++) {
        CHECK(adc[i] >= 2u && adc[i] < 20u);
        CHECK(same_pin(adc1[adc[i]], want[i]));
        for (j = 0; j < N_OF(outs); j++)
            CHECK(!same_pin(adc1[adc[i]], outs[j]));
    }
    /* trigger B1, cam A6, VSS F11 */
    CHECK(crank.port == GPIOB && crank.bit == 1u);
    CHECK(cam.port == GPIOA && cam.bit == 6u);
    CHECK(vss.port == GPIOF && vss.bit == 11u);
    /* SD card on SPI2 (H_SPI2_*), CAN1 on D0/D1 */
    EQ(BOARD_SD_SPI, 2);
    CHECK(sig_ok(SIGN(SPI, BOARD_SD_SPI, SCK), sck));
    CHECK(sig_ok(SIGN(SPI, BOARD_SD_SPI, MISO), miso));
    CHECK(sig_ok(SIGN(SPI, BOARD_SD_SPI, MOSI), mosi));
    CHECK(!sig_ok("SPI3_SCK", sck));
    EQ(BOARD_CAN, 1);
    CHECK(sig_ok(SIGN(CAN, BOARD_CAN, RX), rx));
    CHECK(sig_ok(SIGN(CAN, BOARD_CAN, TX), tx));
    /* LEDs H10 comms, H11 warning, H8 error, no running LED, inverted */
    CHECK(lc.port == GPIOH && lc.bit == 10u);
    CHECK(lw.port == GPIOH && lw.bit == 11u);
    CHECK(le.port == GPIOH && le.bit == 8u);
#ifdef PIN_LED_RUN
    CHECK(0);
#endif
#if !defined(BOARD_LEDS_INVERTED) || !BOARD_LEDS_INVERTED
    CHECK(0);
#endif
    /* the H-bridge idle stepper pins are wiring data, on no output */
    EQ(N_OF(wiring), 4);
    for (i = 0; i < 4; i++) {
        CHECK(same_pin(wiring[i], step[i]));
        for (j = 0; j < N_OF(outs); j++)
            CHECK(!same_pin(step[i], outs[j]));
    }
    /* the H743 has the knock input on ADC3; rusEFI names none for this board */
#ifdef PIN_KNOCK
    CHECK(0);
#endif
    {
        static ce_cfg c;
        static const int mv[16] = { 54, 83, 117, 170, 221, 291, 387, 520, 703, 954, 1290,
                                    1725, 2255, 2847, 3965, 4649 };
        int k;

        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        for (k = 0; k < 16; k++) {
            EQ(c.clt_mv[k], mv[k]);
            EQ(c.iat_mv[k], mv[k]);
        }
        for (k = 0; k < 4; k++) {
            EQ(c.inj_pin[k], 1 + k);
            EQ(c.ign_pin[k], 9 + k);
        }
        for (k = 4; k < 12; k++) {              /* rusEFI assigns injectionPins[0..3] and ignitionPins[0..3] only */
            EQ(c.inj_pin[k], 0);
            EQ(c.ign_pin[k], 0);
        }
        EQ(c.pin_fp, 17);
        EQ(c.pin_fan, 18);
        EQ(c.pin_mainrly, 19);
        EQ(c.pin_tach, 20);
        EQ(c.an_div, 2000);
        EQ(c.vbat_div, 5853);
        CHECK(ce_cfg_check(&c) == 0);
    }
}
