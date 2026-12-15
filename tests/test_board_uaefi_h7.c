/* test_board_uaefi_h7.c - the uaEFI H723 board header (Hellen MM100 module pins): factory
 * tune (rusEFI's uaEFI defaults), pin map, every ADC channel number on the pin the MM100
 * names for the function, the SD card / CAN / SPI3 / I2C pins on pins that carry those
 * signals, the wiring data of the ETB bridges, and the H723 restrictions (no PIN_KNOCK) */
#define BOARD_ADC_MAX 19u
#include "board_check.h"
#include "ce_math.h"
#include "../src/boards/uaefi-h7/board.h"
#include "board_check_post.h"
#include "board_check_wiring.h"
#include "../src/plat/stm32h7/adc_pin.h"

void test_board_uaefi_h7(void)
{
    static const pin adc1[] = H743_ADC1_PINS;
    static const pin outs[] = BOARD_OUTS;
    /* hellen_mm100_meta.h: VBAT PA5 (MM100_IN_VBATT = EFI_ADC_5), TPS PA4, MAP1 PC0, CLT PC2,
       IAT PC3, O2S PA0, AUX1 PB0, AUX2 PC4, AUX3 PA7 */
    static const pin want[10] = {
        { GPIOA, 5 }, { GPIOA, 5 }, { GPIOA, 4 }, { GPIOC, 0 }, { GPIOC, 2 },
        { GPIOC, 3 }, { GPIOA, 0 }, { GPIOB, 0 }, { GPIOC, 4 }, { GPIOA, 7 }
    };
    static const unsigned char adc[] = BOARD_ADC_CH;
    /* the MM100 pins of the outputs, by the tune's number (uaefi/connectors/B.yaml) */
    static const pin out_inj1 = { GPIOD, 3 }, out_inj8 = { GPIOD, 12 };
    static const pin out_pwm2 = { GPIOC, 6 }, out_ign1 = { GPIOC, 13 };
    static const pin out_ign7 = { GPIOB, 9 }, out_ign8 = { GPIOE, 6 };
    static const pin sck = PIN_SD_SCK, miso = PIN_SD_MISO, mosi = PIN_SD_MOSI;
    static const pin rx = PIN_CAN_RX, tx = PIN_CAN_TX, rx2 = PIN_CAN2_RX, tx2 = PIN_CAN2_TX;
    static const pin rx3 = PIN_CAN3_RX, tx3 = PIN_CAN3_TX;
    static const pin s3k = PIN_SPI3_SCK, s3i = PIN_SPI3_MISO;
    static const pin scl = PIN_I2C_SCL, sda = PIN_I2C_SDA;
    static const pin pwr = PIN_PWR_EN, acs = PIN_ACC_CS, sdcs = PIN_SD_CS;
    static const pin safe_hi[] = BOARD_SAFE_HIGH;
    int i, j;

    BOARD_CHECK();
    BOARD_WIRING_CHECK();
    BOARD_EXTI_CHECK();
    EQ(N_OF(outs), 18);
    EQ(N_OF(adc), 10);
    for (i = 0; i < 10; i++) {
        CHECK(adc[i] >= 2u && adc[i] < 20u);
        CHECK(same_pin(adc1[adc[i]], want[i]));
        for (j = 0; j < N_OF(outs); j++)
            CHECK(!same_pin(adc1[adc[i]], outs[j]));
    }
    CHECK(same_pin(outs[0], out_inj1));
    CHECK(same_pin(outs[7], out_inj8));
    CHECK(same_pin(outs[9], out_pwm2));
    CHECK(same_pin(outs[10], out_ign1));
    CHECK(same_pin(outs[16], out_ign7));
    CHECK(same_pin(outs[17], out_ign8));
    /* all 18 outputs against hellen_mm100_meta.h (MM100_INJ1..8, OUT_PWM1..2, IGN1..8) and
       the connector B pins of uaefi/connectors/B.yaml (B6 B5 B4 B3 B2 B1 B7 B18 | B17 B16 |
       B15 B14 B12 B11 B13 B10 B9 B8) */
    {
        static const pin mm100[18] = {
            { GPIOD, 3 }, { GPIOA, 9 }, { GPIOD, 11 }, { GPIOD, 10 },    /* INJ1..4 */
            { GPIOD, 2 }, { GPIOA, 8 }, { GPIOD, 15 }, { GPIOD, 12 },    /* INJ5..8 */
            { GPIOD, 13 }, { GPIOC, 6 },                                 /* OUT_PWM1, OUT_PWM2 */
            { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 },     /* IGN1..4 */
            { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 9 }, { GPIOE, 6 }       /* IGN5..8 */
        };
        static const char *const name[18] = {
            "INJ1", "INJ2", "INJ3", "INJ4", "INJ5", "INJ6", "INJ7", "INJ8", "OUT_PWM1",
            "OUT_PWM2", "IGN1", "IGN2", "IGN3", "IGN4", "IGN5", "IGN6", "IGN7", "IGN8"
        };
        static const unsigned char bpin[18] = {
            6, 5, 4, 3, 2, 1, 7, 18, 17, 16, 15, 14, 12, 11, 13, 10, 9, 8
        };
        for (i = 0; i < 18; i++) {
            if (!same_pin(outs[i], mm100[i]))
                printf("  uaefi-h7: output %d (%s, connector B%u) is on the wrong pin\n",
                       i + 1, name[i], (unsigned)bpin[i]);
            CHECK(same_pin(outs[i], mm100[i]));
        }
        /* every connector B pin is used once */
        for (i = 0; i < 18; i++)
            for (j = i + 1; j < 18; j++)
                CHECK(bpin[i] != bpin[j]);
    }
    /* USART2 by silicon function: PD5 TX, PD6 RX (rusEFI's setHellenUart2 has them swapped) */
    {
        static const pin u2rx = PIN_UART2_RX, u2tx = PIN_UART2_TX;
        CHECK(sig_ok("USART2_TX", u2tx));
        CHECK(sig_ok("USART2_RX", u2rx));
        CHECK(!sig_ok("USART2_TX", u2rx));
    }
    /* sensors: the factory tune's CLT / IAT is rusEFI's setCommonNTCSensor behind a 4.7k
       pull-up to 5 V (HELLEN_DEFAULT_AT_PULLUP), TPS 0.5 .. 3.25 V (setTPS1Calibration) */
    {
        static ce_cfg c;
        /* rusEFI's calibration points -20 C 18000 ohm, 23.8889 C 2100 ohm, 120 C 100 ohm,
           mV = 5000 R / (R + 4700) (ResistanceFunc inverted): 3965, 1544, 104; the 16-point
           table is on cefi's default grid (150 130 115 100 90 .. 0 -20 -40 C), so between its
           points the curve is a straight line */
        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        /* every grid point: rusEFI's ThermistorFunc (Steinhart-Hart from the three points
           above, float) then ResistanceFunc, V = 5000 R / (R + 4700), in mV rounded; computed
           independently of the committed table and checked here at 150 .. -40 C (221.495 mV at 90 C: committed as 221) */
        {
            static const int mv[16] = { 54, 83, 117, 170, 221, 291, 387, 520, 703, 954, 1290,
                                        1725, 2255, 2847, 3965, 4649 };
            int k;
            for (k = 0; k < 16; k++) {
                EQ(c.clt_mv[k], mv[k]);
                EQ(c.iat_mv[k], mv[k]);
            }
        }
        EQ(c.tps_v0, 500);
        EQ(c.tps_v1, 3250);
        EQ(ce_interp1(c.clt_mv, c.clt_t, 16, 3965), -200);        /* -20 C: a grid point */
        NEAR(ce_interp1(c.clt_mv, c.clt_t, 16, 1544), 239, 5);    /* 23.8889 C */
        NEAR(ce_interp1(c.iat_mv, c.iat_t, 16, 104), 1200, 10);   /* 120 C */
        /* 20 C is 2476 ohm in rusEFI's float Steinhart-Hart: 1725 mV, a grid point */
        EQ(ce_interp1(c.iat_mv, c.iat_t, 16, 1725), 200);
        EQ(ce_interp1(c.clt_mv, c.clt_t, 16, 2500), ce_interp1(c.iat_mv, c.iat_t, 16, 2500));
        CHECK(c.clt_mv[0] >= 50 && c.clt_mv[15] <= 4900);         /* inside the sensor's valid window */
        CHECK(ce_cfg_check(&c) == 0);
    }
    /* SD card on SPI1, CAN1..3, SPI3 (EGT, no MOSI) and the I2C pins carry their signals */
    CHECK(sig_ok(SIGN(SPI, BOARD_SD_SPI, SCK), sck));
    CHECK(sig_ok(SIGN(SPI, BOARD_SD_SPI, MISO), miso));
    CHECK(sig_ok(SIGN(SPI, BOARD_SD_SPI, MOSI), mosi));
    EQ(BOARD_SD_SPI, 1);
    CHECK(sig_ok(SIGN(CAN, BOARD_CAN, RX), rx));
    CHECK(sig_ok(SIGN(CAN, BOARD_CAN, TX), tx));
    CHECK(sig_ok("CAN2_RX", rx2));
    CHECK(sig_ok("CAN2_TX", tx2));
    CHECK(sig_ok("CAN3_RX", rx3));
    CHECK(sig_ok("CAN3_TX", tx3));
    CHECK(sig_ok("SPI3_SCK", s3k));
    CHECK(sig_ok("SPI3_MISO", s3i));
    CHECK(sig_ok(SIGN(I2C, BOARD_I2C, SCL), scl));
    CHECK(sig_ok(SIGN(I2C, BOARD_I2C, SDA), sda));
    /* the table lookup itself: a pin of another signal or an unknown name is refused */
    CHECK(!sig_ok("SPI1_SCK", miso));
    CHECK(!sig_ok("CAN1_RX", tx));
    CHECK(!sig_ok("NO_SUCH_SIGNAL", sck));
    /* CAN3 shares its pins with INJ8 and OUT_PWM1 (rusEFI: MM100_CAN3 = D12/D13) */
    CHECK(same_pin(rx3, out_inj8));
    /* the shared-SPI accelerometer's chip select is held high, the power enable is its own pin */
    EQ(N_OF(safe_hi), 1);
    CHECK(same_pin(safe_hi[0], acs));
    CHECK(!same_pin(pwr, acs) && !same_pin(sdcs, acs));
    /* the H723's ADC3 is not the H743's: no knock input (board_cfg.h refuses one) */
#ifdef PIN_KNOCK
    CHECK(0);
#endif
    CHECK(BOARD_HSE_HZ == 20000000u);
#ifndef BOARD_HSE_FIXED
    CHECK(0);
#endif
#if !defined(BOARD_LEDS_INVERTED) || !BOARD_LEDS_INVERTED
    CHECK(0);
#endif
    {
        static ce_cfg c;
        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        EQ(c.inj_pin[0], 1);
        EQ(c.inj_pin[5], 6);
        EQ(c.inj_pin[6], 0);
        EQ(c.ign_pin[0], 11);
        EQ(c.ign_pin[5], 16);
        EQ(c.ign_pin[6], 0);
        EQ(c.pin_fp, 10);
        EQ(c.pin_mainrly, 17);
        EQ(c.pin_fan, 18);
        EQ(c.an_div, 2000);
        EQ(c.vbat_div, 5853);
    }
}
