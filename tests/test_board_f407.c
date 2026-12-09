/* test_board_f407.c - the f407-discovery board header (rusEFI's Frankenso-wired
 * STM32F4DISCOVERY): factory tune and pin map */
#include "board_check.h"
#include "ce_engine.h"
#include "ce_icu.h"
#include "../src/boards/f407-discovery/board.h"
#include "board_check_post.h"

void test_board_f407(void)
{
    static const pin outs[] = BOARD_OUTS;
    static ce_cfg c;

    BOARD_CHECK();
    EQ(N_OF(outs), 12);
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    /* rusEFI setFrankensoConfiguration: injectors PB9, PE2, PB8, PB7; coils PE14, PC7,
       PC9, PE10; idle PC13, pump PE4, main relay PD7, fan PE5 */
    EQ(c.inj_pin[0], 1);
    EQ(c.inj_pin[3], 4);
    EQ(c.ign_pin[0], 5);
    EQ(c.ign_pin[3], 8);
    CHECK(same_pin(outs[c.inj_pin[0] - 1], outs[0]) && outs[0].port == GPIOB && outs[0].bit == 9u);
    CHECK(outs[1].port == GPIOE && outs[1].bit == 2u);
    CHECK(outs[3].port == GPIOB && outs[3].bit == 7u);
    CHECK(outs[4].port == GPIOE && outs[4].bit == 14u);
    CHECK(outs[7].port == GPIOE && outs[7].bit == 10u);
    EQ(c.pin_iacv, 9);
    CHECK(outs[c.pin_iacv - 1].port == GPIOC && outs[c.pin_iacv - 1].bit == 13u);
    CHECK(outs[c.pin_fp - 1].port == GPIOE && outs[c.pin_fp - 1].bit == 4u);
    CHECK(outs[c.pin_mainrly - 1].port == GPIOD && outs[c.pin_mainrly - 1].bit == 7u);
    CHECK(outs[c.pin_fan - 1].port == GPIOE && outs[c.pin_fan - 1].bit == 5u);
    EQ(c.vbat_div, 8600);
    {
        /* BOARD_TRIG_ICU: the crank pin PC6 has a timer channel (TIM3 CH1) */
        ce_icu_set s;
        ce_icu_pin ip;
        CHECK(BOARD_TRIG_ICU == 1);
        ce_icu_set_init(&s, 0x773Eu);
        s.used[2] = 3u;
        EQ(ce_icu_alloc(&s, 2u, 6u, &ip), 0);
        EQ(ip.timer, 3);
    }
    EQ(c.pin_tach, 0);
    {
        /* rusEFI DEFAULT_FRANKENSO: VBAT IN14, TPS IN2, MAP IN0, CLT IN12, IAT IN11, AFR IN13 */
        static const int adc[] = BOARD_ADC_CH;
        EQ(N_OF(adc), 10);
        EQ(adc[CE_AN_VBAT], 14);
        EQ(adc[CE_AN_TPS], 2);
        EQ(adc[CE_AN_MAP], 0);
        EQ(adc[CE_AN_CLT], 12);
        EQ(adc[CE_AN_IAT], 11);
        EQ(adc[CE_AN_AFR], 13);
    }
}
