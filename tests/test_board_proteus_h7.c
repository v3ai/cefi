/* test_board_proteus_h7.c - the Proteus-on-H743 board header: factory tune, pin map, and
 * that every ADC channel number names the pin the Proteus F4 header uses for the same
 * function (the H7's channel numbers differ from the F4's) */
#define BOARD_ADC_MAX 19u
#include "board_check.h"
#include "../src/boards/proteus-h7/board.h"
#include "board_check_post.h"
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
    static const pin knock = PIN_KNOCK;
    int i, j;

    BOARD_CHECK();
    EQ(N_OF(adc), 10);
    EQ(N_OF(adc1), 20);
    EQ(N_OF(adc3), 17);
    for (i = 0; i < 10; i++) {
        CHECK(adc[i] >= 2u && adc[i] < 20u);        /* INP0/INP1 are not GPIO pads */
        CHECK(same_pin(adc1[adc[i]], want[i]));
        for (j = 0; j < N_OF(outs); j++)
            CHECK(!same_pin(adc1[adc[i]], outs[j]));
    }
    /* the knock input is its ADC3 channel's pin */
    CHECK(same_pin(adc3[BOARD_KNOCK_CH], knock));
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
