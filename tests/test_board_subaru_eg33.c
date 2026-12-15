/* test_board_subaru_eg33.c - the Subaru EG33 (F767) board header */
#include "../src/core/ce_engine.h"
#include "board_check7.h"
#include "../src/boards/subaru-eg33/board.h"
#include "board_check7_post.h"

void test_board_subaru_eg33(void)
{
    static ce_cfg c;
    static const board_chip chips[] = BOARD_CHIPS;
    static const pin outs[] = BOARD_OUTS;

    BOARD7_CHECK();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    /* 1k coolant pull-up: 5 V * R / (R + 1000) on the common NTC curve; IAT stands in */
    EQ(c.clt_mv[0], 244);
    EQ(c.clt_mv[7], 1765);
    EQ(c.clt_mv[15], 4921);
    EQ(c.clt_t[13], 0);
    EQ(c.iat_mv[7], 1765);
    {
        static const unsigned char ch_[] = BOARD_ADC_CH;
        EQ(ch_[CE_AN_IAT], ch_[CE_AN_CLT]);
        /* the MAF (PA3, channel 3) is on AUX3, the only slot the core reads it from */
        EQ(ch_[CE_AN_AUX3], 3);
        EQ(ch_[CE_AN_AUX1], 1);
        EQ(ch_[CE_AN_AUX2], 2);
    }
    EQ(N7(outs), 23);
    EQ(N7(chips), 4);
    EQ(c.cylinders, 6);
    EQ(c.displacement_cc, 3300);
    EQ(c.firing_order[1], 6);
    EQ(c.inj_pin[7], 8);
    EQ(c.ign_pin[7], 16);
    EQ(c.pin_fan, 17);
    EQ(c.pin_tach, 18);
    EQ(c.pin_fp, 19);
    EQ(c.pin_ac, 23);
    /* TLE6240 outputs have no MCU pin */
    EQ(outs[16].port, 0);
    EQ(outs[22].port, 0);
    /* rusEFI: the camshaft is trigger #1 */
    {
        static const pin cr = PIN_CRANK, cm = PIN_CAM;
        EQ(cr.bit, 12);
        EQ(cm.bit, 10);
    }
    /* chip selects: MC33810 PF1 / PF2 on SPI5, TLE6240 PE15 and MC33972 PE10 on SPI4 */
    EQ(chips[0].spi, 5);
    EQ(chips[2].spi, 4);
    EQ(chips[2].cs.bit, 15);
    EQ(chips[3].kind, CHIP_MC33972);
}
