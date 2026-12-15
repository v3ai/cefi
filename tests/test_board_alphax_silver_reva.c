/* test_board_alphax_silver_reva.c - the alphaX Silver rev A board (two TLE9104): factory tune,
 * pin map, chip wiring, the pins driven from reset. Expected values: rusEFI
 * hellen/alphax-silver-revA/board_configuration.cpp (setInjectorPins: TLE9104_0_OUT_0..3 in
 * order; two tle9104_cfg[] entries; Hall pull-ups on MM100_OUT_PWM3..6), resolved through
 * hellen_mm100_meta.h by hand. */
#include "board_check.h"
#include "../src/boards/alphax-silver-reva/board.h"
#include "board_check_post.h"
#include "board_check_smart.h"

static int sil_ch(const board_smart_out *sm, int n, int slot)
{
    int i;
    for (i = 0; i < n; i++)
        if (sm[i].slot == slot)
            return sm[i].inst * 4 + sm[i].ch;
    return -1;
}

void test_board_alphax_silver_reva(void)
{
    static const pin outs[] = BOARD_OUTS;
    static const board_smart_out sm[] = BOARD_SMART_OUTS;
    static const board_chip chips[] = BOARD_CHIPS;
    static const pin shigh[] = BOARD_SAFE_HIGH;
    static const pin ihigh[] = BOARD_INIT_HIGH;
    static const pin slow[] = BOARD_SAFE_LOW;
    static ce_cfg c;
    int k;

    BOARD_CHECK();
    BOARD_CHECK_WIRING();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    BOARD_CHECK_CONTROLS(&c);
    BOARD_CHECK_CONTROLS_PRESETS(&c);
    EQ(CE_B(&c, boardUseTempPullUp), 1);
    EQ(CE_B(&c, boardSelTachPullUp), 0);
    /* the TLE9104's inputs turn the output on when low (tle9104.cpp writePad), and its channels count from 0 */
    for (k = 0; k < N_OF(sm); k++) {
        CHECK(CHIP_LOW_ON(sm[k].kind));
        CHECK(!CHIP_LSB_FIRST(sm[k].kind));
        EQ(CHIP_PIN(sm[k].kind, sm[k].ch), sm[k].ch);
    }
    EQ(c.inj_mode, CE_INJ_SEQ);
    EQ(N_OF(outs), 12);
    /* injectionPins = TLE9104_0_OUT_0, OUT_1, OUT_2, OUT_3: direct pins D3, A9, D11, D10 */
    for (k = 0; k < 4; k++)
        EQ(sil_ch(sm, N_OF(sm), c.inj_pin[k]), k);
    EQ(outs[c.inj_pin[0] - 1].port, GPIOD);
    EQ(outs[c.inj_pin[0] - 1].bit, 3);
    EQ(outs[c.inj_pin[1] - 1].port, GPIOA);
    EQ(outs[c.inj_pin[1] - 1].bit, 9);
    EQ(outs[c.inj_pin[2] - 1].port, GPIOD);
    EQ(outs[c.inj_pin[2] - 1].bit, 11);
    EQ(outs[c.inj_pin[3] - 1].port, GPIOD);
    EQ(outs[c.inj_pin[3] - 1].bit, 10);
    /* ignitionPins = MM100_IGN1..4 = C13 E5 E4 E3 */
    EQ(outs[c.ign_pin[0] - 1].port, GPIOC);
    EQ(outs[c.ign_pin[0] - 1].bit, 13);
    EQ(outs[c.ign_pin[3] - 1].port, GPIOE);
    EQ(outs[c.ign_pin[3] - 1].bit, 3);
    EQ(c.pin_fp, 0);
    EQ(c.pin_fan, 0);
    EQ(c.cylinders, 4);
    /* OUTPUTS list: pump TLE9104_1_OUT_1 (PD15), idle _1_OUT_2 (PD2), fan _1_OUT_3 (PD12), tach
       _1_OUT_0 (PA8) */
    EQ(sil_ch(sm, N_OF(sm), 9), 5);
    EQ(outs[8].bit, 15);
    EQ(sil_ch(sm, N_OF(sm), 10), 6);
    EQ(outs[9].bit, 2);
    EQ(sil_ch(sm, N_OF(sm), 11), 4);
    EQ(outs[10].port, GPIOA);
    EQ(outs[10].bit, 8);
    EQ(sil_ch(sm, N_OF(sm), 12), 7);
    EQ(outs[11].port, GPIOD);
    EQ(outs[11].bit, 12);
    /* two chips on SPI3, selects A15 and B12 */
    EQ(N_OF(chips), 2);
    EQ(chips[0].cs.port, GPIOA);
    EQ(chips[0].cs.bit, 15);
    EQ(chips[1].cs.port, GPIOB);
    EQ(chips[1].cs.bit, 12);
    for (k = 0; k < 2; k++) {
        EQ(chips[k].kind, CHIP_TLE9104);
        EQ(chips[k].spi, 3);
        EQ(chips[k].en.bit, 15);
        EQ(chips[k].rst.bit, 14);
    }
    EQ(N_OF(shigh), 3);
    EQ(shigh[2].port, GPIOB);        /* accelerometer CS2 */
    EQ(shigh[2].bit, 7);
    /* temp pull-up PE6 high (boardUseTempPullUp); the tach select PD13 and Hall 1..4 pull-ups
       PC7 PC8 PC9 PD14 (MM100_OUT_PWM3..6) off */
    EQ(N_OF(ihigh), 3);
    EQ(ihigh[0].port, GPIOE);
    EQ(ihigh[0].bit, 6);
    EQ(N_OF(slow), 5);
    EQ(slow[1].port, GPIOC);
    EQ(slow[1].bit, 7);
    EQ(slow[4].port, GPIOD);
    EQ(slow[4].bit, 14);
    EQ(BOARD_STATIC_ID, 0xF000u + 53u);
}
