/* test_board_alphax_silver.c - the alphaX Silver board (three TLE9104): factory tune, pin
 * map, chip wiring, the pins driven from reset. Expected values: rusEFI
 * hellen/alphax-silver/board_configuration.cpp (setInjectorPins: TLE9104_0_OUT_0, _2, _1, _3;
 * setIgnitionPins: MM100_IGN1..4; the three tle9104_cfg[] entries; board-switched pull-ups),
 * resolved through hellen_mm100_meta.h by hand. */
#include "board_check.h"
#include "../src/boards/alphax-silver/board.h"
#include "board_check_post.h"
#include "board_check_smart.h"

/* the TLE9104 channel a tune output slot is, as (inst * 4 + channel); -1 = not a chip channel */
static int sil_ch(const board_smart_out *sm, int n, int slot)
{
    int i;
    for (i = 0; i < n; i++)
        if (sm[i].slot == slot)
            return sm[i].inst * 4 + sm[i].ch;
    return -1;
}

void test_board_alphax_silver(void)
{
    static const pin outs[] = BOARD_OUTS;
    static const board_smart_out sm[] = BOARD_SMART_OUTS;
    static const board_chip chips[] = BOARD_CHIPS;
    static const pin shigh[] = BOARD_SAFE_HIGH;
    static const pin ihigh[] = BOARD_INIT_HIGH;
    static const pin slow[] = BOARD_SAFE_LOW;
    static const pin p_crank = PIN_CRANK, p_cam = PIN_CAM, p_pwr = PIN_PWR_EN;
    static const pin x_crank = { GPIOB, 1 }, x_pwr = { GPIOE, 10 };
    static const p_s16 ntc[16] = HELLEN_NTC_MV_4700;
    static const unsigned char adc[] = BOARD_ADC_CH;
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
    EQ(N_OF(outs), 14);
    /* injectionPins = TLE9104_0_OUT_0, OUT_2, OUT_1, OUT_3 */
    EQ(sil_ch(sm, N_OF(sm), c.inj_pin[0]), 0);
    EQ(sil_ch(sm, N_OF(sm), c.inj_pin[1]), 2);
    EQ(sil_ch(sm, N_OF(sm), c.inj_pin[2]), 1);
    EQ(sil_ch(sm, N_OF(sm), c.inj_pin[3]), 3);
    /* their direct pins: INJ1 D3, INJ2 A9, INJ3 D11, INJ4 D10 */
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
    EQ(outs[c.ign_pin[1] - 1].port, GPIOE);
    EQ(outs[c.ign_pin[1] - 1].bit, 5);
    EQ(outs[c.ign_pin[2] - 1].port, GPIOE);
    EQ(outs[c.ign_pin[2] - 1].bit, 4);
    EQ(outs[c.ign_pin[3] - 1].port, GPIOE);
    EQ(outs[c.ign_pin[3] - 1].bit, 3);
    EQ(c.inj_pin[4], 0);
    EQ(c.ign_pin[4], 0);
    /* no other job is assigned by the board */
    EQ(c.pin_iacv, 0);
    EQ(c.pin_vvt, 0);
    EQ(c.pin_boost, 0);
    EQ(c.pin_alt, 0);
    EQ(c.pin_fp, 0);
    EQ(c.pin_mainrly, 0);
    EQ(c.pin_fan, 0);
    EQ(c.pin_tach, 0);
    /* setInline4: 4 cylinders, firing order 1-3-4-2 */
    EQ(c.cylinders, 4);
    EQ(c.firing_order[0], 1);
    EQ(c.firing_order[1], 3);
    EQ(c.firing_order[2], 4);
    EQ(c.firing_order[3], 2);
    /* OUTPUTS list of the connector: pump TLE9104_1_OUT_1 (PD15), idle _1_OUT_2 (PD2), tach _1_OUT_0
       (PA8), aux X4 VVT1 _2_OUT_0 (PD12), X3 VVT2 _2_OUT_1 (PD14), X2 boost _2_OUT_3 (PA10) */
    EQ(sil_ch(sm, N_OF(sm), 9), 5);
    EQ(outs[8].port, GPIOD);
    EQ(outs[8].bit, 15);
    EQ(sil_ch(sm, N_OF(sm), 10), 6);
    EQ(outs[9].port, GPIOD);
    EQ(outs[9].bit, 2);
    EQ(sil_ch(sm, N_OF(sm), 11), 4);
    EQ(outs[10].port, GPIOA);
    EQ(outs[10].bit, 8);
    EQ(sil_ch(sm, N_OF(sm), 12), 8);
    EQ(outs[11].bit, 12);
    EQ(sil_ch(sm, N_OF(sm), 13), 9);
    EQ(outs[12].bit, 14);
    EQ(sil_ch(sm, N_OF(sm), 14), 11);
    EQ(outs[13].port, GPIOA);
    EQ(outs[13].bit, 10);
    /* three chips on SPI3, chip selects A15 (INJ), B12 (LS), E1 (LS2); RESN B14 and EN B15 shared */
    EQ(N_OF(chips), 3);
    for (k = 0; k < 3; k++) {
        EQ(chips[k].kind, CHIP_TLE9104);
        EQ(chips[k].inst, k);
        EQ(chips[k].spi, 3);
        EQ(chips[k].en.port, GPIOB);
        EQ(chips[k].en.bit, 15);
        EQ(chips[k].rst.port, GPIOB);
        EQ(chips[k].rst.bit, 14);
    }
    EQ(chips[0].cs.port, GPIOA);
    EQ(chips[0].cs.bit, 15);
    EQ(chips[1].cs.port, GPIOB);
    EQ(chips[1].cs.bit, 12);
    EQ(chips[2].cs.port, GPIOE);
    EQ(chips[2].cs.bit, 1);
    /* chip 1 channel 3 and chip 2 channel 2 are "not used, grounded" */
    CHECK(chips[1].io[3].port == 0UL);
    CHECK(chips[2].io[2].port == 0UL);
    /* held high from reset: the three selects and the accelerometer CS2 (PB7) */
    EQ(N_OF(shigh), 4);
    CHECK(bw_in(shigh, N_OF(shigh), chips[0].cs));
    CHECK(bw_in(shigh, N_OF(shigh), chips[1].cs));
    CHECK(bw_in(shigh, N_OF(shigh), chips[2].cs));
    EQ(shigh[3].port, GPIOB);
    EQ(shigh[3].bit, 7);
    /* boardUseTempPullUp = true: MM100_IGN8 (PE6) high, with RESN / EN; the tach-select and Hall
       pull-ups (PD13 PWM1, IGN5 PE2, IGN6 PB8, IGN7 PB9) are off */
    EQ(N_OF(ihigh), 3);
    EQ(ihigh[0].port, GPIOE);
    EQ(ihigh[0].bit, 6);
    EQ(N_OF(slow), 4);
    EQ(slow[0].port, GPIOD);
    EQ(slow[0].bit, 13);
    EQ(slow[1].port, GPIOE);
    EQ(slow[1].bit, 2);
    EQ(slow[2].port, GPIOB);
    EQ(slow[2].bit, 8);
    EQ(slow[3].port, GPIOB);
    EQ(slow[3].bit, 9);
    /* PWR_EN = H144_GP8 = PE10, high from start-up */
    CHECK(same_pin(p_pwr, x_pwr));
    /* inputs: connector crank VR max9924 = MM100_IN_CRANK (PB1); no cam */
    CHECK(same_pin(p_crank, x_crank));
    CHECK(p_cam.port == 0UL);
    /* analog front end: Hellen dividers, 3.3 V, 4.7k pull-ups; MAP is the on-board H144_IN_MAP2 */
    EQ(c.an_div, 2000);
    EQ(c.vbat_div, 5853);
    FLT_EQ(c.adcVcc, 3.0f);           /* rusEFI's default: no setHellenAnalogDividers on this board */
    EQ(c.vref, 3300);
    EQ(BOARD_NTC_PULLUP, 4700);
    for (k = 0; k < 16; k++) {
        EQ(c.clt_mv[k], ntc[k]);
        EQ(c.iat_mv[k], ntc[k]);
    }
    EQ(adc[0], 5);              /* MM100_IN_VBATT */
    EQ(adc[2], 4);              /* MM100_IN_TPS_ANALOG */
    EQ(adc[3], 11);             /* H144_IN_MAP2 */
    EQ(adc[4], 12);             /* MM100_IN_CLT_ANALOG */
    EQ(adc[5], 13);             /* MM100_IN_IAT_ANALOG */
    EQ(c.map_v1, 4800);         /* MT_MPXH6400 */
    EQ(c.map_p1, 4000);
    /* Hellen LEDs are inverted, SD on SPI1, CAN1 on PD0 / PD1, no software knock pin */
    EQ(BOARD_LEDS_INVERTED, 1);
    EQ(BOARD_SD_SPI, 1);
    EQ(BOARD_CAN, 1);
#ifdef PIN_KNOCK
    CHECK(0);
#endif
    EQ(BOARD_STATIC_ID, 0xF000u + 53u);
}
