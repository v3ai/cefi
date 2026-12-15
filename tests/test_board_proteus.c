/* test_board_proteus.c - the Proteus (F4) board header: factory tune and pin map, against
 * rusEFI's proteus_meta.h (PROTEUS_LS_n, PROTEUS_IGN_n, PROTEUS_HS_n, PROTEUS_DIGITAL_n, ADC
 * channels), proteus/board_configuration.cpp and proteus/knock_config.h at 4185dc5. */
#include "board_check.h"
#include "ce_icu.h"
#include "../src/boards/proteus-f4/board.h"
/* the engine presets refused on this board (board_check_post.h): the BMW M73s: twelve injectors on outputs 1-12, where the board has its fuel pump, fan and main relay (rusEFI's M73 presets move those pins, cefi's presets set no pins) */
#define BOARD_ETYPE_REFUSED { 1, 7, 8, 40, 63, 77, 90, 98 }
#include "board_check_post.h"
#include "ce_etype.h"

/* the board's part of the tune without a car, as ce_etype_apply gets it in the firmware */
static void board_only(ce_cfg *b)
{
    BOARD_TUNE_BOARD(b);
}

void test_board_proteus(void)
{
    BOARD_CHECK();
    {
        static const pin outs[] = BOARD_OUTS;
        static const pin ls[16] = {      /* PROTEUS_LS_1..16 */
            { GPIOD, 7 }, { GPIOG, 9 }, { GPIOG, 10 }, { GPIOG, 11 }, { GPIOG, 12 }, { GPIOG, 13 },
            { GPIOG, 14 }, { GPIOB, 4 }, { GPIOB, 5 }, { GPIOB, 6 }, { GPIOB, 7 }, { GPIOB, 8 },
            { GPIOB, 9 }, { GPIOE, 0 }, { GPIOE, 1 }, { GPIOE, 2 } };
        static const pin ign[12] = {     /* PROTEUS_IGN_1..12 */
            { GPIOD, 4 }, { GPIOD, 3 }, { GPIOC, 9 }, { GPIOC, 8 }, { GPIOC, 7 }, { GPIOG, 8 },
            { GPIOG, 7 }, { GPIOG, 6 }, { GPIOG, 5 }, { GPIOG, 4 }, { GPIOG, 3 }, { GPIOG, 2 } };
        static const pin hs[4] = {       /* PROTEUS_HS_1..4 */
            { GPIOA, 9 }, { GPIOA, 8 }, { GPIOD, 15 }, { GPIOD, 14 } };
        static const unsigned char adc[10] = {   /* vbat PA7 (EFI_ADC_7), tps AV2 11, map AV1 10, clt AT3 8,
                                                    iat AT2 15, afr AV10 5, AV3 12, AV4 13, AV5 0 */
            7, 7, 11, 10, 8, 15, 5, 12, 13, 0 };
        static const unsigned char got[10] = BOARD_ADC_CH;
        static const pin p_crank = PIN_CRANK, p_cam = PIN_CAM, p_vss = PIN_VSS, p_flex = PIN_FLEX;
        static const pin x_crank = { GPIOC, 6 }, x_cam = { GPIOE, 11 }, x_vss = { GPIOE, 12 };
        static const pin x_flex = { GPIOE, 13 };
        static const pin knock = PIN_KNOCK;
        static const pin x_knock = { GPIOF, 4 };
        static ce_cfg c;
        int i;

        /* the factory tune puts cylinder n on low side n and ignition n */
        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        for (i = 0; i < 16; i++)
            CHECK(same_pin(outs[i], ls[i]));
        for (i = 0; i < 12; i++)
            CHECK(same_pin(outs[16 + i], ign[i]));
        for (i = 0; i < 4; i++)
            CHECK(same_pin(outs[28 + i], hs[i]));
        for (i = 0; i < 12; i++) {
            EQ(c.inj_pin[i], i + 1);
            EQ(c.ign_pin[i], 17 + i);
        }
        EQ(c.ign_pin[11], 28);
        /* proteus_boardDefaultConfiguration: fuel pump LS10, fan LS11, main relay LS12 */
        CHECK(same_pin(outs[c.pin_fp - 1], ls[9]));
        CHECK(same_pin(outs[c.pin_fan - 1], ls[10]));
        CHECK(same_pin(outs[c.pin_mainrly - 1], ls[11]));
        EQ(c.pin_mainrly, 12);
        EQ(c.clt_bias_resistor, BOARD_NTC_PULLUP);
        EQ(c.iat_bias_resistor, BOARD_NTC_PULLUP);
        /* setupVbatt: vbattDividerCoeff 92 / 10; enableSoftwareKnock */
        EQ(c.vbat_div, 9200);
        EQ(c.knock_on, 1);
        FLT_EQ(c.adcVcc, 3.3f);       /* proteus board configuration */
        for (i = 0; i < 10; i++)
            EQ(got[i], adc[i]);
        /* PROTEUS_DIGITAL_1 (the default trigger input), 2, 3, 5; knock ADC3_IN14 = PF4 */
        CHECK(same_pin(p_crank, x_crank));
        CHECK(same_pin(p_cam, x_cam));
        CHECK(same_pin(p_vss, x_vss));
        CHECK(same_pin(p_flex, x_flex));
        CHECK(same_pin(knock, x_knock));
        EQ(BOARD_KNOCK_CH, 14);

        /* proteus_boardDefaultConfiguration sets enableSoftwareKnock; engine types that do not
           set it (BMW M52, Miata NA6, Toyota 1NZ) leave it on */
        CHECK(ce_etype_apply(&c, 22, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.knock_on, 1);
        CHECK(ce_etype_apply(&c, 34, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.knock_on, 1);
        CHECK(ce_etype_apply(&c, 13, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.knock_on, 1);
        EQ(c.vbat_div, 9200);

        /* Proteus forces 2700 ohm (PROTEUS_DEFAULT_AT_PULLUP): type 46's setDodgeSensor 10000 ohm
           pull-up is not used, its curve runs with 2700 */
        CHECK(ce_etype_apply(&c, 46, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(BOARD_NTC_PULLUP, 2700);
        EQ(c.clt_mv[0], 330);
        EQ(c.clt_t[10], 300);
        EQ(c.clt_mv[10], 3683);
        {
            /* both digital inputs could use timer capture: PC6 TIM3_CH1, PE11 TIM1_CH2 */
            ce_icu_set s;
            ce_icu_pin ip;
            ce_icu_set_init(&s, 0x773Eu);
            s.used[2] = 3u;
            EQ(ce_icu_alloc(&s, 2u, 6u, &ip), 0);
            EQ(ip.timer, 3);
            EQ(ce_icu_alloc(&s, 4u, 11u, &ip), 0);
            EQ(ip.timer, 1);
            EQ(ip.chan, 2);
        }
    }
}
