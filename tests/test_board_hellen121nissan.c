/* test_board_hellen121nissan.c - the Hellen 121 Nissan board header: factory tune, pin map, EXTI lines.
 * The expected pins are rusEFI's (hellen/hellen121nissan/board_configuration.cpp and the
 * Hellen module headers, resolved through the preprocessor). */
#include <string.h>
#include "board_check.h"
#include "../src/boards/hellen121nissan/board.h"
#include "board_check_post.h"
#include "ce_etype.h"

/* the board's part of the tune without a car, as ce_etype_apply gets it in the firmware */
static void board_only(ce_cfg *b)
{
    BOARD_TUNE_BOARD(b);
}

void test_board_hellen121nissan(void)
{
    BOARD_CHECK();
    {
        static const pin outs[] = BOARD_OUTS;
        static const pin p_crank = PIN_CRANK, p_cam = PIN_CAM;
#ifdef PIN_VSS
        static const pin p_vss = PIN_VSS;
#endif
#ifdef PIN_FLEX
        static const pin p_flex = PIN_FLEX;
#endif
        static const pin x_inj1 = { GPIOG, 7 };
        static const pin x_ign1 = { GPIOC, 13 };
        static const pin x_crank = { GPIOB, 1 };
        static ce_cfg c;
        static unsigned char page[CE_PAGE_SIZE];
        pin ex[4];
        int i, j, n = 0;
        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        (void)outs;
        memset(page, 0, sizeof(page));
        ce_cfg_encode(&c, page);
        t_mix(page, sizeof(page));
        /* rusEFI injectionPins[0] = G7 */
        EQ(c.inj_pin[0], 1);
        CHECK(same_pin(outs[c.inj_pin[0] - 1], x_inj1));
        /* rusEFI ignitionPins[0] = C13 */
        EQ(c.ign_pin[0], 7);
        CHECK(same_pin(outs[c.ign_pin[0] - 1], x_ign1));
        /* rusEFI triggerInputPins[0] = B1 */
        CHECK(same_pin(p_crank, x_crank));
        /* the trigger and frequency inputs need different EXTI line numbers */
        ex[n++] = p_crank;
        ex[n++] = p_cam;
#ifdef PIN_VSS
        ex[n++] = p_vss;
#endif
#ifdef PIN_FLEX
        ex[n++] = p_flex;
#endif
        for (i = 0; i < n; i++)
            for (j = i + 1; j < n; j++)
                if (ex[i].port != 0UL && ex[j].port != 0UL)
                    CHECK(ex[i].bit != ex[j].bit);
        EQ(c.vref, 3300);
        EQ(c.an_div, 2000);
        EQ(c.vbat_div, 5853);
        /* the thermistor tables rise as the temperature falls */
        for (i = 1; i < 16; i++)
            CHECK(c.clt_mv[i] > c.clt_mv[i - 1] && c.clt_t[i] < c.clt_t[i - 1]);

        /* hellen121_nissan_boardDefaultConfiguration: enableSoftwareKnock, LM_ALPHA_N,
           cranking.rpm 400, fan 85/81, injector.flow 296.2, IM_INDIVIDUAL_COILS, IM_SEQUENTIAL */
        EQ(c.knock_on, 1);
        EQ(c.load_mode, CE_LOAD_ALPHAN);
        EQ(c.crank_rpm, 400);
        EQ(c.fan_on, 850);
        EQ(c.fan_off, 810);
        EQ(c.fanOnTemperature, 85);
        EQ(c.fanOffTemperature, 81);
        EQ(c.inj_flow, 296);
        EQ(c.ign_mode, CE_IGN_COP);
        EQ(c.inj_mode, CE_INJ_SEQ);

        /* an engine type that sets none of these (1NZ-FE) keeps the board's */
        CHECK(ce_etype_apply(&c, 13, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.knock_on, 1);
        EQ(c.load_mode, CE_LOAD_ALPHAN);
        EQ(c.crank_rpm, 400);
        EQ(c.fan_on, 850);
        EQ(c.fanOnTemperature, 85);
        EQ(c.fanOffTemperature, 81);
        EQ(c.inj_flow, 296);

        /* a function that assigns a value equal to rusEFI's base wins over the board: speed
           density (0 setFrankensoConfiguration, 20 setMazdaMiataNC, 32 setVwAba, 82 setGenesisCoupeBK1),
           one coil (66 setHondaObd1, 3 setFordAspire, 32, 50 setEngineBMW_M73_microRusEfi), fan 92 (46) */
        {
            static const int sdt[] = { 0, 20, 32, 82 };
            static const int onec[] = { 66, 3, 32, 50 };
            int k;

            for (k = 0; k < 4; k++) {
                CHECK(ce_etype_apply(&c, sdt[k], board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
                EQ(c.load_mode, CE_LOAD_SD);
                CHECK(ce_etype_apply(&c, onec[k], board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
                EQ(c.ign_mode, CE_IGN_SINGLE);
            }
            CHECK(ce_etype_apply(&c, 46, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
            EQ(c.fan_on, 920);
            EQ(c.fan_off, 890);
            EQ(c.fanOnTemperature, 92);
            EQ(c.fanOffTemperature, 89);
        }
    }
}
