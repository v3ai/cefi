/* test_board_hellen_miata_na6.c - the Hellen Miata NA6 board header: factory tune, pin map, EXTI lines.
 * The expected pins are rusEFI's (hellen/hellenMiataNA6/board_configuration.cpp and the
 * Hellen module headers, resolved through the preprocessor). */
#include <string.h>
#include "board_check.h"
#include "../src/boards/hellen-miata-na6/board.h"
#include "board_check_post.h"
#include "ce_etype.h"

/* the board's part of the tune without a car, as ce_etype_apply gets it in the firmware */
static void board_only(ce_cfg *b)
{
    BOARD_TUNE_BOARD(b);
}

void test_board_hellen_miata_na6(void)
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
        static const pin x_ign1 = { GPIOI, 8 };
        static const pin x_crank = { GPIOA, 6 };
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
        /* rusEFI ignitionPins[0] = I8 */
        EQ(c.ign_pin[0], 5);
        CHECK(same_pin(outs[c.ign_pin[0] - 1], x_ign1));
        /* rusEFI triggerInputPins[0] = A6 */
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
        /* the car preset must not wipe the board's sensors: rusEFI's 4700 ohm NTC curve
           (HELLEN_NTC_MV_4700) and the MPX4250 line (0.204 V 20 kPa .. 4.896 V 250 kPa) */
        {
            static const p_s16 ntc[16] = HELLEN_NTC_MV_4700;
            BOARD_CHECK_CAL(&c, ntc, 204, 200, 4896, 2500);
            EQ(c.tps_v0, 0);
            EQ(c.tps_v1, 5000);
        }

        /* rusEFI's Hellen Miata board configuration: enableSoftwareKnock, IM_INDIVIDUAL_COILS;
           the factory tune is the board plus the car */
        EQ(c.knock_on, 1);
        EQ(c.year_preset, CE_PRESET_NA6);
        EQ(c.inj_pin[0], 1);
        EQ(c.vbat_div, 5853);

        /* an engine type picked on this board gets the board, not the car preset: rusEFI's board
           configuration sets no car (injectors 200 cc/min, no VVT output, no ignition sense) */
        CHECK(ce_etype_apply(&c, 13, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.inj_flow, 200);
        EQ(c.vvt_on, 0);
        EQ(c.ign_sense, 0);
        EQ(c.out_mainrly, 0);
        EQ(c.knock_on, 1);
        EQ(c.year_preset, 0);
        EQ(c.inj_pin[0], 1);
        EQ(c.vbat_div, 5853);
        EQ(c.clt_mv[0], 54);
        EQ(c.fps_comp, 0);

        /* type 34's thermistor curve (16150/1150/330 ohm at -20/40/80 C) runs on the board's
           4700 ohm pull-up, as rusEFI's forced pull-up does: a 40 C sensor is 983 mV (2700 ohm
           would give 1494) and a -20 C sensor 3873 mV */
        CHECK(ce_etype_apply(&c, 34, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.clt_t[9], 400);
        EQ(c.clt_mv[9], 983);
        EQ(c.clt_t[14], -200);
        EQ(c.clt_mv[14], 3873);
        EQ(c.iat_mv[9], 983);
    }
}
