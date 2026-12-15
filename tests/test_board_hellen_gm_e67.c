/* test_board_hellen_gm_e67.c - the Hellen GM E67 board header: factory tune, pin map, EXTI lines.
 * The expected pins are rusEFI's (hellen/hellen-gm-e67/board_configuration.cpp and the
 * Hellen module headers, resolved through the preprocessor). */
#include <string.h>
#include "board_check.h"
#include "../src/boards/hellen-gm-e67/board.h"
/* the engine presets refused on this board (board_check_post.h): the cam is connected: GY6 and the VAG 5 cylinder get it */
#define BOARD_ETYPE_REFUSED { 1, 7, 90, 98 }
#include "board_check_post.h"
#include "ce_etype.h"

/* the board's part of the tune without a car, as ce_etype_apply gets it in the firmware */
static void board_only(ce_cfg *b)
{
    BOARD_TUNE_BOARD(b);
}

void test_board_hellen_gm_e67(void)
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
        static const pin x_crank = { GPIOF, 4 };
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
        EQ(c.ign_pin[0], 9);
        CHECK(same_pin(outs[c.ign_pin[0] - 1], x_ign1));
        /* rusEFI triggerInputPins[0] = F4 */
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

        /* hellen_gm_e67_boardDefaultConfiguration calls setGmLs4(): rusEFI engine type 27's
           LS V8 (8 cyl, 6.2 L, 1-8-7-2-6-5-4-3, 400 cc/min, 6000 rpm, cranking 400, Bosch quick
           start cam, GM 1 bar MAP, TPS 880/129 counts), then enableSoftwareKnock,
           IM_INDIVIDUAL_COILS, IM_SEQUENTIAL, invertPrimaryTriggerSignal */
        {
            static const int fo[8] = { 1, 8, 7, 2, 6, 5, 4, 3 };

            EQ(c.cylinders, 8);
            EQ(c.displacement_cc, 6200);
            for (i = 0; i < 8; i++)
                EQ(c.firing_order[i], fo[i]);
            EQ(c.firing_order[8], 0);
            EQ(c.inj_flow, 400);
            EQ(c.rev_limit, 6000);
            EQ(c.crank_rpm, 400);
            EQ(c.vvt_cam_mode1, 5);
            EQ(c.map_v1, 5000);
            EQ(c.map_p1, 1050);
            EQ(c.tps_v0, 4400);
            EQ(c.tps_v1, 645);
            EQ(c.fps_comp, 1);
            EQ(c.fps_ref, 4000);
            EQ(c.knock_on, 1);
            EQ(c.ign_mode, CE_IGN_COP);
            EQ(c.inj_mode, CE_INJ_SEQ);
            EQ(c.trigger_invert, 1);
            CHECK(ce_cfg_check(&c) == 0);
        }

        /* the board's setGmLs4 is part of its callback, so it is under the engine type too (as
           in rusEFI): a 6 cylinder type changes the cylinders, the board's flow 400 stays */
        CHECK(ce_etype_apply(&c, 22, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.cylinders, 6);
        EQ(c.inj_flow, 400);
        EQ(c.knock_on, 1);

        /* rusEFI keeps the board's LS4 under a type that sets no geometry: HONDA_OBD2A (91) has an
           empty function, DEFAULT_FRANKENSO (0) sets a trigger and the load model only */
        CHECK(ce_etype_apply(&c, 91, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.cylinders, 8);
        EQ(c.displacement_cc, 6200);
        EQ(c.inj_flow, 400);
        EQ(c.rev_limit, 6000);
        EQ(c.crank_rpm, 400);
        EQ(c.trigger_offset, -860);
        EQ(c.vvt_cam_mode1, 5);
        EQ(c.firing_order[1], 8);
        EQ(c.firing_order[7], 3);
        EQ(c.ign_mode, CE_IGN_COP);
        CHECK(ce_etype_apply(&c, 0, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.cylinders, 8);
        EQ(c.displacement_cc, 6200);
        EQ(c.trigger_offset, -860);
        EQ(c.load_mode, CE_LOAD_SD);
    }
}
