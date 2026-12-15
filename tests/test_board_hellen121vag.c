/* test_board_hellen121vag.c - the Hellen 121 VAG board header: factory tune, pin map, EXTI lines.
 * The expected pins are rusEFI's (hellen/hellen121vag/board_configuration.cpp and the
 * Hellen module headers, resolved through the preprocessor). */
#include <string.h>
#include "board_check.h"
#include "../src/boards/hellen121vag/board.h"
/* the engine presets refused on this board (board_check_post.h): the Bosch quick start cam is connected: GY6 and the VAG 5 cylinder get it */
#define BOARD_ETYPE_REFUSED { 1, 7, 90, 98 }
#include "board_check_post.h"
#include "ce_etype.h"

/* the board's part of the tune without a car, as ce_etype_apply gets it in the firmware */
static void board_only(ce_cfg *b)
{
    BOARD_TUNE_BOARD(b);
}

void test_board_hellen121vag(void)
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
        /* rusEFI ignitionPins[0] = I8 */
        EQ(c.ign_pin[0], 9);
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

        /* hellen121vag: enableSoftwareKnock, IM_INDIVIDUAL_COILS; fuelReferencePressure 300
           without a compensation mode (injectorCompensationMode is commented out) */
        EQ(c.knock_on, 1);
        EQ(c.ign_mode, CE_IGN_COP);
        EQ(c.fps_comp, 0);

        CHECK(ce_etype_apply(&c, 13, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.knock_on, 1);

        /* hellen121_vag_boardDefaultConfiguration: globalTriggerAngleOffset 93, vvtMode[0] Bosch
           quick start, MAP Bosch 2.5 bar, knock, coils; engine type 71 applies nothing in rusEFI */
        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        EQ(c.trigger_offset, -930);
        EQ(c.vvt_cam_mode1, 5);
        EQ(c.vvt_cam_in1, 1);
        EQ(c.map_v0, 400);
        EQ(c.map_p0, 200);
        EQ(c.map_v1, 4650);
        EQ(c.map_p1, 2500);
        CHECK(!ce_etype_apply(&c, 71, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        CHECK(ce_etype_norow_name(71) != 0);
        /* the VAG presets set cylinders, displacement and firing order only (vw.cpp): the board's
           settings above stay under them */
        {
            static const struct { int id, cyl, cc, fo2; } v[] = {
                { 77, 5, 2500, 2 }, { 78, 6, 2700, 4 }, { 79, 6, 2000, 5 }, { 81, 8, 4200, 5 }
            };
            int k;

            for (k = 0; k < 4; k++) {
                CHECK(ce_etype_apply(&c, v[k].id, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
                EQ(c.cylinders, v[k].cyl);
                EQ(c.displacement_cc, v[k].cc);
                EQ(c.firing_order[1], v[k].fo2);
                EQ(c.trigger_offset, -930);
                EQ(c.vvt_cam_mode1, 5);
                EQ(c.vvt_cam_in1, 1);
                EQ(c.map_v0, 400);
                EQ(c.map_p1, 2500);
                EQ(c.knock_on, 1);
                EQ(c.ign_mode, CE_IGN_COP);
                EQ(c.fps_comp, 0);
                CHECK(ce_cfg_check(&c) == 0);
            }
        }
    }
}
