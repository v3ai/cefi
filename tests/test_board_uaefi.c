/* test_board_uaefi.c - the uaEFI board header: factory tune, pin map, EXTI lines.
 * The expected pins are rusEFI's (hellen/uaefi/board_configuration.cpp and the
 * Hellen module headers, resolved through the preprocessor). */
#include <string.h>
#include "board_check.h"
#include "../src/boards/uaefi/board.h"
#include "board_check_post.h"
#include "ce_etype.h"

static void uaefi_board(ce_cfg *b)
{
    BOARD_TUNE_DEFAULTS(b);
}

/* the board's part of the tune without a car, as ce_etype_apply gets it in the firmware */
static void board_only(ce_cfg *b)
{
    BOARD_TUNE_BOARD(b);
}

void test_board_uaefi(void)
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
        static const pin x_inj1 = { GPIOD, 3 };
        static const pin x_ign1 = { GPIOC, 13 };
        static const pin x_crank = { GPIOE, 1 };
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
        /* rusEFI injectionPins[0] = D3 */
        EQ(c.inj_pin[0], 1);
        CHECK(same_pin(outs[c.inj_pin[0] - 1], x_inj1));
        /* rusEFI ignitionPins[0] = C13 */
        EQ(c.ign_pin[0], 7);
        CHECK(same_pin(outs[c.ign_pin[0] - 1], x_ign1));
        /* rusEFI triggerInputPins[0] = E1 */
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
        FLT_EQ(c.adcVcc, 3.3f);       /* setHellenAnalogDividers */
        EQ(c.binarySerialRxPin, 1 + 16 * 3 + 5);    /* setHellenUart2: D5, D6 */
        EQ(c.binarySerialTxPin, 1 + 16 * 3 + 6);
        /* the thermistor tables rise as the temperature falls */
        for (i = 1; i < 16; i++)
            CHECK(c.clt_mv[i] > c.clt_mv[i - 1] && c.clt_t[i] < c.clt_t[i - 1]);
        /* rusEFI setHellenMegaEnPin()/setHellenEnPin()/setHellen64MegaEnPin(): PWR_EN GPIOE 10, driven
           high at start-up; BOARD_CHECK has made sure no output or input uses the pin */
        {
            static const pin p_pwr = PIN_PWR_EN;
            static const pin x_pwr = { GPIOE, 10 };
            CHECK(same_pin(p_pwr, x_pwr));
        }
        /* rusEFI's order, defaults / board / engine type: `set engine_type` on a uaEFI keeps the
           board's 4700 ohm CLT/IAT curves, its MPX4250 MAP and its TPS calibration (a preset that
           names none of them, here 22 BMW M52 and 13 Toyota 1NZ), and its pins */
        {
            static const p_s16 ntc[16] = HELLEN_NTC_MV_4700;
            static ce_cfg e;
            int id, k;

            for (k = 0; k < 2; k++) {
                id = k ? 13 : 22;
                CHECK(ce_etype_apply(&e, id, uaefi_board, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
                BOARD_CHECK_CAL(&e, ntc, 204, 200, 4896, 2500);
                EQ(e.tps_v0, 500);
                EQ(e.tps_v1, 3250);
                EQ(e.inj_pin[0], c.inj_pin[0]);
                EQ(e.ign_pin[0], c.ign_pin[0]);
                EQ(e.vbat_div, 5853);
                CHECK(ce_cfg_check(&e) == 0);
            }
        }

        /* uaefi_boardDefaultConfiguration: enableSoftwareKnock, ICM_FixedRailPressure with
           rusEFI's default fuelReferencePressure 300 kPa */
        EQ(c.knock_on, 1);
        EQ(c.fps_comp, 1);
        EQ(c.fps_ref, 3000);
        EQ(c.fps_rail, 3000);

        /* engine types that do not set them leave the board's knock and rail compensation alone */
        CHECK(ce_etype_apply(&c, 22, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.knock_on, 1);
        EQ(c.fps_comp, 1);
        CHECK(ce_etype_apply(&c, 13, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.knock_on, 1);
        EQ(c.fps_ref, 3000);

        /* rusEFI allows VAG_5_CYL on a uaEFI (engine_type_impl.cpp): setVag_5_cyl sets the
           cylinders, the displacement and the firing order and nothing else, so the uaEFI's
           MPX4250 MAP line, trigger offset, cam mode, coils and knock stay */
        {
            static ce_cfg d, v;

            CHECK(ce_etype_apply(&d, 91, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));   /* the board alone */
            CHECK(ce_etype_apply(&v, 77, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
            EQ(v.cylinders, 5);
            EQ(v.displacement_cc, 2500);
            EQ(v.firing_order[0], 1);
            EQ(v.firing_order[1], 2);
            EQ(v.firing_order[2], 4);
            EQ(v.firing_order[3], 5);
            EQ(v.firing_order[4], 3);
            EQ(v.map_v0, 204);
            EQ(v.map_p0, 200);
            EQ(v.map_v1, 4896);
            EQ(v.map_p1, 2500);
            EQ(v.map_v0, d.map_v0);
            EQ(v.trigger_offset, d.trigger_offset);
            EQ(v.trigger_offset, 0);
            EQ(v.vvt_cam_mode1, 0);
            EQ(v.ign_mode, d.ign_mode);
            EQ(v.knock_on, 1);
            EQ(v.fps_comp, d.fps_comp);
            EQ(v.trig_rusefi, d.trig_rusefi);
        }
    }
}
