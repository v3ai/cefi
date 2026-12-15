/* test_board_hellen_honda_k.c - the Hellen Honda K board header: factory tune, pin map, EXTI lines.
 * The expected pins are rusEFI's (hellen/hellen-honda-k/board_configuration.cpp and the
 * Hellen module headers, resolved through the preprocessor). */
#include <string.h>
#include "board_check.h"
#include "../src/boards/hellen-honda-k/board.h"
/* the engine presets refused on this board (board_check_post.h): both cams are connected: GY6 and the VAG 5 cylinder get their cam */
#define BOARD_ETYPE_REFUSED { 1, 7, 98 }
#include "board_check_post.h"
#include "ce_etype.h"

/* the board's part of the tune without a car, as ce_etype_apply gets it in the firmware */
static void board_only(ce_cfg *b)
{
    BOARD_TUNE_BOARD(b);
}

void test_board_hellen_honda_k(void)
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
        static const pin x_crank = { GPIOF, 9 };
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
        EQ(c.ign_pin[0], 5);
        CHECK(same_pin(outs[c.ign_pin[0] - 1], x_ign1));
        /* rusEFI triggerInputPins[0] = F9 */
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
        /* adcVcc stays rusEFI's 3.0 (this board does not call setHellenAnalogDividers); the K-line of
           hellen_honda_k_boardDefaultConfiguration() */
        FLT_EQ(c.adcVcc, 3.0f);
        EQ(CE_B(&c, enableKline), 1);
        EQ(c.kLineBaudRate, 9600);
        EQ(c.hondaKcltGaugeAdder, 50);
        EQ(CE_B(&c, verboseKLine), 0);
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

        /* hellen-honda-k: enableSoftwareKnock, ICM_FixedRailPressure with setHondaK()'s 350 kPa
           (fuelReferencePressure), setHondaK(): 2.4 L, injector.flow 310, coils, sequential;
           setTPS1Calibration(100, 650) */
        EQ(c.knock_on, 1);
        EQ(c.fps_comp, 1);
        EQ(c.fps_ref, 3500);
        EQ(c.displacement_cc, 2400);
        EQ(c.inj_flow, 310);
        EQ(c.ign_mode, CE_IGN_COP);
        EQ(c.inj_mode, CE_INJ_SEQ);
        EQ(c.tps_v0, 500);
        EQ(c.tps_v1, 3250);
        /* setHondaK()'s trigger: 12+1 crank teeth, offset 303, K intake and exhaust cams, sync on the exhaust cam,
           which the board wires (camInputs[1] = F10) */
        EQ(c.trigger_offset, -3030);
        EQ(c.vvt_cam_mode1, 10);
        EQ(c.vvt_cam_mode2, 16);
        EQ(c.vvt_cam_sync, 1);
        EQ(c.vvt_cam_in2, 1);
        {
            static const pin p_cam2 = PIN_CAM2;
            static const pin x_cam2 = { GPIOF, 10 };
            CHECK(same_pin(p_cam2, x_cam2));
        }

        CHECK(ce_etype_apply(&c, 22, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.knock_on, 1);
        EQ(c.fps_comp, 1);
        EQ(c.inj_flow, 310);

        /* a type that sets no displacement (HONDA_OBD2A, empty) keeps setHondaK's 2.4 L, flow and
           pressure of the board */
        CHECK(ce_etype_apply(&c, 91, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.displacement_cc, 2400);
        EQ(c.inj_flow, 310);
        EQ(c.fps_ref, 3500);
        EQ(c.ign_mode, CE_IGN_COP);
        /* HONDA_OBD1 assigns IM_ONE_COIL: it wins over the board's coils */
        CHECK(ce_etype_apply(&c, 66, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV));
        EQ(c.ign_mode, CE_IGN_SINGLE);
    }
}
