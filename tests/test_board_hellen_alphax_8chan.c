/* test_board_hellen_alphax_8chan.c - the AlphaX 8chan (F4) board header: factory tune, pin map, EXTI lines.
 * The expected pins are rusEFI's (hellen/alphax-8chan/board_configuration.cpp and the
 * Hellen module headers, resolved through the preprocessor). */
#include <string.h>
#include "board_check.h"
#include "../src/boards/hellen-alphax-8chan/board.h"
/* the engine presets refused on this board (board_check_post.h): all four cam inputs are connected: GY6 and the VAG 5 cylinder get their cam */
#define BOARD_ETYPE_REFUSED { 1, 7, 98 }
#include "board_check_post.h"

void test_board_hellen_alphax_8chan(void)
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
        static const pin x_crank = { GPIOA, 10 };
        static ce_cfg c;
        static unsigned char page[CE_PAGE_SIZE];
        pin ex[4];
        int i, j, n = 0;
        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        /* the CLT / IAT pull-up switch (tempPullUp on MM176_OUT_IO12 = PA8) is on: from reset, in the factory tune and
           after every year preset (board_check_post.h) */
        EQ(CE_B(&c, boardUseTempPullUp), 1);
        BOARD_CHECK_CONTROLS(&c);
        BOARD_CHECK_CONTROLS_PRESETS(&c);
        EQ(c.ign_mode, CE_IGN_COP);
        EQ(c.inj_mode, CE_INJ_SEQ);
        (void)outs;
        memset(page, 0, sizeof(page));
        ce_cfg_encode(&c, page);
        t_mix(page, sizeof(page));
        /* rusEFI injectionPins[0] = G7 */
        EQ(c.inj_pin[0], 1);
        CHECK(same_pin(outs[c.inj_pin[0] - 1], x_inj1));
        /* rusEFI ignitionPins[0] = C13 */
        EQ(c.ign_pin[0], 13);
        CHECK(same_pin(outs[c.ign_pin[0] - 1], x_ign1));
        /* rusEFI triggerInputPins[0] = A10 */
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
        FLT_EQ(c.adcVcc, 3.0f);       /* rusEFI's default: no setHellenAnalogDividers on this board */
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
    }
}
