/* test_board_alphax_8chan_f7.c - the alphaX 8chan (F7, mega176) board header */
#include "board_check7.h"
#include "../src/boards/alphax-8chan-f7/board.h"
#include "board_check7_post.h"

void test_board_alphax_8chan_f7(void)
{
    static ce_cfg c;
    static const pin outs[] = BOARD_OUTS;
    static const board_etb etbs[] = BOARD_ETBS;

    BOARD7_CHECK();
    /* rusEFI's default pull states: only the temp pull-up (MM176_OUT_IO12 = PA8) is high */
    {
        static const pin hi_[] = BOARD_INIT_HIGH;
        static const pin lo_[] = BOARD_SAFE_LOW;
        EQ(N7(hi_), 1);
        EQ(hi_[0].port, GPIOA);
        EQ(hi_[0].bit, 8);
        EQ(N7(lo_), 8);                     /* mux + crank, Hall 1..5, flex */
    }
    /* ADC_MUX_PIN PF2 is driven low from reset (hellen-common-mega144/176.mk) */
    {
        static const pin mux_[] = BOARD_SAFE_LOW;
        EQ(mux_[0].port, GPIOF);
        EQ(mux_[0].bit, 2);
    }
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    /* the same 32 output numbers as the F4 build of the PCB (hellen-alphax-8chan) */
    EQ(N7(outs), 32);
    EQ(c.inj_pin[0], 1);
    EQ(c.inj_pin[11], 12);
    EQ(c.ign_pin[0], 13);
    EQ(c.ign_pin[11], 24);
    EQ(c.pin_mainrly, 25);
    /* the 176-pin module has GPIOH / GPIOI pins: output 9 is PH5, ETB 2 is PI0 / PI3 / PI1 */
    CHECK(outs[0].port == GPIOG && outs[0].bit == 7u);
    CHECK(outs[8].port == GPIOH && outs[8].bit == 5u);
    EQ(N7(etbs), 2);
    CHECK(etbs[1].pwm.port == GPIOI && etbs[1].pwm.bit == 0u);
    EQ(BOARD_STATIC_ID, 0xF000u + 11u);
    /* the tune's board switches (board_configuration.cpp): the pins each bit moves, in BOARD_CONTROLS order */
    {
        b7_ctl a, b;

        b7_ctl_get(&a, &c);
        EQ(a.n, 8);
        CE_SETB(&c, boardUseCrankPullUp, !CE_B(&c, boardUseCrankPullUp));
        b7_ctl_get(&b, &c);
        EQ(b7_ctl_diff(&a, &b), 0x1u);
        CE_SETB(&c, boardUseCrankPullUp, !CE_B(&c, boardUseCrankPullUp));
        CE_SETB(&c, boardUseH1PullDown, !CE_B(&c, boardUseH1PullDown));
        b7_ctl_get(&b, &c);
        EQ(b7_ctl_diff(&a, &b), 0x2u);
        CE_SETB(&c, boardUseH1PullDown, !CE_B(&c, boardUseH1PullDown));
        CE_SETB(&c, boardUseH2PullDown, !CE_B(&c, boardUseH2PullDown));
        b7_ctl_get(&b, &c);
        EQ(b7_ctl_diff(&a, &b), 0x4u);
        CE_SETB(&c, boardUseH2PullDown, !CE_B(&c, boardUseH2PullDown));
        CE_SETB(&c, boardUseH3PullDown, !CE_B(&c, boardUseH3PullDown));
        b7_ctl_get(&b, &c);
        EQ(b7_ctl_diff(&a, &b), 0x8u);
        CE_SETB(&c, boardUseH3PullDown, !CE_B(&c, boardUseH3PullDown));
        CE_SETB(&c, boardUseH4PullDown, !CE_B(&c, boardUseH4PullDown));
        b7_ctl_get(&b, &c);
        EQ(b7_ctl_diff(&a, &b), 0x10u);
        CE_SETB(&c, boardUseH4PullDown, !CE_B(&c, boardUseH4PullDown));
        CE_SETB(&c, boardUseH5PullDown, !CE_B(&c, boardUseH5PullDown));
        b7_ctl_get(&b, &c);
        EQ(b7_ctl_diff(&a, &b), 0x20u);
        CE_SETB(&c, boardUseH5PullDown, !CE_B(&c, boardUseH5PullDown));
        CE_SETB(&c, boardUseFlexPullDown, !CE_B(&c, boardUseFlexPullDown));
        b7_ctl_get(&b, &c);
        EQ(b7_ctl_diff(&a, &b), 0x40u);
        CE_SETB(&c, boardUseFlexPullDown, !CE_B(&c, boardUseFlexPullDown));
        CE_SETB(&c, boardUseTempPullUp, !CE_B(&c, boardUseTempPullUp));
        b7_ctl_get(&b, &c);
        EQ(b7_ctl_diff(&a, &b), 0x80u);
        CE_SETB(&c, boardUseTempPullUp, !CE_B(&c, boardUseTempPullUp));
    }
}
