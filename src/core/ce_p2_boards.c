/* ce_p2_boards.c - tune page 2, area "boards": defaults, checks, output channels (the external devices' of
 * ce_extdev.h: the two EGT channels past the CAN gauges' six, SENT input 1, the idle stepper, the device states). */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_extdev.h"
#include "ce_fmath.h"

void ce_p2_boards_defaults(ce_cfg *c)
{
    c->hondaKcltGaugeAdder = 50;        /* the Hellen Honda board's default, and kline.cpp's value elsewhere */
}

const char *ce_p2_boards_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void p16(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
}

static p_u32 sat16(float v)
{
    return (p_u32)ce_clamp(ce_f2i_round(v), -32768L, 32767L) & 0xFFFFu;
}

void ce_p2_boards_och(const ce_engine *e, unsigned char *b)
{
    const ce_extdev *x = e->xd;
    p_u32 u;
    int i;

    if (x == 0)
        return;
    for (i = 0; i < 2; i++)
        if (x->egt_state[6 + i] == CE_EGT_OK)
            p16(b, 864 + 2 * i, sat16(x->egt_s[6 + i].result.v * 4.0f));
    p16(b, 868, x->sent_out.value0);
    p16(b, 870, x->sent_out.value1);
    u = ce_f32_to_bits(x->sent_out.error_rate);
    p16(b, 872, u & 0xFFFFu);
    p16(b, 874, u >> 16);
    p16(b, 876, x->step_kind != 0u ? sat16(ce_stepper_get_target(&x->step)) : 0u);
    p16(b, 878, ce_xd_state(x));
}
