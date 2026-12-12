/* ce_p2_sys.c - tune page 2, area "system and demonstration": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"

void ce_p2_sys_defaults(ce_cfg *c)
{
    int i;

    c->tune2_layout = CE_CFG2_LAYOUT;
    c->tune2_rev = CE_TUNE_REV;
    c->demo_gain = 1000;
    c->demo_mode = 0;
    for (i = 0; i < 4; i++)
        c->demo_bins[i] = (p_s16)(-400 + 400 * i);
    for (i = 0; i < 16; i++)
        c->demo_tab[i] = (p_u8)(i * 5);
}

const char *ce_p2_sys_check(const ce_cfg *c)
{
    if (c->demo_mode > 1)
        return "a list setting has an invalid value";
    if (c->demo_bins[1] <= c->demo_bins[0] || c->demo_bins[2] <= c->demo_bins[1] ||
        c->demo_bins[3] <= c->demo_bins[2])
        return "demo_bins bins must ascend";
    return 0;
}

void ce_p2_sys_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
