/* ce_p2_sys.c - tune page 2, area "system": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"

void ce_p2_sys_defaults(ce_cfg *c)
{
    c->tune2_layout = CE_CFG2_LAYOUT;
    c->tune2_rev = CE_TUNE_REV;
}

const char *ce_p2_sys_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_sys_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
