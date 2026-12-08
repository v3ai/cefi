/* ce_p2_idle2.c - tune page 2, area "idle2": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"

void ce_p2_idle2_defaults(ce_cfg *c)
{
    P_UNUSED(c);
}

const char *ce_p2_idle2_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_idle2_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
