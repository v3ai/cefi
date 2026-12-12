/* ce_p2_tcu.c - tune page 2, area "tcu": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"

void ce_p2_tcu_defaults(ce_cfg *c)
{
    P_UNUSED(c);
}

const char *ce_p2_tcu_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_tcu_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
