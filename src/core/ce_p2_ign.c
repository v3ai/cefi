/* ce_p2_ign.c - tune page 2, area "ignition": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"

void ce_p2_ign_defaults(ce_cfg *c)
{
    P_UNUSED(c);
}

const char *ce_p2_ign_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_ign_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
