/* ce_p2_candash.c - tune page 2, area "candash": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"

void ce_p2_candash_defaults(ce_cfg *c)
{
    P_UNUSED(c);
}

const char *ce_p2_candash_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_candash_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
