/* ce_p2_misc.c - tune page 2, area "instant rpm and miscellaneous": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"

void ce_p2_misc_defaults(ce_cfg *c)
{
    c->primingDelay = 50;               /* rusEFI default: 0.5 s (0.01 s counts) */
}

const char *ce_p2_misc_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_misc_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
