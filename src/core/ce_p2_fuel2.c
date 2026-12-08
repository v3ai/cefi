/* ce_p2_fuel2.c - tune page 2, area "fuel 2: long-term trim, blends, second tables, injection timing": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"

void ce_p2_fuel2_defaults(ce_cfg *c)
{
    P_UNUSED(c);
}

const char *ce_p2_fuel2_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_fuel2_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
