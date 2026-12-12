/* ce_p2_log.c - tune page 2, area "tooth and composite logger": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"

void ce_p2_log_defaults(ce_cfg *c)
{
    /* engine_configuration.cpp / default_base_engine.cpp; the logger mode: see ce_p2_log.h */
    c->sdLoggerMode = 1;
    c->sdCardLogFrequency = 50;
    c->sdLogStartRpm = 800;
    c->sdLogStopRpm = 700;
    c->sdLogStopDelay = 30;
    c->engineSnifferRpmThreshold = 2500;
    c->engineChartSize = 300;               /* engine_configuration.cpp: engineChartSize */
}

const char *ce_p2_log_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;      /* every combination is usable: the conditions only gate the log */
}

void ce_p2_log_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
