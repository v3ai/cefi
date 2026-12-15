/* ce_p2_log.c - tune page 2, area "tooth and composite logger": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_sdm.h"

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
    /* rusEFI's isSdCardEnabled is 0 and every board that has a card sets it; cefi's boards with a card are the miata and
       the proteus (the factory tune is theirs), so it starts on, as the SD manager's own defaults (ce_sdm_cfg_defaults) */
    CE_SETB(c, isSdCardEnabled, 1);
}

const char *ce_p2_log_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;      /* every combination is usable: the conditions only gate the log */
}

void ce_p2_log_och(const ce_engine *e, unsigned char *b)
{
    const ce_sdm_out *o = e->sd;

    b[485] = e->sd_logging_state;
    if (o == 0)
        return;
    b[480] = o->sd_error;
    b[481] = o->sd_mode;
    b[482] = (unsigned char)((o->sd_present ? CE_SD_FL_PRESENT : 0u) | (o->sd_formating ? CE_SD_FL_FORMATING : 0u) |
                             (o->sd_active_wr ? CE_SD_FL_ACTIVE_WR : 0u) | (o->sd_active_rd ? CE_SD_FL_ACTIVE_RD : 0u) |
                             (o->sd_mode == CE_SDMODE_PC ? CE_SD_FL_MSD : 0u));
    b[483] = e->sd_wb_status;
    b[484] = o->sd_status;
}
