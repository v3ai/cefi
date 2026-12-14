/* ce_p2_misc.c - tune page 2, area "instant rpm and miscellaneous": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_trigrf.h"
#include "ce_fmath.h"

void ce_p2_misc_defaults(ce_cfg *c)
{
    c->primingDelay = 50;               /* rusEFI default: 0.5 s (0.01 s counts) */
    CE_SETB(c, isFasterEngineSpinUpEnabled, 1);     /* rusEFI setDefaultCranking; alwaysInstantRpm is off */
}

const char *ce_p2_misc_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

/* rusEFI: instantRpm, instantRpmRange (U16); 0 until the decoder has a speed. cefi: spinningUp */
void ce_p2_misc_och(const ce_engine *e, unsigned char *b)
{
    p_s32 v = e->trig.rf.ok ? ce_f2i_round(ce_trigrf_instant_rpm(&e->trig)) : 0;
    p_s32 r = e->trig.rf.ok ? ce_f2i_round(ce_trigrf_instant_range(&e->trig)) : 0;

    v = ce_clamp(v, 0L, 65535L);
    r = ce_clamp(r, 0L, 65535L);
    b[496] = (unsigned char)((p_u32)v & 0xFFu);
    b[497] = (unsigned char)(((p_u32)v >> 8) & 0xFFu);
    b[498] = (unsigned char)((p_u32)r & 0xFFu);
    b[499] = (unsigned char)(((p_u32)r >> 8) & 0xFFu);
    b[504] = (unsigned char)ce_trigrf_spinning_up(&e->trig);
}
