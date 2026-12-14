/* ce_p2_misc.c - tune page 2, area "instant rpm and miscellaneous": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"

void ce_p2_misc_defaults(ce_cfg *c)
{
    c->primingDelay = 50;               /* rusEFI default: 0.5 s (0.01 s counts) */
}

const char *ce_p2_misc_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

/* rusEFI: instantRpm, instantRpmRange (U16), 0 until the decoder has a speed; what main.c sets: the clock, Vref, the MCU temperature */
void ce_p2_misc_och(const ce_engine *e, unsigned char *b)
{
    p_s32 v = e->trig.rf.ok ? ce_f2i_round(e->trig.rf.irpm.rpm) : 0;
    p_s32 r = e->trig.rf.ok ? ce_f2i_round(ce_irpm_range(&e->trig.rf.irpm)) : 0;
    int i;

    v = ce_clamp(v, 0L, 65535L);
    r = ce_clamp(r, 0L, 65535L);
    b[496] = (unsigned char)((p_u32)v & 0xFFu);
    b[497] = (unsigned char)(((p_u32)v >> 8) & 0xFFu);
    b[498] = (unsigned char)((p_u32)r & 0xFFu);
    b[499] = (unsigned char)(((p_u32)r >> 8) & 0xFFu);
    /* 500 - 503 are left for rusEFI's hp and torque */
    for (i = 0; i < 4; i++)
        b[504 + i] = (unsigned char)((e->rtc_epoch >> (8 * i)) & 0xFFu);
    b[508] = (unsigned char)((p_u32)e->mcu_vref_mv & 0xFFu);
    b[509] = (unsigned char)(((p_u32)e->mcu_vref_mv >> 8) & 0xFFu);
    b[510] = (unsigned char)((p_u32)e->mcu_temp & 0xFFu);
}
