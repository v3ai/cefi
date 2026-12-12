/* ce_p2_ign2.c - tune page 2, area "ign2": defaults, checks, output channels.
 * Burst knock defaults: rusEFI's burst_knock_engineConfiguration / default_base_engine.cpp: off, 1 s,
 * rpm bins setLinearCurve(800, 6400), tps rate bins setLinearCurve(0, 1050), table 0. (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"

void ce_p2_ign2_defaults(ce_cfg *c)
{
    int i;

    c->burstKnockDecayTime = 10;                         /* 1 s in 0.1 s steps */
    for (i = 0; i < CE_BURST_RPM; i++)
        c->burstKnockRpmBins[i] = 800.0f + 800.0f * (float)i;
    for (i = 0; i < CE_BURST_TPS_RATE; i++)
        c->burstKnockTpsRateBins[i] = 150.0f * (float)i;
}

const char *ce_p2_ign2_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;      /* ce_tab is total for bins that do not ascend; the retard is a table value */
}

static void put32(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
    b[off + 2] = (unsigned char)((v >> 16) & 0xFFu);
    b[off + 3] = (unsigned char)((v >> 24) & 0xFFu);
}

/* rusEFI: burst_knock_state_s */
void ce_p2_ign2_och(const ce_engine *e, unsigned char *b)
{
    put32(b, 1088, ce_f32_to_bits(e->burst.retard));
    put32(b, 1092, ce_f32_to_bits(e->burst.tps_rate));
    b[1096] = (unsigned char)(e->burst.active ? CE_BURST_FL_ACTIVE : 0u);
}
