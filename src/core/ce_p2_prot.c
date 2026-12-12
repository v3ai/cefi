/* ce_p2_prot.c - tune page 2, area "protections: limp, oil pressure, launch, DFCO, shift": defaults, checks, output channels.
 * Misfire detection (diag): rusEFI's defaults are all zero (off); a zero filter constant stands for the library's built-in value,
 * so the factory tune holds those values (the limits begin above 0): the behaviour is rusEFI's. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"

void ce_p2_prot_defaults(ce_cfg *c)
{
    c->misfireConsecutiveCount = 1;
    c->misfireWindowFirings = 1;
    c->misfireK = 3.0f;
    c->misfireEmaAlphaDecel = 0.05f;
    c->misfireEmaAlphaAccel = 0.005f;
    c->misfireWobbleAlphaRise = 0.1f;
    c->misfireWobbleAlphaFall = 0.01f;
}

const char *ce_p2_prot_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;      /* every combination is usable: a window narrower than the tooth spacing is reported, not run */
}

static void put32(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
    b[off + 2] = (unsigned char)((v >> 16) & 0xFFu);
    b[off + 3] = (unsigned char)((v >> 24) & 0xFFu);
}

void ce_p2_prot_och(const ce_engine *e, unsigned char *b)
{
    const ce_misfire *m = &e->misfire;

    b[1104] = (unsigned char)((m->active ? CE_MISFIRE_FL_ACTIVE : 0u) | (m->latched ? CE_MISFIRE_FL_LATCHED : 0u));
    put32(b, 1108, m->total_count);
    put32(b, 1112, ce_f32_to_bits(m->ema_us));
    put32(b, 1116, ce_f32_to_bits(m->last_seg_us));
    put32(b, 1120, ce_f32_to_bits(m->thresh_us));
    put32(b, 1124, ce_f32_to_bits(m->wobble_us));
    put32(b, 1128, ce_f32_to_bits(m->wobble_thresh_us));
}
