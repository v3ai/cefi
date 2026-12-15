/* ce_p2_idle2.c - tune page 2, area "idle2": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_stepper.h"

void ce_p2_idle2_defaults(ce_cfg *c)
{
    /* LTIT: rusEFI sets none (every field 0, a zero table is "no valid data" and starts from 100 %). cefi keeps every element in
       its limits (the tune's invariant): the smallest legal gains, no clamp on the high side but rusEFI's own 250 %, and a
       table of 100 %, which the library takes up as the same 100 % start. The learning is off (ltitEnabled). */
    int i;

    /* the stepper idle valve, default_base_engine.cpp's; the parking extra steps, the micro steps and the duties have none */
    c->idleStepperTotalSteps = CE_STEPPER_DEFAULT_TOTAL_STEPS;
    c->idleStepperReactionTime = CE_STEPPER_DEFAULT_REACTION_MS;
    CE_SETB(c, stepperForceParkingEveryRestart, 1);
    c->ltitEmaAlpha = 1;
    c->ltitStableRpmThreshold = 1;
    c->ltitStableTime = 1;
    c->ltitCorrectionRate = 1;
    c->ltitIgnitionOnDelay = 1;
    c->ltitIgnitionOffSaveDelay = 1;
    c->ltitClampMin = 0.0f;
    c->ltitClampMax = 250.0f;
    c->ltitIntegratorThreshold = 0.0f;
    for (i = 0; i < 8; i++)
        c->ltitTable[i] = 1000;
}

const char *ce_p2_idle2_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_idle2_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
