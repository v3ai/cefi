/* ce_p2_idle.c - tune page 2, area "idle": defaults, checks, output channels.
 * Defaults (ignidle, tune revision 9): rusEFI's setDefaultEngineConfiguration idle values, setDefaultIdleParameters,
 * setDefaultIdleSpeedTarget, setDefaultCranking's IAC curves and setDefaultIdleOpenLoopParameters. idleMode is rusEFI's
 * IM_MANUAL (the port-ignidle library defaulted to AUTO). (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_ignidle_out.h"
#include "ce_fmath.h"

void ce_p2_idle_defaults(ce_cfg *c)
{
    c->idleRpmPid_pFactor = 0.0500000007f;
    c->idleRpmPid_iFactor = 0.00200000009f;
    c->idleTimingPid_pFactor = 0.100000001f;
    c->acIdleRpmTarget = 900;
    c->idlePidRpmUpperLimit = 300;
    c->iacByTpsTaper = 2;
    c->idlePidDeactivationTpsThreshold = 5;
    c->idlePidRpmDeadZone = 50;
    c->idleRpmPid_minValue = -20;
    c->idleRpmPid_maxValue = 20;
    c->idlerpmpid_iTermMin = -20;
    c->idlerpmpid_iTermMax = 20;
    c->idleTimingPid_minValue = -10;
    c->idleTimingPid_maxValue = 10;
    c->idleReturnTargetRampDuration = 30;
    c->acIdleExtraOffset = 15;
    c->fan1ExtraIdle = 2;
    c->fan2ExtraIdle = 2;
    {
        static const ce_t_F32 d[8] = {
            -40.0f, -20.0f, 0.0f, 20.0f, 40.0f, 60.0f, 80.0f, 100.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->cltCrankingCorrBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[8] = {
            50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f, 50.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->cltCrankingCorr[i] = d[i];
    }
    {
        static const ce_t_F32 d[6] = {
            -40.0f, -12.0f, 16.0f, 44.0f, 72.0f, 100.0f
        };
        int i;

        for (i = 0; i < 6; i++)
            c->afterCrankingIACtaperDurationBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[8] = {
            -40.0f, -10.0f, 10.0f, 40.0f, 60.0f, 90.0f, 110.0f, 140.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->cltIdleCorrBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[16] = {
            75.0f, 70.0f, 70.0f, 65.0f, 60.0f, 55.0f, 55.0f, 50.0f, 75.0f, 70.0f, 70.0f, 65.0f, 
            60.0f, 55.0f, 55.0f, 50.0f
        };
        int i;

        for (i = 0; i < 16; i++)
            c->cltIdleCorrTable[i] = d[i];
    }
    {
        static const ce_t_S16 d[16] = {
            -30, -20, -10, 0, 10, 20, 30, 40, 50, 60, 70, 80, 
            90, 100, 110, 120
        };
        int i;

        for (i = 0; i < 16; i++)
            c->cltIdleRpmBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[6] = {
            200, 200, 200, 200, 200, 200
        };
        int i;

        for (i = 0; i < 6; i++)
            c->afterCrankingIACtaperDuration[i] = d[i];
    }
    {
        static const ce_t_U08 d[16] = {
            68, 68, 65, 60, 58, 55, 53, 50, 50, 48, 48, 47, 
            45, 45, 50, 55
        };
        int i;

        for (i = 0; i < 16; i++)
            c->cltIdleRpm[i] = d[i];
    }
    {
        static const ce_t_U08 d[2] = {
            7, 70
        };
        int i;

        for (i = 0; i < 2; i++)
            c->rpmIdleCorrBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[16] = {
            0, 5, 11, 16, 21, 27, 32, 37, 43, 48, 53, 59, 
            64, 69, 75, 80
        };
        int i;

        for (i = 0; i < 16; i++)
            c->iacCoastingRpmBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[64] = {
            20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 
            20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 
            20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 
            20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 
            20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 
            20, 20, 20, 20
        };
        int i;

        for (i = 0; i < 64; i++)
            c->iacPidMultTable[i] = d[i];
    }
    {
        static const ce_t_U08 d[8] = {
            0, 10, 20, 30, 40, 50, 60, 70
        };
        int i;

        for (i = 0; i < 8; i++)
            c->iacPidMultLoadBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[8] = {
            0, 50, 100, 150, 200, 250, 250, 250
        };
        int i;

        for (i = 0; i < 8; i++)
            c->iacPidMultRpmBins[i] = d[i];
    }
    CE_SETB(c, idleMode, 1);               /* rusEFI: engineConfiguration->idleMode = IM_MANUAL */
}

const char *ce_p2_idle_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_idle_och(const ce_engine *e, unsigned char *b)
{
    if (e->ig != 0)
        ce_ignidle_och_idle(e->ig, b);
}
