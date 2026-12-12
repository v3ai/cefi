/* ce_p2_boost.c - tune page 2, area "boost": defaults, checks, output channels.
 * Defaults (ignidle, tune revision 9): rusEFI's setDefaultBoostParameters and BoostController::setDefaultConfiguration; the
 * closed loop table is the row's load bin as the uint8 x2 stores it. (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_ignidle_out.h"
#include "ce_fmath.h"

void ce_p2_boost_defaults(ce_cfg *c)
{
    c->boostPid_pFactor = 0.5f;
    c->boostPid_iFactor = 0.300000012f;
    c->boostControlMinRpm = 2000;
    c->boostControlMinMap = 110;
    c->boostPid_minValue = -20;
    c->boostPid_maxValue = 20;
    c->boostControlMinTps = 30;
    {
        static const ce_t_F32 d[5] = {
            20.0f, 40.0f, 60.0f, 80.0f, 100.0f
        };
        int i;

        for (i = 0; i < 5; i++)
            c->cltBoostCorrBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[5] = {
            1.0f, 1.0f, 1.0f, 1.0f, 1.0f
        };
        int i;

        for (i = 0; i < 5; i++)
            c->cltBoostCorr[i] = d[i];
    }
    {
        static const ce_t_F32 d[5] = {
            20.0f, 40.0f, 60.0f, 80.0f, 100.0f
        };
        int i;

        for (i = 0; i < 5; i++)
            c->iatBoostCorrBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[5] = {
            1.0f, 1.0f, 1.0f, 1.0f, 1.0f
        };
        int i;

        for (i = 0; i < 5; i++)
            c->iatBoostCorr[i] = d[i];
    }
    {
        static const ce_t_F32 d[5] = {
            20.0f, 40.0f, 60.0f, 80.0f, 100.0f
        };
        int i;

        for (i = 0; i < 5; i++)
            c->cltBoostAdderBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[5] = {
            20.0f, 40.0f, 60.0f, 80.0f, 100.0f
        };
        int i;

        for (i = 0; i < 5; i++)
            c->iatBoostAdderBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[8] = {
            0, 14, 29, 43, 57, 71, 86, 100
        };
        int i;

        for (i = 0; i < 8; i++)
            c->boostOpenLoopLoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[8] = {
            0, 14, 29, 43, 57, 71, 86, 100
        };
        int i;

        for (i = 0; i < 8; i++)
            c->boostClosedLoopLoadBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[8] = {
            7, 8, 17, 26, 35, 44, 53, 70
        };
        int i;

        for (i = 0; i < 8; i++)
            c->boostRpmBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[64] = {
            0, 0, 0, 0, 0, 0, 0, 0, 7, 7, 7, 7, 
            7, 7, 7, 7, 15, 15, 15, 15, 15, 15, 15, 15, 
            22, 22, 22, 22, 22, 22, 22, 22, 29, 29, 29, 29, 
            29, 29, 29, 29, 36, 36, 36, 36, 36, 36, 36, 36, 
            43, 43, 43, 43, 43, 43, 43, 43, 50, 50, 50, 50, 
            50, 50, 50, 50
        };
        int i;

        for (i = 0; i < 64; i++)
            c->boostTableClosedLoop[i] = d[i];
    }
}

const char *ce_p2_boost_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_boost_och(const ce_engine *e, unsigned char *b)
{
    if (e->ig != 0)
        ce_ignidle_och_boost(e->ig, b);
}
