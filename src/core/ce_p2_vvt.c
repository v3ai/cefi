/* ce_p2_vvt.c - tune page 2, area "vvt": defaults, checks, output channels.
 * Defaults (ignidle, tune revision 9): rusEFI's auxPid[0..1], vvtControlMinRpm, vvtActivationDelayMs and the table axes
 * (default_base_engine.cpp), the tables zero. (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_ignidle_out.h"
#include "ce_fmath.h"

void ce_p2_vvt_defaults(ce_cfg *c)
{
    c->acrRevolutions = 5;                 /* default_base_engine.cpp */
    c->auxPid1_pFactor = 2.0f;
    c->auxPid1_iFactor = 0.00499999989f;
    c->vvtControlMinRpm = 600;
    c->vvtActivationDelayMs = 6000;
    c->vvtIntake_iTermMin = -1000;
    c->vvtIntake_iTermMax = 1000;
    c->vvtExhaust_iTermMin = -1000;
    c->vvtExhaust_iTermMax = 1000;
    c->auxPid1_offset = 33;
    c->auxPid1_minValue = 10;
    c->auxPid1_maxValue = 90;
    c->auxPid2_minValue = 10;
    c->auxPid2_maxValue = 90;
    {
        static const ce_t_F32 d[9] = {
            -40.0f, -30.0f, -20.0f, -10.0f, 0.0f, 10.0f, 20.0f, 30.0f, 40.0f
        };
        int i;

        for (i = 0; i < 9; i++)
            c->vvtAdvDistanceBinsIntake[i] = d[i];
    }
    {
        static const ce_t_F32 d[9] = {
            -40.0f, -30.0f, -20.0f, -10.0f, 0.0f, 10.0f, 20.0f, 30.0f, 40.0f
        };
        int i;

        for (i = 0; i < 9; i++)
            c->vvtAdvDistanceBinsExhaust[i] = d[i];
    }
    {
        static const ce_t_F32 d[6] = {
            0.0f, 200.0f, 400.0f, 600.0f, 800.0f, 1000.0f
        };
        int i;

        for (i = 0; i < 6; i++)
            c->vvtAdvOilPressureBinsIntake[i] = d[i];
    }
    {
        static const ce_t_F32 d[6] = {
            0.0f, 200.0f, 400.0f, 600.0f, 800.0f, 1000.0f
        };
        int i;

        for (i = 0; i < 6; i++)
            c->vvtAdvOilPressureBinsExhaust[i] = d[i];
    }
    {
        static const ce_t_U16 d[8] = {
            20, 30, 50, 60, 80, 90, 110, 120
        };
        int i;

        for (i = 0; i < 8; i++)
            c->vvtTable1LoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[8] = {
            650, 800, 1700, 2600, 3500, 4400, 5300, 7000
        };
        int i;

        for (i = 0; i < 8; i++)
            c->vvtTable1RpmBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[8] = {
            20, 30, 50, 60, 80, 90, 110, 120
        };
        int i;

        for (i = 0; i < 8; i++)
            c->vvtTable2LoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[8] = {
            650, 800, 1700, 2600, 3500, 4400, 5300, 7000
        };
        int i;

        for (i = 0; i < 8; i++)
            c->vvtTable2RpmBins[i] = d[i];
    }
}

const char *ce_p2_vvt_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_vvt_och(const ce_engine *e, unsigned char *b)
{
    if (e->ig != 0)
        ce_ignidle_och_vvt(e->ig, b);
}
