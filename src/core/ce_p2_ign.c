/* ce_p2_ign.c - tune page 2, area "ign": defaults, checks, output channels.
 * Defaults (ignidle, tune revision 9): rusEFI's setDefaultIgnition, setDefaultCranking, setDefaultIatTimingCorrection,
 * setDefaultCltTimingCorrection, setDefaultTrailingSparkTable, default_base_engine.cpp (traction control and antilag axes,
 * multispark), every enable bit off; the IAT timing table is non-zero as in rusEFI, where it has no enable bit. The values
 * are those of the ce_igx_defaults of port-ignidle (tests/fx_ignidle.c), stored in the tune's types: test_ignidle_defaults
 * compares them. (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_ignidle_out.h"
#include "ce_fmath.h"

void ce_p2_ign_defaults(ce_cfg *c)
{
    c->launchRpm = 3000;                /* default_base_engine.cpp: launchRpm 3000, launchRpmWindow 500 (protfuel) */
    c->launchRpmWindow = 500;
    c->multisparkSparkDuration = 1000;
    c->multisparkDwell = 2000;
    c->dwellDutyPercent = 50;
    c->multisparkMaxRpm = 30;
    c->multisparkMaxSparkingAngle = 30;
    c->multisparkMaxExtraSparkCount = 2;
    {
        static const ce_t_U16 d[4] = {
            0, 200, 400, 1000
        };
        int i;

        for (i = 0; i < 4; i++)
            c->crankingAdvanceBins[i] = d[i];
    }
    {
        static const ce_t_S16 d[64] = {
            0, 0, 0, 0, 0, -10, -20, -30, 0, 0, 0, 0, 
            0, -10, -20, -30, 0, 0, 0, 0, 0, -10, -20, -30, 
            0, 0, 0, 0, 0, -10, -20, -30, 0, 0, 0, 0, 
            0, -10, -20, -30, 0, 0, 0, 0, 0, -10, -20, -30, 
            0, 0, 0, 0, 0, -10, -20, -30, 0, 0, 0, 0, 
            0, 0, -10, -20
        };
        int i;

        for (i = 0; i < 64; i++)
            c->ignitionIatCorrTable[i] = d[i];
    }
    {
        static const ce_t_S16 d[5] = {
            -20, 0, 20, 40, 60
        };
        int i;

        for (i = 0; i < 5; i++)
            c->ignitionCltCorrTempBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[4] = {
            20, 50, 80, 100
        };
        int i;

        for (i = 0; i < 4; i++)
            c->ignTrimLoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[4] = {
            1000, 3000, 5000, 7000
        };
        int i;

        for (i = 0; i < 4; i++)
            c->ignTrimRpmBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[6] = {
            90, 95, 100, 110, 115, 120
        };
        int i;

        for (i = 0; i < 6; i++)
            c->tractionControlSlipBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[4] = {
            2, 5, 7, 10
        };
        int i;

        for (i = 0; i < 4; i++)
            c->alsIgnRetardLoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[4] = {
            650, 800, 3750, 7000
        };
        int i;

        for (i = 0; i < 4; i++)
            c->alsIgnRetardrpmBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[8] = {
            0, 1000, 2000, 3000, 4000, 5000, 6000, 7000
        };
        int i;

        for (i = 0; i < 8; i++)
            c->sparkDwellRpmBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[8] = {
            400, 400, 400, 400, 400, 400, 400, 400
        };
        int i;

        for (i = 0; i < 8; i++)
            c->sparkDwellValues[i] = d[i];
    }
    {
        static const ce_t_U08 d[8] = {
            0, 4, 8, 12, 16, 20, 24, 28
        };
        int i;

        for (i = 0; i < 8; i++)
            c->idleAdvanceBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[8] = {
            0, 4, 8, 12, 16, 20, 24, 28
        };
        int i;

        for (i = 0; i < 8; i++)
            c->ignitionIatCorrLoadBins[i] = d[i];
    }
    {
        static const ce_t_S08 d[8] = {
            -40, 0, 10, 20, 30, 40, 50, 60
        };
        int i;

        for (i = 0; i < 8; i++)
            c->ignitionIatCorrTempBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[5] = {
            0, 7, 14, 21, 28
        };
        int i;

        for (i = 0; i < 5; i++)
            c->ignitionCltCorrLoadBins[i] = d[i];
    }
    {
        static const ce_t_S08 d[16] = {
            70, 90, 100, 120, 70, 90, 100, 120, 70, 90, 100, 120, 
            70, 90, 100, 120
        };
        int i;

        for (i = 0; i < 16; i++)
            c->trailingSparkTable[i] = d[i];
    }
    {
        static const ce_t_U08 d[4] = {
            4, 9, 15, 20
        };
        int i;

        for (i = 0; i < 4; i++)
            c->trailingSparkLoadBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[4] = {
            13, 16, 75, 140
        };
        int i;

        for (i = 0; i < 4; i++)
            c->trailingSparkRpmBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[6] = {
            10, 30, 55, 75, 100, 120
        };
        int i;

        for (i = 0; i < 6; i++)
            c->tractionControlSpeedBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[8] = {
            80, 90, 100, 110, 120, 130, 140, 150
        };
        int i;

        for (i = 0; i < 8; i++)
            c->dwellVoltageCorrVoltBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[8] = {
            50, 50, 50, 50, 50, 50, 50, 50
        };
        int i;

        for (i = 0; i < 8; i++)
            c->dwellVoltageCorrValues[i] = d[i];
    }
}

const char *ce_p2_ign_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_ign_och(const ce_engine *e, unsigned char *b)
{
    if (e->ig != 0)
        ce_ignidle_och_ign(e->ig, b);
}
