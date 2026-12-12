/* ce_p2_accel.c - tune page 2, area "accel": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"
#include "ce_fuelout.h"

void ce_p2_accel_defaults(ce_cfg *c)
{
    P_UNUSED(c);
    c->tpsAccelEnrichmentThreshold = 40.0f;
    c->tpsAccelFractionDivisor = 1.0f;
    {
        static const ce_t_F32 d[64] = {
            0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            17.0f, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            23.0f, 17.0f, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            28.0f, 23.0f, 17.0f, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            32.0f, 28.0f, 23.0f, 17.0f, 10.0f, 0.0f, 0.0f, 0.0f,
            35.0f, 32.0f, 28.0f, 23.0f, 17.0f, 10.0f, 0.0f, 0.0f,
            37.0f, 35.0f, 32.0f, 28.0f, 23.0f, 17.0f, 10.0f, 0.0f
        };
        int i;

        for (i = 0; i < 64; i++)
            c->tpsTpsAccelTable[i] = d[i];
    }
    {
        static const ce_t_F32 d[8] = {
            0.0f, 10.0f, 30.0f, 40.0f, 60.0f, 70.0f, 90.0f, 100.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->tpsTpsAccelFromRpmBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[8] = {
            0.0f, 10.0f, 30.0f, 40.0f, 60.0f, 70.0f, 90.0f, 100.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->tpsTpsAccelToRpmBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[4] = {
            13, 16, 75, 140
        };
        int i;

        for (i = 0; i < 4; i++)
            c->tpsTspCorrValuesBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[4] = {
            50, 50, 50, 50
        };
        int i;

        for (i = 0; i < 4; i++)
            c->tpsTspCorrValues[i] = d[i];
    }
    {
        static const ce_t_U08 d[4] = {
            13, 16, 75, 140
        };
        int i;

        for (i = 0; i < 4; i++)
            c->predictiveMapBlendDurationBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[4] = {
            50, 50, 50, 50
        };
        int i;

        for (i = 0; i < 4; i++)
            c->predictiveMapBlendDurationValues[i] = d[i];
    }
    {
        static const ce_t_S16 d[8] = {
            -40, -20, 0, 20, 40, 60, 80, 100
        };
        int i;

        for (i = 0; i < 8; i++)
            c->flexTransientCltBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[8] = {
            0, 14, 29, 43, 57, 71, 86, 100
        };
        int i;

        for (i = 0; i < 8; i++)
            c->flexTransientEthanolBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[64] = {
            50, 50, 50, 50, 50, 50, 50, 50,
            50, 50, 50, 50, 50, 50, 50, 50,
            50, 50, 50, 50, 50, 50, 50, 50,
            50, 50, 50, 50, 50, 50, 50, 50,
            50, 50, 50, 50, 50, 50, 50, 50,
            50, 50, 50, 50, 50, 50, 50, 50,
            50, 50, 50, 50, 50, 50, 50, 50,
            50, 50, 50, 50, 50, 50, 50, 50
        };
        int i;

        for (i = 0; i < 64; i++)
            c->flexAeMult[i] = d[i];
    }
    {
        static const ce_t_F32 d[8] = {
            1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->crankingCycleBins[i] = d[i];
    }
    {
        static const ce_t_S16 d[4] = {
            0, 20, 40, 60
        };
        int i;

        for (i = 0; i < 4; i++)
            c->crankingCycleFuelCltBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[32] = {
            27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f,
            27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f,
            27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f,
            27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f, 27.0f
        };
        int i;

        for (i = 0; i < 32; i++)
            c->crankingCycleBaseFuel[i] = d[i];
    }
    {
        static const ce_t_F32 d[8] = {
            -20.0f, -10.0f, 5.0f, 20.0f, 35.0f, 50.0f, 65.0f, 90.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->crankingFuelBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[8] = {
            2.79999995f, 2.20000005f, 1.79999995f, 1.54999995f, 1.29999995f, 1.10000002f, 1.0f, 1.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->crankingFuelCoef[i] = d[i];
    }
    {
        static const ce_t_U08 d[4] = {
            0, 35, 65, 100
        };
        int i;

        for (i = 0; i < 4; i++)
            c->crankingFuelFlexBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[32] = {
            140, 110, 90, 78, 65, 55, 50, 50,
            140, 110, 90, 78, 65, 55, 50, 50,
            140, 110, 90, 78, 65, 55, 50, 50,
            140, 110, 90, 78, 65, 55, 50, 50
        };
        int i;

        for (i = 0; i < 32; i++)
            c->crankingFuelFlexTable[i] = d[i];
    }
    {
        static const ce_t_F32 d[8] = {
            0.0f, 14.0f, 29.0f, 43.0f, 57.0f, 71.0f, 86.0f, 100.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->crankingTpsBins[i] = d[i];
    }
    {
        static const ce_t_F32 d[8] = {
            1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f
        };
        int i;

        for (i = 0; i < 8; i++)
            c->crankingTpsCoef[i] = d[i];
    }
}

const char *ce_p2_accel_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void put16(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
}

/* a real value as a scaled 16-bit channel: round to nearest, saturate */
static p_u32 scaled(float v, float per_count, int is_signed)
{
    float x = v / per_count;

    if (is_signed) {
        if (x < -32768.0f)
            x = -32768.0f;
        if (x > 32767.0f)
            x = 32767.0f;
    } else {
        if (x < 0.0f)
            x = 0.0f;
        if (x > 65535.0f)
            x = 65535.0f;
    }
    return (p_u32)ce_f2i_round(x) & 0xFFFFu;
}

void ce_p2_accel_och(const ce_engine *e, unsigned char *b)
{
    const ce_fuelout *o = e->fo;

    if (o == 0)
        return;
    put16(b, 1424, (p_u32)o->ae_flags);
    put16(b, 1426, scaled(o->ae_from, 0.01f, 1));
    put16(b, 1428, scaled(o->ae_to, 0.01f, 1));
    put16(b, 1430, scaled(o->ae_delta_tps, 0.01f, 1));
    put16(b, 1432, scaled(o->ae_extra_fuel, 0.001f, 1));
    put16(b, 1434, scaled(o->ae_value_from_table, 0.01f, 1));
    put16(b, 1436, scaled(o->ae_fractional_fuel, 0.001f, 1));
    put16(b, 1438, scaled(o->ae_accumulated, 0.001f, 1));
    put16(b, 1440, scaled(o->ae_max_per_cycle, 0.001f, 1));
    put16(b, 1442, (p_u32)o->ae_cycle_cnt & 0xFFFFu);
    put16(b, 1444, scaled(o->ae_lua_fuel, 0.001f, 1));
    put16(b, 1446, scaled(o->ae_flex_mult, 0.001f, 0));
    put16(b, 1448, scaled(o->map_effective, 0.1f, 1));
    put16(b, 1450, scaled(o->map_fallback, 0.1f, 1));
    put16(b, 1452, o->pred_timer_resets & 0xFFFFu);
}
