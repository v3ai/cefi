/* ce_p2_fuel2.c - tune page 2, area "fuel 2: long-term trim, blends, second tables, injection timing": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"
#include "ce_fuelout.h"

void ce_p2_fuel2_defaults(ce_cfg *c)
{
    int ph;

    for (ph = 0; ph < 256; ph++)
        c->injectionPhase[ph] = -400;     /* PORT_INJECTION_OFFSET (default_base_engine.cpp) */
    P_UNUSED(c);
    CE_SETB(c, ltft_enabled, 1);
    c->ltft_deadband = 5;
    c->ltft_maxAdd = 125;
    c->ltft_maxRemove = 125;
    c->ltft_timeConstant1 = 30000;
    c->ltft_timeConstant2 = 15000;
    c->ltft_timeConstant3 = 300;
    c->ltft_timeConstant4 = 3000;
    {
        static const ce_t_U16 d[6] = {
            0, 20, 40, 60, 80, 100
        };
        int i;

        for (i = 0; i < 6; i++)
            c->injectorStagingLoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[6] = {
            650, 800, 2200, 3600, 5000, 7000
        };
        int i;

        for (i = 0; i < 6; i++)
            c->injectorStagingRpmBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[16] = {
            10, 20, 30, 40, 50, 60, 70, 80,
            90, 100, 110, 120, 130, 140, 150, 160
        };
        int i;

        for (i = 0; i < 16; i++)
            c->injPhaseLoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[16] = {
            650, 800, 1100, 1400, 1700, 2000, 2300, 2600,
            2900, 3200, 3500, 3800, 4100, 4400, 4700, 7000
        };
        int i;

        for (i = 0; i < 16; i++)
            c->injPhaseRpmBins[i] = d[i];
    }
    c->noFuelTrimAfterDfcoTime = 50;
    c->stft_maxIdleRegionRpm = 20;
    c->stft_maxOverrunLoad = 35;
    c->stft_minPowerLoad = 85;
    c->stft_deadband = 5;
    c->stft_minClt = 60;
    c->stft_minAfr = 120;
    c->stft_maxAfr = 170;
    c->stft_startupDelay = 60;
    c->stft_cellCfgs1_maxAdd = 50;
    c->stft_cellCfgs1_maxRemove = 50;
    c->stft_cellCfgs1_timeConstant = 300;
    c->stft_cellCfgs2_maxAdd = 50;
    c->stft_cellCfgs2_maxRemove = 50;
    c->stft_cellCfgs2_timeConstant = 300;
    c->stft_cellCfgs3_maxAdd = 50;
    c->stft_cellCfgs3_maxRemove = 50;
    c->stft_cellCfgs3_timeConstant = 300;
    c->stft_cellCfgs4_maxAdd = 50;
    c->stft_cellCfgs4_maxRemove = 50;
    c->stft_cellCfgs4_timeConstant = 300;
    c->cylinderBankSelect1 = 0;
    c->cylinderBankSelect2 = 0;
    c->cylinderBankSelect3 = 0;
    c->cylinderBankSelect4 = 0;
    c->cylinderBankSelect5 = 0;
    c->cylinderBankSelect6 = 0;
    c->cylinderBankSelect7 = 0;
    c->cylinderBankSelect8 = 0;
    c->cylinderBankSelect9 = 0;
    c->cylinderBankSelect10 = 0;
    c->cylinderBankSelect11 = 0;
    c->cylinderBankSelect12 = 0;
    c->injectorSecondary_flow = 200.0f;
    /* the primary injector's deadtime (setBosch02880155868: the same table as the secondary's, rounded to the stored 0.01 ms and
       0.1 kPa), the flow linearization (setLinearCurve(...FuelMassBins, 0, 500, 10), (...PressureBins, 0, 300, 25), the table 0),
       the reference pressure rusEFI's engine defaults give (300 kPa) and the modes at None, Absolute. rusEFI's setGdiDefaults
       (the GDI preset, applied by a board or preset) sets the lag table to a flat 0.2 ms, the reference to 10000 kPa and
       ICM_SensedRailPressure instead */
    {
        static const ce_t_S16 bb[8] = { 600, 800, 1000, 1100, 1200, 1300, 1400, 1500 };
        static const ce_t_S16 lag[16] = { 424, 248, 174, 150, 131, 115, 96, 91, 308, 164, 115, 119, 99, 76, 64, 60 };
        int i;

        for (i = 0; i < 8; i++)
            c->injector_battLagCorrBattBins[i] = bb[i];
        for (i = 0; i < 16; i++)
            c->injector_battLagCorrTable[i] = lag[i];
        c->injector_battLagCorrPressBins[0] = 2068;
        c->injector_battLagCorrPressBins[1] = 4137;
        c->injectorFlowLinearizationFuelMassBins[0] = 0;
        c->injectorFlowLinearizationFuelMassBins[1] = 50000;
        c->injectorFlowLinearizationPressureBins[0] = 0;
        c->injectorFlowLinearizationPressureBins[1] = 3000;
        c->fuelReferencePressure = 300.0f;
    }
    {
        static const ce_t_S16 d[8] = {
            600, 800, 1000, 1100, 1200, 1300, 1400, 1500
        };
        int i;

        for (i = 0; i < 8; i++)
            c->injectorSecondary_battLagCorrBattBins[i] = d[i];
    }
    {
        static const ce_t_U32 d[2] = {
            2068, 4137
        };
        int i;

        for (i = 0; i < 2; i++)
            c->injectorSecondary_battLagCorrPressBins[i] = d[i];
    }
    {
        static const ce_t_S16 d[16] = {
            424, 248, 174, 150, 131, 115, 96, 91,
            308, 164, 115, 119, 99, 76, 64, 60
        };
        int i;

        for (i = 0; i < 16; i++)
            c->injectorSecondary_battLagCorrTable[i] = d[i];
    }
    {
        static const ce_t_U16 d[4] = {
            20, 50, 80, 100
        };
        int i;

        for (i = 0; i < 4; i++)
            c->fuelTrimLoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[4] = {
            1000, 3000, 5000, 7000
        };
        int i;

        for (i = 0; i < 4; i++)
            c->fuelTrimRpmBins[i] = d[i];
    }
}

const char *ce_p2_fuel2_check(const ce_cfg *c)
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

void ce_p2_fuel2_och(const ce_engine *e, unsigned char *b)
{
    const ce_fuelout *o = e->fo;

    if (o == 0)
        return;
    b[408] = (unsigned char)o->ltft_flags;
    b[409] = (unsigned char)((o->lambda_cut ? 1u : 0u) | (o->lambda_good ? 2u : 0u));
    b[410] = (unsigned char)o->roll_flags;
    b[411] = (unsigned char)o->stft_correction_state;
    b[412] = (unsigned char)o->stft_learning_state[0];
    b[413] = (unsigned char)o->stft_learning_state[1];
    b[414] = (unsigned char)o->stft_bin;
    b[415] = (unsigned char)o->stft_learning_bin;
    put16(b, 416, scaled(o->stft_error[0], 0.0001f, 1));
    put16(b, 418, scaled(o->stft_error[1], 0.0001f, 1));
    put16(b, 420, scaled(o->stft_correction[0], 0.0001f, 0));
    put16(b, 422, scaled(o->stft_correction[1], 0.0001f, 0));
    put16(b, 424, scaled(o->lambda_time_since_good, 0.1f, 0));
    put16(b, 426, scaled(o->stage2_fraction, 0.0001f, 0));
    put16(b, 428, scaled(o->stage2_duration_ms, 0.001f, 0));
    put16(b, 430, scaled(o->stage2_duty, 0.01f, 0));
    put16(b, 432, scaled(o->injection_offset, 0.1f, 1));
    put16(b, 434, scaled(o->roll_skip_ratio, 0.0001f, 0));
    put16(b, 436, scaled(o->roll_retard, 0.1f, 1));
    put16(b, 438, scaled(o->roll_target_rpm, 1.0f, 0));
    put16(b, 440, scaled(o->roll_captured_rpm, 1.0f, 0));
    put16(b, 442, scaled(o->ltft_correction[0], 0.0001f, 0));
    put16(b, 444, scaled(o->ltft_correction[1], 0.0001f, 0));
}
