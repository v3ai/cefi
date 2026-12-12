/* ce_p2_prot.c - tune page 2, area "protections: limp, oil pressure, launch, DFCO, shift": defaults, checks, output channels.
 * Misfire detection (diag): rusEFI's defaults are all zero (off); a zero filter constant stands for the library's built-in value,
 * so the factory tune holds those values (the limits begin above 0): the behaviour is rusEFI's. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"
#include "ce_fuelout.h"

void ce_p2_prot_defaults(ce_cfg *c)
{
    c->misfireConsecutiveCount = 1;
    c->misfireWindowFirings = 1;
    c->misfireK = 3.0f;
    c->misfireEmaAlphaDecel = 0.05f;
    c->misfireEmaAlphaAccel = 0.005f;
    c->misfireWobbleAlphaRise = 0.1f;
    c->misfireWobbleAlphaFall = 0.01f;
    CE_SETB(c, isInjectionEnabled, 1);
    CE_SETB(c, isIgnitionEnabled, 1);
    c->rpmHardLimit = 7000;
    c->rpmHardLimitHyst = 5;
    CE_SETB(c, cutFuelOnHardLimit, 1);
    CE_SETB(c, cutSparkOnHardLimit, 1);
    c->rpmSoftLimitTimingRetard = 20;
    {
        static const ce_t_S16 d[4] = {
            -20, 0, 40, 80
        };
        int i;

        for (i = 0; i < 4; i++)
            c->cltRevLimitRpmBins[i] = d[i];
    }
    c->boostCutPressure = 300.0f;
    c->boostCutPressureHyst = 40;
    c->minimumOilPressureTimeout = 5;
    {
        static const ce_t_U08 d[8] = {
            7, 8, 17, 26, 35, 44, 53, 70
        };
        int i;

        for (i = 0; i < 8; i++)
            c->minimumOilPressureBins[i] = d[i];
    }
    {
        static const ce_t_U08 d[4] = {
            7, 8, 38, 70
        };
        int i;

        for (i = 0; i < 4; i++)
            c->maximumOilPressureBins[i] = d[i];
    }
    c->maxInjectorDutyInstant = 110;
    c->maxInjectorDutySustained = 96;
    c->maxInjectorDutySustainedTimeout = 5;
    CE_SETB(c, isCylinderCleanupEnabled, 1);
    c->launchSpeedThreshold = 30;
    c->launchTpsThreshold = 3;
    c->torqueReductionActivationTemperature = 60;
    c->nitrousMinimumTps = 80;
    c->nitrousMinimumClt = 60;
    c->nitrousMaximumAfr = 140;
    c->nitrousActivationRpm = 4000;
    c->nitrousDeactivationRpm = 7000;
    c->nitrousDeactivationRpmWindow = 500;
    c->ALSMinRPM = 400;
    c->ALSMaxRPM = 3200;
    c->ALSMaxCLT = 105;
    c->ALSMaxTPS = 5;
    c->ALSMaxDuration = 3;
    {
        static const ce_t_U16 d[4] = {
            2, 5, 7, 10
        };
        int i;

        for (i = 0; i < 4; i++)
            c->alsFuelAdjustmentLoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[4] = {
            650, 800, 3750, 7000
        };
        int i;

        for (i = 0; i < 4; i++)
            c->alsFuelAdjustmentrpmBins[i] = d[i];
    }
    c->coastingFuelCutClt = 60;
    c->coastingFuelCutMap = 30;
    c->coastingFuelCutTps = 2;
    c->coastingFuelCutRpmHigh = 1500;
    c->coastingFuelCutRpmLow = 1300;
    c->lambdaProtectionMinRpm = 25;
    c->lambdaProtectionMinLoad = 6;
    c->lambdaProtectionMinTps = 50;
    c->lambdaProtectionTimeout = 5;
    c->lambdaProtectionRestoreRpm = 20;
    c->lambdaProtectionRestoreLoad = 3;
    c->lambdaProtectionRestoreTps = 20;
    {
        static const ce_t_U16 d[4] = {
            20, 40, 60, 80
        };
        int i;

        for (i = 0; i < 4; i++)
            c->lambdaMaxDeviationLoadBins[i] = d[i];
    }
    {
        static const ce_t_U16 d[4] = {
            1000, 2000, 3000, 4000
        };
        int i;

        for (i = 0; i < 4; i++)
            c->lambdaMaxDeviationRpmBins[i] = d[i];
    }
    c->rollingLaunchRpmWindow = 500;
    c->rollingLaunchMinArmRpm = 2500;
    c->rollingLaunchMaxRpm = 7000;
    c->rollingLaunchMinVss = 10;
    c->rollingLaunchTimingRetard = 10;
    c->rollingLaunchFuelAdderPercent = 5;
    c->rollingLaunchRampOutTime = 10;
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

void ce_p2_prot_och(const ce_engine *e, unsigned char *b)
{
    const ce_misfire *m = &e->misfire;

    if (e->fo != 0) {
        const ce_fuelout *o = e->fo;

        b[272] = (unsigned char)o->fuel_cut_reason;
        b[273] = (unsigned char)o->ign_cut_reason;
        b[274] = (unsigned char)o->limp_warn;
        put16(b, 276, (p_u32)o->launch_flags);
        b[278] = (unsigned char)o->trq_flags;
        b[279] = (unsigned char)o->nos_flags;
        b[280] = (unsigned char)o->als_flags;
        b[281] = (unsigned char)(o->dfco_active ? 1 : 0);
        put16(b, 282, scaled(o->rev_limit, 1.0f, 1));
        put16(b, 284, scaled(o->timing_retard, 0.01f, 1));
        put16(b, 286, scaled(o->fuel_correction, 0.01f, 1));
        put16(b, 288, scaled(o->time_since_cut, 0.1f, 0));
        put16(b, 290, scaled(o->launch_skip_ratio, 0.0001f, 0));
        put16(b, 292, scaled(o->als_fuel_correction, 0.1f, 1));
        put16(b, 294, scaled(o->als_timing_correction, 0.1f, 1));
        put16(b, 296, scaled(o->dfco_retard, 0.1f, 1));
        put16(b, 298, scaled(o->retard_threshold_rpm, 1.0f, 1));
    }

    b[1104] = (unsigned char)((m->active ? CE_MISFIRE_FL_ACTIVE : 0u) | (m->latched ? CE_MISFIRE_FL_LATCHED : 0u));
    put32(b, 1108, m->total_count);
    put32(b, 1112, ce_f32_to_bits(m->ema_us));
    put32(b, 1116, ce_f32_to_bits(m->last_seg_us));
    put32(b, 1120, ce_f32_to_bits(m->thresh_us));
    put32(b, 1124, ce_f32_to_bits(m->wobble_us));
    put32(b, 1128, ce_f32_to_bits(m->wobble_thresh_us));
}
