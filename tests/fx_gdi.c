/* fx_gdi.c - the old float settings of the GDI libraries (the fixture of the ported tests), see fx_gdi.h. */
#include <string.h>
#include "t.h"
#include "fx_gdi.h"
#include "ce_fmath.h"

/* ---- port-gdi's defaults (ce_hpfp.c, ce_gdi.c) */

static void lin_curve(float *a, int n, float from, float to, float prec)
{
    int i;
    float slope = (to - from) / (float)(n - 1);

    for (i = 0; i < n; i++) {
        float v = slope * (float)i + from;

        a[i] = (float)ce_f2i_round(v / prec) * prec;
    }
}

void ce_hpfp_defaults(ce_hpfp_cfg *c)
{
    static const float qty[CE_HPFP_LOBE_PROFILE_SIZE] = {
        0.0f, 1.0f, 4.5f, 9.5f, 16.5f, 25.0f, 34.5f, 45.0f,
        55.0f, 65.5f, 75.0f, 83.5f, 90.5f, 95.5f, 99.0f, 100.0f };
    static const float ang3[CE_HPFP_LOBE_PROFILE_SIZE] = {
        0.0f, 7.5f, 16.5f, 24.0f, 32.0f, 40.0f, 48.0f, 56.0f,
        64.0f, 72.0f, 80.0f, 88.0f, 96.0f, 103.5f, 112.5f, 120.0f };
    static const float rpm10[CE_HPFP_TARGET_SIZE] = {
        650.0f, 800.0f, 1450.0f, 2100.0f, 2750.0f, 3400.0f, 4050.0f, 4700.0f, 5350.0f, 7000.0f };
    int i, j;
    float mult;

    c->cam_lobes = 3;
    c->cam = CE_HPFP_CAM_NONE;
    c->peak_pos = 10;
    c->min_angle = 10;
    c->activation_angle = 30;
    c->pump_volume = 0.290f;
    c->pid_p = 0.01f;
    c->pid_i = 0.0003f;
    c->target_decay = 2000.0f;
    c->cylinders = 4;
    mult = 3.0f / (float)c->cam_lobes;
    for (i = 0; i < CE_HPFP_LOBE_PROFILE_SIZE; i++) {
        c->lobe_qty[i] = qty[i];
        c->lobe_angle[i] = mult * ang3[i];
    }
    lin_curve(c->dead_volts, CE_HPFP_DEADTIME_SIZE, 8.0f, 16.0f, 0.5f);
    for (i = 0; i < CE_HPFP_DEADTIME_SIZE; i++) {
        c->dead_volts[i] = (float)ce_f2i(c->dead_volts[i]);
        c->dead_ms[i] = 0.0f;
    }
    for (i = 0; i < CE_HPFP_TARGET_SIZE; i++) {
        c->target_rpm[i] = rpm10[i];
        for (j = 0; j < CE_HPFP_TARGET_SIZE; j++)
            c->target[i][j] = 5000.0f;
    }
    lin_curve(c->target_load, CE_HPFP_TARGET_SIZE, 0.0f, 180.0f, 1.0f);
    for (i = 0; i < CE_HPFP_COMP_RPM_SIZE; i++)
        c->comp_rpm[i] = rpm10[i];
    lin_curve(c->comp_load, CE_HPFP_COMP_SIZE, 0.005f, 0.120f, 0.001f);
    for (i = 0; i < CE_HPFP_COMP_SIZE; i++)
        for (j = 0; j < CE_HPFP_COMP_RPM_SIZE; j++)
            c->comp[i][j] = 0.0f;
}

void ce_gdi_defaults(ce_gdi_cfg *c)
{
    c->external_module = 0;
    c->hvolt = 65;
    c->i_boost = 13000;
    c->i_peak = 9400;
    c->i_hold = 3700;
    c->t_min_boost = 100;
    c->t_max_boost = 400;
    c->t_peak_off = 10;
    c->t_peak_tot = 700;
    c->t_bypass = 10;
    c->t_hold_off = 60;
    c->t_hold_tot = 10000;
    c->hpfp_i_peak = 5.0f;
    c->hpfp_i_hold = 3.0f;
    c->hpfp_i_hold_off = 10;
    c->hpfp_max_hold = 10;
}

void ce_gdi_flow_defaults(ce_gdi_flow_cfg *c)
{
    int i, j;

    for (i = 0; i < CE_GDI_MC_SIZE; i++)
        for (j = 0; j < CE_GDI_MC_SIZE; j++)
            c->mc[i][j] = 1.0f;
    lin_curve(c->mc_mass_mg, CE_GDI_MC_SIZE, 0.0f, 500.0f, 10.0f);
    lin_curve(c->mc_bar, CE_GDI_MC_SIZE, 0.0f, 300.0f, 25.0f);
    for (i = 0; i < CE_GDI_LIN_SIZE; i++)
        for (j = 0; j < CE_GDI_LIN_SIZE; j++)
            c->lin[i][j] = 0.0f;
    lin_curve(c->lin_mass_mg, CE_GDI_LIN_SIZE, 0.0f, 500.0f, 10.0f);
    lin_curve(c->lin_bar, CE_GDI_LIN_SIZE, 0.0f, 300.0f, 25.0f);
}

void ce_gdi_lag_defaults(ce_gdi_lag_cfg *c)
{
    static const float batt[CE_GDI_LAG_BATT] = { 6.0f, 8.0f, 10.0f, 11.0f, 12.0f, 13.0f, 14.0f, 15.0f };
    static const float lag[CE_GDI_LAG_PRESS][CE_GDI_LAG_BATT] = {
        { 4.240f, 2.483f, 1.739f, 1.501f, 1.308f, 1.149f, 0.964f, 0.913f },
        { 3.084f, 1.641f, 1.149f, 1.194f, 0.992f, 0.759f, 0.637f, 0.603f }
    };
    int i, j;

    c->press_kpa[0] = 206.843f;
    c->press_kpa[1] = 413.685f;
    for (i = 0; i < CE_GDI_LAG_BATT; i++)
        c->batt_v[i] = batt[i];
    for (i = 0; i < CE_GDI_LAG_PRESS; i++)
        for (j = 0; j < CE_GDI_LAG_BATT; j++)
            c->ms[i][j] = lag[i][j];
    c->abs_for_lag = 0;
}

/* ---- the fixture into the tune */

static p_s32 rn(float v, float scale)
{
    return ce_f2i_round(v / scale);
}

static p_u8 u8(p_s32 v)
{
    return (p_u8)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

static p_s8 s8(p_s32 v)
{
    return (p_s8)(v < -128 ? -128 : (v > 127 ? 127 : v));
}

static p_u16 u16(p_s32 v)
{
    return (p_u16)(v < 0 ? 0 : (v > 65535 ? 65535 : v));
}

static p_s16 s16(p_s32 v)
{
    return (p_s16)(v < -32768 ? -32768 : (v > 32767 ? 32767 : v));
}

void fx_hpfp_sync(ce_cfg *t, const ce_hpfp_cfg *c)
{
    int i, j;

    t->hpfpCamLobes = u8(c->cam_lobes);
    t->hpfpCam = u8(c->cam);
    t->hpfpPeakPos = s16(c->peak_pos);
    t->hpfpMinAngle = u8(c->min_angle);
    t->hpfpActivationAngle = u8(c->activation_angle);
    t->hpfpPumpVolume = u16(rn(c->pump_volume, 0.001f));
    t->hpfpPidP = u16(rn(c->pid_p, 0.001f));
    t->hpfpPidI = u16(rn(c->pid_i, 0.00001f));
    t->hpfpTargetDecay = u16(rn(c->target_decay, 1.0f));
    t->cylinders = u8(c->cylinders);
    for (i = 0; i < CE_HPFP_LOBE_PROFILE_SIZE; i++) {
        t->hpfpLobeProfileQuantityBins[i] = u8(rn(c->lobe_qty[i], 0.5f));
        t->hpfpLobeProfileAngle[i] = u8(rn(c->lobe_angle[i], 0.5f));
    }
    for (i = 0; i < CE_HPFP_DEADTIME_SIZE; i++) {
        t->hpfpDeadtimeVoltsBins[i] = u8(rn(c->dead_volts[i], 1.0f));
        t->hpfpDeadtimeMS[i] = u16(rn(c->dead_ms[i], 0.001f));
    }
    for (i = 0; i < CE_HPFP_TARGET_SIZE; i++) {
        t->hpfpTargetLoadBins[i] = u16(rn(c->target_load[i], 0.1f));
        t->hpfpTargetRpmBins[i] = u8(rn(c->target_rpm[i], 50.0f));
        for (j = 0; j < CE_HPFP_TARGET_SIZE; j++)
            t->hpfpTarget[i * CE_HPFP_TARGET_SIZE + j] = u16(rn(c->target[i][j], 1.0f));
    }
    for (i = 0; i < CE_HPFP_COMP_SIZE; i++) {
        t->hpfpCompensationLoadBins[i] = u16(rn(c->comp_load[i], 0.001f));
        for (j = 0; j < CE_HPFP_COMP_RPM_SIZE; j++)
            t->hpfpCompensation[i * CE_HPFP_COMP_RPM_SIZE + j] = s8(rn(c->comp[i][j], 1.0f));
    }
    for (j = 0; j < CE_HPFP_COMP_RPM_SIZE; j++)
        t->hpfpCompensationRpmBins[j] = u8(rn(c->comp_rpm[j], 50.0f));
}

void fx_gdi_sync(ce_cfg *t, const ce_gdi_cfg *c)
{
    CE_SETB(t, externalRusEfiGdiModule, c->external_module ? 1 : 0);
    t->mc33_hvolt = u8(c->hvolt);
    t->mc33_i_boost = u16(c->i_boost);
    t->mc33_i_peak = u16(c->i_peak);
    t->mc33_i_hold = u16(c->i_hold);
    t->mc33_t_min_boost = u16(c->t_min_boost);
    t->mc33_t_max_boost = u16(c->t_max_boost);
    t->mc33_t_peak_off = u16(c->t_peak_off);
    t->mc33_t_peak_tot = u16(c->t_peak_tot);
    t->mc33_t_bypass = u16(c->t_bypass);
    t->mc33_t_hold_off = u16(c->t_hold_off);
    t->mc33_t_hold_tot = u16(c->t_hold_tot);
    t->mc33_hpfp_i_peak = u8(rn(c->hpfp_i_peak, 0.1f));
    t->mc33_hpfp_i_hold = u8(rn(c->hpfp_i_hold, 0.1f));
    t->mc33_hpfp_i_hold_off = u8(c->hpfp_i_hold_off);
    t->mc33_hpfp_max_hold = u8(c->hpfp_max_hold);
}

void fx_flow_sync(ce_cfg *t, const ce_gdi_flow_cfg *f)
{
    int i, j;

    for (i = 0; i < CE_GDI_MC_SIZE; i++) {
        t->hpfpFuelMassCompensationFuelMass[i] = u16(rn(f->mc_mass_mg[i], 0.01f));
        t->hpfpFuelMassCompensationFuelPressure[i] = u16(rn(f->mc_bar[i], 0.1f));
        for (j = 0; j < CE_GDI_MC_SIZE; j++)
            t->hpfpFuelMassCompensation[i * CE_GDI_MC_SIZE + j] = u16(rn(f->mc[i][j], 0.01f));
    }
    for (i = 0; i < CE_GDI_LIN_SIZE; i++) {
        t->injectorFlowLinearizationFuelMassBins[i] = u16(rn(f->lin_mass_mg[i], 0.01f));
        t->injectorFlowLinearizationPressureBins[i] = u16(rn(f->lin_bar[i], 0.1f));
        for (j = 0; j < CE_GDI_LIN_SIZE; j++)
            t->injectorFlowLinearization[i * CE_GDI_LIN_SIZE + j] = u16(rn(f->lin[i][j], 0.01f));
    }
}

void fx_lag_sync(ce_cfg *t, const ce_gdi_lag_cfg *l)
{
    int i, j;

    for (i = 0; i < CE_GDI_LAG_PRESS; i++) {
        p_s32 r = rn(l->press_kpa[i], 0.1f);

        t->injector_battLagCorrPressBins[i] = (p_u32)(r < 0 ? 0 : r);
        for (j = 0; j < CE_GDI_LAG_BATT; j++)
            t->injector_battLagCorrTable[i * CE_GDI_LAG_BATT + j] = s16(rn(l->ms[i][j], 0.01f));
    }
    for (j = 0; j < CE_GDI_LAG_BATT; j++)
        t->injector_battLagCorrBattBins[j] = s16(rn(l->batt_v[j], 0.01f));
    CE_SETB(t, useAbsolutePressureForLagTime, l->abs_for_lag ? 1 : 0);
}
