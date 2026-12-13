/* ce_p2_gdi.c - tune page 2, area "gdi": defaults, checks, output channels.
 * Defaults (gdi, tune revision 16): rusEFI's setDefaultHPFP and setGdiDefaults (default_base_engine.cpp: the pump of three lobes
 * on no cam, 0.29 cc, P 0.01, I 0.0003, target 5000 kPa), the Bosch HDEV 5 lobe profile and MC33816 settings of
 * setBoschHDEV_5_injectors (custom_engine.cpp), and the compensation tables' setLinearCurve and setTable calls. (C) rusEFI
 * contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"
#include "ce_gdi.h"
#include "ce_hpfp.h"

/* setLinearCurve: interpolateMsg line from `from` at 0 to `to` at n-1, efiRound(prec) */
static float lin(int i, int n, float from, float to, float prec)
{
    float slope = (to - from) / (float)(n - 1);
    float v = slope * (float)i + from;

    return (float)ce_f2i_round(v / prec) * prec;
}

void ce_p2_gdi_defaults(ce_cfg *c)
{
    /* Bosch HDEV 5 / three-lobe pump profile (custom_engine.cpp setBoschHDEV_5_injectors): quantity in %, angle in deg for
       three lobes (scaled to the cam lobes by 3 / lobes, one here) */
    static const ce_t_U08 qty[CE_HPFP_LOBE_PROFILE_SIZE] = {
        0, 2, 9, 19, 33, 50, 69, 90, 110, 131, 150, 167, 181, 191, 198, 200 };          /* x0.5 */
    static const ce_t_U08 ang3[CE_HPFP_LOBE_PROFILE_SIZE] = {
        0, 15, 33, 48, 64, 80, 96, 112, 128, 144, 160, 176, 192, 207, 225, 240 };       /* x0.5 */
    /* setRpmTableBin for 10 cells (800 .. 7000): 650, 800, 1450, ... 5350, 7000, in steps of 50 */
    static const ce_t_U08 rpm10[CE_HPFP_TARGET_SIZE] = { 13, 16, 29, 42, 55, 68, 81, 94, 107, 140 };
    int i, j;

    c->hpfpCamLobes = 3;               /* setDefaultHPFP (not in the unit tests) */
    c->hpfpCam = CE_HPFP_CAM_NONE;
    c->hpfpPeakPos = 10;
    c->hpfpMinAngle = 10;
    c->hpfpActivationAngle = 30;
    c->hpfpPumpVolume = 290;           /* 0.290 cc */
    c->hpfpPidP = 10;                  /* 0.01 */
    c->hpfpPidI = 30;                  /* 0.0003 */
    c->hpfpTargetDecay = 2000;
    for (i = 0; i < CE_HPFP_LOBE_PROFILE_SIZE; i++) {
        c->hpfpLobeProfileQuantityBins[i] = qty[i];
        c->hpfpLobeProfileAngle[i] = ang3[i];
    }
    /* setLinearCurve(hpfpDeadtimeVoltsBins, 8, 16, 0.5), stored in a uint8: truncated */
    for (i = 0; i < CE_HPFP_DEADTIME_SIZE; i++) {
        c->hpfpDeadtimeVoltsBins[i] = (ce_t_U08)ce_f2i(lin(i, CE_HPFP_DEADTIME_SIZE, 8.0f, 16.0f, 0.5f));
        c->hpfpDeadtimeMS[i] = 0;
    }
    for (i = 0; i < CE_HPFP_TARGET_SIZE; i++) {
        c->hpfpTargetRpmBins[i] = rpm10[i];
        c->hpfpCompensationRpmBins[i] = rpm10[i];
        /* setLinearCurve(hpfpTargetLoadBins, 0, 180, 1), x0.1 */
        c->hpfpTargetLoadBins[i] = (ce_t_U16)ce_f2i_round(lin(i, CE_HPFP_TARGET_SIZE, 0.0f, 180.0f, 1.0f) * 10.0f);
        /* setLinearCurve(hpfpCompensationLoadBins, 0.005, 0.120, 0.001), x0.001 */
        c->hpfpCompensationLoadBins[i] = (ce_t_U16)ce_f2i_round(lin(i, CE_HPFP_COMP_SIZE, 0.005f, 0.120f, 0.001f) * 1000.0f);
        for (j = 0; j < CE_HPFP_TARGET_SIZE; j++) {
            c->hpfpTarget[i * CE_HPFP_TARGET_SIZE + j] = 5000;      /* setTable(hpfpTarget, 5000) */
            c->hpfpCompensation[i * CE_HPFP_COMP_RPM_SIZE + j] = 0;
        }
    }
    /* the mass compensation: setTable(hpfpFuelMassCompensation, 1), setLinearCurve(..FuelMass, 0, 500, 10) mg and
       (..FuelPressure, 0, 300, 25) bar */
    for (i = 0; i < CE_GDI_MC_SIZE; i++) {
        c->hpfpFuelMassCompensationFuelMass[i] =
            (ce_t_U16)ce_f2i_round(lin(i, CE_GDI_MC_SIZE, 0.0f, 500.0f, 10.0f) * 100.0f);
        c->hpfpFuelMassCompensationFuelPressure[i] =
            (ce_t_U16)ce_f2i_round(lin(i, CE_GDI_MC_SIZE, 0.0f, 300.0f, 25.0f) * 10.0f);
        for (j = 0; j < CE_GDI_MC_SIZE; j++)
            c->hpfpFuelMassCompensation[i * CE_GDI_MC_SIZE + j] = 100;
    }
    /* the MC33816 and the external module: a Hellen 8ch sets externalRusEfiGdiModule, off otherwise */
    c->mc33_hvolt = 65;
    c->mc33_i_boost = 13000;
    c->mc33_i_peak = 9400;
    c->mc33_i_hold = 3700;
    c->mc33_t_min_boost = 100;
    c->mc33_t_max_boost = 400;
    c->mc33_t_peak_off = 10;
    c->mc33_t_peak_tot = 700;
    c->mc33_t_bypass = 10;
    c->mc33_t_hold_off = 60;
    c->mc33_t_hold_tot = 10000;
    c->mc33_hpfp_i_peak = 50;          /* 5.0 A, not mA like above */
    c->mc33_hpfp_i_hold = 30;          /* 3.0 A */
    c->mc33_hpfp_i_hold_off = 10;      /* us */
    c->mc33_hpfp_max_hold = 10;        /* this value in ms not us */
}

const char *ce_p2_gdi_check(const ce_cfg *c)
{
    /* rusEFI's validateGdi and the axis checks of validateConfig apply to a pump that is set up */
    if (c->hpfpCamLobes == 0)
        return 0;
    if (!ce_hpfp_validate(c))
        return "high pressure pump: the lobe profile must end at 360 / lobes degrees and its axes must ascend";
    if (!ce_gdi_flow_validate(c))
        return "high pressure pump: the fuel mass compensation axes must ascend";
    return 0;
}

static void p16(unsigned char *b, int off, p_s32 v)
{
    p_u32 u = (p_u32)v;

    b[off] = (unsigned char)(u & 0xFFu);
    b[off + 1] = (unsigned char)((u >> 8) & 0xFFu);
}

static void pf(unsigned char *b, int off, float v)
{
    p_u32 u = ce_f32_to_bits(ce_fisnan(v) ? 0.0f : v);

    p16(b, off, (p_s32)(u & 0xFFFFu));
    p16(b, off + 2, (p_s32)((u >> 16) & 0xFFFFu));
}

void ce_p2_gdi_och(const ce_engine *e, unsigned char *b)
{
    const ce_gdi_out *o = e->gdi;
    const ce_hpfp *h;

    if (o == 0)
        return;
    h = o->h;
    if (h != 0) {
        pf(b, 880, h->requested_pump);
        pf(b, 884, h->fuel_requested_percent);
        pf(b, 888, h->fuel_requested_percent_pi);
        pf(b, 892, h->pressure_target_kpa);
        pf(b, 896, h->p_control_percent);
        pf(b, 900, h->i_control_percent);
        pf(b, 904, (float)h->next_lobe);
        pf(b, 908, h->di_next_start);
        pf(b, 912, h->activation_phase);
        pf(b, 916, h->deactivation_phase);
        b[920] = (unsigned char)((h->no_valve ? CE_GDIF_NO_VALVE : 0u) | (h->angle_above_min ? CE_GDIF_ANGLE_MIN : 0u) |
                                 (h->is_active ? CE_GDIF_ACTIVE : 0u) | (h->valve_state ? CE_GDIF_VALVE_ON : 0u));
    }
    if (o->fp_ok)
        p16(b, 922, ce_clamp(ce_f2i_round(o->fp_kpa / 0.1f), -32768L, 32767L));
    p16(b, 924, ce_clamp(ce_f2i_round(o->fp_raw_v / 0.001f), -32768L, 32767L));
    p16(b, 926, (p_s32)o->status);
}
