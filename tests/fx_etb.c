/* fx_etb.c - the old float/int settings of the electronic throttle library (the fixture of the ported tests), see fx_etb.h. */
#include <string.h>
#include "t.h"
#include "fx_etb.h"
#include "ce_fmath.h"

static p_s8 f2s8(float x)
{
    p_s32 v = ce_f2i(x);
    if (v < -128)
        v = -128;
    if (v > 127)
        v = 127;
    return (p_s8)v;
}

static p_s16 f2s16_round(float x)
{
    p_s32 v = ce_f2i_round(x);
    if (v < -32768)
        v = -32768;
    if (v > 32767)
        v = 32767;
    return (p_s16)v;
}

static float efi_round(float value, float precision)
{
    return (float)ce_f2i_round(value / precision) * precision;
}

static float lin_curve(int i, int n, float from, float to, float precision)
{
    float a = (from - to) / (0.0f - (float)(n - 1));
    float b = from - a * 0.0f;
    return efi_round(a * (float)i + b, precision);
}

static void rpm_bins_x100(p_u8 *array, int size)
{
    int i, step;
    float idle = 800.0f, top = 7000.0f;

    array[0] = (p_u8)ce_f2u((float)ce_f2i_round((idle - 150.0f) / 100.0f));
    step = (int)ce_f2i(efi_round((top - idle) / (float)(size - 2), 50.0f) - 150.0f);
    for (i = 1; i < size - 1; i++)
        array[i] = (p_u8)ce_f2u((float)ce_f2i_round((idle + (float)(step * (i - 1))) / 100.0f));
    array[size - 1] = (p_u8)ce_f2u((float)ce_f2i_round(top / 100.0f));
}

static const float default_bias_bins[CE_ETB_BIAS_LEN] = {
    0.0f, 1.0f, 2.0f, 4.0f, 7.0f, 98.0f, 99.0f, 100.0f
};
static const float default_bias_values[CE_ETB_BIAS_LEN] = {
    -20.0f, -18.0f, -17.0f, 0.0f, 20.0f, 21.0f, 22.0f, 25.0f
};

void fx_etb_defaults(ce_etb_cfg *c)
{
    int r, k;

    memset(c, 0, sizeof(*c));
    c->idle_range = 15.0f;
    for (r = 0; r < CE_PEDAL_SIZE; r++)
        c->pedal_bins[r] = (p_u8)ce_f2u(lin_curve(r, CE_PEDAL_SIZE, 0.0f, 100.0f, 1.0f));
    rpm_bins_x100(c->pedal_rpm_bins, CE_PEDAL_RPM_SIZE);
    for (r = 0; r < CE_PEDAL_SIZE; r++)
        for (k = 0; k < CE_PEDAL_RPM_SIZE; k++)
            c->pedal_table[r][k] = c->pedal_bins[r];
    c->funcs[0] = CE_DC_THROTTLE1;
    c->funcs[1] = CE_DC_THROTTLE2;
    c->freq = CE_ETB_DEFAULT_PWM_HZ;
    c->etb.p = 1.0f;
    c->etb.i = 10.0f;
    c->etb.d = 0.05f;
    c->etb.offset = 0;
    c->etb.period_ms = 0;
    c->etb.min_value = -100;
    c->etb.max_value = 100;
    c->iterm_min = -30;
    c->iterm_max = 30;
    c->jam_threshold = 10;
    for (k = 0; k < CE_ETB_BIAS_LEN; k++) {
        c->bias_bins[k] = default_bias_bins[k];
        c->bias_values[k] = default_bias_values[k];
        c->wg_bias_bins[k] = f2s8(default_bias_bins[k]);
        c->wg_bias_values[k] = f2s16_round(default_bias_values[k] * 100.0f);
    }
    c->rev_limit_range = 250;
    c->min_position = 10;
    c->max_position = 100;
    for (k = 0; k < CE_TC_SLIP_SIZE; k++)
        c->tc_slip_bins[k] = (p_u16)ce_f2u((float)ce_f2i_round(lin_curve(k, CE_TC_SLIP_SIZE, 0.9f, 1.2f, 0.05f) * 100.0f));
    for (k = 0; k < CE_TC_SPEED_SIZE; k++)
        c->tc_speed_bins[k] = (p_u8)ce_f2u(lin_curve(k, CE_TC_SPEED_SIZE, 10.0f, 120.0f, 5.0f));
}

void fx_etb_senscfg_defaults(ce_etb_senscfg *s)
{
    memset(s, 0, sizeof(*s));
    s->tps1_max = s->tps2_max = 1000;           /* convertVoltageTo10bitADC(5) */
    s->tps1_sec_min = s->tps2_sec_min = 1000;
    s->wg_closed_v = 0.0f;
    s->wg_open_v = 5.0f;
}

static void put_pid(ce_cfg *t, const ce_pidcfg *p, int wastegate)
{
    if (wastegate) {
        t->etbWastegatePid_pFactor = p->p;
        t->etbWastegatePid_iFactor = p->i;
        t->etbWastegatePid_dFactor = p->d;
        t->etbWastegatePid_offset = p->offset;
        t->etbWastegatePid_periodMs = p->period_ms;
        t->etbWastegatePid_minValue = p->min_value;
        t->etbWastegatePid_maxValue = p->max_value;
    } else {
        t->etb_pFactor = p->p;
        t->etb_iFactor = p->i;
        t->etb_dFactor = p->d;
        t->etb_offset = p->offset;
        t->etb_periodMs = p->period_ms;
        t->etb_minValue = p->min_value;
        t->etb_maxValue = p->max_value;
    }
}

void fx_etb_sync(ce_cfg *t, const ce_etb_cfg *c, const ce_etb_senscfg *s)
{
    int i, k;

    t->etbFunctions1 = c->funcs[0];
    t->etbFunctions2 = c->funcs[1];
    put_pid(t, &c->etb, 0);
    put_pid(t, &c->ewg, 1);
    t->etb_iTermMin = c->iterm_min;
    t->etb_iTermMax = c->iterm_max;
    t->etbIdleThrottleRange = c->idle_range;
    t->etbRevLimitStart = c->rev_limit_start;
    t->etbRevLimitRange = c->rev_limit_range;
    t->etbMinimumPosition = c->min_position;
    t->etbMaximumPosition = c->max_position;
    t->etbJamDetectThreshold = c->jam_threshold;
    t->etbJamTimeout = c->jam_timeout;
    CE_SETB(t, disableEtbWhenEngineStopped, c->disable_when_stopped ? 1 : 0);
    CE_SETB(t, pauseEtbControl, c->pause ? 1 : 0);
    t->ALSEtbAdd = (p_u32)c->als_etb_add;
    t->etbFreq = c->freq;
    CE_SETB(t, etb_use_two_wires, c->two_wires ? 1 : 0);
    CE_SETB(t, stepperDcInvertedPins, c->dc_inverted ? 1 : 0);
    CE_SETB(t, useHbridgesToDriveIdleStepper, c->use_hbridges_for_stepper ? 1 : 0);
    for (i = 0; i < CE_ETB_BIAS_LEN; i++) {
        t->etbBiasBins[i] = c->bias_bins[i];
        t->etbBiasValues[i] = c->bias_values[i];
        t->dcWastegateBiasBins[i] = c->wg_bias_bins[i];
        t->dcWastegateBiasValues[i] = c->wg_bias_values[i];
    }
    for (i = 0; i < CE_PEDAL_SIZE; i++) {
        t->pedalToTpsPedalBins[i] = c->pedal_bins[i];
        for (k = 0; k < CE_PEDAL_RPM_SIZE; k++)
            t->pedalToTpsTable[i * CE_PEDAL_RPM_SIZE + k] = c->pedal_table[i][k];
    }
    for (k = 0; k < CE_PEDAL_RPM_SIZE; k++)
        t->pedalToTpsRpmBins[k] = c->pedal_rpm_bins[k];
    for (i = 0; i < CE_ETB2_TRIM_SIZE; i++) {
        t->throttle2TrimTpsBins[i] = c->t2_tps_bins[i];
        for (k = 0; k < CE_ETB2_TRIM_RPM_SIZE; k++)
            t->throttle2TrimTable[i * CE_ETB2_TRIM_RPM_SIZE + k] = c->t2_trim[i][k];
    }
    for (k = 0; k < CE_ETB2_TRIM_RPM_SIZE; k++)
        t->throttle2TrimRpmBins[k] = c->t2_rpm_bins[k];
    for (i = 0; i < CE_TC_SPEED_SIZE; i++) {
        t->tractionControlSpeedBins[i] = c->tc_speed_bins[i];
        for (k = 0; k < CE_TC_SLIP_SIZE; k++)
            t->tractionControlEtbDrop[i * CE_TC_SLIP_SIZE + k] = c->tc_drop[i][k];
    }
    for (k = 0; k < CE_TC_SLIP_SIZE; k++)
        t->tractionControlSlipBins[k] = c->tc_slip_bins[k];
    t->tpsMin = s->tps1_min;
    t->tpsMax = s->tps1_max;
    t->tps1SecondaryMin = s->tps1_sec_min;
    t->tps1SecondaryMax = s->tps1_sec_max;
    t->tps2Min = s->tps2_min;
    t->tps2Max = s->tps2_max;
    t->tps2SecondaryMin = s->tps2_sec_min;
    t->tps2SecondaryMax = s->tps2_sec_max;
    t->wastegatePositionClosedVoltage = s->wg_closed_v;
    t->wastegatePositionOpenedVoltage = s->wg_open_v;
}

void fx_etb_back(const ce_cfg *t, ce_etb_senscfg *s)
{
    s->tps1_min = t->tpsMin;
    s->tps1_max = t->tpsMax;
    s->tps1_sec_min = t->tps1SecondaryMin;
    s->tps1_sec_max = t->tps1SecondaryMax;
    s->tps2_min = t->tps2Min;
    s->tps2_max = t->tps2Max;
    s->tps2_sec_min = t->tps2SecondaryMin;
    s->tps2_sec_max = t->tps2SecondaryMax;
    s->wg_closed_v = t->wastegatePositionClosedVoltage;
    s->wg_open_v = t->wastegatePositionOpenedVoltage;
}
