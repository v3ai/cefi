/* ce_p2_etb.c - tune page 2, area "etb": defaults, checks, output channels.
 * Defaults (etb, tune revision 14): rusEFI's setDefaultEtbParameters, setDefaultEtbBiasCurve and the ETB lines of
 * default_base_engine.cpp (ce_etb_defaults). The channels are electronic_throttle_s of the two throttles, etb1DutyCycle,
 * etbStatus and wastegateDcStatus (pid_status_s), published from the ce_etbs the platform points the engine at; zero
 * without one. (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_etb.h"
#include "ce_thrm.h"
#include "ce_fmath.h"

static p_s8 f2s8(float x)
{
    p_s32 v = ce_f2i(x);
    if (v < -128) {
        v = -128;
    }
    if (v > 127) {
        v = 127;
    }
    return (p_s8)v;
}

static p_s16 f2s16_round(float x)
{
    p_s32 v = ce_f2i_round(x);
    if (v < -32768) {
        v = -32768;
    }
    if (v > 32767) {
        v = 32767;
    }
    return (p_s16)v;
}

/* ---- defaults ---- */

/* efiRound(value, precision), rounding half away from zero like roundf */
static float efi_round(float value, float precision)
{
    float a = (float)ce_f2i_round(value / precision) * precision;
    return a;
}

/* setLinearCurve into an integer array; v is the rounded value */
static float lin_curve(int i, int n, float from, float to, float precision)
{
    /* interpolateMsg(0, from, n - 1, to, i) */
    float a = (from - to) / (0.0f - (float)(n - 1));
    float b = from - a * 0.0f;
    return efi_round(a * (float)i + b, precision);
}

/* setRpmBin(array, size, 800, 7000) into a "x100 rpm" byte array */
static void rpm_bins_x100(p_u8 *array, int size)
{
    int i, step;
    float idle = 800.0f, top = 7000.0f;

    array[0] = (p_u8)ce_f2u((float)ce_f2i_round((idle - 150.0f) / 100.0f));
    step = (int)ce_f2i(efi_round((top - idle) / (float)(size - 2), 50.0f) - 150.0f);
    for (i = 1; i < size - 1; i++) {
        array[i] = (p_u8)ce_f2u((float)ce_f2i_round((idle + (float)(step * (i - 1))) / 100.0f));
    }
    array[size - 1] = (p_u8)ce_f2u((float)ce_f2i_round(top / 100.0f));
}

/* setLinearCurve(bins, 0, 100) on twelve scaled_channel<uint16_t, 10, 1> cells: efiRound to 0.01, then roundf of the
   product with 10 (checked against rusEFI's own interpolation.h and scaled_channel.h) */
static const p_u16 area_bins_default[12] = { 0, 91, 182, 273, 364, 455, 546, 636, 727, 818, 909, 1000 };

static const float default_bias_bins[CE_ETB_BIAS_LEN] = {
    0.0f, 1.0f, 2.0f, 4.0f, 7.0f, 98.0f, 99.0f, 100.0f
};
static const float default_bias_values[CE_ETB_BIAS_LEN] = {
    -20.0f, -18.0f, -17.0f, 0.0f, 20.0f, 21.0f, 22.0f, 25.0f
};

static void set_bias_curve(ce_cfg *c, const float *bins, const float *values)
{
    int i;
    for (i = 0; i < CE_ETB_BIAS_LEN; i++) {
        c->etbBiasBins[i] = bins[i];
        c->etbBiasValues[i] = values[i];
    }
}

void ce_etb_defaults(ce_cfg *c)
{
    int r, k;

    /* setDefaultEtbParameters */
    c->etbIdleThrottleRange = 15.0f;
    for (r = 0; r < CE_PEDAL_SIZE; r++) {
        c->pedalToTpsPedalBins[r] = (p_u8)ce_f2u(lin_curve(r, CE_PEDAL_SIZE, 0.0f, 100.0f, 1.0f));
    }
    rpm_bins_x100(c->pedalToTpsRpmBins, CE_PEDAL_RPM_SIZE);
    for (r = 0; r < CE_PEDAL_SIZE; r++) {
        for (k = 0; k < CE_PEDAL_RPM_SIZE; k++) {
            c->pedalToTpsTable[r * CE_PEDAL_RPM_SIZE + k] = c->pedalToTpsPedalBins[r];
        }
    }
    /* "Default is to run each throttle off its respective hbridge" */
    c->etbFunctions1 = CE_DC_THROTTLE1;
    c->etbFunctions2 = CE_DC_THROTTLE2;
    c->etbFreq = CE_ETB_DEFAULT_PWM_HZ;
    c->etb_pFactor = 1.0f;
    c->etb_iFactor = 10.0f;
    c->etb_dFactor = 0.05f;
    c->etb_offset = 0;
    c->etb_periodMs = 0;        /* "Update rate, unused" */
    c->etb_minValue = -100;
    c->etb_maxValue = 100;
    c->etb_iTermMin = -30;
    c->etb_iTermMax = 30;
    c->etbJamDetectThreshold = 10;
    /* etbJamTimeout stays 0 (rusEFI: commented out), so jam detection is off until the
     * tune sets a timeout */
    /* setDefaultEtbBiasCurve, copied into the wastegate's curve (int8 bins, x0.01 int16 values) */
    set_bias_curve(c, default_bias_bins, default_bias_values);
    for (k = 0; k < CE_ETB_BIAS_LEN; k++) {
        c->dcWastegateBiasBins[k] = f2s8(default_bias_bins[k]);
        c->dcWastegateBiasValues[k] = f2s16_round(default_bias_values[k] * 100.0f);
    }
    /* default_base_engine.cpp */
    c->etbRevLimitRange = 250;
    c->etbMinimumPosition = 10;        /* 1.0 % */
    c->etbMaximumPosition = 100;
    /* traction control bins: setLinearCurve(0.9 .. 1.2, 0.05) and (10 .. 120, 5) */
    for (k = 0; k < CE_TC_SLIP_SIZE; k++) {
        c->tractionControlSlipBins[k] = (p_u16)ce_f2u((float)ce_f2i_round(
            lin_curve(k, CE_TC_SLIP_SIZE, 0.9f, 1.2f, 0.05f) * 100.0f));
    }
    for (k = 0; k < CE_TC_SPEED_SIZE; k++) {
        c->tractionControlSpeedBins[k] = (p_u8)ce_f2u(lin_curve(k, CE_TC_SPEED_SIZE, 10.0f, 120.0f, 5.0f));
    }
    /* rusEFI leaves the throttle 2 trim axes and the table at zero (the trim is then 0 everywhere) */
    /* the throttle model: setLinearCurve(throttleEstimateEffectiveAreaBins, 0, 100) in 12 points (rounded to 0.1 %), the
       values 0 */
    for (k = 0; k < 12; k++)
        c->throttleEstimateEffectiveAreaBins[k] = area_bins_default[k];
}

/* ---- presets ---- */

static const float bosch_bias_bins[CE_ETB_BIAS_LEN] = {
    0.0f, 1.0f, 5.0f, 7.0f, 14.0f, 65.0f, 66.0f, 100.0f
};
static const float bosch_bias_values[CE_ETB_BIAS_LEN] = {
    -15.0f, -15.0f, -10.0f, 0.0f, 19.0f, 20.0f, 26.0f, 28.0f
};

/* tps_limit_t counts of 5 mV: the counts the 10-bit ADC reads */
void ce_etb_set_bosch_vag(ce_cfg *c)
{
    c->tpsMin = 890;              /* convert 12to10 bit (ADC/4) */
    c->tpsMax = 70;
    c->tps1SecondaryMin = 102;
    c->tps1SecondaryMax = 891;
    c->etb_pFactor = 5.12f;
    c->etb_iFactor = 47.0f;
    c->etb_dFactor = 0.088f;
    c->etb_offset = 0;
}

void ce_etb_set_bosch_vnh2sp30(ce_cfg *c)
{
    set_bias_curve(c, bosch_bias_bins, bosch_bias_values);
}

void ce_etb_set_toyota_pedal(ce_cfg *c)
{
    /* setPPSCalibration(0, 4.1, 0.73, 4.9) */
    c->throttlePedalUpVoltage = 0.0f;
    c->throttlePedalWOTVoltage = 4.1f;
    c->throttlePedalSecondaryUpVoltage = 0.73f;
    c->throttlePedalSecondaryWOTVoltage = 4.9f;
}

void ce_etb_set_hitachi(ce_cfg *c)
{
    static const float hbins[CE_ETB_BIAS_LEN] = {
        0.0f, 19.0f, 21.0f, 22.0f, 23.0f, 25.0f, 30.0f, 100.0f
    };
    static const float hvals[CE_ETB_BIAS_LEN] = {
        -18.0f, -17.0f, -15.0f, 0.0f, 16.0f, 20.0f, 20.0f, 20.0f
    };

    ce_etb_set_toyota_pedal(c);
    set_bias_curve(c, hbins, hvals);
    c->etb_pFactor = 2.7999f;
    c->etb_iFactor = 25.5f;
    c->etb_dFactor = 0.053f;
    c->etb_offset = 0;
    c->etb_periodMs = 5;
    c->etb_minValue = -100;
    c->etb_maxValue = 100;
    /* Nissan 60mm throttle */
    c->tpsMin = c->tps2Min = 113;
    c->tpsMax = c->tps2Max = 846;
    c->tps1SecondaryMin = c->tps2SecondaryMin = 897;
    c->tps1SecondaryMax = c->tps2SecondaryMax = 161;
}


void ce_p2_etb_defaults(ce_cfg *c)
{
    ce_etb_defaults(c);
}

const char *ce_p2_etb_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;      /* every combination is usable: the controller is total, the hardware is the restart fields' */
}

static void p16(unsigned char *b, int off, p_s32 v)
{
    p_u32 u = (p_u32)v;

    b[off] = (unsigned char)(u & 0xFFu);
    b[off + 1] = (unsigned char)((u >> 8) & 0xFFu);
}

static void p32(unsigned char *b, int off, p_u32 v)
{
    p16(b, off, (p_s32)(v & 0xFFFFu));
    p16(b, off + 2, (p_s32)((v >> 16) & 0xFFFFu));
}

static void pf(unsigned char *b, int off, float v)
{
    p32(b, off, ce_f32_to_bits(ce_fisnan(v) ? 0.0f : v));
}

/* a scaled int16 channel: round(v / scale) saturated */
static p_s32 sc16(float v, float scale)
{
    return ce_clamp(ce_f2i_round(v / scale), -32768L, 32767L);
}

static unsigned char flag(p_bool v)
{
    return (unsigned char)(v ? 1 : 0);
}

/* electronic_throttle_s at `o` */
static void put_etb(unsigned char *b, int o, const ce_etb *e)
{
    p_u32 jt = (p_u32)ce_clamp(ce_f2i_round(e->jamTimer / 0.01f), 0L, 65535L);

    pf(b, o + 0, e->etbCurrentTarget);
    pf(b, o + 4, e->boardEtbAdjustment);
    pf(b, o + 8, e->targetWithIdlePosition);
    pf(b, o + 12, e->luaAdjustment);
    pf(b, o + 16, e->trim);
    p16(b, o + 20, sc16(e->adjustedEtbTarget, 0.01f));
    p16(b, o + 22, sc16(e->m_adjustedTarget, 0.01f));
    pf(b, o + 24, e->m_wastegatePosition);
    pf(b, o + 28, e->m_lastPidDtMs);
    pf(b, o + 32, e->etbFeedForward);
    pf(b, o + 36, e->integralError);
    b[o + 40] = flag(e->etbRevLimitActive);
    b[o + 41] = flag(e->jamDetected);
    b[o + 42] = flag(e->validPlantPosition);
    p16(b, o + 44, (p_s32)e->etbTpsErrorCounter);
    p16(b, o + 46, (p_s32)e->etbPpsErrorCounter);
    b[o + 48] = (unsigned char)e->etbErrorCode;
    b[o + 49] = (unsigned char)e->etbErrorCodeBlinker;
    b[o + 50] = (unsigned char)e->tcEtbDrop;
    p16(b, o + 52, (p_s32)jt);
    b[o + 54] = (unsigned char)e->state;
}

/* pid_status_s: Pid::postState (pTerm is pFactor times the previous error) */
static void put_pid(unsigned char *b, int o, const ce_etb *e)
{
    const ce_fpid *p = &e->pid;
    float pterm = p->cfg == 0 ? 0.0f : p->cfg->p * p->prev_err;

    pf(b, o + 0, pterm);
    p16(b, o + 4, sc16(p->i_term, 0.01f));
    p16(b, o + 6, sc16(p->d_term, 0.01f));
    p16(b, o + 8, sc16(p->output, 0.01f));
    p16(b, o + 10, sc16(p->prev_err, 0.01f));
    p32(b, o + 12, p->reset_counter);
}

void ce_p2_etb_och(const ce_engine *e, unsigned char *b)
{
    const ce_etbs *s = e->etb;
    int i;

    if (e->thr != 0) {                   /* throttle_model_s */
        b[1512] = flag(e->thr->use_wot_model);
        p16(b, 1514, sc16(e->thr->crossover_angle, 0.01f));
        pf(b, 1516, e->thr->estimated_flow);
    }
    if (s == 0)
        return;
    put_etb(b, 512, &s->e[0]);
    p16(b, 568, sc16(s->e[0].duty_pct, 0.01f));
    /* etbStatus: the throttle's PID; wastegateDcStatus: the controller that runs the wastegate */
    put_pid(b, 572, &s->e[0]);
    for (i = 0; i < CE_ETB_COUNT; i++)
        if (s->e[i].function == CE_DC_WASTEGATE) {
            put_pid(b, 588, &s->e[i]);
            break;
        }
    put_etb(b, 1456, &s->e[1]);
}
