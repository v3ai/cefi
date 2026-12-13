/* ce_p2_act.c - tune page 2, area "act": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_act.h"
#include "ce_fmath.h"

void ce_p2_act_defaults(ce_cfg *c)
{

    /* rusEFI's defaults (default_base_engine.cpp, engine_configuration.cpp, the modules' own), the libraries' values of port-actuators */
    static const p_s16 fan_bins1[8] = { 80, 84, 88, 92, 97, 101, 105, 110 };   /* setLinearCurve(80, 110), as an integer curve */
    static const p_s16 fan_bins2[8] = { 85, 89, 93, 97, 102, 106, 110, 115 };
    static const p_u8 fan_vals[8] = { 0, 14, 28, 42, 57, 71, 85, 100 };
    static const p_u16 fp_rpm[4] = { 0, 2666, 5333, 8000 };
    static const p_u16 fp_load[4] = { 0, 100, 200, 300 };
    static const p_u16 fp_fpb[4] = { 0, 233, 466, 700 };
    int i, j, k;

    c->fuelPumpMode = CEA_FP_SINGLE;
    c->fanOnTemperature = 92;
    c->fanOffTemperature = 88;
    c->fan2OnTemperature = 95;
    c->fan2OffTemperature = 91;
    c->disableFan1AtSpeedHysteresis = 5;
    c->disableFan2AtSpeedHysteresis = 5;
    c->fan1PwmFrequency = 250;
    c->fan2PwmFrequency = 250;
    for (i = 0; i < CEA_FAN_CURVE; i++) {
        c->fan1TempBins[i] = fan_bins1[i];
        c->fan2TempBins[i] = fan_bins2[i];
        c->fan1PwmValues[i] = fan_vals[i];
        c->fan2PwmValues[i] = fan_vals[i];
    }
    c->fan1MaxPwm = 100;
    c->fan2MaxPwm = 100;
    c->fan1SoftStartSec = 2.0f;
    c->fan2SoftStartSec = 2.0f;
    /* cefi: Relay, not rusEFI's Disabled, so that the A/C keeps forcing both fans as it did */
    c->fan1AcMode = CEA_FAN_AC_RELAY;
    c->fan2AcMode = CEA_FAN_AC_RELAY;
    c->fan1AcPressureOn = 1400;
    c->fan1AcPressureOff = 1100;
    c->fan2AcPressureOn = 1800;
    c->fan2AcPressureOff = 1400;
    /* A/C (engine_configuration_defaults.h) */
    c->maxAcRpm = 100;                  /* 5000 rpm in steps of 50 */
    c->maxAcTps = 75;
    c->maxAcClt = 100;
    c->minAcPressure = 100;
    c->maxAcPressure = 300;
    c->acPressureEnableHyst = 20;       /* 10 kPa in steps of 0.5 */
    c->acDelay = 5;                     /* 0.5 s */
    /* fuel pump */
    c->startUpFuelPumpDuration = 4;
    c->secondaryFpActivationRpm = 3000;
    c->secondaryFpActivationLoad = 100;
    c->secondaryFpActivationTps = 50;
    c->secondaryFpRpmHysteresis = 500;
    c->secondaryFpLoadHysteresis = 10;
    c->secondaryFpTpsHysteresis = 10;
    c->fuelPumpPwmFrequency = 100;
    c->fuelPumpMaxDuty = 100;
    c->fuelPumpControl_pFactor = 0.1f;
    c->fuelPumpControl_minValue = -50;
    c->fuelPumpControl_maxValue = 50;
    c->fuelPumpControl_periodMs = 5;    /* FAST_CALLBACK_PERIOD_MS */
    c->fuelPump_iTermMin = -30;
    c->fuelPump_iTermMax = 30;
    c->fuelPumpReliefMaxInjectedMass = 10;
    c->fuelPumpReliefEngageOverpressure = 50;
    c->fuelPumpReliefRecoverOverpressure = 20;
    for (i = 0; i < 4; i++) {
        c->fuelPressureTargetRpmBins[i] = fp_rpm[i];
        c->fuelPressureTargetLoadBins[i] = fp_load[i];
        c->fuelPumpBaseDutyRpmBins[i] = fp_rpm[i];
        c->fuelPumpBaseDutyFpBins[i] = fp_fpb[i];
        for (j = 0; j < 4; j++) {
            c->fuelPressureTargetTable[i * 4 + j] = 3500;   /* 350.0 kPa */
            c->fuelPumpBaseDutyTable[i * 4 + j] = 500;      /* 50.0 % */
        }
    }
    /* alternator (default_base_engine.cpp: a flat 14 V, all-zero bins, p 30, 100 ms) */
    c->alternatorControl_pFactor = 30.0f;
    c->alternatorControl_periodMs = 100;
    c->alternatorControl_maxValue = 90;
    c->alternator_iTermMin = -1000;
    c->alternator_iTermMax = 1000;
    c->alternatorPwmFrequency = 300;    /* DEFAULT_SOLENOID_FREQUENCY */
    for (i = 0; i < 16; i++)
        c->alternatorVoltageTargetTable[i] = 140;
    /* tach, speedometer */
    c->tachPulsePerRev = 1000;
    c->tachPulseDuractionMs = 0.5f;
    CE_SETB(c, tachPulseDurationAsDutyCycle, 1);
    c->speedometerPulsePerKm = 2485;    /* GM GMT800 */
    c->speedometerBenchTestFrequency = 100;
    /* GPPWM (setDefaultGppwmParameters): load axis Zero, rpm axis RPM, 60 / 50 % on-off, 250 Hz, a load ramp in the table */
    for (k = 0; k < 4; k++) {
        p_u8 *lax = k == 0 ? &c->gppwm1_loadAxis : k == 1 ? &c->gppwm2_loadAxis : k == 2 ? &c->gppwm3_loadAxis : &c->gppwm4_loadAxis;
        p_u8 *rax = k == 0 ? &c->gppwm1_rpmAxis : k == 1 ? &c->gppwm2_rpmAxis : k == 2 ? &c->gppwm3_rpmAxis : &c->gppwm4_rpmAxis;
        p_u8 *on = k == 0 ? &c->gppwm1_onAboveDuty : k == 1 ? &c->gppwm2_onAboveDuty : k == 2 ? &c->gppwm3_onAboveDuty : &c->gppwm4_onAboveDuty;
        p_u8 *off = k == 0 ? &c->gppwm1_offBelowDuty : k == 1 ? &c->gppwm2_offBelowDuty : k == 2 ? &c->gppwm3_offBelowDuty : &c->gppwm4_offBelowDuty;
        p_u16 *hz = k == 0 ? &c->gppwm1_pwmFrequency : k == 1 ? &c->gppwm2_pwmFrequency : k == 2 ? &c->gppwm3_pwmFrequency : &c->gppwm4_pwmFrequency;
        p_s16 *lb = k == 0 ? c->gppwm1_loadBins : k == 1 ? c->gppwm2_loadBins : k == 2 ? c->gppwm3_loadBins : c->gppwm4_loadBins;
        p_s16 *rb = k == 0 ? c->gppwm1_rpmBins : k == 1 ? c->gppwm2_rpmBins : k == 2 ? c->gppwm3_rpmBins : c->gppwm4_rpmBins;
        p_u8 *tb = k == 0 ? c->gppwm1_table : k == 1 ? c->gppwm2_table : k == 2 ? c->gppwm3_table : c->gppwm4_table;

        *lax = CEA_GP_ZERO;
        *rax = CEA_GP_RPM;
        *on = 60;
        *off = 50;
        *hz = 250;
        for (j = 0; j < CEA_GP_N; j++) {
            int z = j * 100 / (CEA_GP_N - 1);           /* uint8_t z = j * 100 / 7 */

            lb[j] = (p_s16)(2 * z);                     /* x0.5 */
            rb[j] = (p_s16)(1000 * j);
            for (i = 0; i < CEA_GP_N; i++)
                tb[j * CEA_GP_N + i] = (p_u8)(2 * z);
        }
    }
}

const char *ce_p2_act_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void p16(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
}

static void pf(unsigned char *b, int off, float v)
{
    p_u32 u = ce_f32_to_bits(ce_fisnan(v) ? 0.0f : v);

    b[off] = (unsigned char)(u & 0xFFu);
    b[off + 1] = (unsigned char)((u >> 8) & 0xFFu);
    b[off + 2] = (unsigned char)((u >> 16) & 0xFFu);
    b[off + 3] = (unsigned char)((u >> 24) & 0xFFu);
}

/* a scaled_channel<uint16_t, 10, 1> / <int16_t, 10, 1> / <uint8_t, 2, 1>: the value to its count, saturating like rusEFI's */
static p_u32 sat_u(float v, float mul, p_u32 max)
{
    p_s32 raw = ce_f2i_round((ce_fisnan(v) ? 0.0f : v) * mul);

    if (raw < 0)
        raw = 0;
    return (p_u32)raw > max ? max : (p_u32)raw;
}

static p_u32 sat_s16(float v, float mul)
{
    p_s32 raw = ce_f2i_round((ce_fisnan(v) ? 0.0f : v) * mul);

    if (raw < -32768)
        raw = -32768;
    if (raw > 32767)
        raw = 32767;
    return (p_u32)raw & 0xFFFFu;
}

static unsigned fan_flags(const cea_fan *f)
{
    return (unsigned)(f->cranking != 0) | ((unsigned)(f->not_running != 0) << 1) |
           ((unsigned)(f->disabled_while_stopped != 0) << 2) | ((unsigned)(f->broken_clt != 0) << 3) |
           ((unsigned)(f->enabled_for_ac != 0) << 4) | ((unsigned)(f->enabled_for_ac_pressure != 0) << 5) |
           ((unsigned)(f->hot != 0) << 6) | ((unsigned)(f->cold != 0) << 7) |
           ((unsigned)(f->disabled_by_speed != 0) << 8) | ((unsigned)(f->state != 0) << 9) |
           ((unsigned)(f->pwm_active != 0) << 10);
}

void ce_p2_act_och(const ce_engine *e, unsigned char *b)
{
    const cea_rt *r = e->act;
    int k;

    for (k = 0; k < 2; k++) {
        const cea_fan *f = &e->fanrt[k];
        int o = 1536 + 16 * k;

        b[o] = f->status;
        p16(b, o + 2, fan_flags(f));
        pf(b, o + 4, f->speed_target);
        pf(b, o + 8, f->speed_applied);
        pf(b, o + 12, f->pwm_applied);
    }
    if (r == 0)
        return;
    p16(b, 1568, (unsigned)(r->ac.enabled != 0) | ((unsigned)(r->ac.engine_too_slow != 0) << 1) |
                 ((unsigned)(r->ac.engine_too_fast != 0) << 2) | ((unsigned)(r->ac.no_clt != 0) << 3) |
                 ((unsigned)(r->ac.engine_too_hot != 0) << 4) | ((unsigned)(r->ac.tps_too_high != 0) << 5) |
                 ((unsigned)(r->ac.compressor != 0) << 7) | ((unsigned)(r->ac.pressure_too_low != 0) << 8) |
                 ((unsigned)(r->ac.pressure_too_high != 0) << 9));
    b[1570] = (unsigned char)((r->fp.is_prime != 0) | ((r->fp.engine_turned_recently != 0) << 1) |
                              ((r->fp.pump_on != 0) << 2) | ((r->fp.ignition_on != 0) << 3) |
                              ((r->fp.secondary_on != 0) << 4) | ((r->fp.pid_active != 0) << 5) |
                              ((r->fp.relief_active != 0) << 6));
    b[1571] = (unsigned char)((r->acr.active != 0) | ((r->acr.moved_recently != 0) << 1) | ((r->ltit.updated != 0) << 2));
    p16(b, 1572, sat_u(r->fp.duty, 10.0f, 65535u));
    p16(b, 1574, sat_u(r->fp.pressure_target, 10.0f, 65535u));
    for (k = 0; k < CEA_GP_CHANNELS; k++) {
        b[1576 + k] = (unsigned char)sat_u(r->gp.out[k], 2.0f, 255u);
        p16(b, 1580 + 2 * k, sat_s16(r->gp.ch[k].x, 1.0f));
        p16(b, 1588 + 2 * k, sat_s16(r->gp.ch[k].y, 10.0f));
    }
    /* testBenchIter (1598) is the bench thread's pulse count: the platform runs no bench thread yet, so it stays 0 */
}
