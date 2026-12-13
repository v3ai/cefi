/* ce_p2_tcu.c - tune page 2, area "tcu": defaults, checks, output channels.
 * Defaults (tcu, tune revision 22): rusEFI's, which are zero but for the shaft sensors' teeth and filters (default_base_engine.cpp:588-589
 * and the output shaft pair next to them); the tables' zero is within their limits. The channels are tcu_controller_s and the shaft
 * speeds, published from the ce_tcu_rt the platform points ce_engine.tcu at (zero without one) and the sensor registry. (C) rusEFI
 * contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_tcu.h"
#include "ce_p2_sens.h"
#include "ce_fmath.h"

void ce_p2_tcu_defaults(ce_cfg *c)
{
    c->tcuInputSpeedSensorTeeth = 1;
    c->issFilterReciprocal = 2;
    c->outputShaftSpeedSensorTeeth = 1;
    c->ossFilterReciprocal = 3;
}

static void set8(p_u8 *d, int a, int b, int c, int dd, int e, int f, int g, int h)
{
    d[0] = (p_u8)a; d[1] = (p_u8)b; d[2] = (p_u8)c; d[3] = (p_u8)dd;
    d[4] = (p_u8)e; d[5] = (p_u8)f; d[6] = (p_u8)g; d[7] = (p_u8)h;
}

static float *range_of(ce_cfg *c, int r)
{
    switch (r) {
    case CE_SG_MANUAL_PLUS: return c->tcu_rangePlus;
    case CE_SG_MANUAL_MINUS: return c->tcu_rangeMinus;
    case CE_SG_PARK: return c->tcu_rangeP;
    case CE_SG_REVERSE: return c->tcu_rangeR;
    case CE_SG_NEUTRAL: return c->tcu_rangeN;
    case CE_SG_DRIVE: return c->tcu_rangeD;
    case CE_SG_MANUAL: return c->tcu_rangeM;
    case CE_SG_MANUAL3: return c->tcu_rangeM3;
    case CE_SG_MANUAL2: return c->tcu_rangeM2;
    case CE_SG_MANUAL1: return c->tcu_rangeM1;
    default: return c->tcu_rangeLow;
    }
}

static void set_range(ce_cfg *c, int r, float a, float b, float d)
{
    float *x = range_of(c, r);

    x[0] = a;
    x[1] = b;
    x[2] = d;
}

static void set_sol(ce_cfg *c, int col, int s0, int s1)
{
    c->tcuSolenoidTable[0 * CE_TCU_GEARS + col] = (p_u8)s0;
    c->tcuSolenoidTable[1 * CE_TCU_GEARS + col] = (p_u8)s1;
}

void ce_tcu_preset_4r70w(ce_cfg *c)
{
    /* TCU Software Config */
    CE_SETB(c, tcuEnabled, 1);
    c->gearControllerMode = CE_TCU_GC_GENERIC;
    c->transmissionControllerMode = CE_TCU_TC_GENERIC4;
    /* TCU Inputs. cefi: pin ids 1.. instead of rusEFI's Proteus pins (E14, E13, C6, E15, B8, E1, B6, B5), and 4 for EFI_ADC_4 */
    c->tcuUpshiftButtonPin = 1;   c->tcuUpshiftButtonPinMode = CE_TCU_PI_PULLUP;     /* Gpio::E14 */
    c->tcuDownshiftButtonPin = 2; c->tcuDownshiftButtonPinMode = CE_TCU_PI_PULLUP;   /* Gpio::E13 */
    c->tcu_rangeSensorBiasResistor = 1753.0f;
    c->tcu_rangeAnalogInput1 = 4;                       /* EFI_ADC_4 */
    c->tcu_rangeInput2 = 3; c->tcu_rangeInputMode2 = CE_TCU_PI_PULLUP;   /* Gpio::C6 */
    c->tcu_rangeInput3 = 4; c->tcu_rangeInputMode3 = CE_TCU_PI_PULLUP;   /* Gpio::E15 */
    /* Range voltages/digital states */
    set_range(c, CE_SG_REVERSE, 6072.0f, 0.0f, 0.0f);
    set_range(c, CE_SG_PARK, 18500.0f, 0.0f, 0.0f);
    set_range(c, CE_SG_NEUTRAL, 3028.0f, 0.0f, 0.0f);
    set_range(c, CE_SG_DRIVE, 1645.0f, 0.0f, 0.0f);
    set_range(c, CE_SG_MANUAL2, 864.0f, 0.0f, 0.0f);
    set_range(c, CE_SG_MANUAL1, 358.0f, 0.0f, 0.0f);
    set_range(c, CE_SG_MANUAL_PLUS, 0.0f, 1.0f, 0.0f);
    set_range(c, CE_SG_MANUAL_MINUS, 0.0f, 0.0f, 1.0f);
    /* Disable these states */
    c->tcu_rangeM[1] = 3.0f;
    c->tcu_rangeM3[1] = 3.0f;
    c->tcu_rangeLow[1] = 3.0f;

    /* TCU Outputs */
    c->tcu_tcc_onoff_solenoid = 5;                      /* Gpio::B8 */
    c->tcu_pc_solenoid_pin = 6;                         /* Gpio::E1 */
    c->tcu_pc_solenoid_freq = 240;
    c->tcu_solenoid1 = 7;                               /* Gpio::B6 */
    c->tcu_solenoid2 = 8;                               /* Gpio::B5 */
    /* tcuSolenoidTable[solenoid][gear + 1] (the rest of it stays 0) */
    set_sol(c, 0, 1, 0);        /* Reverse */
    set_sol(c, 1, 1, 0);        /* Neutral */
    set_sol(c, 2, 1, 0);        /* 1 */
    set_sol(c, 3, 0, 0);        /* 2 */
    set_sol(c, 4, 0, 1);        /* 3 */
    set_sol(c, 5, 1, 1);        /* 4 */

    /* Pressure Control: the bins are stored /5 */
    set8(c->tcu_pcAirmassBins, 50 / 5, 110 / 5, 220 / 5, 350 / 5, 500 / 5, 750 / 5, 900 / 5, 1000 / 5);
    set8(c->tcu_pcValsR, 40, 35, 30, 30, 30, 25, 10, 10);
    set8(c->tcu_pcValsN, 40, 35, 30, 30, 30, 25, 10, 10);
    set8(c->tcu_pcVals1, 40, 35, 30, 30, 30, 25, 10, 10);
    set8(c->tcu_pcVals2, 40, 35, 30, 30, 30, 25, 10, 10);
    set8(c->tcu_pcVals3, 40, 35, 30, 30, 30, 25, 10, 10);
    set8(c->tcu_pcVals4, 40, 35, 30, 30, 30, 25, 10, 10);
    set8(c->tcu_pcVals12, 80, 60, 50, 44, 40, 20, 10, 10);
    set8(c->tcu_pcVals23, 45, 40, 35, 30, 35, 15, 10, 10);
    set8(c->tcu_pcVals34, 35, 32, 30, 38, 25, 15, 10, 10);
    set8(c->tcu_pcVals21, 60, 55, 50, 45, 40, 35, 30, 30);
    set8(c->tcu_pcVals32, 60, 55, 50, 45, 40, 35, 30, 30);
    set8(c->tcu_pcVals43, 60, 55, 50, 45, 40, 35, 30, 30);

    /* TCC Control */
    set8(c->tcu_tccTpsBins, 11, 22, 33, 44, 55, 66, 77, 88);
    set8(c->tcu_tccLockSpeed, 40, 45, 52, 60, 70, 83, 97, 115);
    set8(c->tcu_tccUnlockSpeed, 30, 35, 41, 49, 53, 67, 78, 93);

    /* Shift Config */
    c->tcu_shiftTime = 600.0f;
    set8(c->tcu_shiftTpsBins, 11, 22, 33, 44, 55, 67, 76, 88);
    set8(c->tcu_shiftSpeed12, 10, 12, 16, 23, 28, 32, 38, 42);
    set8(c->tcu_shiftSpeed23, 20, 25, 31, 37, 45, 55, 63, 72);
    set8(c->tcu_shiftSpeed34, 35, 40, 47, 55, 65, 78, 92, 110);
    set8(c->tcu_shiftSpeed21, 5, 7, 11, 17, 20, 23, 26, 32);
    set8(c->tcu_shiftSpeed32, 10, 13, 21, 30, 35, 45, 50, 55);
    set8(c->tcu_shiftSpeed43, 25, 30, 36, 44, 48, 62, 73, 88);
}

const char *ce_p2_tcu_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void p16(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
}

static void p32(unsigned char *b, int off, p_u32 v)
{
    p16(b, off, v & 0xFFFFu);
    p16(b, off + 2, (v >> 16) & 0xFFFFu);
}

static p_u8 s8(int v)
{
    return (p_u8)(v < -128 ? -128 : v > 127 ? 127 : v);
}

void ce_p2_tcu_och(const ce_engine *e, unsigned char *b)
{
    const ce_tcu_rt *r = e->tcu;
    const ce_sensrt *sr = e->sr;
    float iss = 0.0f, oss = 0.0f, ratio;
    p_s32 v;

    if (sr != 0 && sr->run) {
        ce_sres a = ce_sensor_get(&sr->S.reg, CE_ST_InputShaftSpeed);
        ce_sres o = ce_sensor_get(&sr->S.reg, CE_ST_OutputShaftSpeed);

        iss = a.ok ? a.v : 0.0f;
        oss = o.ok ? o.v : 0.0f;
        p32(b, 1612, sr->S.iss.events);
    }
    v = ce_f2i_round(ce_fisnan(iss) ? 0.0f : iss);
    p16(b, 1606, (p_u32)(v < 0 ? 0 : v > 65535 ? 65535 : v));
    p32(b, 1616, ce_f32_to_bits(ce_fisnan(oss) ? 0.0f : oss));
    if (r == 0)
        return;
    b[1600] = s8(r->t.gauge_gear);
    b[1601] = s8(r->t.pressure_duty);
    b[1602] = s8(r->t.tc_duty);
    b[1603] = s8(r->t.desired_gear);
    ratio = ce_fisnan(r->t.tc_ratio) ? 0.0f : r->t.tc_ratio;
    v = ce_f2i_round(ratio * 100.0f);
    p16(b, 1604, (p_u32)(v < 0 ? 0 : v > 65535 ? 65535 : v));
    p32(b, 1608, ce_f32_to_bits(ce_fisnan(r->t.last_shift_time) ? 0.0f : r->t.last_shift_time));
    b[1620] = (unsigned char)(r->t.is_shifting != 0);
}
