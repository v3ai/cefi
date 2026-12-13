/* fx_tcu.c - the old flat settings of the transmission control (the fixture of the ported tests), see fx_tcu.h. */
#include "t.h"
#include "fx_tcu.h"
#include "ce_fmath.h"

#define PI_F 3.14159265358979323846f

/* ---- port-tcu's defaults and its 4R70W preset (ce_tcu.c) */

static void set8(p_u8 *d, int a, int b, int c, int dd, int e, int f, int g, int h)
{
    d[0] = (p_u8)a; d[1] = (p_u8)b; d[2] = (p_u8)c; d[3] = (p_u8)dd;
    d[4] = (p_u8)e; d[5] = (p_u8)f; d[6] = (p_u8)g; d[7] = (p_u8)h;
}

static void set_range(ce_tcu_tune *t, int r, float a, float b, float c)
{
    t->range[r][0] = a;
    t->range[r][1] = b;
    t->range[r][2] = c;
}

static void set_sol(ce_tcu_tune *t, int col, int s0, int s1)
{
    t->sol_table[0 * CE_TCU_GEARS + col] = (p_u8)s0;
    t->sol_table[1 * CE_TCU_GEARS + col] = (p_u8)s1;
}

void fx_tcu_defaults(ce_tcu_tune *t)
{
    unsigned i, k;
    unsigned char *p = (unsigned char *)t;

    for (i = 0; i < (unsigned)sizeof(*t); i++)
        p[i] = 0;
    /* the floats explicitly (all-zero bytes are 0.0f on IEEE hardware only) */
    t->range_bias_ohm = 0.0f;
    t->shift_time_ms = 0.0f;
    for (i = 0; i <= CE_TCU_RANGES; i++) {
        for (k = 0; k < CE_TCU_RANGE_INPUTS; k++)
            t->range[i][k] = 0.0f;
    }
    /* default_base_engine.cpp:588-589 (tcuInputSpeedSensorTeeth, issFilterReciprocal) and
       the output shaft pair next to them */
    t->iss_teeth = 1;
    t->iss_filter = 2;
    t->oss_filter = 3;
    t->oss_teeth = 1;
}

void fx_tcu_defaults_4r70w(ce_tcu_tune *t)
{
    fx_tcu_defaults(t);
    /* TCU Software Config */
    t->enabled = 1;
    t->gear_mode = CE_TCU_GC_GENERIC;
    t->trans_mode = CE_TCU_TC_GENERIC4;
    /* TCU Inputs. cefi: pin ids 1.. instead of rusEFI's Proteus pins (E14, E13, C6,
       E15, B8, E1, B6, B5), and 4 for EFI_ADC_4 */
    t->up_pin = 1;   t->up_mode = CE_TCU_PI_PULLUP;     /* Gpio::E14 */
    t->down_pin = 2; t->down_mode = CE_TCU_PI_PULLUP;   /* Gpio::E13 */
    t->range_bias_ohm = 1753.0f;
    t->range_adc[0] = 4;                                /* EFI_ADC_4 */
    t->range_pin[1] = 3; t->range_mode[1] = CE_TCU_PI_PULLUP;   /* Gpio::C6 */
    t->range_pin[2] = 4; t->range_mode[2] = CE_TCU_PI_PULLUP;   /* Gpio::E15 */
    /* Range voltages/digital states */
    set_range(t, CE_SG_REVERSE, 6072.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_PARK, 18500.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_NEUTRAL, 3028.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_DRIVE, 1645.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_MANUAL2, 864.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_MANUAL1, 358.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_MANUAL_PLUS, 0.0f, 1.0f, 0.0f);
    set_range(t, CE_SG_MANUAL_MINUS, 0.0f, 0.0f, 1.0f);
    /* Disable these states */
    t->range[CE_SG_MANUAL][1] = 3.0f;
    t->range[CE_SG_MANUAL3][1] = 3.0f;
    t->range[CE_SG_LOW][1] = 3.0f;

    /* TCU Outputs */
    t->tcc_onoff_pin = 5;                               /* Gpio::B8 */
    t->pc_pin = 6;                                      /* Gpio::E1 */
    t->pc_freq = 240;
    t->solenoid[0] = 7;                                 /* Gpio::B6 */
    t->solenoid[1] = 8;                                 /* Gpio::B5 */
    /* tcuSolenoidTable[solenoid][gear + 1] (the rest of it stays 0) */
    set_sol(t, 0, 1, 0);        /* Reverse */
    set_sol(t, 1, 1, 0);        /* Neutral */
    set_sol(t, 2, 1, 0);        /* 1 */
    set_sol(t, 3, 0, 0);        /* 2 */
    set_sol(t, 4, 0, 1);        /* 3 */
    set_sol(t, 5, 1, 1);        /* 4 */

    /* Pressure Control: the bins are stored /5 */
    set8(t->pc_bins, 50 / 5, 110 / 5, 220 / 5, 350 / 5, 500 / 5, 750 / 5, 900 / 5, 1000 / 5);
    set8(t->pc_vals[CE_PC_R], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_N], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_1], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_2], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_3], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_4], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_12], 80, 60, 50, 44, 40, 20, 10, 10);
    set8(t->pc_vals[CE_PC_23], 45, 40, 35, 30, 35, 15, 10, 10);
    set8(t->pc_vals[CE_PC_34], 35, 32, 30, 38, 25, 15, 10, 10);
    set8(t->pc_vals[CE_PC_21], 60, 55, 50, 45, 40, 35, 30, 30);
    set8(t->pc_vals[CE_PC_32], 60, 55, 50, 45, 40, 35, 30, 30);
    set8(t->pc_vals[CE_PC_43], 60, 55, 50, 45, 40, 35, 30, 30);

    /* TCC Control */
    set8(t->tcc_tps_bins, 11, 22, 33, 44, 55, 66, 77, 88);
    set8(t->tcc_lock, 40, 45, 52, 60, 70, 83, 97, 115);
    set8(t->tcc_unlock, 30, 35, 41, 49, 53, 67, 78, 93);

    /* Shift Config */
    t->shift_time_ms = 600.0f;
    set8(t->shift_tps_bins, 11, 22, 33, 44, 55, 67, 76, 88);
    set8(t->shift_speed[CE_SS_12], 10, 12, 16, 23, 28, 32, 38, 42);
    set8(t->shift_speed[CE_SS_23], 20, 25, 31, 37, 45, 55, 63, 72);
    set8(t->shift_speed[CE_SS_34], 35, 40, 47, 55, 65, 78, 92, 110);
    set8(t->shift_speed[CE_SS_21], 5, 7, 11, 17, 20, 23, 26, 32);
    set8(t->shift_speed[CE_SS_32], 10, 13, 21, 30, 35, 45, 50, 55);
    set8(t->shift_speed[CE_SS_43], 25, 30, 36, 44, 48, 62, 73, 88);
}


void fx_tcu_sync(ce_cfg *d, const ce_tcu_tune *t)
{
    int i, k;

    CE_SETB(d, tcuEnabled, t->enabled);
    d->gearControllerMode = t->gear_mode;
    d->transmissionControllerMode = t->trans_mode;
    d->tcu_solenoid1 = t->solenoid[0]; d->tcu_solenoid2 = t->solenoid[1]; d->tcu_solenoid3 = t->solenoid[2];
    d->tcu_solenoid4 = t->solenoid[3]; d->tcu_solenoid5 = t->solenoid[4]; d->tcu_solenoid6 = t->solenoid[5];
    d->tcu_solenoid_mode1 = t->solenoid_mode[0]; d->tcu_solenoid_mode2 = t->solenoid_mode[1];
    d->tcu_solenoid_mode3 = t->solenoid_mode[2]; d->tcu_solenoid_mode4 = t->solenoid_mode[3];
    d->tcu_solenoid_mode5 = t->solenoid_mode[4]; d->tcu_solenoid_mode6 = t->solenoid_mode[5];
    d->tcu_tcc_onoff_solenoid = t->tcc_onoff_pin; d->tcu_tcc_onoff_solenoid_mode = t->tcc_onoff_mode;
    d->tcu_tcc_pwm_solenoid = t->tcc_pwm_pin; d->tcu_tcc_pwm_solenoid_mode = t->tcc_pwm_mode;
    d->tcu_tcc_pwm_solenoid_freq = t->tcc_pwm_freq;
    d->tcu_pc_solenoid_pin = t->pc_pin; d->tcu_pc_solenoid_pin_mode = t->pc_mode; d->tcu_pc_solenoid_freq = t->pc_freq;
    d->tcu_32_solenoid_pin = t->s32_pin; d->tcu_32_solenoid_pin_mode = t->s32_mode; d->tcu_32_solenoid_freq = t->s32_freq;
    d->tcuUpshiftButtonPin = t->up_pin; d->tcuUpshiftButtonPinMode = t->up_mode;
    d->tcuDownshiftButtonPin = t->down_pin; d->tcuDownshiftButtonPinMode = t->down_mode;
    d->tcu_rangeInput1 = t->range_pin[0]; d->tcu_rangeInput2 = t->range_pin[1]; d->tcu_rangeInput3 = t->range_pin[2];
    d->tcu_rangeInput4 = t->range_pin[3]; d->tcu_rangeInput5 = t->range_pin[4]; d->tcu_rangeInput6 = t->range_pin[5];
    d->tcu_rangeInputMode1 = t->range_mode[0]; d->tcu_rangeInputMode2 = t->range_mode[1];
    d->tcu_rangeInputMode3 = t->range_mode[2]; d->tcu_rangeInputMode4 = t->range_mode[3];
    d->tcu_rangeInputMode5 = t->range_mode[4]; d->tcu_rangeInputMode6 = t->range_mode[5];
    d->tcu_rangeAnalogInput1 = t->range_adc[0]; d->tcu_rangeAnalogInput2 = t->range_adc[1];
    d->tcu_rangeAnalogInput3 = t->range_adc[2]; d->tcu_rangeAnalogInput4 = t->range_adc[3];
    d->tcu_rangeAnalogInput5 = t->range_adc[4]; d->tcu_rangeAnalogInput6 = t->range_adc[5];
    d->tcu_rangeSensorBiasResistor = t->range_bias_ohm;
    CE_SETB(d, tcu_rangeSensorPulldown, t->range_pulldown);
    d->tcuInputSpeedSensorPin = t->iss_pin; d->tcuInputSpeedSensorTeeth = t->iss_teeth; d->issFilterReciprocal = t->iss_filter;
    d->outputShaftSpeedSensorPin = t->oss_pin; d->outputShaftSpeedSensorTeeth = t->oss_teeth; d->ossFilterReciprocal = t->oss_filter;
    d->tcu_shiftTime = t->shift_time_ms;
    for (i = 0; i < CE_TCU_SOLENOIDS * CE_TCU_GEARS; i++)
        d->tcuSolenoidTable[i] = t->sol_table[i];
    for (i = 0; i < CE_TCU_WIDTH; i++) {
        d->tcu_pcAirmassBins[i] = t->pc_bins[i];
        d->tcu_pcValsR[i] = t->pc_vals[CE_PC_R][i]; d->tcu_pcValsN[i] = t->pc_vals[CE_PC_N][i];
        d->tcu_pcVals1[i] = t->pc_vals[CE_PC_1][i]; d->tcu_pcVals2[i] = t->pc_vals[CE_PC_2][i];
        d->tcu_pcVals3[i] = t->pc_vals[CE_PC_3][i]; d->tcu_pcVals4[i] = t->pc_vals[CE_PC_4][i];
        d->tcu_pcVals12[i] = t->pc_vals[CE_PC_12][i]; d->tcu_pcVals23[i] = t->pc_vals[CE_PC_23][i];
        d->tcu_pcVals34[i] = t->pc_vals[CE_PC_34][i]; d->tcu_pcVals21[i] = t->pc_vals[CE_PC_21][i];
        d->tcu_pcVals32[i] = t->pc_vals[CE_PC_32][i]; d->tcu_pcVals43[i] = t->pc_vals[CE_PC_43][i];
        d->tcu_tccTpsBins[i] = t->tcc_tps_bins[i]; d->tcu_tccLockSpeed[i] = t->tcc_lock[i];
        d->tcu_tccUnlockSpeed[i] = t->tcc_unlock[i];
        d->tcu_32SpeedBins[i] = t->s32_bins[i]; d->tcu_32Vals[i] = t->s32_vals[i];
        d->tcu_shiftTpsBins[i] = t->shift_tps_bins[i];
        d->tcu_shiftSpeed12[i] = t->shift_speed[CE_SS_12][i]; d->tcu_shiftSpeed23[i] = t->shift_speed[CE_SS_23][i];
        d->tcu_shiftSpeed34[i] = t->shift_speed[CE_SS_34][i]; d->tcu_shiftSpeed21[i] = t->shift_speed[CE_SS_21][i];
        d->tcu_shiftSpeed32[i] = t->shift_speed[CE_SS_32][i]; d->tcu_shiftSpeed43[i] = t->shift_speed[CE_SS_43][i];
    }
    for (k = 0; k < CE_TCU_RANGE_INPUTS; k++) {
        d->tcu_rangePlus[k] = t->range[CE_SG_MANUAL_PLUS][k]; d->tcu_rangeMinus[k] = t->range[CE_SG_MANUAL_MINUS][k];
        d->tcu_rangeP[k] = t->range[CE_SG_PARK][k]; d->tcu_rangeR[k] = t->range[CE_SG_REVERSE][k];
        d->tcu_rangeN[k] = t->range[CE_SG_NEUTRAL][k]; d->tcu_rangeD[k] = t->range[CE_SG_DRIVE][k];
        d->tcu_rangeM[k] = t->range[CE_SG_MANUAL][k]; d->tcu_rangeM3[k] = t->range[CE_SG_MANUAL3][k];
        d->tcu_rangeM2[k] = t->range[CE_SG_MANUAL2][k]; d->tcu_rangeM1[k] = t->range[CE_SG_MANUAL1][k];
        d->tcu_rangeLow[k] = t->range[CE_SG_LOW][k];
    }
}

static ce_cfg fx_tcu_cfg;

void fx_tcu_bind(ce_tcu_cfg *c, const ce_tcu_tune *t)
{
    fx_tcu_sync(&fx_tcu_cfg, t);
    ce_tcu_view(c, &fx_tcu_cfg);
}
