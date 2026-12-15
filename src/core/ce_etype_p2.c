/* ce_etype_p2.c - the part of rusEFI's engine presets (ce_etype.c) that lives on tune pages 2 and 4.
 * Translated from rusEFI firmware/config/engines/ (the preset functions applyEngineType() calls) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Page 2 and page 4 hold rusEFI's fields in rusEFI's names, storage types and scales, so a preset's
 * assignments are the stored numbers themselves: the scale of a field is in its area header (ce_p2_*.h, ce_p4_second.h).
 * They were read out of a run of rusEFI (the harness described in ce_etype.c): every preset was applied to a
 * configuration filled with two different poison values; a field that comes out equal in both runs is one the
 * preset assigns, with that value, also where it equals rusEFI's default. Every other field keeps what the base
 * engine and the board left.
 *
 * Not set here, because they are the board's hardware in cefi as the pins of page 1 are: the analog channel of a
 * sensor (*_hwChannel, *AdcChannel), output and input pins and their modes, the transmission's range inputs and solenoids, the MC33816's
 * pins and SPI device, the SD card enable. A
 * preset's thermistor pull-up (clt_bias_resistor, iat_bias_resistor) is handled with the thermistor curves of page 1
 * in ce_etype.c. injectionPhase and its load bins are written at cefi's (rusEFI's default) size of 16 x 16; the
 * harness build had 6 x 6. engineChartSize (Sachs 400, Toyota JZ 450) is clamped to 300, the limit of the field.
 */
#include <string.h>
#include "ce_etype.h"

#define COPY(a, t) memcpy((a), (t), sizeof(t))                 /* a table of the preset: t has the field's type and size */
#define FILL(a, v) do { \
        unsigned i_; \
        for (i_ = 0; i_ < sizeof(a) / sizeof((a)[0]); i_++) \
            (a)[i_] = (v); \
    } while (0)

static const p_s16 t_cltIdleRpmBins[16] = {
    -40, -30, -20, 0, 10, 20, 30, 40, 60, 70, 80, 90, 100, 120, 130, 140
};
static const p_u8 t_cltIdleRpm[16] = {
    59, 58, 57, 56, 55, 54, 53, 51, 50, 49, 48, 48, 48, 48, 48, 48
};
static const p_u8 t_iacCoastingRpmBins[16] = {
    10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85
};
static const p_u32 t_injector_battLagCorrPressBins[2] = {
    3000UL, 6000UL
};
static const p_s16 t_injector_battLagCorrBattBins[8] = {
    600, 800, 1000, 1100, 1200, 1300, 1400, 1500
};
static const p_s16 t_injector_battLagCorrTable[16] = {
    400, 300, 200, 170, 150, 135, 125, 120, 400, 300, 200, 170, 150, 135, 125, 120
};
static const p_u16 t_vvtTable1LoadBins[8] = {
    30, 40, 50, 60, 70, 75, 82, 85
};
static const p_u16 t_vvtTable1RpmBins[8] = {
    700, 1000, 2000, 3000, 3500, 4500, 5500, 6500
};
static const p_s8 t_vvtTable1[64] = {
    1, 3, 10, 20, 27, 28, 11, 5, 3, 10, 19, 26, 30, 28, 11, 5, 7, 16, 24, 28, 30, 28, 11, 5, 11, 20, 27, 28, 30, 28,
    11, 5, 13, 24, 31, 28, 30, 28, 11, 5, 15, 27, 33, 28, 30, 28, 11, 5, 17, 28, 33, 28, 30, 28, 11, 5, 17, 28, 33,
    28, 30, 28, 11, 5
};
static const p_u16 t_sparkDwellRpmBins[8] = {
    50, 100, 150, 200, 250, 500, 4500, 12500
};
static const p_u16 t_sparkDwellValues[8] = {
    400, 400, 400, 400, 400, 400, 400, 0
};
static const p_u16 t_sparkDwellRpmBins_T2[8] = {
    0, 1000, 2000, 3000, 4000, 5000, 6000, 7000
};
static const float t_idleAdvance[8] = {
    10.0f, 10.571428f, 11.142858f, 11.714286f, 12.285714f, 12.857142f, 13.428572f, 14.0f
};
static const p_u16 t_sparkDwellValues_T2[8] = {
    400, 330, 320, 310, 305, 297, 288, 280
};
static const p_u8 t_dwellVoltageCorrValues[8] = {
    63, 60, 58, 55, 53, 50, 45, 40
};
static const float t_cltCrankingCorr[8] = {
    1.0f, 1.0f, 1.0f, 0.8f, 0.8f, 0.8f, 0.8f, 0.8f
};
static const p_u8 t_cltIdleRpm_T2[16] = {
    93, 93, 90, 85, 83, 80, 78, 75, 75, 73, 73, 72, 70, 70, 75, 80
};
static const p_u8 t_boostRpmBins[8] = {
    0, 11, 23, 34, 46, 57, 69, 80
};
static const p_u8 t_tcu_pcAirmassBins[8] = {
    10, 22, 44, 70, 100, 150, 180, 200
};
static const p_u8 t_tcu_pcValsR[8] = {
    40, 35, 30, 30, 30, 25, 10, 10
};
static const p_u8 t_tcu_pcVals12[8] = {
    80, 60, 50, 44, 40, 20, 10, 10
};
static const p_u8 t_tcu_pcVals23[8] = {
    45, 40, 35, 30, 35, 15, 10, 10
};
static const p_u8 t_tcu_pcVals34[8] = {
    35, 32, 30, 38, 25, 15, 10, 10
};
static const p_u8 t_tcu_pcVals21[8] = {
    60, 55, 50, 45, 40, 35, 30, 30
};
static const p_u8 t_tcu_tccTpsBins[8] = {
    11, 22, 33, 44, 55, 66, 77, 88
};
static const p_u8 t_tcu_tccLockSpeed[8] = {
    40, 45, 52, 60, 70, 83, 97, 115
};
static const p_u8 t_tcu_tccUnlockSpeed[8] = {
    30, 35, 41, 49, 53, 67, 78, 93
};
static const p_u8 t_tcu_shiftTpsBins[8] = {
    11, 22, 33, 44, 55, 67, 76, 88
};
static const p_u8 t_tcu_shiftSpeed12[8] = {
    10, 12, 16, 23, 28, 32, 38, 42
};
static const p_u8 t_tcu_shiftSpeed23[8] = {
    20, 25, 31, 37, 45, 55, 63, 72
};
static const p_u8 t_tcu_shiftSpeed34[8] = {
    35, 40, 47, 55, 65, 78, 92, 110
};
static const p_u8 t_tcu_shiftSpeed21[8] = {
    5, 7, 11, 17, 20, 23, 26, 32
};
static const p_u8 t_tcu_shiftSpeed32[8] = {
    10, 13, 21, 30, 35, 45, 50, 55
};
static const p_u8 t_tcu_shiftSpeed43[8] = {
    25, 30, 36, 44, 48, 62, 73, 88
};
static const p_u16 t_injPhaseLoadBins[16] = {
    20, 26, 32, 38, 44, 50, 56, 62, 68, 74, 80, 86, 92, 98, 104, 110
};
static const float t_scriptCurve1Bins[16] = {
    139.0f, 152.0f, 180.0f, 217.0f, 280.0f, 300.0f, 365.0f, 3657.0f, 3658.0f, 3659.0f, 3660.0f, 3661.0f, 3662.0f,
    3663.0f, 3664.0f, 3665.0f
};
static const float t_scriptCurve1[16] = {
    3.58f, 4.5f, 6.7f, 11.0f, 22.0f, 25.0f, 40.0f, 4000.0f, 4000.0f, 4000.0f, 4000.0f, 4000.0f, 4000.0f, 4000.0f,
    4000.0f, 4000.0f
};
static const p_u16 t_injPhaseLoadBins_T2[16] = {
    20, 27, 33, 40, 47, 53, 60, 67, 73, 80, 87, 93, 100, 107, 113, 120
};
static const p_u8 t_hpfpLobeProfileAngle[16] = {
    0, 11, 25, 36, 48, 60, 72, 84, 96, 108, 120, 132, 144, 155, 169, 180
};
static const float t_etbBiasBins[8] = {
    0.0f, 19.0f, 21.0f, 22.0f, 23.0f, 25.0f, 30.0f, 100.0f
};
static const float t_etbBiasValues[8] = {
    -18.0f, -17.0f, -15.0f, 0.0f, 16.0f, 20.0f, 20.0f, 20.0f
};
static const p_s16 t_injectionPhase[256] = {
    -220, -220, -220, -220, -220, -220, -220, -220, -250, -250, -250, -240, -240, -240, -240, -240, -220, -220, -220,
    -220, -220, -220, -220, -220, -250, -250, -250, -240, -240, -240, -240, -240, -220, -220, -220, -220, -220, -220,
    -220, -220, -250, -250, -250, -240, -240, -240, -240, -240, -220, -220, -220, -220, -220, -220, -220, -220, -250,
    -250, -250, -240, -240, -240, -240, -240, -220, -220, -220, -220, -220, -220, -220, -220, -250, -250, -250, -240,
    -240, -240, -240, -240, -220, -220, -220, -220, -220, -220, -220, -220, -250, -250, -230, -200, -200, -200, -200,
    -200, -220, -220, -220, -220, -220, -220, -220, -220, -250, -250, -230, -200, -200, -200, -200, -200, -220, -220,
    -220, -220, -220, -220, -220, -220, -250, -250, -230, -200, -200, -200, -200, -200, -220, -220, -220, -220, -220,
    -220, -220, -220, -250, -250, -230, -200, -200, -200, -200, -200, -220, -220, -220, -220, -220, -220, -220, -220,
    -250, -250, -230, -200, -200, -200, -200, -200, -220, -220, -220, -220, -220, -220, -220, -220, -250, -250, -230,
    -200, -200, -200, -200, -200, -220, -220, -220, -220, -220, -220, -220, -220, -250, -250, -230, -200, -200, -200,
    -200, -200, -220, -220, -220, -220, -220, -220, -220, -220, -250, -250, -230, -200, -200, -200, -200, -200, -220,
    -220, -220, -220, -220, -220, -220, -220, -250, -250, -230, -180, -180, -180, -180, -180, -220, -220, -220, -220,
    -220, -220, -220, -220, -250, -250, -230, -180, -180, -180, -180, -180, -220, -220, -220, -220, -220, -220, -220,
    -220, -250, -250, -230, -180, -180, -180, -180, -180
};
static const p_s8 t_vvtTable1_T2[64] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 30, 35, 35,
    35, 30, 20, 10, 0, 30, 35, 35, 35, 30, 20, 10, 0, 30, 35, 35, 35, 30, 20, 10, 0, 30, 35, 35, 35, 30, 20, 10
};
static const p_s8 t_vvtTable2[64] = {
    50, 50, 50, 50, 50, 40, 40, 40, 50, 50, 50, 50, 50, 40, 40, 40, 50, 50, 50, 50, 50, 40, 40, 40, 50, 50, 50, 50,
    40, 40, 40, 40, 50, 50, 50, 50, 40, 40, 40, 40, 50, 50, 50, 50, 40, 40, 40, 40, 50, 50, 50, 50, 40, 40, 40, 40,
    50, 50, 50, 50, 40, 40, 40, 40
};

/* setGDIFueling() */
static void gdi_fueling(ce_cfg *c)
{
    c->highPressureFuel_v1 = 0.5f; c->highPressureFuel_value1 = 0.0f; c->highPressureFuel_v2 = 4.5f;
    CE_SETB(c, injectorPressureType, 1); c->injectionTimingMode = 2; c->fuelReferencePressure = 10000.0f;
    FILL(c->injector_battLagCorrTable, 20); c->injectorCompensationMode = 2;
}

/* setGmGdi() (gm_sbc.cpp), with setGDIFueling() */
static void gm_gdi(ce_cfg *c)
{
    c->highPressureFuel_value2 = 25300.0f; c->throttlePedalUpVoltage = 1.0f; c->throttlePedalWOTVoltage = 4.25f;
    c->throttlePedalSecondaryUpVoltage = 0.5f; c->throttlePedalSecondaryWOTVoltage = 2.14f;
    FILL(c->injectionPhase, -200); c->etbFunctions2 = 0; c->mc33_hpfp_i_peak = 100; c->mc33_hpfp_i_hold = 70;
}

/* the common part of the two Passat B6 presets (vw_b6.cpp), with setGDIFueling() */
static void vw_passat_b6(ce_cfg *c)
{
    CE_SETB(c, idleMode, 0); c->idlePidRpmDeadZone = 500; c->map_sensor_type = 10; c->lowPressureFuel_v1 = 0.5f;
    c->lowPressureFuel_value1 = 0.0f; c->lowPressureFuel_v2 = 4.5f; c->lowPressureFuel_value2 = 1378.9514f;
    c->highPressureFuel_value2 = 14000.0f; c->tpsMin = 890; c->tpsMax = 70; c->tps1SecondaryMin = 102;
    c->tps1SecondaryMax = 891; c->throttlePedalUpVoltage = 0.36f; c->throttlePedalWOTVoltage = 2.13f;
    c->throttlePedalSecondaryUpVoltage = 0.73f; c->throttlePedalSecondaryWOTVoltage = 4.3f;
    FILL(c->injectionPhase, -200); c->etb_pFactor = 5.12f; c->etb_iFactor = 47.0f; c->etb_dFactor = 0.088f;
    c->etb_offset = 0; CE_SETB(c, disableEtbWhenEngineStopped, 1); c->gppwm1_dutyIfError = 90;
    c->gppwm1_pwmFrequency = 25; c->gppwm1_loadAxis = 5; FILL(c->gppwm1_table, 180); c->gppwm2_dutyIfError = 50;
    c->gppwm2_pwmFrequency = 20; c->gppwm2_loadAxis = 5; FILL(c->gppwm2_table, 100);
}

/* what every Miata preset sets: miataNA_setCltIdleRpmBins(), miataNA_setIacCoastingBins(), the cranking fuel */
static void miata_tables(ce_cfg *c)
{
    CE_SETB(c, idleMode, 0); COPY(c->cltIdleRpmBins, t_cltIdleRpmBins); COPY(c->cltIdleRpm, t_cltIdleRpm);
    COPY(c->iacCoastingRpmBins, t_iacCoastingRpmBins); FILL(c->iacCoasting, 80); c->rpmHardLimit = 7200;
    c->clt_tempC_1 = -20.0f; c->iat_tempC_1 = -20.0f; c->tpsMax = 650; c->vssToothCount = 4;
    FILL(c->crankingCycleBaseFuel, 27.5f); c->fan1AcMode = 1; c->tachPulsePerRev = 2000;
}

/* the 5-speed gearbox and the final drive */
static void miata_5speed(ce_cfg *c)
{
    c->tpsMin = 100; c->driveWheelRevPerKm = 551.0f; c->totalGearsCount = 5; c->gearRatio[0] = 314;
    c->gearRatio[1] = 189; c->gearRatio[2] = 133; c->gearRatio[3] = 100; c->gearRatio[4] = 81;
    c->finalGearRatio = 430;
}

/* miataNAcommonEngineSettings() (mazda_miata_1_6.cpp) */
static void miata_na(ce_cfg *c)
{
    c->idleRpmPid_periodMs = 100; c->clt_tempC_2 = 40.0f; c->clt_tempC_3 = 80.0f; c->clt_resistance_1 = 16150.0f;
    c->clt_resistance_2 = 1150.0f; c->clt_resistance_3 = 330.0f; c->iat_tempC_2 = 40.0f; c->iat_tempC_3 = 80.0f;
    c->iat_resistance_1 = 16150.0f; c->iat_resistance_2 = 1150.0f; c->iat_resistance_3 = 330.0f;
    c->vssGearRatio = 1122; c->engineChartSize = 200UL; c->fan2AcMode = 1;
    c->dynoCarCarMassKg = 950;
}

/* the idle PID and the bore of the 1.6 and 1994 cars */
static void miata_na_idle(ce_cfg *c)
{
    c->cylinderBore = 78.0f; c->idleRpmPid_pFactor = 0.01f; c->idleRpmPid_iFactor = 1e-05f;
    c->idleRpmPid_dFactor = 0.0001f; c->idleRpmPid_minValue = 20;
}

/* the closed loop idle of the 1996 car and of the NB */
static void miata_96_nb(ce_cfg *c)
{
    c->cylinderBore = 83.0f; CE_SETB(c, useIdleTimingPidControl, 1); c->idleRpmPid_pFactor = 0.0065f;
    c->idleRpmPid_iFactor = 0.3f; c->idleRpmPid_dFactor = 0.002f; c->idlePidRpmUpperLimit = 350; c->iacByTpsTaper = 6;
    c->idlePidRpmDeadZone = 100; c->idlerpmpid_iTermMin = -15; c->idlerpmpid_iTermMax = 30; c->acIdleExtraOffset = 15;
}

/* setCommonMazdaNB() (mazda_miata_vvt.cpp) */
static void miata_nb(ce_cfg *c)
{
    FILL(c->cltCrankingCorr, 60.0f); FILL(c->afterCrankingIACtaperDuration, 250); c->idleRpmPid_minValue = -8;
    c->idleRpmPid_maxValue = 10; c->clt_tempC_2 = 23.8889f; c->clt_tempC_3 = 120.0f; c->clt_resistance_1 = 18000.0f;
    c->clt_resistance_2 = 2100.0f; c->clt_resistance_3 = 100.0f; c->iat_tempC_2 = 23.8889f; c->iat_tempC_3 = 120.0f;
    c->iat_resistance_1 = 18000.0f; c->iat_resistance_2 = 2100.0f; c->iat_resistance_3 = 100.0f;
    c->vssGearRatio = 1117; COPY(c->injector_battLagCorrPressBins, t_injector_battLagCorrPressBins);
    COPY(c->injector_battLagCorrBattBins, t_injector_battLagCorrBattBins);
    COPY(c->injector_battLagCorrTable, t_injector_battLagCorrTable); c->alternatorControl_pFactor = 16.0f;
    c->alternatorControl_iFactor = 8.0f; c->alternatorControl_dFactor = 0.1f; c->alternatorControl_offset = 20;
    c->alternatorControl_periodMs = 10; FILL(c->alternatorVoltageTargetTable, 140);
    CE_SETB(c, isAlternatorControlEnabled, 1); c->dynoCarCarMassKg = 1070;
}

/* setMazdaMiataEngineNB2Defaults() and setMazdaMiataNB2() (mazda_miata_vvt.cpp) */
static void miata_nb2(ce_cfg *c)
{
    c->tpsMin = 110; c->driveWheelRevPerKm = 538.0f; c->totalGearsCount = 6; c->gearRatio[0] = 376;
    c->gearRatio[1] = 227; c->gearRatio[2] = 165; c->gearRatio[3] = 126; c->gearRatio[4] = 100; c->gearRatio[5] = 84;
    c->finalGearRatio = 391; c->fuelReferencePressure = 400.0f; c->injectorCompensationMode = 1;
    c->auxPid1_pFactor = 2.0f; c->auxPid1_iFactor = 0.005f; c->auxPid1_dFactor = 0.002f; c->auxPid1_offset = 33;
    c->auxPid1_minValue = 20; c->auxPid1_maxValue = 90; COPY(c->vvtTable1LoadBins, t_vvtTable1LoadBins);
    COPY(c->vvtTable1RpmBins, t_vvtTable1RpmBins); COPY(c->vvtTable1, t_vvtTable1);
}

/* set201xHyundai() (hyundai.cpp) */
static void hyundai_201x(ce_cfg *c)
{
    CE_SETB(c, enableSoftwareKnock, 1); c->tpsMin = 98; c->tpsMax = 926; c->tps1SecondaryMin = 891;
    c->tps1SecondaryMax = 69; c->throttlePedalUpVoltage = 0.73f; c->throttlePedalWOTVoltage = 4.0f;
    c->throttlePedalSecondaryUpVoltage = 0.34f; c->throttlePedalSecondaryWOTVoltage = 1.86f; c->etb_pFactor = 8.8944f;
    c->etb_iFactor = 70.2307f; c->etb_dFactor = 0.1855f; c->vvtControlMinRpm = 1500;
}

/* commonGenesisCoupe() (hyundai.cpp), with set201xHyundai() */
static void genesis_coupe(ce_cfg *c)
{
    CE_SETB(c, useSeparateAdvanceForIdle, 1); CE_SETB(c, useIdleTimingPidControl, 1); FILL(c->cltCrankingCorr, 70.0f);
    FILL(c->afterCrankingIACtaperDuration, 100); c->iacByTpsHoldTime = 20; c->iacByTpsDecayTime = 30;
    c->injectorCompensationMode = 1; CE_SETB(c, invertVvtControlExhaust, 1); c->auxPid1_iFactor = 25.4f;
    c->auxPid1_dFactor = 0.1f; c->auxPid2_pFactor = 2.0f; c->auxPid2_iFactor = 25.4f; c->auxPid2_dFactor = 0.2f;
    c->auxPid1_offset = 38; c->auxPid2_offset = 38; c->tpsAccelLookback = 6; c->tpsAccelEnrichmentThreshold = 12.0f;
    c->tpsDecelEnleanmentThreshold = 7.0f; c->tpsAccelFractionPeriod = 3; c->tpsAccelFractionDivisor = 3.0f;
    c->fanOnTemperature = 80; c->fanOffTemperature = 75; c->fan2OnTemperature = 87; c->fan2OffTemperature = 82;
    CE_SETB(c, disableFan1WhenStopped, 1); CE_SETB(c, disableFan2WhenStopped, 1);
}

/* setMercedesM111EngineConfiguration() (mercedes.cpp runs it for the Hellen 128) */
static void mercedes_m111(ce_cfg *c)
{
    c->cylinderBore = 89.9f; CE_SETB(c, enableSoftwareKnock, 1); c->map_sensor_type = 0;
    c->map_sensor_lowValue = 20.0f; c->map_sensor_highValue = 250.0f; c->mapLowValueVoltage = 0.3f;
    c->mapHighValueVoltage = 4.65f; c->clt_tempC_1 = 0.0f; c->clt_tempC_2 = 30.0f; c->clt_tempC_3 = 50.0f;
    c->clt_resistance_1 = 5750.0f; c->clt_resistance_2 = 1750.0f; c->clt_resistance_3 = 750.0f; c->iat_tempC_1 = 0.0f;
    c->iat_tempC_2 = 22.0f; c->iat_tempC_3 = 100.0f; c->iat_resistance_1 = 7400.0f; c->iat_resistance_2 = 2180.0f;
    c->iat_resistance_3 = 180.0f; c->tpsMin = 891; c->tpsMax = 69; c->tps1SecondaryMin = 98;
    c->tps1SecondaryMax = 926; c->throttlePedalUpVoltage = 0.38f; c->throttlePedalWOTVoltage = 4.77f;
    c->throttlePedalSecondaryUpVoltage = 4.64f; c->throttlePedalSecondaryWOTVoltage = 2.47f; c->etb_pFactor = 5.12f;
    c->etb_iFactor = 47.0f; c->etb_dFactor = 0.088f; c->etb_offset = 0; c->canVssNbcType = 1;
    CE_SETB(c, enableCanVss, 1); c->canNbcType = 5; c->dynoCarCarMassKg = 1250;
}

/* setNissanVqEngineConfig() (nissan_vq.cpp) */
static void nissan_vq(ce_cfg *c)
{
    c->auxPid1_pFactor = 2.0f; c->auxPid1_iFactor = 0.5f; c->auxPid1_dFactor = 0.05f; c->auxPid1_offset = 50;
    FILL(c->crankingCycleBaseFuel, 35.0f);
}

/* setDodgeSensor() (thermistors.cpp) and the 3 bar MAP */
static void dodge_sensors(ce_cfg *c)
{
    c->map_sensor_type = 4; c->clt_tempC_1 = -40.0f; c->clt_tempC_2 = 30.0f; c->clt_tempC_3 = 120.0f;
    c->clt_resistance_1 = 336660.0f; c->clt_resistance_2 = 7550.0f; c->clt_resistance_3 = 390.0f;
    c->iat_tempC_1 = -40.0f; c->iat_tempC_2 = 30.0f; c->iat_tempC_3 = 120.0f; c->iat_resistance_1 = 336660.0f;
    c->iat_resistance_2 = 7550.0f; c->iat_resistance_3 = 390.0f;
}

/* setGmEcotec3() (gm_sbc.cpp): the throttle on SENT input 1 (its analog channels are the board's) */
static void gm_ecotec3(ce_cfg *c)
{
    c->sentEtbType = 1; c->EtbSentInput = 1;   /* SentEtbType::GM_TYPE_1, SentInput::INPUT1 */
}

/* setDodgeRam1996() (dodge_ram.cpp): the sensors and the stepper idle valve */
static void e_setDodgeRam1996(ce_cfg *c)
{
    dodge_sensors(c);
    CE_SETB(c, useStepperIdle, 1);
}

/* what the three BMW M73 presets share (bmw_m73.cpp, bmw_m73_mre.cpp, bmw_m73_proteus.cpp) */
static void bmw_m73(ce_cfg *c)
{
    c->cylinderBore = 85.0f; c->canNbcType = 0; FILL(c->crankingCycleBaseFuel, 27.0f);
}

/* setMiataNB2_Proteus_TCU() (mazda_miata_vvt.cpp): 1 MIATA_PROTEUS_TCU */
static void e_setMiataNB2_Proteus_TCU(ce_cfg *c)
{
    c->driveWheelRevPerKm = 544.0f; c->vssGearRatio = 4300; c->vssToothCount = 22; CE_SETB(c, tcuEnabled, 1);
    c->tcuSolenoidTable[0] = 1; c->tcuSolenoidTable[1] = 0; c->tcuSolenoidTable[10] = 1; c->tcuSolenoidTable[11] = 0;
    c->tcuSolenoidTable[20] = 1; c->tcuSolenoidTable[21] = 0; c->tcuSolenoidTable[30] = 1;
    c->tcuSolenoidTable[31] = 1; c->tcuSolenoidTable[40] = 0; c->tcuSolenoidTable[41] = 1;
    c->tcuSolenoidTable[50] = 0; c->tcuSolenoidTable[51] = 0;
}

/* setDodgeNeon1995EngineConfiguration() (dodge_neon.cpp): 2 DODGE_NEON_1995 */
static void e_setDodgeNeon1995EngineConfiguration(ce_cfg *c)
{
    c->mapErrorDetectionTooHigh = 120.0f; c->clt_tempC_1 = 0.0f; c->clt_tempC_2 = 30.0f; c->clt_tempC_3 = 100.0f;
    c->clt_resistance_1 = 32500.0f; c->clt_resistance_2 = 7550.0f; c->clt_resistance_3 = 700.0f;
}

/* setFordAspireEngineConfiguration() (ford_aspire.cpp): 3 FORD_ASPIRE_1996 */
static void e_setFordAspireEngineConfiguration(ce_cfg *c)
{
    COPY(c->sparkDwellRpmBins, t_sparkDwellRpmBins); COPY(c->sparkDwellValues, t_sparkDwellValues);
    c->engineSnifferRpmThreshold = 13000;
}

/* setGmLs4() (gm_ls_4.cpp): 5 GM_SBC_GEN3, 27 GM_SBC_GEN4 */
static void e_setGmLs4(ce_cfg *c)
{
    c->rpmHardLimit = 6000; c->map_sensor_type = 13; c->clt_tempC_1 = -40.0f; c->clt_tempC_2 = 40.0f;
    c->clt_tempC_3 = 130.0f; c->clt_resistance_1 = 100000.0f; c->clt_resistance_2 = 1459.0f;
    c->clt_resistance_3 = 70.0f; c->tpsMin = 880; c->tpsMax = 129; c->tps1SecondaryMin = 118;
    c->tps1SecondaryMax = 870; c->throttlePedalUpVoltage = 0.51f; c->throttlePedalWOTVoltage = 2.11f;
    c->throttlePedalSecondaryUpVoltage = 1.01f; c->throttlePedalSecondaryWOTVoltage = 4.23f;
    c->cylinderBankSelect1 = 0; c->cylinderBankSelect2 = 1; c->cylinderBankSelect3 = 0; c->cylinderBankSelect4 = 1;
    c->cylinderBankSelect5 = 0; c->cylinderBankSelect6 = 1; c->cylinderBankSelect7 = 0; c->cylinderBankSelect8 = 1;
    c->fuelReferencePressure = 400.0f; c->injectorCompensationMode = 1; c->etb_pFactor = 7.320831f;
    c->etb_iFactor = 116.5986f; c->etb_dFactor = 0.0765f; c->etb_minValue = -90; c->etb_maxValue = 90;
    c->etbIdleThrottleRange = 30.0f; c->etbFunctions2 = 0; c->tpsAccelLookback = 6;
    c->tpsAccelEnrichmentThreshold = 5.0f; c->tpsDecelEnleanmentThreshold = 7.0f; c->tpsAccelFractionPeriod = 3;
    c->tpsAccelFractionDivisor = 1.5f;
}

/* setHarley() (harley.cpp): 6 HARLEY */
static void e_setHarley(ce_cfg *c)
{
    c->timing_offset_cylinder1 = -22.5f; c->timing_offset_cylinder2 = 22.5f; c->map_sensor_type = 0;
    c->map_sensor_lowValue = 20.0f; c->map_sensor_highValue = 101.3f; c->mapLowValueVoltage = 0.79f;
    c->mapHighValueVoltage = 4.0f; CE_SETB(c, enableAemXSeries, 1); CE_SETB(c, overrideTriggerGaps, 1);
    c->gapTrackingLengthOverride = 3; c->triggerGapOverrideFrom[0] = 0.75f; c->triggerGapOverrideFrom[1] = 0.05f;
    c->triggerGapOverrideFrom[2] = 1.85f; c->triggerGapOverrideTo[0] = 1.25f; c->triggerGapOverrideTo[1] = 0.5f;
    c->triggerGapOverrideTo[2] = 6.0f; c->scriptSetting[0] = 300.0f; c->scriptSetting[1] = 5000.0f;
    c->mapCamDetectionAnglePosition = 50.0f;
}

/* setFordInline6() (ford_1995_inline_6.cpp): 7 FORD_INLINE_6_1995 */
static void e_setFordInline6(ce_cfg *c)
{
    COPY(c->sparkDwellRpmBins, t_sparkDwellRpmBins_T2); FILL(c->sparkDwellValues, 50); c->clt_tempC_1 = -10.0f;
    c->clt_tempC_2 = 60.0f; c->clt_tempC_3 = 120.0f; c->clt_resistance_1 = 160310.0f; c->clt_resistance_2 = 7700.0f;
    c->clt_resistance_3 = 1180.0f; c->iat_tempC_1 = -10.0f; c->iat_tempC_2 = 60.0f; c->iat_tempC_3 = 120.0f;
    c->iat_resistance_1 = 160310.0f; c->iat_resistance_2 = 7700.0f; c->iat_resistance_3 = 1180.0f;
}

/* setGy6139qmbDefaultEngineConfiguration() (GY6_139QMB.cpp): 8 GY6_139QMB */
static void e_setGy6139qmbDefaultEngineConfiguration(ce_cfg *c)
{
    COPY(c->cltIdleRpmBins, t_cltIdleRpmBins); FILL(c->cltIdleRpm, 100); c->rpmHardLimit = 9000;
}

/* setMaverickX3() (canam.cpp): 9 POLARIS_RZR, 54 MAVERICK_X3 */
static void e_setMaverickX3(ce_cfg *c)
{
    CE_SETB(c, useSeparateAdvanceForIdle, 1); COPY(c->idleAdvance, t_idleAdvance);
    COPY(c->sparkDwellValues, t_sparkDwellValues_T2); COPY(c->dwellVoltageCorrValues, t_dwellVoltageCorrValues);
    CE_SETB(c, useIdleTimingPidControl, 1); COPY(c->cltCrankingCorr, t_cltCrankingCorr);
    c->idleTimingPid_dFactor = 0.0005f; c->idleTimingSoftEntryTime = 1.0f; c->iacByTpsTaper = 5;
    c->idlePidDeactivationTpsThreshold = 2; c->idleTimingPid_minValue = -5; c->idleTimingPid_maxValue = 5;
    COPY(c->cltIdleRpm, t_cltIdleRpm_T2); c->fan2ExtraIdle = 0; c->iacByTpsHoldTime = 20; c->iacByTpsDecayTime = 20;
    c->tpsMin = 98; c->tpsMax = 926; c->tps1SecondaryMin = 891; c->tps1SecondaryMax = 69;
    c->throttlePedalUpVoltage = 0.25f; c->throttlePedalWOTVoltage = 1.49f; c->throttlePedalSecondaryUpVoltage = 0.49f;
    c->throttlePedalSecondaryWOTVoltage = 2.98f; c->vssToothCount = 10; CE_SETB(c, isBoostControlEnabled, 1);
    COPY(c->boostRpmBins, t_boostRpmBins); c->etb_pFactor = 12.0794f; c->etb_iFactor = 213.349f;
    c->etb_dFactor = 0.113607f; c->etbIdleThrottleRange = 10.0f; CE_SETB(c, disableEtbWhenEngineStopped, 1);
    COPY(c->pedalToTpsRpmBins, t_boostRpmBins); c->vvtControlMinRpm = 2000; c->tpsAccelLookback = 6;
    c->tpsAccelEnrichmentThreshold = 12.0f; c->tpsDecelEnleanmentThreshold = 7.0f; c->tpsAccelFractionPeriod = 3;
    c->fanOnTemperature = 87; c->fanOffTemperature = 82; CE_SETB(c, disableFan1WhenStopped, 1);
    CE_SETB(c, disableFan2WhenStopped, 1); c->gppwm1_dutyIfError = 100; c->gppwm1_pwmFrequency = 0;
    c->gppwm1_loadAxis = 2; c->gppwm1_rpmAxis = 4;
}

/* setMazdaMiata96() (mazda_miata_na8.cpp): 10 MAZDA_MIATA_NA96 */
static void e_setMazdaMiata96(ce_cfg *c)
{
    miata_tables(c);
    miata_5speed(c);
    miata_na(c);
    miata_96_nb(c);
    FILL(c->cltCrankingCorr, 36.0f); FILL(c->afterCrankingIACtaperDuration, 189); c->idleRpmPid_minValue = -20;
    c->idleRpmPid_maxValue = 20; c->map_sensor_type = 14; FILL(c->alternatorVoltageTargetTable, 142);
}

/* setFordEscortGt() (ford_festiva.cpp): 14 FORD_ESCORT_GT */
static void e_setFordEscortGt(ce_cfg *c)
{
    COPY(c->sparkDwellRpmBins, t_sparkDwellRpmBins); COPY(c->sparkDwellValues, t_sparkDwellValues);
}

/* bmwN52() (bmw.cpp): 16 BMW_N52 */
static void e_bmwN52(ce_cfg *c)
{
    c->tpsMin = 909; c->tpsMax = 116; c->tps1SecondaryMin = 150; c->tps1SecondaryMax = 943;
    c->throttlePedalUpVoltage = 0.625f; c->throttlePedalWOTVoltage = 2.23f;
    c->throttlePedalSecondaryUpVoltage = 0.947f; c->throttlePedalSecondaryWOTVoltage = 4.197f; c->canNbcType = 6;
}

/* configureTcu4R70W() (tc_4.cpp): 17 TCU_4R70W */
static void e_configureTcu4R70W(ce_cfg *c)
{
    CE_SETB(c, tcuEnabled, 1); c->gearControllerMode = 3; c->transmissionControllerMode = 2;
    c->tcu_pc_solenoid_freq = 240; c->tcu_shiftTime = 600.0f; c->tcu_rangeSensorBiasResistor = 1753.0f;
    c->tcuSolenoidTable[0] = 1; c->tcuSolenoidTable[1] = 1; c->tcuSolenoidTable[2] = 1; c->tcuSolenoidTable[3] = 0;
    c->tcuSolenoidTable[4] = 0; c->tcuSolenoidTable[5] = 1; c->tcuSolenoidTable[10] = 0; c->tcuSolenoidTable[11] = 0;
    c->tcuSolenoidTable[12] = 0; c->tcuSolenoidTable[13] = 0; c->tcuSolenoidTable[14] = 1;
    c->tcuSolenoidTable[15] = 1; COPY(c->tcu_pcAirmassBins, t_tcu_pcAirmassBins); COPY(c->tcu_pcValsR, t_tcu_pcValsR);
    COPY(c->tcu_pcValsN, t_tcu_pcValsR); COPY(c->tcu_pcVals1, t_tcu_pcValsR); COPY(c->tcu_pcVals2, t_tcu_pcValsR);
    COPY(c->tcu_pcVals3, t_tcu_pcValsR); COPY(c->tcu_pcVals4, t_tcu_pcValsR); COPY(c->tcu_pcVals12, t_tcu_pcVals12);
    COPY(c->tcu_pcVals23, t_tcu_pcVals23); COPY(c->tcu_pcVals34, t_tcu_pcVals34);
    COPY(c->tcu_pcVals21, t_tcu_pcVals21); COPY(c->tcu_pcVals32, t_tcu_pcVals21);
    COPY(c->tcu_pcVals43, t_tcu_pcVals21); COPY(c->tcu_tccTpsBins, t_tcu_tccTpsBins);
    COPY(c->tcu_tccLockSpeed, t_tcu_tccLockSpeed); COPY(c->tcu_tccUnlockSpeed, t_tcu_tccUnlockSpeed);
    COPY(c->tcu_shiftTpsBins, t_tcu_shiftTpsBins); COPY(c->tcu_shiftSpeed12, t_tcu_shiftSpeed12);
    COPY(c->tcu_shiftSpeed23, t_tcu_shiftSpeed23); COPY(c->tcu_shiftSpeed34, t_tcu_shiftSpeed34);
    COPY(c->tcu_shiftSpeed21, t_tcu_shiftSpeed21); COPY(c->tcu_shiftSpeed32, t_tcu_shiftSpeed32);
    COPY(c->tcu_shiftSpeed43, t_tcu_shiftSpeed43); c->tcu_rangeP[0] = 18500.0f; c->tcu_rangeP[1] = 0.0f;
    c->tcu_rangeP[2] = 0.0f; c->tcu_rangeR[0] = 6072.0f; c->tcu_rangeR[1] = 0.0f; c->tcu_rangeR[2] = 0.0f;
    c->tcu_rangeN[0] = 3028.0f; c->tcu_rangeN[1] = 0.0f; c->tcu_rangeN[2] = 0.0f; c->tcu_rangeD[0] = 1645.0f;
    c->tcu_rangeD[1] = 0.0f; c->tcu_rangeD[2] = 0.0f; c->tcu_rangeM[1] = 3.0f; c->tcu_rangeM3[1] = 3.0f;
    c->tcu_rangeM2[0] = 864.0f; c->tcu_rangeM2[1] = 0.0f; c->tcu_rangeM2[2] = 0.0f; c->tcu_rangeM1[0] = 358.0f;
    c->tcu_rangeM1[1] = 0.0f; c->tcu_rangeM1[2] = 0.0f; c->tcu_rangePlus[0] = 0.0f; c->tcu_rangePlus[1] = 1.0f;
    c->tcu_rangePlus[2] = 0.0f; c->tcu_rangeMinus[0] = 0.0f; c->tcu_rangeMinus[1] = 0.0f; c->tcu_rangeMinus[2] = 1.0f;
    c->tcu_rangeLow[1] = 3.0f;
}

/* setMazdaMiataNC() (mazda_miata_nc.cpp): 20 MAZDA_MIATA_NC */
static void e_setMazdaMiataNC(ce_cfg *c)
{
    c->fuelReferencePressure = 380.0f; c->injectorCompensationMode = 1;
}

/* setSachs() (sachs.cpp): 29 SACHS */
static void e_setSachs(ce_cfg *c)
{
    c->engineChartSize = 300UL; CE_SETB(c, twoStroke, 1);
}

/* setEngineBMW_M73_microRusEfi() (bmw_m73_mre.cpp): 31 UNUSED31, 50 BMW_M73_MRE, 51 BMW_M73_MRE_SLAVE */
static void e_setEngineBMW_M73_microRusEfi(ce_cfg *c)
{
    bmw_m73(c);
    c->tpsMin = 891; c->tpsMax = 177; c->etb_pFactor = 2.0f; c->etb_iFactor = 0.35f;
}

/* setVwAba() (vw.cpp): 32 VW_ABA */
static void e_setVwAba(ce_cfg *c)
{
    c->map_sensor_type = 6; c->afr_type = 4; c->afr_v1 = 0.0f; c->afr_value1 = 10.0f; c->afr_v2 = 5.0f;
    c->afr_value2 = 20.0f; c->tpsMin = 740; c->tpsMax = 135; COPY(c->injPhaseLoadBins, t_injPhaseLoadBins);
}

/* setSlingshot() (slingshot.cpp): 33 ME17_9_MISC, 35 POLARIS */
static void e_setSlingshot(ce_cfg *c)
{
    c->map_sensor_type = 0; c->map_sensor_lowValue = 20.0f; c->map_sensor_highValue = 250.0f;
    c->mapLowValueVoltage = 0.3f; c->mapHighValueVoltage = 4.65f;
}

/* setMazdaMiataNA6() (mazda_miata_1_6.cpp): 34 MAZDA_MIATA_NA6 */
static void e_setMazdaMiataNA6(ce_cfg *c)
{
    miata_tables(c);
    miata_5speed(c);
    miata_na(c);
    miata_na_idle(c);
    c->map_sensor_type = 2;
}

/* setProteusVwPassatB6() (vw_b6.cpp): 39 PROTEUS_VW_B6 */
static void e_setProteusVwPassatB6(ce_cfg *c)
{
    gdi_fueling(c);
    vw_passat_b6(c);
    COPY(c->scriptCurve1Bins, t_scriptCurve1Bins); COPY(c->scriptCurve1, t_scriptCurve1);
}

/* setMiataNA6_MAP_Frankenso() (mazda_miata_1_6.cpp): 41 FRANKENSO_MIATA_NA6_MAP */
static void e_setMiataNA6_MAP_Frankenso(ce_cfg *c)
{
    miata_tables(c);
    miata_5speed(c);
    miata_na(c);
    miata_na_idle(c);
    c->map_sensor_type = 6;
}

/* setToyota_2jz_vics() (toyota_jz.cpp): 44 TOYOTA_2JZ_GTE_VVTi */
static void e_setToyota_2jz_vics(ce_cfg *c)
{
    c->map_sensor_type = 0; c->clt_tempC_1 = -20.0f; c->clt_tempC_2 = 40.0f; c->clt_tempC_3 = 120.0f;
    c->clt_resistance_1 = 15000.0f; c->clt_resistance_2 = 1200.0f; c->clt_resistance_3 = 200.0f;
    c->iat_tempC_1 = -20.0f; c->iat_tempC_2 = 40.0f; c->iat_tempC_3 = 120.0f; c->iat_resistance_1 = 15000.0f;
    c->iat_resistance_2 = 1200.0f; c->iat_resistance_3 = 200.0f; c->engineChartSize = 300UL;
}

/* setDodgeNeonNGCEngineConfiguration() (dodge_neon.cpp): 46 ET_DODGE_NEON_2003 */
static void e_setDodgeNeonNGCEngineConfiguration(ce_cfg *c)
{
    dodge_sensors(c);
    c->cylinderBore = 87.5f; FILL(c->cltIdleCorrTable, 36.0f); c->tpsMin = 125; c->tpsMax = 625;
    COPY(c->injPhaseLoadBins, t_injPhaseLoadBins_T2); c->tpsAccelEnrichmentThreshold = 10.0f;
    c->fanOnTemperature = 92; c->fanOffTemperature = 89; c->alternatorControl_pFactor = 20.0f;
    c->alternatorControl_iFactor = 0.2f; c->alternatorControl_dFactor = 0.1f; c->alternatorControl_offset = 20;
    c->alternatorControl_periodMs = 10; FILL(c->alternatorVoltageTargetTable, 140);
}

/* setGmLcv() (gm_sbc.cpp): 47 GM_LCV */
static void e_setGmLcv(ce_cfg *c)
{
    gdi_fueling(c);
    gm_gdi(c);
    gm_ecotec3(c);
    c->map_sensor_type = 13; c->hpfpCamLobes = 4; COPY(c->hpfpLobeProfileAngle, t_hpfpLobeProfileAngle);
}

/* setGmSbcGen5() (gm_sbc.cpp): 49 GM_SBC_GEN5 */
static void e_setGmSbcGen5(ce_cfg *c)
{
    gdi_fueling(c);
    gm_gdi(c);
    gm_ecotec3(c);
    c->map_sensor_type = 13; c->hpfpPumpVolume = 490; c->hpfpCamLobes = 3;
}

/* setGmLtg() (gm_sbc.cpp): 55 GM_LTG */
static void e_setGmLtg(ce_cfg *c)
{
    gdi_fueling(c);
    gm_gdi(c);
    gm_ecotec3(c);
    c->hpfpCamLobes = 4; COPY(c->hpfpLobeProfileAngle, t_hpfpLobeProfileAngle);
}

/* setSubaru2011() (subaru.cpp): 56 SUBARU_2011 */
static void e_setSubaru2011(ce_cfg *c)
{
    c->tpsMin = 136; c->tpsMax = 792; c->tps1SecondaryMin = 310; c->tps1SecondaryMax = 834;
    c->throttlePedalUpVoltage = 0.69f; c->throttlePedalWOTVoltage = 3.38f; c->throttlePedalSecondaryUpVoltage = 0.69f;
    c->throttlePedalSecondaryWOTVoltage = 3.38f; CE_SETB(c, allowIdenticalPps, 1);
}

/* setMreVwPassatB6() (vw_b6.cpp): 62 MRE_VW_B6 */
static void e_setMreVwPassatB6(ce_cfg *c)
{
    gdi_fueling(c);
    vw_passat_b6(c);
}

/* setEngineBMW_M73_Proteus() (bmw_m73.cpp): 63 PROTEUS_BMW_M73 */
static void e_setEngineBMW_M73_Proteus(ce_cfg *c)
{
    bmw_m73(c);
    c->map_sensor_type = 9; c->tpsMin = 113; c->tpsMax = 846; c->tps1SecondaryMin = 897; c->tps1SecondaryMax = 161;
    c->tps2Min = 113; c->tps2Max = 846; c->tps2SecondaryMin = 897; c->tps2SecondaryMax = 161;
    c->throttlePedalUpVoltage = 0.73f; c->throttlePedalWOTVoltage = 4.0f; c->throttlePedalSecondaryUpVoltage = 0.34f;
    c->throttlePedalSecondaryWOTVoltage = 1.86f; c->etb_pFactor = 2.7999f; c->etb_iFactor = 25.5f;
    c->etb_dFactor = 0.053f; c->etb_offset = 0; c->etb_periodMs = 5; c->etb_minValue = -100; c->etb_maxValue = 100;
    COPY(c->etbBiasBins, t_etbBiasBins); COPY(c->etbBiasValues, t_etbBiasValues);
}

/* setGmLnf() (gm_sbc.cpp): 65 GM_LNF */
static void e_setGmLnf(ce_cfg *c)
{
    gdi_fueling(c);
    gm_gdi(c);
    c->tpsMin = 880; c->tpsMax = 129; c->tps1SecondaryMin = 118; c->tps1SecondaryMax = 870; c->hpfpPeakPos = 0;
}

/* setHondaObd1() (honda_obd1.cpp): 66 HONDA_OBD1 */
static void e_setHondaObd1(ce_cfg *c)
{
    c->fan1ExtraIdle = 10; c->map_sensor_type = 1; c->mapErrorDetectionTooHigh = 250.0f; c->tpsMin = 124;
    c->tpsMax = 919; c->fuelReferencePressure = 294.0f; c->injectorCompensationMode = 1; c->etbFunctions1 = 0;
    c->etbFunctions2 = 0; c->gppwm1_pwmFrequency = 0; c->gppwm1_loadAxis = 2;
}

/* setFordEcoboost() (ford_ecoboost.cpp): 67 FORD_ECOBOOST */
static void e_setFordEcoboost(ce_cfg *c)
{
    c->hpfpCamLobes = 4; COPY(c->hpfpLobeProfileAngle, t_hpfpLobeProfileAngle);
}

/* setMazdaMiataNB2() (mazda_miata_vvt.cpp): 69 MAZDA_MIATA_NB2 */
static void e_setMazdaMiataNB2(ce_cfg *c)
{
    miata_tables(c);
    miata_96_nb(c);
    miata_nb(c);
    miata_nb2(c);
}

/* setSubaruEG33Defaults() (subaru.cpp): 70 SUBARU_EG33 */
static void e_setSubaruEG33Defaults(ce_cfg *c)
{
    FILL(c->cltIdleCorrTable, 30.0f); c->rpmHardLimit = 6500; CE_SETB(c, useLinearCltSensor, 1); c->tpsMin = 180;
    c->tpsMax = 939; c->tpsErrorDetectionTooLow = -10; c->tpsErrorDetectionTooHigh = 110; c->mapMinBufferLength = 4UL;
    c->cylinderBankSelect1 = 0; c->cylinderBankSelect2 = 1; c->cylinderBankSelect3 = 0; c->cylinderBankSelect4 = 1;
    c->cylinderBankSelect5 = 0; c->cylinderBankSelect6 = 1; CE_SETB(c, canWriteEnabled, 0);
    FILL(c->crankingCycleBaseFuel, 5.0f); c->maxAcRpm = 60; c->tachPulsePerRev = 2000;
    c->idleStepperReactionTime = 10.0f;
}

/* setMazdaMiataNA94() (mazda_miata_1_6.cpp): 80 MAZDA_MIATA_NA94 */
static void e_setMazdaMiataNA94(ce_cfg *c)
{
    miata_tables(c);
    miata_5speed(c);
    miata_na(c);
    miata_na_idle(c);
    c->map_sensor_type = 2; c->fanOnTemperature = 100; c->fanOffTemperature = 96; c->fan2OnTemperature = 95;
    c->fan2OffTemperature = 91;
}

/* setGenesisCoupeBK1() (hyundai.cpp): 82 HELLEN_154_HYUNDAI_COUPE_BK1 */
static void e_setGenesisCoupeBK1(ce_cfg *c)
{
    hyundai_201x(c);
    genesis_coupe(c);
    c->fuelReferencePressure = 379.21164f;
}

/* setMazdaMiataNB1() (mazda_miata_vvt.cpp): 83 MAZDA_MIATA_NB1 */
static void e_setMazdaMiataNB1(ce_cfg *c)
{
    miata_tables(c);
    miata_5speed(c);
    miata_96_nb(c);
    miata_nb(c);
}

/* setMazdaMiataNB2_36() (mazda_miata_vvt.cpp): 86 MAZDA_MIATA_NB2_36 */
static void e_setMazdaMiataNB2_36(ce_cfg *c)
{
    miata_tables(c);
    miata_96_nb(c);
    miata_nb(c);
    miata_nb2(c);
}

/* setHondaK() (honda_k_dbc.cpp): 90 HONDA_K */
static void e_setHondaK(ce_cfg *c)
{
    FILL(c->cltCrankingCorr, 70.0f); c->map_sensor_type = 1; c->tpsMin = 100; c->tpsMax = 830;
    c->fuelReferencePressure = 350.0f; c->injectorCompensationMode = 1; CE_SETB(c, useRunningMathForCranking, 1);
    FILL(c->crankingCycleBaseFuel, 75.0f); c->gppwm1_pwmFrequency = 0;
}

/* setGenesisCoupeBK2() (hyundai.cpp): 95 HELLEN_154_HYUNDAI_COUPE_BK2 */
static void e_setGenesisCoupeBK2(ce_cfg *c)
{
    hyundai_201x(c);
    genesis_coupe(c);
    c->fuelReferencePressure = 586.0544f; c->etbFunctions2 = 4;
}

/* setGmSbc() (gm_sbc.cpp): 98 GM_SBC */
static void e_setGmSbc(ce_cfg *c)
{
    c->map_sensor_type = 13; c->clt_tempC_1 = -40.0f; c->clt_tempC_2 = 40.0f; c->clt_tempC_3 = 130.0f;
    c->clt_resistance_1 = 100000.0f; c->clt_resistance_2 = 1459.0f; c->clt_resistance_3 = 70.0f; c->etbFunctions1 = 0;
    c->etbFunctions2 = 0; CE_SETB(c, stepperDcInvertedPins, 0); CE_SETB(c, useHbridgesToDriveIdleStepper, 1);
    CE_SETB(c, useStepperIdle, 1); CE_SETB(c, stepper_dc_use_two_wires, 0);   /* setStepperHw() */
    c->gppwm1_pwmFrequency = 0; FILL(c->gppwm1_table, 200);
}

/* setHyundaiPb() (hyundai.cpp): 104 HYUNDAI_PB */
static void e_setHyundaiPb(ce_cfg *c)
{
    gdi_fueling(c);
    hyundai_201x(c);
    c->map_sensor_type = 0; c->map_sensor_lowValue = 20.0f; c->map_sensor_highValue = 101.3f;
    c->mapLowValueVoltage = 0.79f; c->mapHighValueVoltage = 4.0f; c->highPressureFuel_value2 = 20000.0f;
    CE_SETB(c, enableAemXSeries, 1); c->totalGearsCount = 5; c->gearRatio[0] = 1200; c->gearRatio[1] = 600;
    c->gearRatio[2] = 440; c->gearRatio[3] = 240; c->gearRatio[4] = 100; COPY(c->injectionPhase, t_injectionPhase);
    c->etbIdleThrottleRange = 6.0f; CE_SETB(c, disableEtbWhenEngineStopped, 1); c->hpfpCamLobes = 4;
    c->mc33_hpfp_i_peak = 100; c->mc33_hpfp_i_hold = 40; COPY(c->hpfpLobeProfileAngle, t_hpfpLobeProfileAngle);
    COPY(c->vvtTable1, t_vvtTable1_T2); COPY(c->vvtTable2, t_vvtTable2);
    CE_SETB(c, rethrowHardFault, 1);
}

static const struct {
    p_u8 id;
    void (*set)(ce_cfg *c);
} sets[] = {
    { 1, e_setMiataNB2_Proteus_TCU },
    { 2, e_setDodgeNeon1995EngineConfiguration },
    { 3, e_setFordAspireEngineConfiguration },
    { 5, e_setGmLs4 },
    { 6, e_setHarley },
    { 7, e_setFordInline6 },
    { 8, e_setGy6139qmbDefaultEngineConfiguration },
    { 9, e_setMaverickX3 },
    { 10, e_setMazdaMiata96 },
    { 14, e_setFordEscortGt },
    { 16, e_bmwN52 },
    { 17, e_configureTcu4R70W },
    { 20, e_setMazdaMiataNC },
    { 27, e_setGmLs4 },
    { 29, e_setSachs },
    { 31, e_setEngineBMW_M73_microRusEfi },
    { 32, e_setVwAba },
    { 33, e_setSlingshot },
    { 34, e_setMazdaMiataNA6 },
    { 35, e_setSlingshot },
    { 36, mercedes_m111 },
    { 39, e_setProteusVwPassatB6 },
    { 40, bmw_m73 },
    { 41, e_setMiataNA6_MAP_Frankenso },
    { 44, e_setToyota_2jz_vics },
    { 46, e_setDodgeNeonNGCEngineConfiguration },
    { 47, e_setGmLcv },
    { 49, e_setGmSbcGen5 },
    { 50, e_setEngineBMW_M73_microRusEfi },
    { 51, e_setEngineBMW_M73_microRusEfi },
    { 54, e_setMaverickX3 },
    { 55, e_setGmLtg },
    { 56, e_setSubaru2011 },
    { 62, e_setMreVwPassatB6 },
    { 63, e_setEngineBMW_M73_Proteus },
    { 64, e_setDodgeRam1996 },
    { 65, e_setGmLnf },
    { 66, e_setHondaObd1 },
    { 67, e_setFordEcoboost },
    { 68, mercedes_m111 },
    { 69, e_setMazdaMiataNB2 },
    { 70, e_setSubaruEG33Defaults },
    { 72, nissan_vq },
    { 80, e_setMazdaMiataNA94 },
    { 82, e_setGenesisCoupeBK1 },
    { 83, e_setMazdaMiataNB1 },
    { 86, e_setMazdaMiataNB2_36 },
    { 90, e_setHondaK },
    { 95, e_setGenesisCoupeBK2 },
    { 98, e_setGmSbc },
    { 103, nissan_vq },
    { 104, e_setHyundaiPb }
};

int ce_etype_page2(ce_cfg *c, int engine_type)
{
    unsigned i;

    for (i = 0; i < sizeof(sets) / sizeof(sets[0]); i++)
        if (sets[i].id == engine_type) {
            sets[i].set(c);
            return 1;
        }
    return 0;
}
