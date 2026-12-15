/* test_etype_p2.c - the fields rusEFI's engine presets set on tune pages 2 and 4 (ce_etype_p2.c).
 *
 * The table is what rusEFI at 4185dc5 assigns: resetConfigurationExt() of every engine type, run twice over a
 * configuration whose bytes were filled with 0x5A and with 0xA5 before applyEngineType(); an element that comes out equal
 * in both runs is assigned, with the value the plain run has. The same two fills are applied to cefi's tune here, so
 * the test finds a field the preset must not touch as well as a wrong value.
 *
 * "name=value": the stored number of a field (a bit or a list 0, 1 ..., a float in its unit); "name=v,v,..." a table,
 * "name=v*n" a table of equal values, "name.k=v" element k. A string that ends in ',' goes on in the next row.
 *
 * Not in the table, as ce_etype_p2.c does not set them (the board's hardware): *_hwChannel, *AdcChannel, output and input
 * pins and pin modes, the transmission's range inputs and solenoids, the MC33816's pins and SPI device, isSdCardEnabled; clt/iat_bias_resistor are tested below. engineChartSize 400
 * and 450 are cefi's limit 300. injectionPhase and injPhaseLoadBins are for rusEFI's default table size, 16 x 16. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "t.h"
#include "ce_etype.h"

typedef struct {
    int id;
    const char *set;
} p2row;

static const p2row want[] = {
    /* setMiataNB2_Proteus_TCU */
    { 1, "driveWheelRevPerKm=544 vssGearRatio=4300 vssToothCount=22 tcuEnabled=1 tcuSolenoidTable.0=1" },
    { 1, "tcuSolenoidTable.1=0 tcuSolenoidTable.10=1 tcuSolenoidTable.11=0 tcuSolenoidTable.20=1" },
    { 1, "tcuSolenoidTable.21=0 tcuSolenoidTable.30=1 tcuSolenoidTable.31=1 tcuSolenoidTable.40=0" },
    { 1, "tcuSolenoidTable.41=1 tcuSolenoidTable.50=0 tcuSolenoidTable.51=0" },
    /* setDodgeNeon1995EngineConfiguration */
    { 2, "mapErrorDetectionTooHigh=1.2e+02 clt_tempC_1=0 clt_tempC_2=3e+01 clt_tempC_3=1e+02" },
    { 2, "clt_resistance_1=3.25e+04 clt_resistance_2=7.55e+03 clt_resistance_3=7e+02" },
    /* setFordAspireEngineConfiguration */
    { 3, "sparkDwellRpmBins=50,100,150,200,250,500,4500,12500" },
    { 3, "sparkDwellValues=400,400,400,400,400,400,400,0 engineSnifferRpmThreshold=13000" },
    /* setGmLs4 */
    { 5, "rpmHardLimit=6000 map_sensor_type=13 clt_tempC_1=-4e+01 clt_tempC_2=4e+01 clt_tempC_3=1.3e+02" },
    { 5, "clt_resistance_1=1e+05 clt_resistance_2=1459 clt_resistance_3=7e+01 tpsMin=880 tpsMax=129" },
    { 5, "tps1SecondaryMin=118 tps1SecondaryMax=870 throttlePedalUpVoltage=0.51" },
    { 5, "throttlePedalWOTVoltage=2.11 throttlePedalSecondaryUpVoltage=1.01" },
    { 5, "throttlePedalSecondaryWOTVoltage=4.23 cylinderBankSelect1=0 cylinderBankSelect2=1" },
    { 5, "cylinderBankSelect3=0 cylinderBankSelect4=1 cylinderBankSelect5=0 cylinderBankSelect6=1" },
    { 5, "cylinderBankSelect7=0 cylinderBankSelect8=1 fuelReferencePressure=4e+02" },
    { 5, "injectorCompensationMode=1 etb_pFactor=7.320831 etb_iFactor=116.5986 etb_dFactor=0.0765" },
    { 5, "etb_minValue=-90 etb_maxValue=90 etbIdleThrottleRange=3e+01 etbFunctions2=0 tpsAccelLookback=6" },
    { 5, "tpsAccelEnrichmentThreshold=5 tpsDecelEnleanmentThreshold=7 tpsAccelFractionPeriod=3" },
    { 5, "tpsAccelFractionDivisor=1.5" },
    /* setHarley */
    { 6, "timing_offset_cylinder1=-22.5 timing_offset_cylinder2=22.5 map_sensor_type=0" },
    { 6, "map_sensor_lowValue=2e+01 map_sensor_highValue=101.3 mapLowValueVoltage=0.79" },
    { 6, "mapHighValueVoltage=4 enableAemXSeries=1 overrideTriggerGaps=1 gapTrackingLengthOverride=3" },
    { 6, "triggerGapOverrideFrom.0=0.75 triggerGapOverrideFrom.1=0.05 triggerGapOverrideFrom.2=1.85" },
    { 6, "triggerGapOverrideTo.0=1.25 triggerGapOverrideTo.1=0.5 triggerGapOverrideTo.2=6" },
    { 6, "scriptSetting.0=3e+02 scriptSetting.1=5e+03 mapCamDetectionAnglePosition=5e+01" },
    /* setFordInline6 */
    { 7, "sparkDwellRpmBins=0,1000,2000,3000,4000,5000,6000,7000 sparkDwellValues=50*8 clt_tempC_1=-1e+01" },
    { 7, "clt_tempC_2=6e+01 clt_tempC_3=1.2e+02 clt_resistance_1=1.6031e+05 clt_resistance_2=7.7e+03" },
    { 7, "clt_resistance_3=1.18e+03 iat_tempC_1=-1e+01 iat_tempC_2=6e+01 iat_tempC_3=1.2e+02" },
    { 7, "iat_resistance_1=1.6031e+05 iat_resistance_2=7.7e+03 iat_resistance_3=1.18e+03" },
    /* setGy6139qmbDefaultEngineConfiguration */
    { 8, "cltIdleRpmBins=-40,-30,-20,0,10,20,30,40,60,70,80,90,100,120,130,140 cltIdleRpm=100*16" },
    { 8, "rpmHardLimit=9000" },
    /* setMaverickX3 */
    { 9, "useSeparateAdvanceForIdle=1" },
    { 9, "idleAdvance=1e+01,10.571428,11.142858,11.714286,12.285714,12.857142,13.428572,14" },
    { 9, "sparkDwellValues=400,330,320,310,305,297,288,280 dwellVoltageCorrValues=63,60,58,55,53,50,45,40" },
    { 9, "useIdleTimingPidControl=1 cltCrankingCorr=1,1,1,0.8,0.8,0.8,0.8,0.8" },
    { 9, "idleTimingPid_dFactor=0.0005 idleTimingSoftEntryTime=1 iacByTpsTaper=5" },
    { 9, "idlePidDeactivationTpsThreshold=2 idleTimingPid_minValue=-5 idleTimingPid_maxValue=5" },
    { 9, "cltIdleRpm=93,93,90,85,83,80,78,75,75,73,73,72,70,70,75,80 fan2ExtraIdle=0 iacByTpsHoldTime=20" },
    { 9, "iacByTpsDecayTime=20 tpsMin=98 tpsMax=926 tps1SecondaryMin=891 tps1SecondaryMax=69" },
    { 9, "throttlePedalUpVoltage=0.25 throttlePedalWOTVoltage=1.49 throttlePedalSecondaryUpVoltage=0.49" },
    { 9, "throttlePedalSecondaryWOTVoltage=2.98 vssToothCount=10 isBoostControlEnabled=1" },
    { 9, "boostRpmBins=0,11,23,34,46,57,69,80 etb_pFactor=12.0794 etb_iFactor=213.349" },
    { 9, "etb_dFactor=0.113607 etbIdleThrottleRange=1e+01 disableEtbWhenEngineStopped=1" },
    { 9, "pedalToTpsRpmBins=0,11,23,34,46,57,69,80 vvtControlMinRpm=2000 tpsAccelLookback=6" },
    { 9, "tpsAccelEnrichmentThreshold=12 tpsDecelEnleanmentThreshold=7 tpsAccelFractionPeriod=3" },
    { 9, "fanOnTemperature=87 fanOffTemperature=82 disableFan1WhenStopped=1 disableFan2WhenStopped=1" },
    { 9, "gppwm1_dutyIfError=100 gppwm1_pwmFrequency=0 gppwm1_loadAxis=2 gppwm1_rpmAxis=4" },
    /* setMazdaMiata96 */
    { 10, "cylinderBore=83 useIdleTimingPidControl=1 idleMode=0 cltCrankingCorr=36*8" },
    { 10, "idleRpmPid_pFactor=0.0065 idleRpmPid_iFactor=0.3 idleRpmPid_dFactor=0.002" },
    { 10, "cltIdleRpmBins=-40,-30,-20,0,10,20,30,40,60,70,80,90,100,120,130,140 idlePidRpmUpperLimit=350" },
    { 10, "afterCrankingIACtaperDuration=189*6 iacByTpsTaper=6 idlePidRpmDeadZone=100" },
    { 10, "idleRpmPid_periodMs=100 idleRpmPid_minValue=-20 idleRpmPid_maxValue=20 idlerpmpid_iTermMin=-15" },
    { 10, "idlerpmpid_iTermMax=30 cltIdleRpm=59,58,57,56,55,54,53,51,50,49,48,48,48,48,48,48" },
    { 10, "acIdleExtraOffset=15 iacCoastingRpmBins=10,15,20,25,30,35,40,45,50,55,60,65,70,75,80,85" },
    { 10, "iacCoasting=80*16 rpmHardLimit=7200 map_sensor_type=14 clt_tempC_1=-2e+01 clt_tempC_2=4e+01" },
    { 10, "clt_tempC_3=8e+01 clt_resistance_1=1.615e+04 clt_resistance_2=1.15e+03 clt_resistance_3=3.3e+02" },
    { 10, "iat_tempC_1=-2e+01 iat_tempC_2=4e+01 iat_tempC_3=8e+01 iat_resistance_1=1.615e+04" },
    { 10, "iat_resistance_2=1.15e+03 iat_resistance_3=3.3e+02 tpsMin=100 tpsMax=650 driveWheelRevPerKm=551" },
    { 10, "vssGearRatio=1122 vssToothCount=4 totalGearsCount=5 gearRatio.0=314 gearRatio.1=189" },
    { 10, "gearRatio.2=133 gearRatio.3=100 gearRatio.4=81 finalGearRatio=430 engineChartSize=200" },
    { 10, "crankingCycleBaseFuel=27.5*32 fan1AcMode=1 fan2AcMode=1 alternatorVoltageTargetTable=142*16" },
    { 10, "tachPulsePerRev=2000" },
    /* setFordEscortGt */
    { 14, "sparkDwellRpmBins=50,100,150,200,250,500,4500,12500" },
    { 14, "sparkDwellValues=400,400,400,400,400,400,400,0" },
    /* bmwN52 */
    { 16, "tpsMin=909 tpsMax=116 tps1SecondaryMin=150 tps1SecondaryMax=943 throttlePedalUpVoltage=0.625" },
    { 16, "throttlePedalWOTVoltage=2.23 throttlePedalSecondaryUpVoltage=0.947" },
    { 16, "throttlePedalSecondaryWOTVoltage=4.197 canNbcType=6" },
    /* configureTcu4R70W */
    { 17, "tcuEnabled=1 gearControllerMode=3 transmissionControllerMode=2 tcu_pc_solenoid_freq=240" },
    { 17, "tcu_shiftTime=6e+02 tcu_rangeSensorBiasResistor=1753 tcuSolenoidTable.0=1 tcuSolenoidTable.1=1" },
    { 17, "tcuSolenoidTable.2=1 tcuSolenoidTable.3=0 tcuSolenoidTable.4=0 tcuSolenoidTable.5=1" },
    { 17, "tcuSolenoidTable.10=0 tcuSolenoidTable.11=0 tcuSolenoidTable.12=0 tcuSolenoidTable.13=0" },
    { 17, "tcuSolenoidTable.14=1 tcuSolenoidTable.15=1 tcu_pcAirmassBins=10,22,44,70,100,150,180,200" },
    { 17, "tcu_pcValsR=40,35,30,30,30,25,10,10 tcu_pcValsN=40,35,30,30,30,25,10,10" },
    { 17, "tcu_pcVals1=40,35,30,30,30,25,10,10 tcu_pcVals2=40,35,30,30,30,25,10,10" },
    { 17, "tcu_pcVals3=40,35,30,30,30,25,10,10 tcu_pcVals4=40,35,30,30,30,25,10,10" },
    { 17, "tcu_pcVals12=80,60,50,44,40,20,10,10 tcu_pcVals23=45,40,35,30,35,15,10,10" },
    { 17, "tcu_pcVals34=35,32,30,38,25,15,10,10 tcu_pcVals21=60,55,50,45,40,35,30,30" },
    { 17, "tcu_pcVals32=60,55,50,45,40,35,30,30 tcu_pcVals43=60,55,50,45,40,35,30,30" },
    { 17, "tcu_tccTpsBins=11,22,33,44,55,66,77,88 tcu_tccLockSpeed=40,45,52,60,70,83,97,115" },
    { 17, "tcu_tccUnlockSpeed=30,35,41,49,53,67,78,93 tcu_shiftTpsBins=11,22,33,44,55,67,76,88" },
    { 17, "tcu_shiftSpeed12=10,12,16,23,28,32,38,42 tcu_shiftSpeed23=20,25,31,37,45,55,63,72" },
    { 17, "tcu_shiftSpeed34=35,40,47,55,65,78,92,110 tcu_shiftSpeed21=5,7,11,17,20,23,26,32" },
    { 17, "tcu_shiftSpeed32=10,13,21,30,35,45,50,55 tcu_shiftSpeed43=25,30,36,44,48,62,73,88" },
    { 17, "tcu_rangeP.0=1.85e+04 tcu_rangeP.1=0 tcu_rangeP.2=0 tcu_rangeR.0=6072 tcu_rangeR.1=0" },
    { 17, "tcu_rangeR.2=0 tcu_rangeN.0=3028 tcu_rangeN.1=0 tcu_rangeN.2=0 tcu_rangeD.0=1645 tcu_rangeD.1=0" },
    { 17, "tcu_rangeD.2=0 tcu_rangeM.1=3 tcu_rangeM3.1=3 tcu_rangeM2.0=864 tcu_rangeM2.1=0 tcu_rangeM2.2=0" },
    { 17, "tcu_rangeM1.0=358 tcu_rangeM1.1=0 tcu_rangeM1.2=0 tcu_rangePlus.0=0 tcu_rangePlus.1=1" },
    { 17, "tcu_rangePlus.2=0 tcu_rangeMinus.0=0 tcu_rangeMinus.1=0 tcu_rangeMinus.2=1 tcu_rangeLow.1=3" },
    /* setMazdaMiataNC */
    { 20, "fuelReferencePressure=3.8e+02 injectorCompensationMode=1" },
    /* setSachs */
    { 29, "engineChartSize=300 twoStroke=1" },
    /* setEngineBMW_M73_microRusEfi */
    { 31, "cylinderBore=85 tpsMin=891 tpsMax=177 etb_pFactor=2 etb_iFactor=0.35 canNbcType=0" },
    { 31, "crankingCycleBaseFuel=27*32" },
    /* setVwAba */
    { 32, "map_sensor_type=6 afr_type=4 afr_v1=0 afr_value1=1e+01 afr_v2=5 afr_value2=2e+01 tpsMin=740" },
    { 32, "tpsMax=135 injPhaseLoadBins=20,26,32,38,44,50,56,62,68,74,80,86,92,98,104,110" },
    /* setSlingshot */
    { 33, "map_sensor_type=0 map_sensor_lowValue=2e+01 map_sensor_highValue=2.5e+02 mapLowValueVoltage=0.3" },
    { 33, "mapHighValueVoltage=4.65" },
    /* setMazdaMiataNA6 */
    { 34, "cylinderBore=78 idleMode=0 idleRpmPid_pFactor=0.01 idleRpmPid_iFactor=1e-05" },
    { 34, "idleRpmPid_dFactor=0.0001 cltIdleRpmBins=-40,-30,-20,0,10,20,30,40,60,70,80,90,100,120,130,140" },
    { 34, "idleRpmPid_periodMs=100 idleRpmPid_minValue=20" },
    { 34, "cltIdleRpm=59,58,57,56,55,54,53,51,50,49,48,48,48,48,48,48" },
    { 34, "iacCoastingRpmBins=10,15,20,25,30,35,40,45,50,55,60,65,70,75,80,85 iacCoasting=80*16" },
    { 34, "rpmHardLimit=7200 map_sensor_type=2 clt_tempC_1=-2e+01 clt_tempC_2=4e+01 clt_tempC_3=8e+01" },
    { 34, "clt_resistance_1=1.615e+04 clt_resistance_2=1.15e+03 clt_resistance_3=3.3e+02" },
    { 34, "iat_tempC_1=-2e+01 iat_tempC_2=4e+01 iat_tempC_3=8e+01 iat_resistance_1=1.615e+04" },
    { 34, "iat_resistance_2=1.15e+03 iat_resistance_3=3.3e+02 tpsMin=100 tpsMax=650 driveWheelRevPerKm=551" },
    { 34, "vssGearRatio=1122 vssToothCount=4 totalGearsCount=5 gearRatio.0=314 gearRatio.1=189" },
    { 34, "gearRatio.2=133 gearRatio.3=100 gearRatio.4=81 finalGearRatio=430 engineChartSize=200" },
    { 34, "crankingCycleBaseFuel=27.5*32 fan1AcMode=1 fan2AcMode=1 tachPulsePerRev=2000" },
    /* setHellenMercedes128_4_cyl */
    { 36, "cylinderBore=89.9 enableSoftwareKnock=1 map_sensor_type=0 map_sensor_lowValue=2e+01" },
    { 36, "map_sensor_highValue=2.5e+02 mapLowValueVoltage=0.3 mapHighValueVoltage=4.65 clt_tempC_1=0" },
    { 36, "clt_tempC_2=3e+01 clt_tempC_3=5e+01 clt_resistance_1=5.75e+03 clt_resistance_2=1.75e+03" },
    { 36, "clt_resistance_3=7.5e+02 iat_tempC_1=0 iat_tempC_2=22 iat_tempC_3=1e+02" },
    { 36, "iat_resistance_1=7.4e+03 iat_resistance_2=2.18e+03 iat_resistance_3=1.8e+02 tpsMin=891" },
    { 36, "tpsMax=69 tps1SecondaryMin=98 tps1SecondaryMax=926 throttlePedalUpVoltage=0.38" },
    { 36, "throttlePedalWOTVoltage=4.77 throttlePedalSecondaryUpVoltage=4.64" },
    { 36, "throttlePedalSecondaryWOTVoltage=2.47 etb_pFactor=5.12 etb_iFactor=47 etb_dFactor=0.088" },
    { 36, "etb_offset=0 canVssNbcType=1 enableCanVss=1 canNbcType=5" },
    /* setProteusVwPassatB6 */
    { 39, "idleMode=0 idlePidRpmDeadZone=500 map_sensor_type=10 lowPressureFuel_v1=0.5" },
    { 39, "lowPressureFuel_value1=0 lowPressureFuel_v2=4.5 lowPressureFuel_value2=1378.9514" },
    { 39, "highPressureFuel_v1=0.5 highPressureFuel_value1=0 highPressureFuel_v2=4.5" },
    { 39, "highPressureFuel_value2=1.4e+04 injectorPressureType=1 tpsMin=890 tpsMax=70" },
    { 39, "tps1SecondaryMin=102 tps1SecondaryMax=891 throttlePedalUpVoltage=0.36" },
    { 39, "throttlePedalWOTVoltage=2.13 throttlePedalSecondaryUpVoltage=0.73" },
    { 39, "throttlePedalSecondaryWOTVoltage=4.3 injectionTimingMode=2 injectionPhase=-200*256" },
    { 39, "fuelReferencePressure=1e+04 injector_battLagCorrTable=20*16 injectorCompensationMode=2" },
    { 39, "etb_pFactor=5.12 etb_iFactor=47 etb_dFactor=0.088 etb_offset=0 disableEtbWhenEngineStopped=1" },
    { 39, "scriptCurve1Bins=139,152,1.8e+02,217,2.8e+02,3e+02,365,3657,3658,3659,3.66e+03,3661,3662,3663," },
    { 39, "3664,3665" },
    { 39, "scriptCurve1=3.58,4.5,6.7,11,22,25,4e+01,4e+03,4e+03,4e+03,4e+03,4e+03,4e+03,4e+03,4e+03,4e+03" },
    { 39, "gppwm1_dutyIfError=90 gppwm1_pwmFrequency=25 gppwm1_loadAxis=5 gppwm1_table=180*64" },
    { 39, "gppwm2_dutyIfError=50 gppwm2_pwmFrequency=20 gppwm2_loadAxis=5 gppwm2_table=100*64" },
    /* setBMW_M73_TwoCoilUnitTest */
    { 40, "cylinderBore=85 canNbcType=0 crankingCycleBaseFuel=27*32" },
    /* setMiataNA6_MAP_Frankenso */
    { 41, "cylinderBore=78 idleMode=0 idleRpmPid_pFactor=0.01 idleRpmPid_iFactor=1e-05" },
    { 41, "idleRpmPid_dFactor=0.0001 cltIdleRpmBins=-40,-30,-20,0,10,20,30,40,60,70,80,90,100,120,130,140" },
    { 41, "idleRpmPid_periodMs=100 idleRpmPid_minValue=20" },
    { 41, "cltIdleRpm=59,58,57,56,55,54,53,51,50,49,48,48,48,48,48,48" },
    { 41, "iacCoastingRpmBins=10,15,20,25,30,35,40,45,50,55,60,65,70,75,80,85 iacCoasting=80*16" },
    { 41, "rpmHardLimit=7200 map_sensor_type=6 clt_tempC_1=-2e+01 clt_tempC_2=4e+01 clt_tempC_3=8e+01" },
    { 41, "clt_resistance_1=1.615e+04 clt_resistance_2=1.15e+03 clt_resistance_3=3.3e+02" },
    { 41, "iat_tempC_1=-2e+01 iat_tempC_2=4e+01 iat_tempC_3=8e+01 iat_resistance_1=1.615e+04" },
    { 41, "iat_resistance_2=1.15e+03 iat_resistance_3=3.3e+02 tpsMin=100 tpsMax=650 driveWheelRevPerKm=551" },
    { 41, "vssGearRatio=1122 vssToothCount=4 totalGearsCount=5 gearRatio.0=314 gearRatio.1=189" },
    { 41, "gearRatio.2=133 gearRatio.3=100 gearRatio.4=81 finalGearRatio=430 engineChartSize=200" },
    { 41, "crankingCycleBaseFuel=27.5*32 fan1AcMode=1 fan2AcMode=1 tachPulsePerRev=2000" },
    /* setToyota_2jz_vics */
    { 44, "map_sensor_type=0 clt_tempC_1=-2e+01 clt_tempC_2=4e+01 clt_tempC_3=1.2e+02" },
    { 44, "clt_resistance_1=1.5e+04 clt_resistance_2=1.2e+03 clt_resistance_3=2e+02 iat_tempC_1=-2e+01" },
    { 44, "iat_tempC_2=4e+01 iat_tempC_3=1.2e+02 iat_resistance_1=1.5e+04 iat_resistance_2=1.2e+03" },
    { 44, "iat_resistance_3=2e+02 engineChartSize=300" },
    /* setDodgeNeonNGCEngineConfiguration */
    { 46, "cylinderBore=87.5 cltIdleCorrTable=36*16 map_sensor_type=4 clt_tempC_1=-4e+01 clt_tempC_2=3e+01" },
    { 46, "clt_tempC_3=1.2e+02 clt_resistance_1=3.3666e+05 clt_resistance_2=7.55e+03" },
    { 46, "clt_resistance_3=3.9e+02 iat_tempC_1=-4e+01 iat_tempC_2=3e+01 iat_tempC_3=1.2e+02" },
    { 46, "iat_resistance_1=3.3666e+05 iat_resistance_2=7.55e+03 iat_resistance_3=3.9e+02 tpsMin=125" },
    { 46, "tpsMax=625 injPhaseLoadBins=20,27,33,40,47,53,60,67,73,80,87,93,100,107,113,120" },
    { 46, "tpsAccelEnrichmentThreshold=1e+01 fanOnTemperature=92 fanOffTemperature=89" },
    { 46, "alternatorControl_pFactor=2e+01 alternatorControl_iFactor=0.2 alternatorControl_dFactor=0.1" },
    { 46, "alternatorControl_offset=20 alternatorControl_periodMs=10 alternatorVoltageTargetTable=140*16" },
    /* setGmLcv */
    { 47, "map_sensor_type=13 highPressureFuel_v1=0.5 highPressureFuel_value1=0 highPressureFuel_v2=4.5" },
    { 47, "highPressureFuel_value2=2.53e+04 injectorPressureType=1 throttlePedalUpVoltage=1" },
    { 47, "throttlePedalWOTVoltage=4.25 throttlePedalSecondaryUpVoltage=0.5" },
    { 47, "throttlePedalSecondaryWOTVoltage=2.14 injectionTimingMode=2 injectionPhase=-200*256" },
    { 47, "fuelReferencePressure=1e+04 injector_battLagCorrTable=20*16 injectorCompensationMode=2" },
    { 47, "etbFunctions2=0 hpfpCamLobes=4 mc33_hpfp_i_peak=100 mc33_hpfp_i_hold=70" },
    { 47, "hpfpLobeProfileAngle=0,11,25,36,48,60,72,84,96,108,120,132,144,155,169,180" },
    /* setGmSbcGen5 */
    { 49, "map_sensor_type=13 highPressureFuel_v1=0.5 highPressureFuel_value1=0 highPressureFuel_v2=4.5" },
    { 49, "highPressureFuel_value2=2.53e+04 injectorPressureType=1 throttlePedalUpVoltage=1" },
    { 49, "throttlePedalWOTVoltage=4.25 throttlePedalSecondaryUpVoltage=0.5" },
    { 49, "throttlePedalSecondaryWOTVoltage=2.14 injectionTimingMode=2 injectionPhase=-200*256" },
    { 49, "fuelReferencePressure=1e+04 injector_battLagCorrTable=20*16 injectorCompensationMode=2" },
    { 49, "etbFunctions2=0 hpfpPumpVolume=490 hpfpCamLobes=3 mc33_hpfp_i_peak=100 mc33_hpfp_i_hold=70" },
    /* setGmLtg */
    { 55, "highPressureFuel_v1=0.5 highPressureFuel_value1=0 highPressureFuel_v2=4.5" },
    { 55, "highPressureFuel_value2=2.53e+04 injectorPressureType=1 throttlePedalUpVoltage=1" },
    { 55, "throttlePedalWOTVoltage=4.25 throttlePedalSecondaryUpVoltage=0.5" },
    { 55, "throttlePedalSecondaryWOTVoltage=2.14 injectionTimingMode=2 injectionPhase=-200*256" },
    { 55, "fuelReferencePressure=1e+04 injector_battLagCorrTable=20*16 injectorCompensationMode=2" },
    { 55, "etbFunctions2=0 hpfpCamLobes=4 mc33_hpfp_i_peak=100 mc33_hpfp_i_hold=70" },
    { 55, "hpfpLobeProfileAngle=0,11,25,36,48,60,72,84,96,108,120,132,144,155,169,180" },
    /* setSubaru2011 */
    { 56, "tpsMin=136 tpsMax=792 tps1SecondaryMin=310 tps1SecondaryMax=834 throttlePedalUpVoltage=0.69" },
    { 56, "throttlePedalWOTVoltage=3.38 throttlePedalSecondaryUpVoltage=0.69" },
    { 56, "throttlePedalSecondaryWOTVoltage=3.38 allowIdenticalPps=1" },
    /* setMreVwPassatB6 */
    { 62, "idleMode=0 idlePidRpmDeadZone=500 map_sensor_type=10 lowPressureFuel_v1=0.5" },
    { 62, "lowPressureFuel_value1=0 lowPressureFuel_v2=4.5 lowPressureFuel_value2=1378.9514" },
    { 62, "highPressureFuel_v1=0.5 highPressureFuel_value1=0 highPressureFuel_v2=4.5" },
    { 62, "highPressureFuel_value2=1.4e+04 injectorPressureType=1 tpsMin=890 tpsMax=70" },
    { 62, "tps1SecondaryMin=102 tps1SecondaryMax=891 throttlePedalUpVoltage=0.36" },
    { 62, "throttlePedalWOTVoltage=2.13 throttlePedalSecondaryUpVoltage=0.73" },
    { 62, "throttlePedalSecondaryWOTVoltage=4.3 injectionTimingMode=2 injectionPhase=-200*256" },
    { 62, "fuelReferencePressure=1e+04 injector_battLagCorrTable=20*16 injectorCompensationMode=2" },
    { 62, "etb_pFactor=5.12 etb_iFactor=47 etb_dFactor=0.088 etb_offset=0 disableEtbWhenEngineStopped=1" },
    { 62, "gppwm1_dutyIfError=90 gppwm1_pwmFrequency=25 gppwm1_loadAxis=5 gppwm1_table=180*64" },
    { 62, "gppwm2_dutyIfError=50 gppwm2_pwmFrequency=20 gppwm2_loadAxis=5 gppwm2_table=100*64" },
    /* setEngineBMW_M73_Proteus */
    { 63, "cylinderBore=85 map_sensor_type=9 tpsMin=113 tpsMax=846 tps1SecondaryMin=897" },
    { 63, "tps1SecondaryMax=161 tps2Min=113 tps2Max=846 tps2SecondaryMin=897 tps2SecondaryMax=161" },
    { 63, "throttlePedalUpVoltage=0.73 throttlePedalWOTVoltage=4 throttlePedalSecondaryUpVoltage=0.34" },
    { 63, "throttlePedalSecondaryWOTVoltage=1.86 etb_pFactor=2.7999 etb_iFactor=25.5 etb_dFactor=0.053" },
    { 63, "etb_offset=0 etb_periodMs=5 etb_minValue=-100 etb_maxValue=100" },
    { 63, "etbBiasBins=0,19,21,22,23,25,3e+01,1e+02 etbBiasValues=-18,-17,-15,0,16,2e+01,2e+01,2e+01" },
    { 63, "canNbcType=0 crankingCycleBaseFuel=27*32" },
    /* setDodgeRam1996 */
    { 64, "map_sensor_type=4 clt_tempC_1=-4e+01 clt_tempC_2=3e+01 clt_tempC_3=1.2e+02" },
    { 64, "clt_resistance_1=3.3666e+05 clt_resistance_2=7.55e+03 clt_resistance_3=3.9e+02" },
    { 64, "iat_tempC_1=-4e+01 iat_tempC_2=3e+01 iat_tempC_3=1.2e+02 iat_resistance_1=3.3666e+05" },
    { 64, "iat_resistance_2=7.55e+03 iat_resistance_3=3.9e+02" },
    /* setGmLnf */
    { 65, "highPressureFuel_v1=0.5 highPressureFuel_value1=0 highPressureFuel_v2=4.5" },
    { 65, "highPressureFuel_value2=2.53e+04 injectorPressureType=1 tpsMin=880 tpsMax=129" },
    { 65, "tps1SecondaryMin=118 tps1SecondaryMax=870 throttlePedalUpVoltage=1 throttlePedalWOTVoltage=4.25" },
    { 65, "throttlePedalSecondaryUpVoltage=0.5 throttlePedalSecondaryWOTVoltage=2.14 injectionTimingMode=2" },
    { 65, "injectionPhase=-200*256 fuelReferencePressure=1e+04 injector_battLagCorrTable=20*16" },
    { 65, "injectorCompensationMode=2 etbFunctions2=0 hpfpPeakPos=0 mc33_hpfp_i_peak=100" },
    { 65, "mc33_hpfp_i_hold=70" },
    /* setHondaObd1 */
    { 66, "fan1ExtraIdle=10 map_sensor_type=1 mapErrorDetectionTooHigh=2.5e+02 tpsMin=124 tpsMax=919" },
    { 66, "fuelReferencePressure=294 injectorCompensationMode=1 etbFunctions1=0 etbFunctions2=0" },
    { 66, "gppwm1_pwmFrequency=0 gppwm1_loadAxis=2" },
    /* setFordEcoboost */
    { 67, "hpfpCamLobes=4 hpfpLobeProfileAngle=0,11,25,36,48,60,72,84,96,108,120,132,144,155,169,180" },
    /* setMercedesM111EngineConfiguration */
    { 68, "cylinderBore=89.9 enableSoftwareKnock=1 map_sensor_type=0 map_sensor_lowValue=2e+01" },
    { 68, "map_sensor_highValue=2.5e+02 mapLowValueVoltage=0.3 mapHighValueVoltage=4.65 clt_tempC_1=0" },
    { 68, "clt_tempC_2=3e+01 clt_tempC_3=5e+01 clt_resistance_1=5.75e+03 clt_resistance_2=1.75e+03" },
    { 68, "clt_resistance_3=7.5e+02 iat_tempC_1=0 iat_tempC_2=22 iat_tempC_3=1e+02" },
    { 68, "iat_resistance_1=7.4e+03 iat_resistance_2=2.18e+03 iat_resistance_3=1.8e+02 tpsMin=891" },
    { 68, "tpsMax=69 tps1SecondaryMin=98 tps1SecondaryMax=926 throttlePedalUpVoltage=0.38" },
    { 68, "throttlePedalWOTVoltage=4.77 throttlePedalSecondaryUpVoltage=4.64" },
    { 68, "throttlePedalSecondaryWOTVoltage=2.47 etb_pFactor=5.12 etb_iFactor=47 etb_dFactor=0.088" },
    { 68, "etb_offset=0 canVssNbcType=1 enableCanVss=1 canNbcType=5" },
    /* setMazdaMiataNB2 */
    { 69, "cylinderBore=83 useIdleTimingPidControl=1 idleMode=0 cltCrankingCorr=6e+01*8" },
    { 69, "idleRpmPid_pFactor=0.0065 idleRpmPid_iFactor=0.3 idleRpmPid_dFactor=0.002" },
    { 69, "cltIdleRpmBins=-40,-30,-20,0,10,20,30,40,60,70,80,90,100,120,130,140 idlePidRpmUpperLimit=350" },
    { 69, "afterCrankingIACtaperDuration=250*6 iacByTpsTaper=6 idlePidRpmDeadZone=100" },
    { 69, "idleRpmPid_minValue=-8 idleRpmPid_maxValue=10 idlerpmpid_iTermMin=-15 idlerpmpid_iTermMax=30" },
    { 69, "cltIdleRpm=59,58,57,56,55,54,53,51,50,49,48,48,48,48,48,48 acIdleExtraOffset=15" },
    { 69, "iacCoastingRpmBins=10,15,20,25,30,35,40,45,50,55,60,65,70,75,80,85 iacCoasting=80*16" },
    { 69, "rpmHardLimit=7200 clt_tempC_1=-2e+01 clt_tempC_2=23.8889 clt_tempC_3=1.2e+02" },
    { 69, "clt_resistance_1=1.8e+04 clt_resistance_2=2.1e+03 clt_resistance_3=1e+02 iat_tempC_1=-2e+01" },
    { 69, "iat_tempC_2=23.8889 iat_tempC_3=1.2e+02 iat_resistance_1=1.8e+04 iat_resistance_2=2.1e+03" },
    { 69, "iat_resistance_3=1e+02 tpsMin=110 tpsMax=650 driveWheelRevPerKm=538 vssGearRatio=1117" },
    { 69, "vssToothCount=4 totalGearsCount=6 gearRatio.0=376 gearRatio.1=227 gearRatio.2=165" },
    { 69, "gearRatio.3=126 gearRatio.4=100 gearRatio.5=84 finalGearRatio=391 fuelReferencePressure=4e+02" },
    { 69, "injector_battLagCorrPressBins=3000,6000" },
    { 69, "injector_battLagCorrBattBins=600,800,1000,1100,1200,1300,1400,1500" },
    { 69, "injector_battLagCorrTable=400,300,200,170,150,135,125,120,400,300,200,170,150,135,125,120" },
    { 69, "injectorCompensationMode=1 auxPid1_pFactor=2 auxPid1_iFactor=0.005 auxPid1_dFactor=0.002" },
    { 69, "auxPid1_offset=33 auxPid1_minValue=20 auxPid1_maxValue=90" },
    { 69, "vvtTable1LoadBins=30,40,50,60,70,75,82,85" },
    { 69, "vvtTable1RpmBins=700,1000,2000,3000,3500,4500,5500,6500" },
    { 69, "vvtTable1=1,3,10,20,27,28,11,5,3,10,19,26,30,28,11,5,7,16,24,28,30,28,11,5,11,20,27,28,30,28," },
    { 69, "11,5,13,24,31,28,30,28,11,5,15,27,33,28,30,28,11,5,17,28,33,28,30,28,11,5,17,28,33,28,30,28,11," },
    { 69, "5" },
    { 69, "crankingCycleBaseFuel=27.5*32 fan1AcMode=1 alternatorControl_pFactor=16" },
    { 69, "alternatorControl_iFactor=8 alternatorControl_dFactor=0.1 alternatorControl_offset=20" },
    { 69, "alternatorControl_periodMs=10 alternatorVoltageTargetTable=140*16 tachPulsePerRev=2000" },
    { 69, "isAlternatorControlEnabled=1" },
    /* setSubaruEG33Defaults */
    { 70, "cltIdleCorrTable=3e+01*16 rpmHardLimit=6500 useLinearCltSensor=1 tpsMin=180 tpsMax=939" },
    { 70, "tpsErrorDetectionTooLow=-10 tpsErrorDetectionTooHigh=110 mapMinBufferLength=4" },
    { 70, "cylinderBankSelect1=0 cylinderBankSelect2=1 cylinderBankSelect3=0 cylinderBankSelect4=1" },
    { 70, "cylinderBankSelect5=0 cylinderBankSelect6=1 canWriteEnabled=0 crankingCycleBaseFuel=5*32" },
    { 70, "maxAcRpm=60 tachPulsePerRev=2000" },
    /* setHellen121nissanVQ */
    { 72, "auxPid1_pFactor=2 auxPid1_iFactor=0.5 auxPid1_dFactor=0.05 auxPid1_offset=50" },
    { 72, "crankingCycleBaseFuel=35*32" },
    /* setMazdaMiataNA94 */
    { 80, "cylinderBore=78 idleMode=0 idleRpmPid_pFactor=0.01 idleRpmPid_iFactor=1e-05" },
    { 80, "idleRpmPid_dFactor=0.0001 cltIdleRpmBins=-40,-30,-20,0,10,20,30,40,60,70,80,90,100,120,130,140" },
    { 80, "idleRpmPid_periodMs=100 idleRpmPid_minValue=20" },
    { 80, "cltIdleRpm=59,58,57,56,55,54,53,51,50,49,48,48,48,48,48,48" },
    { 80, "iacCoastingRpmBins=10,15,20,25,30,35,40,45,50,55,60,65,70,75,80,85 iacCoasting=80*16" },
    { 80, "rpmHardLimit=7200 map_sensor_type=2 clt_tempC_1=-2e+01 clt_tempC_2=4e+01 clt_tempC_3=8e+01" },
    { 80, "clt_resistance_1=1.615e+04 clt_resistance_2=1.15e+03 clt_resistance_3=3.3e+02" },
    { 80, "iat_tempC_1=-2e+01 iat_tempC_2=4e+01 iat_tempC_3=8e+01 iat_resistance_1=1.615e+04" },
    { 80, "iat_resistance_2=1.15e+03 iat_resistance_3=3.3e+02 tpsMin=100 tpsMax=650 driveWheelRevPerKm=551" },
    { 80, "vssGearRatio=1122 vssToothCount=4 totalGearsCount=5 gearRatio.0=314 gearRatio.1=189" },
    { 80, "gearRatio.2=133 gearRatio.3=100 gearRatio.4=81 finalGearRatio=430 engineChartSize=200" },
    { 80, "crankingCycleBaseFuel=27.5*32 fanOnTemperature=100 fanOffTemperature=96 fan2OnTemperature=95" },
    { 80, "fan2OffTemperature=91 fan1AcMode=1 fan2AcMode=1 tachPulsePerRev=2000" },
    /* setGenesisCoupeBK1 */
    { 82, "enableSoftwareKnock=1 useSeparateAdvanceForIdle=1 useIdleTimingPidControl=1" },
    { 82, "cltCrankingCorr=7e+01*8 afterCrankingIACtaperDuration=100*6 iacByTpsHoldTime=20" },
    { 82, "iacByTpsDecayTime=30 tpsMin=98 tpsMax=926 tps1SecondaryMin=891 tps1SecondaryMax=69" },
    { 82, "throttlePedalUpVoltage=0.73 throttlePedalWOTVoltage=4 throttlePedalSecondaryUpVoltage=0.34" },
    { 82, "throttlePedalSecondaryWOTVoltage=1.86 fuelReferencePressure=379.21164" },
    { 82, "injectorCompensationMode=1 etb_pFactor=8.8944 etb_iFactor=70.2307 etb_dFactor=0.1855" },
    { 82, "invertVvtControlExhaust=1 auxPid1_iFactor=25.4 auxPid1_dFactor=0.1 auxPid2_pFactor=2" },
    { 82, "auxPid2_iFactor=25.4 auxPid2_dFactor=0.2 vvtControlMinRpm=1500 auxPid1_offset=38" },
    { 82, "auxPid2_offset=38 tpsAccelLookback=6 tpsAccelEnrichmentThreshold=12" },
    { 82, "tpsDecelEnleanmentThreshold=7 tpsAccelFractionPeriod=3 tpsAccelFractionDivisor=3" },
    { 82, "fanOnTemperature=80 fanOffTemperature=75 fan2OnTemperature=87 fan2OffTemperature=82" },
    { 82, "disableFan1WhenStopped=1 disableFan2WhenStopped=1" },
    /* setMazdaMiataNB1 */
    { 83, "cylinderBore=83 useIdleTimingPidControl=1 idleMode=0 cltCrankingCorr=6e+01*8" },
    { 83, "idleRpmPid_pFactor=0.0065 idleRpmPid_iFactor=0.3 idleRpmPid_dFactor=0.002" },
    { 83, "cltIdleRpmBins=-40,-30,-20,0,10,20,30,40,60,70,80,90,100,120,130,140 idlePidRpmUpperLimit=350" },
    { 83, "afterCrankingIACtaperDuration=250*6 iacByTpsTaper=6 idlePidRpmDeadZone=100" },
    { 83, "idleRpmPid_minValue=-8 idleRpmPid_maxValue=10 idlerpmpid_iTermMin=-15 idlerpmpid_iTermMax=30" },
    { 83, "cltIdleRpm=59,58,57,56,55,54,53,51,50,49,48,48,48,48,48,48 acIdleExtraOffset=15" },
    { 83, "iacCoastingRpmBins=10,15,20,25,30,35,40,45,50,55,60,65,70,75,80,85 iacCoasting=80*16" },
    { 83, "rpmHardLimit=7200 clt_tempC_1=-2e+01 clt_tempC_2=23.8889 clt_tempC_3=1.2e+02" },
    { 83, "clt_resistance_1=1.8e+04 clt_resistance_2=2.1e+03 clt_resistance_3=1e+02 iat_tempC_1=-2e+01" },
    { 83, "iat_tempC_2=23.8889 iat_tempC_3=1.2e+02 iat_resistance_1=1.8e+04 iat_resistance_2=2.1e+03" },
    { 83, "iat_resistance_3=1e+02 tpsMin=100 tpsMax=650 driveWheelRevPerKm=551 vssGearRatio=1117" },
    { 83, "vssToothCount=4 totalGearsCount=5 gearRatio.0=314 gearRatio.1=189 gearRatio.2=133" },
    { 83, "gearRatio.3=100 gearRatio.4=81 finalGearRatio=430 injector_battLagCorrPressBins=3000,6000" },
    { 83, "injector_battLagCorrBattBins=600,800,1000,1100,1200,1300,1400,1500" },
    { 83, "injector_battLagCorrTable=400,300,200,170,150,135,125,120,400,300,200,170,150,135,125,120" },
    { 83, "crankingCycleBaseFuel=27.5*32 fan1AcMode=1 alternatorControl_pFactor=16" },
    { 83, "alternatorControl_iFactor=8 alternatorControl_dFactor=0.1 alternatorControl_offset=20" },
    { 83, "alternatorControl_periodMs=10 alternatorVoltageTargetTable=140*16 tachPulsePerRev=2000" },
    { 83, "isAlternatorControlEnabled=1" },
    /* setMazdaMiataNB2_36 */
    { 86, "cylinderBore=83 useIdleTimingPidControl=1 idleMode=0 cltCrankingCorr=6e+01*8" },
    { 86, "idleRpmPid_pFactor=0.0065 idleRpmPid_iFactor=0.3 idleRpmPid_dFactor=0.002" },
    { 86, "cltIdleRpmBins=-40,-30,-20,0,10,20,30,40,60,70,80,90,100,120,130,140 idlePidRpmUpperLimit=350" },
    { 86, "afterCrankingIACtaperDuration=250*6 iacByTpsTaper=6 idlePidRpmDeadZone=100" },
    { 86, "idleRpmPid_minValue=-8 idleRpmPid_maxValue=10 idlerpmpid_iTermMin=-15 idlerpmpid_iTermMax=30" },
    { 86, "cltIdleRpm=59,58,57,56,55,54,53,51,50,49,48,48,48,48,48,48 acIdleExtraOffset=15" },
    { 86, "iacCoastingRpmBins=10,15,20,25,30,35,40,45,50,55,60,65,70,75,80,85 iacCoasting=80*16" },
    { 86, "rpmHardLimit=7200 clt_tempC_1=-2e+01 clt_tempC_2=23.8889 clt_tempC_3=1.2e+02" },
    { 86, "clt_resistance_1=1.8e+04 clt_resistance_2=2.1e+03 clt_resistance_3=1e+02 iat_tempC_1=-2e+01" },
    { 86, "iat_tempC_2=23.8889 iat_tempC_3=1.2e+02 iat_resistance_1=1.8e+04 iat_resistance_2=2.1e+03" },
    { 86, "iat_resistance_3=1e+02 tpsMin=110 tpsMax=650 driveWheelRevPerKm=538 vssGearRatio=1117" },
    { 86, "vssToothCount=4 totalGearsCount=6 gearRatio.0=376 gearRatio.1=227 gearRatio.2=165" },
    { 86, "gearRatio.3=126 gearRatio.4=100 gearRatio.5=84 finalGearRatio=391 fuelReferencePressure=4e+02" },
    { 86, "injector_battLagCorrPressBins=3000,6000" },
    { 86, "injector_battLagCorrBattBins=600,800,1000,1100,1200,1300,1400,1500" },
    { 86, "injector_battLagCorrTable=400,300,200,170,150,135,125,120,400,300,200,170,150,135,125,120" },
    { 86, "injectorCompensationMode=1 auxPid1_pFactor=2 auxPid1_iFactor=0.005 auxPid1_dFactor=0.002" },
    { 86, "auxPid1_offset=33 auxPid1_minValue=20 auxPid1_maxValue=90" },
    { 86, "vvtTable1LoadBins=30,40,50,60,70,75,82,85" },
    { 86, "vvtTable1RpmBins=700,1000,2000,3000,3500,4500,5500,6500" },
    { 86, "vvtTable1=1,3,10,20,27,28,11,5,3,10,19,26,30,28,11,5,7,16,24,28,30,28,11,5,11,20,27,28,30,28," },
    { 86, "11,5,13,24,31,28,30,28,11,5,15,27,33,28,30,28,11,5,17,28,33,28,30,28,11,5,17,28,33,28,30,28,11," },
    { 86, "5" },
    { 86, "crankingCycleBaseFuel=27.5*32 fan1AcMode=1 alternatorControl_pFactor=16" },
    { 86, "alternatorControl_iFactor=8 alternatorControl_dFactor=0.1 alternatorControl_offset=20" },
    { 86, "alternatorControl_periodMs=10 alternatorVoltageTargetTable=140*16 tachPulsePerRev=2000" },
    { 86, "isAlternatorControlEnabled=1" },
    /* setHondaK */
    { 90, "cltCrankingCorr=7e+01*8 map_sensor_type=1 tpsMin=100 tpsMax=830 fuelReferencePressure=3.5e+02" },
    { 90, "injectorCompensationMode=1 useRunningMathForCranking=1 crankingCycleBaseFuel=75*32" },
    { 90, "gppwm1_pwmFrequency=0" },
    /* setGenesisCoupeBK2 */
    { 95, "enableSoftwareKnock=1 useSeparateAdvanceForIdle=1 useIdleTimingPidControl=1" },
    { 95, "cltCrankingCorr=7e+01*8 afterCrankingIACtaperDuration=100*6 iacByTpsHoldTime=20" },
    { 95, "iacByTpsDecayTime=30 tpsMin=98 tpsMax=926 tps1SecondaryMin=891 tps1SecondaryMax=69" },
    { 95, "throttlePedalUpVoltage=0.73 throttlePedalWOTVoltage=4 throttlePedalSecondaryUpVoltage=0.34" },
    { 95, "throttlePedalSecondaryWOTVoltage=1.86 fuelReferencePressure=586.0544 injectorCompensationMode=1" },
    { 95, "etb_pFactor=8.8944 etb_iFactor=70.2307 etb_dFactor=0.1855 etbFunctions2=4" },
    { 95, "invertVvtControlExhaust=1 auxPid1_iFactor=25.4 auxPid1_dFactor=0.1 auxPid2_pFactor=2" },
    { 95, "auxPid2_iFactor=25.4 auxPid2_dFactor=0.2 vvtControlMinRpm=1500 auxPid1_offset=38" },
    { 95, "auxPid2_offset=38 tpsAccelLookback=6 tpsAccelEnrichmentThreshold=12" },
    { 95, "tpsDecelEnleanmentThreshold=7 tpsAccelFractionPeriod=3 tpsAccelFractionDivisor=3" },
    { 95, "fanOnTemperature=80 fanOffTemperature=75 fan2OnTemperature=87 fan2OffTemperature=82" },
    { 95, "disableFan1WhenStopped=1 disableFan2WhenStopped=1" },
    /* setGmSbc */
    { 98, "map_sensor_type=13 clt_tempC_1=-4e+01 clt_tempC_2=4e+01 clt_tempC_3=1.3e+02" },
    { 98, "clt_resistance_1=1e+05 clt_resistance_2=1459 clt_resistance_3=7e+01 etbFunctions1=0" },
    { 98, "etbFunctions2=0 stepperDcInvertedPins=0 useHbridgesToDriveIdleStepper=1 gppwm1_pwmFrequency=0" },
    { 98, "gppwm1_table=200*64" },
    /* setProteusNissanVQ */
    { 103, "auxPid1_pFactor=2 auxPid1_iFactor=0.5 auxPid1_dFactor=0.05 auxPid1_offset=50" },
    { 103, "crankingCycleBaseFuel=35*32" },
    /* setHyundaiPb */
    { 104, "enableSoftwareKnock=1 map_sensor_type=0 map_sensor_lowValue=2e+01 map_sensor_highValue=101.3" },
    { 104, "mapLowValueVoltage=0.79 mapHighValueVoltage=4 highPressureFuel_v1=0.5 highPressureFuel_value1=0" },
    { 104, "highPressureFuel_v2=4.5 highPressureFuel_value2=2e+04 injectorPressureType=1 enableAemXSeries=1" },
    { 104, "tpsMin=98 tpsMax=926 tps1SecondaryMin=891 tps1SecondaryMax=69 throttlePedalUpVoltage=0.73" },
    { 104, "throttlePedalWOTVoltage=4 throttlePedalSecondaryUpVoltage=0.34" },
    { 104, "throttlePedalSecondaryWOTVoltage=1.86 totalGearsCount=5 gearRatio.0=1200 gearRatio.1=600" },
    { 104, "gearRatio.2=440 gearRatio.3=240 gearRatio.4=100 injectionTimingMode=2" },
    { 104, "injectionPhase=-220,-220,-220,-220,-220,-220,-220,-220,-250,-250,-250,-240,-240,-240,-240,-240," },
    { 104, "-220,-220,-220,-220,-220,-220,-220,-220,-250,-250,-250,-240,-240,-240,-240,-240,-220,-220,-220," },
    { 104, "-220,-220,-220,-220,-220,-250,-250,-250,-240,-240,-240,-240,-240,-220,-220,-220,-220,-220,-220," },
    { 104, "-220,-220,-250,-250,-250,-240,-240,-240,-240,-240,-220,-220,-220,-220,-220,-220,-220,-220,-250," },
    { 104, "-250,-250,-240,-240,-240,-240,-240,-220,-220,-220,-220,-220,-220,-220,-220,-250,-250,-230,-200," },
    { 104, "-200,-200,-200,-200,-220,-220,-220,-220,-220,-220,-220,-220,-250,-250,-230,-200,-200,-200,-200," },
    { 104, "-200,-220,-220,-220,-220,-220,-220,-220,-220,-250,-250,-230,-200,-200,-200,-200,-200,-220,-220," },
    { 104, "-220,-220,-220,-220,-220,-220,-250,-250,-230,-200,-200,-200,-200,-200,-220,-220,-220,-220,-220," },
    { 104, "-220,-220,-220,-250,-250,-230,-200,-200,-200,-200,-200,-220,-220,-220,-220,-220,-220,-220,-220," },
    { 104, "-250,-250,-230,-200,-200,-200,-200,-200,-220,-220,-220,-220,-220,-220,-220,-220,-250,-250,-230," },
    { 104, "-200,-200,-200,-200,-200,-220,-220,-220,-220,-220,-220,-220,-220,-250,-250,-230,-200,-200,-200," },
    { 104, "-200,-200,-220,-220,-220,-220,-220,-220,-220,-220,-250,-250,-230,-180,-180,-180,-180,-180,-220," },
    { 104, "-220,-220,-220,-220,-220,-220,-220,-250,-250,-230,-180,-180,-180,-180,-180,-220,-220,-220,-220," },
    { 104, "-220,-220,-220,-220,-250,-250,-230,-180,-180,-180,-180,-180" },
    { 104, "fuelReferencePressure=1e+04 injector_battLagCorrTable=20*16 injectorCompensationMode=2" },
    { 104, "etb_pFactor=8.8944 etb_iFactor=70.2307 etb_dFactor=0.1855 etbIdleThrottleRange=6" },
    { 104, "disableEtbWhenEngineStopped=1 hpfpCamLobes=4 mc33_hpfp_i_peak=100 mc33_hpfp_i_hold=40" },
    { 104, "hpfpLobeProfileAngle=0,11,25,36,48,60,72,84,96,108,120,132,144,155,169,180" },
    { 104, "vvtControlMinRpm=1500" },
    { 104, "vvtTable1=0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,30,35,35,35,30,20," },
    { 104, "10,0,30,35,35,35,30,20,10,0,30,35,35,35,30,20,10,0,30,35,35,35,30,20,10" },
    { 104, "vvtTable2=50,50,50,50,50,40,40,40,50,50,50,50,50,40,40,40,50,50,50,50,50,40,40,40,50,50,50,50," },
    { 104, "40,40,40,40,50,50,50,50,40,40,40,40,50,50,50,50,40,40,40,40,50,50,50,50,40,40,40,40,50,50,50," },
    { 104, "50,40,40,40,40" },
    /* the fields of steps 10a (drivers), 10b (console) and 10c (connectivity), which were not on the tune of the run
       above: read from the preset functions of rusEFI 4185dc5 (pins and pin modes stay the board's, as above) */
    { 10, "dynoCarCarMassKg=950" },              /* miataNAcommonEngineSettings() */
    { 34, "dynoCarCarMassKg=950" },
    { 41, "dynoCarCarMassKg=950" },
    { 80, "dynoCarCarMassKg=950" },
    { 69, "dynoCarCarMassKg=1070" },             /* setCommonMazdaNB() */
    { 83, "dynoCarCarMassKg=1070" },
    { 86, "dynoCarCarMassKg=1070" },
    { 36, "dynoCarCarMassKg=1250" },             /* setMercedesM111EngineConfiguration() */
    { 68, "dynoCarCarMassKg=1250" },
    { 47, "sentEtbType=1 EtbSentInput=1" },      /* setGmEcotec3(): GM_TYPE_1 on SENT input 1 */
    { 49, "sentEtbType=1 EtbSentInput=1" },
    { 55, "sentEtbType=1 EtbSentInput=1" },
    { 64, "useStepperIdle=1" },                  /* setDodgeRam1996() */
    { 70, "idleStepperReactionTime=1e+01" },     /* setSubaruEG33Defaults() */
    { 98, "useStepperIdle=1 stepper_dc_use_two_wires=0" },   /* setStepperHw() */
    { 104, "rethrowHardFault=1" }                /* setHyundaiPb() */
};

#define NWANT ((int)(sizeof(want) / sizeof(want[0])))
#define NSEEN 4096

static ce_cfg ta, tb;
static unsigned char fill[CE_PAGE2_SIZE];
static unsigned char seen[NSEEN];        /* by the index of a field in ce_cfg_fields: an element of it is in the row */

/* engine types that share one rusEFI function: the first one has the rows */
static int row_id(int id)
{
    switch (id) {
    case 27: return 5;
    case 54: return 9;
    case 35: return 33;
    case 50:
    case 51: return 31;
    default: return id;
    }
}

static void poison(ce_cfg *c, int v)
{
    ce_cfg_defaults(c);
    memset(fill, v, sizeof(fill));
    ce_cfg2_decode(c, fill);
    ce_cfg4_decode(c, fill);
}

static int find_field(const char *name, size_t n)
{
    int i;

    for (i = ce_cfg_nfields1; i < ce_cfg_nfields; i++)
        if (strlen(ce_cfg_fields[i].name) == n && memcmp(ce_cfg_fields[i].name, name, n) == 0)
            return i;
    return -1;
}

static void same(const ce_field *f, int k, double v)
{
    int ok;

    if (f->ty == CE_T_F32)
        ok = ce_f32_to_bits(ce_field_getf(&ta, f, k)) == ce_f32_to_bits((float)v) &&
             ce_f32_to_bits(ce_field_getf(&tb, f, k)) == ce_f32_to_bits((float)v);
    else
        ok = ce_field_get(&ta, f, k) == (p_s32)v && ce_field_get(&tb, f, k) == (p_s32)v;
    if (!ok)
        printf("  %s[%d] is not %.9g\n", f->name, k, v);
    CHECK(ok);
}

/* element k of f has the same stored bytes in both tunes */
static int assigned(const ce_field *f, int k)
{
    unsigned char a[4], b[4];

    if (f->ty == CE_T_BIT)
        return ce_field_get(&ta, f, 0) == ce_field_get(&tb, f, 0);
    ce_field_enc(&ta, f, k, a);
    ce_field_enc(&tb, f, k, b);
    return memcmp(a, b, (size_t)ce_ty_size(f->ty)) == 0;
}

/* check the rows of an engine type; the number of elements they name */
static int check_rows(int id)
{
    const ce_field *f = 0;
    int r, i, k = 0, n = 0, count = 0, more = 0;

    for (r = 0; r < NWANT; r++) {
        const char *p = want[r].set;

        if (want[r].id != id)
            continue;
        while (*p) {
            char *e;
            double v;

            if (!more) {
                size_t l = strcspn(p, "=.");

                i = find_field(p, l);
                CHECK(i >= 0 && i < NSEEN);
                if (i < 0 || i >= NSEEN)
                    return count;
                f = &ce_cfg_fields[i];
                seen[i] = 1;
                k = 0;
                p += l;
                n = ce_field_count(f);
                if (*p == '.') {
                    k = (int)strtol(p + 1, &e, 10);
                    p = e;
                    n = k + 1;
                }
                p++;
            }
            v = strtod(p, &e);
            p = e;
            if (*p == '*') {
                int m = (int)strtol(p + 1, &e, 10);

                p = e;
                CHECK(m == n);
                for (; k < n; k++, count++)
                    same(f, k, v);
            } else {
                CHECK(k < n);
                if (k < n)
                    same(f, k, v);
                k++;
                count++;
            }
            more = *p == ',';
            if (more)
                p++;
            else
                CHECK(k == n);
            while (*p == ' ')
                p++;
        }
    }
    return count;
}

void test_etype_p2(void)
{
    int t, i, k, n, got;

    for (t = 0; t < ce_etype_count(); t++) {
        int id = ce_etype_id(t);

        poison(&ta, 0x5A);
        poison(&tb, 0xA5);
        i = ce_etype_page2(&ta, id);
        CHECK(ce_etype_page2(&tb, id) == i);
        memset(seen, 0, sizeof(seen));
        n = check_rows(row_id(id));
        EQ(i, n != 0);
        /* nothing else changed */
        got = 0;
        for (i = ce_cfg_nfields1; i < ce_cfg_nfields; i++)
            for (k = 0; k < ce_field_count(&ce_cfg_fields[i]); k++)
                if (assigned(&ce_cfg_fields[i], k)) {
                    if (!seen[i])
                        printf("  engine type %d sets %s\n", id, ce_cfg_fields[i].name);
                    CHECK(seen[i]);
                    got++;
                }
        EQ(got, n);
    }

    /* the sensor layer's pull-ups: the board's where it has one, else the preset's where its function sets one */
    CHECK(ce_etype_apply(&ta, 34, 0, 4700, 0));          /* MAZDA_MIATA_NA6 sets 2700 */
    EQ(ta.clt_bias_resistor, 4700);
    EQ(ta.iat_bias_resistor, 4700);
    CHECK(ce_etype_apply(&ta, 34, 0, 0, 0));
    EQ(ta.clt_bias_resistor, 2700);
    EQ(ta.iat_bias_resistor, 2700);
    CHECK(ce_etype_apply(&ta, 46, 0, 0, 0));             /* setDodgeSensor(.., 10000) */
    EQ(ta.clt_bias_resistor, 10000);
    /* a preset runs on rusEFI's base, not on cefi's factory tune where the two differ */
    CHECK(ce_etype_apply(&ta, 13, 0, 0, 0));
    EQ(ta.fan1AcMode, 0);
    EQ(ta.fan2AcMode, 0);
    EQ(ta.fanOnTemperature, 92);
    EQ(ta.fanOffTemperature, 88);
    /* the fans run by the page-2 thresholds */
    CHECK(ce_etype_apply(&ta, 80, 0, 0, 0));             /* MAZDA_MIATA_NA94: 100 / 96 C */
    EQ(ta.fanOnTemperature, 100);
    EQ(ta.fanOffTemperature, 96);
    CHECK(ce_etype_page2(&ta, 71) == 0);
    CHECK(ce_etype_apply(&ta, 69, 0, 0, 0));             /* setCommonMazdaNB(): wwaeTau 0.1 s (page 1) */
    EQ(ta.ww_tau, 10);
}
