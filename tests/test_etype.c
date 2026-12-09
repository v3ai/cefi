/* test_etype.c - rusEFI engine presets by engine_type number (ce_etype.c).
 *
 * Where the expected numbers come from: a scratch gtest, linked against rusEFI's own
 * unit-test objects (commit 4185dc5, unit_tests/build, the build rusEFI's tests run), built
 * an EngineTestHelper(TEST_ENGINE), called resetConfigurationExt(engine_type) directly (no
 * validateConfigOnStartUpOrBurn, none of EngineTestHelper's overrides of the result) and
 * printed the fields below for the 54 engine types that build resolves; rx[] is that
 * output, copied. rx2[] holds the 11 types that build cannot give ("Unexpected engine
 * type": 36, 70, 77-79, 81, 82, 88, 89, 95) or whose function only runs on the board
 * (71, set by hellen121vag's setBoardDefaultConfiguration): their values are read from the
 * preset function, the source line is cited. rusEFI's own tests
 * (unit_tests/tests/test_change_engine_type.cpp MiataNcPreset, EngineType.*) were run too;
 * they only exercise the NC. Each row also checks what cefi cannot hold (see ce_etype.c).
 *
 * Columns: id, cylinders, displacement (cc), trigger type, skippedWheelOnCam, tooth count,
 * skipped teeth, globalTriggerAngleOffset (deg), ignition mode (rusEFI enum), injection mode
 * (rusEFI enum), injector flow (cc/min), rpmHardLimit, cranking rpm, vvtMode[0], vvtOffsets[0],
 * invertPrimaryTriggerSignal, invertCamVVTSignal, MAP type (rusEFI enum; 0 = custom with the
 * points in the next column: mV, 0.1 kPa, mV, 0.1 kPa), crankingTimingAngle (deg),
 * ignitionDwellForCrankingMs, fanOn/Off (deg C), injectorCompensationMode (2 = GDI, not
 * mapped), fuelReferencePressure (kPa), tpsMin, tpsMax (rusEFI counts, 5 mV each),
 * firingOrder (rusEFI firing_order_e), fuelAlgorithm (rusEFI engine_load_mode_e: 0 speed
 * density, 1 MAF, 2 alpha-N), enableSoftwareKnock. Every column is asserted for every row. */
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_etype.h"
#include "ce_tt.h"

typedef struct {
    int id, cyl, cc, trig, cam, teeth, skip, off, ign, inj, flow, rev, crank, v0, vo0, invp, invc, map;
    int cm[4];
    int cadv, dwell, fanon, fanoff, fpm, fref, tmin, tmax, fo, load, knock;
} xr;

/* rusEFI's resetConfigurationExt() output */
static const xr rx[] = {
    { 0, 4, 2000, 16, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 1, 0, 0 },
    { 2, 4, 2000, 2, 0, 0, 0, 137, 2, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 0, 6, 92, 88, 0, 300, 0, 1000, 1, 2, 0 },
    { 3, 4, 2000, 1, 0, 0, 0, 175, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, -37, 6, 92, 88, 0, 300, 0, 1000, 1, 0, 0 },
    { 5, 8, 6200, 8, 0, 0, 0, 86, 0, 2, 400, 6000, 400, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 400, 880, 129, 11, 0, 0 },
    { 6, 2, 1900, 69, 0, 0, 0, 0, 1, 1, 200, 7000, 550, 13, 0, 0, 0, 0, { 790, 200, 4000, 1013 }, 6, 6, 92, 88, 0, 300, 0, 1000, 8, 0, 0 },
    { 7, 6, 2000, 0, 1, 6, 0, 0, 0, 2, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 4, 0, 0 },
    { 8, 1, 72, 0, 0, 8, 1, 45, 0, 1, 200, 9000, 1100, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 0, 0, 0 },
    { 9, 3, 900, 48, 0, 0, 0, 0, 1, 1, 320, 7000, 550, 1, 116, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 87, 82, 0, 300, 98, 926, 10, 0, 0 },
    { 10, 4, 1839, 3, 0, 0, 0, 0, 2, 1, 265, 7200, 400, 0, 0, 0, 0, 14, { 0, 0, 0, 0 }, 6, 4, 92, 88, 0, 300, 100, 650, 1, 0, 0 },
    { 12, 3, 1200, 71, 0, 0, 0, -360, 1, 1, 200, 7000, 550, 12, 316, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 10, 0, 0 },
    { 13, 4, 1500, 8, 0, 0, 0, 230, 1, 1, 200, 7000, 550, 6, 316, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 1, 0, 0 },
    { 14, 4, 1839, 15, 0, 0, 0, -37, 1, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 3, 6, 92, 88, 0, 300, 0, 1000, 1, 0, 0 },
    { 16, 6, 3000, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 17, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 909, 116, 4, 0, 0 },
    { 20, 4, 2000, 23, 0, 0, 0, 0, 1, 1, 210, 7000, 550, 22, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 1, 380, 0, 1000, 1, 0, 0 },
    { 22, 6, 3000, 8, 0, 0, 0, 0, 2, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 4, 0, 0 },
    { 27, 8, 6200, 8, 0, 0, 0, 86, 0, 2, 400, 6000, 400, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 400, 880, 129, 11, 0, 0 },
    { 29, 1, 100, 0, 0, 50, 2, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 0, 0, 0 },
    { 32, 4, 2000, 8, 0, 0, 0, 93, 0, 1, 320, 7000, 550, 0, 0, 0, 0, 6, { 0, 0, 0, 0 }, 10, 6, 92, 88, 0, 300, 740, 135, 1, 0, 0 },
    { 33, 4, 2000, 9, 0, 0, 0, 110, 2, 1, 200, 7000, 550, 5, 0, 0, 1, 0, { 300, 200, 4650, 2500 }, 6, 6, 92, 88, 0, 300, 0, 1000, 17, 0, 0 },
    { 34, 4, 1600, 3, 0, 0, 0, 0, 2, 2, 212, 7200, 400, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 10, 6, 92, 88, 0, 300, 100, 650, 1, 0, 0 },
    { 35, 4, 2000, 9, 0, 0, 0, 110, 2, 1, 200, 7000, 550, 5, 0, 0, 1, 0, { 300, 200, 4650, 2500 }, 6, 6, 92, 88, 0, 300, 0, 1000, 17, 0, 0 },
    { 37, 4, 1800, 51, 0, 0, 0, 0, 2, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 3, 0, 0 },
    { 39, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 1200, 7000, 550, 5, 180, 0, 1, 10, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 890, 70, 1, 0, 0 },
    { 40, 12, 5400, 8, 0, 0, 0, 90, 3, 1, 180, 7000, 350, 1, 0, 0, 0, 2, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 300, 0, 1000, 15, 2, 0 },
    { 41, 4, 1600, 3, 0, 0, 0, 0, 2, 2, 212, 7200, 400, 0, 0, 0, 0, 6, { 0, 0, 0, 0 }, 10, 6, 92, 88, 0, 300, 100, 650, 1, 0, 0 },
    { 43, 4, 2000, 28, 0, 0, 0, 70, 1, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 1, 0, 0 },
    { 44, 6, 3000, 48, 0, 0, 0, 155, 2, 1, 430, 7000, 550, 2, 0, 0, 0, 0, { 0, 0, 5000, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 4, 0, 0 },
    { 46, 4, 1996, 14, 0, 0, 0, 38, 2, 1, 199, 7000, 550, 0, 0, 0, 0, 4, { 0, 0, 0, 0 }, -710, 6, 92, 89, 0, 300, 125, 625, 1, 0, 0 },
    { 47, 4, 2500, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 0, 1000, 1, 0, 0 },
    { 49, 8, 5300, 8, 0, 0, 0, 90, 1, 1, 990, 7000, 550, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 0, 1000, 11, 0, 0 },
    { 50, 6, 2700, 8, 0, 0, 0, 90, 0, 2, 180, 7000, 350, 1, 0, 0, 0, 2, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 300, 891, 177, 4, 2, 0 },
    { 51, 6, 2700, 8, 0, 0, 0, 90, 0, 2, 180, 7000, 350, 1, 0, 0, 0, 2, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 300, 891, 177, 4, 2, 0 },
    { 54, 3, 900, 48, 0, 0, 0, 0, 1, 1, 320, 7000, 550, 1, 116, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 87, 82, 0, 300, 98, 926, 10, 0, 0 },
    { 55, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 0, 1000, 1, 0, 0 },
    { 56, 4, 2500, 23, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 5, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 136, 792, 3, 0, 0 },
    { 62, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 1200, 7000, 550, 5, 180, 0, 1, 10, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 890, 70, 1, 0, 0 },
    { 63, 12, 5400, 8, 0, 0, 0, 90, 3, 1, 180, 7000, 350, 1, 0, 0, 0, 9, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 300, 113, 846, 15, 2, 0 },
    { 64, 8, 5200, 19, 0, 0, 0, -50, 0, 1, 244, 7000, 550, 0, 0, 0, 0, 4, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 5, 0, 0 },
    { 65, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 880, 129, 1, 0, 0 },
    { 66, 4, 1645, 38, 0, 0, 0, 80, 0, 1, 248, 7000, 550, 1, 0, 0, 0, 1, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 294, 124, 919, 1, 0, 0 },
    { 67, 4, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 1, 0, 0 },
    { 68, 4, 2295, 8, 0, 0, 0, 109, 1, 1, 196, 7000, 550, 1, 0, 0, 0, 0, { 300, 200, 4650, 2500 }, 6, 6, 92, 88, 0, 300, 891, 69, 1, 0, 1 },
    { 69, 4, 1839, 33, 0, 0, 0, 0, 2, 1, 265, 7200, 400, 3, 98, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 1, 400, 110, 650, 1, 0, 0 },
    { 72, 6, 4000, 58, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 9, 157, 0, 1, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 9, 0, 0 },
    { 80, 4, 1800, 3, 0, 0, 0, 0, 2, 1, 254, 7200, 400, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 10, 6, 100, 96, 0, 300, 100, 650, 1, 0, 0 },
    { 83, 4, 1839, 33, 0, 0, 0, 0, 2, 1, 256, 7200, 400, 3, 98, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 0, 300, 100, 650, 1, 0, 0 },
    { 84, 4, 2000, 61, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 9, 157, 0, 1, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 1, 0, 0 },
    { 86, 4, 1839, 9, 0, 0, 0, 76, 2, 1, 265, 7200, 400, 3, 98, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 1, 400, 110, 650, 1, 0, 0 },
    { 90, 4, 2400, 46, 0, 0, 0, 303, 1, 1, 310, 7000, 550, 10, -21, 0, 0, 1, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 350, 100, 830, 1, 0, 0 },
    { 91, 4, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 1, 0, 0 },
    { 98, 8, 5200, 0, 1, 8, 0, 24, 0, 2, 483, 7000, 550, 0, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 5, 0, 0 },
    { 103, 6, 4000, 58, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 9, 157, 0, 1, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000, 9, 0, 0 },
    { 104, 4, 1600, 8, 0, 0, 0, 115, 1, 1, 1214, 7000, 550, 1, 227, 0, 0, 0, { 790, 200, 4000, 1013 }, 6, 6, 92, 88, 2, 10000, 98, 926, 1, 0, 1 }
};

/* from the source, 11 types (cited) */
static const xr rx2[] = {
    /* 36: mercedes.cpp setHellenMercedes128_4_cyl -> m111.cpp setMercedesM111EngineConfiguration:
       4 cyl, FO_1_3_4_2, 2.295 L, flow 196, IM_INDIVIDUAL_COILS, IM_SEQUENTIAL, VVT_SINGLE_TOOTH,
       offset 109, setCustomMap(20, 0.3, 250, 4.65), setTPS1Calibration(891, 69, ...), knock */
    { 36, 4, 2295, 8, 0, 0, 0, 109, 1, 1, 196, 7000, 550, 1, 0, 0, 0, 0, { 300, 200, 4650, 2500 },
      6, 6, 92, 88, 0, 300, 891, 69, 1, 0, 1 },
    /* 70: subaru.cpp setSubaruEG33Defaults: TT_SUBARU_SVX, 6 cyl, FO_1_6_3_2_5_4, IM_INDIVIDUAL_COILS,
       IM_SEQUENTIAL, offset 114, 3.3 L, flow 250, cranking 400, rpmHardLimit 6500, tps
       convertVoltageTo10bitADC(0.9) = 180 and (4.7) = 939, setCamOperationMode() (cam), LM_REAL_MAF */
    { 70, 6, 3300, CE_TT_SUBARU_SVX, 1, 0, 0, 114, 1, 1, 250, 6500, 400, 0, 0, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 180, 939, 13, 1, 0 },
    /* 71: rusEFI sets nothing in applyEngineType (setBoardDefaultConfiguration of hellen121vag does it,
       which the unit-test build does not run): offset 93, coils, Bosch quick start, MAP Bosch 2.5 bar */
    { 71, 4, 2000, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000, 1, 0, 1 },
    /* 77: vw.cpp setVag_5_cyl: 5 cyl, 2.5 L, FO_1_2_4_5_3; the rest is the hellen121vag board's
       setBoardDefaultConfiguration (offset 93, coils, Bosch quick start, MAP Bosch 2.5 bar) */
    { 77, 5, 2500, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000, 6, 0, 1 },
    /* 78: setHellen121Vag_v6_cyl: 6 cyl, 2.7 L, FO_1_4_3_6_2_5 */
    { 78, 6, 2700, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000, 27, 0, 1 },
    /* 79: setHellen121Vag_vr6_cyl: 6 cyl, FO_1_5_3_6_2_4, displacement stays 2.0 */
    { 79, 6, 2000, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000, 4, 0, 1 },
    /* 81: setHellen121Vag_8_cyl: 8 cyl, 4.2 L, FO_1_5_4_8_6_3_7_2 */
    { 81, 8, 4200, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000, 26, 0, 1 },
    /* 82: hyundai.cpp setGenesisCoupeBK1 -> commonGenesisCoupe: IM_INDIVIDUAL_COILS, 1.998 L,
       offset 360 + 115, vvtOffsets -154 / 335, ICM_FixedRailPressure, fan 80/75, knock; flow
       354.19, fuelReferencePressure PSI2KPA(55) = 379; set201xHyundai: setTPS1Calibration(98, 926) */
    { 82, 4, 1998, 8, 0, 0, 0, 475, 1, 1, 354, 7000, 550, 0, -154, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 80, 75, 1, 379, 98, 926, 1, 0, 1 },
    /* 88: mercedes.cpp setHellenMercedes128_6_cyl: 6 cyl, FO_1_4_3_6_2_5 only */
    { 88, 6, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000, 27, 0, 0 },
    /* 89: setHellenMercedes128_8_cyl: 8 cyl, FO_1_5_4_2_6_3_7_8 only */
    { 89, 8, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000, 12, 0, 0 },
    /* 95: setGenesisCoupeBK2: as 82, flow 629.03, PSI2KPA(85) = 586 */
    { 95, 4, 1998, 8, 0, 0, 0, 475, 1, 1, 629, 7000, 550, 0, -154, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 80, 75, 1, 586, 98, 926, 1, 0, 1 }
};

static ce_cfg c;
static unsigned char mixpage[CE_PAGE_SIZE];

static void board_none(ce_cfg *b)
{
    (void)b;
}

static int fresh(int id)
{
    ce_cfg_defaults(&c);
    return ce_etype_apply(&c, id, board_none);
}

/* rusEFI's MAP types as cefi's two-point line (mV, 0.1 kPa, mV, 0.1 kPa), from rusEFI's
   init/sensor/init_map.cpp. Returns 0 where the preset names none that cefi can hold: the
   board's line stays. Types 2 (MT_MPX4250, rusEFI's base) and 1 (Denso 183, negative
   pressure at 0 V) count as named only for the ids listed here. */
static int map_expect(const xr *x, int *out)
{
    static const int tab[16][4] = {
        { 0, 0, 0, 0 }, { 0, 0, 0, 0 }, { 204, 200, 4896, 2500 }, { 0, 0, 0, 0 },
        { 400, 153, 4500, 1000 }, { 0, 0, 0, 0 }, { 631, 400, 4914, 3040 }, { 0, 0, 0, 0 },
        { 0, 0, 0, 0 }, { 204, 200, 4896, 2500 }, { 400, 200, 4650, 2500 }, { 0, 0, 0, 0 },
        { 0, 0, 0, 0 }, { 0, 100, 5000, 1050 }, { 200, 200, 4800, 4000 }, { 0, 0, 0, 0 }
    };
    const int *t;

    if (x->map == 0) {
        if (x->cm[1] == 0)
            return 0;
        t = x->cm;
    } else if (x->map == 2) {
        if (x->id != 34 && x->id != 80)   /* mazda_miata_1_6.cpp names MT_MPX4250 */
            return 0;
        t = tab[2];
    } else if (x->map == 1 || x->map > 15) {
        return 0;
    } else {
        t = tab[x->map];
    }
    memcpy(out, t, 4 * sizeof(int));
    return 1;
}

/* rusEFI firing_order_e as cefi's firing order (the values the presets use) */
static int fo_expect(int e, int *out)
{
    static const int f0[] = { 1 }, f1[] = { 1, 3, 4, 2 }, f3[] = { 1, 3, 2, 4 },
                     f4[] = { 1, 5, 3, 6, 2, 4 }, f5[] = { 1, 8, 4, 3, 6, 5, 7, 2 },
                     f6[] = { 1, 2, 4, 5, 3 }, f8[] = { 1, 2 }, f9[] = { 1, 2, 3, 4, 5, 6 },
                     f10[] = { 1, 2, 3 }, f11[] = { 1, 8, 7, 2, 6, 5, 4, 3 },
                     f12[] = { 1, 5, 4, 2, 6, 3, 7, 8 }, f13[] = { 1, 6, 3, 2, 5, 4 },
                     f15[] = { 1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10 }, f17[] = { 1, 4, 3, 2 },
                     f26[] = { 1, 5, 4, 8, 6, 3, 7, 2 }, f27[] = { 1, 4, 3, 6, 2, 5 };
    const int *t;
    int n;

    switch (e) {
    case 0: t = f0; n = 1; break;
    case 1: t = f1; n = 4; break;
    case 3: t = f3; n = 4; break;
    case 4: t = f4; n = 6; break;
    case 5: t = f5; n = 8; break;
    case 6: t = f6; n = 5; break;
    case 8: t = f8; n = 2; break;
    case 9: t = f9; n = 6; break;
    case 10: t = f10; n = 3; break;
    case 11: t = f11; n = 8; break;
    case 12: t = f12; n = 8; break;
    case 13: t = f13; n = 6; break;
    case 15: t = f15; n = 12; break;
    case 17: t = f17; n = 4; break;
    case 26: t = f26; n = 8; break;
    case 27: t = f27; n = 6; break;
    default: return 0;
    }
    memcpy(out, t, (size_t)n * sizeof(int));
    return n;
}

/* one engine type against rusEFI's numbers, with the documented exceptions */
static void check_row(const xr *x)
{
    int m[4], e, a;

    CHECK(fresh(x->id));
    EQ(c.cylinders, x->cyl);
    /* firing order (rusEFI firing_order_e) and load model (engine_load_mode_e) */
    {
        int fo[12], n = fo_expect(x->fo, fo), k;

        CHECK(n == x->cyl);
        for (k = 0; k < n; k++)
            EQ(c.firing_order[k], fo[k]);
        if (n < 12)
            EQ(c.firing_order[n], 0);
        EQ(c.load_mode, x->load == 0 ? CE_LOAD_SD : (x->load == 1 ? CE_LOAD_MAF : CE_LOAD_ALPHAN));
        EQ(c.knock_on, x->knock);
    }
    /* GY6: 72 cc is below cefi's range (100 cc, see ce_etype.c) */
    EQ(c.displacement_cc, x->id == 8 ? 100 : x->cc);
    EQ(c.trig_rusefi, x->trig);
    EQ(c.trig_rf_cam, x->cam);
    EQ(c.trig_rf_teeth, x->teeth);
    EQ(c.trig_rf_skip, x->skip);
    EQ(c.trigger_offset, -x->off * 10);
    /* IM_TWO_COILS -> wasted spark; GM LS takes the uaEFI branch (wasted spark, primary inverted) */
    e = x->ign == 3 ? CE_IGN_WASTED : (x->ign == 2 ? CE_IGN_WASTED : (x->ign == 1 ? CE_IGN_COP : CE_IGN_SINGLE));
    if (x->id == 5 || x->id == 27)
        e = CE_IGN_WASTED;
    EQ(c.ign_mode, e);
    EQ(c.inj_mode, x->inj == 1 ? CE_INJ_SEQ : (x->inj == 2 ? CE_INJ_BATCH : CE_INJ_SIMUL));
    /* the board (board_none) leaves rusEFI's base 200 cc/min */
    EQ(c.inj_flow, x->flow);
    EQ(c.rev_limit, x->rev);
    EQ(c.crank_rpm, x->id == 8 ? 1000 : x->crank);
    /* VVT_MAP_V_TWIN (13, Harley) has no cefi counterpart */
    EQ(c.vvt_cam_mode1, x->id == 6 ? 0 : x->v0);
    EQ(c.vvt_cam_in1, x->id == 6 ? 0 : (x->v0 ? 1 : 0));
    EQ(c.vvt_cam_off1, x->vo0 * 10);
    EQ(c.vvt_cam_mode2, 0);               /* the second cam is not applied */
    a = x->invp;
    if (x->id == 5 || x->id == 27)
        a = 1;
    EQ(c.trigger_invert, a);
    EQ(c.vvt_cam_inv, x->invc);
    /* cranking angle: rusEFI -37 (Aspire) and -710 (Neon 2003) are outside cefi's range */
    if (x->cadv < -10 || x->cadv > 30)
        EQ(c.crank_advance, 60);
    else
        EQ(c.crank_advance, x->cadv * 10);
    EQ(c.crank_dwell, x->dwell * 1000);
    EQ(c.fan_on, x->fanon * 10);
    EQ(c.fan_off, x->fanoff * 10);
    if (x->fpm == 1 || x->id == 5 || x->id == 27) {
        EQ(c.fps_comp, 1);
        EQ(c.fps_ref, x->fref * 10);
        EQ(c.fps_rail, x->fref * 10);
    } else {
        EQ(c.fps_comp, 0);
    }
    /* TPS: counts of 5 mV, only where the preset sets them (0..1000 is rusEFI's base) */
    if (x->tmin != 0 || x->tmax != 1000) {
        EQ(c.tps_v0, x->tmin * 5);
        EQ(c.tps_v1, x->tmax * 5);
    }
    /* MAP */
    if (map_expect(x, m)) {
        EQ(c.map_v0, m[0]);
        EQ(c.map_p0, m[1]);
        EQ(c.map_v1, m[2]);
        EQ(c.map_p1, m[3]);
    } else {
        ce_cfg d;

        ce_cfg_defaults(&d);              /* the board_none board keeps cefi's line */
        EQ(c.map_v0, d.map_v0);
        EQ(c.map_p0, d.map_p0);
        EQ(c.map_v1, d.map_v1);
        EQ(c.map_p1, d.map_p1);
    }
}

/* A board's callback (rusEFI setBoardDefaultConfiguration): it runs after the base engine, so
   it changes only the fields it names, never the whole tune. */
static p_s16 brd_mv[16];
static int brd_flow, brd_knock, brd_crank;
static void brd_cb(ce_cfg *b)
{
    int j;

    b->inj_pin[0] = 20;
    b->ign_pin[3] = 21;
    b->pin_fp = 24;
    b->pin_tach = 23;
    b->vref = 3300;
    b->an_div = 2000;
    b->vbat_div = 5853;
    b->map_v0 = 204; b->map_p0 = 200; b->map_v1 = 4896; b->map_p1 = 2500;
    b->tps_v0 = 500; b->tps_v1 = 3250;
    for (j = 0; j < 16; j++) {
        b->clt_mv[j] = brd_mv[j];
        b->iat_mv[j] = brd_mv[j];
    }
    if (brd_flow)
        b->inj_flow = (p_u16)brd_flow;
    if (brd_knock) {                      /* a Proteus / Hellen board: software knock, fan 85/81 */
        b->knock_on = 1;
        b->fan_on = 850;
        b->fan_off = 810;
        b->fps_comp = 1;
        b->fps_ref = 3000;
        b->fps_rail = 3000;
    }
    if (brd_crank)
        b->crank_rpm = (p_u16)brd_crank;
}

/* the voltage a curve gives at temperature t10 (0.1 C) for resistance r with pull-up rb, against
   the tune's table: exact at a table point, interpolated (within 60 mV) between two */
static void check_curve_point(const p_s16 *mv, const p_s16 *t, int t10, long r, long rb)
{
    long e = (5000L * r + (r + rb) / 2) / (r + rb), g = 0;
    int i;

    for (i = 0; i < 16; i++) {
        if (t[i] == t10) {
            g = mv[i];
            CHECK(g >= e - 2 && g <= e + 2);
            return;
        }
        if (i < 15 && t[i] > t10 && t10 > t[i + 1]) {
            g = mv[i] + (long)(mv[i + 1] - mv[i]) * (t[i] - t10) / (t[i] - t[i + 1]);
            CHECK(g >= e - 60 && g <= e + 60);
            return;
        }
    }
    CHECK(0);
}

typedef struct {
    int id;
    int t[3];                 /* C */
    long r[3];                /* ohm */
    long rb;                  /* pull-up, ohm */
    int iat;                  /* the IAT gets the curve too */
} curve;

static void test_etype_ntc(void)
{
    /* the preset's own three points and pull-up (rusEFI's source line in ce_etype.c) */
    static const curve cv[] = {
        { 10, { -20, 40, 80 }, { 16150L, 1150L, 330L }, 2700L, 1 },
        { 34, { -20, 40, 80 }, { 16150L, 1150L, 330L }, 2700L, 1 },
        { 41, { -20, 40, 80 }, { 16150L, 1150L, 330L }, 2700L, 1 },
        { 80, { -20, 40, 80 }, { 16150L, 1150L, 330L }, 2700L, 1 },
        { 2, { 0, 30, 100 }, { 32500L, 7550L, 700L }, 2700L, 0 },
        { 7, { -10, 60, 120 }, { 160310L, 7700L, 1180L }, 2700L, 1 },
        { 44, { -20, 40, 120 }, { 15000L, 1200L, 200L }, 2700L, 1 },
        { 46, { -40, 30, 120 }, { 336660L, 7550L, 390L }, 10000L, 1 },
        { 64, { -40, 30, 120 }, { 336660L, 7550L, 390L }, 2700L, 1 }
    };
    static ce_cfg d;
    int i, k;

    ce_cfg_defaults(&d);
    for (k = 0; k < (int)(sizeof(cv) / sizeof(cv[0])); k++) {
        CHECK(fresh(cv[k].id));
        for (i = 0; i < 3; i++) {
            check_curve_point(c.clt_mv, c.clt_t, cv[k].t[i] * 10, cv[k].r[i], cv[k].rb);
            if (cv[k].iat)
                check_curve_point(c.iat_mv, c.iat_t, cv[k].t[i] * 10, cv[k].r[i], cv[k].rb);
        }
        for (i = 1; i < 16; i++) {
            CHECK(c.clt_mv[i] > c.clt_mv[i - 1] && c.clt_t[i] < c.clt_t[i - 1]);
            if (cv[k].iat)
                EQ(c.iat_mv[i], c.clt_mv[i]);
        }
        if (!cv[k].iat) {                 /* DODGE_NEON_1995 sets the CLT curve only */
            for (i = 0; i < 16; i++) {
                EQ(c.iat_mv[i], d.iat_mv[i]);
                EQ(c.iat_t[i], d.iat_t[i]);
            }
        }
    }
    /* types that name no curve with a pull-up (M111 and the other setAtSensor users, the GM and
       common NTC curves) leave the tables alone */
    CHECK(fresh(68));
    for (i = 0; i < 16; i++) {
        EQ(c.clt_mv[i], d.clt_mv[i]);
        EQ(c.iat_mv[i], d.iat_mv[i]);
    }
    CHECK(fresh(5));
    for (i = 0; i < 16; i++)
        EQ(c.clt_mv[i], d.clt_mv[i]);
}

static void test_etype_board(void)
{
    int i;

    /* a board's pins, front end, MAP, TPS and 4700 ohm thermistor tables (a uaEFI) */
    {
        static const p_s16 mv[16] = { 54, 83, 117, 170, 221, 291, 387, 520, 703, 954, 1290, 1725, 2255, 2847,
                                      3965, 4649 };
        for (i = 0; i < 16; i++)
            brd_mv[i] = mv[i];
    }
    brd_flow = 0;
    brd_knock = 0;
    brd_crank = 0;
    /* engine types that name no MAP sensor, TPS or thermistor curve (22 BMW M52): the board's
       tables stay */
    CHECK(ce_etype_apply(&c, 22, brd_cb));
    EQ(c.inj_pin[0], 20);
    EQ(c.ign_pin[3], 21);
    EQ(c.pin_fp, 24);
    EQ(c.pin_tach, 23);
    EQ(c.an_div, 2000);
    EQ(c.vbat_div, 5853);
    EQ(c.vref, 3300);
    EQ(c.map_v0, 204);
    EQ(c.map_p0, 200);
    EQ(c.map_v1, 4896);
    EQ(c.map_p1, 2500);
    EQ(c.tps_v0, 500);
    EQ(c.tps_v1, 3250);
    for (i = 0; i < 16; i++) {
        EQ(c.clt_mv[i], brd_mv[i]);
        EQ(c.iat_mv[i], brd_mv[i]);
    }
    /* a type that names its MAP and TPS (46 Neon 2003): it wins over the board, as in rusEFI; its
       thermistor curve (10000 ohm pull-up) too */
    CHECK(ce_etype_apply(&c, 46, brd_cb));
    EQ(c.map_v0, 400);
    EQ(c.map_p1, 1000);
    EQ(c.tps_v0, 625);
    EQ(c.tps_v1, 3125);
    EQ(c.clt_mv[0], 94);
    EQ(c.iat_mv[15], 4856);
    EQ(c.inj_pin[0], 20);
    /* GM LS (5): TPS 880/129 counts; MAP GM 1 bar; no thermistor with a pull-up: the board's tables stay */
    CHECK(ce_etype_apply(&c, 5, brd_cb));
    EQ(c.map_v1, 5000);
    EQ(c.tps_v0, 4400);
    EQ(c.clt_mv[15], 4649);
    /* the NA family sets its own 2700 ohm thermistor curve, as rusEFI does */
    CHECK(ce_etype_apply(&c, 34, brd_cb));
    EQ(c.clt_mv[0], 120);
    EQ(c.clt_mv[15], 4760);
    /* injector flow: a type that keeps rusEFI's 200 keeps the board's flow */
    brd_flow = 296;
    CHECK(ce_etype_apply(&c, 22, brd_cb));
    EQ(c.inj_flow, 296);
    CHECK(ce_etype_apply(&c, 69, brd_cb));
    EQ(c.inj_flow, 265);

    /* rusEFI's order: base engine, board, preset. What the board set among knock, fan,
       rail compensation and cranking stays under an engine type that does not set it (the
       Proteus knock, the Hellen 121 Nissan cranking rpm), and the base engine does not
       overwrite the board */
    brd_flow = 0;
    brd_knock = 1;
    brd_crank = 400;
    CHECK(ce_etype_apply(&c, 22, brd_cb));
    EQ(c.knock_on, 1);
    EQ(c.fan_on, 850);
    EQ(c.fan_off, 810);
    EQ(c.fps_comp, 1);
    EQ(c.fps_ref, 3000);
    EQ(c.crank_rpm, 400);
    CHECK(ce_etype_apply(&c, 13, brd_cb));
    EQ(c.knock_on, 1);
    EQ(c.crank_rpm, 400);
    CHECK(ce_etype_apply(&c, 34, brd_cb));      /* a type that names its cranking rpm (400) */
    EQ(c.knock_on, 1);
    EQ(c.crank_rpm, 400);
    CHECK(ce_etype_apply(&c, 50, brd_cb));      /* BMW M73 MRE: cranking 350, own value wins */
    EQ(c.crank_rpm, 350);
    EQ(c.knock_on, 1);
    CHECK(ce_etype_apply(&c, 46, brd_cb));      /* sets only fanOffTemperature (89): the board's 85 stays */
    EQ(c.fan_on, 850);
    EQ(c.fan_off, 890);
    EQ(c.knock_on, 1);
    CHECK(ce_etype_apply(&c, 82, brd_cb));      /* sets knock, a rail pressure and a fan: its own */
    EQ(c.fps_ref, 3790);
    EQ(c.fan_on, 800);
    brd_knock = 0;
    brd_crank = 0;
    CHECK(ce_etype_apply(&c, 22, brd_cb));      /* nothing set by the board: the base engine */
    EQ(c.knock_on, 0);
    EQ(c.fan_on, 920);
    EQ(c.fps_comp, 0);
    EQ(c.crank_rpm, 550);
    EQ(c.load_mode, CE_LOAD_SD);
    EQ(c.ign_mode, CE_IGN_WASTED);              /* BMW M52 sets wasted spark */

    /* the year presets (CE_CMD_PRESET, the ce_cfg_load fallback) keep the board's calibration too */
    CHECK(ce_etype_apply(&c, 22, brd_cb));
    CHECK(ce_cfg_preset(&c, CE_PRESET_NB2));
    EQ(c.map_v0, 204);
    EQ(c.map_p1, 2500);
    EQ(c.tps_v0, 500);
    EQ(c.tps_v1, 3250);
    EQ(c.vbat_div, 5853);
    for (i = 0; i < 16; i++) {
        EQ(c.clt_mv[i], brd_mv[i]);
        EQ(c.iat_mv[i], brd_mv[i]);
    }
    EQ(c.inj_pin[0], 20);
    EQ(c.inj_flow, 265);
    /* and the board's knock setting (rusEFI's board configuration, not the car's) */
    brd_knock = 1;
    CHECK(ce_etype_apply(&c, 22, brd_cb));
    CHECK(ce_cfg_preset(&c, CE_PRESET_NB2));
    EQ(c.knock_on, 1);
    brd_knock = 0;

    /* the tune survives the page: encode, decode, same */
    {
        static unsigned char page[CE_PAGE_SIZE], page2[CE_PAGE_SIZE];
        static ce_cfg d;
        const char *why;
        int k;

        CHECK(ce_etype_apply(&c, 34, brd_cb));
        memset(page, 0, sizeof(page));
        ce_cfg_encode(&c, page);
        ce_cfg_decode(&d, page);
        CHECK(ce_cfg_check(&c) == 0);
        why = ce_cfg_check(&d);
        if (why)
            printf("  decoded tune refused: %s\n", why);
        CHECK(why == 0);
        memset(page2, 0, sizeof(page2));
        ce_cfg_encode(&d, page2);
        k = memcmp(page, page2, sizeof(page));
        EQ(k, 0);
    }
}

/* every rusEFI engine_type_e value 0..105 is either a preset or listed with a reason */
static void test_etype_coverage(void)
{
    int id, n;
    static ce_cfg d;

    for (id = 0; id <= 105; id++) {
        int row = ce_etype_name(id) != 0, no = ce_etype_norow_name(id) != 0;

        if (row == no)
            printf("  engine type %d: %s\n", id, row ? "row and no-row entry" : "neither a row nor a reason");
        CHECK(row != no);
        if (no) {
            CHECK(ce_etype_norow_why(id) != 0 && ce_etype_norow_why(id)[0] != '\0');
            ce_cfg_defaults(&d);
            CHECK(!ce_etype_apply(&d, id, 0));
        } else {
            CHECK(ce_etype_fn(id) != 0);
        }
    }
    for (n = 0; n < ce_etype_norow_count(); n++)
        CHECK(ce_etype_norow_id(n) >= 0 && ce_etype_norow_id(n) <= 105);
    CHECK(ce_etype_norow_count() + ce_etype_count() == 106);
}

void test_etype(void)
{
    int n, i;

    /* every preset gives a tune that passes the checks */
    for (n = 0; n < ce_etype_count(); n++) {
        int id = ce_etype_id(n);
        const char *why;

        CHECK(ce_etype_name(id) != 0 && ce_etype_fn(id) != 0 && ce_etype_unmapped(id) != 0);
        CHECK(fresh(id));
        why = ce_cfg_check(&c);
        if (id == 7 || id == 8 || id == 29 || id == 90 || id == 98) {
            /* rusEFI runs these triggers, cefi's decoder does not (see ce_etype.c) */
            CHECK(why != 0);
            continue;
        }
        if (why) {
            printf("  engine type %d %s: tune refused: %s\n", id, ce_etype_name(id), why);
            CHECK(0);
        }
        /* the digest carries every preset's tune, so the Cortex-M4 run must match */
        memset(mixpage, 0, sizeof(mixpage));
        ce_cfg_encode(&c, mixpage);
        t_mix(mixpage, sizeof(mixpage));
        CHECK(c.trigger_type == CE_TRIG_RUSEFI);
        CHECK(c.year_preset == 0);
    }
    CHECK(ce_etype_count() >= 50);

    /* every field of every preset, against rusEFI */
    for (i = 0; i < (int)(sizeof(rx) / sizeof(rx[0])); i++)
        check_row(&rx[i]);
    for (i = 0; i < (int)(sizeof(rx2) / sizeof(rx2[0])); i++)
        check_row(&rx2[i]);

    /* load model (rusEFI fuelAlgorithm): dodge_neon.cpp:24, bmw_m73.cpp:94, subaru.cpp:67 */
    CHECK(fresh(2));
    EQ(c.load_mode, CE_LOAD_ALPHAN);
    CHECK(fresh(50));
    EQ(c.load_mode, CE_LOAD_ALPHAN);
    CHECK(fresh(63));
    EQ(c.load_mode, CE_LOAD_ALPHAN);
    CHECK(fresh(70));
    EQ(c.load_mode, CE_LOAD_MAF);
    CHECK(fresh(10));
    EQ(c.load_mode, CE_LOAD_SD);

    /* software knock: m111.cpp (HW_HELLEN), hyundai.cpp commonGenesisCoupe and setHyundaiPb */
    CHECK(fresh(68));
    EQ(c.knock_on, 1);
    CHECK(fresh(82));
    EQ(c.knock_on, 1);
    CHECK(fresh(34));
    EQ(c.knock_on, 0);

    /* thermistor curves (rusEFI source lines in ce_etype.c) */
    test_etype_ntc();
    test_etype_coverage();

    /* types without a preset leave the tune alone */
    ce_cfg_defaults(&c);
    CHECK(!ce_etype_apply(&c, 15, board_none));       /* FUEL_BENCH */
    CHECK(!ce_etype_apply(&c, 26, board_none));       /* TEST_ENGINE */
    CHECK(!ce_etype_apply(&c, -1, board_none));
    CHECK(!ce_etype_apply(&c, 106, board_none));
    EQ(c.cylinders, 4);
    EQ(c.trigger_type, CE_TRIG_NA_CAS);

    /* 20 MAZDA_MIATA_NC: rusEFI's unit test MiataNcPreset */
    CHECK(fresh(20));
    EQ(c.displacement_cc, 2000);          /* EXPECT_FLOAT_EQ(2.0f, displacement) */
    EQ(c.trig_rusefi, CE_TT_36_2_2_2);    /* EXPECT_EQ(TT_36_2_2_2, trigger.type) */
    EQ(c.vvt_cam_mode1, 22);              /* VVT_MAZDA_L */

    /* the second cam is never applied, but its modes are listed per row */
    CHECK(fresh(90));
    EQ(c.vvt_cam_mode1, 10);
    EQ(c.vvt_cam_mode2, 0);

    /* firing orders (rusEFI firing_order_e) */
    CHECK(fresh(27));
    for (i = 0; i < 8; i++) {
        static const int fo[8] = { 1, 8, 7, 2, 6, 5, 4, 3 };
        EQ(c.firing_order[i], fo[i]);
    }
    EQ(c.firing_order[8], 0);
    CHECK(fresh(63));
    EQ(c.firing_order[0], 1);
    EQ(c.firing_order[1], 7);
    EQ(c.firing_order[11], 10);
    CHECK(fresh(50));
    EQ(c.firing_order[1], 5);             /* FO_1_5_3_6_2_4 */
    EQ(c.firing_order[5], 4);

    test_etype_board();
}

