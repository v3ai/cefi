/* test_etype.c - rusEFI engine presets by engine_type number (ce_etype.c).
 *
 * Where the expected numbers come from: a scratch gtest, linked against rusEFI's own
 * unit-test objects (commit 4185dc5, unit_tests/build, the build rusEFI's tests run), called
 * resetConfigurationExt(engine_type) and printed the fields below for the 44 engine types
 * that build compiles in; rx[] is that output, copied. rx2[] holds the 12 types that
 * build does not compile in (36, 68, 70, 77-79, 81, 82, 88, 89, 95, 104): their values
 * are read from the preset function, the source line is cited. rusEFI's own tests
 * (unit_tests/tests/test_change_engine_type.cpp MiataNcPreset, EngineType.*) were run too;
 * they only exercise the NC. Each row also checks what cefi cannot hold (see ce_etype.c).
 *
 * Columns: id, cylinders, displacement (cc), trigger type, skippedWheelOnCam, tooth count,
 * skipped teeth, globalTriggerAngleOffset (deg), ignition mode (rusEFI enum), injection mode
 * (rusEFI enum), injector flow (cc/min), rpmHardLimit, cranking rpm, vvtMode[0], vvtOffsets[0],
 * invertPrimaryTriggerSignal, invertCamVVTSignal, MAP type (rusEFI enum; 0 = custom with the
 * points in the next column: mV, 0.1 kPa, mV, 0.1 kPa), crankingTimingAngle (deg),
 * ignitionDwellForCrankingMs, fanOn/Off (deg C), injectorCompensationMode (2 = GDI, not
 * mapped), fuelReferencePressure (kPa), tpsMin, tpsMax (rusEFI counts, 5 mV each). */
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_etype.h"
#include "ce_tt.h"

typedef struct {
    int id, cyl, cc, trig, cam, teeth, skip, off, ign, inj, flow, rev, crank, v0, vo0, invp, invc, map;
    int cm[4];
    int cadv, dwell, fanon, fanoff, fpm, fref, tmin, tmax;
} xr;

/* rusEFI's resetConfigurationExt() output */
static const xr rx[] = {
    { 0, 4, 2000, 16, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 2, 4, 2000, 2, 0, 0, 0, 137, 2, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 0, 6, 92, 88, 0, 300, 0, 1000 },
    { 3, 4, 2000, 1, 0, 0, 0, 175, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, -37, 6, 92, 88, 0, 300, 0, 1000 },
    { 5, 8, 6200, 8, 0, 0, 0, 86, 0, 2, 400, 6000, 400, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 400, 880, 129 },
    { 6, 2, 1900, 69, 0, 0, 0, 0, 1, 1, 200, 7000, 550, 13, 0, 0, 0, 0, { 790, 200, 4000, 1013 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 7, 6, 2000, 0, 1, 6, 0, 0, 0, 2, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 8, 1, 72, 0, 0, 8, 1, 45, 0, 1, 200, 9000, 1100, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 10, 4, 1839, 3, 0, 0, 0, 0, 2, 1, 265, 7200, 400, 0, 0, 0, 0, 14, { 0, 0, 0, 0 }, 6, 4, 92, 88, 0, 300, 100, 650 },
    { 12, 3, 1200, 71, 0, 0, 0, -360, 1, 1, 200, 7000, 550, 12, 316, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 13, 4, 1500, 8, 0, 0, 0, 230, 1, 1, 200, 7000, 550, 6, 316, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 14, 4, 1839, 15, 0, 0, 0, -37, 1, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 3, 6, 92, 88, 0, 300, 0, 1000 },
    { 16, 6, 3000, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 17, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 909, 116 },
    { 20, 4, 2000, 23, 0, 0, 0, 0, 1, 1, 210, 7000, 550, 22, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 1, 380, 0, 1000 },
    { 22, 6, 3000, 8, 0, 0, 0, 0, 2, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 27, 8, 6200, 8, 0, 0, 0, 86, 0, 2, 400, 6000, 400, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 400, 880, 129 },
    { 32, 4, 2000, 8, 0, 0, 0, 93, 0, 1, 320, 7000, 550, 0, 0, 0, 0, 6, { 0, 0, 0, 0 }, 10, 6, 92, 88, 0, 300, 740, 135 },
    { 33, 4, 2000, 9, 0, 0, 0, 110, 2, 1, 200, 7000, 550, 5, 0, 0, 1, 0, { 300, 200, 4650, 2500 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 34, 4, 1600, 3, 0, 0, 0, 0, 2, 2, 212, 7200, 400, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 10, 6, 92, 88, 0, 300, 100, 650 },
    { 35, 4, 2000, 9, 0, 0, 0, 110, 2, 1, 200, 7000, 550, 5, 0, 0, 1, 0, { 300, 200, 4650, 2500 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 37, 4, 1800, 51, 0, 0, 0, 0, 2, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 41, 4, 1600, 3, 0, 0, 0, 0, 2, 2, 212, 7200, 400, 0, 0, 0, 0, 6, { 0, 0, 0, 0 }, 10, 6, 92, 88, 0, 300, 100, 650 },
    { 43, 4, 2000, 28, 0, 0, 0, 70, 1, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 44, 6, 3000, 48, 0, 0, 0, 155, 2, 1, 430, 7000, 550, 2, 0, 0, 0, 0, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 46, 4, 1996, 14, 0, 0, 0, 38, 2, 1, 199, 7000, 550, 0, 0, 0, 0, 4, { 0, 0, 0, 0 }, -710, 6, 92, 89, 0, 300, 125, 625 },
    { 47, 4, 2500, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 0, 1000 },
    { 49, 8, 5300, 8, 0, 0, 0, 90, 1, 1, 990, 7000, 550, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 0, 1000 },
    { 50, 6, 2700, 8, 0, 0, 0, 90, 0, 2, 180, 7000, 350, 1, 0, 0, 0, 2, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 300, 891, 177 },
    { 55, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 0, 1000 },
    { 56, 4, 2500, 23, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 5, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 136, 792 },
    { 63, 12, 5400, 8, 0, 0, 0, 90, 3, 1, 180, 7000, 350, 1, 0, 0, 0, 9, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 300, 113, 846 },
    { 64, 8, 5200, 19, 0, 0, 0, -50, 0, 1, 244, 7000, 550, 0, 0, 0, 0, 4, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 65, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 10000, 880, 129 },
    { 66, 4, 1645, 38, 0, 0, 0, 80, 0, 1, 248, 7000, 550, 1, 0, 0, 0, 1, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 294, 124, 919 },
    { 67, 4, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 69, 4, 1839, 33, 0, 0, 0, 0, 2, 1, 265, 7200, 400, 3, 98, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 1, 400, 110, 650 },
    { 72, 6, 4000, 58, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 9, 157, 0, 1, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 80, 4, 1800, 3, 0, 0, 0, 0, 2, 1, 254, 7200, 400, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 10, 6, 100, 96, 0, 300, 100, 650 },
    { 83, 4, 1839, 33, 0, 0, 0, 0, 2, 1, 256, 7200, 400, 3, 98, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 0, 300, 100, 650 },
    { 84, 4, 2000, 61, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 9, 157, 0, 1, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 86, 4, 1839, 9, 0, 0, 0, 76, 2, 1, 265, 7200, 400, 3, 98, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 1, 400, 110, 650 },
    { 90, 4, 2400, 46, 0, 0, 0, 303, 1, 1, 310, 7000, 550, 10, -21, 0, 0, 1, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 350, 100, 830 },
    { 98, 8, 5200, 0, 1, 8, 0, 24, 0, 2, 483, 7000, 550, 0, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 },
    { 103, 6, 4000, 58, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 9, 157, 0, 1, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 300, 0, 1000 }
};

/* from the source, 12 types (cited) */
static const xr rx2[] = {
    /* 36: mercedes.cpp setHellenMercedes128_4_cyl -> m111.cpp setMercedesM111EngineConfiguration:
       4 cyl, FO_1_3_4_2, 2.295 L, flow 196, IM_INDIVIDUAL_COILS, IM_SEQUENTIAL, VVT_SINGLE_TOOTH,
       offset 109, setCustomMap(20, 0.3, 250, 4.65), setTPS1Calibration(891, 69, ...) */
    { 36, 4, 2295, 8, 0, 0, 0, 109, 1, 1, 196, 7000, 550, 1, 0, 0, 0, 0, { 300, 200, 4650, 2500 },
      6, 6, 92, 88, 0, 300, 891, 69 },
    { 68, 4, 2295, 8, 0, 0, 0, 109, 1, 1, 196, 7000, 550, 1, 0, 0, 0, 0, { 300, 200, 4650, 2500 },
      6, 6, 92, 88, 0, 300, 891, 69 },
    /* 70: subaru.cpp setSubaruEG33Defaults: TT_SUBARU_SVX, 6 cyl, FO_1_6_3_2_5_4, IM_INDIVIDUAL_COILS,
       IM_SEQUENTIAL, offset 114, 3.3 L, flow 250, cranking 400, rpmHardLimit 6500, tps
       convertVoltageTo10bitADC(0.9) = 180 and (4.7) = 939, setCamOperationMode() (cam) */
    { 70, 6, 3300, CE_TT_SUBARU_SVX, 1, 0, 0, 114, 1, 1, 250, 6500, 400, 0, 0, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 180, 939 },
    /* 71: rusEFI sets nothing in applyEngineType (setBoardDefaultConfiguration of hellen121vag does it,
       which the unit-test build does not run): offset 93, coils, Bosch quick start, MAP Bosch 2.5 bar */
    { 71, 4, 2000, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000 },
    /* 77: vw.cpp setVag_5_cyl: 5 cyl, 2.5 L, FO_1_2_4_5_3; the rest is the hellen121vag board's
       setBoardDefaultConfiguration (offset 93, coils, Bosch quick start, MAP Bosch 2.5 bar) */
    { 77, 5, 2500, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000 },
    /* 78: setHellen121Vag_v6_cyl: 6 cyl, 2.7 L, FO_1_4_3_6_2_5 */
    { 78, 6, 2700, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000 },
    /* 79: setHellen121Vag_vr6_cyl: 6 cyl, FO_1_5_3_6_2_4, displacement stays 2.0 */
    { 79, 6, 2000, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000 },
    /* 81: setHellen121Vag_8_cyl: 8 cyl, 4.2 L, FO_1_5_4_8_6_3_7_2 */
    { 81, 8, 4200, 8, 0, 0, 0, 93, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 10, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000 },
    /* 82: hyundai.cpp setGenesisCoupeBK1 -> commonGenesisCoupe: IM_INDIVIDUAL_COILS, 1.998 L,
       offset 360 + 115, vvtOffsets -154 / 335, ICM_FixedRailPressure, fan 80/75, knock; flow
       354.19, fuelReferencePressure PSI2KPA(55) = 379; set201xHyundai: setTPS1Calibration(98, 926) */
    { 82, 4, 1998, 8, 0, 0, 0, 475, 1, 1, 354, 7000, 550, 0, -154, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 80, 75, 1, 379, 98, 926 },
    /* 88: mercedes.cpp setHellenMercedes128_6_cyl: 6 cyl, FO_1_4_3_6_2_5 only */
    { 88, 6, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000 },
    /* 89: setHellenMercedes128_8_cyl: 8 cyl, FO_1_5_4_2_6_3_7_8 only */
    { 89, 8, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 92, 88, 0, 300, 0, 1000 },
    /* 95: setGenesisCoupeBK2: as 82, flow 629.03, PSI2KPA(85) = 586 */
    { 95, 4, 1998, 8, 0, 0, 0, 475, 1, 1, 629, 7000, 550, 0, -154, 0, 0, 2, { 0, 0, 0, 0 },
      6, 6, 80, 75, 1, 586, 98, 926 },
    /* 104: hyundai.cpp setHyundaiPb: 1.6 L inline 4, TT_TOOTHED_WHEEL_60_2, offset 115,
       vvtOffsets 227 / 50, VVT_SINGLE_TOOTH, flow 1214, setCustomMap(20, 0.79, 101.3, 4),
       set201xHyundai TPS 98/926 */
    { 104, 4, 1600, 8, 0, 0, 0, 115, 1, 1, 1214, 7000, 550, 1, 227, 0, 0, 0, { 790, 200, 4000, 1013 },
      6, 6, 92, 88, 0, 300, 98, 926 }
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

/* one engine type against rusEFI's numbers, with the documented exceptions */
static void check_row(const xr *x)
{
    int m[4], e, a;

    CHECK(fresh(x->id));
    EQ(c.cylinders, x->cyl);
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

/* the board callback is what carries the board's calibration */
static ce_cfg brd;
static void brd_cb(ce_cfg *b)
{
    int j;

    *b = brd;
    for (j = 0; j < 16; j++)
        (void)b;
}

static void test_etype_board(void)
{
    int i, ids[4];
    static const int pick[4] = { 22, 69, 5, 46 };

    for (i = 0; i < 4; i++)
        ids[i] = pick[i];
    /* a board's pins, front end, MAP, TPS and 4700 ohm thermistor tables (a uaEFI) */
    ce_cfg_defaults(&brd);
    brd.inj_pin[0] = 20;
    brd.ign_pin[3] = 21;
    brd.pin_fp = 24;
    brd.pin_tach = 23;
    brd.vref = 3300;
    brd.an_div = 2000;
    brd.vbat_div = 5853;
    brd.map_v0 = 204; brd.map_p0 = 200; brd.map_v1 = 4896; brd.map_p1 = 2500;
    brd.tps_v0 = 500; brd.tps_v1 = 3250;
    for (i = 0; i < 16; i++) {
        static const p_s16 mv[16] = { 54, 83, 117, 170, 221, 291, 387, 520, 703, 954, 1290, 1725, 2255, 2847,
                                      3965, 4649 };
        brd.clt_mv[i] = mv[i];
        brd.iat_mv[i] = mv[i];
    }
    /* engine types that name no MAP sensor, TPS or thermistor curve (22 BMW M52, 69 NB2 without
       the NB's TPS... see below): the board's tables stay */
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
        EQ(c.clt_mv[i], brd.clt_mv[i]);
        EQ(c.iat_mv[i], brd.iat_mv[i]);
    }
    /* a type that names its MAP and TPS (46 Neon 2003): it wins over the board, as in rusEFI;
       the thermistor tables (46 sets none) stay */
    CHECK(ce_etype_apply(&c, ids[3], brd_cb));
    EQ(c.map_v0, 400);
    EQ(c.map_p1, 1000);
    EQ(c.tps_v0, 625);
    EQ(c.tps_v1, 3125);
    EQ(c.clt_mv[0], 54);
    EQ(c.inj_pin[0], 20);
    /* GM LS (5): no TPS... sets 880/129; MAP GM 1 bar; board tables stay */
    CHECK(ce_etype_apply(&c, ids[2], brd_cb));
    EQ(c.map_v1, 5000);
    EQ(c.tps_v0, 4400);
    EQ(c.clt_mv[15], 4649);
    /* the NA family sets its own 2700 ohm thermistor curve, as rusEFI does */
    CHECK(ce_etype_apply(&c, 34, brd_cb));
    EQ(c.clt_mv[0], 120);
    EQ(c.clt_mv[15], 4760);
    /* injector flow: a type that keeps rusEFI's 200 keeps the board's flow */
    brd.inj_flow = 296;
    CHECK(ce_etype_apply(&c, 22, brd_cb));
    EQ(c.inj_flow, 296);
    CHECK(ce_etype_apply(&c, 69, brd_cb));
    EQ(c.inj_flow, 265);

    /* the year presets (CE_CMD_PRESET, the ce_cfg_load fallback) keep the board's calibration too */
    c = brd;
    CHECK(ce_cfg_preset(&c, CE_PRESET_NB2));
    EQ(c.map_v0, 204);
    EQ(c.map_p1, 2500);
    EQ(c.tps_v0, 500);
    EQ(c.tps_v1, 3250);
    EQ(c.vbat_div, 5853);
    for (i = 0; i < 16; i++) {
        EQ(c.clt_mv[i], brd.clt_mv[i]);
        EQ(c.iat_mv[i], brd.iat_mv[i]);
    }
    EQ(c.inj_pin[0], 20);
    EQ(c.inj_flow, 265);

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
        if (id == 7 || id == 8 || id == 90 || id == 98) {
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

    /* the Miata NA thermistor (mazda_miata_1_6.cpp: -20/40/80 C = 16150/1150/330 ohm, bias 2700):
       the table must be what the thermistor model gives, checked at its three points. At
       5 V through 2700 ohm: R / (R + 2700). */
    CHECK(fresh(34));
    {
        /* 40 C = 1150 ohm -> 1150/(1150+2700) = 2.987 V; table is 40 C at index 9 (1494 mV is
           40 C... the table point 400 = 40.0 C) */
        EQ(c.clt_t[9], 400);
        CHECK(c.clt_mv[9] >= 1480 && c.clt_mv[9] <= 1500);   /* 5000 * 1150 / 3850 = 1493 */
        EQ(c.clt_t[5], 800);
        CHECK(c.clt_mv[5] >= 540 && c.clt_mv[5] <= 550);     /* 5000 * 330 / 3030 = 545 */
        EQ(c.clt_t[14], -200);
        CHECK(c.clt_mv[14] >= 4270 && c.clt_mv[14] <= 4300); /* 5000 * 16150 / 18850 = 4284 */
        for (i = 0; i < 16; i++) {
            EQ(c.iat_mv[i], c.clt_mv[i]);
            if (i > 0)
                CHECK(c.clt_mv[i] > c.clt_mv[i - 1]);
        }
    }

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

