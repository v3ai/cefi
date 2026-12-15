/* test_etype.c - rusEFI engine presets by engine_type number (ce_etype.c).
 *
 * Where the expected numbers come from: a scratch gtest, linked against rusEFI's own
 * unit-test objects (commit 4185dc5, unit_tests/build, the build rusEFI's tests run; a scratch
 * copy of engine_type_impl.cpp with the HW_HELLEN_MERCEDES, HW_HELLEN_HYUNDAI,
 * HW_HELLEN_121_VAG and HW_SUBARU_EG33 cases switched on, so that the 10 types that build
 * refuses with "Unexpected engine type" (36, 70, 77-79, 81, 82, 88, 89, 95) run too), built an
 * EngineTestHelper(TEST_ENGINE), called resetConfigurationExt(engine_type) directly (no
 * validateConfigOnStartUpOrBurn, none of EngineTestHelper's overrides of the result) and
 * printed the fields below for the 64 engine types that have a row; rx[] is that output,
 * copied. The last column of each row is the set of fields the preset function assigns
 * (the fields of rusEFI's `engineConfiguration` that the harness poisoned between
 * setDefaultEngineConfiguration and applyEngineType, twice with different values, and that
 * came out the same both times; except "cyl" of types 2, 3, 37 and 56: the harness poisoned
 * cylindersCount with 4 in both runs, which hid that rusEFI's functions leave it alone; cefi sets
 * 4 there on purpose, see ce_etype.c); test_etype_set() runs every preset over a board that
 * poisons the same fields and asserts that exactly those change. rusEFI's own tests
 * (unit_tests/tests/test_change_engine_type.cpp MiataNcPreset, EngineType.*) were run too;
 * they only exercise the NC. Each row also checks what cefi cannot hold (see ce_etype.c).
 * Type 71 has no row: rusEFI applies nothing for it (hellen121vag's board sets it).
 *
 * Columns: id, cylinders, displacement (cc), trigger type, skippedWheelOnCam, tooth count,
 * skipped teeth, globalTriggerAngleOffset (deg), ignition mode (rusEFI enum), injection mode
 * (rusEFI enum), injector flow (cc/min), rpmHardLimit, cranking rpm, vvtMode[0], vvtOffsets[0],
 * invertPrimaryTriggerSignal, invertCamVVTSignal, MAP type (rusEFI enum; 0 = custom with the
 * points in the next column: mV, 0.1 kPa, mV, 0.1 kPa), crankingTimingAngle (deg),
 * ignitionDwellForCrankingMs, fanOn/Off (deg C), injectorCompensationMode (2 = GDI, not
 * mapped), fuelReferencePressure (0.1 kPa), tpsMin, tpsMax (rusEFI counts, 5 mV each),
 * firingOrder (rusEFI firing_order_e), fuelAlgorithm (rusEFI engine_load_mode_e: 0 speed
 * density, 1 MAF, 2 alpha-N), enableSoftwareKnock, the set. Every column is asserted for
 * every row. */
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_etype.h"
#include "ce_tt.h"
#include "ce_tcam.h"
#include "ce_trigrf.h"

typedef struct {
    int id, cyl, cc, trig, cam, teeth, skip, off, ign, inj, flow, rev, crank, v0, vo0, invp, invc, map;
    int cm[4];
    int cadv, dwell, fanon, fanoff, fpm, fref, tmin, tmax, fo, load, knock;
    const char *set;      /* the fields the function assigns (words of the harness) */
} xr;

/* rusEFI's resetConfigurationExt() output */
static const xr rx[] = {
    { 0, 4, 2000, 16, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "trig load" },
    { 1, 4, 2000, 0, 0, 10, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "trig" },
    { 2, 4, 2000, 2, 0, 0, 0, 137, 2, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 0, 6, 92, 88, 0, 3000, 0, 1000, 1, 2, 0,
      "cyl fo trig off ign inj load cadv cltT" },
    { 3, 4, 2000, 1, 0, 0, 0, 175, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, -37, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "cyl fo trig off ign cadv" },
    { 5, 8, 6200, 8, 0, 0, 0, 86, 0, 2, 400, 6000, 400, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 4000, 880, 129, 11, 0, 0,
      "cyl disp fo off inj flow rev crank v0 map fpm tpsmin cltT ign invP" },
    { 6, 2, 1900, 69, 0, 0, 0, 0, 1, 1, 200, 7000, 550, 13, 0, 0, 0, 0, { 790, 200, 4000, 1013 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 8, 0, 0,
      "cyl disp fo trig ign inj v0 map" },
    { 7, 6, 2000, 0, 1, 6, 0, 0, 0, 2, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 4, 0, 0,
      "cyl fo trig off ign inj cltT iatT" },
    { 8, 1, 72, 0, 0, 8, 1, 45, 0, 1, 200, 9000, 1100, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 0, 0, 0,
      "cyl disp fo trig off ign inj rev crank" },
    { 9, 3, 900, 48, 0, 0, 0, 0, 1, 1, 320, 7000, 550, 1, 116, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 87, 82, 0, 3000, 98, 926, 10, 0, 0,
      "cyl disp fo trig ign inj flow v0 vo0 fanon fanoff tpsmin" },
    { 10, 4, 1839, 3, 0, 0, 0, 0, 2, 1, 265, 7200, 400, 0, 0, 0, 0, 14, { 0, 0, 0, 0 }, 6, 4, 92, 88, 0, 3000, 100, 650, 1, 0, 0,
      "cyl disp fo trig ign inj flow rev crank map cadv dwell tpsmin cltT iatT" },
    { 12, 3, 1200, 71, 0, 0, 0, -360, 1, 1, 200, 7000, 550, 12, 316, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 10, 0, 0,
      "cyl disp fo trig off ign v0 vo0" },
    { 13, 4, 1500, 8, 0, 0, 0, 230, 1, 1, 200, 7000, 550, 6, 316, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "disp off ign v0 vo0" },
    { 14, 4, 1839, 15, 0, 0, 0, -37, 1, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 3, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "disp trig off ign load cadv" },
    { 16, 6, 3000, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 17, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 909, 116, 4, 0, 0,
      "cyl disp fo trig off ign v0 tpsmin" },
    { 17, 4, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "" },
    { 20, 4, 2000, 23, 0, 0, 0, 0, 1, 1, 210, 7000, 550, 22, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 1, 3800, 0, 1000, 1, 0, 0,
      "cyl disp fo trig ign inj flow load v0 dwell fpm" },
    { 22, 6, 3000, 8, 0, 0, 0, 0, 2, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 4, 0, 0,
      "cyl disp fo ign" },
    { 27, 8, 6200, 8, 0, 0, 0, 86, 0, 2, 400, 6000, 400, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 4000, 880, 129, 11, 0, 0,
      "cyl disp fo off inj flow rev crank v0 map fpm tpsmin cltT ign invP" },
    { 29, 1, 100, 0, 0, 50, 2, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 0, 0, 0,
      "cyl disp fo trig" },
    { 31, 6, 2700, 8, 0, 0, 0, 90, 0, 2, 180, 7000, 350, 1, 0, 0, 0, 2, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 3000, 891, 177, 4, 2, 0,
      "cyl disp fo trig off ign inj flow crank load v0 cadv tpsmin" },
    { 32, 4, 2000, 8, 0, 0, 0, 93, 0, 1, 320, 7000, 550, 0, 0, 0, 0, 6, { 0, 0, 0, 0 }, 10, 6, 92, 88, 0, 3000, 740, 135, 1, 0, 0,
      "cyl disp fo trig off ign flow load map cadv tpsmin" },
    { 33, 4, 2000, 9, 0, 0, 0, 110, 2, 1, 200, 7000, 550, 5, 0, 0, 1, 0, { 300, 200, 4650, 2500 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 17, 0, 0,
      "cyl fo trig off ign inj v0 invC map" },
    { 34, 4, 1600, 3, 0, 0, 0, 0, 2, 2, 212, 7200, 400, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 10, 6, 92, 88, 0, 3000, 100, 650, 1, 0, 0,
      "cyl disp fo trig ign inj flow rev crank map cadv tpsmin cltT iatT" },
    { 35, 4, 2000, 9, 0, 0, 0, 110, 2, 1, 200, 7000, 550, 5, 0, 0, 1, 0, { 300, 200, 4650, 2500 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 17, 0, 0,
      "cyl fo trig off ign inj v0 invC map" },
    { 36, 4, 2295, 8, 0, 0, 0, 109, 1, 1, 196, 7000, 550, 1, 0, 0, 0, 0, { 300, 200, 4650, 2500 }, 6, 6, 92, 88, 0, 3000, 891, 69, 1, 0, 1,
      "cyl disp fo off ign inj flow v0 map tpsmin knock cltT iatT" },
    { 37, 4, 1800, 51, 0, 0, 0, 0, 2, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 3, 0, 0,
      "cyl disp fo trig ign inj" },
    { 39, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 1200, 7000, 550, 5, 180, 0, 1, 10, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 100000, 890, 70, 1, 0, 0,
      "cyl fo trig off ign inj flow v0 vo0 invC map fpm tpsmin" },
    { 40, 12, 5400, 8, 0, 0, 0, 90, 3, 1, 180, 7000, 350, 1, 0, 0, 0, 2, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 3000, 0, 1000, 15, 2, 0,
      "cyl disp fo trig off ign flow crank load v0 cadv" },
    { 41, 4, 1600, 3, 0, 0, 0, 0, 2, 2, 212, 7200, 400, 0, 0, 0, 0, 6, { 0, 0, 0, 0 }, 10, 6, 92, 88, 0, 3000, 100, 650, 1, 0, 0,
      "cyl disp fo trig ign inj flow rev crank load map cadv tpsmin cltT iatT" },
    { 43, 4, 2000, 28, 0, 0, 0, 70, 1, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "cyl fo trig off ign inj" },
    { 44, 6, 3000, 48, 0, 0, 0, 155, 2, 1, 430, 7000, 550, 2, 0, 0, 0, 0, { 0, 0, 5000, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 4, 0, 0,
      "cyl disp fo trig off ign inj flow v0 map cltT iatT" },
    { 46, 4, 1996, 14, 0, 0, 0, 38, 2, 1, 199, 7000, 550, 0, 0, 0, 0, 4, { 0, 0, 0, 0 }, -710, 6, 92, 89, 0, 3000, 125, 625, 1, 0, 0,
      "cyl disp trig off ign inj flow load map cadv fanon fanoff tpsmin cltT iatT" },
    { 47, 4, 2500, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 100000, 0, 1000, 1, 0, 0,
      "cyl disp fo off ign inj v0 map fpm" },
    { 49, 8, 5300, 8, 0, 0, 0, 90, 1, 1, 990, 7000, 550, 5, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 100000, 0, 1000, 11, 0, 0,
      "cyl disp fo off ign inj flow v0 map fpm" },
    { 50, 6, 2700, 8, 0, 0, 0, 90, 0, 2, 180, 7000, 350, 1, 0, 0, 0, 2, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 3000, 891, 177, 4, 2, 0,
      "cyl disp fo trig off ign inj flow crank load v0 cadv tpsmin" },
    { 51, 6, 2700, 8, 0, 0, 0, 90, 0, 2, 180, 7000, 350, 1, 0, 0, 0, 2, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 3000, 891, 177, 4, 2, 0,
      "cyl disp fo trig off ign inj flow crank load v0 cadv tpsmin" },
    { 54, 3, 900, 48, 0, 0, 0, 0, 1, 1, 320, 7000, 550, 1, 116, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 87, 82, 0, 3000, 98, 926, 10, 0, 0,
      "cyl disp fo trig ign inj flow v0 vo0 fanon fanoff tpsmin" },
    { 55, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 100000, 0, 1000, 1, 0, 0,
      "cyl disp fo off ign inj v0 fpm" },
    { 56, 4, 2500, 23, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 5, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 136, 792, 3, 0, 0,
      "cyl disp fo trig inj v0 tpsmin" },
    { 62, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 1200, 7000, 550, 5, 180, 0, 1, 10, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 100000, 890, 70, 1, 0, 0,
      "cyl fo trig off ign inj flow v0 vo0 invC map fpm tpsmin" },
    { 63, 12, 5400, 8, 0, 0, 0, 90, 3, 1, 180, 7000, 350, 1, 0, 0, 0, 9, { 0, 0, 0, 0 }, 15, 6, 92, 88, 0, 3000, 113, 846, 15, 2, 0,
      "cyl disp fo trig off ign flow crank load v0 map cadv tpsmin" },
    { 64, 8, 5200, 19, 0, 0, 0, -50, 0, 1, 244, 7000, 550, 0, 0, 0, 0, 4, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 5, 0, 0,
      "cyl disp fo trig off flow load map cltT iatT" },
    { 65, 4, 2000, 8, 0, 0, 0, 90, 1, 1, 200, 7000, 550, 5, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 2, 100000, 880, 129, 1, 0, 0,
      "disp off ign inj v0 fpm tpsmin" },
    { 66, 4, 1645, 38, 0, 0, 0, 80, 0, 1, 248, 7000, 550, 1, 0, 0, 0, 1, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 2940, 124, 919, 1, 0, 0,
      "disp trig off ign flow v0 map fpm tpsmin" },
    { 67, 4, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "cyl fo" },
    { 68, 4, 2295, 8, 0, 0, 0, 109, 1, 1, 196, 7000, 550, 1, 0, 0, 0, 0, { 300, 200, 4650, 2500 }, 6, 6, 92, 88, 0, 3000, 891, 69, 1, 0, 1,
      "cyl disp fo off ign inj flow v0 map tpsmin knock cltT iatT" },
    { 69, 4, 1839, 33, 0, 0, 0, 0, 2, 1, 265, 7200, 400, 3, 98, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 1, 4000, 110, 650, 1, 0, 0,
      "cyl disp fo trig ign inj flow rev crank v0 vo0 dwell fpm tpsmin cltT iatT" },
    { 70, 6, 3300, 49, 1, 0, 0, 114, 1, 1, 250, 6500, 400, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 180, 939, 13, 1, 0,
      "cyl disp fo trig off ign inj flow rev crank load tpsmin" },
    { 72, 6, 4000, 58, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 9, 157, 0, 1, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 9, 0, 0,
      "cyl disp fo trig v0 vo0 invC" },
    { 77, 5, 2500, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 6, 0, 0,
      "cyl disp fo" },
    { 78, 6, 2700, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 27, 0, 0,
      "cyl disp fo" },
    { 79, 6, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 4, 0, 0,
      "cyl fo" },
    { 80, 4, 1800, 3, 0, 0, 0, 0, 2, 1, 254, 7200, 400, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 10, 6, 100, 96, 0, 3000, 100, 650, 1, 0, 0,
      "cyl disp fo trig ign inj flow rev crank map cadv fanon fanoff tpsmin cltT iatT" },
    { 81, 8, 4200, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 26, 0, 0,
      "cyl disp fo" },
    { 82, 4, 1998, 8, 0, 0, 0, 475, 1, 1, 354, 7000, 550, 0, -154, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 80, 75, 1, 3792, 98, 926, 1, 0, 1,
      "disp off ign flow load vo0 fanon fanoff fpm tpsmin knock" },
    { 83, 4, 1839, 33, 0, 0, 0, 0, 2, 1, 256, 7200, 400, 3, 98, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 0, 3000, 100, 650, 1, 0, 0,
      "cyl disp fo trig ign inj flow rev crank v0 vo0 dwell tpsmin cltT iatT" },
    { 84, 4, 2000, 61, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 9, 157, 0, 1, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "cyl disp fo trig v0 vo0 invC" },
    { 86, 4, 1839, 9, 0, 0, 0, 76, 2, 1, 265, 7200, 400, 3, 98, 0, 0, 2, { 0, 0, 0, 0 }, 6, 4, 92, 88, 1, 4000, 110, 650, 1, 0, 0,
      "cyl disp fo trig off ign inj flow rev crank v0 vo0 dwell fpm tpsmin cltT iatT" },
    { 88, 6, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 27, 0, 0,
      "cyl fo" },
    { 89, 8, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 12, 0, 0,
      "cyl fo" },
    { 90, 4, 2400, 46, 0, 0, 0, 303, 1, 1, 310, 7000, 550, 10, -21, 0, 0, 1, { 0, 0, 0, 0 }, 6, 6, 92, 88, 1, 3500, 100, 830, 1, 0, 0,
      "cyl disp fo trig off ign inj flow v0 vo0 map fpm tpsmin" },
    { 91, 4, 2000, 8, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 0, 0, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 1, 0, 0,
      "" },
    { 95, 4, 1998, 8, 0, 0, 0, 475, 1, 1, 629, 7000, 550, 0, -154, 0, 0, 2, { 0, 0, 0, 0 }, 6, 6, 80, 75, 1, 5861, 98, 926, 1, 0, 1,
      "disp off ign flow load vo0 fanon fanoff fpm tpsmin knock" },
    { 98, 8, 5200, 0, 1, 8, 0, 24, 0, 2, 483, 7000, 550, 0, 0, 0, 0, 13, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 5, 0, 0,
      "cyl disp fo trig off ign inj flow map cltT" },
    { 103, 6, 4000, 58, 0, 0, 0, 0, 0, 1, 200, 7000, 550, 9, 157, 0, 1, 2, { 0, 0, 0, 0 }, 6, 6, 92, 88, 0, 3000, 0, 1000, 9, 0, 0,
      "cyl disp fo trig v0 vo0 invC" },
    { 104, 4, 1600, 8, 0, 0, 0, 115, 1, 1, 1214, 7000, 550, 1, 227, 0, 0, 0, { 790, 200, 4000, 1013 }, 6, 6, 92, 88, 2, 100000, 98, 926, 1, 0, 1,
      "cyl disp fo trig off ign inj flow load v0 vo0 map fpm tpsmin knock" }
};

/* vvtMode[1] (what 0) and vvtOffsets[1] (what 1) of the functions that assign them, from the same run */
static int cam2(int id, int what)
{
    static const int v[][3] = { { 16, 17, 0 }, { 47, 5, 0 }, { 55, 5, 0 }, { 56, 5, 0 }, { 67, 5, 0 },
                                { 82, 0, 335 }, { 90, 16, 183 }, { 95, 0, 335 }, { 104, 1, 50 } };
    unsigned i;

    for (i = 0; i < sizeof(v) / sizeof(v[0]); i++)
        if (v[i][0] == id)
            return v[i][1 + what];
    return 0;
}

static ce_cfg c;
/* every stored page of a tune: settings 1 and 2, the second tables */
#define ALL_PAGES (CE_PAGE_SIZE + CE_PAGE2_SIZE + CE_P4_RECORD_SIZE)
static unsigned char mixpage[ALL_PAGES];

static void encode_all(const ce_cfg *t, unsigned char *out)
{
    memset(out, 0, ALL_PAGES);
    ce_cfg_encode(t, out);
    ce_cfg2_encode(t, out + CE_PAGE_SIZE);
    ce_cfg4_encode(t, out + CE_PAGE_SIZE + CE_PAGE2_SIZE);
}

static void board_none(ce_cfg *b)
{
    (void)b;
}

/* a board that forces a thermistor pull-up (rusEFI's custom_board_ConfigOverrides): 0 = none */
static int fresh_pu(int id, p_u32 pu)
{
    ce_cfg_defaults(&c);
    return ce_etype_apply(&c, id, board_none, pu, 0);
}

static int fresh(int id)
{
    return fresh_pu(id, 0);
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
    /* VVT_MAP_V_TWIN (13, Harley) is the MAP signal: no cam input */
    EQ(c.vvt_cam_mode1, x->v0);
    EQ(c.vvt_cam_in1, x->v0 == 13 ? 0 : x->v0 != 0);
    EQ(c.vvt_cam_off1, x->vo0 * 10);
    EQ(c.vvt_cam_mode2, cam2(x->id, 0));
    EQ(c.vvt_cam_in2, x->v0 != 0 && cam2(x->id, 0) != 0 && CE_BOARD_CAM_INPUTS >= 2);
    EQ(c.vvt_cam_off2, cam2(x->id, 1) * 10);
    EQ(c.vvt_cam_off3, x->id == 72 || x->id == 103 ? -2030 : 0);     /* vvtOffsets[2], Nissan VQ */
    EQ(c.vvt_cam_sync, x->id == 90);      /* engineSyncCam SC_Exhaust_First, Honda K */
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
        EQ(c.fps_ref, x->fref);
        EQ(c.fps_rail, x->fref);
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

/* the voltage a curve gives at a table temperature t10 (0.1 C) for resistance r with pull-up rb,
   against the tune's table (exact at a table point, 2 mV for the rounding of the table) */
static void check_curve_point(const p_s16 *mv, const p_s16 *t, int t10, long r, long rb)
{
    long e = (5000L * r + (r + rb) / 2) / (r + rb);
    int i;

    for (i = 0; i < 16; i++) {
        if (t[i] == t10) {
            CHECK(mv[i] >= e - 2 && mv[i] <= e + 2);
            return;
        }
    }
    CHECK(0);                             /* not a table temperature: a bad test row */
}

/* a preset's thermistor curve: rusEFI's own points (the source line in ce_etype.c); only the
   points that are table temperatures (150 130 115 100 90 .. 10 0 -20 -40 C) are asserted */
typedef struct {
    int id;
    int n;                    /* points to check */
    int t[3];                 /* C */
    long r[3];                /* ohm */
    int in;                   /* the IAT's points, if it has its own curve (0 = as the CLT) */
    int it[3];
    long ir[3];
    int iat;                  /* the IAT gets a curve */
    long own;                 /* the preset's own pull-up (0 = it leaves it to the board) */
} curve;

static void check_curve(const curve *k, long pu)
{
    int i;
    int ni = k->in ? k->in : k->n;

    for (i = 0; i < k->n; i++)
        check_curve_point(c.clt_mv, c.clt_t, k->t[i] * 10, k->r[i], pu);
    for (i = 1; i < 16; i++)
        CHECK(c.clt_mv[i] > c.clt_mv[i - 1] && c.clt_t[i] < c.clt_t[i - 1]);
    if (k->iat) {
        for (i = 0; i < ni; i++) {
            if (k->in)
                check_curve_point(c.iat_mv, c.iat_t, k->it[i] * 10, k->ir[i], pu);
            else
                check_curve_point(c.iat_mv, c.iat_t, k->t[i] * 10, k->r[i], pu);
        }
        for (i = 1; i < 16; i++)
            CHECK(c.iat_mv[i] > c.iat_mv[i - 1] && c.iat_t[i] < c.iat_t[i - 1]);
    }
}

/* the loaded front end of miata-ecus (2302 ohm behind 4262 mV): vth * R / (R + pu) */
static void test_etype_thevenin(void)
{
    p_s16 lim[16];

    ce_cfg_defaults(&c);
    CHECK(ce_etype_apply(&c, 10, board_none, 2302, 4262));
    EQ(c.clt_mv[14], 3730);   /* -20 C, 16150 ohm */
    EQ(c.clt_mv[9], 1420);    /* 40 C, 1150 ohm */
    EQ(c.clt_mv[5], 534);     /* 80 C, 330 ohm */
    /* out-of-range sources are clamped to 80000 ohm and 5000 mV, not wrapped */
    CHECK(ce_etype_apply(&c, 10, board_none, 80000UL, 5000UL));
    memcpy(lim, c.clt_mv, sizeof(lim));
    EQ(lim[9], 71);           /* 1150 ohm behind 80000: 5000 * 1150 / 81150 */
    CHECK(ce_etype_apply(&c, 10, board_none, 4000000000UL, 60000UL));
    CHECK(memcmp(lim, c.clt_mv, sizeof(lim)) == 0);
    EQ(c.clt_bias_resistor, 80000);
    EQ(c.iat_bias_resistor, 80000);
}

static void test_etype_ntc(void)
{
    static const curve cv[] = {
        /* Miata NA family: -20/40/80 C = 16150/1150/330 ohm, 2700 ohm */
        { 10, 3, { -20, 40, 80 }, { 16150L, 1150L, 330L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 2700L },
        { 34, 3, { -20, 40, 80 }, { 16150L, 1150L, 330L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 2700L },
        { 41, 3, { -20, 40, 80 }, { 16150L, 1150L, 330L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 2700L },
        { 80, 3, { -20, 40, 80 }, { 16150L, 1150L, 330L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 2700L },
        /* Neon 1995, CLT only: 0/30/100 C = 32500/7550/700 ohm */
        { 2, 3, { 0, 30, 100 }, { 32500L, 7550L, 700L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 0, 2700L },
        /* Ford inline 6: -10/60/120 C = 160310/7700/1180 ohm (only 60 C is a table point) */
        { 7, 1, { 60, 0, 0 }, { 7700L, 0L, 0L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 2700L },
        /* Toyota JZ: -20/40/120 C = 15000/1200/200 ohm */
        { 44, 2, { -20, 40, 0 }, { 15000L, 1200L, 0L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 2700L },
        /* setDodgeSensor: -40/30/120 C = 336660/7550/390 ohm */
        { 46, 2, { -40, 30, 0 }, { 336660L, 7550L, 0L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 10000L },
        { 64, 2, { -40, 30, 0 }, { 336660L, 7550L, 0L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 2700L },
        /* setGmCltSensor: -40/40/130 C = 100000/1459/70 ohm, CLT only, the pull-up is the board's */
        { 5, 3, { -40, 40, 130 }, { 100000L, 1459L, 70L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 0, 0L },
        { 27, 3, { -40, 40, 130 }, { 100000L, 1459L, 70L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 0, 0L },
        { 98, 3, { -40, 40, 130 }, { 100000L, 1459L, 70L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 0, 0L },
        /* setAtSensor (M111, Hellen Mercedes): CLT 0/30/50 C = 5750/1750/750 ohm,
           IAT 0/22/100 C = 7400/2180/180 ohm; the pull-up is the board's */
        { 36, 3, { 0, 30, 50 }, { 5750L, 1750L, 750L }, 2, { 0, 100, 0 }, { 7400L, 180L, 0L }, 1, 0L },
        { 68, 3, { 0, 30, 50 }, { 5750L, 1750L, 750L }, 2, { 0, 100, 0 }, { 7400L, 180L, 0L }, 1, 0L },
        /* setCommonNTCSensorParameters (Miata NB): -20/23.8889/120 C = 18000/2100/100 ohm (only
           -20 C is a table point); the pull-up is the board's */
        { 69, 1, { -20, 0, 0 }, { 18000L, 0L, 0L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 0L },
        { 83, 1, { -20, 0, 0 }, { 18000L, 0L, 0L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 0L },
        { 86, 1, { -20, 0, 0 }, { 18000L, 0L, 0L }, 0, { 0, 0, 0 }, { 0, 0, 0 }, 1, 0L }
    };
    /* the NA curve in full, from an independent Steinhart-Hart fit through rusEFI's three
       points, at the two pull-ups of rusEFI's boards: the voltage at the pin, 150 C .. -40 C */
    static const int na_4700[16] = { 69, 103, 142, 200, 255, 328, 427, 560, 740, 983, 1303, 1713, 2211, 2773,
                                     3873, 4597 };
    static const int na_2700[16] = { 120, 177, 242, 338, 427, 545, 699, 900, 1162, 1494, 1901, 2378, 2899,
                                     3421, 4284, 4760 };
    /* setDodgeSensor at 4700 / 10000 ohm */
    static const int dg_4700[16] = { 195, 304, 431, 622, 799, 1027, 1317, 1675, 2101, 2580, 3082, 3566, 3993,
                                     4336, 4760, 4931 };
    static const int dg_10k[16] = { 94, 147, 213, 313, 410, 542, 719, 957, 1270, 1669, 2151, 2695, 3254, 3771,
                                    4515, 4856 };
    static ce_cfg d;
    int i, k, pu;

    ce_cfg_defaults(&d);
    for (k = 0; k < (int)(sizeof(cv) / sizeof(cv[0])); k++) {
        static const p_u32 boards[3] = { 0UL, 4700UL, 2700UL };

        /* a board that forces no pull-up: the preset's own, else 2700; a Hellen board 4700; a
           hellen88bmw/Proteus 2700 */
        for (pu = 0; pu < 3; pu++) {
            long want = boards[pu] ? (long)boards[pu] : (cv[k].own ? cv[k].own : 2700L);

            CHECK(fresh_pu(cv[k].id, boards[pu]));
            check_curve(&cv[k], want);
            if (!cv[k].iat) {             /* DODGE_NEON_1995 and the GM CLT set the CLT only */
                for (i = 0; i < 16; i++) {
                    EQ(c.iat_mv[i], d.iat_mv[i]);
                    EQ(c.iat_t[i], d.iat_t[i]);
                }
            }
        }
    }
    /* the curve is computed with the board's pull-up, not the preset's: NA6 (34) on a 4700 ohm
       board reads a 40 C sensor (1150 ohm) as 983 mV, and the 2700 table would say 1494 */
    CHECK(fresh_pu(34, 4700u));
    for (i = 0; i < 16; i++)
        EQ(c.clt_mv[i], na_4700[i]);
    EQ(c.clt_mv[9], 983);
    CHECK(fresh_pu(34, 2700u));
    for (i = 0; i < 16; i++)
        EQ(c.clt_mv[i], na_2700[i]);
    CHECK(fresh_pu(34, 0u));              /* Frankenso: the NA's own 2700 */
    for (i = 0; i < 16; i++)
        EQ(c.iat_mv[i], na_2700[i]);
    /* setDodgeSensor: 10000 ohm of its own on a board that forces none, the board's otherwise */
    CHECK(fresh_pu(46, 0u));
    for (i = 0; i < 16; i++)
        EQ(c.clt_mv[i], dg_10k[i]);
    CHECK(fresh_pu(46, 4700u));
    for (i = 0; i < 16; i++)
        EQ(c.clt_mv[i], dg_4700[i]);
    /* types that name no curve leave the board's tables alone (68's curves are not the board's:
       see above; 22 sets none) */
    CHECK(fresh_pu(22, 4700u));
    for (i = 0; i < 16; i++) {
        EQ(c.clt_mv[i], d.clt_mv[i]);
        EQ(c.iat_mv[i], d.iat_mv[i]);
    }
}

/* ---- the set of fields a preset assigns, against rusEFI's own poison harness ---- */

static int pz;                            /* which poison */
static const p_u8 pz_fo[2][12] = { { 1, 5, 3, 6, 2, 4, 0, 0, 0, 0, 0, 0 },
                                   { 1, 8, 4, 3, 6, 5, 7, 2, 0, 0, 0, 0 } };

/* a board that fills every field a preset can touch with a poison value (the harness of
   rusEFI does the same between setDefaultEngineConfiguration and applyEngineType) */
static void brd_poison(ce_cfg *b)
{
    int j;

    b->cylinders = pz ? 8 : 6;
    b->displacement_cc = pz ? 5500 : 3300;
    memcpy(b->firing_order, pz_fo[pz], sizeof(b->firing_order));
    b->trigger_type = CE_TRIG_RUSEFI;
    b->trig_rusefi = pz ? 4 : 3;
    b->trig_rf_cam = pz ? 0 : 1;
    b->trig_rf_teeth = pz ? 66 : 77;
    b->trig_rf_skip = pz ? 5 : 7;
    b->trigger_offset = pz ? -775 : 1235;
    b->ign_mode = pz ? CE_IGN_WASTED : CE_IGN_COP;
    b->inj_mode = pz ? CE_INJ_SIMUL : CE_INJ_BATCH;
    b->inj_flow = pz ? 222 : 111;
    b->rev_limit = pz ? 8002 : 9001;
    b->crank_rpm = pz ? 2345 : 1234;
    b->load_mode = pz ? CE_LOAD_MAF : CE_LOAD_ALPHAN;
    b->vvt_cam_mode1 = pz ? 4 : 3;
    b->vvt_cam_in1 = pz ? 0 : 1;
    b->vvt_cam_off1 = pz ? 220 : 110;
    b->trigger_invert = pz ? 0 : 1;
    b->vvt_cam_inv = pz ? 0 : 1;
    b->map_v0 = pz ? 123 : 321;
    b->map_p0 = pz ? 222 : 111;
    b->map_v1 = pz ? 4400 : 3300;
    b->map_p1 = pz ? 2220 : 1110;
    b->crank_advance = pz ? -50 : 170;
    b->crank_dwell = pz ? 2000 : 3000;
    b->fan_on = pz ? 2200 : 1100;
    b->fan_off = pz ? 2100 : 1000;
    b->fps_comp = pz ? 0 : 2;
    b->fps_ref = pz ? 2020 : 1010;
    b->fps_rail = pz ? 2030 : 1020;
    b->tps_v0 = pz ? 222 : 111;
    b->tps_v1 = pz ? 4444 : 3333;
    b->knock_on = 0;
    for (j = 0; j < 16; j++) {
        b->clt_mv[j] = (p_s16)((pz ? 3000 : 1000) + j);
        b->iat_mv[j] = (p_s16)((pz ? 3500 : 1500) + j);
    }
}

/* the order lists 1..n once each */
static int fo_fits_(const p_u8 *fo, int n)
{
    int i, seen = 0;

    for (i = 0; i < n; i++) {
        if (fo[i] < 1 || fo[i] > n || (seen & (1 << fo[i])) != 0)
            return 0;
        seen |= 1 << fo[i];
    }
    return 1;
}

static const p_u8 fo_base_[4] = { 1, 3, 4, 2 };

/* a word of the harness's field list */
static int has(const char *set, const char *w)
{
    size_t n = strlen(w);
    const char *p = set;

    while ((p = strstr(p, w)) != 0) {
        if ((p == set || p[-1] == ' ') && (p[n] == ' ' || p[n] == '\0'))
            return 1;
        p += n;
    }
    return 0;
}

/* every preset over the poison board: the fields rusEFI's function assigns hold rusEFI's value
   (the rx row), every other field is still the poison */
static void check_set(const xr *x, int which)
{
    const char *s = x->set;
    int m[4], e, a, fo[12], n, k;

    pz = which;
    CHECK(ce_etype_apply(&c, x->id, brd_poison, 0, 0));
    if (has(s, "cyl"))
        EQ(c.cylinders, x->cyl);
    else
        EQ(c.cylinders, pz ? 8 : 6);
    if (has(s, "disp"))
        EQ(c.displacement_cc, x->id == 8 ? 100 : x->cc);
    else
        EQ(c.displacement_cc, pz ? 5500 : 3300);
    if (has(s, "fo")) {
        n = fo_expect(x->fo, fo);
        for (k = 0; k < n; k++)
            EQ(c.firing_order[k], fo[k]);
        for (k = n; k < 12; k++)
            EQ(c.firing_order[k], 0);
    } else if (has(s, "cyl") && !fo_fits_(pz_fo[pz], x->cyl)) {
        /* cefi: the board's order does not fit the row's cylinder count: the row's order (46: 1-3-4-2, ce_etype.c) */
        for (k = 0; k < 12; k++)
            EQ(c.firing_order[k], k < x->cyl ? fo_base_[k] : 0);
    } else {
        for (k = 0; k < 12; k++)
            EQ(c.firing_order[k], pz_fo[pz][k]);
    }
    if (has(s, "trig")) {
        EQ(c.trig_rusefi, x->trig);
        EQ(c.trig_rf_cam, x->cam);
        EQ(c.trig_rf_teeth, x->teeth);
        EQ(c.trig_rf_skip, x->skip);
    } else {
        EQ(c.trig_rusefi, pz ? 4 : 3);
        EQ(c.trig_rf_cam, pz ? 0 : 1);
        EQ(c.trig_rf_teeth, pz ? 66 : 77);
        EQ(c.trig_rf_skip, pz ? 5 : 7);
    }
    if (has(s, "off"))
        EQ(c.trigger_offset, -x->off * 10);
    else
        EQ(c.trigger_offset, pz ? -775 : 1235);
    if (has(s, "ign")) {
        e = x->ign == 3 ? CE_IGN_WASTED : (x->ign == 2 ? CE_IGN_WASTED : (x->ign == 1 ? CE_IGN_COP : CE_IGN_SINGLE));
        if (x->id == 5 || x->id == 27)    /* the uaEFI branch of setGmLs4 (see ce_etype.c) */
            e = CE_IGN_WASTED;
        EQ(c.ign_mode, e);
    } else {
        EQ(c.ign_mode, pz ? CE_IGN_WASTED : CE_IGN_COP);
    }
    if (has(s, "inj"))
        EQ(c.inj_mode, x->inj == 1 ? CE_INJ_SEQ : (x->inj == 2 ? CE_INJ_BATCH : CE_INJ_SIMUL));
    else
        EQ(c.inj_mode, pz ? CE_INJ_SIMUL : CE_INJ_BATCH);
    if (has(s, "flow"))
        EQ(c.inj_flow, x->flow);
    else
        EQ(c.inj_flow, pz ? 222 : 111);
    if (has(s, "rev"))
        EQ(c.rev_limit, x->rev);
    else
        EQ(c.rev_limit, pz ? 8002 : 9001);
    if (has(s, "crank"))
        EQ(c.crank_rpm, x->id == 8 ? 1000 : x->crank);
    else
        EQ(c.crank_rpm, pz ? 2345 : 1234);
    if (has(s, "load"))
        EQ(c.load_mode, x->load == 0 ? CE_LOAD_SD : (x->load == 1 ? CE_LOAD_MAF : CE_LOAD_ALPHAN));
    else
        EQ(c.load_mode, pz ? CE_LOAD_MAF : CE_LOAD_ALPHAN);
    if (has(s, "v0")) {
        EQ(c.vvt_cam_mode1, x->v0);
        /* cefi: input 1 is the cam channel, not connected under a trigger that uses it (ce_etype_fit_cams) */
        EQ(c.vvt_cam_in1, x->v0 == 13 || ce_etype_tt_second(c.trig_rusefi) ? 0 : 1);
    } else {
        EQ(c.vvt_cam_mode1, pz ? 4 : 3);
        /* the same, and none on a two-stroke (Sachs) */
        EQ(c.vvt_cam_in1, pz || ce_etype_tt_second(c.trig_rusefi) || CE_B(&c, twoStroke) ? 0 : 1);
    }
    if (has(s, "vo0"))
        EQ(c.vvt_cam_off1, x->vo0 * 10);
    else
        EQ(c.vvt_cam_off1, pz ? 220 : 110);
    if (has(s, "invP")) {
        a = (x->id == 5 || x->id == 27) ? 1 : x->invp;
        EQ(c.trigger_invert, a);
    } else {
        EQ(c.trigger_invert, pz ? 0 : 1);
    }
    if (has(s, "invC"))
        EQ(c.vvt_cam_inv, x->invc);
    else
        EQ(c.vvt_cam_inv, pz ? 0 : 1);
    if (has(s, "map") && map_expect(x, m)) {
        EQ(c.map_v0, m[0]);
        EQ(c.map_p0, m[1]);
        EQ(c.map_v1, m[2]);
        EQ(c.map_p1, m[3]);
    } else {                              /* not named, or a sensor cefi cannot hold */
        EQ(c.map_v0, pz ? 123 : 321);
        EQ(c.map_p0, pz ? 222 : 111);
        EQ(c.map_v1, pz ? 4400 : 3300);
        EQ(c.map_p1, pz ? 2220 : 1110);
    }
    if (has(s, "cadv") && x->cadv >= -10 && x->cadv <= 30)
        EQ(c.crank_advance, x->cadv * 10);
    else
        EQ(c.crank_advance, pz ? -50 : 170);
    if (has(s, "dwell"))
        EQ(c.crank_dwell, x->dwell * 1000);
    else
        EQ(c.crank_dwell, pz ? 2000 : 3000);
    if (has(s, "fanon"))
        EQ(c.fan_on, x->fanon * 10);
    else
        EQ(c.fan_on, pz ? 2200 : 1100);
    if (has(s, "fanoff"))
        EQ(c.fan_off, x->fanoff * 10);
    else
        EQ(c.fan_off, pz ? 2100 : 1000);
    if (has(s, "fpm") && x->fpm == 1) {   /* a fixed rail pressure; GDI (2) is not mapped */
        EQ(c.fps_comp, 1);
        EQ(c.fps_ref, x->fref);
        EQ(c.fps_rail, x->fref);
    } else {
        EQ(c.fps_comp, pz ? 0 : 2);
        EQ(c.fps_ref, pz ? 2020 : 1010);
        EQ(c.fps_rail, pz ? 2030 : 1020);
    }
    if (has(s, "tpsmin")) {
        EQ(c.tps_v0, x->tmin * 5);
        EQ(c.tps_v1, x->tmax * 5);
    } else {
        EQ(c.tps_v0, pz ? 222 : 111);
        EQ(c.tps_v1, pz ? 4444 : 3333);
    }
    EQ(c.knock_on, has(s, "knock") ? 1 : 0);
    /* the thermistor tables: replaced where the function names a curve (see test_etype_ntc for
       the values), otherwise the board's */
    if (has(s, "cltT"))
        CHECK(c.clt_mv[0] != (pz ? 3000 : 1000) && c.clt_mv[15] != (pz ? 3015 : 1015));
    else
        CHECK(c.clt_mv[0] == (pz ? 3000 : 1000) && c.clt_mv[15] == (pz ? 3015 : 1015));
    if (has(s, "iatT"))
        CHECK(c.iat_mv[0] != (pz ? 3500 : 1500) && c.iat_mv[15] != (pz ? 3515 : 1515));
    else
        CHECK(c.iat_mv[0] == (pz ? 3500 : 1500) && c.iat_mv[15] == (pz ? 3515 : 1515));
}

static void test_etype_set(void)
{
    int i;

    for (i = 0; i < (int)(sizeof(rx) / sizeof(rx[0])); i++) {
        check_set(&rx[i], 0);
        check_set(&rx[i], 1);
    }
}

/* hellen121vag's trigger side: offset 93 and vvtMode[0] Bosch quick start on a cam input */
static void brd_vag_cam(ce_cfg *b)
{
    b->trigger_offset = -930;
    b->vvt_cam_mode1 = 5;
    b->vvt_cam_in1 = 1;
}

/* a board whose tune differs from rusEFI's base in the fields that the old "value equals the
   base means not set" rule got wrong: coils, alpha-N, the fan, a 6.2 L V8 */
static void brd_cop_alpha(ce_cfg *b)
{
    b->ign_mode = CE_IGN_COP;
    b->load_mode = CE_LOAD_ALPHAN;
    b->fan_on = 850;
    b->fan_off = 810;
    b->cylinders = 8;
    b->displacement_cc = 6200;
    b->rev_limit = 6000;
    b->inj_mode = CE_INJ_BATCH;
    b->inj_flow = 400;
}

static void test_etype_explicit(void)
{
    int i;

    /* rusEFI functions that assign a value equal to the base are explicit assignments and win over
       the board: IM_ONE_COIL (honda_obd1.cpp:16, ford_aspire.cpp:24, vw.cpp:47,
       bmw_m73_mre.cpp:80, so types 66, 3, 32, 50, 51, 31), LM_SPEED_DENSITY (setFrankensoConfiguration,
       setVwAba, setMazdaMiataNC, set201xHyundai ...: types 0, 20, 32, 82, ...) */
    for (i = 0; i < (int)(sizeof(rx) / sizeof(rx[0])); i++) {
        const xr *x = &rx[i];

        if (has(x->set, "ign") && x->ign == 0 && x->id != 5 && x->id != 27) {
            CHECK(ce_etype_apply(&c, x->id, brd_cop_alpha, 0, 0));
            EQ(c.ign_mode, CE_IGN_SINGLE);
        }
        if (has(x->set, "load") && x->load == 0) {
            CHECK(ce_etype_apply(&c, x->id, brd_cop_alpha, 0, 0));
            EQ(c.load_mode, CE_LOAD_SD);
        }
    }
    CHECK(ce_etype_apply(&c, 66, brd_cop_alpha, 0, 0));   /* HONDA_OBD1 on a coil-on-plug board */
    EQ(c.ign_mode, CE_IGN_SINGLE);
    CHECK(ce_etype_apply(&c, 3, brd_cop_alpha, 0, 0));
    EQ(c.ign_mode, CE_IGN_SINGLE);
    CHECK(ce_etype_apply(&c, 20, brd_cop_alpha, 0, 0));   /* the NC on an alpha-N board */
    EQ(c.load_mode, CE_LOAD_SD);
    CHECK(ce_etype_apply(&c, 32, brd_cop_alpha, 0, 0));
    EQ(c.load_mode, CE_LOAD_SD);
    EQ(c.ign_mode, CE_IGN_SINGLE);
    /* the Neon 2003 sets fanOnTemperature 92 as well as the off temperature 89 */
    CHECK(ce_etype_apply(&c, 46, brd_cop_alpha, 0, 0));
    EQ(c.fan_on, 920);
    EQ(c.fan_off, 890);
    /* a type that sets none of these keeps the board's */
    CHECK(ce_etype_apply(&c, 91, brd_cop_alpha, 0, 0));
    EQ(c.ign_mode, CE_IGN_COP);
    EQ(c.load_mode, CE_LOAD_ALPHAN);
    EQ(c.fan_on, 850);
    EQ(c.fan_off, 810);
    /* ... and its geometry: an empty function (HONDA_OBD2A) leaves the board's V8 alone, and a
       function that sets only the cylinders and firing order (VAG V6) keeps its displacement */
    EQ(c.cylinders, 8);
    EQ(c.displacement_cc, 6200);
    EQ(c.rev_limit, 6000);
    EQ(c.inj_flow, 400);
    EQ(c.inj_mode, CE_INJ_BATCH);
    CHECK(ce_etype_apply(&c, 79, brd_cop_alpha, 0, 0));   /* setHellen121Vag_vr6_cyl: 6 cyl, 1-5-3-6-2-4 */
    EQ(c.cylinders, 6);
    EQ(c.displacement_cc, 6200);
    EQ(c.firing_order[1], 5);
    /* the trigger and the cam of a type that sets neither are the base's */
    CHECK(ce_etype_apply(&c, 91, brd_cop_alpha, 0, 0));
    EQ(c.trig_rusefi, CE_TT_TOOTHED_WHEEL_60_2);
    EQ(c.trigger_offset, 0);
    EQ(c.vvt_cam_mode1, 0);
    /* the type without a row: rusEFI applies nothing for HELLEN_121_VAG_4_CYL (71) */
    CHECK(!ce_etype_apply(&c, 71, brd_cop_alpha, 0, 0));
    CHECK(ce_etype_norow_name(71) != 0);
    /* 31 UNUSED31 is the M73 MRE function in rusEFI's unit-test build: as 50 */
    CHECK(ce_etype_name(31) != 0 && ce_etype_norow_name(31) == 0);
    CHECK(fresh(31));
    EQ(c.cylinders, 6);
    EQ(c.crank_rpm, 350);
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
    CHECK(ce_etype_apply(&c, 22, brd_cb, 4700, 0));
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
       thermistor curve (setDodgeSensor's three points) runs with the board's 4700 ohm pull-up,
       not the preset's 10000: rusEFI's board forces the pull-up after the load */
    CHECK(ce_etype_apply(&c, 46, brd_cb, 4700, 0));
    EQ(c.map_v0, 400);
    EQ(c.map_p1, 1000);
    EQ(c.tps_v0, 625);
    EQ(c.tps_v1, 3125);
    EQ(c.clt_mv[0], 195);
    EQ(c.iat_mv[15], 4931);
    EQ(c.inj_pin[0], 20);
    /* GM LS (5): TPS 880/129 counts; MAP GM 1 bar; setGmCltSensor's CLT curve (4700 ohm), the IAT
       stays the board's */
    CHECK(ce_etype_apply(&c, 5, brd_cb, 4700, 0));
    EQ(c.map_v1, 5000);
    EQ(c.tps_v0, 4400);
    EQ(c.clt_mv[15], 4776);
    EQ(c.iat_mv[15], 4649);
    /* the NA family: its curve through the board's 4700 ohm, as rusEFI's forced pull-up does
       (a 40 C sensor, 1150 ohm, is 983 mV; the 2700 ohm table of the preset would say 1494) */
    CHECK(ce_etype_apply(&c, 34, brd_cb, 4700, 0));
    EQ(c.clt_mv[0], 69);
    EQ(c.clt_mv[9], 983);
    EQ(c.clt_mv[15], 4597);
    /* injector flow: a type that keeps rusEFI's 200 keeps the board's flow */
    brd_flow = 296;
    CHECK(ce_etype_apply(&c, 22, brd_cb, 4700, 0));
    EQ(c.inj_flow, 296);
    CHECK(ce_etype_apply(&c, 69, brd_cb, 4700, 0));
    EQ(c.inj_flow, 265);

    /* rusEFI's order: base engine, board, preset. What the board set among knock, fan,
       rail compensation and cranking stays under an engine type that does not set it (the
       Proteus knock, the Hellen 121 Nissan cranking rpm), and the base engine does not
       overwrite the board */
    brd_flow = 0;
    brd_knock = 1;
    brd_crank = 400;
    CHECK(ce_etype_apply(&c, 22, brd_cb, 4700, 0));
    EQ(c.knock_on, 1);
    EQ(c.fan_on, 850);
    EQ(c.fan_off, 810);
    EQ(c.fps_comp, 1);
    EQ(c.fps_ref, 3000);
    EQ(c.crank_rpm, 400);
    CHECK(ce_etype_apply(&c, 13, brd_cb, 4700, 0));
    EQ(c.knock_on, 1);
    EQ(c.crank_rpm, 400);
    CHECK(ce_etype_apply(&c, 34, brd_cb, 4700, 0));      /* a type that names its cranking rpm (400) */
    EQ(c.knock_on, 1);
    EQ(c.crank_rpm, 400);
    CHECK(ce_etype_apply(&c, 50, brd_cb, 4700, 0));      /* BMW M73 MRE: cranking 350, own value wins */
    EQ(c.crank_rpm, 350);
    EQ(c.knock_on, 1);
    CHECK(ce_etype_apply(&c, 46, brd_cb, 4700, 0));      /* sets fanOn 92 and fanOff 89: both its own */
    EQ(c.fan_on, 920);
    EQ(c.fan_off, 890);
    EQ(c.knock_on, 1);
    CHECK(ce_etype_apply(&c, 82, brd_cb, 4700, 0));      /* sets knock, a rail pressure and a fan: its own */
    EQ(c.fps_ref, 3792);
    EQ(c.fan_on, 800);
    brd_knock = 0;
    brd_crank = 0;
    CHECK(ce_etype_apply(&c, 22, brd_cb, 4700, 0));      /* nothing set by the board: the base engine */
    EQ(c.knock_on, 0);
    EQ(c.fan_on, 920);
    EQ(c.fps_comp, 0);
    EQ(c.crank_rpm, 550);
    EQ(c.load_mode, CE_LOAD_SD);
    EQ(c.ign_mode, CE_IGN_WASTED);              /* BMW M52 sets wasted spark */

    /* the year presets (CE_CMD_PRESET, the ce_cfg_load fallback) keep the board's calibration too */
    CHECK(ce_etype_apply(&c, 22, brd_cb, 4700, 0));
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
    /* the year preset button resets the knock enable as it always did (a board's tune sets it
       again after the preset) */
    brd_knock = 1;
    CHECK(ce_etype_apply(&c, 22, brd_cb, 4700, 0));
    EQ(c.knock_on, 1);
    CHECK(ce_cfg_preset(&c, CE_PRESET_NA6));
    EQ(c.knock_on, 0);
    brd_knock = 0;

    /* the tune survives its pages: encode, decode, same */
    {
        static unsigned char again[ALL_PAGES];
        static ce_cfg d;
        const char *why;
        int k;

        CHECK(ce_etype_apply(&c, 34, brd_cb, 4700, 0));
        CHECK(ce_cfg_check(&c) == 0);
        encode_all(&c, mixpage);
        memset(&d, 0, sizeof(d));
        ce_cfg_decode(&d, mixpage);
        ce_cfg2_decode(&d, mixpage + CE_PAGE_SIZE);
        ce_cfg4_decode(&d, mixpage + CE_PAGE_SIZE + CE_PAGE2_SIZE);
        why = ce_cfg_check(&d);
        if (why)
            printf("  decoded tune refused: %s\n", why);
        CHECK(why == 0);
        encode_all(&d, again);
        k = memcmp(mixpage, again, sizeof(again));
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
            CHECK(!ce_etype_apply(&d, id, 0, 0, 0));
        } else {
            CHECK(ce_etype_fn(id) != 0);
        }
    }
    for (n = 0; n < ce_etype_norow_count(); n++)
        CHECK(ce_etype_norow_id(n) >= 0 && ce_etype_norow_id(n) <= 105);
    CHECK(ce_etype_norow_count() + ce_etype_count() == 106);
}

/* the cam inputs a preset's engine can use (ce_etype_fit_cams). The list of trigger types with a second wheel is the shape
   builder's (needSecondTriggerInput): with cam input 1 connected, the trigger check refuses exactly those. Then the rules
   on a board whose tune connects all four inputs (hellen-alphax-8chan), on one with one input, and the GM e67's V8 under
   the Neon 2003 (cylinders without a firing order). Every board's presets are run by BOARD_CHECK (board_check.h). */
static void brd_four_cams(ce_cfg *b)
{
    b->vvt_cam_mode1 = 1;
    b->vvt_cam_mode2 = 1;
    b->vvt_cam_in1 = 1;
    b->vvt_cam_in2 = 1;
    b->vvt_cam_in3 = 1;
    b->vvt_cam_in4 = 1;
}

static void brd_v8(ce_cfg *b)
{
    static const p_u8 fo[8] = { 1, 8, 7, 2, 6, 5, 4, 3 };

    b->cylinders = 8;
    memcpy(b->firing_order, fo, sizeof(fo));
}

static void test_etype_cams(void)
{
    static ce_trigchk_scratch scr;
    ce_tcam_cfg k;
    int t;

    for (t = 0; t < CE_TT_COUNT; t++) {
        const char *e;

        memset(&k, 0, sizeof(k));
        k.present[0] = 1;
        k.mode[0] = 1;
        e = ce_trigrf_check(t, 0, 60, 2, 0, &k, &scr);
        EQ(e != 0 && strstr(e, "cam channel itself") != 0, ce_etype_tt_second(t));
    }
    /* NA6 (TT_MAZDA_MIATA_NA, two wheels): the cam channel is the trigger's, the other cams have no sync cam left */
    CHECK(ce_etype_apply(&c, 34, brd_four_cams, 0, 0));
    EQ(c.vvt_cam_in1 + c.vvt_cam_in2 + c.vvt_cam_in3 + c.vvt_cam_in4, 0);
    CHECK(ce_cfg_check(&c) == 0);
    /* a one-wheel trigger keeps them (60-2, the base: type 40 BMW M73 sets no cam) */
    CHECK(ce_etype_apply(&c, 40, brd_four_cams, 0, 0));
    EQ(c.vvt_cam_in1 + c.vvt_cam_in2 + c.vvt_cam_in3 + c.vvt_cam_in4, 4);
    /* Harley: the MAP is the first cam, inputs 2-4 cannot run without the sync cam */
    CHECK(ce_etype_apply(&c, 6, brd_four_cams, 0, 0));
    EQ(c.vvt_cam_mode1, 13);
    EQ(c.vvt_cam_in1 + c.vvt_cam_in2 + c.vvt_cam_in3 + c.vvt_cam_in4, 0);
    CHECK(ce_cfg_check(&c) == 0);
    /* Sachs: a two-stroke has no cam input */
    CHECK(ce_etype_apply(&c, 29, brd_four_cams, 0, 0));
    CHECK(CE_B(&c, twoStroke));
    EQ(c.vvt_cam_in1 + c.vvt_cam_in2 + c.vvt_cam_in3 + c.vvt_cam_in4, 0);
    /* the inputs past the board's go; Honda K on one input keeps its intake cam and is refused (exhaust sync) */
    CHECK(ce_etype_apply(&c, 90, brd_four_cams, 0, 0));
    ce_etype_fit_cams(&c, 1);
    EQ(c.vvt_cam_in1, 1);
    EQ(c.vvt_cam_in2 + c.vvt_cam_in3 + c.vvt_cam_in4, 0);
    CHECK(ce_cfg_check(&c) != 0);
    ce_etype_fit_cams(&c, 1);             /* fitting again changes nothing */
    EQ(c.vvt_cam_in1, 1);
    EQ(c.vvt_cam_in2, 0);
    /* on two inputs both cams stay: the preset's tune (the fit of ce_etype_preset with 4) fitted to 2 */
    CHECK(ce_etype_apply(&c, 90, brd_four_cams, 0, 0));
    ce_etype_fit_cams(&c, 2);
    EQ(c.vvt_cam_in1 + c.vvt_cam_in2, 2);
    EQ(c.vvt_cam_in3 + c.vvt_cam_in4, 0);
    CHECK(ce_cfg_check(&c) == 0);
    /* Neon 2003 on a V8 board: 4 cylinders and the row's 1-3-4-2, a firing order that fits */
    CHECK(ce_etype_apply(&c, 46, brd_v8, 0, 0));
    EQ(c.cylinders, 4);
    EQ(c.firing_order[0], 1);
    EQ(c.firing_order[1], 3);
    EQ(c.firing_order[2], 4);
    EQ(c.firing_order[3], 2);
    EQ(c.firing_order[4], 0);
    CHECK(ce_cfg_check(&c) == 0);
}

void test_etype(void)
{
    int n, i;

    /* every preset gives a tune that passes the checks */
    for (n = 0; n < ce_etype_count(); n++) {
        int id = ce_etype_id(n);
        const char *why;

        CHECK(ce_etype_name(id) != 0 && ce_etype_fn(id) != 0 && ce_etype_unmapped(id) != 0);
        /* setVag_5_cyl sets cylinders, displacement and firing order only: the cam signal of an
           odd cylinder count comes from the board (hellen121vag's Bosch quick start cam) */
        if (id == 77) {
            ce_cfg_defaults(&c);
            CHECK(ce_etype_apply(&c, id, brd_vag_cam, 4700, 0));
        } else {
            CHECK(fresh(id));
        }
        why = ce_cfg_check(&c);
        if (id == 1 || id == 7 || id == 8 || id == 98 || (id == 90 && CE_BOARD_CAM_INPUTS < 2)) {
            /* rusEFI runs these triggers, cefi's decoder does not (see ce_etype.c) */
            CHECK(why != 0);
            continue;
        }
        if (why) {
            printf("  engine type %d %s: tune refused: %s\n", id, ce_etype_name(id), why);
            CHECK(0);
        }
        /* the digest carries every preset's tune, so the Cortex-M4 run must match */
        encode_all(&c, mixpage);
        t_mix(mixpage, sizeof(mixpage));
        CHECK(c.trigger_type == CE_TRIG_RUSEFI);
        CHECK(c.year_preset == 0);
    }
    CHECK(ce_etype_count() >= 50);

    /* every field of every preset, against rusEFI */
    for (i = 0; i < (int)(sizeof(rx) / sizeof(rx[0])); i++)
        check_row(&rx[i]);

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
    test_etype_thevenin();
    test_etype_set();
    test_etype_explicit();
    test_etype_coverage();

    /* types without a preset leave the tune alone */
    ce_cfg_defaults(&c);
    CHECK(!ce_etype_apply(&c, 15, board_none, 0, 0));       /* FUEL_BENCH */
    CHECK(!ce_etype_apply(&c, 26, board_none, 0, 0));       /* TEST_ENGINE */
    CHECK(!ce_etype_apply(&c, -1, board_none, 0, 0));
    CHECK(!ce_etype_apply(&c, 106, board_none, 0, 0));
    EQ(c.cylinders, 4);
    EQ(c.trigger_type, CE_TRIG_NA_CAS);

    /* 20 MAZDA_MIATA_NC: rusEFI's unit test MiataNcPreset */
    CHECK(fresh(20));
    EQ(c.displacement_cc, 2000);          /* EXPECT_FLOAT_EQ(2.0f, displacement) */
    EQ(c.trig_rusefi, CE_TT_36_2_2_2);    /* EXPECT_EQ(TT_36_2_2_2, trigger.type) */
    EQ(c.vvt_cam_mode1, 22);              /* VVT_MAZDA_L */

    /* Honda K: the engine syncs on the exhaust cam (honda_k_dbc.cpp), which needs a board with a second input */
    CHECK(fresh(90));
    EQ(c.vvt_cam_mode1, 10);
    EQ(c.vvt_cam_mode2, 16);
    CHECK((ce_cfg_check(&c) == 0) == (CE_BOARD_CAM_INPUTS >= 2));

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
    test_etype_cams();
}
