/* ce_etype.c - rusEFI engine presets by engine_type number (universal C).
 * Translated from rusEFI firmware/controllers/algo/engine_type_impl.cpp (applyEngineType),
 * controllers/algo/engine_type_e.h, controllers/algo/engine_configuration.cpp
 * (setDefaultEngineConfiguration, resetConfigurationExt), controllers/algo/defaults/
 * default_base_engine.cpp, default_fuel.cpp, default_ignition.cpp, default_cranking.cpp,
 * controllers/sensors/thermistors.cpp, init/sensor/init_map.cpp and the preset functions
 * of firmware/config/engines/ (bmw, bmw_m73, bmw_m73_mre, dodge_neon, dodge_ram, ford_aspire,
 * ford_ecoboost, ford_festiva, ford_1995_inline_6, GY6_139QMB, gm_ls_4, gm_sbc, harley,
 * honda_600, honda_k_dbc, honda_obd1, hyundai, m111, mercedes, mitsubishi_3A92, nissan_vq,
 * slingshot, subaru, toyota_1NZ_FE, toyota_jz, vw, custom_engine .cpp) and
 * mazda/ (mazda_miata_1_6, mazda_miata_na8, mazda_miata_nc, mazda_miata_vvt .cpp) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Order, as rusEFI's resetConfigurationExt() (engine_configuration.cpp): the tune is reset,
 * rusEFI's base engine is applied (setDefaultEngineConfiguration: setDefaultBaseEngine, ...:
 * a 2 litre inline 4, 60-2 crank wheel, 200 cc/min injectors, 7000 rpm, cranking 550 rpm /
 * 6 degrees / 6 ms dwell, fan 92/88 C, one coil, sequential injection, speed density), then
 * the board's callback (setBoardDefaultConfiguration: pins, analog front end, the board's
 * MAP/TPS/thermistor calibration, knock, fan, cranking, ...: the board header's
 * BOARD_TUNE_BOARD, never a car preset), then the preset (applyEngineType), which overrides
 * only what its rusEFI function sets: a row value that equals rusEFI's base (550 rpm
 * cranking, 7000 rpm, speed density, one coil, sequential injection, 200 cc/min, fan 92/88,
 * 6 ms dwell) is taken as "not set by the function" and leaves the board's value alone,
 * which is what rusEFI does. The values of each row below were taken from rusEFI itself:
 * a scratch gtest linked against rusEFI's unit-test objects ran resetConfigurationExt()
 * for 56 of the types and printed these fields (the asserts of tests/test_etype.c are
 * those numbers); for the 10 types rusEFI's unit-test build fails on ("Unexpected engine
 * type": 36, 70, 77-79, 81, 82, 88, 89, 95) the values are read from the source of the
 * row's function.
 *
 * rusEFI engine types without a row are listed with the reason in no_row[] below (every
 * engine_type_e value 0..105 is either a row or in that table; tests/test_etype.c checks it).
 *
 * Which hardware variant of a preset: rusEFI's presets contain #if HW_* branches. The rows
 * hold the unit-test build of rusEFI (HW_PROTEUS, HW_HELLEN, HW_FRANKENSO, HW_MICRO_RUSEFI
 * defined, no HW_HELLEN_UAEFI/8CHAN/...), the build rusEFI's own tests run. One exception,
 * marked in its row: GM LS (engine types 5 and 27) takes the uaEFI branch (wasted spark,
 * primary trigger inverted), because the unit-test build leaves a V8 on one coil. Settings
 * that exist only in another board variant (pins, 8chan/uaEFI121 inversions) are not
 * applied and listed under "unmapped".
 *
 * Deviations from rusEFI, all of them marked here:
 *   - rusEFI composes a preset from nested calls (setFrankensoConfiguration,
 *     setInline4, setGmGdi, ...); the rows hold the result, written out;
 *   - the second cam (vvtMode[1], vvtOffsets[1]: Honda K exhaust, BMW VANOS, GM, Subaru,
 *     Hyundai) is not applied: cefi has one cam input with a pin (ce_trigrf.h);
 *   - four presets keep rusEFI's trigger although cefi's decoder refuses it, ce_cfg_check
 *     says why (tests/test_etype.c lists them): FORD_INLINE_6_1995 (6 teeth on the cam, none
 *     missing) and GM_SBC (8 teeth on the cam, none missing)
 *     have no single sync tooth; GY6_139QMB is one cylinder on a crank wheel, which needs a
 *     cam signal for 720 degree sync in cefi; HONDA_K syncs on the exhaust cam in rusEFI
 *     (engineSyncCam), which cefi has no input for;
 *   - rusEFI's IM_TWO_COILS (BMW M73) becomes wasted spark;
 *   - values outside the range of cefi's field are clamped and the row says so:
 *     GY6 72 cc -> 100 cc, cranking 1100 rpm -> 1000 rpm; cranking timing angles outside
 *     -10..30 degrees (Ford Aspire -37, Neon 2003 -710) are not applied; injector flow is
 *     rounded to whole cc/min (Dodge Ram 243.6, GM SBC 482.5, Genesis 354.19 / 629.03);
 *     fixed rail pressure is rounded to whole kPa (55 psi = 379, 85 psi = 586);
 *   - the MAP sensor calibration is applied when the preset names a MAP sensor type that
 *     is a straight line through two points (Denso 183 has a negative pressure at 0 V
 *     and is not applied), or sets a custom MAP (setCustomMap); a preset that does not name
 *     a MAP sensor keeps the board's (rusEFI's base MT_MPX4250 is the board's job here);
 *   - thermistors: a preset that names the sensor's resistance points and its pull-up gets
 *     the voltage table of that curve (ntc column; the 16 points of hellen.h's tables, 150 C
 *     down to -40 C, computed once from the Steinhart-Hart fit through the preset's three
 *     points and committed): the Miata NA family (-20/40/80 C = 16150/1150/330 ohm, 2700
 *     ohm), DODGE_NEON_1995 (CLT only), FORD_INLINE_6_1995, TOYOTA_2JZ_GTE_VVTi,
 *     ET_DODGE_NEON_2003 (setDodgeSensor, 10000 ohm) and DODGE_RAM (setDodgeSensor, 2700
 *     ohm). setCommonNTCSensorParameters, setGmCltSensor and setAtSensor (M111, Hellen
 *     Mercedes 4 cyl) name the curve only and leave the pull-up to the board, so the board's
 *     tables stay and the curve is listed under "unmapped" (the Hellen boards' tables are
 *     the common curve already, hellen.h);
 *   - TPS calibration is applied as voltages: rusEFI's tpsMin/tpsMax count 1/200 V
 *     (PACK_MULT_RAW_VOLTAGE 0.005, convertVoltageTo10bitADC), so counts * 5 = mV;
 *   - cefi's VE, ignition, lambda, idle and other tables are not rusEFI's (rusEFI's
 *     canned per-engine tables are in the *_canned*.cpp files and are not translated).
 * The "unmapped" note of a row lists the rusEFI settings of the preset cefi's tune has
 * no field for.
 */
#include <string.h>
#include "ce_etype.h"
#include "ce_tt.h"

/* rusEFI ignition_mode_e / injection_mode_e / vvt_mode_e / engine_load_mode_e used below */
#define I_SINGLE 0   /* IM_ONE_COIL */
#define I_COP    1   /* IM_INDIVIDUAL_COILS */
#define I_WASTED 2   /* IM_WASTED_SPARK */
#define I_TWO    3   /* IM_TWO_COILS (-> wasted spark) */
#define J_SIMUL  0
#define J_SEQ    1
#define J_BATCH  2
#define L_SD     0
#define L_ALPHA  1
#define L_MAF    2
#define V_SINGLE  1  /* VVT_SINGLE_TOOTH */
#define V_3TOOTH  2  /* VVT_TOYOTA_3_TOOTH */
#define V_MIATANB 3
#define V_BOSCH   5  /* VVT_BOSCH_QUICK_START */
#define V_4_1     6  /* VVT_TOYOTA_4_1 */
#define V_VQ      9
#define V_KINT   10
#define V_3A92   12
#define V_KEXH   16
#define V_VANOS  17
#define V_MAZDAL 22
/* MAP sensor types (rusEFI air_pressure_sensor_type_e, init/sensor/init_map.cpp) */
#define M_NONE    0
#define M_MPX4250 1  /* 0.204 V 20 kPa .. 4.896 V 250 kPa (MT_MPX4250 and MT_MPX4250A) */
#define M_MPXH64  2  /* MPXH6400: 0.2 V 20 kPa .. 4.8 V 400 kPa */
#define M_GM1     3  /* GM 1 bar: 0 V 10 kPa .. 5 V 105 kPa */
#define M_GM3     4  /* GM 3 bar: 0.631 V 40 kPa .. 4.914 V 304 kPa */
#define M_NEON03  5  /* Dodge Neon 2003: 0.4 V 15.34 kPa .. 4.5 V 100 kPa */
#define M_BOSCH25 6  /* Bosch 2.5 bar: 0.4 V 20 kPa .. 4.65 V 250 kPa */
#define M_CUSTOM  7  /* setCustomMap(): the row's own points */

static const p_u8 fo_1[]            = { 1 };
static const p_u8 fo_12[]           = { 1, 2 };
static const p_u8 fo_123[]          = { 1, 2, 3 };
static const p_u8 fo_1342[]         = { 1, 3, 4, 2 };
static const p_u8 fo_1324[]         = { 1, 3, 2, 4 };
static const p_u8 fo_1432[]         = { 1, 4, 3, 2 };
static const p_u8 fo_12453[]        = { 1, 2, 4, 5, 3 };
static const p_u8 fo_153624[]       = { 1, 5, 3, 6, 2, 4 };
static const p_u8 fo_123456[]       = { 1, 2, 3, 4, 5, 6 };
static const p_u8 fo_143625[]       = { 1, 4, 3, 6, 2, 5 };
static const p_u8 fo_163254[]       = { 1, 6, 3, 2, 5, 4 };
static const p_u8 fo_18436572[]     = { 1, 8, 4, 3, 6, 5, 7, 2 };
static const p_u8 fo_18726543[]     = { 1, 8, 7, 2, 6, 5, 4, 3 };
static const p_u8 fo_15426378[]     = { 1, 5, 4, 2, 6, 3, 7, 8 };
static const p_u8 fo_15486372[]     = { 1, 5, 4, 8, 6, 3, 7, 2 };
static const p_u8 fo_m73[]          = { 1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10 };

typedef struct {
    p_u8 id;
    const char *name;     /* engine_type_e */
    const char *fn;       /* rusEFI preset function */
    p_u8 cyl;
    p_u16 cc;             /* displacement, cc (rusEFI litres) */
    const p_u8 *fo;       /* firing order */
    p_u8 tt;              /* rusEFI trigger_type_e */
    p_u8 cam;             /* skippedWheelOnCam */
    p_u16 teeth, skip;    /* customTotalToothCount, customSkippedToothCount */
    p_s16 off;            /* globalTriggerAngleOffset, degrees */
    p_u8 ign, inj;        /* ignition_mode_e (I_*), injection_mode_e (J_*) */
    p_u16 flow;           /* injector.flow, cc/min; 200 (rusEFI's base) = the board's */
    p_u16 rev;            /* rpmHardLimit */
    p_u16 crank;          /* cranking.rpm */
    p_u8 load;            /* L_* */
    p_u8 v1, v2;          /* vvtMode[0], vvtMode[1] */
    p_s16 vo1, vo2;       /* vvtOffsets[0..1], degrees */
    p_u8 inv;             /* bit 0 invertPrimaryTriggerSignal, bit 1 invertCamVVTSignal */
    p_u8 map;             /* M_*; M_NONE = the board's */
    p_s16 cadv;           /* crankingTimingAngle, degrees; 100 = not set by the preset */
    p_u8 dwell;           /* ignitionDwellForCrankingMs; 0 = rusEFI's base 6 ms */
    p_s16 fan_on, fan_off;/* fanOn/OffTemperature, C; 0 = rusEFI's base 92/88 */
    p_u16 rail;           /* fuelReferencePressure with ICM_FixedRailPressure, kPa; 0 = none */
    p_u16 tps0, tps1;     /* tpsMin/tpsMax as volts (mV); 0/0 = the board's */
    p_u8 ntc;             /* thermistor table index (ntc_mv[]) of the preset's curve + pull-up, 0 =
                             the board's; bit 7: CLT only (IAT stays the board's) */
    p_u8 knock;           /* enableSoftwareKnock */
    p_u16 cm[4];          /* M_CUSTOM: mV, 0.1 kPa, mV, 0.1 kPa */
    const char *unmapped;
} row;

#define NS 100            /* crankingTimingAngle not set */
#define NOCM { 0, 0, 0, 0 }
/* rusEFI's base engine: setDefaultBaseEngine() and friends */
#define B_CYL 4
#define B_CC 2000
#define B_TT CE_TT_TOOTHED_WHEEL_60_2

/* id, name, fn, cyl, cc, fo, tt, cam, teeth, skip, off, ign, inj, flow, rev, crank, load,
   v1, v2, vo1, vo2, inv, map, cadv, dwell, fan_on, fan_off, rail, tps0, tps1, ntc, knock,
   cm, unmapped */
static const row rows[] = {
    { 0, "DEFAULT_FRANKENSO", "setFrankensoConfiguration", B_CYL, B_CC, fo_1342, CE_TT_ONE_PLUS_ONE, 0,
      0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0,
      0, NOCM,
      "analog input channels, CLT/IAT pull-up 2700 (board), injector/ignition pins, SD card" },
    { 2, "DODGE_NEON_1995", "setDodgeNeon1995EngineConfiguration", B_CYL, B_CC, fo_1342,
      CE_TT_DODGE_NEON_1995, 0, 0, 0, 137, I_WASTED, J_SEQ, 200, 7000, 550, L_ALPHA, 0, 0, 0, 0, 0,
      M_NONE, 0, 0, 0, 0, 0, 0, 0, 2|0x80, 0, NOCM,
      "CLT curve with 2700 ohm pull-up (table 2), crankingInjectionMode simultaneous (cefi has one injection mode), whole timing table 12 deg, Frankenso pins" },
    { 3, "FORD_ASPIRE_1996", "setFordAspireEngineConfiguration", B_CYL, B_CC, fo_1342,
      CE_TT_FORD_ASPIRE, 0, 0, 0, 175, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE,
      NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "crankingTimingAngle -37 (outside cefi's -10..30 degrees), Frankenso pins" },
    { 5, "GM_SBC_GEN3", "setGmLs4", 8, 6200, fo_18726543, B_TT, 0, 0, 0, 86, I_WASTED, J_BATCH, 400,
      6000, 400, L_SD, V_BOSCH, 0, 0, 0, 1, M_GM1, NS, 0, 0, 0, 400, 4400, 645, 0, 0, NOCM,
      "uaEFI variant (wasted spark, primary trigger inverted); etb PID and idle range, GM CLT curve (curve only: the pull-up is the board's), TPS accel and wall wetting limits, banks, trigger inputs and inversion of the 8chan/uaEFI121 variants, Lua" },
    { 6, "HARLEY", "setHarley", 2, 1900, fo_12, CE_TT_TOOTHED_WHEEL_32_2, 0, 0, 0, 0, I_COP, J_SEQ,
      200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_CUSTOM, NS, 0, 0, 0, 0, 0, 0, 0, 0,
      { 790, 200, 4000, 1013 },
      "vvtMode VVT_MAP_V_TWIN (cefi has no MAP-sync cam mode), ACR, canned tables, pins, banks" },
    { 7, "FORD_INLINE_6_1995", "setFordInline6", 6, B_CC, fo_153624, CE_TT_TOOTHED_WHEEL, 1, 6, 0, 0,
      I_SINGLE, J_BATCH, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 3, 0, NOCM,
      "CLT and IAT curve with 2700 ohm pull-up (table 3), crankingInjectionMode simultaneous, Frankenso pins" },
    { 8, "GY6_139QMB", "setGy6139qmbDefaultEngineConfiguration", 1, 100, fo_1, CE_TT_TOOTHED_WHEEL, 0,
      8, 1, 45, I_SINGLE, J_SEQ, 200, 9000, 1000, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0,
      0, NOCM,
      "72 cc and 1100 cranking rpm are outside cefi's field ranges (100 cc and 1000 rpm used), Frankenso pins" },
    { 9, "POLARIS_RZR", "setMaverickX3", 3, 900, fo_123, CE_TT_TOOTHED_WHEEL_36_2, 0, 0, 0, 0, I_COP,
      J_SEQ, 320, 7000, 550, L_SD, V_SINGLE, 0, 116, 0, 0, M_NONE, NS, 0, 87, 82, 0, 490, 4630, 0, 0,
      NOCM,
      "Rotax 900 ACE: forced induction and boost control, idle by TPS and idle timing PID, TPS accel, PPS calibration, ETB PID and idle range, VSS 10 teeth, canned VE/ignition/idle tables, Proteus cam/VSS pins (HW_PROTEUS)" },
    { 10, "MAZDA_MIATA_NA96", "setMazdaMiata96", 4, 1839, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 265, 7200, 400, L_SD, 0, 0, 0, 0, 0, M_MPXH64, 6, 4, 0, 0, 0, 500, 3250, 1, 0,
      NOCM,
      "injector dead time, idle PID and idle timing PID, cranking fuel and idle tables, canned VE/ignition/MAF tables, gear ratios, VSS 4 teeth, tach pulses, bore (setMazdaMiata96 + miataNAcommonEngineSettings)" },
    { 12, "MITSUBISHI_3A92", "setMitsubishi3A92", 3, 1200, fo_123, CE_TT_36_2_1_1, 0, 0, 0, -360,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_3A92, 0, 316, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0,
      NOCM,
      "Frankenso pins" },
    { 13, "TOYOTA_1NZ_FE", "setToyota1NZFE", B_CYL, 1500, fo_1342, B_TT, 0, 0, 0, 230, I_COP, J_SEQ,
      200, 7000, 550, L_SD, V_4_1, 0, 316, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none (the base 60-2 crank wheel stays, as in rusEFI)" },
    { 14, "FORD_ESCORT_GT", "setFordEscortGt", B_CYL, 1839, fo_1342, CE_TT_MAZDA_DOHC_1_4, 0, 0, 0,
      -37, I_COP, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, 3, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "Frankenso pins, canned tables" },
    { 16, "BMW_N52", "bmwN52", 6, 3000, fo_153624, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90, I_COP, J_SEQ,
      200, 7000, 550, L_SD, V_VANOS, V_VANOS, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 4545, 580, 0, 0, NOCM,
      "VANOS cam outputs, ETB, Lua (bmw_6hp_mim.lua), second cam (vvtMode[1] VANOS)" },
    { 20, "MAZDA_MIATA_NC", "setMazdaMiataNC", B_CYL, 2000, fo_1342, CE_TT_36_2_2_2, 0, 0, 0, 0, I_COP,
      J_SEQ, 210, 7000, 550, L_SD, V_MAZDAL, 0, 0, 0, 0, M_NONE, NS, 4, 0, 0, 380, 0, 0, 0, 0, NOCM,
      "vehicleName, engineCode, ETB, pins" },
    { 22, "BMW_M52", "bmwM52", 6, 3000, fo_153624, B_TT, 0, 0, 0, 0, I_WASTED, J_SEQ, 200, 7000, 550,
      L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "pins" },
    { 27, "GM_SBC_GEN4", "setGmLs4", 8, 6200, fo_18726543, B_TT, 0, 0, 0, 86, I_WASTED, J_BATCH, 400,
      6000, 400, L_SD, V_BOSCH, 0, 0, 0, 1, M_GM1, NS, 0, 0, 0, 400, 4400, 645, 0, 0, NOCM,
      "uaEFI variant (wasted spark, primary trigger inverted); etb PID and idle range, GM CLT curve (curve only: the pull-up is the board's), TPS accel and wall wetting limits, banks, trigger inputs and inversion of the 8chan/uaEFI121 variants, Lua" },
    { 29, "SACHS", "setSachs", 1, 100, fo_1, CE_TT_TOOTHED_WHEEL, 0, 50, 2, 0, I_SINGLE, J_SEQ, 200,
      7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "twoStroke (cefi has no two-stroke mode: the cycle stays 720 degrees), engine chart size" },
    { 32, "VW_ABA", "setVwAba", B_CYL, 2000, fo_1342, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 93, I_SINGLE,
      J_SEQ, 320, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_GM3, 10, 0, 0, 0, 0, 3700, 675, 0, 0, NOCM,
      "Frankenso pins, cam pin, VSS, whole timing table 20 deg, PLX wideband" },
    { 33, "ME17_9_MISC", "setSlingshot", B_CYL, B_CC, fo_1432, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 0, 110,
      I_WASTED, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 2, M_CUSTOM, NS, 0, 0, 0, 0, 0, 0, 0, 0,
      { 300, 200, 4650, 2500 },
      "Proteus ETB inputs and pins (ECU variant: the unit-test build, which includes the Proteus cam inversion)" },
    { 34, "MAZDA_MIATA_NA6", "setMazdaMiataNA6", 4, 1600, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0,
      I_WASTED, J_BATCH, 212, 7200, 400, L_SD, 0, 0, 0, 0, 0, M_MPX4250, 10, 0, 0, 0, 0, 500, 3250, 1,
      0, NOCM,
      "injector dead time, idle PID, cranking fuel and idle tables, canned VE/ignition/MAF tables, gear ratios, VSS 4 teeth, tach pulses, A/C fan modes" },
    { 35, "POLARIS", "setSlingshot", B_CYL, B_CC, fo_1432, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 0, 110,
      I_WASTED, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 2, M_CUSTOM, NS, 0, 0, 0, 0, 0, 0, 0, 0,
      { 300, 200, 4650, 2500 },
      "as ME17_9_MISC" },
    { 36, "HELLEN_128_MERCEDES_4_CYL", "setHellenMercedes128_4_cyl", B_CYL, 2295, fo_1342, B_TT, 0, 0,
      0, 109, I_COP, J_SEQ, 196, 7000, 550, L_SD, V_SINGLE, 0, 0, 0, 0, M_CUSTOM, NS, 0, 0, 0, 0, 4455,
      345, 0, 1, { 300, 200, 4650, 2500 },
      "W202 CAN VSS and NBC type, bore 89.9, car mass, camSyncOnSecondCrankRevolution, ETB PID, PPS calibration, Hellen injector pins, CLT curve 0/30/50 C = 5750/1750/750 ohm and IAT curve 0/22/100 C = 7400/2180/180 ohm (setAtSensor: curves only, the pull-up is the board's)" },
    { 37, "MRE_SUBARU_EJ18", "setSubaruEJ18_MRE", B_CYL, 1800, fo_1324, CE_TT_VVT_SUBARU_7_WITHOUT_6,
      0, 0, 0, 0, I_WASTED, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0,
      0, 0, NOCM,
      "microRusEFI MIL pin" },
    { 39, "PROTEUS_VW_B6", "setProteusVwPassatB6", B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 90, I_COP,
      J_SEQ, 1200, 7000, 550, L_SD, V_BOSCH, 0, 180, 0, 2, M_BOSCH25, NS, 0, 0, 0, 0, 4450, 350, 0, 0,
      NOCM,
      "GDI (ICM_SensedRailPressure is not mapped: cefi has fixed rail pressure only; high and low pressure fuel sensors 0.5-4.5 V 140 bar / 200 psi, GDI wall wetting and injection phase), VW B6 ETB calibration, PPS calibration, gppwm LPFP and radiator fan, idle mode auto, canned VE 55, BPY engine code" },
    { 40, "FRANKENSO_BMW_M73_F", "setBMW_M73_TwoCoilUnitTest", 12, 5400, fo_m73,
      CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90, I_TWO, J_SEQ, 180, 7000, 350, L_ALPHA, V_SINGLE, 0, 0, 0,
      0, M_NONE, 15, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "IM_TWO_COILS is cefi wasted spark; Frankenso pins for 12 cylinders" },
    { 41, "FRANKENSO_MIATA_NA6_MAP", "setMiataNA6_MAP_Frankenso", 4, 1600, fo_1342,
      CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0, I_WASTED, J_BATCH, 212, 7200, 400, L_SD, 0, 0, 0, 0, 0, M_GM3,
      10, 0, 0, 0, 0, 500, 3250, 1, 0, NOCM,
      "Frankenso pins, MAF/AFR channels, vbatt divider 9.75, SD card, as setMazdaMiataNA6 for the rest" },
    { 43, "HONDA_600", "setHonda600", B_CYL, B_CC, fo_1342, CE_TT_HONDA_CBR_600, 0, 0, 0, 70, I_COP,
      J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "Frankenso pins" },
    { 44, "TOYOTA_2JZ_GTE_VVTi", "setToyota_2jz_vics", 6, 3000, fo_153624, CE_TT_TOOTHED_WHEEL_36_2, 0,
      0, 0, 155, I_WASTED, J_SEQ, 430, 7000, 550, L_SD, V_3TOOTH, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0,
      0, 0, 4, 0, NOCM,
      "CLT and IAT curve with 2700 ohm pull-up (table 4), custom MAP sensor (type set, points not set in rusEFI), VICS, pins" },
    { 46, "ET_DODGE_NEON_2003", "setDodgeNeonNGCEngineConfiguration", B_CYL, 1996, fo_1342,
      CE_TT_DODGE_NEON_2003_CAM, 0, 0, 0, 38, I_WASTED, J_SEQ, 199, 7000, 550, L_SD, 0, 0, 0, 0, 0,
      M_NEON03, NS, 0, 92, 89, 0, 625, 3125, 5, 0, NOCM,
      "CLT and IAT curve with 10000 ohm pull-up (table 5), crankingTimingAngle -710 (outside cefi's -10..30 degrees), bore 87.5, canned tables, Frankenso pins" },
    { 47, "GM_LCV", "setGmLcv", B_CYL, 2500, fo_1342, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 200, 7000, 550,
      L_SD, V_BOSCH, V_BOSCH, 0, 0, 0, M_GM1, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "GDI: HPFP, high-pressure rail sensor, 10 MPa reference (sensed/HPFP compensation), GDI wall wetting and injection phase, SENT ETB, CLT curve; 2nd cam" },
    { 49, "GM_SBC_GEN5", "setGmSbcGen5", 8, 5300, fo_18726543, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 990,
      7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_GM1, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "GDI: HPFP (0.49 cc, 3 lobes), rail sensor, SENT ETB; 8chan-only inversions and pins" },
    { 50, "BMW_M73_MRE", "setEngineBMW_M73_microRusEfi", 6, 2700, fo_153624, CE_TT_TOOTHED_WHEEL_60_2,
      0, 0, 0, 90, I_SINGLE, J_BATCH, 180, 7000, 350, L_ALPHA, V_SINGLE, 0, 0, 0, 0, M_NONE, 15, 0, 0,
      0, 0, 4455, 885, 0, 0, NOCM,
      "microRusEFI pins, PPS, M73 Lua; each of the two ECUs runs 6 of the 12 cylinders" },
    { 51, "BMW_M73_MRE_SLAVE", "setEngineBMW_M73_microRusEfi", 6, 2700, fo_153624,
      CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90, I_SINGLE, J_BATCH, 180, 7000, 350, L_ALPHA, V_SINGLE, 0,
      0, 0, 0, M_NONE, 15, 0, 0, 0, 0, 4455, 885, 0, 0, NOCM,
      "as BMW_M73_MRE (the second ECU runs the other 6 cylinders)" },
    { 54, "MAVERICK_X3", "setMaverickX3", 3, 900, fo_123, CE_TT_TOOTHED_WHEEL_36_2, 0, 0, 0, 0, I_COP,
      J_SEQ, 320, 7000, 550, L_SD, V_SINGLE, 0, 116, 0, 0, M_NONE, NS, 0, 87, 82, 0, 490, 4630, 0, 0,
      NOCM,
      "Rotax 900 ACE: forced induction and boost control, idle by TPS and idle timing PID, TPS accel, PPS calibration, ETB PID and idle range, VSS 10 teeth, canned VE/ignition/idle tables, Proteus cam/VSS pins (HW_PROTEUS)" },
    { 55, "GM_LTG", "setGmLtg", B_CYL, 2000, fo_1342, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 200, 7000, 550,
      L_SD, V_BOSCH, V_BOSCH, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "GDI: HPFP (4 lobes), rail sensor, SENT ETB, oil pressure channel; 8chan-only inversions and pins; 2nd cam" },
    { 56, "SUBARU_2011", "setSubaru2011", B_CYL, 2500, fo_1324, CE_TT_36_2_2_2, 0, 0, 0, 0, I_SINGLE,
      J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, V_BOSCH, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 680, 3960, 0, 0,
      NOCM,
      "PPS calibration, secondary TPS, Proteus ETB inputs; cams 2..4" },
    { 62, "MRE_VW_B6", "setMreVwPassatB6", B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 1200,
      7000, 550, L_SD, V_BOSCH, 0, 180, 0, 2, M_BOSCH25, NS, 0, 0, 0, 0, 4450, 350, 0, 0, NOCM,
      "GDI (ICM_SensedRailPressure is not mapped: cefi has fixed rail pressure only; high and low pressure fuel sensors 0.5-4.5 V 140 bar / 200 psi, GDI wall wetting and injection phase), VW B6 ETB calibration, PPS calibration, gppwm LPFP and radiator fan, idle mode auto, canned VE 55, BPY engine code" },
    { 63, "PROTEUS_BMW_M73", "setEngineBMW_M73_Proteus", 12, 5400, fo_m73, CE_TT_TOOTHED_WHEEL_60_2, 0,
      0, 0, 90, I_TWO, J_SEQ, 180, 7000, 350, L_ALPHA, V_SINGLE, 0, 0, 0, 0, M_MPX4250, 15, 0, 0, 0, 0,
      565, 4230, 0, 0, NOCM,
      "Proteus pins and Hitachi ETB; IM_TWO_COILS is cefi wasted spark" },
    { 64, "DODGE_RAM", "setDodgeRam1996", 8, 5200, fo_18436572, CE_TT_DODGE_RAM, 0, 0, 0, -50,
      I_SINGLE, J_SEQ, 244, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NEON03, NS, 0, 0, 0, 0, 0, 0, 6, 0, NOCM,
      "CLT and IAT curve with 2700 ohm pull-up (table 6), Frankenso pins" },
    { 65, "GM_LNF", "setGmLnf", B_CYL, 2000, fo_1342, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 200, 7000, 550,
      L_SD, V_BOSCH, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 4400, 645, 0, 0, NOCM,
      "GDI as GM_LCV, secondary TPS, 8chan-only items" },
    { 66, "HONDA_OBD1", "setHondaObd1", B_CYL, 1645, fo_1342, CE_TT_12_TOOTH_CRANK, 0, 0, 0, 80,
      I_SINGLE, J_SEQ, 248, 7000, 550, L_SD, V_SINGLE, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 294, 620, 4595,
      0, 0, NOCM,
      "Denso 183 MAP (negative pressure at 0 V), fan extra idle, MAP error limit" },
    { 67, "FORD_ECOBOOST", "setFordEcoboost", B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ,
      200, 7000, 550, L_SD, 0, V_BOSCH, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none beyond the base inline 4" },
    { 68, "MERCEDES_M111", "setMercedesM111EngineConfiguration", B_CYL, 2295, fo_1342, B_TT, 0, 0, 0,
      109, I_COP, J_SEQ, 196, 7000, 550, L_SD, V_SINGLE, 0, 0, 0, 0, M_CUSTOM, NS, 0, 0, 0, 0, 4455,
      345, 0, 1, { 300, 200, 4650, 2500 },
      "W202 CAN VSS and NBC type, bore 89.9, car mass, camSyncOnSecondCrankRevolution, ETB PID, PPS calibration, MRE pins, CLT curve 0/30/50 C = 5750/1750/750 ohm and IAT curve 0/22/100 C = 7400/2180/180 ohm (setAtSensor: curves only, the pull-up is the board's)" },
    { 69, "MAZDA_MIATA_NB2", "setMazdaMiataNB2", B_CYL, 1839, fo_1342, CE_TT_MIATA_VVT, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 265, 7200, 400, L_SD, V_MIATANB, 0, 98, 0, 0, M_NONE, NS, 4, 0, 0, 400, 550,
      3250, 0, 0, NOCM,
      "NB injector lag table, MAF transfer function, idle tables, canned VE/ignition (mazda_miata_base_maps), gears, VSS" },
    { 70, "SUBARU_EG33", "setSubaruEG33Defaults", 6, 3300, fo_163254, CE_TT_SUBARU_SVX, 1, 0, 0, 114,
      I_COP, J_SEQ, 250, 6500, 400, L_MAF, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 900, 4695, 0, 0,
      NOCM,
      "MC33810/TLE6240 outputs, banks, stepper idle, crankingInjectionMode simultaneous, Subaru Lua" },
    { 71, "HELLEN_121_VAG_4_CYL", "(board defaults only)", B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 93,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0, 0, 0, 0, 0, 0, 1,
      NOCM,
      "the hellen121vag board defaults (rusEFI sets type 71 in setBoardDefaultConfiguration, which its unit-test build does not run): boostCutPressure 200, ETB, VAG ETB calibration" },
    { 72, "HELLEN_121_NISSAN_6_CYL", "setHellen121nissanVQ", 6, 4000, fo_123456, CE_TT_NISSAN_VQ35, 0,
      0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, V_VQ, 0, 157, 0, 2, M_NONE, NS, 0, 0, 0, 0, 0, 0,
      0, 0, NOCM,
      "MAF 0031 curve, VVT closed loop PID, 2nd bank cam offset, Nissan CAN, cranking fuel; board: fan 85/81, cranking 400, injector 296 (hellen121nissan)" },
    { 77, "VAG_5_CYL", "setVag_5_cyl", 5, 2500, fo_12453, B_TT, 0, 0, 0, 93, I_COP, J_SEQ, 200, 7000,
      550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0, 0, 0, 0, 0, 0, 1, NOCM,
      "as HELLEN_121_VAG_4_CYL" },
    { 78, "HELLEN_121_VAG_V6_CYL", "setHellen121Vag_v6_cyl", 6, 2700, fo_143625, B_TT, 0, 0, 0, 93,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0, 0, 0, 0, 0, 0, 1,
      NOCM,
      "as HELLEN_121_VAG_4_CYL" },
    { 79, "HELLEN_121_VAG_VR6_CYL", "setHellen121Vag_vr6_cyl", 6, B_CC, fo_153624, B_TT, 0, 0, 0, 93,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0, 0, 0, 0, 0, 0, 1,
      NOCM,
      "as HELLEN_121_VAG_4_CYL" },
    { 80, "MAZDA_MIATA_NA94", "setMazdaMiataNA94", 4, 1800, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 254, 7200, 400, L_SD, 0, 0, 0, 0, 0, M_MPX4250, 10, 0, 100, 96, 0, 500, 3250, 1,
      0, NOCM,
      "as NA96 (dead time, idle PID, tables, gears), fan 2 on 95 / off 91 C, fan 2 pin" },
    { 81, "HELLEN_121_VAG_8_CYL", "setHellen121Vag_8_cyl", 8, 4200, fo_15486372, B_TT, 0, 0, 0, 93,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0, 0, 0, 0, 0, 0, 1,
      NOCM,
      "as HELLEN_121_VAG_4_CYL" },
    { 82, "HELLEN_154_HYUNDAI_COUPE_BK1", "setGenesisCoupeBK1", B_CYL, 1998, fo_1342, B_TT, 0, 0, 0,
      475, I_COP, J_SEQ, 354, 7000, 550, L_SD, 0, 0, -154, 335, 0, M_NONE, NS, 0, 80, 75, 379, 490,
      4630, 0, 1, NOCM,
      "canned tables (hyundai_coupe_canned_tables), PPS calibration, ETB PID, GDI injection, fan 2 on 87 / off 82, second cam mode (vvtMode[1])" },
    { 83, "MAZDA_MIATA_NB1", "setMazdaMiataNB1", B_CYL, 1839, fo_1342, CE_TT_MIATA_VVT, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 256, 7200, 400, L_SD, V_MIATANB, 0, 98, 0, 0, M_NONE, NS, 4, 0, 0, 0, 500, 3250,
      0, 0, NOCM,
      "as NB2" },
    { 84, "HELLEN_121_NISSAN_4_CYL", "setHellen121nissanQR", B_CYL, 2000, fo_1342, CE_TT_NISSAN_QR25,
      0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, V_VQ, 0, 157, 0, 2, M_NONE, NS, 0, 0, 0, 0, 0,
      0, 0, 0, NOCM,
      "as HELLEN_121_NISSAN_6_CYL" },
    { 86, "MAZDA_MIATA_NB2_36", "setMazdaMiataNB2_36", B_CYL, 1839, fo_1342, CE_TT_TOOTHED_WHEEL_36_1,
      0, 0, 0, 76, I_WASTED, J_SEQ, 265, 7200, 400, L_SD, V_MIATANB, 0, 98, 0, 0, M_NONE, NS, 4, 0, 0,
      400, 550, 3250, 0, 0, NOCM,
      "as NB2" },
    { 88, "HELLEN_128_MERCEDES_6_CYL", "setHellenMercedes128_6_cyl", 6, B_CC, fo_143625, B_TT, 0, 0, 0,
      0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0,
      NOCM,
      "none (only cylinders and firing order (M112) are set)" },
    { 89, "HELLEN_128_MERCEDES_8_CYL", "setHellenMercedes128_8_cyl", 8, B_CC, fo_15426378, B_TT, 0, 0,
      0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0,
      NOCM,
      "none (only cylinders and firing order are set)" },
    { 90, "HONDA_K", "setHondaK", B_CYL, 2400, fo_1342, CE_TT_HONDA_K_CRANK_12_1, 0, 0, 0, 303, I_COP,
      J_SEQ, 310, 7000, 550, L_SD, V_KINT, V_KEXH, -21, 183, 0, M_NONE, NS, 0, 0, 0, 350, 500, 4150, 0,
      0, NOCM,
      "Denso 183 MAP (negative pressure at 0 V), engineSyncCam, camSyncOnSecondCrankRevolution, exhaust cam mode and offset (vvtMode[1] 183), K-line, board pins" },
    { 91, "HONDA_OBD2A", "setProteusHondaOBD2A", B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ,
      200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none (the rusEFI function is empty: the base inline 4 stays)" },
    { 95, "HELLEN_154_HYUNDAI_COUPE_BK2", "setGenesisCoupeBK2", B_CYL, 1998, fo_1342, B_TT, 0, 0, 0,
      475, I_COP, J_SEQ, 629, 7000, 550, L_SD, 0, 0, -154, 335, 0, M_NONE, NS, 0, 80, 75, 586, 490,
      4630, 0, 1, NOCM,
      "canned tables (hyundai_coupe_canned_tables), PPS calibration, ETB PID, GDI injection, fan 2 on 87 / off 82, second cam mode (vvtMode[1]); ETB 2 as wastegate" },
    { 98, "GM_SBC", "setGmSbc", 8, 5200, fo_18436572, CE_TT_TOOTHED_WHEEL, 1, 8, 0, 24, I_SINGLE,
      J_BATCH, 483, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_GM1, NS, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "ignition override gppwm table, GM CLT curve, main relay unassigned, stepper IAC hardware, Proteus HEI input" },
    { 103, "PROTEUS_NISSAN_VQ35", "setProteusNissanVQ", 6, 4000, fo_123456, CE_TT_NISSAN_VQ35, 0, 0, 0,
      0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, V_VQ, 0, 157, 0, 2, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0,
      NOCM,
      "MAF 0031 curve, VVT closed loop PID, 2nd bank cam offset, Nissan CAN, Proteus ETB" },
    { 104, "HYUNDAI_PB", "setHyundaiPb", B_CYL, 1600, fo_1342, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 115,
      I_COP, J_SEQ, 1214, 7000, 550, L_SD, V_SINGLE, 0, 227, 0, 0, M_CUSTOM, NS, 0, 0, 0, 0, 490, 4630,
      0, 1, { 790, 200, 4000, 1013 },
      "GDI (HPFP, rail sensor, 10 MPa reference), canned PB tables, gear ratios, AEM X-series, ETB idle range, second cam mode and offset (vvtMode[1] single tooth, 50)" }
};

/* rusEFI engine types without a row: applyEngineType's other cases. Every engine_type_e
   value 0..105 is a row above or an entry here (tests/test_etype.c). */
#define W_NOTHING "rusEFI applies nothing (the board's own defaults stay): use the board's tune"
#define W_UNUSED  "an unused slot of rusEFI's engine_type_e (no preset function)"
#define W_TEST    "a rusEFI unit-test, bench or QC-rig configuration (test pins and tables, no engine)"
#define W_BODY    "a body or CAN-only node (no engine): cefi has no such mode"
typedef struct {
    p_u8 id;
    const char *name;
    const char *why;
} norow;

static const norow no_row[] = {
    { 1, "MIATA_PROTEUS_TCU", "setMiataNB2_Proteus_TCU: a transmission-controller bench setup on a 10-tooth wheel without a missing tooth (cefi's decoder refuses it) and no engine data" },
    { 4, "MRE_SECONDARY_CAN", "mreSecondaryCan: " W_BODY },
    { 11, "FORD_COYOTE", W_NOTHING },
    { 15, "FUEL_BENCH", "fuelBenchMode: a bench mode for the fuel pump and injectors" },
    { 17, "TCU_4R70W", "configureTcu4R70W: a transmission controller (cefi has no TCU)" },
    { 18, "TEST_33816", "setTest33816EngineConfiguration: " W_TEST },
    { 19, "TEST_ROTARY", "setRotary: a Wankel (cefi has no rotary mode)" },
    { 21, "ET_BOSCH_QUICK_START", "setTestEngineBoschQuickStart: " W_TEST },
    { 23, "MRE_BODY_CONTROL", "mreBCM: " W_BODY },
    { 24, "ET_TEST_WITH_BOSCH_QUICK_START", "setTestEngineWithBoschQuickStartCam: " W_TEST },
    { 25, "PROTEUS_LUA_DEMO", "proteusLuaDemo: a Lua demo on a Proteus (Lua pins and script, no engine data)" },
    { 26, "TEST_ENGINE", "setTestEngineConfiguration: " W_TEST },
    { 28, "TEST_CRANK_ENGINE", "setTestCrankEngineConfiguration: " W_TEST },
    { 30, "PROTEUS_ANALOG_PWM_TEST", "setProteusAnalogPwmTest: " W_TEST },
    { 31, "UNUSED31", W_UNUSED },
    { 38, "DISCOVERY_PDM", W_NOTHING },
    { 42, "UNUSED42", "proteusLuaDemo (as 25)" },
    { 45, "TEST_ENGINE_VVT", "setTestVVTEngineConfiguration: " W_TEST },
    { 48, "TEST_DC_WASTEGATE_DISCOVERY", "setTestDcWastegateConfiguration: " W_TEST },
    { 52, "TEST_ISSUE_366_BOTH", "setTestEngineIssue366both: " W_TEST },
    { 53, "TEST_ISSUE_366_RISE", "setTestEngineIssue366rise: " W_TEST },
    { 57, "HELLEN_HONDA_BCM", "setHondaCivicBcm: " W_BODY },
    { 58, "ETB_BENCH_ENGINE", "setEtbTestConfiguration: " W_TEST },
    { 59, "FRANKENSO_TEST_33810", "setDiscovery33810Test: " W_TEST },
    { 60, "L9779_BENCH_ENGINE", "setL9779TestConfiguration: " W_TEST },
    { 61, "EEPROM_BENCH_ENGINE", "setEepromTestConfiguration: " W_TEST },
    { 73, "PROTEUS_STIM_QC", "proteusStimQc: " W_TEST },
    { 74, "HELLEN_4CHAN_STIM_QC", W_NOTHING },
    { 75, "HELLEN_2CHAN_STIM_QC", W_NOTHING },
    { 76, "HELLEN_154_VAG", W_NOTHING },
    { 85, "HELLEN_121_NISSAN_8_CYL", W_NOTHING },
    { 87, "HELLEN_121_NISSAN_ALMERA_N16", W_NOTHING },
    { 92, "SIMULATOR_CONFIG", W_NOTHING },
    { 93, "TEST_ISSUE_6451", "testEngine6451: " W_TEST },
    { 94, "UNUSED94", W_UNUSED },
    { 96, "WASTEGATE_PROTEUS_TEST", "proteusDcWastegateTest: " W_TEST },
    { 97, "UNUSED_97", W_UNUSED },
    { 99, "MINIMAL_PINS", W_NOTHING },
    { 100, "TEST_100", W_UNUSED },
    { 101, "TEST_101", W_UNUSED },
    { 102, "UNUSED102", W_UNUSED },
    { 105, "UNUSED_105", W_UNUSED }
};

#define NNOROW ((int)(sizeof(no_row) / sizeof(no_row[0])))

static const norow *find_no(int id)
{
    int i;

    for (i = 0; i < NNOROW; i++)
        if (no_row[i].id == id)
            return &no_row[i];
    return 0;
}

int ce_etype_norow_count(void)
{
    return NNOROW;
}

int ce_etype_norow_id(int n)
{
    return n >= 0 && n < NNOROW ? no_row[n].id : -1;
}

const char *ce_etype_norow_name(int engine_type)
{
    const norow *r = find_no(engine_type);
    return r ? r->name : 0;
}

const char *ce_etype_norow_why(int engine_type)
{
    const norow *r = find_no(engine_type);
    return r ? r->why : 0;
}

#define NROWS ((int)(sizeof(rows) / sizeof(rows[0])))

static const row *find(int id)
{
    int i;

    for (i = 0; i < NROWS; i++)
        if (rows[i].id == id)
            return &rows[i];
    return 0;
}

int ce_etype_count(void)
{
    return NROWS;
}

int ce_etype_id(int n)
{
    return n >= 0 && n < NROWS ? rows[n].id : -1;
}

const char *ce_etype_name(int engine_type)
{
    const row *r = find(engine_type);
    return r ? r->name : 0;
}

const char *ce_etype_fn(int engine_type)
{
    const row *r = find(engine_type);
    return r ? r->fn : 0;
}

const char *ce_etype_unmapped(int engine_type)
{
    const row *r = find(engine_type);
    return r ? r->unmapped : 0;
}

/* MAP sensor line: v0 mV, p0 0.1 kPa, v1 mV, p1 0.1 kPa */
static void map_line(ce_cfg *c, const row *r)
{
    static const p_u16 v[7][4] = {
        { 0, 0, 0, 0 },
        { 204, 200, 4896, 2500 },    /* MPX4250 */
        { 200, 200, 4800, 4000 },    /* MPXH6400 */
        { 0, 100, 5000, 1050 },      /* GM 1 bar */
        { 631, 400, 4914, 3040 },    /* GM 3 bar */
        { 400, 153, 4500, 1000 },    /* Dodge Neon 2003 */
        { 400, 200, 4650, 2500 }     /* Bosch 2.5 bar */
    };
    const p_u16 *p;

    if (r->map == M_NONE || r->map > M_CUSTOM)
        return;
    p = r->map == M_CUSTOM ? r->cm : v[r->map];
    c->map_v0 = p[0];
    c->map_p0 = p[1];
    c->map_v1 = p[2];
    c->map_p1 = p[3];
}

/* Thermistor voltage tables: the voltage at the pin (mV) for 5 V through the preset's pull-up
   resistor, at the temperatures of hellen.h's tables (150 C down to -40 C, 0.1 C), with the
   resistance from the Steinhart-Hart fit (1/T = A + B ln R + C ln R^3) through the three
   points of the rusEFI preset. Computed once offline, committed. Index = the ntc column:
   1 Miata NA (mazda_miata_1_6.cpp: -20/40/80 C = 16150/1150/330 ohm, 2700 ohm)
   2 Dodge Neon 1995 (dodge_neon.cpp:45: 0/30/100 C = 32500/7550/700 ohm, 2700 ohm)
   3 Ford inline 6 (ford_1995_inline_6.cpp:46: -10/60/120 C = 160310/7700/1180 ohm, 2700 ohm)
   4 Toyota JZ (toyota_jz.cpp:50: -20/40/120 C = 15000/1200/200 ohm, 2700 ohm)
   5 setDodgeSensor, 10000 ohm (thermistors.cpp:16: -40/30/120 C = 336660/7550/390 ohm)
   6 setDodgeSensor, 2700 ohm */
#define NTC_N 6
static const p_s16 ntc_t[16] = { 1500, 1300, 1150, 1000, 900, 800, 700, 600, 500, 400, 300, 200,
                                 100, 0, -200, -400 };
static const p_s16 ntc_mv[NTC_N + 1][16] = {
    { 0 },
    { 120, 177, 242, 338, 427, 545, 699, 900, 1162, 1494, 1901, 2378, 2899, 3421, 4284, 4760 },
    { 370, 549, 748, 1029, 1275, 1574, 1931, 2339, 2786, 3245, 3683, 4069, 4383, 4616, 4880, 4972 },
    { 846, 1255, 1670, 2177, 2555, 2949, 3338, 3702, 4024, 4293, 4507, 4668, 4784, 4864, 4951, 4985 },
    { 222, 296, 373, 479, 572, 688, 834, 1019, 1250, 1538, 1892, 2312, 2790, 3300, 4237, 4808 },
    { 94, 147, 213, 313, 410, 542, 719, 957, 1270, 1669, 2151, 2695, 3254, 3771, 4515, 4856 },
    { 330, 506, 706, 992, 1244, 1552, 1918, 2336, 2789, 3249, 3683, 4062, 4367, 4596, 4859, 4960 }
};

/* rusEFI's base engine, the parts that are not a board's: setDefaultEngineConfiguration()
   and what it calls (default_base_engine.cpp, default_fuel.cpp, default_ignition.cpp,
   default_cranking.cpp). Run before the board's callback, as in rusEFI. */
static void base_engine(ce_cfg *c)
{
    c->stoich = 1470;                      /* STOICH_RATIO */
    c->rev_limit = 7000;                   /* rpmHardLimit */
    c->rev_hyst = 50;                      /* rpmHardLimitHyst */
    c->crank_rpm = 550;                    /* cranking.rpm */
    c->crank_advance = 60;                 /* crankingTimingAngle DEFAULT_CRANKING_ANGLE 6 */
    c->crank_dwell = 6000;                 /* ignitionDwellForCrankingMs 6 */
    c->fan_on = 920;                       /* FanController::setDefaultConfiguration 92/88 */
    c->fan_off = 880;
    c->ign_mode = CE_IGN_SINGLE;           /* ignitionMode IM_ONE_COIL (the base, 0 in rusEFI's dump) */
    c->inj_mode = CE_INJ_SEQ;              /* injectionMode IM_SEQUENTIAL */
    c->load_mode = CE_LOAD_SD;             /* fuelAlgorithm LM_SPEED_DENSITY */
    c->inj_flow = 200;                     /* injector.flow: rusEFI 200, a board may change it */
    c->fps_comp = 0;                       /* ICM_None */
    c->knock_on = 0;                       /* enableSoftwareKnock false */
    c->trigger_invert = 0;
    c->cam_sync_angle = 0;
    c->trig_on_cam = 0;
    c->trig_cam = 0;
}

int ce_etype_preset(ce_cfg *c, int engine_type)
{
    const row *r = find(engine_type);
    int i;

    if (!r)
        return 0;
    c->cylinders = r->cyl;
    c->displacement_cc = r->cc;
    memset(c->firing_order, 0, sizeof(c->firing_order));
    for (i = 0; i < r->cyl; i++)
        c->firing_order[i] = r->fo[i];
    c->trigger_type = CE_TRIG_RUSEFI;
    c->trig_rusefi = r->tt;
    c->trig_rf_cam = r->cam;
    c->trig_rf_teeth = r->teeth;
    c->trig_rf_skip = r->skip;
    /* cefi's trigger_offset is rusEFI's globalTriggerAngleOffset with the sign reversed,
       in tenths of a degree */
    c->trigger_offset = (p_s16)(-r->off * 10);
    /* a value equal to rusEFI's base (one coil, sequential, speed density, 7000 rpm, 550 rpm
       cranking, 200 cc/min) is not set by the preset function: the board's stays */
    if (r->ign != I_SINGLE)
        c->ign_mode = r->ign == I_COP ? CE_IGN_COP : CE_IGN_WASTED;   /* I_TWO: no two-coil mode */
    if (r->inj != J_SEQ)
        c->inj_mode = r->inj == J_BATCH ? CE_INJ_BATCH : CE_INJ_SIMUL;
    if (r->flow != 200u)
        c->inj_flow = r->flow;
    if (r->rev != 7000u)
        c->rev_limit = r->rev;
    if (r->crank != 550u)
        c->crank_rpm = r->crank;
    if (r->load != L_SD)
        c->load_mode = r->load == L_ALPHA ? CE_LOAD_ALPHAN : CE_LOAD_MAF;
    if (r->cadv != NS)
        c->crank_advance = (p_s16)(r->cadv * 10);
    if (r->dwell)
        c->crank_dwell = (p_u16)(r->dwell * 1000u);
    /* fanOn/OffTemperature are set one by one (the Dodge Neon 2003 sets only the off
       temperature): a value equal to rusEFI's base 92/88 leaves the board's alone */
    if (r->fan_on && r->fan_on != 92)
        c->fan_on = (p_s16)(r->fan_on * 10);
    if (r->fan_off && r->fan_off != 88)
        c->fan_off = (p_s16)(r->fan_off * 10);
    if (r->rail) {                         /* ICM_FixedRailPressure + fuelReferencePressure */
        c->fps_comp = 1;
        c->fps_ref = (p_u16)(r->rail * 10u);
        c->fps_rail = (p_u16)(r->rail * 10u);
    }
    if (r->knock)
        c->knock_on = 1;
    c->vvt_cam_mode1 = r->v1;
    c->vvt_cam_in1 = r->v1 ? 1 : 0;
    c->vvt_cam_off1 = (p_s16)(r->vo1 * 10);
    /* cefi's cam inputs 2-4 have no pin (ce_trigrf.h): the second cam's mode (rusEFI
       vvtMode[1], vvtOffsets[1]) is not applied; ce_cfg_check refuses a mode without
       an input it can read */
    c->vvt_cam_mode2 = 0;
    c->vvt_cam_in2 = 0;
    c->vvt_cam_off2 = 0;
    c->vvt_cam_inv = 0;
    if (r->inv & 1)
        c->trigger_invert = 1;
    if (r->inv & 2)
        c->vvt_cam_inv = 1;
    map_line(c, r);
    if (r->tps0 != 0u || r->tps1 != 0u) {
        c->tps_v0 = r->tps0;
        c->tps_v1 = r->tps1;
    }
    if (r->ntc) {
        int k = r->ntc & 0x7f;

        for (i = 0; i < 16; i++) {
            c->clt_mv[i] = ntc_mv[k][i];
            c->clt_t[i] = ntc_t[i];
            if (!(r->ntc & 0x80)) {
                c->iat_mv[i] = ntc_mv[k][i];
                c->iat_t[i] = ntc_t[i];
            }
        }
    }
    c->year_preset = 0;
    return 1;
}

int ce_etype_apply(ce_cfg *c, int engine_type, void (*board)(ce_cfg *))
{
    if (!find(engine_type))
        return 0;
    /* rusEFI resetConfigurationExt(): setDefaultEngineConfiguration (the base engine), the
       board's callback, then applyEngineType. cefi's defaults stand for rusEFI's base plus
       the board-independent car data; base_engine() sets the rest. */
    ce_cfg_defaults(c);
    base_engine(c);
    if (board)
        board(c);
    return ce_etype_preset(c, engine_type);
}
