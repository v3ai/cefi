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
 * BOARD_TUNE_BOARD, never a car preset), then the preset (applyEngineType), which assigns
 * only the fields its rusEFI function assigns: each row carries the set of those fields
 * (S_* bits), read from the rusEFI function's behaviour, not guessed from a value (a row value
 * equal to the base, like IM_ONE_COIL of setHondaObd1, is an assignment and wins over the
 * board; a field the function leaves alone, like the cylinders of setHondaObd1 or the geometry
 * of the GM e67 board's LS4 when type 91 is picked, keeps what the base and the board made).
 * The values of each row below and its set were taken from rusEFI itself: a scratch gtest
 * linked against rusEFI's unit-test objects (with the HW_HELLEN_MERCEDES/HYUNDAI/121_VAG and
 * HW_SUBARU_EG33 cases of applyEngineType switched on in a scratch copy of
 * engine_type_impl.cpp) ran resetConfigurationExt() for every row type: once plain (the
 * values; tests/test_etype.c asserts those numbers) and twice with a board callback that fills
 * the fields with two different poison values before applyEngineType (the set: a field comes
 * out equal in both runs only if the function assigns it).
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
 *   - the second cam's mode and offset (vvtMode[1], vvtOffsets[1]) are set as in rusEFI; its
 *     input is connected only on a board that wires one (PIN_CAM2, CE_BOARD_CAM_INPUTS), the
 *     inputs being the board's as rusEFI's camInputs[] are;
 *   - some presets keep rusEFI's trigger although cefi's decoder refuses it, ce_cfg_check
 *     says why (tests/test_etype.c lists them): FORD_INLINE_6_1995 (6 teeth on the cam, none
 *     missing), GM_SBC (8 teeth on the cam, none missing) and MIATA_PROTEUS_TCU (10 teeth, none
 *     missing: a transmission controller, no engine) have no single sync tooth; GY6_139QMB is
 *     one cylinder on a crank wheel, which needs a cam signal for 720 degree sync in cefi;
 *     HONDA_K syncs on the exhaust cam (engineSyncCam), so it needs a board with a second cam
 *     input (hellen-honda-k has it);
 *   - the cam inputs are fitted last (ce_etype_fit_cams): rusEFI keeps the board's camInputs[] under every preset and
 *     its decoder skips what it cannot use; cefi's check refuses such a tune, so a preset disconnects input 1 under a
 *     two-wheel trigger (cefi's second trigger channel is the board's cam channel, input 1), all inputs on a two-stroke,
 *     an input whose cam has no VVT mode, input 1 under the MAP cam (Harley), input 3 without input 1, and all of
 *     them when the engine sync cam lost its input so; the inputs past the board's (CE_BOARD_CAM_INPUTS) go too;
 *   - a row that assigns cylindersCount and not firingOrder (46 ET_DODGE_NEON_2003) takes its own 1-3-4-2 where the
 *     board's order does not fit the count (the GM e67's V8: rusEFI would keep the V8 order on 4 cylinders);
 *   - rusEFI's IM_TWO_COILS (BMW M73) becomes wasted spark;
 *   - DODGE_NEON_1995, FORD_ASPIRE_1996, MRE_SUBARU_EJ18 and SUBARU_2011 (S_CYL rows 2, 3, 37,
 *     56): rusEFI's functions assign only the firing order and leave cylindersCount alone, so
 *     on a base 4-cylinder engine they are consistent, on an 8-cylinder board they give an
 *     invalid tune (8 cylinders, firing order 1-3-4-2). cefi sets 4 cylinders to match the
 *     4-cylinder firing order, so the result is always a valid tune. (The poison runs that
 *     derived the sets poisoned cylindersCount = 4, which hides this; the other rows' sets
 *     are unaffected.)
 *   - values outside the range of cefi's field are clamped and the row says so:
 *     GY6 72 cc -> 100 cc, cranking 1100 rpm -> 1000 rpm; cranking timing angles outside
 *     -10..30 degrees (Ford Aspire -37, Neon 2003 -710) are not applied; injector flow is
 *     rounded to whole cc/min (Dodge Ram 243.6, GM SBC 482.5, Genesis 354.19 / 629.03);
 *   - the MAP sensor calibration is applied when the preset names a MAP sensor type that
 *     is a straight line through two points (Denso 183 has a negative pressure at 0 V
 *     and is not applied), or sets a custom MAP (setCustomMap); a preset that does not name
 *     a MAP sensor keeps the board's (rusEFI's base MT_MPX4250 is the board's job here);
 *   - thermistors: a preset that names the sensor's three resistance points gets the
 *     voltage table of that curve (ntc_r[]: the resistance at the 16 temperatures of hellen.h's
 *     tables, 150 C down to -40 C, from the Steinhart-Hart fit through the three points,
 *     committed) computed with the BOARD's front end (pull-up, and for a loaded one a Thevenin source:
 *     BOARD_NTC_PULLUP / BOARD_NTC_VSUP_MV), not the preset's: rusEFI forces the
 *     board's pull-up after the load (Hellen/uaEFI 4700 via setDefaultHellenAtPullUps,
 *     hellen88bmw/hellen128 2700, Proteus 2700), so the curve runs with that. A board that
 *     forces none (Frankenso) takes the pull-up the preset's function sets
 *     (Miata NA family, Neon 1995, Ford inline 6, Toyota JZ 2700; setDodgeSensor 10000 for
 *     the Neon 2003 and 2700 for the Dodge Ram), else 2700. The curves are the Miata NA
 *     family, DODGE_NEON_1995 (CLT only), FORD_INLINE_6_1995, TOYOTA_2JZ_GTE_VVTi,
 *     setDodgeSensor (ET_DODGE_NEON_2003, DODGE_RAM), setGmCltSensor (GM LS, GM SBC),
 *     setAtSensor (Mercedes M111 / Hellen Mercedes 4 cyl) and setCommonNTCSensorParameters
 *     (Miata NB);
 *   - TPS calibration is applied as voltages: rusEFI's tpsMin/tpsMax count 1/200 V
 *     (PACK_MULT_RAW_VOLTAGE 0.005, convertVoltageTo10bitADC), so counts * 5 = mV;
 *   - cefi's VE, ignition, lambda, idle and other tables are not rusEFI's (rusEFI's
 *     canned per-engine tables are in the *_canned*.cpp files and are not translated).
 * The "unmapped" note of a row lists the rusEFI settings of the preset cefi's tune has
 * no field for, by rusEFI's names, and what of the rest is not applied. The fields of tune pages 2
 * and 4 (rusEFI's names: idle, ETB, sensors, gears, GDI, CAN, fans ...) are in ce_etype_p2.c.
 */
#include <string.h>
#include "ce_etype.h"
#include "ce_tt.h"
#include "ce_tcam.h"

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
#define V_MAPTWIN 13 /* VVT_MAP_V_TWIN: the cam phase from the MAP signal, no cam input */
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

/* The fields a preset function assigns (set of a row): derived from rusEFI's functions, not
   from comparing a value with the base. Obtained with a rusEFI harness that fills each of
   these fields with a poison value after setDefaultEngineConfiguration and before
   applyEngineType, twice with different poison values: a field the function assigns comes
   out equal in both runs (even when it equals the base, e.g. IM_ONE_COIL of setHondaObd1,
   setFordAspireEngineConfiguration, setVwAba, setEngineBMW_M73_microRusEfi), a field it does
   not touch comes out as the poison. A preset applies exactly these fields; the rest of the
   tune stays as the base engine and the board left it. */
#define S_CYL    0x00000001UL   /* cylindersCount */
#define S_CC     0x00000002UL   /* displacement */
#define S_FO     0x00000004UL   /* firingOrder */
#define S_TRIG   0x00000008UL   /* trigger.type, skippedWheelOnCam, custom tooth counts */
#define S_OFF    0x00000010UL   /* globalTriggerAngleOffset */
#define S_IGN    0x00000020UL   /* ignitionMode */
#define S_INJ    0x00000040UL   /* injectionMode */
#define S_FLOW   0x00000080UL   /* injector.flow */
#define S_REV    0x00000100UL   /* rpmHardLimit */
#define S_CRANK  0x00000200UL   /* cranking.rpm */
#define S_LOAD   0x00000400UL   /* fuelAlgorithm */
#define S_V1     0x00000800UL   /* vvtMode[0] (and its cam input) */
#define S_VO1    0x00001000UL   /* vvtOffsets[0] */
#define S_INV    0x00002000UL   /* invertPrimaryTriggerSignal */
#define S_INVC   0x00004000UL   /* invertCamVVTSignal */
#define S_MAP    0x00008000UL   /* map.sensor.type (and a custom MAP's points) */
#define S_CADV   0x00010000UL   /* crankingTimingAngle */
#define S_DWELL  0x00020000UL   /* ignitionDwellForCrankingMs */
#define S_FANON  0x00040000UL   /* fanOnTemperature */
#define S_FANOFF 0x00080000UL   /* fanOffTemperature */
#define S_RAIL   0x00100000UL   /* injectorCompensationMode and fuelReferencePressure */
#define S_TPS    0x00200000UL   /* tpsMin, tpsMax */
#define S_KNOCK  0x00400000UL   /* enableSoftwareKnock = true */
#define S_CLT    0x00800000UL   /* clt.config points (curve clt_c) */
#define S_IAT    0x01000000UL   /* iat.config points (curve iat_c) */
#define S_V2     0x02000000UL   /* vvtMode[1] (and its cam input, on a board that has one) */
#define S_VO2    0x04000000UL   /* vvtOffsets[1] */

typedef struct {
    p_u8 id;
    const char *name;     /* engine_type_e */
    const char *fn;       /* rusEFI preset function */
    p_u32 set;            /* S_*: the fields the function assigns */
    p_u8 cyl;
    p_u16 cc;             /* displacement, cc (rusEFI litres) */
    const p_u8 *fo;       /* firing order */
    p_u8 tt;              /* rusEFI trigger_type_e */
    p_u8 cam;             /* skippedWheelOnCam */
    p_u16 teeth, skip;    /* customTotalToothCount, customSkippedToothCount */
    p_s16 off;            /* globalTriggerAngleOffset, degrees */
    p_u8 ign, inj;        /* ignition_mode_e (I_*), injection_mode_e (J_*) */
    p_u16 flow;           /* injector.flow, cc/min */
    p_u16 rev;            /* rpmHardLimit */
    p_u16 crank;          /* cranking.rpm */
    p_u8 load;            /* L_* */
    p_u8 v1, v2;          /* vvtMode[0], vvtMode[1] */
    p_s16 vo1, vo2;       /* vvtOffsets[0..1], degrees */
    p_u8 inv;             /* bit 0 invertPrimaryTriggerSignal, bit 1 invertCamVVTSignal */
    p_u8 map;             /* M_*; with S_MAP, M_NONE = a sensor cefi cannot hold: the board's stays */
    p_s16 cadv;           /* crankingTimingAngle, degrees; NS = outside cefi's range, not applied */
    p_u8 dwell;           /* ignitionDwellForCrankingMs */
    p_s16 fan_on, fan_off;/* fanOn/OffTemperature, C */
    p_u16 rail;           /* fuelReferencePressure (0.1 kPa) with ICM_FixedRailPressure; 0 with S_RAIL =
                             another compensation mode (GDI), not mapped */
    p_u16 tps0, tps1;     /* tpsMin/tpsMax as volts (mV) */
    p_u8 clt_c, iat_c;    /* thermistor curve (ntc_cv[] index, 1..) the function sets for CLT / IAT */
    p_u16 pu;             /* the function's own pull-up for the curve (bias_resistor), ohm; 0 = it
                             leaves the pull-up alone */
    p_u16 cm[4];          /* M_CUSTOM: mV, 0.1 kPa, mV, 0.1 kPa */
    const char *unmapped;
} row;

#define NS 100            /* crankingTimingAngle not set */
#define NOCM { 0, 0, 0, 0 }
/* rusEFI's base engine: setDefaultBaseEngine() and friends */
#define B_CYL 4
#define B_CC 2000
#define B_TT CE_TT_TOOTHED_WHEEL_60_2

/* id, name, fn, set, cyl, cc, fo, tt, cam, teeth, skip, off, ign, inj, flow, rev, crank, load,
   v1, v2, vo1, vo2, inv, map, cadv, dwell, fan_on, fan_off, rail, tps0, tps1, clt_c, iat_c,
   pu, cm, unmapped. A column whose bit is not in `set` holds rusEFI's base value and is not
   used. */
static const row rows[] = {
    { 0, "DEFAULT_FRANKENSO", "setFrankensoConfiguration",
      S_TRIG|S_LOAD,
      B_CYL, B_CC, fo_1342, CE_TT_ONE_PLUS_ONE, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550,
      L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 2700, NOCM,
      "pins and analog channels" },
    { 1, "MIATA_PROTEUS_TCU", "setMiataNB2_Proteus_TCU",
      S_TRIG,
      B_CYL, B_CC, fo_1342, CE_TT_TOOTHED_WHEEL, 0, 10, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550,
      L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "tcu_solenoid1, tcu_solenoid2, pins and analog channels" },
    { 2, "DODGE_NEON_1995", "setDodgeNeon1995EngineConfiguration",
      S_CYL|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_LOAD|S_CADV|S_CLT,
      B_CYL, B_CC, fo_1342, CE_TT_DODGE_NEON_1995, 0, 0, 0, 137, I_WASTED, J_SEQ, 200, 7000,
      550, L_ALPHA, 0, 0, 0, 0, 0, M_NONE, 0, 0, 0, 0, 0, 0, 0, 2, 0, 2700, NOCM,
      "rusEFI leaves cylindersCount alone; cefi sets 4 to match the 4-cylinder firing order; crankingInjectionMode, camSyncOnSecondCrankRevolution, canned ignition tables" },
    { 3, "FORD_ASPIRE_1996", "setFordAspireEngineConfiguration",
      S_CYL|S_FO|S_TRIG|S_OFF|S_IGN|S_CADV,
      B_CYL, B_CC, fo_1342, CE_TT_FORD_ASPIRE, 0, 0, 0, 175, I_SINGLE, J_SEQ, 200, 7000, 550,
      L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "rusEFI leaves cylindersCount alone; cefi sets 4 to match the 4-cylinder firing order. crankingTimingAngle -37 (outside cefi's -10..30 degrees)" },
    { 5, "GM_SBC_GEN3", "setGmLs4",
      S_CYL|S_CC|S_FO|S_OFF|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_V1|S_INV|S_MAP|S_RAIL|S_TPS|S_CLT,
      8, 6200, fo_18726543, B_TT, 0, 0, 0, 86, I_WASTED, J_BATCH, 400, 6000, 400, L_SD, V_BOSCH,
      0, 0, 0, 1, M_GM1, NS, 0, 0, 0, 4000, 4400, 645, 6, 0, 0, NOCM,
      "uaEFI variant (wasted spark, primary trigger inverted: setGmLs4 does this only under HW_HELLEN_UAEFI; on a Proteus rusEFI keeps one coil and no inversion, cefi applies it on every board); crankingInjectionMode, tChargeAirIncrLimit, tChargeAirDecrLimit, pins and analog channels, Lua script" },
    { 6, "HARLEY", "setHarley",
      S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_V1|S_MAP,
      2, 1900, fo_12, CE_TT_TOOTHED_WHEEL_32_2, 0, 0, 0, 0, I_COP, J_SEQ, 200, 7000, 550, L_SD,
      V_MAPTWIN, 0, 0, 0, 0, M_CUSTOM, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, { 790, 200, 4000, 1013 },
      "minimumIgnitionTiming, maximumIgnitionTiming, pins and analog channels, Lua script" },
    { 7, "FORD_INLINE_6_1995", "setFordInline6",
      S_CYL|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_CLT|S_IAT,
      6, B_CC, fo_153624, CE_TT_TOOTHED_WHEEL, 1, 6, 0, 0, I_SINGLE, J_BATCH, 200, 7000, 550,
      L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 3, 3, 2700, NOCM,
      "crankingInjectionMode, pins and analog channels" },
    { 8, "GY6_139QMB", "setGy6139qmbDefaultEngineConfiguration",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_REV|S_CRANK,
      1, 100, fo_1, CE_TT_TOOTHED_WHEEL, 0, 8, 1, 45, I_SINGLE, J_SEQ, 200, 9000, 1000, L_SD, 0,
      0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "72 cc and 1100 cranking rpm are outside cefi's field ranges (100 cc and 1000 rpm used)" },
    { 9, "POLARIS_RZR", "setMaverickX3",
      S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_FLOW|S_V1|S_VO1|S_FANON|S_FANOFF|S_TPS,
      3, 900, fo_123, CE_TT_TOOTHED_WHEEL_36_2, 0, 0, 0, 0, I_COP, J_SEQ, 320, 7000, 550, L_SD,
      V_SINGLE, 0, 116, 0, 0, M_NONE, NS, 0, 87, 82, 0, 490, 4630, 0, 0, 0, NOCM,
      "startButtonSuppressOnStartUpMs, isForcedInduction, canned ignition/VE tables, Lua script" },
    { 10, "MAZDA_MIATA_NA96", "setMazdaMiata96",
S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_MAP|S_CADV|S_DWELL|S_TPS|S_CLT|S_IAT,
      4, 1839, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0, I_WASTED, J_SEQ, 265, 7200, 400, L_SD,
      0, 0, 0, 0, 0, M_MPXH64, 6, 4, 0, 0, 0, 500, 3250, 1, 1, 2700, NOCM,
      "compressionRatio, displayLogicLevelsInEngineSniffer, dynoCarCarMassKg, canned MAF/ignition/VE tables" },
    { 12, "MITSUBISHI_3A92", "setMitsubishi3A92",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_V1|S_VO1,
      3, 1200, fo_123, CE_TT_36_2_1_1, 0, 0, 0, -360, I_COP, J_SEQ, 200, 7000, 550, L_SD,
      V_3A92, 0, 316, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "crankingInjectionMode" },
    { 13, "TOYOTA_1NZ_FE", "setToyota1NZFE",
      S_CC|S_OFF|S_IGN|S_V1|S_VO1,
      B_CYL, 1500, fo_1342, B_TT, 0, 0, 0, 230, I_COP, J_SEQ, 200, 7000, 550, L_SD, V_4_1, 0,
      316, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none" },
    { 14, "FORD_ESCORT_GT", "setFordEscortGt",
      S_CC|S_TRIG|S_OFF|S_IGN|S_LOAD|S_CADV,
      B_CYL, 1839, fo_1342, CE_TT_MAZDA_DOHC_1_4, 0, 0, 0, -37, I_COP, J_SEQ, 200, 7000, 550,
      L_SD, 0, 0, 0, 0, 0, M_NONE, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "pins and analog channels" },
    { 16, "BMW_N52", "bmwN52",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_V1|S_TPS|S_V2,
      6, 3000, fo_153624, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90, I_COP, J_SEQ, 200, 7000, 550,
      L_SD, V_VANOS, V_VANOS, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 4545, 580, 0, 0, 0, NOCM,
      "Lua script" },
    { 17, "TCU_4R70W", "configureTcu4R70W",
      0,
      B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0,
      0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "tcu_solenoid1, tcu_solenoid2, tcu_rangeInput2, tcu_rangeInput3, tcu_rangeInputMode2, tcu_rangeInputMode3, tcu_rangeAnalogInput1, pins and analog channels" },
    { 20, "MAZDA_MIATA_NC", "setMazdaMiataNC",
      S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_FLOW|S_LOAD|S_V1|S_DWELL|S_RAIL,
      B_CYL, 2000, fo_1342, CE_TT_36_2_2_2, 0, 0, 0, 0, I_COP, J_SEQ, 210, 7000, 550, L_SD,
      V_MAZDAL, 0, 0, 0, 0, M_NONE, NS, 4, 0, 0, 3800, 0, 0, 0, 0, 0, NOCM,
      "none" },
    { 22, "BMW_M52", "bmwM52",
      S_CYL|S_CC|S_FO|S_IGN,
      6, 3000, fo_153624, B_TT, 0, 0, 0, 0, I_WASTED, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0,
      0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none" },
    { 27, "GM_SBC_GEN4", "setGmLs4",
      S_CYL|S_CC|S_FO|S_OFF|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_V1|S_INV|S_MAP|S_RAIL|S_TPS|S_CLT,
      8, 6200, fo_18726543, B_TT, 0, 0, 0, 86, I_WASTED, J_BATCH, 400, 6000, 400, L_SD, V_BOSCH,
      0, 0, 0, 1, M_GM1, NS, 0, 0, 0, 4000, 4400, 645, 6, 0, 0, NOCM,
      "uaEFI variant (wasted spark, primary trigger inverted: setGmLs4 does this only under HW_HELLEN_UAEFI; on a Proteus rusEFI keeps one coil and no inversion, cefi applies it on every board); crankingInjectionMode, tChargeAirIncrLimit, tChargeAirDecrLimit, pins and analog channels, Lua script" },
    { 29, "SACHS", "setSachs",
      S_CYL|S_CC|S_FO|S_TRIG,
      1, 100, fo_1, CE_TT_TOOTHED_WHEEL, 0, 50, 2, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0,
      0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "engineChartSize 400 is clamped to 300" },
    { 31, "UNUSED31", "setEngineBMW_M73_microRusEfi",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_CRANK|S_LOAD|S_V1|S_CADV|S_TPS,
      6, 2700, fo_153624, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90, I_SINGLE, J_BATCH, 180, 7000,
      350, L_ALPHA, V_SINGLE, 0, 0, 0, 0, M_NONE, 15, 0, 0, 0, 0, 4455, 885, 0, 0, 0, NOCM,
      "as BMW_M73_MRE (rusEFI reaches setEngineBMW_M73_microRusEfi through the same case group as 50 and 51 when HW_MICRO_RUSEFI is defined, as in the unit-test build)" },
    { 32, "VW_ABA", "setVwAba",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_FLOW|S_LOAD|S_MAP|S_CADV|S_TPS,
      B_CYL, 2000, fo_1342, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 93, I_SINGLE, J_SEQ, 320, 7000,
      550, L_SD, 0, 0, 0, 0, 0, M_GM3, 10, 0, 0, 0, 0, 3700, 675, 0, 0, 2700, NOCM,
      "canned ignition/VE/lambda tables, pins and analog channels" },
    { 33, "ME17_9_MISC", "setSlingshot",
      S_CYL|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_V1|S_INVC|S_MAP,
      B_CYL, B_CC, fo_1432, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 0, 110, I_WASTED, J_SEQ, 200, 7000,
      550, L_SD, V_BOSCH, 0, 0, 0, 2, M_CUSTOM, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, { 300, 200, 4650,
      2500 },
      "ECU variant: the unit-test build, which includes the Proteus cam inversion; twoWireBatchIgnition, startRequestPinInverted, pins and analog channels" },
    { 34, "MAZDA_MIATA_NA6", "setMazdaMiataNA6",
      S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_MAP|S_CADV|S_TPS|S_CLT|S_IAT,
      4, 1600, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0, I_WASTED, J_BATCH, 212, 7200, 400,
      L_SD, 0, 0, 0, 0, 0, M_MPX4250, 10, 0, 0, 0, 0, 500, 3250, 1, 1, 2700, NOCM,
      "compressionRatio, dynoCarCarMassKg, canned MAF/ignition/VE tables" },
    { 35, "POLARIS", "setSlingshot",
      S_CYL|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_V1|S_INVC|S_MAP,
      B_CYL, B_CC, fo_1432, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 0, 110, I_WASTED, J_SEQ, 200, 7000,
      550, L_SD, V_BOSCH, 0, 0, 0, 2, M_CUSTOM, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, { 300, 200, 4650,
      2500 },
      "as ME17_9_MISC" },
    { 36, "HELLEN_128_MERCEDES_4_CYL", "setHellenMercedes128_4_cyl",
      S_CYL|S_CC|S_FO|S_OFF|S_IGN|S_INJ|S_FLOW|S_V1|S_MAP|S_TPS|S_KNOCK|S_CLT|S_IAT,
      B_CYL, 2295, fo_1342, B_TT, 0, 0, 0, 109, I_COP, J_SEQ, 196, 7000, 550, L_SD, V_SINGLE, 0,
      0, 0, 0, M_CUSTOM, NS, 0, 0, 0, 0, 4455, 345, 7, 8, 0, { 300, 200, 4650, 2500 },
      "crankingInjectionMode, camSyncOnSecondCrankRevolution, dynoCarCarMassKg, pins and analog channels" },
    { 37, "MRE_SUBARU_EJ18", "setSubaruEJ18_MRE",
      S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ,
      B_CYL, 1800, fo_1324, CE_TT_VVT_SUBARU_7_WITHOUT_6, 0, 0, 0, 0, I_WASTED, J_SEQ, 200,
      7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "rusEFI leaves cylindersCount alone; cefi sets 4 to match the 4-cylinder firing order" },
    { 39, "PROTEUS_VW_B6", "setProteusVwPassatB6",
      S_CYL|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_V1|S_VO1|S_INVC|S_MAP|S_RAIL|S_TPS,
      B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 1200, 7000, 550, L_SD, V_BOSCH, 0,
      180, 0, 2, M_BOSCH25, NS, 0, 0, 0, 0, 4450, 350, 0, 0, 0, NOCM,
      "crankingInjectionMode, isPhaseSyncRequiredForIgnition, canned VE tables, pins and analog channels, Lua script" },
    { 40, "FRANKENSO_BMW_M73_F", "setBMW_M73_TwoCoilUnitTest",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_FLOW|S_CRANK|S_LOAD|S_V1|S_CADV,
      12, 5400, fo_m73, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90, I_TWO, J_SEQ, 180, 7000, 350,
      L_ALPHA, V_SINGLE, 0, 0, 0, 0, M_NONE, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "IM_TWO_COILS is cefi wasted spark; canned VE tables, pins and analog channels" },
    { 41, "FRANKENSO_MIATA_NA6_MAP", "setMiataNA6_MAP_Frankenso",
      S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_LOAD|S_MAP|S_CADV|S_TPS|S_CLT|S_IAT,
      4, 1600, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0, I_WASTED, J_BATCH, 212, 7200, 400,
      L_SD, 0, 0, 0, 0, 0, M_GM3, 10, 0, 0, 0, 0, 500, 3250, 1, 1, 2700, NOCM,
      "compressionRatio, dynoCarCarMassKg, canned MAF/ignition/VE tables, pins and analog channels" },
    { 43, "HONDA_600", "setHonda600",
      S_CYL|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ,
      B_CYL, B_CC, fo_1342, CE_TT_HONDA_CBR_600, 0, 0, 0, 70, I_COP, J_SEQ, 200, 7000, 550,
      L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "crankingInjectionMode" },
    { 44, "TOYOTA_2JZ_GTE_VVTi", "setToyota_2jz_vics",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_V1|S_MAP|S_CLT|S_IAT,
      6, 3000, fo_153624, CE_TT_TOOTHED_WHEEL_36_2, 0, 0, 0, 155, I_WASTED, J_SEQ, 430, 7000,
      550, L_SD, V_3TOOTH, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 4, 4, 2700, NOCM,
      "custom MAP sensor type (rusEFI sets the type and no points: the board's MAP line stays); engineChartSize 450 is clamped to 300; twoWireBatchIgnition, pins and analog channels" },
    { 46, "ET_DODGE_NEON_2003", "setDodgeNeonNGCEngineConfiguration",
S_CYL|S_CC|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_LOAD|S_MAP|S_CADV|S_FANON|S_FANOFF|S_TPS|S_CLT|S_IAT,
      B_CYL, 1996, fo_1342, CE_TT_DODGE_NEON_2003_CAM, 0, 0, 0, 38, I_WASTED, J_SEQ, 199, 7000,
      550, L_SD, 0, 0, 0, 0, 0, M_NEON03, NS, 0, 92, 89, 0, 625, 3125, 5, 5, 10000, NOCM,
      "crankingTimingAngle -710 (outside cefi's -10..30 degrees); crankingInjectionMode, canned ignition/VE/lambda tables, pins and analog channels" },
    { 47, "GM_LCV", "setGmLcv",
      S_CYL|S_CC|S_FO|S_OFF|S_IGN|S_INJ|S_V1|S_MAP|S_RAIL|S_V2,
      B_CYL, 2500, fo_1342, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH,
      V_BOSCH, 0, 0, 0, M_GM1, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "crankingInjectionMode, camSyncOnSecondCrankRevolution, isPhaseSyncRequiredForIgnition, sentEtbType, EtbSentInput, pins and analog channels" },
    { 49, "GM_SBC_GEN5", "setGmSbcGen5",
      S_CYL|S_CC|S_FO|S_OFF|S_IGN|S_INJ|S_FLOW|S_V1|S_MAP|S_RAIL,
      8, 5300, fo_18726543, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 990, 7000, 550, L_SD, V_BOSCH, 0,
      0, 0, 0, M_GM1, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "crankingInjectionMode, camSyncOnSecondCrankRevolution, isPhaseSyncRequiredForIgnition, sentEtbType, EtbSentInput, pins and analog channels" },
    { 50, "BMW_M73_MRE", "setEngineBMW_M73_microRusEfi",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_CRANK|S_LOAD|S_V1|S_CADV|S_TPS,
      6, 2700, fo_153624, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90, I_SINGLE, J_BATCH, 180, 7000,
      350, L_ALPHA, V_SINGLE, 0, 0, 0, 0, M_NONE, 15, 0, 0, 0, 0, 4455, 885, 0, 0, 0, NOCM,
      "each of the two ECUs runs 6 of the 12 cylinders; enableVerboseCanTx, canned VE tables, pins and analog channels, Lua script" },
    { 51, "BMW_M73_MRE_SLAVE", "setEngineBMW_M73_microRusEfi",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_CRANK|S_LOAD|S_V1|S_CADV|S_TPS,
      6, 2700, fo_153624, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90, I_SINGLE, J_BATCH, 180, 7000,
      350, L_ALPHA, V_SINGLE, 0, 0, 0, 0, M_NONE, 15, 0, 0, 0, 0, 4455, 885, 0, 0, 0, NOCM,
      "as BMW_M73_MRE (the second ECU runs the other 6 cylinders)" },
    { 54, "MAVERICK_X3", "setMaverickX3",
      S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_FLOW|S_V1|S_VO1|S_FANON|S_FANOFF|S_TPS,
      3, 900, fo_123, CE_TT_TOOTHED_WHEEL_36_2, 0, 0, 0, 0, I_COP, J_SEQ, 320, 7000, 550, L_SD,
      V_SINGLE, 0, 116, 0, 0, M_NONE, NS, 0, 87, 82, 0, 490, 4630, 0, 0, 0, NOCM,
      "startButtonSuppressOnStartUpMs, isForcedInduction, canned ignition/VE tables, Lua script" },
    { 55, "GM_LTG", "setGmLtg",
      S_CYL|S_CC|S_FO|S_OFF|S_IGN|S_INJ|S_V1|S_RAIL|S_V2,
      B_CYL, 2000, fo_1342, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH,
      V_BOSCH, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "crankingInjectionMode, camSyncOnSecondCrankRevolution, isPhaseSyncRequiredForIgnition, sentEtbType, EtbSentInput, pins and analog channels" },
    { 56, "SUBARU_2011", "setSubaru2011",
      S_CYL|S_CC|S_FO|S_TRIG|S_INJ|S_V1|S_TPS|S_V2,
      B_CYL, 2500, fo_1324, CE_TT_36_2_2_2, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD,
      V_BOSCH, V_BOSCH, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 680, 3960, 0, 0, 0, NOCM,
      "rusEFI leaves cylindersCount alone; cefi sets 4 to match the 4-cylinder firing order" },
    { 62, "MRE_VW_B6", "setMreVwPassatB6",
      S_CYL|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_V1|S_VO1|S_INVC|S_MAP|S_RAIL|S_TPS,
      B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 1200, 7000, 550, L_SD, V_BOSCH, 0,
      180, 0, 2, M_BOSCH25, NS, 0, 0, 0, 0, 4450, 350, 0, 0, 0, NOCM,
      "crankingInjectionMode, isPhaseSyncRequiredForIgnition, canned VE tables, pins and analog channels, Lua script" },
    { 63, "PROTEUS_BMW_M73", "setEngineBMW_M73_Proteus",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_FLOW|S_CRANK|S_LOAD|S_V1|S_MAP|S_CADV|S_TPS,
      12, 5400, fo_m73, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90, I_TWO, J_SEQ, 180, 7000, 350,
      L_ALPHA, V_SINGLE, 0, 0, 0, 0, M_MPX4250, 15, 0, 0, 0, 0, 565, 4230, 0, 0, 0, NOCM,
      "IM_TWO_COILS is cefi wasted spark; startStopButtonMode, canned VE tables, pins and analog channels" },
    { 64, "DODGE_RAM", "setDodgeRam1996",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_FLOW|S_LOAD|S_MAP|S_CLT|S_IAT,
      8, 5200, fo_18436572, CE_TT_DODGE_RAM, 0, 0, 0, -50, I_SINGLE, J_SEQ, 244, 7000, 550,
      L_SD, 0, 0, 0, 0, 0, M_NEON03, NS, 0, 0, 0, 0, 0, 0, 5, 5, 2700, NOCM,
      "useStepperIdle, pins and analog channels" },
    { 65, "GM_LNF", "setGmLnf",
      S_CC|S_OFF|S_IGN|S_INJ|S_V1|S_RAIL|S_TPS,
      B_CYL, 2000, fo_1342, B_TT, 0, 0, 0, 90, I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0,
      0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 4400, 645, 0, 0, 0, NOCM,
      "crankingInjectionMode, camSyncOnSecondCrankRevolution, isPhaseSyncRequiredForIgnition, pins and analog channels" },
    { 66, "HONDA_OBD1", "setHondaObd1",
      S_CC|S_TRIG|S_OFF|S_IGN|S_FLOW|S_V1|S_MAP|S_RAIL|S_TPS,
      B_CYL, 1645, fo_1342, CE_TT_12_TOOTH_CRANK, 0, 0, 0, 80, I_SINGLE, J_SEQ, 248, 7000, 550,
      L_SD, V_SINGLE, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 2940, 620, 4595, 0, 0, 0, NOCM,
      "Denso 183 MAP (negative pressure at 0 V); pins and analog channels" },
    { 67, "FORD_ECOBOOST", "setFordEcoboost",
      S_CYL|S_FO|S_V2,
      B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, V_BOSCH,
      0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "the second cam's mode without a first cam (its input stays unconnected)" },
    { 68, "MERCEDES_M111", "setMercedesM111EngineConfiguration",
      S_CYL|S_CC|S_FO|S_OFF|S_IGN|S_INJ|S_FLOW|S_V1|S_MAP|S_TPS|S_KNOCK|S_CLT|S_IAT,
      B_CYL, 2295, fo_1342, B_TT, 0, 0, 0, 109, I_COP, J_SEQ, 196, 7000, 550, L_SD, V_SINGLE, 0,
      0, 0, 0, M_CUSTOM, NS, 0, 0, 0, 0, 4455, 345, 7, 8, 0, { 300, 200, 4650, 2500 },
      "crankingInjectionMode, camSyncOnSecondCrankRevolution, dynoCarCarMassKg, pins and analog channels" },
    { 69, "MAZDA_MIATA_NB2", "setMazdaMiataNB2",
S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_V1|S_VO1|S_DWELL|S_RAIL|S_TPS|S_CLT|S_IAT,
      B_CYL, 1839, fo_1342, CE_TT_MIATA_VVT, 0, 0, 0, 0, I_WASTED, J_SEQ, 265, 7200, 400, L_SD,
      V_MIATANB, 0, 98, 0, 0, M_NONE, NS, 4, 0, 0, 4000, 550, 3250, 9, 9, 0, NOCM,
      "dynoCarCarMassKg, canned MAF/ignition/VE tables" },
    { 70, "SUBARU_EG33", "setSubaruEG33Defaults",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_LOAD|S_TPS,
      6, 3300, fo_163254, CE_TT_SUBARU_SVX, 1, 0, 0, 114, I_COP, J_SEQ, 250, 6500, 400, L_MAF,
      0, 0, 0, 0, 0, M_NONE, NS, 0, 0, 0, 0, 900, 4695, 0, 0, 0, NOCM,
      "crankingInjectionMode, idleStepperReactionTime, pins and analog channels, Lua script" },
    { 72, "HELLEN_121_NISSAN_6_CYL", "setHellen121nissanVQ",
      S_CYL|S_CC|S_FO|S_TRIG|S_V1|S_VO1|S_INVC,
      6, 4000, fo_123456, CE_TT_NISSAN_VQ35, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD,
      V_VQ, 0, 157, 0, 2, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "canned MAF tables, Lua script" },
    { 77, "VAG_5_CYL", "setVag_5_cyl",
      S_CYL|S_CC|S_FO,
      5, 2500, fo_12453, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0,
      M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "engineMake only" },
    { 78, "HELLEN_121_VAG_V6_CYL", "setHellen121Vag_v6_cyl",
      S_CYL|S_CC|S_FO,
      6, 2700, fo_143625, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0,
      0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "pins and analog channels" },
    { 79, "HELLEN_121_VAG_VR6_CYL", "setHellen121Vag_vr6_cyl",
      S_CYL|S_FO,
      6, B_CC, fo_153624, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0,
      0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none" },
    { 80, "MAZDA_MIATA_NA94", "setMazdaMiataNA94",
S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_MAP|S_CADV|S_FANON|S_FANOFF|S_TPS|S_CLT|S_IAT,
      4, 1800, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0, I_WASTED, J_SEQ, 254, 7200, 400, L_SD,
      0, 0, 0, 0, 0, M_MPX4250, 10, 0, 100, 96, 0, 500, 3250, 1, 1, 2700, NOCM,
      "compressionRatio, dynoCarCarMassKg, canned MAF/ignition/VE tables" },
    { 81, "HELLEN_121_VAG_8_CYL", "setHellen121Vag_8_cyl",
      S_CYL|S_CC|S_FO,
      8, 4200, fo_15486372, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0,
      0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none" },
    { 82, "HELLEN_154_HYUNDAI_COUPE_BK1", "setGenesisCoupeBK1",
      S_CC|S_OFF|S_IGN|S_FLOW|S_LOAD|S_VO1|S_FANON|S_FANOFF|S_RAIL|S_TPS|S_KNOCK|S_VO2,
      B_CYL, 1998, fo_1342, B_TT, 0, 0, 0, 475, I_COP, J_SEQ, 354, 7000, 550, L_SD, 0, 0, -154,
      335, 0, M_NONE, NS, 0, 80, 75, 3792, 490, 4630, 0, 0, 0, NOCM,
      "isForcedInduction, displayLogicLevelsInEngineSniffer, Lua script" },
    { 83, "MAZDA_MIATA_NB1", "setMazdaMiataNB1",
      S_CYL|S_CC|S_FO|S_TRIG|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_V1|S_VO1|S_DWELL|S_TPS|S_CLT|S_IAT,
      B_CYL, 1839, fo_1342, CE_TT_MIATA_VVT, 0, 0, 0, 0, I_WASTED, J_SEQ, 256, 7200, 400, L_SD,
      V_MIATANB, 0, 98, 0, 0, M_NONE, NS, 4, 0, 0, 0, 500, 3250, 9, 9, 0, NOCM,
      "dynoCarCarMassKg, canned MAF/ignition/VE tables" },
    { 84, "HELLEN_121_NISSAN_4_CYL", "setHellen121nissanQR",
      S_CYL|S_CC|S_FO|S_TRIG|S_V1|S_VO1|S_INVC,
      B_CYL, 2000, fo_1342, CE_TT_NISSAN_QR25, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550,
      L_SD, V_VQ, 0, 157, 0, 2, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "pins and analog channels" },
    { 86, "MAZDA_MIATA_NB2_36", "setMazdaMiataNB2_36",
S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_REV|S_CRANK|S_V1|S_VO1|S_DWELL|S_RAIL|S_TPS|S_CLT|S_IAT,
      B_CYL, 1839, fo_1342, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 0, 76, I_WASTED, J_SEQ, 265, 7200,
      400, L_SD, V_MIATANB, 0, 98, 0, 0, M_NONE, NS, 4, 0, 0, 4000, 550, 3250, 9, 9, 0, NOCM,
      "dynoCarCarMassKg, canned MAF/ignition/VE tables" },
    { 88, "HELLEN_128_MERCEDES_6_CYL", "setHellenMercedes128_6_cyl",
      S_CYL|S_FO,
      6, B_CC, fo_143625, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0,
      0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none" },
    { 89, "HELLEN_128_MERCEDES_8_CYL", "setHellenMercedes128_8_cyl",
      S_CYL|S_FO,
      8, B_CC, fo_15426378, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0,
      0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none" },
    { 90, "HONDA_K", "setHondaK",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_V1|S_VO1|S_MAP|S_RAIL|S_TPS|S_V2|S_VO2,
      B_CYL, 2400, fo_1342, CE_TT_HONDA_K_CRANK_12_1, 0, 0, 0, 303, I_COP, J_SEQ, 310, 7000,
      550, L_SD, V_KINT, V_KEXH, -21, 183, 0, M_NONE, NS, 0, 0, 0, 3500, 500, 4150, 0, 0, 0,
      NOCM,
      "Denso 183 MAP (negative pressure at 0 V); displayLogicLevelsInEngineSniffer, crankingInjectionMode, camSyncOnSecondCrankRevolution, postCrankingFactor, postCrankingDurationBins" },
    { 91, "HONDA_OBD2A", "setProteusHondaOBD2A",
      0,
      B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0,
      0, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "none (the rusEFI function is empty: the base inline 4 stays)" },
    { 95, "HELLEN_154_HYUNDAI_COUPE_BK2", "setGenesisCoupeBK2",
      S_CC|S_OFF|S_IGN|S_FLOW|S_LOAD|S_VO1|S_FANON|S_FANOFF|S_RAIL|S_TPS|S_KNOCK|S_VO2,
      B_CYL, 1998, fo_1342, B_TT, 0, 0, 0, 475, I_COP, J_SEQ, 629, 7000, 550, L_SD, 0, 0, -154,
      335, 0, M_NONE, NS, 0, 80, 75, 5861, 490, 4630, 0, 0, 0, NOCM,
      "isForcedInduction, displayLogicLevelsInEngineSniffer, Lua script" },
    { 98, "GM_SBC", "setGmSbc",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_MAP|S_CLT,
      8, 5200, fo_18436572, CE_TT_TOOTHED_WHEEL, 1, 8, 0, 24, I_SINGLE, J_BATCH, 483, 7000, 550,
      L_SD, 0, 0, 0, 0, 0, M_GM1, NS, 0, 0, 0, 0, 0, 0, 6, 0, 0, NOCM,
      "crankingInjectionMode, useStepperIdle, stepper_dc_use_two_wires, pins and analog channels" },
    { 103, "PROTEUS_NISSAN_VQ35", "setProteusNissanVQ",
      S_CYL|S_CC|S_FO|S_TRIG|S_V1|S_VO1|S_INVC,
      6, 4000, fo_123456, CE_TT_NISSAN_VQ35, 0, 0, 0, 0, I_SINGLE, J_SEQ, 200, 7000, 550, L_SD,
      V_VQ, 0, 157, 0, 2, M_NONE, NS, 0, 0, 0, 0, 0, 0, 0, 0, 0, NOCM,
      "canned MAF tables, Lua script" },
    { 104, "HYUNDAI_PB", "setHyundaiPb",
      S_CYL|S_CC|S_FO|S_TRIG|S_OFF|S_IGN|S_INJ|S_FLOW|S_LOAD|S_V1|S_VO1|S_MAP|S_RAIL|S_TPS|S_KNOCK|S_V2|S_VO2,
      B_CYL, 1600, fo_1342, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 115, I_COP, J_SEQ, 1214, 7000,
      550, L_SD, V_SINGLE, V_SINGLE, 227, 50, 0, M_CUSTOM, NS, 0, 0, 0, 0, 490, 4630, 0, 0, 0, { 790,
      200, 4000, 1013 },
      "wueAnalyzeTargetTable, crankingInjectionMode, rethrowHardFault, isPhaseSyncRequiredForIgnition, startStopButtonMode, canned ignition/VE/lambda tables, pins and analog channels, Lua script" }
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
    { 4, "MRE_SECONDARY_CAN", "mreSecondaryCan: " W_BODY },
    { 11, "FORD_COYOTE", W_NOTHING },
    { 15, "FUEL_BENCH", "fuelBenchMode: a bench mode for the fuel pump and injectors" },
    { 18, "TEST_33816", "setTest33816EngineConfiguration: " W_TEST },
    { 19, "TEST_ROTARY", "setRotary: a Wankel (cefi has no rotary mode)" },
    { 21, "ET_BOSCH_QUICK_START", "setTestEngineBoschQuickStart: " W_TEST },
    { 23, "MRE_BODY_CONTROL", "mreBCM: " W_BODY },
    { 24, "ET_TEST_WITH_BOSCH_QUICK_START", "setTestEngineWithBoschQuickStartCam: " W_TEST },
    { 25, "PROTEUS_LUA_DEMO", "proteusLuaDemo: a Lua demo on a Proteus (Lua pins and script, no engine data)" },
    { 26, "TEST_ENGINE", "setTestEngineConfiguration: " W_TEST },
    { 28, "TEST_CRANK_ENGINE", "setTestCrankEngineConfiguration: " W_TEST },
    { 30, "PROTEUS_ANALOG_PWM_TEST", "setProteusAnalogPwmTest: " W_TEST },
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
    { 71, "HELLEN_121_VAG_4_CYL", "rusEFI applies nothing: the hellen121vag board sets this engine in its own setBoardDefaultConfiguration (offset 93, Bosch quick start cam, Bosch 2.5 bar MAP, knock, coils): the hellen121vag board tune carries it" },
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

/* settings only a few presets assign */
#define MORE_SYNC 0     /* engineSyncCam */
#define MORE_OFF3 1     /* vvtOffsets[2], degrees */
#define MORE_MAXRPM 2   /* maxCamPhaseResolveRpm */
#define MORE_WWTAU 3    /* wwaeTau, 0.01 s: the Miatas' (rusEFI's base is 0) */
static const struct {
    p_u8 id, what;
    p_s16 v;
} more[] = {
    { 10, MORE_WWTAU, 10 },      /* setMazdaMiata96(), setCommonMazdaNB() */
    { 69, MORE_WWTAU, 10 },
    { 83, MORE_WWTAU, 10 },
    { 86, MORE_WWTAU, 10 },
    { 12, MORE_MAXRPM, 30 },     /* setMitsubishi3A92() */
    { 72, MORE_OFF3, -203 },     /* setNissanVqEngineConfig() */
    { 90, MORE_SYNC, 1 },        /* setHondaK(): SC_Exhaust_First */
    { 103, MORE_OFF3, -203 }
};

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

/* Thermistor curves of the presets. rusEFI's presets name a thermistor by three (temperature,
   resistance) points (config.tempC_1..3, resistance_1..3) and the converter fits a
   Steinhart-Hart curve through them (thermistors.cpp); the board's pull-up (bias_resistor)
   then gives the voltage at the pin. cefi's tables are voltages at the pin, so the pull-up
   matters: rusEFI forces the board's pull-up after every load (Hellen and uaEFI boards:
   setDefaultHellenAtPullUps() in custom_board_ConfigOverrides, 4700 ohm; hellen88bmw and
   hellen128 2700; Proteus PROTEUS_DEFAULT_AT_PULLUP 2700), so a preset's curve runs with the
   board's pull-up, not the preset's. The tables below are the resistance of each curve at the
   16 temperatures of hellen.h's tables (ntc_t: 150 C down to -40 C, 0.1 C), in 0.1 ohm, from
   the Steinhart-Hart fit through the three points listed (computed once offline, committed;
   clamped to 1 ohm .. 10 Mohm where the fit runs away outside its points); the voltage at the
   pin is 5 V * R / (R + pull-up), computed when the preset is applied. Index = curve number
   (clt_c / iat_c of a row, 1..NTC_N). */
#define NTC_N 9
static const p_s16 ntc_t[16] = { 1500, 1300, 1150, 1000, 900, 800, 700, 600, 500, 400, 300, 200,
                                 100, 0, -200, -400 };
static const p_u32 ntc_r[NTC_N][16] = {
    /* 1  Miata NA (mazda_miata_1_6.cpp, mazda_miata_na8.cpp, mazda_miata_vvt.cpp): -20/40/80 C = 16150/1150/330 ohm */
    { 662UL, 988UL, 1373UL, 1959UL, 2524UL, 3300UL, 4385UL, 5928UL, 8170UL, 11500UL, 16568UL,
      24492UL, 37258UL, 58519UL, 161500UL, 535916UL },
    /* 2  Dodge Neon 1995 (dodge_neon.cpp:45): 0/30/100 C = 32500/7550/700 ohm */
    { 2159UL, 3328UL, 4752UL, 7000UL, 9239UL, 12408UL, 16984UL, 23742UL, 33977UL, 49910UL,
      75500UL, 118058UL, 191695UL, 325000UL, 1094486UL, 4878758UL },
    /* 3  Ford inline 6 (ford_1995_inline_6.cpp:46): -10/60/120 C = 160310/7700/1180 ohm */
    { 5499UL, 9048UL, 13536UL, 20825UL, 28225UL, 38816UL, 54217UL, 77000UL, 111321UL, 164044UL,
      246744UL, 379413UL, 597441UL, 965184UL, 2743786UL, 8889138UL },
    /* 4  Toyota JZ (toyota_jz.cpp:50): -20/40/120 C = 15000/1200/200 ohm */
    { 1257UL, 1698UL, 2179UL, 2864UL, 3489UL, 4310UL, 5409UL, 6907UL, 9000UL, 12000UL, 16434UL,
      23226UL, 34088UL, 52392UL, 150000UL, 674913UL },
    /* 5  setDodgeSensor (thermistors.cpp:16): -40/30/120 C = 336660/7550/390 ohm */
    { 1909UL, 3038UL, 4439UL, 6682UL, 8938UL, 12148UL, 16801UL, 23676UL, 34055UL, 50092UL,
      75500UL, 116883UL, 186347UL, 306878UL, 930221UL, 3366600UL },
    /* 6  setGmCltSensor (thermistors.cpp): -40/40/130 C = 100000/1459/70 ohm */
    { 417UL, 700UL, 1065UL, 1669UL, 2294UL, 3204UL, 4549UL, 6578UL, 9695UL, 14590UL, 22448UL,
      35370UL, 57177UL, 95013UL, 287518UL, 1000000UL },
    /* 7  setAtSensor CLT (thermistors.cpp; Mercedes M111, Hellen Mercedes): 0/30/50 C = 5750/1750/750 ohm */
    { 10UL, 20UL, 139UL, 500UL, 973UL, 1741UL, 2939UL, 4765UL, 7500UL, 11549UL, 17500UL,
      26206UL, 38921UL, 57500UL, 124742UL, 272382UL },
    /* 8  setAtSensor IAT (thermistors.cpp): 0/22/100 C = 7400/2180/180 ohm */
    { 686UL, 974UL, 1304UL, 1800UL, 2275UL, 2928UL, 3847UL, 5177UL, 7165UL, 10252UL, 15279UL,
      23967UL, 40197UL, 74000UL, 442620UL, 100000000UL },
    /* 9  setCommonNTCSensorParameters (thermistors.cpp): -20/23.8889/120 C = 18000/2100/100 ohm */
    { 512UL, 791UL, 1129UL, 1657UL, 2179UL, 2908UL, 3947UL, 5455UL, 7690UL, 11079UL, 16347UL,
      24761UL, 38606UL, 62154UL, 180000UL, 623329UL }
};

/* the voltage at the pin (mV) of a thermistor of `r10` (0.1 ohm) fed from a Thevenin source of
   `vth` mV behind `pu` ohm: vth * R / (R + pu), computed as vth - vth * pu / (R + pu). No
   float, no overflow in 32 bits (unsigned long): vth * pu * 10 <= 5000 * 80000 * 10 = 4.0e9
   < 4.29e9 for vth <= 5000 and pu <= 80000 (the base pull-ups are 2700..4700). Plain 5 V
   and a pull-up is vth 5000. */
static p_s16 ntc_mv(p_u32 r10, p_u32 pu, p_u32 vth)
{
    unsigned long p10 = (unsigned long)pu * 10UL;
    unsigned long den = (unsigned long)r10 + p10;
    unsigned long drop = ((unsigned long)vth * p10 + den / 2UL) / den;

    return (p_s16)((unsigned long)vth - drop);
}

/* rusEFI's base engine: setDefaultEngineConfiguration() and what it calls
   (default_base_engine.cpp, default_fuel.cpp, default_ignition.cpp, default_cranking.cpp,
   engine_configuration.cpp setDefaultBaseEngine/setInline4/setCrankOperationMode). Run before
   the board's callback, as in rusEFI: a preset applies only the fields its function assigns, so
   every other field is what this leaves and the board changes. The MAP sensor and the
   thermistor and TPS calibration are not set here: they are the board's (rusEFI's base
   MT_MPX4250 and the board's pull-up). */
static void base_engine(ce_cfg *c)
{
    static const p_u8 fo[4] = { 1, 3, 4, 2 };

    c->cylinders = B_CYL;                  /* setInline4(): 4 cylinders, 2 litres, 1-3-4-2 */
    c->displacement_cc = B_CC;
    memset(c->firing_order, 0, sizeof(c->firing_order));
    memcpy(c->firing_order, fo, sizeof(fo));
    c->trigger_type = CE_TRIG_RUSEFI;      /* trigger.type TT_TOOTHED_WHEEL_60_2, one tooth set */
    c->trig_rusefi = B_TT;
    c->trig_rf_cam = 0;
    c->trig_rf_teeth = 0;
    c->trig_rf_skip = 0;
    c->trigger_offset = 0;                 /* globalTriggerAngleOffset 0 */
    c->vvt_cam_mode1 = 0;                  /* vvtMode[0] VVT_INACTIVE */
    c->vvt_cam_in1 = 0;
    c->vvt_cam_off1 = 0;
    c->vvt_cam_mode2 = 0;
    c->vvt_cam_in2 = 0;
    c->vvt_cam_off2 = 0;
    c->vvt_cam_in3 = 0;
    c->vvt_cam_in4 = 0;
    c->vvt_cam_off3 = 0;
    c->vvt_cam_off4 = 0;
    c->vvt_cam_sync = 0;                   /* engineSyncCam SC_INTAKE_FIRST */
    c->vvt_cam_inv = 0;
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
    /* page 2, where cefi's factory tune differs from rusEFI's base on purpose: rusEFI's here. (The fields that
       are alike come from ce_cfg_defaults.) */
    c->fanOnTemperature = 92;              /* the thresholds the fans run by */
    c->fanOffTemperature = 88;
    c->fan1AcMode = 0;                     /* DISABLED; cefi's factory tune keeps Relay */
    c->fan2AcMode = 0;
    c->cylinderBore = 87.5f;
    c->throttlePedalUpVoltage = 0.0f;      /* setPPSCalibration(0, 5, 5, 0) */
    c->throttlePedalWOTVoltage = 5.0f;
    c->throttlePedalSecondaryUpVoltage = 5.0f;
    c->throttlePedalSecondaryWOTVoltage = 0.0f;
}

/* the thermistor front end a curve runs with: the board's (Thevenin source board_vsup_mv
   behind board_pullup ohm; 0 volts = 5000), else the preset's own pull-up, else 2700
   (rusEFI's Frankenso/MRE default and the one cefi's own tune assumes), at 5 V.
   Deviation: rusEFI's converter knows only a pull-up to 5 V; a board with a loaded
   front end (miata-ecus: 2.7k to 5 V loaded by the 15.6k input divider) needs the source. */
static void front_end(const row *r, p_u32 board_pullup, p_u32 board_vsup_mv,
                      p_u32 *pu, p_u32 *vth)
{
    if (board_pullup) {
        /* the documented range (ce_etype.h) is enforced: ntc_mv's 32-bit arithmetic and the
           p_s16 result need vth <= 5000 and pu <= 80000 */
        *pu = board_pullup > 80000u ? 80000u : board_pullup;
        *vth = board_vsup_mv ? board_vsup_mv : 5000u;
        if (*vth > 5000u)
            *vth = 5000u;
    } else {
        *pu = r->pu ? r->pu : 2700u;
        *vth = 5000u;
    }
}

static void apply_curve(p_s16 *mv, p_s16 *t, int curve, p_u32 pu, p_u32 vth)
{
    int i;

    for (i = 0; i < 16; i++) {
        mv[i] = ntc_mv(ntc_r[curve - 1][i], pu, vth);
        t[i] = ntc_t[i];
    }
}

/* the firing order lists cylinders 1..cylinders once each */
static int fo_fits(const ce_cfg *c)
{
    unsigned seen = 0;
    int i;

    if (c->cylinders < 1 || c->cylinders > CE_MAXCYL)
        return 0;
    for (i = 0; i < c->cylinders; i++) {
        unsigned f = c->firing_order[i];

        if (f < 1u || f > (unsigned)c->cylinders || (seen & (1u << f)) != 0u)
            return 0;
        seen |= 1u << f;
    }
    return 1;
}

int ce_etype_tt_second(int tt)
{
    switch (tt) {
    case CE_TT_FORD_ASPIRE:
    case CE_TT_MAZDA_MIATA_NA:
    case CE_TT_MAZDA_DOHC_1_4:
    case CE_TT_ONE_PLUS_ONE:
    case CE_TT_DODGE_RAM:
    case CE_TT_3_1_CAM:
    case CE_TT_MAZDA_MIATA_VVT_TEST:
    case CE_TT_SUBARU_7_6:
    case CE_TT_JEEP_18_2_2_2:
    case CE_TT_JEEP_4_CYL:
    case CE_TT_SUBARU_SVX:
    case CE_TT_GM_60_2_2_2:
    case CE_TT_SUBARU_SVX_CRANK_1:
    case CE_TT_SUBARU_SVX_CAM_VVT:
        return 1;
    default:
        return 0;
    }
}

void ce_etype_fit_cams(ce_cfg *c, int board_inputs)
{
    p_u8 *in[4];
    int i, any = 0;

    in[0] = &c->vvt_cam_in1;
    in[1] = &c->vvt_cam_in2;
    in[2] = &c->vvt_cam_in3;
    in[3] = &c->vvt_cam_in4;
    for (i = 0; i < 4; i++) {
        p_u8 mode = (i & 1) ? c->vvt_cam_mode2 : c->vvt_cam_mode1;

        if (i >= board_inputs || CE_B(c, twoStroke) || mode == 0u || (i == 0 && mode == V_MAPTWIN))
            *in[i] = 0;                    /* no pin; a two-stroke; no cam shape (rusEFI ignores it); the MAP cam */
    }
    if (c->trigger_type == CE_TRIG_RUSEFI && ce_etype_tt_second(c->trig_rusefi))
        *in[0] = 0;                        /* the cam channel is the trigger's second wheel */
    if (!*in[0])
        *in[2] = 0;                        /* bank 2 needs bank 1 (rusEFI validateTriggerInputs) */
    for (i = 0; i < 4; i++)
        any = any || *in[i];
    /* the engine sync cam lost its input above (the trigger or the MAP took it): the other cams cannot run without it.
       A sync cam the board has no pin for (Honda K's exhaust cam on a one-input board) stays refused. */
    if (any && c->vvt_cam_sync <= 3u && !*in[c->vvt_cam_sync] && (int)c->vvt_cam_sync < board_inputs)
        for (i = 0; i < 4; i++)
            *in[i] = 0;
}

int ce_etype_preset(ce_cfg *c, int engine_type, p_u32 board_pullup, p_u32 board_vsup_mv)
{
    const row *r = find(engine_type);
    p_u32 pu, vth;
    p_u32 s;
    int i;

    if (!r)
        return 0;
    s = r->set;
    /* exactly the fields rusEFI's function assigns (the set mask of the row), including a
       value that equals the base: setHondaObd1 sets IM_ONE_COIL, so a board's coils go */
    if (s & S_CYL)
        c->cylinders = r->cyl;
    if (s & S_CC)
        c->displacement_cc = r->cc;
    if (s & S_FO) {
        memset(c->firing_order, 0, sizeof(c->firing_order));
        for (i = 0; i < r->cyl; i++)
            c->firing_order[i] = r->fo[i];
    }
    if (s & S_TRIG) {
        c->trigger_type = CE_TRIG_RUSEFI;
        c->trig_rusefi = r->tt;
        c->trig_rf_cam = r->cam;
        c->trig_rf_teeth = r->teeth;
        c->trig_rf_skip = r->skip;
    }
    /* cefi's trigger_offset is rusEFI's globalTriggerAngleOffset with the sign reversed,
       in tenths of a degree */
    if (s & S_OFF)
        c->trigger_offset = (p_s16)(-r->off * 10);
    if (s & S_IGN)
        c->ign_mode = r->ign == I_COP ? CE_IGN_COP : r->ign == I_SINGLE ? CE_IGN_SINGLE
                                                                         : CE_IGN_WASTED; /* I_TWO: no two-coil mode */
    if (s & S_INJ)
        c->inj_mode = r->inj == J_BATCH ? CE_INJ_BATCH : r->inj == J_SEQ ? CE_INJ_SEQ : CE_INJ_SIMUL;
    if (s & S_FLOW)
        c->inj_flow = r->flow;
    if (s & S_REV)
        c->rev_limit = r->rev;
    if (s & S_CRANK)
        c->crank_rpm = r->crank;
    if (s & S_LOAD)
        c->load_mode = r->load == L_ALPHA ? CE_LOAD_ALPHAN : r->load == L_MAF ? CE_LOAD_MAF : CE_LOAD_SD;
    if ((s & S_CADV) && r->cadv != NS)
        c->crank_advance = (p_s16)(r->cadv * 10);
    if (s & S_DWELL)
        c->crank_dwell = (p_u16)(r->dwell * 1000u);
    if (s & S_FANON)
        c->fan_on = (p_s16)(r->fan_on * 10);
    if (s & S_FANOFF)
        c->fan_off = (p_s16)(r->fan_off * 10);
    if ((s & S_RAIL) && r->rail) {         /* ICM_FixedRailPressure + fuelReferencePressure */
        c->fps_comp = 1;
        c->fps_ref = r->rail;
        c->fps_rail = r->rail;
    }
    if (s & S_KNOCK)
        c->knock_on = 1;
    if (s & S_V1) {
        c->vvt_cam_mode1 = r->v1;
        c->vvt_cam_in1 = r->v1 != 0 && r->v1 != V_MAPTWIN;
    }
    if (s & S_VO1)
        c->vvt_cam_off1 = (p_s16)(r->vo1 * 10);
    /* the second cam: its mode and offset are set on every board, the input is connected only where the board
       wires one (PIN_CAM2, CE_BOARD_CAM_INPUTS), as rusEFI's camInputs[1] is the board's */
    if (s & S_V2) {
        c->vvt_cam_mode2 = r->v2;
        /* not where the preset leaves the first cam without a mode (Ford Ecoboost): rusEFI decodes nothing then,
           cefi's check refuses a connected sync cam without a mode */
        c->vvt_cam_in2 = r->v2 != 0 && c->vvt_cam_mode1 != 0;     /* ce_etype_fit_cams: if the board has it */
    }
    if (s & S_VO2)
        c->vvt_cam_off2 = (p_s16)(r->vo2 * 10);
    for (i = 0; i < (int)(sizeof(more) / sizeof(more[0])); i++)
        if (more[i].id == engine_type) {
            if (more[i].what == MORE_SYNC)
                c->vvt_cam_sync = (p_u8)more[i].v;
            else if (more[i].what == MORE_OFF3)
                c->vvt_cam_off3 = (p_s16)(more[i].v * 10);
            else if (more[i].what == MORE_MAXRPM)
                c->vvt_cam_maxrpm = (p_u16)more[i].v;
            else
                c->ww_tau = (p_u16)more[i].v;
        }
    if (s & S_INV)
        c->trigger_invert = (r->inv & 1) ? 1 : 0;
    if (s & S_INVC)
        c->vvt_cam_inv = (r->inv & 2) ? 1 : 0;
    if (s & S_MAP)
        map_line(c, r);
    if (s & S_TPS) {
        c->tps_v0 = r->tps0;
        c->tps_v1 = r->tps1;
    }
    if ((s & S_CLT) && r->clt_c) {
        front_end(r, board_pullup, board_vsup_mv, &pu, &vth);
        apply_curve(c->clt_mv, c->clt_t, r->clt_c, pu, vth);
    }
    if ((s & S_IAT) && r->iat_c) {
        front_end(r, board_pullup, board_vsup_mv, &pu, &vth);
        apply_curve(c->iat_mv, c->iat_t, r->iat_c, pu, vth);
    }
    /* the sensor layer's pull-up (page 2, rusEFI's bias_resistor): the board's, else the preset's where its
       function names one */
    if (board_pullup) {
        front_end(r, board_pullup, board_vsup_mv, &pu, &vth);
        c->clt_bias_resistor = (float)pu;
        c->iat_bias_resistor = (float)pu;
    } else if (r->pu) {
        /* Frankenso's and the VW ABA's functions set both pull-ups and no curve */
        if ((s & S_CLT) || !(s & S_IAT))
            c->clt_bias_resistor = (float)r->pu;
        if ((s & S_IAT) || !(s & S_CLT))
            c->iat_bias_resistor = (float)r->pu;
    }
    /* cefi: the four rows that assign the cylinder count and not the firing order (46 Neon 2003) keep the board's
       order, which does not fit on a board with another count (the GM e67's V8): the row's order then */
    if ((s & S_CYL) && !(s & S_FO) && !fo_fits(c))
        for (i = 0; i < CE_MAXCYL; i++)
            c->firing_order[i] = (p_u8)(i < r->cyl ? r->fo[i] : 0);
    (void)ce_etype_page2(c, engine_type);  /* the fields of tune pages 2 and 4 */
    ce_etype_fit_cams(c, CE_BOARD_CAM_INPUTS);
    c->year_preset = 0;
    return 1;
}

int ce_etype_apply(ce_cfg *c, int engine_type, void (*board)(ce_cfg *), p_u32 board_pullup,
                   p_u32 board_vsup_mv)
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
    return ce_etype_preset(c, engine_type, board_pullup, board_vsup_mv);
}
