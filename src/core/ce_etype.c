/* ce_etype.c - rusEFI engine presets by engine_type number (universal C).
 * Translated from rusEFI firmware/controllers/algo/engine_type_impl.cpp (applyEngineType),
 * controllers/algo/engine_type_e.h, controllers/algo/engine_configuration.cpp
 * (setDefaultEngineConfiguration), controllers/algo/defaults/default_base_engine.cpp,
 * default_fuel.cpp, default_ignition.cpp, default_cranking.cpp and the preset functions
 * of firmware/config/engines/ (bmw, bmw_m73,dodge_neon,dodge_ram,ford_aspire,
 * ford_ecoboost,ford_festiva,ford_1995_inline_6,GY6_139QMB,gm_ls_4,gm_sbc,harley,
 * honda_600,honda_k_dbc,honda_obd1,hyundai,m111,mercedes,mitsubishi_3A92,nissan_vq,
 * slingshot,subaru,toyota_1NZ_FE,toyota_jz,vw,custom_engine .cpp) and
 * mazda/ (mazda_miata_1_6, mazda_miata_na8, mazda_miata_nc, mazda_miata_vvt .cpp) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Each row below is one engine_type_e value and the facts its rusEFI function sets that
 * cefi's tune has a field for. Deviations from rusEFI, all of them marked here:
 *   - rusEFI composes a preset from nested calls (setFrankensoConfiguration,
 *     setInline4, setGmGdi, ...); the rows hold the result, written out;
 *   - the second cam (vvtMode[1], vvtOffsets[1]: Honda K exhaust, BMW VANOS, GM, Subaru,
 *     Hyundai) is not applied: cefi has one cam input with a pin (ce_trigrf.h);
 *   - four presets keep rusEFI's trigger although cefi's decoder refuses it, ce_cfg_check
 *     says why: FORD_INLINE_6_1995 (6 teeth, none missing) and GM_SBC (8 teeth on the
 *     cam, none missing) have no single sync tooth; GY6_139QMB is one cylinder on a
 *     crank wheel, which needs a cam signal for 720 degree sync in cefi; HONDA_K syncs
 *     on the exhaust cam in rusEFI (engineSyncCam), which cefi has no input for;
 *   - what rusEFI sets only under a hardware guard (HW_HELLEN_UAEFI, HW_PROTEUS, ...) is
 *     taken from the uaEFI/Hellen variant, and says so in the row's note;
 *   - rusEFI's IM_TWO_COILS (BMW M73) becomes wasted spark; IM_ONE_COIL on an engine
 *     whose cylinder count does not divide 720 cleanly would be refused by ce_cfg_check
 *     (none of the presets is);
 *   - values outside the range of cefi's field are clamped and the row says so:
 *     GY6 72 cc -> 100 cc, cranking 1100 rpm -> 1000 rpm; cranking timing angles outside
 *     -10..30 degrees (Ford Aspire -37, Neon 2003 -710) are not applied;
 *   - the MAP sensor calibration is applied when the preset names a MAP sensor type that
 *     is a straight line through two points cefi can hold (Denso 183 has a negative
 *     pressure at 0 V and is not applied);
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
/* MAP sensor types (rusEFI air_pressure_sensor_type_e) */
#define M_NONE    0
#define M_MPX4250 1  /* 0.204 V 20 kPa .. 4.896 V 250 kPa */
#define M_MPXH64  2  /* MPXH6400: 0.2 V 20 kPa .. 4.8 V 400 kPa */
#define M_GM1     3  /* GM 1 bar: 0 V 10 kPa .. 5 V 105 kPa */
#define M_GM3     4  /* GM 3 bar: 0.631 V 40 kPa .. 4.914 V 304 kPa */
#define M_NEON03  5  /* Dodge Neon 2003: 0.4 V 15.34 kPa .. 4.5 V 100 kPa */
#define M_BOSCH25 6  /* Bosch 2.5 bar: 0.4 V 20 kPa .. 4.65 V 250 kPa */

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
    p_u16 flow;           /* injector.flow, cc/min */
    p_u16 rev;            /* rpmHardLimit */
    p_u16 crank;          /* cranking.rpm */
    p_u8 load;            /* L_* */
    p_u8 v1, v2;          /* vvtMode[0], vvtMode[1] */
    p_s16 vo1, vo2;       /* vvtOffsets[0..1], degrees */
    p_u8 inv;             /* bit 0 invertPrimaryTriggerSignal, bit 1 invertCamVVTSignal */
    p_u8 map;             /* M_* */
    p_s16 cadv;           /* crankingTimingAngle, degrees; 100 = not set by the preset */
    p_s16 fan_on, fan_off;/* fanOn/OffTemperature, C; 0 = not set */
    const char *unmapped;
} row;

#define NS 100            /* crankingTimingAngle not set */
/* rusEFI's base engine: setDefaultBaseEngine() and friends */
#define B_CYL 4
#define B_CC 2000
#define B_TT CE_TT_TOOTHED_WHEEL_60_2

/* id, name, fn, cyl, cc, fo, tt, cam, teeth, skip, off, ign, inj, flow, rev, crank, load,
   v1, v2, vo1, vo2, inv, map, cadv, fan_on, fan_off, unmapped */
static const row rows[] = {
    { 0, "DEFAULT_FRANKENSO", "setFrankensoConfiguration", B_CYL, B_CC, fo_1342, CE_TT_ONE_PLUS_ONE, 0, 0, 0, 0,
      I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "analog inputs (TPS PA2, MAP PA0, CLT PC2, IAT PC1, AFR PC3), CLT/IAT bias 2700, injector/ignition pins, SD" },
    { 2, "DODGE_NEON_1995", "setDodgeNeon1995EngineConfiguration", B_CYL, B_CC, fo_1342, CE_TT_DODGE_NEON_1995, 0, 0, 0, 137,
      I_WASTED, J_SEQ, 200, 7000, 550, L_ALPHA, 0, 0, 0, 0, 0, M_NONE, 0, 0, 0,
      "crankingInjectionMode simultaneous (cefi has one injection mode), Frankenso pins" },
    { 3, "FORD_ASPIRE_1996", "setFordAspireEngineConfiguration", B_CYL, B_CC, fo_1342, CE_TT_FORD_ASPIRE, 0, 0, 0, 175,
      I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "crankingTimingAngle -37 (outside cefi's -10..30), Frankenso pins" },
    { 5, "GM_SBC_GEN3", "setGmLs4", 8, 6200, fo_18726543, B_TT, 0, 0, 0, 86,
      I_WASTED, J_BATCH, 400, 6000, 400, L_SD, V_BOSCH, 0, 0, 0, 0, M_GM1, NS, 0, 0,
      "uaEFI variant (wasted spark); GM CLT curve, ETB PID, fuel rail 400 kPa fixed, tps accel, tCharge limits, banks, trigger inputs/invert per board, Lua" },
    { 27, "GM_SBC_GEN4", "setGmLs4", 8, 6200, fo_18726543, B_TT, 0, 0, 0, 86,
      I_WASTED, J_BATCH, 400, 6000, 400, L_SD, V_BOSCH, 0, 0, 0, 0, M_GM1, NS, 0, 0,
      "uaEFI variant (wasted spark); GM CLT curve, ETB PID, fuel rail 400 kPa fixed, tps accel, tCharge limits, banks, trigger inputs/invert per board, Lua" },
    { 6, "HARLEY", "setHarley", 2, 1900, fo_12, CE_TT_TOOTHED_WHEEL_32_2, 0, 0, 0, 0,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "vvtMode VVT_MAP_V_TWIN (cefi has no MAP-sync cam mode), ACR, canned tables, pins, banks" },
    { 7, "FORD_INLINE_6_1995", "setFordInline6", 6, B_CC, fo_153624, CE_TT_TOOTHED_WHEEL, 0, 6, 0, 0,
      I_SINGLE, J_BATCH, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "crankingInjectionMode simultaneous, Frankenso pins" },
    { 8, "GY6_139QMB", "setGy6139qmbDefaultEngineConfiguration", 1, 100, fo_1, CE_TT_TOOTHED_WHEEL, 0, 8, 1, 45,
      I_SINGLE, J_SEQ, 200, 9000, 1000, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "72 cc and 1100 cranking rpm are outside cefi's field ranges (100 cc, 1000 rpm used), Frankenso pins" },
    { 10, "MAZDA_MIATA_NA96", "setMazdaMiata96", 4, 1839, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 265, 7200, 400, L_SD, 0, 0, 0, 0, 0, M_MPXH64, 10, 0, 0,
      "injector dead time, idle PID, CLT/IAT curves (setCommonNTCSensorParameters), canned VE/ignition/MAF tables, gear ratios, VSS 4 teeth, tach pulses" },
    { 12, "MITSUBISHI_3A92", "setMitsubishi3A92", 3, 1200, fo_123, CE_TT_36_2_1_1, 0, 0, 0, -360,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_3A92, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "Frankenso pins" },
    { 13, "TOYOTA_1NZ_FE", "setToyota1NZFE", B_CYL, 1500, fo_1342, B_TT, 0, 0, 0, 230,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_4_1, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "trigger type (rusEFI keeps the base 60-2)" },
    { 14, "FORD_ESCORT_GT", "setFordEscortGt", B_CYL, 1839, fo_1342, CE_TT_MAZDA_DOHC_1_4, 0, 0, 0, -37,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, 3, 0, 0,
      "Frankenso pins, canned tables" },
    { 16, "BMW_N52", "bmwN52", 6, 3000, fo_153624, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_VANOS, V_VANOS, 0, 0, 0, M_NONE, NS, 0, 0,
      "VANOS cam outputs, ETB, Lua (bmw_6hp_mim.lua)" },
    { 20, "MAZDA_MIATA_NC", "setMazdaMiataNC", B_CYL, 2000, fo_1342, CE_TT_36_2_2_2, 0, 0, 0, 0,
      I_COP, J_SEQ, 210, 7000, 550, L_SD, V_MAZDAL, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "vehicleName, engineCode, ETB, pins" },
    { 22, "BMW_M52", "bmwM52", 6, 3000, fo_153624, B_TT, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "trigger type (rusEFI keeps the base 60-2), pins" },
    { 32, "VW_ABA", "setVwAba", B_CYL, 2000, fo_1342, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 93,
      I_SINGLE, J_SEQ, 320, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_GM3, NS, 0, 0,
      "Frankenso pins, cam pin, VSS" },
    { 33, "ME17_9_MISC", "setSlingshot", B_CYL, B_CC, fo_1432, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 0, 110,
      I_WASTED, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 1 << 1, M_NONE, NS, 0, 0,
      "Proteus ETB inputs" },
    { 34, "MAZDA_MIATA_NA6", "setMazdaMiataNA6", 4, 1600, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0,
      I_WASTED, J_BATCH, 212, 7200, 400, L_SD, 0, 0, 0, 0, 0, M_MPX4250, 10, 0, 0,
      "dead time, idle PID, CLT/IAT curves (-20/40/80 C, bias 2700), canned VE/ignition/MAF tables, gear ratios, VSS 4 teeth, tach pulses, A/C fan modes" },
    { 35, "POLARIS", "setSlingshot", B_CYL, B_CC, fo_1432, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 0, 110,
      I_WASTED, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 1 << 1, M_NONE, NS, 0, 0,
      "Proteus ETB inputs" },
    { 36, "HELLEN_128_MERCEDES_4_CYL", "setHellenMercedes128_4_cyl", 4, 2295, fo_1342, B_TT, 0, 0, 0, 109,
      I_COP, J_SEQ, 196, 7000, 550, L_SD, V_SINGLE, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "W202 CAN VSS/NBC, CLT/IAT curves, bore, Hellen injector pins" },
    { 37, "MRE_SUBARU_EJ18", "setSubaruEJ18_MRE", 4, 1800, fo_1324, CE_TT_VVT_SUBARU_7_WITHOUT_6, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "microRusEFI MIL pin" },
    { 41, "FRANKENSO_MIATA_NA6_MAP", "setMiataNA6_MAP_Frankenso", 4, 1600, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0,
      I_WASTED, J_BATCH, 212, 7200, 400, L_SD, 0, 0, 0, 0, 0, M_GM3, 10, 0, 0,
      "Frankenso pins, MAF/AFR channels, vbatt divider 9.75, as setMazdaMiataNA6" },
    { 43, "HONDA_600", "setHonda600", B_CYL, B_CC, fo_1342, CE_TT_HONDA_CBR_600, 0, 0, 0, 70,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "Frankenso pins" },
    { 44, "TOYOTA_2JZ_GTE_VVTi", "setToyota_2jz_vics", 6, 3000, fo_153624, CE_TT_TOOTHED_WHEEL_36_2, 0, 0, 0, 155,
      I_WASTED, J_SEQ, 430, 7000, 550, L_SD, V_3TOOTH, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "custom MAP sensor, VICS, pins" },
    { 46, "ET_DODGE_NEON_2003", "setDodgeNeonNGCEngineConfiguration", B_CYL, 1996, fo_1342, CE_TT_DODGE_NEON_2003_CAM, 0, 0, 0, 38,
      I_WASTED, J_SEQ, 199, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NEON03, NS, 92, 89,
      "crankingTimingAngle -710 (outside cefi's -10..30), bore 87.5, canned tables, Frankenso pins" },
    { 47, "GM_LCV", "setGmLcv", B_CYL, 2500, fo_1342, B_TT, 0, 0, 0, 90,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, V_BOSCH, 0, 0, 0, M_GM1, NS, 0, 0,
      "GDI: HPFP, high-pressure rail sensor, 10 MPa reference, GDI wall wetting and injection phase, SENT ETB, CLT sensor curve" },
    { 49, "GM_SBC_GEN5", "setGmSbcGen5", 8, 5300, fo_18726543, B_TT, 0, 0, 0, 90,
      I_COP, J_SEQ, 990, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 1 << 1, M_GM1, NS, 0, 0,
      "GDI: HPFP (0.49 cc, 3 lobes), rail sensor, SENT ETB" },
    { 50, "BMW_M73_MRE", "setEngineBMW_M73_microRusEfi", 12, 5400, fo_m73, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90,
      I_TWO, J_SEQ, 180, 7000, 350, L_ALPHA, V_SINGLE, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "two-coil ignition (cefi: wasted spark), microRusEFI pins, M73 Lua" },
    { 55, "GM_LTG", "setGmLtg", B_CYL, 2000, fo_1342, B_TT, 0, 0, 0, 90,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, V_BOSCH, 0, 0, 1 << 1, M_NONE, NS, 0, 0,
      "GDI: HPFP (4 lobes), rail sensor, SENT ETB, oil pressure channel" },
    { 56, "SUBARU_2011", "setSubaru2011", B_CYL, 2500, fo_1324, CE_TT_36_2_2_2, 0, 0, 0, 0,
      I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, V_BOSCH, 0, 0, 0, M_NONE, NS, 0, 0,
      "Proteus ETB inputs" },
    { 63, "PROTEUS_BMW_M73", "setEngineBMW_M73_Proteus", 12, 5400, fo_m73, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 90,
      I_TWO, J_SEQ, 180, 7000, 350, L_ALPHA, V_SINGLE, 0, 0, 0, 0, M_MPX4250, NS, 0, 0,
      "two-coil ignition (cefi: wasted spark), Proteus pins and Hitachi ETB" },
    { 64, "DODGE_RAM", "setDodgeRam1996", 8, 5200, fo_18436572, CE_TT_DODGE_RAM, 0, 0, 0, -50,
      I_SINGLE, J_SEQ, 244, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NEON03, NS, 0, 0,
      "Frankenso pins" },
    { 65, "GM_LNF", "setGmLnf", B_CYL, 2000, fo_1342, B_TT, 0, 0, 0, 90,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "GDI as GM_LCV, TPS calibration 880/129 and 118/870 (10 bit)" },
    { 66, "HONDA_OBD1", "setHondaObd1", B_CYL, 1645, fo_1342, CE_TT_12_TOOTH_CRANK, 0, 0, 0, 80,
      I_SINGLE, J_SEQ, 248, 7000, 550, L_SD, V_SINGLE, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "Denso 183 MAP (negative pressure at 0 V), fixed rail 294 kPa, TPS 124/919 (10 bit), fan extra idle, MAP error limit" },
    { 67, "FORD_ECOBOOST", "setFordEcoboost", B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 0,
      I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, V_BOSCH, 0, 0, 0, M_NONE, NS, 0, 0,
      "none beyond the base inline 4" },
    { 68, "MERCEDES_M111", "setMercedesM111EngineConfiguration", 4, 2295, fo_1342, B_TT, 0, 0, 0, 109,
      I_COP, J_SEQ, 196, 7000, 550, L_SD, V_SINGLE, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "W202 CAN VSS/NBC, CLT/IAT curves, bore 89.9, car mass" },
    { 69, "MAZDA_MIATA_NB2", "setMazdaMiataNB2", 4, 1839, fo_1342, CE_TT_MIATA_VVT, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 265, 7200, 400, L_SD, V_MIATANB, 0, 98, 0, 0, M_NONE, NS, 0, 0,
      "NB injector lag table, MAF transfer function, idle tables, canned VE/ignition (mazda_miata_base_maps), gears, VSS" },
    { 70, "SUBARU_EG33", "setSubaruEG33Defaults", 6, 3300, fo_163254, CE_TT_SUBARU_SVX, 0, 0, 0, 114,
      I_COP, J_SEQ, 250, 6500, 400, L_MAF, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "MC33810/TLE6240 outputs, banks, Subaru Lua" },
    { 71, "HELLEN_121_VAG_4_CYL", "(board defaults only)", B_CYL, B_CC, fo_1342, B_TT, 0, 0, 0, 93,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0,
      "the hellen121vag board defaults: boostCutPressure 200, ETB, VAG ETB calibration" },
    { 72, "HELLEN_121_NISSAN_6_CYL", "setHellen121nissanVQ", 6, 4000, fo_123456, CE_TT_NISSAN_VQ35, 0, 0, 0, 0,
      I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, V_VQ, 0, 0, 0, 1 << 1, M_NONE, NS, 0, 0,
      "MAF 0031 curve, Nissan CAN, board: fan 85/81, cranking 400, injector 296 (hellen121nissan)" },
    { 77, "VAG_5_CYL", "setVag_5_cyl", 5, 2500, fo_12453, B_TT, 0, 0, 0, 93,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0,
      "as HELLEN_121_VAG_4_CYL" },
    { 78, "HELLEN_121_VAG_V6_CYL", "setHellen121Vag_v6_cyl", 6, 2700, fo_143625, B_TT, 0, 0, 0, 93,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0,
      "as HELLEN_121_VAG_4_CYL" },
    { 79, "HELLEN_121_VAG_VR6_CYL", "setHellen121Vag_vr6_cyl", 6, B_CC, fo_153624, B_TT, 0, 0, 0, 93,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0,
      "as HELLEN_121_VAG_4_CYL" },
    { 80, "MAZDA_MIATA_NA94", "setMazdaMiataNA94", 4, 1800, fo_1342, CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 254, 7200, 400, L_SD, 0, 0, 0, 0, 0, M_MPX4250, 10, 100, 96,
      "as NA96 (dead time, idle PID, curves, canned tables, gears), fan 2 on 95 / off 91 C" },
    { 81, "HELLEN_121_VAG_8_CYL", "setHellen121Vag_8_cyl", 8, 4200, fo_15486372, B_TT, 0, 0, 0, 93,
      I_COP, J_SEQ, 200, 7000, 550, L_SD, V_BOSCH, 0, 0, 0, 0, M_BOSCH25, NS, 0, 0,
      "as HELLEN_121_VAG_4_CYL" },
    { 82, "HELLEN_154_HYUNDAI_COUPE_BK1", "setGenesisCoupeBK1", B_CYL, 1998, fo_1342, B_TT, 0, 0, 0, 475,
      I_COP, J_SEQ, 354, 7000, 550, L_SD, 0, 0, -154, 335, 0, M_NONE, NS, 0, 0,
      "canned tables (hyundai_coupe_canned_tables), TPS/PPS calibration, GDI fixed rail pressure, software knock" },
    { 83, "MAZDA_MIATA_NB1", "setMazdaMiataNB1", 4, 1839, fo_1342, CE_TT_MIATA_VVT, 0, 0, 0, 0,
      I_WASTED, J_SEQ, 256, 7200, 400, L_SD, V_MIATANB, 0, 98, 0, 0, M_NONE, NS, 0, 0,
      "as NB2" },
    { 84, "HELLEN_121_NISSAN_4_CYL", "setHellen121nissanQR", B_CYL, 2000, fo_1342, CE_TT_NISSAN_QR25, 0, 0, 0, 0,
      I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, V_VQ, 0, 0, 0, 1 << 1, M_NONE, NS, 0, 0,
      "as HELLEN_121_NISSAN_6_CYL" },
    { 86, "MAZDA_MIATA_NB2_36", "setMazdaMiataNB2_36", 4, 1839, fo_1342, CE_TT_TOOTHED_WHEEL_36_1, 0, 0, 0, 76,
      I_WASTED, J_SEQ, 265, 7200, 400, L_SD, V_MIATANB, 0, 98, 0, 0, M_NONE, NS, 0, 0,
      "as NB2" },
    { 88, "HELLEN_128_MERCEDES_6_CYL", "setHellenMercedes128_6_cyl", 6, B_CC, fo_143625, B_TT, 0, 0, 0, 0,
      I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "only cylinders and firing order (M112) are set" },
    { 89, "HELLEN_128_MERCEDES_8_CYL", "setHellenMercedes128_8_cyl", 8, B_CC, fo_15426378, B_TT, 0, 0, 0, 0,
      I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_NONE, NS, 0, 0,
      "only cylinders and firing order are set" },
    { 90, "HONDA_K", "setHondaK", 4, 2400, fo_1342, CE_TT_HONDA_K_CRANK_12_1, 0, 0, 0, 303,
      I_COP, J_SEQ, 310, 7000, 550, L_SD, V_KINT, V_KEXH, -21, 183, 0, M_NONE, NS, 0, 0,
      "Denso 183 MAP, engineSyncCam, camSyncOnSecondCrankRevolution, fixed rail 350 kPa, K-line, board pins" },
    { 95, "HELLEN_154_HYUNDAI_COUPE_BK2", "setGenesisCoupeBK2", B_CYL, 1998, fo_1342, B_TT, 0, 0, 0, 475,
      I_COP, J_SEQ, 629, 7000, 550, L_SD, 0, 0, -154, 335, 0, M_NONE, NS, 0, 0,
      "as BK1" },
    { 98, "GM_SBC", "setGmSbc", 8, 5200, fo_18436572, CE_TT_TOOTHED_WHEEL, 1, 8, 0, 24,
      I_SINGLE, J_BATCH, 483, 7000, 550, L_SD, 0, 0, 0, 0, 0, M_GM1, NS, 0, 0,
      "ignition override gppwm table, GM CLT curve, main relay unassigned, stepper IAC hardware, Proteus HEI input" },
    { 103, "PROTEUS_NISSAN_VQ35", "setProteusNissanVQ", 6, 4000, fo_123456, CE_TT_NISSAN_VQ35, 0, 0, 0, 0,
      I_SINGLE, J_SEQ, 200, 7000, 550, L_SD, V_VQ, 0, 0, 0, 1 << 1, M_NONE, NS, 0, 0,
      "MAF 0031 curve, Nissan CAN, Proteus ETB" },
    { 104, "HYUNDAI_PB", "setHyundaiPb", B_CYL, 1600, fo_1342, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 115,
      I_COP, J_SEQ, 1214, 7000, 550, L_SD, V_SINGLE, V_SINGLE, 227, 50, 0, M_NONE, NS, 0, 0,
      "GDI (HPFP, rail sensor, 10 MPa reference), canned PB tables, custom MAP 20 kPa at 0.79 V to 101.3 kPa at 4 V, gear ratios, AEM X-series, software knock" }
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
static void map_line(ce_cfg *c, int m)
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

    if (m <= 0 || m > 6)
        return;
    c->map_v0 = v[m][0];
    c->map_p0 = v[m][1];
    c->map_v1 = v[m][2];
    c->map_p1 = v[m][3];
}

int ce_etype_apply(ce_cfg *c, int engine_type)
{
    const row *r = find(engine_type);
    p_u8 inj[CE_MAXCYL], ign[CE_MAXCYL], aux[CE_NAUX_PINS + 1];
    p_u16 vref = c->vref, an_div = c->an_div, vbat_div = c->vbat_div;
    int i;

    if (!r)
        return 0;
    /* the preset describes the engine, not the board: keep the output assignment and
       the board's analog scaling (as ce_cfg_preset does) */
    memcpy(inj, c->inj_pin, sizeof(inj));
    memcpy(ign, c->ign_pin, sizeof(ign));
    ce_cfg_aux_pins(c, aux);
    aux[CE_NAUX_PINS] = c->pin_tach;
    ce_cfg_defaults(c);
    c->vref = vref;
    c->an_div = an_div;
    c->vbat_div = vbat_div;
    memcpy(c->inj_pin, inj, sizeof(inj));
    memcpy(c->ign_pin, ign, sizeof(ign));
    c->pin_iacv = aux[0];
    c->pin_vvt = aux[1];
    c->pin_boost = aux[2];
    c->pin_alt = aux[3];
    c->pin_fp = aux[4];
    c->pin_mainrly = aux[5];
    c->pin_ac = aux[6];
    c->pin_fan = aux[7];
    c->pin_cel = aux[8];
    c->pin_ls7 = aux[9];
    c->pin_tach = aux[CE_NAUX_PINS];

    /* rusEFI's base: setDefaultBaseEngine / Fuel / Cranking / Ignition */
    c->stoich = 1470;                      /* STOICH_RATIO */
    c->rev_hyst = 50;                      /* rpmHardLimitHyst */
    c->crank_advance = 60;                 /* crankingTimingAngle DEFAULT_CRANKING_ANGLE 6 */
    c->crank_dwell = 6000;                 /* ignitionDwellForCrankingMs 6 */
    c->trigger_invert = 0;
    c->cam_sync_angle = 0;
    c->trig_on_cam = 0;
    c->trig_cam = 0;

    /* the preset */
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
    switch (r->ign) {
    case I_COP:
        c->ign_mode = CE_IGN_COP;
        break;
    case I_WASTED:
    case I_TWO:                            /* deviation: no two-coil mode */
        c->ign_mode = CE_IGN_WASTED;
        break;
    default:
        c->ign_mode = CE_IGN_SINGLE;
        break;
    }
    c->inj_mode = r->inj == J_SEQ ? CE_INJ_SEQ : (r->inj == J_BATCH ? CE_INJ_BATCH : CE_INJ_SIMUL);
    c->inj_flow = r->flow;
    c->rev_limit = r->rev;
    c->crank_rpm = r->crank;
    c->load_mode = r->load == L_ALPHA ? CE_LOAD_ALPHAN : (r->load == L_MAF ? CE_LOAD_MAF : CE_LOAD_SD);
    if (r->cadv != NS)
        c->crank_advance = (p_s16)(r->cadv * 10);
    if (r->fan_on) {
        c->fan_on = (p_s16)(r->fan_on * 10);
        c->fan_off = (p_s16)(r->fan_off * 10);
    }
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
    map_line(c, r->map);
    c->year_preset = 0;
    return 1;
}
