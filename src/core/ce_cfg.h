/* ce_cfg.h - the tune: one byte page (what the tuner reads and writes) and the
 * decoded struct the engine code uses.
 *
 * The page layout is defined once, in the two X-macro lists below. They generate
 * the C struct, the byte-exact little-endian encode/decode (no struct is ever
 * copied raw, see UNIVERSAL_C.md section 5), and, through tools/mkini.c, the
 * [Constants] section of the TunerStudio .ini. There is no other code generator.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * type is U08 S08 U16 S16 U32 or F32 (a float: scale 1, limits as decimals). "bit options" non-empty makes the field a list.
 * Offsets are explicit and checked by tests/test_basic.c (no overlap, aligned, in bounds).
 * This file is page 1, which is full. New fields go on page 2 (ce_cfg2.h, ce_p2_*.h), in
 * the same form; both pages' fields are members of struct ce_cfg. docs/TUNE_LAYOUT.md.
 * A table's z values are stored row by row: z[row (y, load)][column (x, rpm)].
 */
#ifndef CE_CFG_H
#define CE_CFG_H

#include "ce_math.h"
#include "ce_cfg2.h"
#include "ce_p4_second.h"

P_BEGIN_DECLS

#define CE_PAGE_SIZE 4096     /* page 1, this file; page 2 (CE_PAGE2_SIZE) is ce_cfg2.h */
#ifndef CE_PAGE3_SIZE         /* a board with more RAM has rusEFI's size for it: its BOARD_LUA_SIZE, as -D from build.sh */
#define CE_PAGE3_SIZE 8192    /* page 3: the Lua script text (not in ce_cfg; docs/TUNE_LAYOUT.md) */
#endif
/* The pages TunerStudio knows, by internal index (ce_tune, the flash records, the hold): the wire page
   identifiers are rusEFI's (ce_ts.h, ce_ts_pg_of_id) and are not these. Only 0, 1 and 3 are fields of
   ce_cfg; 2 is the Lua script text; 4 (the LTFT trims) and 5 (the tooth log offsets) are added by
   their ports. The flash record of page i has the magic CE_STORE_MAGIC<i+1> (ce_store.h). */
#define CE_PG_SET1    0     /* settings page 1 (cefi's first page, offsets frozen) */
#define CE_PG_SET2    1     /* settings page 2 (the areas of ce_cfg2.h) */
#define CE_PG_LUA     2     /* the Lua script text */
#define CE_PG_SECOND  3     /* rusEFI page4_s: the second VE and ignition tables, the torque table */
#define CE_PG_LTFT    4     /* the LTFT trims (not here yet) */
#define CE_PG_SCATTER 5     /* the tooth log scatter offsets (not here yet) */
#define CE_NPAGES    6

/* trigger_type */
#define CE_TRIG_NA_CAS 0     /* 1990-97: CAS with 4 SGT + 2 SGC windows per cam turn */
#define CE_TRIG_NB     1     /* 1999-2005: 4-tooth crank (70/110 deg) + 3-tooth cam */
#define CE_TRIG_WHEEL  2     /* missing-tooth wheel, N-M, optional one-tooth cam */
#define CE_TRIG_SHAPE  3     /* table-driven shape picked by trig_shape (ce_trigtab.c) */
#define CE_TRIG_RUSEFI 4     /* rusEFI trigger type trig_rusefi, rusEFI's decoder (ce_trigrf.c) */
#define CE_OPTS_TT     "@tt@" /* list options: the rusEFI trigger type names (ce_tt_name) */
/* ign_mode / inj_mode */
#define CE_IGN_WASTED  0
#define CE_IGN_COP     1
#define CE_INJ_BATCH   0
#define CE_INJ_SEQ     1
#define CE_IGN_SINGLE  2     /* one coil through a distributor */
#define CE_INJ_SIMUL   2     /* all injectors together, once per turn */
#define CE_IGN_TWO     3     /* rusEFI IM_TWO_COILS (two coils, each firing every other cylinder): ce_cyl.h */
#define CE_INJ_POINT   3     /* rusEFI IM_SINGLE_POINT (one injector for every cylinder): ce_cyl.h */
#define CE_MAXCYL     12
/* load_mode */
#define CE_LOAD_SD     0
#define CE_LOAD_ALPHAN 1
#define CE_LOAD_MAF    2
/* lambda_src */
#define CE_LAM_NONE    0
#define CE_LAM_ANALOG  1
#define CE_LAM_CAN     2
/* rev_cut */
#define CE_CUT_FUEL    0
#define CE_CUT_SPARK   1
#define CE_CUT_BOTH    2
/* boost_mode */
#define CE_BOOST_OFF    0
#define CE_BOOST_OPEN   1
#define CE_BOOST_CLOSED 2
/* gp*_axis */
#define CE_AXIS_MAP    0
#define CE_AXIS_TPS    1
#define CE_AXIS_CLT    2
#define CE_AXIS_IAT    3
#define CE_AXIS_VSS    4

/* What each low-side output pin does (out_* fields). */
#define CE_FN_OFF      0
#define CE_FN_IDLE     1     /* idle air valve, PWM */
#define CE_FN_VVT      2     /* NB2 oil control valve, PWM */
#define CE_FN_BOOST    3     /* boost solenoid, PWM */
#define CE_FN_ALT      4     /* NB alternator regulator input, PWM */
#define CE_FN_O2H      5     /* front O2 sensor heater: on once past cranking */
#define CE_FN_PUMP     6     /* fuel pump relay */
#define CE_FN_MAIN     7     /* main relay held by the ECU (2003-05) */
#define CE_FN_AC       8     /* A/C compressor relay */
#define CE_FN_FAN1     9
#define CE_FN_FAN2     10
#define CE_FN_CEL      11    /* check engine lamp */
#define CE_FN_GP1      12    /* generic table-driven PWM 1 (e.g. VICS, purge) */
#define CE_FN_GP2      13
#define CE_FN_N2O      14    /* nitrous solenoid relay */
#define CE_FN_RUN      15    /* on while the engine turns */
#define CE_NFN         16
#define CE_FN_OPTS "\"off\", \"idle valve\", \"VVT valve\", \"boost solenoid\", \"alternator\", " \
    "\"O2 heater\", \"fuel pump\", \"main relay\", \"A/C relay\", \"fan 1\", \"fan 2\", " \
    "\"check engine lamp\", \"generic PWM 1\", \"generic PWM 2\", \"nitrous relay\", \"on while running\""
#define CE_ONOFF "\"off\", \"on\""
#define CE_POL   "\"active high\", \"active low\""
/* rusEFI's vvt_mode_e names, shortened (C89 caps a string at 509 characters); the
   modes cefi does not run (MAP sync, board-specific) are INVALID */
#define CE_VVT_MODES "\"inactive\", \"single tooth\", \"2JZ 3 tooth\", \"Miata NB2\", " \
    "\"4G69\", \"Bosch quick start\", \"4/1\", \"ST 170\", \"Barra 3+1\", \"Nissan VQ\", " \
    "\"Honda K int\", \"MR18\", \"3A92\", \"INVALID\", \"Phaser V8\", " \
    "\"Skyactiv\", \"Honda K exh\", \"VANOS\", \"4G63\", " \
    "\"Coyote\", \"6G72\", \"Honda 600\", \"Mazda L\", \"dev\", \"HR12DDR in\", " \
    "\"INVALID\", \"INVALID\", \"UZ 3 tooth\", \"Subaru 3-1-2-1\", \"INVALID\", \"INVALID\", " \
    "\"6G75\", \"INVALID\", \"INVALID\", \"INVALID\", \"VK56DE\", \"Phaser V6\""
#define CE_CAMS  "\"bank 1 intake\", \"bank 1 exhaust\", \"bank 2 intake\", \"bank 2 exhaust\""
#define CE_AXES  "\"MAP\", \"TPS\", \"coolant\", \"intake air\", \"vehicle speed\""

#define CE_CFG_SCALARS(X) \
 X(displacement_cc, U16,   0, "cc",    "1",     "100",  "8000",  0, "") \
 X(cylinders,       U08,   2, "",      "1",     "1",    "12",    0, "") \
 X(trigger_type,    U08,   3, "",      "",      "",     "",      0, "\"Miata NA CAS (1990-97)\", \"Miata NB crank+cam (1999-2005)\", \"missing-tooth wheel (N-M)\", \"table shape (see trig_shape)\", \"rusEFI trigger (see trig_rusefi)\"") \
 X(trigger_offset,  S16,   4, "deg",   "0.1",   "-720", "720",   1, "") \
 X(trig_teeth,      U08, 3504, "",      "1",     "3",    "120",   0, "") \
 X(trig_missing,    U08, 3505, "",      "1",     "1",    "3",     0, "") \
 X(trig_on_cam,     U08, 3506, "",      "",      "",     "",      0, "\"crank (one turn per revolution)\", \"cam (one turn per cycle)\"") \
 X(trig_cam,        U08, 3507, "",      "",      "",     "",      0, "\"none (wasted spark, batch fuel)\", \"one tooth per cycle\"") \
 X(trig_shape,      U08, 3508, "",      "",      "",     "",      0, "\"Toyota 36-2 (crank)\", \"Subaru 36-2-2-2 (EJ crank)\", \"Subaru 6/7 (EJ crank + 7-tooth cam)\"") \
 X(pin_iacv,        U08, 3584, "",      "1",     "0",    "32",    0, "") \
 X(pin_vvt,         U08, 3585, "",      "1",     "0",    "32",    0, "") \
 X(pin_boost,       U08, 3586, "",      "1",     "0",    "32",    0, "") \
 X(pin_alt,         U08, 3587, "",      "1",     "0",    "32",    0, "") \
 X(pin_fp,          U08, 3588, "",      "1",     "0",    "32",    0, "") \
 X(pin_mainrly,     U08, 3589, "",      "1",     "0",    "32",    0, "") \
 X(pin_ac,          U08, 3590, "",      "1",     "0",    "32",    0, "") \
 X(pin_fan,         U08, 3591, "",      "1",     "0",    "32",    0, "") \
 X(pin_cel,         U08, 3592, "",      "1",     "0",    "32",    0, "") \
 X(pin_ls7,         U08, 3593, "",      "1",     "0",    "32",    0, "") \
 X(pin_tach,        U08, 3594, "",      "1",     "0",    "32",    0, "") \
 X(trigger_invert,  U08,   6, "",      "",      "",     "",      0, "\"normal\", \"invert crank\", \"invert cam\", \"invert both\"") \
 X(ign_mode,        U08,   7, "",      "",      "",     "",      0, "\"wasted spark\", \"coil on plug\", \"one coil (distributor)\", \"two coils (distributors)\"") \
 X(inj_mode,        U08,   8, "",      "",      "",     "",      0, "\"batch\", \"sequential\", \"simultaneous\", \"single point\"") \
 X(cam_sync_angle,  S16,  10, "deg",   "0.1",   "-180", "720",   1, "") \
 X(inj_flow,        U16,  12, "cc/min","1",     "50",   "3000",  0, "") \
 X(fuel_density,    U16,  14, "g/L",   "1",     "500",  "1000",  0, "") \
 X(stoich,          U16,  16, "AFR",   "0.01",  "5",    "20",    2, "") \
 X(rev_limit,       U16,  20, "rpm",   "1",     "1000", "12000", 0, "") \
 X(rev_hyst,        U16,  22, "rpm",   "1",     "0",    "1000",  0, "") \
 X(crank_rpm,       U16,  24, "rpm",   "1",     "100",  "1000",  0, "") \
 X(crank_advance,   S16,  26, "deg",   "0.1",   "-10",  "30",    1, "") \
 X(max_dwell,       U16,  28, "ms",    "0.001", "1",    "15",    2, "") \
 X(map_v0,          U16,  30, "V",     "0.001", "0",    "5",     3, "") \
 X(map_v1,          U16,  32, "V",     "0.001", "0",    "5",     3, "") \
 X(map_p0,          U16,  34, "kPa",   "0.1",   "0",    "1000",  1, "") \
 X(map_p1,          U16,  36, "kPa",   "0.1",   "0",    "1000",  1, "") \
 X(tps_v0,          U16,  38, "V",     "0.001", "0",    "5",     3, "") \
 X(tps_v1,          U16,  40, "V",     "0.001", "0",    "5",     3, "") \
 X(vref,            U16,  42, "V",     "0.001", "3",    "3.6",   3, "") \
 X(an_div,          U16,  44, "",      "0.001", "1",    "10",    3, "") \
 X(vbat_div,        U16,  46, "",      "0.001", "1",    "20",    3, "") \
 X(ae_rate,         U16,  48, "%/s",   "1",     "10",   "5000",  0, "") \
 X(ae_time,         U16,  52, "ms",    "1",     "0",    "2000",  0, "") \
 X(fan_on,          S16,  54, "C",     "0.1",   "0",    "130",   1, "") \
 X(fan_off,         S16,  56, "C",     "0.1",   "0",    "130",   1, "") \
 X(fp_prime,        U08,  58, "s",     "1",     "0",    "10",    0, "") \
 X(drv_delay,       U08,  59, "ms",    "10",    "100",  "2550",  0, "") \
 X(load_mode,       U08, 1664, "",     "",      "",     "",      0, "\"speed density (MAP)\", \"alpha-N (TPS)\", \"MAF\"") \
 X(lambda_src,      U08, 1665, "",     "",      "",     "",      0, "\"none\", \"analog 0-5 V (AFR input)\", \"CAN wideband (on-board)\"") \
 X(stft_on,         U08, 1666, "",     "",      "",     "",      0, CE_ONOFF) \
 X(rev_cut,         U08, 1667, "",     "",      "",     "",      0, "\"fuel\", \"spark\", \"fuel and spark\"") \
 X(timing_mode,     U08, 1668, "",     "",      "",     "",      0, "\"tables\", \"fixed (timing light check)\"") \
 X(tach_on,         U08, 1669, "",     "",      "",     "",      0, CE_ONOFF) \
 X(idle_mode,       U08, 1670, "",     "",      "",     "",      0, "\"open loop\", \"closed loop\"") \
 X(idle_timing_on,  U08, 1671, "",     "",      "",     "",      0, CE_ONOFF) \
 X(vvt_on,          U08, 1672, "",     "",      "",     "",      0, "\"off (valve parked)\", \"closed loop\"") \
 X(boost_mode,      U08, 1673, "",     "",      "",     "",      0, "\"off\", \"open loop\", \"closed loop\"") \
 X(alt_on,          U08, 1674, "",     "",      "",     "",      0, CE_ONOFF) \
 X(knock_on,        U08, 1675, "",     "",      "",     "",      0, CE_ONOFF) \
 X(flex_on,         U08, 1676, "",     "",      "",     "",      0, CE_ONOFF) \
 X(launch_on,       U08, 1677, "",     "",      "",     "",      0, CE_ONOFF) \
 X(n2o_on,          U08, 1678, "",     "",      "",     "",      0, CE_ONOFF) \
 X(ign_sense,       U08, 1679, "",     "",      "",     "",      0, "\"off\", \"key sense on VIGN (2003-05)\"") \
 X(can_on,          U08, 1680, "",     "",      "",     "",      0, CE_ONOFF) \
 X(can_bcast,       U08, 1681, "",     "",      "",     "",      0, CE_ONOFF) \
 X(sd_log,          U08, 1682, "",     "",      "",     "",      0, CE_ONOFF) \
 X(lam_prot_on,     U08, 1683, "",     "",      "",     "",      0, CE_ONOFF) \
 X(ac_sw_pol,       U08, 1684, "",     "",      "",     "",      0, CE_POL) \
 X(clutch_pol,      U08, 1685, "",     "",      "",     "",      0, CE_POL) \
 X(n2o_pol,         U08, 1686, "",     "",      "",     "",      0, CE_POL) \
 X(fps_comp,        U08, 1687, "",     "",      "",     "",      0, "\"off\", \"fixed rail pressure (returnless)\"") \
 X(out_iacv,        U08, 1688, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(out_vvt,         U08, 1689, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(out_boost,       U08, 1690, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(out_alt,         U08, 1691, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(out_fp,          U08, 1692, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(out_mainrly,     U08, 1693, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(out_ac,          U08, 1694, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(out_fan,         U08, 1695, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(out_cel,         U08, 1696, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(out_ls7,         U08, 1697, "",     "",      "",     "",      0, CE_FN_OPTS) \
 X(gp1_axis,        U08, 1698, "",     "",      "",     "",      0, CE_AXES) \
 X(gp2_axis,        U08, 1699, "",     "",      "",     "",      0, CE_AXES) \
 X(wbo_idx,         U08, 1700, "",     "1",     "0",    "7",     0, "") \
 X(dfco_on,         U08, 1701, "",     "",      "",     "",      0, CE_ONOFF) \
 X(idle_hz,         U16, 1728, "Hz",   "1",     "0",    "1000",  0, "") \
 X(idle_tps,        S16, 1730, "%",    "0.1",   "0",    "50",    1, "") \
 X(idle_p,          U16, 1732, "%/rpm","0.0001","0",    "6",     4, "") \
 X(idle_i,          U16, 1734, "%/rpm/s","0.0001","0",  "6",     4, "") \
 X(idle_d,          U16, 1736, "%s/rpm","0.0001","0",   "6",     4, "") \
 X(idle_min,        S16, 1738, "%",    "0.1",   "-100", "100",   1, "") \
 X(idle_max,        S16, 1740, "%",    "0.1",   "-100", "100",   1, "") \
 X(idle_ac_add,     S16, 1742, "%",    "0.1",   "0",    "50",    1, "") \
 X(idle_fan_add,    S16, 1744, "%",    "0.1",   "0",    "50",    1, "") \
 X(idle_taper,      U16, 1746, "ms",   "1",     "0",    "20000", 0, "") \
 X(idle_tmg_gain,   U16, 1748, "deg/100rpm","0.01","0", "20",    2, "") \
 X(idle_tmg_max,    S16, 1750, "deg",  "0.1",   "0",    "20",    1, "") \
 X(idle_window,     U16, 1752, "rpm",  "1",     "0",    "2000",  0, "") \
 X(vvt_hz,          U16, 1754, "Hz",   "1",     "0",    "1000",  0, "") \
 X(vvt_p,           U16, 1756, "%/deg","0.001", "0",    "60",    3, "") \
 X(vvt_i,           U16, 1758, "%/deg/s","0.001","0",   "60",    3, "") \
 X(vvt_d,           U16, 1760, "%s/deg","0.001","0",    "60",    3, "") \
 X(vvt_min,         S16, 1762, "%",    "0.1",   "0",    "100",   1, "") \
 X(vvt_max,         S16, 1764, "%",    "0.1",   "0",    "100",   1, "") \
 X(vvt_offset,      S16, 1766, "deg",  "0.1",   "-360", "360",   1, "") \
 X(vvt_min_clt,     S16, 1768, "C",    "0.1",   "-40",  "120",   1, "") \
 X(vvt_min_rpm,     U16, 1770, "rpm",  "1",     "0",    "5000",  0, "") \
 X(vvt_cam_mode1,   U08, 3708, "",     "",      "",     "",      0, CE_VVT_MODES) \
 X(vvt_cam_mode2,   U08, 3709, "",     "",      "",     "",      0, CE_VVT_MODES) \
 X(vvt_cam_sync,    U08, 3710, "",     "",      "",     "",      0, CE_CAMS) \
 X(vvt_cam_inv,     U08, 3711, "",     "",      "",     "",      0, "\"normal\", \"invert intake cams\", \"invert exhaust cams\", \"invert both\"") \
 X(vvt_cam_in1,     U08, 3727, "",     "",      "",     "",      0, CE_ONOFF) \
 X(vvt_cam_in2,     U08, 3728, "",     "",      "",     "",      0, CE_ONOFF) \
 X(vvt_cam_in3,     U08, 3729, "",     "",      "",     "",      0, CE_ONOFF) \
 X(vvt_cam_in4,     U08, 3730, "",     "",      "",     "",      0, CE_ONOFF) \
 X(vvt_cam_off1,    S16, 3712, "deg",  "0.1",   "-720", "1000",  1, "") \
 X(vvt_cam_off2,    S16, 3714, "deg",  "0.1",   "-720", "1000",  1, "") \
 X(vvt_cam_off3,    S16, 3716, "deg",  "0.1",   "-720", "1000",  1, "") \
 X(vvt_cam_off4,    S16, 3718, "deg",  "0.1",   "-720", "1000",  1, "") \
 X(vvt_cam_maxrpm,  U16, 3720, "rpm",  "1",     "0",    "12500", 0, "") \
 X(vvt_cam_2jz_pos, U16, 3722, "deg",  "1",     "0",    "360",   0, "") \
 X(vvt_cam_2jz_prec,U08, 3724, "deg",  "1",     "0",    "255",   0, "") \
 X(vvt_cam_gap_on,  U08, 3725, "",     "",      "",     "",      0, CE_ONOFF) \
 X(vvt_cam_gap_n,   U08, 3726, "",     "1",     "0",    "4",     0, "") \
 X(vvt_cam_gfrom1,  U16, 3732, "ratio","0.001", "0",    "20",    3, "") \
 X(vvt_cam_gto1,    U16, 3740, "ratio","0.001", "0",    "20",    3, "") \
 X(vvt_cam_gfrom2,  U16, 3734, "ratio","0.001", "0",    "20",    3, "") \
 X(vvt_cam_gto2,    U16, 3742, "ratio","0.001", "0",    "20",    3, "") \
 X(vvt_cam_gfrom3,  U16, 3736, "ratio","0.001", "0",    "20",    3, "") \
 X(vvt_cam_gto3,    U16, 3744, "ratio","0.001", "0",    "20",    3, "") \
 X(vvt_cam_gfrom4,  U16, 3738, "ratio","0.001", "0",    "20",    3, "") \
 X(vvt_cam_gto4,    U16, 3746, "ratio","0.001", "0",    "20",    3, "") \
 X(boost_hz,        U16, 1772, "Hz",   "1",     "0",    "1000",  0, "") \
 X(boost_p,         U16, 1774, "%/kPa","0.001", "0",    "60",    3, "") \
 X(boost_i,         U16, 1776, "%/kPa/s","0.001","0",   "60",    3, "") \
 X(boost_d,         U16, 1778, "%s/kPa","0.001","0",    "60",    3, "") \
 X(boost_min,       S16, 1780, "%",    "0.1",   "-100", "100",   1, "") \
 X(boost_max,       S16, 1782, "%",    "0.1",   "-100", "100",   1, "") \
 X(boost_cut,       U16, 1784, "kPa",  "0.1",   "0",    "600",   1, "") \
 X(alt_hz,          U16, 1786, "Hz",   "1",     "0",    "1000",  0, "") \
 X(alt_target,      U16, 1788, "V",    "0.001", "12",   "15.5",  2, "") \
 X(alt_p,           U16, 1790, "%/V",  "0.1",   "0",    "500",   1, "") \
 X(alt_i,           U16, 1792, "%/V/s","0.1",   "0",    "500",   1, "") \
 X(alt_d,           U16, 1794, "%s/V", "0.1",   "0",    "500",   1, "") \
 X(alt_min,         S16, 1796, "%",    "0.1",   "0",    "100",   1, "") \
 X(alt_max,         S16, 1798, "%",    "0.1",   "0",    "100",   1, "") \
 X(alt_base,        S16, 1800, "%",    "0.1",   "0",    "100",   1, "") \
 X(vvt_base,        S16, 1802, "%",    "0.1",   "0",    "100",   1, "") \
 X(fan2_on,         S16, 1804, "C",    "0.1",   "0",    "130",   1, "") \
 X(fan2_off,        S16, 1806, "C",    "0.1",   "0",    "130",   1, "") \
 X(ac_min_rpm,      U16, 1808, "rpm",  "1",     "0",    "2000",  0, "") \
 X(ac_max_tps,      S16, 1810, "%",    "0.1",   "0",    "100",   1, "") \
 X(ac_max_clt,      S16, 1812, "C",    "0.1",   "0",    "130",   1, "") \
 X(ac_delay,        U16, 1814, "ms",   "1",     "0",    "5000",  0, "") \
 X(stft_min_clt,    S16, 1816, "C",    "0.1",   "-40",  "120",   1, "") \
 X(stft_delay,      U16, 1818, "s",    "1",     "0",    "600",   0, "") \
 X(stft_gain,       U16, 1820, "1/s",  "0.01",  "0",    "10",    2, "") \
 X(stft_idle_add,   S16, 1822, "%",    "0.1",   "0",    "25",    1, "") \
 X(stft_idle_rem,   S16, 1824, "%",    "0.1",   "0",    "25",    1, "") \
 X(stft_cruise_add, S16, 1826, "%",    "0.1",   "0",    "25",    1, "") \
 X(stft_cruise_rem, S16, 1828, "%",    "0.1",   "0",    "25",    1, "") \
 X(stft_power_add,  S16, 1830, "%",    "0.1",   "0",    "25",    1, "") \
 X(stft_power_rem,  S16, 1832, "%",    "0.1",   "0",    "25",    1, "") \
 X(stft_power_map,  U16, 1834, "kPa",  "0.1",   "0",    "400",   1, "") \
 X(lam_v0,          U16, 1836, "V",    "0.001", "0",    "5",     3, "") \
 X(lam_v1,          U16, 1838, "V",    "0.001", "0",    "5",     3, "") \
 X(lam_l0,          U16, 1840, "lambda","0.001","0.5",  "2",     3, "") \
 X(lam_l1,          U16, 1842, "lambda","0.001","0.5",  "2",     3, "") \
 X(lamp_rpm,        U16, 1844, "rpm",  "1",     "0",    "12000", 0, "") \
 X(lamp_map,        U16, 1846, "kPa",  "0.1",   "0",    "400",   1, "") \
 X(lamp_tps,        S16, 1848, "%",    "0.1",   "0",    "100",   1, "") \
 X(lamp_dev,        U16, 1850, "lambda","0.001","0",    "0.5",   3, "") \
 X(lamp_time,       U16, 1852, "ms",   "1",     "0",    "10000", 0, "") \
 X(lamp_restore_tps,S16, 1854, "%",    "0.1",   "0",    "100",   1, "") \
 X(dfco_rpm,        U16, 1856, "rpm",  "1",     "0",    "8000",  0, "") \
 X(dfco_resume,     U16, 1858, "rpm",  "1",     "0",    "8000",  0, "") \
 X(dfco_tps,        S16, 1860, "%",    "0.1",   "0",    "20",    1, "") \
 X(dfco_map,        U16, 1862, "kPa",  "0.1",   "0",    "100",   1, "") \
 X(dfco_clt,        S16, 1864, "C",    "0.1",   "-40",  "120",   1, "") \
 X(dfco_delay,      U16, 1866, "ms",   "1",     "0",    "10000", 0, "") \
 X(ase_time,        U16, 1868, "ms",   "1",     "0",    "60000", 0, "") \
 X(soft_window,     U16, 1870, "rpm",  "1",     "0",    "2000",  0, "") \
 X(soft_retard,     S16, 1872, "deg",  "0.1",   "0",    "30",    1, "") \
 X(fixed_adv,       S16, 1874, "deg",  "0.1",   "-10",  "40",    1, "") \
 X(fps_ref,         U16, 1876, "kPa",  "0.1",   "100",  "800",   1, "") \
 X(fps_rail,        U16, 1878, "kPa",  "0.1",   "100",  "800",   1, "") \
 X(crank_dwell,     U16, 1880, "ms",   "0.001", "1",    "10",    2, "") \
 X(flood_tps,       S16, 1882, "%",    "0.1",   "50",   "100",   1, "") \
 X(flex_stoich,     U16, 1884, "AFR",  "0.01",  "5",    "20",    2, "") \
 X(launch_rpm,      U16, 1886, "rpm",  "1",     "1000", "9000",  0, "") \
 X(launch_speed,    U16, 1888, "km/h", "0.1",   "0",    "50",    1, "") \
 X(launch_tps,      S16, 1890, "%",    "0.1",   "0",    "100",   1, "") \
 X(launch_adv,      S16, 1892, "deg",  "0.1",   "-20",  "40",    1, "") \
 X(nls_rpm,         U16, 1894, "rpm",  "1",     "0",    "9000",  0, "") \
 X(n2o_tps,         S16, 1896, "%",    "0.1",   "0",    "100",   1, "") \
 X(n2o_min_rpm,     U16, 1898, "rpm",  "1",     "0",    "9000",  0, "") \
 X(n2o_max_rpm,     U16, 1900, "rpm",  "1",     "0",    "9000",  0, "") \
 X(n2o_min_clt,     S16, 1902, "C",    "0.1",   "-40",  "120",   1, "") \
 X(n2o_fuel,        S16, 1904, "%",    "0.1",   "0",    "100",   1, "") \
 X(n2o_retard,      S16, 1906, "deg",  "0.1",   "0",    "20",    1, "") \
 X(vss_ppkm,        U16, 1908, "pulses/km","1", "0",    "60000", 0, "") \
 X(knock_hz,        U16, 1910, "Hz",   "1",     "3000", "20000", 0, "") \
 X(knock_start,     S16, 1912, "deg ATDC","0.1","0",    "90",    1, "") \
 X(knock_len,       U16, 1914, "deg",  "0.1",   "10",   "120",   1, "") \
 X(knock_step,      S16, 1916, "deg",  "0.1",   "0",    "10",    1, "") \
 X(knock_max,       S16, 1918, "deg",  "0.1",   "0",    "20",    1, "") \
 X(knock_recover,   U16, 1920, "deg/s","0.1",   "0",    "20",    1, "") \
 X(gp1_hz,          U16, 1922, "Hz",   "1",     "0",    "1000",  0, "") \
 X(gp1_on,          S16, 1924, "%",    "0.1",   "0",    "100",   1, "") \
 X(gp1_off,         S16, 1926, "%",    "0.1",   "0",    "100",   1, "") \
 X(gp2_hz,          U16, 1928, "Hz",   "1",     "0",    "1000",  0, "") \
 X(gp2_on,          S16, 1930, "%",    "0.1",   "0",    "100",   1, "") \
 X(gp2_off,         S16, 1932, "%",    "0.1",   "0",    "100",   1, "") \
 X(aux1_v0,         U16, 1934, "V",    "0.001", "0",    "5",     3, "") \
 X(aux1_v1,         U16, 1936, "V",    "0.001", "0",    "5",     3, "") \
 X(aux1_y0,         S16, 1938, "",     "0.1",   "-1000","3000",  1, "") \
 X(aux1_y1,         S16, 1940, "",     "0.1",   "-1000","3000",  1, "") \
 X(aux2_v0,         U16, 1942, "V",    "0.001", "0",    "5",     3, "") \
 X(aux2_v1,         U16, 1944, "V",    "0.001", "0",    "5",     3, "") \
 X(aux2_y0,         S16, 1946, "",     "0.1",   "-1000","3000",  1, "") \
 X(aux2_y1,         S16, 1948, "",     "0.1",   "-1000","3000",  1, "") \
 X(aux3_v0,         U16, 1950, "V",    "0.001", "0",    "5",     3, "") \
 X(aux3_v1,         U16, 1952, "V",    "0.001", "0",    "5",     3, "") \
 X(aux3_y0,         S16, 1954, "",     "0.1",   "-1000","3000",  1, "") \
 X(aux3_y1,         S16, 1956, "",     "0.1",   "-1000","3000",  1, "") \
 X(can_base,        U16, 1958, "",     "1",     "0",    "2047",  0, "") \
 X(main_off_delay,  U16, 1960, "ms",   "1",     "0",    "30000", 0, "") \
 X(idle_ac_rpm,     U16, 1962, "rpm",  "1",     "0",    "500",   0, "") \
 X(trig_rusefi,     U08, 1964, "",     "",      "",     "",      0, CE_OPTS_TT) \
 X(trig_rf_cam,     U08, 1965, "",     "",      "",     "",      0, "\"crank (one turn per revolution)\", \"cam (one turn per cycle)\"") \
 X(trig_rf_teeth,   U16, 1966, "",     "1",     "0",    "300",   0, "") \
 X(trig_rf_skip,    U16, 1968, "",     "1",     "0",    "300",   0, "") \
 X(tchg_mode,       U08, 3772, "",     "",      "",     "",      0, "\"off (intake air temperature)\", \"RPM and TPS\", \"air flow interpolation\", \"table vs air flow\"") \
 X(iat_fuel_on,     U08, 3773, "",     "",      "",     "",      0, CE_ONOFF) \
 X(tchg_k_500_0,    U16, 3774, "",     "0.001", "0",    "1",     3, "") \
 X(tchg_k_500_100,  U16, 3776, "",     "0.001", "0",    "1",     3, "") \
 X(tchg_k_8000_0,   U16, 3778, "",     "0.001", "0",    "1",     3, "") \
 X(tchg_k_8000_100, U16, 3780, "",     "0.001", "0",    "1",     3, "") \
 X(tchg_coef_min,   U16, 3782, "",     "0.001", "0",    "1",     3, "") \
 X(tchg_coef_max,   U16, 3784, "",     "0.001", "0",    "1",     3, "") \
 X(tchg_flow_max,   U16, 3786, "kg/h", "0.1",   "0",    "1000",  1, "") \
 X(tchg_incr,       U16, 3788, "C/s",  "0.1",   "0",    "100",   1, "") \
 X(tchg_decr,       U16, 3790, "C/s",  "0.1",   "0",    "100",   1, "") \
 X(ww_tau,          U16, 3848, "s",    "0.01",  "0",    "3",     2, "") \
 X(ww_beta,         U16, 3850, "",     "0.01",  "0",    "1",     2, "") \
 X(ww_complex,      U08, 3852, "",     "",      "",     "",      0, "\"basic (constants)\", \"advanced (tables)\"") \
 X(inj_nl_mode,     U08, 3853, "",     "",      "",     "",      0, "\"none\", \"polynomial adder\", \"Ford (dual slope)\"") \
 X(inj_nl_below,    U16, 3910, "ms",   "0.001", "0",    "30",    3, "") \
 X(inj_ford_slope,  U16, 3912, "g/s",  "0.001", "0",    "65",    3, "") \
 X(inj_ford_bp,     U16, 3914, "mg",   "0.001", "0",    "65",    3, "") \
 X(inj_poly0,      S16, 3916, "ms", "0.0001", "-3.2768", "3.2767", 4, "") \
 X(inj_poly1,      S16, 3918, "", "0.0001", "-3.2768", "3.2767", 4, "") \
 X(inj_poly2,      S16, 3920, "ms^-1", "0.0001", "-3.2768", "3.2767", 4, "") \
 X(inj_poly3,      S16, 3922, "ms^-2", "0.0001", "-3.2768", "3.2767", 4, "") \
 X(inj_poly4,      S16, 3924, "ms^-3", "0.0001", "-3.2768", "3.2767", 4, "") \
 X(inj_poly5,      S16, 3926, "ms^-4", "0.0001", "-3.2768", "3.2767", 4, "") \
 X(inj_poly6,      S16, 3928, "ms^-5", "0.0001", "-3.2768", "3.2767", 4, "") \
 X(inj_poly7,      S16, 3930, "ms^-6", "0.0001", "-3.2768", "3.2767", 4, "") \
 X(wot_on,          U08, 3932, "",     "",      "",     "",      0, CE_ONOFF) \
 X(ve_idle_on,      U08, 3933, "",     "",      "",     "",      0, CE_ONOFF) \
 X(wot_tps,         S16, 3934, "%",    "0.1",   "0",    "100",   1, "") \
 X(crank_tps_on,    U08, 4008, "",     "",      "",     "",      0, CE_ONOFF) \
 X(baro_corr_on,    U08, 4042, "",     "",      "",     "",      0, CE_ONOFF) \
 X(tune1_rev,       U16, 4088, "",     "1",     "0",    "65535", 0, "") \
 X(tune_layout,     U16, 4092, "",     "1",     "0",    "65535", 0, "") \
 X(year_preset,     U08, 4094, "",     "",      "",     "",      0, "\"none\", \"1989-93 NA6\", \"1994-95 NA8\", \"1996-97 NA8\", \"1999-2000 NB1\", \"2001-02 NB2\", \"2003-05 NB2\"")

#define CE_CFG_ARRAYS(X) \
 X(clt_mv,          S16,   64,  16,  1, "V",   "0.001", "0",    "5",     3) \
 X(clt_t,           S16,   96,  16,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(iat_mv,          S16,  128,  16,  1, "V",   "0.001", "0",    "5",     3) \
 X(iat_t,           S16,  160,  16,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(wue_bins,        S16,  192,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(wue,             S16,  208,   8,  1, "%",   "0.1",   "100",  "300",   1) \
 X(crank_bins,      S16,  224,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(crank_pw,        S16,  240,   8,  1, "ms",  "0.001", "0",    "30",    2) \
 X(dead_bins,       S16,  256,   8,  1, "V",   "0.001", "6",    "18",    2) \
 X(dead,            S16,  272,   8,  1, "ms",  "0.001", "0",    "5",     3) \
 X(dwell_bins,      S16,  288,   8,  1, "V",   "0.001", "6",    "18",    2) \
 X(dwell,           S16,  304,   8,  1, "ms",  "0.001", "0",    "10",    2) \
 X(ve_rpm,          S16,  320,  16,  1, "rpm", "1",     "0",    "12000", 0) \
 X(ve_map,          S16,  352,  16,  1, "kPa", "0.1",   "0",    "400",   1) \
 X(ve,              S16,  384,  16, 16, "%",   "0.1",   "0",    "200",   1) \
 X(ign_rpm,         S16,  896,  16,  1, "rpm", "1",     "0",    "12000", 0) \
 X(ign_map,         S16,  928,  16,  1, "kPa", "0.1",   "0",    "400",   1) \
 X(ign,             S16,  960,  16, 16, "deg", "0.1",   "-20",  "60",    1) \
 X(lam_rpm,         S16, 1472,   8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(lam_map,         S16, 1488,   8,  1, "kPa", "0.1",   "0",    "400",   1) \
 X(lambda,          S16, 1504,   8,  8, "",    "0.001", "0.6",  "1.5",   3) \
 X(idle_bins,       S16, 2048,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(idle_open,       S16, 2064,   8,  1, "%",   "0.1",   "0",    "100",   1) \
 X(idle_target,     S16, 2080,   8,  1, "rpm", "1",     "500",  "2500",  0) \
 X(idle_crank,      S16, 2096,   8,  1, "%",   "0.1",   "0",    "100",   1) \
 X(iat_adv_bins,    S16, 2112,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(iat_adv,         S16, 2128,   8,  1, "deg", "0.1",   "-20",  "20",    1) \
 X(clt_adv_bins,    S16, 2144,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(clt_adv,         S16, 2160,   8,  1, "deg", "0.1",   "-20",  "20",    1) \
 X(ase_bins,        S16, 2176,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(ase,             S16, 2192,   8,  1, "%",   "0.1",   "0",    "200",   1) \
 X(clt_rev_bins,    S16, 2208,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(clt_rev,         S16, 2224,   8,  1, "rpm", "1",     "1000", "12000", 0) \
 X(ae_bins,         S16, 2240,   8,  1, "%/s", "1",     "0",    "5000",  0) \
 X(ae_amt,          S16, 2256,   8,  1, "%",   "0.1",   "0",    "200",   1) \
 X(flex_bins,       S16, 2272,   8,  1, "%",   "1",     "0",    "100",   0) \
 X(flex_adv,        S16, 2288,   8,  1, "deg", "0.1",   "-10",  "20",    1) \
 X(flex_crank,      S16, 2304,   8,  1, "%",   "0.1",   "50",   "300",   1) \
 X(maf_mv,          S16, 2320,  16,  1, "V",   "0.001", "0",    "5",     3) \
 X(maf_gs,          S16, 2352,  16,  1, "g/s", "0.1",   "0",    "1000",  1) \
 X(mest_tps,        S16, 2384,   8,  1, "%",   "0.1",   "0",    "100",   1) \
 X(mest_rpm,        S16, 2400,   8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(mest,            S16, 2416,   8,  8, "kPa", "0.1",   "0",    "400",   1) \
 X(boost_rpm,       S16, 2544,   8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(boost_tps,       S16, 2560,   8,  1, "%",   "0.1",   "0",    "100",   1) \
 X(boost_duty,      S16, 2576,   8,  8, "%",   "0.1",   "0",    "100",   1) \
 X(boost_target,    S16, 2704,   8,  8, "kPa", "0.1",   "0",    "400",   1) \
 X(vvt_rpm,         S16, 2832,   8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(vvt_map,         S16, 2848,   8,  1, "kPa", "0.1",   "0",    "400",   1) \
 X(vvt_target,      S16, 2864,   8,  8, "deg", "0.1",   "0",    "70",    1) \
 X(gp1_rpm,         S16, 2992,   8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(gp1_load,        S16, 3008,   8,  1, "",    "0.1",   "-400", "3000",  1) \
 X(gp1,             S16, 3024,   8,  8, "%",   "0.1",   "0",    "100",   1) \
 X(gp2_rpm,         S16, 3152,   8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(gp2_load,        S16, 3168,   8,  1, "",    "0.1",   "-400", "3000",  1) \
 X(gp2,             S16, 3184,   8,  8, "%",   "0.1",   "0",    "100",   1) \
 X(phase_rpm,       S16, 3312,   8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(phase_map,       S16, 3328,   8,  1, "kPa", "0.1",   "0",    "400",   1) \
 X(inj_phase,       S16, 3344,   8,  8, "deg", "0.1",   "0",    "720",   1) \
 X(knock_rpm,       S16, 3472,   8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(knock_thr,       S16, 3488,   8,  1, "dB",  "0.1",   "0",    "100",   1) \
 X(prime_bins,      S16, 3520,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(prime,           S16, 3536,   8,  1, "ms",  "0.001", "0",    "30",    2) \
 X(coast_rpm,       S16, 3552,   8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(coast,           S16, 3568,   8,  1, "%",   "0.1",   "0",    "100",   1) \
 X(cyl_fuel,        S16, 3600,  12,  1, "%",   "0.1",   "-20",  "20",    1) \
 X(cyl_adv,         S16, 3624,  12,  1, "deg", "0.1",   "-10",  "10",    1) \
 X(cyl_num,         S16, 3648,  12,  1, "",    "1",     "1",    "12",    0) \
 X(firing_order,    U08, 3672,  12,  1, "",    "1",     "0",    "12",    0) \
 X(inj_pin,         U08, 3684,  12,  1, "",    "1",     "0",    "32",    0) \
 X(ign_pin,         U08, 3696,  12,  1, "",    "1",     "0",    "32",    0) \
 X(tchg_bins,       S16, 3792,   8,  1, "kg/h", "1",    "0",    "1200",  0) \
 X(tchg_vals,       U08, 3808,   8,  1, "",    "0.01",  "0",    "1",     2) \
 X(iat_fuel_bins,   S16, 3816,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(iat_fuel,        S16, 3832,   8,  1, "%",   "0.1",   "0",    "500",   1) \
 X(ww_clt_bins,     S16, 3854,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(ww_map_bins,     U08, 3870,   8,  1, "kPa", "1",     "0",    "250",   0) \
 X(ww_tau_clt,      U08, 3878,   8,  1, "s",   "0.01",  "0",    "2.5",   2) \
 X(ww_beta_clt,     U08, 3886,   8,  1, "",    "0.01",  "0",    "1",     2) \
 X(ww_tau_map,      U08, 3894,   8,  1, "",    "0.01",  "0",    "2.5",   2) \
 X(ww_beta_map,     U08, 3902,   8,  1, "",    "0.01",  "0",    "2.5",   2) \
 X(wot_time,        S16, 3936,   8,  1, "s",   "0.1",   "0",    "30",    1) \
 X(wot_afr,         S16, 3952,   8,  1, "AFR", "0.01",  "-10",  "10",    2) \
 X(ve_idle_rpm,     U08, 3968,   4,  1, "rpm", "10",    "0",    "2500",  0) \
 X(ve_idle_load,    U08, 3972,   4,  1, "",    "1",     "0",    "250",   0) \
 X(ve_idle,         S16, 3976,   4,  4, "%",   "0.1",   "0",    "200",   1) \
 X(crank_tps_bins,  S16, 4010,   8,  1, "%",   "0.1",   "0",    "100",   1) \
 X(crank_tps,       S16, 4026,   8,  1, "",    "0.01",  "0",    "300",   2) \
 X(baro_corr_kpa,   U08, 4043,   4,  1, "kPa", "1",     "0",    "250",   0) \
 X(baro_corr_rpm,   U08, 4047,   4,  1, "rpm", "50",    "0",    "12750", 0) \
 X(baro_corr,       U16, 4052,   4,  4, "",    "0.001", "0",    "2",     3)

/* The fields of page 1 added after tune revision 0 (X(name, rev)), see CE_TUNE_REV. */
#define CE_CFG_SINCE(X) X(tune1_rev, 1)

/* The restart fields of page 1 (X(name)): the trigger, cam inputs, cylinder count and the
   output assignment. They change the structure the engine runs on (decoder, scheduler,
   output map), so ce_tune applies an edit to one only when the engine has stopped, then
   restarts the engine core (docs/TUNE_LAYOUT.md). Page 2's are CE_P2_<AREA>_RESTART. */
#define CE_CFG_RESTART(X) \
    X(trigger_type) X(trigger_invert) X(cam_sync_angle) \
    X(trig_teeth) X(trig_missing) X(trig_on_cam) X(trig_cam) X(trig_shape) \
    X(trig_rusefi) X(trig_rf_cam) X(trig_rf_teeth) X(trig_rf_skip) \
    X(vvt_cam_mode1) X(vvt_cam_mode2) X(vvt_cam_sync) X(vvt_cam_inv) \
    X(vvt_cam_in1) X(vvt_cam_in2) X(vvt_cam_in3) X(vvt_cam_in4) \
    X(vvt_cam_maxrpm) X(vvt_cam_2jz_pos) X(vvt_cam_2jz_prec) \
    X(vvt_cam_gap_on) X(vvt_cam_gap_n) \
    X(vvt_cam_gfrom1) X(vvt_cam_gfrom2) X(vvt_cam_gfrom3) X(vvt_cam_gfrom4) \
    X(vvt_cam_gto1) X(vvt_cam_gto2) X(vvt_cam_gto3) X(vvt_cam_gto4) \
    X(cylinders) X(pin_tach) X(pin_iacv) X(pin_vvt) X(pin_boost) X(pin_alt) X(pin_fp) \
    X(pin_mainrly) X(pin_ac) X(pin_fan) X(pin_cel) X(pin_ls7) \
    X(inj_pin) X(ign_pin) X(firing_order)

/* C types per page type */
typedef p_u8  ce_t_U08;
typedef p_s8  ce_t_S08;
typedef p_u16 ce_t_U16;
typedef p_s16 ce_t_S16;
typedef p_u32 ce_t_U32;
typedef float ce_t_F32;   /* IEEE-754 binary32 on the wire, little-endian (rusEFI's float) */

/* Bits (BIT fields, rusEFI's bit members): X(name, byte, bit, "off", "on", since). The value of a
   bit lives in ce_cfg.cbits, one bit per field, indexed by the enum below; the page byte and bit
   are in the field table. Only the codec (ce_tune, ce_cfg*_decode) writes them. No C bit-fields:
   offsetof cannot take them and their layout is implementation-defined. */
#define CE_CFG_BITS(X)       /* page 1 keeps its U08 booleans: its offsets are frozen */
#define CE_ALL_BITS(X) CE_CFG_BITS(X) CE_CFG2_BITS(X) CE_P4_BITS(X)
#define CE_X_BENUM(name, byte, bit, off, on, since) CE_BI_##name,
enum { CE_ALL_BITS(CE_X_BENUM) CE_NBITS };
#define CE_NBITW (CE_NBITS / 32 + 1)      /* words of cbits */
/* the value (0 or 1) of bit field f of tune c; unsigned shift and mask only */
#define CE_B(c, f) ((int)(((c)->cbits[CE_BI_##f >> 5] >> (CE_BI_##f & 31)) & 1u))

#define CE_X_SMEMBER(name, type, off, u, sc, lo, hi, dg, opts) ce_t_##type name;
#define CE_X_AMEMBER(name, type, off, rows, cols, u, sc, lo, hi, dg) ce_t_##type name[(rows) * (cols)];

/* The members are emitted by alignment: the 4-byte types first, then the 2-byte, then the
   bytes, so the struct has no padding between members (the wire offsets are in the field table,
   the codec uses offsetof). Each pass keeps only its own types: CE_MS<n>_<type> is the member
   of a scalar, CE_MA<n>_<type> of an array, or nothing. */
#define CE_MS4_U32(n) ce_t_U32 n;
#define CE_MS4_F32(n) ce_t_F32 n;
#define CE_MS4_U16(n)
#define CE_MS4_S16(n)
#define CE_MS4_U08(n)
#define CE_MS4_S08(n)
#define CE_MS2_U16(n) ce_t_U16 n;
#define CE_MS2_S16(n) ce_t_S16 n;
#define CE_MS2_U32(n)
#define CE_MS2_F32(n)
#define CE_MS2_U08(n)
#define CE_MS2_S08(n)
#define CE_MS1_U08(n) ce_t_U08 n;
#define CE_MS1_S08(n) ce_t_S08 n;
#define CE_MS1_U32(n)
#define CE_MS1_F32(n)
#define CE_MS1_U16(n)
#define CE_MS1_S16(n)
#define CE_MA4_U32(n, k) ce_t_U32 n[k];
#define CE_MA4_F32(n, k) ce_t_F32 n[k];
#define CE_MA4_U16(n, k)
#define CE_MA4_S16(n, k)
#define CE_MA4_U08(n, k)
#define CE_MA4_S08(n, k)
#define CE_MA2_U16(n, k) ce_t_U16 n[k];
#define CE_MA2_S16(n, k) ce_t_S16 n[k];
#define CE_MA2_U32(n, k)
#define CE_MA2_F32(n, k)
#define CE_MA2_U08(n, k)
#define CE_MA2_S08(n, k)
#define CE_MA1_U08(n, k) ce_t_U08 n[k];
#define CE_MA1_S08(n, k) ce_t_S08 n[k];
#define CE_MA1_U32(n, k)
#define CE_MA1_F32(n, k)
#define CE_MA1_U16(n, k)
#define CE_MA1_S16(n, k)
#define CE_X_SM4(name, type, off, u, sc, lo, hi, dg, opts) CE_MS4_##type(name)
#define CE_X_SM2(name, type, off, u, sc, lo, hi, dg, opts) CE_MS2_##type(name)
#define CE_X_SM1(name, type, off, u, sc, lo, hi, dg, opts) CE_MS1_##type(name)
#define CE_X_AM4(name, type, off, rows, cols, u, sc, lo, hi, dg) CE_MA4_##type(name, (rows) * (cols))
#define CE_X_AM2(name, type, off, rows, cols, u, sc, lo, hi, dg) CE_MA2_##type(name, (rows) * (cols))
#define CE_X_AM1(name, type, off, rows, cols, u, sc, lo, hi, dg) CE_MA1_##type(name, (rows) * (cols))

typedef struct ce_cfg {
    p_u32 cbits[CE_NBITW];
    CE_CFG_SCALARS(CE_X_SM4) CE_CFG_ARRAYS(CE_X_AM4)
    CE_CFG2_SCALARS(CE_X_SM4) CE_CFG2_ARRAYS(CE_X_AM4)
    CE_P4_SCALARS(CE_X_SM4) CE_P4_ARRAYS(CE_X_AM4)
    CE_CFG_SCALARS(CE_X_SM2) CE_CFG_ARRAYS(CE_X_AM2)
    CE_CFG2_SCALARS(CE_X_SM2) CE_CFG2_ARRAYS(CE_X_AM2)
    CE_P4_SCALARS(CE_X_SM2) CE_P4_ARRAYS(CE_X_AM2)
    CE_CFG_SCALARS(CE_X_SM1) CE_CFG_ARRAYS(CE_X_AM1)
    CE_CFG2_SCALARS(CE_X_SM1) CE_CFG2_ARRAYS(CE_X_AM1)
    CE_P4_SCALARS(CE_X_SM1) CE_P4_ARRAYS(CE_X_AM1)
} ce_cfg;

void ce_cfg_bit_set(ce_cfg *c, unsigned idx, int v);   /* set bit CE_BI_x of the tune to v */
#define CE_SETB(c, f, v) ce_cfg_bit_set((c), CE_BI_##f, (v))

/* the stored types of the decoded struct (ce_field.ty) */
#define CE_T_U08 0
#define CE_T_S08 1
#define CE_T_U16 2
#define CE_T_S16 3
#define CE_T_U32 4
#define CE_T_F32 5
#define CE_T_BIT 6    /* one bit of a byte: offset is the byte, bit the bit; the value is in ce_cfg.cbits */

/* Field descriptions, for the .ini generator, the layout test and the tune codec
   (ce_tune.c): where the member sits in ce_cfg, its stored type and its limits. */
typedef struct ce_field {
    const char *name;
    const char *type;      /* "U08" ... */
    int offset;
    int rows, cols;        /* 0, 0 for a scalar */
    const char *units, *scale, *lo, *hi;
    int digits;
    const char *opts;      /* bit options, "" for a number */
    int page;              /* 0: page 1, 1: page 2, 3: page 4 (the offset is within that page) */
    p_u16 member;          /* offsetof(ce_cfg, name); for a BIT field its index CE_BI_<name> */
    p_u8 ty;               /* CE_T_U08 ... CE_T_BIT */
    p_u8 bit;              /* BIT field: 0..7, the bit of the byte at `offset`; 0 for every other type */
    p_u8 since;            /* BIT field: the tune revision that added it (ce_field_since for the others) */
} ce_field;

/* The ini translate of a field: the user's value is (raw + translate) * scale. rusEFI shows
   cylinderBankSelect as bank 1 or 2 over a stored 0 or 1 (translate 1, limits 1..2); the
   field table keeps the raw limits (0, 1), and mkini, msq2cefi and fx_put add the translate.
   The value is data (ce_translate_tab in ce_cfg.c, by exact field name), not a name pattern. */
typedef struct { const char *name; int translate; } ce_translate_row;
extern const ce_translate_row ce_translate_tab[];
/* the translate of a field of ce_cfg_fields, 0 for the fields that have none */
int ce_field_translate(const ce_field *f);
#define CE_FIELD_TRANSLATE(f) ce_field_translate(f)

/* every field: page 1's first, then page 2's, each in declaration order */
extern const ce_field ce_cfg_fields[];
extern const int ce_cfg_nfields;
extern const int ce_cfg_nfields1;     /* how many of them are page 1's */
extern const int ce_cfg_nfields2;     /* page 1's and page 2's: page 4's fields follow */
/* bytes of the TunerStudio page: 0 CE_PAGE_SIZE, 1 CE_PAGE2_SIZE, 2 CE_PAGE3_SIZE (the Lua script),
   3 CE_P4_SIZE; 0 for any other number */
int ce_cfg_page_size(int page);

int  ce_type_size(const char *type);

/* ---- F32: IEEE-754 binary32 without type punning (docs/PORTING.md: single-precision float) ----
   Built from float multiplications by powers of two, so it needs no particular byte order
   or integer representation of float. Cold path: the codec, msq2cefi, setCalibration,
   defaults; never the engine's hot path. */
/* the float of the 32 bits; NaN and Inf set *ok = 0 (and give 0.0), anything else *ok = 1.
   Subnormals are exact. */
float ce_f32_from_bits(p_u32 u, int *ok);
/* the bits of a finite float (exact for every finite value; a NaN or Inf gives 0; negative
   zero keeps its sign, so a TunerStudio write of -0 reads back as written) */
p_u32 ce_f32_to_bits(float x);
/* a decimal string ("0.005", "-1200", "3.5") as a float: an exact integer mantissa, scaled by
   a power of ten in float (a limit off by 1 ulp is harmless); 0.0 for an empty string */
float ce_dec_f(const char *s);
/* bytes of one element of stored type ty (CE_T_*) */
int  ce_ty_size(int ty);
/* 1 if the field is a restart field (CE_CFG_RESTART, CE_P2_<AREA>_RESTART: ce_tune.h), by
   its index in ce_cfg_fields */
int  ce_field_restart(int field);
/* number of elements of a field: rows * cols, 1 for a scalar */
int  ce_field_count(const ce_field *f);

/* A field's limits as raw counts compare: raw * sm / 10^sd must lie in [lm, hm] / 10^dd. */
typedef struct ce_range {
    int on, sd, ld, hd, dd;
    p_s64 sm, lm, hm;
    int f32;               /* an F32 field: the limits are flo..fhi (floats), raw counts do not apply */
    float flo, fhi;
} ce_range;
void ce_field_range(const ce_field *f, ce_range *r);
/* 1 if the raw count is outside the limits (a field without limits: never) */
int  ce_range_outside(const ce_range *r, p_s32 raw);
/* 1 if the float is outside an F32 field's limits (NaN counts as outside) */
int  ce_range_outside_f(const ce_range *r, float v);
/* element k of the F32 field f (0.0 for any other type) */
float ce_field_getf(const ce_cfg *c, const ce_field *f, int k);
/* 1 if the stored bytes of one element of f are not a legal value: outside the limits, a U32
   above 2147483647, or an F32 that is NaN or Inf. r is ce_field_range of f. */
int  ce_field_bytes_outside(const ce_field *f, const ce_range *r, const unsigned char *in);
/* element k of field f of the tune, as a raw count (a U32 above 2147483647 is -1 - that
   does not occur in a tune that passes the range check) */
p_s32 ce_field_get(const ce_cfg *c, const ce_field *f, int k);
/* element k of f, little-endian, to / from its stored bytes (ce_type_size bytes), no range check */
void ce_field_enc(const ce_cfg *c, const ce_field *f, int k, unsigned char *out);
void ce_field_dec(ce_cfg *c, const ce_field *f, int k, const unsigned char *in);
/* the raw count the stored bytes of one element of f stand for; 0 if it cannot be one (a U32
   above 2147483647) */
int  ce_field_bytes_raw(const ce_field *f, const unsigned char *in, p_s32 *raw);
/* the raw count as the stored bytes of one element of f (wrapped to the type) */
void ce_field_raw_bytes(const ce_field *f, p_s32 raw, unsigned char *out);
/* page -> struct. Never fails; values are taken as stored. */
void ce_cfg_decode(ce_cfg *c, const unsigned char *page);
/* struct -> page (bytes outside any field are left as they are) */
void ce_cfg_encode(const ce_cfg *c, unsigned char *page);
/* the same for page 2 (CE_PAGE2_SIZE bytes) */
void ce_cfg2_decode(ce_cfg *c, const unsigned char *page);
void ce_cfg2_encode(const ce_cfg *c, unsigned char *page);
/* and page 4 (CE_P4_RECORD_SIZE bytes: the TunerStudio page and the record's revision stamps) */
void ce_cfg4_decode(ce_cfg *c, const unsigned char *page);
void ce_cfg4_encode(const ce_cfg *c, unsigned char *page);
/* every page-4 member of c to 0 (the rest untouched) */
void ce_cfg4_zero(ce_cfg *c);
/* every page-2 member of c to 0 (page 1 untouched); ce_cfg2_defaults expects this */
void ce_cfg2_zero(ce_cfg *c);
/* every page-2 member of src into dst (page 1 of dst untouched) */
void ce_cfg2_copy(ce_cfg *dst, const ce_cfg *src);
/* page 2's factory settings, every area's (ce_cfg_defaults calls this) */
void ce_cfg2_defaults(ce_cfg *c);
/* page 2's area checks (ce_cfg_check calls this after the field ranges) */
const char *ce_cfg2_check(const ce_cfg *c);
/* factory tune for the miata-ecus board, 1990-93 NA6 (see ce_cfg_defaults.c) */
void ce_cfg_defaults(ce_cfg *c);
/* NULL if the tune is usable, else a short reason (bins not ascending, ...) */
const char *ce_cfg_check(const ce_cfg *c);
/* the same with the two-stroke / no-sync trigger settings given (ce_trig.h); ce_cfg_check is this
   with the tune's own (twoStroke, allow_no_sync: ce_tsk_tune) */
struct ce_tsk_cfg;
const char *ce_cfg_check_tsk(const ce_cfg *c, const struct ce_tsk_cfg *tsk);

/* The page layout. tune_layout (offset 4092) and year_preset (4094) never move.
   Bump CE_CFG_LAYOUT when a field moves or changes meaning; a field added in free space
   needs no bump (an older tune reads it as 0). A tune saved before tune_layout existed
   reads 0, taken as layout 1. year_preset records the last year button pressed. */
#define CE_CFG_LAYOUT 1

/* The tune revision (docs/TUNE_LAYOUT.md, "Revisions"). One counter for every stored page: a merge
   that adds or changes ce_cfg fields adds 1 and tags the new fields in the SINCE lists
   (CE_CFG_SINCE, CE_P2_<AREA>_SINCE, CE_P4_SINCE; a BIT carries its revision in its row). Revision 0
   is exactly the field set of the rusefi-port firmware, which stored no revision: a record without
   one reads 0. A stored page is decoded only for the fields whose revision is not above the one it
   was written with; the others keep their factory default (not 0), so a field added to an existing
   area never loads as zero. Every page record carries the revision it was written with in a
   read-only field (tune1_rev, tune2_rev, tune4_rev): TunerStudio cannot write them, the .ini does not
   list them, and every burn stamps CE_TUNE_REV. */
#define CE_TUNE_REV 28
#define CE_TUNE1_REV_OFF 4088     /* tune1_rev in page 1 */
#define CE_TUNE2_REV_OFF 8188     /* tune2_rev in page 2 */

/* the SINCE lists of every page as one table: index in ce_cfg_fields, revision (a BIT's revision is
   in its field) */
typedef struct ce_since_row {
    p_u16 field;
    p_u8 rev;
} ce_since_row;
extern const ce_since_row ce_since_tab[];
extern const int ce_since_n;          /* its rows */
/* the revision that added field `field` (an index into ce_cfg_fields): 0 for a field of revision 0 */
int ce_field_since(int field);
/* the revision of every field at once (out has CE_SINCE_MAXF bytes): out[i] == ce_field_since(i);
   returns the number of fields */
#define CE_SINCE_MAXF 2048
int ce_since_fill(p_u8 *out);
/* 1 if TunerStudio and ce_tune_set may not change the field: the revision stamps */
int ce_field_readonly(int field);

/* The tune to run at power-up is built by ce_tune_load (ce_tune.h): in place, from the
   stored records, with these flags. */
#define CE_LOAD_DEFAULTS 1   /* page 1 is not the stored one */
#define CE_LOAD_BAD      2   /* a stored page 1 was refused (layout or checks) */
#define CE_LOAD_PRESET   4   /* the factory tune got the refused tune's year preset */
#define CE_LOAD_P2_DEFAULTS 8   /* page 2 is not the stored one (none, or refused) */
#define CE_LOAD_P2_BAD   16  /* a stored page 2 was refused (layout or checks) */
#define CE_LOAD_P4_DEFAULTS 32  /* page 4 is not the stored one (none, or refused): copied from page 1 */
#define CE_LOAD_P4_BAD   64  /* a stored page 4 was refused (layout or checks) */

/* The board output number (1..32, 0 = none) of each auxiliary slot, in CE_AUX_* order
   (ce_engine.h): pin_iacv .. pin_ls7. */
#define CE_NAUX_PINS 10
void ce_cfg_aux_pins(const ce_cfg *c, p_u8 *pins);

/* Model-year presets (ce_presets.c): the factory tune adjusted for each car. */
#define CE_PRESET_NA6     1   /* 1989-93 1.6, batch, wasted spark */
#define CE_PRESET_NA8_94  2   /* 1994-95 1.8, sequential */
#define CE_PRESET_NA8_96  3   /* 1996-97 1.8, OBD-II, O2 heater */
#define CE_PRESET_NB1     4   /* 1999-2000 */
#define CE_PRESET_NB2_EARLY 5 /* 2001-02 VVT, key-switched main relay */
#define CE_PRESET_NB2     6   /* 2003-05 VVT, ECU-held main relay, key sense */
#define CE_NPRESETS       6
/* The preset applied to c in place (the engine stopped, and restarted after it, see
   ce_tune_replaced). Returns 0 if `preset` is unknown (the tune is left unchanged). */
int  ce_cfg_preset(ce_cfg *c, int preset);
/* The same on a board with its own defaults (`board`, its part of the tune without a car, main.c board_only; or
   NULL): the factory tune, the board's defaults, then the car, in the order of rusEFI's resetConfigurationExt. The
   board's settings (the chips area, the switch bits, its sensors) go back to the values the hook gives, as rusEFI's
   reset re-applies the board's defaults; the car's cylinders, firing order and modes win; the outputs, the analog
   scaling, the thermistor tables and pull-ups and the MAP and TPS calibration c had are kept. With no hook the chips
   area and the switch bits are kept as they are. The loader and the TunerStudio command both use it. */
int  ce_cfg_preset_board(ce_cfg *c, int preset, void (*board)(ce_cfg *));

P_END_DECLS

#endif /* CE_CFG_H */
