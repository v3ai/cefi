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
 * type is U08 S08 U16 S16 or U32. "bit options" non-empty makes the field a list.
 * Offsets are explicit and checked by tests/test_cfg.c (no overlap, in bounds).
 */
#ifndef CE_CFG_H
#define CE_CFG_H

#include "ce_math.h"

P_BEGIN_DECLS

#define CE_PAGE_SIZE 1664

/* trigger_type */
#define CE_TRIG_NA_CAS 0     /* 1990-97: CAS with 4 SGT windows + 2 SGC windows per cam turn */
#define CE_TRIG_NB     1     /* 1999-2005: 4-tooth crank (70/110 deg) + 3-tooth cam */
/* ign_mode / inj_mode */
#define CE_IGN_WASTED  0
#define CE_IGN_COP     1
#define CE_INJ_BATCH   0
#define CE_INJ_SEQ     1

#define CE_CFG_SCALARS(X) \
 X(displacement_cc, U16,   0, "cc",    "1",     "100",  "8000",  0, "") \
 X(cylinders,       U08,   2, "",      "1",     "4",    "4",     0, "") \
 X(trigger_type,    U08,   3, "",      "",      "",     "",      0, "\"Miata NA CAS (1990-97)\", \"Miata NB crank+cam (1999-2005)\"") \
 X(trigger_offset,  S16,   4, "deg",   "0.1",   "-90",  "90",    1, "") \
 X(trigger_invert,  U08,   6, "",      "",      "",     "",      0, "\"normal\", \"invert crank\", \"invert cam\", \"invert both\"") \
 X(ign_mode,        U08,   7, "",      "",      "",     "",      0, "\"wasted spark\", \"coil on plug\"") \
 X(inj_mode,        U08,   8, "",      "",      "",     "",      0, "\"batch\", \"sequential\"") \
 X(main_relay,      U08,   9, "",      "",      "",     "",      0, "\"not driven\", \"held on while powered (2003-05)\"") \
 X(cam_sync_angle,  S16,  10, "deg",   "0.1",   "-180", "720",   1, "") \
 X(inj_flow,        U16,  12, "cc/min","1",     "50",   "3000",  0, "") \
 X(fuel_density,    U16,  14, "g/L",   "1",     "500",  "1000",  0, "") \
 X(stoich,          U16,  16, "AFR",   "0.01",  "5",    "20",    2, "") \
 X(inj_end_angle,   S16,  18, "deg",   "0.1",   "0",    "720",   1, "") \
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
 X(ae_amount,       U16,  50, "%",     "0.1",   "0",    "200",   1, "") \
 X(ae_time,         U16,  52, "ms",    "1",     "0",    "2000",  0, "") \
 X(fan_on,          S16,  54, "C",     "0.1",   "0",    "130",   1, "") \
 X(fan_off,         S16,  56, "C",     "0.1",   "0",    "130",   1, "") \
 X(fp_prime,        U08,  58, "s",     "1",     "0",    "10",    0, "") \
 X(drv_delay,       U08,  59, "ms",    "10",    "100",  "2550",  0, "")

#define CE_CFG_ARRAYS(X) \
 X(clt_mv,          S16,  64,  16,  1, "V",   "0.001", "0",    "5",     3) \
 X(clt_t,           S16,  96,  16,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(iat_mv,          S16, 128,  16,  1, "V",   "0.001", "0",    "5",     3) \
 X(iat_t,           S16, 160,  16,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(wue_bins,        S16, 192,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(wue,             S16, 208,   8,  1, "%",   "0.1",   "100",  "300",   1) \
 X(crank_bins,      S16, 224,   8,  1, "C",   "0.1",   "-40",  "150",   1) \
 X(crank_pw,        S16, 240,   8,  1, "ms",  "0.001", "0",    "30",    2) \
 X(dead_bins,       S16, 256,   8,  1, "V",   "0.001", "6",    "18",    2) \
 X(dead,            S16, 272,   8,  1, "ms",  "0.001", "0",    "5",     3) \
 X(dwell_bins,      S16, 288,   8,  1, "V",   "0.001", "6",    "18",    2) \
 X(dwell,           S16, 304,   8,  1, "ms",  "0.001", "0",    "10",    2) \
 X(ve_rpm,          S16, 320,  16,  1, "rpm", "1",     "0",    "12000", 0) \
 X(ve_map,          S16, 352,  16,  1, "kPa", "0.1",   "0",    "400",   1) \
 X(ve,              S16, 384,  16, 16, "%",   "0.1",   "0",    "200",   1) \
 X(ign_rpm,         S16, 896,  16,  1, "rpm", "1",     "0",    "12000", 0) \
 X(ign_map,         S16, 928,  16,  1, "kPa", "0.1",   "0",    "400",   1) \
 X(ign,             S16, 960,  16, 16, "deg", "0.1",   "-20",  "60",    1) \
 X(lam_rpm,         S16, 1472,  8,  1, "rpm", "1",     "0",    "12000", 0) \
 X(lam_map,         S16, 1488,  8,  1, "kPa", "0.1",   "0",    "400",   1) \
 X(lambda,          S16, 1504,  8,  8, "",    "0.001", "0.6",  "1.5",   3)

/* C types per page type */
typedef p_u8  ce_t_U08;
typedef p_s8  ce_t_S08;
typedef p_u16 ce_t_U16;
typedef p_s16 ce_t_S16;
typedef p_u32 ce_t_U32;

#define CE_X_SMEMBER(name, type, off, u, sc, lo, hi, dg, opts) ce_t_##type name;
#define CE_X_AMEMBER(name, type, off, rows, cols, u, sc, lo, hi, dg) ce_t_##type name[(rows) * (cols)];

typedef struct ce_cfg {
    CE_CFG_SCALARS(CE_X_SMEMBER)
    CE_CFG_ARRAYS(CE_X_AMEMBER)
} ce_cfg;

/* Field descriptions, for the .ini generator and the layout test. */
typedef struct ce_field {
    const char *name;
    const char *type;      /* "U08" ... */
    int offset;
    int rows, cols;        /* 0, 0 for a scalar */
    const char *units, *scale, *lo, *hi;
    int digits;
    const char *opts;      /* bit options, "" for a number */
} ce_field;

extern const ce_field ce_cfg_fields[];
extern const int ce_cfg_nfields;

int  ce_type_size(const char *type);
/* page -> struct. Never fails; values are taken as stored. */
void ce_cfg_decode(ce_cfg *c, const unsigned char *page);
/* struct -> page (bytes outside any field are left as they are) */
void ce_cfg_encode(const ce_cfg *c, unsigned char *page);
/* factory tune for the miata-ecus board, 1990-97 NA (see ce_cfg_defaults.c) */
void ce_cfg_defaults(ce_cfg *c);
/* NULL if the tune is usable, else a short reason (bins not ascending, ...) */
const char *ce_cfg_check(const ce_cfg *c);

P_END_DECLS

#endif /* CE_CFG_H */
