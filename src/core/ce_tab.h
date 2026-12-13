/* ce_tab.h - interpolation on the tune's own tables, in place (universal C).
 *
 * Libraries read the tune where it is (docs/TUNE_LAYOUT.md, "How libraries get configuration"):
 * a table or curve is a member array of ce_cfg in its stored type (p_s16, p_u16, p_u08, p_s08
 * or float). A value has a scale (units per count, the field's "scale" string as a float; 1 for
 * a float), a bin has a multiplier (counts per unit: pass rusEFI's exact float(TMult)/TDiv constant,
 * not 1/scale, which differs in the last bit, e.g. for 0.333333; 1 for a float). These functions follow rusEFI's interpolate2d and interpolate3d
 * (firmware/libfirmware/util/include/rusefi/interpolation.h) without copying the table to float:
 *
 *   - as rusEFI's getBin on a scaled_channel, the input is multiplied by the bin multiplier once
 *     (value * (float(TMult) / TDiv)) and compared with the raw bin counts converted to float,
 *     which gives bit-identical results to rusEFI's interpolate2d/interpolate3d for scaled bins
 *     (not to Map3D, see below); a value read from the table
 *     is the count times its scale (rusEFI's float(TDiv) / TMult), then
 *   - the result is rusEFI's linterp: high * frac + low * (1 - frac), 2-D done row by row.
 *   - below the first bin the first cell is returned, above the last the last cell
 *     (the fraction is clamped to 0 and 1).
 *
 * rusEFI's Map3D (table_helper.h: boost, vvt, gppwm, Lua tables, traction control) differs: it
 * interpolates the raw counts and multiplies by 1/ratio once, so it can differ from ce_tab2 in
 * the last float bits. A Map3D-style variant is to be added before Step 5 (Lua getTableValue)
 * and Step 7 (boost/vvt), or recorded as a deviation there.
 *
 * They are total, because the tune only promises each element lies in its lo..hi: bins that do
 * not ascend (x1 <= x0) give the lower cell of the first interval whose upper bin is above the
 * value (never a division by zero or a negative width), a NaN input gives the first cell, and a
 * table with fewer than 2 bins returns its first value.
 *
 * A 2-D table is TunerStudio's [rows][cols], row-major: z[row * nx + col], the column bins xb
 * (nx of them, "x", rusEFI's colBins) and the row bins yb (ny of them, "y", rusEFI's rowBins).
 *
 * The functions exist for every combination of the stored types s08 u08 s16 u16 u32 f32:
 *   float ce_tab2_<z>_<x>_<y>(const Z *z, float zs, const X *xb, float xm, int nx,
 *                             const Y *yb, float ym, int ny, float x, float y);
 *   float ce_curve_<b>_<v>(const B *bins, float bm, const V *vals, float vs, int n, float x);
 * e.g. ce_tab2_s16_u16_u08, ce_curve_u08_s16. The unused ones cost nothing in the firmware
 * (-ffunction-sections, --gc-sections).
 */
#ifndef CE_TAB_H
#define CE_TAB_H

#include "port.h"

P_BEGIN_DECLS

typedef p_s8 ce_ct_s08;
typedef p_u8 ce_ct_u08;
typedef p_s16 ce_ct_s16;
typedef p_u16 ce_ct_u16;
typedef p_u32 ce_ct_u32;
typedef float ce_ct_f32;

/* every (z, x, y) type triple, as M(zname, xname, yname) */
#define CE_TAB_N1(M, z, x) M(z, x, s08) M(z, x, u08) M(z, x, s16) M(z, x, u16) M(z, x, u32) M(z, x, f32)
#define CE_TAB_N2(M, z) CE_TAB_N1(M, z, s08) CE_TAB_N1(M, z, u08) CE_TAB_N1(M, z, s16) \
                        CE_TAB_N1(M, z, u16) CE_TAB_N1(M, z, u32) CE_TAB_N1(M, z, f32)
#define CE_TAB2_ALL(M) CE_TAB_N2(M, s08) CE_TAB_N2(M, u08) CE_TAB_N2(M, s16) CE_TAB_N2(M, u16) \
                       CE_TAB_N2(M, u32) CE_TAB_N2(M, f32)
/* every (bins, values) pair, as M(bname, vname) */
#define CE_CURVE_N1(M, b) M(b, s08) M(b, u08) M(b, s16) M(b, u16) M(b, u32) M(b, f32)
#define CE_CURVE_ALL(M) CE_CURVE_N1(M, s08) CE_CURVE_N1(M, u08) CE_CURVE_N1(M, s16) \
                        CE_CURVE_N1(M, u16) CE_CURVE_N1(M, u32) CE_CURVE_N1(M, f32)

#define CE_DECL_TAB2(zn, xn, yn) \
    float ce_tab2_##zn##_##xn##_##yn(const ce_ct_##zn *z, float zs, const ce_ct_##xn *xb, float xm, \
                                     int nx, const ce_ct_##yn *yb, float ym, int ny, float x, float y);
#define CE_DECL_CURVE(bn, vn) \
    float ce_curve_##bn##_##vn(const ce_ct_##bn *bins, float bm, const ce_ct_##vn *vals, float vs, \
                               int n, float x);

CE_TAB2_ALL(CE_DECL_TAB2)
CE_CURVE_ALL(CE_DECL_CURVE)

/* rusEFI's getBin on its own, for the callers that interpolate raw counts themselves (Map3D, the learned tables): the lower bin
   index (0 .. n - 2) and the fraction (0 .. 1) of v * bm between it and the next; total like the rest (n < 2 or NaN: 0, 0). */
#define CE_DECL_BIN(bn) void ce_tab_bin_##bn(const ce_ct_##bn *b, float bm, int n, float v, int *idx, float *frac);
CE_DECL_BIN(s08) CE_DECL_BIN(u08) CE_DECL_BIN(s16) CE_DECL_BIN(u16) CE_DECL_BIN(u32) CE_DECL_BIN(f32)

P_END_DECLS

#endif /* CE_TAB_H */
