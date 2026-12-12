/* ce_lua_cfg.c - the tune objects scripts use: settings, curves, tables, and the
 * interpolation behind them (universal C).
 * Translated from rusEFI firmware/controllers/lua/script_impl.cpp (getCurveIndexByName,
 * getTableIndexByName, getSettingIndexByName, getCurveValue, getscriptTable),
 * libfirmware/util/include/rusefi/interpolation.h (getBin, interpolate2d, interpolate3d)
 * and util/math/interpolation.cpp (interpolateMsg) at 4185dc5, (C) rusEFI contributors,
 * GPL v3.
 *
 * The tune is read in place (ce_tab.h): the curves and tables are members of ce_cfg in rusEFI's
 * storage types. Deviations: a bin pair with high <= low gives fraction 0 instead of dividing by
 * zero (rusEFI divides in IEEE float; C leaves division by zero undefined); warnings are not
 * raised. The defaults of the fields are in src/core/ce_p2_lua.c. */
#include <string.h>
#include "ce_cfg.h"
#include "ce_tab.h"
#include "ce_lua.h"
#include "ce_lua_int.h"
#include "ce_fmath.h"

/* A name is gppwm_note_t: 16 bytes, zero-terminated unless it fills them. The tune promises
   nothing about the bytes, so a name ends at the first zero or after 16 characters. */
static int ieq16(const char *a, const p_u8 *b)
{
    int i;

    for (i = 0; i < CE_LUA_NAME; i++) {
        int ca = (unsigned char)a[i], cb = b[i];

        if (ca >= 'A' && ca <= 'Z')
            ca += 'a' - 'A';
        if (cb >= 'A' && cb <= 'Z')
            cb += 'a' - 'A';
        if (ca != cb)
            return 0;
        if (ca == 0)
            return 1;
    }
    return a[CE_LUA_NAME] == '\0';
}

int ce_lua_find_curve(const ce_cfg *c, const char *name)
{
    int i;

    for (i = 0; i < CE_LUA_NCURVE; i++)
        if (ieq16(name, &c->scriptCurveName[i * CE_LUA_NAME]))
            return i;
    return -1;
}

int ce_lua_find_table(const ce_cfg *c, const char *name)
{
    int i;

    for (i = 0; i < CE_LUA_NTABLE; i++)
        if (ieq16(name, &c->scriptTableName[i * CE_LUA_NAME]))
            return i;
    return -1;
}

int ce_lua_find_setting(const ce_cfg *c, const char *name)
{
    int i;

    for (i = 0; i < CE_LUA_NSETTING; i++)
        if (ieq16(name, &c->scriptSettingName[i * CE_LUA_NAME]))
            return i;
    return -1;
}

float ce_lua_setting(const ce_cfg *c, int idx)
{
    return c->scriptSetting[idx];
}

/* getCurveValue(): interpolate2d over the curve's bins, in place; an index out of range is
   rusEFI's default case, curve 1 */
float ce_lua_curve_value(const ce_cfg *c, int idx, float x)
{
    switch (idx) {
    case 1: return ce_curve_f32_f32(c->scriptCurve2Bins, 1.0f, c->scriptCurve2, 1.0f, 16, x);
    case 2: return ce_curve_f32_f32(c->scriptCurve3Bins, 1.0f, c->scriptCurve3, 1.0f, 8, x);
    case 3: return ce_curve_f32_f32(c->scriptCurve4Bins, 1.0f, c->scriptCurve4, 1.0f, 8, x);
    case 4: return ce_curve_f32_f32(c->scriptCurve5Bins, 1.0f, c->scriptCurve5, 1.0f, 8, x);
    case 5: return ce_curve_f32_f32(c->scriptCurve6Bins, 1.0f, c->scriptCurve6, 1.0f, 8, x);
    default: return ce_curve_f32_f32(c->scriptCurve1Bins, 1.0f, c->scriptCurve1, 1.0f, 16, x);
    }
}

/* getscriptTable(idx)->getValue(x, y): rusEFI's Map3D, which for these tables (a float or a
   uint8_t with the scale 1, int16_t bins) is interpolate3d on the stored values: x over the RPM
   bins (the columns), y over the load bins (the rows); an index out of range gives table 1 */
float ce_lua_table_value(const ce_cfg *c, int idx, float x, float y)
{
    switch (idx) {
    case 1: return ce_tab2_f32_s16_s16(c->scriptTable2, 1.0f, c->scriptTable2RpmBins, 1.0f, 8,
                                       c->scriptTable2LoadBins, 1.0f, 8, x, y);
    case 2: return ce_tab2_u08_s16_s16(c->scriptTable3, 1.0f, c->scriptTable3RpmBins, 1.0f, 8,
                                       c->scriptTable3LoadBins, 1.0f, 8, x, y);
    case 3: return ce_tab2_u08_s16_s16(c->scriptTable4, 1.0f, c->scriptTable4RpmBins, 1.0f, 10,
                                       c->scriptTable4LoadBins, 1.0f, 8, x, y);
    default: return ce_tab2_f32_s16_s16(c->scriptTable1, 1.0f, c->scriptTable1RpmBins, 1.0f, 8,
                                        c->scriptTable1LoadBins, 1.0f, 8, x, y);
    }
}

static float make_nan(void)
{
    static const p_u32 bits = 0x7FC00000UL;
    float f;

    memcpy(&f, &bits, sizeof f);       /* IEEE 754 binary32, as docs/PORTING.md assumes */
    return f;
}

/* interpolateMsg(): NaN in, same x1 and x2, or a NaN slope give NaN */
float ce_lua_interpolate(float x1, float y1, float x2, float y2, float x)
{
    float a, b;

    if (ce_fisnan(x1) || ce_fisnan(x2) || ce_fisnan(y1) || ce_fisnan(y2) || ce_fisnan(x))
        return make_nan();
    if (!(x1 < x2) && !(x1 > x2))
        return make_nan();
    a = (y1 - y2) / (x1 - x2);
    if (ce_fisnan(a))
        return make_nan();
    b = y1 - a * x1;
    return a * x + b;
}
