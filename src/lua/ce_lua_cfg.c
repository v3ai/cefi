/* ce_lua_cfg.c - the tune objects scripts use: settings, curves, tables, and the
 * interpolation behind them (universal C).
 * Translated from rusEFI firmware/controllers/lua/script_impl.cpp (getCurveIndexByName,
 * getTableIndexByName, getSettingIndexByName, getCurveValue, getscriptTable),
 * libfirmware/util/include/rusefi/interpolation.h (getBin, interpolate2d, interpolate3d)
 * and util/math/interpolation.cpp (interpolateMsg) at 4185dc5, (C) rusEFI contributors,
 * GPL v3.
 *
 * Deviations: a bin pair with high <= low gives fraction 0 instead of dividing by zero
 * (rusEFI divides in IEEE float; C leaves division by zero undefined); the tables are all
 * held as float here (rusEFI's scriptTable3 and 4 are uint8_t); warnings are not raised. */
#include <string.h>
#include "ce_lua.h"
#include "ce_lua_int.h"
#include "ce_fmath.h"

/* table_helper.h setLinearCurve(): interpolateMsg from (0, from) to (n - 1, to), rounded to
   precision with efiRound (roundf(v / precision) * precision, negative zero fixed) */
static float lin_curve_at(int n, float from, float to, float precision, int i)
{
    float a = (from - to) / (0.0f - (float)(n - 1));
    float b = from - a * 0.0f;
    float v = a * (float)i + b;
    float r = (float)ce_f2i_round(v / precision) * precision;

    return r;
}

/* table_helper.h setRpmBin(): the first cell idle - 150, a nice round step, the last cell
   the top; setRpmTableBin() uses 800 and DEFAULT_RPM_AXIS_HIGH_VALUE (7000) */
static void rpm_bins(short *a, int size)
{
    float idle = 800.0f, top = 7000.0f;
    int step, i;

    a[0] = (short)(idle - 150.0f);
    step = (int)ce_f2i_round((top - idle) / (float)(size - 2) / 50.0f) * 50 - 150;
    for (i = 1; i < size - 1; i++)
        a[i] = (short)((int)idle + step * (i - 1));
    a[size - 1] = (short)top;
}

/* engine_configuration.cpp setDefaultScriptParameters() and setDefaultEngineConfiguration():
   every script table gets load bins 20..120 (step rounded to 10) and rpm bins as above;
   script curves 1..6 get bins 0..100 (precision 1), curve 1 values 0..100, curve 2 values
   30..170, the others 0; the CAN baud rates are B500KBPS (enum value 6); the rest is 0. */
void ce_lua_cfg_defaults(ce_lua_cfg *c)
{
    int i, j;

    memset(c, 0, sizeof *c);
    c->script = "";
    for (i = 0; i < CE_LUA_NCURVE; i++) {
        c->curve[i].n = i < 2 ? 16 : 8;
        for (j = 0; j < c->curve[i].n; j++) {
            c->curve[i].bins[j] = lin_curve_at(c->curve[i].n, 0.0f, 100.0f, 1.0f, j);
            if (i == 0)
                c->curve[i].val[j] = lin_curve_at(c->curve[i].n, 0.0f, 100.0f, 1.0f, j);
            else if (i == 1)
                c->curve[i].val[j] = lin_curve_at(c->curve[i].n, 30.0f, 170.0f, 1.0f, j);
        }
    }
    for (i = 0; i < CE_LUA_NTABLE; i++) {
        c->table[i].nx = i == 3 ? 10 : 8;
        c->table[i].ny = 8;
        rpm_bins(c->table[i].xbins, c->table[i].nx);
        for (j = 0; j < c->table[i].ny; j++)
            c->table[i].ybins[j] = (short)lin_curve_at(c->table[i].ny, 20.0f, 120.0f, 10.0f, j);
    }
    c->can_baud[0] = 6;                   /* B500KBPS */
    c->can_baud[1] = 6;
    /* not rusEFI (see ce_lua.h): the poll runs inside the 1 ms engine tick, so its limit
       is well below it: a script then takes at most 400 us of each tick (40% of the CPU, 60%
       left for the engine loop) and ms time stays real time. A script needing more is
       suspended at the limit and goes on at the next tick (ce_lua_poll). */
    c->poll_limit_us = 400u;
    c->start_limit_us = 50000u;
    c->job_limit_us = 1000000u;          /* one onTick, in all its slices */
    c->engine_shutdown_s = 3.0f;         /* rusEFI default_base_engine.cpp: engineShutDownPeriod = 3 */
}

static int ieq(const char *a, const char *b)
{
    for (;; a++, b++) {
        int ca = (unsigned char)*a, cb = (unsigned char)*b;

        if (ca >= 'A' && ca <= 'Z')
            ca += 'a' - 'A';
        if (cb >= 'A' && cb <= 'Z')
            cb += 'a' - 'A';
        if (ca != cb)
            return 0;
        if (ca == 0)
            return 1;
    }
}

int ce_lua_find_curve(const ce_lua_cfg *c, const char *name)
{
    int i;

    for (i = 0; i < CE_LUA_NCURVE; i++)
        if (ieq(name, c->curve_name[i]))
            return i;
    return -1;
}

int ce_lua_find_table(const ce_lua_cfg *c, const char *name)
{
    int i;

    for (i = 0; i < CE_LUA_NTABLE; i++)
        if (ieq(name, c->table_name[i]))
            return i;
    return -1;
}

int ce_lua_find_setting(const ce_lua_cfg *c, const char *name)
{
    int i;

    for (i = 0; i < CE_LUA_NSETTING; i++)
        if (ieq(name, c->setting_name[i]))
            return i;
    return -1;
}

/* priv::getBin: the bin to the left of value and the fraction towards the next one */
static void get_bin(float v, const float *bins, int n, int *idx, float *frac)
{
    int i;

    *idx = 0;
    *frac = 0.0f;
    if (ce_fisnan(v) || v <= bins[0])
        return;
    if (v >= bins[n - 1]) {
        *idx = n - 2;
        *frac = 1.0f;
        return;
    }
    for (i = 0; i < n - 1; i++)
        if (bins[i + 1] > v)
            break;
    *idx = i;
    if (bins[i + 1] > bins[i])
        *frac = (v - bins[i]) / (bins[i + 1] - bins[i]);
}

static float linterp(float low, float high, float frac)
{
    return high * frac + low * (1.0f - frac);
}

/* getCurveValue(): interpolate2d over the curve's bins; an index out of range is
   rusEFI's default case, curve 1 */
float ce_lua_curve_value(const ce_lua_cfg *c, int idx, float x)
{
    const ce_lua_curve *k = &c->curve[idx >= 0 && idx < CE_LUA_NCURVE ? idx : 0];
    int i;
    float f;

    get_bin(x, k->bins, k->n, &i, &f);
    return linterp(k->val[i], k->val[i + 1], f);
}

/* getscriptTable(idx)->getValue(x, y): interpolate3d, x over the RPM bins, y over the
   load bins; an index out of range gives table 1 */
float ce_lua_table_value(const ce_lua_cfg *c, int idx, float x, float y)
{
    const ce_lua_table *t = &c->table[idx >= 0 && idx < CE_LUA_NTABLE ? idx : 0];
    float xb[10], yb[8];
    int i, r, cl;
    float rf, cf, ll, ul, lr, ur;

    for (i = 0; i < t->nx; i++)
        xb[i] = (float)t->xbins[i];
    for (i = 0; i < t->ny; i++)
        yb[i] = (float)t->ybins[i];
    get_bin(y, yb, t->ny, &r, &rf);
    get_bin(x, xb, t->nx, &cl, &cf);
    ll = t->val[r * t->nx + cl];
    ul = t->val[(r + 1) * t->nx + cl];
    lr = t->val[r * t->nx + cl + 1];
    ur = t->val[(r + 1) * t->nx + cl + 1];
    return linterp(linterp(ll, ul, rf), linterp(lr, ur, rf), cf);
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
