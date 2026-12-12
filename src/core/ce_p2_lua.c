/* ce_p2_lua.c - tune page 2, area "lua": defaults, checks, output channels.
 * The Lua settings, curves and tables are rusEFI's scriptSetting*, scriptCurve* and scriptTable*
 * (the script text is page 3); the library reads them in place (src/lua/ce_lua_cfg.c). */
#include <string.h>
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"

/* table_helper.h setLinearCurve(): interpolateMsg from (0, from) to (n - 1, to), rounded to
   precision with efiRound (roundf(v / precision) * precision, negative zero fixed) */
static float lin_curve_at(int n, float from, float to, float precision, int i)
{
    float a = (from - to) / (0.0f - (float)(n - 1));
    float b = from - a * 0.0f;
    float v = a * (float)i + b;

    return (float)ce_f2i_round(v / precision) * precision;
}

/* table_helper.h setRpmBin(): the first cell idle - 150, a nice round step, the last cell
   the top; setRpmTableBin() uses 800 and DEFAULT_RPM_AXIS_HIGH_VALUE (7000) */
static void rpm_bins(p_s16 *a, int size)
{
    float idle = 800.0f, top = 7000.0f;
    int step, i;

    a[0] = (p_s16)(idle - 150.0f);
    step = (int)ce_f2i_round((top - idle) / (float)(size - 2) / 50.0f) * 50 - 150;
    for (i = 1; i < size - 1; i++)
        a[i] = (p_s16)((int)idle + step * (i - 1));
    a[size - 1] = (p_s16)top;
}

static void load_bins(p_s16 *a, int n)
{
    int j;

    for (j = 0; j < n; j++)
        a[j] = (p_s16)lin_curve_at(n, 20.0f, 120.0f, 10.0f, j);
}

/* engine_configuration.cpp setDefaultScriptParameters() and setDefaultEngineConfiguration():
   every script table gets load bins 20..120 (step rounded to 10) and rpm bins as above; script
   curves 1..6 get bins 0..100 (precision 1), curve 1 values 0..100, curve 2 values 30..170, the
   others 0; the shutdown period is 3 s (default_base_engine.cpp); the rest is 0 (the names and the
   VIN are zero-filled, fillAfterString). */
#define CURVE_BINS(f, n) for (j = 0; j < n; j++) c->f[j] = lin_curve_at(n, 0.0f, 100.0f, 1.0f, j)

void ce_p2_lua_defaults(ce_cfg *c)
{
    int j;

    CURVE_BINS(scriptCurve1Bins, 16);
    CURVE_BINS(scriptCurve2Bins, 16);
    CURVE_BINS(scriptCurve3Bins, 8);
    CURVE_BINS(scriptCurve4Bins, 8);
    CURVE_BINS(scriptCurve5Bins, 8);
    CURVE_BINS(scriptCurve6Bins, 8);
    for (j = 0; j < 16; j++) {
        c->scriptCurve1[j] = lin_curve_at(16, 0.0f, 100.0f, 1.0f, j);
        c->scriptCurve2[j] = lin_curve_at(16, 30.0f, 170.0f, 1.0f, j);
    }
    load_bins(c->scriptTable1LoadBins, 8);
    load_bins(c->scriptTable2LoadBins, 8);
    load_bins(c->scriptTable3LoadBins, 8);
    load_bins(c->scriptTable4LoadBins, 8);
    rpm_bins(c->scriptTable1RpmBins, 8);
    rpm_bins(c->scriptTable2RpmBins, 8);
    rpm_bins(c->scriptTable3RpmBins, 8);
    rpm_bins(c->scriptTable4RpmBins, 10);
    c->engineShutDownPeriod = 3.0f;
    CE_SETB(c, enableExtendedCanBroadcast, 1);   /* default_base_engine.cpp: true */
}

/* every number is within its limits (ce_cfg_check); the library is total for any bins and any
   bytes in a name */
const char *ce_p2_lua_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void put32(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
    b[off + 2] = (unsigned char)((v >> 16) & 0xFFu);
    b[off + 3] = (unsigned char)((v >> 24) & 0xFFu);
}

void ce_p2_lua_och(const ce_engine *e, unsigned char *b)
{
    const ce_lua_stat *s = e->lua;
    int i;

    if (s == 0)
        return;
    put32(b, 800, s->invocations);
    put32(b, 804, s->last_us);
    put32(b, 808, s->max_us);
    put32(b, 812, s->mem_used);
    for (i = 0; i < 8; i++)
        put32(b, 816 + 4 * i, (p_u32)s->gauge_milli[i]);
    b[848] = s->state;
    b[849] = s->dash;
    b[850] = (unsigned char)(s->tx_dropped & 0xFFu);
    b[851] = (unsigned char)(s->tx_dropped >> 8);
    b[852] = (unsigned char)(s->rx_dropped & 0xFFu);
    b[853] = (unsigned char)(s->rx_dropped >> 8);
}
