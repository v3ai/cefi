/* test_fuel2.c - the fuel blends and second tables, staged injection, injection phase,
 * short-term fuel trim banks and regions, lambda monitor and rolling launch libraries
 * translated from rusEFI (ce_blend.c, ce_inj.c, ce_stft.c, ce_roll.c), checked with
 * rusEFI's own unit tests (rusefi/rusefi 4185dc5, unit_tests/tests/...) translated with
 * their expected values:
 *   ignition_injection/test_fuel_math.cpp   FuelMath.VeSwitchTable, VeSwitchTableBlend
 *   ignition_injection/test_ignition_state.cpp  secondIgnitionTablePin, secondIgnitionTableBlend
 *   ignition_injection/test_fuel_computer.cpp   TargetAfrBlend.* (the blend arithmetic: the
 *                                    telemetry, the missing input, the load override and the
 *                                    axes; the flex stoich and fuel mass cases need the
 *                                    fuel computer, which is cefi's own)
 *   controllers/test_second_tables.cpp   DefaultsCopyPrimaryTables (the CRC storage tests
 *                                    have no counterpart: no page storage here)
 *   ignition_injection/test_staged_injection.cpp  checkDisabled/checkEnabledStagedInjection
 *   ignition_injection/test_fuelCut.cpp  fuelCut.injectionAngleKeptDuringFuelCut
 *   test_stft.cpp                    ClosedLoopCell.*, ClosedLoopFuelCell.AdjustRate,
 *                                    ClosedLoopFuel.CellSelection / pausedDuringTwoStepLaunch /
 *                                    afrLimits / StateBasedSelectionAndFallback /
 *                                    StateBasedRegionMapping, ShortTermFuelTrimBehavior.*
 *                                    (all but the TunerStudio VE write and DFCO/limp objects,
 *                                    whose timers are the caller's: the "time since" inputs
 *                                    are driven instead)
 *   test_lambda_monitor.cpp          LambdaMonitor.Response, ZeroTimeoutRequiresBadReading
 *   test_rolling_launch.cpp          RollingLaunch.* (all but the pin / Lua binding tests,
 *                                    whose pin and script are the caller's)
 *   ignition_injection/test_injector_model.cpp  getInjectionDuration, WithFlowRatio,
 *                                    nonLinearFordMode, nonlinearPolynomial, Deadtime (the
 *                                    mocks' values are the ce_inj_cfg / model fields; the
 *                                    pressure / HPFP / linearisation tests need the engine)
 * Not translated: ClosedLoopFuel.StartupDelay* (3 tests): they drive rusEFI's engine
 * singleton (rpmCalculator, fuelComputer.running.timeSinceCrankingInSecs and the post-cranking
 * enrichment); cefi's library takes the startup condition from its caller (enabled_state)
 * and the delay is covered by the hand-written inclusive-threshold check in stft_tests.
 * Tolerances are rusEFI's; ASSERT_FLOAT_EQ is a 4-ULP comparison. The results' bits go
 * into the digest. */
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "fx_ignidle.h"
#include "fx_f2.h"
#include "ce_blend.h"
#include "ce_inj.h"
#include "ce_stft.h"
#include "ce_roll.h"
#include "ce_fuel.h"
#include "ce_fmath.h"
#include "ce_tw.h"

#define BITS_OK (sizeof(float) == 4 && sizeof(p_u32) == 4)

static void mix_f(float f)
{
    p_u32 u = 0;
    if (BITS_OK) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

/* a quiet NaN and +infinity from their IEEE 754 bits (no libm, no division by zero) */
static float bits_f(p_u32 u)
{
    float f = 0.0f;
    if (BITS_OK) {
        memcpy(&f, &u, 4);
    }
    return f;
}
static float nan_f(void)
{
    return bits_f(0x7fc00000u);
}
static float inf_f(void)
{
    return bits_f(0x7f800000u);
}

static void fnear(float got, float want, float tol, const char *what, int line)
{
    mix_f(got);
    t_check(ce_fabs(got - want) <= tol, what, __FILE__, line);
}

static p_u32 biased_bits(float f)
{
    p_u32 u = 0;
    memcpy(&u, &f, 4);
    return (u & 0x80000000u) ? (0u - u) : (u | 0x80000000u);
}

/* ASSERT_FLOAT_EQ: within 4 ULPs (NaN never equal) */
static void feq(float got, float want, const char *what, int line)
{
    p_bool ok = 0;
    mix_f(got);
    if (BITS_OK && !ce_fisnan(got) && !ce_fisnan(want)) {
        p_u32 a = biased_bits(got), b = biased_bits(want);
        p_u32 d = (a >= b) ? (a - b) : (b - a);
        ok = (d <= 4u);
    }
    t_check(ok, what, __FILE__, line);
}

#define FNEAR(g, w, tol) fnear((g), (w), (tol), #g, __LINE__)
#define FEQ(g, w) feq((g), (w), #g, __LINE__)
#define TRUE_(c) t_check((c) ? 1 : 0, #c, __FILE__, __LINE__)
#define FALSE_(c) t_check((c) ? 0 : 1, "!(" #c ")", __FILE__, __LINE__)

/* ================================================================ the channel reader */
static float g_ch[40];
static p_bool g_ok[40];

static p_bool rd(void *ctx, int ch, float *out)
{
    (void)ctx;
    if (ch < 0 || ch >= 40 || !g_ok[ch]) {
        return 0;
    }
    *out = g_ch[ch];
    return 1;
}

static void ch_clear(void)
{
    int i;
    for (i = 0; i < 40; i++) {
        g_ch[i] = 0.0f;
        g_ok[i] = 0;
    }
}

static void ch_set(int ch, float v)
{
    g_ch[ch] = v;
    g_ok[ch] = 1;
}

static void fill8(float t[CE_BLEND_N][CE_BLEND_N], float v)
{
    int i, j;
    for (i = 0; i < CE_BLEND_N; i++) {
        for (j = 0; j < CE_BLEND_N; j++) {
            t[i][j] = v;
        }
    }
}

static void fill_n(float *a, int n, float v)
{
    int i;
    for (i = 0; i < n; i++) {
        a[i] = v;
    }
}


/* ================================================================ the float fixtures of the blend and second tables
   (the port's ce_blend_table and ce_second_tables, with their rusEFI defaults): written into a tune (rounded to the storage
   as rusEFI stores them), and the library called on that tune */
typedef struct ce_blend_table {
    float table[CE_BLEND_N][CE_BLEND_N];
    float load_bins[CE_BLEND_N];
    float rpm_bins[CE_BLEND_N];
    int   blend_parameter;
    int   y_axis_override;
    float blend_bins[CE_BLEND_FACTOR_N];
    float blend_values[CE_BLEND_FACTOR_N];
} ce_blend_table;

typedef struct ce_second_tables {
    float  ve_table[16][16];
    float  ve_load_bins[16];
    float  ve_rpm_bins[16];
    int    ve_blend_parameter;
    float  ve_blend_bins[CE_BLEND_FACTOR_N];
    float  ve_blend_values[CE_BLEND_FACTOR_N];
} ce_second_tables;

static void ce_blend_table_defaults(ce_blend_table *b)
{
    int i, j;

    for (i = 0; i < CE_BLEND_N; i++)
        for (j = 0; j < CE_BLEND_N; j++)
            b->table[i][j] = 0.0f;
    /* setLinearCurve(loadBins, 0, 100, 10), (rpmBins, 0, 7000), blend curves 0..100 */
    ce_pr_linear_curve(b->load_bins, CE_BLEND_N, 0.0f, 100.0f, 10.0f);
    ce_pr_linear_curve(b->rpm_bins, CE_BLEND_N, 0.0f, 7000.0f, 0.01f);
    ce_pr_linear_curve(b->blend_bins, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
    ce_pr_linear_curve(b->blend_values, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
    b->blend_parameter = CE_GPPWM_ZERO;
    b->y_axis_override = CE_GPPWM_ZERO;
}

static void ce_blend_table_defaults_target_afr(ce_blend_table *b)
{
    int i;

    /* default_fuel.cpp sets only the rpm bins and the blend curves for targetAfrBlends: the load bins stay 0 */
    ce_blend_table_defaults(b);
    for (i = 0; i < CE_BLEND_N; i++)
        b->load_bins[i] = 0.0f;
}

static void ce_second_tables_defaults(ce_second_tables *s, const float *ve, const float *ve_load_bins, const float *ve_rpm_bins,
                                      int ve_nload, int ve_nrpm)
{
    int i, j;

    memset(s, 0, sizeof(*s));       /* ZERO_STRUCT */
    for (i = 0; i < ve_nload && i < 16; i++) {
        for (j = 0; j < ve_nrpm && j < 16; j++)
            s->ve_table[i][j] = ve[i * ve_nrpm + j];
        s->ve_load_bins[i] = ve_load_bins[i];
    }
    for (j = 0; j < ve_nrpm && j < 16; j++)
        s->ve_rpm_bins[j] = ve_rpm_bins[j];
    ce_pr_linear_curve(s->ve_blend_bins, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
    ce_pr_linear_curve(s->ve_blend_values, CE_BLEND_FACTOR_N, 0.0f, 100.0f, 0.01f);
}

static void sync_blend(ce_cfg *c, const char *base, const ce_blend_table *b)
{
    char nm[64];
    int i;

    sprintf(nm, "%s_table", base);
    for (i = 0; i < CE_BLEND_N * CE_BLEND_N; i++)
        fx_put(c, nm, i, b->table[i / CE_BLEND_N][i % CE_BLEND_N]);
    sprintf(nm, "%s_loadBins", base);
    for (i = 0; i < CE_BLEND_N; i++)
        fx_put(c, nm, i, b->load_bins[i]);
    sprintf(nm, "%s_rpmBins", base);
    for (i = 0; i < CE_BLEND_N; i++)
        fx_put(c, nm, i, b->rpm_bins[i]);
    sprintf(nm, "%s_blendBins", base);
    for (i = 0; i < CE_BLEND_FACTOR_N; i++)
        fx_put(c, nm, i, b->blend_bins[i]);
    sprintf(nm, "%s_blendValues", base);
    for (i = 0; i < CE_BLEND_FACTOR_N; i++)
        fx_put(c, nm, i, b->blend_values[i]);
    sprintf(nm, "%s_blendParameter", base);
    fx_put(c, nm, 0, (float)b->blend_parameter);
    sprintf(nm, "%s_yAxisOverride", base);
    fx_put(c, nm, 0, (float)b->y_axis_override);
}

/* targetAfrBlends1..2 are the fixture's two tables */
static float t_target_blends(const ce_blend_table *b, ce_blend_read_fn rdf, void *ctx, float rpm, float load, float target,
                             ce_blend_result *res)
{
    ce_cfg *c = fx_tune();

    sync_blend(c, "targetAfrBlends1", &b[0]);
    sync_blend(c, "targetAfrBlends2", &b[1]);
    return ce_target_lambda_blends(c, rdf, ctx, rpm, load, target, res);
}

/* veBlends1..2 are the fixture's two tables, veBlends3..4 are off */
static float t_ve_blends(const ce_blend_table *b, ce_blend_read_fn rdf, void *ctx, float rpm, float load, float ve,
                         ce_blend_result *res)
{
    ce_cfg *c = fx_tune();
    ce_blend_result r4[4];
    float v;

    sync_blend(c, "veBlends1", &b[0]);
    sync_blend(c, "veBlends2", &b[1]);
    v = ce_ve_blends(c, rdf, ctx, rpm, load, ve, r4);
    if (res != 0) {
        res[0] = r4[0];
        res[1] = r4[1];
    }
    return v;
}

static float t_second_ve(const ce_second_tables *s, ce_blend_read_fn rdf, p_bool pin, float rpm, float load, float ve,
                         ce_blend_info *info)
{
    ce_cfg *c = fx_tune();
    int i;

    for (i = 0; i < 256; i++)
        fx_put(c, "secondVeTable", i, s->ve_table[i / 16][i % 16]);
    for (i = 0; i < 16; i++) {
        fx_put(c, "secondVeLoadBins", i, s->ve_load_bins[i]);
        fx_put(c, "secondVeRpmBins", i, s->ve_rpm_bins[i]);
    }
    for (i = 0; i < CE_BLEND_FACTOR_N; i++) {
        fx_put(c, "secondVeBlendBins", i, s->ve_blend_bins[i]);
        fx_put(c, "secondVeBlendValues", i, s->ve_blend_values[i]);
    }
    fx_put(c, "secondVeBlendParameter", 0, (float)s->ve_blend_parameter);
    return ce_second_ve(c, rdf, 0, pin, rpm, load, ve, info);
}

/* ================================================================ second tables */
static void second_tables_tests(void)
{
    static ce_second_tables s;
    static float ve[16 * 16], lb[16], rb[16];
    float v;
    ce_blend_info info;
    int i;

    ch_clear();
    for (i = 0; i < 16; i++) {
        lb[i] = 10.0f * (float)i;
        rb[i] = 500.0f * (float)i;
    }
    fill_n(ve, 256, 50.0f);
    ce_second_tables_defaults(&s, ve, lb, rb, 16, 16);

    /* SecondTables.DefaultsCopyPrimaryTables */
    FNEAR(s.ve_table[0][0], 50.0f, 1e-4f);
    FNEAR(s.ve_table[15][15], 50.0f, 1e-4f);
    FEQ(s.ve_rpm_bins[3], 1500.0f);
    FEQ(s.ve_load_bins[3], 30.0f);
    FNEAR(s.ve_blend_bins[0], 0.0f, 1e-4f);
    FNEAR(s.ve_blend_values[0], 0.0f, 1e-4f);
    FNEAR(s.ve_blend_values[7], 100.0f, 1e-4f);
    EQ(s.ve_blend_parameter, CE_GPPWM_ZERO);

    /* FuelMath.VeSwitchTable: primary 50 %, second 80 % */
    fill_n(&s.ve_table[0][0], 256, 80.0f);
    FNEAR(t_second_ve(&s, rd, 1, 1000.0f, 50.0f, 50.0f, 0) * 0.01f, 0.8f, 1e-4f);   /* pin high */
    FNEAR(t_second_ve(&s, rd, 0, 1000.0f, 50.0f, 50.0f, 0) * 0.01f, 0.5f, 1e-4f);   /* pin low */

    /* FuelMath.VeSwitchTableBlend: TPS blends 0..100 -> 0..100 % */
    s.ve_blend_parameter = CE_GPPWM_TPS;
    ce_pr_linear_curve(s.ve_blend_bins, 8, 0.0f, 100.0f, 1.0f);
    ce_pr_linear_curve(s.ve_blend_values, 8, 0.0f, 100.0f, 1.0f);
    ch_set(CE_GPPWM_TPS, 0.0f);
    FNEAR(t_second_ve(&s, rd, 0, 1000.0f, 50.0f, 50.0f, &info) * 0.01f, 0.5f, 1e-4f);
    FALSE_(info.active);
    ch_set(CE_GPPWM_TPS, 50.0f);
    v = t_second_ve(&s, rd, 0, 1000.0f, 50.0f, 50.0f, &info) * 0.01f;
    FNEAR(v, 0.65f, 1e-4f);                      /* the midpoint of 50 and 80 */
    TRUE_(info.active);
    ch_set(CE_GPPWM_TPS, 100.0f);
    FNEAR(t_second_ve(&s, rd, 0, 1000.0f, 50.0f, 50.0f, 0) * 0.01f, 0.8f, 1e-4f);
    /* the pin takes priority over the blend */
    ch_set(CE_GPPWM_TPS, 0.0f);
    FNEAR(t_second_ve(&s, rd, 1, 1000.0f, 50.0f, 50.0f, 0) * 0.01f, 0.8f, 1e-4f);

    /* secondIgnitionTablePin / Blend (ce_second_ign): the second ignition table is ce_igx's since step 7, and test_igx.c
       second_table() runs the same numbers (10, 20, 30 and the pin's priority) */
}

/* ================================================================ blend tables */
/* the TargetAfrBlend fixture: axes load 20..160, rpm 1000..8000, blend bins 20 i, weights 100 */
static ce_blend_table g_bl[2];

static void bl_setup(void)
{
    int k, i;
    ch_clear();
    for (k = 0; k < 2; k++) {
        ce_blend_table_defaults(&g_bl[k]);
        for (i = 0; i < CE_BLEND_N; i++) {
            g_bl[k].rpm_bins[i] = 1000.0f + 1000.0f * (float)i;
            g_bl[k].load_bins[i] = 20.0f + 20.0f * (float)i;
        }
        for (i = 0; i < CE_BLEND_FACTOR_N; i++) {
            g_bl[k].blend_bins[i] = 20.0f * (float)i;
        }
        fill_n(g_bl[k].blend_values, CE_BLEND_FACTOR_N, 100.0f);
        fill8(g_bl[k].table, 0.0f);
    }
}

static ce_blend_table *bl_conf(int idx, int input, float offset, float weight)
{
    ce_blend_table *b = &g_bl[idx];
    b->blend_parameter = input;
    fill8(b->table, offset);
    fill_n(b->blend_values, CE_BLEND_FACTOR_N, weight);
    return b;
}

static float target(float rpm, float load, ce_blend_result *res)
{
    return t_target_blends(g_bl, rd, 0, rpm, load, 1.0f, res);
}

static void expect_tel(const ce_blend_result *r, float input, float weight, float output, float load,
                       int line)
{
    fnear(r->parameter, input, 0.01f, "blend parameter", line);
    fnear(r->bias, weight, 0.01f, "blend bias", line);
    fnear(r->value, output, 0.01f, "blend output", line);
    fnear(r->y_axis, load, 0.01f, "blend y axis", line);
}
#define TEL(r, a, b, c, d) expect_tel(&(r), (a), (b), (c), (d), __LINE__)

static void blend_tests(void)
{
    ce_blend_result res[2];
    ce_blend_table *b;
    int i;
    struct sample { float clt, weight, lambda, offset; };
    static const struct sample samples[7] = {
        { -40.0f, 0.0f, 1.0f, 0.0f }, { 80.0f, 0.0f, 1.0f, 0.0f },
        { 90.0f, 25.0f, 0.9f, -0.1f }, { 100.0f, 50.0f, 0.8f, -0.2f },
        { 110.0f, 75.0f, 0.7f, -0.3f }, { 120.0f, 100.0f, 0.6f, -0.4f },
        { 400.0f, 100.0f, 0.6f, -0.4f }
    };

    /* defaults of a blend table (default_fuel.cpp: load 0..100 step 10, rpm 0..7000) */
    ce_blend_table_defaults(&g_bl[0]);
    FEQ(g_bl[0].load_bins[1], 10.0f);
    FEQ(g_bl[0].load_bins[2], 30.0f);
    FEQ(g_bl[0].load_bins[7], 100.0f);
    FEQ(g_bl[0].rpm_bins[7], 7000.0f);
    ce_blend_table_defaults_target_afr(&g_bl[1]);       /* targetAfrBlends: load bins stay 0 */
    FEQ(g_bl[1].load_bins[3], 0.0f);
    FEQ(g_bl[1].rpm_bins[7], 7000.0f);
    FEQ(g_bl[0].rpm_bins[1], 1000.0f);
    FEQ(g_bl[0].blend_values[7], 100.0f);

    /* DisabledTablesIgnoreValuesAndClearPreviousTelemetry */
    bl_setup();
    bl_conf(0, CE_GPPWM_ZERO, -0.2f, 100.0f);
    bl_conf(1, CE_GPPWM_ZERO, -0.2f, 100.0f);
    FEQ(target(1500.0f, 30.0f, res), 1.0f);
    TEL(res[0], 0, 0, 0, 0);
    TEL(res[1], 0, 0, 0, 0);
    ch_set(CE_GPPWM_CLT, 90.0f);
    g_bl[0].blend_parameter = CE_GPPWM_CLT;
    FNEAR(target(1500.0f, 30.0f, res), 0.8f, 1e-6f);
    TEL(res[0], 90, 100, -0.2f, 30);
    g_bl[0].blend_parameter = CE_GPPWM_ZERO;
    FEQ(target(1500.0f, 30.0f, res), 1.0f);
    TEL(res[0], 0, 0, 0, 0);

    /* CoolantWeightInterpolatesAndClamps */
    bl_setup();
    b = bl_conf(0, CE_GPPWM_CLT, -0.4f, 100.0f);
    for (i = 0; i < CE_BLEND_FACTOR_N; i++) {
        b->blend_bins[i] = 80.0f + 40.0f * (float)i;
        b->blend_values[i] = (i == 0) ? 0.0f : 100.0f;
    }
    for (i = 0; i < 7; i++) {
        ch_set(CE_GPPWM_CLT, samples[i].clt);
        FNEAR(target(1500.0f, 30.0f, res), samples[i].lambda, 1e-6f);
        TEL(res[0], samples[i].clt, samples[i].weight, samples[i].offset, 30);
    }

    /* InterpolatesBothTableAxesBeforeApplyingWeight: rows are load, columns rpm */
    bl_setup();
    ch_set(CE_GPPWM_CLT, 90.0f);
    b = bl_conf(0, CE_GPPWM_CLT, 0.0f, 50.0f);
    b->table[0][0] = -0.1f;
    b->table[0][1] = -0.3f;
    b->table[1][0] = -0.5f;
    b->table[1][1] = -0.9f;
    FNEAR(target(1500.0f, 20.0f, 0), 0.9f, 1e-6f);
    FNEAR(target(1000.0f, 30.0f, 0), 0.85f, 1e-6f);
    FNEAR(target(1500.0f, 30.0f, 0), 0.775f, 1e-6f);        /* all four cells, weighted by 50 % */

    /* TableAxesClampToBoundaryCells */
    bl_setup();
    ch_set(CE_GPPWM_CLT, 90.0f);
    b = bl_conf(0, CE_GPPWM_CLT, 0.0f, 100.0f);
    b->table[0][0] = 0.1f;
    b->table[0][7] = 0.2f;
    b->table[7][0] = 0.3f;
    b->table[7][7] = 0.4f;
    FNEAR(target(0.0f, 0.0f, 0), 1.1f, 1e-6f);
    FNEAR(target(20000.0f, 0.0f, 0), 1.2f, 1e-6f);
    FNEAR(target(0.0f, 1000.0f, 0), 1.3f, 1e-6f);
    FNEAR(target(20000.0f, 1000.0f, 0), 1.4f, 1e-6f);

    /* BothTablesAddSignedOffsetsWithIndependentInputsAndWeights */
    bl_setup();
    bl_conf(0, CE_GPPWM_CLT, 0.2f, 50.0f);
    bl_conf(1, CE_GPPWM_ETHANOL, -0.4f, 75.0f);
    ch_set(CE_GPPWM_CLT, 110.0f);
    ch_set(CE_GPPWM_ETHANOL, 60.0f);
    FNEAR(target(2500.0f, 55.0f, res), 0.8f, 1e-6f);
    TEL(res[0], 110, 50, 0.1f, 55);
    TEL(res[1], 60, 75, -0.3f, 55);

    /* PreservesHundredthLambdaCellsAndFractionalWeights */
    bl_setup();
    ch_set(CE_GPPWM_CLT, 90.0f);
    bl_conf(0, CE_GPPWM_CLT, -0.03f, 12.5f);
    FNEAR(target(1500.0f, 30.0f, 0), 0.99625f, 1e-6f);

    /* MissingOrFailedInputSkipsOnlyItsTableAndRecovers */
    bl_setup();
    ch_set(CE_GPPWM_CLT, 90.0f);
    bl_conf(0, CE_GPPWM_CLT, -0.2f, 100.0f);
    bl_conf(1, CE_GPPWM_ETHANOL, -0.1f, 100.0f);
    FNEAR(target(1500.0f, 30.0f, res), 0.8f, 1e-6f);        /* no ethanol sensor */
    TEL(res[1], 0, 0, 0, 0);
    ch_set(CE_GPPWM_ETHANOL, 20.0f);
    FNEAR(target(1500.0f, 30.0f, res), 0.7f, 1e-6f);
    TEL(res[1], 20, 100, -0.1f, 30);
    g_ok[CE_GPPWM_ETHANOL] = 0;                              /* failed */
    FNEAR(target(1500.0f, 30.0f, res), 0.8f, 1e-6f);
    TEL(res[1], 0, 0, 0, 0);
    ch_set(CE_GPPWM_ETHANOL, 60.0f);
    FNEAR(target(1500.0f, 30.0f, res), 0.7f, 1e-6f);
    TEL(res[1], 60, 100, -0.1f, 30);

    /* LoadOverrideUsesSensorAndFallsBackToZeroWhenInvalid */
    bl_setup();
    ch_set(CE_GPPWM_CLT, 70.0f);
    b = bl_conf(0, CE_GPPWM_CLT, -0.4f, 100.0f);
    b->y_axis_override = CE_GPPWM_MAP;
    fill_n(b->table[0], CE_BLEND_N, -0.2f);
    ch_set(CE_GPPWM_MAP, 30.0f);
    FNEAR(target(1500.0f, 100.0f, res), 0.7f, 1e-6f);
    TEL(res[0], 70, 100, -0.3f, 30);
    g_ok[CE_GPPWM_MAP] = 0;
    FNEAR(target(1500.0f, 100.0f, res), 0.8f, 1e-6f);        /* clamped to the first row */
    TEL(res[0], 70, 100, -0.2f, 0);
    ch_set(CE_GPPWM_MAP, 40.0f);
    FNEAR(target(1500.0f, 100.0f, res), 0.6f, 1e-6f);
    TEL(res[0], 70, 100, -0.4f, 40);

    /* the default-axis blends of the fixture, no reader: nothing is added */
    bl_setup();
    FEQ(t_target_blends(g_bl, 0, 0, 1000.0f, 50.0f, 1.0f, 0), 1.0f);

    /* the VE blends multiply by (100 + value) % (the ignition blends are ce_igx's) */
    bl_setup();
    ch_set(CE_GPPWM_TPS, 50.0f);
    bl_conf(0, CE_GPPWM_TPS, 10.0f, 100.0f);       /* +10 % */
    bl_conf(1, CE_GPPWM_TPS, 5.0f, 50.0f);         /* +2.5 % */
    FNEAR(t_ve_blends(g_bl, rd, 0, 2500.0f, 50.0f, 80.0f, res), 80.0f * 1.1f * 1.025f, 1e-3f);
    FNEAR(res[0].value, 10.0f, 1e-4f);
    /* a table with a zero value skips the multiply */
    bl_conf(0, CE_GPPWM_TPS, 0.0f, 100.0f);
    bl_conf(1, CE_GPPWM_ZERO, 0.0f, 100.0f);
    FEQ(t_ve_blends(g_bl, rd, 0, 2500.0f, 50.0f, 80.0f, 0), 80.0f);
}

/* ================================================================ staged injection */

/* InjectorModel.* from test_injector_model.cpp, plus the zero guards and the secondary rule */
static void inj_model_tests(void)
{
    static ce_inj_cfg c, sc;
    ce_inj_model m, sm;
    static const float ford[21] = {
        0.344f, 0.625f, 0.906f, 1.187f, 1.467f, 1.748f, 2.029f, 2.350f, 2.685f, 3.021f,
        3.357f, 3.693f, 4.028f, 4.364f, 4.700f, 5.035f, 5.371f, 5.707f, 6.042f, 6.378f, 6.714f
    };
    static const float polyx[7] = { -3.0f, -2.0f, -1.0f, 0.0f, 1.0f, 2.0f, 3.0f };
    static const float polyd[7] = { -13532.0f, -711.0f, -4.0f, 1.0f, 36.0f, 1793.0f, 24604.0f };
    float poly[8], pulse, odu0 = 0.0f;
    int i;

    /* getInjectionDuration: 400 cc/min = 4.8 g/s mass flow, dead time 2 ms */
    ce_inj_cfg_defaults(&c, 0);
    c.flow_as_mass = 1;
    c.flow = 4.8f;
    ce_inj_prepare(&m, &c, 1.0f, 2.0f);
    FNEAR(ce_inj_duration(&m, &c, 0.01f), 10.0f / 4.8f + 2.0f, 1e-4f);
    FNEAR(ce_inj_duration(&m, &c, 0.02f), 20.0f / 4.8f + 2.0f, 1e-4f);
    /* getInjectionDurationWithFlowRatio */
    ce_inj_prepare(&m, &c, 1.1f, 2.0f);
    FNEAR(ce_inj_duration(&m, &c, 0.01f), 10.0f / (4.8f * 1.1f) + 2.0f, 1e-4f);
    FNEAR(ce_inj_duration(&m, &c, 0.02f), 20.0f / (4.8f * 1.1f) + 2.0f, 1e-4f);

    /* Deadtime: pressure 300 (both rows alike), battery 11 and 15 V */
    ce_inj_cfg_defaults(&c, 0);
    c.press_bins[0] = 300.0f;
    c.press_bins[1] = 600.0f;
    {
        static const float row[CE_INJ_LAG_BATT] =
            { 337.0f * 0.01f, 197.0f * 0.01f, 138.0f * 0.01f, 119.0f * 0.01f,
              104.0f * 0.01f, 91.0f * 0.01f, 77.0f * 0.01f, 73.0f * 0.01f };
        for (i = 0; i < CE_INJ_LAG_BATT; i++) {
            c.lag[0][i] = row[i];
            c.lag[1][i] = row[i];
        }
    }
    /* rusEFI stores battLagCorrTable as int16 with scale 0.01 and reads a cell back as
       count * 0.01f (119 -> 1.1899999, 73 -> 0.7299999); cefi keeps floats, so those
       read-back values are given here, with rusEFI's EPS2D (0.01) tolerance */
    FNEAR(ce_inj_lag(&c, 300.0f, 11.0f), 1.18f, 0.01f);
    FNEAR(ce_inj_lag(&c, 300.0f, 15.0f), 0.72f, 0.01f);

    /* nonLinearFordMode: 2005 F150 injectors, flow 2.979 g/s, small flow 3.562, break 6.27 mg */
    ce_inj_cfg_defaults(&c, 0);
    c.flow_as_mass = 1;
    c.flow = 2.979f;
    c.nl_mode = CE_INJ_NL_FORD;
    c.ford_small_slope = 3.562f;
    c.ford_break_mg = 6.27f;
    ce_inj_prepare(&m, &c, 1.0f, 0.0f);
    for (i = 0; i <= 20; i++) {
        FNEAR(ce_inj_base_ms(&m, &c, 0.001f * (float)i), ford[i], 1e-3f);
    }

    /* nonlinearPolynomial: coefficients 1..8, apply below 10 */
    for (i = 0; i < 8; i++) {
        poly[i] = (float)(i + 1);
    }
    for (i = 0; i < 7; i++) {
        FNEAR(ce_fx_inj_poly(poly, 10.0f, polyx[i]), polyx[i] + polyd[i], 1e-4f);
    }
    TRUE_(ce_fx_inj_poly(poly, 10.0f, 9.9f) > 9.9f + 1.0f);   /* corrected (EXPECT_NE) */
    FEQ(ce_fx_inj_poly(poly, 10.0f, 10.1f), 10.1f);
    /* the same through the model: 1 mg at 1 g/s is a 1 ms base, 0.5 ms with the polynomial */
    ce_inj_cfg_defaults(&c, 0);
    c.flow_as_mass = 1;
    c.flow = 1.0f;
    c.nl_mode = CE_INJ_NL_POLY;
    c.apply_below_ms = 2.0f;
    c.poly[0] = 0.25f;
    c.poly[1] = 0.1f;
    ce_inj_prepare(&m, &c, 1.0f, 0.0f);
    FNEAR(ce_inj_base_ms(&m, &c, 0.001f), 1.0f * 1.1f + 0.25f, 1e-5f);
    FNEAR(ce_inj_base_ms(&m, &c, 0.1f), 100.0f, 1e-4f);

    /* the secondary injector never gets the non-linear correction: stage 2 is the linear
       model plus dead time (InjectorModelSecondary::getNonlinearMode() is INJ_None) */
    {
        static ce_stage_cfg sg;
        ce_stage st;
        float d1, d2, frac;
        ce_inj_cfg_defaults(&c, 0);
        ce_inj_cfg_defaults(&sc, 1);
        sc.nl_mode = CE_INJ_NL_POLY;
        sc.apply_below_ms = 100.0f;
        sc.poly[0] = 5.0f;
        ce_inj_prepare(&m, &c, 1.0f, 1.0f);
        ce_inj_prepare_secondary(&sm, &sc, 1.0f, 2.0f);
        FEQ((float)sm.nl_mode, 0.0f);
        ce_stage_cfg_defaults(&sg);
        sg.enabled = 1;
        for (i = 0; i < CE_INJ_STAGE_N; i++) {
            fill_n(sg.table[i], CE_INJ_STAGE_N, 40.0f);
        }
        ce_stage_init(&st);
        ce_stage_split(&st, &sg, &m, &c, &sm, &sc, 3000.0f, 50.0f, 0.01f, &d1, &d2);
        frac = st.fraction;
        FNEAR(frac, 0.4f, 1e-6f);
        FNEAR(d2, (0.01f * frac) / sm.mass_flow * 1000.0f + 2.0f, 1e-5f);
        sc.nl_mode = CE_INJ_NL_FORD;
        sc.ford_small_slope = 1.0f;
        sc.ford_break_mg = 50.0f;
        ce_inj_prepare_secondary(&sm, &sc, 1.0f, 2.0f);
        ce_stage_split(&st, &sg, &m, &c, &sm, &sc, 3000.0f, 50.0f, 0.01f, &d1, &d2);
        FNEAR(d2, (0.01f * frac) / sm.mass_flow * 1000.0f + 2.0f, 1e-5f);
    }

    /* zero guards (rusEFI relies on IEEE inf): no flow, no Ford slope, no flow ratio,
       no one-degree time */
    ce_inj_cfg_defaults(&c, 0);
    c.nl_mode = CE_INJ_NL_FORD;                 /* slope 0 by default: linear model */
    ce_inj_prepare(&m, &c, 1.0f, 0.0f);
    FEQ((float)m.nl_mode, 0.0f);
    FNEAR(ce_inj_base_ms(&m, &c, 0.002f), 0.002f / m.mass_flow * 1000.0f, 1e-5f);
    c.ford_small_slope = 1.0f;
    c.ford_break_mg = 5.0f;
    ce_inj_prepare(&m, &c, 0.0f, 0.0f);         /* flow ratio 0 */
    FEQ(ce_inj_base_ms(&m, &c, 0.002f), 0.0f);
    FEQ(ce_inj_duration(&m, &c, 0.002f), 0.0f + m.deadtime);
    c.flow = 0.0f;
    ce_inj_prepare(&m, &c, 1.0f, 0.0f);         /* flow 0 */
    FEQ(ce_inj_base_ms(&m, &c, 0.002f), 0.0f);
    c.flow = 200.0f;
    c.ford_break_mg = 0.0f;
    ce_inj_prepare(&m, &c, 1.0f, 0.0f);         /* no break point: linear */
    FEQ((float)m.nl_mode, 0.0f);
    pulse = ce_injph_correction(CE_INJ_TIMING_END, 5.0f, odu0);
    FEQ(pulse, 0.0f);
    FEQ(ce_injph_correction(CE_INJ_TIMING_CENTER, 5.0f, -1.0f), 0.0f);
}

#define S2_FRACTION 17.0f
#define S2_MASS 12.34f

static void staged_tests(void)
{
    static ce_stage_cfg sc;
    static ce_inj_cfg pc, scf;
    ce_inj_model pm, sm;
    ce_stage st;
    float d1, d2, frac, prim_dead = 5.6f, sec_dead = 7.8f;
    float prim_base, sec_base;
    int i;

    ce_inj_cfg_defaults(&pc, 0);
    ce_inj_cfg_defaults(&scf, 1);
    pc.flow_as_mass = 1;
    pc.flow = 239.17f;
    scf.flow_as_mass = 1;
    scf.flow = 174.17f;
    /* constant lag curves, as generateConstantBattLagCorrCurve */
    for (i = 0; i < CE_INJ_LAG_BATT; i++) {
        pc.lag[0][i] = prim_dead;
        pc.lag[1][i] = prim_dead;
        scf.lag[0][i] = sec_dead;
        scf.lag[1][i] = sec_dead;
    }
    FNEAR(ce_inj_lag(&pc, 300.0f, 13.0f), prim_dead, 1e-5f);
    ce_inj_prepare(&pm, &pc, 1.0f, ce_inj_lag(&pc, 300.0f, 13.0f));
    ce_inj_prepare_secondary(&sm, &scf, 1.0f, ce_inj_lag(&scf, 300.0f, 13.0f));
    prim_base = S2_MASS / 239.17f * 1000.0f;
    sec_base = S2_MASS / 174.17f * 1000.0f;

    ce_stage_cfg_defaults(&sc);
    for (i = 0; i < CE_INJ_STAGE_N; i++) {
        fill_n(sc.table[i], CE_INJ_STAGE_N, S2_FRACTION);
    }
    ce_stage_init(&st);

    /* checkDisabledStagedInjection */
    ce_stage_split(&st, &sc, &pm, &pc, &sm, &scf, 3000.0f, 50.0f, S2_MASS, &d1, &d2);
    FEQ(st.fraction, 0.0f);
    FNEAR(d1, prim_base + prim_dead, 1e-5f);
    FEQ(d2, 0.0f);

    /* checkEnabledStagedInjection */
    sc.enabled = 1;
    ce_stage_split(&st, &sc, &pm, &pc, &sm, &scf, 3000.0f, 50.0f, S2_MASS, &d1, &d2);
    frac = st.fraction;
    FEQ(frac, S2_FRACTION * 0.01f);
    FNEAR(d1, prim_base * (1.0f - frac) + prim_dead, 1e-5f);
    FNEAR(d2, sec_base * frac + sec_dead, 1e-5f);

    /* getStage2InjectionFraction: a very small fraction is dropped, with hysteresis */
    for (i = 0; i < CE_INJ_STAGE_N; i++) {
        fill_n(sc.table[i], CE_INJ_STAGE_N, 5.0f);
    }
    ce_stage_init(&st);
    FEQ(ce_stage_fraction(&st, &sc, 3000.0f, 50.0f), 0.0f);          /* 5 % is below 10 % */
    for (i = 0; i < CE_INJ_STAGE_N; i++) {
        fill_n(sc.table[i], CE_INJ_STAGE_N, 12.0f);
    }
    FNEAR(ce_stage_fraction(&st, &sc, 3000.0f, 50.0f), 0.12f, 1e-6f);
    for (i = 0; i < CE_INJ_STAGE_N; i++) {
        fill_n(sc.table[i], CE_INJ_STAGE_N, 5.0f);
    }
    FNEAR(ce_stage_fraction(&st, &sc, 3000.0f, 50.0f), 0.05f, 1e-6f); /* held above 3 % */
    for (i = 0; i < CE_INJ_STAGE_N; i++) {
        fill_n(sc.table[i], CE_INJ_STAGE_N, 2.0f);
    }
    FEQ(ce_stage_fraction(&st, &sc, 3000.0f, 50.0f), 0.0f);
    for (i = 0; i < CE_INJ_STAGE_N; i++) {
        fill_n(sc.table[i], CE_INJ_STAGE_N, 90.0f);
    }
    ce_stage_init(&st);
    FNEAR(ce_stage_fraction(&st, &sc, 3000.0f, 50.0f), 0.9f, 1e-6f);
    for (i = 0; i < CE_INJ_STAGE_N; i++) {
        fill_n(sc.table[i], CE_INJ_STAGE_N, 99.0f);
    }
    FNEAR(ce_stage_fraction(&st, &sc, 3000.0f, 50.0f), 0.9f, 1e-6f); /* clamped to 90 % */

    /* the injector model: no mass, no pulse; cc/min flow; deadtime by voltage */
    FEQ(ce_inj_duration(&pm, &pc, 0.0f), 0.0f);
    pc.flow_as_mass = 0;
    pc.flow = 200.0f;
    ce_inj_prepare(&pm, &pc, 1.0f, 0.0f);
    FNEAR(pm.mass_flow, 200.0f * (0.72f / 60.0f), 1e-6f);
    FNEAR(ce_inj_mass_for(&pm, 1000.0f / (200.0f * 0.72f / 60.0f)), 1.0f, 1e-4f);
    ce_inj_cfg_defaults(&pc, 0);
    FNEAR(ce_inj_lag(&pc, 206.843f, 12.0f), 1.308f, 1e-5f);
    FNEAR(ce_inj_lag(&pc, 413.685f, 6.0f), 3.084f, 1e-5f);
    FNEAR(ce_inj_lag(&pc, 300.0f, 100.0f), (0.913f + 0.603f) / 2.0f, 0.02f);
    inj_model_tests();
}

/* ================================================================ injection phase */
static void phase_tests(void)
{
    static ce_injph_cfg c;
    ce_injev ev;
    float a, moved, fuel_angle, odu = 60000000.0f / (2000.0f * 360.0f);   /* 2000 rpm */

    ce_injph_cfg_defaults(&c);
    FEQ(c.phase[0][0], -400.0f);
    EQ(c.timing_mode, CE_INJ_TIMING_END);
    FEQ(c.load_bins[0], 10.0f);
    FEQ(c.load_bins[15], 160.0f);
    FEQ(c.rpm_bins[0], 650.0f);
    FEQ(c.rpm_bins[15], 7000.0f);
    /* getInjectionOffset: -400 wraps to 320 on a four-stroke */
    FEQ(ce_injph_offset(&c, 3000.0f, 50.0f, 720.0f), 320.0f);
    fill_n(&c.phase[0][0], 256, -180.0f);
    FEQ(ce_injph_offset(&c, 3000.0f, 50.0f, 720.0f), 540.0f);
    fill_n(&c.phase[0][0], 256, 400.0f);
    FEQ(ce_injph_offset(&c, 3000.0f, 50.0f, 720.0f), 400.0f);
    fill_n(&c.phase[0][0], 256, 720.0f);
    FEQ(ce_injph_offset(&c, 3000.0f, 50.0f, 720.0f), 0.0f);
    /* (the old "not ready" input, 40000 degrees, is not a tune value: injectionPhase is limited to 720, so the check is dropped; 720 wraps to 0 above) */

    /* the correction by timing mode: 5 ms at 2000 rpm is 60 degrees */
    FNEAR(ce_injph_correction(CE_INJ_TIMING_START, 5.0f, odu), 0.0f, 1e-6f);
    FNEAR(ce_injph_correction(CE_INJ_TIMING_CENTER, 5.0f, odu), 30.0f, 1e-3f);
    FNEAR(ce_injph_correction(CE_INJ_TIMING_END, 5.0f, odu), 60.0f, 1e-3f);
    /* the opening angle: offset - correction, wrapped, plus the firing order offset */
    TRUE_(ce_injph_angle(CE_INJ_TIMING_END, 300.0f, 5.0f, odu, 0.0f, 720.0f, &a, 0));
    FNEAR(a, 240.0f, 1e-3f);
    TRUE_(ce_injph_angle(CE_INJ_TIMING_CENTER, 300.0f, 5.0f, odu, 180.0f, 720.0f, &a, 0));
    FNEAR(a, 450.0f, 1e-3f);
    TRUE_(ce_injph_angle(CE_INJ_TIMING_START, 20.0f, 5.0f, odu, 540.0f, 720.0f, &a, 0));
    FNEAR(a, 560.0f, 1e-3f);
    TRUE_(ce_injph_angle(CE_INJ_TIMING_END, 20.0f, 5.0f, odu, 0.0f, 720.0f, &a, 0));
    FNEAR(a, 680.0f, 1e-3f);                           /* 20 - 60 wraps */
    FALSE_(ce_injph_angle(CE_INJ_TIMING_END, 20.0f, 5.0f, nan_f(), 0.0f, 720.0f, &a, 0));
    /* an offset that cannot be wrapped (openingAngle_r range check): false, no hang */
    FALSE_(ce_injph_angle(CE_INJ_TIMING_END, inf_f(), 5.0f, odu, 0.0f, 720.0f, &a, 0));
    FALSE_(ce_injph_angle(CE_INJ_TIMING_END, 1e20f, 5.0f, odu, 0.0f, 720.0f, &a, 0));
    FALSE_(ce_injph_angle(CE_INJ_TIMING_END, -1e20f, 5.0f, odu, 0.0f, 720.0f, &a, 0));
    {   /* the injectionOffset channel: the angle before the firing-order offset */
        float cyl = -1.0f;
        TRUE_(ce_injph_angle(CE_INJ_TIMING_START, 20.0f, 5.0f, odu, 540.0f, 720.0f, &a, &cyl));
        FEQ(cyl, 20.0f);
        FEQ(a, 560.0f);
    }

    /* fuelCut.injectionAngleKeptDuringFuelCut (End timing at 2000 rpm) */
    ce_injev_init(&ev);
    TRUE_(ce_injev_update(&ev, CE_INJ_TIMING_END, 300.0f, 5.0f, odu, 0.0f, 720.0f, 0));
    fuel_angle = ev.start_angle;
    FNEAR(fuel_angle, 240.0f, 1e-3f);
    /* fuel cut: the angle is kept */
    TRUE_(ce_injev_update(&ev, CE_INJ_TIMING_END, 300.0f, 0.0f, odu, 0.0f, 720.0f, 0));
    FEQ(ev.start_angle, fuel_angle);
    /* fuel is back with a shorter pulse: 2.5 ms is 30 degrees, so the start moves 30 later */
    TRUE_(ce_injev_update(&ev, CE_INJ_TIMING_END, 300.0f, 2.5f, odu, 0.0f, 720.0f, 0));
    moved = ce_tw_wrap(ev.start_angle - fuel_angle, 720.0f);
    FNEAR(moved, 30.0f, 0.1f);
    /* a schedule rebuilt during a cut has no earlier angle to keep: the uncorrected one */
    ce_injev_forget(&ev);
    TRUE_(ce_injev_update(&ev, CE_INJ_TIMING_END, 300.0f, 0.0f, odu, 0.0f, 720.0f, 0));
    moved = ce_tw_wrap(ev.start_angle - fuel_angle, 720.0f);
    FNEAR(moved, 60.0f, 0.1f);
    /* a high duty cycle locks the angle */
    TRUE_(ce_injev_update(&ev, CE_INJ_TIMING_END, 300.0f, 5.0f, odu, 0.0f, 720.0f, 1));
    FNEAR(ev.start_angle, 300.0f, 1e-3f);
    /* an unknown rpm: no schedule */
    FALSE_(ce_injev_update(&ev, CE_INJ_TIMING_END, 300.0f, 5.0f, nan_f(), 0.0f, 720.0f, 0));
}

/* ================================================================ short-term fuel trim */
#define DT 0.005f               /* FAST_CALLBACK_PERIOD_MS = 5 ms */

static ce_stft_cfg g_sc;
static ce_stft g_st;
static ce_stft_in g_in;

/* the ShortTermFuelTrimBehavior fixture */
static void st_setup(void)
{
    int i;
    ce_stft_cfg_defaults(&g_sc);
    g_sc.enabled = 1;
    g_sc.ignore_error_magnitude = 0;
    g_sc.use_state_machine = 0;
    g_sc.no_trim_after_dfco_s = 0.5f;
    g_sc.no_trim_after_accel_s = 0.0f;
    g_sc.startup_delay = 10.0f;
    g_sc.min_clt = 60.0f;
    g_sc.min_afr = 10.0f;
    g_sc.max_afr = 18.0f;
    g_sc.deadband = 1.0f;
    g_sc.max_idle_rpm = 1500.0f;
    g_sc.max_overrun_load = 30.0f;
    g_sc.min_power_load = 80.0f;
    for (i = 0; i < CE_STFT_CELLS; i++) {
        g_sc.cell[i].max_add = 10.0f;
        g_sc.cell[i].max_remove = 10.0f;
        g_sc.cell[i].time_constant = 0.1f;
    }
    ce_stft_init(&g_st);
    memset(&g_in, 0, sizeof(g_in));
    g_in.rpm = 3000.0f;
    g_in.load = 50.0f;
    g_in.running = 1;
    g_in.secs_since_cranking = 10.0f;
    g_in.target_lambda = 1.0f;
    g_in.clt_valid = 1;
    g_in.clt = 60.0f;
    g_in.lambda_valid[0] = 1;
    g_in.lambda_valid[1] = 1;
    g_in.lambda[0] = 1.1f;
    g_in.lambda[1] = 0.9f;
    g_in.secs_since_dfco = 1e6f;
    g_in.secs_since_accel = 1e6f;
    g_in.secs_since_cut = 1e6f;
    g_in.dt_s = DT;
}

static ce_cl_result learn(int ticks)
{
    ce_cl_result r;
    int i;
    r.region = 0;
    r.banks[0] = 1.0f;
    r.banks[1] = 1.0f;
    for (i = 0; i < ticks; i++) {
        r = ce_stft_correct(&g_st, &g_sc, &g_in);
    }
    return r;
}

static void expect_banks(ce_cl_result r, float b1, float b2, int line)
{
    fnear(r.banks[0], b1, 1e-6f, "bank 1", line);
    fnear(r.banks[1], b2, 1e-6f, "bank 2", line);
}
#define BANKS(r, a, b) expect_banks((r), (a), (b), __LINE__)

static void expect_disabled(int reason, int line)
{
    ce_cl_result r = ce_stft_correct(&g_st, &g_sc, &g_in);
    expect_banks(r, 1.0f, 1.0f, line);
    t_check(g_st.correction_state == reason, "correction state", __FILE__, line);
    t_check(g_st.learning_state[0] == reason, "learning state 0", __FILE__, line);
    t_check(g_st.learning_state[1] == reason, "learning state 1", __FILE__, line);
}
#define DISABLED(r) expect_disabled((r), __LINE__)

static void set_lambda(float a, float b)
{
    g_in.lambda[0] = a;
    g_in.lambda[1] = b;
}

static void deadband_tests(void)
{
    /* test_deadband.cpp: Deadband.OutsideDeadband, Deadband.InsideDeadband (Deadband<5>) */
    ce_deadband d;
    d.last = 0;
    TRUE_(ce_deadband_gt(&d, 5.0f, 100.0f, 0.0f));
    FALSE_(ce_deadband_gt(&d, 5.0f, 0.0f, 100.0f));

    d.last = 0;
    TRUE_(ce_deadband_gt(&d, 5.0f, 10.0f, 0.0f));
    TRUE_(ce_deadband_gt(&d, 5.0f, 0.0f, 0.0f));
    TRUE_(ce_deadband_gt(&d, 5.0f, 0.0f, 1.0f));
    TRUE_(ce_deadband_gt(&d, 5.0f, 0.0f, 2.0f));
    TRUE_(ce_deadband_gt(&d, 5.0f, 0.0f, 3.0f));
    TRUE_(ce_deadband_gt(&d, 5.0f, 0.0f, 4.0f));
    TRUE_(ce_deadband_gt(&d, 5.0f, 0.0f, 4.99f));
    FALSE_(ce_deadband_gt(&d, 5.0f, 0.0f, 5.01f));
    FALSE_(ce_deadband_gt(&d, 5.0f, 0.0f, 4.99f));
    FALSE_(ce_deadband_gt(&d, 5.0f, 0.0f, 1.0f));
    FALSE_(ce_deadband_gt(&d, 5.0f, 0.0f, -1.0f));
    FALSE_(ce_deadband_gt(&d, 5.0f, 0.0f, -1.0f));
    FALSE_(ce_deadband_gt(&d, 5.0f, 0.0f, -4.99f));
    TRUE_(ce_deadband_gt(&d, 5.0f, 0.0f, -5.01f));
}

static void stft_tests(void)
{
    ce_stft_cell cell;
    ce_cl_result r;
    int i;

    /* ClosedLoopCell.TestDeadband: error 0.05 inside the 0.1 deadband */
    ce_stft_cell_reset(&cell);
    ce_stft_cell_update(&cell, 0.05f, 0.1f, 1, 0.0f, 0.0f, 0.0f, DT);
    FEQ(ce_stft_cell_adjustment(&cell), 1.0f);
    /* ClosedLoopFuelCell.AdjustRate: 0.2 * dt */
    ce_stft_cell_update(&cell, 0.1f, 0.0f, 0, -0.2f, 0.2f, 2.0f, DT);
    FEQ(ce_stft_cell_adjustment(&cell), 1.0f + (0.2f / (1000.0f / 5.0f)));

    /* ClosedLoopFuel.CellSelection */
    ce_stft_cfg_defaults(&g_sc);
    ce_stft_init(&g_st);
    memset(&g_in, 0, sizeof(g_in));
    g_sc.max_idle_rpm = 1500.0f;
    g_sc.min_power_load = 80.0f;
    g_sc.max_overrun_load = 30.0f;
    {
        static const float idle[3][2] = { { 1000.0f, 10.0f }, { 1000.0f, 50.0f }, { 1000.0f, 90.0f } };
        static const float over[3][2] = { { 2000.0f, 10.0f }, { 4000.0f, 10.0f }, { 10000.0f, 10.0f } };
        static const float pwr[3][2] = { { 2000.0f, 90.0f }, { 4000.0f, 90.0f }, { 10000.0f, 90.0f } };
        static const float main_[3][2] = { { 2000.0f, 50.0f }, { 4000.0f, 50.0f }, { 10000.0f, 50.0f } };
        for (i = 0; i < 3; i++) {
            EQ(ce_stft_bin(&g_st, &g_sc, &g_in, idle[i][0], idle[i][1]), 0);
        }
        for (i = 0; i < 3; i++) {
            EQ(ce_stft_bin(&g_st, &g_sc, &g_in, over[i][0], over[i][1]), 1);
        }
        for (i = 0; i < 3; i++) {
            EQ(ce_stft_bin(&g_st, &g_sc, &g_in, pwr[i][0], pwr[i][1]), 2);
        }
        for (i = 0; i < 3; i++) {
            EQ(ce_stft_bin(&g_st, &g_sc, &g_in, main_[i][0], main_[i][1]), 3);
        }
    }

    /* ClosedLoopFuel.pausedDuringTwoStepLaunch / afrLimits */
    st_setup();
    g_sc.min_afr = 10.0f;
    g_sc.max_afr = 18.0f;
    g_in.lambda[0] = 1.0f;
    EQ(ce_stft_learning_state(&g_sc, &g_in, 0), CE_STFT_ENABLED);
    EQ(ce_stft_learning_state(&g_sc, &g_in, CE_STFT_BANKS), CE_STFT_DIS_AFR_RANGE);   /* unknown bank: lambda 0 */
    EQ(ce_stft_learning_state(&g_sc, &g_in, -1), CE_STFT_DIS_AFR_RANGE);
    g_in.launch_active = 1;                      /* pre-launch spark skip window */
    EQ(ce_stft_learning_state(&g_sc, &g_in, 0), CE_STFT_DIS_LAUNCH);
    g_in.launch_active = 0;
    EQ(ce_stft_learning_state(&g_sc, &g_in, 0), CE_STFT_ENABLED);
    g_in.lambda[0] = 0.1f;
    CHECK(ce_stft_learning_state(&g_sc, &g_in, 0) != CE_STFT_ENABLED);
    g_in.lambda[0] = 1.0f;
    EQ(ce_stft_learning_state(&g_sc, &g_in, 0), CE_STFT_ENABLED);
    g_in.lambda[0] = 2.0f;
    CHECK(ce_stft_learning_state(&g_sc, &g_in, 0) != CE_STFT_ENABLED);

    /* StateBasedSelectionAndFallback */
    st_setup();
    g_sc.use_state_machine = 1;
    g_sc.state_based = 1;
    g_in.sm_state = CE_SM_WOT;
    EQ(ce_stft_bin(&g_st, &g_sc, &g_in, 1000.0f, 10.0f), CE_FT_POWER);
    g_sc.state_based = 0;
    EQ(ce_stft_bin(&g_st, &g_sc, &g_in, 1000.0f, 10.0f), CE_FT_IDLE);
    g_sc.state_based = 1;
    g_sc.use_state_machine = 0;
    EQ(ce_stft_bin(&g_st, &g_sc, &g_in, 1000.0f, 10.0f), CE_FT_IDLE);

    /* StateBasedRegionMapping */
    EQ(ce_stft_region_for_sm(CE_SM_IDLE), CE_FT_IDLE);
    EQ(ce_stft_region_for_sm(CE_SM_AFTERSTART), CE_FT_IDLE);
    EQ(ce_stft_region_for_sm(CE_SM_COASTING), CE_FT_IDLE);
    EQ(ce_stft_region_for_sm(CE_SM_OVERRUN), CE_FT_OVERRUN);
    EQ(ce_stft_region_for_sm(CE_SM_WOT), CE_FT_POWER);
    {
        static const int others[9] = { CE_SM_OFF, CE_SM_CRANKING, CE_SM_TRANSIENT, CE_SM_CRUISING,
                                       CE_SM_ACCELERATING, CE_SM_DECELERATING, CE_SM_LAUNCH,
                                       CE_SM_UPSHIFTING, CE_SM_DOWNSHIFTING };
        for (i = 0; i < 9; i++) {
            EQ(ce_stft_region_for_sm(others[i]), CE_FT_CRUISE);
        }
    }

    /* BanksAndOperatingRegionsKeepIndependentCorrections: 50 ms at 100 ms and +-0.1 -> +-5 % */
    st_setup();
    r = learn((int)(50.0f / 5.0f));
    BANKS(r, 1.05f, 0.95f);
    EQ(g_st.correction_bin, CE_FT_CRUISE);
    EQ(g_st.learning_bin, CE_FT_CRUISE);
    FNEAR(g_st.input_error[0], 0.1f, 1e-6f);
    FNEAR(g_st.input_error[1], -0.1f, 1e-6f);
    set_lambda(1.0f, 1.0f);
    {
        static const float pts[3][2] = { { 1000.0f, 50.0f }, { 3000.0f, 10.0f }, { 3000.0f, 90.0f } };
        for (i = 0; i < 3; i++) {
            g_in.rpm = pts[i][0];
            g_in.load = pts[i][1];
            r = ce_stft_correct(&g_st, &g_sc, &g_in);
            BANKS(r, 1.0f, 1.0f);
        }
    }
    g_in.rpm = 3000.0f;
    g_in.load = 50.0f;
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    EQ(r.region, CE_FT_CRUISE);
    BANKS(r, 1.05f, 0.95f);

    /* FailedLambdaPausesOnlyItsBankAndRecovers */
    st_setup();
    BANKS(learn(10), 1.05f, 0.95f);
    g_in.lambda_valid[0] = 0;
    BANKS(learn(10), 1.05f, 0.90f);
    EQ(g_st.correction_state, CE_STFT_ENABLED);
    EQ(g_st.learning_state[0], CE_STFT_DIS_AFR_RANGE);
    EQ(g_st.learning_state[1], CE_STFT_ENABLED);
    g_in.lambda_valid[0] = 1;
    set_lambda(0.9f, 1.0f);
    BANKS(learn(10), 1.0f, 0.90f);
    EQ(g_st.learning_state[0], CE_STFT_ENABLED);

    /* DisabledCorrectionReturnsUnityWithoutErasingLearnedTrim */
    st_setup();
    BANKS(learn(10), 1.05f, 0.95f);
    g_sc.enabled = 0;
    DISABLED(CE_STFT_DIS_SETTINGS);
    g_sc.enabled = 1;
    g_in.running = 0;
    DISABLED(CE_STFT_DIS_RPM);
    g_in.running = 1;
    g_in.secs_since_cranking = 9.0f;
    DISABLED(CE_STFT_DIS_CRANKING_DELAY);
    g_in.secs_since_cranking = 10.0f;
    g_in.clt_valid = 0;
    DISABLED(CE_STFT_DIS_CLT);
    g_in.clt_valid = 1;
    g_in.clt = 59.0f;
    DISABLED(CE_STFT_DIS_CLT);
    g_in.clt = 60.0f;
    /* both warmup thresholds are inclusive; hold lambda on target to see the saved trim */
    set_lambda(g_in.target_lambda, g_in.target_lambda);
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    BANKS(r, 1.05f, 0.95f);
    EQ(g_st.correction_state, CE_STFT_ENABLED);
    /* the tuning detector (a VE write) pauses it */
    g_in.tuning_ve_now = 1;
    DISABLED(CE_STFT_DIS_TUNING);
    g_in.tuning_ve_now = 0;
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    BANKS(r, 1.05f, 0.95f);

    /* DfcoPausesLearningAndResumesAtHoldoffBoundary */
    st_setup();
    BANKS(learn(10), 1.05f, 0.95f);
    g_in.secs_since_dfco = 0.0f;                  /* a cut is active */
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    BANKS(r, 1.05f, 0.95f);
    EQ(g_st.learning_state[0], CE_STFT_DIS_DFCO);
    g_in.secs_since_dfco = 0.499f;                /* 499 ms after the cut ended */
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    BANKS(r, 1.05f, 0.95f);
    EQ(g_st.learning_state[0], CE_STFT_DIS_DFCO);
    g_in.secs_since_dfco = 0.5f;
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    CHECK(r.banks[0] > 1.05f);
    EQ(g_st.learning_state[0], CE_STFT_ENABLED);

    /* FuelAndSparkCutsPauseLearningForTwoSeconds */
    st_setup();
    BANKS(learn(10), 1.05f, 0.95f);
    g_in.secs_since_cut = 0.0f;
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    BANKS(r, 1.05f, 0.95f);
    EQ(g_st.learning_state[0], CE_STFT_DIS_FUEL_CUT);
    g_in.secs_since_cut = 1.999f;
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    BANKS(r, 1.05f, 0.95f);
    EQ(g_st.learning_state[0], CE_STFT_DIS_FUEL_CUT);
    g_in.secs_since_cut = 2.0f;
    set_lambda(1.0f, 1.0f);
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    BANKS(r, 1.05f, 0.95f);
    EQ(g_st.learning_state[0], CE_STFT_ENABLED);
    /* the accel enrichment holdoff */
    g_sc.no_trim_after_accel_s = 1.0f;
    g_in.secs_since_accel = 0.5f;
    (void)ce_stft_correct(&g_st, &g_sc, &g_in);
    EQ(g_st.learning_state[0], CE_STFT_DIS_TPS_ACCEL);

    /* CorrectionSaturatesAndCanMoveAwayFromBothLimits */
    st_setup();
    BANKS(learn((int)(1000.0f / 5.0f)), 1.1f, 0.9f);
    set_lambda(0.9f, 1.1f);
    BANKS(learn((int)(50.0f / 5.0f)), 1.05f, 0.95f);
    /* even the largest representable calibration (25.5 %) is capped at 25 % */
    for (i = 0; i < CE_STFT_CELLS; i++) {
        g_sc.cell[i].max_add = 25.5f;
        g_sc.cell[i].max_remove = 25.5f;
    }
    BANKS(learn((int)(1000.0f / 5.0f)), 0.75f, 1.25f);

    /* ConstantRateUsesErrorDirectionAndHonorsDeadband */
    st_setup();
    g_sc.ignore_error_magnitude = 1;
    set_lambda(1.02f, 0.8f);
    BANKS(learn((int)(50.0f / 5.0f)), 1.05f, 0.95f);
    set_lambda(1.005f, 0.995f);
    BANKS(learn((int)(100.0f / 5.0f)), 1.05f, 0.95f);

    /* IntegrationUsesTargetLambdaAndClampsTimeConstant */
    st_setup();
    g_in.target_lambda = 0.9f;
    set_lambda(1.0f, 0.8f);
    for (i = 0; i < CE_STFT_CELLS; i++) {
        g_sc.cell[i].time_constant = 0.0f;
    }
    /* a zero calibration uses the 100 ms minimum instead of dividing by zero */
    BANKS(learn((int)(50.0f / 5.0f)), 1.05f, 0.95f);
    for (i = 0; i < CE_STFT_CELLS; i++) {
        g_sc.cell[i].time_constant = 1000.0f;
    }
    /* at the 100 second maximum another 50 ms changes the trim by 0.005 % */
    BANKS(learn((int)(50.0f / 5.0f)), 1.05005f, 0.94995f);

    /* the startup delay of the integration tests: the delay is inclusive */
    st_setup();
    g_in.secs_since_cranking = 9.999f;
    DISABLED(CE_STFT_DIS_CRANKING_DELAY);
    g_in.secs_since_cranking = 10.0f;
    r = ce_stft_correct(&g_st, &g_sc, &g_in);
    EQ(g_st.correction_state, CE_STFT_ENABLED);
    CHECK(r.banks[0] > 1.0f);
    CHECK(r.banks[1] < 1.0f);

    /* the per-cylinder bank trim (cylinderBankSelect) */
    st_setup();
    g_sc.bank_select[0] = 0;
    g_sc.bank_select[1] = 1;
    g_sc.bank_select[2] = 1;    /* (the tune's limits keep a bank 0 or 1) */
    {
        ce_cl_result s, l;
        s.region = 0;
        s.banks[0] = 1.05f;
        s.banks[1] = 0.95f;
        l.region = 0;
        l.banks[0] = 1.02f;
        l.banks[1] = 0.98f;
        FNEAR(ce_stft_cyl_trim(&g_sc, 0, &s, 0), 1.05f, 1e-6f);
        FNEAR(ce_stft_cyl_trim(&g_sc, 1, &s, 0), 0.95f, 1e-6f);
        FNEAR(ce_stft_cyl_trim(&g_sc, 1, &s, &l), 0.95f * 0.98f, 1e-6f);
        FNEAR(fx_stft_cyl3_trim_raw(&g_sc, 7, &s, &l), 1.0f, 1e-6f);     /* a bad bank, raw 7 in a damaged tune */
        FNEAR(ce_stft_cyl_trim(&g_sc, 20, &s, &l), 1.0f, 1e-6f);
    }
    /* the defaults of setDefaultStftSettings */
    ce_stft_cfg_defaults(&g_sc);
    FALSE_(g_sc.enabled);
    FEQ(g_sc.startup_delay, 60.0f);
    FEQ(g_sc.min_afr, 12.0f);
    FEQ(g_sc.max_afr, 17.0f);
    FEQ(g_sc.min_clt, 60.0f);
    FEQ(g_sc.deadband, 0.5f);
    FEQ(g_sc.max_idle_rpm, 1000.0f);
    FEQ(g_sc.max_overrun_load, 35.0f);
    FEQ(g_sc.min_power_load, 85.0f);
    FEQ(g_sc.cell[2].time_constant, 30.0f);
    FEQ(g_sc.cell[3].max_add, 5.0f);
    FEQ(g_sc.no_trim_after_dfco_s, 5.0f);
}

/* ================================================================ lambda monitor */
static void lmon_tests(void)
{
    ce_lmon m;
    ce_lmon_cfg c;
    ce_lmon_in in;
    p_u32 t0 = 1000000u;

    /* LambdaMonitor.Response: timeout 1 s */
    ce_lmon_init(&m);
    ce_lmon_update_with(&m, t0, 1.0f, 1, 0);
    TRUE_(m.currently_good);
    FALSE_(ce_lmon_is_cut(&m));
    ce_lmon_update_with(&m, t0, 1.0f, 0, 0);          /* bad, but not cut yet */
    FALSE_(m.currently_good);
    FALSE_(ce_lmon_is_cut(&m));
    ce_lmon_update_with(&m, t0 + 900000u, 1.0f, 0, 0);    /* 0.9 s later */
    FALSE_(ce_lmon_is_cut(&m));
    FNEAR(m.time_since_good, 0.9f, 1e-5f);
    ce_lmon_update_with(&m, t0 + 1100000u, 1.0f, 0, 0);   /* 1.1 s later: cut */
    FALSE_(m.currently_good);
    TRUE_(ce_lmon_is_cut(&m));
    /* lambda back to normal, but the restore conditions are not met: stay cut */
    ce_lmon_update_with(&m, t0 + 1100000u, 1.0f, 1, 0);
    TRUE_(m.currently_good);
    TRUE_(ce_lmon_is_cut(&m));
    ce_lmon_update_with(&m, t0 + 1100000u, 1.0f, 1, 1);
    TRUE_(m.currently_good);
    FALSE_(ce_lmon_is_cut(&m));

    /* ZeroTimeoutRequiresBadReading */
    ce_lmon_init(&m);
    ce_lmon_update_with(&m, t0, 0.0f, 1, 0);
    FALSE_(ce_lmon_is_cut(&m));
    ce_lmon_update_with(&m, t0, 0.0f, 0, 0);
    TRUE_(ce_lmon_is_cut(&m));

    /* the real checks: lean above the allowed deviation while loaded cuts fuel */
    ce_lmon_cfg_defaults(&c);
    FALSE_(c.enabled);
    FEQ(c.min_rpm, 2500.0f);
    FEQ(c.min_load, 60.0f);
    FEQ(c.min_tps, 50.0f);
    FEQ(c.timeout_s, 0.5f);
    FEQ(c.restore_rpm, 2000.0f);
    FEQ(c.restore_load, 30.0f);
    FEQ(c.restore_tps, 20.0f);
    c.enabled = 1;
    fill_n(&c.dev_table[0][0], CE_LMON_LOAD_N * CE_LMON_RPM_N, 0.1f);
    memset(&in, 0, sizeof(in));
    in.now_us = t0;
    in.rpm = 4000.0f;
    in.load = 100.0f;
    in.tps = 80.0f;
    in.lambda_valid = 1;
    in.lambda = 1.0f;
    in.target_lambda = 0.85f;
    in.secs_since_dfco = 1e6f;
    in.secs_since_cut = 1e6f;
    FNEAR(ce_lmon_max_allowed(&c, &in), 0.95f, 1e-6f);
    FALSE_(ce_lmon_is_good(&c, &in));                 /* lambda 1.0 is leaner than 0.95 */
    in.lambda = 0.9f;
    TRUE_(ce_lmon_is_good(&c, &in));
    in.lambda = 1.0f;
    in.lambda_valid = 0;
    TRUE_(ce_lmon_is_good(&c, &in));                  /* a broken sensor is not bad lambda */
    in.lambda_valid = 1;
    in.rpm = 2000.0f;
    TRUE_(ce_lmon_is_good(&c, &in));                  /* below the minimum rpm */
    in.rpm = 4000.0f;
    in.load = 50.0f;
    TRUE_(ce_lmon_is_good(&c, &in));
    in.load = 100.0f;
    in.tps = 50.0f;
    TRUE_(ce_lmon_is_good(&c, &in));                  /* tps <= the minimum */
    in.tps = 80.0f;
    in.secs_since_dfco = 4.9f;
    TRUE_(ce_lmon_is_good(&c, &in));                  /* a recent DFCO */
    in.secs_since_dfco = 1e6f;
    in.secs_since_cut = 1.9f;
    TRUE_(ce_lmon_is_good(&c, &in));                  /* a recent other cut */
    in.secs_since_cut = 1e6f;
    c.enabled = 0;
    TRUE_(ce_lmon_is_good(&c, &in));
    TRUE_(ce_lmon_restore_ok(&c, &in));
    c.enabled = 1;
    FALSE_(ce_lmon_restore_ok(&c, &in));
    in.rpm = 1900.0f;
    in.load = 30.0f;
    in.tps = 20.0f;
    TRUE_(ce_lmon_restore_ok(&c, &in));               /* inclusive limits */
    in.tps = 20.5f;
    FALSE_(ce_lmon_restore_ok(&c, &in));

    /* the update through the real checks: 0.5 s of lean lambda cuts, closing the throttle restores */
    ce_lmon_init(&m);
    in.rpm = 4000.0f;
    in.load = 100.0f;
    in.tps = 80.0f;
    in.lambda = 0.9f;
    ce_lmon_update(&m, &c, &in);
    in.lambda = 1.0f;
    in.now_us = t0 + 400000u;
    ce_lmon_update(&m, &c, &in);
    FALSE_(ce_lmon_is_cut(&m));
    in.now_us = t0 + 600000u;
    ce_lmon_update(&m, &c, &in);
    TRUE_(ce_lmon_is_cut(&m));
    in.rpm = 1500.0f;
    in.load = 20.0f;
    in.tps = 5.0f;
    in.now_us = t0 + 700000u;
    ce_lmon_update(&m, &c, &in);
    FALSE_(ce_lmon_is_cut(&m));
}

/* ================================================================ rolling launch */
static ce_roll_cfg g_rc;
static ce_roll g_r;
static p_u32 g_now;

static void roll_setup(void)
{
    ce_roll_cfg_defaults(&g_rc);
    g_rc.enabled = 1;
    g_rc.min_vss = 10.0f;
    g_rc.min_arm_rpm = 2500.0f;
    g_rc.rpm_window = 500.0f;
    g_rc.max_rpm = 7000.0f;
    g_rc.timing_retard = 10.0f;
    g_rc.fuel_adder_pct = 5.0f;
    g_rc.ramp_out_s = 1.0f;
    ce_roll_init(&g_r);
    g_now = 5000000u;
}

static void step(float rpm, float vss, p_bool active)
{
    g_r.lua_state = active;
    ce_roll_slow(&g_r, &g_rc, g_now, 1, rpm, 1, vss, 0);
}

static void advance_s(float s)
{
    g_now += (p_u32)(s * 1000000.0f);
}

static void rolling_tests(void)
{
    static ce_spark_lim soft, hard;
    int i;

    /* DefaultsRemainDisabled */
    ce_roll_cfg_defaults(&g_rc);
    FALSE_(g_rc.enabled);
    FEQ(g_rc.rpm_window, 500.0f);
    FEQ(g_rc.min_arm_rpm, 2500.0f);
    FEQ(g_rc.max_rpm, 7000.0f);
    FEQ(g_rc.min_vss, 10.0f);
    FEQ(g_rc.timing_retard, 10.0f);
    FEQ(g_rc.fuel_adder_pct, 5.0f);
    FEQ(g_rc.ramp_out_s, 1.0f);

    /* doesNotArmBelowSpeedOrRpm */
    roll_setup();
    step(3500.0f, 0.0f, 1);
    FALSE_(g_r.armed);
    FNEAR(ce_roll_spark_skip(&g_r), 0.0f, 1e-3f);
    step(1500.0f, 30.0f, 1);
    FALSE_(g_r.armed);
    step(3500.0f, 30.0f, 1);
    TRUE_(g_r.armed);

    /* capturesAndClampsTarget */
    roll_setup();
    step(3500.0f, 30.0f, 1);
    FNEAR(g_r.captured_rpm, 3500.0f, 1e-3f);
    FNEAR(g_r.target_rpm, 4000.0f, 1e-3f);
    step(3500.0f, 30.0f, 0);
    step(6800.0f, 30.0f, 1);
    FNEAR(g_r.captured_rpm, 6800.0f, 1e-3f);
    FNEAR(g_r.target_rpm, 7000.0f, 1e-3f);

    /* sparkSkipRampsAcrossWindow */
    roll_setup();
    step(3500.0f, 30.0f, 1);
    FNEAR(ce_roll_spark_skip(&g_r), 0.0f, 1e-3f);
    step(3750.0f, 30.0f, 1);
    FNEAR(ce_roll_spark_skip(&g_r), 0.5f, 1e-3f);
    step(4000.0f, 30.0f, 1);
    FNEAR(ce_roll_spark_skip(&g_r), 1.0f, 1e-3f);
    step(4500.0f, 30.0f, 1);
    FNEAR(ce_roll_spark_skip(&g_r), 1.0f, 1e-3f);

    /* fuelCoefficientOnlyWhileHeld */
    roll_setup();
    step(3500.0f, 0.0f, 1);
    FNEAR(ce_roll_fuel_coef(&g_r, &g_rc), 1.0f, 1e-3f);
    step(3500.0f, 30.0f, 1);
    FNEAR(ce_roll_fuel_coef(&g_r, &g_rc), 1.05f, 1e-3f);
    step(3500.0f, 30.0f, 0);
    FNEAR(ce_roll_fuel_coef(&g_r, &g_rc), 1.0f, 1e-3f);

    /* releaseDropsHoldAndRampsOutTiming */
    roll_setup();
    step(3500.0f, 30.0f, 1);
    FNEAR(ce_roll_timing_retard(&g_r), 10.0f, 1e-3f);
    step(4000.0f, 30.0f, 1);
    FNEAR(ce_roll_timing_retard(&g_r), 10.0f, 1e-3f);
    FNEAR(ce_roll_spark_skip(&g_r), 1.0f, 1e-3f);
    step(4000.0f, 30.0f, 0);
    FALSE_(g_r.armed);
    FNEAR(ce_roll_spark_skip(&g_r), 0.0f, 1e-3f);
    TRUE_(g_r.ramp_active);
    FNEAR(ce_roll_timing_retard(&g_r), 10.0f, 0.1f);
    advance_s(0.5f);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 4000.0f, 1, 30.0f, 0);
    FNEAR(ce_roll_timing_retard(&g_r), 5.0f, 0.2f);
    advance_s(0.6f);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 4000.0f, 1, 30.0f, 0);
    FALSE_(g_r.ramp_active);
    FNEAR(ce_roll_timing_retard(&g_r), 0.0f, 1e-3f);

    /* disabledDoesNothing */
    roll_setup();
    g_rc.enabled = 0;
    step(4000.0f, 30.0f, 1);
    FALSE_(g_r.armed);
    FNEAR(ce_roll_spark_skip(&g_r), 0.0f, 1e-3f);
    FNEAR(ce_roll_fuel_coef(&g_r, &g_rc), 1.0f, 1e-3f);
    FNEAR(ce_roll_timing_retard(&g_r), 0.0f, 1e-3f);

    /* CapturedRpmAboveCeiling */
    roll_setup();
    step(7500.0f, 30.0f, 1);
    FEQ(g_r.target_rpm, 7000.0f);
    FEQ(ce_roll_spark_skip(&g_r), 1.0f);
    step(7200.0f, 30.0f, 1);
    FEQ(ce_roll_spark_skip(&g_r), 1.0f);        /* fully cut above the capped target */
    step(6999.0f, 30.0f, 1);
    FEQ(ce_roll_spark_skip(&g_r), 0.0f);

    /* MissingSensorsWithZeroGates */
    roll_setup();
    g_rc.min_arm_rpm = 0.0f;
    g_rc.min_vss = 0.0f;
    g_r.lua_state = 1;
    ce_roll_slow(&g_r, &g_rc, g_now, 0, 0.0f, 0, 0.0f, 0);
    FALSE_(g_r.armed);

    /* UnassignedPinClearsSwitchState */
    roll_setup();
    g_r.switch_state = 1;
    step(3500.0f, 30.0f, 0);
    FALSE_(g_r.armed);
    FALSE_(g_r.switch_state);

    /* ZeroWindowAndZeroReleaseTime */
    roll_setup();
    g_rc.rpm_window = 0.0f;
    g_rc.ramp_out_s = 0.0f;
    step(3500.0f, 30.0f, 1);
    FEQ(ce_roll_spark_skip(&g_r), 1.0f);
    step(3400.0f, 30.0f, 1);
    FEQ(ce_roll_spark_skip(&g_r), 0.0f);
    step(3500.0f, 30.0f, 0);
    FALSE_(g_r.ramp_active);
    FEQ(ce_roll_timing_retard(&g_r), 0.0f);

    /* GateLossReleasesAndRecoveryRecaptures */
    roll_setup();
    step(2499.0f, 10.0f, 1);
    FALSE_(g_r.armed);
    step(2500.0f, 10.0f, 1);
    TRUE_(g_r.armed);                           /* inclusive gate boundaries */
    step(3000.0f, 9.0f, 1);
    FALSE_(g_r.armed);
    TRUE_(g_r.ramp_active);
    FEQ(ce_roll_fuel_coef(&g_r, &g_rc), 1.0f);
    FEQ(ce_roll_spark_skip(&g_r), 0.0f);
    advance_s(0.5f);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3000.0f, 1, 9.0f, 0);
    FNEAR(ce_roll_timing_retard(&g_r), 5.0f, 0.01f);
    step(4500.0f, 30.0f, 1);
    TRUE_(g_r.armed);
    FALSE_(g_r.ramp_active);
    FEQ(g_r.captured_rpm, 4500.0f);
    FEQ(g_r.target_rpm, 5000.0f);
    FEQ(ce_roll_timing_retard(&g_r), 10.0f);
    FEQ(g_r.ramp_elapsed, 0.0f);
    step(2499.0f, 30.0f, 1);
    FALSE_(g_r.armed);
    TRUE_(g_r.ramp_active);

    /* InvalidAndNonfiniteSensorsReleaseHold */
    for (i = 0; i < 2; i++) {
        static const float bad[3] = { -1.0f, 0.0f, 0.0f };
        int k;
        roll_setup();
        step(3500.0f, 30.0f, 1);
        TRUE_(g_r.armed);
        if (i == 0) {
            ce_roll_slow(&g_r, &g_rc, g_now, 0, 0.0f, 1, 30.0f, 0);
        } else {
            ce_roll_slow(&g_r, &g_rc, g_now, 1, 3500.0f, 0, 0.0f, 0);
        }
        FALSE_(g_r.armed);
        FEQ(ce_roll_spark_skip(&g_r), 0.0f);
        FEQ(ce_roll_fuel_coef(&g_r, &g_rc), 1.0f);
        TRUE_(g_r.ramp_active);
        for (k = 0; k < 3; k++) {
            float nan_v = nan_f();
            float inf_v = inf_f();
            float v = (k == 0) ? nan_v : (k == 1) ? inf_v : bad[0];
            step(3500.0f, 30.0f, 1);
            if (i == 0) {
                ce_roll_slow(&g_r, &g_rc, g_now, 1, v, 1, 30.0f, 0);
            } else {
                ce_roll_slow(&g_r, &g_rc, g_now, 1, 3500.0f, 1, v, 0);
            }
            FALSE_(g_r.armed);
        }
    }
    roll_setup();
    g_rc.min_arm_rpm = 0.0f;
    step(0.0f, 30.0f, 1);
    FALSE_(g_r.armed);

    /* DisableStopAndBurnClearHoldAndRamp */
    roll_setup();
    step(3500.0f, 30.0f, 1);
    step(4000.0f, 30.0f, 1);
    g_rc.enabled = 0;
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 4000.0f, 1, 30.0f, 0);
    FALSE_(g_r.armed);
    FALSE_(g_r.ramp_active);
    FEQ(ce_roll_spark_skip(&g_r), 0.0f);
    FEQ(ce_roll_fuel_coef(&g_r, &g_rc), 1.0f);
    FEQ(ce_roll_timing_retard(&g_r), 0.0f);
    FEQ(g_r.target_rpm, 0.0f);
    g_rc.enabled = 1;
    step(4500.0f, 30.0f, 1);
    ce_roll_engine_stop(&g_r);
    FALSE_(g_r.armed);
    FEQ(ce_roll_timing_retard(&g_r), 0.0f);
    step(5000.0f, 30.0f, 1);
    FEQ(g_r.captured_rpm, 5000.0f);
    step(5000.0f, 30.0f, 0);
    TRUE_(g_r.ramp_active);
    ce_roll_config_change(&g_r);
    FALSE_(g_r.ramp_active);
    FEQ(ce_roll_timing_retard(&g_r), 0.0f);
    FEQ(g_r.ramp_elapsed, 0.0f);

    /* the switch pin and the script trigger are OR-combined */
    roll_setup();
    g_r.lua_state = 0;
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3500.0f, 1, 30.0f, 1);
    TRUE_(g_r.switch_state);
    TRUE_(g_r.armed);
    g_r.lua_state = 1;
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3500.0f, 1, 30.0f, 0);
    FALSE_(g_r.switch_state);
    TRUE_(g_r.armed);
    g_r.lua_state = 0;
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3500.0f, 1, 30.0f, 0);
    FALSE_(g_r.armed);

    /* SharedLimiterPreservesOtherRequestsOnRelease */
    roll_setup();
    ce_spark_lim_init(&soft, 0);
    ce_spark_lim_init(&hard, 1);
    step(3500.0f, 30.0f, 1);
    step(3750.0f, 30.0f, 1);
    ce_spark_skip_update(&soft, &hard, 1, 0.15f, 0.2f, 10.0f, 0.0f, 0.0f, ce_roll_spark_skip(&g_r));
    FNEAR(hard.target_skip_ratio, 0.8f, 0.001f);
    FNEAR(soft.target_skip_ratio, 0.15f, 0.001f);
    step(4000.0f, 30.0f, 1);
    ce_spark_skip_update(&soft, &hard, 1, 0.15f, 0.2f, 10.0f, 0.0f, 0.0f, ce_roll_spark_skip(&g_r));
    FNEAR(hard.target_skip_ratio, 1.3f, 0.001f);
    for (i = 0; i < 20; i++) {
        TRUE_(ce_spark_lim_skip(&hard));
    }
    step(4000.0f, 30.0f, 0);
    ce_spark_skip_update(&soft, &hard, 1, 0.15f, 0.2f, 10.0f, 0.0f, 0.0f, ce_roll_spark_skip(&g_r));
    FNEAR(hard.target_skip_ratio, 0.3f, 0.001f);

    /* RunningFuelAndIgnitionCorrections: the fuel coefficient multiplies the mass, the
       retard is subtracted from the timing, and the ramp-out halves it after 0.5 s */
    roll_setup();
    step(3500.0f, 30.0f, 1);
    FNEAR(10.0f * ce_roll_fuel_coef(&g_r, &g_rc), 10.0f * 1.05f, 0.001f);
    FNEAR(25.0f - ce_roll_timing_retard(&g_r), 15.0f, 0.001f);
    step(3500.0f, 30.0f, 0);
    advance_s(0.5f);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3500.0f, 1, 30.0f, 0);
    FNEAR(10.0f * ce_roll_fuel_coef(&g_r, &g_rc), 10.0f, 0.001f);
    FNEAR(25.0f - ce_roll_timing_retard(&g_r), 20.0f, 0.001f);

    /* LuaResetReleasesHoldAndRampsOutTiming / LuaResetPreservesHardwareRequest */
    roll_setup();
    g_r.lua_state = 1;
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3500.0f, 1, 30.0f, 0);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 4000.0f, 1, 30.0f, 0);
    TRUE_(g_r.armed);
    FEQ(ce_roll_spark_skip(&g_r), 1.0f);
    ce_roll_lua_reset(&g_r);
    FALSE_(g_r.lua_state);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 4000.0f, 1, 30.0f, 0);
    {
        ce_spark_lim lsoft, lhard;
        ce_spark_lim_init(&lsoft, 0);
        ce_spark_lim_init(&lhard, 1);
        ce_spark_skip_update(&lsoft, &lhard, 1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, ce_roll_spark_skip(&g_r));
        FEQ(lhard.target_skip_ratio, 0.0f);        /* hardSparkLimiter.getTargetSkipRatio() */
    }
    FALSE_(g_r.active);
    FALSE_(g_r.armed);
    TRUE_(g_r.ramp_active);
    FEQ(ce_roll_fuel_coef(&g_r, &g_rc), 1.0f);
    FEQ(ce_roll_timing_retard(&g_r), 10.0f);
    advance_s(0.5f);
    ce_roll_lua_reset(&g_r);                    /* another reset must not restart the ramp */
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 4000.0f, 1, 30.0f, 0);
    FEQ(ce_roll_timing_retard(&g_r), 5.0f);
    advance_s(0.5f);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 4000.0f, 1, 30.0f, 0);
    FALSE_(g_r.ramp_active);
    FEQ(ce_roll_timing_retard(&g_r), 0.0f);
    roll_setup();
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3500.0f, 1, 30.0f, 1);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3750.0f, 1, 30.0f, 1);
    ce_roll_lua_reset(&g_r);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3750.0f, 1, 30.0f, 1);
    TRUE_(g_r.armed);
    FEQ(g_r.captured_rpm, 3500.0f);
    FEQ(ce_roll_spark_skip(&g_r), 0.5f);
    ce_roll_slow(&g_r, &g_rc, g_now, 1, 3750.0f, 1, 30.0f, 0);
    FALSE_(g_r.armed);
    TRUE_(g_r.ramp_active);
}

void test_fuel2(void)
{
    fx_inexact_begin();
    second_tables_tests();
    blend_tests();
    staged_tests();
    phase_tests();
    deadband_tests();
    stft_tests();
    lmon_tests();
    rolling_tests();
    /* The inputs the tune's storage or limits change (tests/fx_f2.c writes the old float structs into the tune); the list is exact. */
    {
        static const char *const lim[] = {
            "secondVeBlendBins",          /* setLinearCurve(0, 100, 1) = 14.29: stored in steps of 0.1 as 14.3 */
            "secondVeBlendValues",        /* the same curve, stored in steps of 0.5 as 14.5 */
            "injectorStagingTable",       /* limit 90 %: a 99 runs at 90 */
            "stft_cellCfgs1_maxAdd", "stft_cellCfgs1_maxRemove", "stft_cellCfgs2_maxAdd", "stft_cellCfgs2_maxRemove",
            "stft_cellCfgs3_maxAdd", "stft_cellCfgs3_maxRemove", "stft_cellCfgs4_maxAdd", "stft_cellCfgs4_maxRemove",
                                          /* limit 25 %: the old 25.5 runs at 25 */
            "stft_cellCfgs1_timeConstant", "stft_cellCfgs2_timeConstant", "stft_cellCfgs3_timeConstant",
            "stft_cellCfgs4_timeConstant" /* limit 0.1 s: a time constant of 0 (the old struct's zero in a test that never learns) runs at 0.1 */
        };
        (void)fx_inexact_check("test_fuel2: inexact fixture inputs", lim, (int)(sizeof(lim) / sizeof(lim[0])));
    }

}
