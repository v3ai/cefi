/* test_gdi.c - the GDI specifics: the external module's CAN frames, the two limp
 * reasons, the pressure dependent injector flow, and the high pressure sensor.
 *
 * The frames to the module are compared with what rusEFI's own Lua interpreter (ext/lua,
 * 32-bit integers and floats as rusEFI builds it) transmits when it runs rusEFI's
 * gdi4-communication.lua with the same calibrations: the expected bytes below are that
 * output (tests/ref/lua_driver.c).
 * limp.gdiFuelCut is rusEFI's unit_tests/tests/test_limp.cpp case; the injector model
 * cases are from unit_tests/tests/ignition_injection/test_injector_model.cpp
 * (InvalidFuelPressureUsesReferenceLinearizationDuration,
 * InvalidFuelPressureSkipsHPFPMassCorrection, RailPressureFixed, RailPressureSensed*,
 * InvalidFuelPressureUsesReferenceDeadtime, UnavailablePressureInterpolatesDeadtime-
 * AfterRepeatedUpdates, UnavailablePressureUsesReferenceBeforeStateUpdate; their numbers
 * were checked by running rusEFI's own test binary).
 * Not translated (they need the platform's scheduler and the whole injector model):
 * HPFP.IntegratedSchedule and InjectorModel.getInjectionDurationWithHPFPManualCompensation. */
#include <string.h>
#include "t.h"
#include "ce_gdi.h"
#include "ce_hpfp.h"
#include "ce_hpsens.h"
#include "ce_fmath.h"

/* a quiet NaN from its bits (no division by zero in the tests) */
static float nan_(void)
{
    float f = 0.0f;
    p_u32 u = 0x7FC00000UL;

    if (sizeof f == 4 && sizeof u == 4)
        memcpy(&f, &u, 4);
    return f;
}

static float fabsf_(float x)
{
    return ce_fabs(x);
}

static void feq(float got, float want, int line)
{
    float m = ce_fmax(fabsf_(got), fabsf_(want));
    float tol = m * 4.0f * 1.1920929e-7f;

    if (tol < 1e-30f)
        tol = 1e-30f;
    t_check(fabsf_(got - want) <= tol, "float", "tests/test_gdi.c", line);
}

#define FEQ(g, w) feq((g), (w), __LINE__)

static void mixf(float v)
{
    t_mix_u32((p_u32)ce_f2i_round(v * 1000.0f));
}

static int frame_is(const unsigned char *got, const unsigned char *want)
{
    return memcmp(got, want, 7) == 0;
}

static void test_tx(void)
{
    /* rusEFI's Lua, calibrations 65 13000 9400 3700 100 400 10 700 10 60 10000 5 3: 12 ticks */
    static const unsigned char a[5][7] = {
        { 0x78, 0x90, 0x01, 0xb3, 0x04, 0xbc, 0x02 },        /* bb31 */
        { 0x78, 0x0a, 0x00, 0x0a, 0x00, 0xd9, 0x01 },        /* bb32 */
        { 0x78, 0x3c, 0x00, 0x10, 0x27, 0x80, 0x02 },        /* bb33 */
        { 0x78, 0x80, 0x01, 0x20, 0xbb, 0x80, 0x02 },        /* bb34 */
        { 0x78, 0x41, 0x00, 0x80, 0x06, 0x64, 0x00 } };      /* bb30 */
    /* and 60 12345 9333 3777 120 380 14 650 13 55 9000 4.7 2.9 */
    static const unsigned char b[5][7] = {
        { 0x78, 0x7c, 0x01, 0xaa, 0x04, 0x8a, 0x02 },        /* bb31 */
        { 0x78, 0x0e, 0x00, 0x0d, 0x00, 0xe3, 0x01 },        /* bb32 */
        { 0x78, 0x37, 0x00, 0x28, 0x23, 0x59, 0x02 },        /* bb33 */
        { 0x78, 0x73, 0x01, 0x20, 0xbb, 0x59, 0x02 },        /* bb34 */
        { 0x78, 0x3c, 0x00, 0x2c, 0x06, 0x78, 0x00 } };      /* bb30 */
    static const p_u32 ids[5] = { 0xbb31UL, 0xbb32UL, 0xbb33UL, 0xbb34UL, 0xbb30UL };
    ce_gdi_cfg c;
    ce_gdi_tx tx;
    unsigned char d[7];
    p_u32 id;
    int i;

    ce_gdi_defaults(&c);
    CHECK(c.hvolt == 65 && c.hpfp_i_peak > 4.99f && c.hpfp_i_peak < 5.01f);
    ce_gdi_tx_init(&tx);
    for (i = 0; i < 12; i++) {                 /* the script's first tick is kind 1 */
        ce_gdi_tx_tick(&tx, &c, &id, d);
        EQ(id, ids[i % 5]);
        CHECK(frame_is(d, a[i % 5]));
        t_mix(d, 7);
    }

    c.hvolt = 60;
    c.i_boost = 12345;
    c.i_peak = 9333;
    c.i_hold = 3777;
    c.t_min_boost = 120;
    c.t_max_boost = 380;
    c.t_peak_off = 14;
    c.t_peak_tot = 650;
    c.t_bypass = 13;
    c.t_hold_off = 55;
    c.t_hold_tot = 9000;
    c.hpfp_i_peak = 4.7f;
    c.hpfp_i_hold = 2.9f;
    ce_gdi_tx_init(&tx);
    for (i = 0; i < 6; i++) {
        ce_gdi_tx_tick(&tx, &c, &id, d);
        EQ(id, ids[i % 5]);
        CHECK(frame_is(d, b[i % 5]));
        t_mix(d, 7);
    }
}

static void test_rx(void)
{
    ce_gdi_status st;
    static const unsigned char c1[8] = { 65, 0, 0x80, 0x06, 100, 0, 0x90, 0x01 };
    static const unsigned char c2[8] = { 0xb3, 0x04, 0xbc, 0x02, 10, 0, 10, 0 };
    static const unsigned char c3[8] = { 0x80, 0x01, 60, 0, 0x10, 0x27, 0x80, 0x02 };
    static const unsigned char c4[8] = { 0x80, 0x01, 0, 0, 0, 0, 0, 0 };
    static const unsigned char ver[8] = { 20, 25, 11, 6, 0, 0, 0, 0 };
    unsigned char alive[8];
    unsigned char pr[8];
    ce_gdi_comms g;
    float kpa = 0.0f;

    ce_gdi_status_init(&st);
    CHECK(ce_gdi_status_rx(&st, 0xBB21UL, 1, c1));
    FEQ(st.boost_voltage, 65.0f);
    FEQ(st.boost_current, 13.0f);
    EQ(st.t_boost_min, 100);
    EQ(st.t_boost_max, 400);
    CHECK(ce_gdi_status_rx(&st, 0xBB22UL, 1, c2));
    FEQ(st.peak_current, 9.3984375f);          /* 0x04b3 / 128 */
    EQ(st.t_peak_duration, 0x02bc);
    EQ(st.t_peak_off, 10);
    EQ(st.t_bypass, 10);
    CHECK(ce_gdi_status_rx(&st, 0xBB23UL, 1, c3));
    FEQ(st.hold_current, 3.0f);
    EQ(st.t_hold_off, 60);
    EQ(st.t_hold_duration, 10000);
    FEQ(st.pump_peak_current, 5.0f);
    CHECK(ce_gdi_status_rx(&st, 0xBB24UL, 1, c4));
    FEQ(st.pump_hold_current, 3.0f);
    CHECK(ce_gdi_status_rx(&st, 0xBB25UL, 1, ver));
    EQ(st.fw_year, 2025);
    EQ(st.fw_month, 11);
    EQ(st.fw_day, 6);
    EQ(st.got, 31);
    CHECK(!ce_gdi_status_rx(&st, 0xBB26UL, 1, ver));       /* the pressure frame is not a status frame */
    CHECK(!ce_gdi_status_rx(&st, 0xBB20UL, 1, ver));
    CHECK(!ce_gdi_status_rx(&st, 0xBB21UL, 0, c1));

    /* the pressure frame: u16 * 10, last byte 0xDE */
    memset(pr, 0, sizeof pr);
    pr[0] = 0xE8;
    pr[1] = 0x03;                               /* 1000 */
    pr[7] = 0xDE;
    CHECK(ce_gdi_pressure_rx(0xBB26UL, 1, pr, &kpa));
    FEQ(kpa, 10000.0f);
    pr[7] = 0xDD;
    CHECK(!ce_gdi_pressure_rx(0xBB26UL, 1, pr, &kpa));
    pr[7] = 0xDE;
    CHECK(!ce_gdi_pressure_rx(0xBB27UL, 1, pr, &kpa));

    /* the alive frame resets the comms timer (can_rx.cpp) */
    memset(alive, 0, sizeof alive);
    alive[7] = CE_GDI4_MAGIC;
    ce_gdi_comms_init(&g);
    ce_gdi_comms_rx(&g, 5000, 0xBB20UL, 1, alive);
    EQ(g.last_ms, 5000);
    alive[7] = 0x66;
    ce_gdi_comms_rx(&g, 6000, 0xBB20UL, 1, alive);       /* wrong magic */
    EQ(g.last_ms, 5000);
    alive[7] = CE_GDI4_MAGIC;
    ce_gdi_comms_rx(&g, 6000, 0xBB21UL, 1, alive);       /* wrong id */
    EQ(g.last_ms, 5000);
}

static void test_limp(void)
{
    ce_gdi_cfg c;
    ce_gdi_comms g;

    /* TEST(limp, gdiFuelCut): mc33_t_hold_tot = 3.0, injection 1.8 passes, 3.1 cuts GdiLimits */
    ce_gdi_defaults(&c);
    c.t_hold_tot = 3;
    ce_gdi_comms_init(&g);
    EQ(ce_gdi_cut_reason(&g, 1000, 1, &c, 1.8f), 0);
    EQ(ce_gdi_cut_reason(&g, 1000, 1, &c, 3.1f), CE_CLEAR_GDI_LIMITS);
    EQ(CE_CLEAR_GDI_LIMITS, 21);
    /* not a GDI engine: nothing cuts */
    EQ(ce_gdi_cut_reason(&g, 1000, 0, &c, 3.1f), 0);
    /* the default 10000 (microseconds) is compared to the pulse in ms, as rusEFI does */
    ce_gdi_defaults(&c);
    EQ(ce_gdi_cut_reason(&g, 1000, 1, &c, 12.0f), 0);

    /* GdiComms: a GDI engine with the external module and no alive frame for over a second */
    c.external_module = 1;
    EQ(ce_gdi_cut_reason(&g, 900, 1, &c, 1.0f), CE_CLEAR_GDI_COMMS);   /* no frame seen since boot: rusEFI's Timer starts expired */
    EQ(ce_gdi_cut_reason(&g, 1001, 1, &c, 1.0f), CE_CLEAR_GDI_COMMS);
    EQ(CE_CLEAR_GDI_COMMS, 18);
    {
        unsigned char alive[8];

        memset(alive, 0, sizeof alive);
        alive[7] = CE_GDI4_MAGIC;
        ce_gdi_comms_rx(&g, 1100, 0xBB20UL, 1, alive);
    }
    EQ(ce_gdi_cut_reason(&g, 2100, 1, &c, 1.0f), 0);
    EQ(ce_gdi_cut_reason(&g, 2101, 1, &c, 1.0f), CE_CLEAR_GDI_COMMS);
    /* comms is checked before the limits, as in limp_manager.cpp */
    c.t_hold_tot = 3;
    EQ(ce_gdi_cut_reason(&g, 2101, 1, &c, 5.0f), CE_CLEAR_GDI_COMMS);
    /* no module configured, or not GDI: no comms cut */
    c.external_module = 0;
    EQ(ce_gdi_cut_reason(&g, 99999, 1, &c, 1.0f), 0);
    c.external_module = 1;
    EQ(ce_gdi_cut_reason(&g, 99999, 0, &c, 1.0f), 0);
}

static void test_flow(void)
{
    ce_gdi_flow_cfg f;
    int i, j;
    float out = 0.0f;

    ce_gdi_flow_defaults(&f);
    FEQ(f.mc[3][3], 1.0f);
    FEQ(f.mc_mass_mg[7], 500.0f);
    FEQ(f.mc_bar[7], 300.0f);

    /* InvalidFuelPressureSkipsHPFPMassCorrection: bins 10..100 bar and 10..20 mg, all
       0.5 but the last pressure row 2.0; 0.01 g at 100 bar (10000 kPa) */
    for (i = 0; i < CE_GDI_MC_SIZE; i++) {
        f.mc_bar[i] = 10.0f + (90.0f / 7.0f) * (float)i;
        f.mc_mass_mg[i] = 10.0f + (10.0f / 7.0f) * (float)i;
        for (j = 0; j < CE_GDI_MC_SIZE; j++)
            f.mc[i][j] = (i == CE_GDI_MC_SIZE - 1) ? 2.0f : 0.5f;
    }
    f.mc_bar[7] = 100.0f;
    f.mc_mass_mg[7] = 20.0f;
    FEQ(ce_gdi_mass_comp(&f, 1, 10000.0f, 0.01f), 2.0f);
    FEQ(ce_gdi_mass_comp(&f, 0, 10000.0f, 0.01f), 1.0f);     /* invalid pressure: no correction */
    mixf(ce_gdi_mass_comp(&f, 1, 5000.0f, 0.0125f));

    /* InvalidFuelPressureUsesReferenceLinearizationDuration: 2 x 2 table, bins 10 .. 100
       bar and 10 .. 20 mg, 0.5 ms, with the 100 bar row 3 ms */
    f.lin_rows = 2;
    f.lin_cols = 2;
    f.lin_bar[0] = 10.0f;
    f.lin_bar[1] = 100.0f;
    f.lin_mass_mg[0] = 10.0f;
    f.lin_mass_mg[1] = 20.0f;
    f.lin[0][0] = 0.5f;
    f.lin[0][1] = 0.5f;
    f.lin[1][0] = 3.0f;
    f.lin[1][1] = 3.0f;
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 10000.0f, 10000.0f, 0.01f), 3.0f);
    FEQ(ce_gdi_flow_lin_ms(&f, 0, 0.0f, 10000.0f, 0.01f), 3.0f);   /* the reference pressure */
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 1000.0f, 10000.0f, 0.01f), 0.5f);
    mixf(ce_gdi_flow_lin_ms(&f, 1, 5500.0f, 10000.0f, 0.015f));
    /* cefi: unusable table sizes are safe (no read outside the arrays) */
    f.lin_rows = 1;
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 5500.0f, 10000.0f, 0.015f), 0.0f);
    f.lin_rows = 0;
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 5500.0f, 10000.0f, 0.015f), 0.0f);
    f.lin_rows = -3;
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 5500.0f, 10000.0f, 0.015f), 0.0f);
    f.lin_rows = CE_GDI_LIN_MAX + 1;
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 5500.0f, 10000.0f, 0.015f), 0.0f);
    f.lin_rows = 2;
    f.lin_cols = 1;
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 5500.0f, 10000.0f, 0.015f), 0.0f);
    f.lin_cols = CE_GDI_LIN_MAX + 1;
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 5500.0f, 10000.0f, 0.015f), 0.0f);
    f.lin_cols = 2;
    /* getInjectionDuration: no mass (or NaN), no injection, whatever the table says */
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 10000.0f, 10000.0f, 0.0f), 0.0f);
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 10000.0f, 10000.0f, -0.01f), 0.0f);
    FEQ(ce_gdi_flow_lin_ms(&f, 1, 10000.0f, 10000.0f, nan_()), 0.0f);
    CHECK(ce_gdi_flow_validate(&f));
    f.mc_bar[3] = f.mc_bar[2];
    CHECK(!ce_gdi_flow_validate(&f));

    /* RailPressureFixed: reference 350 + baro 100 - MAP 75 = 375 kPa */
    FEQ(ce_gdi_diff_pressure_fixed(350.0f, 100.0f, 1, 75.0f), 375.0f);
    /* RailPressureSensedAbsolute / Gauge / Differential: MAP 50, baro 110 */
    CHECK(ce_gdi_diff_pressure(CE_FPM_ABSOLUTE, 1, 100.0f, 1, 50.0f, 110.0f, &out));
    FEQ(out, 100.0f - 50.0f);
    CHECK(ce_gdi_diff_pressure(CE_FPM_ABSOLUTE, 1, 200.0f, 1, 50.0f, 110.0f, &out));
    FEQ(out, 150.0f);
    CHECK(ce_gdi_diff_pressure(CE_FPM_ABSOLUTE, 1, 300.0f, 1, 50.0f, 110.0f, &out));
    FEQ(out, 300.0f - 50.0f);
    CHECK(ce_gdi_diff_pressure(CE_FPM_GAUGE, 1, 100.0f, 1, 50.0f, 110.0f, &out));
    FEQ(out, 100.0f + 110.0f - 50.0f);
    CHECK(ce_gdi_diff_pressure(CE_FPM_GAUGE, 1, 200.0f, 1, 50.0f, 110.0f, &out));
    FEQ(out, 200.0f + 110.0f - 50.0f);
    CHECK(ce_gdi_diff_pressure(CE_FPM_GAUGE, 1, 300.0f, 1, 50.0f, 110.0f, &out));
    FEQ(out, 300.0f + 110.0f - 50.0f);
    CHECK(ce_gdi_diff_pressure(CE_FPM_DIFFERENTIAL, 1, 100.0f, 0, 0.0f, 110.0f, &out));
    FEQ(out, 100.0f);
    CHECK(ce_gdi_diff_pressure(CE_FPM_DIFFERENTIAL, 1, 200.0f, 0, 0.0f, 110.0f, &out));
    FEQ(out, 200.0f);
    CHECK(ce_gdi_diff_pressure(CE_FPM_DIFFERENTIAL, 1, 300.0f, 0, 0.0f, 110.0f, &out));
    FEQ(out, 300.0f);
    CHECK(!ce_gdi_diff_pressure(CE_FPM_GAUGE, 1, 200.0f, 0, 0.0f, 110.0f, &out));   /* no MAP */
    CHECK(!ce_gdi_diff_pressure(CE_FPM_DIFFERENTIAL, 0, 0.0f, 1, 50.0f, 110.0f, &out));

    /* the flow ratio: sqrt(deltaP / reference); a failed sensor is 1 (FailedPressureSensor) */
    FEQ(ce_gdi_flow_ratio(0, 0.0f, 350.0f), 1.0f);
    FEQ(ce_gdi_flow_ratio(1, -5.0f, 350.0f), 1.0f);
    FEQ(ce_gdi_flow_ratio(1, 350.0f, 350.0f), 1.0f);
    out = ce_gdi_flow_ratio(1, 1400.0f, 350.0f);
    CHECK(fabsf_(out - 2.0f) < 1e-5f);
    mixf(out);
    FEQ(ce_gdi_flow_ratio(1, 1400.0f, 10.0f), 1.0f);        /* an impossible reference */
    /* cefi: NaN inputs give 1 (no correction), not a zero flow */
    FEQ(ce_gdi_flow_ratio(1, nan_(), 350.0f), 1.0f);
    FEQ(ce_gdi_flow_ratio(1, 350.0f, nan_()), 1.0f);

    /* the injector pressure proxy sensor */
    CHECK(ce_gdi_injector_pressure(1, 1, 7000.0f, 1, 300.0f, &out) && out > 6999.0f);
    CHECK(ce_gdi_injector_pressure(0, 1, 7000.0f, 1, 300.0f, &out) && out < 301.0f);
    CHECK(!ce_gdi_injector_pressure(1, 0, 0.0f, 1, 300.0f, &out));
}

static void lag_curve(float *a, int n, float from, float to)
{
    int i;

    for (i = 0; i < n; i++)
        a[i] = from + (to - from) * (float)i / (float)(n - 1);
}

/* the table of rusEFI's InjectorModel deadtime tests: every row i (pressure bin) is `base`
   + i, so the pressure row selects the value */
static void lag_rows(ce_gdi_lag_cfg *c, float base)
{
    int i, j;

    for (i = 0; i < CE_GDI_LAG_PRESS; i++)
        for (j = 0; j < CE_GDI_LAG_BATT; j++)
            c->ms[i][j] = base + (float)i;
}

static void test_deadtime(void)
{
    ce_gdi_lag_cfg c;
    ce_gdi_lag l;
    int i;

    /* the defaults: 12 V (bin 4) on the 206.843 kPa row, and the fallback voltage is 12 */
    ce_gdi_lag_defaults(&c);
    CHECK(ce_gdi_lag_validate(&c));
    ce_gdi_lag_init(&l);
    ce_gdi_lag_update(&l, 1, 206.843f, 0.0f, 0, 0, 0.0f);
    FEQ(ce_gdi_deadtime_ms(&c, &l, 0.0f, 0, 0.0f, 1, 12.0f), 1.308f);
    FEQ(ce_gdi_deadtime_ms(&c, &l, 0.0f, 0, 0.0f, 0, 0.0f), 1.308f);
    mixf(ce_gdi_deadtime_ms(&c, &l, 0.0f, 0, 0.0f, 1, 12.5f));
    ce_gdi_lag_update(&l, 1, 600.0f, 0.0f, 0, 0, 0.0f);         /* clamped to the top row */
    FEQ(ce_gdi_deadtime_ms(&c, &l, 0.0f, 0, 0.0f, 1, 12.0f), 0.992f);
    c.press_kpa[1] = c.press_kpa[0];
    CHECK(!ce_gdi_lag_validate(&c));
    c.press_kpa[1] = nan_();
    CHECK(!ce_gdi_lag_validate(&c));

    /* InvalidFuelPressureUsesReferenceDeadtime: reference 400 kPa, pressure bins 200 .. 400,
       table 1 ms with the 400 kPa row 2 ms, no battery reading (12 V) */
    ce_gdi_lag_defaults(&c);
    lag_curve(c.press_kpa, CE_GDI_LAG_PRESS, 200.0f, 400.0f);
    lag_rows(&c, 1.0f);
    for (i = 0; i < CE_GDI_LAG_BATT; i++)
        c.ms[0][i] = 1.0f;
    for (i = 0; i < CE_GDI_LAG_BATT; i++)
        c.ms[1][i] = 2.0f;
    ce_gdi_lag_init(&l);
    ce_gdi_lag_update(&l, 1, 200.0f, 400.0f, 0, 0, 0.0f);
    FEQ(ce_gdi_deadtime_ms(&c, &l, 400.0f, 0, 0.0f, 0, 0.0f), 1.0f);
    ce_gdi_lag_update(&l, 0, 0.0f, 400.0f, 0, 0, 0.0f);         /* the sensor failed */
    FEQ(ce_gdi_deadtime_ms(&c, &l, 400.0f, 0, 0.0f, 0, 0.0f), 2.0f);
    /* the legacy absolute lookup: the same plus MAP (100 kPa), bins 300 .. 500 */
    c.abs_for_lag = 1;
    lag_curve(c.press_kpa, CE_GDI_LAG_PRESS, 300.0f, 500.0f);
    ce_gdi_lag_update(&l, 1, 200.0f, 400.0f, 1, 1, 100.0f);
    FEQ(l.ref_kpa, 300.0f);
    FEQ(ce_gdi_deadtime_ms(&c, &l, 400.0f, 1, 100.0f, 0, 0.0f), 1.0f);
    ce_gdi_lag_update(&l, 0, 0.0f, 400.0f, 1, 1, 100.0f);
    FEQ(l.ref_kpa, 500.0f);
    FEQ(ce_gdi_deadtime_ms(&c, &l, 400.0f, 1, 100.0f, 0, 0.0f), 2.0f);
    /* no MAP: standard atmosphere */
    FEQ(ce_gdi_lag_ref(0, 0.0f, 400.0f, 1, 0, 0.0f), 400.0f + 101.325f);

    /* UnavailablePressureInterpolatesDeadtimeAfterRepeatedUpdates: reference 300, 14 V,
       battery bins 6 .. 16, pressure bins 200 / 400 with rows 1 / 2 ms */
    ce_gdi_lag_defaults(&c);
    lag_curve(c.batt_v, CE_GDI_LAG_BATT, 6.0f, 16.0f);
    lag_curve(c.press_kpa, CE_GDI_LAG_PRESS, 200.0f, 400.0f);
    lag_rows(&c, 1.0f);
    ce_gdi_lag_init(&l);
    ce_gdi_lag_update(&l, 1, 200.0f, 300.0f, 0, 0, 0.0f);
    FEQ(l.ref_kpa, 200.0f);
    FEQ(ce_gdi_deadtime_ms(&c, &l, 300.0f, 0, 0.0f, 1, 14.0f), 1.0f);
    for (i = 0; i < 3; i++) {
        /* ICM_None, no sensor, and an invalid sensor all arrive as diff_ok false */
        ce_gdi_lag_update(&l, 0, 0.0f, 300.0f, 0, 0, 0.0f);
        FEQ(l.ref_kpa, 300.0f);
        FEQ(ce_gdi_deadtime_ms(&c, &l, 300.0f, 0, 0.0f, 1, 14.0f), 1.5f);
    }

    /* UnavailablePressureUsesReferenceBeforeStateUpdate: before the first update the
       state is zero but the deadtime uses the reference (400, then 500 with MAP 100) */
    ce_gdi_lag_defaults(&c);
    lag_curve(c.press_kpa, CE_GDI_LAG_PRESS, 200.0f, 400.0f);
    lag_rows(&c, 1.0f);
    for (i = 0; i < CE_GDI_LAG_BATT; i++)
        c.ms[0][i] = 1.0f;
    for (i = 0; i < CE_GDI_LAG_BATT; i++)
        c.ms[1][i] = 2.0f;
    ce_gdi_lag_init(&l);
    FEQ(l.ref_kpa, 0.0f);
    FEQ(ce_gdi_deadtime_ms(&c, &l, 400.0f, 0, 0.0f, 0, 0.0f), 2.0f);
    ce_gdi_lag_update(&l, 0, 0.0f, 400.0f, 0, 0, 0.0f);
    FEQ(l.ref_kpa, 400.0f);
    FEQ(ce_gdi_deadtime_ms(&c, &l, 400.0f, 0, 0.0f, 0, 0.0f), 2.0f);
    c.abs_for_lag = 1;
    lag_curve(c.press_kpa, CE_GDI_LAG_PRESS, 300.0f, 500.0f);
    ce_gdi_lag_init(&l);
    FEQ(ce_gdi_deadtime_ms(&c, &l, 400.0f, 1, 100.0f, 0, 0.0f), 2.0f);
    ce_gdi_lag_update(&l, 0, 0.0f, 400.0f, 1, 1, 100.0f);
    FEQ(l.ref_kpa, 500.0f);
}

static void test_hpsens(void)
{
    ce_hpsens_cfg c;
    ce_hpsens s;
    float kpa = 0.0f;
    unsigned char nib[7];
    int stat, s0, s1;

    /* analog: 0.5 V = 0 kPa, 4.5 V = 20000 kPa */
    memset(&c, 0, sizeof c);
    c.source = CE_HPS_ANALOG;
    c.v1 = 0.5f;
    c.value1 = 0.0f;
    c.v2 = 4.5f;
    c.value2 = 20000.0f;
    ce_hpsens_init(&s, &c);
    EQ(ce_hpsens_get(&s, 0, &kpa), CE_HPS_TIMEOUT);        /* nothing posted yet */
    ce_hpsens_post(&s, 2.5f, 100);
    EQ(ce_hpsens_get(&s, 120, &kpa), CE_HPS_OK);
    FEQ(kpa, 10000.0f);
    mixf(kpa);
    EQ(ce_hpsens_get(&s, 150, &kpa), CE_HPS_OK);           /* exactly the 50 ms timeout */
    EQ(ce_hpsens_get(&s, 151, &kpa), CE_HPS_TIMEOUT);
    ce_hpsens_post(&s, 0.4f, 200);                         /* -500 kPa: below -5 */
    EQ(ce_hpsens_get(&s, 200, &kpa), CE_HPS_LOW);
    ce_hpsens_post(&s, 0.49f, 210);                        /* -50 kPa: still below */
    EQ(ce_hpsens_get(&s, 210, &kpa), CE_HPS_LOW);
    ce_hpsens_post(&s, 0.5001f, 220);                      /* about 0.5 kPa */
    EQ(ce_hpsens_get(&s, 220, &kpa), CE_HPS_OK);
    ce_hpsens_post(&s, 4.6f, 230);
    EQ(ce_hpsens_get(&s, 230, &kpa), CE_HPS_HIGH);
    /* a backwards sensor: high voltage = low pressure, the limit is the greater point */
    c.v1 = 0.5f;
    c.value1 = 20000.0f;
    c.v2 = 4.5f;
    c.value2 = 0.0f;
    ce_hpsens_init(&s, &c);
    ce_hpsens_post(&s, 2.5f, 0);
    EQ(ce_hpsens_get(&s, 10, &kpa), CE_HPS_OK);
    FEQ(kpa, 10000.0f);
    ce_hpsens_post(&s, 4.9f, 20);                          /* the voltage is high: reported HIGH */
    EQ(ce_hpsens_get(&s, 20, &kpa), CE_HPS_HIGH);
    ce_hpsens_post(&s, 0.1f, 20);
    EQ(ce_hpsens_get(&s, 20, &kpa), CE_HPS_LOW);

    /* none */
    c.source = CE_HPS_NONE;
    ce_hpsens_init(&s, &c);
    EQ(ce_hpsens_get(&s, 0, &kpa), CE_HPS_NOSENSOR);

    /* SENT GM: signals 200 = 100 kPa (1 bar), 283 = 1000 kPa; averaged */
    c.source = CE_HPS_SENT_GM;
    ce_hpsens_init(&s, &c);
    ce_hpsens_post_sent(&s, 200, 200, 10);
    EQ(ce_hpsens_get(&s, 10, &kpa), CE_HPS_OK);
    FEQ(kpa, 100.0f);
    ce_hpsens_post_sent(&s, 282, 284, 20);
    EQ(ce_hpsens_get(&s, 20, &kpa), CE_HPS_OK);
    FEQ(kpa, 1000.0f);
    mixf(kpa);
    ce_hpsens_post_sent(&s, 241, 242, 30);                 /* 241.5: (241.5 - 200) * 10.843 + 100 */
    EQ(ce_hpsens_get(&s, 30, &kpa), CE_HPS_OK);
    CHECK(kpa > 549.5f && kpa < 550.5f);
    mixf(kpa);
    ce_hpsens_post_sent(&s, 0, 0, 40);                     /* far below the range */
    EQ(ce_hpsens_get(&s, 40, &kpa), CE_HPS_LOW);

    /* the nibbles of a GM message: status, sig0 MSB first, sig1 LSB first */
    nib[0] = 0x3;
    nib[1] = 0x0; nib[2] = 0xC; nib[3] = 0x8;              /* sig0 = 0x0C8 = 200 */
    nib[4] = 0xB; nib[5] = 0x1; nib[6] = 0x0;              /* sig1 = 0x01B (LSB nibble first) */
    ce_hpsens_gm_read(nib, &stat, &s0, &s1);
    EQ(stat, 3);
    EQ(s0, 200);
    EQ(s1, 0x1B);
    nib[4] = 0x8; nib[5] = 0xC; nib[6] = 0x0;              /* sig1 = 0x0C8 */
    ce_hpsens_gm_read(nib, &stat, &s0, &s1);
    EQ(s1, 200);
    /* gm_GetPressure: 0.001 atm; the sensors' 1 atm readings (198, 202) give 1 atm */
    EQ(ce_hpsens_gm_pressure(198, 202), 1000L);
    EQ(ce_hpsens_gm_pressure(282, 283), 9250L);
    EQ(ce_hpsens_gm_pressure(2200, 2200), 201000L);   /* 12-bit signals: 32-bit arithmetic */

    /* the CAN source (the external module's pressure frame): 1000 ms timeout */
    c.source = CE_HPS_CAN;
    ce_hpsens_init(&s, &c);
    ce_hpsens_post_can(&s, 10000.0f, 100);
    EQ(ce_hpsens_get(&s, 1100, &kpa), CE_HPS_OK);
    EQ(ce_hpsens_get(&s, 1101, &kpa), CE_HPS_TIMEOUT);
}

void test_gdi(void)
{
    test_tx();
    test_rx();
    test_limp();
    test_flow();
    test_deadtime();
    test_hpsens();
}
