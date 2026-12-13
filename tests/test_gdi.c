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
 * HPFP.IntegratedSchedule and InjectorModel.getInjectionDurationWithHPFPManualCompensation.
 * The libraries read the tune in place (ce_p2_gdi.h, ce_p2_fuel2.h). The ported tests keep port-gdi's float settings structs
 * (tests/fx_gdi.h); the wrappers below write them into a tune before every library call, rounded to the stored type and
 * scale as rusEFI stores them (so 1.308 ms is the stored 1.31 here, and rusEFI's InjectorModel.Deadtime passes on its stored
 * table). The high pressure sensor is the sensor registry's (ce_sensp.c, tests/test_sens.c): the CAN and SENT registrations
 * of ce_gdi are tested at the end. */
#include <string.h>
#include "t.h"
#include "ce_gdi.h"
#include "ce_hpfp.h"
#include "ce_fmath.h"
#include "ce_cfg.h"
#include "ce_cfg2.h"
#include "ce_limp.h"
#include "ce_sensp.h"
#include "fx_gdi.h"

#define CE_CLEAR_GDI_COMMS CE_CLR_GDI_COMMS
#define CE_CLEAR_GDI_LIMITS CE_CLR_GDI_LIMITS

static ce_cfg T;                        /* the tune the libraries read: the factory tune with the fixtures written over it */
static int t_ready;

static ce_cfg *tune(void)
{
    if (!t_ready) {
        ce_cfg_defaults(&T);
        t_ready = 1;
    }
    return &T;
}

static const ce_cfg *gdi_tune(const ce_gdi_cfg *c)
{
    fx_gdi_sync(tune(), c);
    return &T;
}

static const ce_cfg *flow_tune(const ce_gdi_flow_cfg *f)
{
    fx_flow_sync(tune(), f);
    return &T;
}

/* the lag tables, the reference pressure and the absolute-pressure bit (the old functions took the last two as arguments) */
static const ce_cfg *lag_tune(const ce_gdi_lag_cfg *l, float ref_kpa, int abs_for_lag)
{
    fx_lag_sync(tune(), l);
    T.fuelReferencePressure = ref_kpa;
    CE_SETB(&T, useAbsolutePressureForLagTime, abs_for_lag ? 1 : 0);
    return &T;
}

#define ce_gdi_tx_tick(t, c, id, d) ce_gdi_tx_tick((t), gdi_tune(c), (id), (d))
#define ce_gdi_cut_reason(g, now, is, c, inj) ce_gdi_cut_reason((g), (now), (is), gdi_tune(c), (inj))
#define ce_gdi_mass_comp(f, ok, kpa, mass) ce_gdi_mass_comp(flow_tune(f), (ok), (kpa), (mass))
#define ce_gdi_flow_validate(f) ce_gdi_flow_validate(flow_tune(f))
#define ce_gdi_flow_lin_ms(f, ok, kpa, ref, mass) \
    (flow_tune(f), tune()->fuelReferencePressure = (ref), ce_gdi_flow_lin_ms(&T, (ok), (kpa), (mass)))
/* in test_deadtime: `c` is the lag fixture */
#define ce_gdi_lag_update(l, dok, dkpa, ref, abs, mok, mkpa) \
    ce_gdi_lag_update((l), lag_tune(&c, (ref), (abs)), (dok), (dkpa), (mok), (mkpa))
#define ce_gdi_deadtime_ms(cf, l, ref, mok, mkpa, vok, v) \
    ce_gdi_deadtime_ms(lag_tune((cf), (ref), (cf)->abs_for_lag), (l), (mok), (mkpa), (vok), (v))

#define FNEAR(g, w, tol) fnear((g), (w), (tol), __LINE__)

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

static void fnear(float got, float want, float tol, int line)
{
    t_check(fabsf_(got - want) <= tol, "float near", "tests/test_gdi.c", line);
}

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

    /* the defaults: 12 V (bin 4) on the 206.843 kPa row (stored 206.8 kPa, 1.31 ms: the table is stored at 0.01 ms), and the
       fallback voltage is 12 */
    ce_gdi_lag_defaults(&c);
    ce_gdi_lag_init(&l);
    ce_gdi_lag_update(&l, 1, 206.843f, 0.0f, 0, 0, 0.0f);
    FNEAR(ce_gdi_deadtime_ms(&c, &l, 0.0f, 0, 0.0f, 1, 12.0f), 1.308f, 0.003f);
    FNEAR(ce_gdi_deadtime_ms(&c, &l, 0.0f, 0, 0.0f, 0, 0.0f), 1.308f, 0.003f);
    mixf(ce_gdi_deadtime_ms(&c, &l, 0.0f, 0, 0.0f, 1, 12.5f));
    ce_gdi_lag_update(&l, 1, 600.0f, 0.0f, 0, 0, 0.0f);         /* clamped to the top row */
    FNEAR(ce_gdi_deadtime_ms(&c, &l, 0.0f, 0, 0.0f, 1, 12.0f), 0.99f, 1e-5f);

    /* InjectorModel.Deadtime (test_injector_model.cpp): the table as the tune stores it (0.01 ms): rusEFI passes on 1.19 and
       0.73 within EPS2D of 1.18 and 0.72 */
    {
        static const float vb[8] = { 6.0f, 8.0f, 10.0f, 11.0f, 12.0f, 13.0f, 14.0f, 15.0f };
        static const float row[8] = { 3.371f, 1.974f, 1.383f, 1.194f, 1.040f, 0.914f, 0.767f, 0.726f };
        int k;

        ce_gdi_lag_defaults(&c);
        c.press_kpa[0] = 300.0f;
        c.press_kpa[1] = 600.0f;
        for (k = 0; k < 8; k++) {
            c.batt_v[k] = vb[k];
            c.ms[0][k] = c.ms[1][k] = row[k];
        }
        ce_gdi_lag_init(&l);
        l.ref_kpa = 300.0f;                       /* dut.pressureCorrectionReference = 300 */
        l.updated = 1;
        FNEAR(ce_gdi_deadtime_ms(&c, &l, 300.0f, 0, 0.0f, 1, 11.0f), 1.18f, 0.01f);
        FNEAR(ce_gdi_deadtime_ms(&c, &l, 300.0f, 0, 0.0f, 1, 15.0f), 0.72f, 0.01f);
        FEQ(ce_gdi_deadtime_ms(&c, &l, 300.0f, 0, 0.0f, 1, 11.0f), 1.19f);
        FEQ(ce_gdi_deadtime_ms(&c, &l, 300.0f, 0, 0.0f, 1, 15.0f), 0.73f);
    }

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

/* the high pressure sensor: the registry's analog one is tested in test_sens.c; here the external module's CAN source (a
   stored sensor with a 1000 ms timeout) and the SENT GM source (a linear converter fed the average of the two signals) */
static void test_hpsens(void)
{
    ce_sreg r;
    ce_sens can;
    ce_sens gm;
    ce_cv_lin conv;
    ce_sres v;
    unsigned char nib[7];
    int stat, s0, s1;

    /* the CAN source: 1000 ms timeout */
    ce_sreg_init(&r);
    ce_gdi_hp_can_init(&can);
    CHECK(ce_sens_register(&r, &can));
    CHECK(ce_sensor_has(&r, CE_ST_FuelPressureHigh));
    ce_sreg_time(&r, 100000u);
    ce_gdi_hp_can_post(&can, 10000.0f, 100000u);
    ce_sreg_time(&r, 1100000u);
    v = ce_sensor_get(&r, CE_ST_FuelPressureHigh);
    CHECK(v.ok);
    FEQ(v.v, 10000.0f);
    ce_sreg_time(&r, 1100001u);
    CHECK(!ce_sensor_get(&r, CE_ST_FuelPressureHigh).ok);
    CHECK(ce_sensor_get(&r, CE_ST_FuelPressureHigh).code == CE_SC_TIMEOUT);

    /* SENT GM: signals 200 = 100 kPa (1 bar), 283 = 1000 kPa; averaged */
    ce_sreg_init(&r);
    ce_sens_init_func(&gm, CE_ST_FuelPressureHigh, 50000u, 0);
    ce_gdi_hp_sent_conv(&conv);
    ce_sens_set_conv(&gm, &conv.base);
    CHECK(ce_sens_register(&r, &gm));
    ce_sens_post_raw(&gm, ((float)200 + (float)200) / 2.0f, 10u);
    v = ce_sensor_get(&r, CE_ST_FuelPressureHigh);
    CHECK(v.ok);
    FEQ(v.v, 100.0f);
    ce_sens_post_raw(&gm, ((float)282 + (float)284) / 2.0f, 20u);
    FEQ(ce_sensor_get(&r, CE_ST_FuelPressureHigh).v, 1000.0f);
    mixf(ce_sensor_get(&r, CE_ST_FuelPressureHigh).v);
    ce_sens_post_raw(&gm, ((float)241 + (float)242) / 2.0f, 30u);       /* 241.5: (241.5 - 200) * 10.843 + 100 */
    v = ce_sensor_get(&r, CE_ST_FuelPressureHigh);
    CHECK(v.ok && v.v > 549.5f && v.v < 550.5f);
    mixf(v.v);
    ce_sens_post_raw(&gm, 0.0f, 40u);                                    /* far below the range */
    CHECK(!ce_sensor_get(&r, CE_ST_FuelPressureHigh).ok);

    /* the nibbles of a GM message: status, sig0 MSB first, sig1 LSB first */
    nib[0] = 0x3;
    nib[1] = 0x0; nib[2] = 0xC; nib[3] = 0x8;              /* sig0 = 0x0C8 = 200 */
    nib[4] = 0xB; nib[5] = 0x1; nib[6] = 0x0;              /* sig1 = 0x01B (LSB nibble first) */
    ce_gdi_gm_read(nib, &stat, &s0, &s1);
    EQ(stat, 3);
    EQ(s0, 200);
    EQ(s1, 0x1B);
    nib[4] = 0x8; nib[5] = 0xC; nib[6] = 0x0;              /* sig1 = 0x0C8 */
    ce_gdi_gm_read(nib, &stat, &s0, &s1);
    EQ(s1, 200);
    /* gm_GetPressure: 0.001 atm; the sensors' 1 atm readings (198, 202) give 1 atm */
    EQ(ce_gdi_gm_pressure(198, 202), 1000L);
    EQ(ce_gdi_gm_pressure(282, 283), 9250L);
    EQ(ce_gdi_gm_pressure(2200, 2200), 201000L);   /* 12-bit signals: 32-bit arithmetic */
}

/* the tune's gdi and fuel2 fields carry port-gdi's defaults (the reference pressure and the modes aside), byte for byte */
static void test_defaults(void)
{
    static ce_cfg D, F;
    static unsigned char pd[CE_PAGE2_SIZE], pf[CE_PAGE2_SIZE];
    ce_gdi_cfg g;
    ce_gdi_flow_cfg f;
    ce_gdi_lag_cfg l;
    int i, j, diff = 0;

    ce_cfg_defaults(&D);
    ce_cfg_defaults(&F);
    ce_gdi_defaults(&g);
    fx_gdi_sync(&F, &g);
    ce_gdi_flow_defaults(&f);
    fx_flow_sync(&F, &f);
    ce_gdi_lag_defaults(&l);
    fx_lag_sync(&F, &l);
    memset(pd, 0, sizeof(pd));
    memset(pf, 0, sizeof(pf));
    ce_cfg2_encode(&D, pd);
    ce_cfg2_encode(&F, pf);
    for (j = 0; j < CE_P2_NAREAS; j++) {
        int lo, hi;

        if (strcmp(ce_p2_areas[j].id, "gdi") != 0 && strcmp(ce_p2_areas[j].id, "fuel2") != 0)
            continue;
        lo = ce_p2_areas[j].off;
        hi = lo + ce_p2_areas[j].size;
        for (i = lo; i < hi; i++)
            if (pd[i] != pf[i]) {
                diff++;
                printf("default differs: %s byte %d: tune %d, fixture %d\n", ce_p2_areas[j].id, i, pd[i], pf[i]);
            }
    }
    CHECK(diff == 0);
    /* the factory tune's reference pressure is rusEFI's 300 kPa, compensation off */
    FEQ(D.fuelReferencePressure, 300.0f);
    EQ(D.injectorCompensationMode, 0);
    EQ(D.fuelPressureSensorMode, 0);
    CHECK(ce_cfg_check(&D) == 0);
    /* the pt2001 view of the mc33_* fields: milliamps to amps, the pump's currents from the 0.1 A fields */
    {
        ce_pt2001_cfg p;

        ce_gdi_pt2001_cfg(&D, &p);
        FEQ(p.boost_voltage, 65.0f);
        FEQ(p.boost_current, 13.0f);
        FEQ(p.peak_current, 9.4f);
        FEQ(p.hold_current, 3.7f);
        FEQ(p.pump_peak_current, 5.0f);
        FEQ(p.pump_hold_current, 3.0f);
        EQ(p.t_hold_tot, 10000);
        EQ(p.pump_t_hold_tot, 10);
    }
}

void test_gdi(void)
{
    test_tx();
    test_rx();
    test_limp();
    test_flow();
    test_deadtime();
    test_hpsens();
    test_defaults();
}
