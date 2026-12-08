/* test_rfuel.c - the fuel models translated from rusEFI (ce_fuel.c), checked with
 * rusEFI's own unit tests (rusefi/rusefi 4185dc5, unit_tests/tests/...), translated
 * with their expected values and tolerances:
 *   test_engine_math.cpp            testEngineMath (charge temperature),
 *                                   ChargeTemperatureStartup.*
 *   ignition_injection/test_fuel_wall_wetting.cpp  testWallWettingEnrichmentMath,
 *                                   wallWettingTelemetryMass, wallWettingFlexFuelCompensation
 *                                   (the part without flex tables)
 *   ignition_injection/test_injector_model.cpp     nonLinearFordMode, nonlinearPolynomial
 *   ignition_injection/test_wot_enrichment.cpp     WotEnrichment.*, WotEnrichmentRegression.*
 *   ignition_injection/test_fuel_math.cpp          IdleVeTable, getCycleFuelMassTest (TPS
 *                                   multiplier)
 *   test_trip_odometer.cpp          TripOdometer.*
 * rusEFI's EPS4D is 1e-4, EPS3D 1e-3; ASSERT_FLOAT_EQ (4 ulps) is checked here as 1e-4
 * relative. The results' bits go into the digest. */
#include <string.h>
#include "t.h"
#include "ce_engine.h"
#include "ce_fmath.h"
#include "p_util.h"

#define BITS_OK (sizeof(float) == 4 && sizeof(p_u32) == 4)

static void mix_f(float f)
{
    p_u32 u = 0;
    if (BITS_OK) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static void fnear(float got, float want, float tol, const char *what, int line)
{
    mix_f(got);
    t_check(ce_fabs(got - want) <= tol, what, __FILE__, line);
}

/* ASSERT_FLOAT_EQ */
static void feq(float got, float want, const char *what, int line)
{
    mix_f(got);
    t_check(ce_fabs(got - want) <= 1e-4f * ce_fmax(1.0f, ce_fabs(want)), what, __FILE__, line);
}

#define FNEAR(got, want, tol) fnear((got), (want), (tol), #got, __LINE__)
#define FEQ(got, want)        feq((got), (want), #got, __LINE__)
#define EPS4D 1e-4f
#define EPS3D 1e-3f

static ce_cfg C;
static ce_engine E;

/* ---------------------------------------------------------------- charge temperature */

/* SpeedDensityBase::getAirmassImpl for TEST_ENGINE (2.0 L, 4 cylinders) */
static float airmass_impl(float ve, float map, float t_k)
{
    return ve * (2.0f * map / (0.28705f * t_k)) / 4.0f;
}

static void tcharge_math(void)
{
    float coef, air, flow;

    ce_cfg_defaults(&C);                 /* rusEFI's defaults: 0.25 0.25 0.25 0.9 */
    C.tchg_mode = CE_TCHG_RPM_TPS;
    /* misc.testEngineMath: CLT 300, IAT 350 */
    FEQ(ce_fx_tcharge(&C, 1, 300.0f, 1, 350.0f, 1000.0f, 0.0f, 0.0f, &coef), 312.5f);
    FEQ(ce_fx_tcharge(&C, 1, 300.0f, 1, 350.0f, 1000.0f, 50.0f, 0.0f, &coef), 313.5833f);
    FEQ(ce_fx_tcharge(&C, 1, 300.0f, 1, 350.0f, 1000.0f, 100.0f, 0.0f, &coef), 314.6667f);
    FEQ(ce_fx_tcharge(&C, 1, 300.0f, 1, 350.0f, 4000.0f, 0.0f, 0.0f, &coef), 312.5f);
    FEQ(ce_fx_tcharge(&C, 1, 300.0f, 1, 350.0f, 4000.0f, 50.0f, 0.0f, &coef), 320.0833f);
    FEQ(ce_fx_tcharge(&C, 1, 300.0f, 1, 350.0f, 4000.0f, 100.0f, 0.0f, &coef), 327.6667f);

    /* air interpolation: 0.098 .. 0.902 at 153.6 kg/h; CLT 90, IAT 20, 1000 rpm, with
       the air mass of VE 100 %, 100 kPa, 20 C (0.59418 g) */
    C.tchg_mode = CE_TCHG_AIR;
    air = airmass_impl(1.0f, 100.0f, 273.15f + 20.0f);
    FNEAR(air, 0.59418f, EPS4D);
    flow = air * 4.0f * 3600.0f / (360.0f * (1000.0f * 60.0f / 360.0f / 1000.0f) * 2.0f);
    /* rusEFI asserts 57.0099 +- 1e-3 on sd.tCharge, an int16 in 0.01 C that truncates:
       getTCharge itself gives 57.0143738 (measured with a probe linked into rusEFI's
       test binary, coefficient 0.471223205). Both are checked. */
    {
        float t = ce_fx_tcharge(&C, 1, 90.0f, 1, 20.0f, 1000.0f, 0.0f, flow, &coef);
        FNEAR(t, 57.0143738f, EPS4D);
        FNEAR(coef, 0.471223205f, 1e-6f);
        FNEAR((float)ce_f2i(t * 100.0f) / 100.0f, 57.0099f, EPS3D);
    }

    /* sensor failures (getTCharge) */
    C.tchg_mode = CE_TCHG_RPM_TPS;
    FEQ(ce_fx_tcharge(&C, 0, 90.0f, 0, 30.0f, 1000.0f, 0.0f, 0.0f, &coef), 0.0f);
    FEQ(ce_fx_tcharge(&C, 0, 90.0f, 1, 30.0f, 1000.0f, 0.0f, 0.0f, &coef), 30.0f);
    FEQ(ce_fx_tcharge(&C, 1, 90.0f, 0, 30.0f, 1000.0f, 0.0f, 0.0f, &coef), 67.5f);

    /* table mode: the coefficient from the air-flow curve */
    C.tchg_mode = CE_TCHG_TABLE;
    FEQ(ce_fx_tcharge_coef(&C, 1000.0f, 0.0f, 37.5f), 0.295f);   /* halfway, 0.23 .. 0.36 */
    FEQ(ce_fx_tcharge_coef(&C, 1000.0f, 0.0f, 500.0f), 0.90f);    /* clamped at the end */
}

/* the ChargeTemperatureStartup fixture: RPM+TPS mode, 0.25 at idle, 1 C/s up, 12.5 C/s down */
static void ts_setup(void)
{
    ce_cfg_defaults(&C);
    C.tchg_mode = CE_TCHG_RPM_TPS;
    ce_engine_init(&E, &C);
    E.rpm = 1000u;
    E.tps10 = 0;
    E.map10 = 1000;
    E.clt10 = 900;
    E.iat10 = 300;
    E.status = 0;
}

static void ts_step(p_u32 dt_ms, int clt_ok, int iat_ok)
{
    E.status = (clt_ok ? 0u : CE_ST_CLT_FAIL) | (iat_ok ? 0u : CE_ST_IAT_FAIL);
    ce_fx_tcharge_update(&E, dt_ms);
}

static void tcharge_startup(void)
{
    /* ValidSensorsOnFirstUpdateBypassRateLimit */
    ts_setup();
    ts_step(100u, 1, 1);
    FEQ(E.fx.tchg, 75.0f);
    EQ(E.fx.tchg10, 750);
    E.clt10 = 1000;
    ts_step(1000u, 1, 1);
    FEQ(E.fx.tchg, 76.0f);

    /* MissingInitialReadingsInitializeFromHotSensors */
    ts_setup();
    ts_step(100u, 0, 0);
    FEQ(E.fx.tchg, 0.0f);
    ts_step(100u, 1, 1);
    FEQ(E.fx.tchg, 75.0f);
    ts_step(1000u, 1, 1);
    FEQ(E.fx.tchg, 75.0f);

    /* CoolantArrivesBeforeIntakeTemperature */
    ts_setup();
    ts_step(100u, 1, 0);
    FEQ(E.fx.tchg, 67.5f);               /* IAT fallback 0 C */
    E.clt10 = 1000;
    ts_step(1000u, 1, 0);
    FEQ(E.fx.tchg, 68.5f);
    ts_step(100u, 1, 1);
    FEQ(E.fx.tchg, 82.5f);

    /* IntakeTemperatureArrivesBeforeCoolant */
    ts_setup();
    ts_step(100u, 0, 1);
    FEQ(E.fx.tchg, 30.0f);
    E.iat10 = 400;
    ts_step(1000u, 0, 1);
    FEQ(E.fx.tchg, 31.0f);
    E.clt10 = 900;
    ts_step(100u, 1, 1);
    FEQ(E.fx.tchg, 77.5f);

    /* ValidZeroDegreesStillInitializesRateLimiter */
    ts_setup();
    E.clt10 = 0;
    E.iat10 = 0;
    ts_step(100u, 1, 1);
    FEQ(E.fx.tchg, 0.0f);
    E.clt10 = 900;
    E.iat10 = 300;
    ts_step(1000u, 1, 1);
    FEQ(E.fx.tchg, 1.0f);

    /* LaterSensorLossAndRecoveryKeepRateLimits */
    ts_setup();
    ts_step(100u, 1, 1);
    FEQ(E.fx.tchg, 75.0f);
    ts_step(1000u, 0, 0);
    FEQ(E.fx.tchg, 62.5f);
    ts_step(1000u, 1, 1);
    FEQ(E.fx.tchg, 63.5f);
    EQ(E.fx.tchg10, 635);

    /* cefi: off is the intake air temperature, untouched */
    C.tchg_mode = CE_TCHG_OFF;
    ts_step(10u, 1, 1);
    EQ(E.fx.tchg10, 300);
}

/* ---------------------------------------------------------------- wall wetting */

static void wall(void)
{
    ce_wall w;
    int i;

    /* testWallWettingEnrichmentMath: half the film stays, a quarter of the fuel lands */
    ce_fx_wall_reset(&w);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 1.0f), 1.3333f, EPS4D);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 1.0f), 1.1111f, EPS4D);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 1.0f), 1.0370f, EPS4D);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 1.0f), 1.0123f, EPS4D);
    for (i = 0; i < 50; i++)
        (void)ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 1.0f);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 1.0f), 1.0f, EPS4D);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 0.5f), 0.3333f, EPS4D);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 0.5f), 0.4444f, EPS4D);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 0.5f), 0.4815f, EPS4D);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 0.5f), 0.4938f, EPS4D);
    for (i = 0; i < 50; i++)
        (void)ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 0.5f);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 0.5f), 0.5f, EPS4D);

    /* wallWettingTelemetryMass (the model part; grams) */
    ce_fx_wall_reset(&w);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 0.012f), 0.016f, 1e-7f);
    FNEAR(w.film, 0.004f, 1e-7f);
    FNEAR(w.corr, 0.004f, 1e-7f);
    /* evaporation supplies more than asked: inject nothing, the correction is negative */
    FEQ(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 0.001f), 0.0f);
    FNEAR(w.film, 0.002f, 1e-7f);
    FNEAR(w.corr, -0.001f, 1e-7f);
    ce_fx_wall_reset(&w);
    FNEAR(ce_fx_wall_adjust(&w, 1, 0.5f, 0.25f, 0.000012f), 0.000016f, 1e-10f);
    /* disabled: the fuel passes through and the film stays */
    FEQ(ce_fx_wall_adjust(&w, 0, 0.5f, 0.25f, 0.5f), 0.5f);
    FNEAR(w.film, 0.000004f, 1e-10f);

    /* wallWettingFlexFuelCompensation, without flex tables (cefi has none): the basic
       model's tau and beta pass through */
    ce_cfg_defaults(&C);
    C.ww_tau = 40;
    C.ww_beta = 30;
    FNEAR(ce_fx_wall_tau(&C, 1, 20.0f, 1, 50.0f), 0.4f, EPS4D);
    FNEAR(ce_fx_wall_beta(&C, 1, 20.0f, 1, 50.0f), 0.3f, EPS4D);

    /* the advanced model with rusEFI's default tables: 20 C (between 0 and 20 C bins:
       exactly the 20 C one) and 40 kPa */
    C.ww_complex = 1;
    FNEAR(ce_fx_wall_tau(&C, 1, 20.0f, 1, 40.0f), 1.05f * 0.86f, EPS4D);
    FNEAR(ce_fx_wall_beta(&C, 1, 20.0f, 1, 40.0f), 0.46f * 0.79f, EPS4D);
    /* failed sensors: 90 C and 60 kPa */
    FNEAR(ce_fx_wall_tau(&C, 0, 20.0f, 0, 40.0f), (0.75f + 0.70f) / 2.0f * 0.95f, EPS4D);
    {
        float a = 0.0f, b = 0.0f;
        C.ww_complex = 0;
        /* onFastCallback: alpha = expf_taylor(-120 / (rpm tau)) */
        CHECK(ce_fx_wall_params(&C, 0, 1000.0f, 1, 80.0f, 1, 50.0f, &a, &b));
        FNEAR(a, ce_fx_expf_taylor(-0.3f), 1e-7f);
        FNEAR(a, 0.7408f, 2e-3f);        /* exp(-0.3), to the Taylor series' accuracy */
        FNEAR(b, 0.3f, EPS4D);
        CHECK(!ce_fx_wall_params(&C, 1, 1000.0f, 1, 80.0f, 1, 50.0f, &a, &b));   /* cranking */
        CHECK(!ce_fx_wall_params(&C, 0, 99.0f, 1, 80.0f, 1, 50.0f, &a, &b));     /* < 100 rpm */
        C.ww_beta = 0;
        CHECK(!ce_fx_wall_params(&C, 0, 1000.0f, 1, 80.0f, 1, 50.0f, &a, &b));   /* off */
        /* beta limited to alpha (underdamped at very low speed) */
        C.ww_beta = 100;
        C.ww_tau = 10;
        CHECK(ce_fx_wall_params(&C, 0, 150.0f, 1, 80.0f, 1, 50.0f, &a, &b));
        FEQ(a, 0.818f);                  /* expf_taylor's floor below -2 */
        FEQ(b, a);
    }
}

/* ---------------------------------------------------------------- injector */

static void injector(void)
{
    static const float want[21] = {
        0.344f, 0.625f, 0.906f, 1.187f, 1.467f, 1.748f, 2.029f, 2.350f, 2.685f, 3.021f, 3.357f,
        3.693f, 4.028f, 4.364f, 4.700f, 5.035f, 5.371f, 5.707f, 6.042f, 6.378f, 6.714f
    };
    float k[8];
    int i;

    /* nonLinearFordMode: 2005 F150 injectors */
    for (i = 0; i <= 20; i++)
        FNEAR(ce_fx_inj_ford(0.001f * (float)i, 2.979f, 3.562f, 0.00627f), want[i], 1e-3f);

    /* nonlinearPolynomial: coefficients 1..8, below 10 ms */
    for (i = 0; i < 8; i++)
        k[i] = (float)(i + 1);
    FNEAR(ce_fx_inj_poly(k, 10.0f, -3.0f), -3.0f + -13532.0f, EPS4D);
    FNEAR(ce_fx_inj_poly(k, 10.0f, -2.0f), -2.0f + -711.0f, EPS4D);
    FNEAR(ce_fx_inj_poly(k, 10.0f, -1.0f), -1.0f + -4.0f, EPS4D);
    FNEAR(ce_fx_inj_poly(k, 10.0f, 0.0f), 0.0f + 1.0f, EPS4D);
    FNEAR(ce_fx_inj_poly(k, 10.0f, 1.0f), 1.0f + 36.0f, EPS4D);
    FNEAR(ce_fx_inj_poly(k, 10.0f, 2.0f), 2.0f + 1793.0f, EPS4D);
    FNEAR(ce_fx_inj_poly(k, 10.0f, 3.0f), 3.0f + 24604.0f, EPS4D);
    CHECK(ce_fabs(ce_fx_inj_poly(k, 10.0f, 9.9f) - 9.9f) > 1.0f);
    FEQ(ce_fx_inj_poly(k, 10.0f, 10.1f), 10.1f);

    /* through the engine: a 0.1 ms adder below 2 ms, on the cfg's fixed point */
    ce_cfg_defaults(&C);
    ce_engine_init(&E, &C);
    EQ(ce_fx_pulse(&E, 1500u), 1500u);   /* off */
    C.inj_nl_mode = CE_INJNL_POLY;
    C.inj_nl_below = 2000;
    C.inj_poly0 = 1000;                  /* 0.1 ms */
    C.inj_poly1 = -500;                  /* -0.05 ms per ms */
    EQ(ce_fx_pulse(&E, 1500u), 1525u);   /* 1.5 + 0.1 - 0.075 */
    EQ(ce_fx_pulse(&E, 2500u), 2500u);   /* above the limit */
    EQ(ce_fx_pulse(&E, 0u), 0u);         /* no fuel, no pulse */
    /* Ford: the F150 numbers through the cfg (flow from cc/min and density) */
    C.inj_nl_mode = CE_INJNL_FORD;
    C.inj_flow = 400;
    C.fuel_density = 740;                /* 4.9333 g/s */
    C.inj_ford_slope = 5800;             /* 5.8 g/s below the break */
    C.inj_ford_bp = 5000;                /* 5 mg */
    /* 0.5 ms = 2.4667 mg: 2.4667 / 5.8 + (5 / 4.9333 - 5 / 5.8) ms */
    NEAR(ce_fx_pulse(&E, 500u), 577, 1);
    EQ(ce_fx_pulse(&E, 1500u), 1500u);   /* 7.4 mg: above the break, linear */
    t_mix_u32(ce_fx_pulse(&E, 500u));
}

/* ---------------------------------------------------------------- WOT enrichment */

static void wot_setup(void)
{
    int i;

    ce_cfg_defaults(&C);
    C.wot_on = 1;
    C.wot_tps = 900;
    for (i = 0; i < 8; i++) {
        /* time 30 i / 7 s, adder -0.1 x time (the fixture's setupWot) */
        C.wot_time[i] = (p_s16)ce_muldiv(300L, (p_s32)i, 7L);
        C.wot_afr[i] = (p_s16)(-C.wot_time[i]);
    }
    ce_engine_init(&E, &C);
    E.ms = 1000u;
}

static p_s32 wot_step(p_s32 tps10, p_u32 rpm)
{
    E.tps10 = tps10;
    E.rpm = rpm;
    E.next.cranking = rpm > 0u && rpm < (p_u32)C.crank_rpm;
    E.status = 0;
    return ce_fx_wot_lambda(&E, 1000L, 1500L);
}

static void wot(void)
{
    int i;

    /* InterpolatesElapsedTimeAndCapsAtThirtySeconds */
    wot_setup();
    (void)wot_step(500L, 3000u);
    (void)wot_step(950L, 3000u);
    CHECK(E.fx.wot_active);
    FEQ(E.fx.wot_time, 0.0f);
    E.ms += 15000u;
    (void)wot_step(950L, 3000u);
    FNEAR(E.fx.wot_afr, -1.5f, 0.001f);
    E.ms += 30000u;
    (void)wot_step(950L, 3000u);
    FEQ(E.fx.wot_time, 30.0f);
    FEQ(E.fx.wot_afr, -3.0f);

    /* ThrottleLiftResetsAndSeparateBurstsRestart */
    wot_setup();
    (void)wot_step(500L, 3000u);
    (void)wot_step(950L, 3000u);
    E.ms += 10000u;
    (void)wot_step(950L, 3000u);
    FNEAR(E.fx.wot_afr, -1.0f, 0.001f);
    (void)wot_step(500L, 3000u);
    CHECK(!E.fx.wot_active);
    FEQ(E.fx.wot_afr, 0.0f);
    FEQ(E.fx.wot_time, 0.0f);
    E.ms += 10000u;
    (void)wot_step(500L, 3000u);
    (void)wot_step(950L, 3000u);
    E.ms += 2000u;
    (void)wot_step(950L, 3000u);
    FNEAR(E.fx.wot_afr, -0.2f, 0.001f);

    /* UsesStateMachineWotThresholdAndRunningState: above 90 %, running */
    wot_setup();
    for (i = 0; i < 8; i++)
        C.wot_afr[i] = -100;
    (void)wot_step(900L, 3000u);
    CHECK(!E.fx.wot_active);
    (void)wot_step(910L, 3000u);
    FEQ(E.fx.wot_afr, -1.0f);
    (void)wot_step(950L, 0u);            /* stopped */
    FEQ(E.fx.wot_afr, 0.0f);
    (void)wot_step(950L, 200u);          /* cranking */
    FEQ(E.fx.wot_afr, 0.0f);
    (void)wot_step(950L, 3000u);
    FEQ(E.fx.wot_afr, -1.0f);
    E.status = CE_ST_TPS_FAIL;           /* invalid throttle */
    (void)ce_fx_wot_lambda(&E, 1000L, 1500L);
    CHECK(!E.fx.wot_active);

    /* EitherEnableCanDisableCorrection (cefi has the one enable) */
    (void)wot_step(950L, 3000u);
    C.wot_on = 0;
    (void)wot_step(950L, 3000u);
    FEQ(E.fx.wot_afr, 0.0f);
    C.wot_on = 1;
    (void)wot_step(950L, 3000u);
    FEQ(E.fx.wot_afr, -1.0f);

    /* FuelMassAndPublishedTargetsUseAdjustedAfr: stoich 15, lambda 1, adder -2 ->
       AFR 13, lambda 13/15 (fuel 15/13 of the base) */
    for (i = 0; i < 8; i++)
        C.wot_afr[i] = -200;
    EQ(wot_step(500L, 3000u), 1000);
    EQ(wot_step(950L, 3000u), 867);
    /* ethanol 50 %: stoich 12.5 (15 blended to 10), AFR 10.5 */
    EQ(ce_fx_wot_lambda(&E, 1000L, 1250L), 840);
    /* PositiveAfrAdderLeansMixture */
    for (i = 0; i < 8; i++)
        C.wot_afr[i] = 200;
    EQ(wot_step(950L, 3000u), 1133);     /* 17 / 15 */
    /* NonpositiveAdjustedAfrKeepsBaseTarget: stoich 10, adder -10 */
    for (i = 0; i < 8; i++)
        C.wot_afr[i] = -1000;
    EQ(ce_fx_wot_lambda(&E, 1000L, 1000L), 1000);
    /* WotEntryExcludesTimeBeforeTheFirstWotSample */
    wot_setup();
    (void)wot_step(500L, 3000u);
    E.ms += 5000u;
    (void)wot_step(950L, 3000u);
    FEQ(E.fx.wot_time, 0.0f);
}

/* ---------------------------------------------------------------- idle VE, cranking TPS */

static void idle_ve(void)
{
    int i;

    /* FuelMath.IdleVeTable: main VE 50 %, idle table 40 %, threshold 10 % */
    ce_cfg_defaults(&C);
    C.ve_idle_on = 1;
    C.idle_tps = 100;
    C.idle_taper = 0;
    for (i = 0; i < 16; i++)
        C.ve_idle[i] = 400;
    ce_engine_init(&E, &C);
    E.ms = 5000u;
    E.run_ms = 1000u;
    E.rpm = 1000u;
    E.idle_tgt = 900;
    E.tps10 = 0;
    E.rpm = 2000u;                       /* not idling (above target + window) */
    EQ(ce_fx_idle_ve(&E, 500L, 400L), 500);
    E.rpm = 1000u;
    EQ(ce_fx_idle_ve(&E, 500L, 400L), 400);
    E.tps10 = 20;
    EQ(ce_fx_idle_ve(&E, 500L, 400L), 400);
    E.tps10 = 50;
    EQ(ce_fx_idle_ve(&E, 500L, 400L), 400);
    E.tps10 = 60;
    EQ(ce_fx_idle_ve(&E, 500L, 400L), 420);
    E.tps10 = 80;
    EQ(ce_fx_idle_ve(&E, 500L, 400L), 460);
    E.tps10 = 100;
    EQ(ce_fx_idle_ve(&E, 500L, 400L), 500);
    E.tps10 = 50;
    C.ve_idle_on = 0;
    EQ(ce_fx_idle_ve(&E, 500L, 400L), 500);

    /* getCycleFuelMassTest: crankingTpsCoef 1..8 on bins 0..100 (precision 1): 35 %
       -> 3.428 (here on the cefi pulse) */
    C.crank_tps_on = 1;
    for (i = 0; i < 8; i++) {
        static const p_s16 bins[8] = { 0, 140, 290, 430, 570, 710, 860, 1000 };
        C.crank_tps_bins[i] = bins[i];
        C.crank_tps[i] = (p_s16)(100 * (i + 1));
    }
    E.tps10 = 350;
    NEAR(ce_fx_crank_tps(&E, 10000L), 34286, 1);
    E.status = CE_ST_TPS_FAIL;           /* failed TPS: 1 */
    EQ(ce_fx_crank_tps(&E, 10000L), 10000);
    E.status = 0;
    C.crank_tps_on = 0;
    EQ(ce_fx_crank_tps(&E, 10000L), 10000);
}

/* ---------------------------------------------------------------- trip */

static void trip(void)
{
    ce_trip t;
    int i;

    /* TestLargePulses */
    ce_fx_trip_reset(&t);
    EQ(t.grams, 0);
    ce_fx_trip_fuel(&t, 100.0f);
    EQ(t.grams, 100);
    ce_fx_trip_fuel(&t, 100.0f);
    EQ(t.grams, 200);
    /* TestSmallPulses */
    ce_fx_trip_reset(&t);
    ce_fx_trip_fuel(&t, 0.6f);
    EQ(t.grams, 0);
    ce_fx_trip_fuel(&t, 0.6f);
    EQ(t.grams, 1);
    for (i = 0; i < 6; i++)
        ce_fx_trip_fuel(&t, 0.6f);
    EQ(t.grams, 4);
    ce_fx_trip_fuel(&t, 0.6f);
    EQ(t.grams, 5);
    /* distance and time: 36 km/h for 10 s = 100 m (the float remainder may leave it at
       99 with the last metre pending) */
    ce_fx_trip_reset(&t);
    for (i = 0; i < 1000; i++)
        ce_fx_trip_tick(&t, 10u, 36.0f, i < 500);
    NEAR(t.meters, 100, 1);
    EQ(t.ign_s, 10);
    EQ(t.run_s, 5);
    t_mix_u32(t.meters);
}

/* ---------------------------------------------------------------- through the engine */

/* the engine rig of test_feat.c: the slow loop every 10 ms, the crank faked */
typedef struct rig {
    ce_cfg c;
    ce_engine e;
    p_u16 adc[CE_NAN];
    p_u32 ms;
} rig;

static rig RA, RB;

static p_u16 counts(p_s32 mv, p_s32 div)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)div);
}

static void rig_init(rig *r)
{
    memset(r, 0, sizeof(*r));
    ce_cfg_defaults(&r->c);
    r->c.stft_delay = 0;
    r->c.ase_time = 0;
    r->adc[CE_AN_VBAT] = counts(14000, 5853);
    r->adc[CE_AN_VIGN] = counts(14000, 5853);
    r->adc[CE_AN_MAP] = counts(457, 1560);         /* 40 kPa */
    r->adc[CE_AN_CLT] = counts(523, 1560);         /* 80 C */
    r->adc[CE_AN_IAT] = counts(2198, 1560);        /* 20 C */
    r->adc[CE_AN_TPS] = counts(500, 1560);         /* closed */
}

static void rig_map(rig *r, p_s32 kpa10)
{
    r->adc[CE_AN_MAP] = counts(200L + ce_muldiv(kpa10, 4500L, 7000L), 1560);
}

static void rig_tps(rig *r, p_s32 pct10)
{
    r->adc[CE_AN_TPS] = counts(500L + ce_muldiv(pct10, 4000L, 1000L), 1560);
}

static void rig_run(rig *r, p_u32 rpm, p_u32 ms)
{
    p_u32 end = r->ms + ms;

    while (ce_time_before(r->ms, end)) {
        r->e.trig.rev_us = rpm ? ce_udiv_round((p_u64)60000000UL, (p_u64)rpm) : 0u;
        r->e.trig.sync = rpm ? CE_SYNC_FULL : CE_SYNC_NONE;
        if (rpm)
            r->e.trig.teeth++;
        ce_engine_slow(&r->e, r->ms, r->ms * 1000u + 7u, r->adc);
        r->e.q.n = 0;
        r->ms += 10u;
    }
}

/* two rigs, A with the defaults and B to be changed, run side by side */
static void pair(void)
{
    rig_init(&RA);
    rig_init(&RB);
}

static void pair_start(void)
{
    ce_engine_init(&RA.e, &RA.c);
    ce_engine_init(&RB.e, &RB.c);
}

static void pair_set(p_s32 kpa10, p_s32 tps10)
{
    rig_map(&RA, kpa10);
    rig_map(&RB, kpa10);
    rig_tps(&RA, tps10);
    rig_tps(&RB, tps10);
}

static void pair_run(p_u32 rpm, p_u32 ms)
{
    rig_run(&RA, rpm, ms);
    rig_run(&RB, rpm, ms);
}

static int same_fuel(void)
{
    const ce_targets *a = &RA.e.next, *b = &RB.e.next;
    return a->fuel_us == b->fuel_us && a->seq_us == b->seq_us && a->batch_us == b->batch_us
        && a->crank_us == b->crank_us && RA.e.ve10 == RB.e.ve10 && RA.e.lam1000 == RB.e.lam1000;
}

static p_u32 ld16(const unsigned char *b)
{
    return (p_u32)b[0] | ((p_u32)b[1] << 8);
}

/* every model configured but switched off: the fuel is the old fuel, bit for bit */
static void e_neutral(void)
{
    int i;

    pair();
    RB.c.tchg_mode = CE_TCHG_OFF;
    RB.c.iat_fuel_on = 0;
    for (i = 0; i < 8; i++) {
        RB.c.iat_fuel[i] = 1300;
        RB.c.wot_afr[i] = -300;
        RB.c.crank_tps[i] = 250;
    }
    RB.c.ww_tau = 0;                     /* wall wetting is off below 0.01 s or 0.01 */
    RB.c.ww_beta = 50;
    RB.c.inj_nl_mode = CE_INJNL_NONE;
    RB.c.inj_poly0 = 3000;
    RB.c.inj_nl_below = 5000;
    RB.c.wot_on = 0;
    RB.c.ve_idle_on = 0;
    for (i = 0; i < 16; i++)
        RB.c.ve_idle[i] = 1500;
    RB.c.crank_tps_on = 0;
    pair_start();
    pair_set(400L, 0L);
    pair_run(200u, 500u);                /* cranking */
    CHECK(RB.e.next.cranking);
    CHECK(same_fuel());
    pair_run(900u, 4000u);               /* idle */
    CHECK(same_fuel());
    pair_set(950L, 950L);                /* WOT */
    pair_run(4000u, 1000u);
    CHECK(same_fuel());
    pair_set(300L, 0L);                  /* overrun */
    pair_run(3000u, 3000u);
    CHECK(same_fuel());
    EQ(RB.e.fx.tchg10, RB.e.iat10);
    EQ(RB.e.fx.iat_corr10, 1000);
    t_mix_u32(RB.e.next.fuel_us);
}

static void e_tcharge(void)
{
    p_s32 t;

    pair();
    RB.c.tchg_mode = CE_TCHG_RPM_TPS;    /* rusEFI's corners, 0.25 0.25 0.25 0.9 */
    pair_start();
    pair_set(600L, 200L);
    pair_run(2000u, 1000u);
    /* 2000 rpm, 20 %: k = 0.25 + (0.38 - 0.25) 1500 / 7500 = 0.276; 80 + (20 - 80) k */
    FNEAR(RB.e.fx.tchg_coef, 0.276f, 1e-3f);
    NEAR(RB.e.fx.tchg10, 634, 2);
    EQ(RA.e.fx.tchg10, RA.e.iat10);
    /* the air mass goes with 1 / T */
    t = ce_muldiv((p_s32)RA.e.next.fuel_us, 2731L + RA.e.iat10, 2731L + RB.e.fx.tchg10);
    NEAR((p_s32)RB.e.next.fuel_us, t, 3);
    CHECK(RB.e.next.fuel_us < RA.e.next.fuel_us);
    /* the rate limit: the coolant cools at once, the estimate drops 12.5 C/s at most */
    t = RB.e.fx.tchg10;
    RB.adc[CE_AN_CLT] = counts(1500, 1560);
    rig_run(&RB, 2000u, 200u);
    CHECK(RB.e.fx.tchg10 < t && RB.e.fx.tchg10 >= t - 26);
    t_mix_u32((p_u32)RB.e.fx.tchg10);
    t_mix_u32(RB.e.next.fuel_us);
}

static void e_iat_fuel(void)
{
    int i;

    pair();
    RB.c.iat_fuel_on = 1;
    for (i = 0; i < 8; i++)
        RB.c.iat_fuel[i] = 1100;
    pair_start();
    pair_set(600L, 200L);
    pair_run(2000u, 500u);
    EQ(RB.e.fx.iat_corr10, 1100);
    NEAR((p_s32)RB.e.next.fuel_us, ce_muldiv((p_s32)RA.e.next.fuel_us, 1100L, 1000L), 1);
    t_mix_u32(RB.e.next.fuel_us);
}

static void e_wall(void)
{
    p_s32 a, b;
    int over = 0;
    p_u32 t;

    pair();
    RB.c.ww_tau = 50;                    /* 0.5 s */
    RB.c.ww_beta = 40;
    pair_start();
    pair_set(400L, 50L);
    pair_run(2000u, 3000u);
    /* steady state: the film gives back what it takes */
    CHECK(RB.e.fx.ww_on);
    CHECK(RB.e.fx.wall.film > 0.0f);
    NEAR((p_s32)RB.e.next.fuel_us, (p_s32)RA.e.next.fuel_us, 2);
    /* tip-in: extra fuel to wet the walls, decaying to the plain value */
    pair_set(900L, 600L);
    for (t = 0; t < 3000u; t += 10u) {
        pair_run(2000u, 10u);
        if (RB.e.next.fuel_us > RA.e.next.fuel_us + 50u)
            over++;
    }
    CHECK(over > 5);
    NEAR((p_s32)RB.e.next.fuel_us, (p_s32)RA.e.next.fuel_us, 3);
    /* tip-out: the film evaporates, less is injected */
    pair_set(300L, 50L);
    pair_run(2000u, 100u);
    a = (p_s32)RA.e.next.fuel_us;
    b = (p_s32)RB.e.next.fuel_us;
    CHECK(b < a);
    CHECK(RB.e.fx.wall.corr < 0.0f);
    t_mix_u32((p_u32)b);
    /* engine stop clears the film */
    rig_run(&RB, 0u, 100u);
    FEQ(RB.e.fx.wall.film, 0.0f);
}

static void e_injector(void)
{
    pair();
    RB.c.inj_nl_mode = CE_INJNL_POLY;
    RB.c.inj_nl_below = 3000;            /* 3 ms */
    RB.c.inj_poly0 = 2000;               /* +0.2 ms */
    pair_start();
    pair_set(300L, 0L);
    pair_run(1500u, 500u);
    CHECK(RA.e.next.fuel_us < 3000u);
    EQ(RB.e.next.fuel_us, RA.e.next.fuel_us);
    EQ(RB.e.next.seq_us, RA.e.next.seq_us + 200u);
    EQ(RB.e.next.batch_us, (RA.e.next.fuel_us + 1u) / 2u + 200u);
    EQ(RA.e.next.seq_us, RA.e.next.fuel_us);
    pair_set(1000L, 1000L);
    pair_run(5000u, 500u);
    CHECK(RA.e.next.fuel_us > 3000u);
    EQ(RB.e.next.seq_us, RA.e.next.seq_us);
    t_mix_u32(RB.e.next.batch_us);
}

static void e_wot(void)
{
    p_s32 lam;
    int i;

    pair();
    RB.c.wot_on = 1;
    for (i = 0; i < 8; i++)
        RB.c.wot_afr[i] = -147;          /* -1.47 AFR */
    pair_start();
    pair_set(950L, 500L);
    pair_run(4000u, 500u);
    CHECK(same_fuel());                  /* 50 %: not WOT */
    pair_set(950L, 950L);
    pair_run(4000u, 500u);
    CHECK(RB.e.fx.wot_active);
    lam = ce_muldiv(RA.e.lam1000, 1470L, 1000L) - 147L;
    NEAR(RB.e.lam1000, ce_muldiv(lam, 1000L, 1470L), 1);
    CHECK(RB.e.next.fuel_us > RA.e.next.fuel_us);
    t_mix_u32(RB.e.next.fuel_us);
}

static void e_idle_ve(void)
{
    int i;

    pair();
    RB.c.ve_idle_on = 1;
    for (i = 0; i < 16; i++)
        RB.c.ve_idle[i] = 700;
    pair_start();
    pair_set(350L, 0L);
    pair_run(200u, 300u);
    pair_run(900u, 5000u);               /* past idle_taper */
    EQ(RB.e.ve10, 700);
    CHECK(RA.e.ve10 != 700);
    NEAR((p_s32)RB.e.next.fuel_us, ce_muldiv((p_s32)RA.e.next.fuel_us, 700L, RA.e.ve10), 2);
    /* off idle: the main table */
    pair_set(350L, 200L);
    pair_run(2500u, 200u);
    EQ(RB.e.ve10, RA.e.ve10);
    t_mix_u32(RB.e.next.fuel_us);
}

static void e_crank_tps(void)
{
    int i;

    pair();
    RB.c.crank_tps_on = 1;
    for (i = 0; i < 8; i++)
        RB.c.crank_tps[i] = (p_s16)(i < 2 ? 150 : 100);   /* 1.5 near closed */
    pair_start();
    pair_set(1000L, 0L);
    pair_run(200u, 200u);
    CHECK(RB.e.next.cranking);
    NEAR((p_s32)RB.e.next.crank_us, ce_muldiv((p_s32)RA.e.next.crank_us, 150L, 100L), 2);
    t_mix_u32(RB.e.next.crank_us);
}

static void e_trip(void)
{
    unsigned char b[CE_OCH_SIZE];
    p_u32 g, rate;

    rig_init(&RA);
    ce_engine_init(&RA.e, &RA.c);
    rig_map(&RA, 500L);
    rig_tps(&RA, 100L);
    rig_run(&RA, 3000u, 60000u);
    ce_engine_och(&RA.e, b);
    EQ((p_s32)(p_s16)ld16(b + 100), RA.e.fx.tchg10);
    EQ(ld16(b + 102), 1000);
    rate = ld16(b + 110);                /* g/s x 100 */
    g = p_load_u32le(b + 112);
    CHECK(rate > 0u);
    NEAR((p_s32)g, (p_s32)(rate * 60u / 100u), 2);
    NEAR((p_s32)p_load_u32le(b + 120), 60, 1);   /* running (the first loop has no dt) */
    NEAR((p_s32)p_load_u32le(b + 124), 60, 1);   /* ignition on */
    EQ(RA.e.fx.trip.grams, g);
    t_mix(b + 100, 28);
}

/* ---------------------------------------------------------------- barometric correction */

/* BarometricCompensation.LoadAxisAndFuelMultiplierRemainIndependent: rusEFI's default
   axes, 1.0 at sea level and 1.1 at 80 % of an atmosphere */
static void baro(void)
{
    static const float kpa[4] = { 75.0f, 85.0f, 95.0f, 105.0f };
    static const float rpm[4] = { 650.0f, 800.0f, 3750.0f, 7000.0f };
    float t[16];
    int i;

    for (i = 0; i < 16; i++)
        t[i] = 1.0f;
    FEQ(ce_fx_baro_corr(t, kpa, rpm, 0.8f * 101.325f, 2000.0f), 1.0f);   /* DefaultTable... */
    for (i = 0; i < 16; i++)
        t[i] = 1.0f + (101.325f - kpa[i / 4]) / (2.0f * 101.325f);
    FNEAR(ce_fx_baro_corr(t, kpa, rpm, 0.8f * 101.325f, 2000.0f), 1.1f, EPS4D);
    FNEAR(ce_fx_baro_corr(t, kpa, rpm, 101.325f, 2000.0f), 1.0f, EPS4D);
    /* an invalid result: no correction */
    for (i = 0; i < 16; i++)
        t[i] = 0.005f;
    FEQ(ce_fx_baro_corr(t, kpa, rpm, 90.0f, 2000.0f), 1.0f);

    /* the defaults are neutral, the cfg's fixed point */
    ce_cfg_defaults(&C);
    ce_engine_init(&E, &C);
    E.baro10 = 810;
    E.rpm = 2000u;
    EQ(ce_fx_baro(&E), 1000);
    C.baro_corr_on = 1;
    EQ(ce_fx_baro(&E), 1000);
    for (i = 0; i < 16; i++)
        C.baro_corr[i] = (p_u16)(1000 + ce_muldiv((p_s32)(1013 - 10 * (int)C.baro_corr_kpa[i / 4]), 1000L, 2026L));
    NEAR(ce_fx_baro(&E), 1100, 1);
    EQ(E.fx.baro_corr10, ce_fx_baro(&E));
}

static void e_baro(void)
{
    int i;

    pair();
    RB.c.baro_corr_on = 1;
    for (i = 0; i < 16; i++)
        RB.c.baro_corr[i] = 1100;
    pair_start();
    pair_set(600L, 200L);
    pair_run(2000u, 500u);
    EQ(RB.e.fx.baro_corr10, 1100);
    NEAR((p_s32)RB.e.next.fuel_us, ce_muldiv((p_s32)RA.e.next.fuel_us, 1100L, 1000L), 1);
    t_mix_u32(RB.e.next.fuel_us);
}

void test_rfuel(void)
{
    tcharge_math();
    tcharge_startup();
    wall();
    injector();
    wot();
    idle_ve();
    trip();
    e_neutral();
    e_tcharge();
    e_iat_fuel();
    e_wall();
    e_injector();
    e_wot();
    e_idle_ve();
    e_crank_tps();
    e_trip();
    baro();
    e_baro();
}
