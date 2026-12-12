/* test_gear.c - gear detector (ce_gear) and CDM ion sense (ce_ion).
 * Translated from rusEFI's unit tests at 4185dc5: unit_tests/tests/test_gear_detector.cpp
 * (GearDetector.*, the output shaft converter case is in test_sens.c) and
 * unit_tests/tests/test_ion.cpp (ion.signalCounter); the expected numbers are rusEFI's,
 * confirmed by running rusEFI's own tests. The sensors a rusEFI test mocks are mocks of the
 * registry here, the StoredValueSensor ones are ce_sens stored sensors. */
#include <string.h>
#include "t.h"
#include "ce_fmath.h"
#include "ce_gear.h"
#include "ce_cfg.h"
#include "ce_ion.h"

#define XEQ(got, want) t_check(!((got) < (want)) && !((got) > (want)), #got, __FILE__, __LINE__)
/* EXPECT_NEAR(a, b, tol) */
#define NF(got, want, tol) t_check(ce_fabs((got) - (want)) <= (tol), #got, __FILE__, __LINE__)
/* EXPECT_NEAR_M3: 1e-3 */
#define NM3(got, want) NF(got, want, 0.001f)
/* EXPECT_FLOAT_EQ: within 4 ulp, approximated by a relative 1e-6 */
#define FEQ(got, want) t_check(ce_fabs((got) - (want)) <= 1e-6f * ce_fabs(want) + 1e-30f, #got, __FILE__, __LINE__)

#define T0 1000000u

static void mix_f(float f)
{
    p_u32 u = 0;

    if (sizeof(float) == 4 && sizeof(p_u32) == 4) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static float from_bits(p_u32 u)
{
    float f = 0.0f;

    if (sizeof(float) == 4 && sizeof(p_u32) == 4)
        memcpy(&f, &u, 4);
    return f;
}

static ce_sreg R;
static ce_cfg C;                                 /* the tune: rusEFI's defaults, then each test's changes */
static ce_gear G;
static p_u32 NOW;

/* a fresh engine: no gears, no mocks */
static void setup(void)
{
    int i;

    ce_sreg_init(&R);
    ce_sreg_time(&R, T0);
    NOW = T0;
    ce_cfg_defaults(&C);
    for (i = 0; i < CE_GEAR_MAX; i++)
        C.gearRatio[i] = 0;
    ce_gear_init(&G, &R);
}

static void gears(int n, const float *r)
{
    int i;

    C.totalGearsCount = (p_u8)n;
    for (i = 0; i < n; i++)
        C.gearRatio[i] = (p_u16)ce_f2i_round(r[i] * 100.0f);
}

static void slow(void)
{
    ce_gear_update(&G, &C, NOW, -1, -1);     /* a board without clutch switches */
}

static void mock(int type, float v)
{
    ce_sensor_mock(&R, type, v, 0);
}

static float ratio_for(float rev_per_km, float axle, float kph, float rpm)
{
    setup();
    C.driveWheelRevPerKm = rev_per_km;
    C.finalGearRatio = (p_u16)ce_f2i_round(axle * 100.0f);
    mock(CE_ST_VehicleSpeed, kph);
    mock(CE_ST_Rpm, rpm);
    slow();
    return G.ratio;
}

static void t_ratio(void)
{
    float r;

    /* ComputeGearRatio: real gears from a Volvo racecar */
    r = ratio_for(507.0f, 4.1f, 29.45f / 0.6214f, 5500.0f);   NM3(r, 3.35f); mix_f(r);
    r = ratio_for(507.0f, 4.1f, 49.57f / 0.6214f, 5500.0f);   NM3(r, 1.99f); mix_f(r);
    r = ratio_for(507.0f, 4.1f, 74.18f / 0.6214f, 5500.0f);   NM3(r, 1.33f); mix_f(r);
    r = ratio_for(507.0f, 4.1f, 98.65f / 0.6214f, 5500.0f);   NM3(r, 1.00f); mix_f(r);
    r = ratio_for(507.0f, 4.1f, 137.02f / 0.6214f, 5500.0f);  NM3(r, 0.72f); mix_f(r);
    /* idling, car stopped, check no div/0 */
    r = ratio_for(507.0f, 4.1f, 0.0f, 800.0f);
    XEQ(r, 0.0f);
}

static void t_rpm_in_gear(void)
{
    static const float g5[5] = {3.35f, 1.99f, 1.33f, 1.00f, 0.72f};

    /* GetRpmInGear */
    setup();
    C.driveWheelRevPerKm = 507.0f;
    C.finalGearRatio = 410;
    gears(5, g5);
    mock(CE_ST_VehicleSpeed, 29.45f / 0.6214f);
    NF(ce_gear_rpm_in_gear(&G, &C, 1), 5500.0f, 1.0f);
    mock(CE_ST_VehicleSpeed, 49.57f / 0.6214f);
    NF(ce_gear_rpm_in_gear(&G, &C, 2), 5500.0f, 1.0f);
    mock(CE_ST_VehicleSpeed, 74.18f / 0.6214f);
    NF(ce_gear_rpm_in_gear(&G, &C, 3), 5500.0f, 1.0f);
    mock(CE_ST_VehicleSpeed, 98.65f / 0.6214f);
    NF(ce_gear_rpm_in_gear(&G, &C, 4), 5500.0f, 1.0f);
    mock(CE_ST_VehicleSpeed, 137.02f / 0.6214f);
    NF(ce_gear_rpm_in_gear(&G, &C, 5), 5500.0f, 1.0f);
    mix_f(ce_gear_rpm_in_gear(&G, &C, 5));
    /* invalid cases */
    XEQ(ce_gear_rpm_in_gear(&G, &C, 0), 0.0f);
    XEQ(ce_gear_rpm_in_gear(&G, &C, 10), 0.0f);
    /* zero vehicle speed shouldn't cause a problem */
    mock(CE_ST_VehicleSpeed, 0.0f);
    XEQ(ce_gear_rpm_in_gear(&G, &C, 0), 0.0f);
    XEQ(ce_gear_rpm_in_gear(&G, &C, 1), 0.0f);
    XEQ(ce_gear_rpm_in_gear(&G, &C, 5), 0.0f);
    XEQ(ce_gear_rpm_in_gear(&G, &C, 10), 0.0f);
}

static void t_determine(void)
{
    static const float g1[1] = {2.0f};
    static const float g5[5] = {3.35f, 1.99f, 1.33f, 1.00f, 0.72f};
    static const float g6[8] = {3.76f, 2.27f, 1.65f, 1.26f, 1.00f, 0.84f, 0.84f, 0.84f};
    static const float g8[8] = {4.69f, 3.13f, 2.10f, 1.67f, 1.28f, 1.0f, 0.84f, 0.67f};
    int i;

    /* DetermineGearSingleSpeed */
    setup();
    gears(1, g1);
    EQ(ce_gear_configure(&G, &C), CE_GEAR_OK);
    EQ(ce_gear_from_ratio(&G, &C, 100.0f), 0);     /* clutch slip or idling in neutral or something */
    EQ(ce_gear_from_ratio(&G, &C, 4.0f), 0);
    EQ(ce_gear_from_ratio(&G, &C, 2.0f), 1);       /* exactly on the gear */
    EQ(ce_gear_from_ratio(&G, &C, 2.1f), 1);       /* near the gear */
    EQ(ce_gear_from_ratio(&G, &C, 1.9f), 1);
    EQ(ce_gear_from_ratio(&G, &C, 1.0f), 0);       /* stopped engine at speed? */

    /* DetermineGear5Speed */
    setup();
    gears(5, g5);
    EQ(ce_gear_configure(&G, &C), CE_GEAR_OK);
    EQ(ce_gear_from_ratio(&G, &C, 100.0f), 0);
    EQ(ce_gear_from_ratio(&G, &C, 6.0f), 0);
    EQ(ce_gear_from_ratio(&G, &C, 3.35f), 1);
    EQ(ce_gear_from_ratio(&G, &C, 1.99f), 2);
    EQ(ce_gear_from_ratio(&G, &C, 1.33f), 3);
    EQ(ce_gear_from_ratio(&G, &C, 1.00f), 4);
    EQ(ce_gear_from_ratio(&G, &C, 0.72f), 5);
    EQ(ce_gear_from_ratio(&G, &C, 3.45f), 1);
    EQ(ce_gear_from_ratio(&G, &C, 3.25f), 1);
    EQ(ce_gear_from_ratio(&G, &C, 2.2f), 2);
    EQ(ce_gear_from_ratio(&G, &C, 1.8f), 2);
    EQ(ce_gear_from_ratio(&G, &C, 1.45f), 3);
    EQ(ce_gear_from_ratio(&G, &C, 1.25f), 3);
    EQ(ce_gear_from_ratio(&G, &C, 1.1f), 4);
    EQ(ce_gear_from_ratio(&G, &C, 0.9f), 4);
    EQ(ce_gear_from_ratio(&G, &C, 0.8f), 5);
    EQ(ce_gear_from_ratio(&G, &C, 0.6f), 5);
    EQ(ce_gear_from_ratio(&G, &C, 0.1f), 0);
    for (i = 0; i < 4; i++)
        mix_f(G.thresholds[i]);

    /* MiataNb6Speed: gears 7 and 8 are beyond totalGearsCount 6 */
    setup();
    gears(8, g6);
    C.totalGearsCount = 6;
    EQ(ce_gear_configure(&G, &C), CE_GEAR_OK);
    EQ(ce_gear_from_ratio(&G, &C, 5.85f), 0);
    EQ(ce_gear_from_ratio(&G, &C, 5.51f), 1);
    EQ(ce_gear_from_ratio(&G, &C, 3.76f), 1);
    EQ(ce_gear_from_ratio(&G, &C, 2.27f), 2);
    EQ(ce_gear_from_ratio(&G, &C, 1.65f), 3);
    EQ(ce_gear_from_ratio(&G, &C, 1.26f), 4);
    EQ(ce_gear_from_ratio(&G, &C, 1.00f), 5);
    EQ(ce_gear_from_ratio(&G, &C, 0.84f), 6);

    /* DetermineGear8Speed: ZF 8HP 70 */
    setup();
    gears(8, g8);
    EQ(ce_gear_configure(&G, &C), CE_GEAR_OK);
    EQ(ce_gear_from_ratio(&G, &C, 100.0f), 0);
    EQ(ce_gear_from_ratio(&G, &C, 8.0f), 0);
    EQ(ce_gear_from_ratio(&G, &C, 4.69f), 1);
    EQ(ce_gear_from_ratio(&G, &C, 3.13f), 2);
    EQ(ce_gear_from_ratio(&G, &C, 0.84f), 7);
    EQ(ce_gear_from_ratio(&G, &C, 0.67f), 8);
    EQ(ce_gear_from_ratio(&G, &C, 4.75f), 1);
    EQ(ce_gear_from_ratio(&G, &C, 4.3f), 1);
    EQ(ce_gear_from_ratio(&G, &C, 0.71f), 8);
    EQ(ce_gear_from_ratio(&G, &C, 0.6f), 8);
    EQ(ce_gear_from_ratio(&G, &C, 0.1f), 0);
    for (i = 0; i < 7; i++)
        mix_f(G.thresholds[i]);
}

static void t_validation(void)
{
    /* ParameterValidation */
    setup();
    EQ(ce_gear_configure(&G, &C), CE_GEAR_OK);     /* defaults should work */
    EQ(G.errors, 0);
    C.totalGearsCount = 25;
    EQ(ce_gear_configure(&G, &C), CE_GEAR_E_COUNT);
    C.totalGearsCount = 2;
    C.gearRatio[0] = 300;
    C.gearRatio[1] = 200;
    EQ(ce_gear_configure(&G, &C), CE_GEAR_OK);
    EQ(G.errors, 1);
    C.gearRatio[1] = 0;                              /* invalid gear ratio */
    EQ(ce_gear_configure(&G, &C), CE_GEAR_E_RATIO);
    C.gearRatio[0] = 200;                            /* out of order gear ratios */
    C.gearRatio[1] = 300;
    EQ(ce_gear_configure(&G, &C), CE_GEAR_E_ORDER);
    C.totalGearsCount = 0;                         /* no gears at all is a valid configuration */
    EQ(ce_gear_configure(&G, &C), CE_GEAR_OK);
    EQ(G.errors, 3);

    /* rusEFI reads a scaled_channel<uint16_t, 100, 1> as raw * 0.01f, not raw / 100.0f (the two
       differ in the last bit for 17484 of the 65536 raw values, among them 133 and 72) */
    C.gearRatio[0] = 133;
    C.gearRatio[1] = 72;
    C.finalGearRatio = 410;
    XEQ(CE_F_gearRatio(&C, 0), 133.0f * 0.01f);
    XEQ(CE_F_gearRatio(&C, 1), 72.0f * 0.01f);
    XEQ(CE_F_finalGearRatio(&C), 410.0f * 0.01f);
}

static void t_clutch(void)
{
    static const float g1[1] = {2.0f};

    /* ClutchDisengagementInvalidatesGear */
    setup();
    gears(1, g1);
    C.driveWheelRevPerKm = 600.0f;
    C.finalGearRatio = 100;
    mock(CE_ST_VehicleSpeed, 60.0f);
    mock(CE_ST_Rpm, 1200.0f);
    ce_gear_update(&G, &C, NOW, 0, -1);        /* clutchDownPin assigned, clutchUpPin not */
    EQ(G.gear, 1);
    EQ((int)ce_sensor_or_zero(&R, CE_ST_DetectedGear), 1);
    ce_gear_update(&G, &C, NOW, 1, -1);
    /* a disconnected clutch invalidates gear inference for either switch */
    EQ(G.gear, 0);
    EQ((int)ce_sensor_or_zero(&R, CE_ST_DetectedGear), 0);
    XEQ(G.ratio, 0.0f);
    ce_gear_update(&G, &C, NOW, -1, 0);        /* only clutchUpPin assigned */
    EQ(G.gear, 0);
    XEQ(G.ratio, 0.0f);
    ce_gear_update(&G, &C, NOW, -1, 1);
    EQ(G.gear, 1);
}

static void t_sources(void)
{
    static const float g1[1] = {1.0f};
    static const float g1b[1] = {3.35f};

    /* DriveshaftRpmUsesOutputShaftSpeedWhenSelected */
    setup();
    gears(1, g1);
    C.driveWheelRevPerKm = 1.0f;                       /* implausible VSS-path config: must not be used */
    C.finalGearRatio = 100;
    mock(CE_ST_VehicleSpeed, 0.0f);
    CE_SETB(&C, gearDetectionUseOutputShaftSpeed, 1);
    mock(CE_ST_OutputShaftSpeed, 4200.0f);
    NF(ce_gear_rpm_in_gear(&G, &C, 1), 4200.0f, 1e-2f);

    /* DriveshaftRpmUsesMainVehicleSpeedByDefault: the Volvo racecar case */
    setup();
    gears(1, g1b);
    C.finalGearRatio = 410;
    C.driveWheelRevPerKm = 507.0f;
    mock(CE_ST_VehicleSpeed, 29.45f / 0.6214f);
    NF(ce_gear_rpm_in_gear(&G, &C, 1), 5500.0f, 1.0f);

    /* RpmSourceOnlyAppliesWithOutputShaftSpeed */
    setup();
    gears(1, g1);
    CE_SETB(&C, gearDetectionUseOutputShaftSpeed, 1);
    CE_SETB(&C, gearDetectionRpmSourceIsInputShaftSpeed, 1);
    mock(CE_ST_OutputShaftSpeed, 2000.0f);
    mock(CE_ST_Rpm, 9999.0f);
    mock(CE_ST_InputShaftSpeed, 3000.0f);
    slow();
    NM3(G.ratio, 1.5f);                        /* ISS, not the deliberately wrong 9999 rpm */
    CE_SETB(&C, gearDetectionRpmSourceIsInputShaftSpeed, 0);
    slow();
    NF(G.ratio, 9999.0f / 2000.0f, 0.001f);
    /* the selector does not change legacy VSS's automatic ISS preference */
    CE_SETB(&C, gearDetectionUseOutputShaftSpeed, 0);
    C.driveWheelRevPerKm = 600.0f;
    C.finalGearRatio = 100;
    mock(CE_ST_VehicleSpeed, 100.0f);
    slow();
    FEQ(G.ratio, 3.0f);
    mix_f(G.ratio);
}

static void setup_slip(void)
{
    static const float g1[1] = {1.0f};

    setup();
    gears(1, g1);
    C.driveWheelRevPerKm = 600.0f;
    C.finalGearRatio = 100;
    CE_SETB(&C, gearDetectionUseOutputShaftSpeed, 1);
    CE_SETB(&C, transmissionSlipDetectionEnabled, 1);
    C.transmissionSlipMinVss = 5;
    mock(CE_ST_VehicleSpeed, 100.0f);
    mock(CE_ST_OutputShaftSpeed, 1000.0f);
    mock(CE_ST_Rpm, 1100.0f);
}

static void t_slip(void)
{
    /* SlipSignedPercentAndTelemetry */
    setup_slip();
    slow();
    CHECK(G.slip_valid);
    NF(G.slip_percent, 10.0f, 0.001f);
    mix_f(G.slip_percent);
    mock(CE_ST_Rpm, 900.0f);
    slow();
    CHECK(G.slip_valid);
    NF(G.slip_percent, -10.0f, 0.001f);
    mock(CE_ST_Rpm, 1000.0f);
    slow();
    CHECK(G.slip_valid);
    XEQ(G.slip_percent, 0.0f);
    CE_SETB(&C, transmissionSlipDetectionEnabled, 0);
    slow();
    CHECK(!G.slip_valid);
    XEQ(G.slip_percent, 0.0f);

    /* SlipRpmSourceIndependentOfGearRpmSource */
    setup_slip();
    CE_SETB(&C, gearDetectionRpmSourceIsInputShaftSpeed, 1);
    mock(CE_ST_InputShaftSpeed, 1000.0f);
    mock(CE_ST_Rpm, 6000.0f);
    slow();
    FEQ(G.ratio, 1.0f);
    CHECK(G.slip_valid);
    FEQ(G.slip_percent, 500.0f);
    CE_SETB(&C, transmissionSlipRpmSourceIsInputShaftSpeed, 1);
    ce_sensor_mock_invalid(&R, CE_ST_Rpm);
    slow();
    CHECK(G.slip_valid);
    XEQ(G.slip_percent, 0.0f);
    /* gear RPM is valid, but the separately selected slip RPM is unavailable */
    CE_SETB(&C, gearDetectionRpmSourceIsInputShaftSpeed, 0);
    mock(CE_ST_Rpm, 1000.0f);
    ce_sensor_mock_invalid(&R, CE_ST_InputShaftSpeed);
    slow();
    EQ(G.gear, 1);
    CHECK(!G.slip_valid);
    XEQ(G.slip_percent, 0.0f);

    /* SlipRequiresOssSpeedFloorAndValidSources */
    setup_slip();
    slow();
    CHECK(G.slip_valid);
    /* an otherwise valid gear from legacy VSS cannot establish OSS provenance */
    CE_SETB(&C, gearDetectionUseOutputShaftSpeed, 0);
    slow();
    EQ(G.gear, 1);
    CHECK(!G.slip_valid);
    CE_SETB(&C, gearDetectionUseOutputShaftSpeed, 1);
    mock(CE_ST_VehicleSpeed, 4.99f);
    slow();
    CHECK(!G.slip_valid);
    mock(CE_ST_VehicleSpeed, 5.0f);
    slow();
    CHECK(G.slip_valid);
    ce_sensor_mock_invalid(&R, CE_ST_VehicleSpeed);
    slow();
    CHECK(!G.slip_valid);
    mock(CE_ST_VehicleSpeed, 100.0f);
    mock(CE_ST_OutputShaftSpeed, 0.0f);
    slow();
    EQ(G.gear, 0);
    CHECK(!G.slip_valid);
    ce_sensor_mock_invalid(&R, CE_ST_OutputShaftSpeed);
    slow();
    CHECK(!G.slip_valid);
    mock(CE_ST_OutputShaftSpeed, 1000.0f);
    ce_sensor_mock_invalid(&R, CE_ST_Rpm);
    slow();
    CHECK(!G.slip_valid);
    XEQ(G.slip_percent, 0.0f);
    mock(CE_ST_Rpm, from_bits(0x7fc00000u));   /* NaN */
    slow();
    CHECK(!G.slip_valid);
    XEQ(G.slip_percent, 0.0f);
    /* an excessive ratio cannot identify a gear, so it also cannot identify slip */
    mock(CE_ST_Rpm, 2000.0f);
    slow();
    EQ(G.gear, 0);
    CHECK(!G.slip_valid);
    /* transmissionSlipMinVss 0 is the 5 km/h default */
    mock(CE_ST_Rpm, 1000.0f);
    C.transmissionSlipMinVss = 0;
    mock(CE_ST_VehicleSpeed, 4.99f);
    slow();
    CHECK(!G.slip_valid);
    mock(CE_ST_VehicleSpeed, 5.0f);
    slow();
    CHECK(G.slip_valid);

    /* ClutchClearsAndRestoresSlip */
    setup_slip();
    ce_gear_update(&G, &C, NOW, 0, -1);                /* clutchDownPin assigned */
    CHECK(G.slip_valid);
    ce_gear_update(&G, &C, NOW, 1, -1);
    EQ(G.gear, 0);
    CHECK(!G.slip_valid);
    XEQ(G.slip_percent, 0.0f);
    ce_gear_update(&G, &C, NOW, 0, -1);
    CHECK(G.slip_valid);
    ce_gear_update(&G, &C, NOW, 0, 0);                 /* clutchUpPin assigned too */
    CHECK(!G.slip_valid);
    ce_gear_update(&G, &C, NOW, 0, 1);
    CHECK(G.slip_valid);
    /* unconfigured switches must not suppress a vehicle without clutch inputs */
    ce_gear_update(&G, &C, NOW, -1, -1);
    CHECK(G.slip_valid);
}

static void t_shafts(void)
{
    ce_sens iss, oss;
    float nan = from_bits(0x7fc00000u);
    float inf = from_bits(0x7f800000u);

    /* MissingSelectedShaftSourceDoesNotFallBack */
    setup_slip();
    CE_SETB(&C, gearDetectionRpmSourceIsInputShaftSpeed, 1);
    CE_SETB(&C, transmissionSlipRpmSourceIsInputShaftSpeed, 1);
    mock(CE_ST_InputShaftSpeed, 1000.0f);
    slow();
    EQ(G.gear, 1);
    CHECK(G.slip_valid);
    ce_sensor_mock_invalid(&R, CE_ST_InputShaftSpeed);
    slow();
    XEQ(G.ratio, 0.0f);
    EQ(G.gear, 0);
    CHECK(!G.slip_valid);
    XEQ(G.slip_percent, 0.0f);
    mock(CE_ST_InputShaftSpeed, 1000.0f);
    slow();
    EQ(G.gear, 1);
    CHECK(G.slip_valid);
    ce_sensor_mock_invalid(&R, CE_ST_OutputShaftSpeed);
    slow();
    XEQ(G.ratio, 0.0f);
    EQ(G.gear, 0);
    CHECK(!G.slip_valid);
    mock(CE_ST_OutputShaftSpeed, 1000.0f);
    slow();
    EQ(G.gear, 1);
    CHECK(G.slip_valid);

    /* NonfiniteShaftRatioReportsNeutral: shafts that publish through stored sensors */
    {
        static const float g2[2] = {2.0f, 1.0f};
        int k;

        setup_slip();
        gears(2, g2);
        CE_SETB(&C, gearDetectionRpmSourceIsInputShaftSpeed, 1);
        ce_gear_configure(&G, &C);
        ce_sensor_mock_reset(&R, CE_ST_OutputShaftSpeed);
        ce_sensor_mock_reset(&R, CE_ST_InputShaftSpeed);
        ce_sens_init_stored(&iss, CE_ST_InputShaftSpeed, 500000u);
        ce_sens_init_stored(&oss, CE_ST_OutputShaftSpeed, 500000u);
        EQ(ce_sens_register(&R, &iss), 1);
        EQ(ce_sens_register(&R, &oss), 1);
        ce_sens_set_valid(&iss, 1000.0f, NOW);
        ce_sens_set_valid(&oss, 1000.0f, NOW);
        slow();
        EQ(G.gear, 2);
        CHECK(G.slip_valid);
        EQ(ce_gear_from_ratio(&G, &C, nan), 0);
        EQ(ce_gear_from_ratio(&G, &C, inf), 0);
        EQ(ce_gear_from_ratio(&G, &C, -inf), 0);
        for (k = 0; k < 2; k++) {
            ce_sens *s = k ? &oss : &iss;

            ce_sens_set_valid(s, nan, NOW);
            slow();
            CHECK(ce_fisnan(G.ratio));
            /* nonfinite ratios cannot establish a gear, even though comparisons with NaN
               would otherwise fall through to first gear */
            EQ(G.gear, 0);
            EQ((int)ce_sensor_or_zero(&R, CE_ST_DetectedGear), 0);
            CHECK(!G.slip_valid);
            XEQ(G.slip_percent, 0.0f);
            ce_sens_set_valid(s, 1000.0f, NOW);
            slow();
            EQ(G.gear, 2);
            CHECK(G.slip_valid);
        }
    }

    /* OutputShaftTimeoutClearsGearAndSlipThenRecovers */
    setup_slip();
    ce_sensor_mock_reset(&R, CE_ST_OutputShaftSpeed);
    ce_sens_init_stored(&oss, CE_ST_OutputShaftSpeed, 500000u);
    EQ(ce_sens_register(&R, &oss), 1);
    ce_sens_set_valid(&oss, 1000.0f, NOW);
    slow();
    EQ(G.gear, 1);
    CHECK(G.slip_valid);
    NOW += 501000u;                            /* 501 ms later */
    ce_sreg_time(&R, NOW);
    slow();
    EQ(G.gear, 0);
    CHECK(!G.slip_valid);
    ce_sens_set_valid(&oss, 1000.0f, NOW);
    slow();
    EQ(G.gear, 1);
    CHECK(G.slip_valid);
    NF(G.slip_percent, 10.0f, 0.001f);
}

static void t_ion(void)
{
    ce_ion s;

    /* ion.signalCounter */
    ce_ion_init(&s);
    EQ(ce_ion_value(&s, 0), 0);
    ce_ion_signal(&s, 2);
    ce_ion_signal(&s, 2);
    ce_ion_signal(&s, 2);
    /* the value is still 0 until the end of the engine cycle is signalled */
    EQ(ce_ion_value(&s, 2), 0);
    /* this invocation flushes the current accumulation */
    EQ(ce_ion_value(&s, 3), 3);
    ce_ion_signal(&s, 3);
    /* the previous full cycle value */
    EQ(ce_ion_value(&s, 3), 3);
    EQ(ce_ion_value(&s, 4), 1);
    EQ(ce_ion_value(&s, 5), 0);
    EQ(s.total_events, 4);
    t_mix_u32((p_u32)s.total_events);

    /* cefi: the counters saturate instead of overflowing a signed int */
    ce_ion_init(&s);
    s.total_events = 2147483647L;
    s.accumulating_at = 7;
    s.accumulating_value = 2147483647L;
    ce_ion_signal(&s, 7);
    EQ(s.total_events, 2147483647L);
    EQ(s.accumulating_value, 2147483647L);
}

void test_gear(void)
{
    t_ratio();
    t_rpm_in_gear();
    t_determine();
    t_validation();
    t_clutch();
    t_sources();
    t_slip();
    t_shafts();
    t_ion();
}
