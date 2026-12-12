/* test_mapavg.c - MAP averaging (ce_mapavg).
 * Translated from rusEFI's unit tests at 4185dc5:
 *   unit_tests/tests/controllers/modules/map_averaging/test_map_averaging.cpp (MapAveragingAdc,
 *   EngineModules.MapAveragingModule_*, MapSamplingAngle) and unit_tests/tests/util/
 *   test_averaging.cpp (average.exp); the expected numbers are rusEFI's, confirmed by running
 *   rusEFI's own tests. rusEFI's scheduler is replaced by the angle to time conversion below
 *   (what the platform does); the engine cycle, firing order and odd-fire adjustments are the
 *   test engine's. The last tests cover what rusEFI's unit tests do not: the window average,
 *   the running minimum, the filter and the MapFast output. */
#include <string.h>
#include "t.h"
#include "ce_fmath.h"
#include "ce_mapavg.h"
#include "ce_cfg.h"

#define XEQ(got, want) t_check(!((got) < (want)) && !((got) > (want)), #got, __FILE__, __LINE__)
#define NF(got, want, tol) t_check(ce_fabs((got) - (want)) <= (tol), #got, __FILE__, __LINE__)
#define FEQ(got, want) t_check(ce_fabs((got) - (want)) <= 1e-6f * ce_fabs(want) + 1e-30f, #got, __FILE__, __LINE__)

static void mix_f(float f)
{
    p_u32 u = 0;

    if (sizeof(float) == 4 && sizeof(p_u32) == 4) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static ce_cfg C;                                   /* the tune: rusEFI's defaults, then each test's changes */
static ce_mapavg M;
static ce_sens OUT;
static ce_cv_lin CONV;
static float OFF[CE_MAPAVG_MAX_CYL];
static const p_u8 FIRING4[4] = {0, 2, 3, 1};      /* 1-3-4-2 */
static const p_u8 FIRING2[2] = {0, 1};

/* a fresh test engine: 4 cylinders, 1-3-4-2, defaults, the MAP converter of the ADC tests */
static void setup(void)
{
    ce_cfg_defaults(&C);
    C.cylinders = 4;
    ce_cv_lin_init(&CONV, 1.0f);
    ce_cv_lin_cfg(&CONV, 4.5f, 0.0f, 0.7f, 100.0f, 5.0f, 410.0f);
    ce_sens_init_stored(&OUT, CE_ST_MapFast, 200000u);
    ce_mapavg_init(&M, &CONV.base, &OUT);
    ce_mapavg_configure(&M, &C);
    ce_mapavg_offsets(OFF, 4, FIRING4, 720.0f, 0);
}

/* what the platform does every 5 ms and at publish: configure from the tune, then update and publish */
#define UPD(rpm, cycle) do { ce_mapavg_configure(&M, &C); ce_mapavg_update(&M, &C, (rpm), (cycle), OFF); \
                             ce_mapavg_publish(&M); } while (0)

/* degrees to microseconds */
static float deg_us(float deg, float rpm)
{
    return deg * (1000000.0f / (6.0f * rpm));
}

static void t_adc(void)
{
    /* BeforeConverterInitialization */
    setup();
    M.conv = 0;
    ce_mapavg_adc(&M, 0.74f, 1);
    EQ(M.warn_instant, 0);
    EQ(M.is_valid, 0);
    XEQ(M.instant, 0.0f);

    M.conv = &CONV.base;
    ce_mapavg_adc(&M, 0.74f, 1);
    EQ(M.warn_instant, 0);
    EQ(M.is_valid, 1);
    NF(M.instant, 98.947f, 0.04f);
    mix_f(M.instant);

    /* BeforeChannelInitialization */
    setup();
    ce_mapavg_adc(&M, 0.74f, 0);
    EQ(M.is_valid, 0);
    XEQ(M.instant, 0.0f);
    ce_mapavg_adc(&M, 4.5f, 0);
    EQ(M.warn_instant, 0);
    ce_mapavg_adc(&M, 0.74f, 1);
    EQ(M.warn_instant, 0);
    EQ(M.is_valid, 1);
    NF(M.instant, 98.947f, 0.04f);

    /* InvalidVoltageAfterInitialization: also with averaging disabled */
    setup();
    CE_SETB(&C, isMapAveragingEnabled, 0);
    ce_mapavg_configure(&M, &C);
    ce_mapavg_adc(&M, 4.5f, 1);
    EQ(M.warn_instant, 1);
    EQ(M.is_valid, 0);
    XEQ(M.instant, 0.0f);
}

static void t_modules(void)
{
    ce_mapavg_ev ev[CE_MAPAVG_MAX_CYL];
    int n;

    /* MapAveragingModule_onEnginePhase: crank speed, one cylinder, 50 degrees late */
    setup();
    CE_SETB(&C, measureMapOnlyInOneCylinder, 1);
    UPD(200.0f, 720.0f);
    n = ce_mapavg_phase(&M, 50.0f, 180.0f, ev);
    EQ(n, 1);
    XEQ(ev[0].angle, 50.0f);                       /* start angle 100, called 50 degrees late */
    EQ(ev[0].cyl, 0);
    EQ(ce_mapavg_start(&M, 0), 1);
    EQ(M.is_averaging, 1);
    ce_mapavg_end(&M, 1000u);
    EQ(M.is_averaging, 0);

    /* MapAveragingModule_onFastCallback: the start angles follow the cylinder's phase + 100 */
    setup();
    UPD(150.0f, 720.0f);
    XEQ(M.start[0], 100.0f);
    XEQ(M.start[1], 640.0f);
    XEQ(M.start[2], 280.0f);
    XEQ(M.start[3], 460.0f);
    XEQ(M.duration, 50.0f);

    /* ...CustomSampleWindow: sampling angle 75 everywhere */
    setup();
    {
        int i;

        for (i = 0; i < CE_MAPAVG_TAB; i++)
            C.map_samplingAngle[i] = 75.0f;
    }
    UPD(150.0f, 720.0f);
    XEQ(M.start[0], 75.0f);
    XEQ(M.start[1], 615.0f);
    XEQ(M.start[2], 255.0f);
    XEQ(M.start[3], 435.0f);
    XEQ(M.duration, 50.0f);

    /* ...OddFire: Harley, two cylinders 22.5 degrees off the even spacing */
    setup();
    {
        static const float adj[2] = {-22.5f, 22.5f};
        int i;

        for (i = 0; i < CE_MAPAVG_TAB; i++)
            C.map_samplingAngle[i] = 75.0f;
        C.cylinders = 2;
        ce_mapavg_offsets(OFF, 2, FIRING2, 720.0f, adj);
        UPD(150.0f, 720.0f);
        FEQ(M.start[0], 52.5f);
        FEQ(M.start[1], 457.5f);
        FEQ(M.duration, 50.0f);
    }

    /* onEnginePhase60_2_one_cylinder: phase 0 + the 100 degrees of the default */
    setup();
    CE_SETB(&C, measureMapOnlyInOneCylinder, 1);
    UPD(200.0f, 720.0f);
    n = ce_mapavg_phase(&M, 0.0f, 180.0f, ev);
    EQ(n, 1);
    XEQ(ev[0].angle, 100.0f);

    /* ...CustomSampleWindow */
    setup();
    CE_SETB(&C, measureMapOnlyInOneCylinder, 1);
    {
        int i;

        for (i = 0; i < CE_MAPAVG_TAB; i++)
            C.map_samplingAngle[i] = 75.0f;
    }
    UPD(200.0f, 720.0f);
    n = ce_mapavg_phase(&M, 0.0f, 180.0f, ev);
    EQ(n, 1);
    XEQ(ev[0].angle, 75.0f);
    mix_f(ev[0].angle);
}

static void set_window(float start, float dur)
{
    int i;

    for (i = 0; i < CE_MAPAVG_TAB; i++) {
        C.map_samplingAngle[i] = start;
        C.map_samplingWindow[i] = dur;
    }
    UPD(1000.0f, M.cycle);
}

/* the MapSamplingAngle fixture: 1000 rpm, one cylinder, window 100 / 50 */
static void fixture(void)
{
    setup();
    CE_SETB(&C, measureMapOnlyInOneCylinder, 1);
    UPD(1000.0f, 720.0f);
    set_window(100.0f, 50.0f);
}

static void t_angle(void)
{
    ce_mapavg_ev ev[CE_MAPAVG_MAX_CYL];
    int i, k, n;

    /* InterpolatesIndependentAngleAndWindowRpmCurves */
    {
        static const float rpm[5] = {0.0f, 1000.0f, 1500.0f, 2000.0f, 16000.0f};
        static const float ang[5] = {40.0f, 40.0f, 50.0f, 60.0f, 180.0f};
        static const float dur[5] = {20.0f, 20.0f, 22.5f, 25.0f, 90.0f};

        fixture();
        for (i = 0; i < CE_MAPAVG_TAB; i++) {
            C.map_samplingAngleBins[i] = 1000.0f + 1000.0f * (float)i;
            C.map_samplingAngle[i] = 40.0f + 20.0f * (float)i;
            C.map_samplingWindowBins[i] = 1000.0f + 2000.0f * (float)i;
            C.map_samplingWindow[i] = 20.0f + 10.0f * (float)i;
        }
        for (k = 0; k < 5; k++) {
            UPD(rpm[k], 720.0f);
            FEQ(M.start[0], ang[k]);
            FEQ(M.duration, dur[k]);
        }
    }

    /* WrapsNegativeAndOverflowAnglesForEveryCylinder */
    {
        static const float angle[3] = {-100.0f, 300.0f, 720.0f};
        static const float starts[3][4] = {{620.0f, 440.0f, 80.0f, 260.0f},
                                           {300.0f, 120.0f, 480.0f, 660.0f},
                                           {0.0f, 540.0f, 180.0f, 360.0f}};

        fixture();
        for (k = 0; k < 3; k++) {
            set_window(angle[k], 50.0f);
            for (i = 0; i < 4; i++)
                FEQ(M.start[i], starts[k][i]);
        }
    }

    /* ClampsWindowToTenDegreesAndCylinderPeriodMinusTen */
    {
        static const float win[8] = {-50.0f, 0.0f, 5.0f, 10.0f, 50.0f, 170.0f, 180.0f, 720.0f};
        static const float want[8] = {10.0f, 10.0f, 10.0f, 10.0f, 50.0f, 170.0f, 170.0f, 170.0f};

        fixture();
        for (k = 0; k < 8; k++) {
            set_window(100.0f, win[k]);
            FEQ(M.duration, want[k]);
        }
        /* Harley: two cylinders, period 360 */
        C.cylinders = 2;
        set_window(100.0f, 720.0f);
        FEQ(M.duration, 350.0f);
    }

    /* UsesTwoStrokeCycleForWrappingAndWindowLimit: 360 degree cycle */
    {
        static const float want[4] = {340.0f, 250.0f, 70.0f, 160.0f};

        fixture();
        ce_mapavg_offsets(OFF, 4, FIRING4, 360.0f, 0);
        M.cycle = 360.0f;
        set_window(-20.0f, 200.0f);
        for (i = 0; i < 4; i++)
            FEQ(M.start[i], want[i]);
        FEQ(M.duration, 80.0f);
    }

    /* IncludesCurrentPhaseAndExcludesNextPhase */
    {
        static const float cur[4] = {100.0f, 50.0f, 101.0f, 0.0f};
        static const float nxt[4] = {180.0f, 100.0f, 180.0f, 50.0f};
        static const int sched[4] = {1, 0, 0, 0};

        fixture();
        for (k = 0; k < 4; k++) {
            n = ce_mapavg_phase(&M, cur[k], nxt[k], ev);
            EQ(n, sched[k]);
            if (n)
                XEQ(ev[0].angle, 0.0f);
        }
    }

    /* SchedulesAcrossCycleBoundaryWithCorrectDelay: phase 700 -> 20 */
    {
        static const float start[4] = {10.0f, 700.0f, 20.0f, 690.0f};
        static const int sched[4] = {1, 1, 0, 0};
        static const float delay_us[4] = {5000.0f, 0.0f, 0.0f, 0.0f};

        fixture();
        for (k = 0; k < 4; k++) {
            set_window(start[k], 50.0f);
            n = ce_mapavg_phase(&M, 700.0f, 20.0f, ev);
            EQ(n, sched[k]);
            if (n)   /* 700 -> 10 is 30 degrees, or 5 ms at 1000 rpm */
                NF(deg_us(ev[0].angle, 1000.0f), delay_us[k], 1.0f);
        }
    }

    /* DisabledAveragingDoesNotScheduleAnyCylinder */
    fixture();
    CE_SETB(&C, isMapAveragingEnabled, 0);
    CE_SETB(&C, measureMapOnlyInOneCylinder, 0);
    ce_mapavg_configure(&M, &C);
    EQ(ce_mapavg_phase(&M, 0.0f, 700.0f, ev), 0);
    EQ(M.is_averaging, 0);

    /* SchedulesAllCylindersInFiringOrder: 100/640/280/460 degrees for cylinders 1..4 */
    fixture();
    CE_SETB(&C, measureMapOnlyInOneCylinder, 0);
    UPD(1000.0f, 720.0f);
    set_window(100.0f, 50.0f);
    n = ce_mapavg_phase(&M, 0.0f, 700.0f, ev);
    EQ(n, 4);
    EQ(ev[0].cyl, 0); NF(deg_us(ev[0].angle, 1000.0f), 16666.667f, 1.0f);
    EQ(ev[1].cyl, 1); NF(deg_us(ev[1].angle, 1000.0f), 106666.667f, 1.0f);
    EQ(ev[2].cyl, 2); NF(deg_us(ev[2].angle, 1000.0f), 46666.667f, 1.0f);
    EQ(ev[3].cyl, 3); NF(deg_us(ev[3].angle, 1000.0f), 76666.667f, 1.0f);

    /* SingleCylinderModeSchedulesOnlyCylinderOne */
    fixture();
    n = ce_mapavg_phase(&M, 0.0f, 700.0f, ev);
    EQ(n, 1);
    EQ(ev[0].cyl, 0);
    NF(deg_us(ev[0].angle, 1000.0f), 16666.667f, 1.0f);

    /* UsesTriggerTimestampRatherThanCallbackTime: 50 -> 100 is 8333 us at 1000 rpm */
    fixture();
    n = ce_mapavg_phase(&M, 50.0f, 180.0f, ev);
    EQ(n, 1);
    NF(deg_us(ev[0].angle, 1000.0f), 8333.333f, 1.0f);

    /* ZeroDurationDoesNotStartAveraging */
    fixture();
    M.duration = 0.0f;
    EQ(ce_mapavg_start(&M, 0), 0);
    EQ(M.is_averaging, 0);

    /* TriggerEdgesStartAndStopWindowAtConfiguredAngles: 75 degrees, 30 degree window, 150 rpm */
    fixture();
    UPD(150.0f, 720.0f);
    set_window(75.0f, 30.0f);
    UPD(150.0f, 720.0f);
    n = ce_mapavg_phase(&M, 0.0f, 180.0f, ev);
    EQ(n, 1);
    NF(deg_us(ev[0].angle, 150.0f), 83333.333f, 1.0f);
    NF(deg_us(M.duration, 150.0f), 33333.333f, 1.0f);
    EQ(ce_mapavg_start(&M, 0), 1);
    EQ(M.is_averaging, 1);
    ce_mapavg_end(&M, 1u);
    EQ(M.is_averaging, 0);
    mix_f(M.duration);
}

static void t_filter(void)
{
    float f;

    /* average.exp: the first value starts the average, then alpha 0.5 */
    setup();
    f = ce_mapavg_filter(&M, 0.0f); XEQ(f, 0.0f);
    C.mapExpAverageAlpha = 0.5f;
    ce_mapavg_configure(&M, &C);
    f = ce_mapavg_filter(&M, 3.0f); XEQ(f, 3.0f);     /* this would start collecting */
    f = ce_mapavg_filter(&M, 1.0f); XEQ(f, 2.0f);
    f = ce_mapavg_filter(&M, 3.0f); XEQ(f, 2.5f);
    /* default fixup: alpha 0 or above 1 is 1 (no filtering) */
    C.mapExpAverageAlpha = 0.0f;
    ce_mapavg_configure(&M, &C);
    f = ce_mapavg_filter(&M, 7.0f); XEQ(f, 7.0f);
    C.mapExpAverageAlpha = 2.0f;
    ce_mapavg_configure(&M, &C);
    f = ce_mapavg_filter(&M, 9.0f); XEQ(f, 9.0f);
}

/* a window of samples; the converter of these tests is 20 kPa per volt */
static void window(int cyl, const float *volts, int n, p_u32 now_us)
{
    int i;

    EQ(ce_mapavg_start(&M, cyl), 1);
    for (i = 0; i < n; i++)
        ce_mapavg_adc(&M, volts[i], 1);
    ce_mapavg_end(&M, now_us);
}

static void t_average(void)
{
    static const float w1[3] = {1.0f, 2.0f, 3.0f};     /* 20, 40, 60 kPa: average 40 */
    static const float w2[2] = {3.0f, 3.0f};           /* 60 */
    static const float w3[1] = {5.0f};                 /* 100 */

    /* the samples are converted, then averaged; MapFast gets the filtered minimum */
    setup();
    ce_cv_lin_cfg(&CONV, 0.0f, 0.0f, 5.0f, 100.0f, 0.0f, 500.0f);
    UPD(1000.0f, 720.0f);
    ce_mapavg_adc(&M, 2.0f, 1);                        /* outside a window: shown, not counted */
    EQ(M.counter, 0);
    NF(M.instant, 40.0f, 0.001f);
    window(2, w1, 3, 5000u);
    EQ(M.is_averaging, 0);
    EQ(M.last_counter, 3);
    CHECK(OUT.result.ok);
    NF(OUT.result.v, 40.0f, 0.001f);
    EQ(OUT.last_us, 5000u);
    EQ(M.per_cyl[2], 40);
    mix_f(OUT.result.v);

    /* a window of one sample; the next window replaces the previous with alpha 1 */
    window(0, w3, 1, 6000u);
    NF(OUT.result.v, 100.0f, 0.001f);
    EQ(M.per_cyl[0], 100);

    /* mapMinBufferLength 2: the minimum of the last two windows */
    setup();
    ce_cv_lin_cfg(&CONV, 0.0f, 0.0f, 5.0f, 100.0f, 0.0f, 500.0f);
    C.mapMinBufferLength = 2;
    ce_mapavg_configure(&M, &C);
    UPD(1000.0f, 720.0f);
    window(0, w1, 3, 1000u);
    NF(OUT.result.v, 40.0f, 0.001f);                   /* [40, max] */
    window(1, w2, 2, 2000u);
    NF(OUT.result.v, 40.0f, 0.001f);                   /* [40, 60] */
    window(2, w3, 1, 3000u);
    NF(OUT.result.v, 60.0f, 0.001f);                   /* [100, 60] */
    EQ(M.per_cyl[2], 60);
    /* more than the cylinder maximum is limited, 0 is 1 */
    C.mapMinBufferLength = 24;
    ce_mapavg_configure(&M, &C);
    EQ(M.buf_len, CE_MAPAVG_MAX_CYL);
    C.mapMinBufferLength = 0;
    ce_mapavg_configure(&M, &C);
    EQ(M.buf_len, 1);

    /* the exponential filter on the MapFast value */
    setup();
    ce_cv_lin_cfg(&CONV, 0.0f, 0.0f, 5.0f, 100.0f, 0.0f, 500.0f);
    C.mapExpAverageAlpha = 0.5f;
    ce_mapavg_configure(&M, &C);
    UPD(1000.0f, 720.0f);
    window(0, w1, 3, 1000u);
    NF(OUT.result.v, 40.0f, 0.001f);
    window(0, w2, 2, 2000u);
    NF(OUT.result.v, 50.0f, 0.001f);                   /* 0.5 * 60 + 0.5 * 40 */
    mix_f(OUT.result.v);

    /* an invalid sample is not counted and shows as invalid */
    setup();
    ce_cv_lin_cfg(&CONV, 0.0f, 0.0f, 5.0f, 100.0f, 0.0f, 500.0f);
    UPD(1000.0f, 720.0f);
    EQ(ce_mapavg_start(&M, 0), 1);
    ce_mapavg_adc(&M, 1.0f, 1);
    ce_mapavg_adc(&M, -1.0f, 1);                       /* -20 kPa: below the converter's range */
    EQ(M.warn_instant, 1);
    EQ(M.is_valid, 0);
    EQ(M.counter, 1);
    ce_mapavg_end(&M, 100u);
    NF(OUT.result.v, 20.0f, 0.001f);

    /* no samples: a warning, MapFast stays invalid */
    setup();
    UPD(1000.0f, 720.0f);
    EQ(ce_mapavg_start(&M, 0), 1);
    ce_mapavg_end(&M, 5000u);
    EQ(M.warn_no_samples, 1);
    CHECK(!OUT.result.ok);
}

void test_mapavg(void)
{
    t_adc();
    t_modules();
    t_angle();
    t_filter();
    t_average();
}
