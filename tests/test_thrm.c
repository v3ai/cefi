/* test_thrm.c - throttle airflow model, biquad and modeled-flow idle (ce_thrm).
 * Translated from rusEFI unit_tests/tests/test_throttle_model.cpp and
 * unit_tests/tests/util/test_biquad.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 * The tests keep rusEFI's numbers (the rusEFI binary was run first: all 11 pass: util.biQuad,
 * 5 Biquad, 5 ThrottleModel). rusEFI has no unit test for modeledFlowIdle: its numbers here
 * come from the scratch program rev2/ref.cpp, which compiles rusEFI's real interpolation.h,
 * scaled_channel.h, biquad.cpp and rusefi_math.cpp (tanf_taylor) around a copy of
 * idle_thread.cpp lines 506-530, so the scaled_channel interpolation and the bandpass
 * coefficients are rusEFI's own. The divide-by-zero cases are cefi additions (rusEFI gives
 * inf/NaN there); flat_start_table has numbers from the same program, rusEFI's model.
 * The model and the modeled idle read the tune (ce_cfg): each test starts from the factory tune and sets rusEFI's fields
 * (throttleEstimateEffectiveArea*, idleFlowEstimate*, airmassToTiming*, idleMaximumAirmass, modeledFlowIdle). The Biquad is
 * ce_biquad (its rusEFI tests stay here; the configure calls return 0 where port-thrmodel's ce_bq_* returned true). */
#include <string.h>
#include "t.h"
#include "ce_thrm.h"
#include "ce_etb.h"
#include "ce_fmath.h"
#include "ce_biquad.h"
#include "ce_idlex.h"
#include "ce_cfg.h"

static void mix_f(float f)
{
    p_u32 u = 0;
    if (sizeof(float) == 4) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static void fnear(float got, float want, float eps, const char *what, int line)
{
    float d = got - want;
    mix_f(got);
    if (d < 0.0f) {
        d = -d;
    }
    t_check(!ce_fisnan(got) && d <= eps, what, __FILE__, line);
}

#define FN(got, want, eps) fnear((got), (want), (eps), #got " ~ " #want, __LINE__)

static ce_cfg T;                       /* the tune the model reads */

static void fresh(void)
{
    ce_cfg_defaults(&T);
}

/* port-thrmodel's ce_bq_* (true on success) on ce_biquad */
typedef ce_biquad ce_bq;
#define ce_bq_init ce_biquad_init
#define ce_bq_filter ce_biquad_filter
#define ce_bq_cook_steady_state ce_biquad_cook_steady_state
static p_bool ce_bq_lowpass(ce_biquad *b, float fs, float f, float q) { return ce_biquad_lowpass_q(b, fs, f, q) == 0; }
static p_bool ce_bq_highpass(ce_biquad *b, float fs, float f, float q) { return ce_biquad_highpass(b, fs, f, q) == 0; }
static p_bool ce_bq_bandpass(ce_biquad *b, float fs, float f, float q) { return ce_biquad_bandpass(b, fs, f, q) == 0; }
#define ce_tan_taylor ce_tanf_taylor

/* From CFD modeled 70mm throttle */
static const float thr70_bins[11] = { 2, 5, 10, 20, 30, 40, 60, 80, 85, 90, 91 };
static const float thr70_values[11] = { 0.000095f, 0.002f, 0.0107f, 0.045f, 0.103f, 0.185f,
                                        0.438f, 0.74f, 0.77f, 0.775f, 0.775f };

/* MockThrottleModel::effectiveArea: table is kg/s, function returns g/s */
static float mock_area(const void *ctx, float tps)
{
    (void)ctx;
    return 1000.0f * ce_etb_interp2d(tps, thr70_bins, thr70_values, 11);
}

/* maxEngineFlow: map / 100 * k, k in *ctx */
static float mock_flow(const void *ctx, float map)
{
    return map / 100.0f * *(const float *)ctx;
}

static float K500 = 500.0f, K200 = 200.0f, K2000 = 2000.0f;

static void mock(ce_thr *m, const float *k)
{
    fresh();
    ce_thr_init(m, &T);
    m->area = mock_area;
    m->max_flow = mock_flow;
    m->max_ctx = k;
}

static void part_throttle(void)
{
    ce_thr m;

    mock(&m, &K500);
    /* Vary throttle at constant PR/temp: 100kPa inlet, 45 kPa MAP, 0C IAT */
    FN(ce_thr_estimate(&m, 100, 10, 45, 0), 10.56f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 20, 45, 0), 44.41f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 30, 45, 0), 101.65f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 40, 45, 0), 182.58f, 1e-1f);
    /* Vary inlet pressure */
    FN(ce_thr_estimate(&m, 100, 20, 45, 0), 1.0f * 44.41f, 1e-1f);
    FN(ce_thr_estimate(&m, 150, 20, 45, 0), 1.5f * 44.41f, 1e-1f);
}

static void inverse_low_pr(void)
{
    ce_thr m;

    mock(&m, &K500);
    FN(ce_thr_position_for_flow(&m, 0.3f, 0.3f, 100, 0), 2.329f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 1, 0.3f, 100, 0), 3.446f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 10, 0.3f, 100, 0), 9.674f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 100, 0.3f, 100, 0), 29.711f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 200, 0.3f, 100, 0), 41.395f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 400, 0.3f, 100, 0), 57.415f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 600, 0.3f, 100, 0), 71.255f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 700, 0.3f, 100, 0), 77.965f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 750, 0.3f, 100, 0), 83.323f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 760, 0.3f, 100, 0), 85.070f, 1e-2f);
    /* Throttle is maxed out here! */
    FN(ce_thr_position_for_flow(&m, 770, 0.3f, 100, 0), 100.00f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 800, 0.3f, 100, 0), 100.00f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 900, 0.3f, 100, 0), 100.00f, 1e-2f);
}

static void inverse_high_pr(void)
{
    ce_thr m;

    mock(&m, &K500);
    FN(ce_thr_position_for_flow(&m, 0.3f, 0.9f, 100, 0), 2.626f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 1, 0.9f, 100, 0), 4.437f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 2, 0.9f, 100, 0), 5.738f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 5, 0.9f, 100, 0), 8.571f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 10, 0.9f, 100, 0), 11.670f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 100, 0.9f, 100, 0), 37.473f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 200, 0.9f, 100, 0), 51.348f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 400, 0.9f, 100, 0), 74.510f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 470, 0.9f, 100, 0), 87.093f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 471, 0.9f, 100, 0), 88.737f, 1e-2f);
    /* Throttle is maxed out here! */
    FN(ce_thr_position_for_flow(&m, 473, 0.9f, 100, 0), 100.00f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 500, 0.9f, 100, 0), 100.00f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 600, 0.9f, 100, 0), 100.00f, 1e-2f);
    FN(ce_thr_position_for_flow(&m, 700, 0.9f, 100, 0), 100.00f, 1e-2f);
}

static void small_engine_big_throttle(void)
{
    ce_thr m;

    /* Engine can only flow 200g/s at 100kPa, much less than wide open throttle */
    mock(&m, &K200);
    /* part throttle model */
    FN(ce_thr_estimate(&m, 100, 40, 95, 0), 81.9f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 50, 95, 0), 138.0f, 1e-1f);
    CHECK(!m.use_wot_model);
    /* this engine does 0.95PR at 59% throttle, as the throttle is very big for the engine */
    FN(m.crossover_angle, 59.0f, 1.0f);
    /* blend from part throttle to WOT */
    FN(ce_thr_estimate(&m, 100, 60, 95, 0), 190.2f, 1e-1f);
    CHECK(m.use_wot_model);
    FN(ce_thr_estimate(&m, 100, 70, 95, 0), 192.6f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 80, 95, 0), 195.1f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 90, 95, 0), 197.5f, 1e-1f);
    /* WOT */
    FN(ce_thr_estimate(&m, 100, 100, 95, 0), 200.0f, 1e-3f);
}

static void big_engine_small_throttle(void)
{
    ce_thr m;

    /* Big engine can flow 2000g/s, much more than wide open throttle will support */
    mock(&m, &K2000);
    FN(ce_thr_estimate(&m, 100, 40, 95, 0), 82.0f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 50, 95, 0), 138.0f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 60, 95, 0), 194.1f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 70, 95, 0), 261.0f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 80, 95, 0), 327.9f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 90, 95, 0), 343.4f, 1e-1f);
    FN(ce_thr_estimate(&m, 100, 100, 95, 0), 343.4f, 1e-1f);
}

/* the table-based model (ThrottleModel::effectiveArea), sensors and defaults */
static void table_model(void)
{
    static const p_u16 bins[CE_THR_EST_SIZE] = { 0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 950, 1000 };
    static const p_u16 vals[CE_THR_EST_SIZE] = { 0, 10, 50, 120, 250, 400, 600, 800, 1000, 1100, 1150, 1200 };
    ce_thr m;
    float f = -1.0f, p;
    int i;

    fresh();                          /* the factory tune: setLinearCurve bins, zero values */
    EQ(T.throttleEstimateEffectiveAreaBins[0], 0);
    EQ(T.throttleEstimateEffectiveAreaBins[5], 455);          /* setLinearCurve(0..100, 12 points): 45.5 % */
    EQ(T.throttleEstimateEffectiveAreaBins[11], 1000);
    ce_thr_init(&m, &T);
    FN(ce_thr_area_table(&T, 50.0f), 0.0f, 1e-6f);   /* default values are 0 */

    for (i = 0; i < CE_THR_EST_SIZE; i++) {
        T.throttleEstimateEffectiveAreaBins[i] = bins[i];
        T.throttleEstimateEffectiveAreaValues[i] = vals[i];
    }
    ce_thr_init(&m, &T);
    m.max_flow = mock_flow;
    m.max_ctx = &K500;
    FN(ce_thr_area_table(&T, 0.0f), 0.0f, 1e-6f);
    FN(ce_thr_area_table(&T, 10.0f), 1.0f, 1e-5f);        /* 100 -> 10 */
    FN(ce_thr_area_table(&T, 15.0f), 3.0f, 1e-5f);        /* between 1.0 and 5.0 g/s */
    FN(ce_thr_area_table(&T, 100.0f), 120.0f, 1e-3f);
    FN(ce_thr_area_table(&T, 120.0f), 120.0f, 1e-3f);     /* clamped */

    /* flow corrections: PR below 0.531 gives 1; inlet density correction at 0 C, 101.325 kPa */
    p = ce_thr_part_flow(&m, 100.0f, 0.3f, CE_THR_STD_ATMOSPHERE, 0.0f);
    FN(p, 120.0f * ce_fsqrt(273.15f / 273.15f), 1e-3f);
    p = ce_thr_part_flow(&m, 100.0f, 0.99f, CE_THR_STD_ATMOSPHERE, 0.0f);
    FN(p, 120.0f * 0.449f, 1e-3f);                         /* PR above 0.95 */

    /* sensors */
    CHECK(!ce_thr_estimate_sensors(&m, 45, 20, P_FALSE, 0, P_TRUE, 100, &f));
    CHECK(!ce_thr_estimate_sensors(&m, 45, 20, P_TRUE, 0, P_FALSE, 100, &f));
    FN(f, -1.0f, 1e-6f);
    CHECK(ce_thr_estimate_sensors(&m, 45, 20, P_TRUE, 0, P_TRUE, 100, &f));
    FN(f, ce_thr_estimate(&m, 100, 20, 45, 0), 1e-6f);
    ce_thr_slow(&m, 45, 20, P_TRUE, 0, P_TRUE, 100);
    FN(m.estimated_flow, f, 1e-6f);
    ce_thr_slow(&m, 45, 20, P_FALSE, 0, P_TRUE, 100);
    FN(m.estimated_flow, 0.0f, 1e-6f);

    /* getThrottleInletPressure: TIP, else baro, else standard atmosphere */
    CHECK(ce_thr_inlet_pressure(P_TRUE, P_TRUE, 150, P_TRUE, P_TRUE, 90, &p));
    FN(p, 150.0f, 1e-6f);
    CHECK(!ce_thr_inlet_pressure(P_TRUE, P_FALSE, 150, P_TRUE, P_TRUE, 90, &p));
    CHECK(ce_thr_inlet_pressure(P_FALSE, P_FALSE, 0, P_TRUE, P_TRUE, 90, &p));
    FN(p, 90.0f, 1e-6f);
    CHECK(ce_thr_inlet_pressure(P_FALSE, P_FALSE, 0, P_FALSE, P_FALSE, 0, &p));
    FN(p, CE_THR_STD_ATMOSPHERE, 1e-4f);
    FN(ce_thr_pressure_ratio(50.0f, 100.0f), 0.5f, 1e-6f);

    /* a max flow callback that is NULL gives 0 flow: everything is the WOT blend to 0 */
    m.max_flow = NULL;
    FN(ce_thr_estimate(&m, 100, 100, 95, 0), 0.0f, 1e-6f);
}

/* ---------------------------------------------------------------- biquad (test_biquad.cpp) */

static float measure_dc_gain(float fs, float fc, float input, p_bool start_steady)
{
    ce_bq bq;
    float out = 0.0f;
    int i;

    ce_bq_init(&bq);
    CHECK(ce_bq_lowpass(&bq, fs, fc, 0.54f));
    if (start_steady) {
        ce_bq_cook_steady_state(&bq, input);
    }
    for (i = 0; i < 100000; i++) {
        out = ce_bq_filter(&bq, input);
    }
    return out / input;
}

static void biquad(void)
{
    static const float ins[5] = { 1.0f, 2.5f, 25.0f, 100.0f, -10.0f };
    static const float cutoffs[3] = { 0.0f, 0.1f, 401.0f };
    ce_bq b, bq;
    float filtered = 0.0f, out;
    int i, j;

    /* util.biQuad: 0.01 means filter bandwidth of ~1hz with ~100hz sensor */
    ce_bq_init(&b);
    CHECK(ce_bq_lowpass(&b, 1.0f, 0.01f, 0.54f));
    for (i = 0; i < 10000; i++) {
        filtered = ce_bq_filter(&b, 25.0f);
    }
    FN(filtered, 25.0f, 0.1f);

    /* LowpassSensorScale */
    for (i = 0; i < 5; i++) {
        for (j = 0; j < 2; j++) {
            FN(measure_dc_gain(1000.0f, 1.0f, ins[i], j), 1.0f, 1e-3f);
        }
    }
    /* LowpassDcGain */
    FN(measure_dc_gain(500.0f, 200.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    FN(measure_dc_gain(500.0f, 10.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    FN(measure_dc_gain(500.0f, 2.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    FN(measure_dc_gain(500.0f, 0.5f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    FN(measure_dc_gain(1000.0f, 2.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    FN(measure_dc_gain(1000.0f, 1.0f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    FN(measure_dc_gain(1.0f, 0.35f, 2.5f, P_TRUE), 1.0f, 1e-3f);
    FN(measure_dc_gain(1.0f, 0.001f, 2.5f, P_TRUE), 1.0f, 1e-3f);

    /* LowpassSettles: a step stays within [0, 1.01] */
    ce_bq_init(&bq);
    CHECK(ce_bq_lowpass(&bq, 1000.0f, 1.0f, 0.54f));
    for (i = 0; i < 1000000; i++) {
        out = ce_bq_filter(&bq, 1.0f);
        if (!(out >= 0.0f && out <= 1.01f)) {
            CHECK(0);
            break;
        }
    }
    FN(ce_bq_filter(&bq, 1.0f), 1.0f, 1e-3f);

    /* RejectsUnsupportedCutoff (rusEFI: fatal error) / AcceptsCutoffBoundaries */
    for (i = 0; i < 3; i++) {
        ce_bq_init(&bq);
        CHECK(!ce_bq_lowpass(&bq, 1000.0f, cutoffs[i], 0.54f));
        CHECK(!ce_bq_highpass(&bq, 1000.0f, cutoffs[i], 0.54f));
        CHECK(!ce_bq_bandpass(&bq, 1000.0f, cutoffs[i], 3.0f));
        FN(bq.a0, 1.0f, 1e-9f);               /* untouched: pass-through */
    }
    CHECK(ce_bq_lowpass(&bq, 1000.0f, 1.0f, 0.54f));
    CHECK(ce_bq_highpass(&bq, 1000.0f, 1.0f, 0.54f));
    CHECK(ce_bq_bandpass(&bq, 1000.0f, 1.0f, 3.0f));
    CHECK(ce_bq_lowpass(&bq, 1000.0f, 400.0f, 0.54f));
    CHECK(ce_bq_highpass(&bq, 1000.0f, 400.0f, 0.54f));
    CHECK(ce_bq_bandpass(&bq, 1000.0f, 400.0f, 3.0f));

    /* from the reference program: tanf_taylor(0.1), the 20 Hz / 1 Hz high-pass and the
     * 1 kHz / 1 Hz low-pass step response after 1000 samples */
    FN(ce_tan_taylor(0.1f), 0.100334667f, 1e-7f);
    ce_bq_init(&bq);
    CHECK(ce_bq_highpass(&bq, 20.0f, 1.0f, 0.54f));
    FN(bq.a0, 0.758500874f, 1e-6f);
    FN(bq.a1, -1.51700175f, 1e-6f);
    FN(bq.b1, -1.47894681f, 1e-6f);
    FN(bq.b2, 0.555056691f, 1e-6f);
    ce_bq_init(&bq);
    CHECK(ce_bq_lowpass(&bq, 1000.0f, 1.0f, 0.54f));
    for (i = 0; i < 1000; i++) {
        out = ce_bq_filter(&bq, 1.0f);
    }
    FN(out, 0.996623337f, 1e-5f);
}

/* ---------------------------------------------------------------- modeled-flow idle */

typedef struct mstep { float iac; p_bool idling; float rpm; p_bool pid; float tgt, air, timing, pos, flow; } mstep;

static void modeled_idle(void)
{
    static const p_u16 ff[CE_MFI_SIZE] = { 0, 500, 1000, 2000, 4000, 6000, 8000, 10000 };
    static const p_u8 fp[CE_MFI_SIZE] = { 0, 10, 20, 40, 60, 80, 100, 200 };
    static const p_s8 tb[CE_MFI_SIZE] = { -100, -50, -20, 0, 20, 50, 80, 100 };
    static const p_s8 tv[CE_MFI_SIZE] = { -10, -5, -2, 0, 2, 5, 8, 10 };
    /* reference program output: iac, idling, rpm, timing pid -> idleTargetAirmass,
     * high-passed airmass, timing, valve position, target flow (kg/h) */
    static const mstep seq[9] = {
        { 20, 0, 800, 1, 79, 0.0f, 0.0f, 7.68000031f, 7.67999983f },
        { 40, 1, 900, 1, 159, 121.36013f, 10.0f, 4.17310476f, 4.17310476f },
        { 40, 1, 900, 1, 159, 58.1250534f, 5.81250525f, 11.0024929f, 11.0024929f },
        { 50, 1, 900, 1, 200, 48.9421463f, 4.89421463f, 16.314249f, 16.3142509f },
        { 50, 1, 1200, 1, 200, 9.78007507f, 0.978007495f, 23.6958351f, 27.3916702f },
        { 30, 1, 700, 1, 119, -73.381546f, -7.33815479f, 16.2440491f, 16.2440491f },
        { 30, 1, 700, 0, 119, 0.0f, 0.0f, 10.0799999f, 10.0799999f },
        { 100, 1, 6000, 1, 400, 159.104446f, 10.0f, 100.0f, 173.444809f },
        { 0, 1, 700, 1, 0, -239.742706f, -10.0f, 20.0691929f, 20.1383877f }
    };
    ce_mfi m;
    float pos;
    int i;

    /* defaults: all-zero tables, nothing flows */
    fresh();
    EQ(T.cylinders, 4);
    CHECK(!CE_B(&T, modeledFlowIdle));
    ce_mfi_init(&m, &T);
    FN(ce_mfi_position(&m, 50.0f, P_TRUE, 800.0f), 0.0f, 1e-6f);
    EQ(m.target_airmass, 0);
    FN(ce_mfi_timing(&m), 0.0f, 1e-6f);

    T.idleMaximumAirmass = 200;                /* 400 mg */
    T.cylinders = 4;
    for (i = 0; i < CE_MFI_SIZE; i++) {
        T.idleFlowEstimateFlow[i] = ff[i];
        T.idleFlowEstimatePosition[i] = fp[i];
        T.airmassToTimingBins[i] = tb[i];
        T.airmassToTimingValues[i] = tv[i];
    }
    CE_SETB(&T, useIdleTimingPidControl, 1);   /* the idle area's own bit: one field */
    CE_SETB(&T, modeledFlowIdle, 1);
    ce_mfi_init(&m, &T);
    for (i = 0; i < 9; i++) {
        CE_SETB(&T, useIdleTimingPidControl, seq[i].pid ? 1 : 0);
        pos = ce_mfi_position(&m, seq[i].iac, seq[i].idling, seq[i].rpm);
        EQ(m.target_airmass, (long)seq[i].tgt);
        FN(ce_mfi_timing(&m), seq[i].timing, 1e-3f);
        FN(pos, seq[i].pos, 1e-3f);
        /* kgPerH printed by the rusEFI reference program (rev2/ref.cpp) */
        FN(m.target_flow, seq[i].flow, 1e-4f * (seq[i].flow < 1.0f ? 1.0f : seq[i].flow));
    }
}

/* Newton: a function with no root */
static float nr_fx(const void *ctx, float x)
{
    (void)ctx;
    return x * x + 1.0f;
}

static float nr_dfx(const void *ctx, float x)
{
    (void)ctx;
    return 2.0f * x + 0.001f;
}

static float nr_zero(const void *ctx, float x)
{
    (void)ctx;
    (void)x;
    return 0.0f;
}

/* area table flat below 70 % and above 80 % */
static float flat_area(const void *ctx, float tps)
{
    (void)ctx;
    return 100.0f * (tps < 70.0f ? 0.0f : (tps < 80.0f ? tps - 70.0f : 10.0f));
}

/* a table that is flat at the closed end: the crossover solve diverges (derivative 0); rusEFI
 * then compares tps > NaN, which is false, and uses the part throttle model. Numbers from
 * a program with rusEFI's real throttle_model code, interpolation.h, scaled_channel.h */
static void flat_start_table(void)
{
    static const p_u16 bins[12] = { 0, 20, 50, 100, 150, 200, 300, 400, 500, 600, 800, 1000 };
    static const p_u16 vals[12] = { 0, 0, 50, 300, 800, 1400, 2700, 4000, 5000, 6000, 6000,
                                    6000 };
    static float k75 = 7.5f;
    ce_thr m;
    int i;

    fresh();
    for (i = 0; i < 12; i++) {
        T.throttleEstimateEffectiveAreaBins[i] = bins[i];
        T.throttleEstimateEffectiveAreaValues[i] = vals[i];
    }
    ce_thr_init(&m, &T);
    m.max_flow = mock_flow;
    m.max_ctx = &k75;
    FN(ce_thr_estimate(&m, 60.0f, 2.5f, 27.0f, -30.0f), 0.523018f, 1e-4f);
    CHECK(!m.use_wot_model);
    CHECK(ce_fisfinite(m.crossover_angle));
    FN(ce_thr_estimate(&m, 60.0f, 5.0f, 27.0f, -30.0f), 3.13811f, 1e-4f);
    CHECK(!m.use_wot_model);
}

static void zero_division(void)
{
    ce_thr m;
    float r = 0.0f;
    ce_bq bq;

    /* no convergence in max_iter steps */
    CHECK(!ce_newton(nr_fx, nr_dfx, 0, 5.0f, 0.001f, 3u, &r));
    /* a zero derivative is a failure, not 0/0 */
    CHECK(!ce_newton(nr_fx, nr_zero, 0, 5.0f, 0.1f, 20u, &r));

    /* engine stopped: max flow 0 everywhere, a table that starts at 0 */
    mock(&m, &K500);
    FN(ce_thr_position_for_flow(&m, 0.0f, 0.5f, 100.0f, 20.0f), 0.0f, 1e-6f);
    mock(&m, &K500);
    m.max_ctx = 0;
    m.max_flow = 0;
    /* rusEFI: the crossover solve ends on a zero derivative (NaN/-inf; with -inf it would
     * pick WOT and give NaN, not copied); cefi: part throttle flow, crossover 100. The
     * flow 10.1934881 is rusEFI's partThrottleFlow(10, 0.45, 100, 20) from the reference
     * program (scratch zz.cpp) */
    FN(ce_thr_estimate(&m, 100.0f, 10.0f, 45.0f, 20.0f), 10.1934881f, 1e-4f);
    CHECK(ce_fisfinite(m.crossover_angle));
    FN(m.crossover_angle, 100.0f, 1e-6f);
    CHECK(!m.use_wot_model);
    {
        float k0 = 0.0f;

        mock(&m, &k0);
        CHECK(ce_fisfinite(ce_thr_estimate(&m, 100.0f, 0.0f, 45.0f, 20.0f)));
        FN(ce_thr_estimate(&m, 100.0f, 50.0f, 45.0f, 20.0f), 296.754333f, 1e-3f);
        FN(m.crossover_angle, 100.0f, 1e-6f);
    }

    /* flat start (the solver starts at 50 %, derivative 0): 0 and not NaN */
    mock(&m, &K500);
    m.area = flat_area;
    r = ce_thr_position_for_flow(&m, 10.0f, 0.5f, 100.0f, 20.0f);
    CHECK(ce_fisfinite(r));
    FN(r, 0.0f, 1e-6f);

    /* a pressure of 0 is a missing reading */
    mock(&m, &K500);
    FN(ce_thr_estimate(&m, 0.0f, 20.0f, 45.0f, 0.0f), 0.0f, 1e-6f);
    FN(ce_thr_pressure_ratio(45.0f, 0.0f), 0.0f, 1e-6f);
    FN(ce_thr_pressure_ratio(45.0f, 100.0f), 0.45f, 1e-6f);
    CHECK(!ce_thr_estimate_sensors(&m, 45.0f, 20.0f, P_TRUE, 0.0f, P_TRUE, 0.0f, &r));
    /* an IAT at absolute zero gives a finite flow */
    CHECK(ce_fisfinite(ce_thr_estimate(&m, 100.0f, 20.0f, 45.0f, -273.15f)));

    /* biquad: fs 0 / f 0 rejected */
    ce_bq_init(&bq);
    CHECK(!ce_bq_lowpass(&bq, 0.0f, 0.0f, 0.54f));
    CHECK(!ce_bq_bandpass(&bq, 0.0f, 0.0f, 3.0f));
    /* q <= 0 would divide by zero (k / q): rejected */
    CHECK(!ce_bq_bandpass(&bq, 1000.0f, 10.0f, 0.0f));
    CHECK(!ce_bq_lowpass(&bq, 1000.0f, 10.0f, -1.0f));
    CHECK(!ce_bq_highpass(&bq, 1000.0f, 10.0f, 0.0f));
    FN(bq.a0, 1.0f, 1e-9f);
    /* bandpass(1000, 10, 3), from the rusEFI reference program (float, rusEFI's biquad.cpp and rusefi_math.cpp) */
    CHECK(ce_bq_bandpass(&bq, 1000.0f, 10.0f, 3.0f));
    FN(bq.a0, 0.0103567028f, 1e-6f);
    FN(bq.a1, 0.0f, 1e-9f);
    FN(bq.a2, -0.0103567028f, 1e-6f);
    FN(bq.b1, -1.97538102f, 1e-5f);
    FN(bq.b2, 0.979286611f, 1e-5f);
}

/* the modeled-flow idle inside the idle library (ce_ix_position, ce_ix_timing_adjust): the same engine state through an idle
 * controller with modeledFlowIdle off (closed loop) and on (closed loop forced although idleMode is manual, cranking taper 1,
 * Running counted as coasting) must give the open + closed loop position through ce_mfi, and the mfi's timing */
static void idle_connection(void)
{
    static ce_cfg T2;
    static ce_ix a, b;
    ce_mfi ref;
    float pa, pb, pr, rpms[6];
    int i, k;

    fresh();
    ce_cfg_defaults(&T2);
    for (k = 0; k < 2; k++) {
        ce_cfg *c = k ? &T : &T2;

        c->idleMaximumAirmass = 200;
        for (i = 0; i < CE_MFI_SIZE; i++) {
            static const p_u16 ff[CE_MFI_SIZE] = { 0, 500, 1000, 2000, 4000, 6000, 8000, 10000 };
            static const p_u8 fp[CE_MFI_SIZE] = { 0, 10, 20, 40, 60, 80, 100, 200 };
            static const p_s8 tb[CE_MFI_SIZE] = { -100, -50, -20, 0, 20, 50, 80, 100 };
            static const p_s8 tv[CE_MFI_SIZE] = { -10, -5, -2, 0, 2, 5, 8, 10 };

            c->idleFlowEstimateFlow[i] = ff[i];
            c->idleFlowEstimatePosition[i] = fp[i];
            c->airmassToTimingBins[i] = tb[i];
            c->airmassToTimingValues[i] = tv[i];
        }
        CE_SETB(c, useIdleTimingPidControl, 1);
        CE_SETB(c, idleMode, k ? 1 : 0);      /* the modeled one is manual: closed loop is forced */
    }
    CE_SETB(&T, modeledFlowIdle, 1);
    ce_ix_init(&a, &T2);
    ce_ix_init(&b, &T);
    ce_mfi_init(&ref, &T);
    a.env.running = b.env.running = 1;
    a.env.revs_since_start = b.env.revs_since_start = 100000.0f;   /* the cranking taper is long over */
    a.env.secs_since_cranking = b.env.secs_since_cranking = 30.0f;
    rpms[0] = 900.0f; rpms[1] = 1000.0f; rpms[2] = 1200.0f; rpms[3] = 850.0f; rpms[4] = 800.0f; rpms[5] = 950.0f;
    for (i = 0; i < 6; i++) {
        a.env.now_us = b.env.now_us = (p_u64)(i + 1) * 50000u;
        pa = ce_ix_position(&a, &T2, rpms[i], 80.0f, 1, 0.0f, 0.0f, 30.0f);
        pb = ce_ix_position(&b, &T, rpms[i], 80.0f, 1, 0.0f, 0.0f, 30.0f);
        CHECK(b.last_phase == a.last_phase);
        pr = pa;
        if (b.last_phase != CE_IX_CRANKING)
            pr = ce_mfi_position(&ref, pa, b.last_phase == CE_IX_IDLING, rpms[i]);
        FN(pb, pr, 1e-4f);
        /* the timing: the mfi's while idling, 0 otherwise */
        FN(ce_ix_timing_adjust_cached(&b, &T, rpms[i]), b.last_phase == CE_IX_IDLING ? ce_mfi_timing(&ref) : 0.0f, 1e-6f);
        EQ(b.mfi.target_airmass, ref.target_airmass);
    }
    CHECK(b.last_phase == CE_IX_IDLING);
    /* Running (throttle open) counts as coasting for the iac table when modeledFlowIdle is on */
    CE_SETB(&T, useIacTableForCoasting, 1);
    ce_ix_init(&b, &T);
    b.env.running = 1;
    b.env.revs_since_start = 100000.0f;
    (void)ce_ix_position(&b, &T, 3000.0f, 80.0f, 1, 50.0f, 0.0f, 30.0f);
    CHECK(b.last_phase == CE_IX_RUNNING);
    CHECK(b.is_idle_coasting && b.is_iac_table_for_coasting);
    CE_SETB(&T, modeledFlowIdle, 0);
    ce_ix_init(&b, &T);
    b.env.running = 1;
    b.env.revs_since_start = 100000.0f;
    (void)ce_ix_position(&b, &T, 3000.0f, 80.0f, 1, 50.0f, 0.0f, 30.0f);
    CHECK(!b.is_idle_coasting && !b.is_iac_table_for_coasting);
    /* cranking: no modeled flow */
    CE_SETB(&T, modeledFlowIdle, 1);
    ce_ix_init(&b, &T);
    pb = ce_ix_position(&b, &T, 250.0f, 20.0f, 1, 0.0f, 0.0f, 30.0f);
    CHECK(b.last_phase == CE_IX_CRANKING);
    FN(pb, ce_ix_cranking_open_loop(&T, 20.0f), 1e-6f);
    EQ(b.mfi.target_airmass, 0);
}

void test_thrm(void)
{
    zero_division();
    flat_start_table();
    part_throttle();
    inverse_low_pr();
    inverse_high_pr();
    small_engine_big_throttle();
    big_engine_small_throttle();
    table_model();
    biquad();
    modeled_idle();
    idle_connection();
}
