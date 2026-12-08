/* test_knockc.c - knock control, burst knock and the software knock signal path
 * (ce_knockc.c, ce_swknock.c).
 *
 * Translated from rusEFI at 4185dc5 (run with rusefi_test --gtest_filter='Knock.*:
 * BurstKnock.*': all pass):
 *   unit_tests/tests/test_knock.cpp   Knock.frequencyApproximation, Retards, Reapply,
 *       FuelTrim, FuelTrimReapply (rusEFI's mock controller, with its 20 dBv threshold
 *       and 8 degree maximum retard, is the pair of hook functions here); the
 *       configuration-validation tests (InvalidFrequency..., SensingEnabled...) test
 *       rusEFI's unit-test build, which has no software knock, and are covered by the
 *       frequency check of ce_swknock_init instead
 *   unit_tests/tests/ignition_injection/test_burst_knock.cpp   DefaultsAreDisabledWithZeroTable,
 *       PullsTimingThenDecaysFromLastTransientSample, TransientRefreshesTableValueAndDecayTimer,
 *       DisablingClearsRetardAndTelemetry, ZeroOrNegativeCellsNeverAdvanceTiming,
 *       ZeroDecayReleasesImmediatelyAfterTransient, InterpolatesRpmAndTpsRateWithLookbackFloor.
 *       (The tests that go through rusEFI's TPS acceleration enrichment, its ignition
 *       state and the rolling launch control exercise those modules, which are not part
 *       of this library: UsesRealAccelEnrichmentThresholdAndHistory,
 *       SubtractsRelativeRetardFromRunningAdvance, PreservesFixedTimingAndCrankingCorrectionSwitch,
 *       SlowCallbackConsumesCurrentTpsSampleBeforeComputingRetard,
 *       RetardAddsToRollingLaunchAndDecaysIndependently.)
 * Float equality as gtest's EXPECT_FLOAT_EQ (4 units in the last place) is a relative
 * 5e-7 here. The rest are cefi's own checks of the tables, the cylinder maps, the
 * defaults and the signal path. */
#include <string.h>
#include "t.h"
#include "ce_knockc.h"
#include "ce_swknock.h"
#include "ce_fmath.h"

static ce_knockc K;

static void feq(float got, float want)
{
    float d = ce_fabs(got - want);
    float m = ce_fabs(want) > ce_fabs(got) ? ce_fabs(want) : ce_fabs(got);

    CHECK(d <= 5e-7f * (m > 1.0f ? m : 1.0f) || d <= 1e-30f);
}

static void fnear(float got, float want, float tol)
{
    CHECK(ce_fabs(got - want) <= tol);
}

static void mixf(float v)
{
    t_mix_u32((p_u32)ce_f2i_round(v * 1000.0f));
}

/* rusEFI's MockKnockController: a threshold of 20 dBv and 8 degrees of maximum retard */
static float mock_threshold(const ce_knockc *k, const ce_knockc_in *in)
{
    (void)k;
    (void)in;
    return 20.0f;
}

static float mock_max_retard(const ce_knockc *k, const ce_knockc_in *in)
{
    (void)k;
    (void)in;
    return 8.0f;
}

static ce_knockc_in IN;

static void mock_start(void)
{
    ce_knockc_cfg c;

    ce_knockc_cfg_defaults(&c, 4);
    ce_knockc_init(&K, &c);
    K.get_threshold = mock_threshold;
    K.get_max_retard = mock_max_retard;
    memset(&IN, 0, sizeof(IN));
}

static void fast(void)
{
    ce_knockc_fast(&K, &IN);
}

/* TEST(Knock, frequencyApproximation): the first harmonic, while the default is the second */
static void frequency_approximation(void)
{
    fnear(ce_swknock_bore_khz(78.0f), 7.3456f, 0.0001f);       /* EPS2D */
    mixf(ce_swknock_bore_khz(78.0f));
}

/* TEST(Knock, Retards) */
static void retards(void)
{
    int i;

    mock_start();
    K.cfg.retard_aggression = 10.0f;      /* aggression of 10% */
    K.cfg.suppress_min_tps = 0.0f;        /* disable the suppression for the test */
    fast();
    feq(ce_knockc_retard(&K), 0.0f);      /* no retard unless we knock */
    fast();                               /* the thresholds come from the mock */
    for (i = 0; i < 10; i++)              /* weak knocks: no response */
        (void)ce_knockc_sensed(&K, 0, 10.0f, 0u, 0.0f);
    feq(ce_knockc_retard(&K), 0.0f);
    /* a strong knock: 10% of the distance between the timing (0) and the minimum (-20) */
    CHECK(ce_knockc_sensed(&K, 0, 30.0f, 0u, 0.0f));
    feq(ce_knockc_retard(&K), 2.0f);
    /* tons of strong knocks: never over the configured limit */
    for (i = 0; i < 100; i++)
        (void)ce_knockc_sensed(&K, 0, 30.0f, 0u, 0.0f);
    feq(ce_knockc_retard(&K), 8.0f);
    mixf(ce_knockc_retard(&K));
    EQ(ce_knockc_count(&K), 101);
}

/* TEST(Knock, Reapply) */
static void reapply(void)
{
    const float period = CE_KNOCK_FAST_MS / 1000.0f;
    int i;

    mock_start();
    K.cfg.suppress_min_tps = 0.0f;
    fast();
    K.cfg.retard_aggression = 10.0f;
    K.cfg.retard_reapply_rate = 1.0f;     /* 1 degree/second */
    (void)ce_knockc_sensed(&K, 0, 30.0f, 0u, 0.0f);
    feq(ce_knockc_retard(&K), 2.0f);
    fast();                               /* reapplies 1 degree * the callback period */
    feq(ce_knockc_retard(&K), 2.0f - 1.0f * period);
    for (i = 0; i < 9; i++)               /* 10 updates in all */
        fast();
    feq(ce_knockc_retard(&K), 2.0f - 10.0f * 1.0f * period);
    mixf(ce_knockc_retard(&K) * 1000.0f);
    for (i = 0; i < 1000; i++)            /* a long time without knock */
        fast();
    feq(ce_knockc_retard(&K), 0.0f);
}

/* TEST(Knock, FuelTrim) */
static void fuel_trim(void)
{
    int i;

    mock_start();
    K.cfg.fuel_trim_aggression = 10.0f;
    K.cfg.fuel_trim = 30.0f;
    K.cfg.suppress_min_tps = 0.0f;
    fast();
    feq(ce_knockc_fuel_mult(&K), 1.0f);   /* no trim unless we knock */
    fast();
    for (i = 0; i < 10; i++)
        (void)ce_knockc_sensed(&K, 0, 10.0f, 0u, 0.0f);
    feq(ce_knockc_fuel_mult(&K), 1.0f);
    (void)ce_knockc_sensed(&K, 0, 30.0f, 0u, 0.0f);
    feq(ce_knockc_fuel_mult(&K), 1.03f);  /* 30% * 10% = 3% */
    for (i = 0; i < 100; i++)
        (void)ce_knockc_sensed(&K, 0, 30.0f, 0u, 0.0f);
    feq(ce_knockc_fuel_mult(&K), 1.3f);   /* never over the limit */
    mixf(ce_knockc_fuel_mult(&K) * 1000.0f);
}

/* TEST(Knock, FuelTrimReapply) */
static void fuel_trim_reapply(void)
{
    const float period = CE_KNOCK_FAST_MS / 1000.0f;
    const float trim = 1.03f;
    int i;

    mock_start();
    K.cfg.suppress_min_tps = 0.0f;
    fast();
    K.cfg.fuel_trim_aggression = 10.0f;
    K.cfg.fuel_trim_reapply_rate = 1.0f;  /* 1%/second */
    K.cfg.fuel_trim = 30.0f;
    (void)ce_knockc_sensed(&K, 0, 30.0f, 0u, 0.0f);
    feq(ce_knockc_fuel_mult(&K), trim);
    fast();                               /* reapplies 1% trim * the callback period */
    feq(ce_knockc_fuel_mult(&K), trim - 0.01f * period);
    for (i = 0; i < 9; i++)
        fast();
    feq(ce_knockc_fuel_mult(&K), trim - 10.0f * 0.01f * period);
    for (i = 0; i < 2000; i++)
        fast();
    feq(ce_knockc_fuel_mult(&K), 1.0f);
}

/* cefi: the real tables - threshold over rpm, gain over load and rpm per cylinder, the
   maximum retard over load and rpm, the suppression below a throttle position, the
   channel of each cylinder, and what a knock does to the outputs */
static void tables(void)
{
    ce_knockc_cfg c;
    ce_knock_tune t;
    int i, j;
    float s;

    /* rusEFI's defaults: aggression 20%, reapply 3 deg/s, suppression below 10%, a
       threshold of -20 dB everywhere, 2 degrees of maximum retard, rpm axes of
       setRpmTableBin */
    ce_knockc_cfg_defaults(&c, 6);
    feq(c.retard_aggression, 20.0f);
    feq(c.retard_reapply_rate, 3.0f);
    feq(c.suppress_min_tps, 10.0f);
    feq(c.fuel_trim, 0.0f);
    feq(c.base_noise[5], -20.0f);
    feq(c.max_retard[3][3], 2.0f);
    feq(c.detection_window_start, 20.0f);
    feq(c.sampling_duration, 45.0f);
    /* setRpmTableBin(knockNoiseRpmBins): 650, 800, 1100, ..., 4700, 7000 */
    feq(c.noise_rpm_bins[0], 650.0f);
    feq(c.noise_rpm_bins[1], 800.0f);
    feq(c.noise_rpm_bins[2], 1100.0f);
    feq(c.noise_rpm_bins[14], 4700.0f);
    feq(c.noise_rpm_bins[15], 7000.0f);
    /* the byte-sized axes: gain / max retard rpm bins are x100 and rounded (650 -> 700) */
    feq(c.gain_rpm_bins[0], 700.0f);
    feq(c.gain_rpm_bins[1], 800.0f);
    feq(c.gain_rpm_bins[2], 2200.0f);
    feq(c.gain_rpm_bins[5], 7000.0f);
    feq(c.gain_load_bins[3], 60.0f);
    feq(c.max_retard_load_bins[5], 100.0f);

    /* the tune round trip: raw in, real out, as rusEFI's scaled_channel reads */
    ce_knock_tune_defaults(&t);
    EQ(t.retard_aggression, 200);
    EQ(t.retard_reapply_rate, 30);
    EQ(t.max_retard[0][0], 8);
    EQ(t.base_noise[0], -40);
    EQ(t.gain_load_bins[1], 2);
    t.bank_mask = 0x0005u;                /* cylinders 1 and 3 on channel 2 */
    t.gains[1][2][3] = -7;
    t.fuel_trim_aggression = 55;          /* 5.5% */
    ce_knockc_cfg_load(&c, &t);
    EQ(ce_knockc_bank(&c, 0), 1);
    EQ(ce_knockc_bank(&c, 1), 0);
    EQ(ce_knockc_bank(&c, 2), 1);
    EQ(ce_knockc_bank(&c, 3), 0);
    EQ(ce_knockc_bank(&c, 12), 0);
    feq(c.gains[1][2][3], -7.0f);
    feq(c.fuel_trim_aggression, 5.5f);

    /* the threshold curve and max retard table */
    ce_knockc_cfg_defaults(&c, 4);
    for (i = 0; i < CE_KNOCK_NOISE; i++)
        c.base_noise[i] = -20.0f + (float)i;           /* -20 .. -5 */
    for (i = 0; i < CE_KNOCK_TABLE; i++)
        for (j = 0; j < CE_KNOCK_TABLE; j++)
            c.max_retard[i][j] = (float)(i + 2 * j);   /* [load][rpm] */
    c.max_retard_rpm_bins[0] = 0.0f;
    c.max_retard_rpm_bins[1] = 1000.0f;
    c.max_retard_rpm_bins[2] = 2000.0f;
    c.max_retard_rpm_bins[3] = 3000.0f;
    c.max_retard_rpm_bins[4] = 4000.0f;
    c.max_retard_rpm_bins[5] = 5000.0f;
    ce_knockc_init(&K, &c);
    IN.rpm = 1500.0f;
    IN.load = 30.0f;                      /* between rows 1 (20) and 2 (40) */
    IN.tps = 50.0f;
    /* threshold: rpm 1500 between bins 1100 (idx 2) and 1400 (idx 3)... bins are 650,
       800, 1100, 1400, 1700: between 1400 (idx 3) and 1700 (idx 4) */
    fnear(ce_knockc_threshold(&K, &IN), -20.0f + 3.0f + (1500.0f - 1400.0f) / 300.0f, 1e-4f);
    /* max retard: row 1.5, column 1.5: (1.5 + 3) = 4.5 */
    fnear(ce_knockc_max_retard(&K, &IN), 1.5f + 2.0f * 1.5f, 1e-4f);
    /* off the table's end it is clamped, as interpolate3d */
    IN.rpm = 20000.0f;
    IN.load = -5.0f;
    fnear(ce_knockc_max_retard(&K, &IN), 0.0f + 2.0f * 5.0f, 1e-4f);

    /* the suppression: below the throttle limit the retard and trim go and the
       thresholds stay at their last values; the first threshold is 100 */
    ce_knockc_init(&K, &c);
    feq(K.threshold, 100.0f);
    K.cfg.retard_aggression = 10.0f;
    K.cfg.fuel_trim = 20.0f;
    K.cfg.fuel_trim_aggression = 10.0f;
    K.cfg.suppress_min_tps = 10.0f;
    IN.rpm = 1500.0f;
    IN.load = 30.0f;
    IN.tps = 50.0f;
    IN.now_us = 1000000u;
    ce_knockc_fast(&K, &IN);
    fnear(K.threshold, ce_knockc_threshold(&K, &IN), 1e-6f);
    fnear(K.max_retard, 4.5f, 1e-4f);
    CHECK(!ce_knockc_sensed(&K, 0, -30.0f, IN.now_us, 5.0f));     /* below the threshold */
    CHECK(ce_knockc_sensed(&K, 1, 100.0f, IN.now_us, 5.0f));
    /* 5 deg base: 25 deg to the minimum, 10% of it = 2.5 deg */
    fnear(K.retard, 2.5f, 1e-5f);
    fnear(K.fuel_trim_mult, 0.02f, 1e-6f);
    EQ(K.cyl[1], 100);
    EQ(K.cyl[0], -30);
    feq(K.level, 100.0f);
    ce_knockc_fast(&K, &IN);
    CHECK(K.has_knock_recently);
    CHECK(K.has_retard_now);
    IN.now_us += 600000u;
    ce_knockc_fast(&K, &IN);
    CHECK(!K.has_knock_recently);         /* 0.5 s after */
    IN.tps = 5.0f;
    ce_knockc_fast(&K, &IN);
    feq(K.retard, 0.0f);
    feq(K.fuel_trim_mult, 0.0f);
    mixf(K.threshold);

    /* the gain table: +6 dB for cylinder 0 in the whole table, -50 dB for cylinder 1 */
    ce_knockc_cfg_defaults(&c, 4);
    for (i = 0; i < CE_KNOCK_TABLE; i++)
        for (j = 0; j < CE_KNOCK_TABLE; j++) {
            c.gains[0][i][j] = 6.0f;
            c.gains[1][i][j] = -50.0f;
        }
    ce_knockc_init(&K, &c);
    IN.tps = 50.0f;
    ce_knockc_fast(&K, &IN);              /* the threshold is -20 dB */
    CHECK(ce_knockc_sensed(&K, 0, -25.0f, 0u, 0.0f));   /* -25 + 6 = -19 > -20 */
    CHECK(!ce_knockc_sensed(&K, 2, -25.0f, 0u, 0.0f));
    CHECK(!ce_knockc_sensed(&K, 1, 20.0f, 0u, 0.0f));   /* 20 - 50 */
    /* the peak holds for 50 ms, then follows */
    s = ce_knockc_sensed(&K, 3, 10.0f, 1000000u, 0.0f) ? 1.0f : 0.0f;
    (void)ce_knockc_sensed(&K, 3, 5.0f, 1020000u, 0.0f);
    EQ(K.cyl[3], 10);
    (void)ce_knockc_sensed(&K, 3, 5.0f, 1060000u, 0.0f);
    EQ(K.cyl[3], 5);
    mixf(s);
    /* the sampling window: one degree's time times the window, on the cylinder's channel */
    c.bank[2] = 1u;
    {
        float seconds;

        EQ(ce_knockc_sampling(&c, 2, 1000.0f, &seconds), 1);
        fnear(seconds, 0.045f, 1e-6f);
        EQ(ce_knockc_sampling(&c, 0, 1000.0f, &seconds), 0);
    }
}

/* ------------------------------------------------------------ burst knock */

static ce_burst B;
static ce_burst_in BI;

static void setup_burst(float retard, float decay)
{
    ce_burst_cfg c;
    int i, j;

    ce_burst_cfg_defaults(&c);
    c.enabled = P_TRUE;
    c.decay_time = decay;
    for (i = 0; i < CE_BURST_RPM; i++)
        c.rpm_bins[i] = 1000.0f * (float)i;            /* setLinearCurve(bins, 0, 7000) */
    for (i = 0; i < CE_BURST_TPS_RATE; i++) {
        c.tps_rate_bins[i] = 200.0f * (float)i;        /* setLinearCurve(bins, 0, 1400) */
        for (j = 0; j < CE_BURST_RPM; j++)
            c.retard[i][j] = retard;
    }
    ce_burst_init(&B, &c);
    memset(&BI, 0, sizeof(BI));
    BI.lookback = 1.0f;                                /* tpsAccelLookback */
    BI.rpm = 3000.0f;
    BI.now_us = 5000000u;
}

static void feed_transient(float delta, p_bool above)
{
    BI.delta_tps = delta;
    BI.above_threshold = above;
    ce_burst_slow(&B, &BI);
}

static void move_s(float s)
{
    BI.now_us += (p_u64)ce_f2u(s * 1000000.0f);
}

static void burst_tests(void)
{
    ce_burst_cfg d;
    int y, x;

    /* TEST(BurstKnock, DefaultsAreDisabledWithZeroTable) */
    ce_burst_cfg_defaults(&d);
    CHECK(!d.enabled);
    feq(d.decay_time, 1.0f);
    for (y = 0; y < CE_BURST_TPS_RATE; y++) {
        feq(d.tps_rate_bins[y], (float)y * 150.0f);
        for (x = 0; x < CE_BURST_RPM; x++) {
            feq(d.rpm_bins[x], 800.0f + (float)x * 800.0f);
            feq(d.retard[y][x], 0.0f);
        }
    }
    ce_burst_init(&B, &d);
    memset(&BI, 0, sizeof(BI));
    BI.lookback = 1.0f;
    feed_transient(300.0f, P_TRUE);
    CHECK(!B.active);
    feq(ce_burst_retard(&B), 0.0f);

    /* TEST(BurstKnock, PullsTimingThenDecaysFromLastTransientSample) */
    setup_burst(10.0f, 2.0f);
    feed_transient(300.0f, P_TRUE);
    CHECK(B.active);
    feq(ce_burst_retard(&B), 10.0f);
    move_s(0.5f);
    feed_transient(0.0f, P_FALSE);
    fnear(ce_burst_retard(&B), 7.5f, 0.001f);
    move_s(0.5f);
    ce_burst_slow(&B, &BI);
    fnear(ce_burst_retard(&B), 5.0f, 0.001f);
    move_s(1.0f);
    ce_burst_slow(&B, &BI);
    CHECK(!B.active);
    feq(B.retard, 0.0f);
    feq(ce_burst_retard(&B), 0.0f);
    mixf(B.retard);

    /* TEST(BurstKnock, TransientRefreshesTableValueAndDecayTimer) */
    setup_burst(10.0f, 2.0f);
    feed_transient(300.0f, P_TRUE);
    move_s(5.0f);
    feed_transient(300.0f, P_TRUE);
    feq(ce_burst_retard(&B), 10.0f);
    /* track the current table value, even when it drops during a sustained transient */
    for (y = 0; y < CE_BURST_TPS_RATE; y++)
        for (x = 0; x < CE_BURST_RPM; x++)
            B.cfg.retard[y][x] = 6.0f;
    feed_transient(300.0f, P_TRUE);
    feq(ce_burst_retard(&B), 6.0f);
    move_s(1.0f);
    feed_transient(0.0f, P_FALSE);
    fnear(ce_burst_retard(&B), 3.0f, 0.001f);
    /* a new transient during the decay restores the table value and restarts the timer */
    feed_transient(300.0f, P_TRUE);
    feq(ce_burst_retard(&B), 6.0f);
    move_s(0.5f);
    feed_transient(0.0f, P_FALSE);
    fnear(ce_burst_retard(&B), 4.5f, 0.001f);

    /* TEST(BurstKnock, DisablingClearsRetardAndTelemetry) */
    setup_burst(10.0f, 2.0f);
    feed_transient(300.0f, P_TRUE);
    CHECK(B.active);
    B.cfg.enabled = P_FALSE;
    feed_transient(300.0f, P_TRUE);
    CHECK(!B.active);
    feq(ce_burst_retard(&B), 0.0f);
    feq(B.retard, 0.0f);
    feq(B.tps_rate, 0.0f);
    B.cfg.enabled = P_TRUE;
    feed_transient(0.0f, P_FALSE);
    feq(ce_burst_retard(&B), 0.0f);

    /* TEST(BurstKnock, ZeroOrNegativeCellsNeverAdvanceTiming) */
    for (x = 0; x < 2; x++) {
        float cell = x == 0 ? 0.0f : -5.0f;

        setup_burst(cell, 2.0f);
        feed_transient(300.0f, P_TRUE);
        CHECK(!B.active);
        feq(B.retard, 0.0f);
        feq(ce_burst_retard(&B), 0.0f);
    }

    /* TEST(BurstKnock, ZeroDecayReleasesImmediatelyAfterTransient) */
    setup_burst(10.0f, 0.0f);
    feed_transient(300.0f, P_TRUE);
    feq(ce_burst_retard(&B), 10.0f);
    feed_transient(0.0f, P_FALSE);
    CHECK(!B.active);
    feq(ce_burst_retard(&B), 0.0f);

    /* TEST(BurstKnock, InterpolatesRpmAndTpsRateWithLookbackFloor) */
    setup_burst(10.0f, 2.0f);
    for (y = 0; y < CE_BURST_TPS_RATE; y++)
        for (x = 0; x < CE_BURST_RPM; x++)
            B.cfg.retard[y][x] = (float)(x + 2 * y);
    BI.rpm = 2500.0f;
    BI.lookback = 0.2f;
    feed_transient(60.0f, P_TRUE);
    fnear(B.tps_rate, 300.0f, 0.001f);
    fnear(ce_burst_retard(&B), 5.5f, 0.001f);
    BI.lookback = 0.0f;
    feed_transient(0.3f, P_TRUE);
    fnear(B.tps_rate, 300.0f, 0.001f);
    fnear(ce_burst_retard(&B), 5.5f, 0.001f);
    mixf(B.tps_rate);
    mixf(ce_burst_retard(&B));
}

/* ------------------------------------------------------------ the signal path */

#define SRATE 218750.0f
static ce_swknock SK;
static ce_cplx FFTB[CE_SWKNOCK_FFT];
static float WIN[CE_SWKNOCK_FFT];
static p_u16 SAMP[CE_SWKNOCK_BUFFER];

/* a sine of amplitude amp counts at hz on a 2048 bias, as the board's AC-coupled
   amplified sensor; hz 0 is silence */
static void tone(float hz, float amp, unsigned n)
{
    unsigned i;
    float x;

    for (i = 0u; i < n; i++) {
        x = amp * ce_dsp_sinf(6.28318530717958647692f * hz * (float)i / SRATE);
        SAMP[i] = (p_u16)ce_f2i_round(2048.0f + x);
    }
}

static void signal_path(void)
{
    ce_swknock_cfg c;
    unsigned n;
    float db_in, db_off, db_none, expect;

    ce_swknock_cfg_defaults(&c);
    c.enable = P_TRUE;
    c.frequency = 7000.0f;
    c.sample_rate = SRATE;
    EQ(ce_swknock_init(&SK, &c, 0, 0), 0);
    CHECK(SK.ok);
    fnear(SK.frequency_hz, 7000.0f, 0.0f);
    /* the window: 45 degrees at 1000 us a degree is 45 ms: 9843 samples, over the buffer */
    EQ(ce_swknock_sample_count(&SK, 0.045f), CE_SWKNOCK_BUFFER);
    EQ(ce_swknock_sample_count(&SK, 0.0001f), 100);       /* below: 100 */
    EQ(ce_swknock_sample_count(&SK, 0.0045f), 984);       /* 984.375 samples, even */
    EQ(ce_swknock_sample_count(&SK, 0.00455f), 994);
    n = 1800u;
    /* a tone in the band, one far from it, silence */
    tone(7000.0f, 500.0f, n);
    db_in = ce_swknock_process(&SK, SAMP, n, 12);
    /* 500 counts = 0.403 V peak: a mean square of 0.0812 V^2 = -10.9 dB, within the
       band-pass's own settling */
    expect = 10.0f * 0.0f;                                /* placeholder to keep one scale */
    (void)expect;
    fnear(db_in, -10.9f, 1.0f);
    tone(1000.0f, 500.0f, n);
    db_off = ce_swknock_process(&SK, SAMP, n, 12);
    CHECK(db_off < db_in - 15.0f);
    tone(0.0f, 0.0f, n);
    db_none = ce_swknock_process(&SK, SAMP, n, 12);
    CHECK(db_none < -40.0f);
    EQ(ce_f2i_round(ce_swknock_process(&SK, SAMP, 0u, 12)), -100);
    mixf(db_in);
    mixf(db_off);
    mixf(db_none);

    /* from the bore: the second harmonic by default, the first when asked */
    ce_swknock_cfg_defaults(&c);
    c.enable = P_TRUE;
    c.bore = 78.0f;
    c.sample_rate = SRATE;
    EQ(ce_swknock_init(&SK, &c, 0, 0), 0);
    fnear(SK.frequency_hz, 2.0f * 7345.6f, 2.0f);
    c.double_frequency = P_FALSE;
    EQ(ce_swknock_init(&SK, &c, 0, 0), 0);
    fnear(SK.frequency_hz, 7345.6f, 1.0f);
    /* rusEFI: InvalidFrequencyIsRejectedWhenEnabled (7.5 Hz is below sample rate / 1000),
       IsIgnoredWhenDisabled */
    c.frequency = 7.5f;
    EQ(ce_swknock_init(&SK, &c, 0, 0), -1);
    CHECK(!SK.ok);
    c.enable = P_FALSE;
    EQ(ce_swknock_init(&SK, &c, 0, 0), 0);
    c.enable = P_TRUE;
    c.frequency = 200000.0f;              /* above the filter's range: the biquad refuses */
    EQ(ce_swknock_init(&SK, &c, 0, 0), -1);

    /* the knock level into the controller: the dB of the window is the dBv sensed */
    {
        ce_knockc_cfg kc;

        ce_swknock_cfg_defaults(&c);
        c.enable = P_TRUE;
        c.frequency = 7000.0f;
        c.sample_rate = SRATE;
        EQ(ce_swknock_init(&SK, &c, 0, 0), 0);
        ce_knockc_cfg_defaults(&kc, 4);
        ce_knockc_init(&K, &kc);
        K.threshold = -20.0f;
        tone(7000.0f, 500.0f, n);
        CHECK(ce_knockc_sensed(&K, 0, ce_swknock_process(&SK, SAMP, n, 12), 1000u, 10.0f));
        tone(0.0f, 0.0f, n);
        CHECK(!ce_knockc_sensed(&K, 1, ce_swknock_process(&SK, SAMP, n, 12), 1000u, 10.0f));
    }
}

static void spectrogram(void)
{
    ce_swknock_cfg c;
    unsigned i, w;
    p_u32 best = 0u;
    unsigned best_word = 0u, best_byte = 0u;
    unsigned bin = 25u;
    float hz;

    ce_swknock_cfg_defaults(&c);
    c.enable = P_TRUE;
    c.frequency = 5340.0f;
    c.sample_rate = SRATE;
    c.spectrogram = P_TRUE;
    EQ(ce_swknock_init(&SK, &c, FFTB, WIN), 0);
    /* the bin nearest 4 kHz: 218750 / 1024 = 213.6 Hz a bin, bin 19 = 4058 Hz */
    EQ(SK.start_index, 19);
    EQ(SK.freq_start, 4058);
    /* rusEFI takes the step from the integer start (4058), not the bin's 4058.8: 214.46 */
    fnear(SK.freq_step, 214.46f, 0.01f);
    fnear(WIN[0], 6.0e-5f, 1e-5f);        /* blackman-harris: 0.00006 at the ends */
    fnear(WIN[512], 1.0f, 0.001f);
    /* a tone on bin 25 */
    hz = (float)bin * SRATE / (float)CE_SWKNOCK_FFT;
    for (i = 0u; i < CE_SWKNOCK_FFT; i++)
        SAMP[i] = (p_u16)ce_f2i_round(2048.0f + 13.0f * ce_dsp_sinf(6.28318530717958647692f * hz * (float)i / SRATE));
    ce_swknock_spectrum(&SK, SAMP, 12, 1, 3);
    EQ(SK.spectrum_chan_cyl, 0x0103);
    /* the strongest of the 64 bins is bin 25: word (25 - 19) / 4 = 1, byte 2 (bits 15..8) */
    for (w = 0u; w < CE_SWKNOCK_WORDS; w++) {
        unsigned k;

        for (k = 0u; k < 4u; k++) {
            p_u32 v = (SK.spectrum[w] >> (24u - 8u * k)) & 0xFFu;

            if (v > best) {
                best = v;
                best_word = w;
                best_byte = k;
            }
        }
    }
    EQ(best_word, 1);
    EQ(best_byte, 2);
    CHECK(best > 100u);
    t_mix_u32(SK.spectrum[1]);
    t_mix_u32(SK.spectrum[5]);
    /* the filtered variant goes through the band-pass first */
    SK.cfg.spectrogram_filter = P_TRUE;
    (void)ce_swknock_process(&SK, SAMP, CE_SWKNOCK_FFT, 12);
    ce_swknock_spectrum(&SK, SAMP, 12, 0, 0);
    t_mix_u32(SK.spectrum[1]);
    EQ(SK.spectrum_chan_cyl, 0);
    /* the level conversion: 0..255 */
    EQ(ce_swknock_to_db(0.0f), 0);
    EQ(ce_swknock_to_db(1.0e6f), 255);
    EQ(ce_swknock_to_db(1.0f), 40);       /* 200 log10(1) + 40 */
}

void test_knockc(void)
{
    frequency_approximation();
    retards();
    reapply();
    fuel_trim();
    fuel_trim_reapply();
    tables();
    burst_tests();
    signal_path();
    spectrogram();
}
