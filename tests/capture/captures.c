/* captures.c - rusEFI's real-engine trigger capture tests, run on cefi's trigger library
 * (host test program, portable C; run by tests/captures_test.sh from ./build.sh test).
 *
 * Translated from rusEFI unit_tests/tests/trigger/test_real_*.cpp at 4185dc5, (C) rusEFI
 * contributors, GPL v3 (each test names its source). The captures in
 * tests/fixtures/captures are copied unchanged from rusEFI
 * unit_tests/tests/trigger/resources at 4185dc5 (renamed where noted in the scenario
 * table); see tests/fixtures/captures/README.
 *
 * Each capture is replayed through cap.c, which reads the CSV exactly as rusEFI's
 * CsvReader does and drives cefi's decoder (ce_tdec) with the engine around it that
 * rusEFI's tests run: the trigger input path, rpm calculator, instant rpm and the trigger
 * warnings. The tests assert the decoder-level values rusEFI asserts, with rusEFI's
 * numbers. What rusEFI asserts beyond that (VVT position, phase sync from the cam,
 * injection/ignition warnings) is listed in a comment at each test: cefi's library has
 * no cam/VVT decoding yet.
 *
 * Every number was also checked against rusEFI itself: the same captures were replayed
 * through rusEFI's EngineTestHelper (4185dc5) with a line-by-line trace of sync state,
 * event index, sync counter, error counters, rpm, spinning state, tooth angle error and
 * warnings, and `trigcap trace NAME` prints the same trace from cefi. They were identical
 * for every scenario here (see each test for the few lines rusEFI's cam input changes).
 *
 *   build/trigcap [fixtures-dir]            run the tests
 *   build/trigcap trace NAME [fixtures-dir] print the per-line trace of one scenario
 */
#include <stdio.h>
#include <string.h>
#include "cap.h"
#include "ce_tt.h"

static const char *fixdir = "tests/fixtures/captures";
static int checks, failures;
static const char *cur_test = "";

static void check(int ok, const char *what, double got, double want)
{
    checks++;
    if (!ok) {
        failures++;
        printf("FAIL %s: %s: got %.4f, want %.4f\n", cur_test, what, got, want);
    }
}

#define EQ(what, got, want) check((long)(got) == (long)(want), what, (double)(got), (double)(want))
#define NEAR(what, got, want, tol) \
    check((double)(got) - (double)(want) <= (double)(tol) && \
          (double)(want) - (double)(got) <= (double)(tol), what, (double)(got), (double)(want))
#define TRUE_(what, cond) check((cond) != 0, what, (double)((cond) != 0), 1.0)

/* ---- scenarios: one capture with the set-up of one rusEFI test ---------------------- */

typedef struct scen {
    const char *name;
    const char *file;          /* in fixdir */
    int engine;                /* CAP_ET_*: EngineTestHelper(engine_type_e) */
    int trigger;               /* setTriggerType, -1: the engine type's */
    int tcount, vcount;        /* CsvReader(triggerCount, vvtCount) */
    p_bool reverse;            /* open(file, REVERSE_ORDER) */
    p_bool flip;               /* flipOnRead */
    p_bool helper;             /* RealTriggerHelper: isFasterEngineSpinUpEnabled, alwaysInstantRpm */
    p_bool instant;            /* the test sets alwaysInstantRpm */
    int reading_offset;        /* readingOffset */
    int setup;                 /* extra settings, see apply_setup */
} scen;

#define S_NONE 0
#define S_INV1 1               /* invertPrimaryTriggerSignal */
#define S_INV12 2              /* invertPrimaryTriggerSignal, invertSecondaryTriggerSignal */
#define S_RENIX 3              /* rusEFI CSV log layout: Time column 6 in ms, normalized */
#define S_KAWA 4               /* 8-1 toothed wheel on the crank, normalized time */
#define S_KAWA_GAPS 5          /* the same with the widened gap override */
#define S_MAXIMA1 6            /* timestampOffset -38.837777 */
#define S_MAXIMA2 7            /* timestampOffset -45.321360 */
#define S_CAS24 8              /* rpmCalculator.onSlowCallback() after every line */
#define S_NO_FAST 9            /* isFasterEngineSpinUpEnabled = false */
#define S_NOISY 10             /* 36-2 toothed wheel, globalTriggerAngleOffset 155 */

static const scen scens[] = {
    /* Mazda Miata */
    { "na3", "cranking_na_3.csv", CAP_ET_MIATA_NA6, -1, 2, 0, 1, 0, 0, 1, 0, S_NONE },
    { "na4", "cranking_na_4.csv", CAP_ET_MIATA_NA6, -1, 2, 0, 1, 0, 0, 1, 0, S_NONE },
    { "nb2_good", "nb2-cranking-good.csv", CAP_ET_MIATA_NB2, -1, 1, 1, 0, 0, 0, 1, 0, S_NONE },
    { "nb2_missinj", "nb2-cranking-good-missing-injector-1.csv", CAP_ET_MIATA_NB2, -1, 1, 1, 0, 0, 0, 1, 0, S_NONE },
    { "nb2_revd1", "nb2_rev-d-1.csv", CAP_ET_MIATA_NB2, -1, 1, 1, 0, 0, 0, 1, 0, S_NONE },
    { "nb2_revd2", "nb2_rev-d-2.csv", CAP_ET_MIATA_NB2, -1, 1, 1, 0, 0, 0, 1, 0, S_NONE },
    { "nb2_revd3", "nb2_rev-d-3.csv", CAP_ET_MIATA_NB2, -1, 1, 1, 0, 0, 0, 1, 0, S_NONE },
    { "nb2_revd4", "nb2_rev-d-4.csv", CAP_ET_MIATA_NB2, -1, 1, 1, 0, 0, 0, 1, 0, S_NONE },
    /* RealTriggerHelper tests */
    { "gm24x", "gm_24x_cranking.csv", CAP_ET_TEST_ENGINE, CE_TT_GM_24x_5, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "4b11", "4b11-running.csv", CAP_ET_TEST_ENGINE, CE_TT_36_2_1, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "4b11_doubled", "4b11-running-doubled-edge.csv", CAP_ET_TEST_ENGINE, CE_TT_36_2_1, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "arctic", "arctic-cat.csv", CAP_ET_TEST_ENGINE, CE_TT_ARCTIC_CAT, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "k24_1", "cranking_honda_k24a2_no_plugs.csv", CAP_ET_TEST_ENGINE, CE_TT_HONDA_K_CRANK_12_1, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "k24_2", "cranking_honda_k24a2_no_plugs_2.csv", CAP_ET_TEST_ENGINE, CE_TT_HONDA_K_CRANK_12_1, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "jeep", "jeep_36_2_2_crank_only.csv", CAP_ET_TEST_ENGINE, CE_TT_JEEP_EVD_36_2_2, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "coyote_in", "ford-coyote-intake-cam.csv", CAP_ET_TEST_ENGINE, CE_TT_VVT_FORD_COYOTE, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "coyote_ex", "ford-coyote-exhaust-cam.csv", CAP_ET_TEST_ENGINE, CE_TT_VVT_FORD_COYOTE, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "coyote_ex_inv", "ford-coyote-exhaust-cam.csv", CAP_ET_TEST_ENGINE, CE_TT_VVT_FORD_COYOTE, 1, 0, 0, 1, 1, 1, 0, S_NONE },
    { "k6a_noplugs", "suzuki-k6a-ea21r-cranking-no-spark-plugs.csv", CAP_ET_TEST_ENGINE, CE_TT_SUZUKI_K6A, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "k6a_plugs", "suzuki-k6a-ea21r-cranking-with-spark-plugs.csv", CAP_ET_TEST_ENGINE, CE_TT_SUZUKI_K6A, 1, 0, 0, 0, 1, 1, 0, S_NONE },
    { "subaru_crank_only", "subaru_6_7_crank_first.csv", CAP_ET_TEST_ENGINE, CE_TT_SUBARU_7_6_CRANK, 1, 0, 0, 0, 1, 1, 0, S_INV1 },
    { "subaru_default", "subaru_6_7.csv", CAP_ET_TEST_ENGINE, CE_TT_SUBARU_7_6, 2, 0, 0, 0, 1, 1, 0, S_INV12 },
    { "subaru_wot", "subaru_6_7_wot.csv", CAP_ET_TEST_ENGINE, CE_TT_SUBARU_7_6, 2, 0, 0, 0, 1, 1, 0, S_INV12 },
    { "subaru_cam7", "subaru_6_7.csv", CAP_ET_TEST_ENGINE, CE_TT_VVT_SUBARU_7_WITHOUT_6, 1, 0, 0, 0, 1, 1, 0, S_INV1 },
    /* plain EngineTestHelper tests */
    { "vw", "nick_1.csv", CAP_ET_VW_ABA, CE_TT_60_2_WRONG_POLARITY, 1, 0, 0, 0, 0, 1, 0, S_NONE },
    { "hr_plugs", "nissan-HR12DDR-with-spark-plugs.csv", CAP_ET_TEST_ENGINE, CE_TT_NISSAN_HR, 1, 0, 0, 0, 0, 0, 0, S_NONE },
    { "hr_noplugs", "nissan-HR12DDR-no-spark-plugs.csv", CAP_ET_TEST_ENGINE, CE_TT_NISSAN_HR, 1, 0, 0, 0, 0, 0, 0, S_NONE },
    { "hr_4s", "nissan-HR12DDR-with-spark-plugs-4-seconds.csv", CAP_ET_TEST_ENGINE, CE_TT_NISSAN_HR, 1, 0, 0, 0, 0, 0, 0, S_NONE },
    { "hr_vvt_in", "hr12-vvt-in-16s.csv", CAP_ET_TEST_ENGINE, CE_TT_NISSAN_HR_CAM_IN, 1, 0, 0, 0, 0, 0, 0, S_NONE },
    { "6g75_noplugs", "6g75-without-spark-crank.csv", CAP_ET_TEST_ENGINE, CE_TT_36_2_1_1, 1, 0, 0, 0, 0, 0, 0, S_NONE },
    { "6g75_plugs", "6g75-withsparkplugs-cranking.csv", CAP_ET_TEST_ENGINE, CE_TT_36_2_1_1, 1, 0, 0, 0, 0, 0, 0, S_NONE },
    { "phaser1", "chrysler-phaser.csv", CAP_ET_TEST_ENGINE, CE_TT_CHRYSLER_PHASER_v8, 1, 0, 0, 0, 0, 0, 0, S_NONE },
    { "phaser2", "chrysler_phaser_good392log.csv", CAP_ET_TEST_ENGINE, CE_TT_CHRYSLER_PHASER_v8, 1, 0, 0, 0, 0, 0, 1, S_NONE },
    { "neon_cam", "neonsrt4.csv", CAP_ET_TEST_ENGINE, CE_TT_DODGE_NEON_2003_CAM, 1, 0, 0, 0, 0, 1, 0, S_NONE },
    { "neon_crank", "neonsrt4.csv", CAP_ET_TEST_ENGINE, CE_TT_DODGE_NEON_2003_CRANK, 1, 0, 0, 0, 0, 1, 1, S_NONE },
    { "4g93_on11", "4g93-cranking.csv", CAP_ET_TEST_ENGINE, CE_TT_MAZDA_MIATA_NA, 2, 0, 0, 0, 0, 0, 0, S_NONE },
    { "4g93_camonly", "4g93-cranking-cam-only.csv", CAP_ET_TEST_ENGINE, CE_TT_MITSU_4G63_CAM, 1, 0, 0, 0, 0, 1, 0, S_NONE },
    { "bqs_longer", "BQS-longer.csv", CAP_ET_BOSCH_QS, -1, 1, 0, 0, 1, 0, 0, 0, S_NONE },
    /* rusEFI copies this one from unit_tests/tests/ignition_injection/resources */
    { "bqs_hd3", "hd-req-sync_3.csv", CAP_ET_BOSCH_QS, -1, 1, 0, 0, 1, 0, 0, 1, S_NONE },
    { "renix1", "renix_44_2_2.csv", CAP_ET_TEST_ENGINE, CE_TT_RENIX_44_2_2, 1, 0, 0, 0, 0, 1, 0, S_RENIX },
    { "renix2", "renix_44_2_2.csv-another-one.csv", CAP_ET_TEST_ENGINE, CE_TT_RENIX_44_2_2, 1, 0, 0, 0, 0, 1, 0, S_RENIX },
    /* rusEFI's kawasaki_8-1_trigger_teeth_logs/{with,without} spark plug/re_NN.teeth */
    { "kawa10", "kawasaki_8-1_with_spark_plug_re_10.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA },
    { "kawa11", "kawasaki_8-1_with_spark_plug_re_11.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA },
    { "kawa12", "kawasaki_8-1_with_spark_plug_re_12.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA },
    { "kawa18", "kawasaki_8-1_without_spark_plug_re_18.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA },
    { "kawa19", "kawasaki_8-1_without_spark_plug_re_19.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA },
    { "kawa20", "kawasaki_8-1_without_spark_plug_re_20.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA },
    { "kawa10g", "kawasaki_8-1_with_spark_plug_re_10.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA_GAPS },
    { "kawa11g", "kawasaki_8-1_with_spark_plug_re_11.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA_GAPS },
    { "kawa12g", "kawasaki_8-1_with_spark_plug_re_12.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA_GAPS },
    { "kawa18g", "kawasaki_8-1_without_spark_plug_re_18.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA_GAPS },
    { "kawa19g", "kawasaki_8-1_without_spark_plug_re_19.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA_GAPS },
    { "kawa20g", "kawasaki_8-1_without_spark_plug_re_20.teeth", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 1, 1, 0, S_KAWA_GAPS },
    { "maxima1", "gen2-VQ35DE-2010-Nissan-Maxima.teeth", CAP_ET_NISSAN_VQ, -1, 1, 1, 0, 0, 1, 1, 0, S_MAXIMA1 },
    { "maxima2", "gen2-VQ35DE-2010-Nissan-Maxima-2.teeth", CAP_ET_NISSAN_VQ, -1, 1, 1, 0, 0, 1, 1, 0, S_MAXIMA2 },
    /* with a cam input rusEFI decodes (this replay reads its column and ignores it) */
    { "cas24", "cas_nissan_24_plus_1.csv", CAP_ET_TEST_ENGINE, CE_TT_12_TOOTH_CRANK, 1, 1, 0, 0, 1, 1, 0, S_CAS24 },
    { "4g93", "4g93-cranking.csv", CAP_ET_TEST_ENGINE, CE_TT_MITSU_4G63_CRANK, 1, 1, 0, 0, 1, 1, 0, S_NONE },
    { "k20", "civic-K20-cranking.csv", CAP_ET_HONDA_K, -1, 1, 2, 0, 0, 0, 0, 0, S_NONE },
    { "vq40", "nissan_vq40_cranking-1.csv", CAP_ET_NISSAN_VQ, -1, 1, 2, 0, 0, 1, 1, 0, S_NO_FAST },
    { "subaru_sep", "subaru_6_7_crank_first.csv", CAP_ET_TEST_ENGINE, CE_TT_SUBARU_7_6_CRANK, 1, 1, 0, 0, 1, 1, 0, S_INV1 },
    { "subaru_rev", "subaru_6_7_rev.csv", CAP_ET_TEST_ENGINE, CE_TT_SUBARU_7_6_CRANK, 1, 1, 0, 0, 1, 1, 0, S_NONE },
    /* noisy-trigger tests: rusEFI asserts only ignition (dwell) results on these */
    { "noisy1", "noisy-trigger-1.csv", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 0, 1, 0, S_NOISY },
    { "noisy1n", "noisy-trigger-1.csv", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 0, 0, 0, S_NOISY },
    { "noisy2", "noisy-trigger-2.csv", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 0, 1, 0, S_NOISY },
    { "noisy3", "noisy-trigger-3.csv", CAP_ET_TEST_ENGINE, CE_TT_TOOTHED_WHEEL, 1, 0, 0, 0, 0, 1, 0, S_NOISY },
    { NULL, NULL, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }
};

static const scen *find_scen(const char *name)
{
    int i;
    for (i = 0; scens[i].name; i++)
        if (strcmp(scens[i].name, name) == 0)
            return &scens[i];
    return NULL;
}

static void apply_setup(int setup, cap_cfg *c, cap_reader *r)
{
    switch (setup) {
    case S_INV1:
        c->invert1 = P_TRUE;
        break;
    case S_INV12:
        c->invert1 = P_TRUE;
        c->invert2 = P_TRUE;
        break;
    case S_RENIX:                          /* PriLevel,SecLevel,Trigger,Sync,Coil,Injector,Time,ToothTime */
        r->reading_offset = 0;
        r->ts_column = 6;
        r->ts_scale = 0.001;
        r->normalize = P_TRUE;
        break;
    case S_KAWA_GAPS:
        c->gap_override = 2;
        c->gap_from[0] = 1.7f;
        c->gap_to[0] = 4.2f;
        c->gap_from[1] = 0.4f;
        c->gap_to[1] = 1.4f;
        /* fall through */
    case S_KAWA:
        r->normalize = P_TRUE;
        c->skipped_wheel_on_cam = P_FALSE;
        c->custom_total = 8;
        c->custom_skipped = 1;
        break;
    case S_MAXIMA1:
        r->ts_offset = -38.837777;
        break;
    case S_MAXIMA2:
        r->ts_offset = -45.321360;
        break;
    case S_NO_FAST:
        c->fast_spin_up = P_FALSE;
        break;
    case S_NOISY:
        c->trigger_offset = 155.0f;
        c->custom_total = 36;
        c->custom_skipped = 2;
        break;
    default:
        break;
    }
}

typedef void (*line_fn)(cap_engine *e, cap_reader *r, void *ctx);

static cap_engine eng;

/* rusEFI's EngineTestHelper + setTriggerType for a scenario, without the capture */
static void init_engine(const scen *s, cap_reader *r)
{
    cap_cfg c;

    cap_cfg_default(&c, s->engine);
    if (s->helper) {
        c.fast_spin_up = P_TRUE;
        c.instant_rpm = P_TRUE;
    }
    if (s->instant)
        c.instant_rpm = P_TRUE;
    apply_setup(s->setup, &c, r);
    if (s->trigger >= 0)
        c.trigger_type = s->trigger;
    cap_engine_init(&eng, &c);
}

/* replays the scenario's capture; fresh: set the engine up first (else keep running the
   one there, as a second CsvReader on the same EngineTestHelper does); offset: the
   CsvReader's timestampOffset. Returns 0 if the capture is missing. */
static int replay(const char *name, p_bool fresh, double offset, line_fn on_line, void *ctx,
    FILE *trace)
{
    const scen *s = find_scen(name);
    cap_reader r;
    char path[512];

    if (s == NULL) {
        printf("FAIL %s: no scenario %s\n", cur_test, name);
        failures++;
        return 0;
    }
    if (strlen(fixdir) + strlen(s->file) + 2 > sizeof(path))
        return 0;
    strcpy(path, fixdir);
    strcat(path, "/");
    strcat(path, s->file);
    if (!cap_open(&r, path, s->tcount, s->vcount, s->reverse, offset)) {
        printf("FAIL %s: cannot open %s\n", cur_test, path);
        failures++;
        return 0;
    }
    r.flip = s->flip;
    r.reading_offset = s->reading_offset;
    if (fresh)
        init_engine(s, &r);
    else
        apply_setup(s->setup, &eng.cfg, &r);
    eng.trace = trace;
    while (cap_more(&r)) {
        cap_process(&r, &eng);
        if (s->setup == S_CAS24)
            cap_slow_callback(&eng);
        if (on_line)
            on_line(&eng, &r, ctx);
    }
    cap_close(&r);
    return 1;
}

static int run(const char *name, line_fn on_line, void *ctx)
{
    cur_test = name;
    return replay(name, P_TRUE, 0.0, on_line, ctx, NULL);
}

/* what the tests watch line by line (RealTriggerHelper's first rpm, EngineCsvReader's
   assertFirstRpm / gotSync, the k6a and kawasaki loops, the angle error checks) */
typedef struct track {
    int first_rpm_line;          /* -1: none yet */
    float first_rpm;
    int first_sync_line;
    float sync_rpm;
    float max_rpm;
    int angle_from_line;         /* check |triggerToothAngleError| < angle_limit from here */
    float angle_limit;
    int bad_angles;
    float worst_angle;
    /* runK6aCranking */
    p_u32 errors;
    int prev_sync;
    int run, full_cycles, longest_run;
    float cyc_min_rpm, cyc_max_rpm;
} track;

static void track_init(track *t, int angle_from_line, float angle_limit)
{
    memset(t, 0, sizeof(*t));
    t->first_rpm_line = -1;
    t->first_sync_line = -1;
    t->angle_from_line = angle_from_line;
    t->angle_limit = angle_limit;
    t->cyc_min_rpm = 1e6f;
}

static void track_line(cap_engine *e, cap_reader *r, void *ctx)
{
    track *t = (track *)ctx;
    float a = e->angle_error;
    p_bool new_error;

    if (t->first_rpm_line < 0 && (e->rpm > 0.0f || e->rpm < 0.0f)) {
        t->first_rpm_line = r->line;
        t->first_rpm = e->rpm;
    }
    if (t->first_sync_line < 0 && e->dec.synced) {
        t->first_sync_line = r->line;
        t->sync_rpm = e->rpm;
    }
    if (e->rpm > t->max_rpm)
        t->max_rpm = e->rpm;
    if (t->angle_from_line >= 0 && r->line >= t->angle_from_line
            && !(a < t->angle_limit && a > -t->angle_limit)) {
        t->bad_angles++;
        if ((a < 0.0f ? -a : a) > (t->worst_angle < 0.0f ? -t->worst_angle : t->worst_angle))
            t->worst_angle = a;
    }
    new_error = e->dec.total_errors != t->errors;
    if (new_error) {
        t->errors = e->dec.total_errors;
        t->run = 0;
    }
    if (e->dec.sync_counter > t->prev_sync && !new_error) {
        t->full_cycles++;
        t->run++;
        if (t->run > t->longest_run)
            t->longest_run = t->run;
        if (e->rpm < t->cyc_min_rpm)
            t->cyc_min_rpm = e->rpm;
        if (e->rpm > t->cyc_max_rpm)
            t->cyc_max_rpm = e->rpm;
    }
    t->prev_sync = e->dec.sync_counter;
}

static void rpm_is(long want)
{
    EQ("round(rpm)", cap_rpm_round(&eng), want);
}

static void warnings_are(int n, int w0, int w1)
{
    EQ("trigger warnings", eng.warn_n, n);
    if (n > 0 && eng.warn_n > 0)
        EQ("first warning", eng.warn[0], w0);
    if (n > 1 && eng.warn_n > 1)
        EQ("second warning", eng.warn[1], w1);
}

/* tooManyTeethCounter after set-up: rusEFI's also counts the set-up's sync point searches
   (the engine type's trigger, then setTriggerType's); cefi searches once. So the tests
   compare what the replay adds, rusEFI's total minus its count right after set-up. */
static p_u32 replay_too_many_teeth(void)
{
    return eng.too_many_teeth - eng.init_too_many_teeth;
}

static void first_rpm_is(const track *t, int line, float rpm, float tol)
{
    EQ("first rpm line", t->first_rpm_line, line);
    NEAR("first rpm", t->first_rpm, rpm, tol);
}

/* ---- Mazda Miata ------------------------------------------------------------------- */

/* test_real_cranking_miata_NA.cpp: cranking.realCrankingFromFile */
static int na3_at[4] = { 11, 12, 54, 84 };
static long na3_rpm[4] = { 0, 228, 261, 738 };

static void na3_line(cap_engine *e, cap_reader *r, void *ctx)
{
    int i;
    (void)ctx;
    for (i = 0; i < 4; i++) {
        if (r->line == na3_at[i]) {
            EQ("round(rpm) at checkpoint", cap_rpm_round(e), na3_rpm[i]);
            if (i == 0)
                EQ("warnings at line 11", e->warn_n, 0);
        }
    }
}

static void test_na(void)
{
    /* readLine() also runs periodicSlowCallback: nothing in it reaches the rpm here */
    if (run("na3", na3_line, NULL)) {
        warnings_are(0, 0, 0);
        rpm_is(191);
    }
    /* cranking.naCrankFromFile */
    if (run("na4", NULL, NULL)) {
        warnings_are(0, 0, 0);
        rpm_is(669);
    }
}

/* test_real_cranking_miata_na6.cpp: cranking.hardcodedRealCranking (events from
   na_cranking4.logicdata; channel 0 primary, 1 secondary; fall = !rising) */
typedef struct na_event {
    double ts;
    int channel;
    int fall;
    long rpm;                    /* -1: not checked after this event */
} na_event;

static const na_event na_events[] = {
    { 0.597303, 1, 0, -1 }, { 0.69078225, 1, 1, -1 }, { 0.753783, 0, 1, -1 },
    { 0.79334275, 1, 0, -1 }, { 0.85266675, 1, 1, -1 }, { 0.93424725, 0, 1, -1 },
    { 0.9441, 1, 0, -1 }, { 0.98209725, 0, 0, -1 }, { 0.99523975, 1, 1, -1 },
    { 1.076422, 1, 0, -1 }, { 1.125428, 1, 1, -1 }, { 1.194742, 0, 1, -1 },
    { 1.20417975, 1, 0, -1 }, { 1.25380075, 1, 1, -1 }, { 1.30114225, 0, 1, -1 },
    { 1.3341915, 1, 0, -1 }, { 1.383534, 1, 1, -1 }, { 1.45352675, 0, 1, -1 },
    { 1.46291525, 1, 0, 0 },
    /* sync point */
    { 1.49939025, 0, 0, 239 }, { 1.511785, 1, 1, 234 }, { 1.5908545, 1, 0, 231 },
    { 1.6399845, 1, 1, 234 }, { 1.70975875, 0, 1, 225 }, { 1.7194455, 1, 0, 231 },
    { 1.7697125, 1, 1, 231 }, { 1.817179, 0, 1, 217 }, { 1.8511055, 1, 0, 225 },
    { 1.9011835, 1, 1, 243 }, { 1.97691675, 0, 1, 207 }, { 1.9822455, 1, 0, 226 },
    /* second sync point */
    { 2.001249, 0, 0, 277 }, { 2.0070235, 1, 1, -1 }, { 2.04448175, 1, 0, -1 },
    { 2.06135875, 1, 1, -1 }, { 2.08529325, 0, 1, -1 }, { 2.089132, 1, 0, -1 },
    { 2.107152, 1, 1, -1 }, { 2.12253625, 0, 1, -1 }, { 2.136714, 1, 0, -1 },
    { 2.1560195, 1, 1, -1 }, { 2.18365925, 0, 1, -1 }, { 2.188138, 1, 0, 571 },
    /* third sync point */
    { 2.20460875, 0, 0, 570 }, { 2.20940075, 1, 1, -1 }, { 2.2446445, 1, 0, -1 },
    { 2.26826475, 1, 1, -1 }, { 2.30276125, 0, 1, -1 }, { 2.308357, 1, 0, -1 },
    { 2.33551175, 1, 1, -1 }, { 2.3601205, 0, 1, -1 }, { 2.382952, 1, 0, -1 },
    { 2.41535525, 1, 1, -1 }, { 2.45321725, 0, 1, -1 }, { 2.4577005, 1, 0, -1 },
    { 2.47348125, 0, 0, -1 }, { 2.47796125, 1, 1, -1 }, { 2.51159275, 1, 0, -1 },
    { 2.533664, 1, 1, -1 }, { 2.56564675, 0, 1, -1 }, { 2.57087425, 1, 0, -1 },
    { 2.59612075, 1, 1, -1 }, { 2.61853375, 0, 1, -1 }, { 2.6365195, 1, 0, -1 },
    { 2.6573605, 1, 1, -1 }, { 2.68447975, 0, 1, -1 }, { 2.68829075, 1, 0, -1 },
    { 2.701797, 0, 0, -1 }, { 2.705553, 1, 1, -1 }, { 2.73171175, 1, 0, -1 },
    { 2.7466575, 1, 1, -1 }, { 2.76736375, 0, 1, -1 }, { 2.770612, 1, 0, -1 },
    { 2.7848735, 1, 1, -1 }, { 2.79669, 0, 1, -1 }, { 2.808129, 1, 0, -1 },
    { 2.8232045, 1, 1, -1 }, { 2.84438125, 0, 1, -1 }, { 2.847948, 1, 0, -1 },
    { 2.86067075, 0, 0, -1 }, { 2.8642345, 1, 1, -1 }, { 2.89112225, 1, 0, -1 },
    { 2.9089625, 1, 1, -1 }, { 2.93429275, 0, 1, -1 }, { 2.93850475, 1, 0, -1 },
    { 2.958108, 1, 1, -1 }, { 2.974461, 0, 1, -1 }, { 2.98846325, 1, 0, -1 },
    { 3.00650825, 1, 1, -1 }, { 3.031735, 0, 1, 623 }
};

static void test_na_hardcoded(void)
{
    const scen *s = find_scen("na3");     /* FRANKENSO_MIATA_NA6_MAP, alwaysInstantRpm */
    cap_reader none;
    size_t i;

    cur_test = "hardcodedRealCranking";
    memset(&none, 0, sizeof(none));
    init_engine(s, &none);
    for (i = 0; i < sizeof(na_events) / sizeof(na_events[0]); i++) {
        const na_event *ev = &na_events[i];
        cap_edge_us(&eng, (long)(1000000.0 * ev->ts), ev->channel, ev->fall ? P_FALSE : P_TRUE);
        if (ev->rpm >= 0)
            EQ("round(rpm) after event", cap_rpm_round(&eng), ev->rpm);
    }
    warnings_are(0, 0, 0);
}

/* test_real_nb2_cranking.cpp. Not here (cam): VVT position 4.2627 / -2.5231,
   phaseResyncCounter 2, CUSTOM_CAM_TOO_MANY_TEETH (9004); not here (engine level):
   the limp manager's 6006, recentWarnings get(0). rusEFI's instant rpm range 12.09 is
   with the cam's phase resync; without the cam rusEFI computes 13.07, as this does. */
static void test_nb2(void)
{
    if (run("nb2_good", NULL, NULL)) {          /* realCrankingNB2.normalCranking */
        rpm_is(876);
        NEAR("instant rpm range (rusEFI without cam)", ce_irpm_range(&eng.ir), 13.0681f, 0.001f);
        warnings_are(1, CAP_W_NOT_ENOUGH_TEETH, 0);
    }
    if (run("nb2_missinj", NULL, NULL)) {       /* crankingMissingInjector */
        rpm_is(316);
        warnings_are(2, CAP_W_NOT_ENOUGH_TEETH, CAP_W_TOO_MANY_TEETH);
    }
}

/* nb2_rev-d-*.csv have no test in rusEFI at 4185dc5; these values are rusEFI's own
   (EngineTestHelper MAZDA_MIATA_NB2, alwaysInstantRpm), which the replay matches at every
   line when rusEFI reads the crank column only. With the cam column rusEFI ends at the
   same values, adding 9004 (cam) and 6006 (limp manager); between, its cam phase resyncs
   shift the sync counter and the instant rpm for some lines. */
typedef struct revd {
    const char *name;
    int synced, index, sync_counter;
    p_u32 errors;
    float rpm;
    int warns[4];
    int warn_n;
} revd;

static const revd revds[] = {
    { "nb2_revd1", 0, 10, 2, 3, 2093.0852f, { CAP_W_TOO_MANY_TEETH, CAP_W_DOUBLED_EDGE, CAP_W_TIMING_EARLY, CAP_W_TIMING_LATE }, 4 },
    { "nb2_revd2", 1, 2, 0, 1, 474.9445f, { CAP_W_TOO_MANY_TEETH, 0, 0, 0 }, 1 },
    { "nb2_revd3", 0, 12, 20, 5, 20036.4297f, { CAP_W_TOO_MANY_TEETH, 0, 0, 0 }, 1 },
    { "nb2_revd4", 1, 0, 5, 6, 581.5306f, { CAP_W_TOO_MANY_TEETH, CAP_W_TIMING_LATE, 0, 0 }, 2 }
};

static void test_nb2_revd(void)
{
    size_t i;
    int k;

    for (i = 0; i < sizeof(revds) / sizeof(revds[0]); i++) {
        const revd *v = &revds[i];
        if (!run(v->name, NULL, NULL))
            continue;
        EQ("synced", eng.dec.synced ? 1 : 0, v->synced);
        EQ("index", eng.dec.index, v->index);
        EQ("sync counter", eng.dec.sync_counter, v->sync_counter);
        EQ("total errors", eng.dec.total_errors, v->errors);
        NEAR("rpm", eng.rpm, v->rpm, 0.001f);
        EQ("trigger warnings", eng.warn_n, v->warn_n);
        for (k = 0; k < v->warn_n && k < eng.warn_n; k++)
            EQ("warning", eng.warn[k], v->warns[k]);
    }
}

/* ---- RealTriggerHelper tests -------------------------------------------------------- */

static void test_helper(void)
{
    track t;

    /* test_real_gm_24x.cpp: crankingGm24x_5.gmRealCrankingFromFile */
    track_init(&t, 0, 3.0f);
    if (run("gm24x", track_line, &t)) {
        first_rpm_is(&t, 23, 77.0f, 1.0f);
        EQ("lines with |angle error| >= 3", t.bad_angles, 0);
        warnings_are(0, 0, 0);
        rpm_is(139);
    }
    /* test_real_4b11.cpp: real4b11.running, runningDoubledEdge */
    track_init(&t, 0, 3.0f);
    if (run("4b11", track_line, &t)) {
        first_rpm_is(&t, 30, 1436.0f, 1.0f);
        EQ("lines with |angle error| >= 3", t.bad_angles, 0);
        warnings_are(0, 0, 0);
    }
    track_init(&t, -1, 0.0f);
    if (run("4b11_doubled", track_line, &t)) {
        first_rpm_is(&t, 30, 1436.0f, 1.0f);
        warnings_are(1, CAP_W_DOUBLED_EDGE, 0);
    }
    /* test_real_arctic_cat.cpp: arctic.realStartFromFile (not here: no coil overcharge) */
    if (run("arctic", NULL, NULL)) {
        EQ("trigger warnings", eng.warn_n, 2);
        TRUE_("timing early", cap_has_warning(&eng, CAP_W_TIMING_EARLY));
        TRUE_("timing late", cap_has_warning(&eng, CAP_W_TIMING_LATE));
        rpm_is(2165);
    }
    /* test_real_k24a2.cpp: realk24.crankingNoPlugs1, crankingNoPlugs2 */
    if (run("k24_1", NULL, NULL)) {
        warnings_are(0, 0, 0);
        rpm_is(188);
        NEAR("instant rpm range", ce_irpm_range(&eng.ir), 2.71f, 0.1f);
    }
    if (run("k24_2", NULL, NULL)) {
        warnings_are(0, 0, 0);
        rpm_is(186);
        NEAR("instant rpm range", ce_irpm_range(&eng.ir), 2.35f, 0.1f);
    }
    /* test_real_jeep_evd.cpp: realJeepEva.cranking asserts nothing; rusEFI ends so */
    if (run("jeep", NULL, NULL)) {
        warnings_are(0, 0, 0);
        rpm_is(884);
    }
    /* test_real_ford_coyote.cpp: intakeCam, exhaustCam, exhaustCamInverted */
    if (run("coyote_in", NULL, NULL)) {
        warnings_are(1, CAP_W_TOO_MANY_TEETH, 0);
        rpm_is(1093);
    }
    if (run("coyote_ex", NULL, NULL)) {
        warnings_are(1, CAP_W_TOO_MANY_TEETH, 0);
        rpm_is(1093);
    }
    if (run("coyote_ex_inv", NULL, NULL)) {
        EQ("trigger warnings", eng.warn_n, 3);
        TRUE_("too many teeth", cap_has_warning(&eng, CAP_W_TOO_MANY_TEETH));
        TRUE_("timing early", cap_has_warning(&eng, CAP_W_TIMING_EARLY));
        TRUE_("timing late", cap_has_warning(&eng, CAP_W_TIMING_LATE));
        rpm_is(1046);
    }
    /* test_real_subaru_ej20g.cpp (first rpm and its line) */
    track_init(&t, -1, 0.0f);
    if (run("subaru_cam7", track_line, &t))       /* SubaruEj20gcranking_only_cam7 */
        first_rpm_is(&t, 38, 240.0f, 1.0f);
    track_init(&t, -1, 0.0f);
    if (run("subaru_default", track_line, &t))    /* SubaruEj20gDefaultCranking */
        first_rpm_is(&t, 38, 193.0f, 1.0f);
    track_init(&t, -1, 0.0f);
    if (run("subaru_wot", track_line, &t))        /* SubaruEj20gCrankingWot */
        first_rpm_is(&t, 32, 188.0f, 1.0f);
    track_init(&t, -1, 0.0f);
    if (run("subaru_crank_only", track_line, &t)) /* ..._only_crank */
        first_rpm_is(&t, 13, 182.0f, 1.0f);
    /* SubaruEj20gDefaultCrankingSeparateTrigger: the same first rpm with the cam column
       read (its full sync at line 38, 220 rpm, is the cam's) */
    track_init(&t, -1, 0.0f);
    if (run("subaru_sep", track_line, &t))
        first_rpm_is(&t, 13, 182.0f, 1.0f);
    /* SubaruEj20gDefaultRev asserts only the cam's full sync (line 37, 2174 rpm); the
       crank decodes without an error, ending where rusEFI's does (with or without cam) */
    if (run("subaru_rev", NULL, NULL)) {
        EQ("total errors", eng.dec.total_errors, 0);
        NEAR("rpm", eng.rpm, 2281.6047f, 0.001f);
        EQ("sync counter (rusEFI without cam)", eng.dec.sync_counter, 596);
    }
}

/* test_real_suzuki_k6a.cpp: realSuzukiK6A.crankingWithoutSparkPlugs, ...WithSparkPlugs */
static void k6a(const char *name, p_u32 errors, int first_sync, int cycles, int longest)
{
    track t;

    track_init(&t, -1, 0.0f);
    if (!run(name, track_line, &t))
        return;
    EQ("errors", t.errors, errors);
    EQ("first sync line", t.first_sync_line, first_sync);
    EQ("full cycles", t.full_cycles, cycles);
    EQ("longest run", t.longest_run, longest);
    TRUE_("min rpm > 400", t.cyc_min_rpm > 400.0f);
    TRUE_("max rpm < 500", t.cyc_max_rpm < 500.0f);
}

/* ---- plain EngineTestHelper tests ---------------------------------------------------- */

static void test_vw(void)
{
    /* test_real_volkswagen.cpp: crankingVW.vwRealCrankingFromFile */
    if (run("vw", NULL, NULL)) {
        warnings_are(0, 0, 0);
        rpm_is(1695);
    }
    /* crankingTwiceWithGap: the same capture again 10 s and 314.159 s later */
    if (run("vw", NULL, NULL)) {
        cur_test = "vw twice";
        if (replay("vw", P_FALSE, 10.0, NULL, NULL, NULL))
            rpm_is(1695);
        if (replay("vw", P_FALSE, 314.159, NULL, NULL, NULL))
            rpm_is(1695);
        warnings_are(0, 0, 0);
    }
}

static void test_nissan(void)
{
    /* test_real_nissan_hr.cpp: nissan.realFromFile, realNoSparkPlugsFromFile,
       realFromFile4seconds; test_real_nissan_hr_vvt.cpp: realFromFileVVTIN */
    if (run("hr_plugs", NULL, NULL)) {
        warnings_are(1, CAP_W_TOO_MANY_TEETH, 0);
        EQ("total errors", eng.dec.total_errors, 1);
        rpm_is(528);
    }
    if (run("hr_noplugs", NULL, NULL)) {
        warnings_are(1, CAP_W_TOO_MANY_TEETH, 0);
        EQ("total errors", eng.dec.total_errors, 1);
        rpm_is(215);
    }
    if (run("hr_4s", NULL, NULL)) {
        warnings_are(0, 0, 0);
        EQ("total errors", eng.dec.total_errors, 0);
        rpm_is(0);
    }
    if (run("hr_vvt_in", NULL, NULL)) {
        warnings_are(0, 0, 0);
        EQ("total errors", eng.dec.total_errors, 0);
        rpm_is(202);
    }
    /* test_real_nissan_maxima.cpp: realNissanMaxima.file1, file2 (the cam column is read;
       vvtFile1/2 are the cam decoder's) */
    if (run("maxima1", NULL, NULL))
        rpm_is(127);
    if (run("maxima2", NULL, NULL))
        rpm_is(122);
    /* test_real_cranking_nissan_vq40.cpp: realCrankingVQ40.normalCrankingSyncCam1/2 (the
       VVT positions 1.351 / 1.548 are the cam's; engineSyncCam does not change the crank) */
    if (run("vq40", NULL, NULL)) {
        rpm_is(102);
        warnings_are(1, CAP_W_TOO_MANY_TEETH, 0);
    }
}

static void test_mitsubishi(void)
{
    track t;

    /* test_real_6g75.cpp: real6g75.withoutSparkPlugs, realWithSparkPlugs. rusEFI's
       tooManyTeethCounter 4 and 2 include 2 from the set-up's sync point searches. Not
       here (ignition): coil overcharge 9351 / out-of-order coil 9012, overcharge 9352. */
    if (run("6g75_noplugs", NULL, NULL)) {
        EQ("too many teeth in the replay (rusEFI 4 - 2)", replay_too_many_teeth(), 2);
        warnings_are(0, 0, 0);
        NEAR("rpm", eng.rpm, 143.2f, 0.1f);
    }
    if (run("6g75_plugs", NULL, NULL)) {
        EQ("too many teeth in the replay (rusEFI 2 - 2)", replay_too_many_teeth(), 0);
        warnings_are(0, 0, 0);
        NEAR("rpm", eng.rpm, 166.9f, 0.1f);
    }
    /* test_real_4g93.cpp: real4g93.crankingOn11 calls assertFirstRpm(168, 7) on each
       line, but at 4185dc5 rusEFI never gets an rpm on this capture with the NA trigger
       (it never syncs), so that assert never runs; the replay agrees with rusEFI line
       by line */
    track_init(&t, -1, 0.0f);
    if (run("4g93_on11", track_line, &t)) {
        EQ("first rpm line (none)", t.first_rpm_line, -1);
        EQ("first sync line (none)", t.first_sync_line, -1);
    }
    /* real4g93.crankingCamOnly: first rpm at line 17, 194.61, synced there (phase sync
       of a cam-only trigger comes with the crank sync); its one warning is the
       out-of-order coil 9012 (ignition) */
    track_init(&t, -1, 0.0f);
    if (run("4g93_camonly", track_line, &t)) {
        EQ("first rpm line", t.first_rpm_line, 17);
        NEAR("first rpm", t.first_rpm, 194.61f, 0.1f);
        EQ("first sync line", t.first_sync_line, 17);
        warnings_are(0, 0, 0);
    }
    /* real4g93.cranking: assertFirstRpm(133, 6) is the crank's; the phase sync at line
       17 (204.01 rpm), the VVT gap ratios and the warning are the cam's */
    track_init(&t, -1, 0.0f);
    if (run("4g93", track_line, &t))
        first_rpm_is(&t, 6, 133.0f, 1.0f);
}

static void test_other(void)
{
    track t;

    /* test_real_chrysler_phaser.cpp: phaser_cam_1, phaser_cam_2. rusEFI's
       tooManyTeethCounter 6 is all from the set-up's sync point searches. */
    if (run("phaser1", NULL, NULL)) {
        EQ("too many teeth in the replay (rusEFI 6 - 6)", replay_too_many_teeth(), 0);
        warnings_are(0, 0, 0);
        NEAR("rpm", eng.rpm, 808.3f, 0.1f);
    }
    if (run("phaser2", NULL, NULL)) {
        EQ("too many teeth in the replay (rusEFI 6 - 6)", replay_too_many_teeth(), 0);
        warnings_are(0, 0, 0);
        NEAR("rpm", eng.rpm, 774.4f, 0.1f);
    }
    /* test_real_neon.cpp: realNeon.srt4_looks_like_cam, srt4_crank */
    track_init(&t, -1, 0.0f);
    if (run("neon_cam", track_line, &t)) {
        first_rpm_is(&t, 124, 226.0f, 1.0f);
        rpm_is(56);
        warnings_are(0, 0, 0);
    }
    track_init(&t, -1, 0.0f);
    if (run("neon_crank", track_line, &t)) {
        first_rpm_is(&t, 168, 75.0f, 1.0f);
        NEAR("rpm", eng.rpm, 67.0f, 1.0f);
    }
    /* test_real_bosch_quick_start.cpp: realBQS.readAsPrimarySensor, realHarleyCranking
       (readAsCam is the cam decoder's) */
    track_init(&t, -1, 0.0f);
    if (run("bqs_longer", track_line, &t)) {
        first_rpm_is(&t, 13, 2036.0f, 1.0f);
        NEAR("rpm", eng.rpm, 1874.0f, 1.0f);
    }
    track_init(&t, -1, 0.0f);
    if (run("bqs_hd3", track_line, &t)) {
        first_rpm_is(&t, 163, 184.0f, 1.0f);
        TRUE_("rpm valid", eng.rpm > 0.0f);
    }
    /* test_real_renix_44_2_2.cpp: renix44RealCrankingFromFile, ...AnotherOne.
       The first non-zero rpm (the test's firstSyncRpm), sync, rpm, tooManyTeethCounter
       (84 and 3 in rusEFI, 2 of them from its set-up). */
    track_init(&t, -1, 0.0f);
    if (run("renix1", track_line, &t)) {
        NEAR("first sync rpm", t.first_rpm, 1389.81f, 0.5f);
        TRUE_("synced", eng.dec.synced);
        NEAR("rpm", eng.rpm, 1389.0f, 5.0f);
        EQ("too many teeth in the replay (rusEFI 84 - 2)", replay_too_many_teeth(), 82);
    }
    track_init(&t, -1, 0.0f);
    if (run("renix2", track_line, &t)) {
        NEAR("first sync rpm", t.first_rpm, 556.71f, 0.5f);
        TRUE_("synced", eng.dec.synced);
        NEAR("rpm", eng.rpm, 219.0f, 5.0f);
        EQ("too many teeth in the replay (rusEFI 3 - 2)", replay_too_many_teeth(), 1);
    }
    /* test_real_cas_24_plus_1.cpp: realCas24Plus1.spinningOnBench, the crank's part: first
       rpm at the 7th line, 808.32; |angle error| < 5 from line 51 (the test starts there,
       10 lines after its full sync at 40). The full sync (915.08 rpm), phase adjustment
       270, VVT -9.5 are the cam's; its one warning is 6005 (engine level). */
    track_init(&t, 51, 5.0f);
    if (run("cas24", track_line, &t)) {
        EQ("first rpm line", t.first_rpm_line, 7);
        NEAR("first rpm", t.first_rpm, 808.32f, 0.1f);
        EQ("lines with |angle error| >= 5", t.bad_angles, 0);
        warnings_are(0, 0, 0);
    }
    /* test_real_k20.cpp: realk20.cranking ends at 1182 rpm with the cams resyncing the
       crank phase; without them rusEFI ends at 1192.39, as this does (the VVT range and
       phase sync are the cams') */
    if (run("k20", NULL, NULL))
        NEAR("rpm (rusEFI without cam)", eng.rpm, 1192.3925f, 0.001f);
}

/* test_real_kawasaki_8_minus_1.cpp: runKawasakiTest */
static void kawa(const char *name, int expect_sync, int sync_line, float sync_rpm)
{
    track t;

    track_init(&t, -1, 0.0f);
    if (!run(name, track_line, &t))
        return;
    EQ("got sync", t.first_sync_line >= 0, expect_sync);
    if (expect_sync) {
        EQ("sync line", t.first_sync_line, sync_line);
        NEAR("rpm at sync", t.sync_rpm, sync_rpm, 1.0f);
        TRUE_("max rpm > 250", t.max_rpm > 250.0f);
        TRUE_("max rpm < 500", t.max_rpm < 500.0f);
        TRUE_("total errors <= 1", eng.dec.total_errors <= 1);
    }
}

static void test_kawasaki(void)
{
    kawa("kawa10", 0, -1, -1.0f);
    kawa("kawa11", 0, -1, -1.0f);
    kawa("kawa12", 0, -1, -1.0f);
    kawa("kawa18", 1, 12, 285.71f);
    kawa("kawa19", 1, 9, 310.54f);
    kawa("kawa20", 1, 22, 304.33f);
    kawa("kawa10g", 1, 12, 252.09f);
    kawa("kawa11g", 1, 18, 285.60f);
    kawa("kawa12g", 1, 18, 281.80f);
    kawa("kawa18g", 1, 12, 285.71f);
    kawa("kawa19g", 1, 9, 310.54f);
    kawa("kawa20g", 1, 22, 304.33f);
}

/* test_real_noisy_trigger.cpp asserts only ignition (dwell) results; the decoder ends
   where rusEFI's does */
static void test_noisy(void)
{
    if (run("noisy1", NULL, NULL)) {
        NEAR("rpm", eng.rpm, 620.5014f, 0.001f);
        EQ("total errors", eng.dec.total_errors, 2);
    }
    if (run("noisy1n", NULL, NULL)) {
        NEAR("rpm", eng.rpm, 631.6454f, 0.001f);
        EQ("total errors", eng.dec.total_errors, 2);
    }
    if (run("noisy2", NULL, NULL))
        EQ("total errors", eng.dec.total_errors, 4);
    if (run("noisy3", NULL, NULL)) {
        EQ("total errors", eng.dec.total_errors, 5);
        warnings_are(2, CAP_W_NOT_ENOUGH_TEETH, CAP_W_TOO_MANY_TEETH);
    }
}

static void tests(void)
{
    test_na();
    test_na_hardcoded();
    test_nb2();
    test_nb2_revd();
    test_helper();
    k6a("k6a_noplugs", 2, 22, 19, 11);
    k6a("k6a_plugs", 3, 21, 12, 8);
    test_vw();
    test_nissan();
    test_mitsubishi();
    test_other();
    test_kawasaki();
    test_noisy();
}

int main(int argc, char **argv)
{
    if (argc >= 3 && strcmp(argv[1], "trace") == 0) {
        p_bool twice = strcmp(argv[2], "vw_twice") == 0;
        if (argc >= 4)
            fixdir = argv[3];
        cur_test = "trace";
        if (!replay(twice ? "vw" : argv[2], P_TRUE, 0.0, NULL, NULL, stdout))
            return 1;
        if (twice) {
            (void)replay("vw", P_FALSE, 10.0, NULL, NULL, stdout);
            (void)replay("vw", P_FALSE, 314.159, NULL, NULL, stdout);
        }
        fprintf(stderr, "too many teeth: %lu in the sync point search, %lu in all\n",
                (unsigned long)eng.init_too_many_teeth, (unsigned long)eng.too_many_teeth);
        return 0;
    }
    if (argc >= 2)
        fixdir = argv[1];
    tests();
    printf("captures: %d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
