/* trigadc.c - rusEFI's trigger input ADC test on cefi's detector (host test program,
 * stdio; run by tests/trigadc_test.sh from ./build.sh test).
 *
 * Translated from rusEFI unit_tests/tests/trigger/test_trigger_input_adc.cpp
 * (simulateTrigger, testOnCsvData, TEST(big, testTriggerInputAdcReal)) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. The recording tests/fixtures/trigadc/trigger_adc_real1.csv
 * is copied unchanged from rusEFI unit_tests/tests/trigger/resources at 4185dc5: a real VR
 * sensor on a 60-2 wheel, one sample every 100 us (a column of volts at the sensor, over the
 * 2:1 divider), cranking at about 320 rpm.
 *
 * The detector is cefi's ce_tadc; the engine around it is cap.c (the trigger path of
 * rusEFI's EngineTestHelper: hwHandleShaftSignal, the decoder, the rpm calculator),
 * which also replays rusEFI's real-engine captures (tests/capture).
 *
 * rusEFI asserts (testOnCsvData("trigger_adc_real1.csv", 322, 924, 924, 2)):
 *   triggerState.totalTriggerErrorCounter == 2, 924 rising and 924 falling edges reported
 *   by the detector (onTriggerChanged) and an rpm of 322 +- 0.5.
 * rusEFI's other recordings (trigger_adc_1 .. incr/decr, real2 .. real6) are commented out
 * in rusEFI's test; real2 is too ("accelerate and switch from analog to digital mode"),
 * and its expected counts there (2398 edges, 29 errors) are not asserted by rusEFI.
 *
 *   build/trigadc [fixtures-dir]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cap.h"
#include "ce_tt.h"
#include "ce_tadc.h"

typedef struct run_ctx {
    cap_engine eng;
    ce_tadc det;
    int rising, falling;
    long start_us;
    long edges_before;
} run_ctx;

static run_ctx R;
static int checks, failures;

static void check_i(const char *what, long got, long want)
{
    checks++;
    if (got != want) {
        failures++;
        printf("FAIL %s = %ld, want %ld\n", what, got, want);
    }
}

/* rusEFI: onTriggerChanged(stamp, isPrimary, isRising) -> hwHandleShaftSignal */
static void on_edge(void *ctx, p_u32 stamp_us, int primary, int rising)
{
    run_ctx *r = (run_ctx *)ctx;

    if (rising)
        r->rising++;
    else
        r->falling++;
    cap_edge_us(&r->eng, (long)stamp_us, primary ? 0 : 1, rising ? P_TRUE : P_FALSE);
}

/* rusEFI's test replaces setTriggerAdcMode: it only stores the mode (ce_tadc_set_mode
   without a pin to switch) */
static void on_mode(void *ctx, int mode)
{
    (void)ctx;
    (void)mode;
}

/* the CSV: a header line, then "time [s],value" lines (CsvReader(1, 0): one trigger
   column, no VVT column) */
static int read_line(FILE *fp, double *t, double *v)
{
    char buf[255];

    if (fgets(buf, sizeof(buf), fp) == NULL)
        return 0;
    if (sscanf(buf, "%lf,%lf", t, v) != 2)
        return 0;
    return 1;
}

/* rusEFI: simulateTrigger(eth, detector, reader, voltageDiv, adcMaxVoltage) */
static void simulate(run_ctx *r, FILE *fp, double voltage_div, double adc_max_v)
{
    const double vil = 0.3 * adc_max_v, vih = 0.7 * adc_max_v;
    int prev_logic = -1;
    double stamp, value;

    while (read_line(fp, &stamp, &value)) {
        long us = (long)(stamp * 1000000.0) + r->start_us;
        unsigned sample;

        /* convert into mcu-adc voltage */
        value = value / voltage_div;
        if (value < 0.0)
            value = 0.0;
        if (value > adc_max_v)
            value = adc_max_v;
        if (ce_tadc_get_mode(&r->det) == CE_TADC_EXTI) {
            /* imitate Schmitt trigger input */
            if (value < vil || value > vih) {
                int logic = value > vih ? 1 : 0;
                /* we need at least two values to detect an edge */
                if (prev_logic != -1)
                    ce_tadc_digital(&r->det, (p_u32)us, P_TRUE, logic > prev_logic ? P_TRUE : P_FALSE);
                prev_logic = logic;
            }
        } else if (ce_tadc_get_mode(&r->det) == CE_TADC_ADC) {
            sample = (unsigned)(value * 4095.0 / adc_max_v);
            ce_tadc_analog(&r->det, (p_u32)us, sample);
        }
    }
}

/* rusEFI: testOnCsvData(fileName, finalRpm, risingCnt, fallingCnt, errCnt) */
static void test_on_csv(const char *dir, const char *name, long final_rpm, long rising,
                        long falling, long errors)
{
    char path[512];
    ce_tadc_cfg c;
    cap_cfg cc;
    FILE *fp;
    double rpm;

    if (strlen(dir) + strlen(name) + 2 > sizeof(path)) {
        failures++;
        return;
    }
    strcpy(path, dir);
    strcat(path, "/");
    strcat(path, name);
    fp = fopen(path, "r");
    if (fp == NULL) {
        printf("FAIL cannot open %s\n", path);
        failures++;
        return;
    }
    memset(&R, 0, sizeof(R));
    /* TEST_ENGINE, TT_TOOTHED_WHEEL_60_2, "we generate the data that way":
       invertPrimaryTriggerSignal = true; adcVcc = 3.3, analogInputDividerCoefficient = 2 */
    cap_cfg_default(&cc, CAP_ET_TEST_ENGINE);
    cc.trigger_type = CE_TT_TOOTHED_WHEEL_60_2;
    cc.invert1 = P_TRUE;
    cap_engine_init(&R.eng, &cc);
    check_i("errors before", (long)R.eng.dec.total_errors, 0L);
    check_i("rpm before", cap_rpm_round(&R.eng), 0L);

    ce_tadc_cfg_default(&c);
    ce_tadc_init(&R.det, &c, on_edge, on_mode, &R);
    /* disable weak signal detector for this test */
    ce_tadc_set_weak(&R.det, P_FALSE);
    ce_tadc_set_mode(&R.det, CE_TADC_ADC);
    /* skip some time to avoid conflicts with ADC sampling time correction */
    R.start_us = 1000000L + (long)R.det.stamp_correction_us;
    if (fgets(path, (int)sizeof(path), fp) == NULL) {      /* the header line */
        fclose(fp);
        failures++;
        return;
    }
    simulate(&R, fp, 2.0, 3.3);
    fclose(fp);

    rpm = (double)R.eng.rpm;
    check_i("totalTriggerErrorCounter", (long)R.eng.dec.total_errors, errors);
    check_i("rising edges", (long)R.rising, rising);
    check_i("falling edges", (long)R.falling, falling);
    checks++;
    if (rpm < (double)final_rpm - 0.5 || rpm > (double)final_rpm + 0.5) {
        failures++;
        printf("FAIL rpm = %.3f, want %ld +- 0.5\n", rpm, final_rpm);
    }
    printf("  %s: %ld rising, %ld falling, %ld errors, rpm %.3f, mode %d, %d mode switches\n",
           name, (long)R.rising, (long)R.falling, (long)R.eng.dec.total_errors, rpm,
           ce_tadc_get_mode(&R.det), ce_tadc_get_mode_cnt(&R.det));
}

int main(int argc, char **argv)
{
    const char *dir = argc > 1 ? argv[1] : "tests/fixtures/trigadc";

    /* TEST(big, testTriggerInputAdcReal): constant low RPM */
    test_on_csv(dir, "trigger_adc_real1.csv", 322L, 924L, 924L, 2L);
    printf("trigadc: %d checks, %d failed\n", checks, failures);
    return failures != 0 ? 1 : 0;
}
