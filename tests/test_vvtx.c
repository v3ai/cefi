/* test_vvtx.c - rusEFI's VVT controller (ce_vvtx) against the values of rusEFI's
 * unit_tests/tests/actuators/test_vvt.cpp at 4185dc5. The PWM mock calls and the pin
 * start/stop tests (VvtPins) belong to the hardware layer and are not translated; where
 * a rusEFI test checks a duty sent to the PWM, this checks the duty the library returns. */
#include "t.h"
#include "ce_vvtx.h"

static ce_vx_cfg C;
static ce_vx V;

static void set_table(ce_vx_cfg *c, float v)
{
    int k, i;
    for (k = 0; k < 2; k++)
        for (i = 0; i < CE_VX_TBL * CE_VX_TBL; i++)
            c->tbl[k][i] = v;
}

static void in_clear(ce_vx_in *in)
{
    in->rpm = 1500.0f;
    in->clt = 70.0f;
    in->secs_since_start = 0.5f;
    in->load = 55.0f;
    in->plant_ok = 1;
    in->plant = 0.0f;
    in->oil_pressure = 0.0f;
}

static void pid_cfg(ce_fpid_cfg *p, float pf, float i, float d, float off, float period, float mn, float mx)
{
    p->p = pf; p->i = i; p->d = d; p->offset = off; p->period_ms = period; p->min_v = mn; p->max_v = mx;
}

static void setpoint_tests(void)
{
    ce_vx_in in;
    float v;

    /* TestSetPoint: the table returns 20 */
    ce_vx_defaults(&C);
    set_table(&C, 20.0f);
    C.activation_delay_ms = 5.0f;
    C.min_rpm = 500.0f;
    in_clear(&in);
    ce_vx_init(&V, &C, 0);
    ce_vx_fast_gates(&V, &in);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, 20.0f);

    /* ActivationDelayRetainsFractionalSeconds */
    ce_vx_defaults(&C);
    set_table(&C, 20.0f);
    C.min_clt = 0.0f;
    C.min_rpm = 500.0f;
    C.activation_delay_ms = 1500.0f;
    ce_vx_init(&V, &C, 0);
    in_clear(&in);
    in.secs_since_start = 0.9f;
    ce_vx_fast_gates(&V, &in);
    CHECK(!ce_vx_setpoint(&V, &in, &v));
    in.secs_since_start = 1.25f;
    ce_vx_fast_gates(&V, &in);
    CHECK(!ce_vx_setpoint(&V, &in, &v));
    in.secs_since_start = 1.6f;
    ce_vx_fast_gates(&V, &in);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, 20.0f);

    /* SetpointHysteresisAdvancingCam */
    ce_vx_defaults(&C);
    C.min_rpm = 500.0f;
    C.activation_delay_ms = 5.0f;
    in_clear(&in);
    in.secs_since_start = 0.8f;
    ce_vx_init(&V, &C, 0);
    ce_vx_fast_gates(&V, &in);
    set_table(&C, 0.0f);
    CHECK(!ce_vx_setpoint(&V, &in, &v));              /* 0 position: unexpected */
    set_table(&C, 2.0f);
    CHECK(!ce_vx_setpoint(&V, &in, &v));              /* between the hysteresis: still off */
    set_table(&C, 5.0f);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, 5.0f);
    set_table(&C, 2.0f);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, 2.0f);                                  /* between: still valid */
    set_table(&C, 0.5f);
    CHECK(!ce_vx_setpoint(&V, &in, &v));

    /* SetpointHysteresisRetardingCam (inverted intake) */
    C.invert_intake = 1;
    ce_vx_init(&V, &C, 0);
    ce_vx_fast_gates(&V, &in);
    set_table(&C, 0.0f);
    CHECK(!ce_vx_setpoint(&V, &in, &v));
    set_table(&C, -2.0f);
    CHECK(!ce_vx_setpoint(&V, &in, &v));
    set_table(&C, -5.0f);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, -5.0f);
    set_table(&C, -2.0f);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, -2.0f);
    set_table(&C, -0.5f);
    CHECK(!ce_vx_setpoint(&V, &in, &v));

    /* SetpointHysteresisSkippedInAdvancedMode */
    C.invert_intake = 0;
    C.advanced = 1;
    ce_vx_init(&V, &C, 0);
    ce_vx_fast_gates(&V, &in);
    set_table(&C, 0.0f);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, 0.0f);
    set_table(&C, 0.5f);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, 0.5f);
    set_table(&C, -0.5f);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, -0.5f);

    /* DisabledBelowMinRpmEvenInAdvancedMode */
    ce_vx_defaults(&C);
    C.min_clt = 0.0f;
    C.min_rpm = 500.0f;
    C.activation_delay_ms = 5.0f;
    C.advanced = 1;
    set_table(&C, 20.0f);
    ce_vx_init(&V, &C, 0);
    in_clear(&in);
    in.secs_since_start = 0.8f;
    in.rpm = 400.0f;
    ce_vx_fast_gates(&V, &in);
    CHECK(!ce_vx_setpoint(&V, &in, &v));
    in.rpm = 1500.0f;
    ce_vx_fast_gates(&V, &in);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, 20.0f);

    /* the cam type picks the table: intake cams table 1, exhaust cams table 2 */
    ce_vx_defaults(&C);
    C.min_rpm = 0.0f;
    C.advanced = 1;
    {
        int i;
        for (i = 0; i < CE_VX_TBL * CE_VX_TBL; i++) {
            C.tbl[0][i] = 11.0f;
            C.tbl[1][i] = 22.0f;
        }
    }
    in_clear(&in);
    ce_vx_init(&V, &C, 2);
    ce_vx_fast_gates(&V, &in);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, 11.0f);
    ce_vx_init(&V, &C, 3);
    ce_vx_fast_gates(&V, &in);
    CHECK(ce_vx_setpoint(&V, &in, &v));
    FLT_EQ(v, 22.0f);
    EQ(V.bank, 1);
    EQ(V.cam, 1);
}

static void plant_tests(void)
{
    ce_vx_in in;
    float v;

    /* ObservePlant */
    ce_vx_defaults(&C);
    ce_vx_init(&V, &C, 0);
    in_clear(&in);
    in.plant = 23.0f;
    CHECK(ce_vx_observe(&V, &in, &v));
    FLT_EQ(v, 23.0f);
    in.plant_ok = 0;
    CHECK(!ce_vx_observe(&V, &in, &v));
    /* openLoop: no open loop for now */
    FLT_EQ(ce_vx_open_loop(10.0f), 0.0f);
}

static void closed_loop_tests(void)
{
    ce_vx_in in;

    in_clear(&in);
    /* ClosedLoopNotInverted: second cam on the second bank */
    ce_vx_defaults(&C);
    ce_vx_init(&V, &C, 3);
    EQ(V.cam, 1);
    pid_cfg(&C.pid[1], 1.5f, 0.0f, 0.0f, 0.0f, 10.0f, 0.0f, 100.0f);
    FLT_EQ(ce_vx_closed_loop(&V, &in, 30.0f, 20.0f), 15.0f);

    /* ClosedLoopInverted: first cam on the second bank */
    ce_vx_defaults(&C);
    C.invert_intake = 1;
    ce_vx_init(&V, &C, 2);
    pid_cfg(&C.pid[0], 1.5f, 0.0f, 0.0f, 0.0f, 10.0f, 0.0f, 100.0f);
    FLT_EQ(ce_vx_closed_loop(&V, &in, -30.0f, -20.0f), 15.0f);

    /* AdvancedModeDisabledMatchesLegacyBehavior */
    ce_vx_defaults(&C);
    ce_vx_init(&V, &C, 0);
    pid_cfg(&C.pid[0], 1.5f, 0.0f, 0.0f, 0.0f, 10.0f, 0.0f, 100.0f);
    FLT_EQ(ce_vx_closed_loop(&V, &in, 30.0f, 20.0f), 15.0f);
}

static void setup_adv_pid(ce_vx_cfg *c, int cam)
{
    pid_cfg(&c->pid[cam], 0.0f, 0.0f, 0.0f, 0.0f, 10.0f, -1000.0f, 1000.0f);
}

/* flat curves on the real axes, as setupAdvancedIntakeCurvesFlat */
static void adv_flat(ce_vx_cfg *c)
{
    int i;
    for (i = 0; i < CE_VX_DIST; i++) {
        c->adv_dist_bins[0][i] = -40.0f + (float)i * 10.0f;
        c->adv_pfactor[0][i] = 0.0f;
    }
    for (i = 0; i < CE_VX_OILP; i++) {
        c->adv_oil_bins[0][i] = (float)i * 100.0f;
        c->adv_duty[0][i] = 0.0f;
    }
}

static void advanced_tests(void)
{
    ce_vx_in in;
    int i, index;

    in_clear(&in);

    /* AdvancedModeFeedforwardTracksOilPressureNotHoldDuty */
    ce_vx_defaults(&C);
    ce_vx_init(&V, &C, 0);
    setup_adv_pid(&C, 0);
    C.pid[0].offset = 999.0f;                         /* Hold Duty: must never leak in */
    C.advanced = 1;
    adv_flat(&C);
    C.adv_duty[0][0] = 7.0f;
    C.adv_duty[0][3] = 42.0f;
    in.oil_pressure = 0.0f;
    FLT_NEAR(ce_vx_closed_loop(&V, &in, 20.0f, 20.0f), 7.0f, 0.01f);
    in.oil_pressure = 300.0f;
    FLT_NEAR(ce_vx_closed_loop(&V, &in, 20.0f, 20.0f), 42.0f, 0.01f);
    in.oil_pressure = 0.0f;

    /* AdvancedModeUsesCurvePFactor */
    ce_vx_defaults(&C);
    ce_vx_init(&V, &C, 0);
    setup_adv_pid(&C, 0);
    C.pid[0].p = 999.0f;
    C.pid[0].offset = 999.0f;
    C.advanced = 1;
    adv_flat(&C);
    C.adv_pfactor[0][5] = 1.0f;
    FLT_NEAR(ce_vx_closed_loop(&V, &in, 30.0f, 20.0f), 10.0f, 0.01f);

    /* DistanceLiveDataOnlyTrackedInAdvancedMode */
    ce_vx_defaults(&C);
    ce_vx_init(&V, &C, 0);
    setup_adv_pid(&C, 0);
    C.advanced = 0;
    V.distance = 0.0f;
    ce_vx_closed_loop(&V, &in, 30.0f, 20.0f);
    FLT_EQ(V.distance, 0.0f);
    C.advanced = 1;
    adv_flat(&C);
    ce_vx_closed_loop(&V, &in, 30.0f, 20.0f);
    FLT_NEAR(V.distance, 10.0f, 0.5f);

    /* AdvancedModeCamDirectionCurvesAndTelemetry */
    ce_vx_defaults(&C);
    C.advanced = 1;
    C.invert_intake = 0;
    C.invert_exhaust = 1;
    setup_adv_pid(&C, 0);
    setup_adv_pid(&C, 1);
    for (i = 0; i < CE_VX_OILP; i++) {
        C.adv_duty[0][i] = 20.0f;
        C.adv_duty[1][i] = 50.0f;
    }
    for (i = 0; i < CE_VX_DIST; i++) {
        C.adv_pfactor[0][i] = 2.0f;
        C.adv_pfactor[1][i] = 0.0f;
    }
    C.adv_pfactor[1][3] = 1.0f;                       /* -10 degrees */
    C.adv_pfactor[1][5] = 3.0f;                       /* +10 degrees */
    for (index = 0; index < CE_VX_CAMS; index++) {
        int intake;
        ce_vx_init(&V, &C, index);
        intake = V.cam == 0;
        FLT_EQ(ce_vx_closed_loop(&V, &in, 30.0f, 20.0f), 40.0f);
        FLT_EQ(V.distance, intake ? 10.0f : -10.0f);
        FLT_EQ(V.status_p_term, intake ? 20.0f : -10.0f);
        FLT_EQ(V.status_output, 40.0f);
        FLT_EQ(ce_vx_closed_loop(&V, &in, 20.0f, 30.0f), intake ? 0.0f : 80.0f);
        FLT_EQ(V.distance, intake ? -10.0f : 10.0f);
        FLT_EQ(V.status_p_term, intake ? -20.0f : 30.0f);
    }

    /* AdvancedModeInterpolatesPressureAndHandlesInvalidSensor */
    ce_vx_defaults(&C);
    C.advanced = 1;
    setup_adv_pid(&C, 0);
    for (i = 0; i < CE_VX_OILP; i++) {
        C.adv_oil_bins[0][i] = (float)i * 100.0f;     /* setLinearCurve(0, 500, 1) */
        C.adv_duty[0][i] = 10.0f + (float)i * 10.0f;
    }
    ce_vx_init(&V, &C, 0);
    in.oil_pressure = 250.0f;
    FLT_EQ(ce_vx_closed_loop(&V, &in, 20.0f, 20.0f), 35.0f);
    in.oil_pressure = 0.0f;                           /* invalid sensor reads as 0 */
    FLT_EQ(ce_vx_closed_loop(&V, &in, 20.0f, 20.0f), 10.0f);
}

static void iterm_tests(void)
{
    ce_vx_in in;
    int advanced, cam, i;

    in_clear(&in);
    /* IntegralBoundsApplyInBothModesAndResetOnBurn */
    for (advanced = 0; advanced < 2; advanced++) {
        for (cam = 0; cam < 2; cam++) {
            ce_vx_defaults(&C);
            C.advanced = advanced;
            setup_adv_pid(&C, cam);
            C.pid[cam].i = 100.0f;
            C.itermin_intake = -2.0f;
            C.itermax_intake = 3.0f;
            C.itermin_exhaust = -4.0f;
            C.itermax_exhaust = 5.0f;
            adv_flat(&C);
            ce_vx_init(&V, &C, cam);
            for (i = 0; i < 10; i++)
                (void)ce_vx_closed_loop(&V, &in, 20.0f, 10.0f);
            FLT_EQ(ce_vx_closed_loop(&V, &in, 20.0f, 20.0f), cam == 0 ? 3.0f : 5.0f);
            for (i = 0; i < 10; i++)
                (void)ce_vx_closed_loop(&V, &in, 10.0f, 20.0f);
            FLT_EQ(ce_vx_closed_loop(&V, &in, 20.0f, 20.0f), cam == 0 ? -2.0f : -4.0f);
            ce_vx_config_changed(&V, 0);
            FLT_EQ(ce_vx_closed_loop(&V, &in, 20.0f, 20.0f), 0.0f);
        }
    }
}

static void output_tests(void)
{
    ce_vx_in in;
    float out;
    int i;

    in_clear(&in);
    /* AdvancedModeClampsFinalCommandAndDrivesPwm */
    ce_vx_defaults(&C);
    C.advanced = 1;
    setup_adv_pid(&C, 0);
    C.pid[0].min_v = 10.0f;
    C.pid[0].max_v = 90.0f;
    for (i = 0; i < CE_VX_OILP; i++)
        C.adv_duty[0][i] = 50.0f;
    for (i = 0; i < CE_VX_DIST; i++)
        C.adv_pfactor[0][i] = 10.0f;
    ce_vx_init(&V, &C, 0);
    out = ce_vx_closed_loop(&V, &in, 30.0f, 20.0f);
    FLT_EQ(out, 90.0f);
    FLT_EQ(V.status_output, 90.0f);
    FLT_EQ(V.status_p_term, 100.0f);
    FLT_EQ(ce_vx_set_output(&V, 1, out), 90.0f);
    FLT_EQ(V.output, 90.0f);
    FLT_EQ(ce_vx_closed_loop(&V, &in, 20.0f, 30.0f), 10.0f);
    FLT_EQ(V.status_output, 10.0f);
    FLT_EQ(ce_vx_set_output(&V, 0, 5.0f), 0.0f);
    FLT_EQ(V.output, 0.0f);

    /* DoesNotActuateWithoutAnyCamMeasurement: no plant -> the duty is 0 */
    ce_vx_defaults(&C);
    pid_cfg(&C.pid[0], 1.0f, 0.0f, 0.0f, 0.0f, 10.0f, 0.0f, 100.0f);
    C.min_rpm = 500.0f;
    set_table(&C, 20.0f);
    ce_vx_init(&V, &C, 0);
    in.plant_ok = 0;
    in.secs_since_start = 5.0f;
    FLT_EQ(ce_vx_fast(&V, &in), 0.0f);
    /* with a measurement: P only, target 20 - position 0 = 20 % (rusEFI's 0.2 duty) */
    in.plant_ok = 1;
    in.plant = 0.0f;
    FLT_EQ(ce_vx_fast(&V, &in), 20.0f);
    /* StopsDrivingAfterCamPulsesStop: the measurement goes stale -> 0 again */
    in.plant_ok = 0;
    FLT_EQ(ce_vx_fast(&V, &in), 0.0f);
}

void test_vvtx(void)
{
    setpoint_tests();
    plant_tests();
    closed_loop_tests();
    advanced_tests();
    iterm_tests();
    output_tests();
}
