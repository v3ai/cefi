/* test_hpfp.c - the high pressure fuel pump controller (ce_hpfp.c).
 * The cases HPFP.* are rusEFI's unit_tests/tests/test_hpfp.cpp at 4185dc5, with its
 * numbers (EXPECT_FLOAT_EQ = within 4 ulp; EXPECT_NEAR with rusEFI's tolerance).
 * Where rusEFI's tune storage quantises a value (scaled_channel), the test applies the
 * same rounding, so 37.6923 degrees comes out as it does there. The rest are cefi's:
 * the deadtime, the start/stop conditions, and a run of the event loop through an
 * angle scheduler.
 * The controller reads the tune in place (ce_p2_gdi.h). The ported tests keep port-gdi's float settings struct
 * (tests/fx_gdi.h): a test fills it in rusEFI's own numbers, the macros below write it into a tune before every library call,
 * rounded to the stored type and scale as rusEFI's scaled_channel stores it. */
#include <string.h>
#include "t.h"
#include "ce_hpfp.h"
#include "ce_fmath.h"
#include "ce_cfg.h"
#include "ce_cfg2.h"
#include "fx_gdi.h"

static float fabsf_(float x)
{
    return ce_fabs(x);
}

/* EXPECT_FLOAT_EQ: within 4 ulp (the ulp of the larger magnitude) */
static void feq(float got, float want, const char *what, int line)
{
    float m = ce_fmax(fabsf_(got), fabsf_(want));
    float tol = m * 4.0f * 1.1920929e-7f;

    if (tol < 1e-30f)
        tol = 1e-30f;
    t_check(fabsf_(got - want) <= tol, what, "tests/test_hpfp.c", line);
    if (!(fabsf_(got - want) <= tol))
        printf("      got %ld/1e6 want %ld/1e6\n", (long)ce_f2i_round(got * 1e6f),
               (long)ce_f2i_round(want * 1e6f));
}

static void fnear(float got, float want, float tol, const char *what, int line)
{
    t_check(fabsf_(got - want) <= tol, what, "tests/test_hpfp.c", line);
}

#define FEQ(g, w)      feq((g), (w), #g, __LINE__)
#define FNEAR(g, w, t) fnear((g), (w), (t), #g, __LINE__)

/* mix a float result into the digest (as thousandths) */
static void mixf(float v)
{
    t_mix_u32((p_u32)ce_f2i_round(v * 1000.0f));
}

/* the tune stores a value as an integer count of `step`: round half away */
static float quant(float v, float step)
{
    return (float)ce_f2i_round(v / step) * step;
}

static ce_hpfp_cfg C;
static ce_hpfp H;
static ce_hpfp_in IN;

static ce_cfg T;                        /* the tune the pump reads: the factory tune with the fixture written over it */
static int t_ready;

static const ce_cfg *tune_of(const ce_hpfp_cfg *x)
{
    if (!t_ready) {
        ce_cfg_defaults(&T);
        t_ready = 1;
    }
    fx_hpfp_sync(&T, x);
    return &T;
}

#define ce_hpfp_fuel_percent(c, in, rpm) ce_hpfp_fuel_percent(tune_of(c), (in), (rpm))
#define ce_hpfp_pi(h, c, in, rpm, cf) ce_hpfp_pi((h), tune_of(c), (in), (rpm), (cf))
#define ce_hpfp_pump_angle(h, c, in, rpm) ce_hpfp_pump_angle((h), tune_of(c), (in), (rpm))
#define ce_hpfp_next_lobe(h, c, in) ce_hpfp_next_lobe((h), tune_of(c), (in))
#define ce_hpfp_fast(h, c, in, ev) ce_hpfp_fast((h), tune_of(c), (in), (ev))
#define ce_hpfp_next_event(h, c, in, ev) ce_hpfp_next_event((h), tune_of(c), (in), (ev))
#define ce_hpfp_event(h, c, in, kind, phase, nx) ce_hpfp_event((h), tune_of(c), (in), (kind), (phase), (nx))
#define ce_hpfp_is_gdi(c, v) ce_hpfp_is_gdi(tune_of(c), (v))
#define ce_hpfp_validate(c) ce_hpfp_validate(tune_of(c))

/* rusEFI's TEST_ENGINE: no pump configured, unit tests' defaults (min angle 10,
   activation 30, decay 2000, P 0.01, I 0.0003, peak 10), 4 cylinders, no sensors */
static void fresh(void)
{
    int i;

    ce_hpfp_defaults(&C);
    C.cam_lobes = 0;
    C.pump_volume = 0.0f;
    C.cylinders = 4;
    for (i = 0; i < CE_HPFP_LOBE_PROFILE_SIZE; i++) {
        C.lobe_qty[i] = 0.0f;
        C.lobe_angle[i] = 0.0f;
    }
    ce_hpfp_init(&H);
    memset(&IN, 0, sizeof IN);
    IN.cycle_deg = 720.0f;
    IN.valve_ok = 0;
    IN.vbatt_ok = 0;
}

static void set_target_tables(void)
{
    int i, r, c;

    for (i = 0; i < CE_HPFP_TARGET_SIZE; i++) {
        C.target_rpm[i] = (float)(i * 1000 < 8000 ? i * 1000 : 8000);   /* one bin every 1000 RPM */
        C.target_load[i] = (float)(i * 20 < 200 ? i * 20 : 200);        /* every 20 kPa */
    }
    for (r = 0; r < CE_HPFP_TARGET_SIZE; r++)
        for (c = 0; c < CE_HPFP_TARGET_SIZE; c++)
            C.target[r][c] = (float)(1000 * r + 10 * c);
}

static void set_profile(void)
{
    int i;

    for (i = 0; i < CE_HPFP_LOBE_PROFILE_SIZE; i++) {
        /* uint8 autoscale 0.5 in the tune */
        C.lobe_qty[i] = quant((float)(100.0 * i / (CE_HPFP_LOBE_PROFILE_SIZE - 1)), 0.5f);
        C.lobe_angle[i] = quant((float)(150.0 * i / (CE_HPFP_LOBE_PROFILE_SIZE - 1)), 0.5f);
    }
}

static void test_zero_lobes(void)
{
    ce_hpfp_ev ev;

    fresh();
    IN.valve_ok = 1;                       /* hpfpValvePin = A2 */
    C.cam_lobes = 0;
    C.pump_volume = 0.29f;
    IN.injection_mass_g = 0.01f * CE_HPFP_FUEL_DENSITY;
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 2000.0f), 0.0f);
    FEQ(ce_hpfp_pump_angle(&H, &C, &IN, 2000.0f), 0.0f);
    FEQ(H.fuel_requested_percent, 0.0f);
    IN.rpm = 2000.0f;
    CHECK(!ce_hpfp_fast(&H, &C, &IN, &ev));
    CHECK(!H.is_active);
    CHECK(!ce_hpfp_is_gdi(&C, 1));
}

static void test_lobe(void)
{
    static const int map[5] = { CE_HPFP_CAM_NONE, CE_HPFP_CAM_IN1, CE_HPFP_CAM_EX1,
                                CE_HPFP_CAM_IN2, CE_HPFP_CAM_EX2 };
    int cam, i;

    fresh();
    C.cam = CE_HPFP_CAM_NONE;
    C.peak_pos = 123;
    C.cam_lobes = 3;
    IN.vvt[0][0] = 40.0f;                  /* bank 0 */
    IN.vvt[0][1] = 80.0f;
    IN.vvt[1][0] = 120.0f;                 /* bank 1 */
    IN.vvt[1][1] = 160.0f;

    /* all five cam modes, several cycles, to see the wrap around */
    for (cam = 0; cam < 5; cam++) {
        C.cam = map[cam];
        for (i = 0; i < 4; i++) {
            float a = ce_hpfp_next_lobe(&H, &C, &IN);
            FEQ(a, (float)(240 + 123 + cam * 20));
            mixf(a);
            FEQ(ce_hpfp_next_lobe(&H, &C, &IN), (float)(480 + 123 + cam * 20));
            FEQ(ce_hpfp_next_lobe(&H, &C, &IN), (float)(0 + 123 + cam * 20));
        }
    }
    /* many lobes: next_index * 720 does not fit a 16-bit int */
    C.cam = CE_HPFP_CAM_NONE;
    C.cam_lobes = 100;
    H.lobe_index = 98;
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 123.0f + 712.0f);   /* 99 * 720 / 100 = 712 */
    H.lobe_index = 0;
    /* a different number of lobes */
    C.cam = CE_HPFP_CAM_NONE;
    C.cam_lobes = 4;
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 180.0f + 123.0f);
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 360.0f + 123.0f);
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 540.0f + 123.0f);
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 0.0f + 123.0f);
    /* and the peak position */
    C.peak_pos = 95;
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 180.0f + 95.0f);
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 360.0f + 95.0f);
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 540.0f + 95.0f);
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 0.0f + 95.0f);
}

static void test_replacement_fuel(void)
{
    int i;

    fresh();
    C.cylinders = 4;
    C.cam_lobes = 4;
    IN.injection_mass_g = 0.05f /* cc/cyl */ * CE_HPFP_FUEL_DENSITY;
    C.pump_volume = 0.2f;                  /* cc/lobe */

    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1000.0f), 25.0f);
    C.cam_lobes = 3;                       /* a different number of lobes */
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1000.0f), 25.0f * 1.333333333f);
    IN.injection_mass_g = 0.1f * CE_HPFP_FUEL_DENSITY;     /* more fuel */
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1000.0f), 50.0f * 1.333333333f);
    C.cylinders = 6;                       /* more cylinders; maxed out */
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1000.0f), 50.0f * 2.0f);

    /* compensation */
    C.cylinders = C.cam_lobes;
    for (i = 0; i < CE_HPFP_COMP_RPM_SIZE; i++)
        C.comp_rpm[i] = (float)(i * 1000 < 8000 ? i * 1000 : 8000);    /* every 1000 RPM */
    for (i = 0; i < CE_HPFP_COMP_SIZE; i++) {
        /* uint16 autoscale 0.001 in the tune; min(i * 0.05f, 60.f) */
        float v = (float)i * 0.05f;
        C.comp_load[i] = quant(v < 60.0f ? v : 60.0f, 0.001f);
    }
    C.comp[2][1] = -10.0f;
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1000.0f), 40.0f);    /* -10, in cell */
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1500.0f), 45.0f);    /* -5, half way */
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 2000.0f), 50.0f);    /* -0, in next cell */
    C.comp[2][1] = 20.0f;
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1000.0f), 70.0f);
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1500.0f), 60.0f);
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 2000.0f), 50.0f);
    /* 25 % more fuel (62.5 base), half way between comp 20 and 0 */
    IN.injection_mass_g = 0.125f * CE_HPFP_FUEL_DENSITY;
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1000.0f), 72.5f);
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1500.0f), 67.5f);
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 2000.0f), 62.5f);
}

static void test_pi(void)
{
    ce_hpfp m;

    fresh();
    C.target_decay = 0.0f;
    C.pid_p = 0.0f;
    C.pid_i = 0.0f;
    C.peak_pos = 0;
    C.cylinders = 4;
    C.cam_lobes = 4;
    IN.injection_mass_g = 0.05f * CE_HPFP_FUEL_DENSITY;
    C.pump_volume = 0.2f;
    ce_hpfp_init(&m);
    set_target_tables();

    IN.load = 40.0f;                       /* Map mock */
    IN.fp_ok = 1;
    IN.fp_kpa = 1000.0f;                   /* FuelPressureHigh mock */
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, 120.0f), -20.0f);     /* integral clamp */
    FEQ(m.i_control_percent, -20.0f);
    FEQ(m.pressure_target_kpa, 2010.0f);
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, -40.0f), 40.0f);
    FEQ(m.i_control_percent, 40.0f);
    FEQ(m.pressure_target_kpa, 2010.0f);

    /* pressure decay */
    ce_hpfp_pi(&m, &C, &IN, 4000.0f, 0.0f);
    FEQ(m.pressure_target_kpa, 2040.0f);
    ce_hpfp_pi(&m, &C, &IN, 1000.0f, 0.0f);
    FEQ(m.pressure_target_kpa, 2040.0f);
    C.target_decay = 1000.0f;
    ce_hpfp_pi(&m, &C, &IN, 1000.0f, 0.0f);
    FEQ(m.pressure_target_kpa, 2035.0f);                       /* 5 ms of decay */

    /* proportional gain */
    ce_hpfp_reset_quantity(&m);
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, 0.0f), 0.0f);         /* validate reset */
    FEQ(m.pressure_target_kpa, 2010.0f);
    C.pid_p = 0.01f;
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, 0.0f), 10.10f);
    C.pid_p = 0.02f;
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, 0.0f), 20.20f);

    /* integral gain */
    C.pid_i = 0.001f;
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, 0.0f), 20.368334f);
    FEQ(m.i_control_percent, 0.168333333f);
    mixf(m.i_control_percent * 1000.0f);

    /* no pressure sensor: no PI, the target still moves */
    IN.fp_ok = 0;
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, 0.0f), 0.0f);
}

static void test_angle(void)
{
    ce_hpfp m;
    float a;

    fresh();
    C.target_decay = 0.0f;
    C.pid_p = 0.0f;
    C.pid_i = 0.0f;
    C.peak_pos = 0;
    C.cylinders = 4;
    C.cam_lobes = 4;
    IN.injection_mass_g = 0.05f * CE_HPFP_FUEL_DENSITY;
    C.pump_volume = 0.2f;
    set_target_tables();
    set_profile();
    ce_hpfp_init(&m);

    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1000.0f), 25.0f);        /* baseline */
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, 10.0f), 0.0f);        /* no PI */
    a = ce_hpfp_pump_angle(&m, &C, &IN, 1000.0f);
    FNEAR(a, 37.5f, 0.4f);
    mixf(a);

    IN.injection_mass_g = 0.08f * CE_HPFP_FUEL_DENSITY;
    FEQ(ce_hpfp_fuel_percent(&C, &IN, 1000.0f), 40.0f);
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, 10.0f), 0.0f);
    a = ce_hpfp_pump_angle(&m, &C, &IN, 1000.0f);
    FNEAR(a, 60.0f, 0.4f);
    mixf(a);

    C.pid_p = 0.01f;
    IN.load = 40.0f;
    IN.fp_ok = 1;
    IN.fp_kpa = 1000.0f;
    FEQ(ce_hpfp_pi(&m, &C, &IN, 1000.0f, 10.0f), 10.1f);
    a = ce_hpfp_pump_angle(&m, &C, &IN, 1000.0f);
    FNEAR(a, 50.1f * 1.5f, 0.4f);
    mixf(a);
}

/* rusEFI's test uses a mock executor and hand-run events: here the events come back
   as ce_hpfp_ev and are checked the same way (angle, kind, absolute or relative) */
static void test_schedule(void)
{
    ce_hpfp_ev ev, nx;

    fresh();
    C.cylinders = 4;
    C.cam_lobes = 4;
    C.pump_volume = 0.2f;
    set_target_tables();
    set_profile();
    C.activation_angle = 30;
    C.peak_pos = 90;          /* events after the next tooth: peak pos occurs after it */
    IN.valve_ok = 1;          /* hpfpValvePin = A2 */

    /* setRpmValue(1000) runs the fast callback with injection mass 0: no-op, off event */
    IN.rpm = 1000.0f;
    CHECK(ce_hpfp_fast(&H, &C, &IN, &ev));
    CHECK(H.is_active);
    CHECK(ev.kind == CE_HPFP_EV_OFF);
    CHECK(ev.absolute);
    FNEAR(ev.angle, 270.0f, 0.001f);
    mixf(ev.angle);

    IN.injection_mass_g = 0.05f * CE_HPFP_FUEL_DENSITY;
    CHECK(!ce_hpfp_fast(&H, &C, &IN, &ev));    /* already running: no new event */
    FNEAR(H.requested_pump, 37.6923065f, 0.001f);

    /* the off event happens: the next lobe's on event */
    CHECK(ce_hpfp_event(&H, &C, &IN, CE_HPFP_EV_OFF, 270.0f, &nx));
    CHECK(!H.valve_state);
    FEQ(H.deactivation_phase, 270.0f);
    CHECK(nx.kind == CE_HPFP_EV_ON);
    CHECK(nx.absolute);
    FNEAR(nx.angle, 450.0f - 37.6923065f, 0.001f);
    mixf(nx.angle);

    /* the on event happens: the off event, activation angle later, relative */
    CHECK(ce_hpfp_event(&H, &C, &IN, CE_HPFP_EV_ON, 412.3f, &nx));
    CHECK(H.valve_state);
    FEQ(H.activation_phase, 412.3f);
    CHECK(nx.kind == CE_HPFP_EV_OFF);
    CHECK(!nx.absolute);
    FEQ(nx.angle, 30.0f);
    CHECK(H.angle_above_min);
    CHECK(H.next_lobe == 2);
}

/* rusEFI's HPFP.LobeAngleTruncated asserts the current (truncating) behaviour */
static void test_lobe_truncated(void)
{
    fresh();
    C.cam = CE_HPFP_CAM_NONE;
    C.peak_pos = 0;
    C.cam_lobes = 7;
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 102.0f);   /* 720 / 7 = 102.857 in rusEFI too */
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 205.0f);   /* 205.714 */
}

static void test_deadtime_and_stop(void)
{
    ce_hpfp_ev ev;
    int i;

    fresh();
    C.cylinders = 4;
    C.cam_lobes = 4;
    C.pump_volume = 0.2f;
    set_target_tables();
    set_profile();
    C.peak_pos = 90;
    IN.valve_ok = 1;
    for (i = 0; i < CE_HPFP_DEADTIME_SIZE; i++) {
        C.dead_volts[i] = (float)(8 + i * 2);          /* 8 .. 22 V */
        C.dead_ms[i] = 1.0f + 0.1f * (float)i;         /* 1.0 .. 1.7 ms */
    }
    IN.injection_mass_g = 0.05f * CE_HPFP_FUEL_DENSITY;
    IN.rpm = 3000.0f;
    IN.vbatt_ok = 1;
    IN.vbatt = 13.0f;                                  /* halfway 12 .. 14: 1.25 ms */
    CHECK(ce_hpfp_fast(&H, &C, &IN, &ev));
    FNEAR(H.deadangle, 1.25f * 3000.0f * 0.006f, 0.001f);
    mixf(H.deadangle);
    CHECK(ev.kind == CE_HPFP_EV_ON);
    /* the on angle is the lobe, less the stroke angle, less the deadtime */
    FNEAR(ev.angle, 90.0f + 180.0f - H.requested_pump - H.deadangle, 0.001f);
    IN.vbatt_ok = 0;                                   /* no battery reading: 12 V, 1.2 ms */
    CHECK(!ce_hpfp_fast(&H, &C, &IN, &ev));
    FNEAR(H.deadangle, 1.2f * 3000.0f * 0.006f, 0.001f);

    /* the engine stops: everything resets */
    H.i_control_percent = 5.0f;
    IN.rpm = 50.0f;
    CHECK(!ce_hpfp_fast(&H, &C, &IN, &ev));
    CHECK(!H.is_active);
    FEQ(H.requested_pump, 0.0f);
    FEQ(H.deadangle, 0.0f);
    FEQ(H.i_control_percent, 0.0f);
    FEQ(H.pressure_target_kpa, 0.0f);
    /* it keeps its events going (as rusEFI: m_running stays), a valve that vanishes stops them */
    IN.valve_ok = 0;
    CHECK(!ce_hpfp_next_event(&H, &C, &IN, &ev));
    CHECK(H.no_valve);
    CHECK(!H.running);

    /* two stroke: the cam runs at crank speed (cycle 360), the vvt is not halved */
    fresh();
    C.cam_lobes = 2;
    C.peak_pos = 0;
    C.cam = CE_HPFP_CAM_IN1;
    IN.vvt[0][0] = 40.0f;
    IN.cycle_deg = 360.0f;
    FEQ(ce_hpfp_next_lobe(&H, &C, &IN), 40.0f + 360.0f);
    /* a nonsense cycle length and cam do not divide by zero */
    IN.cycle_deg = 0.0f;
    C.cam = 9;
    (void)ce_hpfp_next_lobe(&H, &C, &IN);
}

/* The valve events through a small angle scheduler over several engine cycles: the
   valve opens before each lobe by (stroke + dead angle), stays on for the activation
   angle, and there is one open per lobe when the pump is asked for more than the minimum. */
static void test_cycle_run(void)
{
    ce_hpfp_ev ev;
    float t_on[16], t_off[16];
    float now = 0.0f, due, moment = 0.0f;
    int n_on = 0, n_off = 0, pending = 0, relative, kind, i;
    float cycle_base = 0.0f;

    fresh();
    C.cylinders = 4;
    C.cam_lobes = 3;
    C.pump_volume = 0.2f;
    set_target_tables();
    set_profile();
    C.peak_pos = 10;
    IN.valve_ok = 1;
    IN.rpm = 1000.0f;
    IN.injection_mass_g = 0.05f * CE_HPFP_FUEL_DENSITY;
    CHECK(ce_hpfp_fast(&H, &C, &IN, &ev));
    pending = 1;
    relative = !ev.absolute;
    kind = ev.kind;
    due = ev.angle;
    (void)relative;
    for (i = 0; i < 12 && pending; i++) {
        float phase;
        ce_hpfp_ev nx;

        /* run the engine to the due angle: absolute angles are phases in [0, 720) and
           the next occurrence after `now` counts; relative ones add to the moment */
        if (ev.absolute) {
            phase = due;
            while (cycle_base + phase < now)
                cycle_base += 720.0f;
            moment = cycle_base + phase;
        } else {
            moment = moment + due;
        }
        now = moment;
        if (kind == CE_HPFP_EV_ON)
            t_on[n_on++] = moment;
        else
            t_off[n_off++] = moment;
        pending = ce_hpfp_event(&H, &C, &IN, kind, moment - cycle_base, &nx) ? 1 : 0;
        ev = nx;
        kind = nx.kind;
        due = nx.angle;
    }
    /* 3 lobes of 240 degrees: on/off pairs; off follows on by the activation angle */
    CHECK(n_on >= 3);
    for (i = 0; i < n_on && i < n_off; i++) {
        float d = t_off[i + (t_off[0] < t_on[0] ? 1 : 0)] - t_on[i];

        if (i + (t_off[0] < t_on[0] ? 1 : 0) < n_off)
            FNEAR(d, 30.0f, 0.01f);
    }
    for (i = 1; i < n_on; i++)
        FNEAR(t_on[i] - t_on[i - 1], 240.0f, 0.01f);
    mixf(t_on[0]);
    mixf(t_on[n_on - 1]);
}

static void test_defaults(void)
{
    static ce_cfg D, F;
    static unsigned char pd[CE_PAGE2_SIZE], pf[CE_PAGE2_SIZE];
    ce_hpfp_cfg d;
    int i, j, diff = 0;

    /* setDefaultHPFP + setGdiDefaults + setBoschHDEV_5_injectors values, as the tune stores them */
    ce_cfg_defaults(&D);
    CHECK(D.hpfpCamLobes == 3);
    CHECK(D.hpfpPeakPos == 10);
    CHECK(D.hpfpMinAngle == 10);
    CHECK(D.hpfpActivationAngle == 30);
    FEQ(CE_F_hpfpPumpVolume(&D), 0.29f);
    FEQ(CE_F_hpfpPidP(&D), 0.01f);
    FNEAR(CE_F_hpfpPidI(&D), 0.0003f, 1e-8f);
    CHECK(D.hpfpTargetDecay == 2000);
    CHECK(D.hpfpTargetLoadBins[3] == 600);                  /* 60.0, x0.1 */
    CHECK(D.hpfpTargetLoadBins[9] == 1800);
    CHECK(D.hpfpTargetRpmBins[0] * 50 == 650);
    CHECK(D.hpfpTargetRpmBins[1] * 50 == 800);
    CHECK(D.hpfpTargetRpmBins[9] * 50 == 7000);
    CHECK(D.hpfpTarget[4 * 10 + 4] == 5000);
    CHECK(D.hpfpLobeProfileQuantityBins[15] == 200);        /* 100 %, x0.5 */
    CHECK(D.hpfpLobeProfileAngle[15] == 240);               /* 120 deg */
    CHECK(D.hpfpDeadtimeVoltsBins[0] == 8);
    CHECK(D.hpfpDeadtimeVoltsBins[7] == 16);
    CHECK(D.hpfpDeadtimeVoltsBins[2] == 10);                /* 10.5 truncated by the uint8 storage */
    CHECK(D.hpfpCompensationLoadBins[0] == 5);              /* 0.005 cc, x0.001 */
    CHECK(D.hpfpCompensationLoadBins[9] == 120);
    CHECK(ce_cfg_check(&D) == 0);                           /* the factory tune passes the pump's checks */

    /* the tune's defaults are port-gdi's, byte for byte, over the gdi area */
    ce_cfg_defaults(&F);
    ce_hpfp_defaults(&d);
    fx_hpfp_sync(&F, &d);
    {
        ce_gdi_cfg g;
        ce_gdi_flow_cfg f;

        ce_gdi_defaults(&g);
        fx_gdi_sync(&F, &g);
        ce_gdi_flow_defaults(&f);
        fx_flow_sync(&F, &f);
    }
    memset(pd, 0, sizeof(pd));
    memset(pf, 0, sizeof(pf));
    ce_cfg2_encode(&D, pd);
    ce_cfg2_encode(&F, pf);
    for (j = 0; j < CE_P2_NAREAS; j++) {
        if (strcmp(ce_p2_areas[j].id, "gdi") != 0)
            continue;
        for (i = ce_p2_areas[j].off; i < ce_p2_areas[j].off + ce_p2_areas[j].size; i++)
            if (pd[i] != pf[i]) {
                diff++;
                printf("default differs: gdi byte %d: tune %d, fixture %d\n", i, pd[i], pf[i]);
            }
    }
    CHECK(diff == 0);
}

/* validateGdi + the axis checks of validateConfig */
static void test_validate(void)
{
    ce_hpfp_cfg d;

    ce_hpfp_defaults(&d);
    CHECK(ce_hpfp_validate(&d));                /* 360 / 3 = 120 = the last angle */
    d.lobe_angle[15] = 119.0f;
    CHECK(!ce_hpfp_validate(&d));
    d.lobe_angle[15] = 120.5f;
    CHECK(!ce_hpfp_validate(&d));
    ce_hpfp_defaults(&d);
    d.cam_lobes = 4;                            /* 90 expected */
    CHECK(!ce_hpfp_validate(&d));
    d.lobe_angle[15] = 90.0f;
    CHECK(ce_hpfp_validate(&d));
    d.cam_lobes = 0;                            /* no pump: nothing is checked */
    d.lobe_angle[15] = 7.0f;
    d.target_rpm[3] = 0.0f;
    CHECK(ce_hpfp_validate(&d));

    ce_hpfp_defaults(&d);
    d.target_rpm[4] = d.target_rpm[3];
    CHECK(!ce_hpfp_validate(&d));
    ce_hpfp_defaults(&d);
    d.target_load[2] = d.target_load[1] - 1.0f;
    CHECK(!ce_hpfp_validate(&d));
    ce_hpfp_defaults(&d);
    d.dead_volts[5] = d.dead_volts[4];
    CHECK(!ce_hpfp_validate(&d));
    ce_hpfp_defaults(&d);
    d.lobe_qty[9] = d.lobe_qty[8];
    CHECK(!ce_hpfp_validate(&d));
    ce_hpfp_defaults(&d);
    d.comp_rpm[1] = d.comp_rpm[0] - 1.0f;
    CHECK(!ce_hpfp_validate(&d));
    /* the tune's check (ce_cfg_check) refuses the same tune: the pump is set up, an axis does not ascend. A stored count is
       always finite, so ensureArrayIsAscending's non-finite case cannot arise. */
    ce_hpfp_defaults(&d);
    d.target_rpm[CE_HPFP_TARGET_SIZE - 1] = d.target_rpm[CE_HPFP_TARGET_SIZE - 2];
    CHECK(!ce_hpfp_validate(&d));
    CHECK(ce_cfg_check(tune_of(&d)) != 0);
    ce_hpfp_defaults(&d);
    CHECK(ce_cfg_check(tune_of(&d)) == 0);
}

void test_hpfp(void)
{
    test_zero_lobes();
    test_lobe();
    test_replacement_fuel();
    test_pi();
    test_angle();
    test_schedule();
    test_lobe_truncated();
    test_deadtime_and_stop();
    test_cycle_run();
    test_defaults();
    test_validate();
}
