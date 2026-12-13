/* test_act.c - the actuator libraries (ce_act.h), against numbers from rusEFI's unit tests.
 * Translated from rusEFI at 4185dc5 (unit_tests/tests), (C) rusEFI contributors, GPL v3:
 *   actuators/test_fan_control.cpp, test_fuel_pump.cpp, test_fuel_pump_pwm.cpp,
 *   test_alternator.cpp, test_alternator_voltage_target_set_point.cpp, test_tacho.cpp,
 *   test_speedometer.cpp, test_aux_valves.cpp, test_gppwm.cpp, test_vvt.cpp (advanced mode),
 *   ac/ac_pressure_test.cpp, test_bench_test.cpp, test_harley_acr.cpp,
 *   test_check_engine_light.cpp, controllers/algo/test_closed_loop_idle.cpp.
 * The scenarios and every expected number are rusEFI's (the same assertions pass in rusEFI's
 * own test binary); the mocks of its engine are plain inputs here. Where a rusEFI test
 * needs its PWM driver, scheduler or sensor objects, the part that is the module's own
 * logic is kept and the rest is left out (listed in the report). */
#include <string.h>
#include "t.h"
#include "ce_act.h"
#include "fx_act.h"
#include "ce_fmath.h"
#include "ce_tab.h"

#define FN(got, want, tol) \
    t_check(ce_fabs((float)(got) - (float)(want)) <= (float)(tol), #got " ~ " #want, __FILE__, __LINE__)

static void mixf(float v)
{
    t_mix_u32((p_u32)ce_f2i_round(v * 1000.0f));
}

static float from_bits(p_u32 b)
{
    float f;

    memcpy(&f, &b, sizeof f);
    return f;
}

static cea_val val(float v)
{
    cea_val r;

    r.v = v;
    r.ok = 1;
    return r;
}

static cea_val bad(void)
{
    cea_val r;

    r.v = 0.0f;
    r.ok = 0;
    return r;
}

/* ================================================================ base */
static void base(void)
{
    cea_timer t;
    cea_hyst h;
    cea_deadband d;
    ce_fpid p;
    ce_fpid_cfg pc;
    cea_outpin o;
    char buf[64];
    float bins[3], vals[3];

    /* Timer: new one has elapsed, strictly greater afterwards */
    cea_timer_init(&t);
    CHECK(cea_timer_elapsed_ms(&t, 5u, 1000.0f));
    cea_timer_reset(&t, 100u);
    CHECK(!cea_timer_elapsed_ms(&t, 1100u, 1000.0f));
    CHECK(cea_timer_elapsed_ms(&t, 1101u, 1000.0f));
    CHECK(cea_timer_elapsed_ms(&t, 100u, 0.0f));
    cea_timer_reset(&t, 0xFFFFFF00UL);          /* wraps */
    CHECK(!cea_timer_elapsed_ms(&t, 0x100u, 600.0f));   /* 0x200 ms since the reset */
    CHECK(cea_timer_elapsed_ms(&t, 0x100u, 100.0f));

    /* Hysteresis: strict compares */
    h.on = 0;
    CHECK(!cea_hyst_value(&h, 10.0f, 10.0f, 5.0f));
    CHECK(cea_hyst_value(&h, 10.1f, 10.0f, 5.0f));
    CHECK(cea_hyst_value(&h, 5.0f, 10.0f, 5.0f));
    CHECK(!cea_hyst_value(&h, 4.9f, 10.0f, 5.0f));

    /* Deadband: sticky inside the band */
    d.last = 0;
    CHECK(!cea_db_gt(&d, 5.0f, 100.0f, 100.0f));
    CHECK(cea_db_gt(&d, 5.0f, 106.0f, 100.0f));
    CHECK(cea_db_gt(&d, 5.0f, 95.0f, 100.0f));
    CHECK(!cea_db_gt(&d, 5.0f, 94.0f, 100.0f));

    /* interpolate2d clamps, NaN gives the first value */
    bins[0] = 0.0f; bins[1] = 10.0f; bins[2] = 20.0f;
    vals[0] = 0.0f; vals[1] = 100.0f; vals[2] = 50.0f;
    FN(ce_curve_f32_f32(bins, 1.0f, vals, 1.0f, 3, -5.0f), 0.0f, 0.0f);
    FN(ce_curve_f32_f32(bins, 1.0f, vals, 1.0f, 3, 5.0f), 50.0f, 0.001f);
    FN(ce_curve_f32_f32(bins, 1.0f, vals, 1.0f, 3, 15.0f), 75.0f, 0.001f);
    FN(ce_curve_f32_f32(bins, 1.0f, vals, 1.0f, 3, 25.0f), 50.0f, 0.0f);
    FN(ce_curve_f32_f32(bins, 1.0f, vals, 1.0f, 3, from_bits(0x7FC00000UL)), 0.0f, 0.0f);

    /* PID (ce_fpid, the canonical one): P only, then the iTerm limits and the output limits */
    memset(&pc, 0, sizeof pc);
    ce_fpid_init(&p, &pc, CE_FPID_PARALLEL);
    pc.p = 1.5f;
    pc.min_v = -100.0f;
    pc.max_v = 100.0f;
    pc.period_ms = 10.0f;
    FN(ce_fpid_out(&p, 30.0f, 20.0f, 0.01f), 15.0f, 0.0f);
    pc.i = 100.0f;
    pc.p = 0.0f;
    ce_fpid_init(&p, &pc, CE_FPID_PARALLEL);
    p.i_term_min = -2.0f;
    p.i_term_max = 3.0f;
    ce_fpid_out(&p, 20.0f, 10.0f, 0.01f);
    ce_fpid_out(&p, 20.0f, 10.0f, 0.01f);
    FN(p.i_term, 3.0f, 0.0f);
    ce_fpid_reset(&p);
    FN(p.i_term, 0.0f, 0.0f);
    /* dTime 0 does not divide */
    FN(ce_fpid_out(&p, 20.0f, 10.0f, 0.0f), 0.0f, 0.0f);
    /* conditional integration keeps only the part of the step that fits */
    ce_fpid_init(&p, &pc, CE_FPID_PARALLEL);
    p.cond_integration = 1;
    pc.max_v = 5.0f;
    pc.min_v = -5.0f;
    pc.i = 100.0f;
    FN(ce_fpid_out(&p, 20.0f, 10.0f, 0.01f), 5.0f, 0.0001f);
    FN(p.i_term, 5.0f, 0.0001f);
    FN(ce_fpid_out(&p, 20.0f, 10.0f, 0.01f), 5.0f, 0.0001f);
    FN(p.i_term, 5.0f, 0.0001f);

    /* output pin modes: electrical level */
    CHECK(cea_pin_electrical(1, CEA_OM_DEFAULT) == 1);
    CHECK(cea_pin_electrical(0, CEA_OM_DEFAULT) == 0);
    CHECK(cea_pin_electrical(1, CEA_OM_INVERTED) == 0);
    CHECK(cea_pin_electrical(0, CEA_OM_INVERTED) == 1);
    CHECK(cea_pin_electrical(1, CEA_OM_OPENDRAIN) == 1);
    CHECK(cea_pin_electrical(0, CEA_OM_OPENDRAIN) == 0);
    CHECK(cea_pin_electrical(1, CEA_OM_OPENDRAIN_INVERTED) == 0);
    CHECK(cea_pin_electrical(0, CEA_OM_OPENDRAIN_INVERTED) == 1);
    CHECK(cea_pin_is_opendrain(CEA_OM_OPENDRAIN) && cea_pin_is_opendrain(CEA_OM_OPENDRAIN_INVERTED));
    CHECK(!cea_pin_is_opendrain(CEA_OM_INVERTED));
    memset(&o, 0, sizeof o);
    o.mode = CEA_OM_INVERTED;
    EQ(cea_outpin_set(&o, 1, 0, 0), 0);
    EQ(o.logic, 1);
    EQ(o.toggles, 1);
    EQ(cea_outpin_set(&o, 0, 0, 1), 0);     /* bench-test locked: ignored */
    EQ(o.logic, 1);
    EQ(cea_outpin_set(&o, 0, 1, 1), 1);     /* forced */
    EQ(o.logic, 0);
    EQ(o.toggles, 2);

    /* pinDiag2string */
    cea_pin_diag_text(buf, sizeof buf, CEA_DIAG_OK);
    CHECK(strcmp(buf, "Ok") == 0);
    cea_pin_diag_text(buf, sizeof buf, CEA_DIAG_UNKNOWN);
    CHECK(strcmp(buf, "INVALID") == 0);
    cea_pin_diag_text(buf, sizeof buf, CEA_DIAG_OPEN_LOAD | CEA_DIAG_OVERTEMP);
    CHECK(strcmp(buf, "open_load overtemp") == 0);
    cea_pin_diag_text(buf, sizeof buf, CEA_DIAG_DRIVER_OFF | CEA_DIAG_SHORT_TO_GND | CEA_DIAG_SHORT_TO_BAT |
                      CEA_DIAG_OVERLOAD);
    CHECK(strcmp(buf, "driver_off short_to_gnd short_to_bat overload ") == 0);
    EQ(cea_pin_diag_text(buf, 5u, CEA_DIAG_SHORT_TO_GND), 4);   /* truncated, still terminated */
    CHECK(strcmp(buf, "shor") == 0);
}

/* ================================================================ A/C */
typedef struct acfix {
    cea_ac a;
    cea_ac_cfg c;
    cea_ac_in in;
    p_u32 now;
} acfix;

static void ac_setup(acfix *f)
{
    cea_ac_init(&f->a);
    cea_ac_defaults(&f->c);
    memset(&f->in, 0, sizeof f->in);
    f->in.rpm = 500.0f;                 /* to avoid engineTooSlow */
    f->in.clt = val(90.0f);
    f->in.ac_button = 1;
    f->c.ac_delay_x10 = 0;
    f->now = 1000u;
}

static void ac_p(acfix *f, float p)
{
    f->in.ac_pressure = val(p);
    f->now += 50u;
    cea_ac_slow(&f->a, &f->c, &f->in, f->now);
}

static void ac_step(acfix *f, float p, int low, int high)
{
    ac_p(f, p);
    EQ(f->a.pressure_too_low, low);
    EQ(f->a.pressure_too_high, high);
    EQ(f->a.enabled, !low && !high);
    EQ(f->a.compressor, !low && !high);
    CHECK(!f->a.engine_too_slow && !f->a.engine_too_fast && !f->a.no_clt && !f->a.engine_too_hot &&
          !f->a.tps_too_high);
    mixf(p);
    t_mix_u32((p_u32)f->a.compressor);
}

static void ac_tests(void)
{
    acfix f;
    float e5 = (float)1e-5, e4 = (float)1e-4;

    /* AcPressureTest.pressureTooLow: min 17, max 239, hysteresis 2.0, deadband 5 */
    ac_setup(&f);
    f.c.min_ac_pressure = 17;
    f.c.max_ac_pressure = 239;
    f.c.pressure_hyst_x2 = 4;
    ac_step(&f, (17.0f + 239.0f) / 2.0f, 0, 0);
    ac_step(&f, 17.0f - 5.0f, 0, 0);
    ac_step(&f, (float)(17.0 - 5.0 - 1e-5), 1, 0);
    ac_step(&f, 17.0f, 1, 0);
    ac_step(&f, 17.0f + 5.0f, 1, 0);
    ac_step(&f, (float)(17.0 + 5.0 + 1e-5), 0, 0);

    /* pressureTooHigh */
    ac_setup(&f);
    f.c.min_ac_pressure = 17;
    f.c.max_ac_pressure = 239;
    f.c.pressure_hyst_x2 = 4;
    ac_step(&f, (17.0f + 239.0f) / 2.0f, 0, 0);
    ac_step(&f, 239.0f, 0, 0);
    ac_step(&f, (float)(239.0 + 1e-5), 0, 1);
    ac_step(&f, 239.0f - 2.0f, 0, 1);
    ac_step(&f, (float)(239.0 - 2.0 - 1e-5), 0, 0);

    /* pressureTooHighWithZeroHysteresis (the default limits 100 .. 300) */
    ac_setup(&f);
    f.c.pressure_hyst_x2 = 0;
    ac_step(&f, 200.0f, 0, 0);
    ac_step(&f, 300.0f, 0, 0);
    ac_step(&f, (float)(300.0 + 1e-4), 0, 1);
    ac_step(&f, 300.0f, 0, 1);
    ac_step(&f, (float)(300.0 - 1e-4), 0, 0);

    /* defaultMinAcPressure */
    ac_setup(&f);
    ac_step(&f, 200.0f, 0, 0);
    ac_step(&f, 100.0f - 5.0f, 0, 0);
    ac_step(&f, (float)(100.0 - 5.0 - 1e-5), 1, 0);
    ac_step(&f, 100.0f, 1, 0);
    ac_step(&f, 100.0f + 5.0f, 1, 0);
    ac_step(&f, (float)(100.0 + 5.0 + 1e-5), 0, 0);

    /* defaultMaxAcPressure (hysteresis 10) */
    ac_setup(&f);
    ac_step(&f, 200.0f, 0, 0);
    ac_step(&f, 300.0f, 0, 0);
    ac_step(&f, (float)(300.0 + 1e-4), 0, 1);
    ac_step(&f, 300.0f - 10.0f, 0, 1);
    ac_step(&f, (float)(300.0 - 10.0 - 1e-4), 0, 0);
    (void)e5;
    (void)e4;

    /* FailedPressureFeedbackKeepsCompressorOffAfterCut */
    ac_setup(&f);
    f.c.min_ac_pressure = 17;
    f.c.max_ac_pressure = 239;
    f.c.pressure_hyst_x2 = 4;
    f.in.pressure_sensor_configured = 1;
    ac_p(&f, 100.0f);
    CHECK(f.a.compressor);
    ac_p(&f, 240.0f);
    CHECK(f.a.pressure_too_high);
    CHECK(!f.a.compressor);
    f.in.ac_pressure = bad();
    cea_ac_slow(&f.a, &f.c, &f.in, f.now += 50u);
    CHECK(f.a.pressure_too_high);
    CHECK(!f.a.compressor);
    ac_p(&f, 100.0f);
    CHECK(f.a.compressor);
    ac_p(&f, 10.0f);
    CHECK(f.a.pressure_too_low);
    CHECK(!f.a.compressor);
    f.in.ac_pressure = bad();
    cea_ac_slow(&f.a, &f.c, &f.in, f.now += 50u);
    CHECK(f.a.pressure_too_low);
    CHECK(!f.a.compressor);

    /* UnconfiguredPressureSensorDoesNotBlockCompressor */
    ac_setup(&f);
    f.in.ac_pressure = bad();
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(f.a.enabled && f.a.compressor);

    /* the other limits (ac_control.cpp): too slow, too fast, no CLT, hot, TPS, Lua, delay */
    ac_setup(&f);
    f.in.rpm = 499.0f;
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(f.a.engine_too_slow && !f.a.enabled);
    f.in.rpm = 5300.0f;                 /* maxAcRpm 5000 + deadband 200 */
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(f.a.engine_too_fast && !f.a.enabled);
    f.in.rpm = 4900.0f;                 /* inside the band: stays off */
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(f.a.engine_too_fast);
    f.in.rpm = 4700.0f;
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(!f.a.engine_too_fast && f.a.enabled);
    f.in.clt = bad();
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(f.a.no_clt && !f.a.enabled);
    f.in.clt = val(106.0f);
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(f.a.engine_too_hot && !f.a.enabled);
    f.in.clt = val(90.0f);
    f.in.tps = 81.0f;
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(f.a.tps_too_high && !f.a.enabled);
    f.in.tps = 0.0f;
    f.in.disabled_by_lua = 1;
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(!f.a.enabled);
    f.in.disabled_by_lua = 0;
    f.in.ac_button = 0;
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(!f.a.enabled);
    f.c.ac_delay_x10 = 5;               /* 0.5 s delay */
    f.now = 10000u;
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);     /* off: the timer is reset */
    f.in.ac_button = 1;
    cea_ac_slow(&f.a, &f.c, &f.in, f.now);
    CHECK(f.a.enabled && !f.a.compressor);
    cea_ac_slow(&f.a, &f.c, &f.in, f.now + 500u);
    CHECK(!f.a.compressor);
    cea_ac_slow(&f.a, &f.c, &f.in, f.now + 501u);
    CHECK(f.a.compressor);
}

/* ================================================================ fans */
typedef struct fanfix {
    cea_fan f;
    fx_fan_cfg c;
    cea_fan_in in;
} fanfix;

static void fan_setup(fanfix *x, int pwm)
{
    cea_fan_init(&x->f);
    fx_fan_defaults(&x->c, 0);
    memset(&x->in, 0, sizeof x->in);
    x->c.pwm_enabled = (p_u8)pwm;
    x->c.soft_start_sec = 0.0f;         /* setupFan1Pwm */
    x->in.clt = val(20.0f);
}

static void fan_clt(fanfix *x, float t)
{
    x->in.clt = val(t);
}

static void fan_run(fanfix *x)
{
    fx_fan_slow(&x->f, &x->c, &x->in);
    mixf(x->f.pwm_applied);
    mixf(x->f.speed_target);
    t_mix_u32((p_u32)x->f.pin | ((p_u32)x->f.status << 8));
}

static void fan_relay(void)
{
    fanfix x;

    /* Actuators.Fan */
    fan_setup(&x, 0);
    x.c.on_temp = 90;
    x.c.off_temp = 80;
    x.c.ac_mode = CEA_FAN_AC_DISABLED;
    fan_clt(&x, 75.0f); fan_run(&x); EQ(x.f.pin, 0);
    fan_clt(&x, 85.0f); fan_run(&x); EQ(x.f.pin, 0);
    fan_clt(&x, 95.0f); fan_run(&x); EQ(x.f.pin, 1); EQ(x.f.status, CEA_FS_HOT);
    fan_clt(&x, 85.0f); fan_run(&x); EQ(x.f.pin, 1); EQ(x.f.status, CEA_FS_PREVIOUS);
    fan_clt(&x, 75.0f); fan_run(&x); EQ(x.f.pin, 0); EQ(x.f.status, CEA_FS_COLD);
    x.in.clt = bad();   fan_run(&x); EQ(x.f.pin, 1); EQ(x.f.status, CEA_FS_CLT_BROKEN);
    fan_clt(&x, 75.0f); fan_run(&x); EQ(x.f.pin, 0);
    x.c.ac_mode = CEA_FAN_AC_RELAY;
    x.in.ac_active = 1; fan_run(&x); EQ(x.f.pin, 1); EQ(x.f.status, CEA_FS_AC);
    x.in.ac_active = 0; fan_run(&x); EQ(x.f.pin, 0);
    fan_clt(&x, 95.0f); fan_run(&x); EQ(x.f.pin, 1);
    x.in.cranking = 1;  fan_run(&x); EQ(x.f.pin, 0); EQ(x.f.status, CEA_FS_CRANKING);
    x.in.cranking = 0; x.in.running = 1; fan_run(&x); EQ(x.f.pin, 1);
    x.in.running = 0;   fan_run(&x); EQ(x.f.pin, 1);            /* stopped: stays on */
    x.c.disable_when_stopped = 1; fan_run(&x); EQ(x.f.pin, 0);
    EQ(x.f.status, CEA_FS_ENGINE_STOPPED);
    x.in.board_enable = 1; fan_run(&x); EQ(x.f.pin, 1); EQ(x.f.status, CEA_FS_BOARD_FORCED_ON);
    x.in.board_enable = 0; x.in.board_disable = 1; x.c.disable_when_stopped = 0; fan_run(&x);
    EQ(x.f.pin, 0); EQ(x.f.status, CEA_FS_BOARD_STATUS);
    x.in.board_disable = 0; x.in.bench = 1; fan_run(&x); EQ(x.f.status, CEA_FS_BENCH);
    EQ(x.f.pin, 0);

    /* FanVssHysteresis */
    fan_setup(&x, 0);
    x.c.on_temp = 90;
    x.c.off_temp = 80;
    x.c.disable_at_speed = 50;
    x.c.disable_at_speed_hyst = 10;
    fan_clt(&x, 95.0f);
    x.in.vss = val(30.0f); fan_run(&x); EQ(x.f.pin, 1);
    x.in.vss = val(55.0f); fan_run(&x); EQ(x.f.pin, 0); EQ(x.f.disabled_by_speed, 1);
    x.in.vss = val(45.0f); fan_run(&x); EQ(x.f.pin, 0); EQ(x.f.disabled_by_speed, 1);
    x.in.vss = val(38.0f); fan_run(&x); EQ(x.f.pin, 1); EQ(x.f.disabled_by_speed, 0);

    /* FanAcPressureModeIgnoresCompressorState */
    fan_setup(&x, 0);
    x.c.on_temp = 200;
    x.c.off_temp = 190;
    fan_clt(&x, 75.0f);
    x.c.ac_mode = CEA_FAN_AC_PRESSURE;
    x.c.ac_pressure_on = 1400;
    x.c.ac_pressure_off = 1100;
    x.in.ac_pressure = val(1250.0f); fan_run(&x); EQ(x.f.pin, 0);
    x.in.ac_pressure = val(1500.0f); fan_run(&x); EQ(x.f.pin, 1);
    x.in.ac_pressure = val(1100.0f); fan_run(&x); EQ(x.f.pin, 1); EQ(x.f.enabled_for_ac_pressure, 1);
    x.in.ac_pressure = val(1000.0f); fan_run(&x); EQ(x.f.pin, 0);
    x.in.ac_pressure = val(1400.0f); fan_run(&x); EQ(x.f.pin, 1);
    x.in.ac_pressure = bad(); fan_run(&x); EQ(x.f.pin, 0);
}

static void fan_pwm(void)
{
    fanfix x;
    int i;

    /* FanPwm_ActiveFlag */
    fan_setup(&x, 0);
    fan_clt(&x, 95.0f);
    fan_run(&x);
    EQ(x.f.pwm_active, 0);
    x.c.pwm_enabled = 1;
    fan_run(&x);
    EQ(x.f.pwm_active, 1);

    /* CurveInterpolation */
    fan_setup(&x, 1);
    fan_clt(&x, 75.0f); fan_run(&x); FN(x.f.pwm_applied, 0.0f, 1.0f);
    fan_clt(&x, 95.0f); fan_run(&x); FN(x.f.pwm_applied, 50.0f, 2.0f);
    fan_clt(&x, 115.0f); fan_run(&x); FN(x.f.pwm_applied, 100.0f, 1.0f);
    EQ(x.f.pin, 0);                     /* the relay is not driven in PWM mode */

    /* MinMaxAsOffAndFullDuty */
    fan_setup(&x, 1);
    x.c.min_pwm = 30;
    fan_clt(&x, 75.0f); fan_run(&x); FN(x.f.pwm_applied, 30.0f, 1.0f);
    x.c.max_pwm = 60;
    fan_clt(&x, 115.0f); fan_run(&x); FN(x.f.pwm_applied, 60.0f, 1.0f);

    /* AcRelayForcesMaxSpeed */
    fan_setup(&x, 1);
    x.c.min_pwm = 10;
    x.c.ac_mode = CEA_FAN_AC_RELAY;
    fan_clt(&x, 75.0f); fan_run(&x); FN(x.f.pwm_applied, 10.0f, 1.0f);
    x.in.ac_active = 1; fan_run(&x); FN(x.f.pwm_applied, 100.0f, 0.01f);
    x.in.ac_active = 0; fan_run(&x); FN(x.f.pwm_applied, 10.0f, 1.0f);

    /* InvalidClt */
    fan_setup(&x, 1);
    fan_clt(&x, 75.0f); fan_run(&x); FN(x.f.pwm_applied, 0.0f, 1.0f);
    x.in.clt = bad(); fan_run(&x); FN(x.f.pwm_applied, 100.0f, 0.01f); EQ(x.f.pwm_active, 1);
    fan_clt(&x, 75.0f); fan_run(&x); FN(x.f.pwm_applied, 0.0f, 1.0f);

    /* SoftStart: 2 s at 20 Hz = 40 steps, 2.5 % per step */
    fan_setup(&x, 1);
    x.c.soft_start_sec = 2.0f;
    fan_clt(&x, 115.0f);
    fan_run(&x);
    FN(x.f.pwm_applied, 2.5f, 0.5f);
    for (i = 0; i < 50; i++)
        fan_run(&x);
    FN(x.f.pwm_applied, 100.0f, 1.0f);
    fan_clt(&x, 75.0f); fan_run(&x); FN(x.f.pwm_applied, 0.0f, 1.0f);   /* down: instant */

    /* RelayModeUnchanged */
    fan_setup(&x, 0);
    x.c.on_temp = 90;
    x.c.off_temp = 80;
    fan_clt(&x, 95.0f); fan_run(&x); EQ(x.f.pin, 1); EQ(x.f.pwm_active, 0);
    fan_clt(&x, 75.0f); fan_run(&x); EQ(x.f.pin, 0);

    /* DisableWhenStopped (#10251) and the running engine staying active */
    fan_setup(&x, 1);
    x.c.disable_when_stopped = 1;
    fan_clt(&x, 105.0f);
    fan_run(&x);
    FN(x.f.speed_target, 0.0f, 0.0f);
    FN(x.f.pwm_applied, 0.0f, 0.0f);
    x.in.running = 1;
    fan_clt(&x, 100.0f);
    fan_run(&x);
    EQ(x.f.disabled_while_stopped, 0);
    CHECK(x.f.pwm_applied > 0.0f);

    /* DisableAtSpeed */
    fan_setup(&x, 1);
    x.c.disable_at_speed = 50;
    fan_clt(&x, 95.0f);
    x.in.running = 1;
    x.in.vss = val(100.0f);
    fan_run(&x);
    EQ(x.f.disabled_by_speed, 1);
    FN(x.f.pwm_applied, 0.0f, 0.0f);

    /* CrankingAndSensorFailureInhibit */
    fan_setup(&x, 1);
    x.in.cranking = 1;
    fan_clt(&x, 115.0f);
    fan_run(&x);
    EQ(x.f.cranking, 1);
    FN(x.f.pwm_applied, 0.0f, 0.0f);
    x.in.clt = bad();
    fan_run(&x);
    EQ(x.f.broken_clt, 1);
    EQ(x.f.cranking, 1);
    FN(x.f.pwm_applied, 0.0f, 0.0f);

    /* InvertedRange */
    fan_setup(&x, 1);
    x.c.min_pwm = 90;
    x.c.max_pwm = 10;
    fan_clt(&x, 75.0f); fan_run(&x); FN(x.f.pwm_applied, 90.0f, 1.0f);
    fan_clt(&x, 115.0f); fan_run(&x); FN(x.f.pwm_applied, 10.0f, 1.0f);
    fan_clt(&x, 95.0f); fan_run(&x); FN(x.f.pwm_applied, 50.0f, 2.0f);

    /* DisableGatesUseOffDuty */
    fan_setup(&x, 1);
    x.c.min_pwm = 15;
    x.c.max_pwm = 100;
    fan_clt(&x, 115.0f);
    fan_run(&x); FN(x.f.pwm_applied, 100.0f, 1.0f);
    x.in.cranking = 1; fan_run(&x); FN(x.f.pwm_applied, 15.0f, 0.01f);
    x.in.cranking = 0; x.in.running = 1; fan_run(&x); FN(x.f.pwm_applied, 100.0f, 1.0f);
    x.c.disable_when_stopped = 1;
    x.in.running = 0;
    fan_run(&x); FN(x.f.pwm_applied, 15.0f, 0.01f);

    /* IgnoresOnOffTemperature */
    fan_setup(&x, 1);
    x.c.on_temp = 200;
    x.c.off_temp = 190;
    fan_clt(&x, 95.0f); fan_run(&x); FN(x.f.pwm_applied, 50.0f, 2.0f);

    /* CurveEndpointsAreOffAndFull: setLinearCurve(values, 20, 80) */
    fan_setup(&x, 1);
    x.c.pwm_values[0] = 20; x.c.pwm_values[1] = 28; x.c.pwm_values[2] = 37; x.c.pwm_values[3] = 45;
    x.c.pwm_values[4] = 54; x.c.pwm_values[5] = 62; x.c.pwm_values[6] = 71; x.c.pwm_values[7] = 80;
    fan_clt(&x, 50.0f); fan_run(&x); FN(x.f.pwm_applied, 20.0f, 1.0f);
    fan_clt(&x, 200.0f); fan_run(&x); FN(x.f.pwm_applied, 80.0f, 1.0f);
    x.in.clt = bad(); fan_run(&x); FN(x.f.pwm_applied, 80.0f, 1.0f);
    fan_clt(&x, 200.0f); x.in.cranking = 1; fan_run(&x); FN(x.f.pwm_applied, 20.0f, 1.0f);

    /* AcPressureProportional */
    fan_setup(&x, 1);
    x.c.on_temp = 200;
    x.c.off_temp = 190;
    fan_clt(&x, 75.0f);
    x.c.ac_mode = CEA_FAN_AC_PRESSURE;
    x.c.ac_pressure_on = 1400;
    x.c.ac_pressure_off = 1100;
    x.in.ac_pressure = val(1500.0f); fan_run(&x); FN(x.f.pwm_applied, 100.0f, 0.01f);
    x.in.ac_pressure = val(1250.0f); fan_run(&x); FN(x.f.pwm_applied, 50.0f, 2.0f);
    x.in.ac_pressure = val(1000.0f); fan_run(&x); FN(x.f.pwm_applied, 0.0f, 0.01f);
    fan_clt(&x, 115.0f);
    x.in.ac_pressure = val(1250.0f); fan_run(&x);
    FN(x.f.speed_target, 100.0f, 0.0001f);
    EQ(x.f.enabled_for_ac_pressure, 1);
    x.in.ac_pressure = bad(); fan_run(&x);
    FN(x.f.speed_target, 100.0f, 0.0001f);
    EQ(x.f.enabled_for_ac_pressure, 0);
    fan_clt(&x, 75.0f);
    x.in.ac_pressure = val(1500.0f);
    x.c.ac_pressure_on = x.c.ac_pressure_off;
    fan_run(&x);
    FN(x.f.speed_target, 0.0f, 0.0f);
    EQ(x.f.enabled_for_ac_pressure, 0);

    /* InvertedSoftStartAndFailure */
    fan_setup(&x, 1);
    x.c.min_pwm = 90;
    x.c.max_pwm = 10;
    x.c.soft_start_sec = 2.0f;
    fan_clt(&x, 115.0f); fan_run(&x);
    FN(x.f.speed_target, 100.0f, 0.0001f);
    FN(x.f.speed_applied, 2.5f, 0.0001f);
    FN(x.f.pwm_applied, 88.0f, 0.001f);
    EQ(x.f.state, 1);
    fan_clt(&x, 75.0f); fan_run(&x);
    FN(x.f.speed_applied, 0.0f, 0.0f);
    FN(x.f.pwm_applied, 90.0f, 0.001f);
    EQ(x.f.state, 0);
    x.in.clt = bad(); fan_run(&x);
    FN(x.f.speed_applied, 100.0f, 0.0001f);
    FN(x.f.pwm_applied, 10.0f, 0.001f);
    x.c.disable_at_speed = 50;
    x.in.vss = val(60.0f); fan_run(&x);
    FN(x.f.speed_applied, 0.0f, 0.0f);
    FN(x.f.pwm_applied, 90.0f, 0.001f);
    EQ(x.f.state, 0);
    EQ(x.f.broken_clt, 1);
    EQ(x.f.status, CEA_FS_TOO_FAST);

    /* SpeedHysteresisAndInvalidSensor */
    fan_setup(&x, 1);
    x.c.disable_at_speed = 50;
    x.c.disable_at_speed_hyst = 10;
    fan_clt(&x, 115.0f);
    x.in.vss = val(51.0f); fan_run(&x); FN(x.f.speed_target, 0.0f, 0.0f);
    x.in.vss = val(40.0f); fan_run(&x); FN(x.f.speed_target, 0.0f, 0.0f);
    x.in.vss = val(39.0f); fan_run(&x); FN(x.f.speed_target, 100.0f, 0.0001f);
    x.in.vss = val(50.0f); fan_run(&x); EQ(x.f.disabled_by_speed, 0);
    x.in.vss = val(51.0f); fan_run(&x);
    x.in.vss = bad(); fan_run(&x);
    EQ(x.f.disabled_by_speed, 0);
    FN(x.f.speed_target, 100.0f, 0.0001f);
}

/* FanAcModesIndependent: two fans with their own settings */
static void fan_modes(void)
{
    fanfix a, b;

    fan_setup(&a, 0);
    fan_setup(&b, 1);
    fx_fan_defaults(&b.c, 1);
    b.c.pwm_enabled = 1;
    b.c.soft_start_sec = 0.0f;
    a.in.clt = b.in.clt = val(75.0f);
    a.in.ac_active = b.in.ac_active = 1;
    a.in.ac_pressure = b.in.ac_pressure = val(1900.0f);
    a.c.ac_mode = CEA_FAN_AC_DISABLED;
    b.c.ac_mode = CEA_FAN_AC_PRESSURE;
    fan_run(&a);
    fan_run(&b);
    EQ(a.f.state, 0);
    EQ(a.f.enabled_for_ac, 0);
    EQ(a.f.enabled_for_ac_pressure, 0);
    FN(b.f.speed_target, 100.0f, 0.0001f);
    EQ(b.f.enabled_for_ac, 0);
    EQ(b.f.enabled_for_ac_pressure, 1);
    a.c.ac_mode = CEA_FAN_AC_RELAY;
    b.c.ac_mode = CEA_FAN_AC_DISABLED;
    fan_run(&a);
    fan_run(&b);
    EQ(a.f.state, 1);
    EQ(a.f.enabled_for_ac, 1);
    EQ(b.f.state, 0);
    EQ(b.f.enabled_for_ac_pressure, 0);
    /* fan 2's defaults (setDefaultConfiguration) */
    EQ(b.c.on_temp, 95);
    EQ(b.c.off_temp, 91);
    EQ(b.c.temp_bins[0], 85);
    EQ(b.c.temp_bins[7], 115);
    EQ(b.c.ac_pressure_on, 1800);
}

/* ================================================================ fuel pump */
typedef struct fpfix {
    cea_fp f;
    fx_fp_cfg c;
    cea_fp_in in;
    p_u32 now;
} fpfix;

static void fp_setup(fpfix *x)
{
    int i, j;

    cea_fp_init(&x->f);
    fx_fp_defaults(&x->c);
    memset(&x->in, 0, sizeof x->in);
    x->c.prime_duration_s = 0;
    x->c.min_duty = 20;
    x->c.max_duty = 90;
    x->c.pid.p_factor = 1.0f;
    x->c.pid.i_factor = 0.0f;
    x->c.pid.d_factor = 0.0f;
    for (i = 0; i < CEA_FP_TBL; i++)
        for (j = 0; j < CEA_FP_TBL; j++) {
            x->c.target_table[i][j] = 3000;
            x->c.duty_table[i][j] = 500;
        }
    x->now = 500u;
    x->in.rpm = 4000.0f;
    x->in.rpm_s = val(4000.0f);
    x->in.tps = val(70.0f);
    x->in.load = 120.0f;
    x->in.pressure = val(300.0f);
}

static void fp_running(fpfix *x)
{
    x->in.engine_moved_recently = 1;
    fx_fp_slow(&x->f, &x->c, &x->in, x->now);
    CHECK(x->f.pump_on);
    CHECK(!x->f.is_prime);
}

static int fp_cmd_differs;              /* steps where the PWM duty is finer than the channel's */

static void fp_pressure(fpfix *x, float kpa)
{
    float d;

    x->in.pressure = val(kpa);
    fx_fp_fast(&x->f, &x->c, &x->in, 0.005f);
    mixf(x->f.duty);
    /* the output channel is rounded to 0.1, the pump PWM gets rusEFI's unrounded duty */
    d = x->f.duty_cmd - x->f.duty;
    CHECK(d <= 0.05001f && d >= -0.05001f);
    if (d > 0.00001f || d < -0.00001f)
        fp_cmd_differs++;
}

#define DUTY(x, pct) FN((x)->f.duty, (pct), 0.11f)

static void fuel_pump(void)
{
    fpfix x;
    int k;
    float rpm[3], act[3] = { 3000.0f, 100.0f, 50.0f }, rel[3] = { 2500.0f, 90.0f, 40.0f };
    float kpa;
    float nan_f = from_bits(0x7FC00000UL), inf_f = from_bits(0x7F800000UL);

    /* Actuators.FuelPump: prime, then only while the engine moves */
    fp_setup(&x);
    x.c.prime_duration_s = 4;
    fx_fp_start(&x.f, &x.c);
    x.now = 500u;
    cea_fp_ignition(&x.f, 1, x.now);
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.relay1, 1);                  /* primed */
    cea_fp_ignition(&x.f, 1, x.now);
    x.now += 10000u;
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.relay1, 0);                  /* a long time since start, no trigger yet */
    cea_fp_ignition(&x.f, 1, x.now);
    x.now += 10000u;
    x.in.engine_moved_recently = 1;
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.relay1, 1);
    cea_fp_ignition(&x.f, 1, x.now);
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.relay1, 1);
    x.in.firmware_error = 1;
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.relay1, 0);

    /* DefaultIsSingleRelayAndSecondOutputStaysOff */
    fp_setup(&x);
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    fx_fp_fast(&x.f, &x.c, &x.in, 0.005f);
    EQ(x.f.relay1, 1);
    EQ(x.f.relay2, 0);
    x.now += 10000u;
    x.in.engine_moved_recently = 0;
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.relay1, 0);

    /* DualRequiresEveryThresholdAndReleasesOnAnyHysteresis */
    fp_setup(&x);
    x.c.mode = CEA_FP_DUAL;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    EQ(x.f.relay1, 1);
    EQ(x.f.relay2, 1);
    for (k = 0; k < 3; k++) {
        float *slot = k == 0 ? &x.in.rpm_s.v : (k == 1 ? &x.in.load : &x.in.tps.v);

        *slot = rel[k];
        fx_fp_slow(&x.f, &x.c, &x.in, x.now);
        EQ(x.f.relay2, 1);
        *slot = rel[k] - 1.0f;
        fx_fp_slow(&x.f, &x.c, &x.in, x.now);
        EQ(x.f.relay2, 0);
        *slot = act[k];
        fx_fp_slow(&x.f, &x.c, &x.in, x.now);
        EQ(x.f.relay2, 0);
        *slot = act[k] + 1.0f;
        fx_fp_slow(&x.f, &x.c, &x.in, x.now);
        EQ(x.f.relay2, 1);
    }
    (void)rpm;
    x.now += 10000u;
    x.in.engine_moved_recently = 0;
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.relay1, 0);
    EQ(x.f.relay2, 0);

    /* DualInvalidSensorsReleaseSecondary */
    fp_setup(&x);
    x.c.mode = CEA_FP_DUAL;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    EQ(x.f.secondary_on, 1);
    x.in.tps = bad();
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.secondary_on, 0);
    EQ(x.f.relay1, 1);
    x.in.tps = val(70.0f);
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.secondary_on, 1);
    x.in.load = nan_f;
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    EQ(x.f.relay2, 0);

    /* PrimeUsesMaximumAndStoppedPumpUsesZeroDespiteMinimumDuty */
    fp_setup(&x);
    x.c.prime_duration_s = 2;
    x.c.mode = CEA_FP_PWM;
    fx_fp_start(&x.f, &x.c);
    cea_fp_ignition(&x.f, 1, x.now);
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    fp_pressure(&x, 450.0f);
    EQ(x.f.is_prime, 1);
    DUTY(&x, 90.0f);
    EQ(x.f.pid_active, 0);
    x.now += 3000u;
    x.in.engine_moved_recently = 0;
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    fx_fp_fast(&x.f, &x.c, &x.in, 0.005f);
    EQ(x.f.pump_on, 0);
    DUTY(&x, 0.0f);
    EQ(x.f.relief_active, 0);

    /* FeedbackAddsSignedCorrectionAndClampsTotalDuty */
    fp_setup(&x);
    x.c.mode = CEA_FP_PWM;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    fp_pressure(&x, 280.0f); DUTY(&x, 70.0f);       /* 50 % base + 20 % correction */
    EQ(x.f.pid_active, 1);
    fp_pressure(&x, 320.0f); DUTY(&x, 30.0f);
    fp_pressure(&x, 200.0f); DUTY(&x, 90.0f);
    fp_pressure(&x, 400.0f); DUTY(&x, 20.0f);
    FN(x.f.pressure_target, 300.0f, 0.1f);

    /* BothMapsInterpolateTheirOwnAxes */
    {
        int y, xx;

        fp_setup(&x);
        for (y = 0; y < 4; y++) {
            x.c.target_rpm_bins[y] = (p_u16)(y * 2000);
            x.c.target_load_bins[y] = (p_u16)(y * 100);
            x.c.duty_rpm_bins[y] = (p_u16)(y * 2000);
            x.c.duty_fp_bins[y] = (p_u16)(y * 200);
            for (xx = 0; xx < 4; xx++) {
                x.c.target_table[y][xx] = (p_u16)((200 + y * 100 + xx * 100) * 10);
                x.c.duty_table[y][xx] = (p_u16)((10 + y * 20 + xx * 10) * 10);
            }
        }
        x.c.mode = CEA_FP_PWM;
        fx_fp_start(&x.f, &x.c);
        fp_running(&x);
        x.in.rpm = 1000.0f;
        x.in.rpm_s = val(1000.0f);
        x.in.load = 50.0f;
        x.in.pressure = bad();
        fx_fp_fast(&x.f, &x.c, &x.in, 0.005f);
        FN(x.f.pressure_target, 300.0f, 0.1f);
        DUTY(&x, 45.0f);                /* target 300 halfway between pressure bins 200 / 400 */
    }

    /* MissingOrNonfinitePressureUsesBaseDutyAndResetsIntegrator */
    fp_setup(&x);
    x.c.pid.i_factor = 10.0f;
    x.c.mode = CEA_FP_PWM;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    for (k = 0; k < 100; k++)
        fp_pressure(&x, 280.0f);
    CHECK(x.f.duty > 70.0f);
    x.in.pressure = bad();
    fx_fp_fast(&x.f, &x.c, &x.in, 0.005f);
    DUTY(&x, 50.0f);
    EQ(x.f.pid_active, 0);
    fp_pressure(&x, nan_f); DUTY(&x, 50.0f); EQ(x.f.pid_active, 0);
    fp_pressure(&x, inf_f); DUTY(&x, 50.0f);
    fp_pressure(&x, 300.0f); DUTY(&x, 50.0f); EQ(x.f.pid_active, 1);

    /* ReliefLatchesThroughPressureBleedAndResumesWithoutWindup */
    fp_setup(&x);
    x.c.aggressive_relief = 1;
    x.c.pid.i_factor = 10.0f;
    x.in.fuel_mass_mg = 2.0f;
    x.c.mode = CEA_FP_PWM;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    fp_pressure(&x, 350.0f);            /* equality at the engage threshold does not latch */
    EQ(x.f.relief_active, 0);
    fp_pressure(&x, 360.0f);
    EQ(x.f.relief_active, 1);
    for (kpa = 358.0f; kpa > 320.0f; kpa -= 2.0f) {
        fp_pressure(&x, kpa);
        DUTY(&x, 20.0f);
        EQ(x.f.relief_active, 1);
        EQ(x.f.pid_active, 0);
    }
    fp_pressure(&x, 320.0f);            /* equality at the recovery threshold releases */
    EQ(x.f.relief_active, 0);
    EQ(x.f.pid_active, 1);
    fp_pressure(&x, 300.0f);
    DUTY(&x, 49.0f);                    /* one 5 ms integration step at -20 kPa */

    /* ReliefClearsOnDemandIncreaseDisableSensorLossAndStop */
    fp_setup(&x);
    x.c.aggressive_relief = 1;
    x.in.fuel_mass_mg = 2.0f;
    x.c.mode = CEA_FP_PWM;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    fp_pressure(&x, 360.0f); EQ(x.f.relief_active, 1);
    x.in.fuel_mass_mg = 10.0f;
    fp_pressure(&x, 360.0f); EQ(x.f.relief_active, 0);
    x.in.fuel_mass_mg = 2.0f;
    fp_pressure(&x, 360.0f); EQ(x.f.relief_active, 1);
    x.c.aggressive_relief = 0;
    fp_pressure(&x, 360.0f); EQ(x.f.relief_active, 0);
    x.c.aggressive_relief = 1;
    fp_pressure(&x, 360.0f);
    x.in.pressure = bad();
    fx_fp_fast(&x.f, &x.c, &x.in, 0.005f);
    EQ(x.f.relief_active, 0);
    DUTY(&x, 50.0f);
    fp_pressure(&x, 360.0f);
    x.now += 10000u;
    x.in.engine_moved_recently = 0;
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    fx_fp_fast(&x.f, &x.c, &x.in, 0.005f);
    EQ(x.f.relief_active, 0);
    DUTY(&x, 0.0f);

    /* InvalidDutyLimitsStopOutputEvenDuringPrime */
    fp_setup(&x);
    x.c.mode = CEA_FP_PWM;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    x.c.min_duty = 95;
    fp_pressure(&x, 280.0f);
    DUTY(&x, 0.0f);
    x.c.min_duty = 20;
    x.c.max_duty = 101;
    x.c.prime_duration_s = 2;
    cea_fp_ignition(&x.f, 1, x.now);
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);
    fx_fp_fast(&x.f, &x.c, &x.in, 0.005f);
    DUTY(&x, 0.0f);

    /* the bench test owns the pump: the feedback is reset, the duty left alone */
    fp_setup(&x);
    x.c.mode = CEA_FP_PWM;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    fp_pressure(&x, 280.0f);
    x.in.bench = 1;
    fx_fp_fast(&x.f, &x.c, &x.in, 0.005f);
    EQ(x.f.pid_active, 0);
    DUTY(&x, 70.0f);
    fx_fp_slow(&x.f, &x.c, &x.in, x.now);      /* relays untouched while benching */
    x.in.bench = 0;

    /* a burn that changes the mode: stop and start again */
    fp_setup(&x);
    x.c.mode = CEA_FP_PWM;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    fp_pressure(&x, 300.0f);
    x.c.mode = CEA_FP_DUAL;
    cea_fp_stop(&x.f);
    DUTY(&x, 0.0f);
    EQ(x.f.relay1, 0);
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    EQ(x.f.relay1, 1);
    EQ(x.f.relay2, 1);

    /* the pump PWM gets the unrounded duty, the output channel the 0.1 rounded one */
    fp_setup(&x);
    x.c.pid.p_factor = 0.337f;
    x.c.mode = CEA_FP_PWM;
    fx_fp_start(&x.f, &x.c);
    fp_running(&x);
    fp_pressure(&x, 281.3f);
    CHECK(x.f.duty_cmd > 50.0f);
    CHECK(fp_cmd_differs > 0);
    FN(x.f.duty_cmd - x.f.duty, 0.0f, 0.05001f);
}

/* ================================================================ alternator */
static void alternator(void)
{
    cea_alt a;
    fx_alt_cfg c;
    cea_alt_in in;
    float sp;
    int i, j, l, r;
    static const p_u16 lb[4] = { 10, 60, 110, 160 };
    static const p_u16 rb[4] = { 650, 2000, 3500, 7000 };
    static const float tv[4][4] = {
        { 12.0f, 12.2f, 12.4f, 12.6f }, { 12.8f, 13.0f, 13.2f, 13.4f },
        { 13.6f, 13.8f, 14.0f, 14.2f }, { 14.4f, 14.6f, 14.8f, 15.0f }
    };

    memset(&in, 0, sizeof in);
    in.dt_s = 0.005f;
    cea_alt_init(&a);
    fx_alt_defaults(&c);

    /* Alternator.openLoop */
    c.ac_adder = 15;
    FN(fx_alt_open_loop(&c, &in), 0.0f, 0.0f);
    in.ac_button = 1;
    FN(fx_alt_open_loop(&c, &in), 15.0f, 0.0f);
    in.ac_button = 0;

    /* Alternator.ClosedLoop: P=1.5 means 15 % duty for 10 % error */
    c.pid.p_factor = 1.5f;
    c.pid.i_factor = 0.0f;
    c.pid.d_factor = 0.0f;
    c.pid.offset = 0;
    FN(fx_alt_closed_loop(&a, &c, &in, 30.0f, 20.0f), 15.0f, 0.0f);

    /* HomogeneousAlternatorVoltageTargetTable */
    fx_alt_defaults(&c);
    c.cranking_rpm = 500;
    c.enabled = 1;
    for (i = 0; i < 4; i++)
        for (j = 0; j < 4; j++)
            c.target_table[i][j] = 142;
    /* rusEFI's bins are all zero here: a flat table reads back exactly the same value */
    for (i = 0; i < 4; i++)
        c.target_load_bins[i] = c.target_rpm_bins[i] = 0;
    in.rpm = 500.0f;
    in.load = 17.0f;
    CHECK(!fx_alt_setpoint(&c, &in, &sp));         /* disabled if rpm <= cranking.rpm */
    in.rpm = 501.0f;
    CHECK(fx_alt_setpoint(&c, &in, &sp));
    FN(sp, 14.2f, 0.0f);
    c.enabled = 0;
    CHECK(!fx_alt_setpoint(&c, &in, &sp));

    /* DefaultAlternatorVoltageTargetTable */
    fx_alt_defaults(&c);
    c.cranking_rpm = 500;
    c.enabled = 1;
    CHECK(fx_alt_setpoint(&c, &in, &sp));
    FN(sp, 14.0f, 0.0f);

    /* CustomAlternatorVoltageTargetTable: every node, then outside the table */
    for (i = 0; i < 4; i++) {
        c.target_load_bins[i] = lb[i];
        c.target_rpm_bins[i] = rb[i];
        for (j = 0; j < 4; j++)
            c.target_table[i][j] = (p_s16)ce_f2i_round(tv[i][j] * 10.0f);
    }
    for (l = 0; l < 4; l++)
        for (r = 0; r < 4; r++) {
            in.load = (float)lb[l];
            in.rpm = (float)rb[r];
            CHECK(fx_alt_setpoint(&c, &in, &sp));
            FN(sp, tv[l][r], 0.00001f);
            mixf(sp);
        }
    in.load = (float)lb[0] - 10.0f; in.rpm = (float)rb[0] - 10.0f;
    fx_alt_setpoint(&c, &in, &sp); FN(sp, tv[0][0], 0.00001f);
    in.rpm = (float)rb[3] + 10.0f;
    fx_alt_setpoint(&c, &in, &sp); FN(sp, tv[0][3], 0.00001f);
    in.load = (float)lb[3] + 10.0f; in.rpm = (float)rb[0] - 10.0f;
    fx_alt_setpoint(&c, &in, &sp); FN(sp, tv[3][0], 0.00001f);
    in.rpm = (float)rb[3] + 10.0f;
    fx_alt_setpoint(&c, &in, &sp); FN(sp, tv[3][3], 0.00001f);

    /* a fast step: target 14 V, battery 13 V, P 30 gives 30 %; the A/C adder on top; a dead
       battery sensor shuts the output and the integrator off */
    fx_alt_defaults(&c);
    c.cranking_rpm = 500;
    c.enabled = 1;
    cea_alt_init(&a);
    in.rpm = 2000.0f;
    in.load = 50.0f;
    in.vbatt = val(13.0f);
    fx_alt_fast(&a, &c, &in);
    FN(a.duty, 30.0f, 0.0001f);
    c.ac_adder = 10;
    in.ac_button = 1;
    fx_alt_fast(&a, &c, &in);
    FN(a.duty, 40.0f, 0.0001f);
    in.vbatt = bad();
    fx_alt_fast(&a, &c, &in);
    FN(a.duty, 0.0f, 0.0f);
    in.vbatt = val(13.0f);
    in.rpm = 400.0f;
    fx_alt_fast(&a, &c, &in);
    FN(a.duty, 0.0f, 0.0f);
    mixf(a.duty);

    /* rusEFI's defaults have all-zero target bins, the cefi preset gives usable ones;
       a changed PID config resets the integrator (AlternatorController::onConfigurationChange) */
    fx_alt_defaults(&c);
    for (i = 0; i < 4; i++)
        EQ(c.target_load_bins[i] + c.target_rpm_bins[i], 0);
    fx_alt_preset_bins(&c);
    EQ(c.target_load_bins[3], 300);
    EQ(c.target_rpm_bins[3], 6000);
    a.pid.i_term = 5.0f;
    cea_alt_config_changed(&a);
    FN(a.pid.i_term, 0.0f, 0.0f);
}

/* ================================================================ tach, speedo, aux valves */
static void tach_speedo_aux(void)
{
    cea_tach t;
    cea_tach_cfg tc;
    cea_speedo s;
    cea_speedo_cfg sc;
    cea_aux a;
    cea_aux_cfg ac;
    float aux_sb[CEA_AUX_CURVE], aux_sv[CEA_AUX_CURVE], aux_eb[CEA_AUX_CURVE], aux_ev[CEA_AUX_CURVE];
    int i;

    /* Actuators.Tachometer: 4 pulses per rev, duty 0.5, 1500 rpm */
    cea_tach_defaults(&tc);
    tc.pulse_per_rev_x1000 = 4000;
    tc.pulse_duration_ms = 0.5f;
    tc.duration_as_duty = 1;
    cea_tach_init(&t, 1);
    cea_tach_fast(&t, &tc, 1500.0f);
    FN(t.freq_hz, 100.0f, 0.0f);
    FN(t.duty, 0.5f, 0.0f);
    EQ(t.paused, 0);
    /* constant high time: duration over the period */
    tc.duration_as_duty = 0;
    tc.pulse_duration_ms = 2.0f;
    cea_tach_fast(&t, &tc, 1500.0f);
    FN(t.duty, 0.2f, 0.00001f);
    /* TachometerPinAppliesWithoutRestart: one pulse per rev at 3000 rpm is 50 Hz, 100 % duty */
    tc.pulse_per_rev_x1000 = 1000;
    tc.pulse_duration_ms = 1.0f;
    tc.duration_as_duty = 1;
    cea_tach_fast(&t, &tc, 3000.0f);
    FN(t.freq_hz, 50.0f, 0.0f);
    FN(t.duty, 1.0f, 0.0f);
    /* below 1 Hz the output is paused; no rpm is a paused output */
    cea_tach_fast(&t, &tc, 20.0f);
    EQ(t.paused, 1);
    cea_tach_fast(&t, &tc, 0.0f);
    EQ(t.paused, 1);
    cea_tach_fast(&t, &tc, from_bits(0x7FC00000UL));                  /* a NaN rpm is paused too, with a zero frequency */
    EQ(t.paused, 1);
    FN(t.freq_hz, 0.0f, 0.0f);
    /* a bad pulse count stops the tach until the next init */
    tc.pulse_per_rev_x1000 = 11000;
    cea_tach_fast(&t, &tc, 3000.0f);
    EQ(t.error, 1);
    EQ(t.has_init, 0);
    cea_tach_init(&t, 0);
    tc.pulse_per_rev_x1000 = 1000;
    cea_tach_fast(&t, &tc, 3000.0f);
    FN(t.freq_hz, 0.0f, 0.0f);
    mixf(t.duty);

    /* SpeedometerBenchTest */
    cea_speedo_defaults(&sc);
    EQ(sc.pulse_per_km, 2485);
    EQ(sc.bench_freq_hz, 100);
    sc.pulse_per_km = 3600;
    cea_speedo_init(&s, 1);
    cea_speedo_update(&s, &sc, 20.0f, 0u);
    FN(s.freq_hz, 20.0f, 0.001f);       /* 20 kph, 3600 pulses per km: 20 Hz */
    /* tsCommandUsesRequestedFrequency */
    cea_speedo_update(&s, &sc, 0.0f, 0u);
    FN(s.freq_hz, 0.0f, 0.0f);
    CHECK(cea_speedo_bench(&s, 125.0f, 0u));
    cea_speedo_update(&s, &sc, 0.0f, 1u);
    FN(s.freq_hz, 125.0f, 0.0f);
    /* ignoresVehicleSpeedUntilThreeSecondsThenResumes */
    cea_speedo_bench(&s, 100.0f, 0u);
    cea_speedo_update(&s, &sc, 40.0f, 2900u);
    FN(s.freq_hz, 100.0f, 0.0f);
    cea_speedo_update(&s, &sc, 40.0f, 3000u);      /* not strictly more than 3 s yet */
    FN(s.freq_hz, 100.0f, 0.0f);
    cea_speedo_update(&s, &sc, 40.0f, 3001u);
    FN(s.freq_hz, 40.0f, 0.001f);
    EQ(s.bench_active, 0);
    /* repeatedCommandRestartsTheTimer */
    cea_speedo_bench(&s, 100.0f, 0u);
    cea_speedo_bench(&s, 200.0f, 2000u);
    cea_speedo_update(&s, &sc, 40.0f, 4900u);
    FN(s.freq_hz, 200.0f, 0.0f);
    cea_speedo_update(&s, &sc, 40.0f, 5001u);
    FN(s.freq_hz, 40.0f, 0.001f);
    /* unconfiguredOutputRejectsCommand */
    cea_speedo_init(&s, 0);
    EQ(cea_speedo_bench(&s, 100.0f, 0u), 0);
    cea_speedo_update(&s, &sc, 40.0f, 10u);
    FN(s.freq_hz, 0.0f, 0.0f);
    s.has_init = 1;
    cea_speedo_update(&s, &sc, 40.0f, 20u);
    FN(s.freq_hz, 40.0f, 0.001f);
    /* zeroFrequency: below 1 Hz pauses the PWM */
    cea_speedo_bench(&s, 0.0f, 100u);
    cea_speedo_update(&s, &sc, 40.0f, 200u);
    FN(s.freq_hz, 0.0f, 0.0f);
    cea_speedo_update(&s, &sc, 40.0f, 3101u);
    FN(s.freq_hz, 40.0f, 0.001f);
    /* GM GMT800: 4000 per mile = 2485 per km, 60 km/h = 41.4 Hz */
    sc.pulse_per_km = 2485;
    cea_speedo_update(&s, &sc, 60.0f, 3200u);
    FN(s.freq_hz, 41.4167f, 0.01f);
    mixf(s.freq_hz);

    /* AuxValves: the four open events, the close angle, the out of order error */
    for (i = 0; i < CEA_AUX_CURVE; i++) {
        aux_sb[i] = aux_eb[i] = (float)i * 10.0f;
        aux_sv[i] = 0.0f;
        aux_ev[i] = 30.0f;
    }
    ac.start_bins = aux_sb;             /* the config points into the tune's float curves */
    ac.start_vals = aux_sv;
    ac.end_bins = aux_eb;
    ac.end_vals = aux_ev;
    cea_aux_init(&a);
    cea_aux_recalc(&a, &ac, bad());
    FN(a.end, 0.0f, 0.0f);                          /* no TPS: unchanged */
    cea_aux_recalc(&a, &ac, val(0.0f));
    FN(a.start, 0.0f, 0.0f);
    FN(a.end, 30.0f, 0.0f);
    EQ(a.error, 0);
    FN(cea_aux_open_angle(&a, 0, 0), 0.0f, 0.0f);
    FN(cea_aux_open_angle(&a, 0, 1), 360.0f, 0.0f);
    FN(cea_aux_open_angle(&a, 1, 0), 180.0f, 0.0f);
    FN(cea_aux_open_angle(&a, 1, 1), 540.0f, 0.0f);
    FN(cea_aux_close_angle(&a, 0, 0), 30.0f, 0.0f);
    FN(cea_aux_close_angle(&a, 1, 1), 570.0f, 0.0f);
    aux_sv[0] = 40.0f;
    cea_aux_recalc(&a, &ac, val(0.0f));
    EQ(a.error, 1);
}

/* ================================================================ GPPWM */
static void gppwm(void)
{
    cea_gp g;
    cea_gp_cfg c;
    cea_gp_cfg all[CEA_GP_CHANNELS];
    cea_gp_ch ch;
    cea_val axes[CEA_GP_AXES], none;
    p_s16 lb[CEA_GP_N], rb[CEA_GP_N];
    p_u8 tab[CEA_GP_N * CEA_GP_N];
    int i, j, k;

    memset(axes, 0, sizeof axes);
    none = bad();
    for (i = 0; i < CEA_GP_N; i++) {
        lb[i] = (p_s16)(i * 20);        /* x0.5: 0, 10, 20 ... % tps */
        rb[i] = (p_s16)(i * 1000);
        for (j = 0; j < CEA_GP_N; j++)
            tab[i * CEA_GP_N + j] = (p_u8)(i * 20);     /* x0.5: duty = row index * 10 */
    }
    memset(&c, 0, sizeof c);
    c.pin_assigned = 1;
    c.load_bins = lb;
    c.rpm_bins = rb;
    c.table = tab;
    c.load_axis = CEA_GP_TPS;
    c.rpm_axis = CEA_GP_RPM;
    c.duty_if_error = 21;

    /* OutputWithPwm */
    memset(&ch, 0, sizeof ch);
    c.pwm_frequency = 100;
    FN(cea_gp_set_output(&ch, &c, 25.0f), 25.0f, 0.0f);
    FN(ch.pwm_duty, 0.25f, 0.0f);
    cea_gp_set_output(&ch, &c, 75.0f);
    FN(ch.pwm_duty, 0.75f, 0.0f);
    cea_gp_set_output(&ch, &c, -10.0f);
    FN(ch.pwm_duty, 0.0f, 0.0f);
    cea_gp_set_output(&ch, &c, 110.0f);
    FN(ch.pwm_duty, 1.0f, 0.0f);

    /* OutputOnOff: on above 50, off below 40 */
    memset(&ch, 0, sizeof ch);
    c.pwm_frequency = 0;
    c.on_above_duty = 50;
    c.off_below_duty = 40;
    cea_gp_set_output(&ch, &c, 49.0f); EQ(ch.pin, 0);
    cea_gp_set_output(&ch, &c, 51.0f); EQ(ch.pin, 1);
    cea_gp_set_output(&ch, &c, 49.0f); EQ(ch.pin, 1);
    cea_gp_set_output(&ch, &c, 41.0f); EQ(ch.pin, 1);
    cea_gp_set_output(&ch, &c, 39.0f); EQ(ch.pin, 0);
    cea_gp_set_output(&ch, &c, 41.0f); EQ(ch.pin, 0);
    /* SwitchThresholdEqualityRetainsStateAndReportsActualOutput */
    memset(&ch, 0, sizeof ch);
    {
        static const float step[6] = { 50.0f, 51.0f, 50.0f, 40.0f, 39.0f, 40.0f };
        static const int on[6] = { 0, 1, 1, 1, 0, 0 };

        for (i = 0; i < 6; i++) {
            float out = cea_gp_set_output(&ch, &c, step[i]);

            EQ(ch.pin, on[i]);
            FN(out, on[i] ? 100.0f : 0.0f, 0.0f);
        }
    }

    /* TestGetOutput: duty = the TPS, 35 at 35 % */
    cea_gp_init(&g);
    c.pwm_frequency = 100;
    cea_gp_get_output(&g, &c, axes, none, &ch);
    FN(ch.result, 21.0f, 0.0f);         /* no sensors: dutyIfError */
    axes[CEA_GP_TPS] = val(35.0f);
    axes[CEA_GP_RPM] = val(1200.0f);
    cea_gp_get_output(&g, &c, axes, none, &ch);
    FN(ch.result, 35.0f, 0.0f);
    FN(ch.x, 1200.0f, 0.0f);
    FN(ch.y, 35.0f, 0.0f);
    /* a board override wins */
    cea_gp_get_output(&g, &c, axes, val(12.0f), &ch);
    FN(ch.result, 12.0f, 0.0f);

    /* SensorFailureUsesFallbackAndRecoversThroughUpdate: a flat 60 % table, then 75 % */
    for (i = 0; i < CEA_GP_N * CEA_GP_N; i++)
        tab[i] = 120;
    c.duty_if_error = 20;
    cea_gp_init(&g);
    cea_gp_update_channel(&g, 0, &c, axes, none);
    FN(g.ch[0].result, 60.0f, 0.0f);
    FN(g.ch[0].pwm_duty, 0.6f, 0.00001f);
    axes[CEA_GP_TPS] = bad();
    cea_gp_update_channel(&g, 0, &c, axes, none);
    FN(g.ch[0].result, 20.0f, 0.0f);
    FN(g.ch[0].x, 1200.0f, 0.0f);
    FN(g.ch[0].y, 0.0f, 0.0f);
    axes[CEA_GP_TPS] = val(35.0f);
    axes[CEA_GP_RPM] = bad();
    cea_gp_update_channel(&g, 0, &c, axes, none);
    FN(g.ch[0].result, 20.0f, 0.0f);
    FN(g.ch[0].x, 0.0f, 0.0f);
    FN(g.ch[0].y, 35.0f, 0.0f);
    axes[CEA_GP_RPM] = val(1200.0f);
    for (i = 0; i < CEA_GP_N * CEA_GP_N; i++)
        tab[i] = 150;
    cea_gp_update_channel(&g, 0, &c, axes, none);
    FN(g.ch[0].result, 75.0f, 0.0f);
    FN(g.out[0], 75.0f, 0.0f);

    /* the table is read in raw units: x0.5 load bins, x0.5 values (2 D interpolation) */
    for (i = 0; i < CEA_GP_N; i++)
        for (j = 0; j < CEA_GP_N; j++)
            tab[i * CEA_GP_N + j] = (p_u8)(20 * i + 2 * j);     /* duty = 10 i + j */
    axes[CEA_GP_TPS] = val(15.0f);                  /* row 1.5 */
    axes[CEA_GP_RPM] = val(2500.0f);                /* column 2.5 */
    cea_gp_get_output(&g, &c, axes, none, &ch);
    FN(ch.result, 17.5f, 0.0001f);
    mixf(ch.result);

    /* every axis source is read (gppwm_channel_e), Zero and the four outputs are internal */
    for (i = 0; i < CEA_GP_AXES; i++) {
        axes[i] = val((float)(100 + i));
    }
    g.out[0] = 11.0f; g.out[1] = 22.0f; g.out[2] = 33.0f; g.out[3] = 44.0f;
    for (i = 0; i < CEA_GP_AXES; i++) {
        cea_val r = cea_gp_read(&g, axes, i);

        CHECK(r.ok);
        if (i == CEA_GP_ZERO)
            FN(r.v, 0.0f, 0.0f);
        else if (i >= CEA_GP_OUT1 && i <= CEA_GP_OUT4)
            FN(r.v, (float)(11 * (i - CEA_GP_OUT1 + 1)), 0.0f);
        else
            FN(r.v, (float)(100 + i), 0.0f);
    }
    EQ(cea_gp_read(&g, axes, CEA_GP_AXES).ok, 0);
    axes[CEA_GP_OIL_PRESSURE] = bad();
    EQ(cea_gp_read(&g, axes, CEA_GP_OIL_PRESSURE).ok, 0);

    /* four channels, one fed by another's output; a channel without a pin reads 0 */
    for (k = 0; k < CEA_GP_CHANNELS; k++)
        all[k] = c;
    for (i = 0; i < CEA_GP_N * CEA_GP_N; i++)
        tab[i] = 80;                    /* 40 % */
    all[1].rpm_axis = CEA_GP_OUT1;
    all[1].load_axis = CEA_GP_ZERO;
    all[2].pin_assigned = 0;
    all[3].pwm_frequency = 0;
    all[3].on_above_duty = 30;
    all[3].off_below_duty = 20;
    cea_gp_init(&g);
    for (i = 0; i < CEA_GP_AXES; i++)
        axes[i] = val(5.0f);
    axes[CEA_GP_RPM] = val(1200.0f);
    axes[CEA_GP_TPS] = val(35.0f);
    cea_gp_update(&g, all, axes);
    FN(g.out[0], 40.0f, 0.0001f);
    FN(g.out[1], 40.0f, 0.0001f);
    FN(g.out[2], 0.0f, 0.0f);
    FN(g.out[3], 100.0f, 0.0f);         /* on/off: the actual output */
    EQ(g.ch[3].pin, 1);
    mixf(g.out[1]);

    /* gppwmOutput is a uint8 autoscaled by 0.5 in rusEFI: channel 1 reads channel 0's
       37.28 % back as 37.5, so its load axis (row = value / 10) differs from the raw float */
    for (i = 0; i < CEA_GP_N; i++)
        for (j = 0; j < CEA_GP_N; j++)
            tab[i * CEA_GP_N + j] = (p_u8)(i * 20);     /* duty = row index * 10 */
    for (k = 0; k < CEA_GP_CHANNELS; k++)
        all[k] = c;
    all[1].load_axis = CEA_GP_OUT1;
    all[2].pin_assigned = 0;
    all[3].pin_assigned = 0;
    cea_gp_init(&g);
    for (i = 0; i < CEA_GP_AXES; i++)
        axes[i] = val(0.0f);
    axes[CEA_GP_TPS] = val(37.28f);
    axes[CEA_GP_RPM] = val(1000.0f);
    cea_gp_update(&g, all, axes);
    FN(g.ch[0].result, 37.28f, 0.001f);            /* the pin and PWM keep the unrounded value */
    FN(g.out[0], 37.5f, 0.0f);
    FN(g.ch[1].result, 37.5f, 0.0001f);
    FN(g.out[1], 37.5f, 0.0f);
    axes[CEA_GP_TPS] = val(37.2f);                  /* 74.4 half-steps rounds to 74: 37.0 */
    cea_gp_update(&g, all, axes);
    FN(g.out[0], 37.0f, 0.0f);
    for (i = 0; i < CEA_GP_N * CEA_GP_N; i++)
        tab[i] = 255;                               /* 127.5: 2 * 127.5 = 255, the raw maximum */
    cea_gp_update(&g, all, axes);
    FN(g.out[0], 127.5f, 0.0f);
}

/* ================================================================ check engine light and MIL */
static int has_code(const cea_errset *e, unsigned code)
{
    int i;

    for (i = 0; i < e->count; i++)
        if (e->codes[i] == code)
            return 1;
    return 0;
}

static int any_code(const cea_errset *e)
{
    int i;

    for (i = 0; i < e->count; i++)
        if (e->codes[i] != 0u)
            return 1;
    return 0;
}

typedef struct celfix {
    cea_cel c;
    cea_cel_cfg cfg;
    cea_cel_in in;
    cea_errset e;
    p_u32 now;
} celfix;

static void cel_setup(celfix *x)
{
    cea_cel_init(&x->c);
    cea_cel_defaults(&x->cfg);
    cea_errset_clear(&x->e);
    memset(&x->in, 0, sizeof x->in);
    x->in.analog_should_work = 1;
    x->in.battery = val(12.0f);
    x->in.map_raw_ok = x->in.iat_raw_ok = x->in.tps_raw_ok = 1;
    x->in.map_v = x->in.iat_v = x->in.tps_v = 2.5f;
    x->now = 100000u;
}

static void cel_eval(celfix *x)         /* evaluateAfterDebounce */
{
    cea_cel_slow(&x->c, &x->cfg, &x->in, &x->e, x->now);
    x->now += 1100u;
    cea_cel_slow(&x->c, &x->cfg, &x->in, &x->e, x->now);
}

static int blink_sum;

/* measureState of the rusEFI test: how long the lamp keeps its state, ms */
static int measure(cea_mil *m, const cea_errset *e, int stopped, int state, p_u32 *t)
{
    int ms = 0;

    EQ(m->lamp, state);
    while (m->lamp == state && ms < 10000) {
        (*t)++;
        cea_mil_slow(m, e, stopped, 0, 0, *t);
        ms++;
    }
    blink_sum += ms;
    return ms;
}

static void cel_mil(void)
{
    celfix x;
    cea_mil m;
    cea_errset e;
    p_u32 t;
    int i, d, off_ms, on_ms;
    static const int pulse[11] = { 400, 400, 1500, 400, 400, 400, 400, 400, 400, 400, 400 };

    /* freshTuneDefaults */
    cea_cel_defaults(&x.cfg);
    FN(CEA_SC(x.cfg.battery_min_x10, 10, 1), 6.0f, 0.00001f);
    FN(CEA_SC(x.cfg.battery_max_x10, 10, 1), 18.0f, 0.00001f);
    FN(CEA_SC(x.cfg.map_min_x50, 50, 1), 0.2f, 0.00001f);
    FN(CEA_SC(x.cfg.map_max_x50, 50, 1), 4.8f, 0.00001f);
    FN(CEA_SC(x.cfg.tps_max_x50, 50, 1), 4.8f, 0.00001f);

    /* configuredVoltageFaults */
    cel_setup(&x);
    x.in.map_v = 0.1f;
    cel_eval(&x);
    CHECK(has_code(&x.e, CEA_OBD_MAP_LOW));
    x.in.iat_v = 4.9f;
    cel_eval(&x);
    CHECK(has_code(&x.e, CEA_OBD_MAP_LOW));
    CHECK(has_code(&x.e, CEA_OBD_IAT_HIGH));
    x.in.map_v = 2.5f;
    cel_eval(&x);
    CHECK(!has_code(&x.e, CEA_OBD_MAP_LOW));
    x.in.iat_v = 2.5f;
    cel_eval(&x);
    CHECK(!any_code(&x.e));
    x.in.tps_v = 0.1f;
    cel_eval(&x);
    CHECK(has_code(&x.e, CEA_OBD_TPS1_PRIMARY_LOW));
    x.in.tps_v = 2.5f;
    x.in.battery = val(20.0f);
    cel_eval(&x);
    CHECK(!has_code(&x.e, CEA_OBD_TPS1_PRIMARY_LOW));
    CHECK(has_code(&x.e, CEA_OBD_SYSTEM_VOLTAGE_MALFUNCTION));
    x.in.battery = val(5.0f);
    cel_eval(&x);
    CHECK(has_code(&x.e, CEA_OBD_SYSTEM_VOLTAGE_LOW));
    CHECK(!has_code(&x.e, CEA_OBD_SYSTEM_VOLTAGE_MALFUNCTION));

    /* disabledRangesAndIgnitionGate */
    cel_setup(&x);
    x.cfg.map_min_x50 = 0;
    x.cfg.map_max_x50 = 0;
    x.in.map_v = 0.1f;
    cel_eval(&x);
    CHECK(!any_code(&x.e));
    x.cfg.map_min_x50 = 240;
    x.cfg.map_max_x50 = 10;
    cel_eval(&x);
    CHECK(!any_code(&x.e));
    x.cfg.map_min_x50 = 10;
    x.cfg.map_max_x50 = 240;
    cel_eval(&x);
    CHECK(any_code(&x.e));
    x.in.analog_should_work = 0;        /* the sensor checker says no: faults are cleared */
    cea_cel_slow(&x.c, &x.cfg, &x.in, &x.e, x.now);
    CHECK(!any_code(&x.e));

    /* interruptedRecoveryRestartsDebounce */
    cel_setup(&x);
    x.in.map_v = 0.1f;
    cel_eval(&x);
    CHECK(has_code(&x.e, CEA_OBD_MAP_LOW));
    x.in.map_v = 2.5f;
    cea_cel_slow(&x.c, &x.cfg, &x.in, &x.e, x.now);
    x.now += 500u;
    x.in.map_v = 0.1f;
    cea_cel_slow(&x.c, &x.cfg, &x.in, &x.e, x.now);
    x.now += 600u;
    x.in.map_v = 2.5f;
    cea_cel_slow(&x.c, &x.cfg, &x.in, &x.e, x.now);
    x.now += 500u;
    cea_cel_slow(&x.c, &x.cfg, &x.in, &x.e, x.now);
    CHECK(has_code(&x.e, CEA_OBD_MAP_LOW));
    x.now += 600u;
    cea_cel_slow(&x.c, &x.cfg, &x.in, &x.e, x.now);
    CHECK(!any_code(&x.e));

    /* sensorWithoutRawVoltageIsIgnored */
    cel_setup(&x);
    x.in.map_raw_ok = x.in.iat_raw_ok = x.in.tps_raw_ok = 0;
    x.in.map_v = 0.0f;
    cel_eval(&x);
    CHECK(!any_code(&x.e));

    /* the error code set reuses cleared slots in place */
    cea_errset_clear(&e);
    cea_errset_add(&e, 100u); cea_errset_add(&e, 200u); cea_errset_add(&e, 300u);
    cea_errset_add(&e, 200u);
    EQ(e.count, 3);
    cea_errset_remove(&e, 200u);
    cea_errset_add(&e, 400u);
    EQ(e.codes[1], 400);
    EQ(e.count, 3);

    /* milControllerBlinksDiagnosticCode: 107 is two short pulses, one long, eight short */
    cea_mil_init(&m);
    cea_errset_clear(&e);
    cea_errset_add(&e, 107u);
    t = 1000u;
    cea_mil_slow(&m, &e, 1, 0, 0, t);
    EQ(m.lamp, 0);
    cea_mil_ignition(&m, 1);
    cea_mil_slow(&m, &e, 1, 0, 0, t);
    EQ(m.lamp, 1);                      /* five seconds of steady light */
    t += 4999u; cea_mil_slow(&m, &e, 1, 0, 0, t); EQ(m.lamp, 1);
    t += 2u;    cea_mil_slow(&m, &e, 1, 0, 0, t); EQ(m.lamp, 0);
    t += 2001u; cea_mil_slow(&m, &e, 1, 0, 0, t);
    for (i = 0; i < 11; i++) {
        d = pulse[i];
        EQ(m.lamp, 1);
        t += (p_u32)(d - 1); cea_mil_slow(&m, &e, 1, 0, 0, t); EQ(m.lamp, 1);
        t += 2u;             cea_mil_slow(&m, &e, 1, 0, 0, t); EQ(m.lamp, 0);
        t += 401u;           cea_mil_slow(&m, &e, 1, 0, 0, t);
    }
    EQ(m.lamp, 0);                      /* the pause after the last code */
    cea_errset_clear(&e);
    t += 2001u;
    cea_mil_slow(&m, &e, 1, 0, 0, t);
    EQ(m.lamp, 0);
    cea_mil_slow(&m, &e, 1, 0, 0, t);
    EQ(m.lamp, 1);                      /* no codes, engine stopped: the lamp is on */
    cea_mil_slow(&m, &e, 0, 0, 0, t);
    EQ(m.lamp, 0);                      /* turning: off */
    cea_mil_slow(&m, &e, 1, 0, 0, t);
    EQ(m.lamp, 1);

    /* milRestartsAfterBenchTest */
    cea_mil_init(&m);
    cea_mil_ignition(&m, 1);
    cea_errset_clear(&e);
    cea_errset_add(&e, 107u);
    t = 5000u;
    cea_mil_slow(&m, &e, 1, 0, 0, t);
    EQ(m.lamp, 1);
    t += 2000u;
    cea_mil_slow(&m, &e, 1, 1, 0, t);   /* the bench owns the pin, now off */
    EQ(m.lamp, 0);
    EQ(m.diagnostic, 0);
    cea_mil_slow(&m, &e, 1, 0, 0, t);
    EQ(m.lamp, 1);
    EQ(m.diagnostic, 1);

    /* milSeparatesCodesWithPauseAndRestartsWithSteadyLamp: two codes, engine running */
    cea_mil_init(&m);
    cea_errset_clear(&e);
    cea_errset_add(&e, 107u);
    cea_errset_add(&e, 113u);
    cea_mil_ignition(&m, 1);
    t = 20000u;
    blink_sum = 0;
    cea_mil_slow(&m, &e, 0, 0, 0, t);
    FN(measure(&m, &e, 0, 1, &t), 5000, 2);
    FN(measure(&m, &e, 0, 0, &t), 2000, 2);
    off_ms = 0;
    do {
        measure(&m, &e, 0, 1, &t);
        off_ms = measure(&m, &e, 0, 0, &t);
    } while (off_ms < 1000);
    FN(off_ms, 2000, 2);                /* the codes are separated by a two second pause */
    on_ms = 0;
    do {
        on_ms = measure(&m, &e, 0, 1, &t);
        if (on_ms < 2000)
            measure(&m, &e, 0, 0, &t);
    } while (on_ms < 2000);
    FN(on_ms, 5000, 2);                 /* the steady lamp again */
    FN(measure(&m, &e, 0, 0, &t), 2000, 2);
    t_mix_u32((p_u32)blink_sum);

    /* a started sequence is finished when its code goes away; the lamp then follows the engine */
    cea_mil_init(&m);
    cea_errset_clear(&e);
    cea_mil_ignition(&m, 1);
    t = 1000u;
    cea_mil_slow(&m, &e, 0, 0, 0, t);
    EQ(m.diagnostic, 0);
    cea_errset_add(&e, 107u);
    cea_mil_slow(&m, &e, 0, 0, 0, t);
    EQ(m.diagnostic, 1);
    cea_errset_remove(&e, 107u);
    cea_mil_slow(&m, &e, 0, 0, 0, t);
    EQ(m.diagnostic, 1);                /* not aborted in the middle */
    for (i = 0; i < 400 && m.diagnostic; i++) {
        t += 100u;
        cea_mil_slow(&m, &e, 0, 0, 0, t);
    }
    EQ(m.diagnostic, 0);
    EQ(m.lamp, 0);
}

/* ================================================================ Harley ACR */
static void harley(void)
{
    cea_acr a;
    cea_acr_cfg c;
    cea_acr_in in;
    int allow;

    cea_acr_defaults(&c);
    EQ(c.revolutions, 5);
    c.revolutions = 4;
    c.pin1_assigned = c.pin2_assigned = 1;
    cea_acr_init(&a);
    memset(&in, 0, sizeof in);

    /* HarleyAcrFirstTrigger.OpensImmediatelyOnFirstToothAfterStop / DoesNotOpen...Blocked */
    for (allow = 0; allow < 2; allow++) {
        int attempt;

        for (attempt = 0; attempt < 2; attempt++) {
            in.engine_moved_recently = 0;
            cea_acr_slow(&a, &c, &in);
            EQ(a.pin1, 0);
            EQ(a.pin2, 0);
            in.engine_moved_recently = allow;      /* the first tooth: no phase yet */
            cea_acr_slow(&a, &c, &in);
            EQ(a.pin1, allow);
            EQ(a.pin2, allow);
            EQ(a.active, allow);
        }
    }

    /* revolutions: open until acrRevolutions, close part way on the last, off after */
    in.engine_moved_recently = 1;
    in.phase_ok = 1;
    in.phase = 100.0f;
    c.disable_phase = 200;
    in.sync_counter = 3;
    EQ(cea_acr_state(&c, &in), 1);
    in.sync_counter = 4;
    EQ(cea_acr_state(&c, &in), 1);                  /* phase 100 <= 200 */
    in.phase = 300.0f;
    EQ(cea_acr_state(&c, &in), 0);
    in.phase = 500.0f;                              /* wrapped to 140 */
    EQ(cea_acr_state(&c, &in), 1);
    in.sync_counter = 5;
    EQ(cea_acr_state(&c, &in), 0);
    in.engine_moved_recently = 0;
    in.sync_counter = 1;
    EQ(cea_acr_state(&c, &in), 0);                  /* stopped: no sense wasting power */
    in.hold = 1;
    EQ(cea_acr_state(&c, &in), 1);                  /* the board holds it */
    in.hold = 0;
    in.phase_ok = 0;
    in.engine_moved_recently = 1;
    EQ(cea_acr_state(&c, &in), 1);
    in.phase_ok = 1;
    in.board_state_set = 1;
    in.board_state = 0;
    EQ(cea_acr_state(&c, &in), 0);                  /* the board overrides the strategy */
    in.board_state_set = 0;
    /* outputs from the board; the second pin counts only when assigned */
    in.outputs_set = 1;
    in.out1 = 0;
    in.out2 = 1;
    cea_acr_slow(&a, &c, &in);
    EQ(a.active, 1);
    EQ(a.pin1, 0);
    EQ(a.pin2, 1);
    c.pin2_assigned = 0;
    cea_acr_slow(&a, &c, &in);
    EQ(a.active, 0);
    c.pin1_assigned = 0;
    in.out1 = 1;
    cea_acr_slow(&a, &c, &in);
    EQ(a.active, 0);
}

/* ================================================================ LTIT */
typedef struct ltfix {
    cea_ltit l;
    fx_ltit_cfg c;
} ltfix;

static void lt_setup(ltfix *x)
{
    cea_ltit_init(&x->l);
    fx_ltit_defaults(&x->c);
}

static void lt_table(ltfix *x, p_u16 raw)
{
    int i;

    for (i = 0; i < CEA_LTIT_N; i++)
        x->c.table[i] = raw;
}

static void ltit(void)
{
    ltfix x;
    int i;
    p_u16 out[CEA_LTIT_N];

    /* isValidConditionsForLearning */
    lt_setup(&x);
    x.c.enabled = 1;
    x.c.stable_rpm = 50;
    x.c.stable_time = 1;
    x.c.ign_on_delay = 1;
    x.c.integrator_threshold = 4.0f;
    CHECK(!fx_ltit_valid_conditions(&x.l, &x.c, 4.5f, 0u));    /* not initialised */
    fx_ltit_load(&x.l, &x.c);
    cea_ltit_ignition(&x.l, 1, 0u);
    CHECK(!fx_ltit_valid_conditions(&x.l, &x.c, 4.5f, 500u));  /* not enough time yet */
    CHECK(!fx_ltit_valid_conditions(&x.l, &x.c, 3.0f, 500u));  /* integrator too low */
    CHECK(!fx_ltit_valid_conditions(&x.l, &x.c, -30.0f, 500u));/* too high */
    fx_ltit_update(&x.l, &x.c, 920.0f, 1, 0, 0.0f, 950.0f, 0.45f, 1500u);
    CHECK(fx_ltit_valid_conditions(&x.l, &x.c, 4.5f, 1500u));

    /* onIgnitionStateChanged */
    lt_setup(&x);
    x.l.stable_idle = 1;
    cea_ltit_ignition(&x.l, 1, 0u);
    EQ(x.l.stable_idle, 0);
    x.l.updated = 1;
    cea_ltit_ignition(&x.l, 0, 10u);
    EQ(x.l.pending_save, 1);
    EQ(x.l.updated, 0);

    /* checkIfShouldSave: after ltitIgnitionOffSaveDelay (2 s) */
    lt_setup(&x);
    x.c.ign_off_save_delay = 2;
    x.l.updated = 1;
    cea_ltit_ignition(&x.l, 0, 100u);
    EQ(fx_ltit_check_save(&x.l, &x.c, out, 100u), 0);
    EQ(x.l.pending_save, 1);
    EQ(fx_ltit_check_save(&x.l, &x.c, out, 2600u), 1);
    EQ(x.l.pending_save, 0);
    EQ(out[0], 1000);                   /* the 100 % start table, x0.1 */
    EQ(fx_ltit_check_save(&x.l, &x.c, out, 2700u), 0);
    /* the default save delay is 5 s */
    x.c.ign_off_save_delay = 0;
    x.l.updated = 1;
    cea_ltit_ignition(&x.l, 0, 3000u);
    EQ(fx_ltit_check_save(&x.l, &x.c, out, 8000u), 0);
    EQ(fx_ltit_check_save(&x.l, &x.c, out, 8001u), 1);
    /* only whole percent are saved: 101.37 % becomes 101.0 % (1010) */
    x.l.helper[3] = 101.37f;
    x.l.pending_save = 1;
    cea_ltit_ignition(&x.l, 0, 9000u);
    x.l.pending_save = 1;
    EQ(fx_ltit_check_save(&x.l, &x.c, out, 20000u), 1);
    EQ(out[3], 1010);

    /* hasValidData */
    lt_setup(&x);
    CHECK(!fx_ltit_has_valid_data(&x.c));          /* the zero default table */
    lt_table(&x, 1000);
    CHECK(fx_ltit_has_valid_data(&x.c));
    for (i = 0; i < CEA_LTIT_N - 2; i++)
        x.c.table[i] = 2000;
    CHECK(!fx_ltit_has_valid_data(&x.c));

    /* loadLtitFromConfig, getLtitFactor */
    lt_setup(&x);
    lt_table(&x, 1050);
    FN(fx_ltit_factor(&x.l, &x.c, 45.5f), 1.0f, 0.0f);     /* not initialised */
    fx_ltit_load(&x.l, &x.c);
    EQ(x.l.initialized, 1);
    FN(x.l.helper[0], 105.0f, 0.0001f);
    FN(fx_ltit_factor(&x.l, &x.c, 45.5f), 1.05f, 0.0001f);
    /* without valid data the table starts at 100 % */
    lt_setup(&x);
    fx_ltit_load(&x.l, &x.c);
    FN(x.l.helper[5], 100.0f, 0.0f);

    /* update: not enabled, not initialised, ignition delay */
    lt_setup(&x);
    fx_ltit_update(&x.l, &x.c, 920.0f, 1, 1, 0.0f, 950.0f, 0.45f, 5000u);
    EQ(x.l.updated, 0);
    x.c.enabled = 1;
    fx_ltit_update(&x.l, &x.c, 920.0f, 1, 1, 0.0f, 950.0f, 0.45f, 5000u);
    EQ(x.l.initialized, 1);             /* loaded, nothing learned */
    EQ(x.l.updated, 0);
    lt_setup(&x);
    x.c.enabled = 1;
    x.c.ign_on_delay = 1;
    x.l.stable_idle = 1;
    fx_ltit_load(&x.l, &x.c);
    cea_ltit_ignition(&x.l, 1, 0u);
    fx_ltit_update(&x.l, &x.c, 920.0f, 1, 1, 0.0f, 950.0f, 0.45f, 0u);
    EQ(x.l.updated, 0);
    EQ(x.l.stable_idle, 0);

    /* update_idle: phase, rpm range, stable time */
    lt_setup(&x);
    x.c.ign_on_delay = 1;
    x.c.stable_time = 2;
    x.c.stable_rpm = 50;
    x.c.enabled = 1;
    x.l.stable_idle = 1;
    fx_ltit_load(&x.l, &x.c);
    cea_ltit_ignition(&x.l, 1, 0u);
    fx_ltit_update(&x.l, &x.c, 920.0f, 0, 1, 0.0f, 950.0f, 0.45f, 1500u);     /* not idling */
    EQ(x.l.updated, 0);
    EQ(x.l.stable_idle, 0);
    fx_ltit_update(&x.l, &x.c, 1120.0f, 1, 1, 0.0f, 950.0f, 0.45f, 1500u);    /* rpm too far */
    EQ(x.l.stable_idle, 0);
    x.l.stable_idle = 0;
    fx_ltit_update(&x.l, &x.c, 920.0f, 1, 1, 0.0f, 950.0f, 0.45f, 1500u);     /* too early */
    EQ(x.l.stable_idle, 0);
    EQ(x.l.updated, 0);
    x.l.stable_idle = 0;
    cea_ltit_ignition(&x.l, 1, 1500u);
    fx_ltit_update(&x.l, &x.c, 920.0f, 1, 0, 0.0f, 950.0f, 0.45f, 4000u);     /* stable, open loop */
    EQ(x.l.updated, 0);
    EQ(x.l.stable_idle, 1);

    /* update: learns (ema alpha 0 keeps the value, the flag is set) */
    lt_setup(&x);
    x.c.enabled = 1;
    x.c.stable_rpm = 50;
    x.c.stable_time = 1;
    x.c.ign_on_delay = 1;
    x.c.integrator_threshold = 4.0f;
    lt_table(&x, 1050);
    fx_ltit_load(&x.l, &x.c);
    cea_ltit_ignition(&x.l, 1, 0u);
    fx_ltit_update(&x.l, &x.c, 920.0f, 1, 1, 45.5f, 950.0f, 4.5f, 2500u);
    FN(x.l.helper[0], 105.0f, 0.0001f);
    EQ(x.l.updated, 1);
    /* and with a real alpha, rate and clamps: the primary cell gets the full correction, the
       neighbours 30 % of it */
    lt_setup(&x);
    x.c.enabled = 1;
    x.c.stable_rpm = 50;
    x.c.stable_time = 1;
    x.c.ign_on_delay = 1;
    x.c.integrator_threshold = 4.0f;
    x.c.ema_alpha = 255;
    x.c.correction_rate = 100;
    x.c.clamp_min = 90.0f;
    x.c.clamp_max = 200.0f;
    fx_ltit_load(&x.l, &x.c);
    cea_ltit_ignition(&x.l, 1, 0u);
    fx_ltit_update(&x.l, &x.c, 920.0f, 1, 1, 45.5f, 950.0f, 10.0f, 2500u);
    /* 45.5 C is in bin 3 (40..60): correction 10 * 100 * 0.01 * 0.05 = 0.5 -> 100 * 1.5 */
    FN(x.l.helper[3], 150.0f, 0.0001f);
    FN(x.l.helper[2], 100.0f * (1.0f + 0.5f * 0.3f), 0.001f);
    FN(x.l.helper[4], 100.0f * (1.0f + 0.5f * 0.3f), 0.001f);
    FN(x.l.helper[0], 100.0f, 0.0f);
    for (i = 0; i < CEA_LTIT_N; i++)
        mixf(x.l.helper[i]);

    /* smoothLtitTable */
    lt_setup(&x);
    x.c.enabled = 1;
    for (i = 0; i < CEA_LTIT_N; i++)
        x.l.helper[i] = 100.0f + (float)(5 * i);
    fx_ltit_smooth(&x.l, &x.c, 180.0f);
    EQ(x.l.pending_save, 0);
    fx_ltit_smooth(&x.l, &x.c, 45.0f);
    FN(x.l.helper[0], 101.125f, 0.0f);
    FN(x.l.helper[1], 105.0f, 0.0f);
    FN(x.l.helper[3], 115.0f, 0.0f);
    EQ(x.l.pending_save, 1);
}

/* ================================================================ advanced VVT */
/* the curves live in arrays of the test, as they would in the tune: the config only points */
typedef struct vvtfix {
    fx_vvt_adv_cfg c;
    float dist_bins[CEA_VVT_ADV_DIST], pfactor[CEA_VVT_ADV_DIST];
    float oil_bins[CEA_VVT_ADV_OILP], duty[CEA_VVT_ADV_OILP];
} vvtfix;

static void vvt_setup(vvtfix *a, fx_pid_cfg *p, cea_vvt_adv *v, int adv)
{
    int k;

    fx_vvt_adv_defaults(&a->c);
    for (k = 0; k < CEA_VVT_ADV_DIST; k++) {
        a->dist_bins[k] = a->c.dist_bins[k];
        a->pfactor[k] = a->c.pfactor[k];
    }
    for (k = 0; k < CEA_VVT_ADV_OILP; k++) {
        a->oil_bins[k] = a->c.oil_bins[k];
        a->duty[k] = a->c.duty[k];
    }
    a->c.dist_bins = a->dist_bins;
    a->c.pfactor = a->pfactor;
    a->c.oil_bins = a->oil_bins;
    a->c.duty = a->duty;
    a->c.enabled = (p_u8)adv;
    memset(p, 0, sizeof *p);
    p->period_ms = 10;
    p->min_value = -1000;
    p->max_value = 1000;
    cea_vvt_adv_init(v);
}

static void vvt_adv(void)
{
    vvtfix a, ex;
    fx_vvt_adv_cfg d;
    fx_pid_cfg p;
    cea_vvt_adv v;
    int adv, cam, i;
    float o;

    /* defaults: AdvancedModeDefaultsAndOldTuneMigration */
    fx_vvt_adv_defaults(&d);
    EQ(d.enabled, 0);
    FN(d.dist_bins[0], -40.0f, 0.0f);
    FN(d.dist_bins[4], 0.0f, 0.0f);
    FN(d.dist_bins[8], 40.0f, 0.0f);
    FN(d.oil_bins[5], 1000.0f, 0.0f);
    FN(d.duty[3], 0.0f, 0.0f);
    FN(d.pfactor[5], 0.0f, 0.0f);
    EQ(d.iterm_min, -1000);
    EQ(d.iterm_max, 1000);

    /* AdvancedModeDisabledMatchesLegacyBehavior */
    vvt_setup(&a, &p, &v, 0);
    p.p_factor = 1.5f;
    FN(fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 30.0f, 20.0f, 0.0f), 15.0f, 0.0f);

    /* FeedforwardTracksOilPressureNotHoldDuty: Hold Duty (offset 999) must never leak in */
    vvt_setup(&a, &p, &v, 1);
    p.offset = 999;
    a.duty[0] = 7.0f;
    a.duty[3] = 42.0f;
    a.oil_bins[3] = 300.0f;
    for (i = 0; i < CEA_VVT_ADV_OILP; i++)
        a.oil_bins[i] = (float)i * 100.0f;
    FN(fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 20.0f, 20.0f, 0.0f), 7.0f, 0.01f);
    FN(fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 20.0f, 20.0f, 300.0f), 42.0f, 0.01f);

    /* AdvancedModeUsesCurvePFactor: the fixed P factor (999) must never leak in */
    vvt_setup(&a, &p, &v, 1);
    p.p_factor = 999.0f;
    p.offset = 999;
    a.pfactor[5] = 1.0f;
    FN(fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 30.0f, 20.0f, 0.0f), 10.0f, 0.01f);

    /* DistanceLiveDataOnlyTrackedInAdvancedMode */
    vvt_setup(&a, &p, &v, 0);
    v.distance = 0.0f;
    fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 30.0f, 20.0f, 0.0f);
    FN(v.distance, 0.0f, 0.0f);
    a.c.enabled = 1;
    fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 30.0f, 20.0f, 0.0f);
    FN(v.distance, 10.0f, 0.5f);

    /* oil pressure curve, invalid oil pressure reads as 0 */
    vvt_setup(&a, &p, &v, 1);
    for (i = 0; i < CEA_VVT_ADV_OILP; i++) {
        a.oil_bins[i] = (float)i * 100.0f;
        a.duty[i] = 10.0f + (float)i * 10.0f;
    }
    FN(fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 20.0f, 20.0f, 250.0f), 35.0f, 0.0001f);
    FN(fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 20.0f, 20.0f, 0.0f), 10.0f, 0.0001f);

    /* IntegralBoundsApplyInBothModesAndResetOnBurn */
    for (adv = 0; adv < 2; adv++) {
        for (cam = 0; cam < 2; cam++) {
            vvt_setup(&a, &p, &v, adv);
            p.i_factor = 100.0f;
            a.c.iterm_min = (p_s16)(cam == 0 ? -2 : -4);
            a.c.iterm_max = (p_s16)(cam == 0 ? 3 : 5);
            for (i = 0; i < 10; i++)
                fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 20.0f, 10.0f, 0.0f);
            FN(fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 20.0f, 20.0f, 0.0f), cam == 0 ? 3.0f : 5.0f, 0.0001f);
            for (i = 0; i < 10; i++)
                fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 10.0f, 20.0f, 0.0f);
            FN(fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 20.0f, 20.0f, 0.0f), cam == 0 ? -2.0f : -4.0f, 0.0001f);
            cea_vvt_adv_reset(&v);
            FN(fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 20.0f, 20.0f, 0.0f), 0.0f, 0.0001f);
        }
    }

    /* AdvancedModeClampsFinalCommandAndDrivesPwm */
    vvt_setup(&a, &p, &v, 1);
    p.min_value = 10;
    p.max_value = 90;
    for (i = 0; i < CEA_VVT_ADV_OILP; i++)
        a.duty[i] = 50.0f;
    for (i = 0; i < CEA_VVT_ADV_DIST; i++)
        a.pfactor[i] = 10.0f;
    o = fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 30.0f, 20.0f, 0.0f);
    FN(o, 90.0f, 0.0f);
    FN(v.output, 90.0f, 0.0f);
    o = fx_vvt_adv_closed_loop(&v, &a.c, &p, 0, 20.0f, 30.0f, 0.0f);
    FN(o, 10.0f, 0.0f);

    /* AdvancedModeCamDirectionCurvesAndTelemetry: intake plain, exhaust inverted */
    for (cam = 0; cam < 2; cam++) {
        vvt_setup(&ex, &p, &v, 1);
        for (i = 0; i < CEA_VVT_ADV_OILP; i++)
            ex.duty[i] = cam == 0 ? 20.0f : 50.0f;
        for (i = 0; i < CEA_VVT_ADV_DIST; i++)
            ex.pfactor[i] = cam == 0 ? 2.0f : 0.0f;
        if (cam == 1) {
            ex.pfactor[3] = 1.0f;       /* -10 degrees */
            ex.pfactor[5] = 3.0f;       /* +10 degrees */
        }
        FN(fx_vvt_adv_closed_loop(&v, &ex.c, &p, cam, 30.0f, 20.0f, 0.0f), 40.0f, 0.0001f);
        FN(v.distance, cam == 0 ? 10.0f : -10.0f, 0.0001f);
        FN(fx_vvt_adv_closed_loop(&v, &ex.c, &p, cam, 20.0f, 30.0f, 0.0f), cam == 0 ? 0.0f : 80.0f, 0.0001f);
        FN(v.distance, cam == 0 ? -10.0f : 10.0f, 0.0001f);
        mixf(v.output);
    }

    /* SetpointHysteresisSkippedInAdvancedMode, and the gate in basic mode */
    vvt_setup(&a, &p, &v, 1);
    CHECK(fx_vvt_adv_allow(&v, &a.c, 0, 0.0f));
    CHECK(fx_vvt_adv_allow(&v, &a.c, 0, 0.5f));
    FN(v.target, 0.5f, 0.0f);
    CHECK(fx_vvt_adv_allow(&v, &a.c, 0, -0.5f));
    a.c.enabled = 0;
    cea_vvt_adv_reset(&v);
    CHECK(!fx_vvt_adv_allow(&v, &a.c, 0, 2.0f));
    CHECK(fx_vvt_adv_allow(&v, &a.c, 0, 4.0f));
    CHECK(fx_vvt_adv_allow(&v, &a.c, 0, 2.0f));
    CHECK(!fx_vvt_adv_allow(&v, &a.c, 0, 0.5f));
    cea_vvt_adv_reset(&v);
    CHECK(!fx_vvt_adv_allow(&v, &a.c, 1, -2.0f));
    CHECK(fx_vvt_adv_allow(&v, &a.c, 1, -4.0f));
    CHECK(fx_vvt_adv_allow(&v, &a.c, 1, -2.0f));
    CHECK(!fx_vvt_adv_allow(&v, &a.c, 1, -0.5f));
}

/* ================================================================ bench test */
static cea_bench_req dispatch(cea_bench *b, const cea_bench_cfg *c, unsigned cmd)
{
    cea_bench_req r;

    EQ(cea_bench_take(b, &r), 0);       /* nothing left over from a previous command */
    cea_bench_ts(b, c, CEA_TS_BENCH, cmd, 0);
    cea_bench_take(b, &r);
    return r;
}

static void bench(void)
{
    cea_bench b;
    cea_bench_cfg c;
    cea_bench_req r;
    unsigned char fr[8];
    unsigned k;

    cea_bench_defaults(&c);
    EQ(c.on_time_x100, 400);
    EQ(c.count, 3);
    cea_bench_init(&b);

    /* tsButtonsRouteToOutputs: 5 ms on, 10 ms off, 4000 times */
    c.on_time_x100 = 500;
    c.off_time_x10 = 100;
    c.count = 4000;
    r = dispatch(&b, &c, CEA_BENCH_HPFP);
    EQ(r.pin, CEA_BP_HPFP);
    FN(r.on_ms, 5.0f, 0.0f);
    FN(r.off_ms, 10.0f, 0.0f);
    EQ(r.count, 4000);
    EQ(r.swap, 0);
    r = dispatch(&b, &c, CEA_BENCH_STARTER_ENABLE);
    EQ(r.pin, CEA_BP_STARTER);
    FN(r.on_ms, 4000.0f, 0.0f);
    EQ(r.count, 1);
    r = dispatch(&b, &c, CEA_BENCH_STARTER_DISABLE);
    EQ(r.pin, CEA_BP_STARTER_DISABLE);
    EQ(r.swap, 0);
    r = dispatch(&b, &c, CEA_BENCH_MAIN_RELAY);
    EQ(r.pin, CEA_BP_MAIN_RELAY);
    EQ(r.swap, 1);
    FN(r.on_ms, 1000.0f, 0.0f);
    EQ(dispatch(&b, &c, CEA_BENCH_FUEL_PUMP).pin, CEA_BP_FUEL_PUMP);
    r = dispatch(&b, &c, CEA_BENCH_FAN);
    EQ(r.pin, CEA_BP_FAN);
    FN(r.on_ms, 2000.0f, 0.0f);
    r = dispatch(&b, &c, CEA_BENCH_FAN2);
    EQ(r.pin, CEA_BP_FAN2);
    FN(r.on_ms, 3000.0f, 0.0f);
    r = dispatch(&b, &c, CEA_BENCH_AC);
    EQ(r.pin, CEA_BP_AC);
    FN(r.on_ms, 800.0f, 0.0f);
    r = dispatch(&b, &c, CEA_BENCH_MIL);
    EQ(r.pin, CEA_BP_MIL);
    EQ(r.count, 16);
    FN(r.on_ms, 500.0f, 0.0f);
    FN(r.off_ms, 500.0f, 0.0f);
    EQ(dispatch(&b, &c, CEA_BENCH_BOOST).pin, CEA_BP_BOOST);

    /* idleValveButtonRunsIdleControllerForThreeSeconds: no pin request, the idle controller runs */
    EQ(dispatch(&b, &c, CEA_BENCH_IDLE).pin, CEA_BP_NONE);
    EQ(b.idle_bench, 1);

    /* secondIdleValveButtonPulsesSecondSolenoid */
    r = dispatch(&b, &c, CEA_BENCH_IDLE2);
    EQ(r.pin, CEA_BP_IDLE2);
    FN(r.on_ms, 5.0f, 0.0f);
    FN(r.off_ms, 10.0f, 0.0f);
    EQ(r.count, 4000);
    EQ(r.swap, 0);

    /* luaButtonsCountPresses: ten buttons */
    for (k = 0; k < 10; k++) {
        unsigned n;

        for (n = 0; n <= k; n++)
            EQ(dispatch(&b, &c, CEA_BENCH_LUA1 + k).pin, CEA_BP_NONE);
    }
    for (k = 0; k < 10; k++)
        EQ(b.lua_counters[k], (int)k + 1);
    EQ(b.warnings, 0);

    /* noBenchFunctionRebootsEcu: HPFP is routed, GPPWM valves are not (rusEFI warns too) */
    EQ(dispatch(&b, &c, CEA_BENCH_HPFP).pin, CEA_BP_HPFP);
    EQ(b.warnings, 0);
    EQ(dispatch(&b, &c, CEA_BENCH_GPPWM1).pin, CEA_BP_NONE);
    EQ(b.warnings, 1);
    for (k = 0; k <= (unsigned)CEA_BENCH_SPEEDO; k++) {
        cea_bench_category(&b, &c, k);
        cea_bench_take(&b, &r);
    }
    EQ(b.warnings, 5);                  /* GPPWM1..4 again, nothing else */

    /* the VVT valves, HD ACR, AUX (a todo in rusEFI), speedo, LTFT, cancel */
    for (k = 0; k < 4; k++) {
        r = dispatch(&b, &c, CEA_BENCH_VVT0 + k);
        EQ(r.pin, CEA_BP_VVT);
        EQ(r.index, (int)k);
        FN(r.on_ms, 300.0f, 0.0f);
        EQ(r.count, 1);
    }
    r = dispatch(&b, &c, CEA_BENCH_HD_ACR2);
    EQ(r.pin, CEA_BP_ACR);
    EQ(r.index, 1);
    FN(r.on_ms, 800.0f, 0.0f);
    for (k = CEA_BENCH_AUX0; k <= CEA_BENCH_AUX7; k++)
        EQ(dispatch(&b, &c, k).pin, CEA_BP_NONE);
    c.speedo_freq = 125;
    EQ(dispatch(&b, &c, CEA_BENCH_SPEEDO).pin, CEA_BP_NONE);
    FN(b.speedo_bench_hz, 125.0f, 0.0f);
    dispatch(&b, &c, CEA_BENCH_LTFT_APPLY);
    EQ(b.ltft_cmd, CEA_BENCH_LTFT_APPLY);
    dispatch(&b, &c, CEA_BENCH_CANCEL);
    EQ(b.cancel, 1);
    EQ(b.warnings, 5);

    /* unknown subsystem and unknown bench command warn and allow the next one */
    cea_bench_ts(&b, &c, 0xFFFFu, 0xFFFFu, 0);
    EQ(b.warnings, 6);
    cea_bench_ts(&b, &c, CEA_TS_BENCH, 0xFFFFu, 0);
    EQ(b.warnings, 7);
    EQ(cea_bench_take(&b, &r), 0);
    EQ(dispatch(&b, &c, CEA_BENCH_IDLE2).pin, CEA_BP_IDLE2);
    cea_bench_ts(&b, &c, CEA_TS_X14, 0xFFFFu, 0);
    EQ(b.x14_pending, 1);
    EQ(b.x14_cmd, 0xFFFF);

    /* wideband, ping, flash, restart, DFU and reboot reach the caller without a warning */
    {
        unsigned w0 = b.warnings;

        cea_bench_ts(&b, &c, CEA_TS_WIDEBAND, 0x0105u, 0);
        EQ(b.wb_pending, 1);
        EQ(b.wb_subsystem, CEA_TS_WIDEBAND);
        EQ(b.wb_hw_index, 0xFF);                    /* setWidebandOffset(0xff, index) */
        EQ(b.wb_value, 5);
        b.wb_pending = 0;
        cea_bench_ts(&b, &c, CEA_TS_WIDEBAND_SET_IDX_BY_ID, 0x0307u, 0);
        EQ(b.wb_pending, 1);
        EQ(b.wb_hw_index, 3);
        EQ(b.wb_value, 7);
        b.wb_pending = 0;
        cea_bench_ts(&b, &c, CEA_TS_WIDEBAND_SET_IDX_BY_ID, 0x0807u, 0);
        EQ(b.wb_hw_index, 0xFF);                    /* hwIndex >= 8 means broadcast */
        cea_bench_ts(&b, &c, CEA_TS_WIDEBAND_SET_SENS_BY_ID, 0x0201u, 0);
        EQ(b.wb_subsystem, CEA_TS_WIDEBAND_SET_SENS_BY_ID);
        EQ(b.wb_hw_index, 2);
        EQ(b.wb_value, 1);
        cea_bench_ts(&b, &c, CEA_TS_WIDEBAND_PING_BY_ID, 0x0900u, 0);
        EQ(b.wb_subsystem, CEA_TS_WIDEBAND_PING_BY_ID);
        EQ(b.wb_hw_index, 9);                       /* ping passes index >> 8 unchanged */
        cea_bench_ts(&b, &c, CEA_TS_WIDEBAND_FLASH_BY_ID, 0x0100u, 0);
        EQ(b.wb_hw_index, 1);
        EQ(b.wb_file, 0);
        cea_bench_ts(&b, &c, CEA_TS_WIDEBAND_FLASH_BY_ID_FILE, 0x0A00u, 0);
        EQ(b.wb_hw_index, 0xFF);
        EQ(b.wb_file, 1);
        cea_bench_ts(&b, &c, CEA_TS_WIDEBAND_RESTART, 0u, 0);
        EQ(b.wb_subsystem, CEA_TS_WIDEBAND_RESTART);
        EQ(b.dfu_pending, 0);
        EQ(b.reboot_pending, 0);
        cea_bench_ts(&b, &c, CEA_TS_JUMP_DFU, 0u, 0);
        EQ(b.dfu_pending, 1);
        EQ(b.reboot_pending, 0);
        cea_bench_ts(&b, &c, CEA_TS_REBOOT, 0u, 0);
        EQ(b.reboot_pending, 1);
        EQ(b.warnings, w0);
        b.wb_pending = b.dfu_pending = b.reboot_pending = 0;
    }

    /* injector, coil, solenoid and Lua output benches: only a stopped engine, 1-based index */
    c.cylinders = 4;
    cea_bench_ts(&b, &c, CEA_TS_INJECTOR, 2u, 1);
    EQ(cea_bench_take(&b, &r), 0);                  /* the engine is running */
    cea_bench_ts(&b, &c, CEA_TS_INJECTOR, 2u, 0);
    EQ(cea_bench_take(&b, &r), 1);
    EQ(r.pin, CEA_BP_INJECTOR);
    EQ(r.index, 2);
    FN(r.on_ms, 5.0f, 0.0f);
    cea_bench_ts(&b, &c, CEA_TS_INJECTOR, 5u, 0);
    EQ(cea_bench_take(&b, &r), 0);                  /* invalid index */
    cea_bench_ts(&b, &c, CEA_TS_INJECTOR, 0u, 0);
    EQ(cea_bench_take(&b, &r), 0);
    cea_bench_ts(&b, &c, CEA_TS_IGNITION, 4u, 0);
    EQ(cea_bench_take(&b, &r), 1);
    EQ(r.pin, CEA_BP_COIL);
    EQ(r.index, 4);
    cea_bench_ts(&b, &c, CEA_TS_SOLENOID, 6u, 0);
    EQ(cea_bench_take(&b, &r), 1);
    EQ(r.pin, CEA_BP_SOLENOID);
    FN(r.on_ms, 1000.0f, 0.0f);
    FN(r.off_ms, 1000.0f, 0.0f);
    cea_bench_ts(&b, &c, CEA_TS_SOLENOID, 7u, 0);
    EQ(cea_bench_take(&b, &r), 0);
    cea_bench_ts(&b, &c, CEA_TS_LUA_OUTPUT, 8u, 0);
    EQ(cea_bench_take(&b, &r), 1);
    EQ(r.pin, CEA_BP_LUA_OUT);
    FN(r.on_ms, 4.0f, 0.0f);
    FN(r.off_ms, 10.0f, 0.0f);

    /* other subsystems */
    cea_bench_ts(&b, &c, CEA_TS_CLEAR_WARNINGS, 0u, 0);
    EQ(b.clear_warnings, 1);
    cea_bench_ts(&b, &c, CEA_TS_STOP_ENGINE, 0u, 1);
    EQ(b.stop_engine, 1);
    cea_bench_ts(&b, &c, CEA_TS_SET_ENGINE_TYPE, 26u, 0);
    EQ(b.set_engine_type, 26);
    cea_bench_ts(&b, &c, CEA_TS_BOARD_ACTION, 3u, 0);
    EQ(b.board_action, 3);
    cea_bench_ts(&b, &c, CEA_TS_SET_DEFAULT_ENGINE, 0u, 0);
    EQ(b.set_default_engine, 1);

    /* CAN: 0x77000C 0x66 0x00 sub(2) idx(2); a start/stop engine style frame, then a bench button */
    memset(fr, 0, sizeof fr);
    fr[0] = 0x66; fr[2] = CEA_TS_BENCH; fr[4] = CEA_BENCH_FAN;
    EQ(cea_bench_can(&b, &c, 0x77000CUL, fr, 0), 1);
    EQ(cea_bench_take(&b, &r), 1);
    EQ(r.pin, CEA_BP_FAN);
    fr[0] = 0x65;                                   /* wrong magic */
    EQ(cea_bench_can(&b, &c, 0x77000CUL, fr, 0), 0);
    EQ(cea_bench_take(&b, &r), 0);
    fr[0] = 0x66;
    EQ(cea_bench_can(&b, &c, 0x77000BUL, fr, 0), 0);   /* another packet */
    fr[2] = CEA_TS_INJECTOR; fr[3] = 0; fr[4] = 3; fr[5] = 0;
    EQ(cea_bench_can(&b, &c, 0x77000CUL, fr, 0), 1);
    EQ(cea_bench_take(&b, &r), 1);
    EQ(r.pin, CEA_BP_INJECTOR);
    EQ(r.index, 3);
    EQ(cea_bench_can(&b, &c, 0x77000FUL, fr, 0), 0);   /* dash alive */
    EQ(b.dash_alive, 1);
    /* wideband re-index and reboot over CAN: 0x77000C, subsystem 33, index 0x0204 */
    {
        unsigned w0 = b.warnings;

        fr[2] = CEA_TS_WIDEBAND_SET_IDX_BY_ID; fr[3] = 0; fr[4] = 0x04; fr[5] = 0x02;
        EQ(cea_bench_can(&b, &c, 0x77000CUL, fr, 0), 1);
        EQ(b.wb_pending, 1);
        EQ(b.wb_hw_index, 2);
        EQ(b.wb_value, 4);
        fr[2] = CEA_TS_REBOOT; fr[4] = fr[5] = 0;
        EQ(cea_bench_can(&b, &c, 0x77000CUL, fr, 0), 1);
        EQ(b.reboot_pending, 1);
        EQ(b.warnings, w0);
    }
    mixf(r.on_ms);
    t_mix_u32((p_u32)b.warnings);
}

/* ================================================================ the tune's defaults and the views */
/* the tune's own defaults (ce_p2_act_defaults and the areas that hold the module's fields) are the old structs' defaults: the
   fixtures write theirs into a copy of the tune, which must come out byte for byte the same, but for the two documented differences
   (the fans' A/C mode, Relay in cefi so that the A/C keeps forcing both fans; the LTIT's legal values, ltitEmaAlpha 1 where rusEFI has
   0, a table of 100 % where rusEFI has zeros: the library takes both as the same start). The views of the tune's defaults equal
   the old scalar structs. */
static ce_cfg dtune, dcopy;

static void defaults_and_views(void)
{
    fx_fan_cfg fan1, fan2;
    fx_fp_cfg fp;
    fx_alt_cfg alt;
    fx_ltit_cfg lt;
    fx_vvt_adv_cfg va;
    cea_ac_cfg ac, acv;
    cea_tach_cfg tc, tcv;
    cea_speedo_cfg sc, scv;
    cea_cel_cfg cl, clv;
    cea_acr_cfg ar, arv;
    cea_bench_cfg bn, bnv;
    cea_gp_cfg gv;
    int k, j;

    ce_cfg_defaults(&dtune);
    dcopy = dtune;
    fx_fan_defaults(&fan1, 0);
    fx_fan_defaults(&fan2, 1);
    fx_fan_sync(&dcopy, &fan1, 0);
    fx_fan_sync(&dcopy, &fan2, 1);
    dcopy.fan1AcMode = dtune.fan1AcMode;                /* cefi: Relay */
    dcopy.fan2AcMode = dtune.fan2AcMode;
    EQ(dtune.fan1AcMode, CEA_FAN_AC_RELAY);
    EQ(dtune.fan2AcMode, CEA_FAN_AC_RELAY);
    fx_fp_defaults(&fp);
    fx_fp_sync(&dcopy, &fp);
    fx_alt_defaults(&alt);
    fx_alt_sync(&dcopy, &alt);
    dcopy.crank_rpm = dtune.crank_rpm;                  /* page 1's own */
    fx_ltit_defaults(&lt);
    fx_ltit_sync(&dcopy, &lt);
    dcopy.ltitEmaAlpha = dtune.ltitEmaAlpha;
    dcopy.ltitStableRpmThreshold = dtune.ltitStableRpmThreshold;
    dcopy.ltitStableTime = dtune.ltitStableTime;
    dcopy.ltitCorrectionRate = dtune.ltitCorrectionRate;
    dcopy.ltitIgnitionOnDelay = dtune.ltitIgnitionOnDelay;
    dcopy.ltitIgnitionOffSaveDelay = dtune.ltitIgnitionOffSaveDelay;
    dcopy.ltitClampMax = dtune.ltitClampMax;
    for (k = 0; k < CEA_LTIT_N; k++)
        dcopy.ltitTable[k] = dtune.ltitTable[k];
    fx_vvt_adv_defaults(&va);
    fx_vvt_adv_sync(&dcopy, &va);
    CHECK(memcmp(&dtune, &dcopy, sizeof dtune) == 0);

    /* the scalar-only views are the old defaults */
    cea_ac_defaults(&ac);
    cea_ac_view(&acv, &dtune);
    EQ(ac.max_ac_rpm_div50, acv.max_ac_rpm_div50); EQ(ac.max_ac_tps, acv.max_ac_tps); EQ(ac.max_ac_clt, acv.max_ac_clt);
    EQ(ac.min_ac_pressure, acv.min_ac_pressure); EQ(ac.max_ac_pressure, acv.max_ac_pressure);
    EQ(ac.pressure_hyst_x2, acv.pressure_hyst_x2); EQ(ac.ac_delay_x10, acv.ac_delay_x10);
    EQ(ac.ac_relay_alt_duty_adder, acv.ac_relay_alt_duty_adder);
    cea_tach_defaults(&tc);
    cea_tach_view(&tcv, &dtune);
    EQ(tc.pulse_per_rev_x1000, tcv.pulse_per_rev_x1000); FN(tc.pulse_duration_ms, tcv.pulse_duration_ms, 0.0f);
    EQ(tc.duration_as_duty, tcv.duration_as_duty);
    cea_speedo_defaults(&sc);
    cea_speedo_view(&scv, &dtune);
    EQ(sc.pulse_per_km, scv.pulse_per_km); EQ(sc.bench_freq_hz, scv.bench_freq_hz);
    cea_cel_defaults(&cl);
    cea_cel_view(&clv, &dtune);
    CHECK(memcmp(&cl, &clv, 8) == 0);   /* eight bytes, no padding */
    cea_acr_defaults(&ar);
    cea_acr_view(&arv, &dtune);
    EQ(ar.revolutions, arv.revolutions); EQ(ar.disable_phase, arv.disable_phase);
    EQ(ar.pin1_assigned, arv.pin1_assigned); EQ(ar.pin2_assigned, arv.pin2_assigned);
    cea_bench_defaults(&bn);
    cea_bench_view(&bnv, &dtune);
    EQ(bnv.on_time_x100, bn.on_time_x100);
    EQ(bnv.off_time_x10, bn.off_time_x10);
    EQ((long)bnv.count, (long)bn.count);
    EQ(bnv.cylinders, dtune.cylinders);

    /* GPPWM: rusEFI's setDefaultGppwmParameters, every channel */
    for (k = 0; k < CEA_GP_CHANNELS; k++) {
        cea_gp_view(&gv, &dtune, k);
        EQ(gv.pin_assigned, 0);
        EQ(gv.duty_if_error, 0);
        EQ(gv.pwm_frequency, 250);
        EQ(gv.on_above_duty, 60);
        EQ(gv.off_below_duty, 50);
        EQ(gv.load_axis, CEA_GP_ZERO);
        EQ(gv.rpm_axis, CEA_GP_RPM);
        for (j = 0; j < CEA_GP_N; j++) {
            EQ(gv.load_bins[j], 2 * (j * 100 / 7));
            EQ(gv.rpm_bins[j], 1000 * j);
        }
        EQ(gv.table[0], 0);
        EQ(gv.table[CEA_GP_N * CEA_GP_N - 1], 200);
        EQ(gv.table[3 * CEA_GP_N + 5], 2 * (3 * 100 / 7));
    }
    /* the two fans are two views of one set of fields */
    {
        cea_fan_cfg f1, f2;

        cea_fan_view(&f1, &dtune, 0);
        cea_fan_view(&f2, &dtune, 1);
        EQ(f1.on_temp, 92);
        EQ(f2.on_temp, 95);
        EQ(f1.temp_bins[7], 110);
        EQ(f2.temp_bins[7], 115);
        CHECK(f1.temp_bins == dtune.fan1TempBins);          /* in place: the view points into the tune */
        CHECK(f2.pwm_values == dtune.fan2PwmValues);
    }
}

/* the fan 2 of the tune behaves as fan 1 does on the same settings (rusEFI test_fan_control's relay cases), through the engine's
   own view: strict compares at the thresholds */
static void fan2_view(void)
{
    cea_fan_cfg v;
    cea_fan f;
    cea_fan_in in;

    ce_cfg_defaults(&dtune);
    dtune.fan2OnTemperature = 100;
    dtune.fan2OffTemperature = 90;
    cea_fan_view(&v, &dtune, 1);
    cea_fan_init(&f);
    memset(&in, 0, sizeof in);
    in.running = 1;
    in.clt = val(100.0f);
    cea_fan_slow(&f, &v, &in);
    EQ(f.pin, 0);                                       /* hot is strictly above fanOnTemperature */
    in.clt = val(100.5f);
    cea_fan_slow(&f, &v, &in);
    EQ(f.pin, 1);
    in.clt = val(90.0f);
    cea_fan_slow(&f, &v, &in);
    EQ(f.pin, 1);                                       /* cold is strictly below fanOffTemperature: 90 keeps the state */
    in.clt = val(89.9f);
    cea_fan_slow(&f, &v, &in);
    EQ(f.pin, 0);
}

void test_act(void)
{
    base();
    ac_tests();
    fan_relay();
    fan_pwm();
    fan_modes();
    fuel_pump();
    alternator();
    tach_speedo_aux();
    gppwm();
    cel_mil();
    harley();
    ltit();
    vvt_adv();
    bench();
    defaults_and_views();
    fan2_view();
}
