/* test_tcu.c - transmission control: rusEFI's unit_tests/tests/test_tcu.cpp (the nine
 * "tcu" tests, which pass in rusEFI at 4185dc5 with these numbers), plus the pieces that
 * test does not reach: the generic 4-speed outputs, the GM 3-2 solenoid, the range
 * sensor and the shaft speed sensors. rusEFI's tests use an EngineTestHelper with
 * engine_type TCU_4R70W (fx_tcu_defaults_4r70w) and a mock clock; here the clock is
 * `now` and the sensors are the fields of ce_tcu_in. */
#include <string.h>
#include "t.h"
#include "ce_tcu.h"
#include "fx_tcu.h"
#include "ce_fmath.h"
#include "ce_sens.h"
#include "ce_engine.h"
#include "ce_p2_sens.h"

typedef struct rig {
    ce_tcu_tune tune;
    ce_tcu_cfg cfg;
    ce_tcu tcu;
    ce_tcu_in in;
} rig;

static void rig_init(rig *r)
{
    int i;

    fx_tcu_defaults_4r70w(&r->tune);
    fx_tcu_bind(&r->cfg, &r->tune);
    ce_tcu_init(&r->tcu);
    r->in.now_us = 1000000UL;       /* the mock clock does not start at 0 either */
    r->in.up_raw = 1;
    r->in.down_raw = 1;
    for (i = 0; i < CE_TCU_RANGE_INPUTS; i++) {
        r->in.range_raw[i] = 1;
        r->in.range_ohms[i] = 0.0f;
    }
    r->in.vss_ok = 0;  r->in.vss = 0.0f;
    r->in.tps_ok = 0;  r->in.tps = 0.0f;
    r->in.iss_ok = 0;  r->in.iss_rpm = 0.0f;
    r->in.rpm_ok = 0;  r->in.rpm = 0.0f;
    r->in.detected_ok = 0;  r->in.detected_gear = 0.0f;
    r->in.airflow = 0.0f;
}

static void upd(rig *r)
{
    ce_tcu_update(&r->tcu, &r->cfg, &r->in);
}

/* eth.moveTimeForwardAndInvokeEventsUs */
static void adv(rig *r, p_u32 us)
{
    r->in.now_us += us;
}

/* blipGearControllerPin: close the switch, update every ms for `time` us, release */
static void blip(rig *r, int *pin, p_u32 time)
{
    p_u32 i;

    upd(r);
    *pin = 0;                       /* closed: pinMode is PI_PULLUP, so low = pressed */
    upd(r);
    for (i = 0; i < time; i += 1000UL) {
        p_u32 step = time - i < 1000UL ? time - i : 1000UL;

        adv(r, step);
        upd(r);
    }
    *pin = 1;
    upd(r);
}

static void mix_state(const ce_tcu *t)
{
    int i;

    t_mix_u32((p_u32)(t->desired + 10));
    t_mix_u32((p_u32)(t->current_gear + 10));
    for (i = 0; i < CE_TCU_SOLENOIDS; i++)
        t_mix_u32((p_u32)t->sol[i]);
    t_mix_u32((p_u32)t->tcc_onoff);
    t_mix_u32((p_u32)ce_f2i(t->pc_duty * 10000.0f));
    t_mix_u32((p_u32)ce_f2i(t->s32_duty * 10000.0f));
    t_mix_u32((p_u32)t->pressure_duty);
    t_mix_u32((p_u32)ce_f2i(t->last_shift_time * 10000.0f));
    t_mix_u32((p_u32)t->is_shifting);
}

/* TEST(tcu, testButtonshift) */
static void test_buttonshift(void)
{
    rig r;

    rig_init(&r);
    r.tune.gear_mode = CE_TCU_GC_BUTTON;
    fx_tcu_bind(&r.cfg, &r.tune);

    EQ(r.tcu.desired, CE_GEAR_NEUTRAL);
    /* Press upshift button for 200ms */
    blip(&r, &r.in.up_raw, 200000UL);
    /* and now a bounce */
    adv(&r, 20);
    blip(&r, &r.in.up_raw, 20);
    EQ(r.tcu.desired, CE_GEAR_1);
    /* Wait 500ms; press upshift button for 200ms */
    adv(&r, 500000UL);
    blip(&r, &r.in.up_raw, 200000UL);
    EQ(r.tcu.desired, CE_GEAR_2);
    /* Wait 500ms; press upshift button for 1ms */
    adv(&r, 500000UL);
    blip(&r, &r.in.up_raw, 1000UL);
    EQ(r.tcu.desired, CE_GEAR_3);
    /* Wait 500ms; press upshift button for 3s */
    adv(&r, 500000UL);
    blip(&r, &r.in.up_raw, 3000000UL);
    EQ(r.tcu.desired, CE_GEAR_4);
    /* Wait 10ms. Because this is a different pin, the 500ms debounce timeout is not in
       play. Press downshift button for 200ms */
    adv(&r, 10000UL);
    blip(&r, &r.in.down_raw, 200000UL);
    EQ(r.tcu.desired, CE_GEAR_3);
    /* Wait 10ms. This shouldn't be long enough for the debounce to have reset, so the
       downshift won't trigger until ~490ms after pressing the button. */
    adv(&r, 10000UL);
    blip(&r, &r.in.down_raw, 1200000UL);
    EQ(r.tcu.desired, CE_GEAR_1);
    mix_state(&r.tcu);
}

/* TEST(tcu, testGenericGC) */
static void test_generic_gc(void)
{
    rig r;

    rig_init(&r);
    r.tune.gear_mode = CE_TCU_GC_GENERIC;
    fx_tcu_bind(&r.cfg, &r.tune);
    /* the range pins are off (pinMode is PI_PULLUP, so high = off) */
    EQ(r.tcu.desired, CE_GEAR_NEUTRAL);

    r.in.vss_ok = 1;  r.in.vss = 55.0f;
    r.in.rpm_ok = 1;  r.in.rpm = 2500.0f;
    r.in.tps_ok = 1;  r.in.tps = 15.0f;
    upd(&r);
    /* Make sure we stay in neutral with undefined range selector pins */
    EQ(r.tcu.desired, CE_GEAR_NEUTRAL);

    r.in.range_ohms[0] = 2000.0f;           /* RangeInput1 */
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);
    mix_state(&r.tcu);
}

/* the 4R70W range table against the analog level and the +/- pins */
static void test_range_selector(void)
{
    rig r;

    rig_init(&r);
    r.tune.gear_mode = CE_TCU_GC_GENERIC;
    fx_tcu_bind(&r.cfg, &r.tune);

    /* Reverse: 6072 ohm */
    r.in.range_ohms[0] = 6072.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_REVERSE);
    /* Neutral (3028) and Park (18500) both give neutral */
    r.in.range_ohms[0] = 3028.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_NEUTRAL);
    r.in.range_ohms[0] = 18500.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_NEUTRAL);
    /* M2 (864) and M1 (358) */
    r.in.range_ohms[0] = 864.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);
    r.in.range_ohms[0] = 358.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_1);
    /* a level between M2 and D picks the nearest */
    r.in.range_ohms[0] = 1000.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);

    /* manual: the + / - pins (pin 2 and 3 of the table, PI_PULLUP: low = on) move one
       gear, once per 500 ms, only after a pass in Manual (which the 4R70W has no range
       for: its Manual state needs the analog level 0 and pin 2 = 3, never matched) */
    r.in.range_ohms[0] = 0.0f;
    r.in.range_raw[1] = 0;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);       /* unchanged: lastRange is not Manual */
    mix_state(&r.tcu);
}

/* Manual range with the + and - pins (a table of our own: manual state and the two pins) */
static void test_manual_shift(void)
{
    rig r;
    int i, k;

    rig_init(&r);
    r.tune.gear_mode = CE_TCU_GC_GENERIC;
    /* all analog ranges off, two digital pins: pin 1 = +, pin 2 = - */
    for (i = 0; i <= CE_TCU_RANGES; i++)
        for (k = 0; k < CE_TCU_RANGE_INPUTS; k++)
            r.tune.range[i][k] = 3.0f;      /* never matches a pin */
    r.tune.range_adc[0] = 0;
    r.tune.range_pin[0] = 1;                        /* pin 0: the Manual2 switch */
    r.tune.range_mode[0] = CE_TCU_PI_PULLUP;
    r.tune.range[CE_SG_MANUAL][0] = 0.0f;
    r.tune.range[CE_SG_MANUAL_PLUS][0] = 0.0f;
    r.tune.range[CE_SG_MANUAL_MINUS][0] = 0.0f;
    r.tune.range[CE_SG_MANUAL2][0] = 1.0f;
    r.tune.range[CE_SG_MANUAL2][1] = 0.0f;
    r.tune.range[CE_SG_MANUAL2][2] = 0.0f;
    r.tune.range[CE_SG_MANUAL][1] = 0.0f;           /* + released */
    r.tune.range[CE_SG_MANUAL][2] = 0.0f;           /* - released */
    r.tune.range[CE_SG_MANUAL_PLUS][1] = 1.0f;
    r.tune.range[CE_SG_MANUAL_PLUS][2] = 0.0f;
    r.tune.range[CE_SG_MANUAL_MINUS][1] = 0.0f;
    r.tune.range[CE_SG_MANUAL_MINUS][2] = 1.0f;
    r.tune.range[CE_SG_MANUAL1][1] = 2.0f;
    r.tune.range[CE_SG_MANUAL1][2] = 2.0f;
    fx_tcu_bind(&r.cfg, &r.tune);

    /* MANUAL1 comes first in the loop order after MANUAL: but MANUAL (7) is before 10;
       with both pins released the state Manual matches, desired stays neutral */
    upd(&r);
    EQ(r.tcu.last_range, CE_SG_MANUAL);
    EQ(r.tcu.desired, CE_GEAR_NEUTRAL);
    /* the + pin low (pull-up: pressed): ManualPlus, but neutral has no next gear */
    adv(&r, 1000UL);
    r.in.range_raw[1] = 0;
    upd(&r);
    EQ(r.tcu.last_range, CE_SG_MANUAL_PLUS);
    EQ(r.tcu.desired, CE_GEAR_NEUTRAL);
    /* back to Manual, + again: neutral still (only 1..3 go up) */
    r.in.range_raw[1] = 1;
    adv(&r, 1000UL);
    upd(&r);
    EQ(r.tcu.last_range, CE_SG_MANUAL);

    /* get to gear 2 through Manual2, then pass through Manual */
    r.in.range_raw[0] = 0;
    adv(&r, 1000UL);
    upd(&r);
    EQ(r.tcu.last_range, CE_SG_MANUAL2);
    EQ(r.tcu.desired, CE_GEAR_2);
    r.in.range_raw[0] = 1;
    adv(&r, 1000UL);
    upd(&r);
    EQ(r.tcu.last_range, CE_SG_MANUAL);
    EQ(r.tcu.desired, CE_GEAR_2);
    /* + : 3 (the earlier neutral + press started the 500 ms limit: wait it out) */
    r.in.range_raw[1] = 0;
    adv(&r, 600000UL);
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_3);
    /* released, + again within 500 ms: no change */
    r.in.range_raw[1] = 1;
    adv(&r, 1000UL);
    upd(&r);
    EQ(r.tcu.last_range, CE_SG_MANUAL);
    r.in.range_raw[1] = 0;
    adv(&r, 100000UL);
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_3);
    /* released, + after 500 ms: 4 */
    r.in.range_raw[1] = 1;
    adv(&r, 1000UL);
    upd(&r);
    r.in.range_raw[1] = 0;
    adv(&r, 600000UL);
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_4);
    /* - after another 500 ms: 3 */
    r.in.range_raw[1] = 1;
    adv(&r, 1000UL);
    upd(&r);
    EQ(r.tcu.last_range, CE_SG_MANUAL);
    r.in.range_raw[2] = 0;
    adv(&r, 600000UL);
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_3);
    mix_state(&r.tcu);
}

/* the five automatic gear controller tests */
static void setup_auto_curves(rig *r)
{
    int i, k;

    for (i = 0; i < CE_TCU_WIDTH; i++) {
        r->tune.shift_tps_bins[i] = (p_u8)(i * 10);
        r->tune.shift_speed[CE_SS_12][i] = 20;
        r->tune.shift_speed[CE_SS_23][i] = 40;
        r->tune.shift_speed[CE_SS_34][i] = 60;
        r->tune.shift_speed[CE_SS_43][i] = 50;
        r->tune.shift_speed[CE_SS_32][i] = 30;
        r->tune.shift_speed[CE_SS_21][i] = 10;
    }
    k = 0;
    (void)k;
    r->tune.gear_mode = CE_TCU_GC_AUTO;
    fx_tcu_bind(&r->cfg, &r->tune);
}

static void test_auto_leaves_neutral(void)
{
    rig r;

    rig_init(&r);
    setup_auto_curves(&r);
    EQ(r.tcu.desired, CE_GEAR_NEUTRAL);
    /* no valid speed or throttle yet, but neutral is still left behind */
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_1);
}

static void test_auto_upshifts(void)
{
    rig r;

    rig_init(&r);
    setup_auto_curves(&r);
    r.in.tps_ok = 1;  r.in.tps = 25.0f;
    r.in.vss_ok = 1;  r.in.vss = 5.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_1);
    /* still below the 1-2 shift speed */
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_1);
    r.in.vss = 25.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);
    /* between the 2-1 and the 2-3 shift speeds, so it holds */
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);
    r.in.vss = 45.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_3);
    r.in.vss = 65.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_4);
    /* top gear, nothing above it */
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_4);
    mix_state(&r.tcu);
}

static void test_auto_downshifts(void)
{
    rig r;
    int i;

    rig_init(&r);
    setup_auto_curves(&r);
    r.in.tps_ok = 1;  r.in.tps = 25.0f;
    /* climb to top gear first */
    r.in.vss_ok = 1;  r.in.vss = 65.0f;
    for (i = 0; i < 4; i++)
        upd(&r);
    EQ(r.tcu.desired, CE_GEAR_4);
    r.in.vss = 45.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_3);
    r.in.vss = 25.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);
    r.in.vss = 5.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_1);
    /* bottom gear, nothing below it */
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_1);
    mix_state(&r.tcu);
}

static void test_auto_holds_without_sensors(void)
{
    rig r;

    rig_init(&r);
    setup_auto_curves(&r);
    r.in.tps_ok = 1;  r.in.tps = 25.0f;
    r.in.vss_ok = 1;  r.in.vss = 25.0f;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);
    /* speed way above the 2-3 shift point, but the sensor is no longer trustworthy */
    r.in.vss_ok = 0;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);
    r.in.vss_ok = 1;  r.in.vss = 100.0f;
    r.in.tps_ok = 0;
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_2);
}

/* shiftIsNotCompletedBeforeItStarts: nothing is shifting, nothing is reported */
static void test_shift_not_started(void)
{
    rig r;

    rig_init(&r);
    r.tune.gear_mode = CE_TCU_GC_BUTTON;
    fx_tcu_bind(&r.cfg, &r.tune);
    upd(&r);
    EQ(r.tcu.is_shifting, 0);
    CHECK(r.tcu.last_shift_time < 0.0001f);
}

/* shiftCompletesWhenTheTargetGearIsDetected. rusEFI starts the shift by
   measureShiftTime(GEAR_2) with gear 1 detected; here the shift to gear 1 starts when
   the automatic controller leaves neutral, with neutral detected. */
static void test_shift_detected(void)
{
    rig r;

    rig_init(&r);
    setup_auto_curves(&r);
    r.in.iss_ok = 1;  r.in.iss_rpm = 1500.0f;
    r.in.detected_ok = 1;  r.in.detected_gear = 0.0f;
    upd(&r);                           /* desired 1: the shift starts */
    EQ(r.tcu.is_shifting, 1);
    EQ(r.tcu.shifting_from, CE_GEAR_NEUTRAL);
    CHECK(r.tcu.last_shift_time < 0.0001f);

    adv(&r, 300000UL);
    upd(&r);                           /* still in the old gear */
    EQ(r.tcu.is_shifting, 1);
    CHECK(r.tcu.last_shift_time < 0.0001f);

    r.in.detected_gear = 1.0f;
    upd(&r);
    EQ(r.tcu.is_shifting, 0);
    NEAR(ce_f2i(r.tcu.last_shift_time * 1000.0f), 300, 10);   /* ASSERT_NEAR(0.3, ., 0.01) */

    /* the shift is only reported once */
    adv(&r, 100000UL);
    upd(&r);
    NEAR(ce_f2i(r.tcu.last_shift_time * 1000.0f), 300, 10);
    mix_state(&r.tcu);
}

/* shiftFallsBackToConfiguredTimeWithoutInputShaftSpeed */
static void test_shift_fallback(void)
{
    rig r;

    rig_init(&r);
    setup_auto_curves(&r);
    r.tune.shift_time_ms = 500.0f;
    fx_tcu_bind(&r.cfg, &r.tune);
    upd(&r);
    EQ(r.tcu.is_shifting, 1);
    adv(&r, 400000UL);
    upd(&r);
    EQ(r.tcu.is_shifting, 1);
    adv(&r, 200000UL);
    upd(&r);
    EQ(r.tcu.is_shifting, 0);
    /* ASSERT_FLOAT_EQ(0.5, ...): 500 * 0.001f, as rusEFI computes it */
    CHECK(r.tcu.last_shift_time > 0.4999f && r.tcu.last_shift_time < 0.5001f);
    EQ(ce_f2i(r.tcu.last_shift_time * 1000000.0f), 500000);
    /* the shift is only reported once (rusEFI's last assert) */
    adv(&r, 100000UL);
    upd(&r);
    EQ(r.tcu.is_shifting, 0);
    EQ(ce_f2i(r.tcu.last_shift_time * 1000000.0f), 500000);
}

/* cefi: the detected gear already equals the target when the shift starts (one now_us per
   update: a 0 us shift must still complete in the same update) */
static void test_shift_zero_time(void)
{
    rig r;
    ce_tcu_tune d;

    rig_init(&r);
    setup_auto_curves(&r);
    r.in.iss_ok = 1;  r.in.iss_rpm = 1500.0f;
    r.in.detected_ok = 1;  r.in.detected_gear = 1.0f;
    upd(&r);                           /* neutral -> 1, detected 1 */
    EQ(r.tcu.is_shifting, 0);
    CHECK(r.tcu.last_shift_time > 0.0f);
    /* the same ECU starting with detected gear 4 at speed: steps to 4 and ends not shifting */
    rig_init(&r);
    setup_auto_curves(&r);
    r.in.tps_ok = 1;  r.in.tps = 25.0f;
    r.in.vss_ok = 1;  r.in.vss = 100.0f;
    r.in.iss_ok = 1;  r.in.iss_rpm = 1500.0f;
    r.in.detected_ok = 1;  r.in.detected_gear = 4.0f;
    upd(&r);
    upd(&r);
    upd(&r);
    upd(&r);
    EQ(r.tcu.desired, CE_GEAR_4);
    EQ(r.tcu.is_shifting, 0);
    /* rusEFI's defaults that are not zero (default_base_engine.cpp:588-589 and the OSS pair) */
    fx_tcu_defaults(&d);
    EQ(d.iss_teeth, 1);
    EQ(d.iss_filter, 2);
    EQ(d.oss_teeth, 1);
    EQ(d.oss_filter, 3);
}

/* the generic 4-speed controller: line pressure per gear and per shift, TCC, solenoids */
static void test_generic4(void)
{
    rig r;

    rig_init(&r);
    r.tune.gear_mode = CE_TCU_GC_BUTTON;
    fx_tcu_bind(&r.cfg, &r.tune);
    r.in.airflow = 100.0f;              /* x 0.2 = 20 on the pc bins (10..22: 83 % of the way) */

    /* neutral: pc N at 100 kg/h: 40 + (35 - 40) * 0.8333 = 35.83 -> 35 */
    upd(&r);
    EQ(r.tcu.pressure_duty, 35);
    EQ(r.tcu.sol[0], 1);                /* Neutral column: 1, 0 */
    EQ(r.tcu.sol[1], 0);
    NEAR(ce_f2i(r.tcu.pc_duty * 1000.0f), 350, 1);

    /* the pc table lookups against rusEFI's interpolate2d on the same bytes (x 0.2 for the
       bins; checked with a scratch program that compiles rusEFI's interpolation.h:
       100 -> 35.833332, 111.1 -> 34.950001, 300 -> 30, 0 and 1000 and 5000 -> 40 and 10) */
    r.in.airflow = 111.1f;
    upd(&r);
    EQ(r.tcu.pressure_duty, 34);
    r.in.airflow = 300.0f;
    upd(&r);
    EQ(r.tcu.pressure_duty, 30);
    r.in.airflow = 0.0f;
    upd(&r);
    EQ(r.tcu.pressure_duty, 40);
    r.in.airflow = 5000.0f;
    upd(&r);
    EQ(r.tcu.pressure_duty, 10);
    r.in.airflow = 100.0f;
    upd(&r);

    /* upshift to 1: a shift N->1 (no per-shift table for it): steady gear 1 table */
    adv(&r, 600000UL);
    blip(&r, &r.in.up_raw, 2000UL);
    EQ(r.tcu.desired, CE_GEAR_1);
    EQ(r.tcu.current_gear, CE_GEAR_1);
    EQ(r.tcu.is_shifting, 1);           /* no ISS: ends after tcu_shiftTime (600 ms) */
    adv(&r, 700000UL);
    upd(&r);
    EQ(r.tcu.is_shifting, 0);
    NEAR(ce_f2i(r.tcu.last_shift_time * 1000.0f), 600, 1);

    /* 1 -> 2: line pressure from the 1-2 table while shifting: 80 -> 60 at 83 %: 63.3 */
    adv(&r, 600000UL);
    blip(&r, &r.in.up_raw, 2000UL);
    EQ(r.tcu.current_gear, CE_GEAR_2);
    EQ(r.tcu.is_shifting, 1);
    EQ(r.tcu.shifting_from, CE_GEAR_1);
    EQ(r.tcu.pressure_duty, 63);
    EQ(r.tcu.sol[0], 0);
    EQ(r.tcu.sol[1], 0);
    mix_state(&r.tcu);
}

static void test_tcc(void)
{
    rig r;

    rig_init(&r);
    r.tune.gear_mode = CE_TCU_GC_AUTO;
    fx_tcu_bind(&r.cfg, &r.tune);
    r.in.tps_ok = 1;  r.in.vss_ok = 1;
    r.in.tps = 22.0f;                    /* on a bin: lock 45, unlock 35 */
    r.in.vss = 100.0f;
    /* climb to gear 4 (auto controller: one gear per update); a shift ends 600 ms later */
    {
        int i;

        for (i = 0; i < 4; i++) {
            upd(&r);
            adv(&r, 700000UL);
        }
    }
    upd(&r);
    EQ(r.tcu.current_gear, CE_GEAR_4);
    EQ(r.tcu.is_shifting, 0);
    EQ(r.tcu.tcc_onoff, 1);              /* 100 km/h > lock speed 45 */
    EQ(r.tcu.tc_duty, 100);
    /* between unlock and lock: unchanged */
    r.in.vss = 40.0f;
    r.in.tps = 22.0f;
    upd(&r);
    EQ(r.tcu.tcc_onoff, 1);
    EQ(r.tcu.tc_duty, 100);
    /* below the unlock speed rusEFI sets the solenoid on again (its code, kept) */
    r.in.vss = 30.0f;
    upd(&r);
    EQ(r.tcu.tc_duty, 0);
    EQ(r.tcu.tcc_onoff, 1);
    /* the lock speed at tps 50 is 65.45 -> 65 (rusEFI's interpolate2d, scratch program) */
    r.in.tps = 50.0f;
    r.in.vss = 64.9f;
    upd(&r);
    EQ(r.tcu.tc_duty, 0);
    r.in.vss = 65.2f;
    upd(&r);
    EQ(r.tcu.tc_duty, 100);
    r.in.vss = 5.0f;
    r.in.tps = 22.0f;
    /* out of gear 4 it goes off */
    r.in.vss = 5.0f;
    upd(&r);
    upd(&r);
    CHECK(r.tcu.current_gear != CE_GEAR_4);
    EQ(r.tcu.tcc_onoff, 0);
    mix_state(&r.tcu);
}

static void test_gm4l6x(void)
{
    rig r;
    int i;

    rig_init(&r);
    r.tune.gear_mode = CE_TCU_GC_AUTO;
    r.tune.trans_mode = CE_TCU_TC_GM4L6X;
    setup_auto_curves(&r);
    for (i = 0; i < 8; i++) {
        r.tune.s32_bins[i] = (p_u8)(10 * (i + 1));
        r.tune.s32_vals[i] = (p_u8)(10 * (i + 1));
    }
    fx_tcu_bind(&r.cfg, &r.tune);
    r.in.tps_ok = 1;  r.in.tps = 25.0f;
    r.in.vss_ok = 1;  r.in.vss = 65.0f;
    for (i = 0; i < 4; i++) {
        upd(&r);
        adv(&r, 700000UL);
    }
    upd(&r);
    EQ(r.tcu.current_gear, CE_GEAR_4);
    EQ(r.tcu.is_shifting, 0);
    CHECK(r.tcu.s32_duty < 0.0001f);
    /* 4 -> 3 -> 2 (a 3-2 shift): the 3-2 solenoid follows the speed table at 25 km/h */
    r.in.vss = 45.0f;
    upd(&r);
    EQ(r.tcu.current_gear, CE_GEAR_3);
    adv(&r, 700000UL);
    upd(&r);
    r.in.vss = 25.0f;
    upd(&r);
    EQ(r.tcu.current_gear, CE_GEAR_2);
    EQ(r.tcu.shifting_from, CE_GEAR_3);
    EQ(r.tcu.is_shifting, 1);
    EQ(ce_f2i(r.tcu.s32_duty * 1000.0f), 250);     /* 25 % at 25 km/h */
    adv(&r, 700000UL);
    upd(&r);
    EQ(r.tcu.is_shifting, 0);
    CHECK(r.tcu.s32_duty < 0.0001f);
    mix_state(&r.tcu);
}

static void test_modes(void)
{
    rig r;

    rig_init(&r);
    /* disabled: nothing happens, no controller starts */
    r.tune.enabled = 0;
    fx_tcu_bind(&r.cfg, &r.tune);
    upd(&r);
    EQ(r.tcu.gc_mode, -1);
    r.tune.enabled = 1;
    r.tune.gear_mode = CE_TCU_GC_NONE;
    fx_tcu_bind(&r.cfg, &r.tune);
    upd(&r);
    EQ(r.tcu.gc_mode, -1);
    /* rusEFI's null-pointer mode 2 runs the automatic controller; 4 does nothing */
    r.tune.gear_mode = 4;
    fx_tcu_bind(&r.cfg, &r.tune);
    upd(&r);
    EQ(r.tcu.gc_mode, -1);
    r.tune.gear_mode = CE_TCU_GC_AUTO;
    r.tune.trans_mode = CE_TCU_TC_SIMPLE;
    fx_tcu_bind(&r.cfg, &r.tune);
    upd(&r);
    EQ(r.tcu.gc_mode, CE_TCU_GC_AUTO);
    EQ(r.tcu.tc_mode, CE_TCU_TC_SIMPLE);
    EQ(r.tcu.desired, CE_GEAR_1);
    EQ(r.tcu.pins_dirty, 3);
    /* the simple controller: solenoids from the table, the others untouched */
    EQ(r.tcu.sol[0], 1);
    EQ(r.tcu.pressure_duty, 0);
    /* no transmission controller */
    r.tune.trans_mode = CE_TCU_TC_NONE;
    fx_tcu_bind(&r.cfg, &r.tune);
    upd(&r);
    EQ(r.tcu.tc_mode, 0);
    EQ(r.tcu.desired_gear, CE_GEAR_1);
    /* gauges */
    r.tune.trans_mode = CE_TCU_TC_GENERIC4;
    fx_tcu_bind(&r.cfg, &r.tune);
    r.in.iss_ok = 1;  r.in.iss_rpm = 1000.0f;
    r.in.rpm_ok = 1;  r.in.rpm = 2500.0f;
    upd(&r);
    EQ(ce_f2i(r.tcu.tc_ratio * 100.0f), 250);
    EQ(r.tcu.gauge_gear, CE_GEAR_1);
}

static void test_range_ohms(void)
{
    rig r;
    float o;

    rig_init(&r);
    r.tune.range_bias_ohm = 1000.0f;
    fx_tcu_bind(&r.cfg, &r.tune);
    EQ(ce_tcu_range_ohms(&r.cfg, 0.04f, &o), 0);        /* short */
    EQ(ce_tcu_range_ohms(&r.cfg, 4.95f, &o), 0);        /* open */
    EQ(ce_tcu_range_ohms(&r.cfg, 2.5f, &o), 1);         /* half supply: the bias value */
    EQ(ce_f2i(o), 1000);
    EQ(ce_tcu_range_ohms(&r.cfg, 1.0f, &o), 1);         /* 1000 / (5 / 1 - 1) = 250 */
    EQ(ce_f2i(o), 250);
    r.tune.range_pulldown = 1;
    fx_tcu_bind(&r.cfg, &r.tune);
    EQ(ce_tcu_range_ohms(&r.cfg, 4.0f, &o), 1);         /* inverted: as 1 V */
    EQ(ce_f2i(o), 250);
    t_mix_u32((p_u32)ce_f2i(o * 1000.0f));
}

/* ---- the shaft speed sensors: the sensor layer's FrequencySensor and the shaft converters (the sensors area runs them from the tune's
   tcuInputSpeedSensor* fields). These are port-tcu's shaft tests on that implementation: rusEFI's numbers (a scratch program with its
   Biquad and tanf_taylor) and sensor/test_frequency_sensor.cpp. */
typedef struct shrig {
    ce_sreg reg;
    ce_freqsens f;
    ce_cv_shaft cv;
} shrig;

static void sh_cfg(shrig *s, int teeth, int recip)
{
    if (recip < 3 || recip > 200)               /* ce_sensp.c: filter_recip(&recip, 3, 200) */
        recip = 3;
    ce_sreg_init(&s->reg);
    ce_cv_inshaft_init(&s->cv);
    s->cv.teeth = (float)teeth;
    ce_freqsens_init(&s->f, CE_ST_InputShaftSpeed, 500000UL);
    (void)ce_freqsens_start(&s->f, &s->reg, &s->cv.base, 1.0f / (float)recip);
}

static int sh_rpm(shrig *s, p_u32 now, float *rpm)
{
    ce_sres r;

    ce_sreg_time(&s->reg, now);
    r = ce_sensor_get(&s->reg, CE_ST_InputShaftSpeed);
    *rpm = r.ok ? r.v : 0.0f;
    return r.ok ? 1 : 0;
}

static void test_shaft(void)
{
    static shrig s;
    float rpm;
    p_u32 now = 5000UL;
    int i;

    sh_cfg(&s, 20, 3);                                   /* 20 teeth, filter 1/3 */
    EQ(sh_rpm(&s, now, &rpm), 0);                        /* no edge yet */
    /* 1 kHz edges: 1000 Hz * 60 / 20 teeth = 3000 rpm */
    for (i = 0; i < 200; i++) {
        now += 1000UL;
        ce_freqsens_edge(&s.f, now);
    }
    EQ(sh_rpm(&s, now, &rpm), 1);
    NEAR(ce_f2i(rpm), 3000, 15);
    NEAR(ce_f2i(rpm * 10000.0f), 29999995L, 20);        /* rusEFI's Biquad */
    t_mix_u32((p_u32)ce_f2i(rpm * 100.0f));
    /* no edge for 500 ms: invalid */
    EQ(sh_rpm(&s, now + 400000UL, &rpm), 1);
    EQ(sh_rpm(&s, now + 600000UL, &rpm), 0);
    /* no teeth set: invalid */
    sh_cfg(&s, 0, 3);
    for (i = 0; i < 10; i++) {
        now += 1000UL;
        ce_freqsens_edge(&s.f, now);
    }
    EQ(sh_rpm(&s, now, &rpm), 0);
    /* a filter of 200 (slow) has not settled after 100 edges at 100 Hz */
    sh_cfg(&s, 1, 200);
    for (i = 0; i < 100; i++) {
        now += 10000UL;
        ce_freqsens_edge(&s.f, now);
    }
    EQ(sh_rpm(&s, now, &rpm), 1);
    NEAR(ce_f2i(rpm * 10000.0f), 50950630L, 4);
    EQ(s.f.events, 100UL);
    /* a bad parameter (2 gives 3) */
    sh_cfg(&s, 1, 2);
    for (i = 0; i < 100; i++) {
        now += 10000UL;
        ce_freqsens_edge(&s.f, now);
    }
    EQ(sh_rpm(&s, now, &rpm), 1);
    NEAR(ce_f2i(rpm), 6000, 30);                         /* 100 Hz * 60 / 1 tooth */
    t_mix_u32((p_u32)ce_f2i(rpm * 100.0f));
}

/* sensor/test_frequency_sensor.cpp: 10 Hz edges, filter 0.1 (reciprocal 10), identity converter (60 teeth: rpm = Hz) */
static void test_shaft_frequency(void)
{
    static shrig s;
    float rpm;
    p_u32 now = 0UL;
    int i;

    sh_cfg(&s, 60, 10);
    EQ(sh_rpm(&s, now, &rpm), 0);                        /* not valid before any edge */
    for (i = 0; i < 1000; i++) {
        now += 100000UL;
        ce_freqsens_edge(&s.f, now);
    }
    EQ(sh_rpm(&s, now, &rpm), 1);
    NEAR(ce_f2i(rpm * 1000.0f), 10000, 1);               /* EXPECT_NEAR(10, ., 1e-3) */
    sh_cfg(&s, 60, 0);                                   /* testZeroFilterParameter: 0 is clamped */
    for (i = 0; i < 10000; i++) {
        now += 100000UL;
        ce_freqsens_edge(&s.f, now);
    }
    EQ(sh_rpm(&s, now, &rpm), 1);
    NEAR(ce_f2i(rpm * 100.0f), 1000, 1);
    EQ(s.f.events, 10000UL);
    t_mix_u32((p_u32)ce_f2i(rpm * 100.0f));
}

/* the tune's fields reach the sensor layer: a pin turns a shaft sensor on, teeth and filter are the tune's */
static ce_cfg tcfg, tcfg2;

static void test_tune_fields(void)
{
    ce_scfg s;
    ce_tcu_tune d;
    ce_tcu_cfg v;
    ce_cfg *c = &tcfg;

    ce_cfg_defaults(c);
    ce_p2_sens_scfg(c, &s);
    EQ(s.iss_enabled, 0);
    EQ(s.oss_enabled, 0);
    EQ(s.iss_teeth, 1);
    EQ(s.iss_filter_recip, 2);
    EQ(s.oss_teeth, 1);
    EQ(s.oss_filter_recip, 3);
    c->tcuInputSpeedSensorPin = 5;
    c->tcuInputSpeedSensorTeeth = 20;
    c->issFilterReciprocal = 7;
    c->outputShaftSpeedSensorPin = 6;
    c->outputShaftSpeedSensorTeeth = 30;
    c->ossFilterReciprocal = 9;
    ce_p2_sens_scfg(c, &s);
    EQ(s.iss_enabled, 1);
    EQ(s.iss_teeth, 20);
    EQ(s.iss_filter_recip, 7);
    EQ(s.oss_enabled, 1);
    EQ(s.oss_teeth, 30);
    EQ(s.oss_filter_recip, 9);

    /* the tune's defaults are the old flat defaults, byte for byte, and its 4R70W preset is the old preset */
    ce_cfg_defaults(&tcfg);
    tcfg2 = tcfg;
    fx_tcu_defaults(&d);
    fx_tcu_sync(&tcfg2, &d);
    CHECK(memcmp(&tcfg, &tcfg2, sizeof tcfg) == 0);
    ce_tcu_preset_4r70w(&tcfg);
    fx_tcu_defaults_4r70w(&d);
    fx_tcu_sync(&tcfg2, &d);
    CHECK(memcmp(&tcfg, &tcfg2, sizeof tcfg) == 0);
    /* the view reads the tune in place */
    ce_tcu_view(&v, &tcfg);
    CHECK(v.sol_table == tcfg.tcuSolenoidTable);
    CHECK(v.pc_vals[CE_PC_43] == tcfg.tcu_pcVals43);
    CHECK(v.range[CE_SG_DRIVE] == tcfg.tcu_rangeD);
    CHECK(v.shift_speed[CE_SS_43] == tcfg.tcu_shiftSpeed43);
    EQ(v.enabled, 1);
    EQ(v.gear_mode, CE_TCU_GC_GENERIC);
    EQ(v.trans_mode, CE_TCU_TC_GENERIC4);
}

/* the engine's 20 Hz step: nothing runs while tcuEnabled is off, it runs every 50 ms when on, and the channels show it */
static ce_engine teng;
static ce_tcu_rt trt;
static unsigned char tochb[CE_OCH_SIZE];

static void test_engine_step(void)
{
    p_u32 ms;
    int steps = 0;

    ce_cfg_defaults(&tcfg);
    ce_engine_init(&teng, &tcfg);
    ce_tcu_rt_init(&trt);
    teng.tcu = &trt;
    for (ms = 0; ms < 1000u; ms++)
        ce_tcu_step(&trt, &teng, ms);
    EQ((long)trt.updates, 0);                            /* not enabled */
    ce_tcu_preset_4r70w(&tcfg);
    for (ms = 1000; ms < 2000u; ms++) {
        ce_tcu_step(&trt, &teng, ms);
        steps = (int)trt.updates;
    }
    EQ(steps, 20);                                       /* 20 Hz */
    memset(tochb, 0, sizeof tochb);
    ce_p2_tcu_och(&teng, tochb);
    EQ(tochb[1603], (unsigned char)(unsigned)(trt.t.desired_gear & 0xFF));
    t_mix_u32((p_u32)trt.updates);
}

void test_tcu(void)
{
    test_buttonshift();
    test_generic_gc();
    test_range_selector();
    test_manual_shift();
    test_auto_leaves_neutral();
    test_auto_upshifts();
    test_auto_downshifts();
    test_auto_holds_without_sensors();
    test_shift_not_started();
    test_shift_detected();
    test_shift_fallback();
    test_shift_zero_time();
    test_generic4();
    test_tcc();
    test_gm4l6x();
    test_modes();
    test_range_ohms();
    test_shaft();
    test_shaft_frequency();
    test_tune_fields();
    test_engine_step();
}
