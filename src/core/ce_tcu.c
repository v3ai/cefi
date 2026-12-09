/* ce_tcu.c - transmission control (universal C), see ce_tcu.h.
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/tcu/tcu.cpp               TransmissionControllerBase
 *   firmware/controllers/tcu/simple_tcu.cpp        SimpleTransmissionController
 *   firmware/controllers/tcu/tc_4.cpp              Generic4TransmissionController,
 *                                                  configureTcu4R70W
 *   firmware/controllers/tcu/tc_4l6x.cpp           Gm4l6xTransmissionController
 *   firmware/controllers/tcu/gear_controller.cpp   GearControllerBase, initGearController
 *   firmware/controllers/tcu/gc_auto.cpp           AutomaticGearController
 *   firmware/controllers/tcu/gc_generic.cpp        GenericGearController
 *   firmware/controllers/tcu/buttonshift.cpp       ButtonShiftController
 *   firmware/controllers/tcu/tcu_controller.txt    the output channels
 *   firmware/controllers/engine_controller.cpp     the polling of the gear controller
 *   firmware/hw_layer/debounce.cpp                 ButtonDebounce
 *   firmware/init/sensor/init_range.cpp, controllers/sensors/converters/resistance_func.cpp
 *   firmware/init/sensor/init_{input,output}_shaft_speed_sensor.cpp,
 *   controllers/sensors/frequency_sensor.cpp, converters/{input,output}_shaft_speed_converter.h,
 *   util/math/biquad.cpp, libfirmware/util/src/rusefi_math.cpp (tanf_taylor)
 *   libfirmware/util/include/rusefi/interpolation.h (getBin, interpolate2d),
 *   libfirmware/util/src/timer.cpp (Timer)
 *
 * The classes became one state struct (ce_tcu): rusEFI keeps one file-scope instance
 * per controller, which cefi collapses (a controller mode change starts the new one
 * from neutral, as its first use does in rusEFI). Deviations from rusEFI are marked
 * "cefi:". */
#include "ce_tcu.h"
#include "ce_math.h"
#include "ce_fmath.h"

#define PI_F 3.14159265358979323846f

/* ================================================================ helpers */

static p_bool feq(float a, float b)       /* a == b, as -Wfloat-equal allows it */
{
    return (a <= b && a >= b) ? P_TRUE : P_FALSE;
}

/* ---- Timer (timer.cpp): a new one is "long ago" */
static void tm_reset(ce_tcu_timer *t, p_u32 now)
{
    t->last = now;
    t->set = 1;
}

static void tm_init(ce_tcu_timer *t)
{
    t->last = 0;
    t->set = 0;
}

static p_u32 tm_elapsed(const ce_tcu_timer *t, p_u32 now)
{
    if (!t->set)
        return 0xFFFFFFFFUL;
    return ce_time_since(now, t->last);
}

/* hasElapsedUs: strictly more than us microseconds since the reset */
static p_bool tm_has_elapsed_us(const ce_tcu_timer *t, p_u32 now, p_u32 us)
{
    if (us == 0u)
        return P_TRUE;
    if (!t->set)
        return P_TRUE;
    return tm_elapsed(t, now) > us ? P_TRUE : P_FALSE;
}

static p_bool tm_has_elapsed_ms_f(const ce_tcu_timer *t, p_u32 now, float ms)
{
    return tm_has_elapsed_us(t, now, ce_f2u(ms * 1000.0f));
}

/* cefi: rusEFI's timer is 64-bit; ours wraps every 71 minutes, so a timer nobody
   asked for a while would look recent again. Called every update: after 17 minutes
   a timer is forgotten, which reads "long ago" just the same. */
static void tm_age(ce_tcu_timer *t, p_u32 now)
{
    if (t->set && ce_time_since(now, t->last) > 0x40000000UL)
        t->set = 0;
}

/* ---- interpolate2d over a table kept as bytes (interpolation.h getBin, linterp).
   `div` is the scaled_channel divisor of the bins (value = stored * div), 1 for plain
   bytes: rusEFI converts the input to the stored units (value * (1 / div)) first. */
static float interp8(float x, const p_u8 *bins, int div, const p_u8 *vals, int n)
{
    int idx;
    float frac, low, high;

    if (div != 1)
        x = x * (1.0f / (float)div);
    if (ce_fisnan(x) || x <= (float)bins[0]) {
        idx = 0;
        frac = 0.0f;
    } else if (x >= (float)bins[n - 1]) {
        idx = n - 2;
        frac = 1.0f;
    } else {
        for (idx = 0; idx < n - 1; idx++) {
            if ((float)bins[idx + 1] > x)
                break;
        }
        low = (float)bins[idx];
        high = (float)bins[idx + 1];
        frac = (x - low) / (high - low);
    }
    low = (float)vals[idx];
    high = (float)vals[idx + 1];
    return high * frac + low * (1.0f - frac);
}

/* ================================================================ defaults */

void ce_tcu_defaults(ce_tcu_tune *t)
{
    unsigned i, k;
    unsigned char *p = (unsigned char *)t;

    for (i = 0; i < (unsigned)sizeof(*t); i++)
        p[i] = 0;
    /* the floats explicitly (all-zero bytes are 0.0f on IEEE hardware only) */
    t->range_bias_ohm = 0.0f;
    t->shift_time_ms = 0.0f;
    for (i = 0; i <= CE_TCU_RANGES; i++) {
        for (k = 0; k < CE_TCU_RANGE_INPUTS; k++)
            t->range[i][k] = 0.0f;
    }
    /* default_base_engine.cpp:588-589 (tcuInputSpeedSensorTeeth, issFilterReciprocal) and
       the output shaft pair next to them */
    t->iss_teeth = 1;
    t->iss_filter = 2;
    t->oss_filter = 3;
    t->oss_teeth = 1;
}

static void set8(p_u8 *d, int a, int b, int c, int dd, int e, int f, int g, int h)
{
    d[0] = (p_u8)a; d[1] = (p_u8)b; d[2] = (p_u8)c; d[3] = (p_u8)dd;
    d[4] = (p_u8)e; d[5] = (p_u8)f; d[6] = (p_u8)g; d[7] = (p_u8)h;
}

static void set_range(ce_tcu_tune *t, int r, float a, float b, float c)
{
    t->range[r][0] = a;
    t->range[r][1] = b;
    t->range[r][2] = c;
}

static void set_sol(ce_tcu_tune *t, int col, int s0, int s1)
{
    t->sol_table[0 * CE_TCU_GEARS + col] = (p_u8)s0;
    t->sol_table[1 * CE_TCU_GEARS + col] = (p_u8)s1;
}

void ce_tcu_defaults_4r70w(ce_tcu_tune *t)
{
    ce_tcu_defaults(t);
    /* TCU Software Config */
    t->enabled = 1;
    t->gear_mode = CE_TCU_GC_GENERIC;
    t->trans_mode = CE_TCU_TC_GENERIC4;
    /* TCU Inputs. cefi: pin ids 1.. instead of rusEFI's Proteus pins (E14, E13, C6,
       E15, B8, E1, B6, B5), and 4 for EFI_ADC_4 */
    t->up_pin = 1;   t->up_mode = CE_TCU_PI_PULLUP;     /* Gpio::E14 */
    t->down_pin = 2; t->down_mode = CE_TCU_PI_PULLUP;   /* Gpio::E13 */
    t->range_bias_ohm = 1753.0f;
    t->range_adc[0] = 4;                                /* EFI_ADC_4 */
    t->range_pin[1] = 3; t->range_mode[1] = CE_TCU_PI_PULLUP;   /* Gpio::C6 */
    t->range_pin[2] = 4; t->range_mode[2] = CE_TCU_PI_PULLUP;   /* Gpio::E15 */
    /* Range voltages/digital states */
    set_range(t, CE_SG_REVERSE, 6072.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_PARK, 18500.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_NEUTRAL, 3028.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_DRIVE, 1645.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_MANUAL2, 864.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_MANUAL1, 358.0f, 0.0f, 0.0f);
    set_range(t, CE_SG_MANUAL_PLUS, 0.0f, 1.0f, 0.0f);
    set_range(t, CE_SG_MANUAL_MINUS, 0.0f, 0.0f, 1.0f);
    /* Disable these states */
    t->range[CE_SG_MANUAL][1] = 3.0f;
    t->range[CE_SG_MANUAL3][1] = 3.0f;
    t->range[CE_SG_LOW][1] = 3.0f;

    /* TCU Outputs */
    t->tcc_onoff_pin = 5;                               /* Gpio::B8 */
    t->pc_pin = 6;                                      /* Gpio::E1 */
    t->pc_freq = 240;
    t->solenoid[0] = 7;                                 /* Gpio::B6 */
    t->solenoid[1] = 8;                                 /* Gpio::B5 */
    /* tcuSolenoidTable[solenoid][gear + 1] (the rest of it stays 0) */
    set_sol(t, 0, 1, 0);        /* Reverse */
    set_sol(t, 1, 1, 0);        /* Neutral */
    set_sol(t, 2, 1, 0);        /* 1 */
    set_sol(t, 3, 0, 0);        /* 2 */
    set_sol(t, 4, 0, 1);        /* 3 */
    set_sol(t, 5, 1, 1);        /* 4 */

    /* Pressure Control: the bins are stored /5 */
    set8(t->pc_bins, 50 / 5, 110 / 5, 220 / 5, 350 / 5, 500 / 5, 750 / 5, 900 / 5, 1000 / 5);
    set8(t->pc_vals[CE_PC_R], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_N], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_1], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_2], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_3], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_4], 40, 35, 30, 30, 30, 25, 10, 10);
    set8(t->pc_vals[CE_PC_12], 80, 60, 50, 44, 40, 20, 10, 10);
    set8(t->pc_vals[CE_PC_23], 45, 40, 35, 30, 35, 15, 10, 10);
    set8(t->pc_vals[CE_PC_34], 35, 32, 30, 38, 25, 15, 10, 10);
    set8(t->pc_vals[CE_PC_21], 60, 55, 50, 45, 40, 35, 30, 30);
    set8(t->pc_vals[CE_PC_32], 60, 55, 50, 45, 40, 35, 30, 30);
    set8(t->pc_vals[CE_PC_43], 60, 55, 50, 45, 40, 35, 30, 30);

    /* TCC Control */
    set8(t->tcc_tps_bins, 11, 22, 33, 44, 55, 66, 77, 88);
    set8(t->tcc_lock, 40, 45, 52, 60, 70, 83, 97, 115);
    set8(t->tcc_unlock, 30, 35, 41, 49, 53, 67, 78, 93);

    /* Shift Config */
    t->shift_time_ms = 600.0f;
    set8(t->shift_tps_bins, 11, 22, 33, 44, 55, 67, 76, 88);
    set8(t->shift_speed[CE_SS_12], 10, 12, 16, 23, 28, 32, 38, 42);
    set8(t->shift_speed[CE_SS_23], 20, 25, 31, 37, 45, 55, 63, 72);
    set8(t->shift_speed[CE_SS_34], 35, 40, 47, 55, 65, 78, 92, 110);
    set8(t->shift_speed[CE_SS_21], 5, 7, 11, 17, 20, 23, 26, 32);
    set8(t->shift_speed[CE_SS_32], 10, 13, 21, 30, 35, 45, 50, 55);
    set8(t->shift_speed[CE_SS_43], 25, 30, 36, 44, 48, 62, 73, 88);
}

void ce_tcu_bind(ce_tcu_cfg *c, const ce_tcu_tune *t)
{
    int i;

    c->enabled = t->enabled;
    c->gear_mode = t->gear_mode;
    c->trans_mode = t->trans_mode;
    c->up_pin = t->up_pin;
    c->up_mode = t->up_mode;
    c->down_pin = t->down_pin;
    c->down_mode = t->down_mode;
    for (i = 0; i < CE_TCU_RANGE_INPUTS; i++) {
        c->range_pin[i] = t->range_pin[i];
        c->range_mode[i] = t->range_mode[i];
        c->range_adc[i] = t->range_adc[i];
    }
    c->range_bias_ohm = t->range_bias_ohm;
    c->range_pulldown = t->range_pulldown;
    c->iss_teeth = t->iss_teeth;
    c->iss_filter = t->iss_filter;
    c->oss_teeth = t->oss_teeth;
    c->oss_filter = t->oss_filter;
    c->shift_time_ms = t->shift_time_ms;
    c->sol_table = t->sol_table;
    c->pc_bins = t->pc_bins;
    for (i = 0; i < 12; i++)
        c->pc_vals[i] = t->pc_vals[i];
    c->tcc_tps_bins = t->tcc_tps_bins;
    c->tcc_lock = t->tcc_lock;
    c->tcc_unlock = t->tcc_unlock;
    c->s32_bins = t->s32_bins;
    c->s32_vals = t->s32_vals;
    c->shift_tps_bins = t->shift_tps_bins;
    for (i = 0; i < 6; i++)
        c->shift_speed[i] = t->shift_speed[i];
    c->range[0] = 0;
    for (i = 1; i <= CE_TCU_RANGES; i++)
        c->range[i] = t->range[i];
}

/* ================================================================ state */

void ce_tcu_init(ce_tcu *t)
{
    unsigned char *p = (unsigned char *)t;
    unsigned i;

    for (i = 0; i < (unsigned)sizeof(*t); i++)
        p[i] = 0;
    t->gc_mode = -1;
    t->tc_mode = -1;
    t->desired = CE_GEAR_NEUTRAL;
    t->current_gear = CE_GEAR_NEUTRAL;
    t->shifting_from = CE_GEAR_NEUTRAL;
    t->tc_ratio = 0.0f;
    t->last_shift_time = 0.0f;
    t->pc_duty = 0.0f;
    t->tcc_pwm_duty = 0.0f;
    t->s32_duty = 0.0f;
    tm_init(&t->range_timer);
    tm_init(&t->shift_timer);
    tm_init(&t->up.last);
    tm_init(&t->down.last);
}

/* ================================================================ transmission */

/* TransmissionControllerBase::postState */
static void tc_post_state(ce_tcu *t, const ce_tcu_in *in)
{
    if (in->iss_ok && in->rpm_ok && in->iss_rpm > 0.0f)   /* cefi: no divide by zero */
        t->tc_ratio = in->rpm / in->iss_rpm;
    t->gauge_gear = t->current_gear;
}

/* measureShiftTime: mark the start of the shift */
static void tc_measure_shift(ce_tcu *t, const ce_tcu_in *in, int gear)
{
    t->shift_timing = 1;
    tm_reset(&t->shift_timer, in->now_us);
    t->shift_timing_gear = gear;
}

/* isShiftCompleted: seconds the shift took, or 0 while it is not completed */
static float tc_shift_completed(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in)
{
    /* If gear detection is set up and the gear we are trying to shift into has been
       detected */
    if (in->detected_ok && t->shift_timing && feq((float)t->shift_timing_gear, in->detected_gear)) {
        p_u32 us = tm_elapsed(&t->shift_timer, in->now_us);

        t->shift_timing = 0;
        /* cefi: rusEFI reads the clock at two different moments (measureShiftTime,
           isShiftCompleted), so the shift always lasts a few ticks. One now_us per update
           gives 0 when the detected gear already matches at the start, and 0 means "not
           completed" to the caller: report at least 1 us so that shift completes at once. */
        if (us == 0u)
            us = 1u;
        return 1.0f / 1000000.0f * (float)us;
    }
    /* If ISS isn't configured, we want to use a fixed value. */
    if (!in->iss_ok && t->shift_timing && tm_has_elapsed_ms_f(&t->shift_timer, in->now_us, c->shift_time_ms)) {
        t->shift_timing = 0;
        /* convert ms to seconds for gauge */
        return c->shift_time_ms * 0.001f;
    }
    /* a return value of 0 means the shift is not completed yet */
    return 0.0f;
}

/* SimpleTransmissionController::update */
static void tc_simple_update(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in, int gear)
{
    int i, col = gear + 1;

    for (i = 0; i < CE_TCU_SOLENOIDS; i++) {
        /* cefi: a gear outside the table (rusEFI would read beyond it) is all off; the
           level is 0 or 1 (setValue takes a logic level) */
        if (col >= 0 && col < CE_TCU_GEARS)
            t->sol[i] = c->sol_table[i * CE_TCU_GEARS + col] != 0u ? 1 : 0;
        else
            t->sol[i] = 0;
    }
    t->current_gear = gear;
    /* DBG_TCU: rusEFI indexes tcuSolenoidTable[gear + 1][i], the transposed (and for a
       6 x 10 table out of range) element. cefi: the same five values of the real row */
    for (i = 0; i < 5; i++)
        t->dbg[i] = (col >= 0 && col < CE_TCU_GEARS) ? (int)c->sol_table[i * CE_TCU_GEARS + col] : 0;
    tc_post_state(t, in);
}

/* Generic4TransmissionController::setTccState */
static void tc_tcc_state(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in, int gear)
{
    /* disable if shifting */
    if (t->is_shifting) {
        t->tcc_onoff = 0;
        return;
    }
    if (!in->tps_ok || !in->vss_ok)
        return;
    /* only enable TC in gear 4 */
    if (gear == CE_GEAR_4) {
        int lock_speed = (int)ce_f2i(interp8(in->tps, c->tcc_tps_bins, 1, c->tcc_lock, 8));
        int unlock_speed = (int)ce_f2i(interp8(in->tps, c->tcc_tps_bins, 1, c->tcc_unlock, 8));

        if (in->vss > (float)lock_speed) {
            /* torqueConverterDuty is only used for a gauge */
            t->tc_duty = 100;
            t->tcc_onoff = 1;
        } else if (in->vss < (float)unlock_speed) {
            t->tc_duty = 0;
            /* rusEFI sets the solenoid ON here too (probably meant 0); kept as it is */
            t->tcc_onoff = 1;
        }
    } else {
        t->tc_duty = 0;
        t->tcc_onoff = 0;
    }
}

/* Generic4TransmissionController::setPcState */
static void tc_pc_state(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in, int gear)
{
    const p_u8 *pcts = 0;       /* cefi: rusEFI leaves it uninitialised for other gears */
    int sh = t->is_shifting, from = t->shifting_from;

    switch (gear) {
    case CE_GEAR_REVERSE:
        pcts = c->pc_vals[CE_PC_R];
        break;
    case CE_GEAR_NEUTRAL:
        pcts = c->pc_vals[CE_PC_N];
        break;
    case CE_GEAR_1:
        pcts = (sh && from == CE_GEAR_2) ? c->pc_vals[CE_PC_21] : c->pc_vals[CE_PC_1];
        break;
    case CE_GEAR_2:
        if (sh && from == CE_GEAR_1)
            pcts = c->pc_vals[CE_PC_12];
        else if (sh && from == CE_GEAR_3)
            pcts = c->pc_vals[CE_PC_32];
        else
            pcts = c->pc_vals[CE_PC_2];
        break;
    case CE_GEAR_3:
        if (sh && from == CE_GEAR_2)
            pcts = c->pc_vals[CE_PC_23];
        else if (sh && from == CE_GEAR_4)
            pcts = c->pc_vals[CE_PC_43];
        else
            pcts = c->pc_vals[CE_PC_3];
        break;
    case CE_GEAR_4:
        pcts = (sh && from == CE_GEAR_3) ? c->pc_vals[CE_PC_34] : c->pc_vals[CE_PC_4];
        break;
    default:
        break;
    }

    if (pcts) {
        /* Line pressure has to scale with the torque the clutches must hold. We have
           no torque model here, so estimated engine airflow (the tcu_pcAirmassBins
           axis) is used as a proxy for produced torque. */
        p_s32 d = ce_f2i(interp8(in->airflow, c->pc_bins, 5, pcts, 8));

        /* cefi: rusEFI casts to int8_t, undefined above 127; a duty is 0..100 % */
        t->pressure_duty = (int)ce_clamp(d, 0, 100);
        t->pc_duty = 0.01f * (float)t->pressure_duty;
    }
}

/* Generic4TransmissionController::update */
static void tc_generic4_update(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in, int gear)
{
    float time;

    if (gear != t->current_gear) {
        t->shifting_from = t->current_gear;
        t->is_shifting = 1;
        tc_measure_shift(t, in, gear);
    }

    /* set torque converter and pressure control state */
    tc_tcc_state(t, c, in, gear);
    tc_pc_state(t, c, in, gear);

    t->current_gear = gear;

    tc_simple_update(t, c, in, gear);

    time = tc_shift_completed(t, c, in);
    /* 0 means shift is not completed */
    if (time > 0.0f) {
        t->last_shift_time = time;
        t->is_shifting = 0;
    }
}

/* Gm4l6xTransmissionController::set32State.
   cefi: rusEFI's Gm4l6x declares its own isShifting and shiftingFrom, which hide the
   ones Generic4 sets, so its 3-2 solenoid never left 0. This uses Generic4's. */
static void tc_set32_state(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in, int gear)
{
    if (t->is_shifting && t->shifting_from == CE_GEAR_3 && gear == CE_GEAR_2) {
        p_s32 pct;

        if (!in->vss_ok)
            return;
        pct = ce_f2i(interp8(in->vss, c->s32_bins, 1, c->s32_vals, 8));
        t->s32_duty = (float)pct * 0.01f;
        /* cefi: SimplePwm::setSimplePwmDutyCycle clamps to 0..1; tcu_32Vals goes to 255 */
        if (t->s32_duty > 1.0f)
            t->s32_duty = 1.0f;
    } else {
        t->s32_duty = 0.0f;
    }
}

static void tc_start(ce_tcu *t, const ce_tcu_cfg *c)
{
    /* cefi: the controller starts from neutral, as a rusEFI instance does at first use */
    t->tc_mode = (int)c->trans_mode;
    t->current_gear = CE_GEAR_NEUTRAL;
    t->shifting_from = CE_GEAR_NEUTRAL;
    t->shift_timing = 0;
    t->is_shifting = 0;
    t->shift_timing_gear = CE_GEAR_NEUTRAL;
    tm_init(&t->shift_timer);
    t->pins_dirty = (p_u8)(t->pins_dirty | 2u);
}

/* GearControllerBase::update: tell the transmission controller the gear we want */
static void gc_base_update(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in)
{
    int mode = (int)c->trans_mode;

    if (mode >= CE_TCU_TC_SIMPLE && mode <= CE_TCU_TC_GM4L6X) {
        if (t->tc_mode != mode)
            tc_start(t, c);
        switch (mode) {
        case CE_TCU_TC_SIMPLE:
            tc_simple_update(t, c, in, t->desired);
            break;
        case CE_TCU_TC_GENERIC4:
            tc_generic4_update(t, c, in, t->desired);
            break;
        default:
            tc_generic4_update(t, c, in, t->desired);
            tc_set32_state(t, c, in, t->desired);
            break;
        }
    } else {
        t->tc_mode = 0;               /* no transmission controller */
    }
    /* Post state to TS */
    t->desired_gear = t->desired;
}

/* ================================================================ gear controllers */

/* AutomaticGearController::shift */
static void gc_shift(ce_tcu *t, const ce_tcu_cfg *c, float speed, float throttle, int curve,
                     int gear, int down)
{
    int curve_speed = (int)ce_f2i(interp8(throttle, c->shift_tps_bins, 1, c->shift_speed[curve], 8));

    if ((down && speed < (float)curve_speed) || (!down && speed > (float)curve_speed))
        t->desired = gear;
}

/* AutomaticGearController::update (without the base update) */
static void gc_auto_decide(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in)
{
    if (t->desired == CE_GEAR_NEUTRAL)
        t->desired = CE_GEAR_1;

    if (in->tps_ok && in->vss_ok) {
        switch (t->desired) {
        case CE_GEAR_1:
            gc_shift(t, c, in->vss, in->tps, CE_SS_12, CE_GEAR_2, 0);
            break;
        case CE_GEAR_2:
            gc_shift(t, c, in->vss, in->tps, CE_SS_21, CE_GEAR_1, 1);
            gc_shift(t, c, in->vss, in->tps, CE_SS_23, CE_GEAR_3, 0);
            break;
        case CE_GEAR_3:
            gc_shift(t, c, in->vss, in->tps, CE_SS_32, CE_GEAR_2, 1);
            gc_shift(t, c, in->vss, in->tps, CE_SS_34, CE_GEAR_4, 0);
            break;
        case CE_GEAR_4:
            gc_shift(t, c, in->vss, in->tps, CE_SS_43, CE_GEAR_3, 1);
            break;
        default:
            break;
        }
    }
}

/* ButtonShiftController::update (without the base update); the two readPinEvent()s of
   ButtonDebounce */
static void gc_button_decide(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in)
{
    /* true if pressed and not within 500 ms of the last press */
    static const p_u32 threshold = 500000UL;   /* 500 millisecond is maybe a little long? */
    int up = 0, down = 0, gear = t->desired;
    int which;

    for (which = 0; which < 2; which++) {
        ce_tcu_deb *d = which == 0 ? &t->up : &t->down;
        p_u8 pin = which == 0 ? c->up_pin : c->down_pin;
        p_u8 mode = which == 0 ? c->up_mode : c->down_mode;
        int raw = which == 0 ? in->up_raw : in->down_raw;
        int value;

        d->stored = 0;
        if (pin == 0u)
            continue;
        /* If it's been less than the threshold since the last press */
        if (tm_elapsed(&d->last, in->now_us) < threshold)
            continue;
        value = raw != 0;
        /* Invert */
        if (mode == CE_TCU_PI_PULLUP)
            value = !value;
        if (value)
            tm_reset(&d->last, in->now_us);
        d->stored = value;
        if (which == 0)
            up = value;
        else
            down = value;
    }

    /* Select new gear based on current desired gear. */
    if (up) {
        switch (gear) {
        case CE_GEAR_REVERSE: t->desired = CE_GEAR_NEUTRAL; break;
        case CE_GEAR_NEUTRAL: t->desired = CE_GEAR_1; break;
        case CE_GEAR_1: t->desired = CE_GEAR_2; break;
        case CE_GEAR_2: t->desired = CE_GEAR_3; break;
        case CE_GEAR_3: t->desired = CE_GEAR_4; break;
        default: break;
        }
    } else if (down) {
        switch (gear) {
        case CE_GEAR_NEUTRAL: t->desired = CE_GEAR_REVERSE; break;
        case CE_GEAR_1: t->desired = CE_GEAR_NEUTRAL; break;
        case CE_GEAR_2: t->desired = CE_GEAR_1; break;
        case CE_GEAR_3: t->desired = CE_GEAR_2; break;
        case CE_GEAR_4: t->desired = CE_GEAR_3; break;
        default: break;
        }
    }
}

/* GenericGearController::isNearest: is `value` closest to this range's state of the
   pin, among all ranges' states of it? */
static p_bool gc_is_nearest(const ce_tcu_cfg *c, float value, int pin, int range)
{
    float distance = ce_fabs(c->range[range][pin] - value);
    int i;

    for (i = 1; i <= CE_TCU_RANGES; i++) {
        float pin_distance = ce_fabs(c->range[i][pin] - value);

        if (pin_distance < distance)
            return P_FALSE;
    }
    return P_TRUE;
}

/* GenericGearController::update */
static void gc_generic_decide(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in)
{
    int gear = CE_SG_INVALID;
    int i, p;

    /* Loop through possible range states. 1 based because 0 is SelectedGear::Invalid */
    for (i = 1; i <= CE_TCU_RANGES; i++) {
        const float *range_states = c->range[i];

        /* Loop through inputs */
        for (p = 0; p < CE_TCU_RANGE_INPUTS; p++) {
            float cell_state = range_states[p];

            /* We allow the user to configure either a digital input or an analog input
               for each pin, so we need to check which is valid. */
            if (c->range_adc[p] != 0u) {
                float pin_state = in->range_ohms[p];

                if (feq(cell_state, 0.0f) || gc_is_nearest(c, pin_state, p, i)) {
                    /* Set the gear to the one we're checking, and continue to the next pin */
                    gear = i;
                } else {
                    /* This possibility doesn't match, set to invalid */
                    gear = CE_SG_INVALID;
                    break;
                }
            } else if (c->range_pin[p] != 0u) {
                int pin_state = ((in->range_raw[p] != 0) != (c->range_mode[p] == CE_TCU_PI_PULLUP)) ? 1 : 0;

                /* If the pin doesn't matter, or if it matches the cellState */
                if (feq(cell_state, 2.0f) || (pin_state && feq(cell_state, 1.0f))
                    || (!pin_state && feq(cell_state, 0.0f))) {
                    gear = i;
                } else {
                    gear = CE_SG_INVALID;
                    break;
                }
            }
        }
        /* If we didn't find it, try the next range; we found a match */
        if (gear != CE_SG_INVALID)
            break;
    }
    if (gear != CE_SG_INVALID) {
        switch (gear) {
        case CE_SG_MANUAL3:
            t->desired = CE_GEAR_3;
            break;
        case CE_SG_MANUAL2:
            t->desired = CE_GEAR_2;
            break;
        case CE_SG_MANUAL1:
            t->desired = CE_GEAR_1;
            break;
        case CE_SG_REVERSE:
            t->desired = CE_GEAR_REVERSE;
            break;
        case CE_SG_PARK:
        case CE_SG_NEUTRAL:
            t->desired = CE_GEAR_NEUTRAL;
            break;
        case CE_SG_MANUAL_PLUS:
            /* Only allow manual shift once per 500 ms, and if the selected range was
               Manual prior to this update */
            if (!tm_has_elapsed_us(&t->range_timer, in->now_us, 500000UL) || t->last_range != CE_SG_MANUAL)
                break;
            tm_reset(&t->range_timer, in->now_us);
            switch (t->desired) {
            case CE_GEAR_1: t->desired = CE_GEAR_2; break;
            case CE_GEAR_2: t->desired = CE_GEAR_3; break;
            case CE_GEAR_3: t->desired = CE_GEAR_4; break;
            default: break;
            }
            break;
        case CE_SG_MANUAL_MINUS:
            if (!tm_has_elapsed_us(&t->range_timer, in->now_us, 500000UL) || t->last_range != CE_SG_MANUAL)
                break;
            tm_reset(&t->range_timer, in->now_us);
            switch (t->desired) {
            case CE_GEAR_2: t->desired = CE_GEAR_1; break;
            case CE_GEAR_3: t->desired = CE_GEAR_2; break;
            case CE_GEAR_4: t->desired = CE_GEAR_3; break;
            default: break;
            }
            break;
        case CE_SG_DRIVE:
            /* If the gear selector is in drive, let AutomaticGearController, which this
               class inherits from, decide what gear the transmission should be in.
               (rusEFI returns after that, without setting lastRange.) */
            gc_auto_decide(t, c, in);
            return;
        default:
            break;
        }
        t->last_range = gear;
    }
}

/* initGearController: start the controller of the mode */
static void gc_start(ce_tcu *t, const ce_tcu_cfg *c)
{
    t->gc_mode = (int)c->gear_mode;
    /* cefi: each controller starts from neutral (one instance each in rusEFI) */
    t->desired = CE_GEAR_NEUTRAL;
    t->last_range = CE_SG_INVALID;
    tm_init(&t->range_timer);
    tm_init(&t->up.last);
    tm_init(&t->down.last);
    t->up.stored = 0;
    t->down.stored = 0;
    t->pins_dirty = (p_u8)(t->pins_dirty | 1u);
}

void ce_tcu_update(ce_tcu *t, const ce_tcu_cfg *c, const ce_tcu_in *in)
{
    if (!c->enabled || c->gear_mode == CE_TCU_GC_NONE)
        return;
    /* cefi: rusEFI dereferences a null gearController for modes it does not start
       (GearControllerMode::Automatic, 2, is in the TunerStudio list but initGearController
       has no case for it); here Automatic runs the automatic controller on its own, and
       a mode above 3 does nothing. */
    if (c->gear_mode > CE_TCU_GC_GENERIC)
        return;
    if (t->gc_mode != (int)c->gear_mode)
        gc_start(t, c);

    tm_age(&t->range_timer, in->now_us);
    tm_age(&t->shift_timer, in->now_us);
    tm_age(&t->up.last, in->now_us);
    tm_age(&t->down.last, in->now_us);

    switch (c->gear_mode) {
    case CE_TCU_GC_BUTTON:
        gc_button_decide(t, c, in);
        break;
    case CE_TCU_GC_AUTO:
        gc_auto_decide(t, c, in);
        break;
    default:
        gc_generic_decide(t, c, in);
        break;
    }
    gc_base_update(t, c, in);
}

/* ================================================================ range sensor */

int ce_tcu_range_ohms(const ce_tcu_cfg *c, float volts, float *ohms)
{
    const float supply = 5.0f;
    float raw = volts;

    *ohms = 0.0f;
    /* If the voltage is very low, the sensor is a dead short. */
    if (raw < 0.05f)
        return 0;
    /* If the voltage is very high (98% VCC), the sensor is open circuit. */
    if (raw > supply * 0.98f)
        return 0;
    if (c->range_pulldown) {
        /* the fixed resistor is the pulldown: invert the voltage */
        raw = supply - raw;
    }
    *ohms = c->range_bias_ohm / (supply / raw - 1.0f);
    return 1;
}

/* ================================================================ shaft speed */

/* tanf_taylor (rusefi_math.cpp): good for [0, pi/2 - 0.01) */
static float tan_taylor(float x)
{
    float x2 = x * x;
    float x3 = x2 * x;
    float x4 = x3 * x;
    float x5 = x4 * x;
    float x6 = x5 * x;
    float x8 = x6 * x2;
    float sin_val = x - (x3 / 6.0f) + (x5 / 120.0f);
    float cos_val = 1.0f - (x2 / 2.0f) + (x4 / 24.0f) - (x6 / 720.0f) + (x8 / 40320.0f);

    return sin_val / cos_val;
}

void ce_tcu_shaft_config(ce_tcu_shaft *s, p_u8 teeth, p_u8 filter_reciprocal)
{
    int parameter = (int)filter_reciprocal;
    float fc, k, norm, q = 0.54f;

    if (parameter < 3 || parameter > 200)
        parameter = 3;
    fc = 1.0f / (float)parameter;
    /* FrequencySensor::initIfValid: 0.5 or more is unstable; below 0.001 loses precision */
    if (fc > 0.35f)
        fc = 0.35f;
    if (fc < 0.001f)
        fc = 0.001f;
    /* Biquad::configureLowpass(1, fc) */
    k = tan_taylor(PI_F * fc / 1.0f);
    norm = 1.0f / (1.0f + k / q + k * k);
    s->b1 = 2.0f * (k * k - 1.0f) * norm;
    s->b2 = (1.0f - k / q + k * k) * norm;
    s->a0 = (1.0f + s->b1 + s->b2) / 4.0f;
    s->a1 = 2.0f * s->a0;
    s->a2 = s->a0;
    s->z1 = 0.0f;
    s->z2 = 0.0f;
    s->teeth = (float)teeth;
    s->rpm = 0.0f;
    s->last_edge = 0;
    s->stamp = 0;
    s->edges = 0;
    s->has_edge = 0;
    s->has_value = 0;
}

void ce_tcu_shaft_edge(ce_tcu_shaft *s, p_u32 now_us)
{
    p_u32 us = s->has_edge ? ce_time_since(now_us, s->last_edge) : 0xFFFFFFFFUL;
    float freq, out;

    s->edges++;                    /* FrequencySensor::eventCounter (wraps, unsigned) */
    s->last_edge = now_us;
    s->has_edge = 1;
    if (us == 0u)                  /* cefi: two edges in one microsecond: rusEFI divides by 0 */
        return;
    /* 1 / getElapsedSecondsAndReset() */
    freq = 1.0f / (1.0f / 1000000.0f * (float)us);
    /* Biquad::filter */
    out = freq * s->a0 + s->z1;
    s->z1 = freq * s->a1 + s->z2 - s->b1 * out;
    s->z2 = freq * s->a2 - s->b2 * out;
    s->stamp = now_us;
    s->has_value = 1;
    /* the converters: frequency * 60 / teeth */
    s->rpm = s->teeth > 0.0f ? out * 60.0f / s->teeth : 0.0f;
}

int ce_tcu_shaft_rpm(const ce_tcu_shaft *s, p_u32 now_us, float *rpm)
{
    *rpm = 0.0f;
    /* cefi: no teeth count is a configuration error for the output shaft in rusEFI and a
       division by zero for the input shaft; both invalid here */
    if (!s->has_value || s->teeth <= 0.0f)
        return 0;
    if (ce_time_since(now_us, s->stamp) > 500000UL)
        return 0;
    if (!ce_fisfinite(s->rpm) || s->rpm < 0.0f)
        return 0;
    *rpm = s->rpm;
    return 1;
}

/* cefi: the 32-bit microsecond clock wraps every 71.6 min, after which an old value would
   look recent again (and the first edge would compute a bogus period). Forget the value
   and the last edge after 500 ms without an edge, as the validity test does. */
void ce_tcu_shaft_age(ce_tcu_shaft *s, p_u32 now_us)
{
    if (s->has_edge && ce_time_since(now_us, s->last_edge) > 500000UL) {
        s->has_edge = 0;
        s->has_value = 0;
        s->rpm = 0.0f;
    }
}
