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
 *   (the shaft speed sensors, the biquad and tanf_taylor are the sensor layer's and ce_biquad's)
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
#include "ce_tab.h"
#include "ce_sens.h"
#include "ce_cfg.h"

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

/* ---- interpolate2d over a table kept as bytes, in place (ce_tab). `div` is the scaled_channel divisor of the bins (value =
   stored * div), 1 for plain bytes: the input is multiplied by 1 / div first, as rusEFI's getBin does. */
#define interp8(x, bins, div, vals, n) ce_curve_u08_u08(bins, 1.0f / (float)(div), vals, 1.0f, n, x)

/* ================================================================ the tune */

void ce_tcu_view(ce_tcu_cfg *v, const ce_cfg *c)
{
    v->enabled = (p_u8)CE_B(c, tcuEnabled);
    v->gear_mode = c->gearControllerMode;
    v->trans_mode = c->transmissionControllerMode;
    v->up_pin = (p_u8)c->tcuUpshiftButtonPin;
    v->up_mode = c->tcuUpshiftButtonPinMode;
    v->down_pin = (p_u8)c->tcuDownshiftButtonPin;
    v->down_mode = c->tcuDownshiftButtonPinMode;
    v->range_pin[0] = (p_u8)c->tcu_rangeInput1;
    v->range_pin[1] = (p_u8)c->tcu_rangeInput2;
    v->range_pin[2] = (p_u8)c->tcu_rangeInput3;
    v->range_pin[3] = (p_u8)c->tcu_rangeInput4;
    v->range_pin[4] = (p_u8)c->tcu_rangeInput5;
    v->range_pin[5] = (p_u8)c->tcu_rangeInput6;
    v->range_mode[0] = c->tcu_rangeInputMode1;
    v->range_mode[1] = c->tcu_rangeInputMode2;
    v->range_mode[2] = c->tcu_rangeInputMode3;
    v->range_mode[3] = c->tcu_rangeInputMode4;
    v->range_mode[4] = c->tcu_rangeInputMode5;
    v->range_mode[5] = c->tcu_rangeInputMode6;
    v->range_adc[0] = c->tcu_rangeAnalogInput1;
    v->range_adc[1] = c->tcu_rangeAnalogInput2;
    v->range_adc[2] = c->tcu_rangeAnalogInput3;
    v->range_adc[3] = c->tcu_rangeAnalogInput4;
    v->range_adc[4] = c->tcu_rangeAnalogInput5;
    v->range_adc[5] = c->tcu_rangeAnalogInput6;
    v->range_bias_ohm = c->tcu_rangeSensorBiasResistor;
    v->range_pulldown = (p_u8)CE_B(c, tcu_rangeSensorPulldown);
    v->iss_teeth = c->tcuInputSpeedSensorTeeth;
    v->iss_filter = c->issFilterReciprocal;
    v->oss_teeth = c->outputShaftSpeedSensorTeeth;
    v->oss_filter = c->ossFilterReciprocal;
    v->shift_time_ms = c->tcu_shiftTime;
    v->sol_table = c->tcuSolenoidTable;
    v->pc_bins = c->tcu_pcAirmassBins;
    v->pc_vals[CE_PC_R] = c->tcu_pcValsR;
    v->pc_vals[CE_PC_N] = c->tcu_pcValsN;
    v->pc_vals[CE_PC_1] = c->tcu_pcVals1;
    v->pc_vals[CE_PC_2] = c->tcu_pcVals2;
    v->pc_vals[CE_PC_3] = c->tcu_pcVals3;
    v->pc_vals[CE_PC_4] = c->tcu_pcVals4;
    v->pc_vals[CE_PC_12] = c->tcu_pcVals12;
    v->pc_vals[CE_PC_23] = c->tcu_pcVals23;
    v->pc_vals[CE_PC_34] = c->tcu_pcVals34;
    v->pc_vals[CE_PC_21] = c->tcu_pcVals21;
    v->pc_vals[CE_PC_32] = c->tcu_pcVals32;
    v->pc_vals[CE_PC_43] = c->tcu_pcVals43;
    v->tcc_tps_bins = c->tcu_tccTpsBins;
    v->tcc_lock = c->tcu_tccLockSpeed;
    v->tcc_unlock = c->tcu_tccUnlockSpeed;
    v->s32_bins = c->tcu_32SpeedBins;
    v->s32_vals = c->tcu_32Vals;
    v->shift_tps_bins = c->tcu_shiftTpsBins;
    v->shift_speed[CE_SS_12] = c->tcu_shiftSpeed12;
    v->shift_speed[CE_SS_23] = c->tcu_shiftSpeed23;
    v->shift_speed[CE_SS_34] = c->tcu_shiftSpeed34;
    v->shift_speed[CE_SS_21] = c->tcu_shiftSpeed21;
    v->shift_speed[CE_SS_32] = c->tcu_shiftSpeed32;
    v->shift_speed[CE_SS_43] = c->tcu_shiftSpeed43;
    v->range[0] = 0;
    v->range[CE_SG_MANUAL_PLUS] = c->tcu_rangePlus;
    v->range[CE_SG_MANUAL_MINUS] = c->tcu_rangeMinus;
    v->range[CE_SG_PARK] = c->tcu_rangeP;
    v->range[CE_SG_REVERSE] = c->tcu_rangeR;
    v->range[CE_SG_NEUTRAL] = c->tcu_rangeN;
    v->range[CE_SG_DRIVE] = c->tcu_rangeD;
    v->range[CE_SG_MANUAL] = c->tcu_rangeM;
    v->range[CE_SG_MANUAL3] = c->tcu_rangeM3;
    v->range[CE_SG_MANUAL2] = c->tcu_rangeM2;
    v->range[CE_SG_MANUAL1] = c->tcu_rangeM1;
    v->range[CE_SG_LOW] = c->tcu_rangeLow;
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
    ce_cv_res conv;
    ce_sres r;

    /* rusEFI's ResistanceFunc on the 5 V supply (init_range.cpp): the sensor registry's converter */
    ce_cv_res_init(&conv);
    ce_cv_res_cfg(&conv, 5.0f, c->range_bias_ohm, c->range_pulldown);
    r = ce_conv_run(&conv.base, volts);
    *ohms = r.ok ? r.v : 0.0f;
    return r.ok ? 1 : 0;
}
