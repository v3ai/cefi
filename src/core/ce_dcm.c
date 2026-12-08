/* ce_dcm.c - DC motor / H-bridge layer for the electronic throttle (universal C).
 * Translated from rusEFI firmware/controllers/system/dc_motor.cpp (TwoPinDcMotor),
 * firmware/controllers/actuators/dc_motors.cpp (DcHardware::start) and
 * firmware/hw_layer/drivers/gpio/tle9201.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: the motor computes pin outputs instead of calling pin and PWM objects (see
 * ce_dcm.h); the battery voltage is passed in; a NaN duty or a battery voltage of 0 or
 * less cannot produce a NaN/infinite duty (rusEFI divides by the sensor value); the
 * TLE9201 is a poll function with an SPI callback instead of an RTOS thread, and its
 * console text is returned instead of printed. */
#include "ce_dcm.h"
#include "ce_fmath.h"

static void write_disable(ce_dcm *m, p_bool level)
{
    m->disable_level = level;
    m->disable_writes++;
}

void ce_dcm_init(ce_dcm *m)
{
    int i;
    m->value = 0.0f;
    m->configured = P_FALSE;
    m->started = P_FALSE;
    m->inverted = P_FALSE;
    m->type = CE_DCM_PWM_DIRECTION_PINS;
    for (i = 0; i < CE_DCM_PINS; i++) {
        m->pwm_pin[i] = P_FALSE;
        m->duty[i] = 0.0f;
    }
    m->disable_level = P_FALSE;
    m->disable_writes = 0;
    m->hz = 0;
    m->msg = NULL;
    m->batt_v = 14.0f;
    m->batt_ok = P_FALSE;
    ce_dcm_disable(m, "init");
}

void ce_dcm_reset_for_test(ce_dcm *m)
{
    ce_dcm_init(m);
}

void ce_dcm_configure(ce_dcm *m, p_bool pwm_enable, p_bool pwm_dir1, p_bool pwm_dir2,
                      p_bool inverted)
{
    m->pwm_pin[0] = pwm_enable;
    m->pwm_pin[1] = pwm_dir1;
    m->pwm_pin[2] = pwm_dir2;
    m->inverted = inverted;
    m->configured = P_TRUE;
}

void ce_dcm_set_type(ce_dcm *m, int type)
{
    m->type = type;
}

int ce_dcm_start(ce_dcm *m, p_bool two_wires, p_bool inverted, p_u32 hz)
{
    if (m->started) {
        /* rusEFI: "if (isStarted) return;" - a config change must not re-run the start
         * (it would release the bridge, or make a high frequency fatal, live) */
        return 0;
    }
    m->started = P_TRUE;
    ce_dcm_set_type(m, two_wires ? CE_DCM_PWM_DIRECTION_PINS : CE_DCM_PWM_ENABLE_PIN);
    /* "Configure the disable pin first - ensure things are in a safe state": rusEFI drives
     * the pin to 0 here; the ETB controller disables the motor on its next update. */
    write_disable(m, P_FALSE);
    if (hz < 100u) {
        hz = 100u;     /* "Clamp to >100hz" */
    }
    if (hz > (p_u32)CE_ETB_HW_MAX_HZ) {
        write_disable(m, P_TRUE);   /* deviation: stay disabled after the critical error */
        return -1;
    }
    m->hz = hz;
    if (two_wires) {
        ce_dcm_configure(m, P_FALSE, P_TRUE, P_TRUE, inverted);
    } else {
        ce_dcm_configure(m, P_TRUE, P_FALSE, P_FALSE, inverted);
    }
    return 0;
}

void ce_dcm_set_batt(ce_dcm *m, float volts, p_bool ok)
{
    m->batt_v = volts;
    m->batt_ok = ok;
}

p_bool ce_dcm_set(ce_dcm *m, float duty)
{
    float ratio, enable_duty, dir_duty, recip;
    p_bool positive;

    if (ce_fisnan(duty)) {
        duty = 0.0f;
    }
    m->value = duty;

    /* "For low voltage, voltageRatio will be >1 to boost duty so that motor current stays
     * the same. At high voltage, the inverse will be true to keep behavior always the
     * same." */
    ratio = (m->batt_ok && m->batt_v > 0.0f) ? 14.0f / m->batt_v : 1.0f;
    duty *= ratio;

    /* "If not init, don't try to set" */
    if (!m->configured) {
        write_disable(m, P_TRUE);
        return P_FALSE;
    }

    positive = duty > 0.0f;
    if (!positive) {
        duty = -duty;
    }
    /* below here duty is not negative */
    if (duty > 1.0f) {
        duty = 1.0f;
    } else if (duty < 0.01f) {
        duty = 0.0f;   /* "Disable for very small duty" */
    }

    /* "If we're in two pin mode, force 100%, else use this pin to PWM" */
    enable_duty = m->type == CE_DCM_PWM_ENABLE_PIN ? duty : 1.0f;
    /* "Direction pins get 100% duty unless we're in PwmDirectionPins mode" */
    dir_duty = m->type == CE_DCM_PWM_DIRECTION_PINS ? duty : 1.0f;

    m->duty[0] = enable_duty;
    recip = 0.0f;
    if (m->inverted) {
        dir_duty = 1.0f - dir_duty;
        recip = 1.0f;
    }
    m->duty[1] = positive ? dir_duty : recip;
    m->duty[2] = positive ? recip : dir_duty;

    /* "This motor has no fault detection, so always return false (indicate success)." */
    return P_FALSE;
}

float ce_dcm_get(const ce_dcm *m)
{
    return m->value;
}

p_bool ce_dcm_is_open_direction(const ce_dcm *m)
{
    return m->value >= 0.0f;
}

void ce_dcm_enable(ce_dcm *m)
{
    write_disable(m, P_FALSE);
    m->msg = NULL;
}

void ce_dcm_disable(ce_dcm *m, const char *msg)
{
    m->msg = msg;
    write_disable(m, P_TRUE);
    /* "Also set the duty to zero" */
    ce_dcm_set(m, 0.0f);
}

float ce_dcm_out(const ce_dcm *m, int pin)
{
    float d;
    if (pin < 0 || pin >= CE_DCM_PINS) {
        return 0.0f;
    }
    d = m->duty[pin];
    if (m->pwm_pin[pin]) {
        return d;
    }
    return d > 0.5f ? 1.0f : 0.0f;   /* PwmWrapper: setValue(dutyCycle > 0.5f) */
}

p_bool ce_dcm_disable_pin(const ce_dcm *m)
{
    return m->disable_level;
}

void ce_dcm_apply_pwm(const ce_dcm *m, ce_pwm *pwm, int ch_enable, int ch_dir1,
                      int ch_dir2, p_u32 now)
{
    int chs[CE_DCM_PINS];
    int i;
    chs[0] = ch_enable;
    chs[1] = ch_dir1;
    chs[2] = ch_dir2;
    for (i = 0; i < CE_DCM_PINS; i++) {
        p_s32 d10 = ce_f2i_round(ce_dcm_out(m, i) * 1000.0f);
        ce_pwm_set(pwm, chs[i], m->pwm_pin[i] ? m->hz : 0u, d10, now);
    }
}

/* ------------------------------------------------------------------ TLE9201 */

#define TLE9201_REV_MAJOR_MASK 0xF0u
#define TLE9201_REV_MAJOR      0x20u
#define TLE9201_DIAG_OK        0xFu

/* rusEFI diagDiaOut[] */
static const char *const diag_out[16] = {
    "?", "?", "?",
    "VS Undervoltage",
    "?",
    "Short to Bat at OUT1 and OUT2",
    "Short to GND at OUT1, short to Bat at OUT2",
    "Short to Bat at OUT2",
    "?",
    "Short to Bat at OUT1, short to GND at OUT2",
    "Short to GND at OUT1 and OUT2",
    "Short to GND at OUT2",
    "tle9201 Open Load",
    "Short to Bat at OUT1",
    "Short to GND at OUT1",
    "No failure"
};

void ce_tle9201_init(ce_tle9201 *t, int (*xfer)(void *, p_u16, p_u16 *), void *ctx)
{
    t->xfer = xfer;
    t->ctx = ctx;
    t->detected_rev = 0;
    t->saved_diag = 0;
    t->diag = 0;
    t->rev = 0;
    t->diag_ok_counter = 0;
    t->failed = P_FALSE;
}

int ce_tle9201_read_reg(ce_tle9201 *t, p_u8 addr, p_u8 *val)
{
    int ret;
    p_u16 rxd = 0;

    ret = t->xfer(t->ctx, (p_u16)addr, NULL);
    if (ret != 0) {
        return ret;
    }
    ret = t->xfer(t->ctx, (p_u16)addr, &rxd);
    if (ret != 0) {
        return ret;
    }
    if (val != NULL) {
        *val = (p_u8)(rxd & 0xFFu);   /* TLE9201_GET_VAL */
    }
    return 0;
}

int ce_tle9201_reset_diag(ce_tle9201 *t)
{
    return t->xfer(t->ctx, (p_u16)CE_TLE9201_REG_RES_DIA, NULL);
}

const char *ce_tle9201_out_text(p_u8 diag)
{
    return diag_out[diag & CE_TLE9201_DIAG_OUT];
}

p_u32 ce_tle9201_poll(ce_tle9201 *t)
{
    p_u32 ev = 0;
    p_u8 diag = 0, rev = 0;
    int r1, r2;

    r1 = ce_tle9201_read_reg(t, (p_u8)CE_TLE9201_REG_RD_DIA, &diag);
    r2 = ce_tle9201_read_reg(t, (p_u8)CE_TLE9201_REG_RD_REV, &rev);
    if (r1 != 0 || r2 != 0) {
        /* rusEFI reports the failure once and then processes whatever diag/rev hold */
        if (!t->failed) {
            ev |= CE_TLE_EV_SPI_FAIL;
        }
        t->failed = P_TRUE;
    } else {
        t->failed = P_FALSE;
    }
    t->diag = diag;
    t->rev = rev;

    /* react on revision change */
    if (rev != t->detected_rev) {
        if (((p_u32)rev & TLE9201_REV_MAJOR_MASK) == TLE9201_REV_MAJOR) {
            ev |= CE_TLE_EV_REV_OK;
        } else {
            ev |= CE_TLE_EV_REV_BAD;
        }
        t->detected_rev = rev;
    }
    /* react on diagnosis byte change */
    if (diag != t->saved_diag) {
        ev |= CE_TLE_EV_DIAG_NEW;
        if (((p_u32)diag & CE_TLE9201_DIAG_OUT) == TLE9201_DIAG_OK) {
            t->diag_ok_counter++;
        }
        t->saved_diag = diag;
    }
    return ev;
}
