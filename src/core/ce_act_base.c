/* ce_act_base.c - helpers shared by the actuator libraries (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/libfirmware/util/include/rusefi/timer.h, util/src/timer.cpp   Timer
 *   firmware/controllers/hysteresis.cpp, max_limit_with_hysteresis.h       Hysteresis
 *   firmware/util/math/deadband.h                                          Deadband
 *   firmware/controllers/system/efi_gpio.h, efi_gpio.cpp                   output pin modes
 *   firmware/hw_layer/pin_repository.cpp                                   pinDiag2string
 *
 * Deviations from rusEFI, each marked "cefi:" where it is made: time is in ms, not
 * ticks (Timer thresholds are truncated to whole ms). The PID is ce_fpid, the interpolation
 * is ce_tab (the merge playbook, section 4); the Timer stays here: ce_debounce's ce_dtimer
 * counts microseconds and wraps after 71 minutes, these limits are in milliseconds and minutes long. */
#include "ce_act.h"
#include "ce_fmath.h"

/* ---- rusEFI_math.cpp maxF, minF, clampF */
float cea_maxf(float a, float b)
{
    return a > b ? a : b;
}

float cea_minf(float a, float b)
{
    return a < b ? a : b;
}

float cea_clampf(float lo, float x, float hi)
{
    return cea_maxf(lo, cea_minf(x, hi));
}

/* ---- Timer */
void cea_timer_init(cea_timer *t)
{
    t->t0 = 0u;
    t->set = 0;
}

void cea_timer_reset(cea_timer *t, p_u32 now_ms)
{
    t->t0 = now_ms;
    t->set = 1;
}

/* Deviation: the timer keeps a 32-bit millisecond stamp; rusEFI's Timer uses 64-bit ticks.
 * A timer left unreset for 2^32 ms (49.7 days) looks "not elapsed" again once the
 * difference wraps below the limit, so a long-lived timer (fuel pump prime, A/C delay) can
 * re-arm once. Every user resets its timer on the events that matter, so this needs the
 * power to stay on for 49.7 days without one. */
int cea_timer_elapsed_ms(const cea_timer *t, p_u32 now_ms, float ms)
{
    p_u32 d;

    if (ms <= 0.0f)
        return 1;                       /* like past has already passed */
    if (!t->set)
        return 1;                       /* a new Timer: reset far in the past */
    d = now_ms - t->t0;
    /* cefi: whole ms; rusEFI truncates to its tick the same way */
    return d > ce_f2u(ms) ? 1 : 0;
}

int cea_timer_elapsed_sec(const cea_timer *t, p_u32 now_ms, float sec)
{
    return cea_timer_elapsed_ms(t, now_ms, sec * 1000.0f);
}

/* ---- Hysteresis */
int cea_hyst_test(cea_hyst *h, int rising_cond, int falling_cond)
{
    if (rising_cond)
        h->on = 1;
    else if (falling_cond)
        h->on = 0;
    return h->on;
}

int cea_hyst_value(cea_hyst *h, float value, float rising, float falling)
{
    /* StrictChecker::isBefore is std::isless: false when either is NaN, as C's < */
    return cea_hyst_test(h, rising < value, value < falling);
}

int cea_maxlim(cea_hyst *h, float value, float max_limit, float hysteresis)
{
    return cea_hyst_value(h, value, max_limit, max_limit - hysteresis);
}

/* ---- Deadband */
int cea_db_gt(cea_deadband *d, float width, float lhs, float rhs)
{
    float abs_error = ce_fabs(lhs - rhs);

    if (abs_error > width)
        d->last = lhs > rhs;
    return d->last;
}

int cea_db_lt(cea_deadband *d, float width, float lhs, float rhs)
{
    return cea_db_gt(d, width, rhs, lhs);
}

/* ---- output pin modes */
int cea_pin_electrical(int logic, int mode)
{
    if (logic)
        return mode == CEA_OM_DEFAULT || mode == CEA_OM_OPENDRAIN;
    return mode == CEA_OM_INVERTED || mode == CEA_OM_OPENDRAIN_INVERTED;
}

int cea_pin_is_opendrain(int mode)
{
    return mode == CEA_OM_OPENDRAIN || mode == CEA_OM_OPENDRAIN_INVERTED;
}

int cea_outpin_set(cea_outpin *o, int logic, int force, int locked)
{
    int l = logic ? 1 : 0;

    if (locked && !force)
        return o->pad;
    if (o->logic != l)
        o->toggles++;
    o->logic = (p_u8)l;
    /* cefi: a mode above 3 (rusEFI asserts) is treated as the default mode */
    o->pad = (p_u8)cea_pin_electrical(l, o->mode > CEA_OM_OPENDRAIN_INVERTED ? CEA_OM_DEFAULT : o->mode);
    return o->pad;
}

static unsigned put(char *buf, unsigned n, unsigned len, const char *s)
{
    while (*s != '\0') {
        if (len + 1u < n)
            buf[len] = *s;
        len++;
        s++;
    }
    return len;
}

unsigned cea_pin_diag_text(char *buf, unsigned n, unsigned diag)
{
    unsigned len = 0;

    if (n == 0u)
        return 0u;
    if (diag == (unsigned)CEA_DIAG_OK) {
        len = put(buf, n, len, "Ok");
    } else if (diag != (unsigned)CEA_DIAG_UNKNOWN) {
        if (diag & (unsigned)CEA_DIAG_DRIVER_OFF)
            len = put(buf, n, len, "driver_off ");
        if (diag & (unsigned)CEA_DIAG_OPEN_LOAD)
            len = put(buf, n, len, "open_load ");
        if (diag & (unsigned)CEA_DIAG_SHORT_TO_GND)
            len = put(buf, n, len, "short_to_gnd ");
        if (diag & (unsigned)CEA_DIAG_SHORT_TO_BAT)
            len = put(buf, n, len, "short_to_bat ");
        if (diag & (unsigned)CEA_DIAG_OVERLOAD)
            len = put(buf, n, len, "overload ");
        if (diag & (unsigned)CEA_DIAG_OVERTEMP)
            len = put(buf, n, len, "overtemp");
    } else {
        len = put(buf, n, len, "INVALID");
    }
    if (len >= n)
        len = n - 1u;
    buf[len] = '\0';
    return len;
}
