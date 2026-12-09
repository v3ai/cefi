/* ce_act_base.c - helpers shared by the actuator libraries (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/libfirmware/util/include/rusefi/timer.h, util/src/timer.cpp   Timer
 *   firmware/controllers/hysteresis.cpp, max_limit_with_hysteresis.h       Hysteresis
 *   firmware/util/math/deadband.h                                          Deadband
 *   firmware/util/math/efi_pid.cpp                                         Pid
 *   firmware/libfirmware/util/include/rusefi/interpolation.h               interpolate2d/3d
 *   firmware/controllers/system/efi_gpio.h, efi_gpio.cpp                   output pin modes
 *   firmware/hw_layer/pin_repository.cpp                                   pinDiag2string
 *
 * Deviations from rusEFI, each marked "cefi:" where it is made: time is in ms, not
 * ticks (Timer thresholds are truncated to whole ms); the PID does not divide by a
 * zero dTime; PidCic and PidIndustrial are not translated (no module here uses them). */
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

/* ---- interpolation (rusEFI priv::getBin, priv::linterp, interpolate2d/3d) */
void cea_bin(float x, const float *bins, int n, int *idx, float *frac)
{
    int i;

    if (ce_fisnan(x) || x <= bins[0]) {
        *idx = 0;
        *frac = 0.0f;
    } else if (x >= bins[n - 1]) {
        *idx = n - 2;
        *frac = 1.0f;
    } else {
        for (i = 0; i < n - 1; i++)
            if (bins[i + 1] > x)
                break;
        *idx = i;
        *frac = (x - bins[i]) / (bins[i + 1] - bins[i]);
    }
}

float cea_interp2d(float x, const float *bins, const float *vals, int n)
{
    int idx;
    float frac;

    cea_bin(x, bins, n, &idx, &frac);
    return vals[idx + 1] * frac + vals[idx] * (1.0f - frac);
}

float cea_interp3d(const float *table, const float *ybins, int ny, float y, const float *xbins,
                   int nx, float x)
{
    int ri, ci;
    float rf, cf, ll, ul, lr, ur, left, right;

    cea_bin(y, ybins, ny, &ri, &rf);
    cea_bin(x, xbins, nx, &ci, &cf);
    ll = table[ri * nx + ci];
    ul = table[(ri + 1) * nx + ci];
    lr = table[ri * nx + ci + 1];
    ur = table[(ri + 1) * nx + ci + 1];
    left = ul * rf + ll * (1.0f - rf);
    right = ur * rf + lr * (1.0f - rf);
    return right * cf + left * (1.0f - cf);
}

/* ---- PID */
void cea_pid_reset(cea_pid *p)
{
    p->dterm = 0.0f;
    p->iterm = 0.0f;
    p->output = 0.0f;
    p->input = 0.0f;
    p->target = 0.0f;
    p->prev_error = 0.0f;
    p->err_amp = 1.0f;
    p->reset_counter++;
}

void cea_pid_init(cea_pid *p)
{
    p->reset_counter = 0u;
    p->iterm_min = -1000000.0f;
    p->iterm_max = 1000000.0f;
    p->cond_integration = 0;
    cea_pid_reset(p);
}

static void update_iterm(cea_pid *p, const cea_pid_cfg *c, float value)
{
    float lim = (float)((p_s32)c->max_value * 100);

    p->iterm += value;
    /* limit the I-term (#353) */
    if (p->iterm > lim)
        p->iterm = lim;
    if (p->iterm > p->iterm_max)
        p->iterm = p->iterm_max;
    if (p->iterm < -lim)
        p->iterm = -lim;
    if (p->iterm < p->iterm_min)
        p->iterm = p->iterm_min;
}

float cea_pid_unclamped_pf(cea_pid *p, const cea_pid_cfg *c, float target, float input, float dtime,
                           float pfactor)
{
    float error, pterm;

    p->target = target;
    p->input = input;
    error = (p->target - p->input) * p->err_amp;
    pterm = pfactor * error;
    update_iterm(p, c, c->i_factor * dtime * error);
    if (dtime <= 0.0f) {
        /* rusEFI computes dFactor / dTime first (inf or NaN) and then warns "unexpected
           dTime"; cefi never divides by zero and leaves dTerm at 0 */
        p->dterm = 0.0f;
        p->prev_error = error;
        return pterm + (float)c->offset;
    }
    p->dterm = c->d_factor / dtime * (error - p->prev_error);
    p->prev_error = error;
    return pterm + p->iterm + p->dterm + (float)c->offset;
}

float cea_pid_output(cea_pid *p, const cea_pid_cfg *c, float target, float input, float dtime)
{
    float prev_i, l_out, delta_i, excess, lo = (float)c->min_value, hi = (float)c->max_value;

    if (p->cond_integration)
        update_iterm(p, c, 0.0f);
    prev_i = p->iterm;
    l_out = cea_pid_unclamped_pf(p, c, target, input, dtime, c->p_factor);

    /* [tag:pid_conditional_integration] keep the part of the integral step that fits */
    if (p->cond_integration) {
        delta_i = p->iterm - prev_i;
        if (delta_i > 0.0f && l_out > hi) {
            excess = l_out - hi;
            if (delta_i < excess)
                excess = delta_i;
            p->iterm -= excess;
            l_out -= excess;
        } else if (delta_i < 0.0f && l_out < lo) {
            excess = lo - l_out;
            if (-delta_i < excess)
                excess = -delta_i;
            p->iterm += excess;
            l_out += excess;
        }
    }
    if (l_out > hi)
        l_out = hi;
    else if (l_out < lo)
        l_out = lo;
    p->output = l_out;
    return p->output;
}

float cea_pid_output_p(cea_pid *p, const cea_pid_cfg *c, float target, float input)
{
    p_s32 ms = c->period_ms;

    if (ms < 5)                         /* PID_MINIMAL_PERIOD_MS */
        ms = 5;
    return cea_pid_output(p, c, target, input, (float)ms * 0.001f);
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
