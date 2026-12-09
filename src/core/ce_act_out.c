/* ce_act_out.c - tachometer, speedometer, aux valves, check engine light, MIL blink
 * codes, general purpose PWM and Harley ACR (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/modules/tachometer/tachometer.cpp
 *   firmware/controllers/gauges/speedometer.cpp
 *   firmware/controllers/engine_cycle/aux_valves.cpp
 *   firmware/controllers/modules/check_engine_light/check_engine_light.cpp, .txt
 *   firmware/controllers/modules/malfunction_indicator/malfunction_indicator.cpp
 *   firmware/controllers/gauges/malfunction_central.cpp (the error code set)
 *   firmware/controllers/actuators/gppwm/gppwm.cpp, gppwm_channel.cpp, gppwm_channel.h
 *   firmware/controllers/actuators/gppwm_channel_reader.cpp
 *   firmware/util/containers/table_helper.h (Map3D: interpolates the raw integers)
 *   firmware/controllers/actuators/harley_acr.cpp
 *
 * Deviations from rusEFI: no PWM or pin objects (the platform applies freq_hz, duty and
 * the pin levels); a tach / speedometer frequency below 1 Hz is "paused" (rusEFI passes NAN);
 * tach rpm 0 gives a paused output (rusEFI divides by zero); a GPPWM channel with off-below
 * above on-above is not a firmware error here (the hysteresis still runs); the MIL has no
 * board code translator hook, `translator` selects its digit rule only; the CEL's error
 * code set has no expiry (the platform ages it, as rusEFI's refresh()). */
#include "ce_act.h"
#include "ce_fmath.h"

/* ---- tachometer */
void cea_tach_defaults(cea_tach_cfg *c)
{
    c->pulse_per_rev_x1000 = 1000;      /* tachPulsePerRev 1 */
    c->pulse_duration_ms = 0.5f;
    c->duration_as_duty = 1;
}

void cea_tach_init(cea_tach *t, int pin_configured)
{
    t->has_init = pin_configured;
    t->freq_hz = 0.0f;
    t->duty = 0.0f;
    t->paused = 1;
    t->error = 0;
}

void cea_tach_fast(cea_tach *t, const cea_tach_cfg *c, float rpm)
{
    float periods, cycle_ms, period_ms, freq, duty;

    if (!t->has_init)
        return;
    periods = CEA_SC(c->pulse_per_rev_x1000, 1000, 1);
    if (c->pulse_per_rev_x1000 == 0u || periods > 10.0f) {
        t->error = 1;                   /* firmwareError(CUSTOM_ERR_6709) */
        t->has_init = 0;                /* disabled until the next init */
        return;
    }
    if (rpm <= 0.0f) {
        /* cefi: rusEFI divides by zero: the period is infinite, the frequency 0 */
        freq = 0.0f;
        duty = c->duration_as_duty ? c->pulse_duration_ms : 0.0f;
    } else {
        cycle_ms = 60000.0f / rpm;
        period_ms = cycle_ms / periods;
        freq = 1000.0f / period_ms;
        if (c->duration_as_duty)
            duty = c->pulse_duration_ms;
        else
            duty = c->pulse_duration_ms / period_ms;    /* constant high time */
    }
    /* below 1 Hz the PWM is stopped (rusEFI sets NAN). cefi: a NaN rpm or frequency also
       pauses, and the frequency then reads 0 so that "paused" is the whole contract */
    t->paused = !(freq >= 1.0f);
    if (t->paused)
        freq = 0.0f;
    t->freq_hz = freq;
    t->duty = duty;
}

/* ---- speedometer */
void cea_speedo_defaults(cea_speedo_cfg *c)
{
    c->pulse_per_km = 2485;             /* GM GMT800 */
    c->bench_freq_hz = 100;
}

void cea_speedo_init(cea_speedo *s, int pin_configured)
{
    s->has_init = pin_configured;
    s->bench_active = 0;
    s->bench_freq = 0.0f;
    cea_timer_init(&s->bench_timer);
    s->freq_hz = 0.0f;
}

int cea_speedo_bench(cea_speedo *s, float freq_hz, p_u32 now_ms)
{
    if (!s->has_init)
        return 0;
    /* below 1 Hz pauses the PWM; zero is not a valid PWM frequency */
    s->bench_freq = freq_hz < 1.0f ? 0.0f : freq_hz;
    cea_timer_reset(&s->bench_timer, now_ms);
    s->bench_active = 1;
    return 1;
}

void cea_speedo_update(cea_speedo *s, const cea_speedo_cfg *c, float kph, p_u32 now_ms)
{
    float kps, freq;

    if (!s->has_init)
        return;
    if (s->bench_active) {
        if (cea_timer_elapsed_sec(&s->bench_timer, now_ms, CEA_SPEEDO_BENCH_MS * 0.001f)) {
            s->bench_active = 0;
        } else {
            s->freq_hz = s->bench_freq;
            return;
        }
    }
    kps = kph * (1.0f / 3600.0f);
    freq = kps * (float)c->pulse_per_km;
    if (freq < 1.0f)
        freq = 0.0f;
    s->freq_hz = freq;
}

/* ---- aux valves */
void cea_aux_init(cea_aux *a)
{
    a->start = 0.0f;
    a->end = 0.0f;
    a->error = 0;
}

void cea_aux_recalc(cea_aux *a, const cea_aux_cfg *c, cea_val tps)
{
    if (!tps.ok)
        return;                         /* the error is reported elsewhere */
    a->start = cea_interp2d(tps.v, c->start_bins, c->start_vals, CEA_AUX_CURVE);
    a->end = cea_interp2d(tps.v, c->end_bins, c->end_vals, CEA_AUX_CURVE);
    if (a->start >= a->end)
        a->error = 1;                   /* firmwareError(CUSTOM_AUX_OUT_OF_ORDER) */
}

float cea_aux_extra(int valve, int phase)
{
    return (float)(phase * 360 + valve * 180);
}

float cea_aux_open_angle(const cea_aux *a, int valve, int phase)
{
    return cea_aux_extra(valve, phase) + a->start;
}

float cea_aux_close_angle(const cea_aux *a, int valve, int phase)
{
    return cea_aux_extra(valve, phase) + a->end;
}

/* ---- error code set (WarningCodeState slots) */
void cea_errset_clear(cea_errset *e)
{
    int i;

    for (i = 0; i < CEA_ERR_MAX; i++)
        e->codes[i] = 0;
    e->count = 0;
}

void cea_errset_add(cea_errset *e, unsigned code)
{
    int i;

    if (code == 0u || code > 0xFFFFu)
        return;
    for (i = 0; i < e->count; i++)
        if (e->codes[i] == code)
            return;
    /* reuse a cleared slot in place, else append */
    for (i = 0; i < e->count; i++) {
        if (e->codes[i] == 0u) {
            e->codes[i] = (p_u16)code;
            return;
        }
    }
    if (e->count < CEA_ERR_MAX) {
        e->codes[e->count] = (p_u16)code;
        e->count++;
    }
}

void cea_errset_remove(cea_errset *e, unsigned code)
{
    int i;

    for (i = 0; i < e->count; i++)
        if (e->codes[i] == code)
            e->codes[i] = 0;
}

/* ---- check engine light */
void cea_cel_defaults(cea_cel_cfg *c)
{
    c->battery_min_x10 = 60;            /* 6.0 V */
    c->battery_max_x10 = 180;           /* 18.0 V */
    c->map_min_x50 = 10;                /* 0.2 V */
    c->map_max_x50 = 240;               /* 4.8 V */
    c->iat_min_x50 = 10;
    c->iat_max_x50 = 240;
    c->tps_min_x50 = 10;
    c->tps_max_x50 = 240;
}

static void range_init(cea_cel_range *r)
{
    r->active = 0;
    r->pending = 0;
    cea_timer_init(&r->pending_timer);
}

void cea_cel_init(cea_cel *c)
{
    range_init(&c->battery);
    range_init(&c->map);
    range_init(&c->iat);
    range_init(&c->tps);
}

static void update_range(cea_cel_range *s, cea_errset *errs, int available, float value, float mn,
                         float mx, unsigned low, unsigned high, p_u32 now_ms)
{
    unsigned cand = CEA_OBD_NONE;

    if (available && mn < mx) {
        if (value < mn)
            cand = low;
        else if (value > mx)
            cand = high;
    }
    if (cand == s->active) {
        s->pending = s->active;
        cea_timer_init(&s->pending_timer);
        if (cand != CEA_OBD_NONE)
            cea_errset_add(errs, cand);
        return;
    }
    if (cand != s->pending) {
        s->pending = cand;
        cea_timer_reset(&s->pending_timer, now_ms);
        return;
    }
    if (!cea_timer_elapsed_sec(&s->pending_timer, now_ms, 1.0f))    /* CelDebounceSeconds */
        return;
    if (s->active != CEA_OBD_NONE)
        cea_errset_remove(errs, s->active);
    s->active = cand;
    if (s->active != CEA_OBD_NONE)
        cea_errset_add(errs, s->active);
}

void cea_cel_slow(cea_cel *c, const cea_cel_cfg *cfg, const cea_cel_in *in, cea_errset *errs,
                  p_u32 now_ms)
{
    if (!in->analog_should_work) {
        /* clearCurrentFaults */
        cea_cel_range *st[4];
        int i;

        st[0] = &c->battery;
        st[1] = &c->map;
        st[2] = &c->iat;
        st[3] = &c->tps;
        for (i = 0; i < 4; i++) {
            if (st[i]->active != CEA_OBD_NONE)
                cea_errset_remove(errs, st[i]->active);
            range_init(st[i]);
        }
        return;
    }
    update_range(&c->battery, errs, in->battery.ok, in->battery.v, CEA_SC(cfg->battery_min_x10, 10, 1),
                 CEA_SC(cfg->battery_max_x10, 10, 1), CEA_OBD_SYSTEM_VOLTAGE_LOW,
                 CEA_OBD_SYSTEM_VOLTAGE_MALFUNCTION, now_ms);
    update_range(&c->map, errs, in->map_raw_ok, in->map_v, CEA_SC(cfg->map_min_x50, 50, 1),
                 CEA_SC(cfg->map_max_x50, 50, 1), CEA_OBD_MAP_LOW, CEA_OBD_MAP_HIGH, now_ms);
    update_range(&c->iat, errs, in->iat_raw_ok, in->iat_v, CEA_SC(cfg->iat_min_x50, 50, 1),
                 CEA_SC(cfg->iat_max_x50, 50, 1), CEA_OBD_IAT_LOW, CEA_OBD_IAT_HIGH, now_ms);
    update_range(&c->tps, errs, in->tps_raw_ok, in->tps_v, CEA_SC(cfg->tps_min_x50, 50, 1),
                 CEA_SC(cfg->tps_max_x50, 50, 1), CEA_OBD_TPS1_PRIMARY_LOW, CEA_OBD_TPS1_PRIMARY_HIGH,
                 now_ms);
}

/* ---- MIL */
#define MIL_SHORT_MS 400.0f
#define MIL_LONG_MS 1500.0f
#define MIL_GAP_MS 400.0f
#define MIL_PRELUDE_MS 5000.0f
#define MIL_CODE_GAP_MS 2000.0f

void cea_mil_init(cea_mil *m)
{
    m->phase = CEA_MIL_IDLE;
    cea_timer_init(&m->timer);
    m->active_obd = 0;
    m->active_code = 0;
    m->divisor = 1;
    m->digit_place = 0;
    m->pulses_left = 0;
    m->ignition_on = 0;
    m->was_bench = 0;
    m->lamp = 0;
    m->diagnostic = 0;
    m->translator = 0;
}

void cea_mil_ignition(cea_mil *m, int on)
{
    m->ignition_on = on;
}

static void set_lamp(cea_mil *m, int on, int diagnostic)
{
    m->lamp = on;
    m->diagnostic = diagnostic;
}

/* the set as getErrorCodes() hands it out: used slots in order */
static int snapshot(const cea_errset *e, unsigned out[CEA_ERR_MAX])
{
    int i, n = 0;

    for (i = 0; i < e->count; i++)
        if (e->codes[i] != 0u)
            out[n++] = e->codes[i];
    return n;
}

static void start_pulse(cea_mil *m, p_u32 now)
{
    set_lamp(m, 1, 1);
    m->phase = CEA_MIL_PULSE;
    cea_timer_reset(&m->timer, now);
}

static void start_digit(cea_mil *m, p_u32 now)
{
    /* blinking follows the displayed number */
    m->pulses_left = (int)((m->active_code / m->divisor) % 10u);
    if (!m->translator)
        m->pulses_left++;               /* a raw OBD code can hold zeros: 0 blinks once */
    start_pulse(m, now);
}

static void start_code(cea_mil *m, unsigned code, p_u32 now)
{
    unsigned v;

    m->active_obd = code;
    m->divisor = 1;
    m->digit_place = 0;
    m->active_code = code;              /* no board translator: the OBD code itself */
    /* the most significant digit first */
    for (v = m->active_code; v >= 10u; v /= 10u) {
        m->divisor *= 10u;
        m->digit_place++;
    }
    start_digit(m, now);
}

static void start_next_code(cea_mil *m, const unsigned *codes, int n, p_u32 now)
{
    int i, next = 0;

    if (n == 0) {
        m->phase = CEA_MIL_IDLE;
        m->active_obd = 0;
        return;
    }
    for (i = 0; i < n; i++) {
        if (codes[i] == m->active_obd) {
            next = (i + 1) % n;
            break;
        }
    }
    start_code(m, codes[next], now);
}

void cea_mil_slow(cea_mil *m, const cea_errset *errs, int engine_stopped, int bench_active,
                  int bench_pin, p_u32 now)
{
    unsigned codes[CEA_ERR_MAX];
    int n, i, present, last;

    if (bench_active) {
        m->was_bench = 1;
        m->lamp = bench_pin ? 1 : 0;
        m->diagnostic = 0;
        return;
    }
    if (m->was_bench) {
        m->was_bench = 0;
        m->phase = CEA_MIL_IDLE;
        m->active_obd = 0;
    }
    if (!m->ignition_on) {
        m->phase = CEA_MIL_IDLE;
        m->active_obd = 0;
        set_lamp(m, 0, 0);
        return;
    }

    switch (m->phase) {
    case CEA_MIL_IDLE:
        n = snapshot(errs, codes);
        if (n == 0) {
            m->active_obd = 0;
            set_lamp(m, engine_stopped, 0);
            return;
        }
        /* codes are present: start with the steady lamp (startPrelude) */
        m->active_obd = 0;
        m->phase = CEA_MIL_PRELUDE;
        cea_timer_reset(&m->timer, now);
        set_lamp(m, 1, 1);
        break;

    case CEA_MIL_PRELUDE:
        if (!cea_timer_elapsed_ms(&m->timer, now, MIL_PRELUDE_MS))
            return;
        set_lamp(m, 0, 1);
        m->phase = CEA_MIL_CODE_GAP;
        cea_timer_reset(&m->timer, now);
        break;

    case CEA_MIL_CODE_GAP:
        if (!cea_timer_elapsed_ms(&m->timer, now, MIL_CODE_GAP_MS))
            return;
        n = snapshot(errs, codes);
        start_next_code(m, codes, n, now);
        break;

    case CEA_MIL_PULSE:
        if (cea_timer_elapsed_ms(&m->timer, now, m->digit_place % 2 == 0 ? MIL_SHORT_MS : MIL_LONG_MS)) {
            set_lamp(m, 0, 1);
            m->phase = CEA_MIL_GAP;
            cea_timer_reset(&m->timer, now);
        }
        break;

    case CEA_MIL_GAP:
        if (!cea_timer_elapsed_ms(&m->timer, now, MIL_GAP_MS))
            return;
        m->pulses_left--;
        if (m->pulses_left > 0) {
            start_pulse(m, now);
        } else if (m->divisor > 1u) {
            m->divisor /= 10u;
            m->digit_place--;
            start_digit(m, now);
        } else {
            /* the whole code is out: pause before the next one, or run the steady lamp
               again when wrapping to the first code */
            n = snapshot(errs, codes);
            set_lamp(m, 0, 1);
            present = 0;
            for (i = 0; i < n; i++)
                if (codes[i] == m->active_obd)
                    present = 1;
            last = n == 0 || codes[n - 1] == m->active_obd;
            if (!present || last) {
                m->phase = CEA_MIL_CODE_GAP_LAST;
                m->active_obd = 0;
            } else {
                m->phase = CEA_MIL_CODE_GAP;    /* the timer keeps running: the gap is part of the pause */
            }
        }
        break;

    case CEA_MIL_CODE_GAP_LAST:
        if (!cea_timer_elapsed_ms(&m->timer, now, MIL_CODE_GAP_MS))
            return;
        m->phase = CEA_MIL_IDLE;
        break;

    default:
        m->phase = CEA_MIL_IDLE;
        break;
    }
}

/* ---- GPPWM */
void cea_gp_init(cea_gp *g)
{
    int i;

    for (i = 0; i < CEA_GP_CHANNELS; i++) {
        g->ch[i].state = 0;
        g->ch[i].result = g->ch[i].x = g->ch[i].y = 0.0f;
        g->ch[i].pin = 0;
        g->ch[i].pwm_duty = 0.0f;
        g->out[i] = 0.0f;
    }
}

cea_val cea_gp_read(const cea_gp *g, const cea_val *axes, int axis)
{
    cea_val r;

    r.v = 0.0f;
    r.ok = 0;
    if (axis == CEA_GP_ZERO) {
        r.ok = 1;
    } else if (axis >= CEA_GP_OUT1 && axis <= CEA_GP_OUT4) {
        r.v = g->out[axis - CEA_GP_OUT1];
        r.ok = 1;
    } else if (axis > 0 && axis < CEA_GP_AXES) {
        r = axes[axis];
    }
    return r;
}

/* Map3D::getValue on the raw tune integers: the query is scaled to the bins' raw unit, the
   result back by the table's scale (loadBins x0.5, rpmBins x1, table x0.5) */
static float gp_table(const cea_gp_cfg *c, float x_rpm, float y_load)
{
    float lb[CEA_GP_N], rb[CEA_GP_N], rf, cf, ll, ul, lr, ur, left, right;
    int i, ri, ci;

    for (i = 0; i < CEA_GP_N; i++) {
        lb[i] = (float)c->load_bins[i];
        rb[i] = (float)c->rpm_bins[i];
    }
    cea_bin(y_load * 2.0f, lb, CEA_GP_N, &ri, &rf);
    cea_bin(x_rpm * 1.0f, rb, CEA_GP_N, &ci, &cf);
    ll = (float)c->table[ri * CEA_GP_N + ci];
    ul = (float)c->table[(ri + 1) * CEA_GP_N + ci];
    lr = (float)c->table[ri * CEA_GP_N + ci + 1];
    ur = (float)c->table[(ri + 1) * CEA_GP_N + ci + 1];
    left = ul * rf + ll * (1.0f - rf);
    right = ur * rf + lr * (1.0f - rf);
    return (right * cf + left * (1.0f - cf)) * 0.5f;
}

float cea_gp_set_output(cea_gp_ch *ch, const cea_gp_cfg *c, float result)
{
    if (c->pwm_frequency > 0u) {
        ch->pwm_duty = cea_clampf(0.0f, result / 100.0f, 1.0f);
        return result;
    }
    /* on/off with hysteresis */
    if (ch->state && result < (float)c->off_below_duty)
        ch->state = 0;
    else if (!ch->state && result > (float)c->on_above_duty)
        ch->state = 1;
    ch->pin = ch->state;
    return ch->state ? 100.0f : 0.0f;
}

void cea_gp_get_output(const cea_gp *g, const cea_gp_cfg *c, const cea_val *axes, cea_val board_override,
                       cea_gp_ch *r)
{
    cea_val xa = cea_gp_read(g, axes, c->rpm_axis);
    cea_val ya = cea_gp_read(g, axes, c->load_axis);
    float v;

    r->result = (float)c->duty_if_error;
    r->x = xa.ok ? xa.v : 0.0f;
    r->y = ya.ok ? ya.v : 0.0f;
    if (board_override.ok) {
        r->result = board_override.v;
        return;
    }
    if (!xa.ok || !ya.ok)
        return;                         /* no axis value: the error duty */
    v = gp_table(c, xa.v, ya.v);
    if (ce_fisnan(v))
        return;
    r->result = v;
}

void cea_gp_update_channel(cea_gp *g, int idx, const cea_gp_cfg *c, const cea_val *axes,
                           cea_val board_override)
{
    cea_gp_ch r;

    if (!c->pin_assigned) {
        g->ch[idx].result = g->ch[idx].x = g->ch[idx].y = 0.0f;
        g->out[idx] = 0.0f;
        return;
    }
    r.state = 0;
    r.pin = 0;
    r.pwm_duty = 0.0f;
    cea_gp_get_output(g, c, axes, board_override, &r);
    r.result = cea_gp_set_output(&g->ch[idx], c, r.result);
    g->ch[idx].result = r.result;
    g->ch[idx].x = r.x;
    g->ch[idx].y = r.y;
    /* rusEFI keeps the result in outputChannels.gppwmOutput[], a scaled_channel<uint8_t, 2>
     * (0.5 steps, 0..255 raw): the next channel reads that rounded value back as an axis
     * (GPPWM_GppwmOutput1..4). ch.result stays unrounded, as rusEFI's pin and PWM use it. */
    {
        p_s32 raw = ce_f2i_round(r.result * 2.0f);

        if (raw < 0L)
            raw = 0L;
        if (raw > 255L)
            raw = 255L;
        g->out[idx] = (float)raw * 0.5f;
    }
}

void cea_gp_update(cea_gp *g, const cea_gp_cfg c[CEA_GP_CHANNELS], const cea_val *axes)
{
    cea_val none;
    int i;

    none.v = 0.0f;
    none.ok = 0;
    for (i = 0; i < CEA_GP_CHANNELS; i++)
        cea_gp_update_channel(g, i, &c[i], axes, none);
}

/* ---- Harley ACR */
void cea_acr_init(cea_acr *a)
{
    a->active = 0;
    a->moved_recently = 0;
    a->pin1 = a->pin2 = 0;
}

int cea_acr_state(const cea_acr_cfg *c, const cea_acr_in *in)
{
    int moved = in->engine_moved_recently, rev;
    float wrapped;

    if (in->hold)
        return 1;
    if (!in->phase_ok)
        return moved;
    /* no sense wasting power on a stopped engine */
    if (!moved)
        return 0;
    if (in->board_state_set)
        return in->board_state;
    rev = in->sync_counter;
    if (rev > (int)c->revolutions)
        return 0;                       /* enough revolutions: done with ACR */
    if (rev == (int)c->revolutions) {
        /* the revolution where the valve closes part way: shut it mid-expansion */
        wrapped = in->phase > 360.0f ? in->phase - 360.0f : in->phase;
        return wrapped > (float)c->disable_phase ? 0 : 1;
    }
    return 1;
}

void cea_acr_slow(cea_acr *a, const cea_acr_cfg *c, const cea_acr_in *in)
{
    int s1 = 0, s2 = 0, any;

    if (!c->pin1_assigned) {
        a->active = 0;
        return;
    }
    a->moved_recently = in->engine_moved_recently;
    if (in->outputs_set) {
        s1 = in->out1;
        s2 = in->out2;
    } else {
        s1 = cea_acr_state(c, in);
        s2 = s1;
    }
    any = s1 || (c->pin2_assigned && s2);
    a->active = any;
    a->pin1 = s1;
    a->pin2 = s2;
}
