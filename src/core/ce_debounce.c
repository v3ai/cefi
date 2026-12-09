/* ce_debounce.c - debounce and ignition voltage gatekeeper (universal C). See
 * ce_debounce.h.
 * Translated from rusEFI firmware/hw_layer/debounce.cpp, signaldebounce.h,
 * ign_voltage_gatekeeper.h, controllers/ignition_controller.cpp and
 * libfirmware/util/src/timer.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: the list of buttons is an instance (ce_debounce_list) instead of a static
 * member; the timer is 32 bit microseconds; no console "debounce" command (ButtonDebounce::
 * debug prints); EFI_ACTIVE_CONFIGURATION_IN_FLASH variant of stopConfiguration omitted. */
#include "ce_debounce.h"
#include "ce_fmath.h"

#define LIST_LIMIT 10000        /* "dead stopConfigurationList?" */

void ce_dtimer_init(ce_dtimer *t)
{
    t->last = 0;
    t->never = 1;
}

void ce_dtimer_reset(ce_dtimer *t, p_u32 now_us)
{
    t->last = now_us;
    t->never = 0;
}

p_u32 ce_dtimer_elapsed_us(const ce_dtimer *t, p_u32 now_us)
{
    if (t->never) {
        return 0xFFFFFFFFUL;
    }
    return (p_u32)(now_us - t->last);
}

p_bool ce_dtimer_has_elapsed_us(const ce_dtimer *t, p_u32 now_us, float us)
{
    /* Like past has already passed... */
    if (us <= 0.0f) {
        return P_TRUE;
    }
    if (us >= 4294967295.0f) {
        return t->never ? P_TRUE : P_FALSE;
    }
    if (t->never) {
        return P_TRUE;
    }
    return ce_dtimer_elapsed_us(t, now_us) > ce_f2u(us);
}

p_bool ce_dtimer_has_elapsed_sec(const ce_dtimer *t, p_u32 now_us, float seconds)
{
    return ce_dtimer_has_elapsed_us(t, now_us, seconds * 1000.0f * 1000.0f);
}

/* ---- ButtonDebounce ---- */

void ce_debounce_zero(ce_debounce *d, const char *name)
{
    d->name = name;
    d->threshold_us = 0;
    ce_dtimer_init(&d->time_last);
    d->repo = 0;
    d->pin = 0;
    d->mode = 0;
    d->active_pin = CE_PIN_UNASSIGNED;
    d->active_mode = CE_PI_DEFAULT;
    d->stored_value = 0;
    d->inverted = 0;
    d->registered = 0;
    d->needs_pin_init = 1;
    d->next = 0;
}

void ce_debounce_init(ce_debounce *d, ce_debounce_list *list, ce_pinrepo *repo,
                      p_u32 threshold_ms, const p_u16 *pin, const int *mode, int inverted)
{
    /* We need to keep track of whether we have already been initialized: link us to the
     * list used to track instances, so that when the configuration changes they can be
     * looped through and updated. */
    if (!d->registered) {
        d->next = list->first;
        list->first = d;
    }
    /* Deviation: rusEFI resets timeLast and storedValue here only under EFI_UNIT_TEST;
     * cefi always does (a re-init after a configuration change starts from a clean state). */
    ce_dtimer_init(&d->time_last);
    d->stored_value = 0;
    d->threshold_us = threshold_ms * 1000UL;
    d->repo = repo;
    d->pin = pin;
    d->mode = mode;
    d->inverted = inverted;
    ce_debounce_start_config(d);
    d->registered = 1;
}

void ce_debounce_stop_config(ce_debounce *d)
{
    /* If the configuration has changed */
    if (*d->pin != d->active_pin || *d->mode != d->active_mode) {
        ce_pin_set_unused(d->repo, d->active_pin);
        d->needs_pin_init = 1;
    }
}

void ce_debounce_start_config(ce_debounce *d)
{
    if (d->needs_pin_init) {
        ce_pin_set_pad_mode(d->repo, d->name, *d->pin, ce_input_pad_mode(*d->mode));
        d->needs_pin_init = 0;
    }
    d->active_pin = *d->pin;
    d->active_mode = *d->mode;
}

void ce_debounce_stop_config_list(ce_debounce_list *list)
{
    ce_debounce *item = list->first;
    int n = 0;

    while (item && n++ < LIST_LIMIT) {
        ce_debounce_stop_config(item);
        item = item->next;
    }
}

void ce_debounce_start_config_list(ce_debounce_list *list)
{
    ce_debounce *item = list->first;
    int n = 0;

    while (item && n++ < LIST_LIMIT) {
        ce_debounce_start_config(item);
        item = item->next;
    }
}

p_bool ce_debounce_physical(ce_debounce *d)
{
    return (ce_pin_read(d->repo, d->active_pin) != 0) != (d->inverted != 0);
}

p_bool ce_debounce_read_state2(ce_debounce *d, p_u32 now_us, int value_within_threshold)
{
    int value;

    if (!ce_pin_valid(d->repo, *d->pin)) {
        return P_FALSE;
    }
    /* If it's been less than the threshold since we were last called */
    if (ce_dtimer_elapsed_us(&d->time_last, now_us) < d->threshold_us) {
        return value_within_threshold ? P_TRUE : P_FALSE;
    }
    value = ce_debounce_physical(d);
    /* Invert */
    if (d->active_mode == CE_PI_PULLUP) {
        value = !value;
    }
    if (value) {
        ce_dtimer_reset(&d->time_last, now_us);
    }
    return value ? P_TRUE : P_FALSE;
}

p_bool ce_debounce_read_event(ce_debounce *d, p_u32 now_us)
{
    d->stored_value = ce_debounce_read_state2(d, now_us, 0);
    return d->stored_value;
}

p_bool ce_debounce_read_state(ce_debounce *d, p_u32 now_us)
{
    /* storedValue is a class variable in rusEFI so a future long-press method can use it */
    d->stored_value = ce_debounce_read_state2(d, now_us, d->stored_value);
    return d->stored_value;
}

/* ---- SignalDebounce ---- */

void ce_sigdebounce_init(ce_sigdebounce *s, float debounce_seconds, int initial_state)
{
    ce_dtimer_init(&s->timer);
    s->period_s = debounce_seconds;
    s->state = initial_state ? 1 : 0;
}

void ce_sigdebounce_set(ce_sigdebounce *s, int new_state, p_u32 now_us)
{
    new_state = new_state ? 1 : 0;
    if (s->state == new_state) {
        ce_dtimer_reset(&s->timer, now_us);
    } else if (ce_dtimer_has_elapsed_sec(&s->timer, now_us, s->period_s)) {
        s->state = new_state;
        ce_dtimer_reset(&s->timer, now_us);
    }
}

p_bool ce_sigdebounce_get(const ce_sigdebounce *s)
{
    return s->state ? P_TRUE : P_FALSE;
}

/* ---- ignition voltage ---- */

p_bool ce_ign_voltage(ce_pinrepo *repo, const ce_ign_in *in)
{
    float ign;

    /* Digital pin has priority over analog inputs */
    if (repo && ce_pin_valid(repo, in->digital_pin)) {
        return ce_pin_read_mode(repo, in->digital_pin, in->digital_mode);
    }
    if (in->has_key_sensor) {
        ign = in->key_volts;            /* separate ignition sensing input */
    } else {
        ign = in->batt_volts;           /* ignition is ON while we are powered */
    }
    return ign > 6.0f ? P_TRUE : P_FALSE;
}

p_bool ce_ign_gate_have_voltage(ce_ign_gate *g, int with_voltage)
{
    g->last_event = CE_IGN_GATE_NOTHING;
    if (!with_voltage) {
        if (g->initialized) {
            g->last_event = CE_IGN_GATE_POWERLOSS;
            g->initialized = 0;
        } else {
            g->last_event = CE_IGN_GATE_NEEDS_BAT;
        }
    }
    return with_voltage ? P_TRUE : P_FALSE;
}

void ce_ign_in_defaults(ce_ign_in *in)
{
    in->digital_pin = CE_PIN_UNASSIGNED;
    in->digital_mode = CE_PI_DEFAULT;
    in->has_key_sensor = 0;
    in->key_volts = 0.0f;
    in->batt_volts = 0.0f;
}
