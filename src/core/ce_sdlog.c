/* ce_sdlog.c - SD card log control (universal C).
 * Translated from rusEFI firmware/hw_layer/sd_log_file_extension.h, the sdLoggerStart and
 * sdLoggerStop functions of firmware/hw_layer/mmc_card.cpp and
 * firmware/controllers/modules/sd_log_trigger/sd_log_trigger.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * Changes: the loggers behind a mode are hooks; the sensor values and the debounced
 * button level are parameters (rusEFI reads Sensor:: and ButtonDebounce); the Timer is a
 * microsecond stamp compared like Timer::hasElapsedUs (strictly greater); the pin
 * registration of onConfigurationChange is the platform's. */
#include "ce_sdlog.h"
#include "ce_math.h"

const char *ce_sdlog_extension(int mode)
{
    switch (mode) {
    case CE_SDLOG_TOOTH_BIN:
        return CE_SDLOG_DOT_TEETH_BIN;
    case CE_SDLOG_TOOTH_CSV:
        return CE_SDLOG_DOT_TEETH_CSV;
    default:
        return CE_SDLOG_DOT_MLG;
    }
}

void ce_sdlog_init(ce_sdlog *s, const ce_sdlog_hooks *h)
{
    s->h = *h;
    s->mode = CE_SDLOG_NONE;
    s->finalization_failed = P_FALSE;
    s->init_done = P_FALSE;
    s->failed = P_FALSE;
}

p_bool ce_sdlog_stop(ce_sdlog *s)
{
    if (s->finalization_failed)
        return P_FALSE;
    if (s->mode != CE_SDLOG_NONE && s->h.stop != NULL) {
        if (!s->h.stop(s->h.ctx, s->mode))
            return P_FALSE;
    }
    s->mode = CE_SDLOG_NONE;
    return P_TRUE;
}

p_bool ce_sdlog_start(ce_sdlog *s, int wanted)
{
    if (s->finalization_failed)
        return P_FALSE;
    if (s->mode != wanted) {
        if (!ce_sdlog_stop(s))
            return P_FALSE;
        s->init_done = P_FALSE;
        s->failed = P_FALSE;
        s->mode = wanted;
        if (s->h.start != NULL)
            s->h.start(s->h.ctx, wanted);
    }
    return P_TRUE;
}

/* ---- SdLogTrigger ---- */
void ce_sdtrig_defaults(ce_sdtrig_cfg *c)
{
    c->conditional = P_FALSE;
    c->start_rpm = 800;
    c->stop_rpm = 700;
    c->stop_delay_s = 30;
    c->min_tps = 0;
    c->min_map = 0;
    c->min_vss = 0;
    c->button_pin_valid = P_FALSE;
}

void ce_sdtrig_init(ce_sdtrig *t)
{
    t->logging = P_FALSE;
    t->state = CE_SDLOG_ST_DISABLED;
    t->stop_timer_us = 0;
    t->stop_timer_set = P_FALSE;
    t->last_button = P_FALSE;
}

p_bool ce_sdtrig_should_log(const ce_sdtrig *t)
{
    return (t->state == CE_SDLOG_ST_UNCONDITIONAL || t->state == CE_SDLOG_ST_ACTIVE ||
            t->state == CE_SDLOG_ST_STOP_DELAY) ? P_TRUE : P_FALSE;
}

/* Timer::hasElapsedSec */
static p_bool timer_elapsed(const ce_sdtrig *t, p_u32 now_us, p_u32 sec)
{
    p_u32 delta;
    if (sec == 0)
        return P_TRUE;                          /* "like past has already passed" */
    if (!t->stop_timer_set)
        return P_TRUE;                          /* Timer::init(): a long time ago */
    delta = ce_time_since(now_us, t->stop_timer_us);
    return delta > sec * 1000000u ? P_TRUE : P_FALSE;
}

void ce_sdtrig_slow(ce_sdtrig *t, const ce_sdtrig_cfg *c, float rpm, float tps, float map_kpa,
                    float vss_kph, p_bool button, p_u32 now_us)
{
    p_u32 start_rpm = c->start_rpm, stop_rpm = c->stop_rpm;
    p_bool secondary_ok;

    /* conditional logging off: always log. Reset the latch so that switching to
       conditional mode starts fresh instead of inheriting "on". */
    if (!c->conditional) {
        t->logging = P_FALSE;
        t->state = CE_SDLOG_ST_UNCONDITIONAL;
        return;
    }

    /* a configured toggle button takes precedence over the sensor conditions */
    if (c->button_pin_valid) {
        if (button && !t->last_button)
            t->logging = t->logging ? P_FALSE : P_TRUE;     /* toggle on the press */
        t->last_button = button;
        t->state = t->logging ? CE_SDLOG_ST_ACTIVE : CE_SDLOG_ST_BUTTON_OFF;
        return;
    }

    /* an invalid (non-hysteresis) config falls back to a single threshold */
    if (stop_rpm >= start_rpm)
        stop_rpm = start_rpm;

    /* secondary conditions gate the start only (0 = ignore that condition) */
    secondary_ok = ((c->min_tps == 0 || tps >= (float)c->min_tps) &&
                    (c->min_map == 0 || map_kpa >= (float)c->min_map) &&
                    (c->min_vss == 0 || vss_kph >= (float)c->min_vss)) ? P_TRUE : P_FALSE;

    if (rpm >= (float)start_rpm && secondary_ok)
        t->logging = P_TRUE;

    /* the stop delay counts once the rpm is below the stop threshold */
    if (rpm >= (float)stop_rpm) {
        t->stop_timer_us = now_us;
        t->stop_timer_set = P_TRUE;
    } else if (timer_elapsed(t, now_us, c->stop_delay_s)) {
        t->logging = P_FALSE;
    }

    if (t->logging)
        t->state = (rpm < (float)stop_rpm) ? CE_SDLOG_ST_STOP_DELAY : CE_SDLOG_ST_ACTIVE;
    else
        t->state = (rpm >= (float)start_rpm && !secondary_ok) ? CE_SDLOG_ST_WAIT_COND
                                                              : CE_SDLOG_ST_WAIT_RPM;
}
