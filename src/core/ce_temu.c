/* ce_temu.c - the trigger emulator (universal C). See ce_temu.h.
 * Translated from rusEFI firmware/controllers/trigger/trigger_emulator_algo.cpp and
 * controllers/system/timer/pwm_generator_logic.cpp at 4185dc5, (C) rusEFI contributors,
 * GPL v3. Comments marked "rusEFI:" name the C++ they stand for. */
#include <string.h>
#include "ce_temu.h"
#include "ce_math.h"
#include "ce_trig.h"
#include "ce_trigrf.h"
#include "ce_engine.h"
#include "ce_fmath.h"

#define ITER_LIMIT_FLOAT 838u      /* rusEFI: iterations that keep 0.01 % timing precision */
#define BEHIND_US 10000L           /* rusEFI: MS2NT(10), "very behind schedule" */

int ce_temu_prev_index(int current, int size)
{
    /* deviation: rusEFI never plays an empty waveform; here a shape can be emptied under
       the emulator (ce_tw_reset, ce_trig_init), so a size <= 0 must not divide by zero */
    if (size <= 0)
        return 0;
    return (current + size - 1) % size;
}

p_bool ce_temu_need_event(const ce_tw *s, int index, int wheel)
{
    int prev;

    if (s->phase_count <= 0 || index < 0 || index >= s->phase_count)
        return P_FALSE;                    /* deviation: empty waveform, no event */
    prev = ce_temu_prev_index(index, s->phase_count);
    return ce_tw_channel_state(s, wheel, prev) != ce_tw_channel_state(s, wheel, index);
}

void ce_temu_init(ce_temu *m, const ce_tw *crank, const ce_tw *cam0, const ce_tw *cam1)
{
    int i;

    memset(m, 0, sizeof(*m));
    m->ch[0].shape = crank;
    m->ch[1].shape = cam0;
    m->ch[2].shape = cam1;
    m->op_mode = crank != 0 ? crank->mode : CE_OM_NONE;
    for (i = 0; i < CE_TEMU_CHANNELS; i++)
        m->ch[i].active = m->ch[i].shape != 0 && ce_tw_size(m->ch[i].shape) > 0;
}

void ce_temu_init_trig(ce_temu *m, const struct ce_trig *t)
{
    ce_temu_init(m, &t->rf.s, &t->rf.cam.vvt_shape[0], &t->rf.cam.vvt_shape[1]);
}

/* rusEFI: getRpmMultiplier: the crank waveform's cycle in crank turns, per engine cycle */
static float rpm_multiplier(int mode)
{
    if (mode == CE_OM_TWO_STROKE)
        return 1.0f;   /* unit test coverage runs with 2 too, "HW CI insists that we have '1'" */
    return (float)ce_tcam_crank_divider(mode) / 2.0f;
}

int ce_temu_set_rpm(ce_temu *m, int rpm, p_u32 now_us)
{
    int c;

    if (rpm < 0 || rpm > CE_TEMU_MAX_RPM)
        return -1;                     /* rusEFI: "emulator RPM out of range" */
    m->rpm = rpm;
    for (c = 0; c < CE_TEMU_CHANNELS; c++) {
        ce_temu_ch *h = &m->ch[c];
        float old = h->period_us;
        if (rpm == 0) {
            h->period_us = 0.0f;       /* NaN: paused */
        } else {
            /* use 0.5 multiplier for cam */
            float mult = c == 0 ? rpm_multiplier(m->op_mode) : 0.5f;
            float per_second = (float)rpm * mult / 60.0f;
            h->period_us = 1000000.0f / per_second;
        }
        /* Deviation: a channel that was paused starts again at a cycle start */
        if (m->running && h->active && old <= 0.0f && h->period_us > 0.0f) {
            h->phase = 0;
            h->force_start = P_TRUE;
            h->t_next = now_us;
        }
    }
    return 0;
}

void ce_temu_start(ce_temu *m, p_bool direct, p_u32 now_us)
{
    int c;

    /* rusEFI: startSimulatedTriggerSignal does nothing a second time */
    if (!m->running) {
        for (c = 0; c < CE_TEMU_CHANNELS; c++) {
            ce_temu_ch *h = &m->ch[c];
            h->active = h->shape != 0 && ce_tw_size(h->shape) > 0;
            h->phase = 0;
            h->safe_period_us = -1.0f;       /* safe.periodNt = -1: re-initialise the loop */
            h->iteration = -1;
            h->t_next = now_us;
            h->force_start = P_FALSE;
            h->level[0] = h->level[1] = P_FALSE;
        }
        /* the speed (setTriggerEmulatorRPM(triggerSimulatorRpm)) */
        (void)ce_temu_set_rpm(m, m->rpm, now_us);
        m->running = P_TRUE;
    }
    m->direct = direct;
}

void ce_temu_stop(ce_temu *m)
{
    int c;

    m->direct = P_FALSE;
    m->running = P_FALSE;
    for (c = 0; c < CE_TEMU_CHANNELS; c++)
        m->ch[c].active = P_FALSE;
}

void ce_temu_reload(ce_temu *m)
{
    int c;

    for (c = 0; c < CE_TEMU_CHANNELS; c++) {
        ce_temu_ch *h = &m->ch[c];
        h->phase = 0;
        h->safe_period_us = -1.0f;           /* this causes loop re-initialization */
        h->force_start = P_TRUE;
    }
}

/* the channel plays now */
static p_bool playing(const ce_temu *m, int c)
{
    /* deviation: an emptied waveform (cam mode off, trigger re-initialised) does not play */
    return m->running && m->ch[c].active && m->ch[c].period_us > 0.0f &&
           m->ch[c].shape != 0 && ce_tw_size(m->ch[c].shape) > 0;
}

static p_bool before(p_u32 a, p_u32 b)           /* a is earlier than b, modulo 2^32 */
{
    return (p_u32)(a - b) > 0x7FFFFFFFu;
}

p_bool ce_temu_next(const ce_temu *m, p_u32 *when_us)
{
    int c;
    p_bool any = P_FALSE;

    for (c = 0; c < CE_TEMU_CHANNELS; c++) {
        if (!playing(m, c))
            continue;
        if (!any || before(m->ch[c].t_next, *when_us))
            *when_us = m->ch[c].t_next;
        any = P_TRUE;
    }
    return any;
}

/* rusEFI: PwmConfig::handleCycleStart (the part that restarts the cycle) */
static void cycle_start(ce_temu_ch *h)
{
    float limit_f = 4294967295.0f / h->period_us;
    p_u32 limit = ce_f2u(limit_f) - 2u;          /* iterations that do not overflow a u32 */

    if (limit > ITER_LIMIT_FLOAT)
        limit = ITER_LIMIT_FLOAT;
    /* (period_us <= 0 never gets here) */
    if (h->force_start || h->safe_period_us < h->period_us || h->safe_period_us > h->period_us ||
        (h->iteration >= 0 && (p_u32)h->iteration == limit)) {
        /* period length has changed - we need to reset internal state */
        h->start = h->t_next;             /* rusEFI: getTimeNowNt(), here the scheduled time */
        h->iteration = 0;
        h->safe_period_us = h->period_us;
        h->force_start = P_FALSE;
    }
}

/* rusEFI: PwmConfig::togglePwmState for waveform c, with the emulator's callback
   (emulatorApplyPinState: handleEmulatorCallback, applyPinState). Returns the number of
   events written to out (0..2). */
static int toggle(ce_temu *m, int c, p_u32 now_us, ce_temu_ev *out)
{
    ce_temu_ch *h = &m->ch[c];
    const ce_tw *s = h->shape;
    int count = s->phase_count, cb, w, n = 0;
    p_u32 at = h->t_next, next;
    float sw;

    if (count <= 0)                    /* deviation: emptied waveform, nothing to toggle */
        return 0;

    /* the waveform may have been rebuilt with fewer phases without ce_temu_reload: treat a
       phase past the end as a cycle start (rusEFI polls the waveform version instead) */
    if (h->phase >= count) {
        h->phase = 0;
        h->force_start = P_TRUE;
    }
    if (h->phase == 0)
        cycle_start(h);
    /* callback state index is offset by one */
    cb = h->phase == 0 ? count - 1 : h->phase - 1;
    for (w = 0; w < CE_TEMU_WAVES; w++) {
        p_bool lvl = ce_tw_channel_state(s, w, cb) != 0;
        if (ce_temu_need_event(s, cb, w)) {
            out[n].time = at;
            out[n].channel = c;
            out[n].wheel = w;
            out[n].rise = lvl;
            /* rusEFI: handleVvtCamSignal(.., INDEX_BY_BANK_CAM(channel - 1, i)) */
            out[n].input = c == 0 ? w : (c - 1) * CE_TCAM_CAMS + w;
            n++;
            m->events++;
        }
        h->level[w] = lvl;              /* applyPinState */
    }
    /* rusEFI: getNextSwitchTimeNt */
    sw = s->switch_time[h->phase];
    next = h->start + ce_f2u(((float)h->iteration + sw) * h->safe_period_us);
    h->t_next = next;
    h->phase++;
    /* if we're very far behind schedule, restart the cycle fresh to avoid scheduling a
       huge pile of events all at once */
    if (ce_time_before(next, now_us) && now_us - next > (p_u32)BEHIND_US) {
        h->phase = 0;
        h->iteration++;
        h->force_start = P_TRUE;
        h->t_next = now_us;
    } else if (h->phase >= count) {
        h->phase = 0;
        h->iteration++;
    }
    return n;
}

int ce_temu_step(ce_temu *m, p_u32 now_us, ce_temu_ev *out, int max)
{
    int n = 0, c, best;

    if (max > CE_TEMU_MAX_EVENTS)
        max = CE_TEMU_MAX_EVENTS;
    while (max - n >= CE_TEMU_WAVES) {
        best = -1;
        for (c = 0; c < CE_TEMU_CHANNELS; c++) {
            if (!playing(m, c) || before(now_us, m->ch[c].t_next))
                continue;                        /* not due */
            if (best < 0 || before(m->ch[c].t_next, m->ch[best].t_next))
                best = c;
        }
        if (best < 0)
            break;
        n += toggle(m, best, now_us, out + n);
    }
    return n;
}

p_bool ce_temu_level(const ce_temu *m, int channel, int wheel)
{
    if (channel < 0 || channel >= CE_TEMU_CHANNELS || wheel < 0 || wheel >= CE_TEMU_WAVES)
        return P_FALSE;
    return m->ch[channel].level[wheel];
}

/* rusEFI: handleEmulatorCallback flips each edge by invertPrimaryTriggerSignal (wheel 0) /
   invertSecondaryTriggerSignal (wheel 1), and handleShaftSignal flips it again, so the
   decoder sees the shape unchanged. cefi's ce_trig_edge flips once, so for the crank
   channel the level is flipped here first and the two cancel. Deviation: rusEFI also
   flips the cam channels' edges (and nothing flips them back); that looks unintended and
   is not copied: cam signals are played as the shape has them. */
static int crank_level(const ce_trig *t, const ce_temu_ev *ev)
{
    int lv = ev->rise ? 1 : 0;

    if (ev->wheel >= 0 && ev->wheel < 2)
        lv ^= t->invert[ev->wheel];
    return lv;
}

int ce_temu_feed_trig(struct ce_trig *t, const ce_temu_ev *ev)
{
    if (ev->channel == 0)
        return ce_trig_edge(t, ev->wheel, crank_level(t, ev), ev->time);
    ce_trigrf_cam_front(t, ev->input, ev->rise ? 1 : 0, ev->time);
    return 0;
}

int ce_temu_feed(struct ce_engine *e, const ce_temu_ev *ev)
{
    if (ev->channel == 0)
        return ce_engine_stim_edge(e, ev->wheel, crank_level(&e->trig, ev), ev->time);
    ce_engine_cam_front(e, ev->input, ev->rise ? 1 : 0, ev->time);
    return 0;
}

void ce_temu_stimulator(ce_temu *m, struct ce_engine *e, int mode, p_u32 now_us)
{
    /* rusEFI: enableTriggerStimulator / enableExternalTriggerStimulator /
       disableTriggerStimulator (the console's self_stimulation and ext_stimulation, the
       TS_TRIGGER_STIMULATOR_* and TS_EXTERNAL_TRIGGER_STIMULATOR_ENABLE commands) */
    if (mode == CE_TEMU_SELF || mode == CE_TEMU_EXTERNAL)
        ce_temu_start(m, mode == CE_TEMU_SELF, now_us);
    else
        ce_temu_stop(m);
    if (e != 0)
        ce_engine_self_stim(e, m->direct);
}

int ce_temu_lua_rpm(ce_temu *m, struct ce_engine *e, int rpm, p_u32 now_us)
{
    /* rusEFI: the Lua function selfStimulateRPM */
    if (rpm < 1) {
        ce_temu_stimulator(m, e, CE_TEMU_OFF, now_us);
        return 0;
    }
    if (!m->direct)
        ce_temu_stimulator(m, e, CE_TEMU_SELF, now_us);
    return ce_temu_set_rpm(m, rpm, now_us);
}
