/* ce_stepper.c - stepper drivers and position controller (universal C). See ce_stepper.h.
 * Translated from rusEFI firmware/hw_layer/stepper.cpp and stepper_dual_hbridge.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: no thread; every pause (chThdSleepMicroseconds) is a resumable wait, so a step
 * is a small state machine and doIteration() a slice-by-slice one (ce_stepper_iterate).
 * The parking run no longer blocks for the whole run: it steps once per completed pause.
 * saveStepperPos() runs after every step as on rusEFI production code, through the
 * ce_stepper_store hook (backup RAM); without a store the position is not kept and loads
 * as 0 (rusEFI unit tests). waitForSlowAdc() is the platform's business. */
#include "ce_stepper.h"
#include "ce_math.h"
#include "ce_fmath.h"

int ce_steppause_run(ce_steppause *p, p_u32 now_us, p_u32 us)
{
    if (!p->active) {
        p->active = 1;
        p->until = now_us + us;
    }
    if (!ce_time_before(now_us, p->until)) {
        p->active = 0;
        return 1;
    }
    return 0;
}

float ce_step_reaction(float ms)
{
    return ms > 1.0f ? ms : 1.0f;       /* std::max(1.0f, ms) */
}

p_u32 ce_step_pause_us(float reaction_ms, int divisor)
{
    /* maxI(MS2US(1), (int)(MS2US(m_reactionTime)) / divisor) */
    p_s32 us = ce_f2i(reaction_ms * 1000.0f) / (divisor > 0 ? divisor : 1);

    return (p_u32)(us > 1000 ? us : 1000);
}

/* ---- step / direction ---- */

enum { SD_DIR = 0, SD_DIR_WAIT, SD_PULSE_HI, SD_PULSE_LO };

static int sd_pause(void *ctx, p_u32 now_us)
{
    ce_stepdir *s = (ce_stepdir *)ctx;
    return ce_steppause_run(&s->pause, now_us, ce_step_pause_us(s->reaction_ms, 1))
           ? CE_STEP_OK : CE_STEP_BUSY;
}

static int sd_step(void *ctx, int positive, p_u32 now_us)
{
    ce_stepdir *s = (ce_stepdir *)ctx;
    p_u32 us = ce_step_pause_us(s->reaction_ms, 1);

    positive = positive ? 1 : 0;
    for (;;) {
        switch (s->stage) {
        case SD_DIR:
            /* setDirection: compensate stepper motor inertia when it changes */
            if (positive != s->cur_dir) {
                s->stage = SD_DIR_WAIT;
                break;
            }
            ce_outpin_set(&s->dir, positive);
            /* pulse(): enable the stepper, STEP high */
            ce_outpin_set(&s->enable, 0);
            ce_outpin_set(&s->step, 1);
            s->stage = SD_PULSE_HI;
            break;
        case SD_DIR_WAIT:
            if (!ce_steppause_run(&s->pause, now_us, us)) {
                return CE_STEP_BUSY;
            }
            s->cur_dir = positive;
            ce_outpin_set(&s->dir, positive);
            ce_outpin_set(&s->enable, 0);
            ce_outpin_set(&s->step, 1);
            s->stage = SD_PULSE_HI;
            break;
        case SD_PULSE_HI:
            if (!ce_steppause_run(&s->pause, now_us, us)) {
                return CE_STEP_BUSY;
            }
            ce_outpin_set(&s->step, 0);
            s->stage = SD_PULSE_LO;
            break;
        default:
            if (!ce_steppause_run(&s->pause, now_us, us)) {
                return CE_STEP_BUSY;
            }
            ce_outpin_set(&s->enable, 1);       /* disable stepper */
            s->stage = SD_DIR;
            return CE_STEP_OK;
        }
    }
}

int ce_stepdir_init(ce_stepdir *s, ce_pinrepo *repo, p_u16 step_pin, p_u16 dir_pin,
                    int dir_mode, float reaction_ms, p_u16 enable_pin, int enable_mode)
{
    ce_outpin_zero(&s->dir, repo);
    ce_outpin_zero(&s->step, repo);
    ce_outpin_zero(&s->enable, repo);
    s->hw.ctx = s;
    s->hw.step = sd_step;
    s->hw.pause = sd_pause;
    s->hw.sleep = 0;
    s->reaction_ms = 5.0f;
    s->cur_dir = 0;
    s->stage = SD_DIR;
    s->pause.active = 0;
    s->pause.until = 0;
    if (!ce_pin_valid(repo, step_pin) || !ce_pin_valid(repo, dir_pin)) {
        return -1;
    }
    s->reaction_ms = ce_step_reaction(reaction_ms);
    (void)ce_outpin_init(&s->dir, "Stepper DIR", dir_pin, dir_mode);
    (void)ce_outpin_init(&s->step, "Stepper step", step_pin, CE_OM_DEFAULT);
    (void)ce_outpin_init(&s->enable, "Stepper EN", enable_pin, enable_mode);
    /* All pins must be 0 for correct hardware startup (e.g. stepper auto-disabling circuit) */
    ce_outpin_set(&s->enable, 1);       /* disable stepper */
    ce_outpin_set(&s->step, 0);
    ce_outpin_set(&s->dir, 0);
    s->cur_dir = 0;
    return 0;
}

/* ---- dual H-bridge ---- */

static const signed char phase_a[] = { 1, 1, -1, -1 };
static const signed char phase_b[] = { -1, 1, 1, -1 };
static const signed char micro_phases[] = {
    0,    20,  38,  56,  71,  83,  92,  98,
    100,  98,  92,  83,  71,  56,  38,  20,
    0,   -20, -38, -56, -71, -83, -92, -98,
   -100, -98, -92, -83, -71, -56, -38, -20
};
#define MAX_NUM_STEPS   8
#define TABLE_SIZE_MASK 31
/* both the phase degrees and duty cycle settings are in % */
#define PHASE_DUTY_DIVISOR (1.0f / (100.0f * 100.0f))

static int hb_update(ce_dualhb *h, float duty_mult)
{
    if (!h->a || !h->b) {
        return 0;
    }
    if (h->cfg.num_micro_steps > 1) {
        /* phase B is 90 degrees shifted (rusEFI adds the number of micro-steps here) */
        unsigned phase_b_idx = ((unsigned)h->phase + (unsigned)h->cfg.num_micro_steps) &
                               TABLE_SIZE_MASK;

        h->a->set(h->a->ctx, duty_mult * (float)micro_phases[h->phase]);
        h->b->set(h->b->ctx, duty_mult * (float)micro_phases[phase_b_idx]);
        return 1;
    }
    h->a->set(h->a->ctx, (float)phase_a[h->phase]);
    h->b->set(h->b->ctx, (float)phase_b[h->phase]);
    return 1;
}

enum { HB_START = 0, HB_MICRO, HB_MICRO_WAIT, HB_FULL_WAIT };

static int hb_step(void *ctx, int positive, p_u32 now_us)
{
    ce_dualhb *h = (ce_dualhb *)ctx;

    if (!h->a || !h->b) {
        return CE_STEP_FAIL;            /* not initialised */
    }
    for (;;) {
        switch (h->stage) {
        case HB_START:
            if (h->cfg.num_micro_steps > 1) {
                h->micro_i = h->cfg.num_micro_steps;
                h->stage = HB_MICRO;
            } else {
                /* Full-stepping uses the traditional "two phase on" drive model: "wave
                 * drive" (one phase on) has less torque. Step phase, wrapping. */
                if (positive) {
                    h->phase = (p_u8)((h->phase + 1u) & 0x03u);
                } else {
                    h->phase = (p_u8)((h->phase - 1u) & 0x03u);
                }
                (void)hb_update(h, 1.0f);
                h->stage = HB_FULL_WAIT;
            }
            break;
        case HB_MICRO: {
            float duty_mult = (float)h->cfg.max_duty_pct * PHASE_DUTY_DIVISOR;
            int incr = MAX_NUM_STEPS / h->cfg.num_micro_steps;

            if (!positive) {
                incr = -incr;
            }
            /* unsigned arithmetic: incr may be negative (table size is added first) */
            h->phase = (p_u8)(((unsigned)h->phase + (unsigned)(TABLE_SIZE_MASK + 1) +
                               (unsigned)incr) & (unsigned)TABLE_SIZE_MASK);
            (void)hb_update(h, duty_mult);
            h->stage = HB_MICRO_WAIT;
            break;
        }
        case HB_MICRO_WAIT:
            /* sleep 1/Nth of the pause time */
            if (!ce_steppause_run(&h->pause, now_us,
                                  ce_step_pause_us(h->reaction_ms, h->cfg.num_micro_steps))) {
                return CE_STEP_BUSY;
            }
            h->micro_i--;
            if (h->micro_i > 0) {
                h->stage = HB_MICRO;
            } else {
                h->stage = HB_START;
                return CE_STEP_OK;
            }
            break;
        default:
            if (!ce_steppause_run(&h->pause, now_us, ce_step_pause_us(h->reaction_ms, 1))) {
                return CE_STEP_BUSY;
            }
            h->stage = HB_START;
            return CE_STEP_OK;
        }
    }
}

static int hb_pause(void *ctx, p_u32 now_us)
{
    ce_dualhb *h = (ce_dualhb *)ctx;
    return ce_steppause_run(&h->pause, now_us, ce_step_pause_us(h->reaction_ms, 1))
           ? CE_STEP_OK : CE_STEP_BUSY;
}

static int hb_sleep(void *ctx, p_u32 now_us)
{
    ce_dualhb *h = (ce_dualhb *)ctx;

    if (!h->pause.active) {
        /* DualHBridgeStepper::sleep: drop to the minimum duty, then pause */
        int mn = h->cfg.min_duty_pct < h->cfg.max_duty_pct ? h->cfg.min_duty_pct
                                                          : h->cfg.max_duty_pct;
        (void)hb_update(h, (float)mn * PHASE_DUTY_DIVISOR);
    }
    return hb_pause(ctx, now_us);
}

int ce_dualhb_init(ce_dualhb *h, ce_dcmotor *motor_a, ce_dcmotor *motor_b,
                   float reaction_ms, const ce_dualhb_cfg *cfg)
{
    h->hw.ctx = h;
    h->hw.step = hb_step;
    h->hw.pause = hb_pause;
    h->hw.sleep = hb_sleep;
    h->a = motor_a;
    h->b = motor_b;
    h->cfg = *cfg;
    h->reaction_ms = ce_step_reaction(reaction_ms);
    h->phase = 0;
    h->stage = HB_START;
    h->micro_i = 0;
    h->pause.active = 0;
    h->pause.until = 0;
    /* efiAssertVoid(stepperNumMicroSteps <= maxNumSteps, "Invalid Stepping Mode") */
    if (cfg->num_micro_steps > MAX_NUM_STEPS || cfg->num_micro_steps < 0) {
        return -1;
    }
    return 0;
}

/* ---- the position controller ---- */

enum { ST_TOP = 0, ST_PARK, ST_STEP, ST_PAUSE, ST_SLEEP };

void ce_stepper_init(ce_stepper *m, ce_stepper_hw *hw, int total_steps,
                     const ce_stepper_cfg *cfg, const ce_stepper_store *store)
{
    m->hw = hw;
    m->cfg = *cfg;
    if (store) {
        m->store = *store;
    } else {
        m->store.ctx = 0;
        m->store.load = 0;
        m->store.save = 0;
    }
    m->total_steps = total_steps > 3 ? total_steps : 3;     /* maxI(3, totalSteps) */
    m->cur_pos = 0;
    m->target = 0.0f;
    m->initial_set = 0;
    m->busy = 0;
    m->state = ST_TOP;
    m->tgt = 0;
    m->incr = 0;
    m->park_i = 0;
    m->park_n = 0;
}

float ce_stepper_get_target(const ce_stepper *m)
{
    return m->target;
}

void ce_stepper_set_target(ce_stepper *m, float steps)
{
    /* When the IAC position value change is insignificant (lower than one step), leave
     * the poor valve alone */
    if (ce_fabs(m->target - steps) >= 1.0f) {
        m->target = steps;
    }
}

p_bool ce_stepper_is_busy(const ce_stepper *m)
{
    return m->busy;
}

static void save_pos(ce_stepper *m, int pos)
{
    if (m->store.save) {
        m->store.save(m->store.ctx, pos);
    }
}

static int load_pos(ce_stepper *m)
{
    return m->store.load ? m->store.load(m->store.ctx) : 0;
}

static void change_pos(ce_stepper *m, int positive)
{
    m->cur_pos += positive ? 1 : -1;
}

int ce_stepper_iterate(ce_stepper *m, const ce_stepper_env *env, p_u32 now_us)
{
    int r;

    for (;;) {
        switch (m->state) {
        case ST_TOP:
            m->tgt = (int)ce_f2i_round(m->target);
            if (!env->ign_voltage) {            /* stepper requires +12V */
                m->initial_set = 0;
                m->state = ST_PAUSE;
                break;
            }
            if (!m->initial_set) {
                /* setInitialPosition: try to get the saved stepper position */
                int force;

                m->cur_pos = load_pos(m);
                force = !env->engine_running && env->tps > CE_STEPPER_PARKING_TPS;
                if (m->cfg.force_parking_every_restart) {
                    force = 1;
                }
                if (m->cur_pos < 0 || force) {
                    /* reset the saved value, then park the motor in a known position:
                     * retracting the valve is safer (valves have been seen disassembling
                     * themselves while pushing too far out); extra steps compensate step
                     * skipping by some old motors */
                    save_pos(m, -1);
                    m->park_n = (int)ce_f2i_round(
                        (1.0f + (float)m->cfg.parking_extra_steps_pct / 100.0f) *
                        (float)m->total_steps);
                    m->park_i = 0;
                    m->state = ST_PARK;
                    break;
                }
                /* The initial target position corresponds to the saved stepper position.
                 * The idle controller starts later and sets a new target position. */
                ce_stepper_set_target(m, (float)m->cur_pos);
                m->initial_set = 1;
                return 1;
            }
            if (m->tgt == m->cur_pos) {
                m->state = ST_SLEEP;
                break;
            }
            m->busy = 1;
            m->incr = m->tgt > m->cur_pos;
            m->state = ST_STEP;
            break;
        case ST_PARK:
            if (m->park_i >= m->park_n) {
                /* set & save the zero stepper position after the parking completion */
                m->cur_pos = 0;
                save_pos(m, m->cur_pos);
                m->initial_set = 1;
                m->state = ST_TOP;
                return 1;
            }
            r = m->hw->step(m->hw->ctx, 0, now_us);
            if (r == CE_STEP_BUSY) {
                return 0;
            }
            if (r == CE_STEP_FAIL) {
                m->initial_set = 0;
                m->state = ST_TOP;
                return 1;
            }
            change_pos(m, 0);
            m->park_i++;
            break;
        case ST_STEP:
            r = m->hw->step(m->hw->ctx, m->incr, now_us);
            if (r == CE_STEP_BUSY) {
                return 0;
            }
            if (r == CE_STEP_OK) {
                change_pos(m, m->incr);
            }
            /* save the position to the backup register */
            save_pos(m, m->cur_pos);
            m->state = ST_TOP;
            return 1;
        case ST_PAUSE:
            r = m->hw->pause(m->hw->ctx, now_us);
            if (r == CE_STEP_BUSY) {
                return 0;
            }
            m->state = ST_TOP;
            return 1;
        default:
            r = m->hw->sleep ? m->hw->sleep(m->hw->ctx, now_us)
                             : m->hw->pause(m->hw->ctx, now_us);
            if (r == CE_STEP_BUSY) {
                return 0;
            }
            m->busy = 0;
            m->state = ST_TOP;
            return 1;
        }
    }
}

void ce_dualhb_cfg_defaults(ce_dualhb_cfg *c)
{
    c->num_micro_steps = 0;
    c->max_duty_pct = 0;
    c->min_duty_pct = 0;
}

void ce_stepper_cfg_defaults(ce_stepper_cfg *c)
{
    c->force_parking_every_restart = 1;
    c->parking_extra_steps_pct = 0;
}
