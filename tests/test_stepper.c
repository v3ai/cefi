/* test_stepper.c - stepper position controller, step/direction and dual H-bridge drivers.
 * Translated from rusEFI unit_tests/tests/actuators/test_stepper.cpp (Stepper.
 * IgnoreSmallChanges), test_idle_hardware.cpp (StepDirStepperIdle,
 * HbridgeStepperIdleDrivesDcPoolSlots, RawOutputStepperIdleDrivesDcPoolSlots: the motor
 * movement part) and test_setting_diagnostics.cpp (StepperSteppingMode) at 4185dc5, with
 * rusEFI's numbers. rusEFI's pauses are no-ops in unit tests, so one doIteration() ends
 * in one call there; here a pause is a resumable wait and run_iteration() calls
 * ce_stepper_iterate() with the clock moving until it reports the iteration complete.
 * The micro-step, timing, parking and sleep tests are cefi's own, written from stepper.cpp
 * and stepper_dual_hbridge.cpp. */
#include <string.h>
#include "t.h"
#include "ce_stepper.h"

static int feq(float a, float b)
{
    float d = a - b;
    return d < 0.00001f && d > -0.00001f;
}

/* ---- fake DC motors that log every duty ---- */

#define LOG_N 512

typedef struct fmotor {
    ce_dcmotor m;
    float duty;
    float hist[LOG_N];
    p_u32 when[LOG_N];
    int n;
} fmotor;

static p_u32 g_now;

static int fmo_set(void *ctx, float d)
{
    fmotor *f = (fmotor *)ctx;

    f->duty = d;
    if (f->n < LOG_N) {
        f->hist[f->n] = d;
        f->when[f->n] = g_now;
        f->n++;
    }
    return 0;
}

static float fmo_get(void *ctx)
{
    return ((fmotor *)ctx)->duty;
}

static void fmo_disable(void *ctx, const char *msg)
{
    (void)ctx;
    (void)msg;
}

static void fmo_enable(void *ctx)
{
    (void)ctx;
}

static void fmo_init(fmotor *f)
{
    memset(f, 0, sizeof(*f));
    f->m.ctx = f;
    f->m.set = fmo_set;
    f->m.get = fmo_get;
    f->m.disable = fmo_disable;
    f->m.enable = fmo_enable;
}

/* one doIteration(): call until it is complete; returns the number of slices */
static int run_iteration(ce_stepper *m, const ce_stepper_env *env)
{
    int slices = 0;

    for (;;) {
        slices++;
        if (ce_stepper_iterate(m, env, g_now)) {
            return slices;
        }
        g_now += 1000;          /* the 1 kHz loop */
        if (slices > 100000) {
            t_check(0, "iteration never ends", __FILE__, __LINE__);
            return slices;
        }
    }
}

static const ce_stepper_env ENV_OK = { 1, 0, 0.0f };

/* ---- Stepper.IgnoreSmallChanges ---- */

static void test_ignore_small(void)
{
    ce_stepper m;
    ce_stepper_hw hw;
    ce_stepper_cfg cfg;
    float initial;

    memset(&hw, 0, sizeof(hw));
    cfg.force_parking_every_restart = 0;
    cfg.parking_extra_steps_pct = 0;
    ce_stepper_init(&m, &hw, 200, &cfg, 0);
    ce_stepper_set_target(&m, 10.0f);
    /* record the initial reported position */
    initial = ce_stepper_get_target(&m);
    CHECK(feq(initial, 10.0f));
    /* small changes should be ignored */
    ce_stepper_set_target(&m, 10.5f);
    CHECK(feq(initial, ce_stepper_get_target(&m)));
    ce_stepper_set_target(&m, 9.5f);
    CHECK(feq(initial, ce_stepper_get_target(&m)));
    /* change of >= 1 should cause a change */
    ce_stepper_set_target(&m, 11.5f);
    CHECK(feq(11.5f, ce_stepper_get_target(&m)));
    /* now go back the other way */
    ce_stepper_set_target(&m, 9.5f);
    CHECK(feq(9.5f, ce_stepper_get_target(&m)));
    /* total steps at least 3 */
    ce_stepper_init(&m, &hw, 1, &cfg, 0);
    EQ(m.total_steps, 3);
    ce_stepper_init(&m, &hw, 3000, &cfg, 0);
    EQ(m.total_steps, 3000);
}

/* ---- the dual H-bridge idle scenario (runHbridgeStepperIdleScenario) ---- */

static void expect_phase(const fmotor *a, const fmotor *b, int phase)
{
    static const float pa[] = { 1, 1, -1, -1 };
    static const float pb[] = { -1, 1, 1, -1 };

    CHECK(feq(pa[phase & 3], a->duty));
    CHECK(feq(pb[phase & 3], b->duty));
}

static void test_hbridge_idle(void)
{
    fmotor a, b;
    ce_dualhb hb;
    ce_dualhb_cfg hcfg;
    ce_stepper m;
    ce_stepper_cfg cfg;
    int step, k;

    g_now = 0;
    fmo_init(&a);
    fmo_init(&b);
    hcfg.num_micro_steps = 0;           /* STEPPER_FULL */
    hcfg.max_duty_pct = 100;
    hcfg.min_duty_pct = 100;
    EQ(ce_dualhb_init(&hb, &a.m, &b.m, 5.0f, &hcfg), 0);
    /* force deterministic parking so the test does not depend on the saved position */
    cfg.force_parking_every_restart = 1;
    cfg.parking_extra_steps_pct = 0;
    ce_stepper_init(&m, &hb.hw, 4, &cfg, 0);

    /* motors untouched until the first iteration */
    CHECK(feq(a.duty, 0.0f));
    CHECK(feq(b.duty, 0.0f));
    EQ(a.n, 0);

    /* first iteration parks the valve: idleStepperTotalSteps reverse steps back to phase 0 */
    k = run_iteration(&m, &ENV_OK);
    EQ(m.cur_pos, 0);
    expect_phase(&a, &b, 0);
    /* 4 steps of one reaction time (5 ms) each, 1 ms slices */
    CHECK(k >= 4 * 5);

    /* applyIACposition(100): the target is idleStepperTotalSteps */
    ce_stepper_set_target(&m, 1.0f * 4.0f);
    CHECK(feq(4.0f, ce_stepper_get_target(&m)));

    /* each iteration advances the quadrature sequence by exactly one step */
    for (step = 1; step <= 4; step++) {
        (void)run_iteration(&m, &ENV_OK);
        EQ(m.cur_pos, step);
        expect_phase(&a, &b, step);
        CHECK(ce_stepper_is_busy(&m));
    }

    /* once on target the motor goes to sleep and reports not busy */
    (void)run_iteration(&m, &ENV_OK);
    EQ(m.cur_pos, 4);
    CHECK(!ce_stepper_is_busy(&m));

    /* the full-step "two phase on" sequence, every value logged: parking went 3, 2, 1, 0
     * then 1, 2, 3, 0 forward, then the sleeping update at phase 0 */
    EQ(a.n, 4 + 4 + 1);
    {
        static const float seq_a[9] = { -1, -1, 1, 1, 1, -1, -1, 1, 1 };
        static const float seq_b[9] = { -1, 1, 1, -1, 1, 1, -1, -1, -1 };
        int i;

        for (i = 0; i < 9; i++) {
            CHECK(feq(a.hist[i], seq_a[i]));
            CHECK(feq(b.hist[i], seq_b[i]));
            t_mix_u32((p_u32)(a.hist[i] * 100.0f + 100.0f));
        }
    }

    /* a position change that is not a whole step is ignored: the motor stays asleep */
    ce_stepper_set_target(&m, 4.4f);
    (void)run_iteration(&m, &ENV_OK);
    EQ(m.cur_pos, 4);
    /* the target 5.5 rounds away from zero to 6 (efiRound) */
    ce_stepper_set_target(&m, 5.5f);
    (void)run_iteration(&m, &ENV_OK);
    EQ(m.cur_pos, 5);
    ce_stepper_set_target(&m, 5.0f);       /* a change of 0.5: ignored, still heading to 6 */
    (void)run_iteration(&m, &ENV_OK);
    EQ(m.cur_pos, 6);
    expect_phase(&a, &b, 6);
    ce_stepper_set_target(&m, 0.0f);
    for (k = 0; k < 6; k++) {
        (void)run_iteration(&m, &ENV_OK);
    }
    EQ(m.cur_pos, 0);
    expect_phase(&a, &b, 0);
}

/* ---- initial position, parking, voltage ---- */

typedef struct fhw {
    ce_stepper_hw hw;
    int steps, pauses, sleeps;
    int dirs[600];
    int fail_at;                /* the n-th step (1 based) fails, 0 = never */
    int busy_calls;
} fhw;

static int fhw_step(void *ctx, int positive, p_u32 now)
{
    fhw *f = (fhw *)ctx;

    (void)now;
    f->steps++;
    if (f->steps <= 600) {
        f->dirs[f->steps - 1] = positive;
    }
    return (f->fail_at && f->steps == f->fail_at) ? CE_STEP_FAIL : CE_STEP_OK;
}

static int fhw_pause(void *ctx, p_u32 now)
{
    fhw *f = (fhw *)ctx;
    (void)now;
    f->pauses++;
    return CE_STEP_OK;
}

static int fhw_sleep(void *ctx, p_u32 now)
{
    fhw *f = (fhw *)ctx;
    (void)now;
    f->sleeps++;
    return CE_STEP_OK;
}

static void fhw_init(fhw *f)
{
    memset(f, 0, sizeof(*f));
    f->hw.ctx = f;
    f->hw.step = fhw_step;
    f->hw.pause = fhw_pause;
    f->hw.sleep = fhw_sleep;
}

typedef struct store {
    int pos;                    /* -1: no data */
    int saves[64];
    int nsaves;
} store;

static int st_load(void *ctx)
{
    return ((store *)ctx)->pos;
}

static void st_save(void *ctx, int pos)
{
    store *s = (store *)ctx;

    s->pos = pos;
    if (s->nsaves < 64) {
        s->saves[s->nsaves++] = pos;
    }
}

static void test_initial_position(void)
{
    fhw f;
    store s;
    ce_stepper_store ss;
    ce_stepper m;
    ce_stepper_cfg cfg;
    ce_stepper_env env;
    int i;

    ss.ctx = &s;
    ss.load = st_load;
    ss.save = st_save;
    cfg.force_parking_every_restart = 0;
    cfg.parking_extra_steps_pct = 20;

    /* no saved position (-1): park total steps + 20 %: 10 * 1.2 = 12 reverse steps */
    fhw_init(&f);
    memset(&s, 0, sizeof(s));
    s.pos = -1;
    ce_stepper_init(&m, &f.hw, 10, &cfg, &ss);
    env = ENV_OK;
    (void)run_iteration(&m, &env);
    EQ(f.steps, 12);
    for (i = 0; i < 12; i++) {
        EQ(f.dirs[i], 0);
    }
    EQ(m.cur_pos, 0);
    EQ(s.nsaves, 2);
    EQ(s.saves[0], -1);                 /* reset first, then the parked zero */
    EQ(s.saves[1], 0);
    CHECK(m.initial_set);
    CHECK(!ce_stepper_is_busy(&m));

    /* extra steps are rounded: 3 * 1.5 = 4.5 -> 5 */
    cfg.parking_extra_steps_pct = 50;
    fhw_init(&f);
    s.pos = -1;
    ce_stepper_init(&m, &f.hw, 3, &cfg, &ss);
    (void)run_iteration(&m, &env);
    EQ(f.steps, 5);
    cfg.parking_extra_steps_pct = 20;

    /* a saved position is trusted: no parking, the target follows it */
    fhw_init(&f);
    memset(&s, 0, sizeof(s));
    s.pos = 7;
    ce_stepper_init(&m, &f.hw, 10, &cfg, &ss);
    (void)run_iteration(&m, &env);
    EQ(f.steps, 0);
    EQ(m.cur_pos, 7);
    CHECK(feq(ce_stepper_get_target(&m), 7.0f));
    EQ(s.nsaves, 0);

    /* the throttle pressed at start while the engine is not running forces parking */
    fhw_init(&f);
    memset(&s, 0, sizeof(s));
    s.pos = 7;
    env.tps = 90.0f;                    /* not above the 90 % threshold */
    ce_stepper_init(&m, &f.hw, 10, &cfg, &ss);
    (void)run_iteration(&m, &env);
    EQ(f.steps, 0);
    fhw_init(&f);
    s.pos = 7;
    env.tps = 90.5f;
    ce_stepper_init(&m, &f.hw, 10, &cfg, &ss);
    (void)run_iteration(&m, &env);
    EQ(f.steps, 12);
    EQ(m.cur_pos, 0);
    /* ... but not if the engine is running */
    fhw_init(&f);
    s.pos = 7;
    env.engine_running = 1;
    ce_stepper_init(&m, &f.hw, 10, &cfg, &ss);
    (void)run_iteration(&m, &env);
    EQ(f.steps, 0);
    env = ENV_OK;

    /* stepperForceParkingEveryRestart */
    cfg.force_parking_every_restart = 1;
    fhw_init(&f);
    s.pos = 7;
    ce_stepper_init(&m, &f.hw, 10, &cfg, &ss);
    (void)run_iteration(&m, &env);
    EQ(f.steps, 12);
    cfg.force_parking_every_restart = 0;

    /* a step that fails while parking leaves the initial position unset: next time again */
    fhw_init(&f);
    f.fail_at = 4;
    s.pos = -1;
    ce_stepper_init(&m, &f.hw, 10, &cfg, &ss);
    (void)run_iteration(&m, &env);
    EQ(f.steps, 4);
    CHECK(!m.initial_set);
    f.fail_at = 0;
    (void)run_iteration(&m, &env);
    CHECK(m.initial_set);
    EQ(m.cur_pos, 0);

    /* no +12 V: no stepping, the hardware pauses and the initial position is forgotten;
     * with voltage back it is loaded from the store again (the engine may have moved it) */
    fhw_init(&f);
    memset(&s, 0, sizeof(s));
    s.pos = 5;
    ce_stepper_init(&m, &f.hw, 10, &cfg, &ss);
    (void)run_iteration(&m, &env);
    EQ(m.cur_pos, 5);
    env.ign_voltage = 0;
    ce_stepper_set_target(&m, 9.0f);
    (void)run_iteration(&m, &env);
    EQ(f.pauses, 1);
    EQ(f.steps, 0);
    CHECK(!m.initial_set);
    env.ign_voltage = 1;
    s.pos = 6;
    (void)run_iteration(&m, &env);
    EQ(m.cur_pos, 6);
    /* initialPositionSet: the target follows the saved position again (setTargetPosition(m_currentPosition)) */
    CHECK(feq(ce_stepper_get_target(&m), 6.0f));
    ce_stepper_set_target(&m, 9.0f);

    /* normal stepping direction, position saved after every step (production behaviour) */
    (void)run_iteration(&m, &env);
    EQ(f.steps, 1);
    EQ(f.dirs[0], 1);
    EQ(m.cur_pos, 7);
    EQ(s.pos, 7);
    ce_stepper_set_target(&m, 2.0f);
    (void)run_iteration(&m, &env);
    EQ(f.dirs[1], 0);
    EQ(m.cur_pos, 6);
    EQ(s.pos, 6);
    /* a failing step does not move the position, but it is still saved */
    f.fail_at = f.steps + 1;
    (void)run_iteration(&m, &env);
    EQ(m.cur_pos, 6);
    EQ(s.pos, 6);
    /* at the target the hardware sleeps */
    ce_stepper_set_target(&m, 6.0f);
    f.fail_at = 0;
    f.sleeps = 0;
    (void)run_iteration(&m, &env);
    EQ(f.sleeps, 1);
    CHECK(!ce_stepper_is_busy(&m));
    /* a hardware without a sleep mode pauses instead */
    f.hw.sleep = 0;
    f.pauses = 0;
    (void)run_iteration(&m, &env);
    EQ(f.pauses, 1);
    t_mix_u32((p_u32)m.cur_pos);
}

/* ---- dual H-bridge: micro-stepping, sleeping, init ---- */

static void test_micro_steps(void)
{
    fmotor a, b;
    ce_dualhb hb;
    ce_dualhb_cfg hcfg;
    ce_stepper_hw *hw;
    int r, k, i;
    p_u32 t;
    /* positive 1/8 stepping from phase 0: phases 1..8 of the 32 entry table; A reads
     * the table at the phase, B at the phase + the number of micro-steps (8) */
    static const float exp_a[8] = { 0.20f, 0.38f, 0.56f, 0.71f, 0.83f, 0.92f, 0.98f, 1.00f };
    static const float exp_b[8] = { 0.98f, 0.92f, 0.83f, 0.71f, 0.56f, 0.38f, 0.20f, 0.00f };

    fmo_init(&a);
    fmo_init(&b);
    hcfg.num_micro_steps = 8;
    hcfg.max_duty_pct = 100;
    hcfg.min_duty_pct = 30;
    EQ(ce_dualhb_init(&hb, &a.m, &b.m, 8.0f, &hcfg), 0);
    hw = &hb.hw;

    /* one step: 8 micro-steps, 1 ms each (8 ms / 8) */
    g_now = 0;
    t = 0;
    for (;;) {
        r = hw->step(hw->ctx, 1, g_now);
        if (r != CE_STEP_BUSY) {
            break;
        }
        g_now += 100;
        t++;
        if (t > 100000) {
            break;
        }
    }
    EQ(r, CE_STEP_OK);
    EQ(a.n, 8);
    EQ(b.n, 8);
    for (i = 0; i < 8; i++) {
        CHECK(feq(a.hist[i], exp_a[i]));
        CHECK(feq(b.hist[i], exp_b[i]));
        t_mix_u32((p_u32)(a.hist[i] * 1000.0f + 1000.0f));
        t_mix_u32((p_u32)(b.hist[i] * 1000.0f + 1000.0f));
    }
    /* the updates are 1 ms apart (the pause is the reaction time over the micro-steps) */
    EQ(a.when[0], 0);
    EQ(a.when[1], 1000);
    EQ(a.when[7], 7000);
    EQ(g_now, 8000);
    EQ(hb.phase, 8);

    /* negative: 8 steps back to phase 0 */
    for (;;) {
        r = hw->step(hw->ctx, 0, g_now);
        if (r != CE_STEP_BUSY) {
            break;
        }
        g_now += 100;
    }
    EQ(r, CE_STEP_OK);
    EQ(hb.phase, 0);
    CHECK(feq(a.duty, 0.0f));
    CHECK(feq(b.duty, 1.0f));           /* phase 0 + 8 = table[8] = 100 */

    /* the maximum duty cycle limits the current: 50 % */
    hb.cfg.max_duty_pct = 50;
    for (;;) {
        r = hw->step(hw->ctx, 1, g_now);
        if (r != CE_STEP_BUSY) {
            break;
        }
        g_now += 100;
    }
    CHECK(feq(a.duty, 0.5f));
    CHECK(feq(b.duty, 0.0f));

    /* sleep: duty limited to min(min, max) of the table value at the current phase */
    hb.cfg.max_duty_pct = 100;
    hb.cfg.min_duty_pct = 30;
    for (;;) {
        r = hw->sleep(hw->ctx, g_now);
        if (r != CE_STEP_BUSY) {
            break;
        }
        g_now += 100;
    }
    EQ(r, CE_STEP_OK);
    CHECK(feq(a.duty, 0.3f));
    CHECK(feq(b.duty, 0.0f));
    hb.cfg.max_duty_pct = 20;           /* min above max: the lower is used */
    for (;;) {
        r = hw->sleep(hw->ctx, g_now);
        if (r != CE_STEP_BUSY) {
            break;
        }
        g_now += 100;
    }
    CHECK(feq(a.duty, 0.2f));

    /* 1/4 steps: increments of 2 entries, B at +4 (rusEFI adds the number of micro-steps
     * for the 90 degree shift, which is right only for 1/8) */
    fmo_init(&a);
    fmo_init(&b);
    hcfg.num_micro_steps = 4;
    hcfg.max_duty_pct = 100;
    EQ(ce_dualhb_init(&hb, &a.m, &b.m, 4.0f, &hcfg), 0);
    g_now = 0;
    for (k = 0; k < 4; k++) {
        for (;;) {
            r = hw->step(hw->ctx, 1, g_now);
            if (r != CE_STEP_BUSY) {
                break;
            }
            g_now += 100;
        }
    }
    EQ(a.n, 16);
    EQ(hb.phase, 0);                    /* 4 steps of 8 entries: one turn of the 32 entry table */
    CHECK(feq(a.hist[0], 0.38f));       /* phase 2 */
    CHECK(feq(b.hist[0], 0.92f));       /* table[2 + 4] */
    CHECK(feq(a.hist[3], 1.00f));       /* phase 8 */
    CHECK(feq(b.hist[3], 0.71f));       /* table[12] */

    /* half steps: 2 micro-steps of 4 entries */
    fmo_init(&a);
    fmo_init(&b);
    hcfg.num_micro_steps = 2;
    EQ(ce_dualhb_init(&hb, &a.m, &b.m, 4.0f, &hcfg), 0);
    for (;;) {
        r = hw->step(hw->ctx, 1, g_now);
        if (r != CE_STEP_BUSY) {
            break;
        }
        g_now += 100;
    }
    EQ(a.n, 2);
    CHECK(feq(a.hist[0], 0.71f));       /* phase 4 */
    CHECK(feq(a.hist[1], 1.00f));       /* phase 8 */

    /* StepperSteppingMode: more than 8 is rejected */
    hcfg.num_micro_steps = 16;
    EQ(ce_dualhb_init(&hb, 0, 0, 1.0f, &hcfg), -1);
    hcfg.num_micro_steps = 8;
    EQ(ce_dualhb_init(&hb, 0, 0, 1.0f, &hcfg), 0);
    /* an uninitialised bridge cannot step */
    EQ(hb.hw.step(hb.hw.ctx, 1, 0), CE_STEP_FAIL);
    /* the reaction time is at least 1 ms */
    EQ(ce_step_pause_us(ce_step_reaction(0.2f), 1), 1000);
    EQ(ce_step_pause_us(5.0f, 1), 5000);
    EQ(ce_step_pause_us(5.0f, 2), 2500);
    EQ(ce_step_pause_us(5.0f, 8), 1000);        /* never below 1 ms */
}

/* ---- step / direction ---- */

typedef struct pinlog {
    p_u16 pin[256];
    int level[256];
    p_u32 when[256];
    int n;
} pinlog;

static pinlog g_pl;

static void pl_write(void *ctx, p_u16 pin, int electrical)
{
    (void)ctx;
    if (g_pl.n < 256) {
        g_pl.pin[g_pl.n] = pin;
        g_pl.level[g_pl.n] = electrical;
        g_pl.when[g_pl.n] = g_now;
        g_pl.n++;
    }
}

static void test_stepdir(void)
{
    ce_pinrepo repo;
    ce_pin_hw phw;
    ce_stepdir sd;
    ce_stepper m;
    ce_stepper_cfg cfg;
    ce_stepper_env env = { 1, 0, 0.0f };
    const p_u16 STEP = CE_PIN_ONCHIP_FIRST + 45;        /* C13 */
    const p_u16 DIR = CE_PIN_ONCHIP_FIRST + 46;
    const p_u16 EN = CE_PIN_ONCHIP_FIRST + 47;
    int i;

    phw.ctx = 0;
    phw.set_mode = 0;
    phw.write = pl_write;
    phw.read = 0;
    ce_pinrepo_init(&repo, 0, &phw);
    memset(&g_pl, 0, sizeof(g_pl));
    g_now = 0;

    /* an unusable pin: nothing is set up */
    EQ(ce_stepdir_init(&sd, &repo, CE_PIN_UNASSIGNED, DIR, CE_OM_DEFAULT, 5.0f, EN, CE_OM_DEFAULT), -1);
    EQ(g_pl.n, 0);

    EQ(ce_stepdir_init(&sd, &repo, STEP, DIR, CE_OM_DEFAULT, 4.0f, EN, CE_OM_INVERTED), 0);
    CHECK(ce_pin_owner(&repo, STEP) != 0);
    CHECK(ce_pin_owner(&repo, DIR) != 0);
    CHECK(ce_pin_owner(&repo, EN) != 0);
    /* idle state: the inverted enable pin is high electrically (stepper disabled, logic 1
     * written as electrical 0 for an inverted output), step and direction low; "all pins
     * must be 0 for correct hardware startup" */
    {
        int en_last = -1, st_last = -1, di_last = -1;
        for (i = 0; i < g_pl.n; i++) {
            if (g_pl.pin[i] == EN) en_last = g_pl.level[i];
            if (g_pl.pin[i] == STEP) st_last = g_pl.level[i];
            if (g_pl.pin[i] == DIR) di_last = g_pl.level[i];
        }
        EQ(en_last, 0);
        EQ(st_last, 0);
        EQ(di_last, 0);
    }

    cfg.force_parking_every_restart = 0;
    cfg.parking_extra_steps_pct = 0;
    ce_stepper_init(&m, &sd.hw, 200, &cfg, 0);
    (void)run_iteration(&m, &env);              /* latch the initial position 0 */
    EQ(m.cur_pos, 0);

    /* 25 % of 200 steps */
    ce_stepper_set_target(&m, 0.25f * 200.0f);
    CHECK(feq(ce_stepper_get_target(&m), 50.0f));
    /* the motor works its way toward the target one step per iteration */
    (void)run_iteration(&m, &env);
    (void)run_iteration(&m, &env);
    (void)run_iteration(&m, &env);
    EQ(m.cur_pos, 3);
    CHECK(ce_stepper_is_busy(&m));

    /* the pin sequence of the first step: direction change waits one reaction time (4 ms),
     * then DIR = 1, ENABLE (inverted: logic 0 = electrical 1), STEP high, 4 ms, STEP low,
     * 4 ms, ENABLE disabled */
    g_pl.n = 0;
    g_now = 100000;
    memset(&sd.pause, 0, sizeof(sd.pause));
    ce_stepper_set_target(&m, 0.0f);            /* turn around */
    (void)run_iteration(&m, &env);
    EQ(m.cur_pos, 2);
    EQ(g_pl.n, 5);
    EQ(g_pl.pin[0], DIR);  EQ(g_pl.level[0], 0);
    EQ(g_pl.pin[1], EN);   EQ(g_pl.level[1], 1);
    EQ(g_pl.pin[2], STEP); EQ(g_pl.level[2], 1);
    EQ(g_pl.pin[3], STEP); EQ(g_pl.level[3], 0);
    EQ(g_pl.pin[4], EN);   EQ(g_pl.level[4], 0);
    EQ(g_pl.when[0] - 100000, 4000);    /* after the inertia pause */
    EQ(g_pl.when[2] - g_pl.when[0], 0);
    EQ(g_pl.when[3] - g_pl.when[2], 4000);
    EQ(g_pl.when[4] - g_pl.when[3], 4000);
    for (i = 0; i < g_pl.n; i++) {
        t_mix_u32((p_u32)(g_pl.level[i] + 10 * (int)g_pl.pin[i]));
    }

    /* the same direction again: no inertia pause */
    g_pl.n = 0;
    g_now += 10000;
    ce_stepper_set_target(&m, 0.0f);
    {
        p_u32 t0 = g_now;
        (void)run_iteration(&m, &env);
        EQ(m.cur_pos, 1);
        EQ(g_pl.when[0] - t0, 0);
        EQ(g_pl.level[0], 0);           /* DIR still 0 */
        EQ(g_pl.when[g_pl.n - 1] - t0, 8000);
    }
}

/* rusEFI's defaults (default_base_engine.cpp) */
static void test_defaults(void)
{
    ce_stepper_cfg sc;
    ce_dualhb_cfg hc;

    sc.force_parking_every_restart = 0;
    sc.parking_extra_steps_pct = 7;
    ce_stepper_cfg_defaults(&sc);
    EQ(sc.force_parking_every_restart, 1);
    EQ(sc.parking_extra_steps_pct, 0);
    EQ(CE_STEPPER_DEFAULT_TOTAL_STEPS, 200);
    CHECK(feq(CE_STEPPER_DEFAULT_REACTION_MS, 3.0f));
    hc.num_micro_steps = 4; hc.max_duty_pct = 50; hc.min_duty_pct = 20;
    ce_dualhb_cfg_defaults(&hc);
    EQ(hc.num_micro_steps, 0);
    EQ(hc.max_duty_pct, 0);
    EQ(hc.min_duty_pct, 0);
}

void test_stepper(void)
{
    test_defaults();
    test_ignore_small();
    test_hbridge_idle();
    test_initial_position();
    test_micro_steps();
    test_stepdir();
}
