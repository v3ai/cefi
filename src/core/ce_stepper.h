/* ce_stepper.h - stepper motor drivers and the stepper position controller (idle air
 * valve) (universal C).
 * Translated from rusEFI firmware/hw_layer/stepper.{h,cpp} and
 * hw_layer/stepper_dual_hbridge.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * rusEFI runs the stepper in its own thread, sleeping for the reaction time between
 * pulses. Without an RTOS every step here is a resumable operation: the hardware ops
 * (ce_stepper_hw) return CE_STEP_BUSY until their pauses have elapsed, and the position
 * controller ce_stepper_iterate() returns 0 while the operation it is in (a step, the
 * parking run, a sleep) is unfinished and 1 each time rusEFI's StepperMotorBase::
 * doIteration() would have returned. Call it from the 1 kHz loop; time is in microseconds
 * (p_u32, wrapping). The pause is never shorter than 1 ms, as in rusEFI (see its #3214).
 *
 * Hardware:
 *   ce_stepdir  - a STEP pin, a DIRECTION pin and an optional ENABLE pin (StepDirectionStepper)
 *   ce_dualhb   - two H-bridges (ce_dcmotor) driving a bipolar stepper: full-step "two
 *                 phase on" or 2/4/8 micro-steps (DualHBridgeStepper)
 * rusEFI's third idle stepper hardware, four push-pull outputs, is a dual H-bridge on two
 * "two pin" motors built by the ETB code (initDcMotor(coil_p, coil_m)): ce_dualhb takes it.
 */
#ifndef CE_STEPPER_H
#define CE_STEPPER_H

#include "ce_pinrepo.h"
#include "ce_dcmotor.h"

P_BEGIN_DECLS

#define CE_STEP_FAIL 0          /* step() returned false */
#define CE_STEP_OK   1          /* done (step() returned true) */
#define CE_STEP_BUSY 2          /* call again with the same arguments */

typedef struct ce_stepper_hw {
    void *ctx;
    int (*step)(void *ctx, int positive, p_u32 now_us);
    int (*pause)(void *ctx, p_u32 now_us);      /* StepperHw::pause(): one reaction time */
    int (*sleep)(void *ctx, p_u32 now_us);      /* idle mode; NULL: same as pause */
} ce_stepper_hw;

/* a pause in progress */
typedef struct ce_steppause {
    int active;
    p_u32 until;
} ce_steppause;

/* 1 when the pause of us microseconds that began at the first call has elapsed */
int ce_steppause_run(ce_steppause *p, p_u32 now_us, p_u32 us);
/* StepperHw::pause(divisor) duration: max(1 ms, reaction time / divisor), microseconds */
p_u32 ce_step_pause_us(float reaction_ms, int divisor);
/* StepperHw::setReactionTime: at least 1 ms */
float ce_step_reaction(float ms);

/* ---- step / direction ---- */
typedef struct ce_stepdir {
    ce_stepper_hw hw;
    ce_outpin dir, step, enable;
    float reaction_ms;
    int cur_dir;
    int stage;
    ce_steppause pause;
} ce_stepdir;

/* StepDirectionStepper::initialize. Returns 0, or -1 if the step or direction pin is not
 * valid (nothing is set up, as in rusEFI). Pin modes are CE_OM_*. All pins start at 0 (the
 * enable pin 1 = disabled). */
int ce_stepdir_init(ce_stepdir *s, ce_pinrepo *repo, p_u16 step_pin, p_u16 dir_pin,
                    int dir_mode, float reaction_ms, p_u16 enable_pin, int enable_mode);

/* ---- dual H-bridge ---- */
typedef struct ce_dualhb_cfg {
    int num_micro_steps;        /* stepperNumMicroSteps: 0 full, 2 half, 4, 8; max 8 */
    int max_duty_pct;           /* stepperMaxDutyCycle, % */
    int min_duty_pct;           /* stepperMinDutyCycle, % */
} ce_dualhb_cfg;

typedef struct ce_dualhb {
    ce_stepper_hw hw;
    ce_dcmotor *a, *b;
    float reaction_ms;
    ce_dualhb_cfg cfg;
    p_u8 phase;
    int stage, micro_i;
    ce_steppause pause;
} ce_dualhb;

/* rusEFI's defaults (stepperNumMicroSteps etc. have none in default_base_engine.cpp, so
 * they are 0: full steps, duty 0 %). Set the duties before using micro-steps. */
void ce_dualhb_cfg_defaults(ce_dualhb_cfg *c);

/* DualHBridgeStepper::initialize; -1 on rusEFI's "Invalid Stepping Mode" (more than 8
 * micro-steps) */
int ce_dualhb_init(ce_dualhb *h, ce_dcmotor *motor_a, ce_dcmotor *motor_b,
                   float reaction_ms, const ce_dualhb_cfg *cfg);

/* ---- the position controller (StepperMotorBase) ---- */
typedef struct ce_stepper_env {         /* what doIteration reads from the engine */
    int ign_voltage;                    /* isIgnVoltage(): the stepper needs +12 V */
    int engine_running;                 /* rpmCalculator.isRunning() */
    float tps;                          /* DriverThrottleIntent, %, 0 if none */
} ce_stepper_env;

typedef struct ce_stepper_cfg {
    int force_parking_every_restart;    /* stepperForceParkingEveryRestart */
    int parking_extra_steps_pct;        /* stepperParkingExtraSteps, % */
} ce_stepper_cfg;

/* default_base_engine.cpp: stepperForceParkingEveryRestart = true,
 * stepperParkingExtraSteps = 0 (not set there). The other defaults of the idle stepper,
 * for the caller of ce_stepper_init / ce_stepdir_init / ce_dualhb_init: */
#define CE_STEPPER_DEFAULT_TOTAL_STEPS  200    /* idleStepperTotalSteps */
#define CE_STEPPER_DEFAULT_REACTION_MS  3.0f   /* idleStepperReactionTime, ms */
void ce_stepper_cfg_defaults(ce_stepper_cfg *c);

/* backup RAM for the position that survives a restart */
typedef struct ce_stepper_store {
    void *ctx;
    int (*load)(void *ctx);             /* the saved position, -1 for no data */
    void (*save)(void *ctx, int pos);   /* rusEFI stores pos + 1 so that zeroed RAM reads -1 */
} ce_stepper_store;

#define CE_STEPPER_PARKING_TPS 90.0f    /* STEPPER_PARKING_TPS (CLEANUP_MODE_TPS) */

typedef struct ce_stepper {
    ce_stepper_hw *hw;
    ce_stepper_cfg cfg;
    ce_stepper_store store;
    int cur_pos;                /* m_currentPosition */
    int total_steps;            /* m_totalSteps */
    float target;               /* m_targetPosition */
    int initial_set;            /* initialPositionSet */
    int busy;                   /* m_isBusy */
    /* operation in progress */
    int state, tgt, incr, park_i, park_n;
} ce_stepper;

void ce_stepper_init(ce_stepper *m, ce_stepper_hw *hw, int total_steps,
                     const ce_stepper_cfg *cfg, const ce_stepper_store *store);
/* ignores a change of less than one step */
void ce_stepper_set_target(ce_stepper *m, float steps);
float ce_stepper_get_target(const ce_stepper *m);
p_bool ce_stepper_is_busy(const ce_stepper *m);
/* one slice of doIteration(); returns 1 when an iteration is complete */
int ce_stepper_iterate(ce_stepper *m, const ce_stepper_env *env, p_u32 now_us);

P_END_DECLS

#endif /* CE_STEPPER_H */
