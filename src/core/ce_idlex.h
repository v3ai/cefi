/* ce_idlex.h - rusEFI's idle controller as a library (universal C).
 * Translated from rusEFI firmware/controllers/actuators/idle_thread.cpp, idle_thread.h and
 * idle_state.txt at 4185dc5, (C) rusEFI contributors, GPL v3: target rpm vs CLT with A/C bump and the return ramp, the
 * phases (cranking, crank-to-idle taper, idling, coasting, running) with entry/exit
 * hysteresis and the clutch-down rule, open loop (cranking position, CLT x rpm table,
 * A/C, fans, Lua, park/neutral, iacByTpsTaper hold+decay dashpot, airByRpmTaper, coasting
 * table), the closed-loop rpm PID (industrial or CIC) with dead zone, low-rpm boost,
 * damped restart, PID multiplier table and TPS taper, and the idle timing PID with soft
 * entry, and the modeled-flow idle of ce_thrm.h (modeledFlowIdle, step 9a). Not translated: LTIT and the stepper/DC hardware drivers.
 * The settings are the tune's, read in place on every call (step 7, tune revision 9, area idle: idleMode,
 * cltIdleRpm, the cranking curves, the closed-loop PID idleRpmPid, the timing PID, the multiplier table and the
 * rest of rusEFI's idle fields); ce_p2_idle_defaults has rusEFI's values (setDefaultEngineConfiguration,
 * setDefaultIdleParameters, setDefaultIdleSpeedTarget, setDefaultCranking's IAC curves and
 * setDefaultIdleOpenLoopParameters, and rusEFI's idleMode: IM_MANUAL). The engine's state is ce_ix_env, the
 * measurements are arguments; cefi's own idle (ce_aux.c) is unchanged: this library is not wired to the engine. */
#ifndef CE_IDLEX_H
#define CE_IDLEX_H

#include "ce_cfg.h"
#include "ce_fpid.h"
#include "ce_thrm.h"

P_BEGIN_DECLS

#define CE_IX_CLT      16            /* CLT_CURVE_SIZE */
#define CE_IX_CRANK    8             /* CLT_CRANKING_CURVE_SIZE */
#define CE_IX_TAPER    6             /* CLT_CRANKING_TAPER_CURVE_SIZE */
#define CE_IX_CORR_CLT 8             /* CLT_IDLE_TABLE_CLT_SIZE */
#define CE_IX_CORR_RPM 2             /* CLT_IDLE_TABLE_RPM_SIZE */
#define CE_IX_MULT     8             /* IAC_PID_MULT_SIZE */

/* idle_mode_e */
#define CE_IX_MODE_AUTO 0            /* IM_AUTO: open + closed loop */
#define CE_IX_MODE_MANUAL 1          /* IM_MANUAL: open loop */

/* IIdleController::Phase (rusEFI order) */
#define CE_IX_CRANKING   0
#define CE_IX_IDLING     1
#define CE_IX_COASTING   2
#define CE_IX_TAPER_PH   3           /* CrankToIdleTaper */
#define CE_IX_RUNNING    4

/* idle_state_e */
#define CE_IX_ST_INIT 0
#define CE_IX_ST_TPS_THRESHOLD 1
#define CE_IX_ST_RPM_DEAD_ZONE 2
#define CE_IX_ST_PID_VALUE 3

/* FAST_CALLBACK_PERIOD_MS / 1000: the PID's period */
#define CE_IX_FAST_DT 0.005f

/* the engine state the controller reads besides the sensors */
typedef struct ce_ix_env {
    p_u64 now_us;                    /* getTimeNowUs() */
    int running;                     /* rpmCalculator.isRunning() */
    float revs_since_start;          /* getRevolutionCounterSinceStart() */
    float secs_since_cranking;       /* fuelComputer.running.timeSinceCrankingInSecs */
    int ac_button;                   /* AcController acButtonState */
    float ac_secs_since_change;      /* AcController timeSinceStateChange, s */
    int fan1_on, fan2_on;            /* the fan relays: pin valid and on */
    int clutch_down;                 /* getClutchDownState() */
    int antilag;                     /* antilagController.isAntilagCondition */
} ce_ix_env;

typedef struct ce_ix_target { float closed_loop, entry_rpm, exit_rpm; } ce_ix_target;

typedef struct ce_ix {
    ce_ix_env env;
    ce_fpid_cfg pid_cfg, timing_cfg;   /* the views of idleRpmPid and idleTimingPid the PIDs read (CE_FPID_VIEW, every call) */
    ce_fpid pid, timing_pid;
    ce_mfi mfi;                        /* the modeled-flow idle (modeledFlowIdle), ce_thrm.h */
    int park_neutral;
    int last_phase;
    p_u64 restore_after_reset_us, last_time_running_us, time_in_idle_us;
    int time_in_idle_set;            /* m_timeInIdlePhase was reset at least once */
    float crank_taper_end_time, timing_soft_entry_end_time;
    float return_ramp_start_fraction, last_auto_position;
    int last_target_rpm;
    float lua_add;
    /* idle_state_s */
    int idle_state;
    float base_position, iac_by_tps_taper, iac_by_rpm_taper, closed_loop_out, current_position;
    int might_reset_pid, should_reset_pid, was_reset_pid;
    int is_cranking, is_iac_table_for_coasting, need_reset, in_dead_zone, bad_tps, looks_like_running;
    int looks_like_coasting, looks_like_crank_to_idle, is_idle_coasting, is_closed_loop, is_idling;
    int target_rpm_by_clt, target_rpm_ac;
    int idle_target, idle_entry, idle_exit;
} ce_ix;

/* init(): the PID kinds follow useCicPidForIdle at this moment (rusEFI re-selects per call: a change of that
   setting needs a new ce_ix_init) */
void ce_ix_init(ce_ix *x, const ce_cfg *c);
/* onConfigurationChange(): previous idleRpmPid (0 = none) */
void ce_ix_config_changed(ce_ix *x, const ce_cfg *c, const ce_fpid_cfg *previous_pid);
void ce_ix_engine_stop(ce_ix *x);
void ce_ix_reset_lua(ce_ix *x);                  /* luaAdd = 0, park/neutral off */

ce_ix_target ce_ix_get_target(ce_ix *x, const ce_cfg *c, float clt);
/* tps_ok/tps: Sensor::get(DriverThrottleIntent) */
int   ce_ix_phase(ce_ix *x, const ce_cfg *c, float rpm, ce_ix_target t, int tps_ok, float tps, float vss, float taper);
float ce_ix_taper_fraction(const ce_ix *x, const ce_cfg *c, float clt);
float ce_ix_cranking_open_loop(const ce_cfg *c, float clt);
float ce_ix_running_open_loop(ce_ix *x, const ce_cfg *c, int phase, float rpm, float clt, int tps_ok, float tps);
float ce_ix_open_loop(ce_ix *x, const ce_cfg *c, int phase, float rpm, float clt, int tps_ok, float tps, float taper);
float ce_ix_closed_loop(ce_ix *x, const ce_cfg *c, int phase, float tps, float rpm, float target, float load);
/* getIdleTimingAdjustment(rpm, targetRpm, phase) and the cached form */
float ce_ix_timing_adjust(ce_ix *x, const ce_cfg *c, float rpm, float target_rpm, int phase);
float ce_ix_timing_adjust_cached(ce_ix *x, const ce_cfg *c, float rpm);
int   ce_ix_is_idling_or_taper(const ce_ix *x, const ce_cfg *c);
int   ce_ix_is_coasting_advance(const ce_ix *x, const ce_cfg *c);
/* getIdlePosition(rpm): the whole pipeline, % (0..100) */
float ce_ix_position(ce_ix *x, const ce_cfg *c, float rpm, float clt, int tps_ok, float tps, float vss, float load);

P_END_DECLS

#endif
